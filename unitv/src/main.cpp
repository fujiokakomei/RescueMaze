// UnitV AI Camera のメインプログラム（旧 unitv/main.py を C++ に書き直したもの）
//
// Teensy とのやりとり（UART, 115200bps）は Python 版と同じ:
//   Teensy -> UnitV  "mode a" / "mode t" / "mode b" / "mode c"
//                    （mode t: ロボットが旋回中。物体が画面を速く横切るので found を出す範囲を広げる）
//   UnitV -> Teensy  "found"          モードA（または T）で物体が画面中央の高さに来た
//                    "0"/"1"/"2"/"-1" モードBの判定結果（投下するキット数, -1 は被災者ではない）
//                    "S ..."          状態行（1秒ごと・イベントごと）
//
// Python 版との違い:
//   - 物体検出はモードAの全フレームで行う（2フレームに1回ではない）
//   - モデルはファームウェアに埋め込んであり、起動時に両方読み込む（切り替え待ちなし）

#include "board.hpp"
#include "camera.hpp"
#include "cognitive_target.hpp"
#include "models.hpp"
#include "uart_link.hpp"
#include "yolo_detector.hpp"

#include <cmath>
#include <cstdio>
#include <cstring>

namespace
{
constexpr uint32_t kStatusIntervalMs = 1000;
constexpr uint32_t kErrorStatusIntervalMs = 500;
constexpr uint32_t kSkipFramesMs = 2000; // 起動直後の不安定な画像を捨てる時間

// モードA: 物体の中心の高さ（y）がこの範囲に入ったら found を送る
constexpr float kFoundCyMin = 100.0f;
constexpr float kFoundCyMax = 124.0f;
// モードT（旋回中）: 1〜2 フレームで通り過ぎてしまうので範囲を広げる
constexpr float kTurnFoundCyMin = 64.0f;
constexpr float kTurnFoundCyMax = 160.0f;

// モードB（文字）: 最大この枚数撮影し、1フレームでも検出できたらその結果で判定する
constexpr int kLetterFrames = 3;
constexpr int kLetterMinScoreCenti = 70; // 信頼度 0.70 より大きいものだけ採用

enum class Mode
{
    A,
    WaitB, // found を送った後、Teensy から mode b が来るのを待つ
    B,
    C,
    Replied, // モードBの結果を返した後、mode c が来るまで待つ
};

const char *modeName(Mode mode)
{
    switch (mode)
    {
    case Mode::A:
        return "A";
    case Mode::WaitB:
        return "WAIT_B";
    case Mode::B:
        return "B";
    case Mode::C:
        return "C";
    case Mode::Replied:
        return "REPLIED";
    }
    return "?";
}

// 信頼度を小数2桁に丸めた値（Python の round(score, 2) 相当）を 100 倍の整数で返す
int scoreCenti(float value)
{
    return static_cast<int>(::lroundf(value * 100.0f));
}

void formatScore(char *buf, size_t length, int centi)
{
    snprintf(buf, length, "%d.%02d", centi / 100, centi % 100);
}

struct App
{
    UartLink link;
    Camera camera;
    YoloDetector model1;
    YoloDetector model2;
    bool cameraOk = false;
    bool model1Ok = false;
    bool model2Ok = false;
    char cameraError[64] = "";

    Mode mode = Mode::A;
    int activeModel = 1;
    bool turning = false; // mode t（found の範囲を広げる）

    char lastFound[16] = ""; // モードAで最後に found を出した物体のラベル（空 = なし）
    ct::Rect lastRect = {0, 0, 0, 0};
    bool hasLastRect = false;

    char lastDet[32] = "-";  // モードAで最後に検出したもの（ラベル:スコア）
    char lastReply[8] = "-"; // モードBで最後に Teensy へ返した値
    int errorCount = 0;
    uint32_t lastErrorMs = 0;

    uint32_t lastStatusMs = 0;
    int statusFrames = 0;
    uint32_t lastKpuUs = 0;
};

App app;

void reply(const char *value)
{
    // モードBの返答。1回だけ返し、Teensy から mode c が来るまで待つ
    snprintf(app.lastReply, sizeof(app.lastReply), "%s", value);
    app.mode = Mode::Replied;
    app.link.sendLine(value);
}

void handleCommand(const char *text)
{
    if (strcmp(text, "mode a") == 0 || strcmp(text, "mode t") == 0)
    {
        app.mode = Mode::A;
        app.activeModel = 1;
        app.turning = text[5] == 't';
        printf("%s\n", text);
        app.link.status("%s (model1%s)", text, app.turning ? ", wide window" : "");
    }
    else if (strcmp(text, "mode b") == 0)
    {
        app.mode = Mode::B;
        // Cognitive Target はモデルを使わずに読む
        if (strcmp(app.lastFound, "letter") == 0)
        {
            app.activeModel = 2;
        }
        printf("mode b\n");
        app.link.status("mode b (model%d, %s)", app.activeModel, app.lastFound[0] ? app.lastFound : "None");
    }
    else if (strcmp(text, "mode c") == 0)
    {
        app.mode = Mode::C;
        printf("mode c\n");
        app.link.status("mode c");
    }
    else
    {
        printf("unknown command: %s\n", text);
    }
}

bool requireCamera(char *err, size_t errLength)
{
    if (!app.cameraOk)
    {
        snprintf(err, errLength, "%s", app.cameraError);
        return false;
    }
    return true;
}

// モードA: 物体を探し、画面中央の高さに来たら found を送る
bool stepModeA(char *err, size_t errLength)
{
    if (!requireCamera(err, errLength))
    {
        return false;
    }
    if (!app.model1Ok)
    {
        snprintf(err, errLength, "model1 not loaded");
        return false;
    }
    if (!app.camera.snapshot())
    {
        snprintf(err, errLength, "camera timeout");
        return false;
    }

    Detection dets[YoloDetector::kMaxDetections];
    int count = 0;
    if (!app.model1.run(app.camera.aiBuffer(), dets, YoloDetector::kMaxDetections, count, err, errLength))
    {
        return false;
    }
    app.lastKpuUs = app.model1.lastRunUs();
    ++app.statusFrames;

    for (int i = 0; i < count; ++i)
    {
        const Detection &d = dets[i];
        const char *label = app.model1.label(d.classId);
        char score[16];
        formatScore(score, sizeof(score), scoreCenti(d.value));
        printf("%s, %s\n", label, score);
        snprintf(app.lastDet, sizeof(app.lastDet), "%s:%s", label, score);

        const float cy = d.y + d.h / 2.0f;
        const float cyMin = app.turning ? kTurnFoundCyMin : kFoundCyMin;
        const float cyMax = app.turning ? kTurnFoundCyMax : kFoundCyMax;
        if (cyMin < cy && cy < cyMax)
        {
            app.link.sendLine("found");
            app.link.status("found %s score=%s cy=%d", label, score, static_cast<int>(cy));
            snprintf(app.lastFound, sizeof(app.lastFound), "%s", label);
            app.lastRect = {d.x, d.y, d.w, d.h};
            app.hasLastRect = true;
            // Teensy から mode b が返るまで同じ検出を通知しない
            app.mode = Mode::WaitB;
            break;
        }
    }
    return true;
}

// モードB（文字）: モデル2で文字を読む
bool readLetter(char *err, size_t errLength)
{
    if (!app.model2Ok)
    {
        snprintf(err, errLength, "model2 not loaded");
        return false;
    }
    const char *result = nullptr;
    for (int i = 0; i < kLetterFrames && result == nullptr; ++i)
    {
        if (!app.camera.snapshot())
        {
            snprintf(err, errLength, "camera timeout");
            return false;
        }
        Detection dets[YoloDetector::kMaxDetections];
        int count = 0;
        if (!app.model2.run(app.camera.aiBuffer(), dets, YoloDetector::kMaxDetections, count, err, errLength))
        {
            return false;
        }
        app.lastKpuUs = app.model2.lastRunUs();
        ++app.statusFrames;

        // フレーム内で最も信頼度が高い候補だけを採用する
        int frameScore = 0;
        for (int j = 0; j < count; ++j)
        {
            const char *label = app.model2.label(dets[j].classId);
            const int score = scoreCenti(dets[j].value);
            char scoreText[16];
            formatScore(scoreText, sizeof(scoreText), score);
            printf("%s, %s\n", label, scoreText);
            if (score > kLetterMinScoreCenti && score > frameScore)
            {
                result = label;
                frameScore = score;
            }
        }
    }

    if (result != nullptr && strcmp(result, "2") == 0)
    {
        reply("0"); // 投下数0
    }
    else if (result != nullptr && strcmp(result, "3") == 0)
    {
        reply("1");
    }
    else if (result != nullptr && strcmp(result, "1") == 0)
    {
        reply("2");
    }
    else
    {
        reply("-1"); // 被災者ではない
    }
    app.link.status("letter %s -> reply %s", result != nullptr ? result : "None", app.lastReply);
    return true;
}

// モードB: found を出した物体を判定して1回だけ返す
bool stepModeB(char *err, size_t errLength)
{
    if (!requireCamera(err, errLength))
    {
        return false;
    }
    if (strcmp(app.lastFound, "letter") == 0)
    {
        return readLetter(err, errLength);
    }

    // Cognitive Target でモードBに入った時
    bool cameraError = false;
    const int value = ct::decide(app.camera, app.hasLastRect ? &app.lastRect : nullptr, cameraError);
    if (cameraError)
    {
        snprintf(err, errLength, "camera timeout");
        return false;
    }
    char text[8];
    snprintf(text, sizeof(text), "%d", value);
    reply(text);
    app.link.status("ct -> reply %s", app.lastReply);
    return true;
}

void reportError(const char *what)
{
    printf("Error: %s\n", what);
    ++app.errorCount;
    const uint32_t now = board::millis();
    // 同じエラーが続いてもログが埋まらないよう0.5秒に1回まで送る
    if (app.errorCount == 1 || now - app.lastErrorMs >= kErrorStatusIntervalMs)
    {
        app.lastErrorMs = now;
        app.link.status("error: mode=%s %s", modeName(app.mode), what);
    }
    if (app.mode == Mode::B)
    {
        // 判定できなかった。Teensy を待たせ続けないよう「被災者ではない」と返す
        reply("-1");
        app.link.status("mode b failed -> reply -1");
    }
    // カメラが壊れているときなどに同じエラーで空回りしないよう少し待つ
    board::delayMs(50);
}

void sendPeriodicStatus()
{
    const uint32_t now = board::millis();
    const uint32_t elapsed = now - app.lastStatusMs;
    if (elapsed < kStatusIntervalMs)
    {
        return;
    }
    const uint32_t fps10 = static_cast<uint32_t>(app.statusFrames) * 10000U / elapsed;
    app.link.status("mode=%s fps=%u.%u det=%s reply=%s err=%d kpu=%ums", modeName(app.mode),
                    static_cast<unsigned>(fps10 / 10), static_cast<unsigned>(fps10 % 10), app.lastDet, app.lastReply,
                    app.errorCount, static_cast<unsigned>(app.lastKpuUs / 1000));
    app.lastStatusMs = now;
    app.statusFrames = 0;
}

void setup()
{
    board::init();
    app.link.begin();
    printf("\nUnitV C++ firmware\n");

    char err[64] = "";
    app.model1Ok = app.model1.begin(g_model1_kmodel, models::kModel1Labels, models::kModel1Classes,
                                    models::kModel1Anchors, models::kNumAnchors, models::kThreshold,
                                    models::kNmsValue, err, sizeof(err));
    if (app.model1Ok)
    {
        app.link.status("boot model1 ok (ct, letter)");
    }
    else
    {
        app.link.status("error: model1 load failed: %s", err);
    }

    app.model2Ok = app.model2.begin(g_model2_kmodel, models::kModel2Labels, models::kModel2Classes,
                                    models::kModel2Anchors, models::kNumAnchors, models::kThreshold,
                                    models::kNmsValue, err, sizeof(err));
    if (app.model2Ok)
    {
        app.link.status("boot model2 ok (3, 1, 2)");
    }
    else
    {
        app.link.status("error: model2 load failed: %s", err);
    }

    app.cameraOk = app.camera.begin(app.cameraError, sizeof(app.cameraError));
    if (app.cameraOk)
    {
        app.link.status("boot camera ok (id=%04x)", app.camera.chipId());
        // 起動直後の不安定な状態をスキップ（露出・ホワイトバランスが落ち着くまで）
        const uint32_t start = board::millis();
        while (board::millis() - start < kSkipFramesMs)
        {
            app.camera.snapshot();
        }
    }
    else
    {
        app.link.status("error: %s", app.cameraError);
    }

    if (app.cameraOk && app.model1Ok && app.model2Ok)
    {
        app.link.status("boot ok");
    }
    app.lastStatusMs = board::millis();
    app.lastErrorMs = app.lastStatusMs;
}

void loop()
{
    char line[64];
    while (app.link.readLine(line, sizeof(line)))
    {
        handleCommand(line);
    }

    char err[96] = "";
    bool ok = true;
    if (app.mode == Mode::A)
    {
        ok = stepModeA(err, sizeof(err));
    }
    else if (app.mode == Mode::B)
    {
        ok = stepModeB(err, sizeof(err));
    }
    // WAIT_B / C / REPLIED: Teensy からのコマンドを待つだけ
    if (!ok)
    {
        reportError(err);
    }

    sendPeriodicStatus();
}
} // namespace

int main()
{
    setup();
    while (true)
    {
        loop();
    }
}
