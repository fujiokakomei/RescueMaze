// UnitV AI Camera のカメラ・UART 疎通テスト（旧 unitv/camera_uart_test.py の C++ 版）。
//
// 書き込み: pio run -e camera_uart_test -t upload
// 起動後に UART と USB の両方へ "UNITV_CAMERA_TEST_READY" を送り、
// 以降は30フレームごとにフレームサイズ・中心画素の RGB 値・FPS を送る。
// 受信した改行区切りの文字列は "RX: ..." として返すので、
// Teensy 側の env:unitv_uart_test で双方向通信を確認できる。
//
// 配線: UnitV TX(35) -> 接続先 RX, UnitV RX(34) <- 接続先 TX, GND 同士を共通にする。

#include "../board.hpp"
#include "../camera.hpp"
#include "../uart_link.hpp"

#include <cstdio>
#include <cstring>

namespace
{
constexpr int kStatusIntervalFrames = 30;

UartLink link;
Camera camera;

void sendLine(const char *text)
{
    // USB シリアルと外部マイコン用 UART の両方へ出す
    printf("%s\n", text);
    link.sendLine(text);
}
} // namespace

int main()
{
    board::init();
    link.begin();

    char err[64] = "";
    if (!camera.begin(err, sizeof(err)))
    {
        // カメラがなくても UART の確認はできるようにする
        char text[96];
        snprintf(text, sizeof(text), "CAM error: %s", err);
        sendLine(text);
    }
    sendLine("UNITV_CAMERA_TEST_READY");

    int frameCount = 0;
    uint32_t windowStartMs = board::millis();
    int windowFrames = 0;
    uint32_t fps10 = 0;

    while (true)
    {
        int r = 0, g = 0, b = 0;
        const bool newFrame = camera.snapshot();
        if (newFrame)
        {
            camera.getPixel(Camera::kWidth / 2, Camera::kHeight / 2, r, g, b);
            ++frameCount;
            ++windowFrames;
        }
        else
        {
            sendLine("CAM error: snapshot timeout");
            board::delayMs(500);
        }

        char line[64];
        while (link.readLine(line, sizeof(line)))
        {
            char text[80];
            snprintf(text, sizeof(text), "RX: %s", line);
            sendLine(text);
        }

        const uint32_t now = board::millis();
        if (now - windowStartMs >= 1000)
        {
            fps10 = static_cast<uint32_t>(windowFrames) * 10000U / (now - windowStartMs);
            windowStartMs = now;
            windowFrames = 0;
        }

        if (newFrame && frameCount % kStatusIntervalFrames == 0)
        {
            char text[128];
            snprintf(text, sizeof(text), "CAM frame=%d size=%dx%d center_rgb=%d,%d,%d fps=%u.%u id=%04x", frameCount,
                     Camera::kWidth, Camera::kHeight, r, g, b, static_cast<unsigned>(fps10 / 10),
                     static_cast<unsigned>(fps10 % 10), camera.chipId());
            sendLine(text);
        }
    }
}
