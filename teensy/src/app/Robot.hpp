#pragma once

// ロボットの体（センサー・モーター）と動き。
//
//   service()   : こまめに呼ぶ。100 Hz で IMU・オドメトリ・モーターの指令、毎回 LiDAR・カメラ・カラーセンサーを読む
//   drive()     : 1 タイル（坂なら抜けるまで）進む。タイルの中心線をまっすぐ走り、
//                 黒・赤タイル、障害物、坂・階段、床の色（青・銀）、被災者を見る
//   turnTo()    : その場で旋回する（被災者を探しながら）
//   observe()   : 止まって LiDAR を数周ためる（壁を見る・位置を直す）
//   alignToWalls(): 壁の角度から向きを直し、壁にそろう向きへ回る（スタート時・LoP 復帰時）
//
// 動きの途中でスタートボタンが押されたら（LoP）、止まって Interrupted を返す。

#include <Arduino.h>

#include "../core/FloorColor.hpp"
#include "../core/Localization.hpp"
#include "../core/SlopeTracker.hpp"
#include "../core/VictimRegistry.hpp"
#include "../drivers/ColorSensorS9706.hpp"
#include "../drivers/DriveBase.hpp"
#include "../drivers/Imu.hpp"
#include "../drivers/Lidar.hpp"
#include "../drivers/RescueKits.hpp"
#include "../drivers/StsBus.hpp"
#include "../drivers/UnitVLink.hpp"

namespace app
{

enum class MotionResult : uint8_t
{
    Ok,
    Interrupted, // スタートボタン（LoP）
    Failed       // 時間切れ・センサーの異常
};

struct DriveRequest
{
    rcj_maze::Direction travel = rcj_maze::NORTH; // 進む方位
    bool reverse = false;        // 後ろ向きに進む（機体は opposite(travel) を向いている）
    int tiles = 1;               // 進むタイル数（地図に登録済みの坂なら 坂のタイル数 + 1）
    geom::Vec2 start;            // 出発するタイルの中心（世界座標）
    bool checkFloor = true;      // 次のタイルの床の色を見る（黒なら戻る。赤は cfg::kAvoidRedTiles が true なら戻る）
    bool checkObstacles = true;  // 障害物を見る
    bool allowSlope = true;      // false: 坂・階段に入ったら戻る（座標が分からないときの探索）
    bool victims = true;         // 被災者を探す
};

struct DriveOutcome
{
    enum class Kind : uint8_t
    {
        Arrived,     // 着いた
        Black,       // 次が黒タイルだった（出発したタイルに戻った）
        Red,         // 次が赤タイルだった（出発したタイルに戻った）
        Blocked,     // 障害物で通れない（出発したタイルにいる）
        Wall,        // 前に壁があった（出発したタイルにいる）
        SlopeRefused,// allowSlope = false で坂に入った（出発したタイルに戻った）
        Interrupted, // スタートボタン
        Failed       // 時間切れ
    };
    Kind kind = Kind::Failed;
    int tiles = 0;            // 出発したタイルから着いたタイルまでのタイル数
    bool slope = false;       // 坂・階段を通った
    int floorChange = 0;      // 上った（+）・下った（-）階の数
    float riseMm = 0.0f;
    rcj_maze::SlopeKind slopeKind = rcj_maze::SlopeKind::Ramp;
    color::FloorColor arrivalColor = color::FloorColor::White; // 着いたタイルの色（White / Blue / Silver）
};

const char *kindName(DriveOutcome::Kind kind);

class Robot
{
public:
    Robot();

    // ハードウェアを準備する（スタートボタンを押す前に呼ぶ）。全部そろえば true
    bool begin();
    // スタート時: ジャイロのキャリブレーション、傾きの 0、白の基準
    bool calibrate();

    // こまめに呼ぶ。制御の周期（100 Hz）が来たら true
    bool service();
    // ms 待つ（その間も service() する）
    void waitMs(uint32_t ms);

    // ---- スタートボタン ----
    bool buttonPending() const { return buttonPressed_; }
    // 押されていれば true を返して忘れる
    bool takeButtonPress();

    // ---- 動き ----
    DriveOutcome drive(const DriveRequest &request);
    MotionResult turnTo(float headingDeg, bool victims);
    // 止まって LiDAR を revolutions 周ためる（loc().accumulated() に入る）
    MotionResult observe(int revolutions, loc::CorrectionMode mode, bool victims);
    // 壁の角度で向きを直し（±searchDeg）、一番近い東西南北へ回る。位置も ±gateMm で格子に合わせる
    MotionResult alignToWalls(float searchDeg, float gateMm);
    void stop();

    // ---- 状態 ----
    loc::Localization &loc() { return loc_; }
    const loc::Localization &loc() const { return loc_; }
    // 今いるタイル（世界座標 = 地図の座標）
    int tileX() const { return geom::tileIndex(loc_.x()); }
    int tileY() const { return geom::tileIndex(loc_.y()); }
    rcj_maze::Direction facing() const { return geom::nearestDirection(loc_.heading()); }
    // 今、床の色を何回か測って多数決（止まっているとき用）
    color::FloorColor measureFloorColor(int samples);
    bool lidarHealthy() const { return lidar_.healthy(); }

    // ---- 被災者 ----
    void setFloor(int floor) { floor_ = floor; }
    // false にするとカメラを止める（座標が分からないときなど）
    void setVictimsEnabled(bool enabled);
    const victims::VictimRegistry &victimRegistry() const { return registry_; }

    // 終わった・異常を LED で知らせる
    void setIndicator(bool on);

private:
    enum class VictimCheck : uint8_t
    {
        None,
        Handled,    // 止まって識別した（速度は 0 から）
        Interrupted
    };

    struct Camera
    {
        unitv::UnitVLink *link = nullptr;
        bool right = true;
        enum class State : uint8_t
        {
            Off,       // mode c（使わない）
            Searching, // mode a / mode t
            Disarmed   // 識別した直後。少し動くまで mode c
        } state = State::Off;
        char mode = 'c';
        geom::Vec2 disarmPosition;
        float disarmHeading = 0.0f;
    };

    static void onLidarSample(void *context, float robotAngleDeg, float rangeMm);
    static void onLidarRevolution(void *context);
    static void waitForKits(void *context, uint32_t ms);

    void controlTick();
    void command(float forwardMmS, float yawRateDps);
    // 止まるまで待つ
    MotionResult settle();

    // ---- 被災者 ----
    void sendCameraMode(Camera &camera, char mode);
    void setSearchMode(char mode); // 'a': 前進中, 't': 旋回中
    VictimCheck checkVictims();
    VictimCheck handleFound(Camera &camera);
    bool wallKeyFor(const Camera &camera, victims::WallKey &key, float &distanceMm) const;
    void deployKits(int count, bool rightFirst);

    // ---- 旋回の前 ----
    // 旋回で機体の角が壁・障害物に当たりそうなら、前後に少し動いて場所を空ける
    MotionResult makeRoomForTurn();
    MotionResult creep(float alongMm);

    // ---- ハードウェア ----
    drivers::StsBus servoBus_;
    drivers::DriveBase driveBase_;
    drivers::Imu imu_;
    drivers::Lidar lidar_;
    drivers::ColorSensorS9706 colorSensor_;
    unitv::UnitVLink rightCamera_;
    unitv::UnitVLink leftCamera_;
    drivers::RescueKits rightKits_;
    drivers::RescueKits leftKits_;

    // ---- 状態 ----
    loc::Localization loc_;
    slope::SlopeTracker slope_;
    bool slopeTracking_ = false;
    color::Rgb white_;
    color::Debouncer colorDebouncer_;
    uint32_t colorSamples_ = 0; // service() が読んだ色の数（新しい値が来たか見る）
    color::FloorColor lastRawColor_ = color::FloorColor::White;

    uint32_t lastTickUs_ = 0;
    float commandV_ = 0.0f;
    float commandW_ = 0.0f;
    float yawRateDps_ = 0.0f;
    float lastYaw_ = 0.0f;
    float lastForwardMm_ = 0.0f;
    bool driveOk_ = false;

    volatile bool buttonPressed_ = false;

    Camera cameras_[2];
    char searchMode_ = 'a';
    bool victimsEnabled_ = false;
    int floor_ = 0;
    victims::VictimRegistry registry_;
};

} // namespace app
