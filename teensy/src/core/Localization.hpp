#pragma once

// 自己位置推定。
//   向き  : ジャイロ（BNO055 の yaw）+ オフセット。LiDAR で壁の角度を測ってオフセットを直す（ドリフトの補正）
//   位置  : 車輪の回転（オドメトリ）で進め、LiDAR の壁を格子線に合わせて直す
//   点群  : LiDAR の点は届いたときの位置・向き・傾きで世界座標に直してためる（走りながらでもゆがまない）
//
// Arduino に依存しない（PC のテストで使う）。

#include <stdint.h>

#include "Geometry.hpp"
#include "Scan.hpp"
#include "ScanAnalysis.hpp"

namespace loc
{

enum class CorrectionMode : uint8_t
{
    None,        // LiDAR で直さない（旋回中など）
    LateralOnly, // 横方向の位置だけ直す（坂の上: 前後は床・天井を見てしまう）
    Full         // 向きと位置を直す
};

struct CorrectionInfo
{
    bool headingValid = false;
    float headingDeg = 0.0f; // 実際に足した量
    bool xValid = false;
    bool yValid = false;
    float dx = 0.0f; // 実際に足した量
    float dy = 0.0f;
    int points = 0;
};

class Localization
{
public:
    // 今の位置・向きをこの値にする（IMU のオフセットもここで決まる）
    void reset(float x, float y, float headingDeg);

    // ---- センサーの値 ----
    // imuYawDeg: 時計回り +、360 で折り返さない連続した値。pitchDeg: 機首上げ +
    void updateImu(float imuYawDeg, float pitchDeg);
    // 前回からの前進距離（車輪）。updateImu() の後に呼ぶ
    void updateOdometry(float forwardMm);
    // LiDAR の 1 点（機体の前が 0 度・時計回り）
    void addLidarSample(float robotAngleDeg, float rangeMm);
    // LiDAR が 1 周した
    void endRevolution();

    // ---- 補正の仕方 ----
    void setCorrectionMode(CorrectionMode mode, rcj_maze::Direction travel = rcj_maze::NORTH);
    CorrectionMode correctionMode() const { return mode_; }
    // true: 止まっている（1 周ごとの補正を全部反映する）
    void setStationary(bool stationary) { stationary_ = stationary; }

    // ---- 点群 ----
    const scan::Scan &lastScan() const { return scans_[lastIndex_]; }
    uint32_t revolutionCount() const { return revolutions_; }
    // 今から届く周をためはじめる（止まって壁を見るとき）
    void startAccumulating();
    void stopAccumulating() { accumulating_ = false; }
    const scan::Scan &accumulated() const { return accum_; }

    // ---- 今の状態 ----
    geom::Vec2 position() const { return geom::Vec2(x_, y_); }
    float x() const { return x_; }
    float y() const { return y_; }
    float heading() const { return imuYaw_ - headingOffset_; }
    float pitch() const { return pitch_; }
    float imuYaw() const { return imuYaw_; }
    float travelled() const { return travelled_; }
    const CorrectionInfo &lastCorrection() const { return lastCorrection_; }

    // ---- 外から直す（点群も一緒に動かす）----
    void rotateHeading(float addDeg);
    void setHeading(float headingDeg) { rotateHeading(geom::wrap180(headingDeg - heading())); }
    void shift(const geom::Vec2 &delta);
    void setPosition(const geom::Vec2 &position) { shift(position - this->position()); }

    // LiDAR の点を世界座標に直す（持ち手・範囲外・床や壁の上を見た点は false）
    bool lidarToWorld(float robotAngleDeg, float rangeMm, scan::ScanPoint &out) const;

private:
    void applyCorrection(scan::Scan &revolution);

    float x_ = 0.0f;
    float y_ = 0.0f;
    float imuYaw_ = 0.0f;
    float headingOffset_ = 0.0f;
    float pitch_ = 0.0f;
    float travelled_ = 0.0f;

    CorrectionMode mode_ = CorrectionMode::None;
    rcj_maze::Direction travel_ = rcj_maze::NORTH;
    bool stationary_ = true;

    scan::Scan scans_[2];
    int currentIndex_ = 0;
    int lastIndex_ = 1;
    scan::Scan accum_;
    bool accumulating_ = false;
    uint32_t revolutions_ = 0;
    CorrectionInfo lastCorrection_;
};

} // namespace loc
