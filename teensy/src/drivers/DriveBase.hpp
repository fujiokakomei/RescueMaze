#pragma once

// 4 輪の駆動（STS3020 x4 を速度制御モードで使う）とオドメトリ

#include <Arduino.h>

#include "StsBus.hpp"

namespace drivers
{

class DriveBase
{
public:
    // サーボを探して、速度制御（ホイール）モード・トルクオンにする。全部見つかれば true
    bool begin(StsBus &bus);

    // 前進速度 [mm/s] と旋回の角速度 [deg/s]（時計回り = 右旋回が +）
    void command(float forwardMmS, float yawRateDps);
    // 左右の車輪の速度 [mm/s]
    void setWheelSpeeds(float leftMmS, float rightMmS);
    void stop() { setWheelSpeeds(0.0f, 0.0f); }
    // トルクを切る（手で動かせるようにする）
    void release();

    // 前回からの前進距離 [mm]（4 輪のうち真ん中 2 つの平均。滑った車輪を外す）。2 輪以上読めたら true
    bool readOdometry(float &forwardMm);

    bool servoFound(int index) const { return found_[index]; }
    int lastPosition(int index) const { return lastPosition_[index]; }

private:
    StsBus *bus_ = nullptr;
    bool found_[4] = {};
    bool havePosition_[4] = {};
    uint16_t lastPosition_[4] = {};
};

} // namespace drivers
