#pragma once

// BNO055（IMUPLUS モード: 加速度 + ジャイロ）
//   yaw   : 時計回り +。360 度で折り返さず、回った分だけ増え続ける
//   pitch : 機首上げ +（起動時の傾きを 0 とする）

#include <Arduino.h>

class Adafruit_BNO055;

namespace drivers
{

class Imu
{
public:
    // Wire1 → Wire の順に探す
    bool begin();
    // ジャイロのキャリブレーションが終わるまで待つ（その間は機体を動かさない）
    bool waitGyroCalibrated(uint32_t timeoutMs);
    // 今の傾きを 0 にする（平らな床の上で呼ぶ）
    void zeroTilt();
    // 値を読む（100 Hz で更新される）
    bool update();

    float yaw() const { return yaw_; }
    float pitch() const { return pitch_; }
    float roll() const { return roll_; }
    bool ready() const { return bno_ != nullptr; }

private:
    void readRaw(float &heading, float &axisY, float &axisZ);

    Adafruit_BNO055 *bno_ = nullptr;
    bool first_ = true;
    float lastHeading_ = 0.0f;
    float yaw_ = 0.0f;
    float pitch_ = 0.0f;
    float roll_ = 0.0f;
    float pitchZero_ = 0.0f;
    float rollZero_ = 0.0f;
};

} // namespace drivers
