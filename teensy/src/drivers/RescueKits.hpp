#pragma once

// レスキューキットの投下機構（サーボ 1 つで 1 個ずつ落とす）

#include <Arduino.h>
#include <Servo.h>

namespace drivers
{

class RescueKits
{
public:
    void begin(int servoPin, int idleAngle, int deployAngle, int kits);
    // number 個落とす。待っている間も wait() を呼ぶ（LiDAR の受信を止めないため）
    void deploy(int number, void (*wait)(void *context, uint32_t ms), void *context);
    int remaining() const { return remaining_; }

private:
    Servo servo_;
    int idleAngle_ = 0;
    int deployAngle_ = 0;
    int remaining_ = 0;
};

} // namespace drivers
