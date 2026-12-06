#include "RescueKits.hpp"

namespace drivers
{

namespace
{
constexpr uint32_t kDeployHoldMs = 500; // 投下の角度で待つ
constexpr uint32_t kReturnWaitMs = 500; // 普段の角度に戻るまで待つ
} // namespace

void RescueKits::begin(int servoPin, int idleAngle, int deployAngle, int kits)
{
    idleAngle_ = idleAngle;
    deployAngle_ = deployAngle;
    remaining_ = kits;
    servo_.attach(servoPin);
    servo_.write(idleAngle_);
}

void RescueKits::deploy(int number, void (*wait)(void *context, uint32_t ms), void *context)
{
    for (int i = 0; i < number && remaining_ > 0; i++)
    {
        servo_.write(deployAngle_);
        wait(context, kDeployHoldMs);
        servo_.write(idleAngle_);
        wait(context, kReturnWaitMs);
        remaining_--;
    }
}

} // namespace drivers
