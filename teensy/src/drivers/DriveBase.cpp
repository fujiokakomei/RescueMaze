#include "DriveBase.hpp"

#include <algorithm>

#include "../Config.hpp"
#include "../Debug.hpp"
#include "../core/Geometry.hpp"

namespace drivers
{

bool DriveBase::begin(StsBus &bus)
{
    bus_ = &bus;
    bool all = true;
    for (int i = 0; i < 4; i++)
    {
        const uint8_t id = cfg::kServoIds[i];
        found_[i] = bus.ping(id);
        if (!found_[i])
        {
            DBG("ERROR SERVO id=%u not found", id);
            all = false;
            continue;
        }
        // 速度制御モード（EEPROM なので、違うときだけ書き込む）
        uint8_t mode = 0xFF;
        if (!bus.read(id, sts::kRegMode, &mode, 1) || mode != 1)
        {
            bus.writeByte(id, sts::kRegLock, 0);
            bus.writeByte(id, sts::kRegMode, 1);
            bus.writeByte(id, sts::kRegLock, 1);
            DBG("SERVO id=%u mode %u -> 1 (wheel)", id, mode);
        }
        bus.writeByte(id, sts::kRegAcceleration, cfg::kServoAcceleration);
        bus.writeWord(id, sts::kRegGoalSpeed, 0);
        bus.writeByte(id, sts::kRegTorqueEnable, 1);
        uint8_t voltage = 0;
        bus.read(id, sts::kRegPresentVoltage, &voltage, 1);
        DBG("SERVO id=%u ok (%.1f V)", id, voltage / 10.0f);
    }
    for (int i = 0; i < 4; i++)
    {
        havePosition_[i] = false;
    }
    return all;
}

void DriveBase::command(float forwardMmS, float yawRateDps)
{
    // 時計回り（右旋回）は左の車輪を速くする
    const float half = yawRateDps * geom::kDegToRad * cfg::kEffectiveTrackWidthMm * 0.5f;
    setWheelSpeeds(forwardMmS + half, forwardMmS - half);
}

void DriveBase::setWheelSpeeds(float leftMmS, float rightMmS)
{
    if (bus_ == nullptr)
    {
        return;
    }
    float left = leftMmS / cfg::kMmPerServoStep;
    float right = rightMmS / cfg::kMmPerServoStep;
    // 上限を超えるときは左右の比を保ったまま小さくする（曲がり方を変えない）
    const float largest = std::max(geom::absf(left), geom::absf(right));
    if (largest > cfg::kServoMaxSpeedSteps)
    {
        const float k = cfg::kServoMaxSpeedSteps / largest;
        left *= k;
        right *= k;
    }

    uint8_t ids[4];
    uint8_t data[8];
    for (int i = 0; i < 4; i++)
    {
        const float side = i < 2 ? right : left; // 0, 1: 右 / 2, 3: 左
        const int steps = static_cast<int>(lroundf(side * cfg::kServoForwardSign[i]));
        const uint16_t raw = sts::encodeSigned(steps);
        ids[i] = cfg::kServoIds[i];
        data[2 * i] = static_cast<uint8_t>(raw & 0xFF);
        data[2 * i + 1] = static_cast<uint8_t>(raw >> 8);
    }
    bus_->syncWrite(sts::kRegGoalSpeed, 2, ids, data, 4);
}

void DriveBase::release()
{
    stop();
    for (int i = 0; i < 4; i++)
    {
        bus_->writeByte(cfg::kServoIds[i], sts::kRegTorqueEnable, 0);
    }
}

bool DriveBase::readOdometry(float &forwardMm)
{
    float deltas[4];
    int count = 0;
    for (int i = 0; i < 4; i++)
    {
        if (!found_[i])
        {
            continue;
        }
        uint8_t buffer[4];
        if (!bus_->read(cfg::kServoIds[i], sts::kRegPresentPosition, buffer, 4))
        {
            continue;
        }
        const uint16_t position = static_cast<uint16_t>((buffer[0] | (buffer[1] << 8)) & 0x0FFF);
        if (havePosition_[i])
        {
            int delta = static_cast<int>(position) - static_cast<int>(lastPosition_[i]);
            if (delta > cfg::kServoStepsPerRev / 2)
            {
                delta -= cfg::kServoStepsPerRev;
            }
            else if (delta < -cfg::kServoStepsPerRev / 2)
            {
                delta += cfg::kServoStepsPerRev;
            }
            deltas[count++] = delta * cfg::kMmPerServoStep * cfg::kServoForwardSign[i];
        }
        lastPosition_[i] = position;
        havePosition_[i] = true;
    }

    if (count == 0)
    {
        forwardMm = 0.0f;
        return false;
    }
    std::sort(deltas, deltas + count);
    if (count == 4)
    {
        forwardMm = (deltas[1] + deltas[2]) * 0.5f;
    }
    else if (count == 3)
    {
        forwardMm = deltas[1];
    }
    else
    {
        forwardMm = count == 2 ? (deltas[0] + deltas[1]) * 0.5f : deltas[0];
    }
    return count >= 2;
}

} // namespace drivers
