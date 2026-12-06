#include "Imu.hpp"

#include <Adafruit_BNO055.h>
#include <Adafruit_Sensor.h>
#include <Wire.h>

#include "../Config.hpp"
#include "../Debug.hpp"
#include "../core/Geometry.hpp"

namespace drivers
{

namespace
{
Adafruit_BNO055 bnoOnWire1(55, 0x28, &Wire1);
Adafruit_BNO055 bnoOnWire(55, 0x28, &Wire);
} // namespace

bool Imu::begin()
{
    Wire1.begin();
    Wire1.setClock(400000);
    Wire.begin();
    if (bnoOnWire1.begin(OPERATION_MODE_IMUPLUS))
    {
        bno_ = &bnoOnWire1;
    }
    else if (bnoOnWire.begin(OPERATION_MODE_IMUPLUS))
    {
        bno_ = &bnoOnWire;
    }
    else
    {
        DBG("ERROR IMU BNO055 not found on Wire1 nor Wire");
        return false;
    }
    bno_->setExtCrystalUse(true);
    delay(50);
    DBG("IMU BNO055 ok on %s", bno_ == &bnoOnWire1 ? "Wire1" : "Wire");
    first_ = true;
    return true;
}

bool Imu::waitGyroCalibrated(uint32_t timeoutMs)
{
    if (bno_ == nullptr)
    {
        return false;
    }
    const uint32_t start = millis();
    while (millis() - start < timeoutMs)
    {
        uint8_t sys = 0;
        uint8_t gyro = 0;
        uint8_t accel = 0;
        uint8_t mag = 0;
        bno_->getCalibration(&sys, &gyro, &accel, &mag);
        if (gyro == 3)
        {
            DBG("IMU gyro calibrated (%lu ms)", millis() - start);
            return true;
        }
        DBG_EVERY(1000, "IMU waiting gyro calibration... gyro=%u accel=%u", gyro, accel);
        delay(20);
    }
    return false;
}

void Imu::readRaw(float &heading, float &axisY, float &axisZ)
{
    const imu::Vector<3> euler = bno_->getVector(Adafruit_BNO055::VECTOR_EULER);
    heading = static_cast<float>(euler.x());
    axisY = static_cast<float>(euler.y());
    axisZ = static_cast<float>(euler.z());
}

void Imu::zeroTilt()
{
    if (bno_ == nullptr)
    {
        return;
    }
    float heading = 0.0f;
    float axisY = 0.0f;
    float axisZ = 0.0f;
    readRaw(heading, axisY, axisZ);
    pitchZero_ = cfg::kImuPitchFromRollAxis ? axisY : axisZ;
    rollZero_ = cfg::kImuPitchFromRollAxis ? axisZ : axisY;
}

bool Imu::update()
{
    if (bno_ == nullptr)
    {
        return false;
    }
    float heading = 0.0f;
    float axisY = 0.0f;
    float axisZ = 0.0f;
    readRaw(heading, axisY, axisZ);

    if (first_)
    {
        first_ = false;
        lastHeading_ = heading;
        yaw_ = heading;
    }
    yaw_ += geom::wrap180(heading - lastHeading_);
    lastHeading_ = heading;

    const float pitchAxis = cfg::kImuPitchFromRollAxis ? axisY : axisZ;
    const float rollAxis = cfg::kImuPitchFromRollAxis ? axisZ : axisY;
    pitch_ = geom::wrap180(pitchAxis - pitchZero_) * cfg::kImuNoseUpSign;
    roll_ = geom::wrap180(rollAxis - rollZero_);
    return true;
}

} // namespace drivers
