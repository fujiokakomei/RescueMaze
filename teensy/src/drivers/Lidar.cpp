#include "Lidar.hpp"

#include "../Config.hpp"
#include "../Debug.hpp"
#include "../core/Geometry.hpp"

namespace drivers
{

namespace
{
constexpr uint8_t kCommandStart = 0x60;
constexpr uint8_t kCommandStop = 0x65;
constexpr uint32_t kHealthyRevolutionMs = 500;
} // namespace

void Lidar::begin(HardwareSerialIMXRT &port, uint32_t baud, int motorEnablePin)
{
    port_ = &port;
    port.begin(baud);
    port.addMemoryForRead(rxBuffer_, sizeof(rxBuffer_));
    if (motorEnablePin >= 0)
    {
        pinMode(motorEnablePin, OUTPUT);
        digitalWrite(motorEnablePin, HIGH);
    }
    parser_.setIntensityMode(true);
    parser_.setDistanceShift(cfg::kLidarDistanceShift);
    parser_.setCallbacks(&Lidar::onSample, &Lidar::onRevolution, this);
}

void Lidar::setHandlers(SampleHandler sample, RevolutionHandler revolution, void *context)
{
    sampleHandler_ = sample;
    revolutionHandler_ = revolution;
    context_ = context;
}

void Lidar::sendCommand(uint8_t command)
{
    const uint8_t bytes[2] = {0xA5, command};
    port_->write(bytes, 2);
    port_->flush();
}

void Lidar::startScan()
{
    sendCommand(kCommandStop);
    delay(30);
    while (port_->available() > 0)
    {
        port_->read();
    }
    parser_.reset();
    sendCommand(kCommandStart);
    lastRevolutionMs_ = millis();
    revolutionPeriodMs_ = 0;
    DBG("LIDAR start scan");
}

void Lidar::stopScan()
{
    sendCommand(kCommandStop);
}

void Lidar::poll()
{
    // 1 回で読みすぎて制御が遅れないように上限を決める（230400bps ≒ 23 バイト/ms）
    int budget = 1024;
    while (budget-- > 0 && port_->available() > 0)
    {
        parser_.push(static_cast<uint8_t>(port_->read()));
    }
}

void Lidar::onSample(void *context, float angleDeg, float rangeMm, uint8_t intensity)
{
    (void)intensity;
    Lidar *self = static_cast<Lidar *>(context);
    if (rangeMm <= 0.0f || self->sampleHandler_ == nullptr)
    {
        return;
    }
    const float robotAngle = cfg::kLidarClockwise ? angleDeg + cfg::kLidarAngleOffsetDeg
                                                  : -angleDeg + cfg::kLidarAngleOffsetDeg;
    self->sampleHandler_(self->context_, geom::wrap360(robotAngle), rangeMm);
}

void Lidar::onRevolution(void *context)
{
    Lidar *self = static_cast<Lidar *>(context);
    const uint32_t now = millis();
    self->revolutionPeriodMs_ = now - self->lastRevolutionMs_;
    self->lastRevolutionMs_ = now;
    if (self->revolutionHandler_ != nullptr)
    {
        self->revolutionHandler_(self->context_);
    }
}

float Lidar::scanHz() const
{
    if (!healthy() || revolutionPeriodMs_ == 0)
    {
        return 0.0f;
    }
    return 1000.0f / revolutionPeriodMs_;
}

bool Lidar::healthy() const
{
    return millis() - lastRevolutionMs_ < kHealthyRevolutionMs && parser_.revolutions() > 0;
}

} // namespace drivers
