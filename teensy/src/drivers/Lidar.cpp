#include "Lidar.hpp"

#include "../Config.hpp"
#include "../Debug.hpp"
#include "../core/Geometry.hpp"
#include "../core/YdlidarCommand.hpp"

namespace drivers
{

namespace
{
constexpr uint32_t kHealthyRevolutionMs = 500;
constexpr uint32_t kReplyTimeoutMs = 200;
constexpr int kFrequencyQueryTries = 3;
constexpr int kFrequencyMaxSteps = 40; // 6 → 12 Hz でも 0.1 Hz の端数を入れて 20 回以内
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

void Lidar::discardInput()
{
    // 停止を送ったあとも残りの点が届くので、20 ms 途切れるまで読み捨てる
    const uint32_t start = millis();
    uint32_t last = start;
    while (millis() - last < 20 && millis() - start < 300)
    {
        if (port_->available() > 0)
        {
            port_->read();
            last = millis();
        }
    }
}

bool Lidar::requestFrequency(uint8_t command)
{
    while (port_->available() > 0)
    {
        port_->read();
    }
    lidar::FrequencyReplyParser reply;
    sendCommand(command);
    const uint32_t start = millis();
    while (millis() - start < kReplyTimeoutMs)
    {
        if (port_->available() > 0 && reply.push(static_cast<uint8_t>(port_->read())))
        {
            configuredCentiHz_ = reply.centiHz();
            return true;
        }
    }
    return false;
}

bool Lidar::applyScanFrequency()
{
    configuredCentiHz_ = 0;
    bool answered = false;
    for (int i = 0; i < kFrequencyQueryTries && !answered; i++)
    {
        answered = requestFrequency(lidar::kCommandFrequencyGet);
    }
    if (!answered)
    {
        return false;
    }
    // コマンドは「今より +1 / +0.1 / -0.1 / -1 Hz」しかないので、返ってきた値を見ながら近づける
    const int target = static_cast<int>(lroundf(cfg::kLidarScanHz * 10.0f)) * 10;
    for (int i = 0; i < kFrequencyMaxSteps; i++)
    {
        const uint8_t command = lidar::nextFrequencyCommand(configuredCentiHz_, target);
        if (command == 0)
        {
            return true;
        }
        const int before = configuredCentiHz_;
        // 返事を取りこぼしたときは、変わったかどうか分からないので読み直す
        if (!requestFrequency(command) && !requestFrequency(lidar::kCommandFrequencyGet))
        {
            return false;
        }
        if (configuredCentiHz_ == before)
        {
            DBG("LIDAR frequency did not change (command 0x%02X)", command);
        }
    }
    return lidar::nextFrequencyCommand(configuredCentiHz_, target) == 0;
}

void Lidar::startScan()
{
    sendCommand(lidar::kCommandStop);
    delay(30);
    discardInput();
    // 設定できなくても、LiDAR の今の周波数のままスキャンする
    if (applyScanFrequency())
    {
        DBG("LIDAR scan frequency set to %.1f Hz", configuredScanHz());
    }
    else
    {
        DBG("WARN LIDAR scan frequency not set (wanted %.1f Hz, lidar says %.1f Hz)", cfg::kLidarScanHz,
            configuredScanHz());
    }
    parser_.reset();
    sendCommand(lidar::kCommandStart);
    lastRevolutionMs_ = millis();
    revolutionPeriodMs_ = 0;
    DBG("LIDAR start scan");
}

void Lidar::stopScan()
{
    sendCommand(lidar::kCommandStop);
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
