#pragma once

// YDLIDAR T-mini Pro（UART 230400bps）。受信したバイトを YdlidarParser に渡し、
// 点の角度を「機体の前が 0 度・時計回り」に直して渡す。

#include <Arduino.h>

#include "../core/YdlidarParser.hpp"

namespace drivers
{

class Lidar
{
public:
    // robotAngleDeg: 機体の前が 0 度・時計回り
    using SampleHandler = void (*)(void *context, float robotAngleDeg, float rangeMm);
    using RevolutionHandler = void (*)(void *context);

    void begin(HardwareSerialIMXRT &port, uint32_t baud, int motorEnablePin);
    void setHandlers(SampleHandler sample, RevolutionHandler revolution, void *context);
    void startScan();
    void stopScan();
    // 届いたバイトを読む（こまめに呼ぶ）
    void poll();

    // 1 周の周波数（直近）。止まっていれば 0
    float scanHz() const;
    uint32_t revolutions() const { return parser_.revolutions(); }
    uint32_t checksumErrors() const { return parser_.checksumErrors(); }
    uint32_t packets() const { return parser_.packets(); }
    bool healthy() const;

private:
    static void onSample(void *context, float angleDeg, float rangeMm, uint8_t intensity);
    static void onRevolution(void *context);
    void sendCommand(uint8_t command);

    HardwareSerialIMXRT *port_ = nullptr;
    lidar::YdlidarParser parser_;
    SampleHandler sampleHandler_ = nullptr;
    RevolutionHandler revolutionHandler_ = nullptr;
    void *context_ = nullptr;
    uint32_t lastRevolutionMs_ = 0;
    uint32_t revolutionPeriodMs_ = 0;
    uint8_t rxBuffer_[4096];
};

} // namespace drivers
