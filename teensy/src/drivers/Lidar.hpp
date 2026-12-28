#pragma once

// YDLIDAR T-mini Plus（UART 230400bps）。受信したバイトを YdlidarParser に渡し、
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
    // 止めて、スキャン周波数を cfg::kLidarScanHz に合わせてから、スキャンを始める
    void startScan();
    void stopScan();
    // 届いたバイトを読む（こまめに呼ぶ）
    void poll();

    // 1 周の周波数（直近）。止まっていれば 0
    float scanHz() const;
    // LiDAR が答えた周波数の設定値。答えがなければ 0
    float configuredScanHz() const { return configuredCentiHz_ / 100.0f; }
    uint32_t revolutions() const { return parser_.revolutions(); }
    uint32_t checksumErrors() const { return parser_.checksumErrors(); }
    uint32_t packets() const { return parser_.packets(); }
    bool healthy() const;

private:
    static void onSample(void *context, float angleDeg, float rangeMm, uint8_t intensity);
    static void onRevolution(void *context);
    void sendCommand(uint8_t command);
    void discardInput();
    // 周波数のコマンドを送り、返ってきた設定値を configuredCentiHz_ に入れる
    bool requestFrequency(uint8_t command);
    bool applyScanFrequency();

    HardwareSerialIMXRT *port_ = nullptr;
    lidar::YdlidarParser parser_;
    SampleHandler sampleHandler_ = nullptr;
    RevolutionHandler revolutionHandler_ = nullptr;
    void *context_ = nullptr;
    uint32_t lastRevolutionMs_ = 0;
    uint32_t revolutionPeriodMs_ = 0;
    int configuredCentiHz_ = 0;
    uint8_t rxBuffer_[4096];
};

} // namespace drivers
