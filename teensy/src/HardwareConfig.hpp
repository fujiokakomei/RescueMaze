#pragma once

// どのシリアルポートに何をつないでいるか（Arduino に依存するので Config.hpp とは分ける）

#include <Arduino.h>

namespace hw
{

// STS3020 x4（SCS/STS 用インターフェース回路 + MAX3485。TX1 = pin 1 → TXD, RX1 = pin 0 ← RXD。Config.hpp の kServoLink）
inline HardwareSerialIMXRT &servoPort() { return Serial7; }
// YDLIDAR T-mini Plus（Serial5: RX5 = 21, TX5 = 20）
inline HardwareSerialIMXRT &lidarPort() { return Serial5; }
// UnitV（右: RX3 = 15, TX3 = 14 / 左: RX5 = 21, TX5 = 20）
inline HardwareSerialIMXRT &rightCameraPort() { return Serial2; }
inline HardwareSerialIMXRT &leftCameraPort() { return Serial8; }
constexpr uint32_t kCameraBaud = 115200;

} // namespace hw
