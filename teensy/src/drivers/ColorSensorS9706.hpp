#pragma once

// 浜松ホトニクス S9706（12bit デジタルカラーセンサー）。止まらずに読む。
//
//   1. Range を決め（HIGH = 高感度）、CK を LOW にして Gate を HIGH にすると積分が始まる
//   2. 積分時間がたったら Gate を LOW にする
//   3. CK を 36 回パルスさせて Dout から R, G, B（各 12bit, LSB から）を読む
//
// update() を呼ぶたびに、積分時間がたっていれば読み出して次の積分を始める（待たない）。
//
// 床は WS2812B（Config.hpp の kFloorLedPin, kFloorLedColors）で照らす。
// WS2812B に色を送る間（2 個で約 60 µs）は割り込みが止まるので、setLed() は走行中に何度も呼ばない。

#include <Adafruit_NeoPixel.h>
#include <Arduino.h>

#include "../core/FloorColor.hpp"

namespace drivers
{

class ColorSensorS9706
{
public:
    void begin();
    // 新しい値が読めたら true
    bool update();
    const color::Rgb &latest() const { return latest_; }
    uint32_t samples() const { return samples_; }
    // true: Config.hpp の kFloorLedColors の色で照らす、false: 消す
    void setLed(bool on);

private:
    void startIntegration();
    uint16_t shiftIn12();

    Adafruit_NeoPixel floorLeds_;
    color::Rgb latest_;
    uint32_t integrationStartUs_ = 0;
    uint32_t samples_ = 0;
};

} // namespace drivers
