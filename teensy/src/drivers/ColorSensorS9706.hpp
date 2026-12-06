#pragma once

// 浜松ホトニクス S9706（12bit デジタルカラーセンサー）。止まらずに読む。
//
//   1. Range を決め（HIGH = 高感度）、CK を LOW にして Gate を HIGH にすると積分が始まる
//   2. 積分時間がたったら Gate を LOW にする
//   3. CK を 36 回パルスさせて Dout から R, G, B（各 12bit, LSB から）を読む
//
// update() を呼ぶたびに、積分時間がたっていれば読み出して次の積分を始める（待たない）。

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
    void setLed(bool on);

private:
    void startIntegration();
    uint16_t shiftIn12();

    color::Rgb latest_;
    uint32_t integrationStartUs_ = 0;
    uint32_t samples_ = 0;
};

} // namespace drivers
