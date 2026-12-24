#include "ColorSensorS9706.hpp"

#include "../Config.hpp"

namespace drivers
{

void ColorSensorS9706::begin()
{
    pinMode(cfg::kColorRangePin, OUTPUT);
    pinMode(cfg::kColorGatePin, OUTPUT);
    pinMode(cfg::kColorClockPin, OUTPUT);
    pinMode(cfg::kColorDataPin, INPUT);
    digitalWriteFast(cfg::kColorRangePin, cfg::kColorHighRange ? HIGH : LOW);
    digitalWriteFast(cfg::kColorGatePin, LOW);
    digitalWriteFast(cfg::kColorClockPin, LOW);
    if (cfg::kFloorLedPin >= 0)
    {
        floorLeds_.updateType(NEO_GRB + NEO_KHZ800); // WS2812B は G, R, B の順で送る
        floorLeds_.updateLength(cfg::kFloorLedCount);
        floorLeds_.setPin(static_cast<uint8_t>(cfg::kFloorLedPin));
        floorLeds_.begin();
    }
    setLed(true);
    delay(2);
    startIntegration();
}

void ColorSensorS9706::setLed(bool on)
{
    if (cfg::kFloorLedPin < 0)
    {
        return;
    }
    for (int i = 0; i < cfg::kFloorLedCount; i++)
    {
        const cfg::LedColor &c = cfg::kFloorLedColors[i];
        if (on)
        {
            floorLeds_.setPixelColor(i, c.r, c.g, c.b);
        }
        else
        {
            floorLeds_.setPixelColor(i, 0, 0, 0);
        }
    }
    floorLeds_.show();
}

void ColorSensorS9706::startIntegration()
{
    digitalWriteFast(cfg::kColorClockPin, LOW);
    digitalWriteFast(cfg::kColorGatePin, HIGH);
    integrationStartUs_ = micros();
}

uint16_t ColorSensorS9706::shiftIn12()
{
    uint16_t value = 0;
    for (int bit = 0; bit < 12; bit++)
    {
        digitalWriteFast(cfg::kColorClockPin, HIGH);
        delayMicroseconds(1);
        if (digitalReadFast(cfg::kColorDataPin))
        {
            value |= static_cast<uint16_t>(1u << bit);
        }
        digitalWriteFast(cfg::kColorClockPin, LOW);
        delayMicroseconds(1);
    }
    delayMicroseconds(3);
    return value;
}

bool ColorSensorS9706::update()
{
    if (micros() - integrationStartUs_ < cfg::kColorIntegrationUs)
    {
        return false;
    }
    digitalWriteFast(cfg::kColorGatePin, LOW);
    delayMicroseconds(4);
    latest_.r = shiftIn12();
    latest_.g = shiftIn12();
    latest_.b = shiftIn12();
    samples_++;
    delayMicroseconds(3);
    startIntegration();
    return true;
}

} // namespace drivers
