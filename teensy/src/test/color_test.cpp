// S9706 の確認（pio run -e color_test -t upload、シリアルモニタ 115200）
//
// 0.2 秒ごとに R G B（12bit）と、白を基準にした明るさ・青と赤の割合、判定した色を出す。
//   w : 今の値を白の基準にする（白いタイルの上で押す）
// 黒・青・赤・銀のタイルに置いて値を見て、Config.hpp の kBlackMaxBrightness などを決める。

#include <Arduino.h>

#include "../Config.hpp"
#include "../core/FloorColor.hpp"
#include "../drivers/ColorSensorS9706.hpp"

namespace
{
drivers::ColorSensorS9706 sensor;
color::Rgb white;
uint32_t sumR = 0, sumG = 0, sumB = 0;
int count = 0;
} // namespace

void setup()
{
    Serial.begin(115200);
    while (!Serial && millis() < 3000)
    {
    }
    sensor.begin();
    white.r = cfg::kDefaultWhiteR;
    white.g = cfg::kDefaultWhiteG;
    white.b = cfg::kDefaultWhiteB;
    Serial.println("color_test: w = set white reference");
}

void loop()
{
    if (sensor.update())
    {
        sumR += sensor.latest().r;
        sumG += sensor.latest().g;
        sumB += sensor.latest().b;
        count++;
    }
    static uint32_t lastPrint = 0;
    if (millis() - lastPrint < 200 || count == 0)
    {
        return;
    }
    lastPrint = millis();
    color::Rgb c;
    c.r = static_cast<uint16_t>(sumR / count);
    c.g = static_cast<uint16_t>(sumG / count);
    c.b = static_cast<uint16_t>(sumB / count);
    sumR = sumG = sumB = 0;
    count = 0;

    if (Serial.available() && Serial.read() == 'w')
    {
        white = c;
        Serial.printf("white reference = %u %u %u\n", white.r, white.g, white.b);
    }
    const float sum = static_cast<float>(c.r) + c.g + c.b;
    const float sumWhite = static_cast<float>(white.r) + white.g + white.b;
    const float brightness = sum / sumWhite;
    const float blueRatio = sum > 0 ? (c.b / sum) / (white.b / sumWhite) : 0.0f;
    const float redRatio = sum > 0 ? (c.r / sum) / (white.r / sumWhite) : 0.0f;
    Serial.printf("R=%4u G=%4u B=%4u  bright=%.2f blue=%.2f red=%.2f -> %s\n", c.r, c.g, c.b, brightness, blueRatio,
                  redRatio, color::name(color::classify(c, white)));
}
