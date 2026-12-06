// レスキューキットのサーボとボタンの確認（pio run -e kits_test -t upload、シリアルモニタ 115200）
//
//   r / l : 右 / 左のキットを 1 つ落とす
//   スタートボタンを押すと "start" と表示し、LED を切り替える

#include <Arduino.h>

#include "../Config.hpp"
#include "../drivers/Buttons.hpp"
#include "../drivers/RescueKits.hpp"

namespace
{
drivers::RescueKits rightKits;
drivers::RescueKits leftKits;
bool led = false;

void waitPlain(void *, uint32_t ms)
{
    delay(ms);
}
} // namespace

void setup()
{
    Serial.begin(115200);
    while (!Serial && millis() < 3000)
    {
    }
    pinMode(cfg::kIndicatorLedPin, OUTPUT);
    pinMode(cfg::kStartButtonPin, INPUT_PULLUP);
    buttons::setupStartButtonInterrupt(cfg::kStartButtonPin);
    rightKits.begin(cfg::kRightKitServoPin, cfg::kRightKitIdleAngle, cfg::kRightKitDeployAngle, cfg::kKitsPerSide);
    leftKits.begin(cfg::kLeftKitServoPin, cfg::kLeftKitIdleAngle, cfg::kLeftKitDeployAngle, cfg::kKitsPerSide);
    Serial.println("kits_test: r / l = drop one kit, start button = toggle LED");
}

void loop()
{
    if (buttons::consumeStartButtonInterrupt())
    {
        led = !led;
        digitalWrite(cfg::kIndicatorLedPin, led ? HIGH : LOW);
        Serial.println("start");
    }
    if (Serial.available())
    {
        const char c = static_cast<char>(Serial.read());
        if (c == 'r')
        {
            rightKits.deploy(1, waitPlain, nullptr);
            Serial.printf("right remaining %d\n", rightKits.remaining());
        }
        else if (c == 'l')
        {
            leftKits.deploy(1, waitPlain, nullptr);
            Serial.printf("left remaining %d\n", leftKits.remaining());
        }
    }
}
