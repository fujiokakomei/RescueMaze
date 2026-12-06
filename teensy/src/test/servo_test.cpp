// STS3020 の確認（pio run -e servo_test -t upload、シリアルモニタ 115200）
//
//   s            : ID 0〜20 を探す（ID を変えるのは servo_id）
//   b            : 4 つを速度制御モードにしてトルクオン（Config.hpp の kServoIds）
//   1〜4         : そのサーボ（右前, 右後, 左後, 左前）だけを「前進」の向きに 1 秒回す（向きの確認）
//   f / r        : 前進 / 後退を 2 秒（100 mm/s）。オドメトリの距離を表示
//   L / R        : 左 / 右に 2 秒旋回（60 deg/s）
//   p            : 今の位置（0〜4095）
//   x            : トルクを切る

#include <Arduino.h>

#include "../Config.hpp"
#include "../HardwareConfig.hpp"
#include "../drivers/DriveBase.hpp"
#include "../drivers/StsBus.hpp"

namespace
{
drivers::StsBus bus;
drivers::DriveBase base;

void scan()
{
    Serial.println("scan 0..20:");
    for (int id = 0; id <= 20; id++)
    {
        if (bus.ping(static_cast<uint8_t>(id)))
        {
            uint8_t mode = 0xFF;
            bus.read(static_cast<uint8_t>(id), sts::kRegMode, &mode, 1);
            uint8_t voltage = 0;
            bus.read(static_cast<uint8_t>(id), sts::kRegPresentVoltage, &voltage, 1);
            Serial.printf("  id=%d mode=%u voltage=%.1fV\n", id, mode, voltage / 10.0f);
        }
    }
    Serial.printf("timeouts=%lu\n", static_cast<unsigned long>(bus.timeouts()));
}

void runFor(float v, float w, uint32_t ms)
{
    float total = 0.0f;
    const uint32_t start = millis();
    while (millis() - start < ms)
    {
        base.command(v, w);
        float ds = 0.0f;
        if (base.readOdometry(ds))
        {
            total += ds;
        }
        delay(10);
    }
    base.stop();
    delay(200);
    float ds = 0.0f;
    if (base.readOdometry(ds))
    {
        total += ds;
    }
    Serial.printf("odometry forward = %.1f mm (expected about %.0f)\n", total, v * ms / 1000.0f);
}

void spinOne(int index)
{
    const uint8_t id = cfg::kServoIds[index];
    const int steps = static_cast<int>(100.0f / cfg::kMmPerServoStep) * cfg::kServoForwardSign[index];
    bus.writeWord(id, sts::kRegGoalSpeed, sts::encodeSigned(steps));
    delay(1000);
    bus.writeWord(id, sts::kRegGoalSpeed, 0);
    Serial.printf("servo[%d] id=%u: 前に進む向きに回った？（違えば kServoForwardSign[%d] の符号を逆に）\n", index, id,
                  index);
}

void printPositions()
{
    for (int i = 0; i < 4; i++)
    {
        uint8_t raw[2] = {};
        if (bus.read(cfg::kServoIds[i], sts::kRegPresentPosition, raw, 2))
        {
            Serial.printf("  servo[%d] id=%u pos=%u\n", i, cfg::kServoIds[i], raw[0] | (raw[1] << 8));
        }
        else
        {
            Serial.printf("  servo[%d] id=%u no reply\n", i, cfg::kServoIds[i]);
        }
    }
}

} // namespace

void setup()
{
    Serial.begin(115200);
    while (!Serial && millis() < 3000)
    {
    }
    bus.begin(hw::servoPort(), cfg::kServoBaud, cfg::kServoLink, cfg::kServoDirPin);
    Serial.println("servo_test: s / b / 1-4 / f / r / L / R / p / x");
}

void loop()
{
    if (!Serial.available())
    {
        return;
    }
    const String line = Serial.readStringUntil('\n');
    if (line.length() == 0)
    {
        return;
    }
    const char c = line[0];
    switch (c)
    {
    case 's': scan(); break;
    case 'b': Serial.printf("begin: %s\n", base.begin(bus) ? "all found" : "some missing"); break;
    case '1': case '2': case '3': case '4': spinOne(c - '1'); break;
    case 'f': runFor(100.0f, 0.0f, 2000); break;
    case 'r': runFor(-100.0f, 0.0f, 2000); break;
    case 'L': runFor(0.0f, -60.0f, 2000); break;
    case 'R': runFor(0.0f, 60.0f, 2000); break;
    case 'p': printPositions(); break;
    case 'x': base.release(); Serial.println("torque off"); break;
    default: break;
    }
}
