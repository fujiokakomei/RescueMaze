// BNO055 の確認（pio run -e imu_test -t upload、シリアルモニタ 115200）
//
// yaw（時計回り +、連続）・pitch（機首上げ +）・roll を 0.1 秒ごとに出す。
//   ロボットを右に回して yaw が増えるか、前を持ち上げて pitch が + になるかを見る。
//   違えば Config.hpp の kImuPitchFromRollAxis / kImuNoseUpSign を直す。
//   z : 今の傾きを 0 にする

#include <Arduino.h>

#include "../drivers/Imu.hpp"

namespace
{
drivers::Imu imu;
}

void setup()
{
    Serial.begin(115200);
    while (!Serial && millis() < 3000)
    {
    }
    if (!imu.begin())
    {
        Serial.println("BNO055 not found");
    }
    imu.waitGyroCalibrated(3000);
    imu.zeroTilt();
    Serial.println("imu_test: z = zero tilt");
}

void loop()
{
    if (Serial.available() && Serial.read() == 'z')
    {
        imu.zeroTilt();
    }
    static uint32_t last = 0;
    if (millis() - last < 100)
    {
        return;
    }
    last = millis();
    imu.update();
    Serial.printf("yaw=%8.2f pitch=%6.2f roll=%6.2f\n", imu.yaw(), imu.pitch(), imu.roll());
}
