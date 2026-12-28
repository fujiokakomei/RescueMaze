// RCJ Rescue Maze — Eltanin（STS3020 + YDLIDAR T-mini Plus 版）
//
// 処理の中身は app/Mission（競技の進め方）と app/Robot（センサー・モーター・動き）にある。

#include <Arduino.h>

#include "Debug.hpp"
#include "app/Mission.hpp"
#include "app/Robot.hpp"

namespace
{
app::Robot robot;
app::Mission mission(robot);
} // namespace

void setup()
{
    Serial.begin(115200);
    const uint32_t start = millis();
    while (!Serial && millis() - start < 1500)
    {
        // USB シリアルを開くのを少しだけ待つ（つながっていなくても進む）
    }
    DBG("RescueMaze firmware boot");
    mission.begin();
}

void loop()
{
    mission.loop();
}
