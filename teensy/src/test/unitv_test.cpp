// UnitV との通信の確認（pio run -e unitv_test -t upload、シリアルモニタ 115200）
//
//   r mode a  : 右の UnitV に "mode a" を送る（l で左）。mode a / t / b / c
// UnitV からの返事（"found"、"0" "1" "2" "-1"）と状態行（S ...）を表示する。

#include <Arduino.h>

#include "../HardwareConfig.hpp"
#include "../drivers/UnitVLink.hpp"

namespace
{
unitv::UnitVLink rightCamera(hw::rightCameraPort(), "right");
unitv::UnitVLink leftCamera(hw::leftCameraPort(), "left");
} // namespace

void setup()
{
    Serial.begin(115200);
    while (!Serial && millis() < 3000)
    {
    }
    rightCamera.begin(hw::kCameraBaud);
    leftCamera.begin(hw::kCameraBaud);
    Serial.println("unitv_test: 'r mode a' / 'l mode b' ...");
}

void loop()
{
    while (rightCamera.hasLine())
    {
        Serial.printf("right -> \"%s\"\n", rightCamera.takeLine().c_str());
    }
    while (leftCamera.hasLine())
    {
        Serial.printf("left  -> \"%s\"\n", leftCamera.takeLine().c_str());
    }
    if (Serial.available())
    {
        String line = Serial.readStringUntil('\n');
        line.trim();
        if (line.length() > 2 && (line[0] == 'r' || line[0] == 'l'))
        {
            const String command = line.substring(2);
            (line[0] == 'r' ? rightCamera : leftCamera).send(command.c_str());
        }
    }
}
