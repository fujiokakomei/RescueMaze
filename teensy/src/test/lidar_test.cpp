// YDLIDAR T-mini Plus の確認（pio run -e lidar_test -t upload、シリアルモニタ 115200）
//
// 1 秒ごとに: 周波数（測った値 / LiDAR の設定値。Config.hpp の kLidarScanHz）、パケット数、チェックサムエラー、前・右・後・左の距離（±5 度の中央値）、
//             近い点（< 100 mm）の角度の範囲（持ち手の映り込み → Config.hpp の kLidarIgnoreWindows）
//   d : 1 周分の点（角度 距離）をそのまま出す（表計算ソフトで図にして、0 度が前か・時計回りかを確かめる）
//
// 角度は Config.hpp の kLidarAngleOffsetDeg / kLidarClockwise で直したあとの「機体の前が 0 度・時計回り」。
// 機体の前に箱を置いて「前」の距離が変わるか、右に置いて「右」が変わるかを見る。

#include <Arduino.h>
#include <algorithm>

#include "../Config.hpp"
#include "../HardwareConfig.hpp"
#include "../drivers/Lidar.hpp"

namespace
{
drivers::Lidar lidarDevice;

constexpr int kMaxPoints = 1200;
struct Sample
{
    float angle;
    float range;
};
Sample current[kMaxPoints];
int currentCount = 0;
Sample last[kMaxPoints];
int lastCount = 0;
bool dumpRequested = false;

void onSample(void *, float angle, float range)
{
    if (currentCount < kMaxPoints)
    {
        current[currentCount++] = {angle, range};
    }
}

void onRevolution(void *)
{
    memcpy(last, current, sizeof(Sample) * currentCount);
    lastCount = currentCount;
    currentCount = 0;
    if (dumpRequested)
    {
        dumpRequested = false;
        Serial.printf("---- dump %d points (angle_deg range_mm) ----\n", lastCount);
        for (int i = 0; i < lastCount; i++)
        {
            Serial.printf("%.2f %.0f\n", last[i].angle, last[i].range);
        }
        Serial.println("---- end ----");
    }
}

float sectorMedian(float center, float half)
{
    float values[64];
    int n = 0;
    for (int i = 0; i < lastCount && n < 64; i++)
    {
        float d = last[i].angle - center;
        while (d > 180.0f) d -= 360.0f;
        while (d < -180.0f) d += 360.0f;
        if (d >= -half && d <= half && last[i].range > 0.0f)
        {
            values[n++] = last[i].range;
        }
    }
    if (n == 0)
    {
        return -1.0f;
    }
    std::sort(values, values + n);
    return values[n / 2];
}

} // namespace

void setup()
{
    Serial.begin(115200);
    while (!Serial && millis() < 3000)
    {
    }
    lidarDevice.begin(hw::lidarPort(), cfg::kLidarBaud, cfg::kLidarMotorEnablePin);
    lidarDevice.setHandlers(onSample, onRevolution, nullptr);
    lidarDevice.startScan();
    Serial.println("lidar_test: d = dump one revolution");
}

void loop()
{
    lidarDevice.poll();
    if (Serial.available())
    {
        const char c = static_cast<char>(Serial.read());
        if (c == 'd')
        {
            dumpRequested = true;
        }
    }

    static uint32_t lastPrint = 0;
    if (millis() - lastPrint < 1000 || dumpRequested)
    {
        return;
    }
    lastPrint = millis();
    Serial.printf("%.1f Hz (set %.1f), packets=%lu, checksum errors=%lu, points/rev=%d | front=%.0f right=%.0f back=%.0f left=%.0f\n",
                  lidarDevice.scanHz(), lidarDevice.configuredScanHz(),
                  static_cast<unsigned long>(lidarDevice.packets()),
                  static_cast<unsigned long>(lidarDevice.checksumErrors()), lastCount, sectorMedian(0.0f, 5.0f),
                  sectorMedian(90.0f, 5.0f), sectorMedian(180.0f, 5.0f), sectorMedian(270.0f, 5.0f));
    // 近い点（持ち手など）の角度
    Serial.print("  near (<100mm) at deg:");
    int printed = 0;
    for (int i = 0; i < lastCount && printed < 40; i++)
    {
        if (last[i].range > 0.0f && last[i].range < 100.0f)
        {
            Serial.printf(" %.0f(%.0f)", last[i].angle, last[i].range);
            printed++;
        }
    }
    Serial.println();
}
