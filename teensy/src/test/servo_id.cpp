// STS3020 の ID を書き換える（pio run -e servo_id -t upload、シリアルモニタ 115200）
//
// サーボを 1 つだけつないで、つける場所の番号を送る:
//   1 : 右前（ID は Config.hpp の kServoIds[0]）
//   2 : 右後（kServoIds[1]）
//   3 : 左後（kServoIds[2]）
//   4 : 左前（kServoIds[3]）
// つながっているサーボを探して ID を書き換え、書けたかを確かめる。
// 通信速度が kServoBaud（1 Mbps）と違うサーボも探して、kServoBaud に直す。
//
//   s            : 今の通信速度（kServoBaud）で ID 0〜253 を探す
//   S            : すべての通信速度で探す
//   i <旧> <新>  : ID を数字で指定して変える
//
// ID と通信速度はサーボの中（EEPROM）に残る。電源を入れ直してから s で確かめるとよい。

#include <Arduino.h>

#include "../Config.hpp"
#include "../HardwareConfig.hpp"
#include "../drivers/StsBus.hpp"

namespace
{
drivers::StsBus bus;

// 通信速度のレジスタ（sts::kRegBaudRate）の値の順
constexpr uint32_t kBaudRates[] = {1000000, 500000, 250000, 128000, 115200, 76800, 57600, 38400};
constexpr int kBaudCount = sizeof(kBaudRates) / sizeof(kBaudRates[0]);
constexpr int kMaxId = 253; // 254 は全員あて
const char *const kPositionNames[4] = {"右前", "右後", "左後", "左前"};

struct FoundServo
{
    uint32_t baud;
    uint8_t id;
};

uint32_t currentBaud = 0;

void openPort(uint32_t baud)
{
    if (baud == currentBaud)
    {
        return;
    }
    bus.begin(hw::servoPort(), baud, cfg::kServoLink, cfg::kServoDirPin);
    currentBaud = baud;
    delay(5);
}

int baudRegisterValue(uint32_t baud)
{
    for (int i = 0; i < kBaudCount; i++)
    {
        if (kBaudRates[i] == baud)
        {
            return i;
        }
    }
    return -1;
}

const char *positionName(uint8_t id)
{
    for (int i = 0; i < 4; i++)
    {
        if (cfg::kServoIds[i] == id)
        {
            return kPositionNames[i];
        }
    }
    return "使わない ID";
}

// サーボを探して out に入れ、見つかった数を返す（max を超えた分は数だけ）。
// allBauds なら全部の通信速度で探す。終わったら kServoBaud に戻す。
int findServos(FoundServo *out, int max, bool allBauds)
{
    int count = 0;
    for (int b = 0; b < kBaudCount; b++)
    {
        const uint32_t baud = kBaudRates[b];
        if (!allBauds && baud != cfg::kServoBaud)
        {
            continue;
        }
        if (allBauds)
        {
            Serial.printf("  %lu bps ...\n", static_cast<unsigned long>(baud));
        }
        openPort(baud);
        for (int id = 0; id <= kMaxId; id++)
        {
            if (!bus.ping(static_cast<uint8_t>(id)))
            {
                continue;
            }
            if (count < max)
            {
                out[count] = {baud, static_cast<uint8_t>(id)};
            }
            count++;
        }
    }
    openPort(cfg::kServoBaud);
    return count;
}

// 今の通信速度で、ID のサーボの状態を表示する
void printServo(uint8_t id)
{
    uint8_t mode = 0xFF;
    uint8_t voltage = 0;
    uint8_t temperature = 0;
    bus.read(id, sts::kRegMode, &mode, 1);
    bus.read(id, sts::kRegPresentVoltage, &voltage, 1);
    bus.read(id, sts::kRegPresentTemperature, &temperature, 1);
    Serial.printf("    ID %u（%s） mode=%u 電圧 %.1f V 温度 %u 度\n", id, positionName(id), mode, voltage / 10.0f,
                  temperature);
}

void printFound(const FoundServo *found, int count, int max)
{
    for (int i = 0; i < count && i < max; i++)
    {
        if (found[i].baud == cfg::kServoBaud)
        {
            printServo(found[i].id);
        }
        else
        {
            Serial.printf("    ID %u（%s） 通信速度 %lu bps\n", found[i].id, positionName(found[i].id),
                          static_cast<unsigned long>(found[i].baud));
        }
    }
    if (count > max)
    {
        Serial.printf("    ほかに %d 個\n", count - max);
    }
}

void scan(bool allBauds)
{
    constexpr int kMax = 16;
    FoundServo found[kMax];
    Serial.println(allBauds ? "すべての通信速度で探す:" : "探す:");
    const int count = findServos(found, kMax, allBauds);
    if (count == 0)
    {
        Serial.println(allBauds ? "  見つからない。配線（TX1 → TXD, RX1 ← RXD, GND）とサーボの電源を確かめる"
                                : "  見つからない（S で、ほかの通信速度でも探す）");
        return;
    }
    Serial.printf("  %d 個:\n", count);
    printFound(found, count, kMax);
}

// サーボの通信速度を fromBaud から toBaud に変える
bool changeBaud(uint8_t id, uint32_t fromBaud, uint32_t toBaud)
{
    const int value = baudRegisterValue(toBaud);
    if (value < 0)
    {
        return false;
    }
    openPort(fromBaud);
    bus.writeByte(id, sts::kRegLock, 0);
    bus.writeByte(id, sts::kRegBaudRate, static_cast<uint8_t>(value)); // 書いたとたんに速度が変わる
    delay(20);
    openPort(toBaud);
    if (bus.ping(id))
    {
        bus.writeByte(id, sts::kRegLock, 1);
        return true;
    }
    // 変わっていなければ、元の速度で書き込み禁止に戻す
    openPort(fromBaud);
    bus.writeByte(id, sts::kRegLock, 1);
    openPort(toBaud);
    return false;
}

// 今の通信速度で ID を from から to に変え、書けたかを確かめる
bool changeId(uint8_t from, uint8_t to)
{
    bus.writeByte(from, sts::kRegLock, 0);
    bus.writeByte(from, sts::kRegId, to); // 応答は新しい ID で返ってくることがあるので、結果は見ない
    delay(20);
    bus.writeByte(to, sts::kRegLock, 1);
    delay(20);
    uint8_t readBack = 0xFF;
    return bus.ping(to) && bus.read(to, sts::kRegId, &readBack, 1) && readBack == to && !bus.ping(from);
}

// つながっている 1 つのサーボを、場所 position（0〜3）の ID にする
void assign(int position)
{
    const uint8_t target = cfg::kServoIds[position];
    Serial.printf("%d（%s）: ID %u にする\n", position + 1, kPositionNames[position], target);

    constexpr int kMax = 4;
    FoundServo found[kMax];
    int count = findServos(found, kMax, false);
    if (count == 0)
    {
        Serial.printf("  %lu bps で見つからないので、ほかの通信速度でも探す\n",
                      static_cast<unsigned long>(cfg::kServoBaud));
        count = findServos(found, kMax, true);
    }
    if (count == 0)
    {
        Serial.println("  サーボが見つからない。配線（TX1 → TXD, RX1 ← RXD, GND）とサーボの電源を確かめる");
        return;
    }
    if (count > 1)
    {
        Serial.printf("  %d 個つながっている。書き換えるサーボを 1 つだけつないで、もう一度送る\n", count);
        printFound(found, count, kMax);
        return;
    }

    const FoundServo servo = found[0];
    if (servo.baud != cfg::kServoBaud)
    {
        Serial.printf("  ID %u が %lu bps だったので、%lu bps に直す\n", servo.id,
                      static_cast<unsigned long>(servo.baud), static_cast<unsigned long>(cfg::kServoBaud));
        if (!changeBaud(servo.id, servo.baud, cfg::kServoBaud))
        {
            Serial.println("  通信速度を変えられなかった。もう一度送る");
            return;
        }
    }

    openPort(cfg::kServoBaud);
    if (servo.id == target)
    {
        Serial.printf("  もう ID %u になっている\n", target);
    }
    else if (changeId(servo.id, target))
    {
        Serial.printf("  ID %u → %u にした\n", servo.id, target);
    }
    else
    {
        Serial.println("  書き換えられなかった。s で今の ID を見て、もう一度送る");
        return;
    }
    printServo(target);
    if (position < 3)
    {
        Serial.printf("次: %s のサーボだけをつないで %d を送る\n", kPositionNames[position + 1], position + 2);
    }
    else
    {
        Serial.println("4 つとも終わり。全部つないで s で ID 1〜4 が見えるか確かめる");
    }
}

void manualChange(int from, int to)
{
    if (from < 0 || from > kMaxId || to < 0 || to > kMaxId)
    {
        Serial.printf("ID は 0〜%d\n", kMaxId);
        return;
    }
    openPort(cfg::kServoBaud);
    if (!bus.ping(static_cast<uint8_t>(from)))
    {
        Serial.printf("ID %d が見つからない\n", from);
        return;
    }
    if (from == to)
    {
        Serial.printf("もう ID %d になっている\n", to);
        return;
    }
    if (bus.ping(static_cast<uint8_t>(to)))
    {
        Serial.printf("ID %d のサーボがもうつながっている（同じ ID が 2 つになるので変えない）\n", to);
        return;
    }
    if (changeId(static_cast<uint8_t>(from), static_cast<uint8_t>(to)))
    {
        Serial.printf("ID %d → %d にした\n", from, to);
        printServo(static_cast<uint8_t>(to));
    }
    else
    {
        Serial.println("書き換えられなかった");
    }
}

void printHelp()
{
    Serial.println("servo_id: サーボを 1 つだけつないで、場所の番号を送る");
    for (int i = 0; i < 4; i++)
    {
        Serial.printf("  %d : %s（ID %u）\n", i + 1, kPositionNames[i], cfg::kServoIds[i]);
    }
    Serial.println("  s : 探す / S : すべての通信速度で探す / i <旧> <新> : ID を数字で指定して変える");
}

// USB シリアルから 1 行読む（改行が来るまでためる）
bool readLine(String &line)
{
    static String buffer;
    while (Serial.available() > 0)
    {
        const char c = static_cast<char>(Serial.read());
        if (c == '\r' || c == '\n')
        {
            if (buffer.length() == 0)
            {
                continue;
            }
            line = buffer;
            buffer = "";
            line.trim();
            return line.length() > 0;
        }
        buffer += c;
    }
    return false;
}

} // namespace

void setup()
{
    Serial.begin(115200);
    while (!Serial && millis() < 3000)
    {
    }
    openPort(cfg::kServoBaud);
    printHelp();
    scan(false);
}

void loop()
{
    String line;
    if (!readLine(line))
    {
        return;
    }
    const char c = line[0];
    switch (c)
    {
    case '1': case '2': case '3': case '4': assign(c - '1'); break;
    case 's': scan(false); break;
    case 'S': scan(true); break;
    case 'i':
    {
        int from = -1;
        int to = -1;
        if (sscanf(line.c_str() + 1, "%d %d", &from, &to) == 2)
        {
            manualChange(from, to);
        }
        else
        {
            Serial.println("i <旧> <新>（例: i 1 3）");
        }
        break;
    }
    default: printHelp(); break;
    }
}
