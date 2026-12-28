#pragma once

// YDLIDAR T-mini Plus のコマンドと、スキャン周波数の設定（Arduino に依存しない）。
//
// コマンドは A5 + 1 バイト。スキャン中は停止（65）以外を送ってはいけない。
// 周波数のコマンド（09 / 0A / 0B / 0C / 0D）には、今の設定値が返ってくる
//   A5 5A 04 00 00 04 + 周波数 [0.01 Hz]（4 バイト、リトルエンディアン）

#include <stdint.h>

namespace lidar
{

constexpr uint8_t kCommandStart = 0x60;
constexpr uint8_t kCommandStop = 0x65;
constexpr uint8_t kCommandFrequencyUp01 = 0x09;   // +0.1 Hz
constexpr uint8_t kCommandFrequencyDown01 = 0x0A; // -0.1 Hz
constexpr uint8_t kCommandFrequencyUp1 = 0x0B;    // +1 Hz
constexpr uint8_t kCommandFrequencyDown1 = 0x0C;  // -1 Hz
constexpr uint8_t kCommandFrequencyGet = 0x0D;

// 今の設定から目標に近づけるために次に送るコマンド。目標に着いていれば 0（単位 0.01 Hz）
inline uint8_t nextFrequencyCommand(int currentCentiHz, int targetCentiHz)
{
    const int diff = targetCentiHz - currentCentiHz;
    if (diff >= 100) return kCommandFrequencyUp1;
    if (diff <= -100) return kCommandFrequencyDown1;
    if (diff > 5) return kCommandFrequencyUp01;
    if (diff < -5) return kCommandFrequencyDown01;
    return 0;
}

// 周波数のコマンドへの返事を 1 バイトずつ受け取る
class FrequencyReplyParser
{
public:
    // 返事が最後まで届いたら true
    bool push(uint8_t byte)
    {
        static constexpr uint8_t kHeader[kHeaderLength] = {0xA5, 0x5A, 0x04, 0x00, 0x00, 0x04};
        if (index_ < kHeaderLength)
        {
            if (byte == kHeader[index_])
            {
                index_++;
            }
            else
            {
                index_ = byte == kHeader[0] ? 1 : 0;
            }
            value_ = 0;
            return false;
        }
        value_ |= static_cast<uint32_t>(byte) << (8 * (index_ - kHeaderLength));
        index_++;
        if (index_ < kHeaderLength + 4)
        {
            return false;
        }
        index_ = 0;
        return true;
    }

    int centiHz() const { return static_cast<int>(value_); }

private:
    static constexpr int kHeaderLength = 6;
    int index_ = 0;
    uint32_t value_ = 0;
};

} // namespace lidar
