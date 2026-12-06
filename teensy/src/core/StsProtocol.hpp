#pragma once

// Feetech STS シリーズ（STS3020 など）の通信パケット（Arduino に依存しない）。
//
//   指示: FF FF ID LEN INST P1..Pn CHK   （LEN = n + 2、CHK = ~(ID + LEN + INST + P...) の下位 8 ビット）
//   応答: FF FF ID LEN ERR P1..Pn CHK
//   2 バイトの値はリトルエンディアン。速度・位置の符号は bit15（1 = 負）

#include <stddef.h>
#include <stdint.h>

namespace sts
{

constexpr uint8_t kBroadcastId = 0xFE;

constexpr uint8_t kInstPing = 0x01;
constexpr uint8_t kInstRead = 0x02;
constexpr uint8_t kInstWrite = 0x03;
constexpr uint8_t kInstSyncWrite = 0x83;

// レジスタ（SMS/STS）
constexpr uint8_t kRegId = 5;
constexpr uint8_t kRegBaudRate = 6;     // 0: 1M, 1: 500k, 2: 250k, 3: 128k, 4: 115200, 5: 76800, 6: 57600, 7: 38400 bps
constexpr uint8_t kRegMode = 33;         // 0: 位置, 1: 速度（ホイール）, 2: PWM, 3: ステップ
constexpr uint8_t kRegTorqueEnable = 40;
constexpr uint8_t kRegAcceleration = 41; // 単位 100 step/s^2
constexpr uint8_t kRegGoalSpeed = 46;    // 2 バイト [step/s]
constexpr uint8_t kRegLock = 55;         // EEPROM の書き込み禁止（0 で書き込める）
constexpr uint8_t kRegPresentPosition = 56; // 2 バイト 0〜4095
constexpr uint8_t kRegPresentSpeed = 58;    // 2 バイト
constexpr uint8_t kRegPresentVoltage = 62;  // 1 バイト [0.1 V]
constexpr uint8_t kRegPresentTemperature = 63;

constexpr size_t kMaxPacket = 64;

inline uint8_t checksum(const uint8_t *bytes, size_t count)
{
    uint8_t sum = 0;
    for (size_t i = 0; i < count; i++)
    {
        sum = static_cast<uint8_t>(sum + bytes[i]);
    }
    return static_cast<uint8_t>(~sum);
}

// 指示パケットを out に作り、長さを返す
inline size_t buildPacket(uint8_t *out, uint8_t id, uint8_t instruction, const uint8_t *params, uint8_t paramCount)
{
    out[0] = 0xFF;
    out[1] = 0xFF;
    out[2] = id;
    out[3] = static_cast<uint8_t>(paramCount + 2);
    out[4] = instruction;
    for (uint8_t i = 0; i < paramCount; i++)
    {
        out[5 + i] = params[i];
    }
    out[5 + paramCount] = checksum(out + 2, 3 + paramCount);
    return 6 + paramCount;
}

// SYNC WRITE: 同じアドレスに、サーボごとに dataLength バイトずつ書く（応答なし）
inline size_t buildSyncWrite(uint8_t *out, uint8_t address, uint8_t dataLength, const uint8_t *ids,
                             const uint8_t *data, uint8_t servoCount)
{
    uint8_t params[kMaxPacket];
    size_t n = 0;
    params[n++] = address;
    params[n++] = dataLength;
    for (uint8_t s = 0; s < servoCount; s++)
    {
        params[n++] = ids[s];
        for (uint8_t b = 0; b < dataLength; b++)
        {
            params[n++] = data[s * dataLength + b];
        }
    }
    return buildPacket(out, kBroadcastId, kInstSyncWrite, params, static_cast<uint8_t>(n));
}

inline uint16_t encodeSigned(int value)
{
    if (value < 0)
    {
        const int magnitude = -value > 0x7FFF ? 0x7FFF : -value;
        return static_cast<uint16_t>(magnitude | 0x8000);
    }
    return static_cast<uint16_t>(value > 0x7FFF ? 0x7FFF : value);
}

inline int decodeSigned(uint16_t raw)
{
    return (raw & 0x8000) != 0 ? -static_cast<int>(raw & 0x7FFF) : static_cast<int>(raw);
}

// 応答パケットを 1 バイトずつ組み立てる
class StatusParser
{
public:
    void reset() { state_ = 0; }

    // パケットが 1 つそろってチェックサムが正しければ true
    bool push(uint8_t byte)
    {
        switch (state_)
        {
        case 0:
            state_ = byte == 0xFF ? 1 : 0;
            return false;
        case 1:
            state_ = byte == 0xFF ? 2 : 0;
            return false;
        case 2:
            if (byte == 0xFF)
            {
                return false; // FF が続いている
            }
            id_ = byte;
            state_ = 3;
            return false;
        case 3:
            length_ = byte;
            if (length_ < 2 || length_ > kMaxPacket - 4)
            {
                state_ = 0;
                return false;
            }
            index_ = 0;
            state_ = 4;
            return false;
        default:
            body_[index_++] = byte;
            if (index_ < length_)
            {
                return false;
            }
            state_ = 0;
            {
                uint8_t sum = static_cast<uint8_t>(id_ + length_);
                for (uint8_t i = 0; i + 1 < length_; i++)
                {
                    sum = static_cast<uint8_t>(sum + body_[i]);
                }
                return static_cast<uint8_t>(~sum) == body_[length_ - 1];
            }
        }
    }

    uint8_t id() const { return id_; }
    uint8_t length() const { return length_; }          // LEN（パラメータ数 + 2）
    uint8_t error() const { return body_[0]; }          // 応答なら ERR、指示（エコー）なら INST
    const uint8_t *params() const { return body_ + 1; } // LEN - 2 バイト

private:
    uint8_t state_ = 0;
    uint8_t id_ = 0;
    uint8_t length_ = 0;
    uint8_t index_ = 0;
    uint8_t body_[kMaxPacket] = {};
};

} // namespace sts
