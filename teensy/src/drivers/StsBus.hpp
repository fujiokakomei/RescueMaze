#pragma once

// Feetech STS シリアルバスサーボの通信（半二重 UART）。
//
// つなぎ方は 3 通り（Config.hpp の cfg::ServoLink）:
//   AutoDirection: TX・RX を別々に使う（送受信の切り替えは外の回路がする）
//   DirectionPin : TX・RX と方向切り替えピン（DE・/RE。HardwareSerial::transmitterEnable）
//   SingleWire   : Teensy 4.1 の SERIAL_HALF_DUPLEX（TX ピン 1 本で送受信）
// 回路によっては自分の送ったパケットが返ってくるので、送ったものと同じパケット（エコー）は読み飛ばす。

#include <Arduino.h>

#include "../Config.hpp"
#include "../core/StsProtocol.hpp"

namespace drivers
{

class StsBus
{
public:
    // dirPin は link が DirectionPin のときだけ使う
    void begin(HardwareSerialIMXRT &port, uint32_t baud, cfg::ServoLink link, int dirPin);

    bool ping(uint8_t id);
    // 書き込んで応答を待つ（応答がなければ false。書き込み自体はされていることが多い）
    bool write(uint8_t id, uint8_t address, const uint8_t *data, uint8_t length);
    bool writeByte(uint8_t id, uint8_t address, uint8_t value) { return write(id, address, &value, 1); }
    bool writeWord(uint8_t id, uint8_t address, uint16_t value);
    bool read(uint8_t id, uint8_t address, uint8_t *out, uint8_t length);
    // 応答なし
    void syncWrite(uint8_t address, uint8_t dataLength, const uint8_t *ids, const uint8_t *data, uint8_t count);

    uint32_t timeouts() const { return timeouts_; }

private:
    void send(const uint8_t *packet, size_t length);
    // id から LEN = expectedLength の応答が来るまで待つ
    bool receive(uint8_t id, uint8_t expectedLength, uint8_t *params, uint8_t paramCount);

    HardwareSerialIMXRT *port_ = nullptr;
    sts::StatusParser parser_;
    // 直前に送った指示（エコーを見分ける）
    uint8_t sentId_ = 0;
    uint8_t sentLength_ = 0;
    uint8_t sentInstruction_ = 0;
    uint8_t sentChecksum_ = 0;
    uint32_t timeouts_ = 0;
};

} // namespace drivers
