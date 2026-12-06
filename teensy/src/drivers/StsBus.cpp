#include "StsBus.hpp"

namespace drivers
{

namespace
{
constexpr uint32_t kReplyTimeoutUs = 3000;
}

void StsBus::begin(HardwareSerialIMXRT &port, uint32_t baud, cfg::ServoLink link, int dirPin)
{
    port_ = &port;
    switch (link)
    {
    case cfg::ServoLink::AutoDirection:
        // RX ピンには Teensy が 22kΩ のプルアップを入れる（送信中に RO が浮いても HIGH に見える）
        port.begin(baud, SERIAL_8N1);
        break;
    case cfg::ServoLink::DirectionPin:
        port.begin(baud, SERIAL_8N1);
        if (dirPin >= 0)
        {
            port.transmitterEnable(dirPin);
        }
        break;
    case cfg::ServoLink::SingleWire:
        port.begin(baud, SERIAL_8N1_HALF_DUPLEX);
        break;
    }
}

void StsBus::send(const uint8_t *packet, size_t length)
{
    while (port_->available() > 0)
    {
        port_->read();
    }
    parser_.reset();
    sentId_ = packet[2];
    sentLength_ = packet[3];
    sentInstruction_ = packet[4];
    sentChecksum_ = packet[length - 1];
    port_->write(packet, length);
    port_->flush(); // 送り終わるまで待つ（半二重はここで受信に切り替わる）
}

bool StsBus::receive(uint8_t id, uint8_t expectedLength, uint8_t *params, uint8_t paramCount)
{
    const uint32_t start = micros();
    while (micros() - start < kReplyTimeoutUs)
    {
        while (port_->available() > 0)
        {
            if (!parser_.push(static_cast<uint8_t>(port_->read())))
            {
                continue;
            }
            const bool echo = parser_.id() == sentId_ && parser_.length() == sentLength_ &&
                              parser_.error() == sentInstruction_ &&
                              parser_.params()[parser_.length() - 2] == sentChecksum_;
            if (echo || parser_.id() != id || parser_.length() != expectedLength)
            {
                continue;
            }
            for (uint8_t i = 0; i < paramCount; i++)
            {
                params[i] = parser_.params()[i];
            }
            return true;
        }
    }
    timeouts_++;
    return false;
}

bool StsBus::ping(uint8_t id)
{
    uint8_t packet[sts::kMaxPacket];
    send(packet, sts::buildPacket(packet, id, sts::kInstPing, nullptr, 0));
    return receive(id, 2, nullptr, 0);
}

bool StsBus::write(uint8_t id, uint8_t address, const uint8_t *data, uint8_t length)
{
    uint8_t params[sts::kMaxPacket];
    params[0] = address;
    for (uint8_t i = 0; i < length; i++)
    {
        params[1 + i] = data[i];
    }
    uint8_t packet[sts::kMaxPacket];
    send(packet, sts::buildPacket(packet, id, sts::kInstWrite, params, static_cast<uint8_t>(length + 1)));
    return receive(id, 2, nullptr, 0);
}

bool StsBus::writeWord(uint8_t id, uint8_t address, uint16_t value)
{
    const uint8_t data[2] = {static_cast<uint8_t>(value & 0xFF), static_cast<uint8_t>(value >> 8)};
    return write(id, address, data, 2);
}

bool StsBus::read(uint8_t id, uint8_t address, uint8_t *out, uint8_t length)
{
    const uint8_t params[2] = {address, length};
    uint8_t packet[sts::kMaxPacket];
    send(packet, sts::buildPacket(packet, id, sts::kInstRead, params, 2));
    return receive(id, static_cast<uint8_t>(length + 2), out, length);
}

void StsBus::syncWrite(uint8_t address, uint8_t dataLength, const uint8_t *ids, const uint8_t *data, uint8_t count)
{
    uint8_t packet[sts::kMaxPacket];
    send(packet, sts::buildSyncWrite(packet, address, dataLength, ids, data, count));
}

} // namespace drivers
