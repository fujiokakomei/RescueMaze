#include "YdlidarParser.hpp"

namespace lidar
{

void YdlidarParser::push(uint8_t byte)
{
    switch (state_)
    {
    case State::Header1:
        if (byte == 0xAA)
        {
            state_ = State::Header2;
        }
        break;

    case State::Header2:
        if (byte == 0x55)
        {
            state_ = State::Fixed;
            fixedIndex_ = 0;
        }
        else
        {
            state_ = byte == 0xAA ? State::Header2 : State::Header1;
        }
        break;

    case State::Fixed:
        fixed_[fixedIndex_++] = byte;
        // FSA / LSA の最下位ビットは必ず 1（チェックビット）
        if ((fixedIndex_ == 3 || fixedIndex_ == 5) && (byte & 0x01) == 0)
        {
            state_ = byte == 0xAA ? State::Header2 : State::Header1;
            break;
        }
        if (fixedIndex_ == 8)
        {
            const int count = fixed_[1];
            sampleBytes_ = count * (intensity_ ? 3 : 2);
            sampleIndex_ = 0;
            if (count == 0 || count > kMaxSamples)
            {
                state_ = State::Header1;
                break;
            }
            state_ = State::Samples;
        }
        break;

    case State::Samples:
        samples_[sampleIndex_++] = byte;
        if (sampleIndex_ >= sampleBytes_)
        {
            finishPacket();
            state_ = State::Header1;
        }
        break;
    }
}

void YdlidarParser::finishPacket()
{
    const uint8_t ct = fixed_[0];
    const int count = fixed_[1];
    const uint16_t fsa = static_cast<uint16_t>(fixed_[2] | (fixed_[3] << 8));
    const uint16_t lsa = static_cast<uint16_t>(fixed_[4] | (fixed_[5] << 8));
    const uint16_t cs = static_cast<uint16_t>(fixed_[6] | (fixed_[7] << 8));

    uint16_t calc = 0x55AA;
    calc ^= fsa;
    calc ^= lsa;
    calc ^= static_cast<uint16_t>(ct | (count << 8));
    const int stride = intensity_ ? 3 : 2;
    for (int i = 0; i < count; i++)
    {
        const uint8_t *s = samples_ + i * stride;
        if (intensity_)
        {
            calc ^= s[0];
            calc ^= static_cast<uint16_t>(s[1] | (s[2] << 8));
        }
        else
        {
            calc ^= static_cast<uint16_t>(s[0] | (s[1] << 8));
        }
    }
    if (calc != cs)
    {
        checksumErrors_++;
        return;
    }
    packets_++;

    if ((ct & 0x01) != 0)
    {
        revolutions_++;
        if (onRevolution_ != nullptr)
        {
            onRevolution_(context_);
        }
    }
    if (onSample_ == nullptr)
    {
        return;
    }

    const float first = (fsa >> 1) / 64.0f;
    const float last = (lsa >> 1) / 64.0f;
    float diff = last - first;
    if (diff < 0.0f)
    {
        diff += 360.0f;
    }
    const float step = count > 1 ? diff / (count - 1) : 0.0f;
    for (int i = 0; i < count; i++)
    {
        const uint8_t *s = samples_ + i * stride;
        uint8_t intensity = 0;
        uint16_t raw = 0;
        if (intensity_)
        {
            intensity = s[0];
            raw = static_cast<uint16_t>(s[1] | (s[2] << 8));
        }
        else
        {
            raw = static_cast<uint16_t>(s[0] | (s[1] << 8));
        }
        const float range = static_cast<float>(raw >> distanceShift_);
        float angle = first + step * i;
        if (angle >= 360.0f)
        {
            angle -= 360.0f;
        }
        onSample_(context_, angle, range, intensity);
    }
}

} // namespace lidar
