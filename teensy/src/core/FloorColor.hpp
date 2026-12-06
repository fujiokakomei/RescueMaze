#pragma once

// 床の色の判定（S9706 の RGB から。Arduino に依存しない）

#include <stdint.h>

#include "../Config.hpp"

namespace color
{

struct Rgb
{
    uint16_t r = 0;
    uint16_t g = 0;
    uint16_t b = 0;
};

enum class FloorColor : uint8_t
{
    White,
    Black,
    Blue,
    Red,
    Silver
};

inline const char *name(FloorColor c)
{
    switch (c)
    {
    case FloorColor::White: return "White";
    case FloorColor::Black: return "Black";
    case FloorColor::Blue: return "Blue";
    case FloorColor::Red: return "Red";
    case FloorColor::Silver: return "Silver";
    }
    return "?";
}

// white: 白タイルで測った値
inline FloorColor classify(const Rgb &c, const Rgb &white)
{
    const float sumWhite = static_cast<float>(white.r) + white.g + white.b;
    const float sum = static_cast<float>(c.r) + c.g + c.b;
    if (sumWhite <= 0.0f)
    {
        return FloorColor::White;
    }
    const float brightness = sum / sumWhite;
    if (brightness < cfg::kBlackMaxBrightness || sum <= 0.0f)
    {
        return FloorColor::Black;
    }
    // 白のときの割合と比べて、青・赤が多いか
    const float blueRatio = (c.b / sum) / (white.b / sumWhite);
    const float redRatio = (c.r / sum) / (white.r / sumWhite);
    if (blueRatio >= cfg::kBlueMinRatio)
    {
        return FloorColor::Blue;
    }
    if (redRatio >= cfg::kRedMinRatio)
    {
        return FloorColor::Red;
    }
    if (brightness >= cfg::kSilverMinBrightness)
    {
        return FloorColor::Silver;
    }
    return FloorColor::White;
}

// 同じ色が kColorConfirmSamples 回続いたら確定する
class Debouncer
{
public:
    void reset(FloorColor initial = FloorColor::White)
    {
        stable_ = initial;
        candidate_ = initial;
        count_ = 0;
    }

    FloorColor update(FloorColor raw)
    {
        if (raw == candidate_)
        {
            if (count_ < 255)
            {
                count_++;
            }
        }
        else
        {
            candidate_ = raw;
            count_ = 1;
        }
        if (count_ >= cfg::kColorConfirmSamples)
        {
            stable_ = candidate_;
        }
        return stable_;
    }

    FloorColor stable() const { return stable_; }

private:
    FloorColor stable_ = FloorColor::White;
    FloorColor candidate_ = FloorColor::White;
    uint8_t count_ = 0;
};

} // namespace color
