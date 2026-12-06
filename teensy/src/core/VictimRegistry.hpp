#pragma once

// 被災者を「どの階・タイルのどの辺の壁か」で覚えておく（同じ被災者を二度識別しない）

#include <stdint.h>

#include "MazeTypes.hpp"

namespace victims
{

struct WallKey
{
    int8_t floor = 0;
    int8_t x = 0;
    int8_t y = 0;
    uint8_t side = 0; // rcj_maze::Direction

    bool operator==(const WallKey &o) const
    {
        return floor == o.floor && x == o.x && y == o.y && side == o.side;
    }
};

enum class VictimStatus : uint8_t
{
    Unknown,   // まだ見ていない
    NotVictim, // カメラが「被災者ではない」と答えた（kMaxNotVictimRetries 回まで確かめ直す）
    Rescued    // 識別してキットを投下した
};

class VictimRegistry
{
public:
    static constexpr int kMaxEntries = 64;

    void clear() { count_ = 0; }

    VictimStatus status(const WallKey &key) const
    {
        const int i = find(key);
        return i >= 0 ? entries_[i].status : VictimStatus::Unknown;
    }

    int notVictimCount(const WallKey &key) const
    {
        const int i = find(key);
        return i >= 0 ? entries_[i].notVictimCount : 0;
    }

    void record(const WallKey &key, VictimStatus status)
    {
        int i = find(key);
        if (i < 0)
        {
            if (count_ >= kMaxEntries)
            {
                return;
            }
            i = count_++;
            entries_[i].key = key;
            entries_[i].notVictimCount = 0;
        }
        entries_[i].status = status;
        if (status == VictimStatus::NotVictim && entries_[i].notVictimCount < 255)
        {
            entries_[i].notVictimCount++;
        }
    }

    int size() const { return count_; }

private:
    struct Entry
    {
        WallKey key;
        VictimStatus status;
        uint8_t notVictimCount;
    };

    int find(const WallKey &key) const
    {
        for (int i = 0; i < count_; i++)
        {
            if (entries_[i].key == key)
            {
                return i;
            }
        }
        return -1;
    }

    Entry entries_[kMaxEntries] = {};
    int count_ = 0;
};

} // namespace victims
