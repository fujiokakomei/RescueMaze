#pragma once

// テスト用の仮想の迷路と LiDAR。壁・障害物を箱（軸にそろった長方形）で表し、光線を飛ばして距離を測る。

#include <cmath>
#include <vector>

#include "../src/Config.hpp"
#include "../src/core/Geometry.hpp"
#include "../src/core/Localization.hpp"
#include "MazeSimulator.hpp"

namespace sim
{

struct Box
{
    float x0, y0, x1, y1;
};

class SimWorld
{
public:
    void addBox(float x0, float y0, float x1, float y1)
    {
        boxes_.push_back({x0 < x1 ? x0 : x1, y0 < y1 ? y0 : y1, x0 < x1 ? x1 : x0, y0 < y1 ? y1 : y0});
    }

    // タイル (x, y) の dir 側に壁
    void addWall(int x, int y, rcj_maze::Direction dir)
    {
        const float t = cfg::kWallHalfThicknessMm;
        const float cx = geom::tileCenter(x);
        const float cy = geom::tileCenter(y);
        const float h = cfg::kHalfTileMm;
        switch (dir)
        {
        case rcj_maze::NORTH: addBox(cx - h - t, cy + h - t, cx + h + t, cy + h + t); break;
        case rcj_maze::SOUTH: addBox(cx - h - t, cy - h - t, cx + h + t, cy - h + t); break;
        case rcj_maze::EAST: addBox(cx + h - t, cy - h - t, cx + h + t, cy + h + t); break;
        case rcj_maze::WEST: addBox(cx - h - t, cy - h - t, cx - h + t, cy + h + t); break;
        }
    }

    void addMaze(const rcj_maze::sim::World &world, int floor)
    {
        for (int y = -10; y <= 10; y++)
        {
            for (int x = -10; x <= 10; x++)
            {
                if (!world.isTile(floor, x, y))
                {
                    continue;
                }
                for (int d = 0; d < 4; d++)
                {
                    const rcj_maze::Direction dir = static_cast<rcj_maze::Direction>(d);
                    if (world.hasWall(floor, x, y, dir))
                    {
                        addWall(x, y, dir);
                    }
                }
            }
        }
    }

    // origin から dir（単位ベクトル）へ光線を飛ばし、最初に当たる距離。当たらなければ -1
    float cast(const geom::Vec2 &o, const geom::Vec2 &d, float maxRange) const
    {
        float best = -1.0f;
        for (const Box &b : boxes_)
        {
            float tmin = 0.0f;
            float tmax = maxRange;
            if (!slab(o.x, d.x, b.x0, b.x1, tmin, tmax) || !slab(o.y, d.y, b.y0, b.y1, tmin, tmax))
            {
                continue;
            }
            if (tmin > 0.0f && (best < 0.0f || tmin < best))
            {
                best = tmin;
            }
        }
        return best;
    }

    // ロボットの本当の位置・向きで 1 周分の点を作り、sink(robotAngleDeg, rangeMm) に渡す
    template <typename Sink>
    void revolution(const geom::Vec2 &robot, float headingDeg, Sink &&sink,
                    int count = static_cast<int>(cfg::kLidarSamplesPerSecond / cfg::kLidarScanHz), bool handle = true)
    {
        const geom::Vec2 origin = robot + geom::headingVector(headingDeg) * cfg::kLidarForwardMm +
                                  geom::rightVector(headingDeg) * cfg::kLidarRightMm;
        for (int i = 0; i < count; i++)
        {
            const float a = 360.0f * i / count;
            if (handle && ((a > 105.0f && a < 120.0f) || (a > 240.0f && a < 255.0f)))
            {
                sink(a, 60.0f + 30.0f * random()); // 持ち手の映り込み
                continue;
            }
            const float r = cast(origin, geom::headingVector(headingDeg + a), cfg::kLidarMaxRangeMm);
            if (r > 0.0f)
            {
                sink(a, r + (random() - 0.5f) * 6.0f); // ±3 mm の雑音
            }
        }
    }

    // 本当の位置・向きで測った点を、ロボットが思っている位置・向きで世界座標にした点群（revolutions 周）
    void makeScan(scan::Scan &out, const geom::Vec2 &truePos, float trueHeading, const geom::Vec2 &believedPos,
                  float believedHeading, int revolutions = 2)
    {
        static loc::Localization l;
        l.updateImu(0.0f, 0.0f);
        l.reset(believedPos.x, believedPos.y, believedHeading);
        l.setCorrectionMode(loc::CorrectionMode::None);
        l.startAccumulating();
        for (int r = 0; r < revolutions; r++)
        {
            revolution(truePos, trueHeading, [&](float a, float range) { l.addLidarSample(a, range); });
            l.endRevolution();
        }
        l.stopAccumulating();
        out = l.accumulated();
    }

private:
    static bool slab(float o, float d, float lo, float hi, float &tmin, float &tmax)
    {
        if (std::fabs(d) < 1e-9f)
        {
            return o >= lo && o <= hi;
        }
        float t0 = (lo - o) / d;
        float t1 = (hi - o) / d;
        if (t0 > t1)
        {
            const float tmp = t0;
            t0 = t1;
            t1 = tmp;
        }
        tmin = t0 > tmin ? t0 : tmin;
        tmax = t1 < tmax ? t1 : tmax;
        return tmin <= tmax;
    }

    float random()
    {
        seed_ = seed_ * 1664525u + 1013904223u;
        return (seed_ >> 8) / 16777216.0f;
    }

    std::vector<Box> boxes_;
    uint32_t seed_ = 12345;
};

} // namespace sim
