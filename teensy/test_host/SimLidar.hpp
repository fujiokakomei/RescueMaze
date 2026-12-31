#pragma once

// テスト用の仮想の迷路と LiDAR。壁・障害物を箱（軸にそろった長方形）で表し、光線を飛ばして距離を測る。
// 箱の高さは考えない（どの高さの光線も当たる）。北へ上る坂だけは、面の高さと機体の傾きも計算する。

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

// y0 から北へ、angleDeg で lengthMm（水平）だけ上る坂。左右は壁なので幅は考えない
struct Ramp
{
    float y0, lengthMm, slope;
};

// 機体の姿勢（傾きと、機体中心の真下の床からの高さ）
struct Tilt
{
    float pitchDeg = 0.0f;
    float zMm = 0.0f;
};

class SimWorld
{
public:
    void addRampNorth(float y0, float lengthMm, float angleDeg)
    {
        ramps_.push_back({y0, lengthMm, tanf(angleDeg * geom::kDegToRad)});
    }

    // 位置 y での床の高さ
    float groundHeight(float y) const
    {
        float z = 0.0f;
        for (const Ramp &r : ramps_)
        {
            const float d = y - r.y0;
            z += (d < 0.0f ? 0.0f : d > r.lengthMm ? r.lengthMm : d) * r.slope;
        }
        return z;
    }

    // 前後の車輪が接地したときの、北向きの機体の傾き
    Tilt tiltAt(float y, float halfWheelbaseMm) const
    {
        const float front = groundHeight(y + halfWheelbaseMm);
        const float rear = groundHeight(y - halfWheelbaseMm);
        Tilt t;
        t.pitchDeg = atan2f(front - rear, 2.0f * halfWheelbaseMm) * geom::kRadToDeg;
        t.zMm = (front + rear) * 0.5f;
        return t;
    }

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

    // 高さ z0 から、1 mm 進むごとに dz 上がる光線が、坂の面に当たる距離。当たらなければ -1
    float castRamps(const geom::Vec2 &o, const geom::Vec2 &d, float z0, float dz, float maxRange) const
    {
        float best = -1.0f;
        for (const Ramp &r : ramps_)
        {
            const float closing = d.y * r.slope - dz; // 1 mm 進むごとに面へ近づく量
            if (closing < 1e-6f)
            {
                continue;
            }
            const float t = (z0 - (o.y - r.y0) * r.slope) / closing;
            const float along = o.y + d.y * t - r.y0;
            if (t > 0.0f && t <= maxRange && along >= 0.0f && along <= r.lengthMm && (best < 0.0f || t < best))
            {
                best = t;
            }
        }
        return best;
    }

    // ロボットの本当の位置・向きで 1 周分の点を作り、sink(robotAngleDeg, rangeMm) に渡す
    template <typename Sink>
    void revolution(const geom::Vec2 &robot, float headingDeg, Sink &&sink,
                    int count = static_cast<int>(cfg::kLidarSamplesPerSecond / cfg::kLidarScanHz), bool handle = true,
                    const Tilt &tilt = Tilt())
    {
        const float cp = cosf(tilt.pitchDeg * geom::kDegToRad);
        const float sp = sinf(tilt.pitchDeg * geom::kDegToRad);
        const geom::Vec2 ahead = geom::headingVector(headingDeg);
        const geom::Vec2 right = geom::rightVector(headingDeg);
        const geom::Vec2 origin = robot + ahead * (cfg::kLidarForwardMm * cp - cfg::kLidarHeightMm * sp) +
                                  right * cfg::kLidarRightMm;
        const float z0 = tilt.zMm + cfg::kLidarForwardMm * sp + cfg::kLidarHeightMm * cp;
        for (int i = 0; i < count; i++)
        {
            const float a = 360.0f * i / count;
            if (handle && ((a > 105.0f && a < 120.0f) || (a > 240.0f && a < 255.0f)))
            {
                sink(a, 60.0f + 30.0f * random()); // 持ち手の映り込み
                continue;
            }
            const float ar = a * geom::kDegToRad;
            const geom::Vec2 d = ahead * (cosf(ar) * cp) + right * sinf(ar);
            float r = cast(origin, d, cfg::kLidarMaxRangeMm);
            const float ramp = castRamps(origin, d, z0, cosf(ar) * sp, r > 0.0f ? r : cfg::kLidarMaxRangeMm);
            r = ramp > 0.0f ? ramp : r;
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
    std::vector<Ramp> ramps_;
    uint32_t seed_ = 12345;
};

} // namespace sim
