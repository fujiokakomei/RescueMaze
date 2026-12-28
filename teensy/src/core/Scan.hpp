#pragma once

// LiDAR の点群（世界座標）。点は測った順（角度の順）に並ぶ。

#include <stdint.h>

#include "Geometry.hpp"

namespace scan
{

struct ScanPoint
{
    float x;  // 測った点 [mm]（世界座標）
    float y;
    float ox; // 測ったときの LiDAR の位置 [mm]
    float oy;
};

class Scan
{
public:
    // T-mini Plus は 4000 点/秒。6 Hz で 1 周約 670 点なので、3 周分ほど入る
    static constexpr int kCapacity = 2400;

    void clear()
    {
        count_ = 0;
        revolutions_ = 0;
    }

    bool push(const ScanPoint &point)
    {
        if (count_ >= kCapacity)
        {
            return false;
        }
        points_[count_++] = point;
        return true;
    }

    // other の点を後ろに足す（入りきらない分は捨てる）
    void append(const Scan &other)
    {
        for (int i = 0; i < other.count_ && count_ < kCapacity; i++)
        {
            points_[count_++] = other.points_[i];
        }
        revolutions_ += other.revolutions_ > 0 ? other.revolutions_ : 1;
    }

    // 位置・向きの補正を点にも反映する（pivot のまわりに時計回りに rotateDeg、そのあと shift）
    void applyCorrection(const geom::Vec2 &pivot, float rotateDeg, const geom::Vec2 &shift)
    {
        for (int i = 0; i < count_; i++)
        {
            ScanPoint &p = points_[i];
            geom::Vec2 a = geom::rotateClockwise(geom::Vec2(p.x, p.y), pivot, rotateDeg) + shift;
            geom::Vec2 o = geom::rotateClockwise(geom::Vec2(p.ox, p.oy), pivot, rotateDeg) + shift;
            p.x = a.x;
            p.y = a.y;
            p.ox = o.x;
            p.oy = o.y;
        }
    }

    int size() const { return count_; }
    bool empty() const { return count_ == 0; }
    const ScanPoint &operator[](int index) const { return points_[index]; }
    int revolutions() const { return revolutions_; }
    void setRevolutions(int value) { revolutions_ = value; }

private:
    ScanPoint points_[kCapacity];
    int count_ = 0;
    int revolutions_ = 0;
};

} // namespace scan
