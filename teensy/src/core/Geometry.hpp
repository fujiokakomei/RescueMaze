#pragma once

// 角度・ベクトル・タイル座標の計算（Arduino に依存しない）

#include <math.h>

#include "../Config.hpp"
#include "MazeTypes.hpp"

namespace geom
{

constexpr float kPi = 3.14159265358979323846f;
constexpr float kDegToRad = kPi / 180.0f;
constexpr float kRadToDeg = 180.0f / kPi;

// v を (-period/2, period/2] に入れる
inline float wrapPeriod(float v, float period)
{
    v = fmodf(v + period * 0.5f, period);
    if (v <= 0.0f)
    {
        v += period;
    }
    return v - period * 0.5f;
}

inline float wrap180(float deg) { return wrapPeriod(deg, 360.0f); }

inline float wrap360(float deg)
{
    deg = fmodf(deg, 360.0f);
    return deg < 0.0f ? deg + 360.0f : deg;
}

inline float clampf(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

inline float absf(float v) { return v < 0.0f ? -v : v; }

inline float signf(float v) { return v < 0.0f ? -1.0f : 1.0f; }

// current から target へ maxStep だけ近づける
inline float approach(float current, float target, float maxStep)
{
    if (target > current + maxStep)
    {
        return current + maxStep;
    }
    if (target < current - maxStep)
    {
        return current - maxStep;
    }
    return target;
}

struct Vec2
{
    float x = 0.0f;
    float y = 0.0f;

    constexpr Vec2() = default;
    constexpr Vec2(float xValue, float yValue) : x(xValue), y(yValue) {}

    Vec2 operator+(const Vec2 &o) const { return Vec2(x + o.x, y + o.y); }
    Vec2 operator-(const Vec2 &o) const { return Vec2(x - o.x, y - o.y); }
    Vec2 operator*(float k) const { return Vec2(x * k, y * k); }
    Vec2 &operator+=(const Vec2 &o)
    {
        x += o.x;
        y += o.y;
        return *this;
    }
};

inline float dot(const Vec2 &a, const Vec2 &b) { return a.x * b.x + a.y * b.y; }
inline float length(const Vec2 &v) { return sqrtf(v.x * v.x + v.y * v.y); }

// heading（北 0 度・時計回り）の向きの単位ベクトル
inline Vec2 headingVector(float headingDeg)
{
    const float r = headingDeg * kDegToRad;
    return Vec2(sinf(r), cosf(r));
}

// heading の向きから見て右の単位ベクトル
inline Vec2 rightVector(float headingDeg)
{
    const float r = headingDeg * kDegToRad;
    return Vec2(cosf(r), -sinf(r));
}

// center のまわりに時計回りに deg 回す
inline Vec2 rotateClockwise(const Vec2 &p, const Vec2 &center, float deg)
{
    const float r = deg * kDegToRad;
    const float c = cosf(r);
    const float s = sinf(r);
    const float dx = p.x - center.x;
    const float dy = p.y - center.y;
    return Vec2(center.x + dx * c + dy * s, center.y - dx * s + dy * c);
}

// 整数のベクトルを時計回りに 90 度 × quarterTurns 回す（(0,1) 北 → (1,0) 東）
inline void rotateQuarter(int &x, int &y, int quarterTurns)
{
    for (int i = 0; i < (quarterTurns & 3); i++)
    {
        const int nx = y;
        const int ny = -x;
        x = nx;
        y = ny;
    }
}

inline Vec2 rotateQuarter(const Vec2 &v, int quarterTurns)
{
    Vec2 r = v;
    for (int i = 0; i < (quarterTurns & 3); i++)
    {
        r = Vec2(r.y, -r.x);
    }
    return r;
}

inline float headingOf(rcj_maze::Direction dir) { return 90.0f * static_cast<int>(dir); }

inline rcj_maze::Direction nearestDirection(float headingDeg)
{
    const int quarter = static_cast<int>(lroundf(wrap360(headingDeg) / 90.0f)) & 3;
    return static_cast<rcj_maze::Direction>(quarter);
}

// 一番近い 90 度の倍数（連続した角度のまま）
inline float nearestRightAngle(float headingDeg)
{
    return 90.0f * roundf(headingDeg / 90.0f);
}

inline Vec2 directionVector(rcj_maze::Direction dir)
{
    return Vec2(static_cast<float>(rcj_maze::deltaX(dir)), static_cast<float>(rcj_maze::deltaY(dir)));
}

inline int tileIndex(float mm) { return static_cast<int>(lroundf(mm / cfg::kTileMm)); }
inline float tileCenter(int index) { return index * cfg::kTileMm; }
inline Vec2 tileCenter(int x, int y) { return Vec2(tileCenter(x), tileCenter(y)); }

} // namespace geom
