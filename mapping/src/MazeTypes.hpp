#pragma once

#include <stdint.h>

namespace rcj_maze
{

// 絶対方位。スタート時にロボットが向いていた方向を NORTH とする（実際の方位とは関係ない）。
// 座標は x が EAST 向きに +、y が NORTH 向きに +。
enum Direction : uint8_t
{
    NORTH = 0,
    EAST = 1,
    SOUTH = 2,
    WEST = 3
};

// ロボットから見た相対方向。壁情報 std::array<bool, 4> の並び（前・右・後・左）と同じ。
constexpr int kFront = 0;
constexpr int kRight = 1;
constexpr int kBack = 2;
constexpr int kLeft = 3;

// quarterTurns 回だけ右に90°回した方位（負なら左）
constexpr Direction rotate(Direction dir, int quarterTurns)
{
    return static_cast<Direction>((static_cast<int>(dir) + quarterTurns) & 3);
}

constexpr Direction opposite(Direction dir)
{
    return rotate(dir, 2);
}

// 今の向き now から見た相対方向 relative (kFront など) の絶対方位
constexpr Direction relativeToAbsolute(Direction now, int relative)
{
    return rotate(now, relative);
}

// 今の向き now から見て、絶対方位 target がどの相対方向 (kFront など) か
constexpr int absoluteToRelative(Direction now, Direction target)
{
    return (static_cast<int>(target) - static_cast<int>(now)) & 3;
}

// dir へ1マス進んだときの x, y の変化量
constexpr int deltaX(Direction dir)
{
    return dir == EAST ? 1 : (dir == WEST ? -1 : 0);
}

constexpr int deltaY(Direction dir)
{
    return dir == NORTH ? 1 : (dir == SOUTH ? -1 : 0);
}

// (dx, dy) が隣の1マスを指していれば、その方位を dir に入れて true
inline bool directionFromDelta(int dx, int dy, Direction &dir)
{
    if (dx == 1 && dy == 0) { dir = EAST; return true; }
    if (dx == -1 && dy == 0) { dir = WEST; return true; }
    if (dx == 0 && dy == 1) { dir = NORTH; return true; }
    if (dx == 0 && dy == -1) { dir = SOUTH; return true; }
    return false;
}

// 坂・階段の種類。地図の上ではどちらも「別の階へつながる通路」で、
// 走り方を変えられるように種類だけ覚えておく
enum class SlopeKind : uint8_t
{
    Ramp = 0,  // 坂（スロープ）
    Stairs = 1 // 階段
};

// 階と座標。地図に記録できる範囲に合わせて 1 バイトずつ。
// 階はスタートした階が 0 で、1つ上の階が +1、1つ下の階が -1（-8〜7）。
// x, y はスタートしたタイルが (0, 0)（-128〜127）。
struct FloorPosition
{
    int8_t floor = 0;
    int8_t x = 0;
    int8_t y = 0;

    constexpr FloorPosition() = default;

    constexpr FloorPosition(int floorValue, int xValue, int yValue)
        : floor(static_cast<int8_t>(floorValue)),
          x(static_cast<int8_t>(xValue)),
          y(static_cast<int8_t>(yValue))
    {
    }

    constexpr bool operator==(const FloorPosition &other) const
    {
        return floor == other.floor && x == other.x && y == other.y;
    }

    constexpr bool operator!=(const FloorPosition &other) const
    {
        return !(*this == other);
    }
};

struct RobotPose
{
    int floor = 0; // スタートした階が 0。上の階が +1、下の階が -1
    int x = 0;
    int y = 0;
    Direction dir = NORTH;

    FloorPosition position() const
    {
        return FloorPosition(floor, x, y);
    }
};

// 1回分の移動。坂・階段を通るときは、通り抜けた先（別の階）のタイルが to になる。
struct Step
{
    bool valid = false;      // false: 移動できない / 行き先がない
    bool slope = false;      // 坂・階段を通る移動
    Direction dir = NORTH;   // 向くべき絶対方位
    FloorPosition to;        // 移動先
    uint8_t slopeTiles = 0;  // slope のとき、坂・階段が占めるタイル数（1 以上）
    SlopeKind slopeKind = SlopeKind::Ramp; // slope のとき、坂か階段か
};

} // namespace rcj_maze
