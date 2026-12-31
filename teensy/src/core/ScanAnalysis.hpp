#pragma once

// LiDAR の点群（世界座標）から、迷路の格子に合わせて分かることを計算する。
//
// 迷路の壁はどれも格子線（x = 300k + 150 や y = 300k + 150）の上にある。
// なので地図を知らなくても、点群を格子に重ねれば「向きのずれ」と「位置のずれ（格子1つ分未満）」が分かる。

#include <stdint.h>

#include "Geometry.hpp"
#include "Scan.hpp"

namespace scan
{

// ---- 向き -----------------------------------------------------------------

struct HeadingEstimate
{
    bool valid = false;
    float correctionDeg = 0.0f; // 今の heading にこれを足すと、壁が東西・南北にそろう
    int support = 0;            // 使った点の数
    float peakRatio = 0.0f;     // 一番そろったときの鋭さ / 平均（大きいほど確か）
};

// robot のまわりに点群を回して、壁が x 軸・y 軸に一番そろう角度を探す（±searchDeg の範囲）
HeadingEstimate estimateHeading(const Scan &scan, const geom::Vec2 &robot, float searchDeg);

// ---- 位置 -----------------------------------------------------------------

struct OffsetEstimate
{
    bool validX = false;
    bool validY = false;
    float dx = 0.0f; // 今の位置にこれを足すと、壁が格子線の上に来る
    float dy = 0.0f;
    int supportX = 0;
    int supportY = 0;
};

// 点群を robot のまわりに headingCorrectionDeg 回したうえで、壁の面が格子線の上に来るようにずらす量を求める。
// ずれは ±gateMm の中だけを探す
OffsetEstimate estimateOffset(const Scan &scan, const geom::Vec2 &robot, float headingCorrectionDeg, float gateMm);

// ---- 壁 -------------------------------------------------------------------

enum class EdgeState : uint8_t
{
    Unknown,
    Open,
    Wall
};

struct EdgeEvidence
{
    int hits = 0;   // 壁の面の上にあった点の数
    int passes = 0; // その辺を通り抜けた光線の数

    EdgeState state() const;
    EdgeEvidence &operator+=(const EdgeEvidence &o)
    {
        hits += o.hits;
        passes += o.passes;
        return *this;
    }
};

// タイル (tx, ty) の side 側の辺（タイルの境目）に壁があるか
EdgeEvidence observeEdge(const Scan &scan, int tx, int ty, rcj_maze::Direction side);

// ---- 障害物 ---------------------------------------------------------------

struct Passage
{
    enum class Kind : uint8_t
    {
        Clear,   // 何もない
        Shift,   // 障害物があるが、横にずれれば通れる（lateralMm）
        Blocked, // 障害物で通れない
        Wall     // 目の前に壁がある（地図の壁が間違っていた）
    };
    Kind kind = Kind::Clear;
    float lateralMm = 0.0f; // 進む向きから見て右が +。タイルの中心線からずらす量
    int obstaclePoints = 0;
    // 次のタイルの奥に、横いっぱいの平らな面が見える。急な上り坂か、行き止まりの障害物か、まだ分からない。
    // kind はその面より手前だけで決めている（手前に何もなければ Clear）
    bool rampAhead = false;
};

// start（今いるタイルの中心）から travel（単位ベクトル）の向きへ 1 タイル進めるか
Passage analyzePassage(const Scan &scan, const geom::Vec2 &start, const geom::Vec2 &travel);

// 坂かもしれない面（rampAhead）へ along [mm] 進んだとき、坂ではなく障害物だったと分かったか。
// 坂なら、面に着く前に機体が傾きはじめている
inline bool rampTurnedOutObstacle(bool rampAhead, float along, float pitchDeg)
{
    return rampAhead && along >= cfg::kRampDecideMm && geom::absf(pitchDeg) < cfg::kTiltExitDeg;
}

// center から radius 以内にある点の数（その場で旋回して角がぶつからないか）
int countPointsWithin(const Scan &scan, const geom::Vec2 &center, float radius);

// from から dir（単位ベクトル）の向きにある一番近い点までの距離。幅 ±halfWidth の帯の中だけ。なければ -1
float rayDistance(const Scan &scan, const geom::Vec2 &from, const geom::Vec2 &dir, float halfWidth, float maxDistance);

// ---- 被災者のいる壁 -------------------------------------------------------

struct WallSlot
{
    bool valid = false;
    int x = 0; // 壁のこちら側（ロボットのいる側）のタイル
    int y = 0;
    rcj_maze::Direction side = rcj_maze::NORTH;
};

// viewer から見た壁の上の点 hit が、どのタイルのどの辺の壁か
WallSlot wallSlotAt(const geom::Vec2 &viewer, const geom::Vec2 &hit);

} // namespace scan
