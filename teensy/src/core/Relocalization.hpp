#pragma once

// 地図がずれたとき（またはLoPで思っていたのと違う場所に置かれたとき）に、
// LiDAR で見た周りの壁と地図を比べて、今どのタイルにいるかを探す（Arduino に依存しない）。
//
//   1. LocalEdgeGrid: 周りのタイルの辺ごとに「壁がある / ない / 分からない」を LiDAR でためる。
//      周りを探索して動いたときも、同じ格子に足していける
//   2. search(): 地図の候補のタイル（と向き）ごとに、見えた辺と地図の壁が合うかを数えて点数にする

#include <stdint.h>

#include "Mapping.hpp"
#include "Scan.hpp"
#include "ScanAnalysis.hpp"

namespace reloc
{

class LocalEdgeGrid
{
public:
    static constexpr int kRadius = 5; // anchor から ±5 タイル

    void clear(int anchorX, int anchorY);
    // (robotX, robotY) から radius タイル以内の辺を scan で見て、証拠を足す
    void observe(const scan::Scan &scan, int robotX, int robotY, int radius);
    // 自分で分かった壁を書き込む（障害物・黒タイルなどで進めなかった辺）
    void addEvidence(int x, int y, rcj_maze::Direction side, const scan::EdgeEvidence &evidence);

    bool contains(int x, int y) const;
    scan::EdgeState state(int x, int y, rcj_maze::Direction side) const;
    scan::EdgeEvidence evidence(int x, int y, rcj_maze::Direction side) const;
    int anchorX() const { return anchorX_; }
    int anchorY() const { return anchorY_; }

    // 証拠のある辺を順に取り出す（index = 0 から、false になるまで）
    bool edgeAt(int index, int &x, int &y, rcj_maze::Direction &side, scan::EdgeState &state) const;

private:
    static constexpr int kWidth = 2 * kRadius + 1;
    bool edgeIndex(int x, int y, rcj_maze::Direction side, bool &east, int &i, int &j) const;

    int anchorX_ = 0;
    int anchorY_ = 0;
    scan::EdgeEvidence east_[kWidth + 1][kWidth];  // タイル (x, y) の EAST 側（x = anchor - R - 1 〜 anchor + R）
    scan::EdgeEvidence north_[kWidth][kWidth + 1]; // タイル (x, y) の NORTH 側
};

struct Candidate
{
    bool valid = false;
    int floor = 0;
    int x = 0;        // ロボットが今いるタイルが、地図ではこのタイル
    int y = 0;
    int rotation = 0; // 世界の向き → 地図の向き（時計回りに 90 度 × rotation）
    float score = 0.0f;
    int matches = 0;
    int mismatches = 0;
};

struct SearchOptions
{
    // 候補の範囲
    bool useRadius = false;     // true: expected のまわり radius タイル（同じ階）だけ / false: 行ったことのあるタイル全部
    int radius = 2;
    bool visitedOnly = true;    // 行ったことのあるタイルだけを候補にする
    bool allRotations = false;  // 向きが分からないときは true（4 方向とも試す）

    // 事前の予想（近いほど点数を上げる）
    int expectedFloor = 0;
    int expectedX = 0;
    int expectedY = 0;
    float distancePenalty = 0.5f; // 1 タイル離れるごとに引く点
    float floorPenalty = 3.0f;
    float rotationPenalty = 3.0f;

    // 今いるタイルが銀色（チェックポイント）に見えている
    bool onSilver = false;
    float checkpointBonus = 3.0f;
};

struct SearchResult
{
    Candidate best;
    Candidate second;
    int evaluated = 0;
};

// grid の観測で、ロボットが今いる世界のタイル (robotX, robotY) が地図のどこかを探す
SearchResult search(const rcj_maze::MazeMapper &map, const LocalEdgeGrid &grid, int robotX, int robotY,
                    const SearchOptions &options);

// 1 つの候補の点数
Candidate evaluate(const rcj_maze::MazeMapper &map, const LocalEdgeGrid &grid, int robotX, int robotY, int floor,
                   int x, int y, int rotation, const SearchOptions &options);

// 今の位置（候補）について、観測と地図の食い違いを数える（ずれの検出用）。
// own: ロボットのいるタイルの辺の食い違い、total: 全部
void countMismatches(const rcj_maze::MazeMapper &map, const LocalEdgeGrid &grid, int robotX, int robotY, int floor,
                     int &own, int &total, int &matches);

} // namespace reloc
