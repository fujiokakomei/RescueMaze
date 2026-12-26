#pragma once

// みつさん特製の探索アルゴリズムを MazeMapper の上で動かす。
// https://note.com/sabamiso_rrsc/n/n06c5941bd80f
//
//   1. 各タイルの訪問回数を数え、隣のタイルのうち訪問回数が一番少ないところへ進む。
//      同じなら 前 > 左 > 右 > 後 の順（直進優先）。まだ行っていないタイルは 0 回。
//   2. 行き止まり: 3 方向がふさがっている（壁・黒・赤・障害物、または 2. で壁とみなした）タイルを壁とみなす。
//      変化がなくなるまで繰り返す。
//   3. フローティングウォール: 「分岐で選ばなかったタイル（記録）」同士と今いるタイルを結ぶ最短経路を求め、
//      どの最短経路にも使われない行ったことのあるタイルを壁とみなす。
//
// 記事に書かれていないところ（ここで決めたこと）:
//   - 記録は、行ったことのあるタイルから通路でつながっている、まだ行っていないタイル全部（= 未探索タイル）。
//     記事の「分岐で選ばなかったタイル」は、どれも行ったことのあるタイルの隣で見えたものなので同じになる。
//   - 記録がなくなったら finished（Mission はスタートへ帰る）。地図に空きがないときも finished。
//   - 隣が全部壁とみなされたときは、MazeMapper の最短経路で一番近い未探索タイルへ向かう（保険）。
//   - 坂・階段は、通り抜けた先のタイルを隣のタイルとして扱う。
//   - 今いるタイルとスタートのタイルは、行き止まりとして壁にしない。
//
// Explorer と違って訪問回数を覚えるので状態を持つ（約 10 KB）。地図を clear() したら reset() を呼ぶ。

#include <array>
#include <stdint.h>

#include "Explorer.hpp"
#include "Mapping.hpp"

// 一度に覚えておける未探索タイルの数。超えたら 2. と 3. を休んで 1. だけで進むよーん
#ifndef RCJ_MAZE_MAX_FRONTIER
#define RCJ_MAZE_MAX_FRONTIER 128
#endif

namespace rcj_maze
{

class FornaxExplorer
{
public:
    static constexpr int kMaxCells = MazeMapper::kMaxCells;
    static constexpr int kMaxFrontier = RCJ_MAZE_MAX_FRONTIER;
    static constexpr int kMaxNodes = kMaxCells + kMaxFrontier;

    struct Options
    {
        bool deadEnd = true; // 2. 行き止まりを壁とみる
        bool prune = true;   // 3. 最短経路に使われないタイルを壁とみなす
        // 記事にない追加: 隣が全部行ったことのあるタイルなら、訪問回数で選ばずに
        // MazeMapper の最短経路で一番近い未探索タイルへ向かう
        bool shortcutWhenVisited = false;
    };

    FornaxExplorer() { reset(); }
    explicit FornaxExplorer(const Options &options) : options_(options) { reset(); }

    // 訪問回数とスタートのタイルを忘れる（地図を clear() したとき）
    void reset();

    // Explorer::decideNextMove と同じ。今いるタイルの壁 walls（前・右・後・左）を地図に書き、次の 1 マスを決める。
    // 前回と違うタイルで呼ばれたら、そのタイルの訪問回数を 1 増やす
    SearchResult decideNextMove(MazeMapper &mazeMapper, const RobotPose &robotPose,
                                const std::array<bool, 4> &walls);

    // home へ帰る次の 1 マス（Explorer と同じ、最短経路）
    SearchResult decideReturnMove(MazeMapper &mazeMapper, const RobotPose &robotPose,
                                  const FloorPosition &home = FloorPosition(0, 0, 0)) const;

    // ---- 状態を見る（テスト・表示用。最後の decideNextMove の時点） ----
    int visitCount(const MazeMapper &mazeMapper, const FloorPosition &position) const;
    bool isVirtualWall(const MazeMapper &mazeMapper, const FloorPosition &position) const;
    int frontierCount() const { return frontierCount_; }
    bool frontierOverflowed() const { return frontierOverflow_; }
    int fallbackCount() const { return fallbacks_; } // 一番近い未探索タイルへ向かった回数（保険・shortcutWhenVisited）
    const Options &options() const { return options_; }
    void setOptions(const Options &options) { options_ = options; }

private:
    static constexpr int16_t kNone = -1;
    static constexpr uint8_t kVirtual = 1; // 壁とみなした
    static constexpr uint8_t kUsed = 2;    // 3. で、どれかの最短経路に使われた
    static constexpr uint8_t kMark = 4;    // 3. で、今の最短経路木で印を付けた

    void buildGraph(const MazeMapper &mazeMapper);
    int frontierNode(const FloorPosition &position, bool add);
    bool isFrontierAt(const FloorPosition &position) const;
    void fillDeadEnds(const MazeMapper &mazeMapper, int here);
    void prune(const MazeMapper &mazeMapper, int here);
    void bfs(int root, const MazeMapper &mazeMapper, int here);
    bool allowed(const MazeMapper &mazeMapper, int node, int here) const;

    Options options_;
    bool started_ = false;
    FloorPosition start_;
    FloorPosition last_;
    int fallbacks_ = 0;

    uint8_t visits_[kMaxCells];  // 地図のタイル番号（MazeMapper::cellIndex）ごとの訪問回数
    uint8_t flags_[kMaxNodes];   // kVirtual など
    int16_t adj_[kMaxNodes][4];  // 隣のノード（0〜: 地図のタイル番号, kMaxCells〜: 未探索タイル）
    FloorPosition frontier_[kMaxFrontier];
    int16_t frontierCount_ = 0;
    bool frontierOverflow_ = false;

    // 最短経路（幅優先探索）の作業用
    int16_t parent_[kMaxNodes];
    int16_t queue_[kMaxNodes];
};

} // namespace rcj_maze
