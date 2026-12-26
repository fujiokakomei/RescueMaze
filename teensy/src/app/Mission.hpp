#pragma once

// 競技の進め方。
//
//   WaitingStart --(ボタン)--> Exploring --(探索完了 / 帰る時間)--> Returning --(スタートに着いた)--> Finished
//        Exploring / Returning --(ボタン = LoP)--> Paused --(ボタン)--> 最後のチェックポイントから再開
//
// 1 タイルごとに:
//   1. 止まって LiDAR で周りを見る（同時に向き・位置を直す）
//   2. 見えた壁と地図を比べて、地図がずれていないか調べる（ずれていたら座標を探し直す）
//   3. 今いるタイルの壁を地図に書き、Explorer か FornaxExplorer（cfg::kExplorer）で次の 1 マスを決める
//   4. 回って進む（後ろのタイルに行ったことがあれば、回らずに後退する）
//   5. 結果（黒・赤・障害物・壁・坂・青・チェックポイント）を地図に書く

#include <array>

#include "Explorer.hpp"
#include "FornaxExplorer.hpp"
#include "Mapping.hpp"
#include "Robot.hpp"
#include "../core/Relocalization.hpp"

namespace app
{

class Mission
{
public:
    explicit Mission(Robot &robot) : robot_(robot) {}

    void begin();
    // Arduino の loop() から呼ぶ
    void loop();

private:
    enum class State : uint8_t
    {
        WaitingStart,
        Exploring,
        Returning,
        Paused,
        Finished
    };
    static const char *stateName(State state);

    void setState(State state);
    void startRun();
    void enterPause();
    void resumeFromLoP();

    // 1 タイル分の判断と移動
    void step();
    // 今いるタイルの壁（前・右・後・左）。observe() でためた点群から
    std::array<bool, 4> wallsHere() const;
    // 地図のずれを調べる。座標を探し直したら true（もう一度周りを見直す）
    bool checkDrift();
    // 周りの壁から座標を探し直す。採用できる候補が見つかれば true
    bool relocalize(bool afterLoP);
    bool exploreForRelocalization(int &worldX, int &worldY, int *triedX, int *triedY, int &triedCount);
    void applyCandidate(const reloc::Candidate &candidate, int worldX, int worldY);

    void executeMove(const rcj_maze::SearchResult &next);
    void afterArrival(const rcj_maze::SearchResult &next, const rcj_maze::FloorPosition &from, rcj_maze::Direction dir,
                      const DriveOutcome &outcome);
    // 坂ではない複数タイルの移動（すぐ降りる階段など）で通ったタイルを地図に書く
    void mapPassedTiles(const rcj_maze::FloorPosition &from, rcj_maze::Direction dir, int tiles);
    bool canReverse(const rcj_maze::SearchResult &next) const;
    bool timeToReturn();
    // 世界座標と地図の座標をそろえる（坂を通って階が変わったときなど）
    void moveWorldTo(const rcj_maze::FloorPosition &position);
    void syncPose();
    void printMap();

    Robot &robot_;
    rcj_maze::MazeMapper map_;
    rcj_maze::Explorer explorer_;
    rcj_maze::FornaxExplorer fornax_; // 訪問回数を覚える（約 10 KB）
    rcj_maze::RobotPose pose_;
    rcj_maze::FloorPosition home_;
    rcj_maze::FloorPosition lastCheckpoint_;
    reloc::LocalEdgeGrid grid_;

    State state_ = State::WaitingStart;
    State resumeState_ = State::Exploring;
    bool started_ = false;
    uint32_t runStartMs_ = 0;
    int driftCooldown_ = 0; // 座標を探し直したあと、ずれの検出を休むタイル数
};

} // namespace app
