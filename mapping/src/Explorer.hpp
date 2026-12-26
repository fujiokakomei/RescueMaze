#pragma once

#include <array>
#include <stdint.h>

#include "Mapping.hpp"

namespace rcj_maze
{

// 次の動き。Forward〜Left の値は相対方向 kFront〜kLeft と同じ
enum class SearchMove : uint8_t
{
    Forward = 0,
    Right = 1,
    Back = 2,
    Left = 3,
    Finished = 4
};

struct SearchResult
{
    SearchMove move = SearchMove::Finished; // 今の向きから見た進む向き
    bool finished = true;                   // true: もう行くところがない（探索完了 / 帰還完了 / 経路なし）
    bool nextIsSlope = false;               // 地図に登録済みの坂・階段を通る
    Direction absoluteDirection = NORTH;    // 進む絶対方位
    int nextFloor = 0;                      // 移動先（坂なら坂を通り抜けた先のタイル）
    int nextX = 0;
    int nextY = 0;
    int slopeTiles = 0;                     // nextIsSlope のとき、坂・階段が占めるタイル数
    SlopeKind slopeKind = SlopeKind::Ramp;  // nextIsSlope のとき、坂か階段か
};

// 探索の判断。状態を持たないので、何個作っても RAM は使わない
class Explorer
{
public:
    // 今いるタイルの壁 walls（前・右・後・左）を地図に書き込み、次に進む1マスを決める。
    //   1. 隣に未探索のタイルがあれば、右 → 前 → 左 → 後 の順で選ぶ（右手法）
    //   2. なければ、行ったことのあるタイルだけを通って一番近い未探索タイルへ向かう
    //   3. どこにも行けなければ finished
    // 地図に空きがない（MazeMapper::canExplore() が false）ときも finished
    SearchResult decideNextMove(MazeMapper &mazeMapper, const RobotPose &robotPose,
                                const std::array<bool, 4> &walls) const;

    // home（スタートタイル）へ帰る次の1マス。毎回作り直すので、途中で地図が変わっても大丈夫。
    // 着いている、または帰れないときは finished
    SearchResult decideReturnMove(MazeMapper &mazeMapper, const RobotPose &robotPose,
                                  const FloorPosition &home = FloorPosition(0, 0, 0)) const;

    // 状態を持たないので何もしない（FornaxExplorer と同じ呼び方にするため）
    void reset() {}

    static SearchResult makeResult(const RobotPose &robotPose, const Step &step);
};

} // namespace rcj_maze
