#pragma once

// テスト・動作確認用の仮想迷路。モーターもセンサーも使わずに、Explorer で探索して帰るまでを試せる。
// ヘッダだけでできているので、include しなければファームウェアの大きさは変わらない。

#include <array>
#include <stdint.h>
#include <string.h>

#include "Explorer.hpp"
#include "FornaxExplorer.hpp"

namespace rcj_maze
{
namespace sim
{

// 迷路の書き方（1階分 = 文字列の配列）
//
//   "+-+-+-+"   タイル (列 c, 行 r) は文字の (2c+1, 2r+1)。上が NORTH
//   "|S  B|"    タイルの間の '-' と '|' が壁、' ' が通路（'+' は角）
//   "+ +-+ +"   タイル: ' ' 普通, 'S' スタート（全部の階で1つ）, '#' 黒, 'R' 赤,
//   "|  /  |"           'B' 青, 'C' チェックポイント, '/' 坂・階段
//   "+-+-+-+"
//
// 階は下の階から順に並べる。どの階も同じ大きさで書き、同じ文字の位置が同じ座標になるようにする。
// 'S' のある階が 0 で、その上の階が 1、下の階が -1（ロボット・地図と同じ番号）。
// 坂・階段は SlopeSpec で指定し、坂のタイルはつながっている両方の階で '/' と書く。
struct SlopeSpec
{
    int x;           // 坂の最初のタイル（fromFloor 側の入口の1つ先）の座標。スタートが (0, 0)
    int y;
    int fromFloor;   // dir へ進んで坂に入る側の階
    Direction dir;   // 坂のタイルは (x, y) から dir 方向に tiles 枚並ぶ
    int toFloor;     // 坂を抜けた先の階（逆向きに進むと fromFloor へ戻る）
    int tiles = 1;   // 坂が占めるタイル数
    SlopeKind kind = SlopeKind::Ramp;
};

enum class MoveOutcome : uint8_t
{
    Ok,
    Checkpoint,
    Blue,
    Red,   // 入らずに止まる
    Black, // 入らずに止まる
    Slope, // 坂・階段を通り抜けた
    Crash  // 壁や坂の横にぶつかった
};

// 坂・階段を通り抜けたときに、ロボットが測れること（ジャイロの傾きと進んだ距離）
struct SlopePassage
{
    int levelChange = 0; // 上った: +1、下った: -1
    int tiles = 0;       // 坂が占めていたタイル数
    SlopeKind kind = SlopeKind::Ramp;
};

class World
{
public:
    static constexpr int kMaxTiles = 4096; // 全フロアのタイル数の上限（到達可能タイルの計算用）

    World(const char *const *const *floors, int floorCount, int rowCount,
          const SlopeSpec *slopes = nullptr, int slopeCount = 0)
        : floors_(floors), floorCount_(floorCount), rowCount_(rowCount),
          slopes_(slopes), slopeCount_(slopeCount)
    {
        columnCount_ = rowCount > 0 && floorCount > 0 ? static_cast<int>(strlen(floors[0][0])) : 0;
        for (int index = floorCount_ - 1; index >= 0; index--)
        {
            for (int row = 0; row < rowCount_; row++)
            {
                const char *start = strchr(floors[index][row], 'S');
                if (start != nullptr)
                {
                    startIndex_ = index;
                    startColumn_ = static_cast<int>(start - floors[index][row]);
                    startRow_ = row;
                }
            }
        }
    }

    int lowestFloor() const { return -startIndex_; }
    int highestFloor() const { return floorCount_ - 1 - startIndex_; }

    // 本当にあるタイルの文字。迷路の外は '\0'
    char tile(int floor, int x, int y) const
    {
        return charAt(floor, startColumn_ + 2 * x, startRow_ - 2 * y);
    }

    bool isTile(int floor, int x, int y) const
    {
        return tile(floor, x, y) != '\0';
    }

    bool hasWall(int floor, int x, int y, Direction dir) const
    {
        return charAt(floor, startColumn_ + 2 * x + deltaX(dir), startRow_ - 2 * y - deltaY(dir)) != ' ';
    }

    // ロボットから見た 前・右・後・左 の壁（Walls::readWall() の代わり）
    std::array<bool, 4> senseWalls(const RobotPose &pose) const
    {
        std::array<bool, 4> walls{};
        for (int relative = 0; relative < 4; relative++)
        {
            walls[relative] = hasWall(pose.floor, pose.x, pose.y, relativeToAbsolute(pose.dir, relative));
        }
        return walls;
    }

    // pose.dir へ1マス進む（ControlRobot::moveForwardOneBlock() の代わり）。
    // 坂・階段なら通り抜けた先まで進み、passage に上り下りとタイル数を入れる。
    // 赤・黒・ぶつかったときは動かない
    MoveOutcome forward(RobotPose &pose, SlopePassage *passage = nullptr) const
    {
        if (hasWall(pose.floor, pose.x, pose.y, pose.dir))
        {
            return MoveOutcome::Crash;
        }

        const int nextX = pose.x + deltaX(pose.dir);
        const int nextY = pose.y + deltaY(pose.dir);
        const SlopeSpec *slope = slopeAt(pose.floor, nextX, nextY);
        if (slope != nullptr)
        {
            const int lastX = slope->x + deltaX(slope->dir) * (slope->tiles - 1);
            const int lastY = slope->y + deltaY(slope->dir) * (slope->tiles - 1);
            const int fromFloor = pose.floor;
            if (pose.floor == slope->fromFloor && pose.dir == slope->dir &&
                nextX == slope->x && nextY == slope->y)
            {
                pose.floor = slope->toFloor;
                pose.x = lastX + deltaX(pose.dir);
                pose.y = lastY + deltaY(pose.dir);
            }
            else if (pose.floor == slope->toFloor && pose.dir == opposite(slope->dir) &&
                     nextX == lastX && nextY == lastY)
            {
                pose.floor = slope->fromFloor;
                pose.x = slope->x + deltaX(pose.dir);
                pose.y = slope->y + deltaY(pose.dir);
            }
            else
            {
                return MoveOutcome::Crash; // 坂の横や途中から入ろうとした
            }
            if (passage != nullptr)
            {
                passage->levelChange = pose.floor > fromFloor ? 1 : -1;
                passage->tiles = slope->tiles;
                passage->kind = slope->kind;
            }
            return MoveOutcome::Slope;
        }

        const char next = tile(pose.floor, nextX, nextY);
        switch (next)
        {
        case '\0':
        case '/':
            return MoveOutcome::Crash;
        case '#':
            return MoveOutcome::Black;
        case 'R':
            return MoveOutcome::Red;
        default:
            break;
        }

        pose.x = nextX;
        pose.y = nextY;
        if (next == 'B')
        {
            return MoveOutcome::Blue;
        }
        return next == 'C' ? MoveOutcome::Checkpoint : MoveOutcome::Ok;
    }

    // スタートから行けるタイルの数（黒・赤・坂のタイルは数えない）
    int countReachable() const
    {
        uint8_t reached[kMaxTiles / 8] = {};
        if (tileIndex(0, 0, 0) < 0)
        {
            return 0;
        }
        setBit(reached, tileIndex(0, 0, 0));

        int count = 1;
        for (bool changed = true; changed;)
        {
            changed = false;
            for (int floor = lowestFloor(); floor <= highestFloor(); floor++)
            {
                for (int y = minY(); y <= maxY(); y++)
                {
                    for (int x = minX(); x <= maxX(); x++)
                    {
                        const int index = tileIndex(floor, x, y);
                        if (index < 0 || !getBit(reached, index))
                        {
                            continue;
                        }
                        for (int d = 0; d < 4; d++)
                        {
                            RobotPose pose;
                            pose.floor = floor;
                            pose.x = x;
                            pose.y = y;
                            pose.dir = static_cast<Direction>(d);
                            const MoveOutcome outcome = forward(pose);
                            const int next = tileIndex(pose.floor, pose.x, pose.y);
                            if (outcome == MoveOutcome::Crash || next < 0 || getBit(reached, next))
                            {
                                continue;
                            }
                            setBit(reached, next);
                            count++;
                            changed = true;
                        }
                    }
                }
            }
        }
        return count;
    }

private:
    char charAt(int floor, int column, int row) const
    {
        const int index = floor + startIndex_;
        if (index < 0 || index >= floorCount_ || row < 0 || row >= rowCount_ || column < 0)
        {
            return '\0';
        }
        const char *line = floors_[index][row];
        return column < static_cast<int>(strlen(line)) ? line[column] : '\0';
    }

    // (x, y) を坂のタイルにしている、floor の階につながる坂
    const SlopeSpec *slopeAt(int floor, int x, int y) const
    {
        for (int i = 0; i < slopeCount_; i++)
        {
            const SlopeSpec &slope = slopes_[i];
            if (slope.fromFloor != floor && slope.toFloor != floor)
            {
                continue;
            }
            for (int k = 0; k < slope.tiles; k++)
            {
                if (slope.x + deltaX(slope.dir) * k == x && slope.y + deltaY(slope.dir) * k == y)
                {
                    return &slopes_[i];
                }
            }
        }
        return nullptr;
    }

    int minX() const { return -(startColumn_ / 2); }
    int maxX() const { return (columnCount_ - 2 - startColumn_) / 2; }
    int minY() const { return -((rowCount_ - 2 - startRow_) / 2); }
    int maxY() const { return startRow_ / 2; }

    int tileIndex(int floor, int x, int y) const
    {
        if (!isTile(floor, x, y))
        {
            return -1;
        }
        const int width = maxX() - minX() + 1;
        const int height = maxY() - minY() + 1;
        const int index = ((floor + startIndex_) * height + (y - minY())) * width + (x - minX());
        return index < kMaxTiles ? index : -1;
    }

    static bool getBit(const uint8_t *bits, int index) { return (bits[index >> 3] >> (index & 7)) & 1; }
    static void setBit(uint8_t *bits, int index) { bits[index >> 3] |= static_cast<uint8_t>(1u << (index & 7)); }

    const char *const *const *floors_;
    int floorCount_;
    int rowCount_;
    int columnCount_ = 0;
    int startIndex_ = 0; // 'S' のある階の、floors の中の番号
    int startColumn_ = 1;
    int startRow_ = 1;
    const SlopeSpec *slopes_;
    int slopeCount_;
};

struct RunResult
{
    bool explored = false;     // 探索が finished まで進んだ
    bool returnedHome = false; // スタートタイルに戻って終わった
    int searchMoves = 0;       // 探索中の移動回数
    int returnMoves = 0;       // 帰還中の移動回数
    int crashes = 0;           // 壁・坂の横にぶつかる移動をしようとした回数（0 でないとおかしい）
    int slopeDetections = 0;   // 前進中に坂・階段を見つけた回数（登録済みの坂を普通に前進で通ってもここが増える）
    int wrongArrivals = 0;     // 予定と違うタイルに着いた回数（0 でないとおかしい）
    int lowestFloor = 0;       // 行った階の範囲
    int highestFloor = 0;
};

// 1手ごとに呼ばれる（デバッグ表示用）。returning は帰還中なら true
using StepCallback = void (*)(const RobotPose &pose, const SearchResult &result, bool returning, void *user);

// main.cpp と同じ流れで、探索してからスタートへ帰る。
// explorer は Explorer（右手法 + 一番近い未探索タイル）か FornaxExplorer（訪問回数・直進優先）
template <class ExplorerT>
RunResult runWith(ExplorerT &explorer, const World &world, MazeMapper &mazeMapper, int maxMoves = 2000,
                  StepCallback onStep = nullptr, void *user = nullptr)
{
    RunResult result;
    RobotPose pose;
    bool returning = false;
    mazeMapper.clear();
    explorer.reset();

    while (result.searchMoves + result.returnMoves < maxMoves)
    {
        const SearchResult next = returning
            ? explorer.decideReturnMove(mazeMapper, pose)
            : explorer.decideNextMove(mazeMapper, pose, world.senseWalls(pose));
        if (onStep != nullptr)
        {
            onStep(pose, next, returning, user);
        }

        if (next.finished)
        {
            if (returning)
            {
                break;
            }
            result.explored = true;
            returning = true;
            continue;
        }

        (returning ? result.returnMoves : result.searchMoves)++;
        pose.dir = next.absoluteDirection; // その場で回転
        const FloorPosition from = pose.position();
        SlopePassage passage;
        const MoveOutcome outcome = world.forward(pose, &passage);

        switch (outcome)
        {
        case MoveOutcome::Crash:
            result.crashes++;
            return result;
        case MoveOutcome::Black:
            mazeMapper.markBlack(from.floor, from.x + deltaX(pose.dir), from.y + deltaY(pose.dir));
            break;
        case MoveOutcome::Red:
            mazeMapper.markRed(from.floor, from.x + deltaX(pose.dir), from.y + deltaY(pose.dir));
            break;
        case MoveOutcome::Blue:
            mazeMapper.markBlue(pose.floor, pose.x, pose.y);
            break;
        case MoveOutcome::Checkpoint:
            mazeMapper.markCheckpoint(pose.floor, pose.x, pose.y);
            break;
        case MoveOutcome::Slope:
            if (!next.nextIsSlope)
            {
                // 前進中に坂を見つけた（main.cpp の registerDetectedSlope()）。
                // ロボットに分かるのは、上ったか下ったかと、坂のタイル数と、坂か階段か
                result.slopeDetections++;
                const int toFloor = from.floor + passage.levelChange;
                if (mazeMapper.addSlope(from, pose.dir, toFloor, passage.tiles, passage.kind) != pose.position())
                {
                    result.wrongArrivals++;
                }
            }
            else if (next.slopeTiles != passage.tiles || next.slopeKind != passage.kind)
            {
                result.wrongArrivals++; // 地図の坂と本当の坂が違う
            }
            if (!returning)
            {
                mazeMapper.updateMap(pose, world.senseWalls(pose));
            }
            break;
        case MoveOutcome::Ok:
            break;
        }

        const bool stopped = outcome == MoveOutcome::Black || outcome == MoveOutcome::Red;
        const bool detectedSlope = outcome == MoveOutcome::Slope && !next.nextIsSlope;
        if (!stopped && !detectedSlope &&
            (pose.floor != next.nextFloor || pose.x != next.nextX || pose.y != next.nextY))
        {
            result.wrongArrivals++;
        }
        if (pose.floor < result.lowestFloor) result.lowestFloor = pose.floor;
        if (pose.floor > result.highestFloor) result.highestFloor = pose.floor;
    }

    result.returnedHome = returning && pose.floor == 0 && pose.x == 0 && pose.y == 0;
    return result;
}

// Explorer（右手法）で探索して帰る
inline RunResult run(const World &world, MazeMapper &mazeMapper, int maxMoves = 2000,
                     StepCallback onStep = nullptr, void *user = nullptr)
{
    Explorer explorer;
    return runWith(explorer, world, mazeMapper, maxMoves, onStep, user);
}

} // namespace sim
} // namespace rcj_maze
