#pragma once

#include <array>
#include <stdint.h>

#include "MazeTypes.hpp"

// ---- 容量（platformio.ini の build_flags で -D RCJ_MAZE_MAX_CELLS=300 のように変えられる） ----

// 地図に記録できるタイル数（全フロア合計）。1タイルあたり 5 バイト + 経路探索用に 3 バイト。
// 記録されるのは「行ったタイル」「黒・赤タイル」「坂のタイル」だけで、まだ行っていない周りのタイルは入らない。
#ifndef RCJ_MAZE_MAX_CELLS
#define RCJ_MAZE_MAX_CELLS 512
#endif

// 記録できる坂・階段の数
#ifndef RCJ_MAZE_MAX_SLOPES
#define RCJ_MAZE_MAX_SLOPES 8
#endif

// 1つの坂・階段が占めるタイル数として想定する最大値。
// 坂を見つけたときに記録できるように、地図の空きをこの分（2 階分）残して探索をやめる。
// これより長い坂も、地図に空きがあれば記録できる
#ifndef RCJ_MAZE_MAX_SLOPE_TILES
#define RCJ_MAZE_MAX_SLOPE_TILES 4
#endif

#ifdef RCJ_MAZE_FLOOR_COUNT
#warning "RCJ_MAZE_FLOOR_COUNT は使わなくなりました（階は -8〜7 のどれでも使えます）"
#endif

namespace rcj_maze
{

// 地図の1タイル。4 バイト。
// 変更は MazeMapper の関数から行う（findCell() は読み取り専用のポインタを返す）。
struct Cell
{
    int8_t x;
    int8_t y;
    uint8_t walls : 4;        // bit n が Direction n の壁
    uint8_t visited : 1;      // 行ったことがある
    uint8_t slope : 1;        // 坂・階段が占めるタイル。横からは出入りできない
    uint8_t isBlack : 1;      // 侵入禁止
    uint8_t isRed : 1;        // Dangerous Zone 入口。入らない
    int8_t floor : 4;         // 階（-8〜7。スタートした階が 0）
    uint8_t isBlue : 1;       // 5秒停止。経路のコストを大きくする
    uint8_t isCheckpoint : 1;
    uint8_t isDropped : 1;    // このタイルでレスキューキットを投下済み
    uint8_t isBlocked : 1;    // 障害物で通れない。黒タイルと同じく入らない

    bool hasWall(Direction dir) const
    {
        return ((walls >> dir) & 1u) != 0;
    }

    FloorPosition position() const
    {
        return FloorPosition(floor, x, y);
    }
};

static_assert(sizeof(Cell) == 4, "Cell は 4 バイトに収める");

// 坂・階段。from から dir へ進むと、坂のタイル tiles 枚（from の1つ先から dir 方向に並ぶ）を通って、
// to（別の階。from から tiles + 1 マス先）に着く。逆向き（to から opposite(dir) へ進む）も同じ坂を通る。
struct Slope
{
    FloorPosition from;
    FloorPosition to;
    Direction dir;
    uint8_t tiles;  // 坂・階段が占めるタイル数（1 以上）
    SlopeKind kind;
};

class MazeMapper
{
public:
    static constexpr int kMaxCells = RCJ_MAZE_MAX_CELLS;
    static constexpr int kMaxSlopes = RCJ_MAZE_MAX_SLOPES;
    static constexpr int kMaxSlopeTiles = RCJ_MAZE_MAX_SLOPE_TILES;
    static constexpr int kMinFloor = -8; // Cell::floor（4 ビット）に入る範囲
    static constexpr int kMaxFloor = 7;

    // 経路のコスト（小さい経路ほど優先）
    static constexpr uint16_t kStepCost = 1;    // 普通の1マス
    static constexpr uint16_t kBlueCost = 100;  // 青タイルに入る（5秒止まるので避ける）
    static constexpr uint16_t kSlopeCost = 200; // 坂・階段の1タイルあたり（1タイルの坂は旧版の 坂セル 100 + フロアリンク 100 と同じ）

    // 障害物で進めなかった所（markObstacle）は、ほかに道がないときだけ通る
    static constexpr uint16_t kRetryCost = 5000;   // 前に通れた所。測り方の誤差かもしれないので、もう一度試す
    static constexpr uint16_t kNoPassCost = 20000; // 一度も通れていない所。目的地へほかの行き方がないときの最後の手段

    static constexpr int kReservedCells = 1 + 2 * kMaxSlopeTiles; // canExplore() 参照

    MazeMapper();

    // ---- 座標の計算 ----
    static void moveForward(int &x, int &y, Direction dir, int tiles = 1);
    static void moveBackward(int &x, int &y, Direction dir, int tiles = 1);
    static void turnRight(Direction &dir);
    static void turnLeft(Direction &dir);

    // ---- 地図を見る ----
    void clear();
    const Cell *findCell(int floor, int x, int y) const; // 地図にない場合は nullptr。ポインタは clear() まで有効
    const Cell *findCell(const FloorPosition &position) const;
    bool isDropped(int floor, int x, int y) const;
    int cellCount() const { return cellCount_; }
    const Cell &cellAt(int index) const { return cells_[index]; } // 0 <= index < cellCount()
    int slopeCount() const { return slopeCount_; }
    const Slope &slopeAt(int index) const { return slopes_[index]; } // 0 <= index < slopeCount()
    const Slope *findSlope(const FloorPosition &position, Direction dir) const; // position から dir へ進むと通る坂・階段
    // position のタイルの番号（cellAt() の index）。地図になければ -1。番号は clear() まで変わらない
    int cellIndex(const FloorPosition &position) const { return indexOf(position); }

    // セル数・坂の数が上限を超えて記録できなかったことがあれば true
    bool overflowed() const { return overflowed_; }
    // 新しいタイルへ探索に行けるだけの空きがあるか。
    // 着いたタイルと、そこで見つかるかもしれない坂のタイル（kMaxSlopeTiles 枚 × 2 階分）を残しておく。
    // 空きがなくなると Explorer は探索を終えて帰還に移る（行ったタイルは全部地図にあるので帰れる）
    bool canExplore() const { return cellCount_ + kReservedCells <= kMaxCells; }

    // position から dir へ1マス進んだ先（坂・階段の入口なら、通り抜けた先）。壁などは見ない
    Step adjacent(const FloorPosition &position, Direction dir) const;
    // 地図上で position から dir へ進めるならその移動、進めなければ valid = false。
    // 壁、坂・階段のタイルへの横からの出入り、黒・赤タイル、障害物で進めなかった所は進めない
    Step stepFrom(const FloorPosition &position, Direction dir) const;
    // まだ行っておらず、行ってもよいタイルか（探索の目的地になるタイル）
    bool isUnexplored(const FloorPosition &position) const;
    // position の dir 側の壁について地図で分かっていること。
    // 1: 壁がある, 0: 壁がない, -1: 分からない（そのタイルにも隣のタイル（同じ階）にも行っていない）
    int knownWall(const FloorPosition &position, Direction dir) const;
    // position から dir へ、障害物で進めなかった（どちら側から記録しても同じ）
    bool isNoPass(const FloorPosition &position, Direction dir) const;

    // ---- 地図を更新する ----
    // 今いるタイルを行ったことにして、壁を書き込む。sense は今の向き dir から見た 前・右・後・左
    void updateMap(int floor, int x, int y, Direction dir, const std::array<bool, 4> &sense);
    void updateMap(const RobotPose &pose, const std::array<bool, 4> &sense);
    // 壁を書き込む。隣のタイル（同じ階）が地図にあれば、そちら側の壁もそろえる
    void setWall(int floor, int x, int y, Direction dir, bool exists);
    void markVisited(int floor, int x, int y, bool value = true);
    void markBlack(int floor, int x, int y, bool value = true);
    void markRed(int floor, int x, int y, bool value = true);
    void markBlue(int floor, int x, int y, bool value = true);
    void markCheckpoint(int floor, int x, int y, bool value = true);
    void markDropped(int floor, int x, int y, bool value = true);
    // 障害物で通れないタイル（黒タイルと同じく、経路に使わず探索もしない）
    void markBlocked(int floor, int x, int y, bool value = true);
    // from から dir へ、障害物で進めなかった。
    // 行ったことのないタイルなら markBlocked と同じ。行ったことのあるタイルや坂の先は、ほかの側からは
    // 入れるので、その間だけを通れないことにする（タイルごとふさぐと、帰り道がなくなることがある）
    void markObstacle(const FloorPosition &from, Direction dir);
    // from から dir へ進めた（坂・階段なら addSlope() の後に呼ぶ）。障害物の印は消す
    void markPassed(const FloorPosition &from, Direction dir);

    // from から dir へ進んで、tiles 枚のタイルを占める坂（kind が Stairs なら階段）を通り、
    // toFloor の階に着いたことを記録して、着いたタイルを返す。
    // 坂のタイル（from の 1〜tiles マス先）は両方の階で slope になり、着くのは from の tiles + 1 マス先。
    // 1つ上の階へ上ったなら toFloor = from.floor + 1、下ったなら from.floor - 1。
    // 同じ坂が登録済みなら登録はせず、その坂の反対側を返す。
    // 記録できないとき（坂の数が上限など）も、坂を通り抜けた先の座標は返す
    FloorPosition addSlope(const FloorPosition &from, Direction dir, int toFloor, int tiles = 1,
                           SlopeKind kind = SlopeKind::Ramp);

    // ---- 経路探索（行ったことのあるタイルだけを通る） ----
    // 障害物で進めなかった所は避ける。ほかに道がなければ、前に通れた所をもう一度試す（kRetryCost）。
    // それでも goal に行けないときは、一度も通れていない所も試す（kNoPassCost）
    // start から goal へ向かう最初の1手。着いている・行けないときは valid = false
    Step nextStepTo(const FloorPosition &start, const FloorPosition &goal);
    // start から一番近い（コスト最小の）未探索タイルへ向かう最初の1手。なければ valid = false
    Step nextStepToUnexplored(const FloorPosition &start);
    // start から goal までの経路のタイル数（start と goal を含む）。行けなければ 0。
    // path が nullptr でなく、タイル数が maxLength 以下なら path に経路を書き込む
    int shortestPath(const FloorPosition &start, const FloorPosition &goal,
                     FloorPosition *path = nullptr, int maxLength = 0);

private:
    static bool inRange(int floor, int x, int y);
    int indexOf(int floor, int x, int y) const;
    int indexOf(const FloorPosition &position) const;
    int findOrCreate(int floor, int x, int y);
    Cell *editableCell(int floor, int x, int y, bool create);
    int previousIndex(int index) const;
    void setWallAt(int index, Direction dir, bool exists);
    bool tryStep(int fromIndex, Direction dir, Step &step, int &toIndex) const;
    uint16_t stepCost(const Step &step, int toIndex) const;
    bool edgeFlag(int fromIndex, Direction dir, int toIndex, int flag) const;
    void setEdgeFlag(int fromIndex, Direction dir, int toIndex, int flag, bool value);
    int plan(const FloorPosition &start, const FloorPosition *goal, Step &firstStep,
             FloorPosition *path, int maxLength);

    // edges_ の種類。値は、向き 4 つ分のビットの始まり
    static constexpr int kEdgeNoPass = 0; // 障害物で進めなかった
    static constexpr int kEdgePassed = 4; // 進めたことがある

    Cell cells_[kMaxCells];
    uint8_t edges_[kMaxCells]; // タイルの 4 辺の記録（壁と違い、updateMap() で上書きされない）
    Slope slopes_[kMaxSlopes];
    int16_t cellCount_ = 0;
    uint8_t slopeCount_ = 0;
    bool overflowed_ = false;

    // 経路探索の作業用（1タイルあたり 3 バイト）
    uint16_t cost_[kMaxCells];
    uint8_t searchState_[kMaxCells];
};

static_assert(MazeMapper::kMaxCells > MazeMapper::kReservedCells && MazeMapper::kMaxCells <= 32767, "RCJ_MAZE_MAX_CELLS が範囲外");
static_assert(MazeMapper::kMaxSlopes >= 1 && MazeMapper::kMaxSlopes <= 255, "RCJ_MAZE_MAX_SLOPES が範囲外");
static_assert(MazeMapper::kMaxSlopeTiles >= 1 && MazeMapper::kMaxSlopeTiles <= 100, "RCJ_MAZE_MAX_SLOPE_TILES が範囲外");

} // namespace rcj_maze
