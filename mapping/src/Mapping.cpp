#include "Mapping.hpp"

namespace rcj_maze
{

namespace
{

constexpr uint16_t kUnreached = 0xFFFF;
constexpr uint8_t kParentMask = 0x03; // そのタイルに入ったときの向き
constexpr uint8_t kDone = 0x04;       // コストが確定した

uint16_t addCost(uint16_t a, uint16_t b)
{
    const uint32_t sum = static_cast<uint32_t>(a) + b;
    return sum >= kUnreached ? static_cast<uint16_t>(kUnreached - 1) : static_cast<uint16_t>(sum);
}

void writeWallBit(Cell &cell, Direction dir, bool exists)
{
    const uint8_t bit = static_cast<uint8_t>(1u << dir);
    cell.walls = static_cast<uint8_t>((exists ? (cell.walls | bit) : (cell.walls & ~bit)) & 0x0F);
}

} // namespace

MazeMapper::MazeMapper()
{
    clear();
}

// ---- 座標の計算 ------------------------------------------------------------

void MazeMapper::moveForward(int &x, int &y, Direction dir, int tiles)
{
    x += deltaX(dir) * tiles;
    y += deltaY(dir) * tiles;
}

void MazeMapper::moveBackward(int &x, int &y, Direction dir, int tiles)
{
    moveForward(x, y, dir, -tiles);
}

void MazeMapper::turnRight(Direction &dir)
{
    dir = rotate(dir, 1);
}

void MazeMapper::turnLeft(Direction &dir)
{
    dir = rotate(dir, -1);
}

// ---- 地図を見る ------------------------------------------------------------

void MazeMapper::clear()
{
    cellCount_ = 0;
    slopeCount_ = 0;
    overflowed_ = false;
}

bool MazeMapper::inRange(int floor, int x, int y)
{
    return floor >= kMinFloor && floor <= kMaxFloor &&
           x >= INT8_MIN && x <= INT8_MAX &&
           y >= INT8_MIN && y <= INT8_MAX;
}

int MazeMapper::indexOf(int floor, int x, int y) const
{
    if (!inRange(floor, x, y))
    {
        return -1;
    }

    // セル数は数百なので、前から順に探しても十分速い（Teensy 4.1 で 512 個を全部見ても数µs）
    for (int i = 0; i < cellCount_; i++)
    {
        const Cell &cell = cells_[i];
        if (cell.x == x && cell.y == y && cell.floor == floor)
        {
            return i;
        }
    }
    return -1;
}

int MazeMapper::indexOf(const FloorPosition &position) const
{
    return indexOf(position.floor, position.x, position.y);
}

const Cell *MazeMapper::findCell(int floor, int x, int y) const
{
    const int index = indexOf(floor, x, y);
    return index >= 0 ? &cells_[index] : nullptr;
}

const Cell *MazeMapper::findCell(const FloorPosition &position) const
{
    return findCell(position.floor, position.x, position.y);
}

bool MazeMapper::isDropped(int floor, int x, int y) const
{
    const Cell *cell = findCell(floor, x, y);
    return cell != nullptr && cell->isDropped;
}

const Slope *MazeMapper::findSlope(const FloorPosition &position, Direction dir) const
{
    for (int i = 0; i < slopeCount_; i++)
    {
        const Slope &slope = slopes_[i];
        if ((slope.from == position && slope.dir == dir) ||
            (slope.to == position && opposite(slope.dir) == dir))
        {
            return &slope;
        }
    }
    return nullptr;
}

Step MazeMapper::adjacent(const FloorPosition &position, Direction dir) const
{
    Step step;
    step.dir = dir;

    if (const Slope *slope = findSlope(position, dir))
    {
        step.valid = true;
        step.slope = true;
        step.to = slope->from == position && slope->dir == dir ? slope->to : slope->from;
        step.slopeTiles = slope->tiles;
        step.slopeKind = slope->kind;
        return step;
    }

    const int x = position.x + deltaX(dir);
    const int y = position.y + deltaY(dir);
    if (inRange(position.floor, x, y))
    {
        step.valid = true;
        step.to = FloorPosition(position.floor, x, y);
    }
    return step;
}

bool MazeMapper::tryStep(int fromIndex, Direction dir, Step &step, int &toIndex) const
{
    const Cell &from = cells_[fromIndex];
    if (from.hasWall(dir))
    {
        return false;
    }

    step = adjacent(from.position(), dir);
    if (!step.valid)
    {
        return false;
    }

    toIndex = indexOf(step.to);
    const Cell *to = toIndex >= 0 ? &cells_[toIndex] : nullptr;

    // 坂・階段のタイルには、入口・出口からしか出入りしない（その移動は step.slope になる）
    if (!step.slope && (from.slope || (to != nullptr && to->slope)))
    {
        return false;
    }

    // 黒タイル・赤タイル・障害物で通れないタイルは進入禁止
    return to == nullptr || (!to->isBlack && !to->isRed && !to->isBlocked);
}

Step MazeMapper::stepFrom(const FloorPosition &position, Direction dir) const
{
    const int index = indexOf(position);
    Step step;
    int toIndex = -1;
    if (index < 0 || !tryStep(index, dir, step, toIndex) || edgeFlag(index, dir, toIndex, kEdgeNoPass))
    {
        Step invalid;
        invalid.dir = dir;
        return invalid;
    }
    return step;
}

bool MazeMapper::isUnexplored(const FloorPosition &position) const
{
    if (!inRange(position.floor, position.x, position.y))
    {
        return false;
    }
    const Cell *cell = findCell(position);
    return cell == nullptr || (!cell->visited && !cell->isBlack && !cell->isRed && !cell->slope && !cell->isBlocked);
}

bool MazeMapper::isNoPass(const FloorPosition &position, Direction dir) const
{
    const int index = indexOf(position);
    const Step step = adjacent(position, dir);
    return index >= 0 && step.valid && edgeFlag(index, dir, indexOf(step.to), kEdgeNoPass);
}

int MazeMapper::knownWall(const FloorPosition &position, Direction dir) const
{
    const Cell *cell = findCell(position);
    if (cell != nullptr && cell->visited)
    {
        return cell->hasWall(dir) ? 1 : 0;
    }
    const Cell *neighbor = findCell(position.floor, position.x + deltaX(dir), position.y + deltaY(dir));
    if (neighbor != nullptr && neighbor->visited)
    {
        return neighbor->hasWall(opposite(dir)) ? 1 : 0;
    }
    return -1;
}

// ---- 地図を更新する --------------------------------------------------------

int MazeMapper::findOrCreate(int floor, int x, int y)
{
    const int index = indexOf(floor, x, y);
    if (index >= 0 || !inRange(floor, x, y))
    {
        return index;
    }

    if (cellCount_ >= kMaxCells)
    {
        overflowed_ = true;
        return -1;
    }

    Cell &cell = cells_[cellCount_];
    cell = Cell{};
    cell.x = static_cast<int8_t>(x);
    cell.y = static_cast<int8_t>(y);
    cell.floor = static_cast<int8_t>(floor);
    edges_[cellCount_] = 0;
    return cellCount_++;
}

Cell *MazeMapper::editableCell(int floor, int x, int y, bool create)
{
    const int index = create ? findOrCreate(floor, x, y) : indexOf(floor, x, y);
    return index >= 0 ? &cells_[index] : nullptr;
}

void MazeMapper::setWallAt(int index, Direction dir, bool exists)
{
    Cell &cell = cells_[index];
    writeWallBit(cell, dir, exists);

    // 隣のタイル（同じ階）が地図にあれば、そちら側の壁もそろえる。
    // 隣がまだ地図にないときは作らない（壁の向こうに余計なセルを作らない）
    const int neighbor = indexOf(cell.floor, cell.x + deltaX(dir), cell.y + deltaY(dir));
    if (neighbor >= 0)
    {
        writeWallBit(cells_[neighbor], opposite(dir), exists);
    }
}

void MazeMapper::setWall(int floor, int x, int y, Direction dir, bool exists)
{
    const int index = findOrCreate(floor, x, y);
    if (index >= 0)
    {
        setWallAt(index, dir, exists);
    }
}

void MazeMapper::updateMap(int floor, int x, int y, Direction dir, const std::array<bool, 4> &sense)
{
    const int index = findOrCreate(floor, x, y);
    if (index < 0)
    {
        return;
    }

    cells_[index].visited = 1;
    for (int relative = 0; relative < 4; relative++)
    {
        setWallAt(index, relativeToAbsolute(dir, relative), sense[relative]);
    }
}

void MazeMapper::updateMap(const RobotPose &pose, const std::array<bool, 4> &sense)
{
    updateMap(pose.floor, pose.x, pose.y, pose.dir, sense);
}

// false を書くときは、地図にないセルをわざわざ作らない
void MazeMapper::markVisited(int floor, int x, int y, bool value)
{
    if (Cell *cell = editableCell(floor, x, y, value))
    {
        cell->visited = value;
    }
}

void MazeMapper::markBlack(int floor, int x, int y, bool value)
{
    if (Cell *cell = editableCell(floor, x, y, value))
    {
        cell->isBlack = value;
    }
}

void MazeMapper::markRed(int floor, int x, int y, bool value)
{
    if (Cell *cell = editableCell(floor, x, y, value))
    {
        cell->isRed = value;
    }
}

void MazeMapper::markBlue(int floor, int x, int y, bool value)
{
    if (Cell *cell = editableCell(floor, x, y, value))
    {
        cell->isBlue = value;
    }
}

void MazeMapper::markCheckpoint(int floor, int x, int y, bool value)
{
    if (Cell *cell = editableCell(floor, x, y, value))
    {
        cell->isCheckpoint = value;
    }
}

void MazeMapper::markDropped(int floor, int x, int y, bool value)
{
    if (Cell *cell = editableCell(floor, x, y, value))
    {
        cell->isDropped = value;
    }
}

void MazeMapper::markBlocked(int floor, int x, int y, bool value)
{
    if (Cell *cell = editableCell(floor, x, y, value))
    {
        cell->isBlocked = value;
    }
}

// 辺の記録は両側のタイルに書く。片側のタイルがまだ地図になくても分かるように、どちらかにあればよい
bool MazeMapper::edgeFlag(int fromIndex, Direction dir, int toIndex, int flag) const
{
    return ((edges_[fromIndex] >> (flag + dir)) & 1u) != 0 ||
           (toIndex >= 0 && ((edges_[toIndex] >> (flag + opposite(dir))) & 1u) != 0);
}

void MazeMapper::setEdgeFlag(int fromIndex, Direction dir, int toIndex, int flag, bool value)
{
    const auto write = [&](int index, Direction side) {
        const int bit = 1 << (flag + side);
        edges_[index] = static_cast<uint8_t>(value ? edges_[index] | bit : edges_[index] & ~bit);
    };
    write(fromIndex, dir);
    if (toIndex >= 0)
    {
        write(toIndex, opposite(dir));
    }
}

void MazeMapper::markObstacle(const FloorPosition &from, Direction dir)
{
    const Step step = adjacent(from, dir);
    if (!step.valid)
    {
        return;
    }
    const int fromIndex = indexOf(from);
    const int toIndex = indexOf(step.to);
    if (step.slope || (toIndex >= 0 && cells_[toIndex].visited))
    {
        if (fromIndex >= 0)
        {
            setEdgeFlag(fromIndex, dir, toIndex, kEdgeNoPass, true);
        }
        return;
    }
    markBlocked(step.to.floor, step.to.x, step.to.y);
}

void MazeMapper::markPassed(const FloorPosition &from, Direction dir)
{
    const Step step = adjacent(from, dir);
    const int fromIndex = indexOf(from);
    if (!step.valid || fromIndex < 0)
    {
        return;
    }
    const int toIndex = indexOf(step.to);
    setEdgeFlag(fromIndex, dir, toIndex, kEdgeNoPass, false);
    setEdgeFlag(fromIndex, dir, toIndex, kEdgePassed, true);
    if (toIndex >= 0)
    {
        cells_[toIndex].isBlocked = 0;
    }
}

FloorPosition MazeMapper::addSlope(const FloorPosition &from, Direction dir, int toFloor, int tiles,
                                   SlopeKind kind)
{
    // 登録済みの坂（反対側から登録したものも含む）なら、その反対側に着いている
    if (const Slope *known = findSlope(from, dir))
    {
        return known->from == from && known->dir == dir ? known->to : known->from;
    }

    if (tiles < 1)
    {
        tiles = 1;
    }
    const int toX = from.x + deltaX(dir) * (tiles + 1);
    const int toY = from.y + deltaY(dir) * (tiles + 1);
    const FloorPosition exit(toFloor, toX, toY);

    if (toFloor == from.floor || tiles > 255 || !inRange(from.floor, from.x, from.y) || !inRange(toFloor, toX, toY))
    {
        return exit;
    }
    if (slopeCount_ >= kMaxSlopes)
    {
        overflowed_ = true;
        return exit;
    }

    Slope &slope = slopes_[slopeCount_++];
    slope.from = from;
    slope.to = exit;
    slope.dir = dir;
    slope.tiles = static_cast<uint8_t>(tiles);
    slope.kind = kind;

    // 坂のタイルは両方の階で「坂」にする。
    // 横から入ったり、坂の向こう側の階で未探索タイル扱いしたりしないため
    for (int i = 1; i <= tiles; i++)
    {
        const int x = from.x + deltaX(dir) * i;
        const int y = from.y + deltaY(dir) * i;
        if (Cell *cell = editableCell(from.floor, x, y, true))
        {
            cell->slope = 1;
        }
        if (Cell *cell = editableCell(toFloor, x, y, true))
        {
            cell->slope = 1;
        }
    }
    return exit;
}

// ---- 経路探索 --------------------------------------------------------------

Step MazeMapper::nextStepTo(const FloorPosition &start, const FloorPosition &goal)
{
    Step first;
    plan(start, &goal, first, nullptr, 0);
    return first;
}

Step MazeMapper::nextStepToUnexplored(const FloorPosition &start)
{
    Step first;
    plan(start, nullptr, first, nullptr, 0);
    return first;
}

int MazeMapper::shortestPath(const FloorPosition &start, const FloorPosition &goal,
                             FloorPosition *path, int maxLength)
{
    Step first;
    return plan(start, &goal, first, path, maxLength);
}

uint16_t MazeMapper::stepCost(const Step &step, int toIndex) const
{
    if (step.slope)
    {
        return static_cast<uint16_t>(kSlopeCost * step.slopeTiles);
    }
    if (toIndex >= 0 && cells_[toIndex].isBlue)
    {
        return kBlueCost;
    }
    return kStepCost;
}

int MazeMapper::previousIndex(int index) const
{
    const Direction entered = static_cast<Direction>(searchState_[index] & kParentMask);
    const Step back = adjacent(cells_[index].position(), opposite(entered));
    return back.valid ? indexOf(back.to) : -1;
}

// ダイクストラ法。行ったことのあるタイルだけを通り、目的地には最後の1手で入ってよい。
//   goal != nullptr : goal が目的地
//   goal == nullptr : 一番近い未探索タイルが目的地
// 優先度付きキューを使わず「未確定で一番コストの小さいタイル」を毎回探す。
// タイル数 N に対して O(N^2) だが、追加のメモリがいらず、N が数百なら 1ms 程度で終わる。
// 戻り値は経路のタイル数（start と目的地を含む）。見つからなければ 0
int MazeMapper::plan(const FloorPosition &start, const FloorPosition *goal, Step &firstStep,
                     FloorPosition *path, int maxLength)
{
    firstStep = Step();

    const int startIndex = indexOf(start);
    if (startIndex < 0)
    {
        return 0;
    }

    for (int i = 0; i < cellCount_; i++)
    {
        cost_[i] = kUnreached;
        searchState_[i] = 0;
    }
    cost_[startIndex] = 0;

    // 見つけた目的地: lastIndex（最後に通る、行ったことのあるタイル）自身か、
    // そこから lastDir へ1手進んだ先（goalIsNextStep のとき）
    uint16_t bestCost = kUnreached;
    int lastIndex = -1;
    bool goalIsNextStep = false;
    Direction lastDir = NORTH;

    while (true)
    {
        int current = -1;
        uint16_t currentCost = kUnreached;
        for (int i = 0; i < cellCount_; i++)
        {
            if ((searchState_[i] & kDone) == 0 && cost_[i] < currentCost)
            {
                current = i;
                currentCost = cost_[i];
            }
        }

        // これ以上コストの小さい目的地は見つからない
        if (current < 0 || currentCost >= bestCost)
        {
            break;
        }
        searchState_[current] |= kDone;

        if (goal != nullptr && cells_[current].position() == *goal)
        {
            bestCost = currentCost;
            lastIndex = current;
            goalIsNextStep = false;
            break;
        }

        for (int d = 0; d < 4; d++)
        {
            const Direction dir = static_cast<Direction>(d);
            Step step;
            int next = -1;
            if (!tryStep(current, dir, step, next))
            {
                continue;
            }

            uint16_t cost = stepCost(step, next);
            if (edgeFlag(current, dir, next, kEdgeNoPass))
            {
                const bool passed = edgeFlag(current, dir, next, kEdgePassed);
                if (!passed && goal == nullptr)
                {
                    continue; // 通れたことのない所の先は、探索しない
                }
                cost = passed ? kRetryCost : kNoPassCost;
            }
            const uint16_t nextCost = addCost(currentCost, cost);
            if (next >= 0 && cells_[next].visited)
            {
                if ((searchState_[next] & kDone) == 0 && nextCost < cost_[next])
                {
                    cost_[next] = nextCost;
                    searchState_[next] = static_cast<uint8_t>(d); // 入ったときの向き
                }
            }
            else if ((goal == nullptr || step.to == *goal) && nextCost < bestCost)
            {
                // まだ行っていないタイル。目的地にはなるが、その先へは進まない
                bestCost = nextCost;
                lastIndex = current;
                goalIsNextStep = true;
                lastDir = dir;
            }
        }
    }

    if (lastIndex < 0)
    {
        return 0;
    }

    // lastIndex から start まで逆にたどって、タイル数と最初の1手の向きを求める
    int length = goalIsNextStep ? 2 : 1;
    Direction firstDir = lastDir;
    for (int index = lastIndex; index != startIndex; length++)
    {
        if (length > cellCount_ + 1)
        {
            return 0; // 念のため（ここには来ない）
        }
        firstDir = static_cast<Direction>(searchState_[index] & kParentMask);
        index = previousIndex(index);
        if (index < 0)
        {
            return 0;
        }
    }

    if (length >= 2)
    {
        firstStep = adjacent(start, firstDir);
    }

    if (path != nullptr && length <= maxLength)
    {
        int k = length - 1;
        if (goalIsNextStep)
        {
            path[k--] = adjacent(cells_[lastIndex].position(), lastDir).to;
        }
        for (int index = lastIndex; k >= 0; index = previousIndex(index))
        {
            path[k--] = cells_[index].position();
        }
    }
    return length;
}

} // namespace rcj_maze
