#include "FornaxExplorer.hpp"

namespace rcj_maze
{

namespace
{

// 隣のタイルを選ぶ順番（直進優先）。値は相対方向 kFront など
constexpr int kStraightFirstOrder[4] = {kFront, kLeft, kRight, kBack};

constexpr int16_t kUnseen = -2;

} // namespace

void FornaxExplorer::reset()
{
    started_ = false;
    start_ = FloorPosition();
    last_ = FloorPosition();
    fallbacks_ = 0;
    frontierCount_ = 0;
    frontierOverflow_ = false;
    for (int i = 0; i < kMaxCells; i++)
    {
        visits_[i] = 0;
    }
    for (int i = 0; i < kMaxNodes; i++)
    {
        flags_[i] = 0;
    }
}

int FornaxExplorer::visitCount(const MazeMapper &mazeMapper, const FloorPosition &position) const
{
    const int index = mazeMapper.cellIndex(position);
    return index >= 0 ? visits_[index] : 0;
}

bool FornaxExplorer::isVirtualWall(const MazeMapper &mazeMapper, const FloorPosition &position) const
{
    const int index = mazeMapper.cellIndex(position);
    return index >= 0 && (flags_[index] & kVirtual) != 0;
}

SearchResult FornaxExplorer::decideNextMove(MazeMapper &mazeMapper, const RobotPose &robotPose,
                                            const std::array<bool, 4> &walls)
{
    if (mazeMapper.cellCount() == 0)
    {
        reset(); // 地図が clear() されている
    }
    mazeMapper.updateMap(robotPose, walls);
    const FloorPosition here = robotPose.position();
    const int hereIndex = mazeMapper.cellIndex(here);

    if (!started_)
    {
        started_ = true;
        start_ = here;
        last_ = FloorPosition(MazeMapper::kMinFloor, -128, -128); // どこでもない
    }
    if (hereIndex >= 0 && here != last_ && visits_[hereIndex] < 255)
    {
        visits_[hereIndex]++;
    }
    last_ = here;

    if (!mazeMapper.canExplore() || hereIndex < 0)
    {
        return Explorer::makeResult(robotPose, Step());
    }

    buildGraph(mazeMapper);
    if (frontierCount_ == 0)
    {
        return Explorer::makeResult(robotPose, Step()); // 記録がない = 探索完了
    }
    if (!frontierOverflow_)
    {
        if (options_.deadEnd)
        {
            fillDeadEnds(mazeMapper, hereIndex);
        }
        if (options_.prune)
        {
            prune(mazeMapper, hereIndex);
        }
    }

    // 1. 訪問回数が一番少ない隣のタイル（同じなら直進優先）
    Step best;
    int bestCount = 0x7fff;
    for (int relative : kStraightFirstOrder)
    {
        const Step step = mazeMapper.stepFrom(here, relativeToAbsolute(robotPose.dir, relative));
        if (!step.valid)
        {
            continue;
        }
        const int to = mazeMapper.cellIndex(step.to);
        const bool visited = to >= 0 && mazeMapper.cellAt(to).visited;
        if (visited && (flags_[to] & kVirtual) != 0)
        {
            continue;
        }
        const int count = visited ? visits_[to] : 0;
        if (count < bestCount)
        {
            bestCount = count;
            best = step;
        }
    }
    if (best.valid && !(options_.shortcutWhenVisited && bestCount > 0))
    {
        return Explorer::makeResult(robotPose, best);
    }

    // 保険: 一番近い未探索タイルへ
    fallbacks_++;
    return Explorer::makeResult(robotPose, mazeMapper.nextStepToUnexplored(here));
}

SearchResult FornaxExplorer::decideReturnMove(MazeMapper &mazeMapper, const RobotPose &robotPose,
                                              const FloorPosition &home) const
{
    return Explorer::makeResult(robotPose, mazeMapper.nextStepTo(robotPose.position(), home));
}

// ---- 地図からグラフを作る --------------------------------------------------
// ノードは行ったことのあるタイル（地図のタイル番号）と、そこから通路でつながる未探索タイル（kMaxCells + 番号）。
// 未探索タイルの先の壁は分からないので、未探索タイルからは来たタイルへの辺だけを張る。

int FornaxExplorer::frontierNode(const FloorPosition &position, bool add)
{
    for (int j = 0; j < frontierCount_; j++)
    {
        if (frontier_[j] == position)
        {
            return kMaxCells + j;
        }
    }
    if (!add)
    {
        return kNone;
    }
    if (frontierCount_ >= kMaxFrontier)
    {
        frontierOverflow_ = true;
        return kNone;
    }
    const int node = kMaxCells + frontierCount_;
    frontier_[frontierCount_++] = position;
    for (int d = 0; d < 4; d++)
    {
        adj_[node][d] = kNone;
    }
    flags_[node] = 0;
    return node;
}

bool FornaxExplorer::isFrontierAt(const FloorPosition &position) const
{
    for (int j = 0; j < frontierCount_; j++)
    {
        if (frontier_[j] == position)
        {
            return true;
        }
    }
    return false;
}

void FornaxExplorer::buildGraph(const MazeMapper &mazeMapper)
{
    const int cellCount = mazeMapper.cellCount();
    frontierCount_ = 0;
    frontierOverflow_ = false;
    for (int i = 0; i < cellCount; i++)
    {
        flags_[i] = 0;
        for (int d = 0; d < 4; d++)
        {
            adj_[i][d] = kNone;
        }
    }

    for (int i = 0; i < cellCount; i++)
    {
        const Cell &cell = mazeMapper.cellAt(i);
        if (!cell.visited)
        {
            continue;
        }
        for (int d = 0; d < 4; d++)
        {
            const Step step = mazeMapper.stepFrom(cell.position(), static_cast<Direction>(d));
            if (!step.valid)
            {
                continue;
            }
            const int to = mazeMapper.cellIndex(step.to);
            if (to >= 0 && mazeMapper.cellAt(to).visited)
            {
                adj_[i][d] = static_cast<int16_t>(to);
            }
            else if (mazeMapper.isUnexplored(step.to))
            {
                const int node = frontierNode(step.to, true);
                if (node != kNone)
                {
                    adj_[i][d] = static_cast<int16_t>(node);
                    // 坂・階段を逆向きに通るときも opposite(d) へ進むので、向きはこれでよい
                    adj_[node][opposite(static_cast<Direction>(d))] = static_cast<int16_t>(i);
                }
            }
        }
    }
}

// ---- 2. 行き止まり ---------------------------------------------------------

void FornaxExplorer::fillDeadEnds(const MazeMapper &mazeMapper, int here)
{
    const int cellCount = mazeMapper.cellCount();
    for (bool changed = true; changed;)
    {
        changed = false;
        for (int i = 0; i < cellCount; i++)
        {
            const Cell &cell = mazeMapper.cellAt(i);
            if (!cell.visited || i == here || (flags_[i] & kVirtual) != 0 || cell.position() == start_)
            {
                continue;
            }
            int blocked = 0;
            bool nextToFrontier = false;
            for (int d = 0; d < 4; d++)
            {
                const int n = adj_[i][d];
                if (n == kNone || (n < kMaxCells && (flags_[n] & kVirtual) != 0))
                {
                    blocked++;
                }
                const Direction dir = static_cast<Direction>(d);
                const FloorPosition beside(cell.floor, cell.x + deltaX(dir), cell.y + deltaY(dir));
                nextToFrontier = nextToFrontier || isFrontierAt(beside) || n >= kMaxCells;
            }
            // 記録（未探索タイル）の隣は、そこへ行く道なので残す
            if (blocked >= 3 && !nextToFrontier)
            {
                flags_[i] |= kVirtual;
                changed = true;
            }
        }
    }
}

// ---- 3. フローティングウォール ---------------------------------------------

bool FornaxExplorer::allowed(const MazeMapper &mazeMapper, int node, int here) const
{
    if (node >= kMaxCells || node == here)
    {
        return true;
    }
    return mazeMapper.cellAt(node).visited && (flags_[node] & kVirtual) == 0;
}

void FornaxExplorer::bfs(int root, const MazeMapper &mazeMapper, int here)
{
    const int cellCount = mazeMapper.cellCount();
    for (int i = 0; i < cellCount; i++)
    {
        parent_[i] = kUnseen;
    }
    for (int j = 0; j < frontierCount_; j++)
    {
        parent_[kMaxCells + j] = kUnseen;
    }

    int head = 0;
    int tail = 0;
    parent_[root] = kNone;
    queue_[tail++] = static_cast<int16_t>(root);
    while (head < tail)
    {
        const int node = queue_[head++];
        if (node >= kMaxCells && node != root)
        {
            continue; // 未探索タイルの先は分からない
        }
        for (int d = 0; d < 4; d++)
        {
            const int next = adj_[node][d];
            if (next == kNone || parent_[next] != kUnseen || !allowed(mazeMapper, next, here))
            {
                continue;
            }
            parent_[next] = static_cast<int16_t>(node);
            queue_[tail++] = static_cast<int16_t>(next);
        }
    }
}

void FornaxExplorer::prune(const MazeMapper &mazeMapper, int here)
{
    const int cellCount = mazeMapper.cellCount();
    const int termCount = frontierCount_ + 1; // 記録 + 今いるタイル
    if (termCount < 2)
    {
        return;
    }
    auto term = [&](int k) { return k < frontierCount_ ? kMaxCells + k : here; };

    for (int k = 0; k < termCount; k++)
    {
        const int root = term(k);
        bfs(root, mazeMapper, here);
        for (int i = 0; i < cellCount; i++)
        {
            flags_[i] &= static_cast<uint8_t>(~kMark);
        }
        for (int j = 0; j < frontierCount_; j++)
        {
            flags_[kMaxCells + j] &= static_cast<uint8_t>(~kMark);
        }
        // root を根とする最短経路木で、残りの端点から根まで印を付ける（印に当たったら打ち切り）
        for (int m = k + 1; m < termCount; m++)
        {
            int node = term(m);
            if (parent_[node] == kUnseen)
            {
                continue;
            }
            while (node != kNone && (flags_[node] & kMark) == 0)
            {
                flags_[node] |= kMark | kUsed;
                node = parent_[node];
            }
        }
    }

    for (int i = 0; i < cellCount; i++)
    {
        const Cell &cell = mazeMapper.cellAt(i);
        if (cell.visited && i != here && (flags_[i] & (kUsed | kVirtual)) == 0)
        {
            flags_[i] |= kVirtual;
        }
    }
}

} // namespace rcj_maze
