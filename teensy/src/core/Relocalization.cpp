#include "Relocalization.hpp"

#include "Geometry.hpp"

namespace reloc
{

using rcj_maze::Direction;
using scan::EdgeEvidence;
using scan::EdgeState;

// ---- LocalEdgeGrid ----------------------------------------------------------

void LocalEdgeGrid::clear(int anchorX, int anchorY)
{
    anchorX_ = anchorX;
    anchorY_ = anchorY;
    for (auto &column : east_)
    {
        for (auto &e : column)
        {
            e = EdgeEvidence();
        }
    }
    for (auto &column : north_)
    {
        for (auto &e : column)
        {
            e = EdgeEvidence();
        }
    }
}

bool LocalEdgeGrid::contains(int x, int y) const
{
    const int lx = x - anchorX_;
    const int ly = y - anchorY_;
    return lx >= -kRadius && lx <= kRadius && ly >= -kRadius && ly <= kRadius;
}

// 辺を正規化する（WEST は西隣の EAST、SOUTH は南隣の NORTH）
bool LocalEdgeGrid::edgeIndex(int x, int y, Direction side, bool &east, int &i, int &j) const
{
    int lx = x - anchorX_;
    int ly = y - anchorY_;
    switch (side)
    {
    case rcj_maze::EAST:
        east = true;
        break;
    case rcj_maze::WEST:
        east = true;
        lx -= 1;
        break;
    case rcj_maze::NORTH:
        east = false;
        break;
    case rcj_maze::SOUTH:
        east = false;
        ly -= 1;
        break;
    }
    if (east)
    {
        i = lx + kRadius + 1; // -R-1 .. R
        j = ly + kRadius;     // -R .. R
        return i >= 0 && i < kWidth + 1 && j >= 0 && j < kWidth;
    }
    i = lx + kRadius;
    j = ly + kRadius + 1;
    return i >= 0 && i < kWidth && j >= 0 && j < kWidth + 1;
}

void LocalEdgeGrid::addEvidence(int x, int y, Direction side, const EdgeEvidence &evidence)
{
    bool east = false;
    int i = 0;
    int j = 0;
    if (!edgeIndex(x, y, side, east, i, j))
    {
        return;
    }
    if (east)
    {
        east_[i][j] += evidence;
    }
    else
    {
        north_[i][j] += evidence;
    }
}

void LocalEdgeGrid::observe(const scan::Scan &scan, int robotX, int robotY, int radius)
{
    // EAST 側の辺: タイル x = robotX - radius - 1 .. robotX + radius
    for (int x = robotX - radius - 1; x <= robotX + radius; x++)
    {
        for (int y = robotY - radius; y <= robotY + radius; y++)
        {
            addEvidence(x, y, rcj_maze::EAST, scan::observeEdge(scan, x, y, rcj_maze::EAST));
        }
    }
    // NORTH 側の辺
    for (int x = robotX - radius; x <= robotX + radius; x++)
    {
        for (int y = robotY - radius - 1; y <= robotY + radius; y++)
        {
            addEvidence(x, y, rcj_maze::NORTH, scan::observeEdge(scan, x, y, rcj_maze::NORTH));
        }
    }
}

EdgeEvidence LocalEdgeGrid::evidence(int x, int y, Direction side) const
{
    bool east = false;
    int i = 0;
    int j = 0;
    if (!edgeIndex(x, y, side, east, i, j))
    {
        return EdgeEvidence();
    }
    return east ? east_[i][j] : north_[i][j];
}

EdgeState LocalEdgeGrid::state(int x, int y, Direction side) const
{
    return evidence(x, y, side).state();
}

bool LocalEdgeGrid::edgeAt(int index, int &x, int &y, Direction &side, EdgeState &state) const
{
    constexpr int kEastCount = (kWidth + 1) * kWidth;
    constexpr int kNorthCount = kWidth * (kWidth + 1);
    if (index < 0 || index >= kEastCount + kNorthCount)
    {
        return false;
    }
    if (index < kEastCount)
    {
        const int i = index / kWidth;
        const int j = index % kWidth;
        x = anchorX_ + i - kRadius - 1;
        y = anchorY_ + j - kRadius;
        side = rcj_maze::EAST;
        state = east_[i][j].state();
        return true;
    }
    index -= kEastCount;
    const int i = index / (kWidth + 1);
    const int j = index % (kWidth + 1);
    x = anchorX_ + i - kRadius;
    y = anchorY_ + j - kRadius - 1;
    side = rcj_maze::NORTH;
    state = north_[i][j].state();
    return true;
}

// ---- 候補の点数 -------------------------------------------------------------

namespace
{

bool touchesTile(int x, int y, Direction side, int tx, int ty)
{
    if (x == tx && y == ty)
    {
        return true;
    }
    return x + rcj_maze::deltaX(side) == tx && y + rcj_maze::deltaY(side) == ty;
}

// 観測と地図を比べる。返り値は (一致 - 2 × 食い違い)（ロボットのいるタイルの辺は 2 倍）
void compare(const rcj_maze::MazeMapper &map, const LocalEdgeGrid &grid, int robotX, int robotY, int floor, int mapX,
             int mapY, int rotation, int &matches, int &mismatches, int &ownMismatches)
{
    matches = 0;
    mismatches = 0;
    ownMismatches = 0;
    int x = 0;
    int y = 0;
    Direction side = rcj_maze::NORTH;
    EdgeState state = EdgeState::Unknown;
    for (int index = 0; grid.edgeAt(index, x, y, side, state); index++)
    {
        if (state == EdgeState::Unknown)
        {
            continue;
        }
        int dx = x - robotX;
        int dy = y - robotY;
        geom::rotateQuarter(dx, dy, rotation);
        const Direction mapSide = rcj_maze::rotate(side, rotation);
        const int known = map.knownWall(rcj_maze::FloorPosition(floor, mapX + dx, mapY + dy), mapSide);
        if (known < 0)
        {
            continue;
        }
        const bool own = touchesTile(x, y, side, robotX, robotY);
        const int weight = own ? 2 : 1;
        if ((known == 1) == (state == EdgeState::Wall))
        {
            matches += weight;
        }
        else
        {
            mismatches += weight;
            if (own)
            {
                ownMismatches++;
            }
        }
    }
}

bool candidateCellOk(const rcj_maze::MazeMapper &map, int floor, int x, int y, bool visitedOnly)
{
    const rcj_maze::Cell *cell = map.findCell(floor, x, y);
    if (cell == nullptr)
    {
        return !visitedOnly;
    }
    if (cell->isBlack || cell->isRed || cell->slope || cell->isBlocked)
    {
        return false;
    }
    return !visitedOnly || cell->visited;
}

} // namespace

Candidate evaluate(const rcj_maze::MazeMapper &map, const LocalEdgeGrid &grid, int robotX, int robotY, int floor,
                   int x, int y, int rotation, const SearchOptions &options)
{
    Candidate c;
    c.valid = true;
    c.floor = floor;
    c.x = x;
    c.y = y;
    c.rotation = rotation & 3;
    int own = 0;
    compare(map, grid, robotX, robotY, floor, x, y, c.rotation, c.matches, c.mismatches, own);

    float score = static_cast<float>(c.matches - 2 * c.mismatches);
    const int distance = (x > options.expectedX ? x - options.expectedX : options.expectedX - x) +
                         (y > options.expectedY ? y - options.expectedY : options.expectedY - y);
    score -= options.distancePenalty * distance;
    if (floor != options.expectedFloor)
    {
        score -= options.floorPenalty;
    }
    if (c.rotation != 0)
    {
        score -= options.rotationPenalty;
    }
    if (options.onSilver)
    {
        const rcj_maze::Cell *cell = map.findCell(floor, x, y);
        if (cell != nullptr && cell->isCheckpoint)
        {
            score += options.checkpointBonus;
        }
    }
    c.score = score;
    return c;
}

SearchResult search(const rcj_maze::MazeMapper &map, const LocalEdgeGrid &grid, int robotX, int robotY,
                    const SearchOptions &options)
{
    SearchResult result;
    auto consider = [&](int floor, int x, int y) {
        if (!candidateCellOk(map, floor, x, y, options.visitedOnly))
        {
            return;
        }
        const int rotations = options.allRotations ? 4 : 1;
        for (int r = 0; r < rotations; r++)
        {
            const Candidate c = evaluate(map, grid, robotX, robotY, floor, x, y, r, options);
            result.evaluated++;
            if (!result.best.valid || c.score > result.best.score)
            {
                result.second = result.best;
                result.best = c;
            }
            else if (!result.second.valid || c.score > result.second.score)
            {
                result.second = c;
            }
        }
    };

    if (options.useRadius)
    {
        for (int x = options.expectedX - options.radius; x <= options.expectedX + options.radius; x++)
        {
            for (int y = options.expectedY - options.radius; y <= options.expectedY + options.radius; y++)
            {
                consider(options.expectedFloor, x, y);
            }
        }
    }
    else
    {
        for (int i = 0; i < map.cellCount(); i++)
        {
            const rcj_maze::Cell &cell = map.cellAt(i);
            consider(cell.floor, cell.x, cell.y);
        }
    }
    return result;
}

void countMismatches(const rcj_maze::MazeMapper &map, const LocalEdgeGrid &grid, int robotX, int robotY, int floor,
                     int &own, int &total, int &matches)
{
    int mismatches = 0;
    compare(map, grid, robotX, robotY, floor, robotX, robotY, 0, matches, mismatches, own);
    total = mismatches;
}

} // namespace reloc
