// 仮想の迷路を Explorer で探索して、スタートへ帰るまでを USB シリアルに表示する。
// モーターやセンサーは使わないので、Teensy 単体（ロボットにつながっていなくてよい）で動く。
//
//   pio run -e simulation -t upload && pio device monitor

#include <Arduino.h>

#include "Explorer.hpp"
#include "MapPrinter.hpp"
#include "MazeSimulator.hpp"

using namespace rcj_maze;

namespace
{

// 階は下から順に並べる。'S' のある階が 0 階（上が 1 階、下が -1 階）。
// 'S' スタート, 'B' 青, '#' 黒, 'R' 赤, 'C' チェックポイント, '/' 坂・階段

// -1 階: 階段 (2〜4, 1) を下りた先が (5, 1)
const char *const kFloorBelow[] = {
    "+-+-+-+-+-+-+",
    "| | | | | | |",
    "+-+-+-+-+-+-+",
    "| | | | | | |",
    "+-+-+-+-+-+ +",
    "| | | | | |C|",
    "+-+-+-+-+-+ +",
    "| | |/ / /  |",
    "+-+-+-+-+-+ +",
    "| | | |R    |",
    "+-+-+-+-+-+-+",
};

// 0 階: 坂 (0, 1〜2) は北へ上る（2 タイル）。階段 (2〜4, 1) は東へ下る（3 タイル）
const char *const kFloorStart[] = {
    "+-+-+-+-+-+-+",
    "|      C    |",
    "+ +-+-+-+-+ +",
    "|       |   |",
    "+-+ +-+ +-+ +",
    "|/|  #|     |",
    "+ + +-+-+-+ +",
    "|/|  / / /| |",
    "+ + +-+-+-+ +",
    "|S     B    |",
    "+-+-+-+-+-+-+",
};

// 1 階: 坂を上った先が (0, 3)
const char *const kFloorAbove[] = {
    "+-+-+-+-+-+-+",
    "|    C| | | |",
    "+ + +-+-+-+-+",
    "|   | | | | |",
    "+ +-+-+-+-+-+",
    "|/| | | | | |",
    "+ +-+-+-+-+-+",
    "|/| | | | | |",
    "+-+-+-+-+-+-+",
    "| | | | | | |",
    "+-+-+-+-+-+-+",
};

const char *const *const kFloors[] = {kFloorBelow, kFloorStart, kFloorAbove};
const sim::SlopeSpec kSlopes[] = {
    {0, 1, 0, NORTH, 1, 2, SlopeKind::Ramp},    // (0, 0) から北へ 2 タイルの坂を上ると 1 階の (0, 3)
    {2, 1, 0, EAST, -1, 3, SlopeKind::Stairs},  // (1, 1) から東へ 3 タイルの階段を下りると -1 階の (5, 1)
};

MazeMapper mazeMapper;

const char *moveName(SearchMove move)
{
    switch (move)
    {
    case SearchMove::Forward: return "Forward";
    case SearchMove::Right: return "Right";
    case SearchMove::Back: return "Back";
    case SearchMove::Left: return "Left";
    case SearchMove::Finished: return "Finished";
    }
    return "?";
}

void printLine(const char *line, void *)
{
    Serial.println(line);
}

void printStep(const RobotPose &pose, const SearchResult &result, bool returning, void *)
{
    Serial.printf("%s f%d (%d,%d) -> %s", returning ? "RETURN" : "SEARCH",
                  pose.floor, pose.x, pose.y, moveName(result.move));
    if (!result.finished)
    {
        Serial.printf(" f%d (%d,%d)", result.nextFloor, result.nextX, result.nextY);
        if (result.nextIsSlope)
        {
            Serial.printf(" [%s %d tiles]", result.slopeKind == SlopeKind::Stairs ? "stairs" : "ramp",
                          result.slopeTiles);
        }
    }
    Serial.println();
}

} // namespace

void setup()
{
    Serial.begin(115200);
    while (!Serial && millis() < 3000)
    {
    }

    const sim::World world(kFloors, 3, 11, kSlopes, 2);
    const uint32_t startUs = micros();
    const sim::RunResult result = sim::run(world, mazeMapper, 2000, printStep);
    const uint32_t elapsedUs = micros() - startUs;

    Serial.println();
    for (int floor = world.lowestFloor(); floor <= world.highestFloor(); floor++)
    {
        Serial.printf("floor %d\n", floor);
        printMap(mazeMapper, floor, printLine);
    }

    Serial.printf("\nexplored=%d returnedHome=%d moves=%d+%d crashes=%d wrongArrivals=%d\n",
                  result.explored, result.returnedHome, result.searchMoves, result.returnMoves,
                  result.crashes, result.wrongArrivals);
    Serial.printf("cells=%d/%d slopes=%d sizeof(MazeMapper)=%u bytes, %lu us (表示込み)\n",
                  mazeMapper.cellCount(), MazeMapper::kMaxCells, mazeMapper.slopeCount(),
                  static_cast<unsigned>(sizeof(MazeMapper)), static_cast<unsigned long>(elapsedUs));
}

void loop()
{
}
