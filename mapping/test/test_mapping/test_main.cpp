// pio test -e native   : PC で実行（gcc / g++ が必要）
// pio test -e teensy41 : Teensy 4.1 に書き込んで実行（USB シリアルで結果が返る）

#include <unity.h>

#include <array>
#include <stdio.h>

#include "Explorer.hpp"
#include "FornaxExplorer.hpp"
#include "MapPrinter.hpp"
#include "MazeSimulator.hpp"

using namespace rcj_maze;

namespace
{

MazeMapper mapper; // 数 KB あるので static に置く
const Explorer explorer;

std::array<bool, 4> walls(bool front, bool right, bool back, bool left)
{
    return {front, right, back, left};
}

RobotPose pose(int floor, int x, int y, Direction dir)
{
    RobotPose p;
    p.floor = floor;
    p.x = x;
    p.y = y;
    p.dir = dir;
    return p;
}

// 北を向いたときの壁で updateMap する
void visit(int floor, int x, int y, bool north, bool east, bool south, bool west)
{
    mapper.updateMap(floor, x, y, NORTH, walls(north, east, south, west));
}

void assertPosition(int floor, int x, int y, const FloorPosition &position)
{
    TEST_ASSERT_EQUAL_INT(floor, position.floor);
    TEST_ASSERT_EQUAL_INT(x, position.x);
    TEST_ASSERT_EQUAL_INT(y, position.y);
}

void assertNext(const SearchResult &result, SearchMove move, Direction dir, int floor, int x, int y)
{
    TEST_ASSERT_FALSE(result.finished);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(move), static_cast<int>(result.move));
    TEST_ASSERT_EQUAL_INT(dir, result.absoluteDirection);
    TEST_ASSERT_EQUAL_INT(floor, result.nextFloor);
    TEST_ASSERT_EQUAL_INT(x, result.nextX);
    TEST_ASSERT_EQUAL_INT(y, result.nextY);
}

// 地図にあるはずのセル（なければテスト失敗。nullptr を読んで落ちないように）
const Cell &requireCell(int floor, int x, int y)
{
    const Cell *cell = mapper.findCell(floor, x, y);
    TEST_ASSERT_NOT_NULL_MESSAGE(cell, "cell is not in the map");
    return *cell;
}

int visitedCount()
{
    int count = 0;
    for (int i = 0; i < mapper.cellCount(); i++)
    {
        count += mapper.cellAt(i).visited ? 1 : 0;
    }
    return count;
}

// シミュレーションの結果が正しいか（全部回って、ぶつからずに帰った）
void assertCompleteRun(const sim::World &world, const sim::RunResult &result, int slopes)
{
    TEST_ASSERT_TRUE(result.explored);
    TEST_ASSERT_TRUE(result.returnedHome);
    TEST_ASSERT_EQUAL_INT(0, result.crashes);
    TEST_ASSERT_EQUAL_INT(0, result.wrongArrivals);
    TEST_ASSERT_EQUAL_INT(slopes, result.slopeDetections); // 同じ坂を2回見つけない
    TEST_ASSERT_EQUAL_INT(slopes, mapper.slopeCount());
    TEST_ASSERT_FALSE(mapper.overflowed());
    TEST_ASSERT_EQUAL_INT(world.countReachable(), visitedCount());

    // 行ったことになっているのは、本当にあるタイルだけ
    for (int i = 0; i < mapper.cellCount(); i++)
    {
        const Cell &cell = mapper.cellAt(i);
        if (cell.visited)
        {
            TEST_ASSERT_TRUE(world.isTile(cell.floor, cell.x, cell.y));
            TEST_ASSERT_NOT_EQUAL('/', world.tile(cell.floor, cell.x, cell.y));
        }
    }
}

} // namespace

void setUp()
{
    mapper.clear();
}

void tearDown()
{
}

// ---- 基本 -------------------------------------------------------------------

void test_cell_is_4_bytes()
{
    TEST_ASSERT_EQUAL_INT(4, sizeof(Cell));
    TEST_ASSERT_EQUAL_INT(3, sizeof(FloorPosition));
}

void test_direction_helpers()
{
    TEST_ASSERT_EQUAL_INT(EAST, relativeToAbsolute(NORTH, kRight));
    TEST_ASSERT_EQUAL_INT(WEST, relativeToAbsolute(NORTH, -1));
    TEST_ASSERT_EQUAL_INT(NORTH, relativeToAbsolute(WEST, kRight));
    TEST_ASSERT_EQUAL_INT(kLeft, absoluteToRelative(EAST, NORTH));
    TEST_ASSERT_EQUAL_INT(kBack, absoluteToRelative(SOUTH, NORTH));
    TEST_ASSERT_EQUAL_INT(SOUTH, opposite(NORTH));

    int x = 0;
    int y = 0;
    MazeMapper::moveForward(x, y, WEST, 2);
    MazeMapper::moveBackward(x, y, NORTH);
    TEST_ASSERT_EQUAL_INT(-2, x);
    TEST_ASSERT_EQUAL_INT(-1, y);

    Direction dir = NORTH;
    MazeMapper::turnLeft(dir);
    TEST_ASSERT_EQUAL_INT(WEST, dir);
    MazeMapper::turnRight(dir);
    MazeMapper::turnRight(dir);
    TEST_ASSERT_EQUAL_INT(EAST, dir);
}

void test_update_map_writes_walls_without_creating_neighbors()
{
    // 東を向いて 前(E)=壁 右(S)=なし 後(W)=なし 左(N)=壁
    mapper.updateMap(0, 0, 0, EAST, walls(true, false, false, true));

    const Cell *cell = mapper.findCell(0, 0, 0);
    TEST_ASSERT_NOT_NULL(cell);
    TEST_ASSERT_TRUE(cell->visited);
    TEST_ASSERT_TRUE(cell->hasWall(EAST));
    TEST_ASSERT_FALSE(cell->hasWall(SOUTH));
    TEST_ASSERT_FALSE(cell->hasWall(WEST));
    TEST_ASSERT_TRUE(cell->hasWall(NORTH));
    TEST_ASSERT_EQUAL_INT(1, mapper.cellCount()); // 壁の向こうにセルを作らない
}

void test_wall_is_shared_with_existing_neighbor()
{
    visit(0, 0, 0, false, false, true, true); // 東は開いていると読んだ
    visit(0, 1, 0, false, true, true, true);  // 隣から見ると西に壁があった

    TEST_ASSERT_TRUE(requireCell(0, 0, 0).hasWall(EAST));
}

void test_mark_false_does_not_create_cell()
{
    mapper.markBlack(0, 5, 5, false);
    mapper.markDropped(0, 5, 5, false);
    TEST_ASSERT_EQUAL_INT(0, mapper.cellCount());

    mapper.markDropped(0, 5, 5);
    TEST_ASSERT_TRUE(mapper.isDropped(0, 5, 5));
    TEST_ASSERT_FALSE(mapper.isDropped(0, 5, 6));
}

// ---- 探索の判断 -------------------------------------------------------------

void test_right_hand_order()
{
    const RobotPose start = pose(0, 0, 0, NORTH);
    assertNext(explorer.decideNextMove(mapper, start, walls(false, false, true, false)),
               SearchMove::Right, EAST, 0, 1, 0);

    // 右が行ったことのあるタイルなら前
    visit(0, 1, 0, true, true, true, false);
    assertNext(explorer.decideNextMove(mapper, start, walls(false, false, true, false)),
               SearchMove::Forward, NORTH, 0, 0, 1);
}

void test_goes_to_nearest_unexplored_through_visited_tiles()
{
    visit(0, 0, 0, false, true, true, true);
    visit(0, 0, 1, false, true, false, true);
    visit(0, 0, 2, true, false, false, true);
    visit(0, 1, 2, true, false, true, false); // 東の (2, 2) が未探索

    assertNext(explorer.decideNextMove(mapper, pose(0, 0, 0, EAST), walls(true, true, true, false)),
               SearchMove::Left, NORTH, 0, 0, 1);

    FloorPosition path[8];
    const int length = mapper.shortestPath(FloorPosition(0, 0, 0), FloorPosition(0, 2, 2), path, 8);
    TEST_ASSERT_EQUAL_INT(5, length);
    assertPosition(0, 0, 0, path[0]);
    assertPosition(0, 0, 1, path[1]);
    assertPosition(0, 0, 2, path[2]);
    assertPosition(0, 1, 2, path[3]);
    assertPosition(0, 2, 2, path[4]);

    // 配列が足りないときは長さだけ返して書き込まない
    FloorPosition shortPath[2];
    TEST_ASSERT_EQUAL_INT(5, mapper.shortestPath(FloorPosition(0, 0, 0), FloorPosition(0, 2, 2), shortPath, 2));
}

void test_blue_tile_is_avoided()
{
    visit(0, 0, 0, true, false, true, false);
    visit(0, 1, 0, true, false, true, false); // 東: 青。その先 (2, 0) が未探索
    mapper.markBlue(0, 1, 0);
    visit(0, -1, 0, true, false, true, false); // 西: 2つ先 (-3, 0) が未探索
    visit(0, -2, 0, true, false, true, false);

    assertNext(explorer.decideNextMove(mapper, pose(0, 0, 0, NORTH), walls(true, false, true, false)),
               SearchMove::Left, WEST, 0, -1, 0);
}

void test_black_and_red_are_not_entered()
{
    mapper.markBlack(0, 1, 0);
    mapper.markRed(0, 0, 1);
    mapper.markBlack(0, -1, 0);

    const RobotPose start = pose(0, 0, 0, NORTH);
    assertNext(explorer.decideNextMove(mapper, start, walls(false, false, false, false)),
               SearchMove::Back, SOUTH, 0, 0, -1);

    mapper.markRed(0, 0, -1);
    TEST_ASSERT_TRUE(explorer.decideNextMove(mapper, start, walls(false, false, false, false)).finished);
}

// 旧版: 行けない未探索タイルが残ると、右手法で歩き回り続けて帰還に入らなかった
void test_unreachable_unexplored_tile_finishes_search()
{
    visit(0, 0, 0, true, false, true, true);
    visit(0, 1, 0, true, true, true, false);
    visit(0, 5, 5, false, true, true, true); // つながっていないタイル。北が未探索

    TEST_ASSERT_TRUE(explorer.decideNextMove(mapper, pose(0, 0, 0, NORTH), walls(true, false, true, true)).finished);
}

// ---- 障害物 -----------------------------------------------------------------

// 行ったことのないタイルへ進めなかったら、タイルごと入らない
void test_obstacle_blocks_unvisited_tile()
{
    visit(0, 0, 0, false, false, true, true);
    mapper.markObstacle(FloorPosition(0, 0, 0), NORTH);
    TEST_ASSERT_TRUE(requireCell(0, 0, 1).isBlocked);
    TEST_ASSERT_FALSE(mapper.isUnexplored(FloorPosition(0, 0, 1)));
    TEST_ASSERT_FALSE(mapper.stepFrom(FloorPosition(0, 0, 0), NORTH).valid);
    TEST_ASSERT_TRUE(mapper.stepFrom(FloorPosition(0, 0, 0), EAST).valid);
}

// 一本道で、来た道を障害物と判定しても、帰り道はなくならない
void test_obstacle_on_only_way_home_is_retried()
{
    visit(0, 0, 0, false, true, true, true);
    mapper.markPassed(FloorPosition(0, 0, 0), NORTH);
    visit(0, 0, 1, false, true, false, true);
    mapper.markPassed(FloorPosition(0, 0, 1), NORTH);
    visit(0, 0, 2, true, true, false, true);

    mapper.markObstacle(FloorPosition(0, 0, 2), SOUTH);
    TEST_ASSERT_FALSE(requireCell(0, 0, 1).isBlocked);
    TEST_ASSERT_TRUE(mapper.isNoPass(FloorPosition(0, 0, 2), SOUTH));
    TEST_ASSERT_TRUE(mapper.isNoPass(FloorPosition(0, 0, 1), NORTH)); // 反対側から見ても同じ
    TEST_ASSERT_FALSE(mapper.isNoPass(FloorPosition(0, 0, 1), SOUTH));

    // 壁を読み直しても消えない
    visit(0, 0, 2, true, true, false, true);
    visit(0, 0, 1, false, true, false, true);
    TEST_ASSERT_TRUE(mapper.isNoPass(FloorPosition(0, 0, 2), SOUTH));

    assertNext(explorer.decideReturnMove(mapper, pose(0, 0, 2, NORTH)), SearchMove::Back, SOUTH, 0, 0, 1);
    TEST_ASSERT_EQUAL_INT(3, mapper.shortestPath(FloorPosition(0, 0, 2), FloorPosition(0, 0, 0)));

    // 通れたら、障害物の印は消える
    mapper.markPassed(FloorPosition(0, 0, 2), SOUTH);
    TEST_ASSERT_FALSE(mapper.isNoPass(FloorPosition(0, 0, 1), NORTH));
    TEST_ASSERT_TRUE(mapper.stepFrom(FloorPosition(0, 0, 2), SOUTH).valid);
}

// ほかに道があれば、遠回りでもそちらを通る。ふさぐのはその間だけで、タイルの反対側は使える
void test_obstacle_takes_detour_through_same_tile()
{
    // (0,0)-(1,0) と (0,1)-(1,1) の輪。(1,1) の北に (1,2)
    visit(0, 0, 0, false, false, true, true);
    visit(0, 1, 0, false, true, true, false);
    visit(0, 1, 1, false, true, false, false);
    visit(0, 0, 1, true, false, false, true);
    visit(0, 1, 2, true, true, false, true);

    mapper.markObstacle(FloorPosition(0, 1, 1), SOUTH); // (1,0) へ進めなかった
    assertNext(explorer.decideReturnMove(mapper, pose(0, 1, 1, SOUTH)), SearchMove::Right, WEST, 0, 0, 1);
    TEST_ASSERT_EQUAL_INT(4, mapper.shortestPath(FloorPosition(0, 1, 2), FloorPosition(0, 0, 0)));
    TEST_ASSERT_EQUAL_INT(2, mapper.shortestPath(FloorPosition(0, 1, 0), FloorPosition(0, 0, 0)));

    // 残りの道もだめなら、前に通れた所を先に試す
    mapper.markPassed(FloorPosition(0, 1, 1), WEST);
    mapper.markObstacle(FloorPosition(0, 1, 1), WEST);
    assertNext(explorer.decideReturnMove(mapper, pose(0, 1, 1, SOUTH)), SearchMove::Right, WEST, 0, 0, 1);
}

// 探索では、通れたことのない所の先へは行かない。前に通れた所なら、ほかに未探索タイルがないときにもう一度試す
void test_obstacle_during_exploration()
{
    visit(0, 0, 0, false, false, true, true); // 東の (1,0) が未探索
    visit(0, 0, 1, true, true, false, true);
    mapper.markObstacle(FloorPosition(0, 0, 1), SOUTH);
    TEST_ASSERT_TRUE(explorer.decideNextMove(mapper, pose(0, 0, 1, NORTH), walls(true, true, false, true)).finished);

    mapper.markPassed(FloorPosition(0, 0, 0), NORTH);
    mapper.markObstacle(FloorPosition(0, 0, 1), SOUTH);
    assertNext(explorer.decideNextMove(mapper, pose(0, 0, 1, NORTH), walls(true, true, false, true)),
               SearchMove::Back, SOUTH, 0, 0, 0);
}

// 登録済みの坂の入口で進めなかったとき
void test_obstacle_at_known_slope()
{
    visit(0, 0, 0, false, true, true, true);
    mapper.addSlope(FloorPosition(0, 0, 0), NORTH, 1);
    mapper.markPassed(FloorPosition(0, 0, 0), NORTH); // 着いたタイルがまだ地図にないとき
    visit(1, 0, 2, true, true, false, true);

    mapper.markObstacle(FloorPosition(1, 0, 2), SOUTH);
    TEST_ASSERT_TRUE(mapper.isNoPass(FloorPosition(0, 0, 0), NORTH));
    TEST_ASSERT_FALSE(mapper.stepFrom(FloorPosition(1, 0, 2), SOUTH).valid);
    const SearchResult result = explorer.decideReturnMove(mapper, pose(1, 0, 2, NORTH));
    assertNext(result, SearchMove::Back, SOUTH, 0, 0, 0);
    TEST_ASSERT_TRUE(result.nextIsSlope);
}

// 障害物で入れないとしたタイルに、別の向きから着いた（着いた以上は通れる）
void test_passing_clears_blocked_tile()
{
    visit(0, 0, 0, false, false, true, true);
    mapper.markObstacle(FloorPosition(0, 0, 0), NORTH);
    visit(0, 1, 1, false, false, false, false);
    mapper.markPassed(FloorPosition(0, 1, 1), WEST);
    TEST_ASSERT_FALSE(requireCell(0, 0, 1).isBlocked);
}

// ---- 坂 ---------------------------------------------------------------------

void test_add_slope_records_both_floors()
{
    const FloorPosition exit = mapper.addSlope(FloorPosition(0, 0, 0), NORTH, 1);
    assertPosition(1, 0, 2, exit);
    TEST_ASSERT_EQUAL_INT(1, mapper.slopeCount());

    // 坂のタイルはどちらの階でも未探索扱いしない
    TEST_ASSERT_TRUE(requireCell(0, 0, 1).slope);
    TEST_ASSERT_TRUE(requireCell(1, 0, 1).slope);
    TEST_ASSERT_FALSE(mapper.isUnexplored(FloorPosition(0, 0, 1)));
    TEST_ASSERT_FALSE(mapper.isUnexplored(FloorPosition(1, 0, 1)));

    // 同じ坂をもう一度（反対側からも）登録しても増えない
    assertPosition(1, 0, 2, mapper.addSlope(FloorPosition(0, 0, 0), NORTH, 1));
    assertPosition(0, 0, 0, mapper.addSlope(FloorPosition(1, 0, 2), SOUTH, 0));
    TEST_ASSERT_EQUAL_INT(1, mapper.slopeCount());

    const Step down = mapper.adjacent(FloorPosition(1, 0, 2), SOUTH);
    TEST_ASSERT_TRUE(down.slope);
    assertPosition(0, 0, 0, down.to);
}

// 旧版: 坂を上った先で、坂の方向の同じ階のタイルを未探索として、もう一度坂へ突っ込んでいた
void test_no_phantom_tile_behind_slope_exit()
{
    visit(0, 0, 0, false, true, true, true);
    mapper.addSlope(FloorPosition(0, 0, 0), NORTH, 1);

    // 上の階は行き止まり（後ろは坂）
    const SearchResult result =
        explorer.decideNextMove(mapper, pose(1, 0, 2, NORTH), walls(true, true, false, true));
    TEST_ASSERT_TRUE(result.finished);
    TEST_ASSERT_EQUAL_INT(4, mapper.cellCount()); // 2タイル + 坂のタイル2つ
}

void test_slope_tile_cannot_be_entered_from_side()
{
    visit(0, 0, 0, false, true, true, true);
    mapper.addSlope(FloorPosition(0, 0, 0), NORTH, 1);
    visit(0, 1, 1, true, true, true, false); // 坂の東隣。西（坂）が開いていると読んだ

    TEST_ASSERT_FALSE(mapper.stepFrom(FloorPosition(0, 1, 1), WEST).valid);
    TEST_ASSERT_TRUE(mapper.stepFrom(FloorPosition(0, 0, 0), NORTH).slope);
}

// 旧版: 登録済みの坂を上の階から下ると、坂のタイルを上の階の地図に書き込んでいた
void test_known_slope_is_crossed_as_slope_move()
{
    visit(0, 0, 0, false, false, true, true); // 東 (1, 0) が未探索
    mapper.addSlope(FloorPosition(0, 0, 0), NORTH, 1);

    const SearchResult result =
        explorer.decideNextMove(mapper, pose(1, 0, 2, NORTH), walls(true, true, false, true));
    assertNext(result, SearchMove::Back, SOUTH, 0, 0, 0);
    TEST_ASSERT_TRUE(result.nextIsSlope);
}

void test_return_home_across_slope()
{
    visit(0, 0, 0, false, true, true, true);
    mapper.addSlope(FloorPosition(0, 0, 0), NORTH, 1);
    visit(1, 0, 2, false, true, false, true);
    visit(1, 0, 3, true, true, false, true);

    SearchResult result = explorer.decideReturnMove(mapper, pose(1, 0, 3, NORTH));
    assertNext(result, SearchMove::Back, SOUTH, 1, 0, 2);
    TEST_ASSERT_FALSE(result.nextIsSlope);

    result = explorer.decideReturnMove(mapper, pose(1, 0, 2, SOUTH));
    assertNext(result, SearchMove::Forward, SOUTH, 0, 0, 0);
    TEST_ASSERT_TRUE(result.nextIsSlope);

    TEST_ASSERT_TRUE(explorer.decideReturnMove(mapper, pose(0, 0, 0, SOUTH)).finished);

    FloorPosition path[4];
    TEST_ASSERT_EQUAL_INT(3, mapper.shortestPath(FloorPosition(1, 0, 3), FloorPosition(0, 0, 0), path, 4));
    assertPosition(1, 0, 3, path[0]);
    assertPosition(1, 0, 2, path[1]);
    assertPosition(0, 0, 0, path[2]);
}

// 数タイル分ある坂: 坂のタイルを全部、両方の階で記録する
void test_multi_tile_slope_records_all_tiles()
{
    visit(0, 0, 0, false, true, true, true);
    const FloorPosition exit = mapper.addSlope(FloorPosition(0, 0, 0), NORTH, 1, 3);
    assertPosition(1, 0, 4, exit);
    TEST_ASSERT_EQUAL_INT(7, mapper.cellCount()); // スタート + 坂のタイル 3 枚 × 2 階
    for (int y = 1; y <= 3; y++)
    {
        TEST_ASSERT_TRUE(requireCell(0, 0, y).slope);
        TEST_ASSERT_TRUE(requireCell(1, 0, y).slope);
        TEST_ASSERT_FALSE(mapper.isUnexplored(FloorPosition(1, 0, y)));
    }
    TEST_ASSERT_TRUE(mapper.isUnexplored(FloorPosition(0, 0, 4))); // 下の階の、坂の先のタイルは別のタイル

    const Step step = mapper.stepFrom(FloorPosition(0, 0, 0), NORTH);
    TEST_ASSERT_TRUE(step.slope);
    TEST_ASSERT_EQUAL_INT(3, step.slopeTiles);
    assertPosition(1, 0, 4, step.to);

    const Step down = mapper.adjacent(FloorPosition(1, 0, 4), SOUTH);
    TEST_ASSERT_TRUE(down.slope);
    assertPosition(0, 0, 0, down.to);

    // 反対側から見つけ直しても増えない（タイル数の測りまちがいがあっても、最初の記録を使う）
    assertPosition(0, 0, 0, mapper.addSlope(FloorPosition(1, 0, 4), SOUTH, 0, 2));
    TEST_ASSERT_EQUAL_INT(1, mapper.slopeCount());
    TEST_ASSERT_EQUAL_INT(3, mapper.slopeAt(0).tiles);
}

// 階段でスタートより下の階（-1）へ下りて、帰ってくる
void test_stairs_down_to_negative_floor_and_back()
{
    visit(0, 0, 0, true, false, true, true); // 東だけ開いている
    const FloorPosition exit = mapper.addSlope(FloorPosition(0, 0, 0), EAST, -1, 2, SlopeKind::Stairs);
    assertPosition(-1, 3, 0, exit);
    TEST_ASSERT_EQUAL_INT(-1, requireCell(-1, 1, 0).floor);
    TEST_ASSERT_TRUE(requireCell(-1, 2, 0).slope);

    // 下の階は行き止まり。もう行くところはない
    TEST_ASSERT_TRUE(explorer.decideNextMove(mapper, pose(-1, 3, 0, EAST), walls(true, true, false, true)).finished);

    const SearchResult result = explorer.decideReturnMove(mapper, pose(-1, 3, 0, EAST));
    assertNext(result, SearchMove::Back, WEST, 0, 0, 0);
    TEST_ASSERT_TRUE(result.nextIsSlope);
    TEST_ASSERT_EQUAL_INT(2, result.slopeTiles);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(SlopeKind::Stairs), static_cast<int>(result.slopeKind));
}

// 長い坂ほど経路のコストが大きい（坂のタイル数に比例）
void test_long_slope_costs_more()
{
    // 1階: (0, 0)〜(4, 0) が東西の通路。北へ上る坂が2つ
    //   (0, 0) から 3 タイルの坂 → 2階 (0, 4)
    //   (4, 0) から 1 タイルの坂 → 2階 (4, 2)
    // 2階: (4, 2) → (4, 4) → (0, 4) が通路でつながっている（6 マス）
    for (int x = 0; x <= 4; x++)
    {
        visit(0, x, 0, x == 0 || x == 4 ? false : true, x == 4, true, x == 0);
    }
    mapper.addSlope(FloorPosition(0, 0, 0), NORTH, 1, 3);
    mapper.addSlope(FloorPosition(0, 4, 0), NORTH, 1, 1);
    visit(1, 4, 2, false, true, false, true);
    visit(1, 4, 3, false, true, false, true);
    visit(1, 4, 4, true, true, false, false);
    for (int x = 1; x <= 3; x++)
    {
        visit(1, x, 4, true, false, true, false);
    }
    visit(1, 0, 4, true, false, false, true);

    // 2階の (0, 4) から 1階の (1, 0) へ。長い坂を下りれば 3 タイルだが、
    // 坂のコスト（200 × 3）が大きいので、2階を回って短い坂を下りる（11 タイル）
    FloorPosition path[16];
    TEST_ASSERT_EQUAL_INT(11, mapper.shortestPath(FloorPosition(1, 0, 4), FloorPosition(0, 1, 0), path, 16));
    assertPosition(1, 4, 2, path[6]);
    assertPosition(0, 4, 0, path[7]);
    TEST_ASSERT_EQUAL_INT(EAST, mapper.nextStepTo(FloorPosition(1, 0, 4), FloorPosition(0, 1, 0)).dir);
    TEST_ASSERT_EQUAL_INT(EAST, mapper.nextStepTo(FloorPosition(0, 2, 0), FloorPosition(1, 0, 4)).dir);
}

// ---- 容量 -------------------------------------------------------------------

void test_full_map_is_handled()
{
    for (int i = 0; i < MazeMapper::kMaxCells; i++)
    {
        mapper.markVisited(0, i % 200 - 100, i / 200);
    }
    TEST_ASSERT_EQUAL_INT(MazeMapper::kMaxCells, mapper.cellCount());
    TEST_ASSERT_FALSE(mapper.overflowed());

    // もう入らない。落ちずに「探索終了」になる
    const SearchResult result =
        explorer.decideNextMove(mapper, pose(0, 120, 120, NORTH), walls(false, false, false, false));
    TEST_ASSERT_TRUE(mapper.overflowed());
    TEST_ASSERT_EQUAL_INT(MazeMapper::kMaxCells, mapper.cellCount());
    TEST_ASSERT_TRUE(result.finished);
}

void test_out_of_range_is_ignored()
{
    mapper.markVisited(0, 200, 0);
    mapper.markVisited(MazeMapper::kMaxFloor + 1, 0, 0);
    mapper.markVisited(MazeMapper::kMinFloor - 1, 0, 0);
    TEST_ASSERT_EQUAL_INT(0, mapper.cellCount());
    TEST_ASSERT_NULL(mapper.findCell(0, 200, 0));
    TEST_ASSERT_FALSE(mapper.isUnexplored(FloorPosition(MazeMapper::kMaxFloor + 1, 0, 0)));

    // 坂の先が範囲外なら記録しない
    mapper.addSlope(FloorPosition(MazeMapper::kMaxFloor, 0, 0), NORTH, MazeMapper::kMaxFloor + 1);
    mapper.addSlope(FloorPosition(0, 0, 125), NORTH, 1, 3);
    TEST_ASSERT_EQUAL_INT(0, mapper.slopeCount());
    TEST_ASSERT_EQUAL_INT(0, mapper.cellCount());

    // 一番下・一番上の階は使える
    mapper.markVisited(MazeMapper::kMinFloor, 1, 2);
    mapper.markVisited(MazeMapper::kMaxFloor, 1, 2);
    TEST_ASSERT_EQUAL_INT(MazeMapper::kMinFloor, requireCell(MazeMapper::kMinFloor, 1, 2).floor);
    TEST_ASSERT_EQUAL_INT(MazeMapper::kMaxFloor, requireCell(MazeMapper::kMaxFloor, 1, 2).floor);
    TEST_ASSERT_EQUAL_INT(2, mapper.cellCount());
}

// ---- シミュレーション（探索して帰るまで） ------------------------------------

void test_simulation_single_floor()
{
    static const char *const floor0[] = {
        "+-+-+-+-+",
        "|   |   |",
        "+ +-+ + +",
        "| |     |",
        "+ + +-+-+",
        "|   |   |",
        "+-+ + + +",
        "|S      |",
        "+-+-+-+-+",
    };
    static const char *const *const floors[] = {floor0};
    const sim::World world(floors, 1, 9);

    const sim::RunResult result = sim::run(world, mapper);
    assertCompleteRun(world, result, 0);
    TEST_ASSERT_EQUAL_INT(16, visitedCount());
}

void test_simulation_two_floors()
{
    static const char *const floor0[] = {
        "+-+-+-+-+-+",
        "| | | | | |",
        "+-+-+-+-+-+",
        "| | | | | |",
        "+-+-+-+-+-+",
        "|  B|/|#| |",
        "+ + + + +-+",
        "|      C R|",
        "+ +-+ + + +",
        "|S        |",
        "+-+-+-+-+-+",
    };
    static const char *const floor1[] = {
        "+-+-+-+-+-+",
        "|   |     |",
        "+ +-+ +-+ +",
        "|     |   |",
        "+-+-+ +-+-+",
        "| | |/| | |",
        "+-+-+-+-+-+",
        "| | | | | |",
        "+-+-+-+-+-+",
        "| | | | | |",
        "+-+-+-+-+-+",
    };
    static const char *const *const floors[] = {floor0, floor1};
    static const sim::SlopeSpec slopes[] = {{2, 2, 0, NORTH, 1}};
    const sim::World world(floors, 2, 11, slopes, 1);

    TEST_ASSERT_EQUAL_INT(21, world.countReachable());

    const sim::RunResult result = sim::run(world, mapper);
    assertCompleteRun(world, result, 1);
    TEST_ASSERT_TRUE(requireCell(0, 1, 2).isBlue);
    TEST_ASSERT_TRUE(requireCell(0, 3, 1).isCheckpoint);
}

// 坂を下る向きで見つける（上の階からスタート。階の番号は「スタートした階が 0」なので下の階は -1）
void test_simulation_slope_found_going_down()
{
    static const char *const upper[] = {
        "+-+-+-+",
        "|  S  |",
        "+-+ +-+",
        "| |/| |",
        "+-+-+-+",
        "| | | |",
        "+-+-+-+",
    };
    static const char *const lower[] = {
        "+-+-+-+",
        "| | | |",
        "+-+-+-+",
        "| |/| |",
        "+-+ +-+",
        "|  C  |",
        "+-+-+-+",
    };
    static const char *const *const floors[] = {lower, upper}; // 下の階から
    static const sim::SlopeSpec slopes[] = {{0, -1, 0, SOUTH, -1}};
    const sim::World world(floors, 2, 7, slopes, 1);

    TEST_ASSERT_EQUAL_INT(6, world.countReachable());

    const sim::RunResult result = sim::run(world, mapper);
    assertCompleteRun(world, result, 1);
    TEST_ASSERT_EQUAL_INT(-1, result.lowestFloor);
    assertPosition(0, 0, 0, mapper.slopeAt(0).from);
    assertPosition(-1, 0, -2, mapper.slopeAt(0).to);
}

// 3 階分: スタートの階から 2 タイルの坂で上の階へ、3 タイルの階段で下の階へ
void test_simulation_three_floors_with_long_slope_and_stairs()
{
    static const char *const below[] = { // -1 階: 階段 (2〜4, 1) を下りた先が (5, 1)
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
    static const char *const start[] = { // 0 階: 坂 (0, 1〜2) は北へ上る。階段 (2〜4, 1) は東へ下る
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
    static const char *const above[] = { // 1 階: 坂を上った先が (0, 3)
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
    static const char *const *const floors[] = {below, start, above};
    static const sim::SlopeSpec slopes[] = {
        {0, 1, 0, NORTH, 1, 2, SlopeKind::Ramp},
        {2, 1, 0, EAST, -1, 3, SlopeKind::Stairs},
    };
    const sim::World world(floors, 3, 11, slopes, 2);

    TEST_ASSERT_EQUAL_INT(34, world.countReachable());

    const sim::RunResult result = sim::run(world, mapper);
    assertCompleteRun(world, result, 2);
    TEST_ASSERT_EQUAL_INT(-1, result.lowestFloor);
    TEST_ASSERT_EQUAL_INT(1, result.highestFloor);

    const Step up = mapper.stepFrom(FloorPosition(0, 0, 0), NORTH);
    TEST_ASSERT_TRUE(up.slope);
    TEST_ASSERT_EQUAL_INT(2, up.slopeTiles);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(SlopeKind::Ramp), static_cast<int>(up.slopeKind));
    assertPosition(1, 0, 3, up.to);

    const Step down = mapper.stepFrom(FloorPosition(0, 1, 1), EAST);
    TEST_ASSERT_TRUE(down.slope);
    TEST_ASSERT_EQUAL_INT(3, down.slopeTiles);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(SlopeKind::Stairs), static_cast<int>(down.slopeKind));
    assertPosition(-1, 5, 1, down.to);

    TEST_ASSERT_TRUE(requireCell(1, 2, 4).isCheckpoint);
    TEST_ASSERT_TRUE(requireCell(-1, 5, 2).isCheckpoint);
    TEST_ASSERT_TRUE(requireCell(-1, 3, 0).isRed);
}

// ---- ランダムな迷路で、探索して帰るまで -------------------------------------

namespace
{

// ランダムな迷路（MazeSimulator の書式）を作る。
// floorCount 階建てで、隣り合う階の間に坂か階段を 1〜2 本（1〜maxSlopeTiles タイル、上りか下りかもランダム）置く。
// スタートはランダムな階のランダムなタイル
class RandomMaze
{
public:
    static constexpr int kMaxSize = 24;
    static constexpr int kMaxFloors = 4;
    static constexpr int kMaxSlopes = 2 * (kMaxFloors - 1);

    sim::World generate(uint32_t seed, int width, int height, int floorCount, int maxSlopeTiles,
                        int specialPercent)
    {
        state_ = seed;
        width_ = width;
        height_ = height;
        slopeCount_ = 0;
        const int rowCount = 2 * height + 1;
        const int columnCount = 2 * width + 1;

        // 全部壁にする
        for (int f = 0; f < floorCount; f++)
        {
            for (int r = 0; r < rowCount; r++)
            {
                for (int c = 0; c < columnCount; c++)
                {
                    text_[f][r][c] = r % 2 == 0 ? (c % 2 == 0 ? '+' : '-') : (c % 2 == 0 ? '|' : ' ');
                }
                text_[f][r][columnCount] = '\0';
                rows_[f][r] = text_[f][r];
            }
            floors_[f] = rows_[f];
        }

        // 坂・階段（入口と出口が迷路の中にあり、ほかの坂と重ならないところ）
        for (int lower = 0; lower + 1 < floorCount; lower++)
        {
            const int count = 1 + below(2);
            for (int i = 0; i < count; i++)
            {
                placeSlope(lower, maxSlopeTiles);
            }
        }

        const int startFloor = below(floorCount);
        int startColumn = below(width);
        int startRow = below(height);
        while (isRampTile(startFloor, startColumn, startRow))
        {
            startColumn = below(width);
            startRow = below(height);
        }

        // 各階: 全域木で全部つなげてから、ところどころ壁を抜いて輪を作る（坂のタイルは除く）
        for (int f = 0; f < floorCount; f++)
        {
            carve(f);
            for (int i = 0; i < width * height / 4; i++)
            {
                const int c = below(width);
                const int r = below(height);
                const Direction d = static_cast<Direction>(below(4));
                if (inside(c + deltaX(d), r - deltaY(d)) && !isRampTile(f, c, r) &&
                    !isRampTile(f, c + deltaX(d), r - deltaY(d)))
                {
                    openWall(f, c, r, d);
                }
            }
        }

        // 黒・赤・青・チェックポイント（スタート・坂の入口と出口には置かない）
        for (int f = 0; f < floorCount; f++)
        {
            for (int r = 0; r < height; r++)
            {
                for (int c = 0; c < width; c++)
                {
                    if (isRampTile(f, c, r))
                    {
                        tile(f, c, r) = '/';
                        continue;
                    }
                    const bool keepPlain = (f == startFloor && c == startColumn && r == startRow) || isEndTile(f, c, r);
                    if (!keepPlain && below(100) < specialPercent)
                    {
                        tile(f, c, r) = "#RBC"[below(4)];
                    }
                }
            }
        }
        tile(startFloor, startColumn, startRow) = 'S';

        // 坂の入口 → 最初の坂のタイル、最後の坂のタイル → 出口 の壁を開ける
        for (int i = 0; i < slopeCount_; i++)
        {
            const PlacedSlope &slope = slopes_[i];
            openWall(slope.from, column(slope, -1), row(slope, -1), slope.dir);
            openWall(slope.to, column(slope, slope.tiles - 1), row(slope, slope.tiles - 1), slope.dir);
            specs_[i] = sim::SlopeSpec{slope.column - startColumn, startRow - slope.row, slope.from - startFloor,
                                       slope.dir, slope.to - startFloor, slope.tiles, slope.kind};
        }
        return sim::World(floors_, floorCount, rowCount, specs_, slopeCount_);
    }

    int slopeCount() const { return slopeCount_; }

private:
    // 坂の最初のタイルが (column, row)。from の階から dir へ進んで入り、to の階へ出る
    struct PlacedSlope
    {
        int column;
        int row;
        int from;
        int to;
        int tiles;
        Direction dir;
        SlopeKind kind;
    };

    // 坂の k 枚目のタイル（k = -1 が入口、k = tiles が出口）
    static int column(const PlacedSlope &slope, int k) { return slope.column + deltaX(slope.dir) * k; }
    static int row(const PlacedSlope &slope, int k) { return slope.row - deltaY(slope.dir) * k; }

    int below(int n)
    {
        state_ = state_ * 1664525u + 1013904223u;
        return static_cast<int>((state_ >> 8) % static_cast<uint32_t>(n));
    }

    bool inside(int c, int r) const { return c >= 0 && c < width_ && r >= 0 && r < height_; }
    char &tile(int f, int c, int r) { return text_[f][2 * r + 1][2 * c + 1]; }

    bool isRampTile(int f, int c, int r) const
    {
        for (int i = 0; i < slopeCount_; i++)
        {
            const PlacedSlope &slope = slopes_[i];
            if (slope.from != f && slope.to != f)
            {
                continue;
            }
            for (int k = 0; k < slope.tiles; k++)
            {
                if (column(slope, k) == c && row(slope, k) == r)
                {
                    return true;
                }
            }
        }
        return false;
    }

    bool isEndTile(int f, int c, int r) const
    {
        for (int i = 0; i < slopeCount_; i++)
        {
            const PlacedSlope &slope = slopes_[i];
            if ((slope.from == f && column(slope, -1) == c && row(slope, -1) == r) ||
                (slope.to == f && column(slope, slope.tiles) == c && row(slope, slope.tiles) == r))
            {
                return true;
            }
        }
        return false;
    }

    void placeSlope(int lower, int maxTiles)
    {
        for (int attempt = 0; attempt < 50 && slopeCount_ < kMaxSlopes; attempt++)
        {
            PlacedSlope slope;
            slope.dir = static_cast<Direction>(below(4));
            slope.tiles = 1 + below(maxTiles);
            slope.kind = below(2) == 0 ? SlopeKind::Ramp : SlopeKind::Stairs;
            const bool up = below(2) == 0;
            slope.from = up ? lower : lower + 1;
            slope.to = up ? lower + 1 : lower;
            slope.column = below(width_);
            slope.row = below(height_);

            const int entranceColumn = column(slope, -1);
            const int entranceRow = row(slope, -1);
            const int exitColumn = column(slope, slope.tiles);
            const int exitRow = row(slope, slope.tiles);
            bool ok = inside(entranceColumn, entranceRow) && inside(exitColumn, exitRow) &&
                      !isRampTile(slope.from, entranceColumn, entranceRow) &&
                      !isRampTile(slope.to, exitColumn, exitRow);
            for (int k = 0; ok && k < slope.tiles; k++)
            {
                const int c = column(slope, k);
                const int r = row(slope, k);
                ok = !isRampTile(slope.from, c, r) && !isRampTile(slope.to, c, r) &&
                     !isEndTile(slope.from, c, r) && !isEndTile(slope.to, c, r);
            }
            if (ok)
            {
                slopes_[slopeCount_++] = slope;
                return;
            }
        }
    }

    void openWall(int f, int c, int r, Direction d)
    {
        text_[f][2 * r + 1 - deltaY(d)][2 * c + 1 + deltaX(d)] = ' ';
    }

    // 深さ優先で全域木を掘る（坂のタイルで分かれた部分があれば、それぞれで掘る）
    void carve(int f)
    {
        bool seen[kMaxSize * kMaxSize] = {};
        int stack[kMaxSize * kMaxSize];
        for (int root = 0; root < width_ * height_; root++)
        {
            if (seen[root] || isRampTile(f, root % width_, root / width_))
            {
                continue;
            }
            int top = 0;
            stack[top++] = root;
            seen[root] = true;
            while (top > 0)
            {
                const int c = stack[top - 1] % width_;
                const int r = stack[top - 1] / width_;
                Direction options[4];
                int count = 0;
                for (int d = 0; d < 4; d++)
                {
                    const int nc = c + deltaX(static_cast<Direction>(d));
                    const int nr = r - deltaY(static_cast<Direction>(d));
                    if (inside(nc, nr) && !isRampTile(f, nc, nr) && !seen[nr * width_ + nc])
                    {
                        options[count++] = static_cast<Direction>(d);
                    }
                }
                if (count == 0)
                {
                    top--;
                    continue;
                }
                const Direction d = options[below(count)];
                openWall(f, c, r, d);
                const int next = (r - deltaY(d)) * width_ + (c + deltaX(d));
                seen[next] = true;
                stack[top++] = next;
            }
        }
    }

    uint32_t state_ = 1;
    int width_ = 0;
    int height_ = 0;
    int slopeCount_ = 0;
    PlacedSlope slopes_[kMaxSlopes] = {};
    sim::SlopeSpec specs_[kMaxSlopes] = {};
    char text_[kMaxFloors][2 * kMaxSize + 1][2 * kMaxSize + 2];
    const char *rows_[kMaxFloors][2 * kMaxSize + 1];
    const char *const *floors_[kMaxFloors];
};

RandomMaze randomMaze; // 約 10KB なので static に置く

} // namespace

// 試す迷路の数。PC で多めに試すときは -D RANDOM_MAZE_COUNT=5000 など
#ifndef RANDOM_MAZE_COUNT
#define RANDOM_MAZE_COUNT 200
#endif

void test_simulation_random_mazes()
{
    char message[48];
    int multiFloorRuns = 0;
    int longSlopes = 0;
    for (uint32_t seed = 1; seed <= RANDOM_MAZE_COUNT; seed++)
    {
        const int floorCount = 1 + static_cast<int>(seed % RandomMaze::kMaxFloors);
        const int width = 3 + static_cast<int>(seed % 8);
        const int height = 3 + static_cast<int>((seed * 7) % 8);
        const sim::World world = randomMaze.generate(seed, width, height, floorCount, 3, 12);
        const sim::RunResult result = sim::run(world, mapper, 5000);

        snprintf(message, sizeof(message), "seed=%lu floors=%d", static_cast<unsigned long>(seed), floorCount);
        TEST_ASSERT_TRUE_MESSAGE(result.explored, message);
        TEST_ASSERT_TRUE_MESSAGE(result.returnedHome, message);
        TEST_ASSERT_EQUAL_INT_MESSAGE(0, result.crashes, message);
        TEST_ASSERT_EQUAL_INT_MESSAGE(0, result.wrongArrivals, message);
        TEST_ASSERT_EQUAL_INT_MESSAGE(mapper.slopeCount(), result.slopeDetections, message); // 同じ坂を2回見つけない
        TEST_ASSERT_EQUAL_INT_MESSAGE(world.countReachable(), visitedCount(), message);
        TEST_ASSERT_FALSE_MESSAGE(mapper.overflowed(), message);

        if (result.highestFloor - result.lowestFloor >= 2)
        {
            multiFloorRuns++;
        }
        for (int i = 0; i < mapper.slopeCount(); i++)
        {
            longSlopes += mapper.slopeAt(i).tiles >= 2 ? 1 : 0;
        }
    }
    // 3 階以上を回った迷路・2 タイル以上の坂が、ちゃんと試されている
    TEST_ASSERT_TRUE(multiFloorRuns >= 20);
    TEST_ASSERT_TRUE(longSlopes >= 20);
}

// 障害物のある迷路を探索して帰る。
//   ・本当に通れない所（通路の約 5%）は、いつも、どちら側からも進めない
//   ・通れる所でも、測り方の誤差で 8 回に 1 回は「障害物で進めない」になる
// 戻り値: スタートに帰れたか
template <class ExplorerT>
bool runWithObstacles(ExplorerT &searcher, const sim::World &world, uint32_t seed)
{
    const auto hash = [](uint32_t v) {
        v = (v ^ (v >> 16)) * 0x45d9f3bu;
        v = (v ^ (v >> 16)) * 0x45d9f3bu;
        return v ^ (v >> 16);
    };
    const auto key = [&](const FloorPosition &p) {
        return hash(seed * 7919u + static_cast<uint32_t>((p.floor + 8) * 65536 + (p.y + 128) * 256 + p.x + 128));
    };

    mapper.clear();
    searcher.reset();
    RobotPose robot;
    bool returning = false;
    for (uint32_t move = 0; move < 5000; move++)
    {
        const std::array<bool, 4> seen = world.senseWalls(robot);
        SearchResult next;
        if (returning)
        {
            mapper.updateMap(robot, seen);
            next = searcher.decideReturnMove(mapper, robot);
        }
        else
        {
            next = searcher.decideNextMove(mapper, robot, seen);
        }
        if (next.finished)
        {
            if (returning)
            {
                break;
            }
            returning = true;
            continue;
        }

        robot.dir = next.absoluteDirection;
        const FloorPosition from = robot.position();
        RobotPose moved = robot;
        sim::SlopePassage passage;
        const sim::MoveOutcome outcome = world.forward(moved, &passage);
        TEST_ASSERT_TRUE(outcome != sim::MoveOutcome::Crash);
        const bool realObstacle = hash(key(from) + key(moved.position())) % 100 < 5;
        if (realObstacle || hash(seed + move * 104729u) % 8 == 0)
        {
            mapper.markObstacle(from, robot.dir);
        }
        else if (outcome == sim::MoveOutcome::Black)
        {
            mapper.markBlack(from.floor, from.x + deltaX(robot.dir), from.y + deltaY(robot.dir));
        }
        else if (outcome == sim::MoveOutcome::Red)
        {
            mapper.markRed(from.floor, from.x + deltaX(robot.dir), from.y + deltaY(robot.dir));
        }
        else
        {
            robot = moved;
            if (outcome == sim::MoveOutcome::Slope)
            {
                mapper.addSlope(from, robot.dir, from.floor + passage.levelChange, passage.tiles, passage.kind);
            }
            mapper.markPassed(from, robot.dir);
        }
    }
    return returning && robot.position() == FloorPosition(0, 0, 0);
}

void test_simulation_returns_home_despite_obstacles()
{
    static FornaxExplorer fornaxExplorer;
    Explorer rightHand;
    int failedRightHand = 0;
    int failedFornax = 0;
    int visited = 0;
    for (uint32_t seed = 1; seed <= RANDOM_MAZE_COUNT; seed++)
    {
        const int floorCount = 1 + static_cast<int>(seed % RandomMaze::kMaxFloors);
        const int width = 3 + static_cast<int>(seed % 8);
        const int height = 3 + static_cast<int>((seed * 7) % 8);
        const sim::World world = randomMaze.generate(seed, width, height, floorCount, 3, 12);
        failedRightHand += runWithObstacles(rightHand, world, seed) ? 0 : 1;
        failedFornax += runWithObstacles(fornaxExplorer, world, seed) ? 0 : 1;
        visited += visitedCount();
    }
    TEST_ASSERT_EQUAL_INT(0, failedRightHand);
    TEST_ASSERT_EQUAL_INT(0, failedFornax);
    TEST_ASSERT_TRUE(visited > 10 * RANDOM_MAZE_COUNT); // すぐあきらめて帰っているのではない
}

// 地図に入りきらない広さでも、空きがなくなる前に探索をやめてスタートへ帰る
void test_simulation_stops_before_map_is_full()
{
    if (MazeMapper::kMaxCells >= RandomMaze::kMaxSize * RandomMaze::kMaxSize)
    {
        TEST_IGNORE_MESSAGE("RCJ_MAZE_MAX_CELLS is large enough, skipped");
    }

    const sim::World world = randomMaze.generate(12345, RandomMaze::kMaxSize, RandomMaze::kMaxSize, 1, 1, 0);
    const sim::RunResult result = sim::run(world, mapper, 5000);
    TEST_ASSERT_TRUE(result.explored);
    TEST_ASSERT_TRUE(result.returnedHome);
    TEST_ASSERT_EQUAL_INT(0, result.crashes);
    TEST_ASSERT_EQUAL_INT(0, result.wrongArrivals);
    TEST_ASSERT_FALSE(mapper.overflowed());
    TEST_ASSERT_FALSE(mapper.canExplore());
    TEST_ASSERT_TRUE(visitedCount() < world.countReachable());
}

// ---- Fornax（訪問回数・直進優先・行き止まり・フローティングウォール） ------------

namespace
{

FornaxExplorer fornax; // 約 10 KB なので static に置く

} // namespace

// 訪問回数が同じなら 前 > 左 > 右 > 後
void test_fornax_goes_straight_then_left()
{
    fornax.reset();
    // (0, 0) で北を向き、前・右・左が開いている → 前
    assertNext(fornax.decideNextMove(mapper, pose(0, 0, 0, NORTH), walls(false, false, true, false)),
               SearchMove::Forward, NORTH, 0, 0, 1);

    mapper.clear();
    fornax.reset();
    // 前が壁で、右・左が開いている → 左（拡張右手法の Explorer なら右）
    assertNext(fornax.decideNextMove(mapper, pose(0, 0, 0, NORTH), walls(true, false, true, false)),
               SearchMove::Left, WEST, 0, -1, 0);
}

// 行き止まりから戻ったら、行き止まりのタイルは壁とみなし、もう一方の未探索タイルへ
void test_fornax_dead_end_becomes_wall()
{
    fornax.reset();
    // (0,0) S: 北だけ開いている
    assertNext(fornax.decideNextMove(mapper, pose(0, 0, 0, NORTH), walls(false, true, true, true)),
               SearchMove::Forward, NORTH, 0, 0, 1);
    // (0,1): 北 (0,2) と東 (1,1) が開いている → 直進
    assertNext(fornax.decideNextMove(mapper, pose(0, 0, 1, NORTH), walls(false, false, false, true)),
               SearchMove::Forward, NORTH, 0, 0, 2);
    // (0,2): 行き止まり → 戻る
    assertNext(fornax.decideNextMove(mapper, pose(0, 0, 2, NORTH), walls(true, true, false, true)),
               SearchMove::Back, SOUTH, 0, 0, 1);
    // (0,1) に南向きで戻った: (0,2) は壁とみなされ、未探索の (1,1)（南向きなので左）へ
    const SearchResult next = fornax.decideNextMove(mapper, pose(0, 0, 1, SOUTH), walls(false, true, false, false));
    TEST_ASSERT_TRUE(fornax.isVirtualWall(mapper, FloorPosition(0, 0, 2)));
    TEST_ASSERT_FALSE(fornax.isVirtualWall(mapper, FloorPosition(0, 0, 1)));
    TEST_ASSERT_EQUAL_INT(2, fornax.visitCount(mapper, FloorPosition(0, 0, 1)));
    assertNext(next, SearchMove::Left, EAST, 0, 1, 1);
}

// 記録（未探索タイル）と今いるタイルの最短経路に使われない輪の反対側は、壁とみなす
void test_fornax_prunes_tiles_off_shortest_paths()
{
    fornax.reset();
    //  (0,2) 未探索
    //  (0,1) (1,1)
    //  (0,0) (1,0)   4 つは輪になっている
    visit(0, 1, 0, false, true, true, false);
    visit(0, 1, 1, true, true, false, false);
    visit(0, 0, 1, false, false, false, true);
    const SearchResult next = fornax.decideNextMove(mapper, pose(0, 0, 0, NORTH), walls(false, false, true, true));
    TEST_ASSERT_EQUAL_INT(1, fornax.frontierCount());
    TEST_ASSERT_TRUE(fornax.isVirtualWall(mapper, FloorPosition(0, 1, 0)));
    TEST_ASSERT_TRUE(fornax.isVirtualWall(mapper, FloorPosition(0, 1, 1)));
    TEST_ASSERT_FALSE(fornax.isVirtualWall(mapper, FloorPosition(0, 0, 1)));
    assertNext(next, SearchMove::Forward, NORTH, 0, 0, 1);
}

// 未探索タイルがなくなったら finished
void test_fornax_finishes_when_nothing_left()
{
    fornax.reset();
    const SearchResult next = fornax.decideNextMove(mapper, pose(0, 0, 0, NORTH), walls(true, true, true, true));
    TEST_ASSERT_TRUE(next.finished);
    TEST_ASSERT_EQUAL_INT(0, fornax.frontierCount());
}

// 手で書いた迷路（3 階・坂と階段つき）を全部回って帰る
void test_fornax_simulation_three_floors()
{
    const char *const below[] = {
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
    const char *const start[] = {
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
    const char *const above[] = {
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
    const char *const *const floors[] = {below, start, above};
    const sim::SlopeSpec slopes[] = {
        {0, 1, 0, NORTH, 1, 2, SlopeKind::Ramp},
        {2, 1, 0, EAST, -1, 3, SlopeKind::Stairs},
    };
    const sim::World world(floors, 3, 11, slopes, 2);
    const sim::RunResult result = sim::runWith(fornax, world, mapper);
    assertCompleteRun(world, result, 2);
}

// ランダムな迷路（輪あり・1〜4 階・坂と階段・黒・赤・青・チェックポイント）を全部回って帰る。
// 右手法（Explorer）とも比べる
void test_fornax_simulation_random_mazes()
{
    char message[48];
    long fornaxMoves = 0;
    long rightHandMoves = 0;
    int fornaxWins = 0;
    for (uint32_t seed = 1; seed <= RANDOM_MAZE_COUNT; seed++)
    {
        const int floorCount = 1 + static_cast<int>(seed % RandomMaze::kMaxFloors);
        const int width = 3 + static_cast<int>(seed % 8);
        const int height = 3 + static_cast<int>((seed * 7) % 8);
        snprintf(message, sizeof(message), "seed=%lu floors=%d", static_cast<unsigned long>(seed), floorCount);

        const sim::World world = randomMaze.generate(seed, width, height, floorCount, 3, 12);
        const sim::RunResult result = sim::runWith(fornax, world, mapper, 5000);
        TEST_ASSERT_TRUE_MESSAGE(result.explored, message);
        TEST_ASSERT_TRUE_MESSAGE(result.returnedHome, message);
        TEST_ASSERT_EQUAL_INT_MESSAGE(0, result.crashes, message);
        TEST_ASSERT_EQUAL_INT_MESSAGE(0, result.wrongArrivals, message);
        TEST_ASSERT_EQUAL_INT_MESSAGE(mapper.slopeCount(), result.slopeDetections, message);
        TEST_ASSERT_EQUAL_INT_MESSAGE(world.countReachable(), visitedCount(), message);
        TEST_ASSERT_FALSE_MESSAGE(mapper.overflowed(), message);
        TEST_ASSERT_FALSE_MESSAGE(fornax.frontierOverflowed(), message);

        const sim::World again = randomMaze.generate(seed, width, height, floorCount, 3, 12);
        const sim::RunResult rightHand = sim::run(again, mapper, 5000);
        fornaxMoves += result.searchMoves + result.returnMoves;
        rightHandMoves += rightHand.searchMoves + rightHand.returnMoves;
        fornaxWins += result.searchMoves + result.returnMoves < rightHand.searchMoves + rightHand.returnMoves ? 1 : 0;
    }
    printf("  Fornax %ld moves, right hand %ld moves (%d mazes, Fornax shorter in %d)\n", fornaxMoves,
           rightHandMoves, RANDOM_MAZE_COUNT, fornaxWins);
}

// 地図に入りきらない広さでも、空きがなくなる前に探索をやめてスタートへ帰る
void test_fornax_stops_before_map_is_full()
{
    if (MazeMapper::kMaxCells >= RandomMaze::kMaxSize * RandomMaze::kMaxSize)
    {
        TEST_IGNORE_MESSAGE("RCJ_MAZE_MAX_CELLS is large enough, skipped");
    }
    const sim::World world = randomMaze.generate(12345, RandomMaze::kMaxSize, RandomMaze::kMaxSize, 1, 1, 0);
    const sim::RunResult result = sim::runWith(fornax, world, mapper, 5000);
    TEST_ASSERT_TRUE(result.explored);
    TEST_ASSERT_TRUE(result.returnedHome);
    TEST_ASSERT_EQUAL_INT(0, result.crashes);
    TEST_ASSERT_EQUAL_INT(0, result.wrongArrivals);
    TEST_ASSERT_FALSE(mapper.overflowed());
}

void test_print_map()
{
    visit(0, 0, 0, false, true, true, true);
    visit(0, 0, 1, true, false, false, true);
    mapper.markBlack(0, 1, 1);

    static char text[128];
    text[0] = '\0';
    struct Appender
    {
        static void append(const char *line, void *user)
        {
            char *out = static_cast<char *>(user);
            strcat(out, line);
            strcat(out, "\n");
        }
    };
    const RobotPose robot = pose(0, 0, 1, EAST);
    printMap(mapper, 0, Appender::append, text, &robot);
    TEST_ASSERT_EQUAL_STRING(
        "+-+ +\n"
        "|> # \n"
        "+ + +\n"
        "|S|  \n"
        "+-+ +\n",
        text);
}

int runAllTests()
{
    UNITY_BEGIN();
    RUN_TEST(test_cell_is_4_bytes);
    RUN_TEST(test_direction_helpers);
    RUN_TEST(test_update_map_writes_walls_without_creating_neighbors);
    RUN_TEST(test_wall_is_shared_with_existing_neighbor);
    RUN_TEST(test_mark_false_does_not_create_cell);
    RUN_TEST(test_right_hand_order);
    RUN_TEST(test_goes_to_nearest_unexplored_through_visited_tiles);
    RUN_TEST(test_blue_tile_is_avoided);
    RUN_TEST(test_black_and_red_are_not_entered);
    RUN_TEST(test_unreachable_unexplored_tile_finishes_search);
    RUN_TEST(test_obstacle_blocks_unvisited_tile);
    RUN_TEST(test_obstacle_on_only_way_home_is_retried);
    RUN_TEST(test_obstacle_takes_detour_through_same_tile);
    RUN_TEST(test_obstacle_during_exploration);
    RUN_TEST(test_obstacle_at_known_slope);
    RUN_TEST(test_passing_clears_blocked_tile);
    RUN_TEST(test_add_slope_records_both_floors);
    RUN_TEST(test_no_phantom_tile_behind_slope_exit);
    RUN_TEST(test_slope_tile_cannot_be_entered_from_side);
    RUN_TEST(test_known_slope_is_crossed_as_slope_move);
    RUN_TEST(test_return_home_across_slope);
    RUN_TEST(test_multi_tile_slope_records_all_tiles);
    RUN_TEST(test_stairs_down_to_negative_floor_and_back);
    RUN_TEST(test_long_slope_costs_more);
    RUN_TEST(test_full_map_is_handled);
    RUN_TEST(test_out_of_range_is_ignored);
    RUN_TEST(test_simulation_single_floor);
    RUN_TEST(test_simulation_two_floors);
    RUN_TEST(test_simulation_slope_found_going_down);
    RUN_TEST(test_simulation_three_floors_with_long_slope_and_stairs);
    RUN_TEST(test_simulation_random_mazes);
    RUN_TEST(test_simulation_returns_home_despite_obstacles);
    RUN_TEST(test_simulation_stops_before_map_is_full);
    RUN_TEST(test_fornax_goes_straight_then_left);
    RUN_TEST(test_fornax_dead_end_becomes_wall);
    RUN_TEST(test_fornax_prunes_tiles_off_shortest_paths);
    RUN_TEST(test_fornax_finishes_when_nothing_left);
    RUN_TEST(test_fornax_simulation_three_floors);
    RUN_TEST(test_fornax_simulation_random_mazes);
    RUN_TEST(test_fornax_stops_before_map_is_full);
    RUN_TEST(test_print_map);
    return UNITY_END();
}

#ifdef ARDUINO
#include <Arduino.h>

void setup()
{
    delay(2000); // USB シリアルがつながるのを待つ
    runAllTests();
}

void loop()
{
}
#else
int main()
{
    return runAllTests();
}
#endif
