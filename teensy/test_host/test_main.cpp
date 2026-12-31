// PC で動かすテスト（Arduino を使わない core/ と Mapping ライブラリ）。
// 実行: test_host/run_tests.ps1（Windows）
// Mac / Linux: リポジトリの一番上で
//   c++ -std=c++17 -O2 -Imapping/src teensy/test_host/test_main.cpp teensy/src/core/*.cpp mapping/src/*.cpp -o /tmp/rescue_tests && /tmp/rescue_tests

#include <array>
#include <cstring>
#include <memory>

#include "TestFramework.hpp"
#include "SimLidar.hpp"

#include "../src/core/FloorColor.hpp"
#include "../src/core/Geometry.hpp"
#include "../src/core/Localization.hpp"
#include "../src/core/Relocalization.hpp"
#include "../src/core/ScanAnalysis.hpp"
#include "../src/core/SlopeTracker.hpp"
#include "../src/core/StsProtocol.hpp"
#include "../src/core/VictimRegistry.hpp"
#include "../src/core/YdlidarCommand.hpp"
#include "../src/core/YdlidarParser.hpp"
#include "Explorer.hpp"
#include "Mapping.hpp"
#include "MazeSimulator.hpp"

using geom::Vec2;
using rcj_maze::Direction;

namespace
{

// 5 x 4 の迷路（S = (0, 0)、x は右 +、y は上 +）
const char *const kMazeRows[] = {
    "+-+-+-+-+-+",
    "|S    |   |",
    "+-+ + + +-+",
    "|   |     |",
    "+ +-+-+ + +",
    "|     |   |",
    "+-+ +-+-+ +",
    "|         |",
    "+-+-+-+-+-+",
};
const char *const *const kMaze[] = {kMazeRows};

// 北へまっすぐの通路（S の北に 2 タイル）
const char *const kCorridorRows[] = {
    "+-+",
    "| |",
    "+ +",
    "| |",
    "+ +",
    "|S|",
    "+-+",
};
const char *const *const kCorridor[] = {kCorridorRows};

// 南にも 5 タイル続く通路（近くに後ろの壁がない）
const char *const kLongCorridorRows[] = {
    "+-+", "| |", "+ +", "| |", "+ +", "|S|", "+ +", "| |", "+ +", "| |", "+ +", "| |", "+ +", "| |", "+ +", "| |", "+-+",
};
const char *const *const kLongCorridor[] = {kLongCorridorRows};

const char *const kCorridorWallRows[] = {
    "+-+",
    "| |",
    "+ +",
    "| |",
    "+-+",
    "|S|",
    "+-+",
};
const char *const *const kCorridorWall[] = {kCorridorWallRows};

rcj_maze::sim::World mazeWorld() { return rcj_maze::sim::World(kMaze, 1, 9); }

sim::SimWorld simOf(const rcj_maze::sim::World &world)
{
    sim::SimWorld s;
    s.addMaze(world, 0);
    return s;
}

// 迷路を全部行ったことにした地図
void buildFullMap(rcj_maze::MazeMapper &map, const rcj_maze::sim::World &world)
{
    map.clear();
    for (int y = -10; y <= 10; y++)
    {
        for (int x = -10; x <= 10; x++)
        {
            if (!world.isTile(0, x, y))
            {
                continue;
            }
            std::array<bool, 4> walls;
            for (int d = 0; d < 4; d++)
            {
                walls[d] = world.hasWall(0, x, y, static_cast<Direction>(d));
            }
            map.updateMap(0, x, y, rcj_maze::NORTH, walls);
        }
    }
}

scan::Scan &scratchScan()
{
    static scan::Scan s;
    return s;
}

} // namespace

// =====================================================================
// 基本
// =====================================================================

TEST(geometry_basics)
{
    CHECK_NEAR(geom::wrap180(190.0f), -170.0f, 1e-4);
    CHECK_NEAR(geom::wrap180(-180.0f), 180.0f, 1e-4);
    CHECK_NEAR(geom::wrap360(-90.0f), 270.0f, 1e-4);
    CHECK(geom::nearestDirection(89.0f) == rcj_maze::EAST);
    CHECK(geom::nearestDirection(-91.0f) == rcj_maze::WEST);
    CHECK(geom::nearestDirection(721.0f) == rcj_maze::NORTH);
    const Vec2 f = geom::headingVector(90.0f);
    CHECK_NEAR(f.x, 1.0, 1e-5);
    CHECK_NEAR(f.y, 0.0, 1e-5);
    const Vec2 r = geom::rightVector(0.0f);
    CHECK_NEAR(r.x, 1.0, 1e-5);
    int x = 0, y = 1;
    geom::rotateQuarter(x, y, 1); // 北 → 東
    CHECK(x == 1 && y == 0);
    const Vec2 q = geom::rotateClockwise(Vec2(0, 100), Vec2(), 90.0f);
    CHECK_NEAR(q.x, 100.0, 1e-3);
    CHECK_NEAR(q.y, 0.0, 1e-3);
}

TEST(sts_protocol)
{
    uint8_t packet[16];
    const size_t n = sts::buildPacket(packet, 1, sts::kInstPing, nullptr, 0);
    const uint8_t expected[] = {0xFF, 0xFF, 0x01, 0x02, 0x01, 0xFB};
    CHECK(n == sizeof(expected));
    CHECK(std::memcmp(packet, expected, sizeof(expected)) == 0);
    CHECK(sts::decodeSigned(sts::encodeSigned(-100)) == -100);
    CHECK(sts::decodeSigned(sts::encodeSigned(2500)) == 2500);

    // 応答 FF FF 01 06 00 <pos 2> <speed 2> CHK
    const uint8_t params[] = {0x00, 0x34, 0x12, 0x10, 0x80};
    uint8_t status[16];
    const size_t m = sts::buildPacket(status, 1, params[0], params + 1, 4);
    sts::StatusParser parser;
    bool done = false;
    for (size_t i = 0; i < m; i++)
    {
        done = parser.push(status[i]);
    }
    CHECK(done);
    CHECK(parser.id() == 1);
    CHECK(parser.length() == 6);
    CHECK(parser.error() == 0);
}

namespace
{
struct ParsedSample
{
    float angle;
    float range;
};
std::vector<ParsedSample> gParsed;
int gRevolutions = 0;

void pushU16(std::vector<uint8_t> &v, uint16_t x)
{
    v.push_back(static_cast<uint8_t>(x & 0xFF));
    v.push_back(static_cast<uint8_t>(x >> 8));
}

std::vector<uint8_t> ydPacket(bool start, float firstDeg, float lastDeg, const std::vector<uint16_t> &rangesMm)
{
    const uint8_t ct = start ? 1 : 0;
    const uint8_t lsn = static_cast<uint8_t>(rangesMm.size());
    const uint16_t fsa = static_cast<uint16_t>((static_cast<int>(firstDeg * 64.0f) << 1) | 1);
    const uint16_t lsa = static_cast<uint16_t>((static_cast<int>(lastDeg * 64.0f) << 1) | 1);
    uint16_t cs = 0x55AA ^ fsa ^ lsa ^ static_cast<uint16_t>(ct | (lsn << 8));
    std::vector<uint8_t> samples;
    for (uint16_t r : rangesMm)
    {
        const uint8_t intensity = 100;
        const uint16_t raw = static_cast<uint16_t>(r << 2);
        samples.push_back(intensity);
        pushU16(samples, raw);
        cs ^= intensity;
        cs ^= raw;
    }
    std::vector<uint8_t> p = {0xAA, 0x55, ct, lsn};
    pushU16(p, fsa);
    pushU16(p, lsa);
    pushU16(p, cs);
    p.insert(p.end(), samples.begin(), samples.end());
    return p;
}
} // namespace

TEST(ydlidar_frequency_reply)
{
    lidar::FrequencyReplyParser reply;
    // 前にごみ（途中まで似ている A5 A5 5A 04）があっても読める。1000 = 10.00 Hz
    const uint8_t bytes[] = {0x12, 0xA5, 0xA5, 0x5A, 0x04, 0x00, 0x00, 0x04, 0xE8, 0x03, 0x00, 0x00};
    for (size_t i = 0; i < sizeof(bytes); i++)
    {
        CHECK(reply.push(bytes[i]) == (i == sizeof(bytes) - 1));
    }
    CHECK(reply.centiHz() == 1000);
}

TEST(ydlidar_frequency_steps)
{
    // どの設定からどの目標へも、範囲（6〜12 Hz）を出ずに着く
    for (int from = 600; from <= 1200; from += 10)
    {
        for (int target = 600; target <= 1200; target += 10)
        {
            int current = from;
            int steps = 0;
            while (const uint8_t command = lidar::nextFrequencyCommand(current, target))
            {
                current += command == lidar::kCommandFrequencyUp1      ? 100
                           : command == lidar::kCommandFrequencyDown1  ? -100
                           : command == lidar::kCommandFrequencyUp01   ? 10
                                                                       : -10;
                if (++steps > 20 || current < 600 || current > 1200)
                {
                    break;
                }
            }
            CHECK(current == target);
        }
    }
}

TEST(ydlidar_parser)
{
    lidar::YdlidarParser parser;
    gParsed.clear();
    gRevolutions = 0;
    parser.setCallbacks([](void *, float a, float r, uint8_t) { gParsed.push_back({a, r}); },
                        [](void *) { gRevolutions++; }, nullptr);
    std::vector<uint8_t> bytes = {0x12, 0xAA, 0x00}; // ゴミ
    const std::vector<uint8_t> p1 = ydPacket(true, 10.0f, 12.0f, {500, 600, 700});
    const std::vector<uint8_t> p2 = ydPacket(false, 359.0f, 1.0f, {800, 900, 1000});
    bytes.insert(bytes.end(), p1.begin(), p1.end());
    bytes.insert(bytes.end(), p2.begin(), p2.end());
    for (uint8_t b : bytes)
    {
        parser.push(b);
    }
    CHECK(gRevolutions == 1);
    CHECK(parser.packets() == 2);
    CHECK(parser.checksumErrors() == 0);
    CHECK(gParsed.size() == 6);
    if (gParsed.size() == 6)
    {
        CHECK_NEAR(gParsed[0].angle, 10.0, 0.05);
        CHECK_NEAR(gParsed[2].angle, 12.0, 0.05);
        CHECK_NEAR(gParsed[1].range, 600.0, 0.01);
        CHECK_NEAR(gParsed[3].angle, 359.0, 0.05); // 0 度をまたぐ
        CHECK_NEAR(gParsed[5].angle, 1.0, 0.05);
    }

    // 壊れたパケットは捨てる
    std::vector<uint8_t> bad = ydPacket(false, 20.0f, 22.0f, {500, 600, 700});
    bad[bad.size() - 1] ^= 0x40;
    const size_t before = gParsed.size();
    for (uint8_t b : bad)
    {
        parser.push(b);
    }
    CHECK(parser.checksumErrors() == 1);
    CHECK(gParsed.size() == before);
}

TEST(floor_color)
{
    color::Rgb white;
    white.r = 1500;
    white.g = 1800;
    white.b = 1500;
    auto rgb = [](int r, int g, int b) {
        color::Rgb c;
        c.r = static_cast<uint16_t>(r);
        c.g = static_cast<uint16_t>(g);
        c.b = static_cast<uint16_t>(b);
        return c;
    };
    CHECK(color::classify(rgb(1480, 1790, 1510), white) == color::FloorColor::White);
    CHECK(color::classify(rgb(200, 220, 210), white) == color::FloorColor::Black);
    CHECK(color::classify(rgb(500, 900, 1600), white) == color::FloorColor::Blue);
    CHECK(color::classify(rgb(1600, 500, 450), white) == color::FloorColor::Red);
    CHECK(color::classify(rgb(2300, 2700, 2300), white) == color::FloorColor::Silver);

    color::Debouncer d;
    d.reset();
    d.update(color::FloorColor::Black);
    d.update(color::FloorColor::Black);
    CHECK(d.stable() == color::FloorColor::White);
    d.update(color::FloorColor::Black);
    CHECK(d.stable() == color::FloorColor::Black);
}

TEST(victim_registry)
{
    victims::VictimRegistry reg;
    victims::WallKey k;
    k.x = 1;
    k.y = -2;
    k.side = rcj_maze::EAST;
    CHECK(reg.status(k) == victims::VictimStatus::Unknown);
    reg.record(k, victims::VictimStatus::NotVictim);
    CHECK(reg.notVictimCount(k) == 1);
    reg.record(k, victims::VictimStatus::Rescued);
    CHECK(reg.status(k) == victims::VictimStatus::Rescued);
    victims::WallKey other = k;
    other.side = rcj_maze::WEST;
    CHECK(reg.status(other) == victims::VictimStatus::Unknown);
}

// =====================================================================
// LiDAR の点の変換
// =====================================================================

TEST(lidar_handle_filter)
{
    static loc::Localization l;
    l.updateImu(0.0f, 0.0f);
    l.reset(0.0f, 0.0f, 0.0f);
    scan::ScanPoint p;
    CHECK(!l.lidarToWorld(110.0f, 75.0f, p)); // 持ち手
    CHECK(!l.lidarToWorld(250.0f, 85.0f, p)); // 持ち手
    CHECK(l.lidarToWorld(110.0f, 500.0f, p)); // 同じ角度でも遠い点は使う
    CHECK(l.lidarToWorld(0.0f, 75.0f, p));    // 前の近い点は使う
    // 前 0 度・500 mm: LiDAR は中心の 50 mm 後ろなので、中心から 450 mm 前
    CHECK(l.lidarToWorld(0.0f, 500.0f, p));
    CHECK_NEAR(p.x, 0.0, 1e-3);
    CHECK_NEAR(p.y, 450.0, 1e-3);
    // 右 90 度、ロボットは東向き
    l.reset(0.0f, 0.0f, 90.0f);
    CHECK(l.lidarToWorld(90.0f, 200.0f, p));
    CHECK_NEAR(p.x, -50.0, 1e-3);
    CHECK_NEAR(p.y, -200.0, 1e-3);
}

TEST(lidar_tilt_filters_floor)
{
    static loc::Localization l;
    // 機首上げ 20 度（坂の上り始め）: 前方の遠い点は壁の上を通るので捨てる、近い点は使う
    l.updateImu(0.0f, 20.0f);
    l.reset(0.0f, 0.0f, 0.0f);
    scan::ScanPoint p;
    CHECK(!l.lidarToWorld(0.0f, 800.0f, p));
    CHECK(l.lidarToWorld(0.0f, 60.0f, p));
    // 機首下げ 20 度: 前方の床（約 300 mm 先）に当たる点は捨てる
    l.updateImu(0.0f, -20.0f);
    CHECK(!l.lidarToWorld(0.0f, 330.0f, p));
    // 横の壁は傾いても使える
    CHECK(l.lidarToWorld(90.0f, 140.0f, p));
}

// =====================================================================
// 向き・位置の推定
// =====================================================================

TEST(heading_estimate)
{
    const rcj_maze::sim::World world = mazeWorld();
    sim::SimWorld s = simOf(world);
    scan::Scan &sc = scratchScan();
    const Vec2 center = geom::tileCenter(1, -1);
    const float trueHeadings[] = {3.0f, -5.0f, 7.5f};
    for (float th : trueHeadings)
    {
        s.makeScan(sc, center, th, center, 0.0f);
        const scan::HeadingEstimate e = scan::estimateHeading(sc, center, cfg::kHeadingSearchDeg);
        CHECK(e.valid);
        CHECK_NEAR(e.correctionDeg, th, 0.4);
    }
    // スタート・LoP: ±45 度
    s.makeScan(sc, center, 90.0f + 31.0f, center, 0.0f);
    const scan::HeadingEstimate e = scan::estimateHeading(sc, center, cfg::kAlignSearchDeg);
    CHECK(e.valid);
    CHECK_NEAR(e.correctionDeg, 31.0, 0.5);
}

TEST(offset_estimate)
{
    const rcj_maze::sim::World world = mazeWorld();
    sim::SimWorld s = simOf(world);
    scan::Scan &sc = scratchScan();
    const Vec2 center = geom::tileCenter(2, -2);
    const Vec2 truth = center + Vec2(25.0f, -18.0f);
    s.makeScan(sc, truth, 0.0f, center, 0.0f);
    const scan::OffsetEstimate o = scan::estimateOffset(sc, center, 0.0f, cfg::kSnapGateMm);
    CHECK(o.validX);
    CHECK(o.validY);
    CHECK_NEAR(o.dx, 25.0, 3.0);
    CHECK_NEAR(o.dy, -18.0, 3.0);

    // 広い範囲（スタート・LoP）
    const Vec2 truth2 = center + Vec2(-110.0f, 95.0f);
    s.makeScan(sc, truth2, 0.0f, center, 0.0f);
    const scan::OffsetEstimate o2 = scan::estimateOffset(sc, center, 0.0f, cfg::kSnapGateWideMm);
    CHECK_NEAR(o2.dx, -110.0, 4.0);
    CHECK_NEAR(o2.dy, 95.0, 4.0);
}

TEST(localization_corrects_gyro_drift_and_position)
{
    const rcj_maze::sim::World world = mazeWorld();
    sim::SimWorld s = simOf(world);
    static loc::Localization l;
    const Vec2 center = geom::tileCenter(3, -1);
    const Vec2 truth = center + Vec2(20.0f, 12.0f);
    const float trueHeading = 4.0f;
    l.updateImu(100.0f, 0.0f); // ジャイロの値はどれでもよい（オフセットで合わせる）
    l.reset(center.x, center.y, 0.0f);
    l.setCorrectionMode(loc::CorrectionMode::Full, rcj_maze::NORTH);
    l.setStationary(true);
    for (int r = 0; r < 3; r++)
    {
        s.revolution(truth, trueHeading, [&](float a, float range) { l.addLidarSample(a, range); });
        l.endRevolution();
    }
    CHECK_NEAR(l.heading(), trueHeading, 0.3);
    CHECK_NEAR(l.x(), truth.x, 3.0);
    CHECK_NEAR(l.y(), truth.y, 3.0);

    // 走行中（ゲインが小さい）でも何周かで近づく
    l.reset(center.x, center.y, 0.0f);
    l.setStationary(false);
    for (int r = 0; r < 12; r++)
    {
        s.revolution(truth, trueHeading, [&](float a, float range) { l.addLidarSample(a, range); });
        l.endRevolution();
    }
    CHECK_NEAR(l.heading(), trueHeading, 0.5);
    CHECK_NEAR(l.x(), truth.x, 3.0);
}

// =====================================================================
// 壁
// =====================================================================

TEST(edges_match_maze_everywhere)
{
    const rcj_maze::sim::World world = mazeWorld();
    sim::SimWorld s = simOf(world);
    scan::Scan &sc = scratchScan();
    int wrong = 0;
    int unknownOpen = 0;
    for (int y = -10; y <= 10; y++)
    {
        for (int x = -10; x <= 10; x++)
        {
            if (!world.isTile(0, x, y))
            {
                continue;
            }
            for (int h = 0; h < 4; h++)
            {
                const Vec2 c = geom::tileCenter(x, y) + Vec2(7.0f, -5.0f); // 少しずれていても
                s.makeScan(sc, c, 90.0f * h + 1.0f, c, 90.0f * h + 1.0f);
                for (int d = 0; d < 4; d++)
                {
                    const Direction dir = static_cast<Direction>(d);
                    const bool truth = world.hasWall(0, x, y, dir);
                    const scan::EdgeState st = scan::observeEdge(sc, x, y, dir).state();
                    if ((st == scan::EdgeState::Wall) != truth)
                    {
                        wrong++;
                        std::printf("    tile (%d,%d) heading %d side %d: truth=%d observed=%d\n", x, y, 90 * h, d,
                                    truth, static_cast<int>(st));
                    }
                    if (!truth && st == scan::EdgeState::Unknown)
                    {
                        unknownOpen++;
                    }
                }
            }
        }
    }
    CHECK(wrong == 0);
    std::printf("    (open edges seen as unknown: %d)\n", unknownOpen);
}

TEST(wall_slot)
{
    scan::WallSlot w = scan::wallSlotAt(Vec2(80.0f, 0.0f), Vec2(144.0f, 20.0f));
    CHECK(w.valid && w.x == 0 && w.y == 0 && w.side == rcj_maze::EAST);
    w = scan::wallSlotAt(Vec2(220.0f, 0.0f), Vec2(156.0f, -30.0f));
    CHECK(w.valid && w.x == 1 && w.y == 0 && w.side == rcj_maze::WEST);
    w = scan::wallSlotAt(Vec2(0.0f, -300.0f), Vec2(10.0f, -444.0f));
    CHECK(w.valid && w.x == 0 && w.y == -1 && w.side == rcj_maze::SOUTH);
    w = scan::wallSlotAt(Vec2(0.0f, 0.0f), Vec2(60.0f, 60.0f)); // タイルの真ん中は壁ではない
    CHECK(!w.valid);
}

// =====================================================================
// 障害物
// =====================================================================

namespace
{
scan::Passage passageWithObstacle(float x0, float x1, bool obstacle, bool wallAhead = false)
{
    const rcj_maze::sim::World world = wallAhead ? rcj_maze::sim::World(kCorridorWall, 1, 7) : rcj_maze::sim::World(kCorridor, 1, 7);
    sim::SimWorld s = simOf(world);
    if (obstacle)
    {
        s.addBox(x0, 250.0f, x1, 330.0f); // 次のタイル（北）の中
    }
    scan::Scan &sc = scratchScan();
    s.makeScan(sc, Vec2(), 0.0f, Vec2(), 0.0f);
    return scan::analyzePassage(sc, Vec2(), Vec2(0.0f, 1.0f));
}
} // namespace

TEST(passage_obstacles)
{
    scan::Passage p = passageWithObstacle(0, 0, false);
    CHECK(p.kind == scan::Passage::Kind::Clear);

    p = passageWithObstacle(-144.0f, -80.0f, true); // 左に障害物 → 右へずれる
    CHECK(p.kind == scan::Passage::Kind::Shift);
    CHECK(p.lateralMm > 0.0f && p.lateralMm <= cfg::kMaxLateralShiftMm);

    p = passageWithObstacle(80.0f, 144.0f, true); // 右に障害物 → 左へずれる
    CHECK(p.kind == scan::Passage::Kind::Shift);
    CHECK(p.lateralMm < 0.0f && p.lateralMm >= -cfg::kMaxLateralShiftMm);

    p = passageWithObstacle(-30.0f, 30.0f, true); // 真ん中 → 通れない
    CHECK(p.kind == scan::Passage::Kind::Blocked);

    p = passageWithObstacle(-144.0f, -20.0f, true); // 大きい → 通れない
    CHECK(p.kind == scan::Passage::Kind::Blocked);

    p = passageWithObstacle(0, 0, false, true); // 壁
    CHECK(p.kind == scan::Passage::Kind::Wall);
}

namespace
{
// 1 つ先のタイルから北へ 1 階分上る坂
sim::SimWorld rampWorld(float angleDeg, bool wallBehind = true)
{
    sim::SimWorld s = simOf(wallBehind ? rcj_maze::sim::World(kCorridor, 1, 7) : rcj_maze::sim::World(kLongCorridor, 1, 17));
    s.addRampNorth(cfg::kHalfTileMm, cfg::kFloorHeightMm / tanf(angleDeg * geom::kDegToRad), angleDeg);
    return s;
}

scan::Passage passageOf(sim::SimWorld &s)
{
    scan::Scan &sc = scratchScan();
    s.makeScan(sc, Vec2(), 0.0f, Vec2(), 0.0f);
    return scan::analyzePassage(sc, Vec2(), Vec2(0.0f, 1.0f));
}
} // namespace

// 急な坂は、LiDAR の高さの面が次のタイルの中に入ってくる（25 度なら中心から 386 mm 先）。障害物とまちがえない
TEST(passage_steep_ramp)
{
    for (float deg : {10.0f, 15.0f, 20.0f, 22.0f, 23.0f, 25.0f, 27.0f, 30.0f, 33.0f, 35.0f})
    {
        sim::SimWorld s = rampWorld(deg);
        const scan::Passage p = passageOf(s);
        if (p.kind != scan::Passage::Kind::Clear)
        {
            std::printf("    %.0f deg: kind=%d\n", deg, static_cast<int>(p.kind));
        }
        CHECK(p.kind == scan::Passage::Kind::Clear);
    }
}

// 向きや位置が少しずれていても、坂を障害物とまちがえない。手前にある障害物は見落とさない。
// （ずれがなければ 35 度まで。10 mm 近く見えると、34 度からは面が kRampFaceMinMm より手前に入る）
TEST(passage_steep_ramp_misaligned)
{
    scan::Scan &sc = scratchScan();
    for (float deg = 15.0f; deg <= 33.0f; deg += 1.0f)
    {
        for (float headingError : {-2.0f, 0.0f, 2.0f})
        {
            for (float x : {-15.0f, 0.0f, 15.0f})
            {
                for (float yError : {-10.0f, 0.0f, 10.0f})
                {
                    sim::SimWorld s = rampWorld(deg);
                    s.makeScan(sc, Vec2(x, 0.0f), 0.0f, Vec2(x, yError), headingError, 1);
                    const scan::Passage p = scan::analyzePassage(sc, Vec2(), Vec2(0.0f, 1.0f));
                    if (p.kind != scan::Passage::Kind::Clear)
                    {
                        std::printf("    %.0f deg, heading %.0f, x %.0f, y %.0f: kind=%d\n", deg, headingError, x, yError,
                                    static_cast<int>(p.kind));
                    }
                    CHECK(p.kind == scan::Passage::Kind::Clear);
                }
            }
        }
    }

    // 坂の手前の障害物（面の一部が隠れる）。真ん中なら通れない
    sim::SimWorld s = rampWorld(25.0f);
    s.addBox(-30.0f, 220.0f, 30.0f, 260.0f);
    CHECK(passageOf(s).kind == scan::Passage::Kind::Blocked);

    // 近すぎる面（36 度より急）は坂ではない
    s = simOf(rcj_maze::sim::World(kCorridor, 1, 7));
    s.addBox(-150.0f, 260.0f, 150.0f, 300.0f);
    scan::Passage p = passageOf(s);
    CHECK(p.kind == scan::Passage::Kind::Blocked);
    CHECK(!p.rampAhead);

    // 普通の行き止まりの奥の壁（444 mm 先）は、坂とも障害物ともみなさない
    s = simOf(rcj_maze::sim::World(kCorridor, 1, 7));
    s.addWall(0, 1, rcj_maze::NORTH);
    p = passageOf(s);
    CHECK(p.kind == scan::Passage::Kind::Clear);
    CHECK(!p.rampAhead);
}

namespace
{
// Robot::drive() の「障害物を見て、坂に入るか戻るか」までを、仮想の迷路の中で動かす。
// 走りながら LiDAR が kLidarScanHz で回り、位置の補正もかける
struct Approach
{
    enum class Result
    {
        Slope,    // 坂に入った
        Refused,  // 出発しなかった
        Returned, // 途中で戻った
        Arrived   // 平らなまま次のタイルに着いた
    };
    Result result = Result::Arrived;
    float along = 0.0f; // そのときの本当の位置
};

Approach approach(sim::SimWorld &s, float halfWheelbaseMm)
{
    static loc::Localization l;
    const Vec2 north(0.0f, 1.0f);
    float y = 0.0f;
    auto turnLidar = [&](const sim::Tilt &tilt) {
        s.revolution(Vec2(0.0f, y), 0.0f, [&](float a, float range) { l.addLidarSample(a, range); },
                     static_cast<int>(cfg::kLidarSamplesPerSecond / cfg::kLidarScanHz), true, tilt);
        l.endRevolution();
    };

    l.updateImu(0.0f, 0.0f);
    l.reset(0.0f, 0.0f, 0.0f);
    l.setCorrectionMode(loc::CorrectionMode::Full);
    l.setStationary(true);
    l.startAccumulating();
    turnLidar(sim::Tilt());
    turnLidar(sim::Tilt());
    l.stopAccumulating();

    Approach out;
    scan::Passage p = scan::analyzePassage(l.accumulated(), Vec2(), north);
    if (p.kind == scan::Passage::Kind::Blocked || p.kind == scan::Passage::Kind::Wall)
    {
        out.result = Approach::Result::Refused;
        return out;
    }
    bool rampAhead = p.rampAhead;
    l.setCorrectionMode(loc::CorrectionMode::Full, rcj_maze::NORTH);
    l.setStationary(false);
    slope::SlopeTracker tracker;
    tracker.reset();

    const int ticksPerTurn = static_cast<int>(lroundf(100.0f / cfg::kLidarScanHz)); // 1 周の時間（10 ms 単位）
    float v = 0.0f;
    for (int tick = 1; l.y() < cfg::kTileMm; tick++)
    {
        // 10 ms 進む（床に沿って）
        v = std::min(cfg::kDriveSpeedMmS, v + cfg::kDriveAccelMmS2 * 0.01f);
        const float ds = v * 0.01f;
        const sim::Tilt before = s.tiltAt(y, halfWheelbaseMm);
        y += ds * cosf(before.pitchDeg * geom::kDegToRad);
        const sim::Tilt tilt = s.tiltAt(y, halfWheelbaseMm);
        l.updateImu(0.0f, tilt.pitchDeg);
        l.updateOdometry(ds);
        tracker.update(ds, tilt.pitchDeg, static_cast<uint32_t>(tick) * 10);
        out.along = y;
        if (tracker.entered())
        {
            out.result = Approach::Result::Slope;
            return out;
        }

        if (tick % ticksPerTurn == 0)
        {
            turnLidar(tilt);
            const bool nearStart = l.y() < 120.0f; // Robot.cpp の kObstacleRecheckUntilMm
            if (nearStart || rampAhead)
            {
                p = scan::analyzePassage(l.lastScan(), Vec2(), north);
                rampAhead = p.rampAhead;
                if (nearStart && (p.kind == scan::Passage::Kind::Blocked || p.kind == scan::Passage::Kind::Wall))
                {
                    out.result = Approach::Result::Returned;
                    return out;
                }
            }
        }
        if (scan::rampTurnedOutObstacle(rampAhead, l.y(), l.pitch()))
        {
            out.result = Approach::Result::Returned;
            return out;
        }
    }
    return out;
}
} // namespace

// 坂へ近づいて、傾きで坂に入ったと分かるまで
TEST(approach_steep_ramp)
{
    for (float deg = 10.0f; deg <= 35.0f; deg += 1.0f)
    {
        for (float halfWheelbase : {45.0f, 55.0f, 65.0f})
        {
            for (bool wallBehind : {true, false}) // 後ろに壁がないと、坂の面に位置が引っぱられる
            {
                sim::SimWorld s = rampWorld(deg, wallBehind);
                const Approach a = approach(s, halfWheelbase);
                if (a.result != Approach::Result::Slope)
                {
                    std::printf("    %.0f deg, half wheelbase %.0f, wall behind %d: result=%d at %.0f mm\n", deg,
                                halfWheelbase, wallBehind, static_cast<int>(a.result), a.along);
                }
                CHECK(a.result == Approach::Result::Slope);
            }
        }
    }
}

// 坂に見えたが、横いっぱいの障害物だった: 前端が当たる前に止まれる所で戻る
TEST(approach_full_width_obstacle)
{
    const float stopping = cfg::kDriveSpeedMmS * cfg::kDriveSpeedMmS / (2.0f * cfg::kDriveAccelMmS2);
    for (float face = 260.0f; face <= 400.0f; face += 10.0f)
    {
        sim::SimWorld s = simOf(rcj_maze::sim::World(kCorridor, 1, 7));
        s.addBox(-150.0f, face, 150.0f, face + 40.0f);
        const Approach a = approach(s, 55.0f);
        const bool ok = a.result == Approach::Result::Refused || a.result == Approach::Result::Returned;
        if (!ok || a.along + stopping + cfg::kRobotHalfLengthMm > face)
        {
            std::printf("    face at %.0f: result=%d at %.0f mm\n", face, static_cast<int>(a.result), a.along);
        }
        CHECK(ok);
        CHECK(a.along + stopping + cfg::kRobotHalfLengthMm <= face);
    }

    // 普通の行き止まりのタイルへは、そのまま着く
    sim::SimWorld s = simOf(rcj_maze::sim::World(kCorridor, 1, 7));
    s.addWall(0, 1, rcj_maze::NORTH);
    CHECK(approach(s, 55.0f).result == Approach::Result::Arrived);
}

TEST(turn_clearance)
{
    const rcj_maze::sim::World world(kCorridor, 1, 7);
    sim::SimWorld s = simOf(world);
    scan::Scan &sc = scratchScan();
    s.makeScan(sc, Vec2(), 0.0f, Vec2(), 0.0f);
    const float radius = cfg::kRobotTurnRadiusMm + cfg::kTurnClearanceMarginMm;
    CHECK(scan::countPointsWithin(sc, Vec2(), radius) < cfg::kObstacleMinPoints);
    CHECK(scan::countPointsWithin(sc, Vec2(-30.0f, 0.0f), radius) >= cfg::kObstacleMinPoints);
}

// =====================================================================
// 座標の探し直し
// =====================================================================

TEST(relocalization_after_drift)
{
    const rcj_maze::sim::World world = mazeWorld();
    sim::SimWorld s = simOf(world);
    static rcj_maze::MazeMapper map;
    buildFullMap(map, world);
    scan::Scan &sc = scratchScan();
    static reloc::LocalEdgeGrid grid;

    // 本当は (3,-1) にいるのに (2,-1) だと思っている
    const Vec2 truth = geom::tileCenter(3, -1);
    const Vec2 believed = geom::tileCenter(2, -1);
    s.makeScan(sc, truth, 0.0f, believed, 0.0f);

    grid.clear(2, -1);
    grid.observe(sc, 2, -1, 1);
    int own = 0, total = 0, matches = 0;
    reloc::countMismatches(map, grid, 2, -1, 0, own, total, matches);
    CHECK(own >= cfg::kDriftOwnMismatches && total >= cfg::kDriftTotalMismatches);

    grid.clear(2, -1);
    grid.observe(sc, 2, -1, 2);
    reloc::SearchOptions o;
    o.useRadius = true;
    o.radius = cfg::kRelocDriftRadius;
    o.visitedOnly = false;
    o.expectedX = 2;
    o.expectedY = -1;
    const reloc::SearchResult r = reloc::search(map, grid, 2, -1, o);
    CHECK(r.best.valid && r.best.x == 3 && r.best.y == -1 && r.best.rotation == 0);
    CHECK(r.best.matches >= cfg::kRelocMinMatches);
    CHECK(r.best.score - r.second.score >= cfg::kRelocMargin);

    // ずれていないとき: 食い違いなし
    s.makeScan(sc, truth, 0.0f, truth, 0.0f);
    grid.clear(3, -1);
    grid.observe(sc, 3, -1, 1);
    reloc::countMismatches(map, grid, 3, -1, 0, own, total, matches);
    CHECK(own == 0 && total == 0);
    CHECK(matches > 0);
}

TEST(relocalization_after_lop_rotated)
{
    const rcj_maze::sim::World world = mazeWorld();
    sim::SimWorld s = simOf(world);
    static rcj_maze::MazeMapper map;
    buildFullMap(map, world);
    scan::Scan &sc = scratchScan();
    static reloc::LocalEdgeGrid grid;

    // チェックポイント (0,0) に北向きで置いたつもり。本当は (3,-2) に東向き
    const Vec2 truth = geom::tileCenter(3, -2);
    s.makeScan(sc, truth, 90.0f, Vec2(), 0.0f);
    grid.clear(0, 0);
    grid.observe(sc, 0, 0, 2);
    reloc::SearchOptions o;
    o.useRadius = false;
    o.visitedOnly = true;
    o.allRotations = true;
    const reloc::SearchResult r = reloc::search(map, grid, 0, 0, o);
    CHECK(r.best.valid && r.best.x == 3 && r.best.y == -2 && r.best.rotation == 1);
    CHECK(r.best.score - r.second.score >= cfg::kRelocMargin);
}

// =====================================================================
// 坂・階段
// =====================================================================

namespace
{
struct Segment
{
    float lengthMm; // 床に沿った長さ
    float pitchDeg;
    float noiseDeg; // 階段のがたがた
};

slope::SlopeTracker runSlope(const std::vector<Segment> &segments)
{
    slope::SlopeTracker t;
    t.reset();
    uint32_t ms = 0;
    const float ds = 1.5f; // 150 mm/s, 10 ms
    int tick = 0;
    for (const Segment &s : segments)
    {
        for (float d = 0.0f; d < s.lengthMm; d += ds)
        {
            const float noise = s.noiseDeg * ((tick / 7) % 2 == 0 ? 1.0f : -1.0f);
            t.update(ds, s.pitchDeg + noise, ms);
            ms += 10;
            tick++;
        }
    }
    return t;
}
} // namespace

TEST(slope_up_down_bump_stairs)
{
    // 上り坂 1 階分（25 度）
    slope::SlopeTracker t = runSlope({{100, 0, 0}, {150.0f / sinf(25.0f * geom::kDegToRad), 25, 0}, {250, 0, 0}});
    CHECK(t.finished());
    CHECK(t.floorChange() == 1);
    CHECK_NEAR(t.rise(), 150.0, 8.0);
    CHECK(t.kind() == rcj_maze::SlopeKind::Ramp);

    // 出入りがなめらかな坂（実際の坂に近い）も坂
    t = runSlope({{100, 0, 0}, {15, 5, 0}, {15, 10, 0}, {15, 15, 0}, {15, 20, 0}, {300, 25, 0}, {15, 20, 0},
                  {15, 15, 0}, {15, 10, 0}, {15, 5, 0}, {250, 0, 0}});
    CHECK(t.finished());
    CHECK(t.kind() == rcj_maze::SlopeKind::Ramp);

    // 下り坂
    t = runSlope({{100, 0, 0}, {150.0f / sinf(20.0f * geom::kDegToRad), -20, 0}, {250, 0, 0}});
    CHECK(t.finished());
    CHECK(t.floorChange() == -1);

    // 上ってすぐ降りる段差（階は変わらない）
    t = runSlope({{100, 0, 0}, {200, 15, 0}, {200, -15, 0}, {250, 0, 0}});
    CHECK(t.entered());
    CHECK(t.finished());
    CHECK(t.floorChange() == 0);

    // 階段（傾きががたがた）
    t = runSlope({{100, 0, 0}, {150.0f / sinf(30.0f * geom::kDegToRad), 30, 8}, {250, 0, 0}});
    CHECK(t.finished());
    CHECK(t.floorChange() == 1);
    CHECK(t.kind() == rcj_maze::SlopeKind::Stairs);

    // 小さなでこぼこ（入らない）
    t = runSlope({{100, 0, 0}, {20, 10, 0}, {300, 0, 0}});
    CHECK(!t.entered());
}

TEST(map_blocked_and_known_wall)
{
    static rcj_maze::MazeMapper map;
    map.clear();
    // (0,0) 北向き: 前と左に壁
    map.updateMap(0, 0, 0, rcj_maze::NORTH, {true, false, false, true});
    CHECK(map.knownWall(rcj_maze::FloorPosition(0, 0, 0), rcj_maze::NORTH) == 1);
    CHECK(map.knownWall(rcj_maze::FloorPosition(0, 0, 0), rcj_maze::EAST) == 0);
    // 隣 (1,0) の西側 = (0,0) の東側。行っていなくても分かる
    CHECK(map.knownWall(rcj_maze::FloorPosition(0, 1, 0), rcj_maze::WEST) == 0);
    CHECK(map.knownWall(rcj_maze::FloorPosition(0, 1, 0), rcj_maze::NORTH) == -1);
    CHECK(map.isUnexplored(rcj_maze::FloorPosition(0, 1, 0)));
    CHECK(map.stepFrom(rcj_maze::FloorPosition(0, 0, 0), rcj_maze::EAST).valid);
    // 障害物で通れない
    map.markBlocked(0, 1, 0);
    CHECK(!map.isUnexplored(rcj_maze::FloorPosition(0, 1, 0)));
    CHECK(!map.stepFrom(rcj_maze::FloorPosition(0, 0, 0), rcj_maze::EAST).valid);
}

// =====================================================================
// LiDAR で壁を見ながら迷路を全部探索して帰る（Explorer との組み合わせ）
// =====================================================================

TEST(explore_maze_with_lidar_walls)
{
    const rcj_maze::sim::World world = mazeWorld();
    sim::SimWorld s = simOf(world);
    static rcj_maze::MazeMapper map;
    map.clear();
    rcj_maze::Explorer explorer;
    rcj_maze::RobotPose pose;
    scan::Scan &sc = scratchScan();

    auto sense = [&]() {
        const Vec2 c = geom::tileCenter(pose.x, pose.y);
        const float h = geom::headingOf(pose.dir);
        s.makeScan(sc, c, h, c, h);
        std::array<bool, 4> walls;
        for (int rel = 0; rel < 4; rel++)
        {
            const Direction side = rcj_maze::relativeToAbsolute(pose.dir, rel);
            walls[rel] = scan::observeEdge(sc, pose.x, pose.y, side).state() == scan::EdgeState::Wall;
        }
        return walls;
    };

    int steps = 0;
    bool crashed = false;
    for (; steps < 200; steps++)
    {
        const rcj_maze::SearchResult r = explorer.decideNextMove(map, pose, sense());
        if (r.finished)
        {
            break;
        }
        if (world.hasWall(0, pose.x, pose.y, r.absoluteDirection))
        {
            crashed = true;
            break;
        }
        pose.dir = r.absoluteDirection;
        pose.x = r.nextX;
        pose.y = r.nextY;
    }
    CHECK(!crashed);
    int visited = 0;
    for (int i = 0; i < map.cellCount(); i++)
    {
        visited += map.cellAt(i).visited ? 1 : 0;
    }
    CHECK(visited == world.countReachable());

    for (int k = 0; k < 100; k++)
    {
        map.updateMap(pose, sense());
        const rcj_maze::SearchResult r = explorer.decideReturnMove(map, pose);
        if (r.finished)
        {
            break;
        }
        CHECK(!world.hasWall(0, pose.x, pose.y, r.absoluteDirection));
        pose.dir = r.absoluteDirection;
        pose.x = r.nextX;
        pose.y = r.nextY;
    }
    CHECK(pose.x == 0 && pose.y == 0);
    std::printf("    explored %d tiles in %d moves\n", visited, steps);
}

int main()
{
    return testing::runAll();
}
