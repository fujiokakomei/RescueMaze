// ロボット全体の確認（pio run -e robot_test -t upload、シリアルモニタ 115200）
// 地図や探索は使わず、動きを 1 つずつ試す。
//
//   c : キャリブレーション + 壁にそろえる（スタートと同じ。今の向きを北、今のタイルを (0,0) にする）
//   a : 壁にそろえ直す（LoP 復帰と同じ）
//   o : 止まって LiDAR を見る。位置・向き、今のタイルの 4 辺の壁、前の通り道（障害物）を表示
//   f : 前に 1 タイル    b : 後ろに 1 タイル（床の色は見ない）
//   l / r / u : 左 90 度 / 右 90 度 / 180 度
//   v : 被災者を探す / 探さない
//   p : 今の位置・向き・傾き

#include <Arduino.h>

#include "../Config.hpp"
#include "../Debug.hpp"
#include "../app/Robot.hpp"

namespace
{
app::Robot robot;
bool victimSearch = false;

const char *stateName(scan::EdgeState s)
{
    switch (s)
    {
    case scan::EdgeState::Unknown: return "?";
    case scan::EdgeState::Open: return "open";
    case scan::EdgeState::Wall: return "WALL";
    }
    return "?";
}

void printPose()
{
    const loc::Localization &l = robot.loc();
    Serial.printf("pos=(%.1f, %.1f) tile=(%d,%d) heading=%.2f facing=%d pitch=%.1f\n", l.x(), l.y(), robot.tileX(),
                  robot.tileY(), l.heading(), static_cast<int>(robot.facing()), l.pitch());
}

void observe()
{
    if (robot.observe(2, loc::CorrectionMode::Full, victimSearch) != app::MotionResult::Ok)
    {
        Serial.println("observe failed");
        return;
    }
    printPose();
    const scan::Scan &s = robot.loc().accumulated();
    const char *names[4] = {"N", "E", "S", "W"};
    for (int side = 0; side < 4; side++)
    {
        const scan::EdgeEvidence e =
            scan::observeEdge(s, robot.tileX(), robot.tileY(), static_cast<rcj_maze::Direction>(side));
        Serial.printf("  %s: %s (hits=%d passes=%d)\n", names[side], stateName(e.state()), e.hits, e.passes);
    }
    const scan::Passage p = scan::analyzePassage(s, geom::tileCenter(robot.tileX(), robot.tileY()),
                                                 geom::directionVector(robot.facing()));
    const char *kinds[4] = {"clear", "shift", "BLOCKED", "WALL"};
    Serial.printf("  ahead: %s lateral=%.0f points=%d\n", kinds[static_cast<int>(p.kind)], p.lateralMm,
                  p.obstaclePoints);
}

void driveOne(bool reverse)
{
    app::DriveRequest req;
    req.travel = reverse ? rcj_maze::opposite(robot.facing()) : robot.facing();
    req.reverse = reverse;
    req.start = geom::tileCenter(robot.tileX(), robot.tileY());
    req.checkFloor = !reverse;
    req.victims = victimSearch;
    const app::DriveOutcome out = robot.drive(req);
    Serial.printf("drive: %s tiles=%d slope=%d floors=%+d rise=%.0f color=%s\n", app::kindName(out.kind), out.tiles,
                  out.slope, out.floorChange, out.riseMm, color::name(out.arrivalColor));
    printPose();
}

void turnBy(float deg)
{
    const float target = geom::nearestRightAngle(robot.loc().heading()) + deg;
    robot.turnTo(target, victimSearch);
    printPose();
}

} // namespace

void setup()
{
    Serial.begin(115200);
    while (!Serial && millis() < 3000)
    {
    }
    Serial.printf("robot_test: begin %s\n", robot.begin() ? "ok" : "SOME HARDWARE MISSING");
    Serial.println("c / a / o / f / b / l / r / u / v / p");
}

void loop()
{
    robot.service();
    if (robot.takeButtonPress())
    {
        robot.stop();
        Serial.println("button");
    }
    if (!Serial.available())
    {
        return;
    }
    const char c = static_cast<char>(Serial.read());
    switch (c)
    {
    case 'c':
        robot.calibrate();
        robot.loc().reset(0.0f, 0.0f, 0.0f);
        robot.alignToWalls(cfg::kAlignSearchDeg, cfg::kSnapGateWideMm);
        printPose();
        break;
    case 'a':
        robot.alignToWalls(cfg::kAlignSearchDeg, cfg::kSnapGateWideMm);
        printPose();
        break;
    case 'o': observe(); break;
    case 'f': driveOne(false); break;
    case 'b': driveOne(true); break;
    case 'l': turnBy(-90.0f); break;
    case 'r': turnBy(90.0f); break;
    case 'u': turnBy(180.0f); break;
    case 'v':
        victimSearch = !victimSearch;
        robot.setVictimsEnabled(victimSearch);
        Serial.printf("victims %s\n", victimSearch ? "on" : "off");
        break;
    case 'p': printPose(); break;
    default: break;
    }
}
