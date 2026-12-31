#include "Mission.hpp"

#include "MapPrinter.hpp"

#include "../Config.hpp"
#include "../Debug.hpp"

namespace app
{

using geom::Vec2;
using rcj_maze::Direction;
using rcj_maze::FloorPosition;

namespace
{

const char *dirName(Direction dir)
{
    switch (dir)
    {
    case rcj_maze::NORTH: return "N";
    case rcj_maze::EAST: return "E";
    case rcj_maze::SOUTH: return "S";
    case rcj_maze::WEST: return "W";
    }
    return "?";
}

const char *moveName(rcj_maze::SearchMove move)
{
    switch (move)
    {
    case rcj_maze::SearchMove::Forward: return "Forward";
    case rcj_maze::SearchMove::Right: return "Right";
    case rcj_maze::SearchMove::Back: return "Back";
    case rcj_maze::SearchMove::Left: return "Left";
    case rcj_maze::SearchMove::Finished: return "Finished";
    }
    return "?";
}

void printLine(const char *line, void *)
{
    DBG("MAP %s", line);
}

bool accepted(const reloc::SearchResult &r)
{
    if (!r.best.valid || r.best.matches < cfg::kRelocMinMatches)
    {
        return false;
    }
    return !r.second.valid || r.best.score - r.second.score >= cfg::kRelocMargin;
}

} // namespace

const char *Mission::stateName(State state)
{
    switch (state)
    {
    case State::WaitingStart: return "WaitingStart";
    case State::Exploring: return "Exploring";
    case State::Returning: return "Returning";
    case State::Paused: return "Paused";
    case State::Finished: return "Finished";
    }
    return "?";
}

void Mission::setState(State state)
{
    if (state != state_)
    {
        DBG("STATE %s -> %s", stateName(state_), stateName(state));
    }
    state_ = state;
}

void Mission::begin()
{
    const bool ok = robot_.begin();
    DBG("MISSION ready (%s). スタートボタンで開始", ok ? "all hardware ok" : "SOME HARDWARE MISSING");
    robot_.setIndicator(!ok);
}

void Mission::loop()
{
    robot_.service();
    switch (state_)
    {
    case State::WaitingStart:
        if (robot_.takeButtonPress())
        {
            startRun();
        }
        break;

    case State::Exploring:
    case State::Returning:
        step();
        break;

    case State::Paused:
        if (robot_.takeButtonPress())
        {
            resumeFromLoP();
        }
        break;

    case State::Finished:
        robot_.setIndicator((millis() / 1000) % 2 == 0);
        if (robot_.takeButtonPress())
        {
            DBG("MISSION finished (button ignored)");
        }
        break;
    }
}

// =====================================================================
// スタート・LoP
// =====================================================================

void Mission::startRun()
{
    DBG("MISSION start: calibrating...");
    robot_.setIndicator(false);
    robot_.calibrate();
    robot_.loc().reset(0.0f, 0.0f, 0.0f);

    // スタートの向きを北とする。壁にそろえて、タイルの中心に合わせる
    const MotionResult r = robot_.alignToWalls(cfg::kAlignSearchDeg, cfg::kSnapGateWideMm);
    if (r == MotionResult::Interrupted)
    {
        robot_.takeButtonPress();
        DBG("MISSION start canceled. もう一度ボタンで開始");
        return;
    }

    map_.clear();
    rcj_maze::FornaxExplorer::Options fornaxOptions;
    fornaxOptions.shortcutWhenVisited = cfg::kFornaxShortcutWhenVisited;
    fornax_.setOptions(fornaxOptions);
    fornax_.reset();
    pose_ = rcj_maze::RobotPose();
    pose_.dir = robot_.facing();
    home_ = FloorPosition(0, 0, 0);
    lastCheckpoint_ = home_;
    robot_.setFloor(0);
    robot_.setVictimsEnabled(true);
    runStartMs_ = millis();
    started_ = true;
    driftCooldown_ = 0;
    robot_.takeButtonPress(); // キャリブレーション中に触った分は捨てる
    setState(State::Exploring);
}

void Mission::enterPause()
{
    robot_.stop();
    robot_.setVictimsEnabled(false);
    // 持ち上げている間は LiDAR で直さない（変なところを見る）
    robot_.loc().setCorrectionMode(loc::CorrectionMode::None);
    robot_.takeButtonPress();
    if (state_ == State::Exploring || state_ == State::Returning)
    {
        resumeState_ = state_;
    }
    DBG("PAUSE (LoP) at f%d (%d,%d). 最後のチェックポイント f%d (%d,%d) に置いてボタンで再開", pose_.floor, pose_.x,
        pose_.y, lastCheckpoint_.floor, lastCheckpoint_.x, lastCheckpoint_.y);
    setState(State::Paused);
}

void Mission::resumeFromLoP()
{
    DBG("RESUME from checkpoint f%d (%d,%d)", lastCheckpoint_.floor, lastCheckpoint_.x, lastCheckpoint_.y);
    robot_.waitMs(300);
    // 置かれた場所 = 最後のチェックポイント（と仮定する）。向きはジャイロのまま
    robot_.loc().setPosition(geom::tileCenter(lastCheckpoint_.x, lastCheckpoint_.y));
    pose_.floor = lastCheckpoint_.floor;
    pose_.x = lastCheckpoint_.x;
    pose_.y = lastCheckpoint_.y;
    robot_.setFloor(pose_.floor);

    const MotionResult r = robot_.alignToWalls(cfg::kAlignSearchDeg, cfg::kSnapGateWideMm);
    if (r == MotionResult::Interrupted)
    {
        enterPause();
        return;
    }
    syncPose();

    // 思っていた場所と違うところに置かれたかもしれない（チェックポイントを見落としたなど）
    relocalize(true);
    if (robot_.buttonPending())
    {
        enterPause();
        return;
    }
    driftCooldown_ = 1;
    robot_.setVictimsEnabled(true);
    setState(resumeState_);
}

// =====================================================================
// 1 タイル分
// =====================================================================

void Mission::syncPose()
{
    pose_.x = robot_.tileX();
    pose_.y = robot_.tileY();
    pose_.dir = robot_.facing();
}

std::array<bool, 4> Mission::wallsHere() const
{
    const scan::Scan &s = robot_.loc().accumulated();
    std::array<bool, 4> walls = {false, false, false, false};
    for (int relative = 0; relative < 4; relative++)
    {
        const Direction side = rcj_maze::relativeToAbsolute(pose_.dir, relative);
        const scan::EdgeEvidence e = scan::observeEdge(s, pose_.x, pose_.y, side);
        walls[relative] = e.state() == scan::EdgeState::Wall;
    }
    return walls;
}

void Mission::step()
{
    if (robot_.takeButtonPress())
    {
        enterPause();
        return;
    }

    // ---- 1. 周りを見る ----
    const MotionResult seen = robot_.observe(2, loc::CorrectionMode::Full, true);
    if (seen == MotionResult::Interrupted)
    {
        enterPause();
        return;
    }
    if (seen == MotionResult::Failed)
    {
        DBG("ERROR lidar: no scan. retry");
        robot_.waitMs(200);
        return;
    }
    syncPose();

    // ---- 2. 地図のずれ ----
    if (checkDrift())
    {
        if (robot_.buttonPending())
        {
            enterPause();
        }
        return; // 座標を探し直したので、もう一度見るところから
    }

    // ---- 3. 次の 1 マス ----
    const std::array<bool, 4> walls = wallsHere();
    DBG("STEP f%d (%d,%d) dir=%s walls F=%d R=%d B=%d L=%d pos=(%.0f,%.0f) h=%.1f", pose_.floor, pose_.x, pose_.y,
        dirName(pose_.dir), walls[0], walls[1], walls[2], walls[3], robot_.loc().x(), robot_.loc().y(),
        robot_.loc().heading());

    if (state_ == State::Exploring && timeToReturn())
    {
        DBG("MISSION time is running out -> return");
        setState(State::Returning);
    }

    rcj_maze::SearchResult next;
    if (state_ == State::Exploring)
    {
        next = cfg::kExplorer == cfg::ExplorerKind::Fornax ? fornax_.decideNextMove(map_, pose_, walls)
                                                            : explorer_.decideNextMove(map_, pose_, walls);
        if (cfg::kExplorer == cfg::ExplorerKind::Fornax)
        {
            DBG("FORNAX visits=%d frontier=%d shortcuts=%d", fornax_.visitCount(map_, pose_.position()),
                fornax_.frontierCount(), fornax_.fallbackCount());
        }
        if (next.finished)
        {
            DBG("MISSION exploration finished (cells=%d overflow=%d) -> return", map_.cellCount(), map_.overflowed());
            setState(State::Returning);
        }
    }
    else
    {
        map_.updateMap(pose_, walls);
    }
    if (state_ == State::Returning)
    {
        next = explorer_.decideReturnMove(map_, pose_, home_);
        if (next.finished)
        {
            robot_.stop();
            if (pose_.position() == home_)
            {
                DBG("MISSION back at start. finished (%lu s)", static_cast<unsigned long>((millis() - runStartMs_) / 1000));
            }
            else
            {
                DBG("MISSION no path home from f%d (%d,%d). stop here", pose_.floor, pose_.x, pose_.y);
            }
            robot_.setVictimsEnabled(false);
            printMap();
            setState(State::Finished);
            return;
        }
    }
    if (cfg::kPrintMapEachStep)
    {
        printMap();
    }
    DBG("STEP decide %s -> f%d (%d,%d) abs=%s slope=%d", moveName(next.move), next.nextFloor, next.nextX, next.nextY,
        dirName(next.absoluteDirection), next.nextIsSlope);

    // ---- 4. 動く ----
    executeMove(next);
}

bool Mission::timeToReturn()
{
    const uint32_t elapsed = millis() - runStartMs_;
    if (elapsed >= cfg::kRunTimeMs)
    {
        return true;
    }
    const uint32_t remaining = cfg::kRunTimeMs - elapsed;
    const int tiles = map_.shortestPath(pose_.position(), home_);
    if (tiles <= 0)
    {
        return false;
    }
    const uint32_t need = static_cast<uint32_t>(tiles) * cfg::kEstimatedMsPerTile + cfg::kReturnMarginMs;
    return remaining < need;
}

bool Mission::canReverse(const rcj_maze::SearchResult &next) const
{
    if (next.move != rcj_maze::SearchMove::Back || next.nextIsSlope)
    {
        return false;
    }
    // カラーセンサーは前にしかないので、行ったことがあって黒・赤ではないと分かっているタイルにだけ下がる
    const rcj_maze::Cell *cell = map_.findCell(next.nextFloor, next.nextX, next.nextY);
    return cell != nullptr && cell->visited && !cell->isBlack && !cell->isRed && !cell->isBlocked && !cell->slope;
}

void Mission::executeMove(const rcj_maze::SearchResult &next)
{
    const Direction dir = next.absoluteDirection;
    const FloorPosition from = pose_.position();
    const bool reverse = canReverse(next);

    if (!reverse)
    {
        const MotionResult r = robot_.turnTo(geom::headingOf(dir), true);
        if (r == MotionResult::Interrupted)
        {
            enterPause();
            return;
        }
        if (r == MotionResult::Failed)
        {
            DBG("ERROR turn failed. retry");
            return;
        }
        pose_.dir = dir;
    }

    DriveRequest req;
    req.travel = dir;
    req.reverse = reverse;
    req.tiles = next.nextIsSlope ? next.slopeTiles + 1 : 1;
    req.start = geom::tileCenter(from.x, from.y);
    req.checkFloor = !reverse;
    req.checkObstacles = true;
    req.allowSlope = true;
    req.victims = true;
    const DriveOutcome out = robot_.drive(req);
    DBG("MOVE %s tiles=%d slope=%d floors=%d rise=%.0f color=%s", kindName(out.kind), out.tiles, out.slope,
        out.floorChange, out.riseMm, color::name(out.arrivalColor));

    const int nx = from.x + rcj_maze::deltaX(dir);
    const int ny = from.y + rcj_maze::deltaY(dir);
    switch (out.kind)
    {
    case DriveOutcome::Kind::Interrupted:
        enterPause();
        return;
    case DriveOutcome::Kind::Failed:
        // どこかで止まった。今いるタイルから続ける
        syncPose();
        return;
    case DriveOutcome::Kind::Black:
        map_.markBlack(from.floor, nx, ny);
        return;
    case DriveOutcome::Kind::Red:
        map_.markRed(from.floor, nx, ny);
        return;
    case DriveOutcome::Kind::Blocked:
    case DriveOutcome::Kind::SlopeRefused:
        map_.markObstacle(from, dir);
        return;
    case DriveOutcome::Kind::Wall:
        map_.setWall(from.floor, from.x, from.y, dir, true);
        return;
    case DriveOutcome::Kind::Arrived:
        afterArrival(next, from, dir, out);
        return;
    }
}

void Mission::moveWorldTo(const FloorPosition &position)
{
    // タイルの中でのずれはそのままにして、タイルだけ移す
    const Vec2 pos = robot_.loc().position();
    const Vec2 here = geom::tileCenter(geom::tileIndex(pos.x), geom::tileIndex(pos.y));
    robot_.loc().setPosition(geom::tileCenter(position.x, position.y) + (pos - here));
}

void Mission::afterArrival(const rcj_maze::SearchResult &next, const FloorPosition &from, Direction dir,
                           const DriveOutcome &out)
{
    FloorPosition arrived;
    if (out.slope && out.floorChange != 0)
    {
        // 坂・階段で階が変わった（登録済みの坂なら、その反対側が返ってくる）
        const int tiles = out.tiles - 1 < 1 ? 1 : out.tiles - 1;
        arrived = map_.addSlope(from, dir, from.floor + out.floorChange, tiles, out.slopeKind);
        DBG("SLOPE %s %+d floor(s), %d tile(s) -> f%d (%d,%d)",
            out.slopeKind == rcj_maze::SlopeKind::Stairs ? "stairs" : "ramp", out.floorChange, tiles, arrived.floor,
            arrived.x, arrived.y);
    }
    else if (next.nextIsSlope)
    {
        // 地図では坂なのに階の変化が測れなかった。地図を信じる
        arrived = FloorPosition(next.nextFloor, next.nextX, next.nextY);
        DBG("SLOPE known slope, measured floors=%d -> trust map f%d (%d,%d)", out.floorChange, arrived.floor, arrived.x,
            arrived.y);
    }
    else
    {
        const int tiles = out.tiles < 1 ? 1 : out.tiles;
        arrived = FloorPosition(from.floor, from.x + rcj_maze::deltaX(dir) * tiles,
                                from.y + rcj_maze::deltaY(dir) * tiles);
        if (tiles > 1)
        {
            // 階の変わらない段差（上ってすぐ降りる階段など）
            DBG("BUMP passed %d tile(s) on the same floor (rise=%.0f)", tiles, out.riseMm);
            mapPassedTiles(from, dir, tiles);
        }
        for (int i = 1; i < tiles; i++)
        {
            map_.markPassed(FloorPosition(from.floor, from.x + rcj_maze::deltaX(dir) * i,
                                          from.y + rcj_maze::deltaY(dir) * i),
                            dir);
        }
    }
    map_.markPassed(from, dir);

    moveWorldTo(arrived);
    pose_.floor = arrived.floor;
    pose_.x = arrived.x;
    pose_.y = arrived.y;
    pose_.dir = robot_.facing();
    robot_.setFloor(pose_.floor);

    const rcj_maze::Cell *cell = map_.findCell(arrived);
    const bool blue = out.arrivalColor == color::FloorColor::Blue || (cell != nullptr && cell->isBlue);
    const bool checkpoint = out.arrivalColor == color::FloorColor::Silver || (cell != nullptr && cell->isCheckpoint);
    if (checkpoint)
    {
        map_.markCheckpoint(arrived.floor, arrived.x, arrived.y);
        lastCheckpoint_ = arrived;
        DBG("CHECKPOINT f%d (%d,%d)", arrived.floor, arrived.x, arrived.y);
    }
    if (blue)
    {
        map_.markBlue(arrived.floor, arrived.x, arrived.y);
        DBG("BLUE wait %lu ms", static_cast<unsigned long>(cfg::kBlueWaitMs));
        robot_.stop();
        const uint32_t start = millis();
        while (millis() - start < cfg::kBlueWaitMs && !robot_.buttonPending())
        {
            robot_.service();
        }
        if (robot_.buttonPending())
        {
            enterPause();
        }
    }
}

void Mission::mapPassedTiles(const FloorPosition &from, Direction dir, int tiles)
{
    if (robot_.observe(2, loc::CorrectionMode::Full, false) != MotionResult::Ok)
    {
        return;
    }
    const scan::Scan &s = robot_.loc().accumulated();
    for (int i = 1; i < tiles; i++)
    {
        const int x = from.x + rcj_maze::deltaX(dir) * i;
        const int y = from.y + rcj_maze::deltaY(dir) * i;
        std::array<bool, 4> walls = {false, false, false, false};
        // 進んできた向き（前・後）は通れた。左右は LiDAR で見る
        for (int relative : {rcj_maze::kRight, rcj_maze::kLeft})
        {
            const Direction side = rcj_maze::relativeToAbsolute(dir, relative);
            walls[relative] = scan::observeEdge(s, x, y, side).state() == scan::EdgeState::Wall;
        }
        map_.updateMap(from.floor, x, y, dir, walls);
    }
}

// =====================================================================
// 地図のずれ
// =====================================================================

bool Mission::checkDrift()
{
    if (driftCooldown_ > 0)
    {
        driftCooldown_--;
        return false;
    }
    const int wx = robot_.tileX();
    const int wy = robot_.tileY();
    grid_.clear(wx, wy);
    grid_.observe(robot_.loc().accumulated(), wx, wy, 1);
    int own = 0;
    int total = 0;
    int matches = 0;
    reloc::countMismatches(map_, grid_, wx, wy, pose_.floor, own, total, matches);
    if (own < cfg::kDriftOwnMismatches || total < cfg::kDriftTotalMismatches)
    {
        return false;
    }
    DBG("DRIFT suspected at f%d (%d,%d): mismatches own=%d total=%d matches=%d", pose_.floor, wx, wy, own, total,
        matches);
    relocalize(false);
    driftCooldown_ = 2;
    return true;
}

bool Mission::relocalize(bool afterLoP)
{
    robot_.setVictimsEnabled(false);
    int worldX = robot_.tileX();
    int worldY = robot_.tileY();
    grid_.clear(worldX, worldY);
    grid_.observe(robot_.loc().accumulated(), worldX, worldY, 2);

    reloc::SearchOptions options;
    options.expectedFloor = pose_.floor;
    options.expectedX = pose_.x;
    options.expectedY = pose_.y;
    if (afterLoP)
    {
        options.useRadius = false; // 行ったことのあるタイル全部
        options.visitedOnly = true;
        options.allRotations = true; // 持ち上げている間にジャイロがずれたかもしれない
        options.onSilver = robot_.measureFloorColor(9) == color::FloorColor::Silver;
    }
    else
    {
        options.useRadius = true;
        options.radius = cfg::kRelocDriftRadius;
        options.visitedOnly = false;
        options.allRotations = false;
    }

    int triedX[cfg::kRelocMaxExploreMoves + 1];
    int triedY[cfg::kRelocMaxExploreMoves + 1];
    int triedCount = 0;
    triedX[triedCount] = worldX;
    triedY[triedCount] = worldY;
    triedCount++;

    reloc::SearchResult result;
    for (int moves = 0;; moves++)
    {
        result = reloc::search(map_, grid_, worldX, worldY, options);
        DBG("RELOC %s moves=%d evaluated=%d best f%d (%d,%d) rot=%d score=%.1f match=%d miss=%d | second (%d,%d) rot=%d "
            "score=%.1f",
            afterLoP ? "LoP" : "drift", moves, result.evaluated, result.best.floor, result.best.x, result.best.y,
            result.best.rotation, result.best.score, result.best.matches, result.best.mismatches, result.second.x,
            result.second.y, result.second.rotation, result.second.score);
        if (accepted(result))
        {
            applyCandidate(result.best, worldX, worldY);
            robot_.setVictimsEnabled(true);
            return true;
        }
        if (moves >= cfg::kRelocMaxExploreMoves)
        {
            break;
        }
        // 周りを探索して、見える壁を増やす
        const int beforeX = worldX;
        const int beforeY = worldY;
        if (!exploreForRelocalization(worldX, worldY, triedX, triedY, triedCount))
        {
            break;
        }
        // 予想の位置も一緒に動かす（まだ世界座標 = 地図の座標）
        options.expectedX += worldX - beforeX;
        options.expectedY += worldY - beforeY;
    }

    if (robot_.buttonPending())
    {
        return false;
    }
    // 決めきれなかった。LoP なら一番よい候補を（それなりに合っていれば）使う。ずれなら今のまま
    if (afterLoP && result.best.valid && result.best.matches >= cfg::kRelocMinMatches && result.best.mismatches == 0)
    {
        DBG("RELOC not decisive, use best anyway");
        applyCandidate(result.best, worldX, worldY);
    }
    else
    {
        DBG("RELOC not decisive, keep current coordinates");
        syncPose();
    }
    robot_.setVictimsEnabled(true);
    return false;
}

bool Mission::exploreForRelocalization(int &worldX, int &worldY, int *triedX, int *triedY, int &triedCount)
{
    const Direction facing = robot_.facing();
    for (int relative : {rcj_maze::kFront, rcj_maze::kRight, rcj_maze::kLeft, rcj_maze::kBack})
    {
        const Direction dir = rcj_maze::relativeToAbsolute(facing, relative);
        if (grid_.state(worldX, worldY, dir) != scan::EdgeState::Open)
        {
            continue;
        }
        const int nx = worldX + rcj_maze::deltaX(dir);
        const int ny = worldY + rcj_maze::deltaY(dir);
        if (!grid_.contains(nx, ny))
        {
            continue;
        }
        bool tried = false;
        for (int i = 0; i < triedCount; i++)
        {
            tried = tried || (triedX[i] == nx && triedY[i] == ny);
        }
        if (tried || triedCount > cfg::kRelocMaxExploreMoves)
        {
            continue;
        }
        triedX[triedCount] = nx;
        triedY[triedCount] = ny;
        triedCount++;

        DBG("RELOC explore %s from world (%d,%d)", dirName(dir), worldX, worldY);
        MotionResult r = robot_.turnTo(geom::headingOf(dir), false);
        if (r == MotionResult::Interrupted)
        {
            return false;
        }
        DriveRequest req;
        req.travel = dir;
        req.tiles = 1;
        req.start = geom::tileCenter(worldX, worldY);
        req.checkFloor = true;
        req.checkObstacles = true;
        req.allowSlope = false;
        req.victims = false;
        const DriveOutcome out = robot_.drive(req);
        if (out.kind == DriveOutcome::Kind::Interrupted)
        {
            return false;
        }
        if (out.kind == DriveOutcome::Kind::Wall)
        {
            scan::EdgeEvidence wall;
            wall.hits = cfg::kEdgeMinHits * 4;
            grid_.addEvidence(worldX, worldY, dir, wall);
        }
        if (out.kind != DriveOutcome::Kind::Arrived)
        {
            continue; // 出発したタイルに戻っている。別の向きを試す
        }
        worldX = robot_.tileX();
        worldY = robot_.tileY();
        r = robot_.observe(2, loc::CorrectionMode::Full, false);
        if (r == MotionResult::Interrupted)
        {
            return false;
        }
        grid_.observe(robot_.loc().accumulated(), worldX, worldY, 2);
        return true;
    }
    return false;
}

void Mission::applyCandidate(const reloc::Candidate &c, int worldX, int worldY)
{
    loc::Localization &loc = robot_.loc();
    if (c.rotation != 0)
    {
        loc.rotateHeading(90.0f * c.rotation);
    }
    const Vec2 offset = geom::rotateQuarter(loc.position() - geom::tileCenter(worldX, worldY), c.rotation);
    loc.setPosition(geom::tileCenter(c.x, c.y) + offset);
    const bool changed = c.floor != pose_.floor || c.x != worldX || c.y != worldY || c.rotation != 0;
    pose_.floor = c.floor;
    pose_.x = c.x;
    pose_.y = c.y;
    pose_.dir = robot_.facing();
    robot_.setFloor(pose_.floor);
    DBG("RELOC %s: now f%d (%d,%d) dir=%s (world (%d,%d), rotation %d)", changed ? "MOVED" : "confirmed", c.floor, c.x,
        c.y, dirName(pose_.dir), worldX, worldY, c.rotation);
}

void Mission::printMap()
{
    rcj_maze::printMap(map_, pose_.floor, printLine, nullptr, &pose_);
}

} // namespace app
