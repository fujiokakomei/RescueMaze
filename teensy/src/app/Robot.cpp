#include "Robot.hpp"

#include "../Config.hpp"
#include "../Debug.hpp"
#include "../HardwareConfig.hpp"
#include "../drivers/Buttons.hpp"

namespace app
{

using geom::Vec2;
using rcj_maze::Direction;

namespace
{
constexpr float kControlDt = cfg::kControlPeriodUs * 1e-6f;

// 次のタイルの色を見る範囲（カラーセンサーの位置。出発したタイルの中心からの距離）
constexpr float kColorCheckFromMm = cfg::kHalfTileMm + 25.0f;
constexpr float kColorCheckToMm = cfg::kTileMm;
// 走っている途中で障害物を見直すのはここまで（これより先は次のタイルに入っている）
constexpr float kObstacleRecheckUntilMm = 120.0f;
// 動けなくなったとみなす（指令を出しているのに位置が変わらない）
constexpr uint32_t kStuckMs = 2000;
constexpr float kStuckProgressMm = 10.0f;
// 被災者の壁までの距離を測る帯の幅
constexpr float kVictimRayHalfWidthMm = 40.0f;

const char *colorName(color::FloorColor c) { return color::name(c); }

} // namespace

const char *kindName(DriveOutcome::Kind kind)
{
    switch (kind)
    {
    case DriveOutcome::Kind::Arrived: return "Arrived";
    case DriveOutcome::Kind::Black: return "Black";
    case DriveOutcome::Kind::Red: return "Red";
    case DriveOutcome::Kind::Blocked: return "Blocked";
    case DriveOutcome::Kind::Wall: return "Wall";
    case DriveOutcome::Kind::SlopeRefused: return "SlopeRefused";
    case DriveOutcome::Kind::Interrupted: return "Interrupted";
    case DriveOutcome::Kind::Failed: return "Failed";
    }
    return "?";
}

Robot::Robot()
    : rightCamera_(hw::rightCameraPort(), "right"),
      leftCamera_(hw::leftCameraPort(), "left")
{
}

// =====================================================================
// 準備
// =====================================================================

bool Robot::begin()
{
    pinMode(cfg::kIndicatorLedPin, OUTPUT);
    setIndicator(false);
    pinMode(cfg::kStartButtonPin, INPUT_PULLUP);
    pinMode(cfg::kSpare1ButtonPin, INPUT_PULLUP);
    pinMode(cfg::kSpare2ButtonPin, INPUT_PULLUP);
    buttons::setupStartButtonInterrupt(cfg::kStartButtonPin);

    servoBus_.begin(hw::servoPort(), cfg::kServoBaud, cfg::kServoLink, cfg::kServoDirPin);
    driveOk_ = driveBase_.begin(servoBus_);
    DBG("ROBOT drive servos %s", driveOk_ ? "ok" : "MISSING");

    const bool imuOk = imu_.begin();
    DBG("ROBOT imu %s", imuOk ? "ok" : "MISSING");

    colorSensor_.begin();

    rightCamera_.begin(hw::kCameraBaud);
    leftCamera_.begin(hw::kCameraBaud);
    cameras_[0].link = &rightCamera_;
    cameras_[0].right = true;
    cameras_[1].link = &leftCamera_;
    cameras_[1].right = false;
    for (Camera &c : cameras_)
    {
        c.mode = '?';
        sendCameraMode(c, 'c');
        c.state = Camera::State::Off;
    }

    rightKits_.begin(cfg::kRightKitServoPin, cfg::kRightKitIdleAngle, cfg::kRightKitDeployAngle, cfg::kKitsPerSide);
    leftKits_.begin(cfg::kLeftKitServoPin, cfg::kLeftKitIdleAngle, cfg::kLeftKitDeployAngle, cfg::kKitsPerSide);

    white_.r = cfg::kDefaultWhiteR;
    white_.g = cfg::kDefaultWhiteG;
    white_.b = cfg::kDefaultWhiteB;
    colorDebouncer_.reset();

    lidar_.begin(hw::lidarPort(), cfg::kLidarBaud, cfg::kLidarMotorEnablePin);
    lidar_.setHandlers(onLidarSample, onLidarRevolution, this);
    lidar_.startScan();

    if (imuOk)
    {
        imu_.update();
        lastYaw_ = imu_.yaw();
    }
    loc_.updateImu(imu_.yaw(), imu_.pitch());
    loc_.reset(0.0f, 0.0f, 0.0f);
    lastTickUs_ = micros();

    // LiDAR が回り始めるのを待つ
    const uint32_t start = millis();
    while (!lidar_.healthy() && millis() - start < 3000)
    {
        service();
    }
    const bool lidarOk = lidar_.healthy();
    DBG("ROBOT lidar %s (%.1f Hz, packets=%lu, checksum errors=%lu)", lidarOk ? "ok" : "NOT RUNNING", lidar_.scanHz(),
        static_cast<unsigned long>(lidar_.packets()), static_cast<unsigned long>(lidar_.checksumErrors()));
    return driveOk_ && imuOk && lidarOk;
}

bool Robot::calibrate()
{
    stop();
    const bool gyroOk = imu_.waitGyroCalibrated(3000);
    if (!gyroOk)
    {
        DBG("WARN gyro calibration not finished (続ける)");
    }
    imu_.zeroTilt();
    lastTickUs_ = micros();
    imu_.update();
    lastYaw_ = imu_.yaw();
    loc_.updateImu(imu_.yaw(), imu_.pitch());

    // 白の基準（スタートのタイルは白として測る）
    uint32_t sumR = 0, sumG = 0, sumB = 0;
    int n = 0;
    uint32_t seen = colorSamples_;
    const uint32_t start = millis();
    while (n < 16 && millis() - start < 500)
    {
        service();
        if (colorSamples_ != seen)
        {
            seen = colorSamples_;
            const color::Rgb &c = colorSensor_.latest();
            sumR += c.r;
            sumG += c.g;
            sumB += c.b;
            n++;
        }
    }
    if (n > 0)
    {
        color::Rgb measured;
        measured.r = static_cast<uint16_t>(sumR / n);
        measured.g = static_cast<uint16_t>(sumG / n);
        measured.b = static_cast<uint16_t>(sumB / n);
        const float sumDefault = static_cast<float>(cfg::kDefaultWhiteR) + cfg::kDefaultWhiteG + cfg::kDefaultWhiteB;
        const float ratio = (static_cast<float>(measured.r) + measured.g + measured.b) / sumDefault;
        if (ratio > 0.5f && ratio < 2.0f)
        {
            white_ = measured;
        }
        DBG("COLOR white reference R=%u G=%u B=%u (%s)", measured.r, measured.g, measured.b,
            (ratio > 0.5f && ratio < 2.0f) ? "use" : "out of range, use default");
    }
    colorDebouncer_.reset();
    return gyroOk;
}

// =====================================================================
// 毎回の処理
// =====================================================================

void Robot::onLidarSample(void *context, float robotAngleDeg, float rangeMm)
{
    static_cast<Robot *>(context)->loc_.addLidarSample(robotAngleDeg, rangeMm);
}

void Robot::onLidarRevolution(void *context)
{
    static_cast<Robot *>(context)->loc_.endRevolution();
}

bool Robot::service()
{
    lidar_.poll();
    rightCamera_.poll();
    leftCamera_.poll();
    if (colorSensor_.update())
    {
        colorSamples_++;
        lastRawColor_ = color::classify(colorSensor_.latest(), white_);
        colorDebouncer_.update(lastRawColor_);
    }
    if (buttons::consumeStartButtonInterrupt())
    {
        DBG("BUTTON start pressed");
        buttonPressed_ = true;
        commandV_ = 0.0f;
        commandW_ = 0.0f;
    }

    const uint32_t now = micros();
    if (now - lastTickUs_ < cfg::kControlPeriodUs)
    {
        return false;
    }
    if (now - lastTickUs_ > 3 * cfg::kControlPeriodUs)
    {
        lastTickUs_ = now; // 遅れすぎたら追いかけない
    }
    else
    {
        lastTickUs_ += cfg::kControlPeriodUs;
    }
    controlTick();
    return true;
}

void Robot::controlTick()
{
    if (imu_.update())
    {
        const float yaw = imu_.yaw();
        yawRateDps_ = 0.7f * yawRateDps_ + 0.3f * (yaw - lastYaw_) / kControlDt;
        lastYaw_ = yaw;
        loc_.updateImu(yaw, imu_.pitch());
    }
    float ds = 0.0f;
    if (driveBase_.readOdometry(ds))
    {
        loc_.updateOdometry(ds);
    }
    lastForwardMm_ = ds;
    if (slopeTracking_)
    {
        slope_.update(ds, loc_.pitch(), millis());
    }
    driveBase_.command(commandV_, commandW_);
}

void Robot::command(float forwardMmS, float yawRateDps)
{
    commandV_ = forwardMmS;
    commandW_ = yawRateDps;
}

void Robot::stop()
{
    command(0.0f, 0.0f);
    driveBase_.stop();
}

void Robot::waitMs(uint32_t ms)
{
    const uint32_t start = millis();
    while (millis() - start < ms)
    {
        service();
    }
}

bool Robot::takeButtonPress()
{
    service();
    const bool pressed = buttonPressed_;
    buttonPressed_ = false;
    return pressed;
}

void Robot::setIndicator(bool on)
{
    digitalWrite(cfg::kIndicatorLedPin, on ? HIGH : LOW);
}

MotionResult Robot::settle()
{
    command(0.0f, 0.0f);
    const uint32_t start = millis();
    uint32_t stillSince = millis();
    while (millis() - start < 800)
    {
        if (service())
        {
            const bool still = geom::absf(yawRateDps_) < cfg::kTurnSettledRateDps && geom::absf(lastForwardMm_) < 0.3f;
            if (!still)
            {
                stillSince = millis();
            }
            else if (millis() - stillSince >= cfg::kSettleMs)
            {
                break;
            }
        }
        if (buttonPressed_)
        {
            return MotionResult::Interrupted;
        }
    }
    return MotionResult::Ok;
}

color::FloorColor Robot::measureFloorColor(int samples)
{
    int votes[5] = {};
    uint32_t seen = colorSamples_;
    const uint32_t start = millis();
    int n = 0;
    while (n < samples && millis() - start < 300)
    {
        service();
        if (colorSamples_ != seen)
        {
            seen = colorSamples_;
            votes[static_cast<int>(lastRawColor_)]++;
            n++;
        }
    }
    int best = 0;
    for (int i = 1; i < 5; i++)
    {
        if (votes[i] > votes[best])
        {
            best = i;
        }
    }
    return static_cast<color::FloorColor>(best);
}

// =====================================================================
// 前進・後退
// =====================================================================

DriveOutcome Robot::drive(const DriveRequest &req)
{
    DriveOutcome out;
    const Vec2 u = geom::directionVector(req.travel); // 進む向き
    const Direction faceDir = req.reverse ? rcj_maze::opposite(req.travel) : req.travel;
    const float faceHeadingAbs = geom::headingOf(faceDir);
    const Vec2 r = geom::rightVector(faceHeadingAbs); // 機体の右
    const float travelSign = req.reverse ? -1.0f : 1.0f;     // 機体の前進速度 × travelSign = 進む向きの速度
    float goal = req.tiles * cfg::kTileMm;
    float lateralTarget = 0.0f; // 機体の右 +
    bool returning = false;     // 出発したタイルへ戻っている
    DriveOutcome::Kind returnKind = DriveOutcome::Kind::Blocked;

    DBG("DRIVE %s %d tile(s) dir=%d start=(%.0f,%.0f) pos=(%.0f,%.0f) h=%.1f", req.reverse ? "reverse" : "forward",
        req.tiles, static_cast<int>(req.travel), req.start.x, req.start.y, loc_.x(), loc_.y(), loc_.heading());

    bool rampAhead = false; // 急な坂かもしれない面へ向かっている

    // ---- 出発前に障害物を見る（止まってためた点群）----
    if (req.checkObstacles)
    {
        const scan::Scan &s = loc_.accumulated().empty() ? loc_.lastScan() : loc_.accumulated();
        const scan::Passage p = scan::analyzePassage(s, req.start, u);
        DBG("DRIVE passage kind=%d lateral=%.0f points=%d ramp=%d", static_cast<int>(p.kind), p.lateralMm,
            p.obstaclePoints, p.rampAhead);
        if (p.kind == scan::Passage::Kind::Blocked || p.kind == scan::Passage::Kind::Wall)
        {
            out.kind = p.kind == scan::Passage::Kind::Wall ? DriveOutcome::Kind::Wall : DriveOutcome::Kind::Blocked;
            return out;
        }
        if (p.rampAhead && !req.allowSlope)
        {
            out.kind = DriveOutcome::Kind::SlopeRefused;
            return out;
        }
        rampAhead = p.rampAhead;
        if (p.kind == scan::Passage::Kind::Shift)
        {
            lateralTarget = travelSign * p.lateralMm;
        }
    }

    loc_.setCorrectionMode(loc::CorrectionMode::Full, req.travel);
    loc_.setStationary(false);
    slope_.reset();
    slopeTracking_ = true;
    bool slopeMode = false;
    bool slopeDone = false;
    if (req.victims && victimsEnabled_)
    {
        setSearchMode('a');
    }

    int votes[5] = {};
    uint32_t seenColor = colorSamples_;
    uint32_t seenRevolution = loc_.revolutionCount();
    float v = 0.0f; // 機体の前進速度（指令）
    uint32_t startMs = millis();
    uint32_t timeoutMs = cfg::kDriveTimeoutMs * static_cast<uint32_t>(req.tiles);
    uint32_t progressMs = millis();
    float progressAlong = 0.0f;

    while (true)
    {
        if (!service())
        {
            if (buttonPressed_)
            {
                break;
            }
            continue;
        }
        if (buttonPressed_)
        {
            break;
        }
        if (millis() - startMs > timeoutMs)
        {
            DBG("DRIVE timeout");
            stop();
            slopeTracking_ = false;
            out.kind = DriveOutcome::Kind::Failed;
            return out;
        }

        const Vec2 pos = loc_.position();
        const Vec2 d = pos - req.start;
        const float along = geom::dot(d, u);
        const float lateral = geom::dot(d, r);
        const float h = loc_.heading();
        const float absPitch = geom::absf(loc_.pitch());

        // ---- 被災者 ----
        if (req.victims && victimsEnabled_ && !returning)
        {
            const uint32_t before = millis();
            const VictimCheck vc = checkVictims();
            if (vc == VictimCheck::Interrupted)
            {
                break;
            }
            if (vc == VictimCheck::Handled)
            {
                v = 0.0f;
                const uint32_t spent = millis() - before;
                startMs += spent;
                progressMs = millis();
            }
        }

        // ---- 坂・階段 ----
        if (!slopeMode && !returning && slope_.entered())
        {
            if (!req.allowSlope)
            {
                DBG("DRIVE slope entered but not allowed -> back");
                returning = true;
                returnKind = DriveOutcome::Kind::SlopeRefused;
            }
            else
            {
                DBG("DRIVE slope entered at along=%.0f", along);
                slopeMode = true;
                goal = 1e6f; // 平らになるまで
                timeoutMs = cfg::kSlopeTimeoutMs + (millis() - startMs);
                loc_.setCorrectionMode(loc::CorrectionMode::LateralOnly, req.travel);
            }
        }
        if (slopeMode && !slopeDone && slope_.finished())
        {
            slopeDone = true;
            int n = static_cast<int>(lroundf((along + cfg::kSlopeExitLookaheadMm) / cfg::kTileMm));
            if (n < 2)
            {
                n = 2;
            }
            goal = n * cfg::kTileMm;
            out.slope = true;
            out.riseMm = slope_.rise();
            out.floorChange = slope_.floorChange();
            out.slopeKind = slope_.kind();
            loc_.setCorrectionMode(loc::CorrectionMode::Full, req.travel);
            DBG("DRIVE slope finished along=%.0f rise=%.0f floors=%d kind=%s roughness=%.2f -> %d tiles", along,
                out.riseMm, out.floorChange, out.slopeKind == rcj_maze::SlopeKind::Stairs ? "stairs" : "ramp",
                slope_.roughnessDeg(), n);
        }

        // ---- 走りながら障害物を見直す（LiDAR が 1 周するたび）----
        if (req.checkObstacles && !slopeMode && !returning && (along < kObstacleRecheckUntilMm || rampAhead) &&
            loc_.revolutionCount() != seenRevolution)
        {
            seenRevolution = loc_.revolutionCount();
            const scan::Passage p = scan::analyzePassage(loc_.lastScan(), req.start, u);
            rampAhead = p.rampAhead;
            const bool nearStart = along < kObstacleRecheckUntilMm; // これより先では、坂かもしれない面だけを見る
            if (nearStart && (p.kind == scan::Passage::Kind::Blocked || p.kind == scan::Passage::Kind::Wall))
            {
                DBG("DRIVE passage changed to %s while moving -> back", p.kind == scan::Passage::Kind::Wall ? "wall" : "blocked");
                returning = true;
                returnKind = p.kind == scan::Passage::Kind::Wall ? DriveOutcome::Kind::Wall : DriveOutcome::Kind::Blocked;
            }
            else if (nearStart && p.kind == scan::Passage::Kind::Shift)
            {
                lateralTarget = travelSign * p.lateralMm;
            }
        }

        if (!slopeMode && !returning && scan::rampTurnedOutObstacle(rampAhead, along, loc_.pitch()))
        {
            DBG("DRIVE no slope at along=%.0f. obstacle -> back", along);
            returning = true;
            returnKind = DriveOutcome::Kind::Blocked;
        }

        // ---- 床の色 ----
        if (colorSamples_ != seenColor)
        {
            seenColor = colorSamples_;
            if (req.checkFloor && !req.reverse && !slopeMode && !returning && absPitch < cfg::kTiltExitDeg)
            {
                const float sensorAlong = along + cfg::kColorSensorForwardMm;
                const color::FloorColor stable = colorDebouncer_.stable();
                const bool forbidden = stable == color::FloorColor::Black ||
                                       (cfg::kAvoidRedTiles && stable == color::FloorColor::Red);
                if (sensorAlong >= kColorCheckFromMm && sensorAlong <= kColorCheckToMm && forbidden)
                {
                    DBG("DRIVE %s tile ahead (sensor along=%.0f) -> back", colorName(stable), sensorAlong);
                    returning = true;
                    returnKind = stable == color::FloorColor::Black ? DriveOutcome::Kind::Black : DriveOutcome::Kind::Red;
                }
                // 着くタイルの色（中心の手前 180 mm から）
                if (sensorAlong >= goal - 180.0f + cfg::kColorSensorForwardMm)
                {
                    votes[static_cast<int>(lastRawColor_)]++;
                }
            }
        }

        // ---- 動けなくなった ----
        if (geom::absf(along - progressAlong) > kStuckProgressMm)
        {
            progressAlong = along;
            progressMs = millis();
        }
        else if (geom::absf(v) < 30.0f)
        {
            progressMs = millis();
        }
        else if (millis() - progressMs > kStuckMs)
        {
            if (returning)
            {
                DBG("DRIVE stuck while returning");
                stop();
                slopeTracking_ = false;
                out.kind = DriveOutcome::Kind::Failed;
                return out;
            }
            DBG("DRIVE stuck at along=%.0f -> back", along);
            returning = true;
            returnKind = DriveOutcome::Kind::Blocked;
            progressMs = millis();
        }

        // ---- 速度 ----
        const float target = returning ? 0.0f : goal;
        const float remaining = target - along; // 進む向きに + なら前へ
        if (geom::absf(remaining) < cfg::kArriveToleranceMm && (!slopeMode || slopeDone))
        {
            break;
        }
        float limit = req.reverse ? cfg::kReverseSpeedMmS : cfg::kDriveSpeedMmS;
        if (slopeMode && !slopeDone)
        {
            limit = cfg::kSlopeSpeedMmS;
        }
        if (returning)
        {
            limit = cfg::kReverseSpeedMmS;
        }
        float speed = sqrtf(2.0f * cfg::kDriveDecelMmS2 * geom::absf(remaining));
        speed = geom::clampf(speed, cfg::kMinApproachSpeedMmS, limit);
        const float wanted = geom::signf(remaining) * travelSign * speed; // 機体の前進速度
        v = geom::approach(v, wanted, cfg::kDriveAccelMmS2 * kControlDt);

        // ---- 向き: タイルの中心線に戻る ----
        const float moveSign = v >= 0.0f ? 1.0f : -1.0f; // 機体が前に動いていれば +
        const float hFace = h + geom::wrap180(faceHeadingAbs - h);
        const float lateralError = lateral - lateralTarget;
        float steer = geom::clampf(cfg::kLateralGainDegPerMm * lateralError, -cfg::kMaxLateralCorrectionDeg,
                                   cfg::kMaxLateralCorrectionDeg);
        // 遅いときは横ずれを直しても効かないので弱める
        steer *= geom::clampf(geom::absf(v) / 60.0f, 0.0f, 1.0f);
        const float hCommand = hFace - moveSign * steer;
        const float w = geom::clampf(cfg::kHeadingGain * geom::wrap180(hCommand - h), -cfg::kMaxSteerRateDps,
                                     cfg::kMaxSteerRateDps);
        command(v, w);
        DBG_EVERY(250, "DRIVE along=%.0f lat=%.0f/%.0f h=%.1f v=%.0f w=%.0f pitch=%.1f%s%s", along, lateral, lateralTarget,
                  h, v, w, loc_.pitch(), slopeMode ? " SLOPE" : "", returning ? " RETURN" : "");
    }

    stop();
    slopeTracking_ = false;
    if (buttonPressed_)
    {
        out.kind = DriveOutcome::Kind::Interrupted;
        return out;
    }
    if (settle() == MotionResult::Interrupted)
    {
        out.kind = DriveOutcome::Kind::Interrupted;
        return out;
    }
    loc_.setStationary(true);
    if (returning)
    {
        out.kind = returnKind;
        out.tiles = 0;
        return out;
    }

    out.kind = DriveOutcome::Kind::Arrived;
    out.tiles = static_cast<int>(lroundf(goal / cfg::kTileMm));
    if (!req.reverse)
    {
        // 止まってからも少し測って、着いたタイルの色を決める
        uint32_t seen = colorSamples_;
        const uint32_t t0 = millis();
        int extra = 0;
        while (extra < 6 && millis() - t0 < 100)
        {
            service();
            if (colorSamples_ != seen)
            {
                seen = colorSamples_;
                votes[static_cast<int>(lastRawColor_)]++;
                extra++;
            }
        }
        int total = 0;
        for (int c : votes)
        {
            total += c;
        }
        const int blue = votes[static_cast<int>(color::FloorColor::Blue)];
        const int silver = votes[static_cast<int>(color::FloorColor::Silver)];
        if (total > 0 && blue * 10 >= total * 4 && blue >= 3)
        {
            out.arrivalColor = color::FloorColor::Blue;
        }
        else if (total > 0 && silver * 10 >= total * 4 && silver >= 3)
        {
            out.arrivalColor = color::FloorColor::Silver;
        }
        DBG("DRIVE arrival color votes W=%d K=%d B=%d R=%d S=%d -> %s", votes[0], votes[1], votes[2], votes[3], votes[4],
            colorName(out.arrivalColor));
    }
    return out;
}

// =====================================================================
// 旋回
// =====================================================================

MotionResult Robot::creep(float alongMm)
{
    const float h0 = loc_.heading();
    const Vec2 f = geom::headingVector(h0);
    const Vec2 target = loc_.position() + f * alongMm;
    loc_.setCorrectionMode(loc::CorrectionMode::None);
    const uint32_t start = millis();
    while (millis() - start < 3000)
    {
        if (!service())
        {
            if (buttonPressed_)
            {
                break;
            }
            continue;
        }
        if (buttonPressed_)
        {
            break;
        }
        const float remaining = geom::dot(target - loc_.position(), f);
        if (geom::absf(remaining) < 3.0f)
        {
            break;
        }
        float v = geom::clampf(3.0f * remaining, -cfg::kCreepSpeedMmS, cfg::kCreepSpeedMmS);
        if (geom::absf(v) < 15.0f)
        {
            v = 15.0f * geom::signf(v);
        }
        const float w = geom::clampf(cfg::kHeadingGain * geom::wrap180(h0 - loc_.heading()), -30.0f, 30.0f);
        command(v, w);
    }
    stop();
    loc_.setCorrectionMode(loc::CorrectionMode::Full, facing());
    if (buttonPressed_)
    {
        return MotionResult::Interrupted;
    }
    return settle();
}

MotionResult Robot::makeRoomForTurn()
{
    const scan::Scan &s = loc_.accumulated().empty() ? loc_.lastScan() : loc_.accumulated();
    const float radius = cfg::kRobotTurnRadiusMm + cfg::kTurnClearanceMarginMm;
    const Vec2 pos = loc_.position();
    if (scan::countPointsWithin(s, pos, radius) < cfg::kObstacleMinPoints)
    {
        return MotionResult::Ok;
    }
    const Vec2 f = geom::headingVector(loc_.heading());
    for (int step = 1; step <= 4; step++)
    {
        for (int sign = -1; sign <= 1; sign += 2)
        {
            const float d = sign * step * 10.0f;
            if (scan::countPointsWithin(s, pos + f * d, radius) < cfg::kObstacleMinPoints)
            {
                DBG("TURN make room: move %.0f mm", d);
                return creep(d);
            }
        }
    }
    DBG("TURN no room found (turn slowly)");
    return MotionResult::Ok;
}

MotionResult Robot::turnTo(float headingDeg, bool victims)
{
    const float h0 = loc_.heading();
    const float target = h0 + geom::wrap180(headingDeg - h0);
    if (geom::absf(target - h0) <= cfg::kTurnToleranceDeg)
    {
        return MotionResult::Ok;
    }
    DBG("TURN %.1f -> %.1f", h0, target);

    float maxRate = (victims && victimsEnabled_) ? cfg::kTurnRateVictimScanDps : cfg::kTurnRateDps;
    if (geom::absf(target - h0) > 20.0f)
    {
        const scan::Scan &s = loc_.accumulated().empty() ? loc_.lastScan() : loc_.accumulated();
        const float radius = cfg::kRobotTurnRadiusMm + cfg::kTurnClearanceMarginMm;
        if (scan::countPointsWithin(s, loc_.position(), radius) >= cfg::kObstacleMinPoints)
        {
            const MotionResult r = makeRoomForTurn();
            if (r != MotionResult::Ok)
            {
                return r;
            }
            const scan::Scan &s2 = loc_.accumulated().empty() ? loc_.lastScan() : loc_.accumulated();
            if (scan::countPointsWithin(s2, loc_.position(), radius) >= cfg::kObstacleMinPoints)
            {
                maxRate = cfg::kTurnRateVictimScanDps * 0.6f;
            }
        }
    }

    loc_.setCorrectionMode(loc::CorrectionMode::None);
    loc_.setStationary(false);
    if (victims && victimsEnabled_)
    {
        setSearchMode('t');
    }

    float w = 0.0f;
    uint32_t startMs = millis();
    uint32_t settledSince = 0;
    MotionResult result = MotionResult::Ok;
    while (true)
    {
        if (!service())
        {
            if (buttonPressed_)
            {
                result = MotionResult::Interrupted;
                break;
            }
            continue;
        }
        if (buttonPressed_)
        {
            result = MotionResult::Interrupted;
            break;
        }
        if (millis() - startMs > cfg::kTurnTimeoutMs)
        {
            DBG("TURN timeout (h=%.1f target=%.1f)", loc_.heading(), target);
            result = MotionResult::Failed;
            break;
        }
        if (victims && victimsEnabled_)
        {
            const uint32_t before = millis();
            const VictimCheck vc = checkVictims();
            if (vc == VictimCheck::Interrupted)
            {
                result = MotionResult::Interrupted;
                break;
            }
            if (vc == VictimCheck::Handled)
            {
                w = 0.0f;
                startMs += millis() - before;
            }
        }

        const float err = target - loc_.heading();
        const float absErr = geom::absf(err);
        if (absErr <= cfg::kTurnToleranceDeg && geom::absf(yawRateDps_) < cfg::kTurnSettledRateDps)
        {
            if (settledSince == 0)
            {
                settledSince = millis();
            }
            if (millis() - settledSince >= cfg::kSettleMs)
            {
                break;
            }
        }
        else
        {
            settledSince = 0;
        }

        float wanted = 0.0f;
        if (absErr > cfg::kTurnToleranceDeg * 0.5f)
        {
            float rate = sqrtf(2.0f * cfg::kTurnAccelDps2 * absErr);
            rate = rate < cfg::kTurnGain * absErr ? rate : cfg::kTurnGain * absErr;
            rate = geom::clampf(rate, cfg::kTurnMinRateDps, maxRate);
            wanted = geom::signf(err) * rate;
        }
        w = geom::approach(w, wanted, cfg::kTurnAccelDps2 * kControlDt);
        command(0.0f, w);
    }

    stop();
    if (victims && victimsEnabled_)
    {
        setSearchMode('a');
    }
    loc_.setCorrectionMode(loc::CorrectionMode::Full, facing());
    loc_.setStationary(true);
    if (result != MotionResult::Ok)
    {
        return result;
    }
    DBG("TURN done h=%.1f", loc_.heading());
    return settle();
}

// =====================================================================
// 止まって見る
// =====================================================================

MotionResult Robot::observe(int revolutions, loc::CorrectionMode mode, bool victims)
{
    stop();
    MotionResult r = settle();
    if (r != MotionResult::Ok)
    {
        return r;
    }
    loc_.setStationary(true);
    loc_.setCorrectionMode(mode, facing());
    if (victims && victimsEnabled_)
    {
        setSearchMode('a');
    }

    const uint32_t start = millis();
    const uint32_t timeout = 1500 + 600 * static_cast<uint32_t>(revolutions);
    // 今の周（止まる前の点が入っているかもしれない）が終わるのを待ってからためる
    const uint32_t firstRevolution = loc_.revolutionCount();
    bool accumulating = false;
    while (true)
    {
        service();
        if (buttonPressed_)
        {
            loc_.stopAccumulating();
            return MotionResult::Interrupted;
        }
        if (millis() - start > timeout)
        {
            loc_.stopAccumulating();
            DBG("OBSERVE timeout (lidar %s)", lidar_.healthy() ? "running" : "NOT RUNNING");
            return MotionResult::Failed;
        }
        if (victims && victimsEnabled_)
        {
            if (checkVictims() == VictimCheck::Interrupted)
            {
                loc_.stopAccumulating();
                return MotionResult::Interrupted;
            }
        }
        if (!accumulating)
        {
            if (loc_.revolutionCount() != firstRevolution)
            {
                loc_.startAccumulating();
                accumulating = true;
            }
        }
        else if (loc_.accumulated().revolutions() >= revolutions)
        {
            break;
        }
    }
    loc_.stopAccumulating();
    const loc::CorrectionInfo &c = loc_.lastCorrection();
    DBG("OBSERVE %d rev, %d points, pos=(%.0f,%.0f) h=%.1f last corr h=%.2f dx=%.1f dy=%.1f", revolutions,
        loc_.accumulated().size(), loc_.x(), loc_.y(), loc_.heading(), c.headingDeg, c.dx, c.dy);
    return MotionResult::Ok;
}

MotionResult Robot::alignToWalls(float searchDeg, float gateMm)
{
    for (int attempt = 0; attempt < 4; attempt++)
    {
        MotionResult r = observe(2, loc::CorrectionMode::None, false);
        if (r != MotionResult::Ok)
        {
            return r;
        }
        const scan::HeadingEstimate est = scan::estimateHeading(loc_.accumulated(), loc_.position(), searchDeg);
        if (!est.valid)
        {
            DBG("ALIGN heading not found (support=%d ratio=%.2f)", est.support, est.peakRatio);
            break;
        }
        loc_.rotateHeading(est.correctionDeg);
        const float target = geom::nearestRightAngle(loc_.heading());
        const float err = geom::wrap180(target - loc_.heading());
        DBG("ALIGN attempt %d: corrected %.2f deg (support=%d ratio=%.2f), h=%.1f, target=%.0f", attempt,
            est.correctionDeg, est.support, est.peakRatio, loc_.heading(), target);
        if (geom::absf(err) <= cfg::kAlignedEnoughDeg)
        {
            break;
        }
        r = turnTo(target, false);
        if (r != MotionResult::Ok)
        {
            return r;
        }
    }

    const scan::OffsetEstimate off = scan::estimateOffset(loc_.accumulated(), loc_.position(), 0.0f, gateMm);
    const Vec2 delta(off.validX ? off.dx : 0.0f, off.validY ? off.dy : 0.0f);
    loc_.shift(delta);
    DBG("ALIGN position shift (%.0f, %.0f) [x %s, y %s] -> pos=(%.0f,%.0f) h=%.1f", delta.x, delta.y,
        off.validX ? "ok" : "-", off.validY ? "ok" : "-", loc_.x(), loc_.y(), loc_.heading());
    loc_.setCorrectionMode(loc::CorrectionMode::Full, facing());
    return MotionResult::Ok;
}

// =====================================================================
// 被災者
// =====================================================================

void Robot::sendCameraMode(Camera &camera, char mode)
{
    if (camera.mode == mode)
    {
        return;
    }
    char text[8] = "mode ?";
    text[5] = mode;
    camera.link->send(text);
    camera.mode = mode;
}

void Robot::setSearchMode(char mode)
{
    searchMode_ = mode;
    for (Camera &c : cameras_)
    {
        if (c.state == Camera::State::Searching)
        {
            sendCameraMode(c, mode);
        }
    }
}

void Robot::setVictimsEnabled(bool enabled)
{
    victimsEnabled_ = enabled;
    for (Camera &c : cameras_)
    {
        if (enabled && c.state == Camera::State::Off)
        {
            c.link->clearLines();
            c.state = Camera::State::Searching;
            sendCameraMode(c, searchMode_);
        }
        else if (!enabled)
        {
            sendCameraMode(c, 'c');
            c.state = Camera::State::Off;
        }
    }
}

bool Robot::wallKeyFor(const Camera &camera, victims::WallKey &key, float &distanceMm) const
{
    const float h = loc_.heading();
    const Vec2 side = camera.right ? geom::rightVector(h) : geom::rightVector(h) * -1.0f;
    const Vec2 cam = loc_.position() + side * cfg::kCameraLateralMm;
    distanceMm = scan::rayDistance(loc_.lastScan(), cam, side, kVictimRayHalfWidthMm,
                                   cfg::kVictimMaxWallDistanceMm);
    if (distanceMm < 0.0f || cfg::kCameraLateralMm + distanceMm > cfg::kVictimMaxWallDistanceMm)
    {
        return false;
    }
    const scan::WallSlot slot = scan::wallSlotAt(cam, cam + side * distanceMm);
    if (!slot.valid)
    {
        return false;
    }
    key.floor = static_cast<int8_t>(floor_);
    key.x = static_cast<int8_t>(slot.x);
    key.y = static_cast<int8_t>(slot.y);
    key.side = static_cast<uint8_t>(slot.side);
    return true;
}

Robot::VictimCheck Robot::checkVictims()
{
    for (Camera &c : cameras_)
    {
        if (c.state == Camera::State::Disarmed)
        {
            const float moved = geom::length(loc_.position() - c.disarmPosition);
            const float turned = geom::absf(loc_.heading() - c.disarmHeading);
            if (moved >= cfg::kVictimRearmMoveMm || turned >= cfg::kVictimRearmTurnDeg)
            {
                c.link->clearLines();
                c.state = Camera::State::Searching;
                sendCameraMode(c, searchMode_);
            }
        }
        while (c.link->hasLine())
        {
            const String line = c.link->takeLine();
            if (line == "found" && c.state == Camera::State::Searching && victimsEnabled_)
            {
                const VictimCheck r = handleFound(c);
                if (r != VictimCheck::None)
                {
                    return r;
                }
            }
            else
            {
                DBG("CAM %s ignore \"%s\"", c.right ? "right" : "left", line.c_str());
            }
        }
    }
    return VictimCheck::None;
}

Robot::VictimCheck Robot::handleFound(Camera &camera)
{
    const char *name = camera.right ? "right" : "left";
    auto disarm = [&]() {
        sendCameraMode(camera, 'c');
        camera.state = Camera::State::Disarmed;
        camera.disarmPosition = loc_.position();
        camera.disarmHeading = loc_.heading();
    };

    victims::WallKey key;
    float distance = 0.0f;
    if (!wallKeyFor(camera, key, distance))
    {
        DBG("VICTIM %s found but no wall nearby (dist=%.0f) -> ignore", name, distance);
        disarm();
        return VictimCheck::None;
    }
    const victims::VictimStatus status = registry_.status(key);
    if (status == victims::VictimStatus::Rescued ||
        (status == victims::VictimStatus::NotVictim && registry_.notVictimCount(key) > cfg::kMaxNotVictimRetries))
    {
        DBG("VICTIM %s wall f%d (%d,%d) side=%d already %s -> ignore", name, key.floor, key.x, key.y, key.side,
            status == victims::VictimStatus::Rescued ? "rescued" : "not victim");
        disarm();
        return VictimCheck::None;
    }

    DBG("VICTIM %s found: wall f%d (%d,%d) side=%d dist=%.0f -> stop and identify", name, key.floor, key.x, key.y,
        key.side, distance);
    command(0.0f, 0.0f);
    waitMs(120);
    camera.link->clearLines();
    sendCameraMode(camera, 'b');
    const uint32_t start = millis();
    bool replied = false;
    int value = -1;
    while (millis() - start < cfg::kCameraReplyTimeoutMs)
    {
        service();
        if (buttonPressed_)
        {
            disarm();
            return VictimCheck::Interrupted;
        }
        if (camera.link->hasLine())
        {
            const String line = camera.link->takeLine();
            if (line == "found")
            {
                continue;
            }
            value = line.toInt();
            replied = true;
            break;
        }
    }
    if (!replied)
    {
        DBG("VICTIM %s no reply from camera", name);
        disarm();
        return VictimCheck::Handled;
    }
    DBG("VICTIM %s reply=%d", name, value);
    if (value < 0)
    {
        registry_.record(key, victims::VictimStatus::NotVictim);
        disarm();
        return VictimCheck::Handled;
    }

    // 見つけたことを知らせる（5 秒点滅）→ キットを落とす
    registry_.record(key, victims::VictimStatus::Rescued);
    const uint32_t blinkStart = millis();
    while (millis() - blinkStart < cfg::kVictimBlinkMs)
    {
        setIndicator(((millis() - blinkStart) / 250) % 2 == 0);
        service();
        if (buttonPressed_)
        {
            setIndicator(false);
            disarm();
            return VictimCheck::Interrupted;
        }
    }
    setIndicator(false);
    deployKits(value, camera.right);
    disarm();
    return VictimCheck::Handled;
}

void Robot::waitForKits(void *context, uint32_t ms)
{
    static_cast<Robot *>(context)->waitMs(ms);
}

void Robot::deployKits(int count, bool rightFirst)
{
    count = count < 0 ? 0 : (count > 2 ? 2 : count);
    drivers::RescueKits &primary = rightFirst ? rightKits_ : leftKits_;
    drivers::RescueKits &secondary = rightFirst ? leftKits_ : rightKits_;
    const int first = count < primary.remaining() ? count : primary.remaining();
    primary.deploy(first, waitForKits, this);
    const int rest = count - first;
    const int second = rest < secondary.remaining() ? rest : secondary.remaining();
    secondary.deploy(second, waitForKits, this);
    DBG("KIT dropped %d (%s first), remaining R=%d L=%d", first + second, rightFirst ? "right" : "left",
        rightKits_.remaining(), leftKits_.remaining());
}

} // namespace app
