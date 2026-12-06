#include "Localization.hpp"

namespace loc
{

using geom::Vec2;

void Localization::reset(float x, float y, float headingDeg)
{
    x_ = x;
    y_ = y;
    headingOffset_ = imuYaw_ - headingDeg;
    travelled_ = 0.0f;
    scans_[0].clear();
    scans_[1].clear();
    accum_.clear();
}

void Localization::updateImu(float imuYawDeg, float pitchDeg)
{
    imuYaw_ = imuYawDeg;
    pitch_ = pitchDeg;
}

void Localization::updateOdometry(float forwardMm)
{
    const float p = pitch_ * geom::kDegToRad;
    const float horizontal = forwardMm * cosf(p);
    const Vec2 f = geom::headingVector(heading());
    x_ += horizontal * f.x;
    y_ += horizontal * f.y;
    travelled_ += geom::absf(forwardMm);
}

bool Localization::lidarToWorld(float robotAngleDeg, float rangeMm, scan::ScanPoint &out) const
{
    if (rangeMm < cfg::kLidarMinRangeMm || rangeMm > cfg::kLidarMaxRangeMm)
    {
        return false;
    }
    const float a = geom::wrap360(robotAngleDeg);
    for (const cfg::AngleWindow &w : cfg::kLidarIgnoreWindows)
    {
        if (a >= w.fromDeg && a <= w.toDeg && rangeMm < cfg::kLidarIgnoreNearMm)
        {
            return false; // 持ち手
        }
    }

    // 機体の座標（前・右・上）。機体が前後に傾いていれば、その分回してから水平な座標にする
    const float ar = a * geom::kDegToRad;
    const float bodyForward = cfg::kLidarForwardMm + rangeMm * cosf(ar);
    const float bodyRight = cfg::kLidarRightMm + rangeMm * sinf(ar);
    const float p = pitch_ * geom::kDegToRad;
    const float cp = cosf(p);
    const float sp = sinf(p);
    const float forward = bodyForward * cp - cfg::kLidarHeightMm * sp;
    const float height = bodyForward * sp + cfg::kLidarHeightMm * cp;
    if (height < cfg::kScanMinHeightMm || height > cfg::kScanMaxHeightMm)
    {
        return false; // 床・坂の面・壁の上を見ている
    }
    const float originForward = cfg::kLidarForwardMm * cp - cfg::kLidarHeightMm * sp;

    const float h = heading();
    const Vec2 f = geom::headingVector(h);
    const Vec2 r = geom::rightVector(h);
    out.x = x_ + f.x * forward + r.x * bodyRight;
    out.y = y_ + f.y * forward + r.y * bodyRight;
    out.ox = x_ + f.x * originForward + r.x * cfg::kLidarRightMm;
    out.oy = y_ + f.y * originForward + r.y * cfg::kLidarRightMm;
    return true;
}

void Localization::addLidarSample(float robotAngleDeg, float rangeMm)
{
    scan::ScanPoint point;
    if (lidarToWorld(robotAngleDeg, rangeMm, point))
    {
        scans_[currentIndex_].push(point);
    }
}

void Localization::setCorrectionMode(CorrectionMode mode, rcj_maze::Direction travel)
{
    mode_ = mode;
    travel_ = travel;
}

void Localization::startAccumulating()
{
    accum_.clear();
    accumulating_ = true;
}

void Localization::applyCorrection(scan::Scan &revolution)
{
    lastCorrection_ = CorrectionInfo();
    lastCorrection_.points = revolution.size();
    if (mode_ == CorrectionMode::None)
    {
        return;
    }

    const Vec2 robot = position();
    if (mode_ == CorrectionMode::Full)
    {
        const scan::HeadingEstimate h = scan::estimateHeading(revolution, robot, cfg::kHeadingSearchDeg);
        if (h.valid)
        {
            float add = h.correctionDeg;
            if (!stationary_)
            {
                add *= cfg::kHeadingCorrectionGainMoving;
                add = geom::clampf(add, -cfg::kMaxHeadingCorrectionPerScanDeg, cfg::kMaxHeadingCorrectionPerScanDeg);
            }
            headingOffset_ -= add;
            revolution.applyCorrection(robot, add, Vec2());
            lastCorrection_.headingValid = true;
            lastCorrection_.headingDeg = add;
        }
    }

    const scan::OffsetEstimate o = scan::estimateOffset(revolution, robot, 0.0f, cfg::kSnapGateMm);
    const float gain = stationary_ ? 1.0f : cfg::kPositionCorrectionGainMoving;
    Vec2 delta(o.validX ? o.dx * gain : 0.0f, o.validY ? o.dy * gain : 0.0f);
    if (mode_ == CorrectionMode::LateralOnly)
    {
        // 進む向きと直角の成分だけ
        const bool northSouth = travel_ == rcj_maze::NORTH || travel_ == rcj_maze::SOUTH;
        if (northSouth)
        {
            delta.y = 0.0f;
        }
        else
        {
            delta.x = 0.0f;
        }
    }
    x_ += delta.x;
    y_ += delta.y;
    revolution.applyCorrection(robot, 0.0f, delta);
    lastCorrection_.xValid = o.validX;
    lastCorrection_.yValid = o.validY;
    lastCorrection_.dx = delta.x;
    lastCorrection_.dy = delta.y;
}

void Localization::endRevolution()
{
    scan::Scan &revolution = scans_[currentIndex_];
    if (revolution.size() < 30)
    {
        revolution.clear();
        return; // 起動直後など
    }
    revolution.setRevolutions(1);
    applyCorrection(revolution);

    if (accumulating_)
    {
        accum_.append(revolution);
    }
    lastIndex_ = currentIndex_;
    currentIndex_ = 1 - currentIndex_;
    scans_[currentIndex_].clear();
    revolutions_++;
}

void Localization::rotateHeading(float addDeg)
{
    headingOffset_ -= addDeg;
    const Vec2 robot = position();
    scans_[0].applyCorrection(robot, addDeg, Vec2());
    scans_[1].applyCorrection(robot, addDeg, Vec2());
    accum_.applyCorrection(robot, addDeg, Vec2());
}

void Localization::shift(const Vec2 &delta)
{
    x_ += delta.x;
    y_ += delta.y;
    scans_[0].applyCorrection(Vec2(), 0.0f, delta);
    scans_[1].applyCorrection(Vec2(), 0.0f, delta);
    accum_.applyCorrection(Vec2(), 0.0f, delta);
}

} // namespace loc
