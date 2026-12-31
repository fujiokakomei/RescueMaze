#include "ScanAnalysis.hpp"

#include <algorithm>
#include <string.h>

namespace scan
{

using geom::Vec2;

namespace
{

// 解析に使う範囲（ロボットからの距離）
constexpr float kAnalysisRadiusMm = 1500.0f;

// 向きの推定: 10 mm 刻みのヒストグラム
constexpr float kHeadingBinMm = 10.0f;
constexpr int kHeadingBins = static_cast<int>(2.0f * kAnalysisRadiusMm / kHeadingBinMm);

// 位置の推定: 5 mm 刻みのヒストグラム（格子線の外側の面も入るように少し広く）
constexpr float kOffsetRangeMm = 1700.0f;
constexpr float kOffsetBinMm = 5.0f;
constexpr int kOffsetBins = static_cast<int>(2.0f * kOffsetRangeMm / kOffsetBinMm);
constexpr int kOffsetWindowBins = 2;   // 面の位置 ±2 ビン（±12.5 mm）を数える
constexpr float kRefineWindowMm = 12.0f;

// 作業用（関数は同時に呼ばれないので静的に持つ）
float gDx[Scan::kCapacity];
float gDy[Scan::kCapacity];
uint16_t gHistX[kOffsetBins];
uint16_t gHistY[kOffsetBins];
float gResiduals[Scan::kCapacity];

int collectRelative(const Scan &scan, const Vec2 &center, float radius)
{
    const float r2 = radius * radius;
    int n = 0;
    for (int i = 0; i < scan.size(); i++)
    {
        const float dx = scan[i].x - center.x;
        const float dy = scan[i].y - center.y;
        if (dx * dx + dy * dy <= r2)
        {
            gDx[n] = dx;
            gDy[n] = dy;
            n++;
        }
    }
    return n;
}

// 点群を時計回りに deg 回したときの、x・y ヒストグラムの鋭さ（度数の2乗和）
uint32_t sharpness(int n, float deg)
{
    const float r = deg * geom::kDegToRad;
    const float c = cosf(r);
    const float s = sinf(r);
    memset(gHistX, 0, sizeof(uint16_t) * kHeadingBins);
    memset(gHistY, 0, sizeof(uint16_t) * kHeadingBins);
    for (int i = 0; i < n; i++)
    {
        const float rx = gDx[i] * c + gDy[i] * s;
        const float ry = -gDx[i] * s + gDy[i] * c;
        const int bx = static_cast<int>(floorf((rx + kAnalysisRadiusMm) / kHeadingBinMm));
        const int by = static_cast<int>(floorf((ry + kAnalysisRadiusMm) / kHeadingBinMm));
        if (bx >= 0 && bx < kHeadingBins)
        {
            gHistX[bx]++;
        }
        if (by >= 0 && by < kHeadingBins)
        {
            gHistY[by]++;
        }
    }
    uint32_t sum = 0;
    for (int b = 0; b < kHeadingBins; b++)
    {
        sum += static_cast<uint32_t>(gHistX[b]) * gHistX[b];
        sum += static_cast<uint32_t>(gHistY[b]) * gHistY[b];
    }
    return sum;
}

float median(float *values, int n)
{
    std::nth_element(values, values + n / 2, values + n);
    return values[n / 2];
}

int offsetBin(float relativeMm)
{
    return static_cast<int>(floorf((relativeMm + kOffsetRangeMm) / kOffsetBinMm));
}

int histWindow(const uint16_t *hist, int center)
{
    int sum = 0;
    for (int b = center - kOffsetWindowBins; b <= center + kOffsetWindowBins; b++)
    {
        if (b >= 0 && b < kOffsetBins)
        {
            sum += hist[b];
        }
    }
    return sum;
}

struct AxisResult
{
    bool valid = false;
    float shift = 0.0f; // 点群が格子からずれている量（位置の補正はこの符号を反対にしたもの）
    int support = 0;
};

// 1軸分: 格子線の面（robotCoord から見た相対位置）に点が一番集まるずらし量を探す
AxisResult matchAxis(const uint16_t *hist, const float *relative, int n, float robotCoord, float gateMm)
{
    // 範囲内の格子線と、こちらから見える面の位置
    float faces[16];
    int faceCount = 0;
    const int kMin = static_cast<int>(floorf((robotCoord - kAnalysisRadiusMm - cfg::kHalfTileMm) / cfg::kTileMm));
    const int kMax = static_cast<int>(ceilf((robotCoord + kAnalysisRadiusMm - cfg::kHalfTileMm) / cfg::kTileMm));
    for (int k = kMin; k <= kMax && faceCount < 16; k++)
    {
        const float line = cfg::kTileMm * k + cfg::kHalfTileMm;
        if (geom::absf(line - robotCoord) > kAnalysisRadiusMm)
        {
            continue;
        }
        const float face = robotCoord < line ? line - cfg::kWallHalfThicknessMm : line + cfg::kWallHalfThicknessMm;
        faces[faceCount++] = face - robotCoord;
    }

    AxisResult result;
    if (faceCount == 0)
    {
        return result;
    }

    // 粗く探す（1 ビンずつ）
    const int steps = static_cast<int>(gateMm / kOffsetBinMm);
    int bestScore = -1;
    float bestShift = 0.0f;
    int scores[2 * 64 + 1];
    int scoreCount = 0;
    for (int step = -steps; step <= steps; step++)
    {
        const float shift = step * kOffsetBinMm;
        int score = 0;
        for (int f = 0; f < faceCount; f++)
        {
            score += histWindow(hist, offsetBin(faces[f] + shift));
        }
        if (scoreCount < static_cast<int>(sizeof(scores) / sizeof(scores[0])))
        {
            scores[scoreCount++] = score;
        }
        // 同点なら 0 に近い方
        if (score > bestScore || (score == bestScore && geom::absf(shift) < geom::absf(bestShift)))
        {
            bestScore = score;
            bestShift = shift;
        }
    }
    std::nth_element(scores, scores + scoreCount / 2, scores + scoreCount);
    const int medianScore = scores[scoreCount / 2];
    if (bestScore < cfg::kMinAxisSupport || bestScore < medianScore * 3 / 2 + 4)
    {
        return result;
    }

    // 細かく: 一致した面の近くの点の残差の中央値
    int m = 0;
    for (int i = 0; i < n; i++)
    {
        for (int f = 0; f < faceCount; f++)
        {
            const float residual = relative[i] - faces[f];
            if (geom::absf(residual - bestShift) < kRefineWindowMm)
            {
                gResiduals[m++] = residual;
                break;
            }
        }
    }
    if (m < cfg::kMinAxisSupport)
    {
        return result;
    }
    result.valid = true;
    result.shift = median(gResiduals, m);
    result.support = m;
    return result;
}

} // namespace

// ---- 向き -----------------------------------------------------------------

HeadingEstimate estimateHeading(const Scan &scan, const Vec2 &robot, float searchDeg)
{
    HeadingEstimate estimate;
    const int n = collectRelative(scan, robot, kAnalysisRadiusMm);
    estimate.support = n;
    if (n < cfg::kMinHeadingSupport)
    {
        return estimate;
    }

    const float coarseStep = searchDeg > 10.0f ? 1.0f : 0.5f;
    uint32_t best = 0;
    float bestDeg = 0.0f;
    double total = 0.0;
    int count = 0;
    for (float deg = -searchDeg; deg <= searchDeg + 1e-3f; deg += coarseStep)
    {
        const uint32_t s = sharpness(n, deg);
        total += s;
        count++;
        if (s > best || (s == best && geom::absf(deg) < geom::absf(bestDeg)))
        {
            best = s;
            bestDeg = deg;
        }
    }

    // 0.1 度刻みで詰める
    const float center = bestDeg;
    for (float deg = center - coarseStep; deg <= center + coarseStep + 1e-3f; deg += 0.1f)
    {
        const uint32_t s = sharpness(n, deg);
        if (s > best)
        {
            best = s;
            bestDeg = deg;
        }
    }

    estimate.peakRatio = count > 0 && total > 0.0 ? static_cast<float>(best / (total / count)) : 0.0f;
    estimate.correctionDeg = bestDeg;
    estimate.valid = estimate.peakRatio >= 1.08f;
    return estimate;
}

// ---- 位置 -----------------------------------------------------------------

OffsetEstimate estimateOffset(const Scan &scan, const Vec2 &robot, float headingCorrectionDeg, float gateMm)
{
    OffsetEstimate estimate;
    const int n = collectRelative(scan, robot, kAnalysisRadiusMm + cfg::kHalfTileMm);
    if (n < cfg::kMinAxisSupport)
    {
        return estimate;
    }

    // 向きの補正をしてからヒストグラムを作る
    const float r = headingCorrectionDeg * geom::kDegToRad;
    const float c = cosf(r);
    const float s = sinf(r);
    memset(gHistX, 0, sizeof(gHistX));
    memset(gHistY, 0, sizeof(gHistY));
    for (int i = 0; i < n; i++)
    {
        const float rx = gDx[i] * c + gDy[i] * s;
        const float ry = -gDx[i] * s + gDy[i] * c;
        gDx[i] = rx;
        gDy[i] = ry;
        const int bx = offsetBin(rx);
        const int by = offsetBin(ry);
        if (bx >= 0 && bx < kOffsetBins)
        {
            gHistX[bx]++;
        }
        if (by >= 0 && by < kOffsetBins)
        {
            gHistY[by]++;
        }
    }

    const AxisResult ax = matchAxis(gHistX, gDx, n, robot.x, gateMm);
    const AxisResult ay = matchAxis(gHistY, gDy, n, robot.y, gateMm);
    estimate.validX = ax.valid;
    estimate.validY = ay.valid;
    estimate.dx = -ax.shift;
    estimate.dy = -ay.shift;
    estimate.supportX = ax.support;
    estimate.supportY = ay.support;
    return estimate;
}

// ---- 壁 -------------------------------------------------------------------

EdgeState EdgeEvidence::state() const
{
    if (hits >= cfg::kEdgeMinHits && hits >= passes)
    {
        return EdgeState::Wall;
    }
    if (passes >= cfg::kEdgeMinPasses && hits * 3 < passes)
    {
        return EdgeState::Open;
    }
    return EdgeState::Unknown;
}

EdgeEvidence observeEdge(const Scan &scan, int tx, int ty, rcj_maze::Direction side)
{
    // 辺を「線に沿った座標 u」と「線からの距離 v」で表す
    const bool horizontal = side == rcj_maze::NORTH || side == rcj_maze::SOUTH;
    const float spanCenter = horizontal ? geom::tileCenter(tx) : geom::tileCenter(ty);
    const float line = horizontal
                           ? geom::tileCenter(ty) + (side == rcj_maze::NORTH ? cfg::kHalfTileMm : -cfg::kHalfTileMm)
                           : geom::tileCenter(tx) + (side == rcj_maze::EAST ? cfg::kHalfTileMm : -cfg::kHalfTileMm);

    EdgeEvidence evidence;
    for (int i = 0; i < scan.size(); i++)
    {
        const ScanPoint &p = scan[i];
        const float u = (horizontal ? p.x : p.y) - spanCenter;
        const float v = (horizontal ? p.y : p.x) - line;
        const float ou = (horizontal ? p.ox : p.oy) - spanCenter;
        const float ov = (horizontal ? p.oy : p.ox) - line;
        if (ov == 0.0f)
        {
            continue;
        }
        const float originSide = ov < 0.0f ? -1.0f : 1.0f;
        const float face = originSide * cfg::kWallHalfThicknessMm;

        if (geom::absf(v - face) < cfg::kEdgeHitToleranceMm && geom::absf(u) < cfg::kEdgeSpanHalfMm)
        {
            evidence.hits++;
            continue;
        }

        // 線の向こう側まで届いた光線: 線を横切った場所が辺の真ん中なら「通り抜けた」
        if (originSide * v < -cfg::kEdgePassBeyondMm)
        {
            const float t = (0.0f - ov) / (v - ov);
            const float uc = ou + t * (u - ou);
            if (geom::absf(uc) >= cfg::kEdgeSpanHalfMm)
            {
                continue;
            }
            const float du = u - ou;
            const float dv = v - ov;
            const float len = sqrtf(du * du + dv * dv);
            if (len > 0.0f && geom::absf(dv) / len >= 0.25f) // 線とほぼ平行な光線は使わない
            {
                evidence.passes++;
            }
        }
    }
    return evidence;
}

// ---- 障害物 ---------------------------------------------------------------

namespace
{

constexpr float kFaceHalfDepthMm = 25.0f; // 面のでこぼこ（雑音・向きのずれ）として許す量

// start から travel の向きの kRampFaceMinMm 〜 alongMax に、幅 ±lateralLimit いっぱいの平らな面があるか。
// あれば面までの距離、なければ -1
float findFullWidthFace(const Scan &scan, const Vec2 &start, const Vec2 &travel, float alongMax, float lateralLimit)
{
    constexpr int kBins = 11; // 1 つ 24 mm。1 周で 1 つに入る点は 6 Hz で約 6、12 Hz で約 3
    const Vec2 right(travel.y, -travel.x);
    float nearest[kBins];
    for (float &a : nearest)
    {
        a = alongMax + 1.0f;
    }
    for (int i = 0; i < scan.size(); i++)
    {
        const Vec2 d = Vec2(scan[i].x, scan[i].y) - start;
        const float a = geom::dot(d, travel);
        const float c = geom::dot(d, right);
        const int b = static_cast<int>(floorf((c + lateralLimit) * kBins / (2.0f * lateralLimit)));
        if (a >= cfg::kRampFaceMinMm - kFaceHalfDepthMm && a <= alongMax && b >= 0 && b < kBins && a < nearest[b])
        {
            nearest[b] = a;
        }
    }

    float sorted[kBins];
    memcpy(sorted, nearest, sizeof(sorted));
    std::nth_element(sorted, sorted + kBins / 2, sorted + kBins);
    const float face = sorted[kBins / 2];
    int flat = 0;
    for (float a : nearest)
    {
        flat += geom::absf(a - face) <= kFaceHalfDepthMm && a <= alongMax ? 1 : 0;
    }
    return face >= cfg::kRampFaceMinMm && flat >= kBins - 1 ? face : -1.0f;
}

} // namespace

Passage analyzePassage(const Scan &scan, const Vec2 &start, const Vec2 &travel)
{
    constexpr float kBinMm = 4.0f;
    constexpr float kInterior = cfg::kHalfTileMm - cfg::kWallHalfThicknessMm; // 中心線から壁の面まで
    constexpr int kBins = static_cast<int>(2.0f * kInterior / kBinMm);
    // 機体が通る範囲（今のタイルの中心から、次のタイルの中心に止まったときの機体の前端まで）
    constexpr float kAlongMin = cfg::kRobotHalfLengthMm - 10.0f;
    constexpr float kAlongMax = cfg::kTileMm + cfg::kRobotHalfLengthMm + 25.0f;
    // 壁の面の点は障害物に数えない
    constexpr float kLateralLimit = kInterior - 12.0f;
    // 今のタイルと次のタイルの境目（ここにまとまって点があれば壁）
    constexpr float kBoundaryMin = cfg::kHalfTileMm - cfg::kWallHalfThicknessMm - 25.0f;
    constexpr float kBoundaryMax = cfg::kHalfTileMm + cfg::kWallHalfThicknessMm + 10.0f;

    const Vec2 right(travel.y, -travel.x);
    uint8_t counts[kBins] = {};
    bool boundary[kBins] = {};
    Passage passage;

    // 急な坂かもしれない面は障害物に数えず、その手前だけを調べる。
    // 面が kAlongMax にかかっていても一部だけを障害物とみなさないように、少し先まで探す
    const float face = findFullWidthFace(scan, start, travel, kAlongMax + 2.0f * kFaceHalfDepthMm, kLateralLimit);
    passage.rampAhead = face > 0.0f && face <= kAlongMax;
    const float alongMax = face > 0.0f ? std::min(kAlongMax, face - kFaceHalfDepthMm) : kAlongMax;

    for (int i = 0; i < scan.size(); i++)
    {
        const Vec2 d = Vec2(scan[i].x, scan[i].y) - start;
        const float a = geom::dot(d, travel);
        const float c = geom::dot(d, right);
        if (a < kAlongMin || a > alongMax || geom::absf(c) > kLateralLimit)
        {
            continue;
        }
        const int b = static_cast<int>((c + kInterior) / kBinMm);
        if (b < 0 || b >= kBins)
        {
            continue;
        }
        if (counts[b] < 255)
        {
            counts[b]++;
        }
        if (a >= kBoundaryMin && a <= kBoundaryMax)
        {
            boundary[b] = true;
        }
        passage.obstaclePoints++;
    }

    if (passage.obstaclePoints < cfg::kObstacleMinPoints)
    {
        return passage;
    }

    // 境目に横いっぱいの点の列があれば壁
    int boundaryBins = 0;
    for (int b = 0; b < kBins; b++)
    {
        boundaryBins += boundary[b] ? 1 : 0;
    }
    if (boundaryBins * 10 >= kBins * 7)
    {
        passage.kind = Passage::Kind::Wall;
        return passage;
    }

    // ノイズ（1 点だけ）を除いて、障害物のある幅を太らせる
    bool occupied[kBins] = {};
    const int inflate = static_cast<int>(cfg::kObstacleInflateMm / kBinMm + 0.5f);
    for (int b = 0; b < kBins; b++)
    {
        int near = 0;
        for (int k = b - 1; k <= b + 1; k++)
        {
            if (k >= 0 && k < kBins)
            {
                near += counts[k];
            }
        }
        if (counts[b] > 0 && near >= 2)
        {
            for (int k = b - inflate; k <= b + inflate; k++)
            {
                if (k >= 0 && k < kBins)
                {
                    occupied[k] = true;
                }
            }
        }
    }

    // 中心線から近い順に、機体が入れる位置を探す
    const float need = cfg::kRobotHalfWidthMm + cfg::kObstacleSideMarginMm;
    const int maxStep = static_cast<int>(cfg::kMaxLateralShiftMm / kBinMm);
    for (int step = 0; step <= maxStep; step++)
    {
        for (int sign = 1; sign >= -1; sign -= 2)
        {
            if (step == 0 && sign < 0)
            {
                continue;
            }
            const float lateral = sign * step * kBinMm;
            if (geom::absf(lateral) + need > kInterior + 1e-3f)
            {
                continue;
            }
            const int lo = static_cast<int>(floorf((lateral - need + kInterior) / kBinMm));
            const int hi = static_cast<int>(ceilf((lateral + need + kInterior) / kBinMm));
            bool free = true;
            for (int b = lo < 0 ? 0 : lo; b < kBins && b < hi; b++)
            {
                if (occupied[b])
                {
                    free = false;
                    break;
                }
            }
            if (free)
            {
                passage.kind = step == 0 ? Passage::Kind::Clear : Passage::Kind::Shift;
                passage.lateralMm = lateral;
                return passage;
            }
        }
    }
    passage.kind = Passage::Kind::Blocked;
    return passage;
}

int countPointsWithin(const Scan &scan, const Vec2 &center, float radius)
{
    const float r2 = radius * radius;
    int count = 0;
    for (int i = 0; i < scan.size(); i++)
    {
        const float dx = scan[i].x - center.x;
        const float dy = scan[i].y - center.y;
        if (dx * dx + dy * dy < r2)
        {
            count++;
        }
    }
    return count;
}

float rayDistance(const Scan &scan, const Vec2 &from, const Vec2 &dir, float halfWidth, float maxDistance)
{
    // ノイズ 1 点で決めないよう、2 番目に近い点を使う
    float first = -1.0f;
    float second = -1.0f;
    for (int i = 0; i < scan.size(); i++)
    {
        const Vec2 d = Vec2(scan[i].x, scan[i].y) - from;
        const float a = geom::dot(d, dir);
        if (a <= 0.0f || a > maxDistance)
        {
            continue;
        }
        const float lateral = geom::absf(d.x * dir.y - d.y * dir.x);
        if (lateral > halfWidth)
        {
            continue;
        }
        if (first < 0.0f || a < first)
        {
            second = first;
            first = a;
        }
        else if (second < 0.0f || a < second)
        {
            second = a;
        }
    }
    return second >= 0.0f ? second : first;
}

// ---- 被災者のいる壁 -------------------------------------------------------

WallSlot wallSlotAt(const Vec2 &viewer, const Vec2 &hit)
{
    WallSlot slot;
    const float lineX = cfg::kTileMm * roundf((hit.x - cfg::kHalfTileMm) / cfg::kTileMm) + cfg::kHalfTileMm;
    const float lineY = cfg::kTileMm * roundf((hit.y - cfg::kHalfTileMm) / cfg::kTileMm) + cfg::kHalfTileMm;
    const float distX = geom::absf(hit.x - lineX);
    const float distY = geom::absf(hit.y - lineY);
    constexpr float kMaxDistance = 40.0f;
    if (distX > kMaxDistance && distY > kMaxDistance)
    {
        return slot;
    }

    slot.valid = true;
    if (distX <= distY)
    {
        const bool west = viewer.x < lineX; // 見ている人が線の西側
        slot.side = west ? rcj_maze::EAST : rcj_maze::WEST;
        slot.x = geom::tileIndex(west ? lineX - cfg::kHalfTileMm : lineX + cfg::kHalfTileMm);
        slot.y = geom::tileIndex(hit.y);
    }
    else
    {
        const bool south = viewer.y < lineY;
        slot.side = south ? rcj_maze::NORTH : rcj_maze::SOUTH;
        slot.y = geom::tileIndex(south ? lineY - cfg::kHalfTileMm : lineY + cfg::kHalfTileMm);
        slot.x = geom::tileIndex(hit.x);
    }
    return slot;
}

} // namespace scan
