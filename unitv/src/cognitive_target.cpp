#include "cognitive_target.hpp"

#include "camera.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>

namespace ct
{
namespace
{
constexpr bool kDebug = true;

// ---------------- チューニング用パラメータ ----------------
constexpr int kNumRays = 16;      // 外周検出のレイ本数
constexpr int kWallRun = 4;       // 壁の画素がこの px 数連続したら外周とみなす
constexpr float kSatFg = 0.28f;   // 壁で正規化した彩度がこれ以上 -> 色つき（=ターゲット）
constexpr float kVFgLo = 0.40f;   // 壁に対する明るさ比がこれ未満 -> 黒（=ターゲット）
constexpr double kFitRms = 0.10;  // 円フィット残差(RMS) / R の上限
constexpr double kRMin = 12;      // 許容する外半径[px]
constexpr double kRMax = 105;
constexpr int kNumAngles = 12;    // 各リングで何方向サンプルするか
constexpr float kAgree = 0.6f;    // リング内で同じ色が占める割合の下限
constexpr float kVBlack = 0.38f;  // 壁に対する明るさ比がこれ未満 -> 黒
constexpr float kSColor = 0.28f;  // 彩度がこれ未満（かつ黒でない）-> 判定不能
// 色相の境界[deg]: 赤 | 黄 | 緑 | 青 | 赤
constexpr float kHueRY = 28.0f;
constexpr float kHueYG = 80.0f;
constexpr float kHueGB = 170.0f;
constexpr float kHueBR = 290.0f;

constexpr float kPi = 3.14159265358979f;

// 色: 黒/赤/黄/緑/青 と、その値
enum Color : int
{
    kBlack,
    kRed,
    kYellow,
    kGreen,
    kBlue,
    kNumColors,
    kUnknown = -1,
};
constexpr int kColorValue[kNumColors] = {-2, -1, 0, 1, 2};
constexpr char kColorChar[kNumColors] = {'k', 'r', 'y', 'g', 'b'};

struct Rgb
{
    float r, g, b;
};

struct Point
{
    double x, y;
};

struct Circle
{
    double cx, cy, r, rms;
};

void log(const char *format, ...) __attribute__((format(printf, 1, 2)));
void log(const char *format, ...)
{
    if (!kDebug)
    {
        return;
    }
    char text[160];
    va_list args;
    va_start(args, format);
    vsnprintf(text, sizeof(text), format, args);
    va_end(args);
    printf("[ct] %s\n", text);
}

// 小数1桁の文字列（printf の %f に頼らない）
const char *fixed1(char *buf, size_t length, double v)
{
    const long tenths = ::lround(v * 10.0);
    snprintf(buf, length, "%s%ld.%ld", tenths < 0 ? "-" : "", ::labs(tenths) / 10, ::labs(tenths) % 10);
    return buf;
}

// ---------------- 画素アクセス ----------------
// inv は壁色の逆数 (白で正規化するため)
struct Context
{
    const Camera &img;
    int w;
    int h;
    float inv[3];
};

void wallRef(const Camera &img, int w, int h, float ref[3])
{
    // 画面を8x8でサンプルし、明るい上位1/4の平均を「壁の色」とする
    std::array<std::array<int, 4>, 64> pts;
    int n = 0;
    for (int iy = 0; iy < 8; ++iy)
    {
        for (int ix = 0; ix < 8; ++ix)
        {
            int r, g, b;
            img.getPixel(static_cast<int>((ix + 0.5f) * w / 8), static_cast<int>((iy + 0.5f) * h / 8), r, g, b);
            pts[n++] = {r + g + b, r, g, b};
        }
    }
    std::sort(pts.begin(), pts.end());
    float sum[3] = {0, 0, 0};
    for (int i = 64 - 16; i < 64; ++i)
    {
        sum[0] += pts[i][1];
        sum[1] += pts[i][2];
        sum[2] += pts[i][3];
    }
    for (int c = 0; c < 3; ++c)
    {
        ref[c] = std::max(sum[c] / 16, 1.0f);
    }
}

bool get1(const Context &ctx, int x, int y, Rgb &out)
{
    if (x < 0 || y < 0 || x >= ctx.w || y >= ctx.h)
    {
        return false;
    }
    int r, g, b;
    ctx.img.getPixel(x, y, r, g, b);
    out.r = std::min(r * ctx.inv[0], 1.3f);
    out.g = std::min(g * ctx.inv[1], 1.3f);
    out.b = std::min(b * ctx.inv[2], 1.3f);
    return true;
}

bool get5(const Context &ctx, int x, int y, Rgb &out)
{
    // 十字5点平均
    if (x < 1 || y < 1 || x >= ctx.w - 1 || y >= ctx.h - 1)
    {
        return false;
    }
    static const int kOffsets[5][2] = {{0, 0}, {1, 0}, {-1, 0}, {0, 1}, {0, -1}};
    int sr = 0, sg = 0, sb = 0;
    for (const auto &o : kOffsets)
    {
        int r, g, b;
        ctx.img.getPixel(x + o[0], y + o[1], r, g, b);
        sr += r;
        sg += g;
        sb += b;
    }
    out.r = std::min(sr * ctx.inv[0] / 5, 1.3f);
    out.g = std::min(sg * ctx.inv[1] / 5, 1.3f);
    out.b = std::min(sb * ctx.inv[2] / 5, 1.3f);
    return true;
}

// ---------------- 色分類 ----------------

bool isForeground(const Rgb &c)
{
    // 壁(白)以外 = ターゲットの画素
    const float v = std::max({c.r, c.g, c.b});
    if (v < kVFgLo)
    {
        return true;
    }
    return (v - std::min({c.r, c.g, c.b})) / v > kSatFg;
}

// Python の % と同じく、結果が常に 0 以上になる剰余
float floorMod(float a, float m)
{
    return a - m * std::floor(a / m);
}

int classify(const Rgb &c)
{
    const float v = std::max({c.r, c.g, c.b});
    if (v < kVBlack)
    {
        return kBlack;
    }
    const float d = v - std::min({c.r, c.g, c.b});
    if (d / v < kSColor)
    {
        return kUnknown;
    }
    float h;
    if (v == c.r)
    {
        h = 60.0f * floorMod((c.g - c.b) / d, 6.0f);
    }
    else if (v == c.g)
    {
        h = 60.0f * ((c.b - c.r) / d + 2.0f);
    }
    else
    {
        h = 60.0f * ((c.r - c.g) / d + 4.0f);
    }
    if (h < kHueRY || h >= kHueBR)
    {
        return kRed;
    }
    if (h < kHueYG)
    {
        return kYellow;
    }
    if (h < kHueGB)
    {
        return kGreen;
    }
    return kBlue;
}

// ---------------- 円フィット ----------------

double det3(double a, double b, double c, double d, double e, double f, double g, double h, double i)
{
    return a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g);
}

bool fitCircle(const Point *pts, int n, Circle &out)
{
    // 代数的円フィット (Kasa法): x^2+y^2 = A x + B y + C
    double sx = 0, sy = 0, sxx = 0, syy = 0, sxy = 0, sz = 0, szx = 0, szy = 0;
    for (int i = 0; i < n; ++i)
    {
        const double x = pts[i].x;
        const double y = pts[i].y;
        const double z = x * x + y * y;
        sx += x;
        sy += y;
        sxx += x * x;
        syy += y * y;
        sxy += x * y;
        sz += z;
        szx += z * x;
        szy += z * y;
    }
    const double d = det3(sxx, sxy, sx, sxy, syy, sy, sx, sy, n);
    if (std::fabs(d) < 1e-6)
    {
        return false;
    }
    const double a = det3(szx, sxy, sx, szy, syy, sy, sz, sy, n) / d;
    const double b = det3(sxx, szx, sx, sxy, szy, sy, sx, sz, n) / d;
    const double c = det3(sxx, sxy, szx, sxy, syy, szy, sx, sy, sz) / d;
    const double cx = a / 2;
    const double cy = b / 2;
    const double r2 = c + cx * cx + cy * cy;
    if (r2 <= 0)
    {
        return false;
    }
    out.cx = cx;
    out.cy = cy;
    out.r = std::sqrt(r2);
    return true;
}

double residual(const Point &p, const Circle &c)
{
    return std::fabs(std::sqrt((p.x - c.cx) * (p.x - c.cx) + (p.y - c.cy) * (p.y - c.cy)) - c.r);
}

bool fitRobust(const Point *input, int count, Circle &out)
{
    // 外れ点（壁のシミ・影など）を落としながら2回フィット
    Point pts[kNumRays];
    int n = count;
    std::copy(input, input + count, pts);

    Circle f;
    if (!fitCircle(pts, n, f))
    {
        return false;
    }
    for (int iter = 0; iter < 2; ++iter)
    {
        double res[kNumRays];
        double sorted[kNumRays];
        for (int i = 0; i < n; ++i)
        {
            res[i] = residual(pts[i], f);
            sorted[i] = res[i];
        }
        std::sort(sorted, sorted + n);
        const double median = sorted[n / 2];
        const double threshold = std::max(1.5, 2.5 * median);

        Point keep[kNumRays];
        int kept = 0;
        for (int i = 0; i < n; ++i)
        {
            if (res[i] <= threshold)
            {
                keep[kept++] = pts[i];
            }
        }
        if (kept < 6 || kept == n)
        {
            break;
        }
        Circle f2;
        if (!fitCircle(keep, kept, f2))
        {
            break;
        }
        std::copy(keep, keep + kept, pts);
        n = kept;
        f = f2;
    }
    double sumSq = 0;
    for (int i = 0; i < n; ++i)
    {
        const double e = residual(pts[i], f);
        sumSq += e * e;
    }
    f.rms = std::sqrt(sumSq / n);
    out = f;
    return true;
}

// ---------------- 外周検出 ----------------

bool findStart(const Context &ctx, float cx0, float cy0, int &sx, int &sy)
{
    // 色つき画素（=ターゲット内部）をひとつ見つける。まず中心、次に周囲を探す
    static const int kRadii[] = {0, 5, 10, 15};
    for (const int rad : kRadii)
    {
        const int n = rad == 0 ? 1 : 8;
        for (int i = 0; i < n; ++i)
        {
            const float a = 2 * kPi * i / n;
            const int x = static_cast<int>(cx0 + rad * std::cos(a) + 0.5f);
            const int y = static_cast<int>(cy0 + rad * std::sin(a) + 0.5f);
            Rgb c;
            if (get1(ctx, x, y, c) && isForeground(c))
            {
                sx = x;
                sy = y;
                return true;
            }
        }
    }
    return false;
}

// 開始点から外向きに進み、壁が kWallRun 画素続いたら「最後に色つきだった半径」を返す。分からなければ 0。
int castRay(const Context &ctx, int sx, int sy, float dx, float dy, int rmax)
{
    int last = 0;
    int run = 0;
    for (int r = 1; r <= rmax; ++r)
    {
        Rgb c;
        if (!get1(ctx, static_cast<int>(sx + dx * r + 0.5f), static_cast<int>(sy + dy * r + 0.5f), c))
        {
            return 0; // 画像端に到達 -> 不明
        }
        if (isForeground(c))
        {
            last = r;
            run = 0;
        }
        else
        {
            ++run;
            if (run >= kWallRun)
            {
                return last >= 3 ? last : 0;
            }
        }
    }
    return 0;
}

// ---------------- リング読み取り ----------------

bool readRings(const Context &ctx, double cx, double cy, double radius, int colors[5])
{
    for (int k = 0; k < 5; ++k) // k=0: 中心の円, k=4: 一番外のリング
    {
        const double r = (0.2 * k + 0.1) * radius;
        int counts[kNumColors] = {0, 0, 0, 0, 0};
        int n = 0;
        for (int i = 0; i < kNumAngles; ++i)
        {
            const double a = 2 * 3.14159265358979323846 * i / kNumAngles;
            Rgb c;
            if (!get5(ctx, static_cast<int>(cx + r * std::cos(a) + 0.5), static_cast<int>(cy + r * std::sin(a) + 0.5),
                      c))
            {
                continue;
            }
            ++n;
            const int cl = classify(c);
            if (cl != kUnknown)
            {
                ++counts[cl];
            }
        }
        int best = kUnknown;
        int bestCount = 0;
        for (int cl = 0; cl < kNumColors; ++cl)
        {
            if (counts[cl] > bestCount)
            {
                best = cl;
                bestCount = counts[cl];
            }
        }
        if (n == 0 || best == kUnknown || bestCount < kAgree * n)
        {
            log("ring %d unsure k=%d r=%d y=%d g=%d b=%d of %d", k, counts[kBlack], counts[kRed], counts[kYellow],
                counts[kGreen], counts[kBlue], n);
            return false;
        }
        colors[k] = best;
    }
    return true;
}
} // namespace

// ---------------- 公開API ----------------

int readOnce(const Camera &camera, const Rect *hint)
{
    const int w = Camera::kWidth;
    const int h = Camera::kHeight;
    float ref[3];
    wallRef(camera, w, h, ref);
    const Context ctx{camera, w, h, {1.0f / ref[0], 1.0f / ref[1], 1.0f / ref[2]}};

    const float cy0 = h / 2.0f;
    const float cx0 = hint != nullptr ? hint->x + hint->w / 2.0f : w / 2.0f;
    const int rmax = std::min(w, h) / 2 - 2;

    int sx, sy;
    if (!findStart(ctx, cx0, cy0, sx, sy))
    {
        log("NG: no colored area near center");
        return -1;
    }

    Point pts[kNumRays];
    int n = 0;
    for (int i = 0; i < kNumRays; ++i)
    {
        const float a = 2 * kPi * i / kNumRays;
        const float dx = std::cos(a);
        const float dy = std::sin(a);
        const int r = castRay(ctx, sx, sy, dx, dy, rmax);
        if (r != 0)
        {
            pts[n++] = {static_cast<double>(dx * r), static_cast<double>(dy * r)};
        }
    }
    if (n < 8)
    {
        log("NG: too few edge points %d", n);
        return -1;
    }

    Circle fit;
    if (!fitRobust(pts, n, fit))
    {
        log("NG: circle fit failed");
        return -1;
    }
    const double cx = sx + fit.cx;
    const double cy = sy + fit.cy;
    const double radius = fit.r;
    char rmsText[32];
    if (radius < kRMin || radius > kRMax || fit.rms > kFitRms * radius)
    {
        log("NG: not circle-like R=%d rms=%s", static_cast<int>(radius), fixed1(rmsText, sizeof(rmsText), fit.rms));
        return -1;
    }

    int colors[5];
    if (!readRings(ctx, cx, cy, radius, colors))
    {
        return -1;
    }
    int sum = 0;
    char text[6] = {};
    for (int k = 0; k < 5; ++k)
    {
        sum += kColorValue[colors[k]];
        text[k] = kColorChar[colors[k]];
    }
    log("rings(center->out) %s sum %d R %d ctr %d %d rms %s", text, sum, static_cast<int>(radius),
        static_cast<int>(cx), static_cast<int>(cy), fixed1(rmsText, sizeof(rmsText), fit.rms));
    if (sum >= 0 && sum <= 2)
    {
        return sum;
    }
    return -1; // 合計が0/1/2以外: 健康状態を表さないターゲット -> victimではない
}

int decide(Camera &camera, const Rect *hint, bool &cameraError, int nFrames, int minAgree)
{
    cameraError = false;
    int votes[3] = {0, 0, 0};
    for (int i = 0; i < nFrames; ++i)
    {
        if (!camera.snapshot())
        {
            cameraError = true;
            return -1;
        }
        const int v = readOnce(camera, hint);
        if (v >= 0)
        {
            ++votes[v];
            if (votes[v] >= minAgree)
            {
                return v;
            }
        }
        if (std::max({votes[0], votes[1], votes[2]}) + (nFrames - 1 - i) < minAgree)
        {
            break;
        }
    }
    log("decide: no consensus [%d, %d, %d]", votes[0], votes[1], votes[2]);
    return -1;
}

} // namespace ct
