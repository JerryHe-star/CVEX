// HALCON 20.11 2D Metrology 复刻，实现见 metrology.h 顶部说明。
#include "metrology.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <limits>
#include <random>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace hv {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 2.0 * kPi;

double clampDouble(double v, double lo, double hi)
{
    return std::max(lo, std::min(hi, v));
}

/// 归一化到 (-π, π]。
double wrapPi(double a)
{
    a = std::fmod(a + kPi, kTwoPi);
    if (a <= 0.0)
        a += kTwoPi;
    return a - kPi;
}

/// 近轴角度吸附：|cos| 或 |sin| 很小时，采样网格按精确轴向处理，
/// 走 makeProfile 的连续切片快速路径。只影响“采样网格”，不改变几何：
/// extractEdges 仍用真实 phi 把剖面坐标换算成像素坐标，所以对直线边缘
/// 没有角度/位置偏差（见 doc/MEASURE_SPEED.md §4.3）。
double snapProfilePhi(double phi)
{
    constexpr double kSnap = 0.005; // rad（约 0.29°）
    const double c = std::cos(phi);
    const double s = std::sin(phi);
    if (std::fabs(c) <= kSnap)
        return s >= 0.0 ? 0.5 * kPi : -0.5 * kPi;
    if (std::fabs(s) <= kSnap)
        return c >= 0.0 ? 0.0 : kPi;
    return phi;
}

/// 是否按轴向处理（含精确轴向）：此时 makeProfile 走连续切片快速路径，
/// 不需要（也不应该）建采样表。
bool isAxisLikePhi(double phi)
{
    constexpr double kSnap = 0.005;
    return std::fabs(std::cos(phi)) <= kSnap ||
           std::fabs(std::sin(phi)) <= kSnap;
}

struct Vec2
{
    double row = 0.0;
    double col = 0.0;
};

Vec2 operator+(const Vec2& a, const Vec2& b) { return {a.row + b.row, a.col + b.col}; }
Vec2 operator-(const Vec2& a, const Vec2& b) { return {a.row - b.row, a.col - b.col}; }
Vec2 operator*(const Vec2& a, double s) { return {a.row * s, a.col * s}; }
double dot(const Vec2& a, const Vec2& b) { return a.row * b.row + a.col * b.col; }
double norm(const Vec2& a) { return std::sqrt(dot(a, a)); }

/// HALCON phi 对应的 (row,col) 方向（从 column 轴起算、数学正方向）。
Vec2 directionFromPhi(double phi)
{
    return {-std::sin(phi), std::cos(phi)};
}

/// (col,row) 方向转 HALCON phi。
double phiFromDirection(const Vec2& d)
{
    return std::atan2(-d.row, d.col);
}

struct ProfileSample
{
    double s = 0.0;
    double value = 0.0;
};

enum class ImageAccess
{
    Byte,
    UInt2,
    Float,
    Other
};

double sampleImage(const Image& img, double row, double col,
                   MetrologyInterpolation interpolation)
{
    const int w = img.width();
    const int h = img.height();
    if (w <= 0 || h <= 0)
        return 0.0;
    // HALCON 的 measure 允许采样点落在图像外，越界按边缘像素处理。
    col = clampDouble(col, 0.0, double(w - 1));
    row = clampDouble(row, 0.0, double(h - 1));

    const int c0 = int(std::floor(col));
    const int r0 = int(std::floor(row));
    const int c1 = std::min(c0 + 1, w - 1);
    const int r1 = std::min(r0 + 1, h - 1);
    const double fx = col - c0;
    const double fy = row - r0;

    auto at = [&](int r, int c) -> double {
        if (img.type() == PixelType::Byte)
            return double(img.plane0().at<uint8_t>(r, c));
        if (img.type() == PixelType::UInt2)
            return double(img.plane0().at<uint16_t>(r, c));
        if (img.type() == PixelType::Float)
            return double(img.plane0().at<float>(r, c));
        return 0.0;
    };

    if (interpolation == MetrologyInterpolation::NearestNeighbor)
        return at(int(std::lround(row)), int(std::lround(col)));

    if (interpolation == MetrologyInterpolation::Bilinear)
    {
        const double v00 = at(r0, c0), v01 = at(r0, c1);
        const double v10 = at(r1, c0), v11 = at(r1, c1);
        return (v00 * (1 - fx) + v01 * fx) * (1 - fy) +
               (v10 * (1 - fx) + v11 * fx) * fy;
    }

    // Catmull-Rom / bicubic（a = -0.5）。
    auto cubic = [](double t) {
        t = std::fabs(t);
        const double a = -0.5;
        if (t <= 1.0)
            return (a + 2.0) * t * t * t - (a + 3.0) * t * t + 1.0;
        if (t < 2.0)
            return a * t * t * t - 5.0 * a * t * t + 8.0 * a * t - 4.0 * a;
        return 0.0;
    };
    double sum = 0.0;
    for (int j = -1; j <= 2; ++j)
    {
        const int rr = std::min(std::max(r0 + j, 0), h - 1);
        const double wy = cubic(j - fy);
        for (int i = -1; i <= 2; ++i)
        {
            const int cc = std::min(std::max(c0 + i, 0), w - 1);
            sum += wy * cubic(i - fx) * at(rr, cc);
        }
    }
    return sum;
}

/// 为任意角度 ROI 预计算双线性采样表（Byte 图、双线性、采样点全在图内）。
/// 每次采样只需 4 次无符号乘加；表在 measure 对象的第 2 次调用时懒构建。
std::shared_ptr<MeasureSamplingPlan> buildSamplingPlan(
    const MeasureObject& mo)
{
    if (mo.interpolation != MetrologyInterpolation::Bilinear)
        return nullptr;
    const int half1 = std::max(0, int(std::floor(mo.length1 + 1e-9)));
    const int half2 = std::max(0, int(std::floor(mo.length2 + 1e-9)));
    const size_t n1 = size_t(2 * half1 + 1);
    const size_t n2 = size_t(2 * half2 + 1);
    const size_t total = n1 * n2;
    if (total == 0 || total > 1000000)
        return nullptr; // 内存上限约 20 MB
    auto plan = std::make_shared<MeasureSamplingPlan>();
    plan->width = mo.width;
    plan->height = mo.height;
    plan->half1 = half1;
    plan->half2 = half2;
    plan->entries.resize(total);
    const double phi = snapProfilePhi(mo.phi);
    const Vec2 d = directionFromPhi(phi);
    const Vec2 nv{std::cos(phi), std::sin(phi)};
    const double cr = std::round(mo.row);
    const double cc = std::round(mo.column);
    const int iw = mo.width;
    const int ih = mo.height;
    size_t k = 0;
    for (int s = -half1; s <= half1; ++s)
    {
        const double rb = cr + d.row * double(s);
        const double cb = cc + d.col * double(s);
        for (int t = -half2; t <= half2; ++t)
        {
            const double rr = rb + nv.row * double(t);
            const double ccol = cb + nv.col * double(t);
            const int rf = int(std::floor(rr));
            const int cf = int(std::floor(ccol));
            if (rf < 0 || rf + 1 >= ih || cf < 0 || cf + 1 >= iw)
                return nullptr; // 有越界采样：退回通用路径
            const double fy = rr - double(rf);
            const double fx = ccol - double(cf);
            const int fxi = int(std::lround(clampDouble(fx, 0.0, 1.0) * 255.0));
            const int fyi = int(std::lround(clampDouble(fy, 0.0, 1.0) * 255.0));
            MeasurePlanEntry e;
            e.idx = rf * iw + cf;
            e.w00 = uint16_t((255 - fxi) * (255 - fyi));
            e.w01 = uint16_t(fxi * (255 - fyi));
            e.w10 = uint16_t((255 - fxi) * fyi);
            e.w11 = uint16_t(fxi * fyi);
            plan->entries[k++] = e;
        }
    }
    plan->valid = true;
    return plan;
}

/// 沿测量区域主轴生成 1D 灰度剖面：整数距离采样 + 垂直切片平均。
std::vector<ProfileSample> makeProfile(const Image& img,
                                       const MetrologyMeasureRegion& region,
                                       MetrologyInterpolation interpolation,
                                       const MeasureSamplingPlan* plan = nullptr)
{
    if (plan && plan->valid && interpolation == MetrologyInterpolation::Bilinear &&
        img.type() == PixelType::Byte && img.width() == plan->width &&
        img.height() == plan->height)
    {
        const uint8_t* data = img.plane0().ptr<uint8_t>(0);
        const int iw = plan->width;
        const int n1 = 2 * plan->half1 + 1;
        const int n2 = 2 * plan->half2 + 1;
        std::vector<ProfileSample> out;
        out.resize(size_t(n1));
        const double inv = 1.0 / (65025.0 * double(n2));
        for (int s = 0; s < n1; ++s)
        {
            const MeasurePlanEntry* e =
                plan->entries.data() + size_t(s) * size_t(n2);
            int64_t sum = 0;
            for (int t = 0; t < n2; ++t)
            {
                const uint8_t* p = data + e[t].idx;
                sum += int64_t(p[0]) * e[t].w00 + int64_t(p[1]) * e[t].w01 +
                       int64_t(p[iw]) * e[t].w10 +
                       int64_t(p[iw + 1]) * e[t].w11;
            }
            ProfileSample ps;
            ps.s = double(s - plan->half1);
            ps.value = double(sum) * inv;
            out[size_t(s)] = ps;
        }
        return out;
    }

    std::vector<ProfileSample> out;
    const double phiSample = snapProfilePhi(region.phi);
    const Vec2 d = directionFromPhi(phiSample);
    const Vec2 n{std::cos(phiSample), std::sin(phiSample)};

    const int half1 = std::max(0, int(std::floor(region.length1 + 1e-9)));
    const int half2 = std::max(0, int(std::floor(region.length2 + 1e-9)));
    // HALCON 的 measure 对象把矩形中心取整到像素网格（探针验证：
    // gen_measure_rectangle2 的中心坐标会被舍入），这里复刻该行为。
    const double centerRow = std::round(region.row);
    const double centerCol = std::round(region.column);

    // Byte 图是默认路径：直接用像素指针做双线性/最近邻，避免每个采样点
    // 的类型分支与 Mat::at 开销。其它类型/插值仍走通用 sampleImage。
    const bool fastByte = img.type() == PixelType::Byte;
    const uint8_t* data = fastByte ? img.plane0().ptr<uint8_t>(0) : nullptr;
    const int iw = img.width();
    const int ih = img.height();
    auto fastSample = [&](double row, double col) -> double {
        col = clampDouble(col, 0.0, double(iw - 1));
        row = clampDouble(row, 0.0, double(ih - 1));
        if (interpolation == MetrologyInterpolation::NearestNeighbor)
        {
            const int c = int(std::lround(col));
            const int r = int(std::lround(row));
            return double(data[size_t(r) * size_t(iw) + size_t(c)]);
        }
        const int c0 = int(std::floor(col));
        const int r0 = int(std::floor(row));
        const int c1 = std::min(c0 + 1, iw - 1);
        const int r1 = std::min(r0 + 1, ih - 1);
        const double fx = col - c0;
        const double fy = row - r0;
        const double v00 = data[size_t(r0) * size_t(iw) + size_t(c0)];
        const double v01 = data[size_t(r0) * size_t(iw) + size_t(c1)];
        const double v10 = data[size_t(r1) * size_t(iw) + size_t(c0)];
        const double v11 = data[size_t(r1) * size_t(iw) + size_t(c1)];
        return (v00 * (1 - fx) + v01 * fx) * (1 - fy) +
               (v10 * (1 - fx) + v11 * fx) * fy;
    };

    // 轴对齐快速路径（phi = k*pi/2）：采样点正好落在像素中心，插值退化为
    // 直接取像素值；用整数指针步进代替每点的坐标/插值计算（约 5-10 倍）。
    const double kAxisEps = 1e-9;
    const bool vertical =
        std::fabs(d.col) < kAxisEps && std::fabs(std::fabs(d.row) - 1.0) < kAxisEps;
    const bool horizontal =
        std::fabs(d.row) < kAxisEps && std::fabs(std::fabs(d.col) - 1.0) < kAxisEps;
    if (fastByte && (vertical || horizontal))
    {
        const int cR = int(std::lround(centerRow));
        const int cC = int(std::lround(centerCol));
        const int dirR = vertical ? (d.row > 0.0 ? 1 : -1) : 0;
        const int dirC = horizontal ? (d.col > 0.0 ? 1 : -1) : 0;
        const int sliceR = vertical ? 0 : (n.row > 0.0 ? 1 : -1);
        const int sliceC = vertical ? (n.col > 0.0 ? 1 : -1) : 0;
        out.reserve(size_t(2 * half1 + 1));
        if (vertical)
        {
            // 切片沿列方向：列索引只与 t 有关，先算好一次。
            std::vector<int> cols(size_t(2 * half2 + 1));
            for (int t = -half2; t <= half2; ++t)
            {
                int cc = cC + sliceC * t;
                cols[size_t(t + half2)] = std::min(std::max(cc, 0), iw - 1);
            }
            const bool colsInside = (cC - half2 >= 0) && (cC + half2 < iw);
            const int sliceLen = 2 * half2 + 1;
            for (int s = -half1; s <= half1; ++s)
            {
                const int rr =
                    std::min(std::max(cR + dirR * s, 0), ih - 1);
                const uint8_t* rp = data + size_t(rr) * size_t(iw);
                int sum = 0;
                if (colsInside && half2 > 0)
                {
                    const uint8_t* q = rp + (cC - half2);
                    for (int k = 0; k < sliceLen; ++k)
                        sum += int(q[k]);
                }
                else
                {
                    for (const int cc : cols)
                        sum += int(rp[cc]);
                }
                ProfileSample ps;
                ps.s = double(s);
                ps.value = sliceLen > 0 ? double(sum) / double(sliceLen) : 0.0;
                out.push_back(ps);
            }
        }
        else
        {
            // 切片沿行方向：每个 t 的行指针只算一次。
            std::vector<const uint8_t*> rows(size_t(2 * half2 + 1));
            for (int t = -half2; t <= half2; ++t)
            {
                const int rr = std::min(std::max(cR + sliceR * t, 0), ih - 1);
                rows[size_t(t + half2)] = data + size_t(rr) * size_t(iw);
            }
            for (int s = -half1; s <= half1; ++s)
            {
                const int cc = std::min(std::max(cC + dirC * s, 0), iw - 1);
                int sum = 0;
                for (const uint8_t* rp : rows)
                    sum += int(rp[cc]);
                ProfileSample ps;
                ps.s = double(s);
                ps.value = !rows.empty()
                               ? double(sum) / double(rows.size())
                               : 0.0;
                out.push_back(ps);
            }
        }
        return out;
    }

    out.reserve(size_t(2 * half1 + 1));
    for (int s = -half1; s <= half1; ++s)
    {
        double sum = 0.0;
        int count = 0;
        for (int t = -half2; t <= half2; ++t)
        {
            const double col = centerCol + d.col * s + n.col * t;
            const double row = centerRow + d.row * s + n.row * t;
            sum += fastByte && interpolation != MetrologyInterpolation::Bicubic
                       ? fastSample(row, col)
                       : sampleImage(img, row, col, interpolation);
            ++count;
        }
        ProfileSample ps;
        ps.s = double(s);
        ps.value = count > 0 ? sum / count : 0.0;
        out.push_back(ps);
    }
    return out;
}

std::vector<double> gaussDerivative(double sigma)
{
    const int radius = std::max(1, int(std::ceil(4.0 * sigma)));
    std::vector<double> k(size_t(2 * radius + 1));
    const double s2 = sigma * sigma;
    for (int i = -radius; i <= radius; ++i)
        k[size_t(i + radius)] = -double(i) / s2 * std::exp(-double(i * i) / (2.0 * s2));
    return k;
}

std::vector<MetrologyEdge> extractEdges(
    const Image& img, const MetrologyMeasureRegion& region,
    const MetrologyObjectParams& params,
    const MeasureSamplingPlan* plan = nullptr)
{
    const std::vector<ProfileSample> prof =
        makeProfile(img, region, params.interpolation, plan);
    if (prof.size() < 3)
        return {};

    const std::vector<double> kernel = gaussDerivative(params.measureSigma);
    const int radius = int(kernel.size() / 2);
    const int n = int(prof.size());

    // 边界复制到 padded 缓冲区，卷积内层不再做下标钳制。
    std::vector<double> padded(size_t(n + 2 * radius), 0.0);
    for (int i = 0; i < n; ++i)
        padded[size_t(i + radius)] = prof[size_t(i)].value;
    for (int k = 1; k <= radius; ++k)
    {
        padded[size_t(radius - k)] = prof.front().value;
        padded[size_t(radius + n - 1 + k)] = prof.back().value;
    }

    std::vector<double> response(size_t(n), 0.0);
    for (int i = 0; i < n; ++i)
    {
        const double* p = padded.data() + size_t(i);
        double sum = 0.0;
        for (int k = 0; k <= 2 * radius; ++k)
            sum += kernel[size_t(k)] * p[size_t(k)];
        response[size_t(i)] = sum;
    }

    std::vector<MetrologyEdge> edges;
    const Vec2 d = directionFromPhi(region.phi);
    for (int i = 1; i + 1 < n; ++i)
    {
        const double a = response[size_t(i - 1)];
        const double b = response[size_t(i)];
        const double c = response[size_t(i + 1)];
        if (std::fabs(b) < params.measureThreshold)
            continue;
        if (!(std::fabs(b) >= std::fabs(a) && std::fabs(b) > std::fabs(c)))
            continue;
        // 卷积核方向与 HALCON 的 amplitude 符号相反：HALCON 规定 positive =
        // 沿主轴方向由暗到亮（探针验证），这里统一取 -b。位置/阈值只看 |b|。
        const double amp = -b;
        if (params.transition == MetrologyTransition::Positive && amp <= 0.0)
            continue;
        if (params.transition == MetrologyTransition::Negative && amp >= 0.0)
            continue;

        const double den = a - 2.0 * b + c;
        const double off = std::fabs(den) > 1e-15 ? 0.5 * (a - c) / den : 0.0;
        const double s = prof[size_t(i)].s + clampDouble(off, -0.5, 0.5);
        const double col = std::round(region.column) + d.col * s;
        const double row = std::round(region.row) + d.row * s;
        edges.push_back({row, col, amp});
    }

    if (params.select == MetrologySelect::First && !edges.empty())
        edges.resize(1);
    else if (params.select == MetrologySelect::Last && !edges.empty())
        edges.erase(edges.begin(), edges.end() - 1);
    return edges;
}

// ---------------------------------------------------------------- 几何/拟合

struct Point2
{
    double row = 0.0;
    double col = 0.0;
};

Point2 edgePoint(const MetrologyEdge& e) { return {e.row, e.column}; }

/// 总体最小二乘直线拟合：返回单位法向 (nr,nc) 与 offset d。
void fitLineTls(const std::vector<Point2>& pts, double& nr, double& nc, double& d)
{
    if (pts.empty())
    {
        nr = 0.0;
        nc = 1.0;
        d = 0.0;
        return;
    }
    double mr = 0.0, mc = 0.0;
    for (const Point2& p : pts)
    {
        mr += p.row;
        mc += p.col;
    }
    mr /= double(pts.size());
    mc /= double(pts.size());

    double srr = 0.0, src = 0.0, scc = 0.0;
    for (const Point2& p : pts)
    {
        const double dr = p.row - mr;
        const double dc = p.col - mc;
        srr += dr * dr;
        src += dr * dc;
        scc += dc * dc;
    }
    // 主方向 = 协方差矩阵最大特征值对应的特征向量。
    const double theta = 0.5 * std::atan2(2.0 * src, srr - scc);
    const double tr = std::cos(theta), tc = std::sin(theta);
    // 法向垂直于主方向。
    nr = -tc;
    nc = tr;
    if (nr < 0.0 || (nr == 0.0 && nc < 0.0))
    {
        nr = -nr;
        nc = -nc;
    }
    d = nr * mr + nc * mc;
}

bool fitCircle(const std::vector<Point2>& pts, double& cr, double& cc, double& rad)
{
    if (pts.size() < 3)
        return false;
    // Kasa 代数初值。
    double sxx = 0, syy = 0, sxy = 0, sx = 0, sy = 0, sxz = 0, syz = 0, sz = 0;
    for (const Point2& p : pts)
    {
        const double x = p.col, y = p.row;
        const double z = x * x + y * y;
        sxx += x * x;
        syy += y * y;
        sxy += x * y;
        sx += x;
        sy += y;
        sxz += x * z;
        syz += y * z;
        sz += z;
    }
    const double m = double(pts.size());
    // 解 [sxx sxy sx; sxy syy sy; sx sy m] * [A;B;C] = [sxz; syz; sz]
    // x²+y² = A x + B y + C，圆心 (A/2,B/2)。
    double a[3][4] = {{sxx, sxy, sx, sxz}, {sxy, syy, sy, syz}, {sx, sy, m, sz}};
    for (int i = 0; i < 3; ++i)
    {
        int piv = i;
        for (int k = i + 1; k < 3; ++k)
            if (std::fabs(a[k][i]) > std::fabs(a[piv][i]))
                piv = k;
        if (std::fabs(a[piv][i]) < 1e-18)
            return false;
        if (piv != i)
            for (int k = 0; k < 4; ++k)
                std::swap(a[i][k], a[piv][k]);
        for (int k = i + 1; k < 3; ++k)
        {
            const double f = a[k][i] / a[i][i];
            for (int j = i; j < 4; ++j)
                a[k][j] -= f * a[i][j];
        }
    }
    double sol[3];
    for (int i = 2; i >= 0; --i)
    {
        double s = a[i][3];
        for (int j = i + 1; j < 3; ++j)
            s -= a[i][j] * sol[j];
        sol[i] = s / a[i][i];
    }
    const double A = sol[0], B = sol[1], C = sol[2];
    cr = B / 2.0;
    cc = A / 2.0;
    rad = std::sqrt(std::max(0.0, C + cr * cr + cc * cc));

    // 几何距离 Gauss-Newton。
    double c[3] = {cr, cc, rad};
    for (int it = 0; it < 30; ++it)
    {
        double jtj[3][3] = {}, jtr[3] = {};
        for (const Point2& p : pts)
        {
            const double dy = p.row - c[0];
            const double dx = p.col - c[1];
            const double dist = std::sqrt(dy * dy + dx * dx);
            const double ri = dist - c[2];
            if (dist < 1e-15)
                continue;
            const double j[3] = {-dy / dist, -dx / dist, -1.0};
            for (int u = 0; u < 3; ++u)
            {
                jtr[u] -= j[u] * ri;
                for (int v = 0; v < 3; ++v)
                    jtj[u][v] += j[u] * j[v];
            }
        }
        // 3x3 求解。
        double a[3][4];
        for (int u = 0; u < 3; ++u)
        {
            for (int v = 0; v < 3; ++v)
                a[u][v] = jtj[u][v];
            a[u][3] = jtr[u];
        }
        bool ok = true;
        for (int i = 0; i < 3 && ok; ++i)
        {
            int piv = i;
            for (int k = i + 1; k < 3; ++k)
                if (std::fabs(a[k][i]) > std::fabs(a[piv][i]))
                    piv = k;
            if (std::fabs(a[piv][i]) < 1e-18)
            {
                ok = false;
                break;
            }
            if (piv != i)
                for (int k = 0; k < 4; ++k)
                    std::swap(a[i][k], a[piv][k]);
            for (int k = i + 1; k < 3; ++k)
            {
                const double f = a[k][i] / a[i][i];
                for (int j = i; j < 4; ++j)
                    a[k][j] -= f * a[i][j];
            }
        }
        if (!ok)
            break;
        double step[3];
        for (int i = 2; i >= 0; --i)
        {
            double s = a[i][3];
            for (int j = i + 1; j < 3; ++j)
                s -= a[i][j] * step[j];
            step[i] = s / a[i][i];
        }
        c[0] += step[0];
        c[1] += step[1];
        c[2] += step[2];
        if (std::fabs(step[0]) + std::fabs(step[1]) + std::fabs(step[2]) < 1e-13)
            break;
    }
    cr = c[0];
    cc = c[1];
    rad = c[2];
    return rad > 0.0;
}

/// 二次曲线 Ax²+Bxy+Cy²+Dx+Ey+F=0（F=-1 参数化）转椭圆参数。
bool conicToEllipse(double A, double B, double C, double D, double E, double F,
                    double& cr, double& cc, double& phi, double& ra, double& rb)
{
    const double den = B * B - 4.0 * A * C;
    if (den >= 0.0)
        return false;
    const double cx = (2.0 * C * D - B * E) / den; // column
    const double cy = (2.0 * A * E - B * D) / den; // row
    const double f0 = A * cx * cx + B * cx * cy + C * cy * cy + D * cx + E * cy + F;

    const double tr = A + C;
    const double diff = A - C;
    const double disc = std::sqrt(diff * diff + B * B);
    const double l1 = 0.5 * (tr + disc);
    const double l2 = 0.5 * (tr - disc);
    if (std::fabs(l1) < 1e-18 || std::fabs(l2) < 1e-18)
        return false;
    const double a2 = -f0 / l1;
    const double b2 = -f0 / l2;
    if (a2 <= 0.0 || b2 <= 0.0)
        return false;

    double lambda = l1;
    double axis1 = std::sqrt(a2);
    double axis2 = std::sqrt(b2);
    if (axis1 < axis2)
    {
        std::swap(axis1, axis2);
        lambda = l2;
    }
    ra = axis1;
    rb = axis2;

    // 特征向量（x=column, y=row）：(B/2, lambda-A)。
    double vc = B / 2.0;
    double vr = lambda - A;
    if (std::fabs(vc) + std::fabs(vr) < 1e-18)
    {
        vc = lambda - C;
        vr = B / 2.0;
    }
    phi = phiFromDirection(Vec2{vr, vc});
    cr = cy;
    cc = cx;
    return true;
}

bool fitEllipse(const std::vector<Point2>& pts, double& cr, double& cc,
                double& phi, double& ra, double& rb)
{
    if (pts.size() < 5)
        return false;
    // 线性最小二乘：x² + Bxy + Cy² + Dx + Ey + F = 0，取 F=-1。
    // 未知数 [A,B,C,D,E]，方程 A x²+Bxy+Cy²+Dx+Ey = 1。
    double m[5][6] = {};
    for (const Point2& p : pts)
    {
        const double x = p.col, y = p.row;
        const double rowv[5] = {x * x, x * y, y * y, x, y};
        for (int i = 0; i < 5; ++i)
        {
            for (int j = 0; j < 5; ++j)
                m[i][j] += rowv[i] * rowv[j];
            m[i][5] += rowv[i];
        }
    }
    for (int i = 0; i < 5; ++i)
    {
        int piv = i;
        for (int k = i + 1; k < 5; ++k)
            if (std::fabs(m[k][i]) > std::fabs(m[piv][i]))
                piv = k;
        if (std::fabs(m[piv][i]) < 1e-18)
            return false;
        if (piv != i)
            for (int k = 0; k < 6; ++k)
                std::swap(m[i][k], m[piv][k]);
        for (int k = i + 1; k < 5; ++k)
        {
            const double f = m[k][i] / m[i][i];
            for (int j = i; j < 6; ++j)
                m[k][j] -= f * m[i][j];
        }
    }
    double sol[5];
    for (int i = 4; i >= 0; --i)
    {
        double s = m[i][5];
        for (int j = i + 1; j < 5; ++j)
            s -= m[i][j] * sol[j];
        sol[i] = s / m[i][i];
    }
    return conicToEllipse(sol[0], sol[1], sol[2], sol[3], sol[4], -1.0, cr, cc,
                          phi, ra, rb);
}

/// 把点按初始矩形分配到 4 条边并拟合，返回精化后的矩形参数。
bool fitRectangle(const std::vector<Point2>& pts, double cr0, double cc0,
                  double phi0, double l10, double l20, double& cr, double& cc,
                  double& phi, double& l1, double& l2)
{
    if (pts.size() < 4)
        return false;
    const double cp = std::cos(phi0), sp = std::sin(phi0);
    // 边索引：0=+u, 1=+v, 2=-u, 3=-v。
    std::vector<Point2> sides[4];
    for (const Point2& p : pts)
    {
        const double dr = p.row - cr0;
        const double dc = p.col - cc0;
        const double u = dc * cp - dr * sp;
        const double v = dc * sp + dr * cp;
        const double du = std::fabs(u) - l10;
        const double dv = std::fabs(v) - l20;
        if (std::fabs(du) <= std::fabs(dv))
            sides[u > 0.0 ? 0 : 2].push_back(p);
        else
            sides[v > 0.0 ? 1 : 3].push_back(p);
    }
    if (pts.size() < 3)
        return false;

    const Vec2 uax{-sp, cp};
    const Vec2 vax{cp, sp};
    const Vec2 initialNormal[4] = {uax, vax, Vec2{-uax.row, -uax.col},
                                   Vec2{-vax.row, -vax.col}};
    const double initialHalf[4] = {l10, l20, l10, l20};
    double nr[4], nc[4], d[4];
    for (int k = 0; k < 4; ++k)
    {
        if (sides[k].size() >= 2)
            fitLineTls(sides[k], nr[k], nc[k], d[k]);
        else
        {
            nr[k] = initialNormal[k].row;
            nc[k] = initialNormal[k].col;
            d[k] = nr[k] * cr0 + nc[k] * cc0 + initialHalf[k];
        }
    }

    // 保证法向朝外。
    if (nr[0] * (-sp) + nc[0] * cp < 0.0)
    {
        nr[0] = -nr[0];
        nc[0] = -nc[0];
        d[0] = -d[0];
    }
    if (nr[2] * (sp) + nc[2] * (-cp) < 0.0)
    {
        nr[2] = -nr[2];
        nc[2] = -nc[2];
        d[2] = -d[2];
    }
    if (nr[1] * cp + nc[1] * sp < 0.0)
    {
        nr[1] = -nr[1];
        nc[1] = -nc[1];
        d[1] = -d[1];
    }
    if (nr[3] * (-cp) + nc[3] * (-sp) < 0.0)
    {
        nr[3] = -nr[3];
        nc[3] = -nc[3];
        d[3] = -d[3];
    }

    const double hu = (d[0] + d[2]) / 2.0;
    const double cu = (d[0] - d[2]) / 2.0;
    const double hv = (d[1] + d[3]) / 2.0;
    const double cv = (d[1] - d[3]) / 2.0;
    if (hu <= 0.0 || hv <= 0.0)
        return false;

    // 用 +u 边法向作为 phi；若与初值差 90° 以上则翻转。
    double phiNew = phiFromDirection(Vec2{nr[0], nc[0]});
    if (std::cos(phiNew - phi0) < 0.0)
        phiNew = wrapPi(phiNew + kPi);

    // 解 n0·p = cu, n1·p = cv 得中心。
    const double det = nr[0] * nc[1] - nc[0] * nr[1];
    if (std::fabs(det) < 1e-12)
        return false;
    const double x = (cu * nc[1] - cv * nc[0]) / det; // col
    const double y = (nr[0] * cv - nr[1] * cu) / det; // row
    cr = y;
    cc = x;
    phi = phiNew;
    l1 = hu;
    l2 = hv;
    return true;
}

double ellipseDistance(const Point2& p, double cr, double cc, double phi,
                       double ra, double rb)
{
    const double cp = std::cos(phi), sp = std::sin(phi);
    const double dr = p.row - cr;
    const double dc = p.col - cc;
    const double u = dc * cp - dr * sp;
    const double v = dc * sp + dr * cp;
    const double q = std::sqrt((u / ra) * (u / ra) + (v / rb) * (v / rb));
    return std::fabs(q - 1.0) * std::min(ra, rb);
}

double rectDistance(const Point2& p, double cr, double cc, double phi,
                    double l1, double l2)
{
    const double cp = std::cos(phi), sp = std::sin(phi);
    const double dr = p.row - cr;
    const double dc = p.col - cc;
    const double u = dc * cp - dr * sp;
    const double v = dc * sp + dr * cp;
    return std::fabs(std::max(std::fabs(u) - l1, std::fabs(v) - l2));
}

} // namespace

// ---------------------------------------------------------------- MetrologyObject

void MetrologyObject::validate() const
{
    const MetrologyObjectParams& p = params_;
    if (!(p.measureLength1 >= 1.0))
        throw std::invalid_argument("measure_length1 must be >= 1");
    if (!(p.measureLength2 >= 0.0))
        throw std::invalid_argument("measure_length2 must be >= 0");
    if (!(p.measureSigma >= 0.4 && p.measureSigma <= 100.0))
        throw std::invalid_argument("measure_sigma must be in [0.4, 100]");
    if (!(p.measureThreshold >= 1.0))
        throw std::invalid_argument("measure_threshold must be >= 1");
    if (p.numInstances < 1)
        throw std::invalid_argument("num_instances must be >= 1");

    const std::vector<double>& s = shapeParams_;
    switch (shape_)
    {
    case MetrologyShape::Circle:
        if (s.size() != 3)
            throw std::invalid_argument("circle needs [row, column, radius]");
        if (!(s[2] > 0.0))
            throw std::invalid_argument("circle radius must be > 0");
        if (!(p.measureLength1 < s[2]))
            throw std::invalid_argument("measure_length1 must be < radius");
        break;
    case MetrologyShape::Ellipse:
        if (s.size() != 5)
            throw std::invalid_argument(
                "ellipse needs [row, column, phi, radius1, radius2]");
        if (!(s[3] > 0.0) || !(s[4] > 0.0))
            throw std::invalid_argument("ellipse radii must be > 0");
        if (!(p.measureLength1 < s[3] && p.measureLength1 < s[4]))
            throw std::invalid_argument(
                "measure_length1 must be < both ellipse radii");
        break;
    case MetrologyShape::Line:
        if (s.size() != 4)
            throw std::invalid_argument(
                "line needs [row_begin, column_begin, row_end, column_end]");
        if (std::hypot(s[2] - s[0], s[3] - s[1]) < 1e-9)
            throw std::invalid_argument("line has zero length");
        break;
    case MetrologyShape::Rectangle2:
        if (s.size() != 5)
            throw std::invalid_argument(
                "rectangle2 needs [row, column, phi, length1, length2]");
        if (!(s[3] > 0.0) || !(s[4] > 0.0))
            throw std::invalid_argument("rectangle half lengths must be > 0");
        if (!(p.measureLength1 < s[3] && p.measureLength1 < s[4]))
            throw std::invalid_argument(
                "measure_length1 must be < both rectangle half lengths");
        break;
    }
}

int MetrologyObject::measureRegionCount() const
{
    if (!regions_.empty())
        return int(regions_.size());
    const MetrologyObjectParams& p = params_;
    if (shape_ == MetrologyShape::Circle)
    {
        const double r = shapeParams_[2];
        return p.numMeasures > 0
                   ? std::max(3, p.numMeasures)
                   : std::max(3, int(std::lround(kTwoPi * r / p.measureDistance)));
    }
    if (shape_ == MetrologyShape::Ellipse)
    {
        const double a = shapeParams_[3], b = shapeParams_[4];
        const double per = kPi * (3.0 * (a + b) -
                                  std::sqrt((3.0 * a + b) * (a + 3.0 * b)));
        return p.numMeasures > 0
                   ? std::max(5, p.numMeasures)
                   : std::max(5, int(std::lround(per / p.measureDistance)));
    }
    if (shape_ == MetrologyShape::Line)
    {
        const double len = std::hypot(shapeParams_[2] - shapeParams_[0],
                                      shapeParams_[3] - shapeParams_[1]);
        return p.numMeasures > 0
                   ? std::max(2, p.numMeasures)
                   : std::max(2, int(std::lround(
                                     (len - 2.0 * p.measureLength2) /
                                         p.measureDistance)) +
                                     1);
    }
    // rectangle2
    if (p.numMeasures <= 0)
    {
        const int nl = std::max(2, int(std::lround(
                                       2.0 * shapeParams_[3] / p.measureDistance)));
        const int ns = std::max(2, int(std::lround(
                                       2.0 * shapeParams_[4] / p.measureDistance)));
        return 2 * nl + 2 * ns;
    }
    return std::max(8, p.numMeasures);
}

void MetrologyObject::generateMeasureRegions(int imageWidth, int imageHeight)
{
    imageWidth_ = imageWidth;
    imageHeight_ = imageHeight;
    regions_.clear();
    const MetrologyObjectParams& p = params_;
    (void)imageWidth;
    (void)imageHeight;

    if (shape_ == MetrologyShape::Circle)
    {
        const double cr = shapeParams_[0], cc = shapeParams_[1], r = shapeParams_[2];
        int n = p.numMeasures > 0
                    ? std::max(3, p.numMeasures)
                    : std::max(3, int(std::lround(kTwoPi * r / p.measureDistance)));
        double start = p.startPhi;
        double extent = kTwoPi;
        if (p.hasStartPhi || p.hasEndPhi)
        {
            double end = p.endPhi;
            while (end <= start)
                end += kTwoPi;
            extent = end - start;
        }
        if (!p.pointOrderPositive)
            extent = -extent;
        if (!p.hasStartPhi && !p.hasEndPhi)
            start = 0.0;
        for (int i = 0; i < n; ++i)
        {
            const double th = start + extent * double(i) / double(n);
            MetrologyMeasureRegion rg;
            rg.column = cc + r * std::cos(th);
            rg.row = cr - r * std::sin(th);
            rg.phi = th;
            rg.length1 = p.measureLength1;
            rg.length2 = p.measureLength2;
            regions_.push_back(rg);
        }
        return;
    }

    if (shape_ == MetrologyShape::Ellipse)
    {
        const double cr = shapeParams_[0], cc = shapeParams_[1];
        const double phi0 = shapeParams_[2];
        const double a = shapeParams_[3], b = shapeParams_[4];
        const double cp = std::cos(phi0), sp = std::sin(phi0);
        const double per = kPi * (3.0 * (a + b) -
                                  std::sqrt((3.0 * a + b) * (a + 3.0 * b)));
        int n = p.numMeasures > 0
                    ? std::max(5, p.numMeasures)
                    : std::max(5, int(std::lround(per / p.measureDistance)));
        double start = p.startPhi;
        double extent = kTwoPi;
        if (p.hasStartPhi || p.hasEndPhi)
        {
            double end = p.endPhi;
            while (end <= start)
                end += kTwoPi;
            extent = end - start;
        }
        if (!p.hasStartPhi && !p.hasEndPhi)
            start = 0.0;
        for (int i = 0; i < n; ++i)
        {
            const double ang = start + extent * double(i) / double(n);
            const double t = p.pointOrderPositive ? -ang : ang;
            const double u = a * std::cos(t);
            const double v = b * std::sin(t);
            const double gu = u / (a * a);
            const double gv = v / (b * b);
            const Vec2 normal{-gu * sp + gv * cp, gu * cp + gv * sp};
            MetrologyMeasureRegion rg;
            rg.column = cc + u * cp + v * sp;
            rg.row = cr - u * sp + v * cp;
            rg.phi = phiFromDirection(normal);
            rg.length1 = p.measureLength1;
            rg.length2 = p.measureLength2;
            regions_.push_back(rg);
        }
        return;
    }

    if (shape_ == MetrologyShape::Line)
    {
        const double r0 = shapeParams_[0], c0 = shapeParams_[1];
        const double r1 = shapeParams_[2], c1 = shapeParams_[3];
        const double dr = r1 - r0, dc = c1 - c0;
        const double len = std::hypot(dr, dc);
        const double ur = dr / len, uc = dc / len;
        // 面向终点时的右侧法向（profile 方向：left -> right）。
        const Vec2 normal{-uc, ur};
        const double phi = phiFromDirection(normal);
        int n = p.numMeasures > 0
                    ? std::max(2, p.numMeasures)
                    : std::max(2, int(std::lround(
                                      (len - 2.0 * p.measureLength2) /
                                          p.measureDistance)) +
                                     1);
        const double inset = std::min(p.measureLength2, len * 0.5);
        const double span = len - 2.0 * inset;
        for (int i = 0; i < n; ++i)
        {
            const double t = n == 1 ? inset + span * 0.5
                                    : inset + span * double(i) / double(n - 1);
            MetrologyMeasureRegion rg;
            rg.row = r0 + ur * t;
            rg.column = c0 + uc * t;
            rg.phi = phi;
            rg.length1 = p.measureLength1;
            rg.length2 = p.measureLength2;
            regions_.push_back(rg);
        }
        return;
    }

    // rectangle2
    const double cr = shapeParams_[0], cc = shapeParams_[1];
    const double phi0 = shapeParams_[2];
    const double a = shapeParams_[3], b = shapeParams_[4];
    const double cp = std::cos(phi0), sp = std::sin(phi0);
    const Vec2 uax{-sp, cp}; // (row,col)
    const Vec2 vax{cp, sp};  // (row,col)

    int cLong = 0, cShort = 0, extra = 0;
    if (p.numMeasures <= 0)
    {
        cLong = std::max(2, int(std::lround(2.0 * a / p.measureDistance)));
        cShort = std::max(2, int(std::lround(2.0 * b / p.measureDistance)));
    }
    else
    {
        const int N = std::max(8, p.numMeasures);
        const int half = N / 2;
        cLong = int(std::ceil(double(half) * a / (a + b)));
        cLong = std::max(2, std::min(cLong, half - 2));
        cShort = half - cLong;
        if (cShort < 2)
        {
            cShort = 2;
            cLong = half - 2;
        }
        extra = N - 2 * (cLong + cShort);
    }

    const double margin = std::min(2.0 * p.measureLength2, 1e9);
    auto sidePositions = [](double half, double inset, int count) {
        std::vector<double> out;
        const double m = std::min(inset, half * 0.9);
        const double lo = -half + m;
        const double hi = half - m;
        if (count <= 1)
        {
            out.push_back((lo + hi) * 0.5);
            return out;
        }
        for (int i = 0; i < count; ++i)
            out.push_back(lo + (hi - lo) * double(i) / double(count - 1));
        return out;
    };

    // 顺序与 HALCON 一致：v=-b 的长边、u=-a 的短边、v=+b 的长边、u=+a 的短边。
    const int counts[4] = {cLong + extra, cShort, cLong, cShort};
    for (int side = 0; side < 4; ++side)
    {
        const int count = counts[side];
        const double half = (side == 0 || side == 2) ? a : b;
        const std::vector<double> ts =
            sidePositions(half, margin, count);
        Vec2 normal;
        double fixedCoord = 0.0;
        if (side == 0)
        {
            normal = Vec2{-vax.row, -vax.col};
            fixedCoord = -b;
        }
        else if (side == 1)
        {
            normal = Vec2{-uax.row, -uax.col};
            fixedCoord = -a;
        }
        else if (side == 2)
        {
            normal = vax;
            fixedCoord = b;
        }
        else
        {
            normal = uax;
            fixedCoord = a;
        }
        const double phi = phiFromDirection(normal);
        for (double t : ts)
        {
            MetrologyMeasureRegion rg;
            if (side == 0 || side == 2)
            {
                rg.row = cr + uax.row * t + vax.row * fixedCoord;
                rg.column = cc + uax.col * t + vax.col * fixedCoord;
            }
            else
            {
                rg.row = cr + vax.row * t + uax.row * fixedCoord;
                rg.column = cc + vax.col * t + uax.col * fixedCoord;
            }
            rg.phi = phi;
            rg.length1 = p.measureLength1;
            rg.length2 = p.measureLength2;
            regions_.push_back(rg);
        }
    }
}

std::vector<MetrologyEdge> MetrologyObject::measureEdges(const Image& image) const
{
    std::vector<MetrologyEdge> all;
    const bool debug = std::getenv("HV_METROLOGY_DEBUG") != nullptr;
    for (size_t ri = 0; ri < regions_.size(); ++ri)
    {
        const MetrologyMeasureRegion& rg = regions_[ri];
        const std::vector<MetrologyEdge> e = extractEdges(image, rg, params_);
        if (debug)
        {
            std::fprintf(stderr,
                         "region %zu c=(%.3f,%.3f) phi=%.4f l=(%.2f,%.2f) "
                         "edges=%zu\n",
                         ri, rg.row, rg.column, rg.phi, rg.length1,
                         rg.length2, e.size());
            for (const MetrologyEdge& q : e)
                std::fprintf(stderr, "  edge (%.4f,%.4f) amp=%.2f\n", q.row,
                             q.column, q.amplitude);
        }
        all.insert(all.end(), e.begin(), e.end());
    }
    return all;
}

void MetrologyObject::apply(const Image& image)
{
    results_.clear();
    if (image.empty())
        throw std::invalid_argument("apply_metrology_model: empty image");
    if (regions_.empty() || image.width() != imageWidth_ ||
        image.height() != imageHeight_)
        generateMeasureRegions(image.width(), image.height());

    Image converted;
    const Image* src = &image;
    if (image.type() != PixelType::Byte && image.type() != PixelType::UInt2 &&
        image.type() != PixelType::Float)
    {
        converted = image.convert(PixelType::Float);
        src = &converted;
    }

    const std::vector<MetrologyEdge> edges = measureEdges(*src);
    fit(edges);
}

void MetrologyObject::fit(const std::vector<MetrologyEdge>& allEdges)
{
    results_.clear();
    if (allEdges.empty())
        return;

    const int maxRegions = std::max(1, measureRegionCount());
    const int minPoints = shape_ == MetrologyShape::Line
                              ? 2
                              : (shape_ == MetrologyShape::Circle
                                     ? 3
                                     : (shape_ == MetrologyShape::Ellipse ? 5 : 4));

    // uniform 时正/负边缘分开拟合；其它 transition 已在提取时过滤。
    std::vector<std::vector<MetrologyEdge>> groups;
    if (params_.transition == MetrologyTransition::Uniform)
    {
        std::vector<MetrologyEdge> pos, neg;
        for (const MetrologyEdge& e : allEdges)
            (e.amplitude >= 0.0 ? pos : neg).push_back(e);
        if (!pos.empty())
            groups.push_back(pos);
        if (!neg.empty())
            groups.push_back(neg);
    }
    else
        groups.push_back(allEdges);

    const std::vector<double> initial = shapeParams_;
    for (const std::vector<MetrologyEdge>& group : groups)
    {
        std::vector<MetrologyEdge> pool = group;
        for (int inst = 0; inst < params_.numInstances && !pool.empty(); ++inst)
        {
            MetrologyResult result;
            std::vector<size_t> used;
            if (!fitOneInstance(pool, initial, minPoints, maxRegions, result,
                                used))
                break;
            for (const size_t i : used)
                result.usedEdges.push_back(pool[i]);
            result.score = std::min(
                1.0, double(result.usedEdges.size()) / double(maxRegions));
            if (result.score + 1e-12 < params_.minScore)
                break;
            results_.push_back(result);
            // 移除已用边缘（按索引降序）。
            std::sort(used.begin(), used.end(), std::greater<size_t>());
            for (const size_t i : used)
                if (i < pool.size())
                    pool.erase(pool.begin() + std::ptrdiff_t(i));
        }
    }
}

bool MetrologyObject::fitOneInstance(const std::vector<MetrologyEdge>& pool,
                                     const std::vector<double>& initial,
                                     int minPoints, int maxRegions,
                                     MetrologyResult& result,
                                     std::vector<size_t>& used) const
{
    if (int(pool.size()) < minPoints)
        return false;
    used.clear();

    // 先用全部点做一次确定性拟合；失败再走 RANSAC。
    std::vector<size_t> all(pool.size());
    for (size_t i = 0; i < pool.size(); ++i)
        all[i] = i;

    std::function<bool(const std::vector<size_t>&, bool, MetrologyResult&)>
        evaluate;
    evaluate = [&](const std::vector<size_t>& subset, bool refine,
                   MetrologyResult& out) -> bool {        if (int(subset.size()) < minPoints)
            return false;
        std::vector<Point2> pts;
        pts.reserve(subset.size());
        for (size_t i : subset)
            pts.push_back(edgePoint(pool[i]));

        std::array<double, 5> p{};
        int pc = 0;
        if (shape_ == MetrologyShape::Circle)
        {
            double cr, cc, r;
            if (!fitCircle(pts, cr, cc, r))
                return false;
            p = {cr, cc, r, 0.0, 0.0};
            pc = 3;
        }
        else if (shape_ == MetrologyShape::Ellipse)
        {
            double cr, cc, phi, ra, rb;
            if (!fitEllipse(pts, cr, cc, phi, ra, rb))
                return false;
            // 保证 phi 与初值同向（椭圆轴无向，翻转 π 即可）。
            if (std::cos(phi - initial[2]) < 0.0)
                phi = wrapPi(phi + kPi);
            p = {cr, cc, phi, ra, rb};
            pc = 5;
        }
        else if (shape_ == MetrologyShape::Line)
        {
            double nr, nc, d;
            fitLineTls(pts, nr, nc, d);
            // 方向保持初值 begin -> end。
            double dr = initial[2] - initial[0];
            double dc = initial[3] - initial[1];
            const double len = std::hypot(dr, dc);
            if (len < 1e-15)
                return false;
            dr /= len;
            dc /= len;
            // 法向 (nr,nc) 与方向垂直，取 (nc, -nr) 或 (-nc, nr)。
            double ur = nc, uc = -nr;
            if (ur * dr + uc * dc < 0.0)
            {
                ur = -ur;
                uc = -uc;
            }
            const double footR = nr * d;
            const double footC = nc * d;
            double tmin = std::numeric_limits<double>::infinity();
            double tmax = -tmin;
            for (const Point2& q : pts)
            {
                const double t = (q.row - footR) * ur + (q.col - footC) * uc;
                tmin = std::min(tmin, t);
                tmax = std::max(tmax, t);
            }
            const double r0 = footR + ur * tmin;
            const double c0 = footC + uc * tmin;
            const double r1 = footR + ur * tmax;
            const double c1 = footC + uc * tmax;
            p = {r0, c0, r1, c1, 0.0};
            pc = 4;
        }
        else
        {
            double cr, cc, phi, l1, l2;
            if (!fitRectangle(pts, initial[0], initial[1], initial[2],
                              initial[3], initial[4], cr, cc, phi, l1, l2))
                return false;
            p = {cr, cc, phi, l1, l2};
            pc = 5;
        }

        // 统计内点。
        std::vector<size_t> inliers;
        for (size_t i = 0; i < pool.size(); ++i)
        {
            const Point2 q = edgePoint(pool[i]);
            double dist = 0.0;
            if (shape_ == MetrologyShape::Circle)
                dist = std::fabs(std::hypot(q.row - p[0], q.col - p[1]) - p[2]);
            else if (shape_ == MetrologyShape::Ellipse)
                dist = ellipseDistance(q, p[0], p[1], p[2], p[3], p[4]);
            else if (shape_ == MetrologyShape::Line)
            {
                const double dr2 = p[2] - p[0], dc2 = p[3] - p[1];
                const double len2 = std::hypot(dr2, dc2);
                if (len2 > 0.0)
                    dist = std::fabs((q.row - p[0]) * dc2 / len2 -
                                     (q.col - p[1]) * dr2 / len2);
                else
                    dist = 1e9;
            }
            else
                dist = rectDistance(q, p[0], p[1], p[2], p[3], p[4]);
            if (dist <= params_.distanceThreshold)
                inliers.push_back(i);
        }

        const double score =
            double(inliers.size()) / double(std::max(1, maxRegions));
        if (score + 1e-12 < params_.minScore)
            return false;

        if (refine && inliers.size() > subset.size())
        {
            // 用内点再拟合一次（只做一轮，避免递归）。
            MetrologyResult refined;
            std::vector<size_t> refinedUsed;
            if (evaluate(inliers, false, refined))
            {
                out = refined;
                return true;
            }
        }

        out.valid = true;
        out.score = std::min(1.0, score);
        out.params = p;
        out.paramCount = pc;
        used = inliers;
        return true;
    };

    // 确定性全点拟合。
    if (evaluate(all, true, result))
        return true;

    // RANSAC。
    std::mt19937 rng(params_.randSeed ? params_.randSeed : 1u);
    const int maxIter = params_.maxNumIterations > 0
                            ? params_.maxNumIterations
                            : 400;
    for (int it = 0; it < maxIter; ++it)
    {
        std::vector<size_t> subset;
        if (shape_ == MetrologyShape::Rectangle2)
        {
            // 矩形需要覆盖四条边，随机取 8 个点通常足够。
            const int k = std::min<int>(8, int(pool.size()));
            std::vector<size_t> idx(pool.size());
            for (size_t i = 0; i < idx.size(); ++i)
                idx[i] = i;
            std::shuffle(idx.begin(), idx.end(), rng);
            subset.assign(idx.begin(), idx.begin() + k);
        }
        else
        {
            std::vector<size_t> idx(pool.size());
            for (size_t i = 0; i < idx.size(); ++i)
                idx[i] = i;
            std::shuffle(idx.begin(), idx.end(), rng);
            subset.assign(idx.begin(), idx.begin() + minPoints);
        }
        MetrologyResult candidate;
        if (evaluate(subset, true, candidate))
        {
            result = candidate;
            return true;
        }
    }
    return false;
}

std::vector<double> MetrologyObject::resultParams(int instance) const
{
    if (instance < 0 || instance >= int(results_.size()))
        throw std::out_of_range("metrology instance out of range");
    const MetrologyResult& r = results_[size_t(instance)];
    return std::vector<double>(r.params.begin(), r.params.begin() + r.paramCount);
}

namespace {

XldCont contourFromPoints(const std::vector<Point2>& pts, bool closed)
{
    XldCont c;
    c.reserve(pts.size());
    for (const Point2& p : pts)
        c.push_back(float(p.col), float(p.row));
    c.setClosed(closed);
    return c;
}

/// HALCON 的椭圆结果轮廓：先 64 等分参数 t，再按弦长 > resolution 递归细分。
std::vector<Point2> ellipseContourPoints(double cr, double cc, double phi,
                                         double a, double b, double resolution)
{
    const double cp = std::cos(phi), sp = std::sin(phi);
    auto point = [&](double t) {
        const double u = a * std::cos(t), v = b * std::sin(t);
        return Point2{cr - u * sp + v * cp, cc + u * cp + v * sp};
    };
    auto chord = [&](double t0, double t1) {
        const Point2 p0 = point(t0), p1 = point(t1);
        return std::hypot(p1.row - p0.row, p1.col - p0.col);
    };
    std::vector<Point2> pts;
    pts.push_back(point(0.0));
    std::function<void(double, double, int)> append =
        [&](double t0, double t1, int depth) {
            if (chord(t0, t1) <= resolution || depth >= 20)
            {
                pts.push_back(point(t1));
                return;
            }
            const double tm = 0.5 * (t0 + t1);
            append(t0, tm, depth + 1);
            append(tm, t1, depth + 1);
        };
    const int n0 = 64;
    for (int i = 0; i < n0; ++i)
        append(-kTwoPi * double(i) / double(n0),
               -kTwoPi * double(i + 1) / double(n0), 0);
    return pts;
}

} // namespace

std::vector<XldCont> MetrologyObject::resultContours(int instance,
                                                     double resolution) const
{
    if (instance < 0 || instance >= int(results_.size()))
        throw std::out_of_range("metrology instance out of range");
    if (!(resolution >= 1.192e-7))
        resolution = 1.192e-7;
    const MetrologyResult& r = results_[size_t(instance)];
    std::vector<Point2> pts;

    if (shape_ == MetrologyShape::Circle)
    {
        const double cr = r.params[0], cc = r.params[1], rad = r.params[2];
        int n = std::max(8, int(std::lround(kTwoPi * rad / resolution)));
        for (int i = 0; i <= n; ++i)
        {
            const double th = kTwoPi * double(i) / double(n);
            pts.push_back({cr - rad * std::sin(th), cc + rad * std::cos(th)});
        }
        return {contourFromPoints(pts, true)};
    }

    if (shape_ == MetrologyShape::Ellipse)
    {
        const double cr = r.params[0], cc = r.params[1], phi = r.params[2];
        const double a = r.params[3], b = r.params[4];
        pts = ellipseContourPoints(cr, cc, phi, a, b, resolution);
        return {contourFromPoints(pts, true)};
    }

    if (shape_ == MetrologyShape::Line)
    {
        const double r0 = r.params[0], c0 = r.params[1];
        const double r1 = r.params[2], c1 = r.params[3];
        const double len = std::hypot(r1 - r0, c1 - c0);
        int n = std::max(1, int(std::lround(len / resolution)));
        for (int i = 0; i <= n; ++i)
        {
            const double t = double(i) / double(n);
            pts.push_back({r0 + (r1 - r0) * t, c0 + (c1 - c0) * t});
        }
        return {contourFromPoints(pts, false)};
    }

    // rectangle2
    const double cr = r.params[0], cc = r.params[1], phi = r.params[2];
    const double a = r.params[3], b = r.params[4];
    const double cp = std::cos(phi), sp = std::sin(phi);
    const Vec2 uax{-sp, cp}, vax{cp, sp};
    auto corner = [&](double u, double v) {
        return Point2{cr + uax.row * u + vax.row * v, cc + uax.col * u + vax.col * v};
    };
    const Point2 c0 = corner(a, -b);
    const Point2 c1 = corner(-a, -b);
    const Point2 c2 = corner(-a, b);
    const Point2 c3 = corner(a, b);
    const Point2 corners[4] = {c0, c1, c2, c3};
    pts.push_back(c0);
    for (int side = 0; side < 4; ++side)
    {
        const Point2& p0 = corners[side];
        const Point2& p1 = corners[(side + 1) % 4];
        const double len = std::hypot(p1.row - p0.row, p1.col - p0.col);
        const int n = std::max(1, int(std::ceil(len / resolution)));
        for (int i = 1; i <= n; ++i)
        {
            const double t = double(i) / double(n);
            pts.push_back({p0.row + (p1.row - p0.row) * t,
                           p0.col + (p1.col - p0.col) * t});
        }
    }
    return {contourFromPoints(pts, true)};
}

std::vector<XldCont> MetrologyObject::modelContours(double resolution) const
{
    if (!(resolution >= 1.192e-7))
        resolution = 1.192e-7;
    std::vector<Point2> pts;
    if (shape_ == MetrologyShape::Circle)
    {
        const double cr = shapeParams_[0], cc = shapeParams_[1];
        const double rad = shapeParams_[2];
        int n = std::max(8, int(std::lround(kTwoPi * rad / resolution)));
        for (int i = 0; i <= n; ++i)
        {
            const double th = kTwoPi * double(i) / double(n);
            pts.push_back({cr - rad * std::sin(th), cc + rad * std::cos(th)});
        }
        return {contourFromPoints(pts, true)};
    }
    if (shape_ == MetrologyShape::Ellipse)
    {
        const double cr = shapeParams_[0], cc = shapeParams_[1];
        const double phi = shapeParams_[2];
        const double a = shapeParams_[3], b = shapeParams_[4];
        pts = ellipseContourPoints(cr, cc, phi, a, b, resolution);
        return {contourFromPoints(pts, true)};
    }
    if (shape_ == MetrologyShape::Line)
    {
        const double r0 = shapeParams_[0], c0 = shapeParams_[1];
        const double r1 = shapeParams_[2], c1 = shapeParams_[3];
        const double len = std::hypot(r1 - r0, c1 - c0);
        int n = std::max(1, int(std::lround(len / resolution)));
        for (int i = 0; i <= n; ++i)
        {
            const double t = double(i) / double(n);
            pts.push_back({r0 + (r1 - r0) * t, c0 + (c1 - c0) * t});
        }
        return {contourFromPoints(pts, false)};
    }
    const double cr = shapeParams_[0], cc = shapeParams_[1];
    const double phi = shapeParams_[2];
    const double a = shapeParams_[3], b = shapeParams_[4];
    const double cp = std::cos(phi), sp = std::sin(phi);
    const Vec2 uax{-sp, cp}, vax{cp, sp};
    auto corner = [&](double u, double v) {
        return Point2{cr + uax.row * u + vax.row * v, cc + uax.col * u + vax.col * v};
    };
    const Point2 c0 = corner(a, -b), c1 = corner(-a, -b), c2 = corner(-a, b),
                 c3 = corner(a, b);
    const Point2 corners[4] = {c0, c1, c2, c3};
    pts.push_back(c0);
    for (int side = 0; side < 4; ++side)
    {
        const Point2& p0 = corners[side];
        const Point2& p1 = corners[(side + 1) % 4];
        const double len = std::hypot(p1.row - p0.row, p1.col - p0.col);
        const int n = std::max(1, int(std::ceil(len / resolution)));
        for (int i = 1; i <= n; ++i)
        {
            const double t = double(i) / double(n);
            pts.push_back({p0.row + (p1.row - p0.row) * t,
                           p0.col + (p1.col - p0.col) * t});
        }
    }
    return {contourFromPoints(pts, true)};
}

// ---------------------------------------------------------------- MetrologyModel

void MetrologyModel::setImageSize(int width, int height)
{
    if (width <= 0 || height <= 0)
        throw std::invalid_argument("image size must be positive");
    width_ = width;
    height_ = height;
    for (MetrologyObject& o : objects_)
        o.generateMeasureRegions(width, height);
}

int MetrologyModel::addObject(MetrologyShape shape,
                              const std::vector<double>& shapeParams,
                              double measureLength1, double measureLength2,
                              double measureSigma, double measureThreshold,
                              const MetrologyObjectParams& generic)
{
    MetrologyObject o;
    o.shape_ = shape;
    o.shapeParams_ = shapeParams;
    o.params_ = generic;
    o.params_.measureLength1 = measureLength1;
    o.params_.measureLength2 = measureLength2;
    o.params_.measureSigma = measureSigma;
    o.params_.measureThreshold = measureThreshold;
    o.validate();
    o.generateMeasureRegions(width_, height_);
    objects_.push_back(std::move(o));
    return int(objects_.size()) - 1;
}

const MetrologyObject& MetrologyModel::object(int index) const
{
    if (index < 0 || index >= int(objects_.size()))
        throw std::out_of_range("metrology object index out of range");
    return objects_[size_t(index)];
}

MetrologyObject& MetrologyModel::object(int index)
{
    if (index < 0 || index >= int(objects_.size()))
        throw std::out_of_range("metrology object index out of range");
    return objects_[size_t(index)];
}

void MetrologyModel::apply(const Image& image)
{
    if (image.empty())
        throw std::invalid_argument("apply_metrology_model: empty image");
    if (image.width() != width_ || image.height() != height_)
    {
        width_ = image.width();
        height_ = image.height();
        for (MetrologyObject& o : objects_)
            o.generateMeasureRegions(width_, height_);
    }
    for (MetrologyObject& o : objects_)
        o.apply(image);
}

void MetrologyModel::clear() noexcept
{
    objects_.clear();
}

// ---------------------------------------------------------------- 解析/命名

MetrologyShape parseMetrologyShape(const std::string& name)
{
    std::string s;
    for (char c : name)
        s.push_back(char(std::tolower((unsigned char)c)));
    if (s == "circle")
        return MetrologyShape::Circle;
    if (s == "ellipse")
        return MetrologyShape::Ellipse;
    if (s == "line")
        return MetrologyShape::Line;
    if (s == "rectangle2" || s == "rectangle")
        return MetrologyShape::Rectangle2;
    throw std::invalid_argument("unknown metrology shape: " + name);
}

const char* metrologyShapeName(MetrologyShape shape) noexcept
{
    switch (shape)
    {
    case MetrologyShape::Circle:
        return "circle";
    case MetrologyShape::Ellipse:
        return "ellipse";
    case MetrologyShape::Line:
        return "line";
    case MetrologyShape::Rectangle2:
        return "rectangle2";
    }
    return "unknown";
}

std::vector<std::string> metrologyResultNames(MetrologyShape shape)
{
    switch (shape)
    {
    case MetrologyShape::Circle:
        return {"row", "column", "radius"};
    case MetrologyShape::Ellipse:
        return {"row", "column", "phi", "radius1", "radius2"};
    case MetrologyShape::Line:
        return {"row_begin", "column_begin", "row_end", "column_end"};
    case MetrologyShape::Rectangle2:
        return {"row", "column", "phi", "length1", "length2"};
    }
    return {};
}

// ---------------------------------------------------------------- ModelStore

MetrologyModelStore& MetrologyModelStore::instance()
{
    static MetrologyModelStore store;
    return store;
}

int MetrologyModelStore::create()
{
    handles_.push_back(nextHandle_);
    models_.push_back(std::unique_ptr<MetrologyModel>(new MetrologyModel()));
    const int h = nextHandle_++;
    current_ = h;
    return h;
}

MetrologyModel* MetrologyModelStore::get(int handle)
{
    for (size_t i = 0; i < handles_.size(); ++i)
        if (handles_[i] == handle)
            return models_[i].get();
    return nullptr;
}

const MetrologyModel* MetrologyModelStore::get(int handle) const
{
    for (size_t i = 0; i < handles_.size(); ++i)
        if (handles_[i] == handle)
            return models_[i].get();
    return nullptr;
}

bool MetrologyModelStore::remove(int handle)
{
    for (size_t i = 0; i < handles_.size(); ++i)
    {
        if (handles_[i] == handle)
        {
            handles_.erase(handles_.begin() + std::ptrdiff_t(i));
            models_.erase(models_.begin() + std::ptrdiff_t(i));
            if (current_ == handle)
                current_ = handles_.empty() ? 0 : handles_.back();
            return true;
        }
    }
    return false;
}

MetrologyModel* MetrologyModelStore::currentModel()
{
    return current_ ? get(current_) : nullptr;
}

void MetrologyModelStore::clear()
{
    handles_.clear();
    models_.clear();
    current_ = 0;
    nextHandle_ = 1;
}

// ---------------------------------------------------------------- 1D Measuring

namespace {

/// 用测量对象生成 1D 剖面并提取全部边缘（select 由调用方处理）。
/// 任意角度 + Byte + 双线性时，从第 2 次调用起使用预计算采样表。
std::vector<MetrologyEdge> measureProfileEdges(const Image& image,
                                               MeasureObject& mo,
                                               double sigma, double threshold,
                                               MetrologyTransition transition)
{
    if (image.empty())
        throw std::invalid_argument("measure: empty image");
    if (image.width() != mo.width || image.height() != mo.height)
        throw std::invalid_argument(
            "measure: image size does not match the measure object");
    if (!(sigma >= 0.4 && sigma <= 100.0))
        throw std::invalid_argument("measure: sigma must be in [0.4, 100]");
    if (!(threshold >= 1.0))
        throw std::invalid_argument("measure: threshold must be >= 1");

    Image converted;
    const Image* src = &image;
    if (image.type() != PixelType::Byte && image.type() != PixelType::UInt2 &&
        image.type() != PixelType::Float)
    {
        converted = image.convert(PixelType::Float);
        src = &converted;
    }

    const bool tryPlan = image.type() == PixelType::Byte &&
                         mo.interpolation == MetrologyInterpolation::Bilinear &&
                         !isAxisLikePhi(mo.phi);
    if (tryPlan && !mo.plan && !mo.planTried && mo.measureCount >= 1)
    {
        mo.plan = buildSamplingPlan(mo);
        mo.planTried = true;
    }
    const MeasureSamplingPlan* plan =
        (tryPlan && mo.plan && mo.plan->valid) ? mo.plan.get() : nullptr;
    ++mo.measureCount;

    MetrologyObjectParams p;
    p.measureSigma = sigma;
    p.measureThreshold = threshold;
    p.transition = transition;
    p.select = MetrologySelect::All;
    p.interpolation = mo.interpolation;

    MetrologyMeasureRegion rg;
    rg.row = mo.row;
    rg.column = mo.column;
    rg.phi = mo.phi;
    rg.length1 = mo.length1;
    rg.length2 = mo.length2;
    return extractEdges(*src, rg, p, plan);
}

/// 边缘在剖面主轴上的坐标（HALCON 的距离都定义在这个坐标上）。
double profileCoordinate(const MeasureObject& mo, const MetrologyEdge& e)
{
    const Vec2 d = directionFromPhi(mo.phi);
    return (e.row - std::round(mo.row)) * d.row +
           (e.column - std::round(mo.column)) * d.col;
}

int amplitudeSign(double v) { return v >= 0.0 ? 1 : -1; }

bool endsWith(const std::string& s, const std::string& suffix)
{
    return s.size() >= suffix.size() &&
           s.compare(s.size() - suffix.size(), suffix.size(), suffix) == 0;
}

} // namespace

MeasureStore& MeasureStore::instance()
{
    static MeasureStore store;
    return store;
}

int MeasureStore::create(const MeasureObject& object)
{
    const int h = nextHandle_++;
    handles_.push_back(h);
    objects_.push_back(object);
    current_ = h;
    return h;
}

MeasureObject* MeasureStore::get(int handle)
{
    for (size_t i = 0; i < handles_.size(); ++i)
        if (handles_[i] == handle)
            return &objects_[i];
    return nullptr;
}

const MeasureObject* MeasureStore::get(int handle) const
{
    for (size_t i = 0; i < handles_.size(); ++i)
        if (handles_[i] == handle)
            return &objects_[i];
    return nullptr;
}

bool MeasureStore::remove(int handle)
{
    for (size_t i = 0; i < handles_.size(); ++i)
    {
        if (handles_[i] == handle)
        {
            handles_.erase(handles_.begin() + std::ptrdiff_t(i));
            objects_.erase(objects_.begin() + std::ptrdiff_t(i));
            if (current_ == handle)
                current_ = handles_.empty() ? 0 : handles_.back();
            return true;
        }
    }
    return false;
}

void MeasureStore::clear()
{
    handles_.clear();
    objects_.clear();
    current_ = 0;
    nextHandle_ = 1;
}

int genMeasureRectangle2(double row, double column, double phi, double length1,
                         double length2, int width, int height,
                         MetrologyInterpolation interpolation)
{
    if (!(length1 > 0.0))
        throw std::invalid_argument("gen_measure_rectangle2: length1 must be > 0");
    if (!(length2 >= 0.0))
        throw std::invalid_argument(
            "gen_measure_rectangle2: length2 must be >= 0");
    if (width <= 0 || height <= 0)
        throw std::invalid_argument(
            "gen_measure_rectangle2: width/height must be > 0");
    MeasureObject mo;
    mo.row = row;
    mo.column = column;
    mo.phi = phi;
    mo.length1 = length1;
    mo.length2 = length2;
    mo.width = width;
    mo.height = height;
    mo.interpolation = interpolation;
    return MeasureStore::instance().create(mo);
}

MeasurePosResult measurePos(const Image& image, int handle, double sigma,
                            double threshold, MetrologyTransition transition,
                            MetrologySelect select)
{
    MeasureObject* mo = MeasureStore::instance().get(handle);
    if (!mo)
        throw std::invalid_argument("measure_pos: invalid measure handle");
    if (transition == MetrologyTransition::Uniform)
        throw std::invalid_argument("measure_pos: invalid transition");

    std::vector<MetrologyEdge> edges =
        measureProfileEdges(image, *mo, sigma, threshold, transition);
    if (select == MetrologySelect::First && edges.size() > 1)
        edges.resize(1);
    else if (select == MetrologySelect::Last && edges.size() > 1)
        edges.assign(1, edges.back());

    MeasurePosResult out;
    out.edges = std::move(edges);
    if (out.edges.size() >= 2)
    {
        std::vector<double> s(out.edges.size());
        for (size_t i = 0; i < out.edges.size(); ++i)
            s[i] = profileCoordinate(*mo, out.edges[i]);
        out.distance.resize(out.edges.size() - 1);
        for (size_t i = 0; i + 1 < s.size(); ++i)
            out.distance[i] = s[i + 1] - s[i];
    }
    return out;
}

MeasurePairsResult measurePairs(const Image& image, int handle, double sigma,
                                double threshold, const std::string& transition,
                                MetrologySelect select)
{
    MeasureObject* mo = MeasureStore::instance().get(handle);
    if (!mo)
        throw std::invalid_argument("measure_pairs: invalid measure handle");

    std::string mode = transition;
    for (char& c : mode)
        c = char(std::tolower((unsigned char)c));
    bool strongest = false;
    if (endsWith(mode, "_strongest"))
    {
        strongest = true;
        mode = mode.substr(0, mode.size() - 10);
    }
    int startSign = 0;
    if (mode == "positive")
        startSign = 1;
    else if (mode == "negative")
        startSign = -1;
    else if (mode != "all")
        throw std::invalid_argument("measure_pairs: invalid transition");

    std::vector<MetrologyEdge> edges = measureProfileEdges(
        image, *mo, sigma, threshold, MetrologyTransition::All);

    // *_strongest：连续同号边缘只保留 |amplitude| 最大的那个。
    if (strongest && edges.size() > 1)
    {
        std::vector<MetrologyEdge> collapsed;
        for (size_t i = 0; i < edges.size();)
        {
            const int sgn = amplitudeSign(edges[i].amplitude);
            size_t best = i;
            size_t j = i + 1;
            while (j < edges.size() &&
                   amplitudeSign(edges[j].amplitude) == sgn)
            {
                if (std::fabs(edges[j].amplitude) >
                    std::fabs(edges[best].amplitude))
                    best = j;
                ++j;
            }
            collapsed.push_back(edges[best]);
            i = j;
        }
        edges.swap(collapsed);
    }

    MeasurePairsResult out;
    if (edges.empty())
        return out;
    if (startSign == 0)
        startSign = amplitudeSign(edges[0].amplitude);

    // 配对：从一个 startSign 边缘出发，跳过同号边缘，与后续第一条反号边缘
    // 组成一对（HALCON 文档：连续同号时第一个作为配对元素）。
    std::vector<size_t> firstIndex;
    std::vector<size_t> secondIndex;
    for (size_t i = 0; i < edges.size(); ++i)
    {
        if (amplitudeSign(edges[i].amplitude) != startSign)
            continue;
        for (size_t j = i + 1; j < edges.size(); ++j)
        {
            if (amplitudeSign(edges[j].amplitude) == startSign)
                continue;
            firstIndex.push_back(i);
            secondIndex.push_back(j);
            i = j;
            break;
        }
    }
    if (firstIndex.size() > 1)
    {
        if (select == MetrologySelect::First)
        {
            firstIndex.resize(1);
            secondIndex.resize(1);
        }
        else if (select == MetrologySelect::Last)
        {
            firstIndex = {firstIndex.back()};
            secondIndex = {secondIndex.back()};
        }
    }

    out.first.reserve(firstIndex.size());
    out.second.reserve(secondIndex.size());
    out.intraDistance.reserve(firstIndex.size());
    for (size_t k = 0; k < firstIndex.size(); ++k)
    {
        out.first.push_back(edges[firstIndex[k]]);
        out.second.push_back(edges[secondIndex[k]]);
        out.intraDistance.push_back(profileCoordinate(*mo, edges[secondIndex[k]]) -
                                   profileCoordinate(*mo, edges[firstIndex[k]]));
    }
    for (size_t k = 0; k + 1 < firstIndex.size(); ++k)
        out.interDistance.push_back(
            profileCoordinate(*mo, edges[firstIndex[k + 1]]) -
            profileCoordinate(*mo, edges[secondIndex[k]]));
    return out;
}

bool closeMeasure(int handle)
{
    return MeasureStore::instance().remove(handle);
}

// ---------------------------------------------------------------- fuzzy measuring

namespace {

bool isFuzzyEdgeType(const std::string& t)
{
    return t == "contrast" || t == "position" || t == "position_center" ||
           t == "position_end" || t == "position_first_edge" ||
           t == "position_last_edge";
}

bool isFuzzyPairPositionType(const std::string& t)
{
    return t == "position_pair_center" || t == "position_pair_end" ||
           t == "position_first_pair" || t == "position_last_pair";
}

bool isFuzzyTypeAllowed(const std::string& t, bool normalized)
{
    if (t == "contrast")
        return !normalized;
    if (t == "gray")
        return !normalized;
    if (t == "size")
        return true;
    if (t == "size_diff" || t == "size_abs_diff")
        return normalized;
    return isFuzzyEdgeType(t) || isFuzzyPairPositionType(t);
}

void validateFuzzySet(const std::string& type, const std::vector<double>& x,
                      const std::vector<double>& y, bool normalized,
                      double pairSize)
{
    if (!isFuzzyTypeAllowed(type, normalized))
        throw std::invalid_argument("fuzzy: unsupported set type '" + type +
                                    "'");
    if (x.size() != y.size() || x.size() < 2)
        throw std::invalid_argument(
            "fuzzy: function needs >= 2 (x,y) points");
    if (normalized && !(pairSize > 0.0))
        throw std::invalid_argument("fuzzy: pair_size must be > 0");
    for (size_t i = 0; i < x.size(); ++i)
    {
        if (i > 0 && !(x[i] > x[i - 1]))
            throw std::invalid_argument(
                "fuzzy: x values must be strictly ascending");
        if (!(y[i] >= 0.0 && y[i] <= 1.0))
            throw std::invalid_argument("fuzzy: y values must be in [0,1]");
    }
}

void storeFuzzySet(MeasureObject& mo, const FuzzySet& set)
{
    for (FuzzySet& s : mo.fuzzySets)
        if (s.type == set.type)
        {
            s = set;
            return;
        }
    mo.fuzzySets.push_back(set);
}

double fuzzyWeight(const FuzzySet& set, double x)
{
    if (set.x.size() < 2)
        return 1.0;
    if (x <= set.x.front())
        return set.y.front();
    if (x >= set.x.back())
        return set.y.back();
    for (size_t i = 1; i < set.x.size(); ++i)
    {
        if (x <= set.x[i])
        {
            const double dx = set.x[i] - set.x[i - 1];
            const double t = dx > 0.0 ? (x - set.x[i - 1]) / dx : 0.0;
            return set.y[i - 1] + (set.y[i] - set.y[i - 1]) * t;
        }
    }
    return set.y.back();
}

int fuzzyHalf1(const MeasureObject& mo)
{
    return std::max(0, int(std::floor(mo.length1 + 1e-9)));
}

double fuzzyQ(const MeasureObject& mo, const MetrologyEdge& e)
{
    return profileCoordinate(mo, e) + double(fuzzyHalf1(mo));
}

/// 一次算好方向/中心，避免每条边缘重复三角函数。
struct FuzzyQHelper
{
    Vec2 dir;
    double centerRow = 0.0;
    double centerColumn = 0.0;
    double half1 = 0.0;

    double operator()(const MetrologyEdge& e) const
    {
        return (e.row - centerRow) * dir.row +
               (e.column - centerColumn) * dir.col + half1;
    }
};

FuzzyQHelper makeQHelper(const MeasureObject& mo)
{
    FuzzyQHelper h;
    h.dir = directionFromPhi(mo.phi);
    h.centerRow = std::round(mo.row);
    h.centerColumn = std::round(mo.column);
    h.half1 = double(fuzzyHalf1(mo));
    return h;
}

struct FuzzyGeom
{
    int half1 = 0;
    double qFirstEdge = 0.0;
    double qLastEdge = 0.0;
    double qFirstPair = 0.0;
    double qLastPair = 0.0;
};

double edgeFeature(const std::string& type, double q, double amp,
                   const FuzzyGeom& g)
{
    if (type == "contrast")
        return std::fabs(amp);
    if (type == "position")
        return q;
    if (type == "position_center")
        return q - (double(g.half1) + 0.5);
    if (type == "position_end")
        return q - (2.0 * double(g.half1) + 1.0);
    if (type == "position_first_edge")
        return q - g.qFirstEdge;
    if (type == "position_last_edge")
        return q - g.qLastEdge;
    return 0.0;
}

double pairFeature(const std::string& type, double size, double gray,
                   double pairCenter, const FuzzyGeom& g)
{
    if (type == "size" || type == "size_diff" || type == "size_abs_diff")
        return size;
    if (type == "gray")
        return gray;
    if (type == "position_pair_center")
        return pairCenter - (double(g.half1) + 0.5);
    if (type == "position_pair_end")
        return pairCenter - (2.0 * double(g.half1) + 1.0);
    if (type == "position_first_pair")
        return pairCenter - g.qFirstPair;
    if (type == "position_last_pair")
        return pairCenter - g.qLastPair;
    return 0.0;
}

double fuzzyX(const FuzzySet& set, double raw)
{
    if (set.type == "size_diff")
        raw -= set.pairSize;
    else if (set.type == "size_abs_diff")
        raw = std::fabs(raw - set.pairSize);
    if (set.pairSize > 0.0)
        raw /= set.pairSize;
    return raw;
}

double fuzzyRoot(double prod, int n)
{
    if (n <= 1)
        return prod;
    if (n == 2)
        return std::sqrt(prod);
    return std::pow(prod, 1.0 / double(n));
}

double edgeScore(const std::vector<FuzzySet>& sets, const MetrologyEdge& e,
                 double q, const FuzzyGeom& g)
{
    double prod = 1.0;
    int n = 0;
    for (const FuzzySet& s : sets)
    {
        if (!isFuzzyEdgeType(s.type))
            continue;
        double x = edgeFeature(s.type, q, e.amplitude, g);
        if (s.pairSize > 0.0)
            x /= s.pairSize;
        prod *= fuzzyWeight(s, x);
        ++n;
    }
    return fuzzyRoot(prod, n);
}

double pairScore(const std::vector<FuzzySet>& sets, const MetrologyEdge& e1,
                 double q1, const MetrologyEdge& e2, double q2,
                 const FuzzyGeom& g, double gray)
{
    const double size = q2 - q1;
    const double center = 0.5 * (q1 + q2);
    double prod = 1.0;
    int n = 0;
    for (const FuzzySet& s : sets)
    {
        if (isFuzzyEdgeType(s.type))
        {
            double x1 = edgeFeature(s.type, q1, e1.amplitude, g);
            double x2 = edgeFeature(s.type, q2, e2.amplitude, g);
            if (s.pairSize > 0.0)
            {
                x1 /= s.pairSize;
                x2 /= s.pairSize;
            }
            prod *= std::sqrt(fuzzyWeight(s, x1) * fuzzyWeight(s, x2));
            ++n;
        }
        else
        {
            const double raw = pairFeature(s.type, size, gray, center, g);
            prod *= fuzzyWeight(s, fuzzyX(s, raw));
            ++n;
        }
    }
    return fuzzyRoot(prod, n);
}

std::vector<double> measureProfileValues(const Image& image,
                                         const MeasureObject& mo)
{
    Image converted;
    const Image* src = &image;
    if (image.type() != PixelType::Byte && image.type() != PixelType::UInt2 &&
        image.type() != PixelType::Float)
    {
        converted = image.convert(PixelType::Float);
        src = &converted;
    }
    MetrologyMeasureRegion rg;
    rg.row = mo.row;
    rg.column = mo.column;
    rg.phi = mo.phi;
    rg.length1 = mo.length1;
    rg.length2 = mo.length2;
    const std::vector<ProfileSample> ps = makeProfile(
        *src, rg, mo.interpolation,
        (mo.plan && mo.plan->valid) ? mo.plan.get() : nullptr);
    std::vector<double> values;
    values.reserve(ps.size());
    for (const ProfileSample& p : ps)
        values.push_back(p.value);
    return values;
}

double grayBetween(const std::vector<double>& values, double q1, double q2)
{
    if (values.empty())
        return 0.0;
    const double lo = std::min(q1, q2);
    const double hi = std::max(q1, q2);
    int i0 = int(std::floor(lo)) + 1;
    int i1 = int(std::ceil(hi)) - 1;
    i0 = std::max(0, i0);
    i1 = std::min(int(values.size()) - 1, i1);
    if (i0 > i1)
    {
        int mid = int(std::lround(0.5 * (lo + hi)));
        mid = std::max(0, std::min(int(values.size()) - 1, mid));
        return values[size_t(mid)];
    }
    double sum = 0.0;
    for (int i = i0; i <= i1; ++i)
        sum += values[size_t(i)];
    return sum / double(i1 - i0 + 1);
}

bool hasFuzzySet(const std::vector<FuzzySet>& sets, const std::string& type)
{
    for (const FuzzySet& s : sets)
        if (s.type == type)
            return true;
    return false;
}

int transitionStartSign(const std::string& transition,
                        const std::vector<MetrologyEdge>& edges)
{
    std::string t = transition;
    for (char& c : t)
        c = char(std::tolower((unsigned char)c));
    if (t == "positive")
        return 1;
    if (t == "negative")
        return -1;
    if (t != "all")
        throw std::invalid_argument("fuzzy measure: invalid transition '" +
                                    transition + "'");
    if (edges.empty())
        return 1;
    return amplitudeSign(edges[0].amplitude);
}

struct FuzzyPairCandidate
{
    size_t first = 0;
    size_t second = 0;
    double score = 0.0;
    double q1 = 0.0;
    double q2 = 0.0;
};

std::vector<FuzzyPairCandidate> makePairCandidates(
    const std::vector<MetrologyEdge>& edges, const std::vector<double>& q,
    int startSign, const std::vector<FuzzySet>& sets, const FuzzyGeom& g,
    const std::vector<double>& profile, bool needGray)
{
    std::vector<FuzzyPairCandidate> cands;
    for (size_t i = 0; i < edges.size(); ++i)
    {
        if (amplitudeSign(edges[i].amplitude) != startSign)
            continue;
        for (size_t j = i + 1; j < edges.size(); ++j)
        {
            if (amplitudeSign(edges[j].amplitude) == startSign)
                continue;
            FuzzyPairCandidate c;
            c.first = i;
            c.second = j;
            c.q1 = q[i];
            c.q2 = q[j];
            const double gray =
                needGray ? grayBetween(profile, q[i], q[j]) : 0.0;
            c.score = pairScore(sets, edges[i], q[i], edges[j], q[j], g, gray);
            cands.push_back(c);
        }
    }
    return cands;
}

} // namespace

void setFuzzyMeasure(int handle, const std::string& type,
                     const std::vector<double>& x,
                     const std::vector<double>& y)
{
    MeasureObject* mo = MeasureStore::instance().get(handle);
    if (!mo)
        throw std::invalid_argument("set_fuzzy_measure: invalid measure handle");
    validateFuzzySet(type, x, y, false, 0.0);
    FuzzySet s;
    s.type = type;
    s.x = x;
    s.y = y;
    storeFuzzySet(*mo, s);
}

void setFuzzyMeasureNormPair(int handle, double pairSize,
                             const std::string& type,
                             const std::vector<double>& x,
                             const std::vector<double>& y)
{
    MeasureObject* mo = MeasureStore::instance().get(handle);
    if (!mo)
        throw std::invalid_argument(
            "set_fuzzy_measure_norm_pair: invalid measure handle");
    validateFuzzySet(type, x, y, true, pairSize);
    FuzzySet s;
    s.type = type;
    s.x = x;
    s.y = y;
    s.pairSize = pairSize;
    storeFuzzySet(*mo, s);
}

bool resetFuzzyMeasure(int handle, const std::string& type)
{
    MeasureObject* mo = MeasureStore::instance().get(handle);
    if (!mo)
        throw std::invalid_argument("reset_fuzzy_measure: invalid measure handle");
    for (size_t i = 0; i < mo->fuzzySets.size(); ++i)
        if (mo->fuzzySets[i].type == type)
        {
            mo->fuzzySets.erase(mo->fuzzySets.begin() + std::ptrdiff_t(i));
            return true;
        }
    return false;
}

FuzzyMeasurePosResult fuzzyMeasurePos(const Image& image, int handle,
                                      double sigma, double ampThresh,
                                      double fuzzyThresh,
                                      MetrologyTransition transition)
{
    MeasureObject* mo = MeasureStore::instance().get(handle);
    if (!mo)
        throw std::invalid_argument("fuzzy_measure_pos: invalid measure handle");
    if (!(fuzzyThresh >= 0.0 && fuzzyThresh <= 1.0))
        throw std::invalid_argument(
            "fuzzy_measure_pos: fuzzy_thresh must be in [0,1]");
    if (transition == MetrologyTransition::Uniform)
        throw std::invalid_argument(
            "fuzzy_measure_pos: invalid transition");

    const std::vector<MetrologyEdge> edges =
        measureProfileEdges(image, *mo, sigma, ampThresh, transition);
    FuzzyMeasurePosResult out;
    if (edges.empty())
        return out;

    FuzzyGeom g;
    g.half1 = fuzzyHalf1(*mo);
    std::vector<double> q(edges.size());
    const FuzzyQHelper qh = makeQHelper(*mo);
    for (size_t i = 0; i < edges.size(); ++i)
        q[i] = qh(edges[i]);
    g.qFirstEdge = q.front();
    g.qLastEdge = q.back();

    std::vector<double> keptQ;
    keptQ.reserve(edges.size());
    out.edges.reserve(edges.size());
    out.fuzzyScore.reserve(edges.size());
    for (size_t i = 0; i < edges.size(); ++i)
    {
        const double score = edgeScore(mo->fuzzySets, edges[i], q[i], g);
        if (score + 1e-12 < fuzzyThresh)
            continue;
        out.edges.push_back(edges[i]);
        out.fuzzyScore.push_back(score);
        keptQ.push_back(q[i]);
    }
    for (size_t i = 0; i + 1 < keptQ.size(); ++i)
        out.distance.push_back(keptQ[i + 1] - keptQ[i]);
    return out;
}

FuzzyMeasurePairsResult fuzzyMeasurePairs(const Image& image, int handle,
                                          double sigma, double ampThresh,
                                          double fuzzyThresh,
                                          const std::string& transition)
{
    MeasureObject* mo = MeasureStore::instance().get(handle);
    if (!mo)
        throw std::invalid_argument(
            "fuzzy_measure_pairs: invalid measure handle");
    if (!(fuzzyThresh >= 0.0 && fuzzyThresh <= 1.0))
        throw std::invalid_argument(
            "fuzzy_measure_pairs: fuzzy_thresh must be in [0,1]");

    const std::vector<MetrologyEdge> edges =
        measureProfileEdges(image, *mo, sigma, ampThresh,
                            MetrologyTransition::All);
    FuzzyMeasurePairsResult out;
    if (edges.size() < 2)
        return out;

    const int startSign = transitionStartSign(transition, edges);
    FuzzyGeom g;
    g.half1 = fuzzyHalf1(*mo);
    std::vector<double> q(edges.size());
    const FuzzyQHelper qh = makeQHelper(*mo);
    for (size_t i = 0; i < edges.size(); ++i)
        q[i] = qh(edges[i]);
    g.qFirstEdge = q.front();
    g.qLastEdge = q.back();

    const bool needGray = hasFuzzySet(mo->fuzzySets, "gray");
    const std::vector<double> profile =
        needGray ? measureProfileValues(image, *mo) : std::vector<double>();

    std::vector<FuzzyPairCandidate> cands = makePairCandidates(
        edges, q, startSign, mo->fuzzySets, g, profile, needGray);
    if (cands.empty())
        return out;

    double minCenter = 0.5 * (cands[0].q1 + cands[0].q2);
    double maxCenter = minCenter;
    for (const FuzzyPairCandidate& c : cands)
    {
        minCenter = std::min(minCenter, 0.5 * (c.q1 + c.q2));
        maxCenter = std::max(maxCenter, 0.5 * (c.q1 + c.q2));
    }
    g.qFirstPair = minCenter;
    g.qLastPair = maxCenter;
    if (hasFuzzySet(mo->fuzzySets, "position_first_pair") ||
        hasFuzzySet(mo->fuzzySets, "position_last_pair"))
    {
        for (FuzzyPairCandidate& c : cands)
            c.score = pairScore(mo->fuzzySets, edges[c.first], c.q1,
                                edges[c.second], c.q2, g,
                                needGray ? grayBetween(profile, c.q1, c.q2)
                                         : 0.0);
    }

    std::vector<size_t> order(cands.size());
    for (size_t i = 0; i < order.size(); ++i)
        order[i] = i;
    std::stable_sort(order.begin(), order.end(),
                     [&](size_t a, size_t b) {
                         return cands[a].score > cands[b].score;
                     });

    std::vector<size_t> accepted;
    for (const size_t idx : order)
    {
        const FuzzyPairCandidate& c = cands[idx];
        if (c.score + 1e-12 < fuzzyThresh)
            continue;
        bool conflict = false;
        for (const size_t k : accepted)
            if (!(c.second < cands[k].first || c.first > cands[k].second))
            {
                conflict = true;
                break;
            }
        if (!conflict)
            accepted.push_back(idx);
    }
    std::sort(accepted.begin(), accepted.end(), [&](size_t a, size_t b) {
        return cands[a].first < cands[b].first;
    });

    out.first.reserve(accepted.size());
    out.second.reserve(accepted.size());
    out.centerRow.reserve(accepted.size());
    out.centerColumn.reserve(accepted.size());
    out.fuzzyScore.reserve(accepted.size());
    out.intraDistance.reserve(accepted.size());
    for (const size_t idx : accepted)
    {
        const FuzzyPairCandidate& c = cands[idx];
        out.first.push_back(edges[c.first]);
        out.second.push_back(edges[c.second]);
        out.centerRow.push_back(
            0.5 * (edges[c.first].row + edges[c.second].row));
        out.centerColumn.push_back(
            0.5 * (edges[c.first].column + edges[c.second].column));
        out.fuzzyScore.push_back(c.score);
        out.intraDistance.push_back(c.q2 - c.q1);
    }
    for (size_t k = 0; k + 1 < accepted.size(); ++k)
        out.interDistance.push_back(cands[accepted[k + 1]].q1 -
                                    cands[accepted[k]].q2);
    return out;
}

FuzzyMeasurePairingResult fuzzyMeasurePairing(
    const Image& image, int handle, double sigma, double ampThresh,
    double fuzzyThresh, const std::string& transition, const std::string& pairing,
    int numPairs)
{
    MeasureObject* mo = MeasureStore::instance().get(handle);
    if (!mo)
        throw std::invalid_argument(
            "fuzzy_measure_pairing: invalid measure handle");
    if (!(fuzzyThresh >= 0.0 && fuzzyThresh <= 1.0))
        throw std::invalid_argument(
            "fuzzy_measure_pairing: fuzzy_thresh must be in [0,1]");
    if (pairing != "no_restriction")
        throw std::invalid_argument("fuzzy_measure_pairing: invalid pairing");

    const std::vector<MetrologyEdge> edges =
        measureProfileEdges(image, *mo, sigma, ampThresh,
                            MetrologyTransition::All);
    FuzzyMeasurePairingResult out;
    if (edges.size() < 2)
        return out;

    const int startSign = transitionStartSign(transition, edges);
    FuzzyGeom g;
    g.half1 = fuzzyHalf1(*mo);
    std::vector<double> q(edges.size());
    const FuzzyQHelper qh = makeQHelper(*mo);
    for (size_t i = 0; i < edges.size(); ++i)
        q[i] = qh(edges[i]);
    g.qFirstEdge = q.front();
    g.qLastEdge = q.back();

    const bool needGray = hasFuzzySet(mo->fuzzySets, "gray");
    const std::vector<double> profile =
        needGray ? measureProfileValues(image, *mo) : std::vector<double>();
    std::vector<FuzzyPairCandidate> cands = makePairCandidates(
        edges, q, startSign, mo->fuzzySets, g, profile, needGray);
    if (cands.empty())
        return out;

    double minCenter = 0.5 * (cands[0].q1 + cands[0].q2);
    double maxCenter = minCenter;
    for (const FuzzyPairCandidate& c : cands)
    {
        minCenter = std::min(minCenter, 0.5 * (c.q1 + c.q2));
        maxCenter = std::max(maxCenter, 0.5 * (c.q1 + c.q2));
    }
    g.qFirstPair = minCenter;
    g.qLastPair = maxCenter;
    if (hasFuzzySet(mo->fuzzySets, "position_first_pair") ||
        hasFuzzySet(mo->fuzzySets, "position_last_pair"))
    {
        for (FuzzyPairCandidate& c : cands)
            c.score = pairScore(mo->fuzzySets, edges[c.first], c.q1,
                                edges[c.second], c.q2, g,
                                needGray ? grayBetween(profile, c.q1, c.q2)
                                         : 0.0);
    }

    std::stable_sort(cands.begin(), cands.end(),
                     [](const FuzzyPairCandidate& a,
                        const FuzzyPairCandidate& b) {
                         return a.score > b.score;
                     });
    size_t keep = cands.size();
    if (numPairs > 0 && size_t(numPairs) < keep)
        keep = size_t(numPairs);
    out.first.reserve(keep);
    out.second.reserve(keep);
    out.centerRow.reserve(keep);
    out.centerColumn.reserve(keep);
    out.fuzzyScore.reserve(keep);
    out.intraDistance.reserve(keep);
    for (size_t k = 0; k < keep; ++k)
    {
        const FuzzyPairCandidate& c = cands[k];
        if (c.score + 1e-12 < fuzzyThresh)
            continue;
        out.first.push_back(edges[c.first]);
        out.second.push_back(edges[c.second]);
        out.centerRow.push_back(
            0.5 * (edges[c.first].row + edges[c.second].row));
        out.centerColumn.push_back(
            0.5 * (edges[c.first].column + edges[c.second].column));
        out.fuzzyScore.push_back(c.score);
        out.intraDistance.push_back(c.q2 - c.q1);
    }
    return out;
}

} // namespace hv

