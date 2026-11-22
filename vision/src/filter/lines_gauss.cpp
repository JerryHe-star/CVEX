#include "lines_gauss.h"

#include "deriv_core.h"
#include "line_model_tables.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>
#include <string>
#include <vector>

namespace hv {

namespace {

double sampleBilinear(const cv::Mat& m, double r, double c)
{
    const int rows = m.rows, cols = m.cols;
    r = std::min(std::max(r, 0.0), rows - 1.0);
    c = std::min(std::max(c, 0.0), cols - 1.0);
    int r0 = (int)std::floor(r), c0 = (int)std::floor(c);
    if (r0 >= rows - 1)
        r0 = rows - 2;
    if (c0 >= cols - 1)
        c0 = cols - 2;
    const double fr = r - r0, fc = c - c0;
    const double a = m.at<double>(r0, c0), b = m.at<double>(r0, c0 + 1);
    const double d = m.at<double>(r0 + 1, c0), e = m.at<double>(r0 + 1, c0 + 1);
    return (a * (1 - fc) + b * fc) * (1 - fr) + (d * (1 - fc) + e * fc) * fr;
}

/// 高斯核一阶导数 G'(x, s) = -x/(s^3 sqrt(2pi)) exp(-x^2/(2s^2))。
double gaussFirstDeriv(double x, double s)
{
    static const double kInvSqrt2Pi = 0.39894228040143267794;
    return -kInvSqrt2Pi * x / (s * s * s) * std::exp(-0.5 * x * x / (s * s));
}

/// 对比度公式用到的四个高斯函数（CIPLinesGauss.c sub_1810C29E0 →
/// IPConvFloat.c sub_1813B57E0 / 5790 / 5850 / 50E0）。
double gaussPdf(double x, double s)
{
    static const double kInvSqrt2Pi = 0.39894228040143267794;
    return kInvSqrt2Pi / s * std::exp(-0.5 * x * x / (s * s));
}

double gaussSecondDeriv(double x, double s)
{
    static const double kInvSqrt2Pi = 0.39894228040143267794;
    return kInvSqrt2Pi * (x * x - s * s) / (s * s * s * s * s) *
           std::exp(-0.5 * x * x / (s * s));
}

double normalCdf(double x, double s)
{
    return 0.5 * (1.0 + std::erf(x / (s * std::sqrt(2.0))));
}

/// HALCON 的对比度：response / |V|，V 由线模型公式给出。
double lineContrast(int model, double w, double sigma, double asym,
                    double pos, double response)
{
    if (w < 0.1 || response <= 0.0)
        return 0.0;
    const double a = std::fabs(asym);
    const double p = std::fabs(pos);
    double v = 0.0;
    if (model == 0) // bar-shaped
    {
        const double f1 = gaussFirstDeriv(w + p, sigma);
        const double f2 = gaussFirstDeriv(p - w, sigma);
        v = std::fabs(f1 + (a - 1.0) * f2);
    }
    else if (model == 2) // gaussian
    {
        const double s2 = sigma * sigma;
        const double w2 = w * w;
        const double r = std::sqrt(w2 + s2);
        const double v172 = sigma * w / r;
        const double v169 = p * w2 / (w2 + s2);
        const double f0 = gaussFirstDeriv(p, sigma);
        const double g0 = gaussSecondDeriv(p, r);
        const double c = normalCdf(v169, v172);
        const double f1 = gaussFirstDeriv(p, r);
        const double h1 = gaussPdf(v169, v172);
        const double h0 = gaussPdf(p, r);
        const double f2 = gaussFirstDeriv(v169, v172);
        static const double kSqrt2Pi = 2.5066282746310002;
        v = std::fabs(f0 * a +
                      w * kSqrt2Pi *
                          (g0 * (1.0 - c * a) -
                           2.0 * a * w2 / (w2 + s2) * f1 * h1 -
                           a * w2 * w2 / ((w2 + s2) * (w2 + s2)) * h0 * f2));
    }
    else // parabolic
    {
        const double c1 = normalCdf(w + p, sigma);
        const double c0 = normalCdf(p, sigma);
        const double c2 = normalCdf(p - w, sigma);
        const double h1 = gaussPdf(w + p, sigma);
        const double h2 = gaussPdf(p - w, sigma);
        v = std::fabs(((a * c0 - c1 - c2 * (a - 1.0)) / (w * w) +
                       (h1 - (a - 1.0) * h2) / w) *
                      2.0);
    }
    return (v > 1e-12) ? response / v : 0.0;
}

/// 扫描用的边界反射：i<0 → -i，i>=n → 2n-i-2（CIPLinesGauss.c sub_1810C01A0）。
inline int scanMirror(int i, int n)
{
    if (i < 0)
        i = -i;
    else if (i >= n)
        i = 2 * n - i - 2;
    if (i < 0)
        i = 0;
    if (i >= n)
        i = n - 1;
    return i;
}

/// 沿轮廓法线扫描响应图的极大值。返回左右两侧（法线正负方向）到极大值
/// 的距离（像素）。与 CIPLinesGauss.c sub_1810C01A0 的 3×3 模板 +
/// Newton/四次修正一致：
///   dR = (bottom-top)/6, dC = (right-left)/6,
///   d2R = (top-2middle+bottom)/6, d2C = (left-2middle+right)/6,
///   dRC = (corners)/4，然后旋转到 Hessian 主轴并做 Newton 步。
struct LineScan
{
    double dPlus = 0.0;  // 法线 +n 方向
    double dMinus = 0.0; // 法线 -n 方向
    bool ok = false;
};

LineScan scanResponse(const cv::Mat& amp, double r, double c, double nr,
                      double nc, double sigma)
{
    LineScan out;
    const int rows = amp.rows, cols = amp.cols;
    const int r0 = std::min(std::max((int)std::lround(r), 0), rows - 1);
    const int c0 = std::min(std::max((int)std::lround(c), 0), cols - 1);

    // Bresenham 偏移表（CIPLinesGauss.c 379-401）。
    const double an = std::fabs(nr), ac = std::fabs(nc);
    const int sr = (nr > 0.0) ? 1 : ((nr < 0.0) ? -1 : 0);
    const int sc = (nc > 0.0) ? 1 : ((nc < 0.0) ? -1 : 0);
    const double ratio = (std::max(an, ac) > 0.0)
                             ? std::min(an, ac) / std::max(an, ac)
                             : 0.0;
    const int steps = (int)std::floor(2.5 * sigma);
    std::vector<cv::Point2i> offs;
    int orow = 0, ocol = 0;
    double acc = 0.5 * ratio - 0.5;
    for (int t = 0; t <= steps; ++t)
    {
        offs.emplace_back(orow, ocol);
        while (acc >= -1e-8)
        {
            acc -= 1.0;
            if (ac <= an)
                ocol += sc;
            else
                orow += sr;
            if (acc > -1.0)
                offs.emplace_back(orow, ocol);
        }
        acc += ratio;
        if (ac <= an)
            orow += sr;
        else
            ocol += sc;
    }

    double bestPlus = 0.0, bestMinus = 0.0;
    bool havePlus = false, haveMinus = false;
    static const bool dbg = std::getenv("HV_LINES_DEBUG") != nullptr;
    if (dbg)
        std::fprintf(stderr, "[scan] r=%.2f c=%.2f n=(%.3f,%.3f) steps=%d offs=%zu\n",
                     r, c, nr, nc, steps, offs.size());

    for (int s = 1; s >= -1; s -= 2)
    for (const cv::Point2i& o : offs)
    {
        const int rr = r0 + s * o.x;
        const int cc = c0 + s * o.y;
        if (rr + 1 < 0 || cc + 1 < 0 || rr - 1 >= rows || cc - 1 >= cols)
            continue;
        // 3×3 响应采样（越界反射）。
        double a[3][3];
        for (int dy = -1; dy <= 1; ++dy)
            for (int dx = -1; dx <= 1; ++dx)
            {
                const int yy = scanMirror(rr + dy, rows);
                const int xx = scanMirror(cc + dx, cols);
                a[dy + 1][dx + 1] = amp.at<float>(yy, xx);
            }
        const double top = a[0][0] + a[0][1] + a[0][2];
        const double midRow = a[1][0] + a[1][1] + a[1][2];
        const double midCol = a[0][1] + a[1][1] + a[2][1];
        const double bot = a[2][0] + a[2][1] + a[2][2];
        const double lef = a[0][0] + a[1][0] + a[2][0];
        const double rig = a[0][2] + a[1][2] + a[2][2];
        const double dR = (bot - top) / 6.0;
        const double dC = (rig - lef) / 6.0;
        const double d2R = (top - 2.0 * midRow + bot) / 6.0;
        const double d2C = (lef - 2.0 * midCol + rig) / 6.0;
        const double dRC = (a[0][0] - a[0][2] - a[2][0] + a[2][2]) / 4.0;
        // 四次项（CIPLinesGauss.c 593-598）。
        const double e = 2.0 * a[0][1] - a[0][0] - a[0][2] + 2.0 * a[1][0] +
                         5.0 * a[1][1] + 2.0 * a[1][2] - a[2][0] +
                         2.0 * a[2][1] - a[2][2];

        double h1 = 2.0 * d2R, h2 = 2.0 * d2C;
        double cr = 1.0, cc2 = 0.0;
        if (dRC != 0.0)
        {
            const double q = ((h2 - h1) * 0.5) / dRC;
            const double m = std::fabs(q) - std::sqrt(q * q + 1.0);
            const double w = (q < 0.0) ? m : -m;
            const double s = w * w + 1.0;
            const double inv = 1.0 / std::sqrt(s);
            h1 -= w * dRC;
            h2 += w * dRC;
            cr = (-0.5 * inv) * (s * inv * inv - 3.0);
            cc2 = w * cr;
        }
        // v118 作用于行方向，v117 作用于列方向（CIPLinesGauss.c 564-574）。
        double v118 = cr, v117 = -cc2;
        double h;
        if (std::fabs(h1) <= std::fabs(h2))
        {
            h = h2;
            v118 = cc2;
            v117 = cr;
        }
        else
        {
            h = h1;
        }
        if (!(h < 0.0))
        {
            if (dbg)
                std::fprintf(stderr, "  o=(%d,%d) h=%g skip\n", o.x, o.y, h);
            continue;
        }
        const double den = 2.0 * ((d2R * v118 + v117 * dRC) * v118 +
                                  d2C * v117 * v117);
        if (std::fabs(den) < 1e-18)
            continue;
        const double dt = -(dR * v118 + dC * v117) / den;
        const double dr = v118 * dt, dc = v117 * dt;
        if (std::fabs(dr) > 0.5 || std::fabs(dc) > 0.5)
        {
            if (dbg)
                std::fprintf(stderr, "  o=(%d,%d) dt=(%g,%g) reject\n", o.x, o.y,
                             dr, dc);
            continue;
        }
        const double resp = ((dR + d2R * dr + dRC * dc) * dr) +
                            ((dC + d2C * dc) * dc) + e / 9.0;
        const double dist = ((r - rr) - dr) * nr + ((c - cc) - dc) * nc;
        if (dbg)
            std::fprintf(stderr, "  o=(%d,%d) h=%g dt=(%g,%g) resp=%g dist=%g\n",
                         o.x, o.y, h, dr, dc, resp, dist);
        // 每侧取响应最大处的距离（CIPLinesGauss.c 599-615）。
        if (s > 0)
        {
            if (!havePlus || resp > bestPlus)
            {
                bestPlus = resp;
                out.dPlus = std::fabs(dist);
                havePlus = true;
            }
        }
        else
        {
            if (!haveMinus || resp > bestMinus)
            {
                bestMinus = resp;
                out.dMinus = std::fabs(dist);
                haveMinus = true;
            }
        }
    }
    out.ok = havePlus && haveMinus;
    return out;
}

} // namespace

std::vector<XldCont> linesGauss(const Image& src, double sigma, double low,
                                double high, const std::string& lightDark,
                                const std::string& extractWidth,
                                const std::string& lineModel,
                                const std::string& completeJunctions)
{
    if (!(sigma > 0.0))
        throw std::invalid_argument("lines_gauss: Sigma must be > 0");
    if (lightDark != "light" && lightDark != "dark")
        throw std::invalid_argument("lines_gauss: LightDark must be light/dark");
    if (extractWidth != "true" && extractWidth != "false")
        throw std::invalid_argument("lines_gauss: ExtractWidth must be true/false");
    if (lineModel != "none" && lineModel != "bar-shaped" &&
        lineModel != "parabolic" && lineModel != "gaussian")
        throw std::invalid_argument(
            "lines_gauss: LineModel must be none/bar-shaped/parabolic/gaussian");
    if (completeJunctions != "true" && completeJunctions != "false")
        throw std::invalid_argument(
            "lines_gauss: CompleteJunctions must be true/false");
    if (src.empty())
        return {};

    const bool light = (lightDark == "light");
    const double highEff = std::max(low, high);

    DerivOptions opt;
    opt.sigmaCol = sigma;
    opt.sigmaRow = sigma;
    cv::Mat ix, iy, ixx, ixy, iyy;
    std::string err;
    cv::Mat gray;
    src.plane0().convertTo(gray, CV_64F);
    const cv::Mat& in = src.plane0();
    if (!derivateGauss(in, "x", opt, ix, err) ||
        !derivateGauss(in, "y", opt, iy, err) ||
        !derivateGauss(in, "xx", opt, ixx, err) ||
        !derivateGauss(in, "xy", opt, ixy, err) ||
        !derivateGauss(in, "yy", opt, iyy, err))
        throw std::runtime_error("lines_gauss: derivateGauss failed: " + err);

    // 双精度梯度用于脊线判据（sampleBilinear 取 double）。
    cv::Mat ix64, iy64;
    ix.convertTo(ix64, CV_64F);
    iy.convertTo(iy64, CV_64F);

    const int rows = ix.rows, cols = ix.cols;
    cv::Mat strength(rows, cols, CV_64F, cv::Scalar(0));
    cv::Mat dirC(rows, cols, CV_64F, cv::Scalar(0));
    cv::Mat dirR(rows, cols, CV_64F, cv::Scalar(0));

    for (int r = 0; r < rows; ++r)
        for (int c = 0; c < cols; ++c)
        {
            const double xx = ixx.at<float>(r, c);
            const double xy = ixy.at<float>(r, c);
            const double yy = iyy.at<float>(r, c);
            const double tr = xx + yy;
            const double disc =
                std::sqrt(std::max(0.0, 0.25 * (xx - yy) * (xx - yy) + xy * xy));
            const double l1 = 0.5 * tr - disc;  // smaller
            const double l2 = 0.5 * tr + disc;  // larger
            // CIPLinesGauss.c sub_1810B765B：在 sub_1810B765B 中取
            // |特征值| 较大者为响应方向（v90），再乘以 ±1（light/dark）。
            // 各向异性/远离脊线处该特征值可能为另一支，使响应变号，
            // 这正是 HALCON 只在脊线附近产生种子/链的原因。
            const double lam =
                (std::fabs(l1) >= std::fabs(l2)) ? l1 : l2;
            const double s = light ? -lam : lam;
            if (!(s > 0.0))
                continue;
            double vc = 0.0, vr = 0.0;
            if (std::fabs(xy) > 1e-12)
            {
                vc = lam - yy;
                vr = xy;
            }
            else if (std::fabs(xx) >= std::fabs(yy))
            {
                vc = 1.0;
            }
            else
            {
                vr = 1.0;
            }
            const double n = std::sqrt(vc * vc + vr * vr);
            if (!(n > 0.0))
                continue;
            strength.at<double>(r, c) = s;
            dirC.at<double>(r, c) = vc / n;
            dirR.at<double>(r, c) = vr / n;
        }

    // 沿垂直于线的方向做非极大抑制。
    cv::Mat keep = cv::Mat::zeros(rows, cols, CV_8U);
    int dbgPos = 0, dbgNms = 0, dbgRidge = 0;
    for (int r = 0; r < rows; ++r)
        for (int c = 0; c < cols; ++c)
        {
            const double s = strength.at<double>(r, c);
            if (!(s > 0.0))
                continue;
            ++dbgPos;
            const double vc = dirC.at<double>(r, c), vr = dirR.at<double>(r, c);
            const double sf = sampleBilinear(strength, r + vr, c + vc);
            const double sb = sampleBilinear(strength, r - vr, c - vc);
            // 脊线判据：沿法线的一阶方向导数在两侧必须异号（过零点），
            // 或两侧都为 0（宽线平顶）。阶跃边缘在响应极大处的两侧梯度
            // 同号非零，据此拒绝；不再用固定 5 点四次宽度判据（它会
            // 误杀宽度 >4σ 的 BAR 线）。
            const double gm = sampleBilinear(ix64, r - vr, c - vc) * vc +
                              sampleBilinear(iy64, r - vr, c - vc) * vr;
            const double gp = sampleBilinear(ix64, r + vr, c + vc) * vc +
                              sampleBilinear(iy64, r + vr, c + vc) * vr;
            const double g0 =
                sampleBilinear(ix64, r, c) * vc + sampleBilinear(iy64, r, c) * vr;
            // 异号过零；或中心处 |g| 明显小于两侧（零陷/平顶）。
            const double am = std::fabs(gm), ap = std::fabs(gp);
            const bool ridge = (gm * gp <= 0.0) || (am < 1e-9) || (ap < 1e-9) ||
                               (std::fabs(g0) <= 0.5 * std::max(am, ap));
            if (s >= sf && s >= sb)
            {
                ++dbgNms;
                if (ridge)
                {
                    ++dbgRidge;
                    keep.at<uchar>(r, c) = 1;
                }
                else if (std::getenv("HV_LINES_DEBUG") && dbgNms < 40)
                    std::fprintf(stderr,
                                 "[rej] (%d,%d) gm=%g g0=%g gp=%g ratio=%g\n", r,
                                 c, gm, g0, gp,
                                 std::fabs(g0) / std::max(1e-9, std::max(std::fabs(gm), std::fabs(gp))));
            }
        }
    if (std::getenv("HV_LINES_DEBUG"))
        std::fprintf(stderr, "[keep] pos=%d nms=%d ridge=%d\n", dbgPos, dbgNms,
                     dbgRidge);

    // 滞后：高阈值种子 + 8 邻域低阈值生长。
    cv::Mat mask = cv::Mat::zeros(rows, cols, CV_8U);
    std::vector<cv::Point> stack;
    for (int r = 0; r < rows; ++r)
        for (int c = 0; c < cols; ++c)
            if (keep.at<uchar>(r, c) && strength.at<double>(r, c) > highEff)
            {
                mask.at<uchar>(r, c) = 1;
                stack.emplace_back(c, r);
            }
    for (size_t i = 0; i < stack.size(); ++i)
    {
        const int r = stack[i].y, c = stack[i].x;
        for (int dr = -1; dr <= 1; ++dr)
            for (int dc = -1; dc <= 1; ++dc)
            {
                const int rr = r + dr, cc = c + dc;
                if (rr < 0 || cc < 0 || rr >= rows || cc >= cols)
                    continue;
                if (!mask.at<uchar>(rr, cc) && keep.at<uchar>(rr, cc) &&
                    strength.at<double>(rr, cc) > low)
                {
                    mask.at<uchar>(rr, cc) = 1;
                    stack.emplace_back(cc, rr);
                }
            }
    }

    // HALCON 的链化不是骨架化后调用 gen_contours_skeleton_xld，而是在
    // 响应阈值区上做“种子 + 方向连续”的路径追踪（CIPLinesGauss.c
    // sub_1810B9440 调 sub_1810CA720）：
    //   · 种子 = 响应 > High 的像素，按响应降序处理；
    //   · 每个种子沿局部方向及其反向各走一趟，仅考虑方向表中与该方向
    //     相邻的 3 个邻域像素，且邻域方向与当前方向的夹角不超过 π/6；
    //   · 方向索引 d：0=下、1=右下、2=右、3=右上、4=上、5=左上、
    //     6=左、7=左下；方向取 λ1 特征向量的垂线（线切向），
    //     d = round((π/2 - atan2(t_dr, t_dc)) / (π/4))；
    //   · 已访问像素不再进入（交叉点由后续链的端点重复覆盖）。
    std::vector<std::vector<cv::Point>> traced;
    {
        // 方向表（CIPLinesGauss.c 0x1836F0020/0x1836F0024）：
        // 每个方向给出 3 个候选步长 (dr,dc)。
        static const int kSteps[8][3][2] = {
            {{1, 0}, {1, -1}, {1, 1}},   // 下
            {{1, 1}, {1, 0}, {0, 1}},    // 右下
            {{0, 1}, {1, 1}, {-1, 1}},   // 右
            {{-1, 1}, {0, 1}, {-1, 0}},  // 右上
            {{-1, 0}, {-1, 1}, {-1, -1}},// 上
            {{-1, -1}, {-1, 0}, {0, -1}},// 左上
            {{0, -1}, {-1, -1}, {1, -1}},// 左
            {{1, -1}, {0, -1}, {1, 0}},  // 左下
        };
        const double kPi = 3.14159265358979323846;
        // 线方向 = λ1 特征向量的垂线：t=(dr,dc)=(vc,-vr)。方向表中的
        // d 以 45° 为一档：0=下、2=右、4=上、6=左（行/列坐标）。
        std::vector<float> theta((size_t)rows * cols, 0.0f);
        for (int r = 0; r < rows; ++r)
            for (int c = 0; c < cols; ++c)
                theta[(size_t)r * cols + c] =
                    (float)std::atan2(dirC.at<double>(r, c),
                                      -dirR.at<double>(r, c));
        auto thetaAt = [&](int r, int c) { return theta[(size_t)r * cols + c]; };
        auto sectorOf = [&](float th) {
            int d = (int)std::lround((0.5 * kPi - th) * 4.0 / kPi);
            return ((d % 8) + 8) % 8;
        };
        auto foldPi = [&](double v) {
            v = std::fmod(std::fabs(v), kPi);
            return std::min(v, kPi - v);
        };
        cv::Mat visited = cv::Mat::zeros(rows, cols, CV_8U);
        // 追踪区域是正响应像素（不是 Low 滞后区）：HALCON 实测 Low 对输出
        // 区域无影响，行走仅由方向连续性约束（CIPLinesGauss.c
        // sub_1810CA720 的 π/6 判据）。
        auto inMask = [&](int r, int c) {
            return r >= 0 && c >= 0 && r < rows && c < cols &&
                   strength.at<double>(r, c) > 0.0 &&
                   !visited.at<uchar>(r, c);
        };
        auto walk = [&](cv::Point seed, int d0) {
            std::vector<cv::Point> path;
            path.push_back(seed);
            cv::Point cur = seed;
            int d = d0;
            const int maxSteps = rows * cols;
            for (int step = 0; step < maxSteps; ++step)
            {
                int bestR = -1, bestC = -1;
                double bestCost = 1e300;
                const float thCur = thetaAt(cur.y, cur.x);
                for (int k = 0; k < 3; ++k)
                {
                    const int rr = cur.y + kSteps[d][k][0];
                    const int cc = cur.x + kSteps[d][k][1];
                    if (!inMask(rr, cc))
                        continue;
                    const double dth =
                        foldPi((double)thetaAt(rr, cc) - (double)thCur);
                    if (dth > kPi / 6.0)
                        continue;
                    // 代价与 HALCON sub_1810CA720 一致：两个平面向量的
                    // 欧氏差 sqrt(Δa²+Δb²) + 角度罚项 2·Δθ（实测比
                    // |Δstrength| 更接近 golden 的链结构：9→10 链）。
                    const double dv = std::hypot(
                        dirR.at<double>(rr, cc) -
                            dirR.at<double>(cur.y, cur.x),
                        dirC.at<double>(rr, cc) -
                            dirC.at<double>(cur.y, cur.x));
                    const double cost = dv + 2.0 * dth;
                    if (cost < bestCost)
                    {
                        bestCost = cost;
                        bestR = rr;
                        bestC = cc;
                    }
                }
                if (bestR < 0)
                {
                    // 走到交叉点：HALCON 的链在已访问的交叉点处收尾，该点
                    // 同时属于多条链（BLOB 上中心 2×2 各出现 4 次）。
                    for (int k = 0; k < 3; ++k)
                    {
                        const int rr = cur.y + kSteps[d][k][0];
                        const int cc = cur.x + kSteps[d][k][1];
                        if (rr < 0 || cc < 0 || rr >= rows || cc >= cols ||
                            !visited.at<uchar>(rr, cc) ||
                            !(strength.at<double>(rr, cc) > 0.0))
                            continue;
                        path.emplace_back(cc, rr);
                        break;
                    }
                    break;
                }
                visited.at<uchar>(bestR, bestC) = 1;
                cur = cv::Point(bestC, bestR);
                path.push_back(cur);
                int nd = sectorOf(thetaAt(cur.y, cur.x));
                int diff = ((nd - d + 4) & 7) - 4;
                if (diff > 1)
                    nd = (d + 1) & 7;
                else if (diff < -1)
                    nd = (d - 1) & 7;
                d = nd;
            }
            return path;
        };

        std::vector<cv::Point> seeds; // (x=col, y=row)
        for (int r = 0; r < rows; ++r)
            for (int c = 0; c < cols; ++c)
                if (mask.at<uchar>(r, c) &&
                    strength.at<double>(r, c) > highEff)
                    seeds.emplace_back(c, r);
        std::stable_sort(seeds.begin(), seeds.end(),
                         [&](const cv::Point& a, const cv::Point& b) {
                             const double sa = strength.at<double>(a.y, a.x);
                             const double sb = strength.at<double>(b.y, b.x);
                             if (sa != sb)
                                 return sa > sb;
                             if (a.y != b.y)
                                 return a.y < b.y;
                             return a.x < b.x;
                         });
        if (std::getenv("HV_LINES_DEBUG"))
            std::fprintf(stderr, "[seeds] n=%zu high=%g\n", seeds.size(), highEff);
        for (const cv::Point& s : seeds)
        {
            if (visited.at<uchar>(s.y, s.x))
                continue;
            visited.at<uchar>(s.y, s.x) = 1;
            const int d0 = sectorOf(thetaAt(s.y, s.x));
            std::vector<cv::Point> a = walk(s, d0);
            std::vector<cv::Point> b = walk(s, (d0 + 4) & 7);
            std::vector<cv::Point> ch;
            ch.reserve(a.size() + b.size());
            // b 从种子出发反向行走；反转后最后一个点是种子（已在 a 首部）。
            for (size_t i = b.size(); i-- > 1;)
                ch.push_back(b[i]);
            for (const cv::Point& p : a)
                ch.push_back(p);
            if (ch.size() >= 2)
                traced.push_back(std::move(ch));
        }
    }
    if (std::getenv("HV_LINES_DEBUG"))
    {
        std::fprintf(stderr, "[trace] n=%zu sizes:", traced.size());
        for (const auto& ch : traced)
            std::fprintf(stderr, " %zu", ch.size());
        std::fprintf(stderr, "\n");
    }
    std::vector<XldCont> chains;
    chains.reserve(traced.size());
    for (const std::vector<cv::Point>& t : traced)
    {
        XldCont c;
        c.reserve(t.size());
        for (const cv::Point& p : t)
            c.push_back((float)p.x, (float)p.y);
        chains.push_back(std::move(c));
    }

    const bool wantWidth = (extractWidth == "true");
    const bool wantModel = wantWidth && (lineModel != "none");
    const double kPi = 3.14159265358979323846;
    const int modelId = (lineModel == "bar-shaped") ? 0
                        : (lineModel == "parabolic") ? 1
                                                     : 2;
    // 扫描响应图：梯度幅值 sqrt(gx^2+gy^2)（IPFGauss 的 amplitude 平面）。
    cv::Mat ampGrad(rows, cols, CV_32F);
    for (int r = 0; r < rows; ++r)
        for (int c = 0; c < cols; ++c)
        {
            const double gx = ix.at<float>(r, c);
            const double gy = iy.at<float>(r, c);
            ampGrad.at<float>(r, c) = (float)std::sqrt(gx * gx + gy * gy);
        }
    if (std::getenv("HV_LINES_DEBUG") && rows > 8)
    {
        std::fprintf(stderr, "[amp] row8 cols9..15:");
        for (int c = 9; c <= 15; ++c)
            std::fprintf(stderr, " %.4f", ampGrad.at<float>(8, c));
        std::fprintf(stderr, "\n[amp] ix row8 cols9..15:");
        for (int c = 9; c <= 15; ++c)
            std::fprintf(stderr, " %.4f", ix.at<float>(8, c));
        std::fprintf(stderr, "\n[amp] iy row8 cols9..15:");
        for (int c = 9; c <= 15; ++c)
            std::fprintf(stderr, " %.4f", iy.at<float>(8, c));
        std::fprintf(stderr, "\n");
    }

    std::vector<XldCont> out;
    for (const XldCont& ch : chains)
    {
        if (ch.size() < 2)
            continue;
        XldCont e;
        e.reserve(ch.size());
        std::vector<float> angles, responses, widthsL, widthsR, asyms, contrasts;
        angles.reserve(ch.size());
        responses.reserve(ch.size());
        widthsL.reserve(ch.size());
        widthsR.reserve(ch.size());

        for (size_t i = 0; i < ch.size(); ++i)
        {
            const int c = std::min(std::max((int)(ch.x(i) + 0.5f), 0), cols - 1);
            const int r = std::min(std::max((int)(ch.y(i) + 0.5f), 0), rows - 1);
            const double vc = dirC.at<double>(r, c), vr = dirR.at<double>(r, c);
            const double s0 = strength.at<double>(r, c);
            // 亚像素位置：CIPLinesGauss.c sub_1810B765B 的 Newton 步
            //   t = (Ix·s + Iy·c) / (Ixx·s² + 2Ixy·s·c + Iyy·c²)
            //   p = (x - s·t, y - c·t)，|s·t|、|c·t| ≤ 0.6 才接受。
            // (s,c) 为所选特征值对应的特征向量（本实现为 vc,vr）。
            const double gx = ix.at<float>(r, c);
            const double gy = iy.at<float>(r, c);
            const double xx = ixx.at<float>(r, c);
            const double xy = ixy.at<float>(r, c);
            const double yy = iyy.at<float>(r, c);
            const double den = xx * vc * vc + 2.0 * xy * vc * vr + yy * vr * vr;
            double t = 0.0;
            if (std::fabs(den) > 1e-12)
                t = (gx * vc + gy * vr) / den;
            double dx = t * vc, dy = t * vr;
            if (!(std::fabs(dx) <= 0.6 && std::fabs(dy) <= 0.6))
            {
                dx = 0.0;
                dy = 0.0;
            }
            e.push_back((float)(c - dx), (float)(r - dy));

            // 轮廓方向角（弧度，[0,2π)），与 HALCON 的 'angle' 一致：
            // 水平向右行进为 π。用相邻链点做中心差分。
            double dc = 0.0, dr = 0.0;
            if (i + 1 < ch.size())
            {
                dc = ch.x(i + 1) - ch.x(i);
                dr = ch.y(i + 1) - ch.y(i);
            }
            else
            {
                dc = ch.x(i) - ch.x(i - 1);
                dr = ch.y(i) - ch.y(i - 1);
            }
            double ang = std::atan2(dr, dc);
            if (ang < 0.0)
                ang += 2.0 * kPi;
            angles.push_back((float)ang);
            responses.push_back((float)s0);

            if (!wantWidth)
                continue;

            // 沿法线扫描响应（梯度幅值）的极大值，得到左右原始距离。
            // 法线 = 切线旋转 90°：(nr,nc) = (-dc,dr)/|t|。
            const double tl = std::sqrt(dr * dr + dc * dc);
            double dPlus = 0.0, dMinus = 0.0;
            bool wok = false;
            if (tl > 1e-12)
            {
                const double nr = -dc / tl, nc = dr / tl;
                const LineScan sc =
                    scanResponse(ampGrad, ch.y(i), ch.x(i), nr, nc, sigma);
                dPlus = sc.dPlus;
                dMinus = sc.dMinus;
                wok = sc.ok && dPlus > 0.0 && dMinus > 0.0;
            }
            widthsL.push_back(wok ? (float)dPlus : 0.0f);
            widthsR.push_back(wok ? (float)dMinus : 0.0f);
        }

        // 个别点（端点/交叉点）在 2.5σ 内找不到两侧极大值；用轮廓上最近的
        // 有效距离补齐，避免把整条线段的均值拉低。
        if (wantWidth && !widthsL.empty())
        {
            const int n = (int)widthsL.size();
            int last = -1;
            for (int i = 0; i < n; ++i)
                if (widthsL[i] > 0.0f && widthsR[i] > 0.0f)
                    last = i;
                else if (last >= 0)
                {
                    widthsL[i] = widthsL[last];
                    widthsR[i] = widthsR[last];
                }
            last = -1;
            for (int i = n - 1; i >= 0; --i)
                if (widthsL[i] > 0.0f && widthsR[i] > 0.0f)
                    last = i;
                else if (last >= 0)
                {
                    widthsL[i] = widthsL[last];
                    widthsR[i] = widthsR[last];
                }
            if (wantModel)
            {
                asyms.resize(n, 0.0f);
                contrasts.resize(n, 0.0f);
                for (int i = 0; i < n; ++i)
                {
                    const double dP = widthsL[i], dM = widthsR[i];
                    if (dP <= 0.0 || dM <= 0.0)
                        continue;
                    const float x = (float)((dP + dM) / sigma);
                    const float ratio =
                        (float)(std::min(dP, dM) / std::max(dP, dM));
                    const LineModelResult m =
                        lookupLineModel(modelId, x, ratio, sigma);
                    if (!m.valid)
                        continue;
                    // CIPLinesGauss.c sub_1810C29E0：左右宽度都为 field0*σ，
                    // field1 按距离较小侧取负号写入 asymmetry。
                    widthsL[i] = m.width;
                    widthsR[i] = m.width;
                    asyms[i] = (dP < dM) ? -m.asymmetry : m.asymmetry;
                    contrasts[i] = (float)lineContrast(
                        modelId, m.width, sigma, asyms[i], m.position,
                        responses[i]);
                }
            }
        }

        e.setPointAttrib("angle", angles);
        e.setPointAttrib("response", responses);
        if (wantWidth)
        {
            e.setPointAttrib("width_left", widthsL);
            e.setPointAttrib("width_right", widthsR);
            if (wantModel)
            {
                e.setPointAttrib("asymmetry", asyms);
                e.setPointAttrib("contrast", contrasts);
            }
        }
        out.push_back(std::move(e));
    }
    return out;
}

} // namespace hv
