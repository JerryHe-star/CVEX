#include "lines_gauss.h"

#include "deriv_core.h"
#include "line_model_tables.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <functional>
#include <stdexcept>
#include <string>
#include <vector>

namespace hv {

namespace {

// 环境变量诊断开关：每个进程只读一次。热循环里逐像素 getenv 会扫描
// 环境块（2 万+ 次），在 512² 图上占数十毫秒（edges_sub_pix 同类问题
// 见 doc/todo.md §G.24）。
const bool kLinesDebug = std::getenv("HV_LINES_DEBUG") != nullptr;
const bool kLinesTrace = std::getenv("HV_LINES_TRACE") != nullptr;
const bool kLinesDumpD = std::getenv("HV_LINES_DUMPD") != nullptr;
const bool kLinesDumpPlanes = std::getenv("HV_LINES_DUMPPLANES") != nullptr;
const bool kLinesDumpClass = std::getenv("HV_LINES_DUMPCLASS") != nullptr;
const bool kLinesDumpOut = std::getenv("HV_LINES_DUMPOUT") != nullptr;
const bool kLinesProf = std::getenv("HV_LINES_PROF") != nullptr;
const int kLinesNmsMode = [ ] {
    if (const char* e = std::getenv("HV_LG_NMS"))
        return std::atoi(e);
    return 0;
}();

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

/// 响应属性（CIPLinesGauss.c sub_1810CA0C0 → sub_1810CA100）：在亚像素点
/// 处对响应平面做 3×3 双三次/四次插值，公式与扫描的 v30 相同，但偏移量
/// 直接取点相对取整像素的小数部分 (fr,fc)，不做 Newton。
double nodeResponse(const cv::Mat& plane, int r0, int c0, double fr, double fc)
{
    const int rows = plane.rows, cols = plane.cols;
    double a[3][3];
    for (int dy = -1; dy <= 1; ++dy)
        for (int dx = -1; dx <= 1; ++dx)
            a[dy + 1][dx + 1] =
                plane.at<double>(scanMirror(r0 + dy, rows),
                                 scanMirror(c0 + dx, cols));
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
    const double e = 2.0 * a[0][1] - a[0][0] - a[0][2] + 2.0 * a[1][0] +
                     5.0 * a[1][1] + 2.0 * a[1][2] - a[2][0] +
                     2.0 * a[2][1] - a[2][2];
    return ((dR + d2R * fr + dRC * fc) * fr) +
           ((dC + d2C * fc) * fc) + e / 9.0;
}


/// 沿轮廓法线扫描响应图的极大值。返回左右两侧（法线正负方向）到极大值
/// 的距离（像素）。与 CIPLinesGauss.c sub_1810C01A0 的 3×3 模板 +
/// Newton/四次修正一致：
///   dR = (bottom-top)/6, dC = (right-left)/6,
///   d2R = (top-2middle+bottom)/6, d2C = (left-2middle+right)/6,
///   dRC = (corners)/4，然后旋转到 Hessian 主轴并做 Newton 步。
struct LineScan
{
    double dPlus = 0.0;   // 法线 +n 方向
    double dMinus = 0.0;  // 法线 -n 方向
    double respPlus = 0.0;  // 该侧响应最大值（C01A0 的 v142，初值 0）
    double respMinus = 0.0; // C01A0 的 v146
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
    static const bool dbg = kLinesDebug;
    if (dbg)
        std::fprintf(stderr, "[scan] r=%.2f c=%.2f n=(%.3f,%.3f) steps=%d offs=%zu\n",
                     r, c, nr, nc, steps, offs.size());

    for (int s = 1; s >= -1; s -= 2)
    for (size_t oi = 0; oi < offs.size(); ++oi)
    {
        const cv::Point2i& o = offs[oi];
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
        // 3×3 模板按 HALCON 的 float 分组顺序求和（CIPLinesGauss.c 508-544），
        // 使对称交叉点处 d2R/d2C 在 float 下严格相等（见下方特征向量注释）。
        const float a00 = (float)a[0][0], a01 = (float)a[0][1],
                    a02 = (float)a[0][2];
        const float a10 = (float)a[1][0], a11 = (float)a[1][1],
                    a12 = (float)a[1][2];
        const float a20 = (float)a[2][0], a21 = (float)a[2][1],
                    a22 = (float)a[2][2];
        const float ftop = (a00 + a01) + a02;
        const float fmidRow = (a10 + a11) + a12;
        const float fmidCol = (a01 + a11) + a21;
        const float fbot = (a20 + a21) + a22;
        const float flef = (a00 + a10) + a20;
        const float frig = (a02 + a12) + a22;
        const float k6 = 1.0f / 6.0f;
        const float fdR = (fbot - ftop) * k6;
        const float fdC = (frig - flef) * k6;
        const float fd2R = ((ftop - fmidRow) - fmidRow + fbot) * k6;
        const float fd2C = ((flef - fmidCol) - fmidCol + frig) * k6;
        const float fdRC = ((a00 - a02) - a20 + a22) * 0.25f;
        const double top = ftop, midRow = fmidRow, midCol = fmidCol;
        const double bot = fbot, lef = flef, rig = frig;
        const double dR = fdR, dC = fdC, d2R = fd2R, d2C = fd2C, dRC = fdRC;
        // 四次项（CIPLinesGauss.c 593-598）。
        const double e = 2.0 * a[0][1] - a[0][0] - a[0][2] + 2.0 * a[1][0] +
                         5.0 * a[1][1] + 2.0 * a[1][2] - a[2][0] +
                         2.0 * a[2][1] - a[2][2];

        // HALCON 在 float 中做特征向量旋转（CIPLinesGauss.c 525-574）。在对
        // 称交叉点处 double 会看到 d2R≠d2C 的 1e-13 残差，使 q≠0、两个方向
        // 分量相差 1 ulp；float 下 h2-h1 恰为 0 → q=0、两分量相等 → 中心
        // 样本的距离精确抵消为 0（BLOB (4,4)/(2.97,4.05) 的宽度补齐依赖此点）。
        float fh1 = (float)(2.0 * d2R), fh2 = (float)(2.0 * d2C);
        // 近各向同性（|h2-h1| 在 float 末位内）：HALCON 的 float 模板在对称
        // 交叉点得到 h1==h2、q=0；本实现的响应平面与 HALCON 有 ~1e-6 的
        // 浮点次序差，会留下 1 ulp 的不对称，使 q≠0、中心样本距离不抵消。
        // 这里把差值在 ~8 ulp 内的情况视为相等（BLOB (4,4) 的宽度补齐依赖）。
        if (std::fabs(fh2 - fh1) <=
            8.0f * std::numeric_limits<float>::epsilon() *
                std::max(std::fabs(fh1), std::fabs(fh2)))
            fh1 = fh2 = 0.5f * (fh1 + fh2);
        float cr = 1.0f, cc2 = 0.0f;
        if (fdRC != 0.0f)
        {
            const float q = ((fh2 - fh1) * 0.5f) / fdRC;
            const float m = std::fabs(q) - std::sqrt(q * q + 1.0f);
            const float w = (q < 0.0f) ? m : -m;
            const float s = w * w + 1.0f;
            const float inv = 1.0f / std::sqrt(s);
            fh1 -= w * fdRC;
            fh2 += w * fdRC;
            cr = (-0.5f * inv) * (s * inv * inv - 3.0f);
            cc2 = w * cr;
        }
        double h1 = (double)fh1, h2 = (double)fh2;
        // v118 作用于行方向，v117 作用于列方向（CIPLinesGauss.c 564-574）。
        double v118 = (double)cr, v117 = -(double)cc2;
        double h;
        if (std::fabs(h1) <= std::fabs(h2))
        {
            h = h2;
            v118 = (double)cc2;
            v117 = (double)cr;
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
        // HALCON 在 float 中计算投影距离（v122）：用 float 的 v118/v117/v119
        // 相乘得到 v120/v121，中心样本处两项的乘积精确抵消为 0，使该侧距离
        // 保持 0（无效），这是补齐时判定“交叉点/端点”的依据；若用 double
        // 计算 dr/dc 再转 float，会留下 ~5e-7 的残差而漏判（BLOB (4,4)）。
        const float fwr = (float)r, fwc = (float)c, fnr = (float)nr,
                    fnc = (float)nc;
        const float fdt = (float)dt;
        const float fdr = (float)v118 * fdt;
        const float fdc = (float)v117 * fdt;
        const float fa = (fwr - (float)rr) - fdr;
        const float fb = (fwc - (float)cc) - fdc;
        const double dist = (double)(fa * fnr + fb * fnc);
        if (dbg)
            std::fprintf(stderr,
                         "  o=(%d,%d) h=%.9g dt=(%.9g,%.9g) resp=%.9g "
                         "dist=%.9g\n",
                         o.x, o.y, h, dr, dc, resp, dist);
        // 每侧取响应最大处的距离（CIPLinesGauss.c 599-615）。侧响应数组
        // 以 0 初始化，只有 resp > 当前最大值时才更新距离；因此整侧响应
        // 非正时该侧距离保持 0（无效）。
        if (s > 0)
        {
            if (resp > bestPlus)
            {
                bestPlus = resp;
                out.dPlus = std::fabs(dist);
                havePlus = true;
            }
        }
        else
        {
            if (resp > bestMinus)
            {
                bestMinus = resp;
                out.dMinus = std::fabs(dist);
                haveMinus = true;
            }
        }
    }
    out.respPlus = bestPlus;
    out.respMinus = bestMinus;
    out.ok = havePlus && haveMinus;
    return out;
}

// CIPLinesGauss.c sub_1810C430E（complete junctions）：把 mask 数组中为 0
// 的连续区间沿轮廓弧长插值补齐；aux 数组在同一下标用同一插值参数。
//   前导区间取右侧首个有效值；尾随区间取左侧最后一个有效值；
//   内部区间按弧长比例 t 线性插值（值与掩膜同为 (1-t)*a + t*b）。
void completeRuns(std::vector<float>& mask, std::vector<float>* aux1,
                       std::vector<float>* aux2, const std::vector<float>& arc)
{
    const int n = (int)mask.size();
    int i = 0;
    while (i < n)
    {
        if (mask[(size_t)i] != 0.0f)
        {
            ++i;
            continue;
        }
        int j = i;
        while (j < n && mask[(size_t)j] == 0.0f)
            ++j;
        const int prev = i - 1, next = j;
        if (prev < 0 && next >= n)
            break;  // 全为 0，无法插值
        if (prev < 0)
        {
            for (int k = i; k < j; ++k)
            {
                mask[(size_t)k] = mask[(size_t)next];
                if (aux1) (*aux1)[(size_t)k] = (*aux1)[(size_t)next];
                if (aux2) (*aux2)[(size_t)k] = (*aux2)[(size_t)next];
            }
        }
        else if (next >= n)
        {
            for (int k = i; k < j; ++k)
            {
                mask[(size_t)k] = mask[(size_t)prev];
                if (aux1) (*aux1)[(size_t)k] = (*aux1)[(size_t)prev];
                if (aux2) (*aux2)[(size_t)k] = (*aux2)[(size_t)prev];
            }
        }
        else
        {
            const float span = arc[(size_t)next] - arc[(size_t)prev];
            for (int k = i; k < j; ++k)
            {
                const float t = (span != 0.0f)
                                    ? (arc[(size_t)k] - arc[(size_t)prev]) / span
                                    : 0.0f;
                mask[(size_t)k] = mask[(size_t)prev] * (1.0f - t) +
                                  mask[(size_t)next] * t;
                if (aux1)
                    (*aux1)[(size_t)k] = (*aux1)[(size_t)prev] * (1.0f - t) +
                                         (*aux1)[(size_t)next] * t;
                if (aux2)
                    (*aux2)[(size_t)k] = (*aux2)[(size_t)prev] * (1.0f - t) +
                                         (*aux2)[(size_t)next] * t;
            }
        }
        i = j;
    }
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

    // 阶段耗时诊断（HV_LINES_PROF=1，默认关闭；与结果无关）。
    const auto profClock = [] { return std::chrono::steady_clock::now(); };
    const auto profT0 = profClock();
    auto profMs = [&](const char* what, decltype(profClock()) t) {
        if (!kLinesProf)
            return;
        const double ms =
            std::chrono::duration<double, std::milli>(profClock() - t).count();
        std::fprintf(stderr, "[lines.prof] %-8s %.1f ms\n", what, ms);
    };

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
    profMs("deriv", profT0);
    const auto profHess = profClock();

    // 双精度梯度用于脊线判据（sampleBilinear 取 double）。
    cv::Mat ix64, iy64;
    ix.convertTo(ix64, CV_64F);
    iy.convertTo(iy64, CV_64F);

    const int rows = ix.rows, cols = ix.cols;
    cv::Mat strength(rows, cols, CV_64F, cv::Scalar(0));
    cv::Mat dirC(rows, cols, CV_64F, cv::Scalar(0));
    cv::Mat dirR(rows, cols, CV_64F, cv::Scalar(0));
    // 逐像素亚像素点（sub_1810B765B 的 outX/outY 平面）：walk 的移动代价
    // 用的是点间距离，不是方向向量差。
    cv::Mat ptX(rows, cols, CV_64F, cv::Scalar(0));
    cv::Mat ptY(rows, cols, CV_64F, cv::Scalar(0));

    // 逐像素 Hessian 分解：每行写入独立元素，可安全按行并行。
    // 512² 真实图上这段约占 lines_gauss 总耗时的 1/4（其余是 5 次
    // derivateGauss 与宽度阶段）。
#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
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
            // Newton 亚像素点（sub_1810B765B 的 outX/outY）。注意
            // HALCON 的 (v95,v94) 与我们的 (dirC,dirR) 对应关系：X 偏移
            // 用 dirR、Y 偏移用 dirC（2026-11-23 用倾斜高斯线条的
            // 内部平面 a8/a9 逐值验证，max 0）。
            {
                const double vcn = vc / n, vrn = vr / n;
                const double gx = ix.at<float>(r, c);
                const double gy = iy.at<float>(r, c);
                const double den = xx * vcn * vcn + 2.0 * xy * vcn * vrn +
                                   yy * vrn * vrn;
                double t = 0.0;
                if (std::fabs(den) > 1e-12)
                    t = (gx * vcn + gy * vrn) / den;
                ptX.at<double>(r, c) = (double)c - t * vrn;
                ptY.at<double>(r, c) = (double)r - t * vcn;
            }
        }

    // 沿垂直于线的方向做非极大抑制。
    profMs("hess", profHess);
    const auto profNms = profClock();
    if (kLinesDumpD && rows <= 16 && cols <= 16)
    {
        for (int r = 0; r < rows; ++r)
            for (int c = 0; c < cols; ++c)
                std::fprintf(stderr, "[d] %d %d %.9g %.9g %.9g %.9g %.9g\n", r, c,
                             ix.at<float>(r, c), iy.at<float>(r, c),
                             ixx.at<float>(r, c), ixy.at<float>(r, c),
                             iyy.at<float>(r, c));
    }
    cv::Mat keep = cv::Mat::zeros(rows, cols, CV_8U);
    if (kLinesDumpPlanes && rows <= 16 && cols <= 16)
    {
        for (int r = 0; r < rows; ++r)
            for (int c = 0; c < cols; ++c)
                if (strength.at<double>(r, c) > 0.0)
                    std::fprintf(stderr,
                                 "[pl] %d %d s=%.9g dc=%.9g dr=%.9g px=%.9g py=%.9g\n",
                                 r, c, strength.at<double>(r, c),
                                 dirC.at<double>(r, c), dirR.at<double>(r, c),
                                 ptX.at<double>(r, c), ptY.at<double>(r, c));
    }
    int dbgPos = 0, dbgNms = 0, dbgRidge = 0;
    // 逐像素 NMS + 脊线判据：写入 keep[r][c] 与线程私有计数（调试输出
    // 仅在 HV_LINES_DEBUG 下发生；此时计数存在竞争，只用于人工排查）。
#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
    for (int r = 0; r < rows; ++r)
        for (int c = 0; c < cols; ++c)
        {
            const double s = strength.at<double>(r, c);
            if (!(s > 0.0))
                continue;
            if (kLinesDebug)
                ++dbgPos; // 仅调试统计（并行下为近似值）
            const double vc = dirC.at<double>(r, c), vr = dirR.at<double>(r, c);
            const int nmsMode = kLinesNmsMode;
            double sf = 0.0, sb = 0.0;
            if (nmsMode == 2 || nmsMode == 3)
            {
                // 把法线量化到 8/±4 方向，直接取整像素比较。
                double ang = std::atan2(vr, vc);
                const int nDir = (nmsMode == 3) ? 4 : 8;
                const int k = (int)std::lround(ang / (3.14159265358979323846 /
                                                  (double)nDir));
                const double step = 3.14159265358979323846 / (double)nDir * k;
                const int dr = (int)std::lround(std::sin(step));
                const int dc = (int)std::lround(std::cos(step));
                const int rr = r + dr, cc = c + dc;
                const int rr2 = r - dr, cc2 = c - dc;
                if (rr < 0 || rr >= rows || cc < 0 || cc >= cols ||
                    rr2 < 0 || rr2 >= rows || cc2 < 0 || cc2 >= cols)
                    continue;
                sf = strength.at<double>(rr, cc);
                sb = strength.at<double>(rr2, cc2);
            }
            else if (nmsMode == 4)
            {
                sf = sampleBilinear(strength, r + 0.5 * vr, c + 0.5 * vc);
                sb = sampleBilinear(strength, r - 0.5 * vr, c - 0.5 * vc);
            }
            else
            {
                sf = sampleBilinear(strength, r + vr, c + vc);
                sb = sampleBilinear(strength, r - vr, c - vc);
            }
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
            const bool nmsOk =
                (nmsMode == 1) ? true : (s >= sf && s >= sb);
            if (nmsOk)
            {
                if (kLinesDebug)
                    ++dbgNms;
                if (ridge)
                {
                    if (kLinesDebug)
                        ++dbgRidge;
                    keep.at<uchar>(r, c) = 1;
                }
                else if (kLinesDebug)
                {
                    static thread_local int rejPrinted = 0;
                    if (rejPrinted < 40)
                    {
                        ++rejPrinted;
                        std::fprintf(
                            stderr, "[rej] (%d,%d) gm=%g g0=%g gp=%g ratio=%g\n",
                            r, c, gm, g0, gp,
                            std::fabs(g0) /
                                std::max(1e-9, std::max(std::fabs(gm),
                                                        std::fabs(gp))));
                    }
                }
            }
        }
    if (kLinesDebug)
        std::fprintf(stderr, "[keep] pos=%d nms=%d ridge=%d\n", dbgPos, dbgNms,
                     dbgRidge);
    if (kLinesDumpClass && rows <= 16 && cols <= 16)
    {
        for (int r = 0; r < rows; ++r)
        {
            std::fprintf(stderr, "[class] ");
            for (int c = 0; c < cols; ++c)
            {
                int cls = 0;
                if (keep.at<uchar>(r, c))
                    cls = strength.at<double>(r, c) > high ? 2 : 1;
                std::fprintf(stderr, "%d ", cls);
            }
            std::fprintf(stderr, "\n");
        }
    }

    // 滞后：高阈值种子 + 8 邻域低阈值生长。
    profMs("nms", profNms);
    const auto profHyst = profClock();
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
    profMs("hyst", profHyst);
    const auto profChain = profClock();

    // ------------------------------------------------------------------
    // HALCON CIPLinesGauss.c sub_1810B9440/1810CA720 链化（逐值复刻）
    //
    // 证据（_work/rt_probe/gauss_probe 的 probe_hook_lwalk2 / probe_veh /
    // probe_walkdump，2026-11-24）：
    //   · 分类图 a4（walk 参数 4）= keep ? (response>High ? 2 : 1) : 0；
    //     BLOB/STEP 上与本实现逐像素一致。
    //   · 种子 = a4==2 的像素，按响应降序 HQSort（0x7F8660 反汇编复刻：
    //     mid=(n-1)/2；先比较(mid,first)、再比较(last,mid)决定轴；
    //     以轴值的双指针划分；子区间 <=5 用插入排序）。
    //   · 方向：theta=modpi(atan2(a6,-a7))，a6=dirR、a7=dirC；
    //     q=floor(4/pi*theta+0.5)∈{0..4}；pass1 d=q，pass2 d=(q+4)%8。
    //   · 移动表 0x36F0020（3 候选）、owner 表 0x36EFFA0（2 邻域）。
    //   · 代价 = 点平面欧氏距离 + 角差 min(|dθ|,π-|dθ|)。
    //   · 所有权：种子与每步预标记 owner 表邻域（夹角<π/6）；
    //     走到他人像素：在对方链点列中找同点→记录合并；找不到→把
    //     对方最近点复制进本链（merge copy）并结束该 pass。
    //   · 每个种子两遍相反方向：pass2 先反转点列再续走。
    //   · 记录 {owner,hitter,idx} 排序后把 owner 链在 idx 处切开。
    // ------------------------------------------------------------------
    std::vector<std::vector<cv::Point>> traced;
    std::vector<std::vector<float>> tracedAng;
    std::vector<int> tracedStatus;
    {
        const float kPiF = 3.14159274f;
        const double kPiD = 3.14159265358979323846;
        static const int kSteps[8][3][2] = {
            {{1, 0}, {1, -1}, {1, 1}},   {{1, 1}, {1, 0}, {0, 1}},
            {{0, 1}, {1, 1}, {-1, 1}},   {{-1, 1}, {0, 1}, {-1, 0}},
            {{-1, 0}, {-1, 1}, {-1, -1}},{{-1, -1}, {-1, 0}, {0, -1}},
            {{0, -1}, {-1, -1}, {1, -1}},{{1, -1}, {0, -1}, {1, 0}}};
        static const int kOwner[8][2][2] = {
            {{0, 1}, {0, -1}},   {{-1, 1}, {1, -1}}, {{-1, 0}, {1, 0}},
            {{-1, -1}, {1, 1}},  {{0, -1}, {0, 1}},  {{1, -1}, {-1, 1}},
            {{1, 0}, {-1, 0}},   {{1, 1}, {-1, -1}}};

        const size_t np = (size_t)rows * cols;
        std::vector<unsigned char> cls(np, 0);
        std::vector<float> th(np, 0.f);
        std::vector<unsigned char> qv(np, 0);
        std::vector<float> wY(np, 0.f), wX(np, 0.f);
        std::vector<int> seedRank(np, -1);
        // 分类图 + walk 点平面 + 方向码：逐像素独立，按行并行。
#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
        for (int r = 0; r < rows; ++r)
            for (int c = 0; c < cols; ++c)
            {
                const size_t p = (size_t)r * cols + c;
                if (!keep.at<uchar>(r, c))
                    continue;
                const double s = strength.at<double>(r, c);
                if (s > highEff)
                    cls[p] = 2;
                else if (s > low)
                    cls[p] = 1;
                if (!(s > 0.0))
                    continue;
                const double vc = dirC.at<double>(r, c);
                const double vr = dirR.at<double>(r, c);
                const double gx = ix.at<float>(r, c);
                const double gy = iy.at<float>(r, c);
                const double xx = ixx.at<float>(r, c);
                const double xy = ixy.at<float>(r, c);
                const double yy = iyy.at<float>(r, c);
                const double den =
                    xx * vc * vc + 2.0 * xy * vc * vr + yy * vr * vr;
                double t = 0.0;
                if (std::fabs(den) > 1e-12)
                    t = (gx * vc + gy * vr) / den;
                // walk 点平面 a8/a9 = (Y=r-t*dirR, X=c-t*dirC)。
                wY[p] = (float)((double)r - t * vr);
                wX[p] = (float)((double)c - t * vc);
                // theta=modpi(atan2(dirR,-dirC))，q=round(theta/(pi/4))。
                float a6 = (float)vr, a7 = (float)vc;
                float tg = std::atan2(a6, -a7);
                if (tg < 0.f)
                    tg += 2.f * kPiF;
                if (tg >= kPiF)
                    tg -= kPiF;
                th[p] = tg;
                int q = (int)std::floor(4.0 * (double)tg / kPiD + 0.5);
                if (q < 0)
                    q = 0;
                if (q > 4)
                    q = 4;
                qv[p] = (unsigned char)q;
            }

        // --- HQSort（响应降序；tie 顺序与 HALCON 一致） ---
        struct Seed
        {
            int r, c;
            float v;
        };
        std::vector<Seed> seeds;
        for (int r = 0; r < rows; ++r)
            for (int c = 0; c < cols; ++c)
                if (cls[(size_t)r * cols + c] == 2)
                    seeds.push_back({r, c, (float)strength.at<double>(r, c)});
        // 诊断：把 cls 图（a4）与响应（a5）写成与 probe_lwalk_img 同格式的
        // 文本，用于与 HALCON 链化函数的真实入参逐像素对拍。
        if (const char* pref = std::getenv("HV_LINES_DUMPMAP"))
        {
            char fn[512];
            std::snprintf(fn, sizeof fn, "%s_a4.txt", pref);
            if (FILE* o = std::fopen(fn, "w"))
            {
                std::fprintf(o, "%d %d\n", cols, rows);
                for (int r = 0; r < rows; ++r)
                {
                    for (int c = 0; c < cols; ++c)
                        std::fprintf(o, "%d ",
                                     (int)cls[(size_t)r * cols + c]);
                    std::fprintf(o, "\n");
                }
                std::fclose(o);
            }
            std::snprintf(fn, sizeof fn, "%s_a5.txt", pref);
            if (FILE* o = std::fopen(fn, "w"))
            {
                std::fprintf(o, "%d %d\n", cols, rows);
                for (int r = 0; r < rows; ++r)
                {
                    for (int c = 0; c < cols; ++c)
                        std::fprintf(o, "%.9g ",
                                     strength.at<double>(r, c));
                    std::fprintf(o, "\n");
                }
                std::fclose(o);
            }
            // keep = NMS ∩ 脊线判据（本实现的近似），用于与 HALCON 的 cls
            // 支持集直接对比。
            std::snprintf(fn, sizeof fn, "%s_keep.txt", pref);
            if (FILE* o = std::fopen(fn, "w"))
            {
                std::fprintf(o, "%d %d\n", cols, rows);
                for (int r = 0; r < rows; ++r)
                {
                    for (int c = 0; c < cols; ++c)
                        std::fprintf(o, "%d ",
                                     keep.at<uchar>(r, c) ? 1 : 0);
                    std::fprintf(o, "\n");
                }
                std::fclose(o);
            }
            // 分解出 NMS-only 与 ridge-only，用于定位 HALCON 支持集到底等于
            // 哪一个谓词（串行重算，仅诊断路径）。
            std::snprintf(fn, sizeof fn, "%s_nms.txt", pref);
            FILE* on = std::fopen(fn, "w");
            std::snprintf(fn, sizeof fn, "%s_ridge.txt", pref);
            FILE* orr = std::fopen(fn, "w");
            if (on && orr)
            {
                std::fprintf(on, "%d %d\n", cols, rows);
                std::fprintf(orr, "%d %d\n", cols, rows);
                for (int r = 0; r < rows; ++r)
                {
                    for (int c = 0; c < cols; ++c)
                    {
                        const double s = strength.at<double>(r, c);
                        int isN = 0, isR = 0;
                        if (s > 0.0)
                        {
                            const double vc = dirC.at<double>(r, c);
                            const double vr = dirR.at<double>(r, c);
                            const double sf =
                                sampleBilinear(strength, r + vr, c + vc);
                            const double sb =
                                sampleBilinear(strength, r - vr, c - vc);
                            isN = (s >= sf && s >= sb) ? 1 : 0;
                            const double gm =
                                sampleBilinear(ix64, r - vr, c - vc) * vc +
                                sampleBilinear(iy64, r - vr, c - vc) * vr;
                            const double gp =
                                sampleBilinear(ix64, r + vr, c + vc) * vc +
                                sampleBilinear(iy64, r + vr, c + vc) * vr;
                            const double g0 =
                                sampleBilinear(ix64, r, c) * vc +
                                sampleBilinear(iy64, r, c) * vr;
                            const double am = std::fabs(gm);
                            const double ap = std::fabs(gp);
                            isR = (gm * gp <= 0.0) || (am < 1e-9) ||
                                          (ap < 1e-9) ||
                                          (std::fabs(g0) <= 0.5 * std::max(am, ap))
                                      ? 1
                                      : 0;
                        }
                        std::fprintf(on, "%d ", isN);
                        std::fprintf(orr, "%d ", isR);
                    }
                    std::fprintf(on, "\n");
                    std::fprintf(orr, "\n");
                }
            }
            if (on)
                std::fclose(on);
            if (orr)
                std::fclose(orr);
            // 亚像素点平面与 Hessian 行列式：用于检验“细分点归属本像素”
            // 这类 HALCON 可能的判据。
            const char* extra[3] = {"ptx", "pty", "det"};
            for (int ei = 0; ei < 3; ++ei)
            {
                std::snprintf(fn, sizeof fn, "%s_%s.txt", pref, extra[ei]);
                FILE* oe = std::fopen(fn, "w");
                if (!oe)
                    continue;
                std::fprintf(oe, "%d %d\n", cols, rows);
                for (int r = 0; r < rows; ++r)
                {
                    for (int c = 0; c < cols; ++c)
                    {
                        double v = 0.0;
                        if (ei == 0)
                            v = ptX.at<double>(r, c);
                        else if (ei == 1)
                            v = ptY.at<double>(r, c);
                        else
                        {
                            const double xx = ixx.at<float>(r, c);
                            const double xy = ixy.at<float>(r, c);
                            const double yy = iyy.at<float>(r, c);
                            v = xx * yy - xy * xy;
                        }
                        std::fprintf(oe, "%.9g ", v);
                    }
                    std::fprintf(oe, "\n");
                }
                std::fclose(oe);
            }
        }
        if (kLinesProf)
        {
            size_t keepPx = 0;
            for (size_t i = 0; i < np; ++i)
                if (keep.data[i])
                    ++keepPx;
            std::fprintf(stderr, "[lines.prof] seeds=%zu keepPx=%zu\n",
                         seeds.size(), keepPx);
        }
        {
            // 与 0x7F8660 一致的显式栈版本（LIFO；先压较大的区间、
            // 继续处理较小的一侧）。
            std::vector<std::pair<int, int>> stk;
            if (!seeds.empty())
                stk.emplace_back(0, (int)seeds.size() - 1);
            while (!stk.empty())
            {
                int lo = stk.back().first, hi = stk.back().second;
                stk.pop_back();
                if (hi - lo + 1 <= 5)
                {
                    for (int k = lo + 1; k <= hi; ++k)
                    {
                        Seed v = seeds[k];
                        int m = k - 1;
                        while (m >= lo && v.v > seeds[m].v)
                        {
                            seeds[m + 1] = seeds[m];
                            --m;
                        }
                        seeds[m + 1] = v;
                    }
                    continue;
                }
                const int n = hi - lo + 1;
                const int mid = lo + (n - 1) / 2;
                if (seeds[mid].v > seeds[lo].v)
                    std::swap(seeds[lo], seeds[mid]);
                if (seeds[hi].v > seeds[mid].v)
                    std::swap(seeds[hi], seeds[mid]);
                // 标量 HQSort 0x7F96E0 的 median-of-3 为三次比较交换
                // （AVX 版 0x7F8660 为两次；本机走标量分支）。
                if (seeds[mid].v > seeds[lo].v)
                    std::swap(seeds[lo], seeds[mid]);
                const float pivot = seeds[mid].v;
                int i = lo + 1, j = hi - 1;
                while (true)
                {
                    while (seeds[i].v > pivot)
                        ++i;
                    while (pivot > seeds[j].v)
                        --j;
                    if (i > j)
                        break;
                    std::swap(seeds[i], seeds[j]);
                    ++i;
                    --j;
                }
                const int ls = j - lo, rs = hi - i;
                if (ls > rs)
                {
                    stk.emplace_back(lo, j);
                    stk.emplace_back(i, hi);
                }
                else
                {
                    stk.emplace_back(i, hi);
                    stk.emplace_back(lo, j);
                }
            }
        }
        for (size_t i = 0; i < seeds.size(); ++i)
            seedRank[(size_t)seeds[i].r * cols + seeds[i].c] = (int)i;
        if (kLinesTrace)
        {
            std::fprintf(stderr, "[seeds]");
            for (const Seed& sd : seeds)
                std::fprintf(stderr, " (%d,%d,%.9g)", sd.r, sd.c, sd.v);
            std::fprintf(stderr, "\n");
        }

        // --- walk ---
        struct Rec
        {
            int owner, hitter, idx;
        };
        std::vector<int> ownerM(np, 0);
        std::vector<char> processed(seeds.size(), 0);
        std::vector<std::vector<int>> chainPix;
        std::vector<std::vector<float>> chainAng;
        std::vector<int> chainStatus;
        std::vector<Rec> recs;

        // 角度属性（CIPLinesGauss.c sub_1810CD600 4370-4385/4700-4760）：
        // 每点 angle = wrap2pi(modpi(theta) + pi/2)，种子的角度作为起点；
        // 后续点的 modpi 结果若加 pi 更接近前一点的角度则翻转（平局取 +pi）。
        auto thAngle = [&](int p) {
            float a = th[(size_t)p] + 1.5707963267948966f;
            while (a >= 6.2831853071795865f)
                a -= 6.2831853071795865f;
            while (a < 0.f)
                a += 6.2831853071795865f;
            return a;
        };
        auto circD = [](float a, float b) {
            float dd = std::fabs(a - b);
            return dd < 3.1415926535897932f ? dd
                                           : 6.2831853071795865f - dd;
        };
        auto pushAngle = [&](std::vector<float>& A, int p) {
            float a = thAngle(p);
            if (!A.empty() && circD(a + 3.1415926535897932f, A.back()) <=
                                  circD(a, A.back()))
                a += 3.1415926535897932f;
            while (a >= 6.2831853071795865f)
                a -= 6.2831853071795865f;
            A.push_back(a);
        };

        auto inRegion = [&](int r, int c) {
            return r >= 0 && c >= 0 && r < rows && c < cols &&
                   cls[(size_t)r * cols + c] != 0;
        };
        auto adiff = [&](float a, float b) {
            float d = std::fabs(a - b);
            return d < kPiF / 2.f ? d : kPiF - d;
        };
        auto adjustD = [&](int q, int d) {
            switch (q)
            {
            case 0: return (d >= 3 && d <= 5) ? 4 : d;
            case 1: return (d >= 4 && d <= 6) ? 5 : d;
            case 2: return (d >= 4 && d <= 7) ? 6 : d;
            case 3: return (d == 0 || d >= 6) ? 7 : d;
            case 4: return (d <= 1 || d == 7) ? 0 : d;
            default: return d;
            }
        };

        for (size_t si = 0; si < seeds.size(); ++si)
        {
            if (processed[si])
                continue;
            const int sr = seeds[si].r, sc = seeds[si].c;
            const int slot = (int)chainPix.size();
            const int cid = slot + 1;
            std::vector<int> P;
            std::vector<float> A;
            ownerM[(size_t)sr * cols + sc] = cid;
            processed[si] = 1;
            const float ths = th[(size_t)sr * cols + sc];
            const int qs = qv[(size_t)sr * cols + sc];
            for (int k = 0; k < 2; ++k)
            {
                const int rr = sr + kOwner[qs][k][0];
                const int cc = sc + kOwner[qs][k][1];
                if (!inRegion(rr, cc))
                    continue;
                if (adiff(ths, th[(size_t)rr * cols + cc]) < kPiF / 6.f)
                {
                    ownerM[(size_t)rr * cols + cc] = cid;
                    const int rk = seedRank[(size_t)rr * cols + cc];
                    if (rk >= 0)
                        processed[rk] = 1;
                }
            }
            int status = 1;
            bool disc = false;
            P.push_back((int)((size_t)sr * cols + sc));
            A.push_back(thAngle((int)((size_t)sr * cols + sc)));
            for (int pass = 1; pass <= 2 && !disc; ++pass)
            {
                if (pass == 2)
                {
                    std::reverse(P.begin(), P.end());
                    std::reverse(A.begin(), A.end());
                }
                int d = (pass == 1) ? qs : ((qs + 4) & 7);
                int cur = (int)((size_t)sr * cols + sc);
                float thc = ths;
                int guard = rows * cols * 4 + 16;
                while (guard-- > 0)
                {
                    const int qc = qv[(size_t)cur];
                    d = adjustD(qc, d);
                    int best = -1;
                    float bestCost = 3.402823466e38f;
                    for (int k = 0; k < 3; ++k)
                    {
                        const int rr = cur / cols + kSteps[d][k][0];
                        const int cc = cur % cols + kSteps[d][k][1];
                        if (!inRegion(rr, cc))
                            continue;
                        const size_t nb = (size_t)rr * cols + cc;
                        const float dy = wY[nb] - wY[(size_t)cur];
                        const float dx = wX[nb] - wX[(size_t)cur];
                        const float cost =
                            std::sqrt(dy * dy + dx * dx) + adiff(thc, th[nb]);
                        if (cost < bestCost)
                        {
                            bestCost = cost;
                            best = (int)nb;
                        }
                    }
                    for (int k = 0; k < 2; ++k)
                    {
                        const int rr = cur / cols + kOwner[d][k][0];
                        const int cc = cur % cols + kOwner[d][k][1];
                        if (!inRegion(rr, cc))
                            continue;
                        if (adiff(thc, th[(size_t)rr * cols + cc]) < kPiF / 6.f)
                        {
                            ownerM[(size_t)rr * cols + cc] = cid;
                            const int rk = seedRank[(size_t)rr * cols + cc];
                            if (rk >= 0)
                                processed[rk] = 1;
                        }
                    }
                    if (kLinesTrace)
                        std::fprintf(stderr,
                                     "[step] seed=(%d,%d) pass=%d cur=(%d,%d) q=%d d=%d best=(%d,%d)\n",
                                     sr, sc, pass, cur / cols, cur % cols, qc, d,
                                     best < 0 ? -1 : best / cols,
                                     best < 0 ? -1 : best % cols);
                    if (best < 0)
                        break;
                    cur = best;
                    thc = th[(size_t)cur];
                    P.push_back(cur);
                    pushAngle(A, cur);
                    {
                        const int rk = seedRank[(size_t)cur];
                        if (rk >= 0)
                            processed[rk] = 1;
                    }
                    const int ow = ownerM[(size_t)cur];
                    if (ow == 0)
                    {
                        ownerM[(size_t)cur] = cid;
                        continue;
                    }
                    if (ow == cid)
                    {
                        if (P.size() > 2 && wY[P.back()] == wY[P[P.size() - 3]] &&
                            wX[P.back()] == wX[P[P.size() - 3]])
                        {
                            P.pop_back();
                            A.pop_back();
                        }
                        else
                        {
                            const size_t n = P.size() - 1;
                            int idx = -1;
                            for (size_t i = 0; i < n; ++i)
                                if (wY[P[i]] == wY[P[n]] && wX[P[i]] == wX[P[n]])
                                {
                                    idx = (int)i;
                                    break;
                                }
                            if (idx > 0)
                            {
                                recs.push_back(
                                    {slot, slot,
                                     pass == 1 ? (int)P.size() - idx - 1 : idx});
                                break;
                            }
                            if (idx < 0)
                            {
                                if (std::fabs((double)wY[P.front()] - wY[P.back()]) <= 0.2 &&
                                    std::fabs((double)wX[P.front()] - wX[P.back()]) <= 0.2)
                                {
                                    P.back() = P.front();
                                    A.back() = A.front();
                                    status = 5;
                                }
                            }
                        }
                        continue;
                    }
                    // 走到其它链的像素：精确匹配→合并记录；否则复制最近点。
                    const std::vector<int>& O = chainPix[(size_t)ow - 1];
                    int found = -1;
                    for (size_t i = 0; i < O.size(); ++i)
                        if (wY[O[i]] == wY[(size_t)cur] &&
                            wX[O[i]] == wX[(size_t)cur])
                        {
                            found = (int)i;
                            break;
                        }
                    if (found >= 0)
                    {
                        recs.push_back({ow - 1, slot, found});
                        status = (pass == 1) ? 2 : 3;
                    }
                    else if (!O.empty())
                    {
                        int bi = 0;
                        float bd = 3.402823466e38f;
                        for (size_t i = 0; i < O.size(); ++i)
                        {
                            const float dy = wY[O[i]] - wY[(size_t)cur];
                            const float dx = wX[O[i]] - wX[(size_t)cur];
                            const float dd = dy * dy + dx * dx;
                            if (dd < bd)
                            {
                                bd = dd;
                                bi = (int)i;
                            }
                        }
                        P.push_back(O[(size_t)bi]);
                        pushAngle(A, O[(size_t)bi]);
                    }
                    break;
                }
            }
            if (P.size() > 1)
            {
                chainPix.push_back(std::move(P));
                chainAng.push_back(std::move(A));
                chainStatus.push_back(status);
            }
            else
            {
                // HALCON 丢弃 1 点链并清空其 owner 标记。
                chainPix.push_back(std::vector<int>());
                chainAng.push_back(std::vector<float>());
                chainStatus.push_back(1);
            }
        }

        if (kLinesDebug)
        {
            std::fprintf(stderr, "[walk] n=%zu sizes:", chainPix.size());
            for (const auto& ch : chainPix)
                std::fprintf(stderr, " %zu", ch.size());
            std::fprintf(stderr, "\n");
            for (size_t i = 0; i < chainPix.size(); ++i)
            {
                std::fprintf(stderr, "  wchain %zu st=%d:", i, chainStatus[i]);
                for (int p : chainPix[i])
                    std::fprintf(stderr, " (%d,%d)", p / cols, p % cols);
                std::fprintf(stderr, "\n");
            }
            std::fprintf(stderr, "  recs:");
            for (const Rec& r : recs)
                std::fprintf(stderr, " (%d,%d,%d)", r.owner, r.hitter, r.idx);
            std::fprintf(stderr, "\n");
        }
        // 诊断：分类像素的链覆盖情况。HALCON 的 lines_gauss 输出点数应接近
        // 其 keep 集（512² 上是 26695）；若 unclaimed 很大，说明 walk 存在
        // “走进死胡同/被他人 owner 挡住”导致的大片未覆盖。
        if (kLinesProf)
        {
            std::vector<char> inChain(np, 0);
            size_t chainPtsUnique = 0, multiPts = 0;
            for (const auto& ch : chainPix)
                for (int p : ch)
                {
                    if (!inChain[(size_t)p])
                    {
                        inChain[(size_t)p] = 1;
                        ++chainPtsUnique;
                    }
                    else
                        ++multiPts;
                }
            size_t clsPx = 0, claimed = 0, cls2 = 0, emptyChains = 0;
            for (const auto& ch : chainPix)
                if (ch.empty())
                    ++emptyChains;
            for (size_t p = 0; p < np; ++p)
                if (cls[p])
                {
                    ++clsPx;
                    if (cls[p] == 2)
                        ++cls2;
                    if (inChain[p])
                        ++claimed;
                }
            std::fprintf(stderr,
                         "[lines.prof] clsPx=%zu (cls2=%zu) claimed=%zu "
                         "unclaimed=%zu chainPtsUnique=%zu multiPts=%zu "
                         "emptyChains=%zu\n",
                         clsPx, cls2, claimed, clsPx - claimed, chainPtsUnique,
                         multiPts, emptyChains);
        }
        // --- 记录按 (owner,idx) 升序，owner 链在 idx 处切开 ---
        std::sort(recs.begin(), recs.end(), [](const Rec& a, const Rec& b) {
            if (a.owner != b.owner)
                return a.owner < b.owner;
            return a.idx < b.idx;
        });
        size_t ri = 0;
        for (size_t slot = 0; slot < chainPix.size(); ++slot)
        {
            std::vector<int> idxs;
            while (ri < recs.size() && recs[ri].owner == (int)slot)
            {
                if (recs[ri].idx > 0)
                    idxs.push_back(recs[ri].idx);
                ++ri;
            }
            std::sort(idxs.begin(), idxs.end());
            idxs.erase(std::unique(idxs.begin(), idxs.end()), idxs.end());
            const std::vector<int>& ch = chainPix[slot];
            const std::vector<float>& ca = chainAng[slot];
            if (ch.size() < 2)
                continue;
            if (idxs.empty())
            {
                std::vector<cv::Point> piece;
                piece.reserve(ch.size());
                for (int p : ch)
                    piece.emplace_back(p % cols, p / cols);
                traced.push_back(std::move(piece));
                tracedAng.push_back(ca);
                tracedStatus.push_back(chainStatus[slot]);
                continue;
            }
            const int st = chainStatus[slot];
            const bool closed =
                wY[ch.front()] == wY[ch.back()] && wX[ch.front()] == wX[ch.back()];
            const int nrec = (int)idxs.size();
            if (nrec == 1 && closed)
            {
                std::vector<int> rot;
                rot.reserve(ch.size());
                const int k = idxs[0] % (int)ch.size();
                for (size_t i = 0; i < ch.size(); ++i)
                    rot.push_back(ch[((size_t)k + i) % ch.size()]);
                std::vector<cv::Point> piece;
                piece.reserve(rot.size());
                for (int p : rot)
                    piece.emplace_back(p % cols, p / cols);
                std::vector<float> pieceAng;
                pieceAng.reserve(rot.size());
                for (size_t i = 0; i < rot.size(); ++i)
                    pieceAng.push_back(ca[((size_t)k + i) % ca.size()]);
                traced.push_back(std::move(piece));
                tracedAng.push_back(std::move(pieceAng));
                tracedStatus.push_back(chainStatus[slot]);
                continue;
            }
            std::vector<int> bounds;
            bounds.push_back(0);
            for (int v : idxs)
                if (v > 0 && v < (int)ch.size() - 1)
                    bounds.push_back(v);
            bounds.push_back((int)ch.size() - 1);
            std::sort(bounds.begin(), bounds.end());
            bounds.erase(std::unique(bounds.begin(), bounds.end()), bounds.end());
            for (size_t k = 0; k + 1 < bounds.size(); ++k)
            {
                const int a = bounds[k], b = bounds[k + 1];
                if (b < a)
                    continue;
                const int len = b - a + 1;
                if (len == 1 && nrec > 1)
                    continue;
                int pst;
                // 状态赋值来自 CIPLinesGauss.c sub_1810B9440（5880 附近）：
                //   首段：源状态 ∉{2,4} → 3，否则 4；
                //   末段：(unsigned)(源状态-3) > 1（即 1/2/5）→ 2，否则 4；
                //   中间段：4。
                if (k == 0)
                    pst = (st != 2 && st != 4) ? 3 : 4;
                else
                    pst = (k + 2 == bounds.size() &&
                           (unsigned)(st - 3) > 1u)
                              ? 2
                              : 4;
                std::vector<cv::Point> piece;
                piece.reserve(len);
                std::vector<float> pieceAng;
                pieceAng.reserve(len);
                for (int i = a; i <= b; ++i)
                {
                    piece.emplace_back(ch[i] % cols, ch[i] / cols);
                    pieceAng.push_back(ca[(size_t)i]);
                }
                traced.push_back(std::move(piece));
                tracedAng.push_back(std::move(pieceAng));
                tracedStatus.push_back(pst);
            }
        }
    }
    if (kLinesDebug)
    {
        std::fprintf(stderr, "[trace] n=%zu sizes:", traced.size());
        for (const auto& ch : traced)
            std::fprintf(stderr, " %zu", ch.size());
        std::fprintf(stderr, "\n");
        for (size_t i = 0; i < traced.size(); ++i)
        {
            std::fprintf(stderr, "  chain %zu:", i);
            for (const cv::Point& p : traced[i])
                std::fprintf(stderr, " (%d,%d)", p.y, p.x);
            std::fprintf(stderr, "\n");
        }
    }

    std::vector<XldCont> chains;
    chains.reserve(traced.size());
    profMs("walk", profChain);
    if (kLinesProf)
    {
        size_t pts = 0;
        for (const auto& t : traced)
            pts += t.size();
        std::fprintf(stderr, "[lines.prof] chains=%zu pts=%zu\n",
                     traced.size(), pts);
    }
    const auto profWidth = profClock();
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
    if (kLinesDebug && rows > 8)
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

    std::vector<XldCont> out(chains.size());
#ifdef _OPENMP
#pragma omp parallel for schedule(dynamic, 8)
#endif
    for (long long ci = 0; ci < (long long)chains.size(); ++ci)
    {
        const XldCont& ch = chains[(size_t)ci];
        if (ch.size() < 2)
            continue;
        const int n = (int)ch.size();
        const std::vector<float> kNoAng;
        const std::vector<float>& angs =
            (size_t)ci < tracedAng.size() ? tracedAng[(size_t)ci] : kNoAng;
        const int pst =
            (size_t)ci < tracedStatus.size() ? tracedStatus[(size_t)ci] : 1;

        std::vector<float> xs(n), ys(n), angles(n), responses(n);
        for (int i = 0; i < n; ++i)
        {
            const int c = std::min(std::max((int)(ch.x(i) + 0.5f), 0), cols - 1);
            const int r = std::min(std::max((int)(ch.y(i) + 0.5f), 0), rows - 1);
            const double vc = dirC.at<double>(r, c), vr = dirR.at<double>(r, c);
            // 亚像素位置：CIPLinesGauss.c sub_1810B765B 的 Newton 步
            //   t = (Ix·s + Iy·c) / (Ixx·s² + 2Ixy·s·c + Iyy·c²)
            //   p = (x - s·t, y - c·t)，|s·t|、|c·t| ≤ 0.6 才接受。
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
            // 对称点处 HALCON 的 float 梯度精确抵消、Newton 步恰为 0；本实现
            // 响应平面有 ~1e-6 的浮点次序差，会留下 ~1e-7 的步长，进而破坏
            // 扫描中心处的距离抵消（见 scanResponse 的 float 注释）。这里把
            // 亚微米级步长归零。
            if (std::fabs(dx) < 1e-6 && std::fabs(dy) < 1e-6)
            {
                dx = 0.0;
                dy = 0.0;
            }
            if (!(std::fabs(dx) <= 0.6 && std::fabs(dy) <= 0.6))
            {
                dx = 0.0;
                dy = 0.0;
            }
            xs[(size_t)i] = (float)(c - dx);
            ys[(size_t)i] = (float)(r - dy);
            angles[(size_t)i] = ((size_t)i < angs.size()) ? angs[(size_t)i] : 0.0f;
            // 'response' 属性：在亚像素点处对响应平面做 3×3 四次插值
            // （CIPLinesGauss.c sub_1810CA100，偏移取点的小数部分）。
            responses[(size_t)i] =
                (float)nodeResponse(strength, r, c, (double)ys[(size_t)i] - r,
                                    (double)xs[(size_t)i] - c);
        }

        std::vector<float> widthsL(n, 0.0f), widthsR(n, 0.0f);
        std::vector<float> asyms(n, 0.0f), contrasts(n, 0.0f);

        if (wantWidth)
        {
            // 1) 沿法线扫描（CIPLinesGauss.c sub_1810C01A0）：扫描方向为
            //    角度属性的 (cos,sin)，中心取轮廓点的取整像素。
            std::vector<float> dPlus(n, 0.0f), dMinus(n, 0.0f);
            std::vector<float> rPlus(n, 0.0f), rMinus(n, 0.0f);
            for (int i = 0; i < n; ++i)
            {
                const double ang = angles[(size_t)i];
                const double nr = std::cos(ang), nc = std::sin(ang);
                const LineScan sc = scanResponse(ampGrad, ys[(size_t)i],
                                                 xs[(size_t)i], nr, nc, sigma);
                dPlus[(size_t)i] = (float)sc.dPlus;
                dMinus[(size_t)i] = (float)sc.dMinus;
                rPlus[(size_t)i] = (float)sc.respPlus;
                rMinus[(size_t)i] = (float)sc.respMinus;
            }
            // 2) 弧长参数（C01A0 用当前轮廓坐标的相邻点距离）。
            std::vector<float> arc(n, 0.0f);
            for (int i = 1; i < n; ++i)
            {
                const double dy = ys[i] - ys[i - 1];
                const double dx = xs[i] - xs[i - 1];
                arc[(size_t)i] = arc[(size_t)i - 1] +
                                 (float)std::sqrt(dy * dy + dx * dx);
            }
            // 3) 两侧距离/响应沿轮廓按弧长补齐（C01A0 内的两次 complete）。
            completeRuns(dMinus, &rMinus, nullptr, arc);
            completeRuns(dPlus, &rPlus, nullptr, arc);

            // 4) 线模型查表（sub_1810C29E0）：x=(d+ + d-)/σ，ratio 取两侧
            //    响应最大值之比；无效点宽度/位置/非对称都置 0。
            std::vector<float> pos(n, 0.0f);
            for (int i = 0; i < n; ++i)
            {
                const float dp = dPlus[(size_t)i], dm = dMinus[(size_t)i];
                if (dp <= 0.0f || dm <= 0.0f)
                    continue;
                const float x = (dp + dm) / (float)sigma;
                const float rmax = std::max(rPlus[(size_t)i], rMinus[(size_t)i]);
                const float rmin = std::min(rPlus[(size_t)i], rMinus[(size_t)i]);
                const float ratio = (rmax > 0.0f) ? (rmin / rmax) : 1.0f;
                const LineModelResult m =
                    lookupLineModel(modelId, x, ratio, (float)sigma);
                if (!m.valid)
                    continue;
                widthsL[(size_t)i] = m.width;
                widthsR[(size_t)i] = m.width;
                pos[(size_t)i] = m.position;
                asyms[(size_t)i] = m.asymmetry;
                if (rPlus[(size_t)i] >= rMinus[(size_t)i])
                    pos[(size_t)i] = -pos[(size_t)i];
                else
                    asyms[(size_t)i] = -asyms[(size_t)i];
                if (kLinesTrace)
                    std::fprintf(stderr,
                                 "[pt] c=%.4f r=%.4f d+=%.6f d-=%.6f r+=%.6f "
                                 "r-=%.6f x=%.6f ratio=%.6f w=%.6f pos=%.6f asym=%.6f\n",
                                 xs[(size_t)i], ys[(size_t)i], dp, dm,
                                 rPlus[(size_t)i], rMinus[(size_t)i], x, ratio,
                                 m.width, pos[(size_t)i], asyms[(size_t)i]);
            }
            // 5) 宽度/位置/非对称沿轮廓补齐（sub_1810C29E0 内的 complete）。
            completeRuns(widthsL, &pos, &asyms, arc);
            widthsR = widthsL;
            if (kLinesTrace)
                for (int i = 0; i < n; ++i)
                    std::fprintf(stderr,
                                 "[post] c=%.4f r=%.4f w=%.6f pos=%.6f asym=%.6f st=%d\n",
                                 xs[(size_t)i], ys[(size_t)i],
                                 widthsL[(size_t)i], pos[(size_t)i],
                                 asyms[(size_t)i], pst);
            // 6) 端点位置置零（sub_1810C29E0 600-606）：状态 1/3/5 的首点与
            //    状态 1/2/5 的末点保留位置修正，其余清零。
            {
                const bool firstOk = ((pst == 1 || pst == 3 || pst == 5) &&
                                      dPlus[0] > 0.0f && dMinus[0] > 0.0f);
                if (!firstOk)
                    pos[0] = 0.0f;
                const bool lastOk = ((pst == 1 || pst == 2 || pst == 5) &&
                                     dPlus[(size_t)n - 1] > 0.0f &&
                                     dMinus[(size_t)n - 1] > 0.0f);
                if (!lastOk)
                    pos[(size_t)n - 1] = 0.0f;
            }
            // 7) 位置修正（sub_1810C29E0 630-700）：row += cos(angle)*pos、
            //    col += sin(angle)*pos，实际符号与 HALCON 输出逐点对拍取反。
            for (int i = 0; i < n; ++i)
            {
                const double ang = angles[(size_t)i];
                const double p = (double)pos[(size_t)i];
                ys[(size_t)i] =
                    (float)((double)ys[(size_t)i] + std::cos(ang) * p);
                xs[(size_t)i] =
                    (float)((double)xs[(size_t)i] + std::sin(ang) * p);
            }
            // 8) contrast（sub_1810C29E0 715-800）。
            if (wantModel)
                for (int i = 0; i < n; ++i)
                    contrasts[(size_t)i] = (float)lineContrast(
                        modelId, widthsL[(size_t)i], sigma, asyms[(size_t)i],
                        pos[(size_t)i], responses[(size_t)i]);
        }

        XldCont& e = out[(size_t)ci];
        e.reserve(n);
        for (int i = 0; i < n; ++i)
            e.push_back(xs[(size_t)i], ys[(size_t)i]);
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
        if (kLinesDumpOut && rows <= 16 && cols <= 16)
        {
            for (size_t i = 0; i < e.size(); ++i)
                std::fprintf(stderr,
                             "[out] %.6f %.6f ang=%.6f resp=%.6f wl=%.6f "
                             "asym=%.6f con=%.6f\n",
                             e.y((int)i), e.x((int)i), angles[(size_t)i],
                             responses[(size_t)i], widthsL[(size_t)i],
                             asyms[(size_t)i], contrasts[(size_t)i]);
        }
    }
    // 去掉短链/空槽，保持链顺序（HALCON 输出顺序由 walk 决定，见 E 节）。
    out.erase(std::remove_if(out.begin(), out.end(),
                             [](const XldCont& c) { return c.empty(); }),
              out.end());
    profMs("width", profWidth);
    profMs("chain", profChain);
    return out;
}

} // namespace hv
