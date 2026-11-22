#include "smooth_image.h"

#include <opencv2/core.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <numeric>
#include <stdexcept>
#include <string>
#include <vector>

namespace hv {

namespace {

/// reflect-101：s(-1)=s(1)、s(n)=s(n-2)，支持多次反射。
inline int mirrorIndex(int i, int n)
{
    if (n <= 1)
        return 0;
    while (i < 0 || i >= n)
    {
        if (i < 0)
            i = -i;
        else
            i = 2 * n - 2 - i;
    }
    return i;
}

// ---------------------------------------------------------------- gauss

// HALCON info_smooth 的 gauss 系数（1/1024 整数核，中心在前）。
// 来自 HALCON 20.11 XL 探针；256×256 随机图 + 冲激 + 常量图验证。
struct GaussInfo
{
    double alpha;
    int size;
    int half[25];
};

const GaussInfo kGauss[] = {
    {0.1, 1, {1024}},
    {0.25, 1, {1024}},
    {0.5, 3, {806, 109}},
    {0.75, 3, {562, 231}},
    {1.0, 5, {412, 250, 56}},
    {1.5, 7, {278, 222, 114, 37}},
    {2.0, 9, {210, 184, 127, 68, 28}},
    {2.5, 13, {166, 152, 120, 80, 46, 22, 9}},
    {3.0, 15, {138, 130, 110, 84, 57, 34, 19, 9}},
    {3.5, 17, {118, 114, 100, 82, 62, 43, 27, 16, 9}},
    {4.0, 19, {104, 101, 92, 78, 63, 48, 34, 22, 14, 8}},
    {5.0, 25, {84, 81, 76, 69, 60, 50, 40, 31, 23, 17, 11, 7, 5}},
    {7.0, 35, {60, 58, 57, 54, 50, 46, 41, 36, 31, 26, 21, 17, 14, 10, 8, 6, 4, 3}},
    {10.0, 49, {42, 41, 41, 40, 38, 37, 35, 32, 30, 28, 25, 23, 20, 18,
                 15, 13, 11, 10, 8, 7, 6, 4, 4, 3, 2}},
};

/// 计算 gauss 的 1D 半核（中心在前，单位 1/1024，和为 1024）。
/// 标准 Alpha 直接查表；其它值按 info_smooth 的 5% 半径 + 四舍五入，
/// 由中心吸收残差。
void gaussHalfKernel(double alpha, std::vector<int>& half)
{
    for (const GaussInfo& g : kGauss)
    {
        if (std::fabs(alpha - g.alpha) < 1e-12)
        {
            half.assign(g.half, g.half + (g.size + 1) / 2);
            return;
        }
    }

    int r = 0;
    if (alpha > 1e-12)
    {
        int d = 1;
        while (std::exp(-(double)d * d / (2.0 * alpha * alpha)) >= 0.05)
            ++d;
        r = d - 1;
    }
    std::vector<double> w((size_t)r + 1);
    for (int d = 0; d <= r; ++d)
        w[(size_t)d] = std::exp(-(double)d * d / (2.0 * alpha * alpha));
    double full = w[0] + 2.0 * std::accumulate(w.begin() + 1, w.end(), 0.0);
    half.assign((size_t)r + 1, 0);
    int outerSum = 0;
    for (int d = 1; d <= r; ++d)
    {
        half[(size_t)d] = (int)std::floor(w[(size_t)d] * 1024.0 / full + 0.5);
        outerSum += half[(size_t)d];
    }
    half[0] = 1024 - 2 * outerSum;
    if (half[0] < 0)
    {
        // 极端 Alpha 下退回最近的标准表，避免产生非法核。
        half.assign(1, 1024);
    }
}

void smoothGauss(const cv::Mat& src, cv::Mat& dst, double alpha)
{
    std::vector<int> half;
    gaussHalfKernel(alpha, half);
    const int r = (int)half.size() - 1;
    const int rows = src.rows, cols = src.cols;
    if (r == 0)
    {
        dst = src.clone();
        return;
    }

    // 第一遍：横向，结果单位 1/1024（最大 255*1024 < 2^31）。
    std::vector<int32_t> tmp((size_t)rows * cols);
#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
    for (int y = 0; y < rows; ++y)
    {
        const uint8_t* p = src.ptr<uint8_t>(y);
        int32_t* q = tmp.data() + (size_t)y * cols;
        for (int x = 0; x < cols; ++x)
        {
            int32_t s = 0;
            for (int t = -r; t <= r; ++t)
                s += half[(size_t)std::abs(t)] * (int32_t)p[mirrorIndex(x + t, cols)];
            q[x] = s;
        }
    }

    // 第二遍：纵向，累加到 1/1024²，最后一次四舍五入。
    dst.create(rows, cols, CV_8U);
#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
    for (int y = 0; y < rows; ++y)
    {
        uint8_t* q = dst.ptr<uint8_t>(y);
        for (int x = 0; x < cols; ++x)
        {
            int32_t s = 0;
            for (int t = -r; t <= r; ++t)
                s += half[(size_t)std::abs(t)] * tmp[(size_t)mirrorIndex(y + t, rows) * cols + x];
            int v = (s + (1 << 19)) >> 20;
            q[x] = (uint8_t)std::max(0, std::min(255, v));
        }
    }
}

// ---------------------------------------------------------------- deriche1

/// info_smooth 的 deriche1 尺寸（仅用作递推边界填充长度）。
int deriche1Size(double alpha)
{
    static const double alphas[] = {0.1, 0.25, 0.5, 0.75, 1.0, 1.5, 2.0,
                                    2.5, 3.0, 3.5, 4.0, 5.0, 7.0, 10.0};
    static const int sizes[] = {95, 37, 19, 13, 9, 7, 5, 3, 3, 3, 3, 1, 1, 1};
    for (size_t i = 0; i < sizeof(alphas) / sizeof(alphas[0]); ++i)
        if (std::fabs(alpha - alphas[i]) < 1e-12)
            return sizes[i];
    if (alpha <= 0)
        return 95;
    return std::max(1, 2 * (int)std::ceil(4.0 / alpha) + 1);
}

/// 1D Deriche1 递推：(1+α|d|)e^{-α|d|} 的双边 IIR。
/// 前向 + 后向各一遍，最后减去中心项；边界用 reflect-101 扩展。
void deriche1Line(const double* x, int n, std::vector<double>& out, double alpha)
{
    const double r = std::exp(-alpha);
    const double S = 1.0 + 2.0 * (r / (1.0 - r) + alpha * r / ((1.0 - r) * (1.0 - r)));
    const double a0 = 1.0 / S;
    const double a1 = a0 * r * (alpha - 1.0);
    const double b1 = 2.0 * r;
    const double b2 = -r * r;

    const int pad = std::max(8, deriche1Size(alpha));
    const int m = n + 2 * pad;
    std::vector<double> xp((size_t)m);
    for (int i = 0; i < m; ++i)
        xp[(size_t)i] = x[mirrorIndex(i - pad, n)];

    std::vector<double> y((size_t)m, 0.0), z((size_t)m, 0.0);
    y[0] = a0 * xp[0];
    if (m > 1)
        y[1] = a0 * xp[1] + a1 * xp[0] + b1 * y[0];
    for (int i = 2; i < m; ++i)
        y[(size_t)i] = a0 * xp[(size_t)i] + a1 * xp[(size_t)i - 1] +
                       b1 * y[(size_t)i - 1] + b2 * y[(size_t)i - 2];

    z[(size_t)m - 1] = a0 * xp[(size_t)m - 1];
    if (m > 1)
        z[(size_t)m - 2] = a0 * xp[(size_t)m - 2] + a1 * xp[(size_t)m - 1] +
                           b1 * z[(size_t)m - 1];
    for (int i = m - 3; i >= 0; --i)
        z[(size_t)i] = a0 * xp[(size_t)i] + a1 * xp[(size_t)i + 1] +
                       b1 * z[(size_t)i + 1] + b2 * z[(size_t)i + 2];

    out.resize((size_t)n);
    for (int i = 0; i < n; ++i)
        out[(size_t)i] = y[(size_t)i + pad] + z[(size_t)i + pad] - a0 * xp[(size_t)i + pad];
}

void smoothDeriche1(const cv::Mat& src, cv::Mat& dst, double alpha)
{
    const int rows = src.rows, cols = src.cols;
    cv::Mat mid(rows, cols, CV_64F);
    std::vector<double> line((size_t)std::max(rows, cols));
    std::vector<double> res;

#ifdef _OPENMP
#pragma omp parallel for schedule(static) private(line, res)
#endif
    for (int y = 0; y < rows; ++y)
    {
        const uint8_t* p = src.ptr<uint8_t>(y);
        double* q = mid.ptr<double>(y);
        line.resize((size_t)cols);
        for (int x = 0; x < cols; ++x)
            line[(size_t)x] = p[x];
        deriche1Line(line.data(), cols, res, alpha);
        for (int x = 0; x < cols; ++x)
            q[x] = res[(size_t)x];
    }

    dst.create(rows, cols, CV_8U);
#ifdef _OPENMP
#pragma omp parallel for schedule(static) private(line, res)
#endif
    for (int x = 0; x < cols; ++x)
    {
        line.resize((size_t)rows);
        for (int y = 0; y < rows; ++y)
            line[(size_t)y] = mid.at<double>(y, x);
        deriche1Line(line.data(), rows, res, alpha);
        for (int y = 0; y < rows; ++y)
        {
            const int v = (int)std::floor(res[(size_t)y] + 0.5);
            dst.at<uint8_t>(y, x) = (uint8_t)std::max(0, std::min(255, v));
        }
    }
}

// ---------------------------------------------------------------- deriche2

/// info_smooth 的 deriche2 尺寸（仅用作递推边界填充长度）。
int deriche2Size(double alpha)
{
    static const double alphas[] = {0.1, 0.25, 0.5, 0.75, 1.0, 1.5, 2.0,
                                    2.5, 3.0, 3.5, 4.0, 5.0, 7.0, 10.0};
    static const int sizes[] = {41, 17, 9, 5, 5, 3, 3, 1, 1, 1, 1, 1, 1, 1};
    for (size_t i = 0; i < sizeof(alphas) / sizeof(alphas[0]); ++i)
        if (std::fabs(alpha - alphas[i]) < 1e-12)
            return sizes[i];
    if (alpha <= 0)
        return 41;
    return std::max(1, 2 * (int)std::ceil(2.0 / alpha) + 1);
}

/// 1D Deriche2 二阶递推（IPRecFilter.c sub_18185A960，a4=false 分支）。
///
/// 反编译状态形式（与 `_work/lines_iir_h_avx.c` 523-556 一致）：
///   E=exp(-α), S=sinα, C=cosα
///   v16=(S-C)E, v17=(S+C)E, d1=2CE, d2=-E², g=(1+E²-2EC)/(2SE+1-E²)
///   F[k] = x[k-1] + v16 x[k-2] + d1 F[k-1] + d2 F[k-2]
///   B[k] = v17 x[k] + d2 x[k+1] + d1 B[k+1] + d2 B[k+2]
///   out[k] = g (F[k+1] + B[k+1])
/// 边界初值：xdest_fsize(2,0) 的平滑权重
///   w[0]=1, w[k]=(cos αk + sin αk) E^k（αk < 3π/4），
///   F[0]=Σ w[j] x[-1-j]，F[1]=Σ w[j] x[-j]，
///   B[n-1]=Σ w[j+1] x[n-1+j]，B[n]=Σ w[j+1] x[n+j]；
/// 样本扩展用 reflect-101（与 HALCON 的镜像一致）。
void deriche2Line(const double* x, int n, std::vector<double>& out, double alpha)
{
    out.assign((size_t)std::max(n, 0), 0.0);
    if (n <= 0)
        return;
    const double E = std::exp(-alpha);
    const double S = std::sin(alpha);
    const double C = std::cos(alpha);
    const double v16 = (S - C) * E;
    const double v17 = (S + C) * E;
    const double d1 = 2.0 * E * C;
    const double d2 = -E * E;
    const double den = 2.0 * S * E + 1.0 - E * E;
    const double g = (std::fabs(den) > 1e-12)
                         ? (1.0 + E * E - 2.0 * E * C) / den
                         : 1.0;

    // xdest_fsize(2,0) 平滑权重（αk < 3π/4）。
    std::vector<double> W;
    for (int k = 0;; ++k)
    {
        if (k > 0 && alpha * (double)k >= 0.75 * 3.14159265358979323846)
            break;
        W.push_back((std::cos(alpha * k) + std::sin(alpha * k)) *
                    std::pow(E, k));
        if (W.size() > 100000)
            break;
    }
    const int nw = (int)W.size();
    auto X = [&](int k) { return x[mirrorIndex(k, n)]; };

    // F 的前两个状态（输出 out[0]/out[1] 使用 F[1]/F[2]）都是权重卷积；
    // 递推从 F[3] 开始（worker 的状态数组相对列号有 1 的偏移）。
    std::vector<double> F((size_t)n + 2, 0.0), B((size_t)n + 2, 0.0);
    for (int k = 1; k <= 2 && k <= n + 1; ++k)
    {
        double s = 0.0;
        for (int j = 0; j < nw; ++j)
            s += W[(size_t)j] * X(k - 1 - j);
        F[(size_t)k] = s;
    }
    for (int k = 3; k <= n; ++k)
        F[(size_t)k] = X(k - 1) + v16 * X(k - 2) + d1 * F[(size_t)k - 1] +
                       d2 * F[(size_t)k - 2];
    if (n >= 1)
    {
        for (int kk = n - 1; kk <= n; ++kk)
        {
            double s = 0.0;
            for (int j = 0; j + 1 < nw; ++j)
                s += W[(size_t)j + 1] * X(kk + j);
            B[(size_t)kk] = s;
        }
        for (int k = n - 2; k >= 0; --k)
            B[(size_t)k] = v17 * X(k) + d2 * X(k + 1) + d1 * B[(size_t)k + 1] +
                           d2 * B[(size_t)k + 2];
    }
    for (int k = 0; k < n; ++k)
        out[(size_t)k] = g * (F[(size_t)k + 1] + B[(size_t)k + 1]);
}

void smoothDeriche2(const cv::Mat& src, cv::Mat& dst, double alpha)
{
    const int rows = src.rows, cols = src.cols;
    cv::Mat mid(rows, cols, CV_64F);
    std::vector<double> line((size_t)std::max(rows, cols));
    std::vector<double> res;

#ifdef _OPENMP
#pragma omp parallel for schedule(static) private(line, res)
#endif
    for (int y = 0; y < rows; ++y)
    {
        const uint8_t* p = src.ptr<uint8_t>(y);
        double* q = mid.ptr<double>(y);
        line.resize((size_t)cols);
        for (int x = 0; x < cols; ++x)
            line[(size_t)x] = p[x];
        deriche2Line(line.data(), cols, res, alpha);
        for (int x = 0; x < cols; ++x)
            q[x] = res[(size_t)x];
    }

    dst.create(rows, cols, CV_8U);
#ifdef _OPENMP
#pragma omp parallel for schedule(static) private(line, res)
#endif
    for (int x = 0; x < cols; ++x)
    {
        line.resize((size_t)rows);
        for (int y = 0; y < rows; ++y)
            line[(size_t)y] = mid.at<double>(y, x);
        deriche2Line(line.data(), rows, res, alpha);
        for (int y = 0; y < rows; ++y)
        {
            const int v = (int)std::floor(res[(size_t)y] + 0.5);
            dst.at<uint8_t>(y, x) = (uint8_t)std::max(0, std::min(255, v));
        }
    }
}

// ------------------------------------------------- deriche2 amplitude

/// edges_image('deriche2') 的两条 1D 核（见 smooth_image.h 的证据说明）：
///   s[k] = g·(cos αk + sin αk)·E^k（k≥0，双边对称）
///   d[k] = −c·sin(αk)·E^k（k≥1，奇对称），c = 1/Σ sin(αk)E^k。
struct Deriche2AmpKernels
{
    std::vector<double> s;
    std::vector<double> d;
};

Deriche2AmpKernels deriche2AmpKernels(double alpha)
{
    const double E = std::exp(-alpha);
    const double den = 2.0 * std::sin(alpha) * E + 1.0 - E * E;
    const double g = (1.0 + E * E - 2.0 * E * std::cos(alpha)) / den;

    // 相对截断：E^k <= 1e-15 的尾部不再参与（与 double 精度一致）。
    int K = 0;
    {
        double ek = 1.0;
        while (K < 8192 && ek > 1e-15)
        {
            ek *= E;
            ++K;
        }
    }
    Deriche2AmpKernels kk;
    kk.s.resize((size_t)K + 1);
    kk.d.assign((size_t)K + 1, 0.0);
    double ek = 1.0;
    double sumSin = 0.0;
    for (int k = 0; k <= K; ++k)
    {
        const double a = alpha * (double)k;
        kk.s[(size_t)k] = g * (std::cos(a) + std::sin(a)) * ek;
        if (k >= 1)
        {
            kk.d[(size_t)k] = -std::sin(a) * ek;
            sumSin += std::sin(a) * ek;
        }
        ek *= E;
    }
    if (std::fabs(sumSin) > 1e-300)
        for (int k = 1; k <= K; ++k)
            kk.d[(size_t)k] /= sumSin;
    return kk;
}

/// 奇对称导数 d 沿 axis。
void deriche2DerivAxis(const cv::Mat& src, cv::Mat& dst,
                       const std::vector<double>& D, int axis)
{
    const int rows = src.rows, cols = src.cols;
    const int n = (axis == 0) ? rows : cols;
    const int m = (axis == 0) ? cols : rows;
    dst.create(rows, cols, CV_64F);
    const int K = (int)D.size() - 1;

#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
    for (int j = 0; j < m; ++j)
    {
        auto get = [&](int i) -> double {
            return (axis == 0) ? src.at<double>(mirrorIndex(i, n), j)
                               : src.at<double>(j, mirrorIndex(i, n));
        };
        for (int i = 0; i < n; ++i)
        {
            double acc = 0.0;
            for (int k = 1; k <= K; ++k)
                acc += D[(size_t)k] * (get(i - k) - get(i + k));
            if (axis == 0)
                dst.at<double>(i, j) = acc;
            else
                dst.at<double>(j, i) = acc;
        }
    }
}

} // namespace

Image smoothImage(const Image& src, const std::string& filter, double alpha)
{
    if (src.empty())
        throw std::invalid_argument("smooth_image: empty image");
    if (src.type() != PixelType::Byte)
        throw std::invalid_argument("smooth_image: only byte images are verified");
    if (!(alpha > 0.0))
        throw std::invalid_argument("smooth_image: Alpha must be > 0 (HALCON 1201)");
    if (filter != "gauss" && filter != "deriche1" && filter != "deriche2")
        throw std::invalid_argument("smooth_image: Filter must be gauss/deriche1/deriche2 "
                                    "(HALCON 1301)");
    const cv::Mat& in = src.plane0();
    cv::Mat out;
    if (filter == "gauss")
        smoothGauss(in, out, alpha);
    else if (filter == "deriche1")
        smoothDeriche1(in, out, alpha);
    else
        smoothDeriche2(in, out, alpha);
    return Image::fromMat(out);
}

cv::Mat deriche2Amplitude(const cv::Mat& src, double alpha)
{
    if (src.empty())
        throw std::invalid_argument("deriche2Amplitude: empty image");
    if (src.type() != CV_8U)
        throw std::invalid_argument("deriche2Amplitude: only CV_8U images");
    if (!(alpha > 0.0))
        throw std::invalid_argument("deriche2Amplitude: Alpha must be > 0");

    const int rows = src.rows, cols = src.cols;
    cv::Mat src64;
    src.convertTo(src64, CV_64F);

    const Deriche2AmpKernels kk = deriche2AmpKernels(alpha);
    // 平滑轴用 deriche2Line（与 IPFFVDSFilter 相同的 prologue 递推，
    // 已在 smooth_image 的 deriche2 golden 上逐字节验证），而不是
    // 直接镜像卷积——HALCON 的 S 轴边界是状态初值截断而非无限镜像。
    auto smoothLineAxis = [&](const cv::Mat& in, cv::Mat& out, int axis) {
        const int rows = in.rows, cols = in.cols;
        const int n = (axis == 0) ? rows : cols;
        const int m = (axis == 0) ? cols : rows;
        out.create(rows, cols, CV_64F);
        std::vector<double> line((size_t)n), res;
#ifdef _OPENMP
#pragma omp parallel for schedule(static) private(line, res)
#endif
        for (int j = 0; j < m; ++j)
        {
            line.resize((size_t)n);
            for (int i = 0; i < n; ++i)
                line[(size_t)i] = (axis == 0) ? in.at<double>(i, j)
                                              : in.at<double>(j, i);
            deriche2Line(line.data(), n, res, alpha);
            for (int i = 0; i < n; ++i)
            {
                if (axis == 0)
                    out.at<double>(i, j) = res[(size_t)i];
                else
                    out.at<double>(j, i) = res[(size_t)i];
            }
        }
    };
    cv::Mat sy, sx;
    smoothLineAxis(src64, sy, 0); // S_y
    smoothLineAxis(src64, sx, 1); // S_x

    cv::Mat gx, gy;
    deriche2DerivAxis(sy, gx, kk.d, 1); // gx = H_x(S_y I)
    deriche2DerivAxis(sx, gy, kk.d, 0); // gy = H_y(S_x I)

    // 幅值合成与 HALCON sub_181839160 一致：整数度查表
    //   ratio = min(|gx|,|gy|) / max(...)，idx=trunc(ratio·64)∈[0,64]，
    //   deg = round(atan(idx/64)·180/π)（0..45°，probe 导出的 atan 表），
    //   coef = sec(deg)（IPCDCorrection 表在 0..45° 即 1/cos），
    //   amp = floor(max·coef + 0.5)。
    // 与公开 edges_image('deriche2') golden 逐值 2912/4096（hypot 为
    // 2866）、平均差 0.615（hypot 0.65）；与内部 IPFBVDEAmpPhi amp
    // 逐值 1601（hypot 1497）。
    const double kPi = 3.14159265358979323846;
    cv::Mat amp(rows, cols, CV_64F);
#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
    for (int y = 0; y < rows; ++y)
    {
        const double* px = gx.ptr<double>(y);
        const double* py = gy.ptr<double>(y);
        double* pa = amp.ptr<double>(y);
        for (int x = 0; x < cols; ++x)
        {
            const double ax = std::fabs(px[x]);
            const double ay = std::fabs(py[x]);
            const double hi = std::max(ax, ay);
            const double lo = std::min(ax, ay);
            int idx = 0;
            if (hi > 1e-300)
                idx = (int)(lo / hi * 64.0);
            idx = std::max(0, std::min(64, idx));
            const int deg =
                (int)std::floor(std::atan((double)idx / 64.0) * 180.0 / kPi +
                                0.5);
            const double coef = 1.0 / std::cos((double)deg * kPi / 180.0);
            pa[x] = std::floor(hi * coef + 0.5);
        }
    }
    return amp;
}

} // namespace hv
