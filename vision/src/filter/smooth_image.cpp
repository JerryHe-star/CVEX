#include "smooth_image.h"

#include <opencv2/core.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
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

    // real 路径：未量化的 double 高斯核（HALCON 的 byte 路径才用 1/1024
    // 整数核；real 路径与精确核逐值一致）。
    if (src.depth() == CV_32F)
    {
        std::vector<double> w((size_t)r + 1);
        for (int d = 0; d <= r; ++d)
            w[(size_t)d] = std::exp(-(double)d * d / (2.0 * alpha * alpha));
        double full = w[0] + 2.0 * std::accumulate(w.begin() + 1, w.end(), 0.0);
        for (double& v : w)
            v /= full;

        cv::Mat tmp(rows, cols, CV_64F);
        for (int y = 0; y < rows; ++y)
        {
            const float* p = src.ptr<float>(y);
            double* q = tmp.ptr<double>(y);
            for (int x = 0; x < cols; ++x)
            {
                double s = 0.0;
                for (int t = -r; t <= r; ++t)
                    s += w[(size_t)std::abs(t)] *
                         (double)p[mirrorIndex(x + t, cols)];
                q[x] = s;
            }
        }
        dst.create(rows, cols, CV_32F);
        for (int y = 0; y < rows; ++y)
        {
            float* q = dst.ptr<float>(y);
            for (int x = 0; x < cols; ++x)
            {
                double s = 0.0;
                for (int t = -r; t <= r; ++t)
                    s += w[(size_t)std::abs(t)] *
                         tmp.at<double>(mirrorIndex(y + t, rows), x);
                q[x] = (float)s;
            }
        }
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

    // 精确 prologue：xdest_fsize(1,0) 的平滑权重 w[k]=(1+αk)E^k
    // （HALCON 的 DS worker sub_181864760 用它初始化递推状态）。
    // 状态 y[-1]/y[-2] 与 z[n]/z[n+1] 是镜像样本与截断权重的卷积。
    // W 按 alpha 缓存、y/z 按线程复用（逐行调用时避免重复 pow 与分配）。
    static thread_local double wAlpha = -1.0;
    static thread_local std::vector<double> W;
    if (wAlpha != alpha)
    {
        W.clear();
        for (int k = 0;; ++k)
        {
            const double w = (1.0 + alpha * (double)k) * std::pow(r, k);
            if (k > 0 && w < 1e-12)
                break;
            W.push_back(w);
            if (W.size() > 100000)
                break;
        }
        wAlpha = alpha;
    }
    const int nw = (int)W.size();
    auto X = [&](int k) { return x[mirrorIndex(k, n)]; };
    static thread_local std::vector<double> y, z;
    if ((int)y.size() < n)
    {
        y.resize((size_t)n);
        z.resize((size_t)n);
    }
    double ym1 = 0.0, ym2 = 0.0;
    for (int j = 0; j < nw; ++j)
    {
        ym1 += W[(size_t)j] * X(-1 - j);
        ym2 += W[(size_t)j] * X(-2 - j);
    }
    ym1 *= a0;
    ym2 *= a0;
    for (int i = 0; i < n; ++i)
    {
        const double xm1 = X(i - 1);
        y[(size_t)i] = a0 * X(i) + a1 * xm1 + b1 * ym1 + b2 * ym2;
        ym2 = ym1;
        ym1 = y[(size_t)i];
    }
    double zn = 0.0, zn1 = 0.0;
    for (int j = 0; j < nw; ++j)
    {
        zn += W[(size_t)j] * X(n + j);
        zn1 += W[(size_t)j] * X(n + 1 + j);
    }
    zn *= a0;
    zn1 *= a0;
    for (int i = n - 1; i >= 0; --i)
    {
        const double xp1 = X(i + 1);
        z[(size_t)i] = a0 * X(i) + a1 * xp1 + b1 * zn + b2 * zn1;
        zn1 = zn;
        zn = z[(size_t)i];
    }
    out.resize((size_t)n);
    for (int i = 0; i < n; ++i)
        out[(size_t)i] = y[(size_t)i] + z[(size_t)i] - a0 * X(i);
}

void smoothDeriche1(const cv::Mat& src, cv::Mat& dst, double alpha)
{
    const int rows = src.rows, cols = src.cols;
    const bool isFloat = (src.depth() == CV_32F);
    cv::Mat mid(rows, cols, CV_64F);
    std::vector<double> line((size_t)std::max(rows, cols));
    std::vector<double> res;

#ifdef _OPENMP
#pragma omp parallel for schedule(static) private(line, res)
#endif
    for (int y = 0; y < rows; ++y)
    {
        double* q = mid.ptr<double>(y);
        line.resize((size_t)cols);
        if (isFloat)
        {
            const float* p = src.ptr<float>(y);
            for (int x = 0; x < cols; ++x)
                line[(size_t)x] = (double)p[x];
        }
        else
        {
            const uint8_t* p = src.ptr<uint8_t>(y);
            for (int x = 0; x < cols; ++x)
                line[(size_t)x] = (double)p[x];
        }
        deriche1Line(line.data(), cols, res, alpha);
        for (int x = 0; x < cols; ++x)
            q[x] = res[(size_t)x];
    }

    dst.create(rows, cols, isFloat ? CV_32F : CV_8U);
#ifdef _OPENMP
#pragma omp parallel for schedule(static) private(line, res)
#endif
    for (int x = 0; x < cols; ++x)
    {
        line.resize((size_t)rows);
        for (int y = 0; y < rows; ++y)
            line[(size_t)y] = mid.at<double>(y, x);
        deriche1Line(line.data(), rows, res, alpha);
        if (isFloat)
        {
            for (int y = 0; y < rows; ++y)
                dst.at<float>(y, x) = (float)res[(size_t)y];
        }
        else
        {
            for (int y = 0; y < rows; ++y)
            {
                const int v = (int)std::floor(res[(size_t)y] + 0.5);
                dst.at<uint8_t>(y, x) = (uint8_t)std::max(0, std::min(255, v));
            }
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
    // out[0..n-1] 稍后全部写入，无需逐次清零（复用线程局部缓冲时也安全）。
    if (n <= 0)
    {
        out.clear();
        return;
    }
    if ((int)out.size() != n)
        out.resize((size_t)n);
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
    // 逐行复用的线程局部缓冲：本行读到的每个 F/B 下标都会被重写。
    static thread_local std::vector<double> F, B;
    if ((int)F.size() < n + 2)
    {
        F.resize((size_t)n + 2);
        B.resize((size_t)n + 2);
    }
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
    const bool isFloat = (src.depth() == CV_32F);
    cv::Mat mid(rows, cols, CV_64F);
    std::vector<double> line((size_t)std::max(rows, cols));
    std::vector<double> res;

#ifdef _OPENMP
#pragma omp parallel for schedule(static) private(line, res)
#endif
    for (int y = 0; y < rows; ++y)
    {
        double* q = mid.ptr<double>(y);
        line.resize((size_t)cols);
        if (isFloat)
        {
            const float* p = src.ptr<float>(y);
            for (int x = 0; x < cols; ++x)
                line[(size_t)x] = (double)p[x];
        }
        else
        {
            const uint8_t* p = src.ptr<uint8_t>(y);
            for (int x = 0; x < cols; ++x)
                line[(size_t)x] = (double)p[x];
        }
        deriche2Line(line.data(), cols, res, alpha);
        for (int x = 0; x < cols; ++x)
            q[x] = res[(size_t)x];
    }

    dst.create(rows, cols, isFloat ? CV_32F : CV_8U);
#ifdef _OPENMP
#pragma omp parallel for schedule(static) private(line, res)
#endif
    for (int x = 0; x < cols; ++x)
    {
        line.resize((size_t)rows);
        for (int y = 0; y < rows; ++y)
            line[(size_t)y] = mid.at<double>(y, x);
        deriche2Line(line.data(), rows, res, alpha);
        if (isFloat)
        {
            for (int y = 0; y < rows; ++y)
                dst.at<float>(y, x) = (float)res[(size_t)y];
        }
        else
        {
            for (int y = 0; y < rows; ++y)
            {
                const int v = (int)std::floor(res[(size_t)y] + 0.5);
                dst.at<uint8_t>(y, x) = (uint8_t)std::max(0, std::min(255, v));
            }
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

/// Deriche2 一阶导数（奇对称核 d[k] = -sin(αk)E^k / Σ sin(αk)E^k）
/// 的精确递推。由 sub_181839160 的 AVX 循环反推并经 1D 实测逐值验证
/// （step 位于行 3/60 时边界值也逐值一致，含端点 0.0）：
///   F[k] = d1·F[k-1] + d2·F[k-2] + d[1]·x[k-1]   (d1=2Ecosα, d2=-E²)
///   B[k] = d1·B[k+1] + d2·B[k+2] + d[1]·x[k+1]
///   y[k] = F[k] - B[k]
/// 初值（prologue）用 **截断到 αk<π 的核** 对反射样本求和：
///   F[0],F[1] = Σ_{j=1..J} d[j]·x[k-j]，B[n-2],B[n-1] = Σ d[j]·x[k+j]，
///   J = max{k : αk < π}，反射 reflect-101（i<0→-i、i≥n→2n-2-i）。
void deriche2DerivAxis(const cv::Mat& src, cv::Mat& dst, double alpha, int axis)
{
    const int rows = src.rows, cols = src.cols;
    const int n = (axis == 0) ? rows : cols;
    const int m = (axis == 0) ? cols : rows;
    dst.create(rows, cols, CV_64F);
    const double kPi = 3.14159265358979323846;
    const double E = std::exp(-alpha);
    const double C = std::cos(alpha);
    const double d1 = 2.0 * E * C;
    const double d2 = -E * E;
    // 归一化奇对称核（全部项；ε 截止与 double 精度一致）。
    std::vector<double> D(1, 0.0);
    double ss = 0.0;
    {
        double ek = E;
        for (int k = 1; k <= 100000; ++k, ek *= E)
        {
            const double w = std::sin(alpha * (double)k) * ek;
            D.push_back(-w);
            ss += w;
            if (ek < 1e-16 && alpha * (double)k > kPi)
                break;
        }
    }
    if (std::fabs(ss) < 1e-300)
        ss = 1.0;
    for (size_t k = 1; k < D.size(); ++k)
        D[k] /= ss;
    // prologue 截断长度 J（αk < π）。
    int J = 1;
    while (alpha * (double)(J + 1) < kPi && J + 1 < (int)D.size() - 1)
        ++J;

    // 单条线（长度 n）的递推；状态缓冲按线程复用。
    auto computeLine = [&](const double* xp, double* outp) {
        static thread_local std::vector<double> F, B;
        if ((int)F.size() < n + 2)
        {
            F.resize((size_t)n + 2);
            B.resize((size_t)n + 2);
        }
        // reflect-101 取样（以 xp 为源）。
        auto xa = [&](int i) {
            if (n == 1)
                return xp[0];
            const int p = 2 * n - 2;
            i %= p;
            if (i < 0)
                i += p;
            return (i < n) ? xp[(size_t)i] : xp[(size_t)(p - i)];
        };
        // F[0..n]、B[0..n] 本行全部重写，无需逐行清零。
        if (n >= 2)
        {
            for (int k = 0; k <= 1; ++k)
            {
                double s0 = 0.0;
                for (int t = 1; t <= J; ++t)
                    s0 += D[(size_t)t] * xa(k - t);
                F[(size_t)k] = s0;
            }
            for (int k = n - 2; k <= n - 1; ++k)
            {
                double s0 = 0.0;
                for (int t = 1; t <= J; ++t)
                    s0 += D[(size_t)t] * xa(k + t);
                B[(size_t)k] = s0;
            }
            for (int k = 2; k < n; ++k)
                F[(size_t)k] = d1 * F[(size_t)k - 1] +
                               d2 * F[(size_t)k - 2] +
                               D[1] * xp[(size_t)k - 1];
            for (int k = n - 3; k >= 0; --k)
                B[(size_t)k] = d1 * B[(size_t)k + 1] +
                               d2 * B[(size_t)k + 2] +
                               D[1] * xp[(size_t)k + 1];
        }
        else if (n == 1)
        {
            F[0] = B[0] = 0.0;
        }
        for (int i = 0; i < n; ++i)
            outp[(size_t)i] = F[(size_t)i] - B[(size_t)i];
    };
    if (axis == 1)
    {
        // 行方向：源/目标是连续行，直接按行递归。
#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
        for (int j = 0; j < m; ++j)
            computeLine(src.ptr<double>(j), dst.ptr<double>(j));
        return;
    }
    // 列方向：按 8 列一组处理。每行读取 8 个连续 double（整条 cache
    // line 全部用上），gather 到 8 条连续行后逐条递归再散回，避免跨步
    // 访问 8× 放大（65 MPix 大图上列方向是主要带宽瓶颈）。
    constexpr int kG = 8;
    const int nb = (cols + kG - 1) / kG;
#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
    for (int b = 0; b < nb; ++b)
    {
        const int c0 = b * kG;
        const int g = std::min(kG, cols - c0);
        static thread_local std::vector<double> xs, os;
        xs.resize((size_t)g * n);
        os.resize((size_t)g * n);
        for (int i = 0; i < n; ++i)
        {
            const double* row = src.ptr<double>(i) + c0;
            for (int l = 0; l < g; ++l)
                xs[(size_t)l * n + i] = row[l];
        }
        for (int l = 0; l < g; ++l)
            computeLine(&xs[(size_t)l * n], &os[(size_t)l * n]);
        for (int i = 0; i < n; ++i)
        {
            double* row = dst.ptr<double>(i) + c0;
            for (int l = 0; l < g; ++l)
                row[l] = os[(size_t)l * n + i];
        }
    }
}

} // namespace

Image smoothImage(const Image& src, const std::string& filter, double alpha)
{
    if (src.empty())
        throw std::invalid_argument("smooth_image: empty image");
    // HALCON 的 smooth_image 对 byte/real 都支持；这里的 deriche2 已把
    // 递推/边界按 double 实现并验证到 float 精度（HALCON real 输出
    // 逐值 <=1.6e-5），因此允许 Float。gauss/deriche1 目前只验证了
    // byte 路径。
    if (src.type() != PixelType::Byte &&
        !(src.type() == PixelType::Float &&
          (filter == "deriche2" || filter == "deriche1" ||
           filter == "gauss")))
        throw std::invalid_argument(
            "smooth_image: only byte images (and Float for "
            "gauss/deriche1/deriche2) are verified");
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

/// IPCDCorrection（RVA 0x183da20）在 flag≠0（byte 图路径）时生成的
/// 90 级修正表，直接用 probe_corr 从 halcon.dll 导出（cd_1.txt）。
/// 与 flag=0 的 sec(deg) 不同：45° 处为 4/3 而非 √2，0/90° 为 1。
static const double kCdByteTable[91] = {
    1, 1.0000052253951368, 1.0000410991536681, 1.0001364178738563,
    1.0003181242914145, 1.0006114832191217, 1.0010402498085162,
    1.0016268301823092, 1.0023924346178741, 1.0033572235687351,
    1.004540446896482, 1.0059605767535429, 1.0076354346110583,
    1.0095823129685635, 1.0118180923158908, 1.0143593539448981,
    1.0172224892313377, 1.0204238060271611, 1.0239796328224555,
    1.0279064213554563, 1.0322208483700153, 1.0369399172438689,
    1.0420810602391879, 1.0476622421605486, 1.053702066245825,
    1.0602198831639866, 1.0672359040518407, 1.0747713185909886,
    1.0828484192085985, 1.0914907325830501, 1.1007231597506544,
    1.1105721262453048, 1.121065743862532, 1.1322339858270647,
    1.1441088773634602, 1.1567247039285147, 1.1701182396688998,
    1.1843289990263119, 1.199399514835515, 1.2153756467604775,
    1.232306924505471, 1.2502469309401414, 1.269253731112975,
    1.2893903541244791, 1.3107253360247468, 1.333333333333333,
    1.3107253360247468, 1.2893903541244791, 1.269253731112975,
    1.2502469309401418, 1.232306924505471, 1.2153756467604777,
    1.199399514835515, 1.1843289990263119, 1.1701182396688998,
    1.1567247039285147, 1.1441088773634602, 1.1322339858270645,
    1.121065743862532, 1.1105721262453043, 1.1007231597506544,
    1.0914907325830501, 1.0828484192085985, 1.0747713185909886,
    1.0672359040518407, 1.0602198831639866, 1.053702066245825,
    1.0476622421605486, 1.0420810602391879, 1.0369399172438691,
    1.0322208483700153, 1.0279064213554563, 1.0239796328224555,
    1.0204238060271611, 1.0172224892313377, 1.0143593539448981,
    1.0118180923158906, 1.0095823129685635, 1.0076354346110588,
    1.0059605767535429, 1.004540446896482, 1.0033572235687351,
    1.0023924346178741, 1.0016268301823092, 1.0010402498085162,
    1.0006114832191215, 1.0003181242914145, 1.0001364178738563,
    1.0000410991536681, 1.000005225395137, 1};

/// AmpPhi 的毫弧度系数表（IPRecFilter.c sub_1818383A0 生成，3143 项）。
///
/// 证据（2026-11-29）：
///   · 反汇编 sub_1818383A0 的循环：每项按角度 a_i 计算并把 float32 值
///     写入两个表；标量路径使用其中 1/cos、1/sin 的那一张；
///   · 用探针直接调用该初始化函数 dump 出 3143 个 float
///     （_work/rt_probe/gauss_probe/amp_table_0.txt），本公式生成值与
///     dump 在 0..3141 全部 **逐位相同**（3142 未被写入，保持 0）；
///   · 角度步长 a_i = i·π/3142（不是 i/1000；AmpPhi 的索引是
///     idx=trunc(φ·1000)，二者在量化误差内一致）。
///
///   tab[i] = a<π/4 ? 1/cos(a) : a<=3π/4 ? 1/sin(a) : -1/cos(a)
static const std::vector<float>& ampPhiTable()
{
    static const std::vector<float> table = [] {
        const double kPi = 3.14159265358979323846;
        const double step = kPi / 3142.0;
        std::vector<float> t(3143, 0.0f);
        for (int i = 0; i <= 3141; ++i)
        {
            const double a = step * (double)i;
            double v;
            if (a < kPi / 4.0)
                v = 1.0 / std::cos(a);
            else if (a <= 3.0 * kPi / 4.0)
                v = 1.0 / std::sin(a);
            else
                v = -1.0 / std::cos(a);
            t[(size_t)i] = (float)v;
        }
        return t;
    }();
    return table;
}

#include "amp_phi_lanser_table.inc"

const std::vector<float>& ampPhiTableForTest() { return ampPhiTable(); }

/// AmpPhi 幅值合成（sub_181836BC0 / sub_18183AA40 共用，2026-11-29 解码）：
///   if (|gx|>=0.01 || |gy|>=0.01)
///     φ = atan2(gx, gy)；若 φ<0 则 +π（折到 [0,π]）
///     idx = trunc(φ·1000) ∈ [0,3141]
///     amp = |(π/4<=φ<=3π/4 ? gx : gy) · tab[idx]|（tab 依 lanser 标志选择）
///   否则 amp = 0；结果按 worker 的 `*v119 = v156` 存为 float32。
///
/// cdByteTable=true 走 byte 图 IPFBVDEAmpPhi（sub_181839160）的
/// IPCDCorrection 路径：φ 折到 [0°,90°] 后取整度 d，系数为 91 项
/// `kCdByteTable[d]`（45°=4/3，0°/90°=1），comp 仍按 φ∈[45°,135°]
/// 选 gx、否则 gy；amp=trunc(|comp·coef|+0.5)。实测在 noise golden
/// 图上与 HALCON 内部 byte amp 逐值 3962/4096（±1 共 133、±2 共 1）。
cv::Mat ampPhiFromGradients(const cv::Mat& gx, const cv::Mat& gy,
                            bool lanserTable, bool cdByteTable)
{
    const double kPi = 3.14159265358979323846;
    cv::Mat amp(gx.rows, gx.cols, CV_64F);
#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
    for (int y = 0; y < gx.rows; ++y)
    {
        const double* px = gx.ptr<double>(y);
        const double* py = gy.ptr<double>(y);
        double* pa = amp.ptr<double>(y);
        for (int x = 0; x < gx.cols; ++x)
        {
            const double gxV = px[x], gyV = py[x];
            double v = 0.0;
            if (std::fabs(gxV) >= 0.01 || std::fabs(gyV) >= 0.01)
            {
                double phi = std::atan2(gxV, gyV);
                if (phi < 0.0)
                    phi += kPi;
                const bool useGx =
                    (phi >= 0.7853981633974483 &&
                     phi <= 2.356194490192345);
                if (cdByteTable)
                {
                    // byte 图 IPFBVDEAmpPhi：φ 折到 [0°,90°] 取整度查
                    // IPCDCorrection 的 91 项修正表。
                    const double deg = phi * 180.0 / kPi;
                    double folded = (deg <= 90.0) ? deg : 180.0 - deg;
                    int d = (int)std::floor(folded + 0.5);
                    d = std::max(0, std::min(90, d));
                    const double comp = useGx ? gxV : gyV;
                    v = std::fabs(comp * kCdByteTable[d]);
                }
                else
                {
                    int idx = (int)(phi * 1000.0);
                    idx = std::max(0, std::min(3141, idx));
                    const double coef =
                        lanserTable
                            ? (double)kAmpPhiLanserTable[(size_t)idx]
                            : (double)ampPhiTable()[(size_t)idx];
                    const double comp = useGx ? gxV : gyV;
                    v = std::fabs(comp * coef);
                }
            }
            pa[x] = (double)(float)v;
        }
    }
    return amp;
}

cv::Mat deriche2Amplitude(const cv::Mat& src, double alpha,
                          bool internalByteCorrect, bool lanserTable,
                          bool cdByteTable)
{
    if (src.empty())
        throw std::invalid_argument("deriche2Amplitude: empty image");
    if (src.type() != CV_8U)
        throw std::invalid_argument("deriche2Amplitude: only CV_8U images");
    if (!(alpha > 0.0))
        throw std::invalid_argument("deriche2Amplitude: Alpha must be > 0");

    const int rows = src.rows, cols = src.cols;
    // 平滑轴直接读 byte 源（逐像素转 double 与 convertTo 逐位相同），
    // 省掉一张全尺寸 CV_64F 源图（大图 65 MPix 约 523MB 读写）。

    const Deriche2AmpKernels kk = deriche2AmpKernels(alpha);
    // 平滑轴用 deriche2Line（与 IPFFVDSFilter 相同的 prologue 递推，
    // 已在 smooth_image 的 deriche2 golden 上逐字节验证），而不是
    // 直接镜像卷积——HALCON 的 S 轴边界是状态初值截断而非无限镜像。
    auto smoothLineAxis = [&](const cv::Mat& in, cv::Mat& out, int axis) {
        const int rows = in.rows, cols = in.cols;
        const int n = (axis == 0) ? rows : cols;
        const int m = (axis == 0) ? cols : rows;
        out.create(rows, cols, CV_64F);
        auto computeLine = [&](const double* xp, double* outp) {
            static thread_local std::vector<double> res;
            deriche2Line(xp, n, res, alpha);
            std::memcpy(outp, res.data(), (size_t)n * sizeof(double));
        };
        if (axis == 1)
        {
#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
            for (int j = 0; j < m; ++j)
            {
                static thread_local std::vector<double> line;
                if ((int)line.size() != n)
                    line.resize((size_t)n);
                const uchar* rp = in.ptr<uchar>(j);
                for (int i = 0; i < n; ++i)
                    line[(size_t)i] = (double)rp[i];
                computeLine(line.data(), out.ptr<double>(j));
            }
            return;
        }
        // 列方向：按 8 列一组 gather 到连续行（同 deriche2DerivAxis）。
        constexpr int kG = 8;
        const int nb = (cols + kG - 1) / kG;
#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
        for (int b = 0; b < nb; ++b)
        {
            const int c0 = b * kG;
            const int g = std::min(kG, cols - c0);
            static thread_local std::vector<double> xs, os;
            xs.resize((size_t)g * n);
            os.resize((size_t)g * n);
            for (int i = 0; i < n; ++i)
            {
                const uchar* row = in.ptr<uchar>(i) + c0;
                for (int l = 0; l < g; ++l)
                    xs[(size_t)l * n + i] = (double)row[l];
            }
            for (int l = 0; l < g; ++l)
                computeLine(&xs[(size_t)l * n], &os[(size_t)l * n]);
            for (int i = 0; i < n; ++i)
            {
                double* row = out.ptr<double>(i) + c0;
                for (int l = 0; l < g; ++l)
                    row[l] = os[(size_t)l * n + i];
            }
        }
    };
    const bool ampProf = std::getenv("HV_AMP_PROF") != nullptr;
    const auto ampT0 = std::chrono::steady_clock::now();
    const bool dumpSmooth = std::getenv("HV_DUMP_SMOOTH") != nullptr;
    static int smoothDumpId = 0;
    if (dumpSmooth)
        ++smoothDumpId;
    auto dumpPlane = [&](const cv::Mat& m, const char* nm) {
        char fn[64];
        std::snprintf(fn, sizeof(fn), "%s_%d.txt", nm, smoothDumpId);
        FILE* f = std::fopen(fn, "w");
        if (!f)
            return;
        for (int y = 0; y < rows; ++y)
        {
            for (int x = 0; x < cols; ++x)
                std::fprintf(f, "%.17g ", m.at<double>(y, x));
            std::fprintf(f, "\n");
        }
        std::fclose(f);
    };
    // 逐轴“平滑→求导→释放”：峰值从 5 张全尺寸 double 平面降到 3 张
    // （大图 9344×7000 上约省 2×523MB）；结果逐位不变。
    cv::Mat gx, gy;
    double msSmooth = 0.0, msDeriv = 0.0;
    auto ms = [](auto a, auto b) {
        return std::chrono::duration<double, std::milli>(b - a).count();
    };
    {
        cv::Mat sy;
        smoothLineAxis(src, sy, 0); // S_y
        const auto t1 = std::chrono::steady_clock::now();
        deriche2DerivAxis(sy, gx, alpha, 1); // gx = H_x(S_y I)
        const auto t2 = std::chrono::steady_clock::now();
        msSmooth += ms(ampT0, t1);
        msDeriv += ms(t1, t2);
        if (dumpSmooth)
            dumpPlane(sy, "smooth_sy");
    }
    {
        cv::Mat sx;
        const auto t2 = std::chrono::steady_clock::now();
        smoothLineAxis(src, sx, 1); // S_x
        const auto t3 = std::chrono::steady_clock::now();
        deriche2DerivAxis(sx, gy, alpha, 0); // gy = H_y(S_x I)
        const auto t4 = std::chrono::steady_clock::now();
        msSmooth += ms(t2, t3);
        msDeriv += ms(t3, t4);
        if (dumpSmooth)
            dumpPlane(sx, "smooth_sx");
    }
    const auto ampT1 = std::chrono::steady_clock::now(); // 已含在 msSmooth/msDeriv
    const auto ampT2 = ampT1;

    if (std::getenv("HV_DUMP_SMOOTH"))
    {
        // 与 probe_hook_amp 的 a2/a3 对照：导出我们的 gx/gy。
        static int derivDumpId = 0;
        ++derivDumpId;
        for (int axis = 0; axis < 2; ++axis)
        {
            char fn[64];
            std::snprintf(fn, sizeof(fn), "deriv_%s_%d.txt",
                          axis == 0 ? "gx" : "gy", derivDumpId);
            FILE* f = std::fopen(fn, "w");
            if (!f)
                continue;
            const cv::Mat& m = (axis == 0) ? gx : gy;
            for (int y = 0; y < rows; ++y)
            {
                for (int x = 0; x < cols; ++x)
                    std::fprintf(f, "%.17g ", m.at<double>(y, x));
                std::fprintf(f, "\n");
            }
            std::fclose(f);
        }
    }

    // 内部 AmpPhi 路径：cdByteTable=true 走 byte 图 IPFBVDEAmpPhi 的
    // IPCDCorrection 91 项整度表（estimate_noise）；否则走
    // edges_sub_pix facet 链路的 3143 项毫弧度 sec 表。
    if (internalByteCorrect)
    {
        cv::Mat ampOut = ampPhiFromGradients(gx, gy, lanserTable, cdByteTable);
        if (ampProf)
        {
            const auto ampT3 = std::chrono::steady_clock::now();
            std::fprintf(stderr,
                         "[amp.prof] smooth=%.1fms deriv=%.1fms ampPhi=%.1fms\n",
                         msSmooth, msDeriv, ms(ampT2, ampT3));
        }
        return ampOut;
    }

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
    // 诊断：HV_DUMP_AMP_PRE 时导出取整前的 hi*coef，便于与 HALCON
    // 的 .5 边界对照（测试只用 amp 本身）。
    const bool dumpPre = std::getenv("HV_DUMP_AMP_PRE") != nullptr;
    cv::Mat ampPre, ampHi, ampLo;
    cv::Mat ampIdx;
    if (dumpPre)
    {
        ampPre.create(rows, cols, CV_64F);
        ampHi.create(rows, cols, CV_64F);
        ampIdx.create(rows, cols, CV_64F);
        ampLo.create(rows, cols, CV_64F);
    }
#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
    for (int y = 0; y < rows; ++y)
    {
        const double* px = gx.ptr<double>(y);
        const double* py = gy.ptr<double>(y);
        double* pa = amp.ptr<double>(y);
        double* pp = dumpPre ? ampPre.ptr<double>(y) : nullptr;
        double* ph = dumpPre ? ampHi.ptr<double>(y) : nullptr;
        double* pi = dumpPre ? ampIdx.ptr<double>(y) : nullptr;
        double* pl = dumpPre ? ampLo.ptr<double>(y) : nullptr;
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
            // 公开 edges_image/smooth_image 路径用 sec(deg)。
            const double coef = 1.0 / std::cos((double)deg * kPi / 180.0);
            if (pp)
            {
                pp[x] = hi * coef;
                ph[x] = hi;
                pi[x] = (double)idx * 1000.0 + (double)deg;
                pl[x] = lo;
            }
            pa[x] = std::floor(hi * coef + 0.5);
        }
    }
    if (dumpPre)
    {
        FILE* f = std::fopen("der2_amp_pre.txt", "w");
        if (f)
        {
            for (int y = 0; y < rows; ++y)
            {
                for (int x = 0; x < cols; ++x)
                    std::fprintf(f, "%.17g,%.17g,%.17g,%.17g ",
                                 ampPre.at<double>(y, x),
                                 ampHi.at<double>(y, x),
                                 ampIdx.at<double>(y, x),
                                 ampLo.at<double>(y, x));
                std::fprintf(f, "\n");
            }
            std::fclose(f);
        }
    }
    return amp;
}

// ================================================================ deriche1
//
// edges_image/edges_sub_pix 的 deriche1 幅值：与 deriche2 同族的可分离
// 一阶递推滤波，但核为
//   平滑 s[k] = (1+α|k|)E^{|k|}（E=e^{-α}，归一化到单位增益）；
//   导数 h[k] = kE^{|k|}（奇对称，归一化到阶跃峰值 1）。
// 证据（2026-11-29）：
//   · xdest_fsize(1,0)/(1,1) 的权重（probe_xdest）：s、h 如上；
//   · 探针 IPEdges(filter=1, alpha=1) 在 STEP 上的 gx 剖面与“完整核 +
//     reflect-101”卷积逐点一致（内部最大差 0.07/160）；见
//     _work/rt_probe/gauss_probe/ip_f1_step_gx.txt。
//   · 幅值与 deriche2 同一 AmpPhi 合成（tab0；lanser1 用 lanser 表）。

namespace {

/// 一阶导数轴。W[i]=Σ_{k≥1} kE^k x[i-k]（因果），V[i]=Σ_{k≥1} kE^k x[i+k]
/// （反因果），y=(V-W)/ΣkE^k；初值用镜像样本的完整核求和。
void deriche1DerivAxis(const cv::Mat& src, cv::Mat& dst, double alpha,
                       int axis)
{
    const int rows = src.rows, cols = src.cols;
    const int n = (axis == 0) ? rows : cols;
    const int m = (axis == 0) ? cols : rows;
    dst.create(rows, cols, CV_64F);
    const double E = std::exp(-alpha);
    const double d1 = 2.0 * E, d2 = -E * E;

    // 核 h[k]=kE^k，归一化用 Σ h[k]；尾部 <1e-18 截止。
    std::vector<double> h(1, 0.0);
    double sumH = 0.0;
    {
        double ek = E;
        for (int k = 1; k <= 100000; ++k, ek *= E)
        {
            const double w = (double)k * ek;
            h.push_back(w);
            sumH += w;
            if (w < 1e-18 && k >= 8)
                break;
        }
    }
    if (!(sumH > 0.0))
        sumH = 1.0;
    const int K = (int)h.size() - 1;

    auto computeLine = [&](const double* xp, double* outp) {
        static thread_local std::vector<double> W, V;
        if ((int)W.size() != n)
        {
            W.resize((size_t)n);
            V.resize((size_t)n);
        }
        const auto xa = [&](int i) -> double {
            return xp[(size_t)mirrorIndex(i, n)];
        };
        // 初值：完整核截断求和（镜像取样）。
        if (n >= 2)
        {
            for (int i = 0; i <= 1; ++i)
            {
                double s0 = 0.0;
                for (int k = 1; k <= K; ++k)
                    s0 += h[(size_t)k] * xa(i - k);
                W[(size_t)i] = s0;
            }
            for (int i = n - 2; i <= n - 1; ++i)
            {
                double s0 = 0.0;
                for (int k = 1; k <= K; ++k)
                    s0 += h[(size_t)k] * xa(i + k);
                V[(size_t)i] = s0;
            }
            for (int i = 2; i < n; ++i)
                W[(size_t)i] = d1 * W[(size_t)i - 1] +
                               d2 * W[(size_t)i - 2] + E * xp[(size_t)i - 1];
            for (int i = n - 3; i >= 0; --i)
                V[(size_t)i] = d1 * V[(size_t)i + 1] +
                               d2 * V[(size_t)i + 2] + E * xp[(size_t)i + 1];
        }
        else
        {
            // n == 1：奇对称核在镜像下相互抵消。
            for (int i = 0; i < n; ++i)
                W[(size_t)i] = V[(size_t)i] = 0.0;
        }
        for (int i = 0; i < n; ++i)
            outp[(size_t)i] = (V[(size_t)i] - W[(size_t)i]) / sumH;
    };
    if (axis == 1)
    {
#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
        for (int j = 0; j < m; ++j)
            computeLine(src.ptr<double>(j), dst.ptr<double>(j));
        return;
    }
    constexpr int kG = 8;
    const int nb = (cols + kG - 1) / kG;
#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
    for (int blk = 0; blk < nb; ++blk)
    {
        const int c0 = blk * kG;
        const int g = std::min(kG, cols - c0);
        static thread_local std::vector<double> xs, os;
        xs.resize((size_t)g * n);
        os.resize((size_t)g * n);
        for (int i = 0; i < n; ++i)
        {
            const double* row = src.ptr<double>(i) + c0;
            for (int l = 0; l < g; ++l)
                xs[(size_t)l * n + i] = row[l];
        }
        for (int l = 0; l < g; ++l)
            computeLine(&xs[(size_t)l * n], &os[(size_t)l * n]);
        for (int i = 0; i < n; ++i)
        {
            double* row = dst.ptr<double>(i) + c0;
            for (int l = 0; l < g; ++l)
                row[l] = os[(size_t)l * n + i];
        }
    }
}

} // namespace

void deriche1Gradients(const cv::Mat& src, double alpha, cv::Mat& gx,
                       cv::Mat& gy)
{
    if (src.empty())
        throw std::invalid_argument("deriche1Gradients: empty image");
    if (src.type() != CV_8U)
        throw std::invalid_argument("deriche1Gradients: only CV_8U images");
    if (!(alpha > 0.0))
        throw std::invalid_argument("deriche1Gradients: Alpha must be > 0");

    const int rows = src.rows, cols = src.cols;
    // 平滑轴直接读 byte 源（与 convertTo 后逐位相同），省一张全尺寸
    // CV_64F 源图。
    auto smoothAxis = [&](const cv::Mat& in, cv::Mat& out, int axis) {
        const int rr = in.rows, cc = in.cols;
        const int n = (axis == 0) ? rr : cc;
        const int m = (axis == 0) ? cc : rr;
        out.create(rr, cc, CV_64F);
        auto computeLine = [&](const double* xp, double* outp) {
            static thread_local std::vector<double> res;
            deriche1Line(xp, n, res, alpha);
            std::memcpy(outp, res.data(), (size_t)n * sizeof(double));
        };
        if (axis == 1)
        {
#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
            for (int j = 0; j < m; ++j)
            {
                static thread_local std::vector<double> line;
                if ((int)line.size() != n)
                    line.resize((size_t)n);
                const uchar* rp = in.ptr<uchar>(j);
                for (int i = 0; i < n; ++i)
                    line[(size_t)i] = (double)rp[i];
                computeLine(line.data(), out.ptr<double>(j));
            }
            return;
        }
        constexpr int kG = 8;
        const int nb = (cc + kG - 1) / kG;
#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
        for (int blk = 0; blk < nb; ++blk)
        {
            const int c0 = blk * kG;
            const int g = std::min(kG, cc - c0);
            static thread_local std::vector<double> xs, os;
            xs.resize((size_t)g * n);
            os.resize((size_t)g * n);
            for (int i = 0; i < n; ++i)
            {
                const uchar* row = in.ptr<uchar>(i) + c0;
                for (int l = 0; l < g; ++l)
                    xs[(size_t)l * n + i] = (double)row[l];
            }
            for (int l = 0; l < g; ++l)
                computeLine(&xs[(size_t)l * n], &os[(size_t)l * n]);
            for (int i = 0; i < n; ++i)
            {
                double* row = out.ptr<double>(i) + c0;
                for (int l = 0; l < g; ++l)
                    row[l] = os[(size_t)l * n + i];
            }
        }
    };
    {
        cv::Mat sy;
        smoothAxis(src, sy, 0);
        deriche1DerivAxis(sy, gx, alpha, 1); // gx = D_x(S_y I)
    }
    {
        cv::Mat sx;
        smoothAxis(src, sx, 1);
        deriche1DerivAxis(sx, gy, alpha, 0); // gy = D_y(S_x I)
    }
}

cv::Mat deriche1Amplitude(const cv::Mat& src, double alpha, bool lanserTable)
{
    cv::Mat gx, gy;
    deriche1Gradients(src, alpha, gx, gy);
    return ampPhiFromGradients(gx, gy, lanserTable, false);
}

cv::Mat deriche1AmplitudeFromGradients(const cv::Mat& gx, const cv::Mat& gy,
                                       bool lanserTable)
{
    return ampPhiFromGradients(gx, gy, lanserTable, false);
}

} // namespace hv
