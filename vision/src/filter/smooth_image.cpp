#include "smooth_image.h"
#include "cd_byte_tables.inc"

#include <immintrin.h>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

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

/// 线程本地暂存：gauss 的横向中间结果是 rows*cols 个 int32（512² 为 1 MB）。
/// 每次调用都重新分配并清零在 0.5 ms 量级的算子上是可见的固定开销
/// （与 `gauss_filter` 的 §4.11 同因）。只在调用线程内被写，无需加锁；
/// 超过 kTlsCap 的大图回退一次性分配。
thread_local std::vector<int32_t> tl_smoothTmp;
const size_t kTlsCapSmooth = (size_t)1 << 20;   // ≤ 4 MB 走线程本地缓冲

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

    // 完整 1D 核（中心在 r，镜像对称，和 1024）。
    const int nt = 2 * r + 1;
    std::vector<int32_t> kf((size_t)nt);
    for (int i = 0; i < nt; ++i)
        kf[(size_t)i] = half[(size_t)std::abs(i - r)];

    // 横向 mirror 索引表：xmap[x+t+r] = mirrorIndex(x+t, cols)。原实现把
    // mirrorIndex() 放在逐像素内层循环里（每像素 nt 次分支），外提等价。
    std::vector<int32_t> xmap((size_t)cols + nt - 1);
    for (int i = 0; i < (int)xmap.size(); ++i)
        xmap[(size_t)i] = mirrorIndex(i - r, cols);
    const int32_t* xm = xmap.data();

    // 内部列 [r, cols-r) 的取样下标恰好连续（idx == x+i-r），可整段向量化；
    // 其余列（图比核还窄时是全部列）走 xmap。
    const bool hasInterior = cols > 2 * r;
    const int vecBeg = hasInterior ? r : cols;
    const int interiorEnd = hasInterior ? cols - r : cols;
    const int vecEnd = vecBeg + ((interiorEnd - vecBeg) & ~7);

    const size_t need = (size_t)rows * cols;
    std::vector<int32_t> bigBuf;
    int32_t* tmp = nullptr;
    if (need <= kTlsCapSmooth)
    {
        if (tl_smoothTmp.size() < need)
            tl_smoothTmp.resize(need);
        tmp = tl_smoothTmp.data();
    }
    else
    {
        bigBuf.resize(need);
        tmp = bigBuf.data();
    }
    dst.create(rows, cols, CV_8U);

    // AVX2：8 个相邻列 × 同一个核系数的乘加。整数加法可交换，累加顺序不影响
    // 结果；唯一一次舍入仍在第二遍末尾的 (s + (1<<19)) >> 20，故逐位不变。
    std::vector<__m256i> kvec((size_t)nt);
    for (int i = 0; i < nt; ++i)
        kvec[(size_t)i] = _mm256_set1_epi32(kf[(size_t)i]);
    const __m256i rnd = _mm256_set1_epi32(1 << 19);

    // 两遍合并进同一个并行区：第一遍 omp for 结束处的隐式 barrier 正是
    // 两遍之间的依赖点，省掉一次并行区启动/回收。
#ifdef _OPENMP
#pragma omp parallel
#endif
    {
        // ---- 第一遍：横向，结果单位 1/1024（最大 255*1024 < 2^31）。
#ifdef _OPENMP
#pragma omp for schedule(static)
#endif
        for (int y = 0; y < rows; ++y)
        {
            const uint8_t* p = src.ptr<uint8_t>(y);
            int32_t* q = tmp + (size_t)y * cols;
            int x = 0;
            for (; x < vecBeg; ++x)
            {
                const int32_t* idx = xm + x;
                int32_t s = 0;
                for (int i = 0; i < nt; ++i)
                    s += kf[(size_t)i] * (int32_t)p[idx[i]];
                q[x] = s;
            }
            for (; x < vecEnd; x += 8)
            {
                const uint8_t* pb = p + x - r;
                __m256i acc = _mm256_setzero_si256();
                for (int i = 0; i < nt; ++i)
                {
                    const __m256i px = _mm256_cvtepu8_epi32(
                        _mm_loadl_epi64((const __m128i*)(pb + i)));
                    acc = _mm256_add_epi32(acc,
                                           _mm256_mullo_epi32(px, kvec[(size_t)i]));
                }
                _mm256_storeu_si256((__m256i*)(q + x), acc);
            }
            for (; x < cols; ++x)
            {
                const int32_t* idx = xm + x;
                int32_t s = 0;
                for (int i = 0; i < nt; ++i)
                    s += kf[(size_t)i] * (int32_t)p[idx[i]];
                q[x] = s;
            }
        }

        // ---- 第二遍：纵向，累加到 1/1024²，最后一次四舍五入。
        const int32_t* rowPtrsBuf[128];   // 最大的核表是 Alpha=0.1 → nt=95
        std::vector<const int32_t*> rowPtrsDyn;
        const int32_t** rowPtrs = rowPtrsBuf;
        if (nt > 128)
        {
            rowPtrsDyn.resize((size_t)nt);
            rowPtrs = rowPtrsDyn.data();
        }
#ifdef _OPENMP
#pragma omp for schedule(static)
#endif
        for (int y = 0; y < rows; ++y)
        {
            for (int i = 0; i < nt; ++i)
                rowPtrs[i] = tmp + (size_t)mirrorIndex(y + i - r, rows) * cols;
            uint8_t* q = dst.ptr<uint8_t>(y);
            int x = 0;
            for (; x < vecBeg; ++x)
            {
                int32_t s = 0;
                for (int i = 0; i < nt; ++i)
                    s += kf[(size_t)i] * rowPtrs[i][x];
                q[x] = (uint8_t)std::max(0, std::min(255, (s + (1 << 19)) >> 20));
            }
            for (; x < vecEnd; x += 8)
            {
                __m256i acc = _mm256_setzero_si256();
                for (int i = 0; i < nt; ++i)
                    acc = _mm256_add_epi32(
                        acc, _mm256_mullo_epi32(
                                 _mm256_loadu_si256((const __m256i*)(rowPtrs[i] + x)),
                                 kvec[(size_t)i]));
                acc = _mm256_srai_epi32(_mm256_add_epi32(acc, rnd), 20);
                const __m128i p16 = _mm_packs_epi32(_mm256_castsi256_si128(acc),
                                                    _mm256_extracti128_si256(acc, 1));
                _mm_storel_epi64((__m128i*)(q + x), _mm_packus_epi16(p16, p16));
            }
            for (; x < cols; ++x)
            {
                int32_t s = 0;
                for (int i = 0; i < nt; ++i)
                    s += kf[(size_t)i] * rowPtrs[i][x];
                q[x] = (uint8_t)std::max(0, std::min(255, (s + (1 << 19)) >> 20));
            }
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
    // 诊断开关只读一次（此前放在列循环里，每列一次 getenv 造成 2-3× 性能回归）。
    const bool der1F32 = std::getenv("HV_DER1_F32") != nullptr;
    const char* der1PrePath = isFloat ? nullptr
                                      : std::getenv("HV_DER1_PREROUND");
    cv::Mat der1Pre;
    if (der1PrePath)
        der1Pre.create(rows, cols, CV_64F);
#ifdef _OPENMP
#pragma omp parallel for schedule(static) private(line, res)
#endif
    for (int x = 0; x < cols; ++x)
    {
        line.resize((size_t)rows);
        for (int y = 0; y < rows; ++y)
            line[(size_t)y] = mid.at<double>(y, x);
        deriche1Line(line.data(), rows, res, alpha);
        if (der1PrePath)
            for (int y = 0; y < rows; ++y)
                der1Pre.at<double>(y, x) = res[(size_t)y];
        if (isFloat)
        {
            for (int y = 0; y < rows; ++y)
                dst.at<float>(y, x) = (float)res[(size_t)y];
        }
        else if (der1F32)
        {
            for (int y = 0; y < rows; ++y)
            {
                const int v =
                    (int)std::floor((float)res[(size_t)y] + 0.5f);
                dst.at<uint8_t>(y, x) = (uint8_t)std::max(0, std::min(255, v));
            }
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
    if (der1PrePath)
    {
        FILE* fp = std::fopen(der1PrePath, "w");
        if (fp)
        {
            std::fprintf(fp, "%d %d\n", cols, rows);
            for (int y = 0; y < rows; ++y)
            {
                for (int x = 0; x < cols; ++x)
                    std::fprintf(fp, "%.17g ", der1Pre.at<double>(y, x));
                std::fprintf(fp, "\n");
            }
            std::fclose(fp);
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
                            bool lanserTable, bool cdByteTable,
                            bool forceExact = false)
{
    const double kPi = 3.14159265358979323846;
    const bool ampCdExact =
        cdByteTable &&
        (forceExact || std::getenv("HV_AMP_CD_EXACT") != nullptr);
    const bool dumpInter =
        cdByteTable && std::getenv("HV_AMP_DUMP_INTER") != nullptr;
    std::vector<int> interD;
    std::vector<double> interComp, interV, interFold;
    std::vector<double> interOx, interOy, interGx, interGy;
    if (dumpInter)
    {
        const size_t n = (size_t)gx.rows * gx.cols;
        interD.resize(n, -1);
        interComp.resize(n, 0.0);
        interV.resize(n, 0.0);
        interFold.resize(n, -1.0);
        interOx.resize(n, 0.0);
        interOy.resize(n, 0.0);
        interGx.resize(n, 0.0);
        interGy.resize(n, 0.0);
    }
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
                if (ampCdExact)
                {
                    // HALCON byte 图 IPFBVDEAmpPhi（实测复刻）：
                    //   r = gx/gy；按 |r| 分段查角度表（比值量化
                    //   1/64、1/8、1）得整度角；
                    //   coef = IPCDCorrection(flag=1)[ang]，
                    //   comp = 46<=ang<=134 ? gx : gy，
                    //   amp = |comp*coef|。
                    double ratio = 0.0;
                    int ang = 0;
                    auto lutAngle = [](double r) -> int {
                        if (r <= 2.15)
                        {
                            int idx = (int)(r * 64.0);
                            idx = std::max(0, std::min(137, idx));
                            return (int)kAmpAngleQ64[idx];
                        }
                        if (r <= 7.12)
                        {
                            int idx = (int)(r * 8.0);
                            idx = std::max(0, std::min(57, idx));
                            return (int)kAmpAngleQ8[idx];
                        }
                        if (r <= 95.5)
                        {
                            int idx = std::max(0, std::min(96, (int)r));
                            return (int)kAmpAngleQ1[idx];
                        }
                        return 90;
                    };
                    if (std::fabs(gyV) >= 0.5)
                    {
                        ratio = gxV / gyV;
                        if (ratio < 0.0)
                        {
                            ang = 180 - lutAngle(-ratio);
                            if (ang == 180)
                                ang = 0;
                        }
                        else
                        {
                            ang = lutAngle(ratio);
                        }
                        const double comp =
                            (ang >= 46 && ang <= 134) ? gxV : gyV;
                        v = std::fabs(comp * kCdByteTable180[ang]);
                    }
                    else
                    {
                        v = std::floor(std::fabs(gxV) + 0.5);
                    }
                    if (dumpInter)
                    {
                        const size_t pi = (size_t)y * gx.cols + x;
                        interD[pi] = ang;
                        interComp[pi] =
                            (ang >= 46 && ang <= 134) ? gxV : gyV;
                        interV[pi] = v;
                        interFold[pi] = ratio * 180.0 / kPi;
                        interOx[pi] = std::fabs(gxV);
                        interOy[pi] = std::fabs(gyV);
                        interGx[pi] = gxV;
                        interGy[pi] = gyV;
                    }
                }
                else if (cdByteTable)
                {
                    // 旧公式：φ 折到 [0°,90°] 取整度查 91 项表。
                    const double deg = phi * 180.0 / kPi;
                    const double folded = (deg <= 90.0) ? deg : 180.0 - deg;
                    int d = (int)std::floor(folded + 0.5);
                    d = std::max(0, std::min(90, d));
                    const double comp = useGx ? gxV : gyV;
                    v = std::fabs(comp * kCdByteTable[d]);
                    if (dumpInter)
                    {
                        const size_t pi = (size_t)y * gx.cols + x;
                        interD[pi] = d;
                        interComp[pi] = comp;
                        interV[pi] = v;
                        interFold[pi] = folded;
                        interOx[pi] = std::fabs(gxV);
                        interOy[pi] = std::fabs(gyV);
                        interGx[pi] = gxV;
                        interGy[pi] = gyV;
                    }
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
    if (dumpInter)
    {
        FILE* fd = std::fopen("build/amp_inter.txt", "w");
        if (fd)
        {
            for (size_t pi = 0; pi < interD.size(); ++pi)
                std::fprintf(
                    fd, "%d %.9g %.9g %.9g %.9g %.9g %.9g %.9g\n",
                    interD[pi], interComp[pi], interV[pi],
                    interFold[pi], interOx[pi], interOy[pi],
                    interGx[pi], interGy[pi]);
            std::fclose(fd);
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
    // 诊断：byte amp worker（IPFBVDEAmpPhi）的中间平滑平面是 float32。
    // HV_AMP_BYTEF32 bit0=平滑平面落 float32，bit1=梯度平面落 float32。
    int byteF32 = 0;
    if (const char* e = std::getenv("HV_AMP_BYTEF32"))
        byteF32 = std::atoi(e);
    auto roundF32 = [](cv::Mat& m) {
        cv::Mat t;
        m.convertTo(t, CV_32F);
        t.convertTo(m, CV_64F);
    };
    {
        cv::Mat sy;
        smoothLineAxis(src, sy, 0); // S_y
        if (byteF32 & 1)
            roundF32(sy);
        const auto t1 = std::chrono::steady_clock::now();
        deriche2DerivAxis(sy, gx, alpha, 1); // gx = H_x(S_y I)
        if (byteF32 & 2)
            roundF32(gx);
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
        if (byteF32 & 1)
            roundF32(sx);
        const auto t3 = std::chrono::steady_clock::now();
        deriche2DerivAxis(sx, gy, alpha, 0); // gy = H_y(S_x I)
        if (byteF32 & 2)
            roundF32(gy);
        const auto t4 = std::chrono::steady_clock::now();
        msSmooth += ms(t2, t3);
        msDeriv += ms(t3, t4);
        if (dumpSmooth)
            dumpPlane(sx, "smooth_sx");
    }
    const auto ampT1 = std::chrono::steady_clock::now(); // 已含在 msSmooth/msDeriv
    const auto ampT2 = ampT1;

    if (std::getenv("HV_DUMP_HX"))
    {
        cv::Mat src64;
        src.convertTo(src64, CV_64F);
        cv::Mat hx, hy;
        deriche2DerivAxis(src64, hx, alpha, 1);
        deriche2DerivAxis(src64, hy, alpha, 0);
        static int hxId = 0;
        ++hxId;
        for (int which = 0; which < 2; ++which)
        {
            const cv::Mat& m = (which == 0) ? hx : hy;
            char fn[64];
            std::snprintf(fn, sizeof fn, "build/h%s_%d.txt",
                          which == 0 ? "x" : "y", hxId);
            FILE* fh = std::fopen(fn, "w");
            if (!fh)
                continue;
            std::fprintf(fh, "%d %d\n", m.cols, m.rows);
            for (int y2 = 0; y2 < m.rows; ++y2)
            {
                for (int x2 = 0; x2 < m.cols; ++x2)
                    std::fprintf(fh, "%.12g ", m.at<double>(y2, x2));
                std::fprintf(fh, "\n");
            }
            std::fclose(fh);
        }
    }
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
        if (const char* gp = std::getenv("HV_DUMP_GRAD"))
        {
            auto dumpMat2 = [](const std::string& fn, const cv::Mat& m) {
                FILE* f2 = std::fopen(fn.c_str(), "w");
                if (!f2)
                    return;
                std::fprintf(f2, "%d %d\n", m.cols, m.rows);
                for (int yy = 0; yy < m.rows; ++yy)
                {
                    for (int xx = 0; xx < m.cols; ++xx)
                        std::fprintf(f2, "%.12g ", m.at<double>(yy, xx));
                    std::fprintf(f2, "\n");
                }
                std::fclose(f2);
            };
            dumpMat2(std::string(gp) + "_d2_gx.txt", gx);
            dumpMat2(std::string(gp) + "_d2_gy.txt", gy);
            std::fprintf(stderr, "[grad] dumped %s_d2_gx/gy.txt\n", gp);
        }
        // 诊断（默认关）：HALCON 的 IPFBVDEAmpPhi 输入是 float32 梯度平面，
        // 幅值合成也在 float32 上做；HV_AMP_F32=1 先把 gx/gy 过一遍 float32
        // 再合成，用于验证 ±1 差异是否来自这里的精度/取整。
        cv::Mat gxUse = gx, gyUse = gy;
        if (std::getenv("HV_AMP_F32"))
        {
            cv::Mat t1, t2;
            gx.convertTo(t1, CV_32F);
            gy.convertTo(t2, CV_32F);
            t1.convertTo(gxUse, CV_64F);
            t2.convertTo(gyUse, CV_64F);
        }
        cv::Mat ampOut = ampPhiFromGradients(gxUse, gyUse, lanserTable, cdByteTable);
        if (std::getenv("HV_DUMP_AMPFULL"))
        {
            FILE* f = std::fopen("ampfull_ours.txt", "w");
            if (f)
            {
                std::fprintf(f, "%d %d\n", cols, rows);
                for (int y = 0; y < rows; ++y)
                {
                    for (int x = 0; x < cols; ++x)
                        std::fprintf(f, "%.6f ", ampOut.at<double>(y, x));
                    std::fprintf(f, "\n");
                }
                std::fclose(f);
            }
        }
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
    if (const char* gp2 = std::getenv("HV_DUMP_GRAD"))
    {
        auto dumpMat3 = [](const std::string& fn, const cv::Mat& m) {
            FILE* f3 = std::fopen(fn.c_str(), "w");
            if (!f3)
                return;
            std::fprintf(f3, "%d %d\n", m.cols, m.rows);
            for (int yy = 0; yy < m.rows; ++yy)
            {
                for (int xx = 0; xx < m.cols; ++xx)
                    std::fprintf(f3, "%.12g ", m.at<double>(yy, xx));
                std::fprintf(f3, "\n");
            }
            std::fclose(f3);
        };
        dumpMat3(std::string(gp2) + "_d2pub_gx.txt", gx);
        dumpMat3(std::string(gp2) + "_d2pub_gy.txt", gy);
    }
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

// ---------------------------------------------------------------- region 版 amp
//
// HALCON `IPEdges(..., region, filter=deriche2, type=1, a10=1)` 对 region 里
// **每个 run 独立**做 1D 递推（prologue 用 run 内 reflect-101），而不是先在
// 全图上递推再裁剪。estimate_noise 的 m1b/sub_181119480 用的正是这种
// region 版幅值（todo §G.54）。

namespace {

/// Deriche2 一阶导数单线递推参数（与 deriche2DerivAxis 的 computeLine 相同）。
struct RegionDerivLine
{
    std::vector<double> D;
    int J = 1;
    double d1 = 0.0, d2 = 0.0;
};

RegionDerivLine makeRegionDerivLine(double alpha)
{
    const double kPi = 3.14159265358979323846;
    RegionDerivLine p;
    const double E = std::exp(-alpha);
    const double C = std::cos(alpha);
    p.d1 = 2.0 * E * C;
    p.d2 = -E * E;
    p.D.assign(1, 0.0);
    double ss = 0.0;
    double ek = E;
    for (int k = 1; k <= 100000; ++k, ek *= E)
    {
        const double w = std::sin(alpha * (double)k) * ek;
        p.D.push_back(-w);
        ss += w;
        if (ek < 1e-16 && alpha * (double)k > kPi)
            break;
    }
    if (std::fabs(ss) < 1e-300)
        ss = 1.0;
    for (size_t k = 1; k < p.D.size(); ++k)
        p.D[k] /= ss;
    p.J = 1;
    while (alpha * (double)(p.J + 1) < kPi && p.J + 1 < (int)p.D.size() - 1)
        ++p.J;
    return p;
}

/// 单段（长度 n，段内 reflect-101）的一阶导数递推。
void deriche2DerivSeg(const double* xp, int n, double* outp,
                      const RegionDerivLine& p)
{
    static thread_local std::vector<double> F, B;
    if ((int)F.size() < n + 2)
    {
        F.resize((size_t)n + 2);
        B.resize((size_t)n + 2);
    }
    auto xa = [&](int i) -> double {
        if (n == 1)
            return xp[0];
        const int pp = 2 * n - 2;
        i %= pp;
        if (i < 0)
            i += pp;
        return (i < n) ? xp[(size_t)i] : xp[(size_t)(pp - i)];
    };
    if (n >= 2)
    {
        for (int k = 0; k <= 1; ++k)
        {
            double s0 = 0.0;
            for (int t = 1; t <= p.J; ++t)
                s0 += p.D[(size_t)t] * xa(k - t);
            F[(size_t)k] = s0;
        }
        for (int k = n - 2; k <= n - 1; ++k)
        {
            double s0 = 0.0;
            for (int t = 1; t <= p.J; ++t)
                s0 += p.D[(size_t)t] * xa(k + t);
            B[(size_t)k] = s0;
        }
        for (int k = 2; k < n; ++k)
            F[(size_t)k] = p.d1 * F[(size_t)k - 1] + p.d2 * F[(size_t)k - 2] +
                           p.D[1] * xp[(size_t)k - 1];
        for (int k = n - 3; k >= 0; --k)
            B[(size_t)k] = p.d1 * B[(size_t)k + 1] + p.d2 * B[(size_t)k + 2] +
                           p.D[1] * xp[(size_t)k + 1];
    }
    else if (n == 1)
    {
        F[0] = B[0] = 0.0;
    }
    for (int i = 0; i < n; ++i)
        outp[(size_t)i] = F[(size_t)i] - B[(size_t)i];
}

/// 单段平滑递推（复用 deriche2Line 的段实现）。
void deriche2SmoothSeg(const double* xp, int n, double* outp, double alpha)
{
    static thread_local std::vector<double> res;
    deriche2Line(xp, n, res, alpha);
    std::memcpy(outp, res.data(), (size_t)n * sizeof(double));
}

struct RegionSpan
{
    int a = 0, b = 0; // 闭区间
};

/// 从 mask 抽取每行/每列的连续段（列方向先把 mask 转置再按行扫）。
void regionSpans(const cv::Mat& mask, std::vector<std::vector<RegionSpan>>& per)
{
    const int rows = mask.rows, cols = mask.cols;
    per.assign((size_t)rows, {});
    for (int y = 0; y < rows; ++y)
    {
        const uchar* p = mask.ptr<uchar>(y);
        int x = 0;
        while (x < cols)
        {
            while (x < cols && !p[x])
                ++x;
            if (x >= cols)
                break;
            const int a = x;
            while (x < cols && p[x])
                ++x;
            per[(size_t)y].push_back({a, x - 1});
        }
    }
}

} // namespace

cv::Mat deriche2DerivRawRegion(const cv::Mat& src, double alpha, int axis,
                                const cv::Mat& mask)
{
    cv::Mat runsMask = mask;
    cv::Mat transposed;
    if (axis == 0)
    {
        cv::transpose(mask, transposed);
        runsMask = transposed;
    }
    const int rows = src.rows, cols = src.cols;
    cv::Mat src64;
    src.convertTo(src64, CV_64F);
    cv::Mat out(rows, cols, CV_64F, cv::Scalar(0));
    const RegionDerivLine dp = makeRegionDerivLine(alpha);
    const int n = (axis == 0) ? rows : cols;
    const int m = (axis == 0) ? cols : rows;
    std::vector<std::vector<RegionSpan>> runs;
    regionSpans(runsMask, runs);
#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
    for (int i = 0; i < m; ++i)
    {
        static thread_local std::vector<double> seg, res;
        const std::vector<RegionSpan>& rl = runs[(size_t)i];
        for (const RegionSpan& sp : rl)
        {
            const int len = sp.b - sp.a + 1;
            seg.resize((size_t)len);
            res.resize((size_t)len);
            for (int k = 0; k < len; ++k)
            {
                const double v = (axis == 1)
                                      ? src64.at<double>(i, sp.a + k)
                                      : src64.at<double>(sp.a + k, i);
                seg[(size_t)k] = v;
            }
            deriche2DerivSeg(seg.data(), len, res.data(), dp);
            for (int k = 0; k < len; ++k)
            {
                if (axis == 1)
                    out.at<double>(i, sp.a + k) = res[(size_t)k];
                else
                    out.at<double>(sp.a + k, i) = res[(size_t)k];
            }
        }
    }
    return out;
}

cv::Mat deriche2AmplitudeRegionWorker(const cv::Mat& src, double alpha,
                                       const cv::Mat& mask)
{
    if (src.empty() || src.type() != CV_8U)
        throw std::invalid_argument(
            "deriche2AmplitudeRegionWorker: only CV_8U images");
    if (mask.empty() || mask.size() != src.size() || mask.type() != CV_8U)
        throw std::invalid_argument(
            "deriche2AmplitudeRegionWorker: bad mask");

    constexpr double kK = 3.2968701616919662;      // §G.113
    constexpr double kD1 = -0.30331798074010086;   // D[1]
    constexpr double kC0 = 0.00287016;             // 窗口首样本系数
    constexpr double kC1 = 0.00206362;
    constexpr int kW = 9;                          // 窗口边距

    const int rows = src.rows, cols = src.cols;
    const double kPi = 3.14159265358979323846;
    const double E = std::exp(-alpha);
    const double C = std::cos(alpha);
    const double d1 = 2.0 * E * C;
    const double d2 = -E * E;
    // 导数系数 D（与 deriche2DerivAxis 一致）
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
    int J = 1;
    while (alpha * (double)(J + 1) < kPi && J + 1 < (int)D.size() - 1)
        ++J;

    // gx = S_y_window(H_x_full I)（按 §G.133 候选：平滑 stage 用列 run 窗口）
    cv::Mat src64;
    src.convertTo(src64, CV_64F);
    cv::Mat hx;
    deriche2DerivAxis(src64, hx, alpha, 1); // H_x(I)
    cv::Mat gx(rows, cols, CV_64F, cv::Scalar(0));
    if (std::getenv("HV_WORKER_GX_FULL"))
    {
        cv::Mat sy2;
        sy2.create(rows, cols, CV_64F);
        for (int x = 0; x < cols; ++x)
        {
            std::vector<double> col((size_t)rows), res;
            for (int y = 0; y < rows; ++y)
                col[(size_t)y] = src64.at<double>(y, x);
            deriche2Line(col.data(), rows, res, alpha);
            for (int y = 0; y < rows; ++y)
                sy2.at<double>(y, x) = res[(size_t)y];
        }
        deriche2DerivAxis(sy2, gx, alpha, 1);
    }
    else
    {
        const double Es = std::exp(-alpha);
        const double Ss = std::sin(alpha);
        const double Cs = std::cos(alpha);
        const double sv16 = (Ss - Cs) * Es;
        const double sv17 = (Ss + Cs) * Es;
        const double sd1 = 2.0 * Es * Cs;
        const double sd2 = -Es * Es;
        const double sden = 2.0 * Ss * Es + 1.0 - Es * Es;
        const double sg = (1.0 + Es * Es - 2.0 * Es * Cs) / sden;
        std::vector<std::vector<RegionSpan>> colRuns2;
        {
            cv::Mat mt;
            cv::transpose(mask, mt);
            regionSpans(mt, colRuns2);
        }
        for (int x = 0; x < cols; ++x)
        {
            const std::vector<RegionSpan>& rl = colRuns2[(size_t)x];
            for (const RegionSpan& sp : rl)
            {
                const int cb = sp.a, ce = sp.b;
                if (std::getenv("HV_WORKER_GX_IDENTITY") &&
                    cb == ce)
                {
                    gx.at<double>(cb, x) = hx.at<double>(cb, x);
                    continue;
                }
                const int s0 = std::max(cb - 9, 0);
                const int e0 = std::min(ce + 9, rows - 1);
                const int n = e0 - s0 + 1;
                std::vector<double> F((size_t)n + 2, 0.0),
                    B((size_t)n + 2, 0.0);
                auto Xv = [&](int i) -> double {
                    return (i >= 0 && i < n) ? hx.at<double>(s0 + i, x) : 0.0;
                };
                for (int k = 3; k <= n; ++k)
                    F[(size_t)k] = Xv(k - 1) + sv16 * Xv(k - 2) +
                                   sd1 * F[(size_t)k - 1] +
                                   sd2 * F[(size_t)k - 2];
                for (int k = n - 2; k >= 0; --k)
                    B[(size_t)k] = sv17 * Xv(k) + sd2 * Xv(k + 1) +
                                   sd1 * B[(size_t)k + 1] +
                                   sd2 * B[(size_t)k + 2];
                for (int k = cb - s0; k <= ce - s0; ++k)
                    gx.at<double>(s0 + k, x) =
                        sg * (F[(size_t)k + 1] + B[(size_t)k + 1]);
            }
        }
    }

    // S_x I → a2T = -D1 * S_x I
    cv::Mat sx(rows, cols, CV_64F);
    for (int y = 0; y < rows; ++y)
    {
        std::vector<double> line((size_t)cols), res;
        const double* p = src64.ptr<double>(y);
        for (int x = 0; x < cols; ++x)
            line[(size_t)x] = p[x];
        deriche2Line(line.data(), cols, res, alpha);
        double* q = sx.ptr<double>(y);
        for (int x = 0; x < cols; ++x)
            q[x] = res[(size_t)x];
    }
    cv::Mat a2T(rows, cols, CV_64F);
    a2T = sx * (-kD1); // -D[1] > 0

    // gy = -K * 逐列 run 窗口导数(a2T)
    cv::Mat gy(rows, cols, CV_64F, cv::Scalar(0));
    const int gyEdgeN = std::getenv("HV_WORKER_GY_EDGE")
                           ? std::atoi(std::getenv("HV_WORKER_GY_EDGE"))
                           : 0;
    const bool gyEdge = gyEdgeN > 0;
    const bool gyFull = std::getenv("HV_WORKER_GY_FULL") != nullptr;
    const int gyMinLen =
        std::getenv("HV_WORKER_MINLEN")
            ? std::atoi(std::getenv("HV_WORKER_MINLEN"))
            : 0;
    if (gyEdge || gyFull)
    {
        for (int x = 0; x < cols; ++x)
        {
            std::vector<double> col((size_t)rows), res;
            for (int y = 0; y < rows; ++y)
                col[(size_t)y] = a2T.at<double>(y, x);
            // 全图导数（沿列）
            {
                std::vector<double> F((size_t)rows + 2, 0.0),
                    B((size_t)rows + 2, 0.0);
                auto X = [&](int i) -> double {
                    const int p = 2 * rows - 2;
                    i %= p;
                    if (i < 0)
                        i += p;
                    return (i < rows) ? col[(size_t)i]
                                      : col[(size_t)(p - i)];
                };
                for (int k = 0; k <= 1; ++k)
                {
                    double s0 = 0.0;
                    for (int t = 1; t <= J; ++t)
                        s0 += D[(size_t)t] * X(k - t);
                    F[(size_t)k] = s0;
                }
                for (int k = rows - 2; k <= rows - 1; ++k)
                {
                    double s0 = 0.0;
                    for (int t = 1; t <= J; ++t)
                        s0 += D[(size_t)t] * X(k + t);
                    B[(size_t)k] = s0;
                }
                for (int k = 2; k < rows; ++k)
                    F[(size_t)k] = d1 * F[(size_t)k - 1] +
                                   d2 * F[(size_t)k - 2] +
                                   D[1] * col[(size_t)k - 1];
                for (int k = rows - 3; k >= 0; --k)
                    B[(size_t)k] = d1 * B[(size_t)k + 1] +
                                   d2 * B[(size_t)k + 2] +
                                   D[1] * col[(size_t)k + 1];
                for (int k = 0; k < rows; ++k)
                    gy.at<double>(k, x) = -kK * (F[(size_t)k] - B[(size_t)k]);
            }
        }
    }
    std::vector<std::vector<RegionSpan>> colRuns;
    {
        cv::Mat mt;
        cv::transpose(mask, mt);
        regionSpans(mt, colRuns);   // 每列 = 原图每列的 run
    }
    const auto stdF = [&](const double* f, int n, double* F01) {
        // 图像边界 prologue（reflect-101）
        for (int k = 0; k < 2; ++k)
        {
            double s0 = 0.0;
            for (int t = 1; t <= J; ++t)
            {
                int i = k - t;
                const int p = 2 * n - 2;
                i %= p;
                if (i < 0)
                    i += p;
                s0 += D[(size_t)t] * (i < n ? f[i] : f[p - i]);
            }
            F01[k] = s0;
        }
    };
    const auto stdB = [&](const double* f, int n, double* B01) {
        for (int k = 0; k < 2; ++k)
        {
            double s0 = 0.0;
            for (int t = 1; t <= J; ++t)
            {
                int i = k + t;
                const int p = 2 * n - 2;
                i %= p;
                if (i < 0)
                    i += p;
                s0 += D[(size_t)t] * (i < n ? f[i] : f[p - i]);
            }
            B01[k] = s0;
        }
    };
    for (int x = 0; x < cols; ++x)
    {
        const std::vector<RegionSpan>& runs = colRuns[(size_t)x];
        if (runs.empty())
            continue;
        std::vector<double> col((size_t)rows);
        for (int y = 0; y < rows; ++y)
            col[(size_t)y] = a2T.at<double>(y, x);
        if (gyFull)
            continue;
        for (const RegionSpan& sp : runs)
        {
            const int cb = sp.a, ce = sp.b;
            if (gyMinLen > 0 && (ce - cb + 1) < gyMinLen)
                continue;
            const int s = std::max(cb - kW, 0);
            const int e = std::min(ce + kW, rows - 1);
            const int n = e - s + 1;
            std::vector<double> F((size_t)n + 2, 0.0),
                B((size_t)n + 2, 0.0);
            if (s == 0)
                stdF(col.data(), rows, F.data());
            else
            {
                F[0] = kC0 * col[(size_t)s];
                F[1] = kC1 * col[(size_t)s];
            }
            if (e == rows - 1)
                stdB(col.data(), rows, B.data() + n - 2);
            else
            {
                B[(size_t)n - 2] = kC1 * col[(size_t)e];
                B[(size_t)n - 1] = kC0 * col[(size_t)e];
            }
            for (int k = 2; k < n; ++k)
                F[(size_t)k] = d1 * F[(size_t)k - 1] + d2 * F[(size_t)k - 2] +
                               D[1] * col[(size_t)(s + k - 1)];
            for (int k = n - 3; k >= 0; --k)
                B[(size_t)k] = d1 * B[(size_t)k + 1] + d2 * B[(size_t)k + 2] +
                               D[1] * col[(size_t)(s + k + 1)];
            for (int k = cb - s; k <= ce - s; ++k)
            {
                const int pos = cb - s;
                const int len = ce - cb + 1;
                if (gyEdge)
                {
                    // 只覆盖 run 两端 ~9px
                    if (k > pos + gyEdgeN - 1 &&
                        k < pos + len - gyEdgeN)
                        continue;
                }
                gy.at<double>(s + k, x) =
                    -kK * (F[(size_t)k] - B[(size_t)k]);
            }
        }
    }

    if (std::getenv("HV_DUMP_WORKER_PLANES"))
    {
        auto dumpP = [&](const char* fn, const cv::Mat& m) {
            FILE* f = std::fopen(fn, "w");
            if (!f)
                return;
            std::fprintf(f, "%d %d\n", m.cols, m.rows);
            for (int y = 0; y < m.rows; ++y)
            {
                for (int x = 0; x < m.cols; ++x)
                    std::fprintf(f, "%.12g ", m.at<double>(y, x));
                std::fprintf(f, "\n");
            }
            std::fclose(f);
        };
        dumpP("build/wgx.txt", gx);
        dumpP("build/wgy.txt", gy);
    }
    cv::Mat amp = ampPhiFromGradients(gx, gy, false, true,
                                      /*forceExact=*/true);
    if (std::getenv("HV_WORKER_SINGLE"))
    {
        const bool neg = std::getenv("HV_WORKER_SINGLE_NEG") != nullptr;
        std::vector<std::vector<RegionSpan>> colRuns3;
        {
            cv::Mat mt;
            cv::transpose(mask, mt);
            regionSpans(mt, colRuns3);
        }
        for (int x = 0; x < cols; ++x)
        {
            for (const RegionSpan& sp : colRuns3[(size_t)x])
            {
                if (sp.a != sp.b)
                    continue;
                double gv = gx.at<double>(sp.a, x);
                if (neg)
                    gv = -gv;
                const int iv = (int)gv;
                amp.at<double>(sp.a, x) = (double)iv;
            }
        }
    }
    return amp;
}

cv::Mat deriche2AmplitudeRegion(const cv::Mat& src, double alpha,
                                const cv::Mat& mask, bool cdByteTable)
{
    if (src.empty() || src.type() != CV_8U)
        throw std::invalid_argument(
            "deriche2AmplitudeRegion: only CV_8U images");
    if (!(alpha > 0.0))
        throw std::invalid_argument("deriche2AmplitudeRegion: Alpha must be > 0");
    if (mask.empty() || mask.size() != src.size() || mask.type() != CV_8U)
        throw std::invalid_argument(
            "deriche2AmplitudeRegion: mask must be CV_8U with same size");

    const int rows = src.rows, cols = src.cols;
    std::vector<std::vector<RegionSpan>> rowRuns, colRuns;
    regionSpans(mask, rowRuns);
    {
        cv::Mat mt;
        cv::transpose(mask, mt);
        regionSpans(mt, colRuns); // 转置后每行 = 原图每列的 run
    }

    const RegionDerivLine dp = makeRegionDerivLine(alpha);
    cv::Mat src64;
    src.convertTo(src64, CV_64F);
    cv::Mat gx(rows, cols, CV_64F, cv::Scalar(0));
    cv::Mat gy(rows, cols, CV_64F, cv::Scalar(0));

    // 行 pass：按行 run 逐段滤波。
    auto passRows = [&](const cv::Mat& in, cv::Mat& out, bool deriv) {
#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
        for (int y = 0; y < rows; ++y)
        {
            static thread_local std::vector<double> seg, res;
            const double* irow = in.ptr<double>(y);
            double* orow = out.ptr<double>(y);
            for (const RegionSpan& sp : rowRuns[(size_t)y])
            {
                const int n = sp.b - sp.a + 1;
                seg.resize((size_t)n);
                res.resize((size_t)n);
                for (int i = 0; i < n; ++i)
                    seg[(size_t)i] = irow[sp.a + i];
                if (deriv)
                    deriche2DerivSeg(seg.data(), n, res.data(), dp);
                else
                    deriche2SmoothSeg(seg.data(), n, res.data(), alpha);
                for (int i = 0; i < n; ++i)
                    orow[sp.a + i] = res[(size_t)i];
            }
        }
    };
    // 列 pass：按列 run 逐段滤波（原地读写安全：整段先读入再写回）。
    auto passCols = [&](cv::Mat& plane, bool deriv) {
#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
        for (int x = 0; x < cols; ++x)
        {
            static thread_local std::vector<double> seg, res;
            for (const RegionSpan& sp : colRuns[(size_t)x])
            {
                const int n = sp.b - sp.a + 1;
                seg.resize((size_t)n);
                res.resize((size_t)n);
                for (int i = 0; i < n; ++i)
                    seg[(size_t)i] = plane.at<double>(sp.a + i, x);
                if (deriv)
                    deriche2DerivSeg(seg.data(), n, res.data(), dp);
                else
                    deriche2SmoothSeg(seg.data(), n, res.data(), alpha);
                for (int i = 0; i < n; ++i)
                    plane.at<double>(sp.a + i, x) = res[(size_t)i];
            }
        }
    };

    // 顺序：HALCON 文档/反编译为 gx = S_y(H_x I)、gy = S_x(H_y I)
    //（先导数后平滑）；HV_AMPREG_ORDER=1 用相反顺序作诊断。
    const bool smoothFirst = std::getenv("HV_AMPREG_ORDER") != nullptr;
    if (!smoothFirst)
    {
        passRows(src64, gx, true); // H_x
        passCols(gx, false);       // S_y
        src64.copyTo(gy);
        passCols(gy, true);        // H_y
        passRows(gy, gy, false);   // S_x
    }
    else
    {
        // gx = H_x(S_y I)、gy = H_y(S_x I)
        src64.copyTo(gx);
        passCols(gx, false); // S_y
        passRows(gx, gx, true); // H_x
        src64.copyTo(gy);
        passRows(gy, gy, false); // S_x
        passCols(gy, true);      // H_y
    }

    if (std::getenv("HV_DUMP_AMPREG_GRAD"))
    {
        auto dumpPlane2 = [&](const char* fn, const cv::Mat& m) {
            FILE* f = std::fopen(fn, "w");
            if (!f)
                return;
            std::fprintf(f, "%d %d\n", m.cols, m.rows);
            for (int y = 0; y < m.rows; ++y)
            {
                for (int x = 0; x < m.cols; ++x)
                    std::fprintf(f, "%.12g ", m.at<double>(y, x));
                std::fprintf(f, "\n");
            }
            std::fclose(f);
        };
        dumpPlane2("build/ampreg_gx.txt", gx);
        dumpPlane2("build/ampreg_gy.txt", gy);
    }
    cv::Mat amp = ampPhiFromGradients(gx, gy, false, cdByteTable);
    if (std::getenv("HV_DUMP_AMPREG"))
    {
        FILE* f = std::fopen("ampreg_ours.txt", "w");
        if (f)
        {
            std::fprintf(f, "%d %d\n", cols, rows);
            for (int y = 0; y < rows; ++y)
            {
                for (int x = 0; x < cols; ++x)
                    std::fprintf(f, "%.6f ", amp.at<double>(y, x));
                std::fprintf(f, "\n");
            }
            std::fclose(f);
        }
    }
    return amp;
}

// ------------------------------------------------- region 版 amp（截断上下文重启）
//
// 第四十二轮 §G.56 的 hook 结论：HALCON 的 byte amp worker 收到的 region 是
// R 的转置，输出 amp 与 region amp ground truth 逐像素一致；而 HALCON region
// amp 与 full amp 的差异只有 6.45%、集中在 **R 边界 0–6 px** 内。这说明它
// 用的是「在 run 边界重启递推、prologue 用边界外**真实样本**」的模型：
//   · run 内仍是一阶递推；
//   · F 的初值 F[0],F[1]（导数轴）/F[1],F[2]（平滑轴）不是段内 reflect-101，
//     而是用 run 外真实样本做 prologue 卷积（图像边界处用 reflect-101）；
//   · B 同理从 run 后的真实样本起算。
// 两遍可分离滤波（gx=S_y(H_x I)、gy=S_x(H_y I)）都按这个规则做，第二遍的
// 输入平面先算在「R 垂直/水平外扩 M」上，保证第二遍的 prologue 有真实样本。

namespace {

struct RegionSmoothLine
{
    std::vector<double> W; // xdest_fsize(2,0) 平滑权重
    double v16 = 0, v17 = 0, d1 = 0, d2 = 0, g = 1;
};

RegionSmoothLine makeRegionSmoothLine(double alpha)
{
    RegionSmoothLine p;
    const double E = std::exp(-alpha);
    const double S = std::sin(alpha);
    const double C = std::cos(alpha);
    p.v16 = (S - C) * E;
    p.v17 = (S + C) * E;
    p.d1 = 2.0 * E * C;
    p.d2 = -E * E;
    const double den = 2.0 * S * E + 1.0 - E * E;
    p.g = (std::fabs(den) > 1e-12) ? (1.0 + E * E - 2.0 * E * C) / den : 1.0;
    for (int k = 0;; ++k)
    {
        if (k > 0 && alpha * (double)k >= 0.75 * 3.14159265358979323846)
            break;
        p.W.push_back((std::cos(alpha * k) + std::sin(alpha * k)) *
                      std::pow(E, k));
        if (p.W.size() > 100000)
            break;
    }
    return p;
}

/// 行/列数组的 reflect-101 取样（图像边界；run 内不会用到）。
inline double ctxSample(const double* x, int N, int i)
{
    if (N <= 1)
        return x[0];
    const int pp = 2 * N - 2;
    i %= pp;
    if (i < 0)
        i += pp;
    return (i < N) ? x[(size_t)i] : x[(size_t)(pp - i)];
}

/// 段 [a,b] 的一阶导数递推；prologue 用 line 上 [a-J,b+J] 的真实样本。
void derivSegCtx(const double* line, int N, int a, int b, double* out,
                 const RegionDerivLine& p)
{
    const int n = b - a + 1;
    static thread_local std::vector<double> F, B;
    if ((int)F.size() < n + 2)
    {
        F.resize((size_t)n + 2);
        B.resize((size_t)n + 2);
    }
    const bool zeroCtx =
        std::getenv("HV_AMPREG_ZEROCTX") != nullptr;
    auto X = [&](int i) {
        if (zeroCtx && (i < a || i > b))
            return 0.0;
        return ctxSample(line, N, i);
    };
    if (n >= 2)
    {
        for (int k = 0; k <= 1; ++k)
        {
            double s0 = 0.0;
            for (int t = 1; t <= p.J; ++t)
                s0 += p.D[(size_t)t] * X(a + k - t);
            F[(size_t)k] = s0;
        }
        for (int k = n - 2; k <= n - 1; ++k)
        {
            double s0 = 0.0;
            for (int t = 1; t <= p.J; ++t)
                s0 += p.D[(size_t)t] * X(a + k + t);
            B[(size_t)k] = s0;
        }
        for (int k = 2; k < n; ++k)
            F[(size_t)k] = p.d1 * F[(size_t)k - 1] + p.d2 * F[(size_t)k - 2] +
                           p.D[1] * X(a + k - 1);
        for (int k = n - 3; k >= 0; --k)
            B[(size_t)k] = p.d1 * B[(size_t)k + 1] + p.d2 * B[(size_t)k + 2] +
                           p.D[1] * X(a + k + 1);
    }
    else if (n == 1)
    {
        F[0] = B[0] = 0.0;
    }
    for (int i = 0; i < n; ++i)
        out[(size_t)i] = F[(size_t)i] - B[(size_t)i];
}

/// 段 [a,b] 的平滑递推；prologue 用 line 上 [a-nw,b+nw] 的真实样本。
void smoothSegCtx(const double* line, int N, int a, int b, double* out,
                  const RegionSmoothLine& p)
{
    const int n = b - a + 1;
    static thread_local std::vector<double> F, B;
    if ((int)F.size() < n + 2)
    {
        F.resize((size_t)n + 2);
        B.resize((size_t)n + 2);
    }
    const bool zeroCtx2 =
        std::getenv("HV_AMPREG_ZEROCTX") != nullptr;
    auto X = [&](int i) {
        if (zeroCtx2 && (i < a || i > b))
            return 0.0;
        return ctxSample(line, N, i);
    };
    const int nw = (int)p.W.size();
    for (int k = 1; k <= 2; ++k)
    {
        double s0 = 0.0;
        for (int j = 0; j < nw; ++j)
            s0 += p.W[(size_t)j] * X(a + k - 1 - j);
        F[(size_t)k] = s0;
    }
    for (int k = 3; k <= n; ++k)
        F[(size_t)k] = X(a + k - 1) + p.v16 * X(a + k - 2) +
                       p.d1 * F[(size_t)k - 1] + p.d2 * F[(size_t)k - 2];
    for (int kk = n - 1; kk <= n; ++kk)
    {
        double s0 = 0.0;
        for (int j = 0; j + 1 < nw; ++j)
            s0 += p.W[(size_t)j + 1] * X(a + kk + j);
        B[(size_t)kk] = s0;
    }
    for (int k = n - 2; k >= 0; --k)
        B[(size_t)k] = p.v17 * X(a + k) + p.d2 * X(a + k + 1) +
                       p.d1 * B[(size_t)k + 1] + p.d2 * B[(size_t)k + 2];
    for (int k = 0; k < n; ++k)
        out[(size_t)k] = p.g * (F[(size_t)k + 1] + B[(size_t)k + 1]);
}

} // namespace

cv::Mat deriche2AmplitudeRegionCtx(const cv::Mat& src, double alpha,
                                    const cv::Mat& mask, bool cdByteTable)
{
    if (src.empty() || src.type() != CV_8U)
        throw std::invalid_argument(
            "deriche2AmplitudeRegionCtx: only CV_8U images");
    if (!(alpha > 0.0))
        throw std::invalid_argument(
            "deriche2AmplitudeRegionCtx: Alpha must be > 0");
    if (mask.empty() || mask.size() != src.size() || mask.type() != CV_8U)
        throw std::invalid_argument(
            "deriche2AmplitudeRegionCtx: mask must be CV_8U with same size");

    const int rows = src.rows, cols = src.cols;
    // 上下文长度：prologue 核长（导数轴 J、平滑轴 nw）取最大，默认 6。
    const RegionDerivLine dp = makeRegionDerivLine(alpha);
    const RegionSmoothLine sp = makeRegionSmoothLine(alpha);
    int M = std::max(dp.J, (int)sp.W.size());
    if (const char* e = std::getenv("HV_AMPREG_CTX_M"))
        M = std::atoi(e);
    if (M < 1)
        M = 1;

    std::vector<std::vector<RegionSpan>> rowRuns, colRuns;
    regionSpans(mask, rowRuns);
    {
        cv::Mat mt;
        cv::transpose(mask, mt);
        regionSpans(mt, colRuns);
    }
    // R 垂直/水平外扩 M：给第二遍滤波的 prologue 提供真实样本。
    cv::Mat Rv, Rh;
    {
        cv::Mat kv = cv::Mat::ones(2 * M + 1, 1, CV_8U);
        cv::Mat kh = cv::Mat::ones(1, 2 * M + 1, CV_8U);
        cv::dilate(mask, Rv, kv);
        cv::dilate(mask, Rh, kh);
    }
    std::vector<std::vector<RegionSpan>> rowRunsV, colRunsH, rowRunsH,
        colRunsV;
    regionSpans(Rv, rowRunsV);
    regionSpans(Rh, rowRunsH);
    const bool fullX = std::getenv("HV_AMPREG_FULLX") != nullptr;
    const bool fullY = std::getenv("HV_AMPREG_FULLY") != nullptr;
    if (fullX)
    {
        for (auto* v : {&rowRuns, &rowRunsV, &rowRunsH})
        {
            v->assign((size_t)rows, {});
            for (int y = 0; y < rows; ++y)
                (*v)[(size_t)y].push_back({0, cols - 1});
        }
    }
    if (fullY)
    {
        for (auto* v : {&colRuns, &colRunsV, &colRunsH})
        {
            v->assign((size_t)cols, {});
            for (int x = 0; x < cols; ++x)
                (*v)[(size_t)x].push_back({0, rows - 1});
        }
    }
    {
        cv::Mat mt;
        cv::transpose(Rh, mt);
        regionSpans(mt, colRunsH);
        cv::Mat mt2;
        cv::transpose(Rv, mt2);
        regionSpans(mt2, colRunsV);
    }

    cv::Mat src64;
    src.convertTo(src64, CV_64F);
    cv::Mat tmp(rows, cols, CV_64F, cv::Scalar(0));
    cv::Mat gx(rows, cols, CV_64F, cv::Scalar(0));
    cv::Mat gy(rows, cols, CV_64F, cv::Scalar(0));

    // 行方向 pass：对每行的 run 做段滤波，输入为 buf 整行（真实样本）。
    auto passRows = [&](const cv::Mat& in, cv::Mat& out,
                        const std::vector<std::vector<RegionSpan>>& runs,
                        bool deriv) {
#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
        for (int y = 0; y < rows; ++y)
        {
            static thread_local std::vector<double> res;
            const double* irow = in.ptr<double>(y);
            double* orow = out.ptr<double>(y);
            for (const RegionSpan& s : runs[(size_t)y])
            {
                const int n = s.b - s.a + 1;
                res.resize((size_t)n);
                if (deriv)
                    derivSegCtx(irow, cols, s.a, s.b, res.data(), dp);
                else
                    smoothSegCtx(irow, cols, s.a, s.b, res.data(), sp);
                for (int i = 0; i < n; ++i)
                    orow[s.a + i] = res[(size_t)i];
            }
        }
    };
    // 列方向 pass：先把整列 gather 成连续数组再按段滤波。
    auto passCols = [&](const cv::Mat& in, cv::Mat& out,
                        const std::vector<std::vector<RegionSpan>>& runs,
                        bool deriv) {
#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
        for (int x = 0; x < cols; ++x)
        {
            if (runs[(size_t)x].empty())
                continue;
            static thread_local std::vector<double> col, res;
            if ((int)col.size() != rows)
                col.resize((size_t)rows);
            for (int y = 0; y < rows; ++y)
                col[(size_t)y] = in.at<double>(y, x);
            for (const RegionSpan& s : runs[(size_t)x])
            {
                const int n = s.b - s.a + 1;
                res.resize((size_t)n);
                if (deriv)
                    derivSegCtx(col.data(), rows, s.a, s.b, res.data(), dp);
                else
                    smoothSegCtx(col.data(), rows, s.a, s.b, res.data(), sp);
                for (int i = 0; i < n; ++i)
                    out.at<double>(s.a + i, x) = res[(size_t)i];
            }
        }
    };

    const bool ctxOrder =
        std::getenv("HV_AMPREG_ORDER") != nullptr;
    if (!ctxOrder)
    {
        // gx = S_y(H_x I)：H_x 算在 Rv（行 run），S_y 算在原 R 的列 run 上。
        passRows(src64, tmp, rowRunsV, true);
        passCols(tmp, gx, colRuns, false);
        // gy = S_x(H_y I)：H_y 算在 Rh（列 run），S_x 算在原 R 的行 run 上。
        tmp = 0.0;
        passCols(src64, tmp, colRunsH, true);
        passRows(tmp, gy, rowRuns, false);
    }
    else
    {
        // gx = H_x(S_y I)：S_y 算在 Rv 的列 run（纵向上下文）
        //上，H_x 算在原 R 的行 run 上。
        passCols(src64, tmp, colRunsV, false);
        passRows(tmp, gx, rowRuns, true);
        // gy = H_y(S_x I)：S_x 算在 Rh 的行 run 上，
        // H_y 算在原 R 的列 run 上。
        tmp = 0.0;
        passRows(src64, tmp, rowRunsH, false);
        passCols(tmp, gy, colRuns, true);
    }

    if (std::getenv("HV_DUMP_AMPREG_GRAD"))
    {
        auto dumpPlane2 = [&](const char* fn, const cv::Mat& m) {
            FILE* f = std::fopen(fn, "w");
            if (!f)
                return;
            std::fprintf(f, "%d %d\n", m.cols, m.rows);
            for (int y = 0; y < m.rows; ++y)
            {
                for (int x = 0; x < m.cols; ++x)
                    std::fprintf(f, "%.12g ", m.at<double>(y, x));
                std::fprintf(f, "\n");
            }
            std::fclose(f);
        };
        dumpPlane2("build/ampreg_gx.txt", gx);
        dumpPlane2("build/ampreg_gy.txt", gy);
    }
    cv::Mat amp = ampPhiFromGradients(gx, gy, false, cdByteTable);
    if (std::getenv("HV_DUMP_AMPREG"))
    {
        FILE* f = std::fopen("ampreg_ctx_ours.txt", "w");
        if (f)
        {
            std::fprintf(f, "%d %d\n", cols, rows);
            for (int y = 0; y < rows; ++y)
            {
                for (int x = 0; x < cols; ++x)
                    std::fprintf(f, "%.6f ", amp.at<double>(y, x));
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
    if (const char* gp = std::getenv("HV_DUMP_GRAD"))
    {
        auto dumpMat2 = [](const std::string& fn, const cv::Mat& m) {
            FILE* f2 = std::fopen(fn.c_str(), "w");
            if (!f2)
                return;
            std::fprintf(f2, "%d %d\n", m.cols, m.rows);
            for (int yy = 0; yy < m.rows; ++yy)
            {
                for (int xx = 0; xx < m.cols; ++xx)
                    std::fprintf(f2, "%.12g ", m.at<double>(yy, xx));
                std::fprintf(f2, "\n");
            }
            std::fclose(f2);
        };
        dumpMat2(std::string(gp) + "_d1_gx.txt", gx);
        dumpMat2(std::string(gp) + "_d1_gy.txt", gy);
        std::fprintf(stderr, "[grad] dumped %s_d1_gx/gy.txt\n", gp);
    }
    return ampPhiFromGradients(gx, gy, lanserTable, false);
}

cv::Mat deriche1AmplitudeFromGradients(const cv::Mat& gx, const cv::Mat& gy,
                                       bool lanserTable)
{
    return ampPhiFromGradients(gx, gy, lanserTable, false);
}

} // namespace hv
