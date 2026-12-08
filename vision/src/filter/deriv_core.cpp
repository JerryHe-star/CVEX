// HALCON 20.11 derivate_gauss / derivate_vector_field 的复刻实现。
//
// 关键点（均由反编译 + 真实 HALCON 20.11 冲激响应标定）：
//   * 可分离 FIR，水平/垂直各一次；
//   * 核是“像素积分高斯”的连续导数，最外侧 tap 吸收剩余无限尾巴；
//   * 边界为 BORDER_REFLECT_101；
//   * double 累加，float 输出。
#include "deriv_core.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <map>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#ifdef _OPENMP
#include <omp.h>
#endif

#if defined(__AVX2__)
#include <immintrin.h>
#endif

namespace
{

constexpr double kPi = 3.141592653589793238462643383279502884;

double normPdf(double x)
{
    return std::exp(-0.5 * x * x) / std::sqrt(2.0 * kPi);
}

double normCdf(double x)
{
    return 0.5 * std::erfc(-x / std::sqrt(2.0));
}

// 1D 核阶数对应的支撑常数（half = ceil(c * sigma)）。
// 由真实 HALCON 冲激响应实测标定：none/x/xx/xxx 分别约为 3.1/3.46/3.83/4.19 sigma。
double supportC(int order)
{
    switch (order)
    {
    case 0: return 3.1;
    case 1: return 3.4605;
    case 2: return 3.83;
    default: return 4.19;
    }
}

int supportHalf(int order, double sigma)
{
    const double x = supportC(order) * sigma - 1e-9;
    const int n = (int)std::ceil(x);
    return std::max(1, n);
}

struct Kernel
{
    int order = 0;
    int half = 0;
    double sigma = 1.0;
    std::vector<double> k;  // k[j + half]，j = -half..half
    std::vector<float> kf;  // float 版本，便于编译器向量化
};

double kernelTap(int order, double sigma, int n, int half)
{
    if (std::abs(n) < half)
    {
        const double y = (n + 0.5) / sigma;
        const double z = (n - 0.5) / sigma;
        switch (order)
        {
        case 0:
            return normCdf(y) - normCdf(z);
        case 1:
            return (normPdf(y) - normPdf(z)) / sigma;
        case 2:
            return (-y * normPdf(y) + z * normPdf(z)) / (sigma * sigma);
        default:
            return (((y * y - 1.0) * normPdf(y)) -
                    ((z * z - 1.0) * normPdf(z))) /
                   (sigma * sigma * sigma);
        }
    }

    // 最外侧 tap：把 [half-0.5, +inf) 的剩余尾巴整体并入。
    const double z = (half - 0.5) / sigma;
    const double sign = (n > 0) ? 1.0 : ((order & 1) ? -1.0 : 1.0);
    switch (order)
    {
    case 0:
        return (1.0 - normCdf(z)) * sign;
    case 1:
        return (-normPdf(z) / sigma) * sign;
    case 2:
        return (z * normPdf(z) / (sigma * sigma)) * sign;
    default:
        return (-((z * z - 1.0) * normPdf(z)) /
                (sigma * sigma * sigma)) *
               sign;
    }
}

const Kernel& getKernel(int order, double sigma)
{
    static std::mutex mutex;
    static std::map<std::pair<int, std::uint64_t>, Kernel> cache;

    std::uint64_t bits = 0;
    std::memcpy(&bits, &sigma, sizeof(bits));
    const auto key = std::make_pair(order, bits);

    std::lock_guard<std::mutex> lock(mutex);
    auto it = cache.find(key);
    if (it != cache.end())
        return it->second;

    Kernel k;
    k.order = order;
    k.sigma = sigma;
    k.half = supportHalf(order, sigma);
    k.k.assign(2 * k.half + 1, 0.0);
    k.kf.resize(k.k.size());
    for (int n = -k.half; n <= k.half; ++n)
    {
        k.k[n + k.half] = kernelTap(order, sigma, n, k.half);
        k.kf[n + k.half] = (float)k.k[n + k.half];
    }

    return cache.emplace(key, std::move(k)).first->second;
}

int defaultThreads(std::size_t pixels, int requested)
{
#ifdef _OPENMP
    if (requested > 0)
        return requested;
    const int procs = omp_get_num_procs();
    // 小图 4 线程通常最优；超大图（>=32MP）内存带宽更高，8 线程更快。
    const int cap = pixels >= (std::size_t)32 * 1024 * 1024 ? 8 : 4;
    return std::max(1, std::min(procs, cap));
#else
    (void)pixels;
    (void)requested;
    return 1;
#endif
}

inline int reflect101(int i, int n)
{
    if (n <= 1)
        return 0;
    while (i < 0 || i >= n)
    {
        if (i < 0)
            i = -i; // -1 -> 1, -2 -> 2（不重复边缘）
        else
            i = 2 * n - i - 2; // n -> n-2
    }
    return i;
}

// 纵向卷积的索引表：idx[pos * (2N+1) + (j+N)] = reflect101(pos - j)
std::vector<int> makeIndex(int n, int half)
{
    const int k = 2 * half + 1;
    std::vector<int> idx((size_t)n * k);
    for (int pos = 0; pos < n; ++pos)
    {
        int* row = idx.data() + (size_t)pos * k;
        for (int j = -half; j <= half; ++j)
            row[j + half] = reflect101(pos - j, n);
    }
    return idx;
}

// 横向卷积的 padded 行索引：pad[p] = src[reflect101(p - half)]
std::vector<int> makePadIndex(int n, int half)
{
    std::vector<int> idx((size_t)n + 2 * half);
    for (int p = 0; p < n + 2 * half; ++p)
        idx[p] = reflect101(p - half, n);
    return idx;
}

// 横向（列方向）卷积：src/dst 为 CV_32F 单通道。
// 先把一行按 reflect101 扩成 padded buffer，再做连续的 1D 相关；
// 这样可以在 c 方向做 AVX2 向量化（一次 8 个输出像素）。
void convRows(const cv::Mat& src, cv::Mat& dst, const Kernel& ker,
              const std::vector<int>& padIdx)
{
    const int rows = src.rows, cols = src.cols;
    const int half = ker.half;
    const float* kp = ker.kf.data();
    const bool even = (ker.order % 2) == 0;
    const float k0 = kp[half];

    dst.create(src.size(), CV_32F);

#ifdef _OPENMP
#pragma omp parallel
#endif
    {
        std::vector<float> pad((size_t)cols + 2 * half);

#ifdef _OPENMP
#pragma omp for schedule(static)
#endif
        for (int r = 0; r < rows; ++r)
        {
            const float* s = src.ptr<float>(r);
            float* d = dst.ptr<float>(r);

            for (int p = 0; p < cols + 2 * half; ++p)
                pad[p] = s[padIdx[p]];

            int c = 0;
#if defined(__AVX2__)
            if (even)
            {
                // 两路独立累加链，隐藏 FMA 延迟。
                for (; c + 16 <= cols; c += 16)
                {
                    __m256 acc0 = _mm256_mul_ps(
                        _mm256_set1_ps(k0), _mm256_loadu_ps(&pad[c + half]));
                    __m256 acc1 = _mm256_mul_ps(
                        _mm256_set1_ps(k0),
                        _mm256_loadu_ps(&pad[c + half + 8]));
                    for (int j = 1; j <= half; ++j)
                    {
                        const __m256 kv = _mm256_set1_ps(kp[half + j]);
                        const __m256 a0 =
                            _mm256_loadu_ps(&pad[c + half - j]);
                        const __m256 b0 =
                            _mm256_loadu_ps(&pad[c + half + j]);
                        const __m256 a1 =
                            _mm256_loadu_ps(&pad[c + half - j + 8]);
                        const __m256 b1 =
                            _mm256_loadu_ps(&pad[c + half + j + 8]);
                        acc0 = _mm256_fmadd_ps(kv, _mm256_add_ps(a0, b0),
                                               acc0);
                        acc1 = _mm256_fmadd_ps(kv, _mm256_add_ps(a1, b1),
                                               acc1);
                    }
                    _mm256_storeu_ps(&d[c], acc0);
                    _mm256_storeu_ps(&d[c + 8], acc1);
                }
                for (; c + 8 <= cols; c += 8)
                {
                    __m256 acc = _mm256_mul_ps(
                        _mm256_set1_ps(k0),
                        _mm256_loadu_ps(&pad[c + half]));
                    for (int j = 1; j <= half; ++j)
                    {
                        const __m256 a =
                            _mm256_loadu_ps(&pad[c + half - j]);
                        const __m256 b =
                            _mm256_loadu_ps(&pad[c + half + j]);
                        acc = _mm256_fmadd_ps(_mm256_set1_ps(kp[half + j]),
                                               _mm256_add_ps(a, b), acc);
                    }
                    _mm256_storeu_ps(&d[c], acc);
                }
            }
            else
            {
                for (; c + 16 <= cols; c += 16)
                {
                    __m256 acc0 = _mm256_setzero_ps();
                    __m256 acc1 = _mm256_setzero_ps();
                    for (int j = 1; j <= half; ++j)
                    {
                        const __m256 kv = _mm256_set1_ps(kp[half + j]);
                        const __m256 a0 =
                            _mm256_loadu_ps(&pad[c + half - j]);
                        const __m256 b0 =
                            _mm256_loadu_ps(&pad[c + half + j]);
                        const __m256 a1 =
                            _mm256_loadu_ps(&pad[c + half - j + 8]);
                        const __m256 b1 =
                            _mm256_loadu_ps(&pad[c + half + j + 8]);
                        acc0 = _mm256_fmadd_ps(kv, _mm256_sub_ps(a0, b0),
                                               acc0);
                        acc1 = _mm256_fmadd_ps(kv, _mm256_sub_ps(a1, b1),
                                               acc1);
                    }
                    _mm256_storeu_ps(&d[c], acc0);
                    _mm256_storeu_ps(&d[c + 8], acc1);
                }
                for (; c + 8 <= cols; c += 8)
                {
                    __m256 acc = _mm256_setzero_ps();
                    for (int j = 1; j <= half; ++j)
                    {
                        const __m256 a =
                            _mm256_loadu_ps(&pad[c + half - j]);
                        const __m256 b =
                            _mm256_loadu_ps(&pad[c + half + j]);
                        acc = _mm256_fmadd_ps(_mm256_set1_ps(kp[half + j]),
                                               _mm256_sub_ps(a, b), acc);
                    }
                    _mm256_storeu_ps(&d[c], acc);
                }
            }
#endif
            for (; c < cols; ++c)
            {
                float sum = even ? k0 * pad[c + half] : 0.0f;
                if (even)
                {
                    for (int j = 1; j <= half; ++j)
                        sum += kp[half + j] *
                               (pad[c + half - j] + pad[c + half + j]);
                }
                else
                {
                    for (int j = 1; j <= half; ++j)
                        sum += kp[half + j] *
                               (pad[c + half - j] - pad[c + half + j]);
                }
                d[c] = sum;
            }
        }
    }
}

// 纵向（行方向）卷积。rowIdx[r * (2N+1) + (j+N)] = reflect101(r - j)
void convCols(const cv::Mat& src, cv::Mat& dst, const Kernel& ker,
              const std::vector<int>& rowIdx)
{
    const int rows = src.rows, cols = src.cols;
    const int half = ker.half;
    const int k = 2 * half + 1;
    const float* kp = ker.kf.data();
    const bool even = (ker.order % 2) == 0;
    const float k0 = kp[half];

    dst.create(src.size(), CV_32F);

#ifdef _OPENMP
#pragma omp parallel
#endif
    {
        std::vector<const float*> pneg((size_t)half + 1, nullptr);
        std::vector<const float*> ppos((size_t)half + 1, nullptr);

#ifdef _OPENMP
#pragma omp for schedule(static)
#endif
        for (int r = 0; r < rows; ++r)
        {
            const int* ix = rowIdx.data() + (size_t)r * k;
            float* d = dst.ptr<float>(r);
            for (int j = 1; j <= half; ++j)
            {
                pneg[j] = src.ptr<float>(ix[half - j]); // r + j
                ppos[j] = src.ptr<float>(ix[half + j]); // r - j
            }
            const float* s0 = src.ptr<float>(ix[half]);

            int c = 0;
#if defined(__AVX2__)
            if (even)
            {
                for (; c + 16 <= cols; c += 16)
                {
                    __m256 acc0 = _mm256_mul_ps(
                        _mm256_set1_ps(k0), _mm256_loadu_ps(s0 + c));
                    __m256 acc1 = _mm256_mul_ps(
                        _mm256_set1_ps(k0), _mm256_loadu_ps(s0 + c + 8));
                    for (int j = 1; j <= half; ++j)
                    {
                        const __m256 kv = _mm256_set1_ps(kp[half + j]);
                        const __m256 a0 = _mm256_loadu_ps(ppos[j] + c);
                        const __m256 b0 = _mm256_loadu_ps(pneg[j] + c);
                        const __m256 a1 = _mm256_loadu_ps(ppos[j] + c + 8);
                        const __m256 b1 = _mm256_loadu_ps(pneg[j] + c + 8);
                        acc0 = _mm256_fmadd_ps(kv, _mm256_add_ps(a0, b0),
                                               acc0);
                        acc1 = _mm256_fmadd_ps(kv, _mm256_add_ps(a1, b1),
                                               acc1);
                    }
                    _mm256_storeu_ps(d + c, acc0);
                    _mm256_storeu_ps(d + c + 8, acc1);
                }
                for (; c + 8 <= cols; c += 8)
                {
                    __m256 acc = _mm256_mul_ps(
                        _mm256_set1_ps(k0), _mm256_loadu_ps(s0 + c));
                    for (int j = 1; j <= half; ++j)
                    {
                        const __m256 a = _mm256_loadu_ps(ppos[j] + c);
                        const __m256 b = _mm256_loadu_ps(pneg[j] + c);
                        acc = _mm256_fmadd_ps(_mm256_set1_ps(kp[half + j]),
                                               _mm256_add_ps(a, b), acc);
                    }
                    _mm256_storeu_ps(d + c, acc);
                }
            }
            else
            {
                for (; c + 16 <= cols; c += 16)
                {
                    __m256 acc0 = _mm256_setzero_ps();
                    __m256 acc1 = _mm256_setzero_ps();
                    for (int j = 1; j <= half; ++j)
                    {
                        const __m256 kv = _mm256_set1_ps(kp[half + j]);
                        const __m256 a0 = _mm256_loadu_ps(ppos[j] + c);
                        const __m256 b0 = _mm256_loadu_ps(pneg[j] + c);
                        const __m256 a1 = _mm256_loadu_ps(ppos[j] + c + 8);
                        const __m256 b1 = _mm256_loadu_ps(pneg[j] + c + 8);
                        acc0 = _mm256_fmadd_ps(kv, _mm256_sub_ps(a0, b0),
                                               acc0);
                        acc1 = _mm256_fmadd_ps(kv, _mm256_sub_ps(a1, b1),
                                               acc1);
                    }
                    _mm256_storeu_ps(d + c, acc0);
                    _mm256_storeu_ps(d + c + 8, acc1);
                }
                for (; c + 8 <= cols; c += 8)
                {
                    __m256 acc = _mm256_setzero_ps();
                    for (int j = 1; j <= half; ++j)
                    {
                        const __m256 a = _mm256_loadu_ps(ppos[j] + c);
                        const __m256 b = _mm256_loadu_ps(pneg[j] + c);
                        acc = _mm256_fmadd_ps(_mm256_set1_ps(kp[half + j]),
                                               _mm256_sub_ps(a, b), acc);
                    }
                    _mm256_storeu_ps(d + c, acc);
                }
            }
#endif
            for (; c < cols; ++c)
            {
                float sum = even ? k0 * s0[c] : 0.0f;
                if (even)
                {
                    for (int j = 1; j <= half; ++j)
                        sum += kp[half + j] * (ppos[j][c] + pneg[j][c]);
                }
                else
                {
                    for (int j = 1; j <= half; ++j)
                        sum += kp[half + j] * (ppos[j][c] - pneg[j][c]);
                }
                d[c] = sum;
            }
        }
    }
}

// ---- 单行横向 / 按行纵向卷积（供「一个并行区跑完两趟」复用） ----
// 内层代码与 convRows / convCols 逐字一致（累加顺序不变）⇒ 输出逐位可复现。
void convRow1(const float* s, float* d, int cols, const Kernel& ker,
              const int* padIdx, float* pad)
{
    const int half = ker.half;
    const float* kp = ker.kf.data();
    const bool even = (ker.order % 2) == 0;
    const float k0 = kp[half];

    const int np = cols + 2 * half;
    for (int p = 0; p < np; ++p)
        pad[p] = s[padIdx[p]];

    int c = 0;
#if defined(__AVX2__)
    if (even)
    {
        for (; c + 16 <= cols; c += 16)
        {
            __m256 acc0 = _mm256_mul_ps(
                _mm256_set1_ps(k0), _mm256_loadu_ps(&pad[c + half]));
            __m256 acc1 = _mm256_mul_ps(
                _mm256_set1_ps(k0),
                _mm256_loadu_ps(&pad[c + half + 8]));
            for (int j = 1; j <= half; ++j)
            {
                const __m256 kv = _mm256_set1_ps(kp[half + j]);
                const __m256 a0 = _mm256_loadu_ps(&pad[c + half - j]);
                const __m256 b0 = _mm256_loadu_ps(&pad[c + half + j]);
                const __m256 a1 = _mm256_loadu_ps(&pad[c + half - j + 8]);
                const __m256 b1 = _mm256_loadu_ps(&pad[c + half + j + 8]);
                acc0 = _mm256_fmadd_ps(kv, _mm256_add_ps(a0, b0), acc0);
                acc1 = _mm256_fmadd_ps(kv, _mm256_add_ps(a1, b1), acc1);
            }
            _mm256_storeu_ps(&d[c], acc0);
            _mm256_storeu_ps(&d[c + 8], acc1);
        }
        for (; c + 8 <= cols; c += 8)
        {
            __m256 acc = _mm256_mul_ps(
                _mm256_set1_ps(k0), _mm256_loadu_ps(&pad[c + half]));
            for (int j = 1; j <= half; ++j)
            {
                const __m256 a = _mm256_loadu_ps(&pad[c + half - j]);
                const __m256 b = _mm256_loadu_ps(&pad[c + half + j]);
                acc = _mm256_fmadd_ps(_mm256_set1_ps(kp[half + j]),
                                       _mm256_add_ps(a, b), acc);
            }
            _mm256_storeu_ps(&d[c], acc);
        }
    }
    else
    {
        for (; c + 16 <= cols; c += 16)
        {
            __m256 acc0 = _mm256_setzero_ps();
            __m256 acc1 = _mm256_setzero_ps();
            for (int j = 1; j <= half; ++j)
            {
                const __m256 kv = _mm256_set1_ps(kp[half + j]);
                const __m256 a0 = _mm256_loadu_ps(&pad[c + half - j]);
                const __m256 b0 = _mm256_loadu_ps(&pad[c + half + j]);
                const __m256 a1 = _mm256_loadu_ps(&pad[c + half - j + 8]);
                const __m256 b1 = _mm256_loadu_ps(&pad[c + half + j + 8]);
                acc0 = _mm256_fmadd_ps(kv, _mm256_sub_ps(a0, b0), acc0);
                acc1 = _mm256_fmadd_ps(kv, _mm256_sub_ps(a1, b1), acc1);
            }
            _mm256_storeu_ps(&d[c], acc0);
            _mm256_storeu_ps(&d[c + 8], acc1);
        }
        for (; c + 8 <= cols; c += 8)
        {
            __m256 acc = _mm256_setzero_ps();
            for (int j = 1; j <= half; ++j)
            {
                const __m256 a = _mm256_loadu_ps(&pad[c + half - j]);
                const __m256 b = _mm256_loadu_ps(&pad[c + half + j]);
                acc = _mm256_fmadd_ps(_mm256_set1_ps(kp[half + j]),
                                       _mm256_sub_ps(a, b), acc);
            }
            _mm256_storeu_ps(&d[c], acc);
        }
    }
#endif
    for (; c < cols; ++c)
    {
        float sum = even ? k0 * pad[c + half] : 0.0f;
        if (even)
        {
            for (int j = 1; j <= half; ++j)
                sum += kp[half + j] *
                       (pad[c + half - j] + pad[c + half + j]);
        }
        else
        {
            for (int j = 1; j <= half; ++j)
                sum += kp[half + j] *
                       (pad[c + half - j] - pad[c + half + j]);
        }
        d[c] = sum;
    }
}

void convCol1(float* d, int cols, const Kernel& ker, const float* s0,
              const float* const* pneg, const float* const* ppos)
{
    const int half = ker.half;
    const float* kp = ker.kf.data();
    const bool even = (ker.order % 2) == 0;
    const float k0 = kp[half];

    int c = 0;
#if defined(__AVX2__)
    if (even)
    {
        for (; c + 16 <= cols; c += 16)
        {
            __m256 acc0 = _mm256_mul_ps(_mm256_set1_ps(k0),
                                        _mm256_loadu_ps(s0 + c));
            __m256 acc1 = _mm256_mul_ps(_mm256_set1_ps(k0),
                                        _mm256_loadu_ps(s0 + c + 8));
            for (int j = 1; j <= half; ++j)
            {
                const __m256 kv = _mm256_set1_ps(kp[half + j]);
                const __m256 a0 = _mm256_loadu_ps(ppos[j] + c);
                const __m256 b0 = _mm256_loadu_ps(pneg[j] + c);
                const __m256 a1 = _mm256_loadu_ps(ppos[j] + c + 8);
                const __m256 b1 = _mm256_loadu_ps(pneg[j] + c + 8);
                acc0 = _mm256_fmadd_ps(kv, _mm256_add_ps(a0, b0), acc0);
                acc1 = _mm256_fmadd_ps(kv, _mm256_add_ps(a1, b1), acc1);
            }
            _mm256_storeu_ps(d + c, acc0);
            _mm256_storeu_ps(d + c + 8, acc1);
        }
        for (; c + 8 <= cols; c += 8)
        {
            __m256 acc = _mm256_mul_ps(_mm256_set1_ps(k0),
                                       _mm256_loadu_ps(s0 + c));
            for (int j = 1; j <= half; ++j)
            {
                const __m256 a = _mm256_loadu_ps(ppos[j] + c);
                const __m256 b = _mm256_loadu_ps(pneg[j] + c);
                acc = _mm256_fmadd_ps(_mm256_set1_ps(kp[half + j]),
                                       _mm256_add_ps(a, b), acc);
            }
            _mm256_storeu_ps(d + c, acc);
        }
    }
    else
    {
        for (; c + 16 <= cols; c += 16)
        {
            __m256 acc0 = _mm256_setzero_ps();
            __m256 acc1 = _mm256_setzero_ps();
            for (int j = 1; j <= half; ++j)
            {
                const __m256 kv = _mm256_set1_ps(kp[half + j]);
                const __m256 a0 = _mm256_loadu_ps(ppos[j] + c);
                const __m256 b0 = _mm256_loadu_ps(pneg[j] + c);
                const __m256 a1 = _mm256_loadu_ps(ppos[j] + c + 8);
                const __m256 b1 = _mm256_loadu_ps(pneg[j] + c + 8);
                acc0 = _mm256_fmadd_ps(kv, _mm256_sub_ps(a0, b0), acc0);
                acc1 = _mm256_fmadd_ps(kv, _mm256_sub_ps(a1, b1), acc1);
            }
            _mm256_storeu_ps(d + c, acc0);
            _mm256_storeu_ps(d + c + 8, acc1);
        }
        for (; c + 8 <= cols; c += 8)
        {
            __m256 acc = _mm256_setzero_ps();
            for (int j = 1; j <= half; ++j)
            {
                const __m256 a = _mm256_loadu_ps(ppos[j] + c);
                const __m256 b = _mm256_loadu_ps(pneg[j] + c);
                acc = _mm256_fmadd_ps(_mm256_set1_ps(kp[half + j]),
                                       _mm256_sub_ps(a, b), acc);
            }
            _mm256_storeu_ps(d + c, acc);
        }
    }
#endif
    for (; c < cols; ++c)
    {
        float sum = even ? k0 * s0[c] : 0.0f;
        if (even)
        {
            for (int j = 1; j <= half; ++j)
                sum += kp[half + j] * (ppos[j][c] + pneg[j][c]);
        }
        else
        {
            for (int j = 1; j <= half; ++j)
                sum += kp[half + j] * (ppos[j][c] - pneg[j][c]);
        }
        d[c] = sum;
    }
}

// 横向卷积的直读版本：中间列直接从源行取数（不再逐行复制 pad），
// 只有首尾各 half 列走 reflect101 标量。算术顺序与 convRow1 完全相同。
void convRowFast(const float* s, float* d, int cols, const Kernel& ker)
{
    const int half = ker.half;
    const float* kp = ker.kf.data();
    const bool even = (ker.order % 2) == 0;
    const float k0 = kp[half];

    const int lo = half < cols ? half : cols;
    const int hi = (cols - half) > lo ? (cols - half) : lo;

    int c = 0;
    for (; c < lo; ++c)
    {
        // 与 SIMD 路径用同一套舍入：先 mul 再 fma（否则边界列会差 1 ulp）。
        float sum = even ? k0 * s[c] : 0.0f;
        for (int j = 1; j <= half; ++j)
        {
            const float a = s[reflect101(c - j, cols)];
            const float b = s[reflect101(c + j, cols)];
            sum = std::fma(kp[half + j], even ? (a + b) : (a - b), sum);
        }
        d[c] = sum;
    }

#if defined(__AVX2__)
    if (even)
    {
        for (; c + 16 <= hi; c += 16)
        {
            const float* base = s + c;
            __m256 acc0 = _mm256_mul_ps(_mm256_set1_ps(k0),
                                        _mm256_loadu_ps(base));
            __m256 acc1 = _mm256_mul_ps(_mm256_set1_ps(k0),
                                        _mm256_loadu_ps(base + 8));
            for (int j = 1; j <= half; ++j)
            {
                const __m256 kv = _mm256_set1_ps(kp[half + j]);
                const __m256 a0 = _mm256_loadu_ps(base - j);
                const __m256 b0 = _mm256_loadu_ps(base + j);
                const __m256 a1 = _mm256_loadu_ps(base - j + 8);
                const __m256 b1 = _mm256_loadu_ps(base + j + 8);
                acc0 = _mm256_fmadd_ps(kv, _mm256_add_ps(a0, b0), acc0);
                acc1 = _mm256_fmadd_ps(kv, _mm256_add_ps(a1, b1), acc1);
            }
            _mm256_storeu_ps(d + c, acc0);
            _mm256_storeu_ps(d + c + 8, acc1);
        }
        for (; c + 8 <= hi; c += 8)
        {
            const float* base = s + c;
            __m256 acc = _mm256_mul_ps(_mm256_set1_ps(k0),
                                       _mm256_loadu_ps(base));
            for (int j = 1; j <= half; ++j)
            {
                const __m256 a = _mm256_loadu_ps(base - j);
                const __m256 b = _mm256_loadu_ps(base + j);
                acc = _mm256_fmadd_ps(_mm256_set1_ps(kp[half + j]),
                                       _mm256_add_ps(a, b), acc);
            }
            _mm256_storeu_ps(d + c, acc);
        }
    }
    else
    {
        for (; c + 16 <= hi; c += 16)
        {
            const float* base = s + c;
            __m256 acc0 = _mm256_setzero_ps();
            __m256 acc1 = _mm256_setzero_ps();
            for (int j = 1; j <= half; ++j)
            {
                const __m256 kv = _mm256_set1_ps(kp[half + j]);
                const __m256 a0 = _mm256_loadu_ps(base - j);
                const __m256 b0 = _mm256_loadu_ps(base + j);
                const __m256 a1 = _mm256_loadu_ps(base - j + 8);
                const __m256 b1 = _mm256_loadu_ps(base + j + 8);
                acc0 = _mm256_fmadd_ps(kv, _mm256_sub_ps(a0, b0), acc0);
                acc1 = _mm256_fmadd_ps(kv, _mm256_sub_ps(a1, b1), acc1);
            }
            _mm256_storeu_ps(d + c, acc0);
            _mm256_storeu_ps(d + c + 8, acc1);
        }
        for (; c + 8 <= hi; c += 8)
        {
            const float* base = s + c;
            __m256 acc = _mm256_setzero_ps();
            for (int j = 1; j <= half; ++j)
            {
                const __m256 a = _mm256_loadu_ps(base - j);
                const __m256 b = _mm256_loadu_ps(base + j);
                acc = _mm256_fmadd_ps(_mm256_set1_ps(kp[half + j]),
                                       _mm256_sub_ps(a, b), acc);
            }
            _mm256_storeu_ps(d + c, acc);
        }
    }
#endif
    for (; c < cols; ++c)
    {
        float sum = even ? k0 * s[c] : 0.0f;
        for (int j = 1; j <= half; ++j)
        {
            const float a = s[reflect101(c - j, cols)];
            const float b = s[reflect101(c + j, cols)];
            sum = std::fma(kp[half + j], even ? (a + b) : (a - b), sum);
        }
        d[c] = sum;
    }
}

// 一次算子调用只开**一个** OpenMP 并行区：先整幅横向，再整幅纵向。
// 两次 `omp for` 之间靠隐式 barrier 同步；算术与 convRows+convCols 完全相同。
void convBoth(const cv::Mat& src, cv::Mat& dst, const Kernel& kx,
              const Kernel& ky, const std::vector<int>& padIdx,
              const std::vector<int>& rowIdx)
{
    const int rows = src.rows, cols = src.cols;
    const int halfX = kx.half, halfY = ky.half;
    const int k = 2 * halfY + 1;

    cv::Mat tmp;
    // 复用中间缓冲：每次调用重新分配 1.2MB 会反复触发缺页（实测占单次延迟很大一块）。
    {
        thread_local cv::Mat scratch;
        if (scratch.rows != rows || scratch.cols != cols)
            scratch.create(rows, cols, CV_32F);
        tmp = scratch;
    }
    dst.create(src.size(), CV_32F);

#ifdef _OPENMP
#pragma omp parallel
#endif
    {
        (void)padIdx;
        std::vector<const float*> pneg((size_t)halfY + 1, nullptr);
        std::vector<const float*> ppos((size_t)halfY + 1, nullptr);

#ifdef _OPENMP
#pragma omp for schedule(static)
#endif
        for (int r = 0; r < rows; ++r)
            convRowFast(src.ptr<float>(r), tmp.ptr<float>(r), cols, kx);

#ifdef _OPENMP
#pragma omp for schedule(static)
#endif
        for (int r = 0; r < rows; ++r)
        {
            const int* ix = rowIdx.data() + (size_t)r * k;
            for (int j = 1; j <= halfY; ++j)
            {
                pneg[j] = tmp.ptr<float>(ix[halfY - j]); // r + j
                ppos[j] = tmp.ptr<float>(ix[halfY + j]); // r - j
            }
            convCol1(dst.ptr<float>(r), cols, ky, tmp.ptr<float>(ix[halfY]),
                     pneg.data(), ppos.data());
        }
    }
}

// 索引表按 (n, half) 缓存（线程局部，避免每次调用重建 + 加锁）。
const std::vector<int>& cachedPadIndex(int n, int half)
{
    thread_local std::map<std::pair<int, int>, std::vector<int>> tab;
    const auto key = std::make_pair(n, half);
    auto it = tab.find(key);
    if (it == tab.end())
        it = tab.emplace(key, makePadIndex(n, half)).first;
    return it->second;
}

const std::vector<int>& cachedRowIndex(int n, int half)
{
    thread_local std::map<std::pair<int, int>, std::vector<int>> tab;
    const auto key = std::make_pair(n, half);
    auto it = tab.find(key);
    if (it == tab.end())
        it = tab.emplace(key, makeIndex(n, half)).first;
    return it->second;
}

// 两通道融合：对 A/B 同时做同样的横向卷积。
// 两个独立累加链既隐藏 FMA 延迟，又共享 pad 索引和并行区。
void convRows2(const cv::Mat& A, const cv::Mat& B, cv::Mat& OA, cv::Mat& OB,
               const Kernel& ker, const std::vector<int>& padIdx)
{
    const int rows = A.rows, cols = A.cols;
    const int half = ker.half;
    const float* kp = ker.kf.data();
    const bool even = (ker.order % 2) == 0;
    const float k0 = kp[half];

    OA.create(A.size(), CV_32F);
    OB.create(A.size(), CV_32F);

#ifdef _OPENMP
#pragma omp parallel
#endif
    {
        std::vector<float> pa((size_t)cols + 2 * half);
        std::vector<float> pb((size_t)cols + 2 * half);

#ifdef _OPENMP
#pragma omp for schedule(static)
#endif
        for (int r = 0; r < rows; ++r)
        {
            const float* sa = A.ptr<float>(r);
            const float* sb = B.ptr<float>(r);
            float* da = OA.ptr<float>(r);
            float* db = OB.ptr<float>(r);
            for (int p = 0; p < cols + 2 * half; ++p)
            {
                const int idx = padIdx[p];
                pa[p] = sa[idx];
                pb[p] = sb[idx];
            }

            int c = 0;
#if defined(__AVX2__)
            if (even)
            {
                for (; c + 8 <= cols; c += 8)
                {
                    __m256 acca = _mm256_mul_ps(
                        _mm256_set1_ps(k0), _mm256_loadu_ps(&pa[c + half]));
                    __m256 accb = _mm256_mul_ps(
                        _mm256_set1_ps(k0), _mm256_loadu_ps(&pb[c + half]));
                    for (int j = 1; j <= half; ++j)
                    {
                        const __m256 kv = _mm256_set1_ps(kp[half + j]);
                        const __m256 aa =
                            _mm256_loadu_ps(&pa[c + half - j]);
                        const __m256 ba =
                            _mm256_loadu_ps(&pa[c + half + j]);
                        const __m256 ab =
                            _mm256_loadu_ps(&pb[c + half - j]);
                        const __m256 bb =
                            _mm256_loadu_ps(&pb[c + half + j]);
                        acca = _mm256_fmadd_ps(kv, _mm256_add_ps(aa, ba),
                                               acca);
                        accb = _mm256_fmadd_ps(kv, _mm256_add_ps(ab, bb),
                                               accb);
                    }
                    _mm256_storeu_ps(&da[c], acca);
                    _mm256_storeu_ps(&db[c], accb);
                }
            }
            else
            {
                for (; c + 8 <= cols; c += 8)
                {
                    __m256 acca = _mm256_setzero_ps();
                    __m256 accb = _mm256_setzero_ps();
                    for (int j = 1; j <= half; ++j)
                    {
                        const __m256 kv = _mm256_set1_ps(kp[half + j]);
                        const __m256 aa =
                            _mm256_loadu_ps(&pa[c + half - j]);
                        const __m256 ba =
                            _mm256_loadu_ps(&pa[c + half + j]);
                        const __m256 ab =
                            _mm256_loadu_ps(&pb[c + half - j]);
                        const __m256 bb =
                            _mm256_loadu_ps(&pb[c + half + j]);
                        acca = _mm256_fmadd_ps(kv, _mm256_sub_ps(aa, ba),
                                               acca);
                        accb = _mm256_fmadd_ps(kv, _mm256_sub_ps(ab, bb),
                                               accb);
                    }
                    _mm256_storeu_ps(&da[c], acca);
                    _mm256_storeu_ps(&db[c], accb);
                }
            }
#endif
            for (; c < cols; ++c)
            {
                float suma = even ? k0 * pa[c + half] : 0.0f;
                float sumb = even ? k0 * pb[c + half] : 0.0f;
                if (even)
                {
                    for (int j = 1; j <= half; ++j)
                    {
                        suma += kp[half + j] *
                                (pa[c + half - j] + pa[c + half + j]);
                        sumb += kp[half + j] *
                                (pb[c + half - j] + pb[c + half + j]);
                    }
                }
                else
                {
                    for (int j = 1; j <= half; ++j)
                    {
                        suma += kp[half + j] *
                                (pa[c + half - j] - pa[c + half + j]);
                        sumb += kp[half + j] *
                                (pb[c + half - j] - pb[c + half + j]);
                    }
                }
                da[c] = suma;
                db[c] = sumb;
            }
        }
    }
}

// 两通道融合：对 A/B 同时做同样的纵向卷积。
void convCols2(const cv::Mat& A, const cv::Mat& B, cv::Mat& OA, cv::Mat& OB,
               const Kernel& ker, const std::vector<int>& rowIdx)
{
    const int rows = A.rows, cols = A.cols;
    const int half = ker.half;
    const int k = 2 * half + 1;
    const float* kp = ker.kf.data();
    const bool even = (ker.order % 2) == 0;
    const float k0 = kp[half];

    OA.create(A.size(), CV_32F);
    OB.create(A.size(), CV_32F);

#ifdef _OPENMP
#pragma omp parallel
#endif
    {
        std::vector<const float*> aneg((size_t)half + 1, nullptr);
        std::vector<const float*> apos((size_t)half + 1, nullptr);
        std::vector<const float*> bneg((size_t)half + 1, nullptr);
        std::vector<const float*> bpos((size_t)half + 1, nullptr);

#ifdef _OPENMP
#pragma omp for schedule(static)
#endif
        for (int r = 0; r < rows; ++r)
        {
            const int* ix = rowIdx.data() + (size_t)r * k;
            for (int j = 1; j <= half; ++j)
            {
                aneg[j] = A.ptr<float>(ix[half - j]);
                apos[j] = A.ptr<float>(ix[half + j]);
                bneg[j] = B.ptr<float>(ix[half - j]);
                bpos[j] = B.ptr<float>(ix[half + j]);
            }
            const float* a0 = A.ptr<float>(ix[half]);
            const float* b0 = B.ptr<float>(ix[half]);
            float* da = OA.ptr<float>(r);
            float* db = OB.ptr<float>(r);

            int c = 0;
#if defined(__AVX2__)
            if (even)
            {
                for (; c + 8 <= cols; c += 8)
                {
                    __m256 acca = _mm256_mul_ps(
                        _mm256_set1_ps(k0), _mm256_loadu_ps(a0 + c));
                    __m256 accb = _mm256_mul_ps(
                        _mm256_set1_ps(k0), _mm256_loadu_ps(b0 + c));
                    for (int j = 1; j <= half; ++j)
                    {
                        const __m256 kv = _mm256_set1_ps(kp[half + j]);
                        const __m256 aa = _mm256_loadu_ps(apos[j] + c);
                        const __m256 ba = _mm256_loadu_ps(aneg[j] + c);
                        const __m256 ab = _mm256_loadu_ps(bpos[j] + c);
                        const __m256 bb = _mm256_loadu_ps(bneg[j] + c);
                        acca = _mm256_fmadd_ps(kv, _mm256_add_ps(aa, ba),
                                               acca);
                        accb = _mm256_fmadd_ps(kv, _mm256_add_ps(ab, bb),
                                               accb);
                    }
                    _mm256_storeu_ps(da + c, acca);
                    _mm256_storeu_ps(db + c, accb);
                }
            }
            else
            {
                for (; c + 8 <= cols; c += 8)
                {
                    __m256 acca = _mm256_setzero_ps();
                    __m256 accb = _mm256_setzero_ps();
                    for (int j = 1; j <= half; ++j)
                    {
                        const __m256 kv = _mm256_set1_ps(kp[half + j]);
                        const __m256 aa = _mm256_loadu_ps(apos[j] + c);
                        const __m256 ba = _mm256_loadu_ps(aneg[j] + c);
                        const __m256 ab = _mm256_loadu_ps(bpos[j] + c);
                        const __m256 bb = _mm256_loadu_ps(bneg[j] + c);
                        acca = _mm256_fmadd_ps(kv, _mm256_sub_ps(aa, ba),
                                               acca);
                        accb = _mm256_fmadd_ps(kv, _mm256_sub_ps(ab, bb),
                                               accb);
                    }
                    _mm256_storeu_ps(da + c, acca);
                    _mm256_storeu_ps(db + c, accb);
                }
            }
#endif
            for (; c < cols; ++c)
            {
                float suma = even ? k0 * a0[c] : 0.0f;
                float sumb = even ? k0 * b0[c] : 0.0f;
                if (even)
                {
                    for (int j = 1; j <= half; ++j)
                    {
                        suma += kp[half + j] * (apos[j][c] + aneg[j][c]);
                        sumb += kp[half + j] * (bpos[j][c] + bneg[j][c]);
                    }
                }
                else
                {
                    for (int j = 1; j <= half; ++j)
                    {
                        suma += kp[half + j] * (apos[j][c] - aneg[j][c]);
                        sumb += kp[half + j] * (bpos[j][c] - bneg[j][c]);
                    }
                }
                da[c] = suma;
                db[c] = sumb;
            }
        }
    }
}

// 对两个通道 A/B 同时做同样的 (ox, oy) 高斯导数。
void derivativePair(const cv::Mat& A, const cv::Mat& B, int ox, int oy,
                    const DerivOptions& opt, cv::Mat& outA, cv::Mat& outB)
{
    cv::Mat ta, tb;
    const Kernel& kx = getKernel(ox, opt.sigmaCol);
    const Kernel& ky = getKernel(oy, opt.sigmaRow);
    convRows2(A, B, ta, tb, kx, makePadIndex(A.cols, kx.half));
    convCols2(ta, tb, outA, outB, ky, makeIndex(A.rows, ky.half));
}

// 对单通道 float 图做 ox 阶列方向、oy 阶行方向的高斯导数。
cv::Mat derivativeImage(const cv::Mat& src, int ox, int oy,
                        const DerivOptions& opt)
{
    cv::Mat out;
    const Kernel& kx = getKernel(ox, opt.sigmaCol);
    const Kernel& ky = getKernel(oy, opt.sigmaRow);

    // 先列方向，再行方向。两者可交换；按 HALCON 的 x/y 语义分别取 sigmaCol/sigmaRow。
    // 第三十五轮：两趟合成一个并行区（唯一默认路径），索引表缓存。
    convBoth(src, out, kx, ky, cachedPadIndex(src.cols, kx.half),
             cachedRowIndex(src.rows, ky.half));
    return out;
}

bool toFloatGray(const cv::Mat& src, cv::Mat& dst, std::string& err)
{
    if (src.empty())
    {
        err = "empty input image";
        return false;
    }
    if (src.channels() != 1)
    {
        err = "expected single-channel image";
        return false;
    }
    if (src.depth() == CV_32F)
    {
        dst = src;
        return true;
    }
    if (src.depth() == CV_8U || src.depth() == CV_16U)
    {
        src.convertTo(dst, CV_32F); // 与 HALCON 一致：保留原始灰度范围
        return true;
    }
    err = "unsupported image depth (expected 8U/16U/32F)";
    return false;
}

struct DerivCache
{
    const cv::Mat& src;
    const DerivOptions& opt;
    std::map<std::pair<int, int>, cv::Mat> cache;

    DerivCache(const cv::Mat& s, const DerivOptions& o) : src(s), opt(o) {}

    const cv::Mat& get(int ox, int oy)
    {
        const auto key = std::make_pair(ox, oy);
        auto it = cache.find(key);
        if (it != cache.end())
            return it->second;
        cv::Mat m = derivativeImage(src, ox, oy, opt);
        return cache.emplace(key, std::move(m)).first->second;
    }
};

bool directDerivative(const std::string& comp, int& ox, int& oy)
{
    if (comp == "none") { ox = 0; oy = 0; return true; }
    if (comp == "x") { ox = 1; oy = 0; return true; }
    if (comp == "y") { ox = 0; oy = 1; return true; }
    if (comp == "xx") { ox = 2; oy = 0; return true; }
    if (comp == "xy" || comp == "yx") { ox = 1; oy = 1; return true; }
    if (comp == "yy") { ox = 0; oy = 2; return true; }
    if (comp == "xxx") { ox = 3; oy = 0; return true; }
    if (comp == "xxy" || comp == "xyx" || comp == "yxx") { ox = 2; oy = 1; return true; }
    if (comp == "xyy" || comp == "yxy" || comp == "yyx") { ox = 1; oy = 2; return true; }
    if (comp == "yyy") { ox = 0; oy = 3; return true; }
    return false;
}

bool isDerivedComponent(const std::string& comp)
{
    static const char* names[] = {
        "gradient",       "gradient_dir",    "laplace",        "det",
        "eigenvalue1",    "eigenvalue2",     "eigenvec_dir",   "mean_curvature",
        "gauss_curvature","main1_curvature", "main2_curvature","curvature",
        "area",           "kitchen_rosenfeld","zuniga_haralick","2nd_ddg",
        "de_saint_venant"};
    for (const char* n : names)
        if (comp == n)
            return true;
    return false;
}

// 逐像素计算派生特征。fx/fy 为列/行方向一阶导，fxx/fxy/fyy 为 Hessian。
cv::Mat combineComponent(const std::string& comp, const cv::Mat& fx,
                         const cv::Mat& fy, const cv::Mat& fxx,
                         const cv::Mat& fxy, const cv::Mat& fyy)
{
    cv::Mat out(fx.size(), CV_32F);
    const int rows = fx.rows, cols = fx.cols;
    const double kEps = 1e-12;

#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
    for (int r = 0; r < rows; ++r)
    {
        const float* px = fx.ptr<float>(r);
        const float* py = fy.ptr<float>(r);
        const float* pxx = fxx.ptr<float>(r);
        const float* pxy = fxy.ptr<float>(r);
        const float* pyy = fyy.ptr<float>(r);
        float* o = out.ptr<float>(r);

        for (int c = 0; c < cols; ++c)
        {
            const double x = px[c], y = py[c];
            const double xx = pxx[c], xy = pxy[c], yy = pyy[c];
            const double den = x * x + y * y;
            const double s = 1.0 + den;

            if (comp == "gradient")
            {
                o[c] = (float)std::sqrt(den);
            }
            else if (comp == "gradient_dir")
            {
                o[c] = (float)std::atan2(x, y); // HALCON: atan2(fx, fy)
            }
            else if (comp == "laplace")
            {
                o[c] = (float)(xx + yy);
            }
            else if (comp == "det")
            {
                o[c] = (float)(xx * yy - xy * xy);
            }
            else if (comp == "eigenvalue1" || comp == "eigenvalue2" ||
                     comp == "eigenvec_dir")
            {
                const double d = std::sqrt(std::max(0.0, (xx - yy) * (xx - yy) +
                                                             4.0 * xy * xy));
                const double l1 = 0.5 * (xx + yy + d);
                const double l2 = 0.5 * (xx + yy - d);
                if (comp == "eigenvalue1")
                {
                    o[c] = (float)l1;
                }
                else if (comp == "eigenvalue2")
                {
                    o[c] = (float)l2;
                }
                else
                {
                    // 与 HALCON 标定：取绝对值更大的那个特征值，
                    // 角度 = pi - atan2(lambda - fxx, fxy)，返回 [0, pi)。
                    const double lam =
                        (std::abs(l1) >= std::abs(l2)) ? l1 : l2;
                    double a = kPi - std::atan2(lam - xx, xy);
                    a = std::fmod(a, kPi);
                    if (a < 0.0)
                        a += kPi;
                    if (a >= kPi)
                        a -= kPi;
                    o[c] = (float)a;
                }
            }
            else if (comp == "mean_curvature" || comp == "gauss_curvature" ||
                     comp == "main1_curvature" || comp == "main2_curvature")
            {
                const double H = ((1.0 + y * y) * xx - 2.0 * x * y * xy +
                                  (1.0 + x * x) * yy) /
                                 (2.0 * s * std::sqrt(s));
                const double K = (xx * yy - xy * xy) / (s * s);
                if (comp == "mean_curvature")
                {
                    o[c] = (float)H;
                }
                else if (comp == "gauss_curvature")
                {
                    o[c] = (float)K;
                }
                else
                {
                    const double q = std::sqrt(std::max(0.0, H * H - K));
                    o[c] = (float)((comp == "main1_curvature") ? H + q : H - q);
                }
            }
            else if (comp == "area")
            {
                o[c] = (float)std::sqrt(s);
            }
            else
            {
                // kitchen_rosenfeld / zuniga_haralick / 2nd_ddg /
                // de_saint_venant / curvature
                if (den <= kEps)
                {
                    o[c] = 0.0f;
                    continue;
                }
                const double along = x * x * xx + 2.0 * x * y * xy + y * y * yy;
                const double perp = y * y * xx - 2.0 * x * y * xy + x * x * yy;
                if (comp == "2nd_ddg")
                {
                    o[c] = (float)(along / den);
                }
                else if (comp == "kitchen_rosenfeld")
                {
                    o[c] = (float)(perp / den);
                }
                else if (comp == "zuniga_haralick")
                {
                    o[c] = (float)(perp / (den * std::sqrt(den)));
                }
                else if (comp == "curvature")
                {
                    o[c] = (float)(-perp / (den * std::sqrt(den)));
                }
                else // de_saint_venant
                {
                    o[c] = (float)((xx * x * y + xy * (y * y - x * x) -
                                    yy * x * y) /
                                   den);
                }
            }
        }
    }
    return out;
}

} // namespace

bool derivateGauss(const cv::Mat& src, const std::string& component,
                   const DerivOptions& opt, cv::Mat& dst, std::string& err)
{
    if (src.empty())
    {
        err = "empty input image";
        return false;
    }
    if (!(opt.sigmaCol >= 0.01 && opt.sigmaCol <= 50.0 &&
          opt.sigmaRow >= 0.01 && opt.sigmaRow <= 50.0))
    {
        err = "sigma must be in [0.01, 50]";
        return false;
    }

    std::string comp = component;
    std::transform(comp.begin(), comp.end(), comp.begin(),
                   [](unsigned char c) { return (char)std::tolower(c); });

    int ox = 0, oy = 0;
    const bool direct = directDerivative(comp, ox, oy);
    if (!direct && !isDerivedComponent(comp))
    {
        err = "unknown derivate_gauss component: " + component;
        return false;
    }

#ifdef _OPENMP
    // 可分离滤波是内存带宽受限的；线程数按图像大小选择。
    omp_set_num_threads(defaultThreads(src.total(), opt.threads));
#endif

    // 多通道：逐通道处理，输出保持通道数。
    std::vector<cv::Mat> outs;
    outs.reserve(src.channels());
    for (int ch = 0; ch < src.channels(); ++ch)
    {
        cv::Mat one;
        if (src.channels() == 1)
            one = src;
        else
            cv::extractChannel(src, one, ch);

        cv::Mat f;
        if (!toFloatGray(one, f, err))
            return false;

        if (direct)
        {
            outs.push_back(derivativeImage(f, ox, oy, opt));
        }
        else
        {
            DerivCache cache(f, opt);
            const cv::Mat& fx = cache.get(1, 0);
            const cv::Mat& fy = cache.get(0, 1);
            const cv::Mat& fxx = cache.get(2, 0);
            const cv::Mat& fxy = cache.get(1, 1);
            const cv::Mat& fyy = cache.get(0, 2);
            outs.push_back(combineComponent(comp, fx, fy, fxx, fxy, fyy));
        }
    }

    if (outs.size() == 1)
        dst = outs[0];
    else
        cv::merge(outs, dst);
    return true;
}

bool derivateVectorField(const cv::Mat& row, const cv::Mat& col,
                         const std::string& component, const DerivOptions& opt,
                         cv::Mat& dst, std::string& err)
{
    if (row.empty() || col.empty() || row.size() != col.size())
    {
        err = "row/col must be non-empty and have the same size";
        return false;
    }
    if (!(opt.sigmaCol >= 0.01 && opt.sigmaCol <= 50.0 &&
          opt.sigmaRow >= 0.01 && opt.sigmaRow <= 50.0))
    {
        err = "sigma must be in [0.01, 50]";
        return false;
    }

    std::string comp = component;
    std::transform(comp.begin(), comp.end(), comp.begin(),
                   [](unsigned char c) { return (char)std::tolower(c); });
    if (comp != "curl" && comp != "divergence" && comp != "mean_curvature" &&
        comp != "gauss_curvature")
    {
        err = "unknown derivate_vector_field component: " + component;
        return false;
    }

#ifdef _OPENMP
    omp_set_num_threads(defaultThreads(row.total(), opt.threads));
#endif

    cv::Mat q, p;
    if (!toFloatGray(row, q, err) || !toFloatGray(col, p, err))
        return false;

    // HALCON 语义：p = Col（x 分量），q = Row（y 分量）。
    // 只计算当前 component 需要的导数图。
    cv::Mat p_x, p_y, q_x, q_y;
    if (comp == "curl")
    {
        q_x = derivativeImage(q, 1, 0, opt);
        p_y = derivativeImage(p, 0, 1, opt);
    }
    else if (comp == "divergence")
    {
        p_x = derivativeImage(p, 1, 0, opt);
        q_y = derivativeImage(q, 0, 1, opt);
    }
    else
    {
        // mean/gauss 需要 p_x,q_x,p_y,q_y；两通道融合成两对滤波。
        derivativePair(p, q, 1, 0, opt, p_x, q_x);
        derivativePair(p, q, 0, 1, opt, p_y, q_y);
    }

    dst.create(p.size(), CV_32F);
    const int rows = p.rows, cols = p.cols;

#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
    for (int r = 0; r < rows; ++r)
    {
        const float* pp = p.ptr<float>(r);
        const float* qq = q.ptr<float>(r);
        const float* ppx = p_x.empty() ? nullptr : p_x.ptr<float>(r);
        const float* ppy = p_y.empty() ? nullptr : p_y.ptr<float>(r);
        const float* qqx = q_x.empty() ? nullptr : q_x.ptr<float>(r);
        const float* qqy = q_y.empty() ? nullptr : q_y.ptr<float>(r);
        float* o = dst.ptr<float>(r);

        for (int c = 0; c < cols; ++c)
        {
            const double P = pp[c], Q = qq[c];
            const double px = ppx ? ppx[c] : 0.0;
            const double py = ppy ? ppy[c] : 0.0;
            const double qx = qqx ? qqx[c] : 0.0;
            const double qy = qqy ? qqy[c] : 0.0;
            if (comp == "curl")
            {
                o[c] = (float)(qx - py);
            }
            else if (comp == "divergence")
            {
                o[c] = (float)(px + qy);
            }
            else if (comp == "gauss_curvature")
            {
                const double s = 1.0 + P * P + Q * Q;
                o[c] = (float)((px * qy - py * qx) / (s * s));
            }
            else // mean_curvature
            {
                const double s = 1.0 + P * P + Q * Q;
                const double num = (1.0 + Q * Q) * px - P * Q * (py + qx) +
                                   (1.0 + P * P) * qy;
                o[c] = (float)(num / (2.0 * s * std::sqrt(s)));
            }
        }
    }
    return true;
}
