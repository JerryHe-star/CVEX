#include "intensity.h"

#include <opencv2/core.hpp>

#if defined(__AVX2__)
#include <immintrin.h>
#endif

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <vector>

namespace hv {

namespace {

// 单通道一行的 Σv / Σv²（byte 走 AVX2：sad 求 Σv，madd 求 Σv²）。
inline void accumRow(const uint8_t* p, int n, double& s, double& s2)
{
    int64_t is = 0, iq = 0;
#if defined(__AVX2__)
    __m256i accS = _mm256_setzero_si256();
    __m256i accQ = _mm256_setzero_si256();
    const __m256i zero = _mm256_setzero_si256();
    int i = 0;
    for (; i + 32 <= n; i += 32)
    {
        const __m256i v = _mm256_loadu_si256((const __m256i*)(p + i));
        accS = _mm256_add_epi64(accS, _mm256_sad_epu8(v, zero));
        const __m256i lo = _mm256_cvtepu8_epi16(_mm256_castsi256_si128(v));
        const __m256i hi =
            _mm256_cvtepu8_epi16(_mm256_extracti128_si256(v, 1));
        const __m256i q = _mm256_add_epi32(_mm256_madd_epi16(lo, lo),
                                           _mm256_madd_epi16(hi, hi));
        accQ = _mm256_add_epi64(
            accQ, _mm256_cvtepi32_epi64(_mm256_castsi256_si128(q)));
        accQ = _mm256_add_epi64(
            accQ, _mm256_cvtepi32_epi64(_mm256_extracti128_si256(q, 1)));
    }
    {
        int64_t t[4];
        _mm256_storeu_si256((__m256i*)t, accS);
        is += t[0] + t[1] + t[2] + t[3];
        _mm256_storeu_si256((__m256i*)t, accQ);
        iq += t[0] + t[1] + t[2] + t[3];
    }
    for (; i < n; ++i)
    {
        is += p[i];
        iq += (int64_t)p[i] * p[i];
    }
#else
    for (int i = 0; i < n; ++i)
    {
        is += p[i];
        iq += (int64_t)p[i] * p[i];
    }
#endif
    s += (double)is;
    s2 += (double)iq;
}

template <typename T>
inline void accumRow(const T* p, int n, double& s, double& s2)
{
    double a = 0.0, b = 0.0;
    for (int i = 0; i < n; ++i)
    {
        const double v = (double)p[i];
        a += v;
        b += v * v;
    }
    s += a;
    s2 += b;
}

struct Acc
{
    std::vector<double> sum;
    std::vector<double> sum2;
    long long n = 0;
};

// 每个分块独立累加（整数类型用 int64，浮点用 double）；分块边界固定，
// 归并顺序固定 → 结果确定，与线程调度无关。
template <typename T, typename TAcc>
void accumulateChunk(const cv::Mat& plane, const std::vector<Run>& runs,
                     int channels, int rows, int cols, size_t i0, size_t i1,
                     Acc& acc)
{
    for (size_t i = i0; i < i1; ++i)
    {
        const Run& run = runs[i];
        const int r = run.row;
        if (r < 0 || r >= rows)
            continue;
        const int c0 = run.cb < 0 ? 0 : run.cb;
        const int c1 = run.ce >= cols ? cols - 1 : run.ce;
        if (c0 > c1)
            continue;
        const T* row = plane.ptr<T>(r) + (size_t)c0 * channels;
        const int count = (c1 - c0 + 1) * channels;
        if (channels == 1)
        {
            // 单通道快路径：不取模、可 SIMD（byte 图 sum_abs 级带宽）。
            accumRow(row, c1 - c0 + 1, acc.sum[0], acc.sum2[0]);
        }
        else
        {
            for (int k = 0; k < count; ++k)
            {
                const TAcc v = (TAcc)row[k];
                const int ch = k % channels;
                acc.sum[(size_t)ch] += (double)v;
                acc.sum2[(size_t)ch] += (double)(v * v);
            }
        }
        acc.n += (c1 - c0 + 1);
    }
}

template <typename T, typename TAcc>
void accumulateAll(const cv::Mat& plane, const std::vector<Run>& runs,
                   int channels, int rows, int cols, Acc& out)
{
    out.sum.assign((size_t)channels, 0.0);
    out.sum2.assign((size_t)channels, 0.0);
    out.n = 0;
    if (runs.empty())
        return;
    // 固定分块数（按像素量自适应）：结果确定、与线程数无关。
    long long total = 0;
    for (const Run& r : runs)
        total += r.length();
    int maxChunks = (int)(total / 4096);
    if (maxChunks < 1)
        maxChunks = 1;
    if (maxChunks > 64)
        maxChunks = 64;
    const size_t nr = runs.size();
    const size_t chunk =
        (nr + (size_t)maxChunks - 1) / (size_t)maxChunks;
    const int nChunks = (int)((nr + chunk - 1) / chunk);
    std::vector<Acc> locals((size_t)nChunks);
    cv::parallel_for_(cv::Range(0, nChunks), [&](const cv::Range& range) {
        for (int ci = range.start; ci < range.end; ++ci)
        {
            Acc& a = locals[(size_t)ci];
            a.sum.assign((size_t)channels, 0.0);
            a.sum2.assign((size_t)channels, 0.0);
            const size_t i0 = (size_t)ci * chunk;
            const size_t i1 = std::min(nr, i0 + chunk);
            accumulateChunk<T, TAcc>(plane, runs, channels, rows, cols, i0, i1, a);
        }
    });
    for (const Acc& a : locals)
    {
        for (int ch = 0; ch < channels; ++ch)
        {
            out.sum[(size_t)ch] += a.sum[(size_t)ch];
            out.sum2[(size_t)ch] += a.sum2[(size_t)ch];
        }
        out.n += a.n;
    }
}

} // namespace

IntensityResult intensity(const Region& region, const Image& image)
{
    if (image.empty())
        throw std::invalid_argument("intensity: empty image");

    const cv::Mat& plane = image.plane0();
    const int channels = plane.channels();
    const int depth = plane.depth();
    const int rows = image.height(), cols = image.width();

    IntensityResult out;
    out.mean.assign((size_t)channels, 0.0);
    out.deviation.assign((size_t)channels, 0.0);
    if (channels <= 0)
        return out;

    const std::vector<Run>& runs = region.runs();
    Acc acc;
    switch (depth)
    {
    case CV_8U:
        accumulateAll<uint8_t, int64_t>(plane, runs, channels, rows, cols, acc);
        break;
    case CV_8S:
        accumulateAll<int8_t, int64_t>(plane, runs, channels, rows, cols, acc);
        break;
    case CV_16U:
        accumulateAll<uint16_t, int64_t>(plane, runs, channels, rows, cols, acc);
        break;
    case CV_16S:
        accumulateAll<int16_t, int64_t>(plane, runs, channels, rows, cols, acc);
        break;
    case CV_32S:
        accumulateAll<int32_t, double>(plane, runs, channels, rows, cols, acc);
        break;
    case CV_32F:
        accumulateAll<float, double>(plane, runs, channels, rows, cols, acc);
        break;
    default:
        throw std::invalid_argument("intensity: unsupported pixel type");
    }

    if (acc.n == 0)
        return out; // HALCON：空交集 mean = deviation = 0

    const double dn = (double)acc.n;
    for (int ch = 0; ch < channels; ++ch)
    {
        const double mu = acc.sum[(size_t)ch] / dn;
        out.mean[(size_t)ch] = mu;
        const double var = (acc.sum2[(size_t)ch] - acc.sum[(size_t)ch] * mu) / dn;
        out.deviation[(size_t)ch] = std::sqrt(var > 0.0 ? var : 0.0);
    }
    return out;
}

std::vector<IntensityResult> intensity(const std::vector<Region>& regions,
                                       const Image& image)
{
    std::vector<IntensityResult> out(regions.size());
    if (regions.empty())
        return out;
    // 按区域并行（内层的区域级 parallel_for 会被 OpenCV 串行化，不会
    // oversubscribe）；结果顺序与输入一致。
    cv::parallel_for_(cv::Range(0, (int)regions.size()),
                      [&](const cv::Range& range) {
                          for (int i = range.start; i < range.end; ++i)
                              out[(size_t)i] = intensity(regions[(size_t)i], image);
                      });
    return out;
}

} // namespace hv
