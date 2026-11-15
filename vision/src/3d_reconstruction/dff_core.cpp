#include "dff_core.h"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <vector>

#if defined(__AVX2__)
#include <immintrin.h>
#endif

#ifdef _OPENMP
#include <omp.h>
#endif

namespace dff {
namespace {

inline int reflect101(int i, int n)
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

int autoThreads(int work)
{
#ifdef _OPENMP
    if (work < 262144)  // 512x512
        return std::min(4, omp_get_max_threads());
    if (work >= 32 * 1024 * 1024)
        return std::min(8, omp_get_max_threads());
    return std::min(omp_get_max_threads(), 8);
#else
    (void)work;
    return 1;
#endif
}


inline int filterShift(Filter f)
{
    switch (f)
    {
    case Filter::Highpass:
        return 6;
    case Filter::Bandpass:
        return 3;
    case Filter::HighpassCompass:
        return 4;
    }
    return 0;
}

// Running per-pixel maximum.  Strict '>' keeps the lower layer index on ties,
// like HALCON.
void updateBestRow(const int16_t* src, int16_t* best, int16_t* bestK, int W,
                   int layerIndex)
{
    int x = 0;
#if defined(__AVX2__)
    if (layerIndex == 0)
    {
        const __m256i zero = _mm256_setzero_si256();
        for (; x + 15 < W; x += 16)
        {
            _mm256_storeu_si256(
                reinterpret_cast<__m256i*>(best + x),
                _mm256_loadu_si256(reinterpret_cast<const __m256i*>(src + x)));
            _mm256_storeu_si256(reinterpret_cast<__m256i*>(bestK + x), zero);
        }
        for (; x < W; ++x)
        {
            best[x] = src[x];
            bestK[x] = 0;
        }
        return;
    }
    const __m256i idxv = _mm256_set1_epi16(static_cast<int16_t>(layerIndex));
    for (; x + 15 < W; x += 16)
    {
        const __m256i v = _mm256_loadu_si256(
            reinterpret_cast<const __m256i*>(src + x));
        const __m256i bv = _mm256_loadu_si256(
            reinterpret_cast<const __m256i*>(best + x));
        const __m256i kv = _mm256_loadu_si256(
            reinterpret_cast<const __m256i*>(bestK + x));
        const __m256i gt = _mm256_cmpgt_epi16(v, bv);
        _mm256_storeu_si256(reinterpret_cast<__m256i*>(best + x),
                            _mm256_blendv_epi8(bv, v, gt));
        _mm256_storeu_si256(reinterpret_cast<__m256i*>(bestK + x),
                            _mm256_blendv_epi8(kv, idxv, gt));
    }
#endif
    for (; x < W; ++x)
    {
        if (src[x] > best[x])
        {
            best[x] = src[x];
            bestK[x] = static_cast<int16_t>(layerIndex);
        }
    }
}

// Same as updateBestRow but also tracks the per-pixel minimum over all
// layers, which the interpolation threshold needs.
void updateBestRowMin(const int16_t* src, int16_t* best, int16_t* bestK,
                      int16_t* minv, int W, int layerIndex)
{
    int x = 0;
#if defined(__AVX2__)
    if (layerIndex == 0)
    {
        const __m256i zero = _mm256_setzero_si256();
        for (; x + 15 < W; x += 16)
        {
            const __m256i v = _mm256_loadu_si256(
                reinterpret_cast<const __m256i*>(src + x));
            _mm256_storeu_si256(reinterpret_cast<__m256i*>(best + x), v);
            _mm256_storeu_si256(reinterpret_cast<__m256i*>(bestK + x), zero);
            _mm256_storeu_si256(reinterpret_cast<__m256i*>(minv + x), v);
        }
        for (; x < W; ++x)
        {
            best[x] = src[x];
            bestK[x] = 0;
            minv[x] = src[x];
        }
        return;
    }
    const __m256i idxv = _mm256_set1_epi16(static_cast<int16_t>(layerIndex));
    for (; x + 15 < W; x += 16)
    {
        const __m256i v = _mm256_loadu_si256(
            reinterpret_cast<const __m256i*>(src + x));
        const __m256i bv = _mm256_loadu_si256(
            reinterpret_cast<const __m256i*>(best + x));
        const __m256i kv = _mm256_loadu_si256(
            reinterpret_cast<const __m256i*>(bestK + x));
        const __m256i mv = _mm256_loadu_si256(
            reinterpret_cast<const __m256i*>(minv + x));
        const __m256i gt = _mm256_cmpgt_epi16(v, bv);
        _mm256_storeu_si256(reinterpret_cast<__m256i*>(best + x),
                            _mm256_blendv_epi8(bv, v, gt));
        _mm256_storeu_si256(reinterpret_cast<__m256i*>(bestK + x),
                            _mm256_blendv_epi8(kv, idxv, gt));
        _mm256_storeu_si256(reinterpret_cast<__m256i*>(minv + x),
                            _mm256_min_epi16(mv, v));
    }
#endif
    for (; x < W; ++x)
    {
        if (src[x] > best[x])
        {
            best[x] = src[x];
            bestK[x] = static_cast<int16_t>(layerIndex);
        }
        if (src[x] < minv[x])
            minv[x] = src[x];
    }
}

// Per-thread scratch planes.  Freeing a multi-megabyte cv::Mat returns its
// pages to the OS, so the next call re-faults several hundred pages; keeping
// the buffers around mirrors HALCON's per-thread image-memory pool (HALCON's
// default cache is 16 MB).  Planes above 32 MB are released again at the end
// of the call so huge stacks do not pin memory.
struct ScratchCache
{
    cv::Mat p0, p1, p2, p3, p4, p5;
};

thread_local ScratchCache tlScratch;

cv::Mat& scratchPlane(int slot, int rows, int cols, int type)
{
    cv::Mat* m = slot == 0   ? &tlScratch.p0
                 : slot == 1 ? &tlScratch.p1
                 : slot == 2 ? &tlScratch.p2
                 : slot == 3 ? &tlScratch.p3
                 : slot == 4 ? &tlScratch.p4
                             : &tlScratch.p5;
    if (m->data && (m->rows != rows || m->cols != cols || m->type() != type))
        m->release();
    m->create(rows, cols, type);
    return *m;
}

void trimScratch()
{
    cv::Mat* slots[6] = {&tlScratch.p0, &tlScratch.p1, &tlScratch.p2,
                         &tlScratch.p3, &tlScratch.p4, &tlScratch.p5};
    for (cv::Mat* m : slots)
        if (m->data && m->total() * m->elemSize() > (32u << 20))
            m->release();
}

}  // namespace

namespace {

// One row of the focus response.  Interior pixels are AVX2; only the two
// outermost pixels take the scalar path (reflect101 at x = -1 and x = W).
void filterResponseSegment(const uint8_t* pu, const uint8_t* pc,
                           const uint8_t* pd, Filter filter, int W, int xa,
                           int xb, int16_t* dst)
{
    auto scalar = [&](int x) {
        int xm1 = x - 1;
        int xp1 = x + 1;
        if (xm1 < 0)
            xm1 = 1;  // reflect101(-1, W)
        if (xp1 >= W)
            xp1 = W - 2;  // reflect101(W, W)
        if (W == 1)
            xm1 = xp1 = 0;
        if (filter == Filter::Highpass)
        {
            const int c = pc[x];
            const int v = 22 * (pu[x] + pd[x] + pc[xm1] + pc[xp1]) +
                          10 * (pu[xm1] + pu[xp1] + pd[xm1] + pd[xp1]) - 128 * c;
            dst[x - xa] = static_cast<int16_t>(std::abs(v));
        }
        else if (filter == Filter::Bandpass)
        {
            const int gx = (pu[xp1] + 2 * pc[xp1] + pd[xp1]) -
                           (pu[xm1] + 2 * pc[xm1] + pd[xm1]);
            const int gy = (pd[xm1] + 2 * pd[x] + pd[xp1]) -
                           (pu[xm1] + 2 * pu[x] + pu[xp1]);
            dst[x - xa] = static_cast<int16_t>((std::abs(gx) + std::abs(gy)) / 2);
        }
        else
        {
            const int c = pc[x];
            const int v = std::abs(2 * c - pc[xm1] - pc[xp1]) +
                          std::abs(2 * c - pu[x] - pd[x]) +
                          std::abs(2 * c - pu[xm1] - pd[xp1]) +
                          std::abs(2 * c - pu[xp1] - pd[xm1]);
            dst[x - xa] = static_cast<int16_t>(v);
        }
    };

#if defined(__AVX2__)
    auto vec16 = [&](int x) {
        const __m256i U0 = _mm256_cvtepu8_epi16(
            _mm_loadu_si128(reinterpret_cast<const __m128i*>(pu + x - 1)));
        const __m256i U1 = _mm256_cvtepu8_epi16(
            _mm_loadu_si128(reinterpret_cast<const __m128i*>(pu + x)));
        const __m256i U2 = _mm256_cvtepu8_epi16(
            _mm_loadu_si128(reinterpret_cast<const __m128i*>(pu + x + 1)));
        const __m256i C0 = _mm256_cvtepu8_epi16(
            _mm_loadu_si128(reinterpret_cast<const __m128i*>(pc + x - 1)));
        const __m256i C1 = _mm256_cvtepu8_epi16(
            _mm_loadu_si128(reinterpret_cast<const __m128i*>(pc + x)));
        const __m256i C2 = _mm256_cvtepu8_epi16(
            _mm_loadu_si128(reinterpret_cast<const __m128i*>(pc + x + 1)));
        const __m256i D0 = _mm256_cvtepu8_epi16(
            _mm_loadu_si128(reinterpret_cast<const __m128i*>(pd + x - 1)));
        const __m256i D1 = _mm256_cvtepu8_epi16(
            _mm_loadu_si128(reinterpret_cast<const __m128i*>(pd + x)));
        const __m256i D2 = _mm256_cvtepu8_epi16(
            _mm_loadu_si128(reinterpret_cast<const __m128i*>(pd + x + 1)));

        __m256i r;
        if (filter == Filter::Highpass)
        {
            const __m256i cross = _mm256_add_epi16(
                _mm256_add_epi16(U1, D1), _mm256_add_epi16(C0, C2));
            const __m256i diag = _mm256_add_epi16(
                _mm256_add_epi16(U0, U2), _mm256_add_epi16(D0, D2));
            r = _mm256_sub_epi16(
                _mm256_add_epi16(_mm256_mullo_epi16(_mm256_set1_epi16(22), cross),
                                 _mm256_mullo_epi16(_mm256_set1_epi16(10), diag)),
                _mm256_mullo_epi16(_mm256_set1_epi16(128), C1));
            r = _mm256_abs_epi16(r);
        }
        else if (filter == Filter::Bandpass)
        {
            const __m256i gx = _mm256_sub_epi16(
                _mm256_add_epi16(_mm256_add_epi16(U2, D2),
                                 _mm256_slli_epi16(C2, 1)),
                _mm256_add_epi16(_mm256_add_epi16(U0, D0),
                                 _mm256_slli_epi16(C0, 1)));
            const __m256i gy = _mm256_sub_epi16(
                _mm256_add_epi16(_mm256_add_epi16(D0, D2),
                                 _mm256_slli_epi16(D1, 1)),
                _mm256_add_epi16(_mm256_add_epi16(U0, U2),
                                 _mm256_slli_epi16(U1, 1)));
            r = _mm256_srli_epi16(
                _mm256_add_epi16(_mm256_abs_epi16(gx), _mm256_abs_epi16(gy)), 1);
        }
        else
        {
            const __m256i twoC = _mm256_slli_epi16(C1, 1);
            const __m256i t0 = _mm256_abs_epi16(
                _mm256_sub_epi16(twoC, _mm256_add_epi16(C0, C2)));
            const __m256i t1 = _mm256_abs_epi16(
                _mm256_sub_epi16(twoC, _mm256_add_epi16(U1, D1)));
            const __m256i t2 = _mm256_abs_epi16(
                _mm256_sub_epi16(twoC, _mm256_add_epi16(U0, D2)));
            const __m256i t3 = _mm256_abs_epi16(
                _mm256_sub_epi16(twoC, _mm256_add_epi16(U2, D0)));
            r = _mm256_add_epi16(_mm256_add_epi16(t0, t1),
                                 _mm256_add_epi16(t2, t3));
        }
        _mm256_storeu_si256(reinterpret_cast<__m256i*>(dst + (x - xa)), r);
    };
#endif

    int x = xa;
    if (x == 0 && x < xb)
    {
        scalar(0);
        ++x;
    }
#if defined(__AVX2__)
    const int last = std::min(xb - 1, W - 2);
    for (; x + 15 <= last; x += 16)
        vec16(x);
    if (x < xb)
    {
        // Finish with one overlapping block when it fits, so a segment only
        // pays a couple of scalar pixels at its ends.
        if (xb <= W - 1 && xb - 16 >= std::max(xa, 1) && xb - 16 <= x)
            vec16(xb - 16);
        else if (xb == W && W >= 18 && x < W - 1)
        {
            vec16(W - 17);
            scalar(W - 1);
        }
        else
            for (; x < xb; ++x)
                scalar(x);
    }
#else
    for (; x < xb; ++x)
        scalar(x);
#endif
}

void filterResponseRow(const uint8_t* pu, const uint8_t* pc, const uint8_t* pd,
                       Filter filter, int W, int16_t* dstRow)
{
    filterResponseSegment(pu, pc, pd, filter, W, 0, W, dstRow);
}

}  // namespace

void focusResponseInto(const cv::Mat& layer, Filter filter, cv::Mat& out,
                       int threads)
{
    if (layer.type() != CV_8U || layer.channels() != 1)
        throw std::invalid_argument("focusResponse: expected CV_8U single-channel");

    const int H = layer.rows;
    const int W = layer.cols;
    if (out.type() != CV_16S || out.channels() != 1 || out.rows != H ||
        out.cols != W || !out.isContinuous())
        out.create(H, W, CV_16S);
    if (H <= 0 || W <= 0)
        return;

    const int nthreads = threads > 0 ? threads : autoThreads(W * H);
#ifdef _OPENMP
    const bool inPar = omp_in_parallel() != 0;
#pragma omp parallel for schedule(static) num_threads(nthreads) if (!inPar)
#endif
    for (int y = 0; y < H; ++y)
        filterResponseRow(layer.ptr<uint8_t>(reflect101(y - 1, H)),
                          layer.ptr<uint8_t>(y),
                          layer.ptr<uint8_t>(reflect101(y + 1, H)), filter, W,
                          out.ptr<int16_t>(y));
}

cv::Mat focusResponse(const cv::Mat& layer, Filter filter)
{
    cv::Mat out;
    focusResponseInto(layer, filter, out, 0);
    return out;
}

namespace {

// Horizontal box sum of one row, BORDER_REFLECT_101, int32 accumulation.
// The interior uses shifted 8-lane loads; the borders use a sliding window
// over reflected indices.
void horizontalBoxRow(const int16_t* s, int32_t* d, int W, int hx)
{
    const int lo = std::min(hx, W);
    const int hi = W - 1 - hx;
    if (lo > 0)
    {
        int64_t sum = 0;
        for (int i = -hx; i <= hx; ++i)
            sum += s[reflect101(i, W)];
        for (int x = 0; x < lo; ++x)
        {
            d[x] = static_cast<int32_t>(sum);
            sum += s[reflect101(x + hx + 1, W)] - s[reflect101(x - hx, W)];
        }
    }
    int x = lo;
    if (hi >= lo)
    {
#if defined(__AVX2__)
        if (hx <= 15)
        {
            const int vend = hi - 7;
            for (; x <= vend; x += 8)
            {
                __m256i acc = _mm256_setzero_si256();
                for (int i = -hx; i <= hx; ++i)
                    acc = _mm256_add_epi32(
                        acc,
                        _mm256_cvtepi16_epi32(_mm_loadu_si128(
                            reinterpret_cast<const __m128i*>(s + x + i))));
                _mm256_storeu_si256(reinterpret_cast<__m256i*>(d + x), acc);
            }
        }
#endif
        if (x <= hi)
        {
            int32_t sum = 0;
            for (int i = -hx; i <= hx; ++i)
                sum += s[x + i];  // interior: no reflection needed
            for (; x <= hi; ++x)
            {
                d[x] = sum;
                sum += s[x + hx + 1] - s[x - hx];
            }
        }
    }
    if (hi + 1 < W)
    {
        const int xs = hi + 1;
        int64_t sum = 0;
        for (int i = -hx; i <= hx; ++i)
            sum += s[reflect101(xs + i, W)];
        for (int x2 = xs; x2 < W; ++x2)
        {
            d[x2] = static_cast<int32_t>(sum);
            sum += s[reflect101(x2 + hx + 1, W)] - s[reflect101(x2 - hx, W)];
        }
    }
}

// Horizontal box sum for x in [x0, x1) from a response segment that starts
// at index segBase (seg[i - segBase] = resp[i]).  BORDER_REFLECT_101.
void horizontalBoxSegment(const int16_t* seg, int segBase, int W, int hx,
                          int x0, int x1, int32_t* dst)
{
    int x = x0;
    const int leftEnd = std::min(x1, hx);
    if (x < leftEnd)
    {
        int64_t sum = 0;
        for (int i = -hx; i <= hx; ++i)
            sum += seg[reflect101(x + i, W) - segBase];
        for (; x < leftEnd; ++x)
        {
            dst[x - x0] = static_cast<int32_t>(sum);
            sum += seg[reflect101(x + hx + 1, W) - segBase] -
                   seg[reflect101(x - hx, W) - segBase];
        }
    }
    const int inEnd = std::min(x1, W - hx);
    if (x < inEnd)
    {
#if defined(__AVX2__)
        if (hx <= 7)
        {
            const int vend = inEnd - 8;
            for (; x <= vend; x += 8)
            {
                const int16_t* base = seg + (x - segBase);
                __m256i acc = _mm256_setzero_si256();
                for (int i = -hx; i <= hx; ++i)
                    acc = _mm256_add_epi32(
                        acc,
                        _mm256_cvtepi16_epi32(_mm_loadu_si128(
                            reinterpret_cast<const __m128i*>(base + i))));
                _mm256_storeu_si256(
                    reinterpret_cast<__m256i*>(dst + (x - x0)), acc);
            }
        }
#endif
        if (x < inEnd)
        {
            const int16_t* base = seg + (x - segBase);
            int32_t sum = 0;
            for (int i = -hx; i <= hx; ++i)
                sum += base[i];
            for (; x < inEnd; ++x)
            {
                dst[x - x0] = sum;
                sum += seg[(x + hx + 1) - segBase] -
                       seg[(x - hx) - segBase];
            }
        }
    }
    if (x < x1)
    {
        int64_t sum = 0;
        for (int i = -hx; i <= hx; ++i)
            sum += seg[reflect101(x + i, W) - segBase];
        for (; x < x1; ++x)
        {
            dst[x - x0] = static_cast<int32_t>(sum);
            sum += seg[reflect101(x + hx + 1, W) - segBase] -
                   seg[reflect101(x - hx, W) - segBase];
        }
    }
}

void horizontalBoxSum(const cv::Mat& src, cv::Mat& dst, int hx, int nthreads)
{
    const int H = src.rows;
    const int W = src.cols;
    dst.create(H, W, CV_32S);
#ifdef _OPENMP
#pragma omp parallel for schedule(static) num_threads(nthreads)
#endif
    for (int y = 0; y < H; ++y)
        horizontalBoxRow(src.ptr<int16_t>(y), dst.ptr<int32_t>(y), W, hx);
}

int columnBlocks(int W, int nthreads)
{
#ifdef _OPENMP
    return std::max(1, std::min(nthreads, W));
#else
    (void)W;
    (void)nthreads;
    return 1;
#endif
}

// One column block of the vertical box sum plus HALCON's (sum + area/2) /
// area rounding.  Requires |sum| < 2^24 (area <= 255) for the float division
// to be exact.
void verticalBoxBlock(const cv::Mat& tmp, cv::Mat& out,
                      const std::vector<int>& yadd,
                      const std::vector<int>& ysub, int hy, int area, int half,
                      int x0, int x1)
{
    const int H = tmp.rows;
    std::vector<int32_t> acc(x1 - x0, 0);
    for (int i = -hy; i <= hy; ++i)
    {
        const int32_t* r = tmp.ptr<int32_t>(reflect101(i, H));
        for (int x = x0; x < x1; ++x)
            acc[x - x0] += r[x];
    }
#if defined(__AVX2__)
    const __m256i halfv = _mm256_set1_epi32(half);
    const __m256 farea = _mm256_set1_ps(static_cast<float>(area));
#endif
    for (int y = 0; y < H; ++y)
    {
        const int32_t* a = acc.data();
        int16_t* dst = out.ptr<int16_t>(y);
        int x = x0;
#if defined(__AVX2__)
        for (; x + 15 < x1; x += 16)
        {
            const __m256i n0 = _mm256_add_epi32(
                _mm256_loadu_si256(
                    reinterpret_cast<const __m256i*>(a + (x - x0))),
                halfv);
            const __m256i n1 = _mm256_add_epi32(
                _mm256_loadu_si256(
                    reinterpret_cast<const __m256i*>(a + (x - x0) + 8)),
                halfv);
            const __m256i q0 = _mm256_cvttps_epi32(
                _mm256_div_ps(_mm256_cvtepi32_ps(n0), farea));
            const __m256i q1 = _mm256_cvttps_epi32(
                _mm256_div_ps(_mm256_cvtepi32_ps(n1), farea));
            __m256i p = _mm256_packs_epi32(q0, q1);
            p = _mm256_permute4x64_epi64(p, 0xD8);
            _mm256_storeu_si256(reinterpret_cast<__m256i*>(dst + x), p);
        }
#endif
        for (; x < x1; ++x)
            dst[x] = static_cast<int16_t>((a[x - x0] + half) / area);
        if (y + 1 < H)
        {
            const int32_t* ra = tmp.ptr<int32_t>(yadd[y]);
            const int32_t* rs = tmp.ptr<int32_t>(ysub[y]);
            for (int x2 = x0; x2 < x1; ++x2)
                acc[x2 - x0] += ra[x2] - rs[x2];
        }
    }
}

// Vertical box sum + rounding.  The rolling row sum forces one pass over y,
// so parallelism is over column blocks.
void verticalBoxRound(const cv::Mat& tmp, cv::Mat& out, int hy, int area,
                      int half, int nthreads)
{
    const int H = tmp.rows;
    const int W = tmp.cols;
    out.create(H, W, CV_16S);
    std::vector<int> yadd(H), ysub(H);
    for (int y = 0; y < H; ++y)
    {
        yadd[y] = reflect101(y + hy + 1, H);
        ysub[y] = reflect101(y - hy, H);
    }
    const int nblocks = columnBlocks(W, nthreads);
    const int block = (W + nblocks - 1) / nblocks;
#ifdef _OPENMP
#pragma omp parallel for schedule(static) num_threads(nthreads)
#endif
    for (int b = 0; b < nblocks; ++b)
    {
        const int x0 = b * block;
        const int x1 = std::min(W, x0 + block);
        if (x0 < x1)
            verticalBoxBlock(tmp, out, yadd, ysub, hy, area, half, x0, x1);
    }
}

// Store (sum + half) / area as int16.  Exact for area <= 255: the numerator
// is below 2^24, so int32 -> float is exact and the true quotient is at least
// 1/area away from any integer.
inline void storeRoundedRow(const int32_t* acc, int16_t* dst, int W, int area,
                            int half)
{
    int x = 0;
#if defined(__AVX2__)
    if (area <= 255)
    {
        const __m256i halfv = _mm256_set1_epi32(half);
        const __m256 farea = _mm256_set1_ps(static_cast<float>(area));
        for (; x + 15 < W; x += 16)
        {
            const __m256i n0 = _mm256_add_epi32(
                _mm256_loadu_si256(reinterpret_cast<const __m256i*>(acc + x)),
                halfv);
            const __m256i n1 = _mm256_add_epi32(
                _mm256_loadu_si256(
                    reinterpret_cast<const __m256i*>(acc + x + 8)),
                halfv);
            const __m256i q0 = _mm256_cvttps_epi32(
                _mm256_div_ps(_mm256_cvtepi32_ps(n0), farea));
            const __m256i q1 = _mm256_cvttps_epi32(
                _mm256_div_ps(_mm256_cvtepi32_ps(n1), farea));
            __m256i p = _mm256_packs_epi32(q0, q1);
            p = _mm256_permute4x64_epi64(p, 0xD8);
            _mm256_storeu_si256(reinterpret_cast<__m256i*>(dst + x), p);
        }
    }
    else
    {
        // area <= 65535: sum + area/2 stays in int32 (<= INT32_MAX) and is
        // exact in double, so the division/truncation matches integer math.
        const __m128i halfv = _mm_set1_epi32(half);
        const __m256d darea = _mm256_set1_pd(static_cast<double>(area));
        for (; x + 3 < W; x += 4)
        {
            const __m128i n0 = _mm_add_epi32(
                _mm_loadu_si128(reinterpret_cast<const __m128i*>(acc + x)),
                halfv);
            const __m256d q = _mm256_div_pd(_mm256_cvtepi32_pd(n0), darea);
            const __m128i qi = _mm256_cvttpd_epi32(q);
            _mm_storel_epi64(reinterpret_cast<__m128i*>(dst + x),
                             _mm_packs_epi32(qi, qi));
        }
    }
#endif
    for (; x < W; ++x)
        dst[x] = static_cast<int16_t>((acc[x] + half) / area);
}

// Sum nrows horizontal-box rows starting at firstRow, round, store as int16.
// The rows live in the strip buffer, so these reads hit cache.
inline void verticalSumRowsToInt16(const int32_t* base, size_t step,
                                   int firstRow, int nrows, int W, int area,
                                   int half, std::vector<int32_t>& acc,
                                   int16_t* dst)
{
    int x = 0;
#if defined(__AVX2__)
    for (; x + 7 < W; x += 8)
    {
        const int32_t* p = base + static_cast<size_t>(firstRow) * step + x;
        __m256i a0 = _mm256_loadu_si256(reinterpret_cast<const __m256i*>(p));
        __m256i a1 = _mm256_setzero_si256();
        int j = 1;
        for (; j + 1 < nrows; j += 2)
        {
            a0 = _mm256_add_epi32(
                a0, _mm256_loadu_si256(reinterpret_cast<const __m256i*>(
                        p + static_cast<size_t>(j) * step)));
            a1 = _mm256_add_epi32(
                a1, _mm256_loadu_si256(reinterpret_cast<const __m256i*>(
                        p + static_cast<size_t>(j + 1) * step)));
        }
        if (j < nrows)
            a0 = _mm256_add_epi32(
                a0, _mm256_loadu_si256(reinterpret_cast<const __m256i*>(
                        p + static_cast<size_t>(j) * step)));
        a0 = _mm256_add_epi32(a0, a1);
        _mm256_storeu_si256(reinterpret_cast<__m256i*>(acc.data() + x), a0);
    }
#endif
    for (; x < W; ++x)
    {
        const int32_t* p = base + static_cast<size_t>(firstRow) * step + x;
        int32_t a = *p;
        for (int j = 1; j < nrows; ++j)
            a += p[static_cast<size_t>(j) * step];
        acc[x] = a;
    }
    storeRoundedRow(acc.data(), dst, W, area, half);
}

// Wide-mask fallback: int64 accumulation, exact at any mask size.
void verticalBoxRound64(const cv::Mat& tmp, cv::Mat& out, int hy, int64_t area,
                        int64_t half, int nthreads)
{
    const int H = tmp.rows;
    const int W = tmp.cols;
    out.create(H, W, CV_16S);
    std::vector<int> yadd(H), ysub(H);
    for (int y = 0; y < H; ++y)
    {
        yadd[y] = reflect101(y + hy + 1, H);
        ysub[y] = reflect101(y - hy, H);
    }
    const int nblocks = std::max(1, std::min(nthreads, W));
    const int block = (W + nblocks - 1) / nblocks;
#ifdef _OPENMP
#pragma omp parallel for schedule(static) num_threads(nblocks)
#endif
    for (int b = 0; b < nblocks; ++b)
    {
        const int x0 = b * block;
        const int x1 = std::min(W, x0 + block);
        if (x0 >= x1)
            continue;
        std::vector<int64_t> acc(x1 - x0, 0);
        for (int i = -hy; i <= hy; ++i)
        {
            const int32_t* r = tmp.ptr<int32_t>(reflect101(i, H));
            for (int x = x0; x < x1; ++x)
                acc[x - x0] += r[x];
        }
        for (int y = 0; y < H; ++y)
        {
            int16_t* dst = out.ptr<int16_t>(y);
            for (int x = x0; x < x1; ++x)
                dst[x] = static_cast<int16_t>((acc[x - x0] + half) / area);
            if (y + 1 < H)
            {
                const int32_t* ra = tmp.ptr<int32_t>(yadd[y]);
                const int32_t* rs = tmp.ptr<int32_t>(ysub[y]);
                for (int x2 = x0; x2 < x1; ++x2)
                    acc[x2 - x0] += ra[x2] - rs[x2];
            }
        }
    }
}

}  // namespace

namespace {

// tmp/out are caller-owned scratch buffers so a focus stack can reuse them:
// freshly committed 1.2 MB int32 planes cost more in page faults than the
// filtering itself, and freeing them returns the pages to the OS.
void meanFilterInt16Impl(const cv::Mat& src, int maskWidth, int maskHeight,
                         cv::Mat& out, cv::Mat& tmp, int nthreads)
{
    if (src.type() != CV_16S || src.channels() != 1)
        throw std::invalid_argument("meanFilterInt16: expected CV_16S single-channel");
    if (maskWidth <= 0 || maskHeight <= 0)
    {
        out = src.clone();
        return;
    }
    if ((maskWidth & 1) == 0)
        ++maskWidth;
    if ((maskHeight & 1) == 0)
        ++maskHeight;

    const int H = src.rows;
    const int W = src.cols;
    if (H <= 0 || W <= 0)
    {
        out = src.clone();
        return;
    }
    if (maskWidth == 1 && maskHeight == 1)
    {
        out = src.clone();
        return;
    }
    if (maskWidth > 4095 || maskHeight > 4095)
    {
        // Absurdly wide masks: fall back to OpenCV (scalar but always safe).
        cv::boxFilter(src, out, -1, cv::Size(maskWidth, maskHeight),
                      cv::Point(-1, -1), true, cv::BORDER_REFLECT_101);
        return;
    }

    const int hx = maskWidth / 2;
    const int hy = maskHeight / 2;
    const int64_t area = static_cast<int64_t>(maskWidth) * maskHeight;
    const int64_t half = area / 2;

    // Keep one team size for the whole call: the OpenMP runtime recreates its
    // worker team whenever num_threads changes, which dominated the runtime
    // here when the filter/mean/argmax stages asked for different sizes.
    if (nthreads <= 0)
        nthreads = autoThreads(H * W);

    horizontalBoxSum(src, tmp, hx, nthreads);
    if (area <= 255)
    {
        // (sum + area/2) is < 2^24 for area <= 255, so the int32 -> float
        // conversion is exact and IEEE division rounds correctly; the true
        // quotient is at least 1/area away from any integer, so truncation
        // is exact for every input value.
        verticalBoxRound(tmp, out, hy, static_cast<int>(area),
                         static_cast<int>(half), nthreads);
    }
    else
    {
        verticalBoxRound64(tmp, out, hy, area, half, nthreads);
    }
}

}  // namespace

cv::Mat meanFilterInt16(const cv::Mat& src, int maskWidth, int maskHeight)
{
    cv::Mat out, tmp;
    meanFilterInt16Impl(src, maskWidth, maskHeight, out, tmp, 0);
    return out;
}

cv::Mat selectGrayvaluesFromChannels(const std::vector<cv::Mat>& channels,
                                     const cv::Mat& index, int threads)
{
    if (channels.empty())
        throw std::invalid_argument(
            "selectGrayvaluesFromChannels: empty channel list");
    const cv::Size sz = channels[0].size();
    for (const auto& c : channels)
    {
        if (c.type() != CV_8U || c.channels() != 1 || c.size() != sz)
            throw std::invalid_argument(
                "selectGrayvaluesFromChannels: channels must be CV_8U, "
                "single-channel and of equal size");
        if (!c.isContinuous())
            throw std::invalid_argument(
                "selectGrayvaluesFromChannels: channels must be continuous");
    }
    if (index.type() != CV_8U || index.channels() != 1 || index.size() != sz)
        throw std::invalid_argument(
            "selectGrayvaluesFromChannels: index must be CV_8U, "
            "single-channel, same size as the channels");
    if (!index.isContinuous())
        return selectGrayvaluesFromChannels(channels, index.clone(), threads);

    const int H = sz.height;
    const int W = sz.width;
    cv::Mat out(H, W, CV_8U);
    if (H <= 0 || W <= 0)
        return out;

    const int nch = static_cast<int>(channels.size());
    const int nthreads = threads > 0 ? threads : autoThreads(W * H);

    // 256-entry table of channel base pointers.  HALCON clamps indexes >= the
    // channel count to the last channel; folding the clamp into the table
    // removes the per-pixel comparison from the gather.
    const uint8_t* lut[256];
    for (int k = 0; k < 256; ++k)
        lut[k] = channels[std::min(k, nch - 1)].ptr<uint8_t>(0);

    const uint8_t* idx = index.ptr<uint8_t>(0);
#ifdef _OPENMP
#pragma omp parallel for schedule(static) num_threads(nthreads)
#endif
    for (int y = 0; y < H; ++y)
    {
        const uint8_t* irow = idx + static_cast<size_t>(y) * W;
        uint8_t* orow = out.ptr<uint8_t>(y);
        const size_t rowoff = static_cast<size_t>(y) * W;
        int x = 0;
        while (x < W)
        {
            const int k = irow[x];
            int x2 = x + 1;
            // Depth maps are region coherent: walk constant runs 8 bytes at a
            // time and memcpy them instead of one gather per pixel.
            if (x2 + 8 <= W)
            {
                const uint64_t kv =
                    0x0101010101010101ULL * static_cast<uint64_t>(k);
                while (x2 + 8 <= W)
                {
                    uint64_t v;
                    std::memcpy(&v, irow + x2, sizeof(v));
                    if (v != kv)
                        break;
                    x2 += 8;
                }
            }
            while (x2 < W && irow[x2] == k)
                ++x2;
            const uint8_t* src = lut[k] + rowoff;
            const int len = x2 - x;
            if (len >= 32)
                std::memcpy(orow + x, src + x, static_cast<size_t>(len));
            else if (len >= 4)
                for (int i = x; i < x2; ++i)
                    orow[i] = src[i];
            else
            {
                // Sparse index (random data): gather a batch without paying
                // the run bookkeeping on every pixel.
                const int end = std::min(x + 32, W);
                for (int i = x; i < end; ++i)
                    orow[i] = lut[irow[i]][rowoff + i];
                x = end;
                continue;
            }
            x = x2;
        }
    }
    return out;
}

namespace {

// Immersion watershed on a byte terrain, 4-neighborhood, border ring
// excluded (HALCON behaviour).  Labels 0 are watershed lines.
//
// The flood only ever processes interior pixels, so p-1 / p+1 / p+W / p-W
// are always inside the buffer and a wrap onto the border ring lands on an
// EXCLUDED pixel, which is never a candidate.  That removes every %W and
// bounds check from the hot loop.
cv::Mat watershedLabels(const cv::Mat& terrain, std::vector<uint64_t>& zeros)
{
    const int H = terrain.rows;
    const int W = terrain.cols;
    const int N = W * H;
    cv::Mat labels(H, W, CV_32S);
    int* lab = labels.ptr<int>();
    const uint8_t* terr = terrain.ptr<uint8_t>(0);
    const int WSHED = -1;
    const int CAND = -2;
    const int EXCLUDED = -3;

    // Every interior pixel starts "unvisited" (-1); the ring below overwrites
    // the border.  One pass instead of a zero-fill plus a conditional pass.
    for (int p = 0; p < N; ++p)
        lab[p] = -1;

    for (int x = 0; x < W; ++x)
    {
        lab[x] = EXCLUDED;
        lab[(H - 1) * W + x] = EXCLUDED;
        zeros.push_back((static_cast<uint64_t>(static_cast<uint32_t>(x)) << 32) |
                        static_cast<uint32_t>(x));
        const int p2 = (H - 1) * W + x;
        zeros.push_back((static_cast<uint64_t>(static_cast<uint32_t>(p2)) << 32) |
                        static_cast<uint32_t>(x));
    }
    for (int y = 0; y < H; ++y)
    {
        const int p0 = y * W;
        lab[p0] = EXCLUDED;
        zeros.push_back((static_cast<uint64_t>(static_cast<uint32_t>(p0)) << 32) |
                        0u);
        const int p1 = p0 + W - 1;
        lab[p1] = EXCLUDED;
        zeros.push_back((static_cast<uint64_t>(static_cast<uint32_t>(p1)) << 32) |
                        static_cast<uint32_t>(W - 1));
    }
    // Counting-sort the interior pixels by terrain level.  off[h] is the
    // exclusive prefix (bucket start), off[256] the total.
    std::vector<int> off(257, 0);
    for (int y = 1; y + 1 < H; ++y)
    {
        const int base = y * W;
        for (int x = 1; x + 1 < W; ++x)
            ++off[terr[base + x]];
    }
    int total = 0;
    for (int h = 0; h < 256; ++h)
    {
        const int c = off[h];
        off[h] = total;
        total += c;
    }
    off[256] = total;
    std::vector<int> buck(static_cast<size_t>(total));
    std::vector<int> cursor(off.begin(), off.begin() + 256);
    for (int y = 1; y + 1 < H; ++y)
    {
        const int base = y * W;
        for (int x = 1; x + 1 < W; ++x)
            buck[cursor[terr[base + x]]++] = base + x;
    }

    std::vector<int> queue;
    queue.reserve(N);
    auto addZero = [&](int p) {
        zeros.push_back((static_cast<uint64_t>(static_cast<uint32_t>(p)) << 32) |
                        static_cast<uint32_t>(p % W));
    };
    int nextLabel = 1;

    for (int h = 0; h < 256; ++h)
    {
        const int b0 = off[h];
        const int b1 = off[h + 1];
        if (b0 == b1)
            continue;
        queue.clear();

        // Mark candidates; seed those touching an existing basin.
        for (int i = b0; i < b1; ++i)
        {
            const int p = buck[i];
            lab[p] = CAND;
            const int qs[4] = {p + 1, p + W, p - 1, p - W};
            int found = 0;
            bool conflict = false;
            for (int k = 0; k < 4; ++k)
            {
                const int lq = lab[qs[k]];
                if (lq > 0)
                {
                    if (found == 0)
                        found = lq;
                    else if (found != lq)
                        conflict = true;
                }
            }
            if (conflict)
            {
                lab[p] = WSHED;
                addZero(p);
            }
            else if (found != 0)
            {
                lab[p] = found;
                queue.push_back(p);
            }
        }

        // Flood this level; equal-distance fronts meet on watershed lines.
        for (size_t qi = 0; qi < queue.size(); ++qi)
        {
            const int p = queue[qi];
            const int lp = lab[p];
            if (lp <= 0)
                continue;
            const int qs[4] = {p + 1, p + W, p - 1, p - W};
            bool isWatershed = false;
            for (int k = 0; k < 4; ++k)
            {
                const int q = qs[k];
                if (terr[q] != h)
                    continue;
                if (lab[q] == CAND)
                {
                    lab[q] = lp;
                    queue.push_back(q);
                }
                else if (lab[q] > 0 && lab[q] != lp)
                {
                    isWatershed = true;
                }
            }
            if (isWatershed)
            {
                lab[p] = WSHED;
                addZero(p);
            }
        }

        // Leftover candidates are regional minima: one label per plateau.
        for (int i = b0; i < b1; ++i)
        {
            const int p = buck[i];
            if (lab[p] != CAND)
                continue;
            const int nl = nextLabel++;
            queue.clear();
            lab[p] = nl;
            queue.push_back(p);
            for (size_t qi = 0; qi < queue.size(); ++qi)
            {
                const int u = queue[qi];
                const int qs[4] = {u + 1, u + W, u - 1, u - W};
                for (int k = 0; k < 4; ++k)
                {
                    const int q = qs[k];
                    if (terr[q] != h || lab[q] != CAND)
                        continue;
                    lab[q] = nl;
                    queue.push_back(q);
                }
            }
        }
    }

    for (int p = 0; p < N; ++p)
        if (lab[p] < 0)
            lab[p] = 0;
    return labels;
}

// IPI4ExpandWatersheds, reproduced exactly but driven by the zero pixels
// instead of full-image sweeps.
//
// HALCON sweeps the image in raster order; every positive pixel claims its
// still-zero 4-neighbors, marking them negative so they cannot claim again
// within the same sweep, then takes abs() at the end.  A given zero is
// therefore claimed by the smallest-index neighbor that was positive at the
// start of the sweep.  Looking at zeros directly gives the identical result
// in O(#zeros) per sweep instead of O(W*H).
void expandWatersheds(cv::Mat& labels, std::vector<uint64_t>& zeros, int W,
                      int H)
{
    int* lab = labels.ptr<int>();
    const int N = W * H;
    std::vector<uint64_t> remaining;
    remaining.swap(zeros);
    std::vector<uint64_t> next;
    next.reserve(remaining.size());
    while (!remaining.empty())
    {
        next.clear();
        size_t claimed = 0;
        for (size_t i = 0; i < remaining.size(); ++i)
        {
            const uint64_t e = remaining[i];
            const int p = static_cast<int>(e >> 32);
            const int x = static_cast<int>(e & 0xFFFFFFFFu);
            // Skip duplicates (the ring corners are pushed twice) and pixels
            // that were claimed in an earlier sweep.
            if (lab[p] != 0)
                continue;
            int v = 0;
            // Neighbor indexes in raster order: up < left < right < down.
            if (p >= W)
            {
                const int l = lab[p - W];
                if (l > 0)
                    v = l;
            }
            if (v == 0 && x > 0)
            {
                const int l = lab[p - 1];
                if (l > 0)
                    v = l;
            }
            if (v == 0 && x + 1 < W)
            {
                const int l = lab[p + 1];
                if (l > 0)
                    v = l;
            }
            if (v == 0 && p + W < N)
            {
                const int l = lab[p + W];
                if (l > 0)
                    v = l;
            }
            if (v != 0)
            {
                lab[p] = -v;  // negative until the sweep ends
                ++claimed;
            }
            next.push_back(e);
        }
        if (claimed == 0)
            break;
        for (size_t i = 0; i < next.size(); ++i)
        {
            const int p = static_cast<int>(next[i] >> 32);
            if (lab[p] < 0)
                lab[p] = -lab[p];
        }
        remaining.swap(next);
    }
}

}  // namespace

void applyNextMaximum(Result& result)
{
    const int H = result.depth.rows;
    const int W = result.depth.cols;
    const bool isFloat = result.depth.type() == CV_32F;

    cv::Mat terrain;
    cv::bitwise_not(result.confidence, terrain);  // 255 - confidence

    std::vector<uint64_t> zeros;
    zeros.reserve(static_cast<size_t>(2) * (W + H));
    cv::Mat labels = watershedLabels(terrain, zeros);
    expandWatersheds(labels, zeros, W, H);

    int* lab = labels.ptr<int>();
    const int N = W * H;
    int maxLabel = 0;
    for (int p = 0; p < N; ++p)
        maxLabel = std::max(maxLabel, lab[p]);
    std::vector<uint8_t> cmax(maxLabel + 1, 0);
    std::vector<uint8_t> dbest(maxLabel + 1, 0);

    for (int y = 0; y < H; ++y)
    {
        const int* l = labels.ptr<int>(y);
        const uint8_t* c = result.confidence.ptr<uint8_t>(y);
        const uint8_t* d8 = isFloat ? nullptr : result.depth.ptr<uint8_t>(y);
        const float* df = isFloat ? result.depth.ptr<float>(y) : nullptr;
        for (int x = 0; x < W; ++x)
        {
            const int lb = l[x];
            if (lb <= 0)
                continue;
            const uint8_t cv = c[x];
            if (cv > cmax[lb])
            {
                cmax[lb] = cv;
                dbest[lb] = isFloat
                                ? static_cast<uint8_t>(std::min(
                                      static_cast<int>(df[x] + 0.5f), 255))
                                : d8[x];
            }
        }
    }

    for (int y = 0; y < H; ++y)
    {
        const int* l = labels.ptr<int>(y);
        uint8_t* c = result.confidence.ptr<uint8_t>(y);
        uint8_t* d8 = isFloat ? nullptr : result.depth.ptr<uint8_t>(y);
        float* df = isFloat ? result.depth.ptr<float>(y) : nullptr;
        for (int x = 0; x < W; ++x)
        {
            const int lb = l[x];
            if (lb <= 0)
                continue;
            c[x] = cmax[lb];
            if (isFloat)
                df[x] = static_cast<float>(dbest[lb]);
            else
                d8[x] = dbest[lb];
        }
    }
}

Result depthFromFocus(const std::vector<cv::Mat>& layers, const Options& opt)
{
    if (layers.empty())
        throw std::invalid_argument("depthFromFocus: empty focus stack");
    if (opt.interpolation && opt.selection == Selection::NextMaximum)
        throw std::invalid_argument(
            "depthFromFocus: 'interpolation' cannot be combined with "
            "'next_maximum' (HALCON error 1302)");
    const cv::Size sz = layers[0].size();
    for (const auto& m : layers)
    {
        if (m.type() != CV_8U || m.channels() != 1 || m.size() != sz)
            throw std::invalid_argument(
                "depthFromFocus: layers must be CV_8U, single-channel, same size");
    }

    const int N = static_cast<int>(layers.size());
    const int H = sz.height;
    const int W = sz.width;
    const int shift = filterShift(opt.filter);
    const bool useMask = opt.maskWidth > 0 && opt.maskHeight > 0;

    Result result;
    result.depth = cv::Mat(H, W, opt.interpolation ? CV_32F : CV_8U);
    result.confidence = cv::Mat(H, W, CV_8U);
    int threads = opt.threads > 0 ? opt.threads : autoThreads(W * H);

    // Streaming path: keep only the running maximum (and its layer index).
    // Each layer is filtered, optionally smoothed, and folded into the
    // maximum right away, so memory stays O(WH) instead of O(N*WH).
    if (!opt.interpolation)
    {
        cv::Mat& best = scratchPlane(0, H, W, CV_16S);
        cv::Mat& bestK = scratchPlane(1, H, W, CV_16S);
        if (!useMask)
        {
            // Rows are private to a thread, so the whole stack is processed
            // inside a single parallel-for with no barriers: for one output
            // row the thread walks all layers, keeps the running max in
            // registers/cache, and writes depth/confidence immediately.
#ifdef _OPENMP
#pragma omp parallel num_threads(threads)
#endif
            {
                std::vector<int16_t> rowBuf(W);
#ifdef _OPENMP
#pragma omp for schedule(static)
#endif
                for (int y = 0; y < H; ++y)
                {
                    const int ym = reflect101(y - 1, H);
                    const int yp = reflect101(y + 1, H);
                    int16_t* b = best.ptr<int16_t>(y);
                    int16_t* bk = bestK.ptr<int16_t>(y);
                    for (int k = 0; k < N; ++k)
                    {
                        const cv::Mat& layer = layers[k];
                        filterResponseRow(layer.ptr<uint8_t>(ym),
                                          layer.ptr<uint8_t>(y),
                                          layer.ptr<uint8_t>(yp), opt.filter, W,
                                          rowBuf.data());
                        updateBestRow(rowBuf.data(), b, bk, W, k);
                    }
                    uint8_t* drow = result.depth.ptr<uint8_t>(y);
                    uint8_t* crow = result.confidence.ptr<uint8_t>(y);
                    for (int x = 0; x < W; ++x)
                    {
                        int conf = b[x] >> shift;
                        if (conf > 255)
                            conf = 255;
                        crow[x] = static_cast<uint8_t>(conf);
                        drow[x] = static_cast<uint8_t>(bk[x]);
                    }
                }
            }
        }
        else
        {
            const int maskW =
                (opt.maskWidth & 1) ? opt.maskWidth : opt.maskWidth + 1;
            const int maskH =
                (opt.maskHeight & 1) ? opt.maskHeight : opt.maskHeight + 1;
            const int hx = maskW / 2;
            const int hy = maskH / 2;
            const int64_t area = static_cast<int64_t>(maskW) * maskH;
            const int64_t half = area / 2;
            int convThreads = threads;
            if (area <= 65535 && maskW <= 4095 && maskH <= 4095 &&
                static_cast<int64_t>(2 * hy + 1) * W * 4 <= (256 << 20))
            {
                // Column-block streaming: each thread owns a range of output
                // columns and walks every row and layer itself, so there are
                // no barriers and no full-frame intermediates.  The vertical
                // mean is a rolling sum over a per-thread ring of horizontal
                // box rows: O(1) per pixel regardless of the mask height.
                const int ringN = 2 * hy + 1;
                const int nblocks =
                    std::max(1, std::min(threads, std::max(1, W / 64)));
                std::vector<int> bx(nblocks + 1);
                for (int b = 0; b <= nblocks; ++b)
                    bx[b] = static_cast<int>(static_cast<int64_t>(W) * b /
                                             nblocks);
                convThreads = nblocks;
#ifdef _OPENMP
#pragma omp parallel for schedule(static) num_threads(nblocks)
#endif
                for (int b = 0; b < nblocks; ++b)
                {
                    const int x0 = bx[b];
                    const int x1 = bx[b + 1];
                    if (x0 >= x1)
                        continue;
                    const int bw = x1 - x0;
                    const int xa = std::max(0, x0 - hx - 1);
                    const int xb = std::min(W, x1 + hx + 1);
                    std::vector<int16_t> resp(xb - xa);
                    std::vector<int32_t> ring(static_cast<size_t>(ringN) * bw,
                                              0);
                    std::vector<int32_t> acc(bw, 0);
                    std::vector<int32_t> newH(bw);
                    std::vector<int16_t> outRow(bw);

                    for (int k = 0; k < N; ++k)
                    {
                        const cv::Mat& layer = layers[k];
                        for (int r = 0; r < H; ++r)
                        {
                            filterResponseSegment(
                                layer.ptr<uint8_t>(reflect101(r - 1, H)),
                                layer.ptr<uint8_t>(r),
                                layer.ptr<uint8_t>(reflect101(r + 1, H)),
                                opt.filter, W, xa, xb, resp.data());
                            horizontalBoxSegment(resp.data(), xa, W, hx, x0,
                                                 x1, newH.data());
                            int32_t* slot =
                                ring.data() +
                                static_cast<size_t>(r % ringN) * bw;
                            const int y = r - hy;
                            if (y < 0)
                            {
                                std::memcpy(slot, newH.data(),
                                            sizeof(int32_t) * bw);
                                continue;
                            }
                            if (y == 0)
                            {
                                std::memcpy(slot, newH.data(),
                                            sizeof(int32_t) * bw);
                                std::fill(acc.begin(), acc.end(), 0);
                                for (int i = -hy; i <= hy; ++i)
                                {
                                    const int rr = reflect101(i, H);
                                    const int32_t* rp =
                                        ring.data() +
                                        static_cast<size_t>(rr % ringN) * bw;
                                    for (int j = 0; j < bw; ++j)
                                        acc[j] += rp[j];
                                }
                            }
                            else
                            {
                                const int sIdx = reflect101(y - hy - 1, H);
                                const int32_t* rp =
                                    ring.data() +
                                    static_cast<size_t>(sIdx % ringN) * bw;
                                for (int j = 0; j < bw; ++j)
                                    acc[j] += newH[j] - rp[j];
                                std::memcpy(slot, newH.data(),
                                            sizeof(int32_t) * bw);
                            }
                            storeRoundedRow(acc.data(), outRow.data(), bw,
                                            static_cast<int>(area),
                                            static_cast<int>(half));
                            updateBestRow(outRow.data(),
                                          best.ptr<int16_t>(y) + x0,
                                          bestK.ptr<int16_t>(y) + x0, bw, k);
                        }
                        // Rows whose window reaches past the bottom edge.
                        const int yStart = std::max(H - hy, 0);
                        for (int y = yStart; y < H; ++y)
                        {
                            if (y == yStart)
                            {
                                std::fill(acc.begin(), acc.end(), 0);
                                for (int i = -hy; i <= hy; ++i)
                                {
                                    const int rr = reflect101(y + i, H);
                                    const int32_t* rp =
                                        ring.data() +
                                        static_cast<size_t>(rr % ringN) * bw;
                                    for (int j = 0; j < bw; ++j)
                                        acc[j] += rp[j];
                                }
                            }
                            else
                            {
                                const int addIdx = reflect101(y + hy, H);
                                const int subIdx = reflect101(y - hy - 1, H);
                                const int32_t* ap =
                                    ring.data() +
                                    static_cast<size_t>(addIdx % ringN) * bw;
                                const int32_t* sp =
                                    ring.data() +
                                    static_cast<size_t>(subIdx % ringN) * bw;
                                for (int j = 0; j < bw; ++j)
                                    acc[j] += ap[j] - sp[j];
                            }
                            storeRoundedRow(acc.data(), outRow.data(), bw,
                                            static_cast<int>(area),
                                            static_cast<int>(half));
                            updateBestRow(outRow.data(),
                                          best.ptr<int16_t>(y) + x0,
                                          bestK.ptr<int16_t>(y) + x0, bw, k);
                        }
                    }
                }
            }
            else
            {
                // Rare: absurdly wide mask; use the generic path.
                cv::Mat& resp = scratchPlane(2, H, W, CV_16S);
                cv::Mat& smoothed = scratchPlane(4, H, W, CV_16S);
                cv::Mat& meanTmp = scratchPlane(3, H, W, CV_32S);
                for (int k = 0; k < N; ++k)
                {
                    focusResponseInto(layers[k], opt.filter, resp, threads);
                    meanFilterInt16Impl(resp, maskW, maskH, smoothed, meanTmp,
                                        threads);
#ifdef _OPENMP
#pragma omp parallel for schedule(static) num_threads(threads)
#endif
                    for (int y = 0; y < H; ++y)
                        updateBestRow(smoothed.ptr<int16_t>(y),
                                      best.ptr<int16_t>(y),
                                      bestK.ptr<int16_t>(y), W, k);
                }
            }

#ifdef _OPENMP
#pragma omp parallel for schedule(static) num_threads(convThreads)
#endif
            for (int y = 0; y < H; ++y)
            {
                const int16_t* b = best.ptr<int16_t>(y);
                const int16_t* bk = bestK.ptr<int16_t>(y);
                uint8_t* drow = result.depth.ptr<uint8_t>(y);
                uint8_t* crow = result.confidence.ptr<uint8_t>(y);
                for (int x = 0; x < W; ++x)
                {
                    int conf = b[x] >> shift;
                    if (conf > 255)
                        conf = 255;
                    crow[x] = static_cast<uint8_t>(conf);
                    drow[x] = static_cast<uint8_t>(bk[x]);
                }
            }
        }

        if (opt.selection == Selection::NextMaximum)
            applyNextMaximum(result);
        trimScratch();
        return result;
    }

    // Interpolation needs random access to the response of the peak's
    // neighbours, so all layers are kept -- in one contiguous layer-major
    // buffer (resp[k*H*W + y*W + x]) instead of N disjoint images.
    cv::Mat& respAll = scratchPlane(3, N * H, W, CV_16S);
    const size_t planeStride = static_cast<size_t>(H) * W;
    cv::Mat& smoothed = scratchPlane(4, H, W, CV_16S);
    cv::Mat& meanTmp = scratchPlane(5, H, W, CV_32S);
    for (int k = 0; k < N; ++k)
    {
        cv::Mat plane = respAll.rowRange(k * H, k * H + H);
        focusResponseInto(layers[k], opt.filter, plane, threads);
        if (useMask)
        {
            meanFilterInt16Impl(plane, opt.maskWidth, opt.maskHeight, smoothed,
                                meanTmp, threads);
            smoothed.copyTo(plane);
        }
    }

    cv::Mat& best = scratchPlane(0, H, W, CV_16S);
    cv::Mat& bestK = scratchPlane(1, H, W, CV_16S);
    cv::Mat& minv = scratchPlane(2, H, W, CV_16S);
    const int16_t* respPtr = respAll.ptr<int16_t>();
    // Rows are private to a thread: for one row, run the layer argmax and the
    // sub-layer fit back to back.  Single parallel-for, no barriers.
#ifdef _OPENMP
#pragma omp parallel for schedule(static) num_threads(threads)
#endif
    for (int y = 0; y < H; ++y)
    {
        const size_t rowOff = static_cast<size_t>(y) * W;
        int16_t* brow = best.ptr<int16_t>(y);
        int16_t* bkrow = bestK.ptr<int16_t>(y);
        int16_t* mrow = minv.ptr<int16_t>(y);
        float* drowf = result.depth.ptr<float>(y);
        uint8_t* crow = result.confidence.ptr<uint8_t>(y);

        for (int k = 0; k < N; ++k)
            updateBestRowMin(respPtr + static_cast<size_t>(k) * planeStride +
                                 rowOff,
                             brow, bkrow, mrow, W, k);

        auto at = [&](int k, int x) {
            return respPtr[static_cast<size_t>(k) * planeStride + rowOff + x];
        };

        for (int x = 0; x < W; ++x)
        {
            const int bestV = brow[x];
            const int bestKv = bkrow[x];

            int conf = bestV >> shift;
            if (conf > 255)
                conf = 255;
            crow[x] = static_cast<uint8_t>(conf);

            double depth = static_cast<double>(bestKv);
            if (N >= 3 && bestV > 0)
            {
                const double threshold =
                    static_cast<double>(mrow[x]) + 0.85 * bestV;
                int left, right;
                if (opt.interpMode == 2 || opt.interpMode == 3)
                {
                    left = std::min(bestKv, std::max(0, N - 3));
                    right = std::min(N - 1, left + 2);
                }
                else
                {
                    left = std::max(0, bestKv - 1);
                    right = std::min(N - 1, bestKv + 1);
                }
                if (opt.interpMode == 0 || opt.interpMode == 2)
                {
                    while (left > 0 && at(left - 1, x) >= threshold)
                        --left;
                    while (right + 1 < N && at(right + 1, x) >= threshold)
                        ++right;
                }

                int count = right - left + 1;
                if (count < 3 && N >= 3)
                {
                    // HALCON extends inward to get three samples at an edge.
                    if (left == 0)
                        right = std::min(N - 1, left + 2);
                    else if (right == N - 1)
                        left = std::max(0, right - 2);
                    count = right - left + 1;
                }
                if (count >= 3)
                {
                    // Least-squares quadratic y = a*x^2 + b*x + c.
                    double S0 = 0, S1 = 0, S2 = 0, S3 = 0, S4 = 0;
                    double T0 = 0, T1 = 0, T2 = 0;
                    for (int k = left; k <= right; ++k)
                    {
                        const double xv = static_cast<double>(k);
                        const double yv = static_cast<double>(at(k, x));
                        const double x2 = xv * xv;
                        S0 += 1.0;
                        S1 += xv;
                        S2 += x2;
                        S3 += x2 * xv;
                        S4 += x2 * x2;
                        T0 += yv;
                        T1 += xv * yv;
                        T2 += x2 * yv;
                    }
                    // Solve the 3x3 normal equations with Gaussian elimination.
                    double A[3][4] = {
                        {S4, S3, S2, T2},
                        {S3, S2, S1, T1},
                        {S2, S1, S0, T0},
                    };
                    bool ok = true;
                    for (int col = 0; col < 3 && ok; ++col)
                    {
                        int pivot = col;
                        for (int r = col + 1; r < 3; ++r)
                            if (std::abs(A[r][col]) > std::abs(A[pivot][col]))
                                pivot = r;
                        if (std::abs(A[pivot][col]) < 1e-12)
                        {
                            ok = false;
                            break;
                        }
                        if (pivot != col)
                            for (int c = col; c < 4; ++c)
                                std::swap(A[pivot][c], A[col][c]);
                        const double inv = 1.0 / A[col][col];
                        for (int c = col; c < 4; ++c)
                            A[col][c] *= inv;
                        for (int r = 0; r < 3; ++r)
                        {
                            if (r == col)
                                continue;
                            const double f = A[r][col];
                            if (f == 0.0)
                                continue;
                            for (int c = col; c < 4; ++c)
                                A[r][c] -= f * A[col][c];
                        }
                    }
                    if (ok)
                    {
                        const double a = A[0][3];
                        const double b = A[1][3];
                        if (std::abs(a) > 1e-12)
                        {
                            const double vertex = -0.5 * b / a;
                            if (vertex >= 0.0 &&
                                vertex <= static_cast<double>(N - 1) &&
                                vertex >= bestKv - 1.0 && vertex <= bestKv + 1.0)
                                depth = vertex;
                        }
                    }
                }
            }
            drowf[x] = static_cast<float>(depth);
        }
    }

    if (opt.selection == Selection::NextMaximum)
        applyNextMaximum(result);
    trimScratch();
    return result;
}

}  // namespace dff
