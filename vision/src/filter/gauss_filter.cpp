#include "gauss_filter.h"

#include <immintrin.h>
#include <opencv2/core.hpp>

#include <cstdint>
#include <stdexcept>
#include <vector>

namespace hv {

namespace {

// Q2 核：表中的值 ×4 后为整数，和 = 1024。
// 原始值（×256，和 256）用 256×256 随机图 + 多尺寸冲激 + 常量图联合拟合，
// 在所有测试图上 0 误差：
//   Size=3  [51.75, 152.5, 51.75]
//   Size=5  [20.75, 61.5, 91.5, 61.5, 20.75]
//   Size=7  [13.75, 29, 52.75, 65, 52.75, 29, 13.75]
//   Size=9  [10.75, 17, 31, 44.25, 50, 44.25, 31, 17, 10.75]
//   Size=11 [9.25, 11.5, 20, 29.5, 37.5, 40.5, 37.5, 29.5, 20, 11.5, 9.25]
struct GaussKernel
{
    int size;
    std::vector<int32_t> k4;   // 核 ×4，和 1024
};

const GaussKernel kKernels[] = {
    {3, {207, 610, 207}},
    {5, {83, 246, 366, 246, 83}},
    {7, {55, 116, 211, 260, 211, 116, 55}},
    {9, {43, 68, 124, 177, 200, 177, 124, 68, 43}},
    {11, {37, 46, 80, 118, 150, 162, 150, 118, 80, 46, 37}},
};

/// 线程本地暂存缓冲。HALCON 的算子同样复用内部工作内存：512x512 的第一遍
/// 中间结果是 1 MB，若每次调用都重新分配并清零，在 0.1 ms 量级的算子上会占掉
/// 相当比例的固定开销（分配 + 清零 + 首次触碰的缺页）。
/// 该缓冲只在调用线程内被写（并行区在它内部），所以不需要加锁；
/// 超过 kTlsCap 的大图回退到一次性分配，避免线程本地缓冲无限增长。
thread_local std::vector<int32_t> tl_rowBuf;
const size_t kTlsCap = (size_t)1 << 20;   // ≤ 4 MB 的中间结果走线程本地缓冲

/// reflect-101：s(-1)=s(1)、s(n)=s(n-2)。对 n<=1 退化为中心像素。
inline int mirror(int i, int n)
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

/// 横向单像素：边界列与向量尾段走这里（xmap[x+i] = mirror(x+i-r)）。
/// 内部列的 xmap[x+i] 恰好等于 x+i-r，所以同一份代码两条路径通用。
inline uint8_t hrowPixel(const int32_t* row, const int32_t* idx,
                         const int32_t* k, int nk)
{
    int32_t s = 0;
    for (int i = 0; i < nk; ++i)
        s += k[i] * row[idx[i]];
    return (uint8_t)((s + (1 << 19)) >> 20);
}

} // namespace

Image gaussFilter(const Image& src, int size)
{
    const GaussKernel* kk = nullptr;
    for (const GaussKernel& g : kKernels)
        if (g.size == size)
            kk = &g;
    if (!kk)
        throw std::invalid_argument(
            "gauss_filter: Size must be one of 3/5/7/9/11 (HALCON accepts 3..11)");
    if (src.empty())
        throw std::invalid_argument("gauss_filter: empty image");
    if (src.type() != PixelType::Byte)
        throw std::invalid_argument("gauss_filter: only byte images");

    const int rows = src.height(), cols = src.width();
    if (rows < 1 || cols < 1)
        return Image::fromMat(src.plane0().clone());

    const int r = (int)kk->k4.size() / 2;
    const uint8_t* srcData = src.plane0().ptr<uint8_t>(0);
    const size_t srcStep = src.plane0().step[0];
    const int32_t* k = kk->k4.data();
    const int nk = (int)kk->k4.size();

    // 横向 mirror 索引表：xmap[x+i] = mirror(x+i-r)。原实现把 mirror()
    // 放在逐像素内层循环里（每像素 nk 次），65 MPix 图上占大量时间；
    // 索引表只按列数建一次，整数结果逐位不变。
    std::vector<int32_t> xmap((size_t)cols + nk - 1);
    for (int i = 0; i < (int)xmap.size(); ++i)
        xmap[(size_t)i] = mirror(i - r, cols);

    // 第一遍（纵向）：结果以 1/1024 为单位，最大 255*1024 < 2^31。
    // 两遍之间不取整；最后的 >>20 才是 HALCON 的唯一一次舍入。
    const size_t need = (size_t)rows * cols;
    std::vector<int32_t> bigBuf;
    int32_t* tmp = nullptr;
    if (need <= kTlsCap)
    {
        if (tl_rowBuf.size() < need)
            tl_rowBuf.resize(need);
        tmp = tl_rowBuf.data();
    }
    else
    {
        bigBuf.resize(need);
        tmp = bigBuf.data();
    }

    // AVX2：两个方向的卷积都是「8 个相邻像素 × 同一个核系数」的乘加，
    // 用 cvtepu8_epi32 / mullo_epi32 / add_epi32 展开；整数加法可交换，
    // 累加顺序不影响结果，唯一一次舍入仍在第二遍末尾，故输出逐位不变。
    __m256i kvec[11];
    for (int i = 0; i < nk; ++i)
        kvec[i] = _mm256_set1_epi32(k[i]);

    // 内部列 [r, cols-r) 的取样下标连续（idx == x+i-r），可以整段向量化；
    // 其余列（图比核还窄时是全部列）走 xmap 索引表。
    const bool hasInterior = cols > 2 * r;
    const int vecBeg = hasInterior ? r : cols;
    const int interiorEnd = hasInterior ? cols - r : cols;
    const int vecEnd = vecBeg + ((interiorEnd - vecBeg) & ~7);
    const __m256i rnd = _mm256_set1_epi32(1 << 19);
    cv::Mat next(rows, cols, CV_8U);

    // 两遍放在同一个并行区里：第一遍的 omp for 结束处有隐式 barrier，
    // 这正是两遍之间的依赖点；省掉一次并行区启动/回收（16 线程约 10-20 us，
    // 对 0.2 ms 量级的小核卷积是可见的固定开销）。
#ifdef _OPENMP
#pragma omp parallel
#endif
    {
        const uint8_t* rowPtrs[16]; // nk <= 11
#ifdef _OPENMP
#pragma omp for schedule(static)
#endif
        for (int y = 0; y < rows; ++y)
        {
            for (int i = 0; i < nk; ++i)
                rowPtrs[i] = srcData + (size_t)mirror(y + i - r, rows) * srcStep;
            int32_t* out = tmp + (size_t)y * cols;
            int x = 0;
            for (; x + 8 <= cols; x += 8)
            {
                __m256i acc = _mm256_setzero_si256();
                for (int i = 0; i < nk; ++i)
                {
                    const __m256i p = _mm256_cvtepu8_epi32(
                        _mm_loadl_epi64((const __m128i*)(rowPtrs[i] + x)));
                    acc = _mm256_add_epi32(acc, _mm256_mullo_epi32(p, kvec[i]));
                }
                _mm256_storeu_si256((__m256i*)(out + x), acc);
            }
            for (; x < cols; ++x)
            {
                int32_t s = 0;
                for (int i = 0; i < nk; ++i)
                    s += k[i] * (int32_t)rowPtrs[i][x];
                out[x] = s;
            }
        }
        // ---- 第二遍（横向）：累加到 1/1024²，最大 255*1024² < 2^31。
        // 内部列 [r, cols-r) 的取样下标连续（idx == x+i-r），可以整段向量化；
        // 其余列（图比核还窄时是全部列）走 xmap。
#ifdef _OPENMP
#pragma omp for schedule(static)
#endif
        for (int y = 0; y < rows; ++y)
        {
            const int32_t* row = tmp + (size_t)y * cols;
            uint8_t* out = next.ptr<uint8_t>(y);
            int x = 0;
            for (; x < vecBeg; ++x)
                out[x] = hrowPixel(row, xmap.data() + x, k, nk);
            for (; x < vecEnd; x += 8)
            {
                __m256i acc = _mm256_setzero_si256();
                const int32_t* p = row + x - r;
                for (int i = 0; i < nk; ++i)
                    acc = _mm256_add_epi32(
                        acc, _mm256_mullo_epi32(
                                 _mm256_loadu_si256((const __m256i*)(p + i)), kvec[i]));
                acc = _mm256_srai_epi32(_mm256_add_epi32(acc, rnd), 20);
                const __m128i p16 = _mm_packs_epi32(_mm256_castsi256_si128(acc),
                                                    _mm256_extracti128_si256(acc, 1));
                _mm_storel_epi64((__m128i*)(out + x), _mm_packus_epi16(p16, p16));
            }
            for (; x < cols; ++x)
                out[x] = hrowPixel(row, xmap.data() + x, k, nk);
        }
    }
    return Image::fromMat(next);
}

} // namespace hv
