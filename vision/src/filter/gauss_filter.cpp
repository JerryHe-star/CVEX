#include "gauss_filter.h"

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

    // 第一遍（纵向）：结果以 1/1024 为单位，最大 255*1024 < 2^31。
    // 两遍之间不取整；最后的 &&20 才是 HALCON 的唯一一次舍入。
    std::vector<int32_t> tmp((size_t)rows * cols);
#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
    for (int y = 0; y < rows; ++y)
    {
        int32_t* out = tmp.data() + (size_t)y * cols;
        for (int x = 0; x < cols; ++x)
        {
            int32_t s = 0;
            for (int i = 0; i < nk; ++i)
            {
                const uint8_t* p =
                    srcData + (size_t)mirror(y + i - r, rows) * srcStep;
                s += k[i] * (int32_t)p[x];
            }
            out[x] = s;
        }
    }

    // 第二遍（横向）：累加到 1/1024²，最大 255*1024² < 2^31。
    cv::Mat next(rows, cols, CV_8U);
#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
    for (int y = 0; y < rows; ++y)
    {
        const int32_t* row = tmp.data() + (size_t)y * cols;
        uint8_t* out = next.ptr<uint8_t>(y);
        for (int x = 0; x < cols; ++x)
        {
            int32_t s = 0;
            for (int i = 0; i < nk; ++i)
                s += k[i] * row[mirror(x + i - r, cols)];
            out[x] = (uint8_t)((s + (1 << 19)) >> 20);
        }
    }
    return Image::fromMat(next);
}

} // namespace hv
