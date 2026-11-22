#include "binomial_filter.h"

#include <opencv2/core.hpp>

#include <cstdint>
#include <stdexcept>
#include <vector>

namespace hv {

namespace {

// reflect-101：i<0 → -i；i>=n → 2n-2-i（半径 1，n>=2 时安全）。
inline int mirror(int i, int n)
{
    if (n <= 1)
        return 0;
    if (i < 0)
        return -i;
    if (i >= n)
        return 2 * n - 2 - i;
    return i;
}

} // namespace

Image binomialFilter(const Image& src, int maskWidth, int maskHeight)
{
    if (maskWidth != maskHeight)
        throw std::invalid_argument(
            "binomial_filter: only square masks are supported (HALCON's "
            "rectangular pass order is not verified)");
    if (maskWidth < 1 || (maskWidth % 2) == 0)
        throw std::invalid_argument(
            "binomial_filter: MaskWidth/Height must be odd (HALCON 1301)");
    if (src.empty())
        throw std::invalid_argument("binomial_filter: empty image");
    if (src.type() != PixelType::Byte)
        throw std::invalid_argument(
            "binomial_filter: only byte images are implemented");

    const int passes = (maskWidth - 1) / 2;
    const int rows = src.height(), cols = src.width();
    cv::Mat cur = src.plane0().clone();
    if (passes == 0 || rows < 1 || cols < 1)
        return Image::fromMat(cur);

    cv::Mat tmp(rows, cols, CV_32S);
    for (int p = 0; p < passes; ++p)
    {
        // 纵向 3-tap：S = a + 2b + c（不取整）
        for (int y = 0; y < rows; ++y)
        {
            const uint8_t* up = cur.ptr<uint8_t>(mirror(y - 1, rows));
            const uint8_t* mid = cur.ptr<uint8_t>(y);
            const uint8_t* dn = cur.ptr<uint8_t>(mirror(y + 1, rows));
            int32_t* out = tmp.ptr<int32_t>(y);
            for (int x = 0; x < cols; ++x)
                out[x] = up[x] + 2 * mid[x] + dn[x];
        }
        // 横向 3-tap + 一次取整：(S + 8) >> 4；写回 byte
        cv::Mat next(rows, cols, CV_8U);
        for (int y = 0; y < rows; ++y)
        {
            const int32_t* row = tmp.ptr<int32_t>(y);
            uint8_t* out = next.ptr<uint8_t>(y);
            for (int x = 0; x < cols; ++x)
            {
                const int32_t s = row[mirror(x - 1, cols)] + 2 * row[x] +
                                  row[mirror(x + 1, cols)];
                out[x] = (uint8_t)((s + 8) >> 4);
            }
        }
        cur = next;
    }
    return Image::fromMat(cur);
}

} // namespace hv
