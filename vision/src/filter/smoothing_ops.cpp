#include "smoothing_ops.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace hv {

namespace {

int reflectIndex(int i, int n)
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

double roundHalfAway(double v)
{
    return v >= 0.0 ? std::floor(v + 0.5) : std::ceil(v - 0.5);
}

double readPixel(const Image& img, int r, int c)
{
    switch (img.type())
    {
    case PixelType::Byte:
        return double(img.rowPtr<unsigned char>(r)[c]);
    case PixelType::Int1:
        return double(img.rowPtr<int8_t>(r)[c]);
    case PixelType::Int2:
        return double(img.rowPtr<int16_t>(r)[c]);
    case PixelType::UInt2:
        return double(img.rowPtr<uint16_t>(r)[c]);
    case PixelType::Int4:
        return double(img.rowPtr<int32_t>(r)[c]);
    case PixelType::Float:
        return double(img.rowPtr<float>(r)[c]);
    default:
        throw std::invalid_argument("smoothing: unsupported pixel type");
    }
}

void writePixel(Image& img, int r, int c, double v)
{
    auto clampRound = [&](double lo, double hi) {
        v = std::max(lo, std::min(hi, v));
        return roundHalfAway(v);
    };
    switch (img.type())
    {
    case PixelType::Byte:
        img.rowPtr<unsigned char>(r)[c] =
            (unsigned char)clampRound(0.0, 255.0);
        break;
    case PixelType::Int1:
        img.rowPtr<int8_t>(r)[c] = (int8_t)clampRound(-128.0, 127.0);
        break;
    case PixelType::Int2:
        img.rowPtr<int16_t>(r)[c] =
            (int16_t)clampRound(-32768.0, 32767.0);
        break;
    case PixelType::UInt2:
        img.rowPtr<uint16_t>(r)[c] =
            (uint16_t)clampRound(0.0, 65535.0);
        break;
    case PixelType::Int4:
        img.rowPtr<int32_t>(r)[c] = (int32_t)clampRound(
            double(std::numeric_limits<int32_t>::min()),
            double(std::numeric_limits<int32_t>::max()));
        break;
    case PixelType::Float:
        img.rowPtr<float>(r)[c] = (float)v;
        break;
    default:
        throw std::invalid_argument("smoothing: unsupported pixel type");
    }
}

void requireBasicType(const Image& img, const char* what)
{
    if (img.empty())
        throw std::invalid_argument(std::string(what) + ": empty image");
    switch (img.type())
    {
    case PixelType::Byte:
    case PixelType::Int1:
    case PixelType::Int2:
    case PixelType::UInt2:
    case PixelType::Int4:
    case PixelType::Float:
        break;
    default:
        throw std::invalid_argument(std::string(what) +
                                    ": unsupported pixel type");
    }
}

void requireOddMask(const char* what, int w, int h)
{
    if (w <= 0 || h <= 0)
        throw std::invalid_argument(std::string(what) +
                                    ": mask size must be > 0");
    if ((w & 1) == 0 || (h & 1) == 0)
        throw std::invalid_argument(std::string(what) +
                                    ": mask size must be odd");
}

Image rankRectByte(const Image& src, int w, int h, int rank)
{
    requireBasicType(src, "rank_rect");
    if (src.type() != PixelType::Byte)
        throw std::invalid_argument("rank_rect: only byte images supported");
    requireOddMask("rank_rect", w, h);
    const int area = w * h;
    if (rank < 1 || rank > area)
        throw std::invalid_argument("rank_rect: rank out of range");
    const int rx = w / 2, ry = h / 2;
    const int W = src.width(), H = src.height();
    Image out = Image::create(PixelType::Byte, W, H, false);
    for (int y = 0; y < H; ++y)
    {
        for (int x = 0; x < W; ++x)
        {
            int hist[256] = {0};
            for (int dy = -ry; dy <= ry; ++dy)
            {
                const int yy = reflectIndex(y + dy, H);
                const unsigned char* row = src.rowPtr<unsigned char>(yy);
                for (int dx = -rx; dx <= rx; ++dx)
                    ++hist[row[reflectIndex(x + dx, W)]];
            }
            int below = 0;
            for (int v = 0; v < 256; ++v)
            {
                if (below + hist[v] >= rank)
                {
                    out.rowPtr<unsigned char>(y)[x] = (unsigned char)v;
                    break;
                }
                below += hist[v];
            }
        }
    }
    return out;
}

} // namespace

Image medianRect(const Image& src, int maskWidth, int maskHeight)
{
    const int area = maskWidth * maskHeight;
    if (area <= 0)
        throw std::invalid_argument("median_rect: invalid mask size");
    const int rank = (area - 1) / 2 + 1;
    return rankRectByte(src, maskWidth, maskHeight, rank);
}

Image rankRect(const Image& src, int maskWidth, int maskHeight, int rank)
{
    return rankRectByte(src, maskWidth, maskHeight, rank);
}

Image sigmaImage(const Image& src, int maskHeight, int maskWidth,
                 double sigma)
{
    requireBasicType(src, "sigma_image");
    requireOddMask("sigma_image", maskWidth, maskHeight);
    if (sigma < 0.0)
        throw std::invalid_argument("sigma_image: sigma must be >= 0");
    const int rx = maskWidth / 2, ry = maskHeight / 2;
    const int W = src.width(), H = src.height();
    const int n = maskWidth * maskHeight;
    Image out = Image::create(src.type(), W, H, false);
    std::vector<double> vals;
    vals.reserve(size_t(n));
    for (int y = 0; y < H; ++y)
    {
        for (int x = 0; x < W; ++x)
        {
            vals.clear();
            const double center = readPixel(src, y, x);
            double sum = 0.0;
            for (int dy = -ry; dy <= ry; ++dy)
            {
                const int yy = reflectIndex(y + dy, H);
                for (int dx = -rx; dx <= rx; ++dx)
                {
                    const double v =
                        readPixel(src, yy, reflectIndex(x + dx, W));
                    vals.push_back(v);
                    sum += v;
                }
            }
            const double mean = sum / double(n);
            double sse = 0.0;
            for (double v : vals)
            {
                const double d = v - mean;
                sse += d * d;
            }
            const double stddev =
                n > 1 ? std::sqrt(sse / double(n - 1)) : 0.0;
            const double threshold = sigma * stddev;
            double selSum = 0.0;
            int selCount = 0;
            for (double v : vals)
                if (std::fabs(v - center) < threshold)
                {
                    selSum += v;
                    ++selCount;
                }
            writePixel(out, y, x,
                       selCount > 0 ? selSum / double(selCount) : center);
        }
    }
    return out;
}

Image meanSp(const Image& src, int maskWidth, int maskHeight,
             double minThresh, double maxThresh)
{
    requireBasicType(src, "mean_sp");
    if (src.type() != PixelType::Byte && src.type() != PixelType::UInt2)
        throw std::invalid_argument("mean_sp: only byte/uint2 supported");
    requireOddMask("mean_sp", maskWidth, maskHeight);
    const int rx = maskWidth / 2, ry = maskHeight / 2;
    const int W = src.width(), H = src.height();
    Image out = Image::create(src.type(), W, H, false);
    for (int y = 0; y < H; ++y)
    {
        for (int x = 0; x < W; ++x)
        {
            const double center = readPixel(src, y, x);
            double sum = 0.0;
            int count = 0;
            for (int dy = -ry; dy <= ry; ++dy)
            {
                const int yy = reflectIndex(y + dy, H);
                for (int dx = -rx; dx <= rx; ++dx)
                {
                    const double v =
                        readPixel(src, yy, reflectIndex(x + dx, W));
                    if (v >= minThresh && v <= maxThresh)
                    {
                        sum += v;
                        ++count;
                    }
                }
            }
            writePixel(out, y, x,
                       count > 0 ? sum / double(count) : center);
        }
    }
    return out;
}

Image eliminateSp(const Image& src, int maskWidth, int maskHeight,
                  double minThresh, double maxThresh)
{
    requireBasicType(src, "eliminate_sp");
    if (src.type() != PixelType::Byte && src.type() != PixelType::UInt2)
        throw std::invalid_argument(
            "eliminate_sp: only byte/uint2 supported");
    requireOddMask("eliminate_sp", maskWidth, maskHeight);
    const int rx = maskWidth / 2, ry = maskHeight / 2;
    const int W = src.width(), H = src.height();
    Image out = Image::create(src.type(), W, H, false);
    for (int y = 0; y < H; ++y)
    {
        for (int x = 0; x < W; ++x)
        {
            const double center = readPixel(src, y, x);
            if (center >= minThresh && center <= maxThresh)
            {
                writePixel(out, y, x, center);
                continue;
            }
            double sum = 0.0;
            int count = 0;
            for (int dy = -ry; dy <= ry; ++dy)
            {
                const int yy = reflectIndex(y + dy, H);
                for (int dx = -rx; dx <= rx; ++dx)
                {
                    const double v =
                        readPixel(src, yy, reflectIndex(x + dx, W));
                    if (v >= minThresh && v <= maxThresh)
                    {
                        sum += v;
                        ++count;
                    }
                }
            }
            // HALCON 探针（2026-12-19）：eliminate_sp 的替换值不是常规
            // 四舍五入，而是 floor(mean) + 1；即使 mean 为整数也 +1
            // （例如 8 邻域全 100 -> 101）。
            const double replacement =
                count > 0 ? std::floor(sum / double(count)) + 1.0 : center;
            writePixel(out, y, x, replacement);
        }
    }
    return out;
}

} // namespace hv
