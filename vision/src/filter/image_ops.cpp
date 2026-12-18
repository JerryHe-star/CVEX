#include "image_ops.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>

namespace hv {

namespace {

double roundHalfAway(double v)
{
    return v >= 0.0 ? std::floor(v + 0.5) : std::ceil(v - 0.5);
}

template <typename T>
T saturateCast(double v, double lo, double hi)
{
    if (v < lo)
        v = lo;
    if (v > hi)
        v = hi;
    return (T)roundHalfAway(v);
}

/// 按目标类型写一个像素。
void storePixel(Image& dst, int r, int c, double v)
{
    switch (dst.type())
    {
    case PixelType::Byte:
        dst.rowPtr<unsigned char>(r)[c] =
            saturateCast<unsigned char>(v, 0.0, 255.0);
        break;
    case PixelType::Int1:
        dst.rowPtr<int8_t>(r)[c] =
            saturateCast<int8_t>(v, -128.0, 127.0);
        break;
    case PixelType::Int2:
        dst.rowPtr<int16_t>(r)[c] =
            saturateCast<int16_t>(v, -32768.0, 32767.0);
        break;
    case PixelType::UInt2:
        dst.rowPtr<uint16_t>(r)[c] =
            saturateCast<uint16_t>(v, 0.0, 65535.0);
        break;
    case PixelType::Int4:
    {
        const double lo = double(std::numeric_limits<int32_t>::min());
        const double hi = double(std::numeric_limits<int32_t>::max());
        const double vv = std::max(lo, std::min(hi, v));
        dst.rowPtr<int32_t>(r)[c] = (int32_t)roundHalfAway(vv);
        break;
    }
    case PixelType::Float:
        dst.rowPtr<float>(r)[c] = (float)v;
        break;
    default:
        throw std::invalid_argument("convert_image_type: unsupported type");
    }
}

template <typename T>
void convertFrom(const Image& src, Image& dst)
{
    const int h = src.height(), w = src.width();
    for (int r = 0; r < h; ++r)
    {
        const T* p = src.rowPtr<T>(r);
        for (int c = 0; c < w; ++c)
            storePixel(dst, r, c, double(p[c]));
    }
}

double pixelAsDouble(const Image& img, int r, int c)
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
        throw std::invalid_argument("image type not supported");
    }
}

template <typename F>
void forEachRegionPixel(const Region& region, int width, int height, F fn)
{
    for (const Run& run : region.runs())
    {
        if (run.row < 0 || run.row >= height)
            continue;
        const int cb = std::max(0, run.cb);
        const int ce = std::min(width - 1, run.ce);
        for (int c = cb; c <= ce; ++c)
            fn(run.row, c);
    }
}

/// 直方图中第 idx 个（0 基）灰度值。
int grayAtRank(const std::vector<int64_t>& hist, int64_t idx)
{
    int64_t acc = 0;
    for (size_t g = 0; g < hist.size(); ++g)
    {
        acc += hist[g];
        if (acc > idx)
            return (int)g;
    }
    return (int)hist.size() - 1;
}

} // namespace

Image convertImageType(const Image& image, PixelType type)
{
    if (image.empty())
        return Image();
    if (type == PixelType::Direction || type == PixelType::Cyclic ||
        type == PixelType::Complex || type == PixelType::VectorField ||
        type == PixelType::Int8)
        throw std::invalid_argument(
            "convert_image_type: unsupported destination type");

    Image out = Image::create(type, image.width(), image.height(), false);
    switch (image.type())
    {
    case PixelType::Byte:
        convertFrom<unsigned char>(image, out);
        break;
    case PixelType::Int1:
        convertFrom<int8_t>(image, out);
        break;
    case PixelType::Int2:
        convertFrom<int16_t>(image, out);
        break;
    case PixelType::UInt2:
        convertFrom<uint16_t>(image, out);
        break;
    case PixelType::Int4:
        convertFrom<int32_t>(image, out);
        break;
    case PixelType::Float:
        convertFrom<float>(image, out);
        break;
    default:
        throw std::invalid_argument(
            "convert_image_type: unsupported source type");
    }
    return out;
}

Image cropRectangle1(const Image& image, int row1, int col1, int row2,
                     int col2)
{
    if (image.empty())
        throw std::invalid_argument("crop_rectangle1: empty image");
    if (row1 < 0 || col1 < 0 || row2 < row1 || col2 < col1 ||
        row2 >= image.height() || col2 >= image.width())
        throw std::invalid_argument("crop_rectangle1: invalid rectangle");
    const cv::Rect roi(col1, row1, col2 - col1 + 1, row2 - row1 + 1);
    return Image::wrap(image.plane0()(roi).clone(), image.type());
}

MinMaxGrayResult minMaxGray(const Image& image, const Region& region,
                            double percent)
{
    if (image.empty())
        throw std::invalid_argument("min_max_gray: empty image");
    if (percent < 0.0 || percent > 100.0)
        throw std::invalid_argument("min_max_gray: invalid Percent");
    const int64_t n = region.area();
    if (n <= 0)
        throw std::invalid_argument("min_max_gray: empty region");

    std::vector<int64_t> hist;
    if (image.type() == PixelType::Byte)
    {
        hist.assign(256, 0);
        forEachRegionPixel(region, image.width(), image.height(),
                           [&](int r, int c) {
                               ++hist[image.rowPtr<unsigned char>(r)[c]];
                           });
    }
    else if (image.type() == PixelType::UInt2)
    {
        hist.assign(65536, 0);
        forEachRegionPixel(region, image.width(), image.height(),
                           [&](int r, int c) {
                               ++hist[image.rowPtr<uint16_t>(r)[c]];
                           });
    }
    else
    {
        // 其它类型：收集后排序（适合小区域）。
        std::vector<double> vals;
        vals.reserve(size_t(n));
        forEachRegionPixel(region, image.width(), image.height(),
                           [&](int r, int c) {
                               vals.push_back(pixelAsDouble(image, r, c));
                           });
        std::sort(vals.begin(), vals.end());
        const int64_t trim = (int64_t)std::lround(double(n) * percent / 100.0);
        MinMaxGrayResult res;
        if (trim * 2 < n)
        {
            res.min = vals[size_t(trim)];
            res.max = vals[size_t(n - 1 - trim)];
        }
        else
        {
            const int64_t a = std::min<int64_t>(trim - 1, n - 1);
            const int64_t b = std::min<int64_t>(trim, n - 1);
            const double mid = 0.5 * (vals[size_t(a)] + vals[size_t(b)]);
            res.min = res.max = std::floor(mid + 0.5);
        }
        res.range = res.max - res.min;
        return res;
    }

    const int64_t trim = (int64_t)std::lround(double(n) * percent / 100.0);
    MinMaxGrayResult res;
    if (trim * 2 < n)
    {
        res.min = grayAtRank(hist, trim);
        res.max = grayAtRank(hist, n - 1 - trim);
    }
    else
    {
        const double a = grayAtRank(hist, std::min<int64_t>(trim - 1, n - 1));
        const double b = grayAtRank(hist, std::min<int64_t>(trim, n - 1));
        res.min = res.max = std::floor(0.5 * (a + b) + 0.5);
    }
    res.range = res.max - res.min;
    return res;
}

GrayHistoResult grayHisto(const Image& image, const Region& region)
{
    if (image.empty())
        throw std::invalid_argument("gray_histo: empty image");
    int bins = 0;
    if (image.type() == PixelType::Byte)
        bins = 256;
    else if (image.type() == PixelType::UInt2)
        bins = 65536;
    else
        throw std::invalid_argument("gray_histo: only byte/uint2 supported");

    GrayHistoResult out;
    out.absolute.assign(size_t(bins), 0.0);
    const int64_t n = region.area();
    if (n <= 0)
        throw std::invalid_argument("gray_histo: empty region");
    if (image.type() == PixelType::Byte)
    {
        forEachRegionPixel(region, image.width(), image.height(),
                           [&](int r, int c) {
                               ++out.absolute[image.rowPtr<unsigned char>(r)[c]];
                           });
    }
    else
    {
        forEachRegionPixel(region, image.width(), image.height(),
                           [&](int r, int c) {
                               ++out.absolute[image.rowPtr<uint16_t>(r)[c]];
                           });
    }
    out.relative.resize(size_t(bins));
    for (int i = 0; i < bins; ++i)
        out.relative[size_t(i)] = out.absolute[size_t(i)] / double(n);
    return out;
}

Image regionToBin(const Region& region, int foregroundGray,
                  int backgroundGray, int width, int height)
{
    if (width <= 0 || height <= 0)
        throw std::invalid_argument("region_to_bin: invalid size");
    const unsigned char fg =
        (unsigned char)std::max(0, std::min(255, foregroundGray));
    const unsigned char bg =
        (unsigned char)std::max(0, std::min(255, backgroundGray));
    Image out = Image::create(PixelType::Byte, width, height, false);
    for (int r = 0; r < height; ++r)
        std::memset(out.rowPtr<unsigned char>(r), bg, size_t(width));
    for (const Run& run : region.runs())
    {
        if (run.row < 0 || run.row >= height)
            continue;
        const int cb = std::max(0, run.cb);
        const int ce = std::min(width - 1, run.ce);
        if (cb > ce)
            continue;
        std::memset(out.rowPtr<unsigned char>(run.row) + cb, fg,
                    size_t(ce - cb + 1));
    }
    return out;
}

} // namespace hv
