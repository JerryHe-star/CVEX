#include "image_ops.h"

#include "boundary.h"
#include "region_primitives.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>
#include <type_traits>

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
        const int64_t trim =
            (int64_t)std::lround(double(n) * percent / 100.0);
        MinMaxGrayResult res;
        if (trim * 2 < n)
        {
            res.min = vals[size_t(trim)];
            res.max = vals[size_t(n - 1 - trim)];
        }
        else
        {
            const int64_t a = std::min<int64_t>(trim - 1, n - 1);
            const int64_t b = std::max<int64_t>(
                0, std::min<int64_t>(n - trim, n - 1));
            const double mid = 0.5 * (vals[size_t(a)] + vals[size_t(b)]);
            res.min = res.max = std::floor(mid + 0.5);
        }
        res.range = res.max - res.min;
        return res;
    }

    const int64_t trim =
        (int64_t)std::lround(double(n) * percent / 100.0);
    MinMaxGrayResult res;
    if (trim * 2 < n)
    {
        res.min = grayAtRank(hist, trim);
        res.max = grayAtRank(hist, n - 1 - trim);
    }
    else
    {
        const double a =
            grayAtRank(hist, std::min<int64_t>(trim - 1, n - 1));
        const double b = grayAtRank(
            hist, std::max<int64_t>(0, std::min<int64_t>(n - trim, n - 1)));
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

namespace {

bool isBasicNumeric(PixelType type)
{
    switch (type)
    {
    case PixelType::Byte:
    case PixelType::Int1:
    case PixelType::Int2:
    case PixelType::UInt2:
    case PixelType::Int4:
    case PixelType::Float:
        return true;
    default:
        return false;
    }
}

void requireBasicType(const Image& img, const char* what)
{
    if (img.empty())
        throw std::invalid_argument(std::string(what) + ": empty image");
    if (!isBasicNumeric(img.type()))
        throw std::invalid_argument(std::string(what) +
                                    ": unsupported pixel type");
}

template <typename T>
T signedFromUnsigned(uint64_t u)
{
    using U = typename std::make_unsigned<T>::type;
    const U uu = static_cast<U>(u);
    T r;
    std::memcpy(&r, &uu, sizeof(T));
    return r;
}

void storePixelWrapped(Image& dst, int r, int c, double v)
{
    switch (dst.type())
    {
    case PixelType::Byte:
        dst.rowPtr<uint8_t>(r)[c] = static_cast<uint8_t>(
            static_cast<uint64_t>(static_cast<int64_t>(v)));
        break;
    case PixelType::Int1:
        dst.rowPtr<int8_t>(r)[c] =
            signedFromUnsigned<int8_t>(static_cast<uint64_t>(static_cast<int64_t>(v)));
        break;
    case PixelType::Int2:
        dst.rowPtr<int16_t>(r)[c] =
            signedFromUnsigned<int16_t>(static_cast<uint64_t>(static_cast<int64_t>(v)));
        break;
    case PixelType::UInt2:
        dst.rowPtr<uint16_t>(r)[c] = static_cast<uint16_t>(
            static_cast<uint64_t>(static_cast<int64_t>(v)));
        break;
    case PixelType::Int4:
        dst.rowPtr<int32_t>(r)[c] =
            signedFromUnsigned<int32_t>(static_cast<uint64_t>(static_cast<int64_t>(v)));
        break;
    case PixelType::Float:
        dst.rowPtr<float>(r)[c] = static_cast<float>(v);
        break;
    default:
        throw std::invalid_argument("set_grayval: unsupported pixel type");
    }
}

} // namespace

Image copyImage(const Image& image)
{
    return image.clone();
}

Image genImageConst(PixelType type, int width, int height)
{
    if (width <= 0 || height <= 0)
        throw std::invalid_argument("gen_image_const: invalid size");
    if (!isBasicNumeric(type))
        throw std::invalid_argument("gen_image_const: unsupported pixel type");
    return Image::create(type, width, height, true);
}

Image genImageProto(const Image& image, double grayval)
{
    requireBasicType(image, "gen_image_proto");
    Image out = Image::create(image.type(), image.width(), image.height(),
                              false);
    for (int r = 0; r < image.height(); ++r)
        for (int c = 0; c < image.width(); ++c)
            storePixel(out, r, c, grayval);
    return out;
}

Image genImageGrayRamp(double alpha, double beta, double mean, int row,
                       int column, int width, int height)
{
    if (width <= 0 || height <= 0)
        throw std::invalid_argument("gen_image_gray_ramp: invalid size");
    Image out = Image::create(PixelType::Byte, width, height, false);
    for (int r = 0; r < height; ++r)
    {
        for (int c = 0; c < width; ++c)
        {
            const double v = alpha * double(r - row) + beta * double(c - column) +
                             mean;
            storePixel(out, r, c, v);
        }
    }
    return out;
}

Image changeFormat(const Image& image, int width, int height)
{
    requireBasicType(image, "change_format");
    if (width <= 0 || height <= 0)
        throw std::invalid_argument("change_format: invalid size");
    Image out = Image::create(image.type(), width, height, true);
    const int cw = std::min(image.width(), width);
    const int ch = std::min(image.height(), height);
    if (cw > 0 && ch > 0)
    {
        image.plane0()(cv::Rect(0, 0, cw, ch))
            .copyTo(out.plane0()(cv::Rect(0, 0, cw, ch)));
    }
    return out;
}

Image cropPart(const Image& image, int row, int column, int width, int height)
{
    requireBasicType(image, "crop_part");
    if (row < 0 || column < 0 || row >= image.height() ||
        column >= image.width())
        throw std::invalid_argument("crop_part: top-left corner outside image");
    if (width <= 0 || height <= 0)
        throw std::invalid_argument("crop_part: invalid size");
    Image out = Image::create(image.type(), width, height, true);
    const int cw = std::min(width, image.width() - column);
    const int ch = std::min(height, image.height() - row);
    if (cw > 0 && ch > 0)
    {
        image.plane0()(cv::Rect(column, row, cw, ch))
            .copyTo(out.plane0()(cv::Rect(0, 0, cw, ch)));
    }
    return out;
}

std::vector<double> getGrayval(const Image& image,
                               const std::vector<int>& rows,
                               const std::vector<int>& columns)
{
    requireBasicType(image, "get_grayval");
    if (rows.size() != columns.size())
        throw std::invalid_argument("get_grayval: tuple size mismatch");
    std::vector<double> out;
    out.reserve(rows.size());
    for (size_t i = 0; i < rows.size(); ++i)
    {
        if (rows[i] < 0 || rows[i] >= image.height() || columns[i] < 0 ||
            columns[i] >= image.width())
            throw std::invalid_argument("get_grayval: coordinate outside image");
        out.push_back(pixelAsDouble(image, rows[i], columns[i]));
    }
    return out;
}

Image setGrayval(const Image& image, const std::vector<int>& rows,
                 const std::vector<int>& columns,
                 const std::vector<double>& grayvals)
{
    requireBasicType(image, "set_grayval");
    if (rows.size() != columns.size() || rows.size() != grayvals.size())
        throw std::invalid_argument("set_grayval: tuple size mismatch");
    Image out = image.clone();
    for (size_t i = 0; i < rows.size(); ++i)
    {
        if (rows[i] < 0 || rows[i] >= image.height() || columns[i] < 0 ||
            columns[i] >= image.width())
            throw std::invalid_argument("set_grayval: coordinate outside image");
        storePixelWrapped(out, rows[i], columns[i], grayvals[i]);
    }
    return out;
}

Image regionToLabel(const std::vector<Region>& regions, PixelType type,
                    int width, int height)
{
    if (width <= 0 || height <= 0)
        throw std::invalid_argument("region_to_label: invalid size");
    if (type != PixelType::Byte && type != PixelType::Int2 &&
        type != PixelType::Int4)
        throw std::invalid_argument(
            "region_to_label: Type must be byte/int2/int4");
    Image out = Image::create(type, width, height, true);
    for (size_t idx = 0; idx < regions.size(); ++idx)
    {
        const uint64_t label = idx + 1;
        for (const Run& run : regions[idx].runs())
        {
            if (run.row < 0 || run.row >= height)
                continue;
            const int cb = std::max(0, run.cb);
            const int ce = std::min(width - 1, run.ce);
            if (cb > ce)
                continue;
            if (type == PixelType::Byte)
            {
                uint8_t* row = out.rowPtr<uint8_t>(run.row);
                const uint8_t v = static_cast<uint8_t>(label & 0xFF);
                for (int c = cb; c <= ce; ++c)
                    row[c] = v;
            }
            else if (type == PixelType::Int2)
            {
                int16_t* row = out.rowPtr<int16_t>(run.row);
                const int16_t v = signedFromUnsigned<int16_t>(label);
                for (int c = cb; c <= ce; ++c)
                    row[c] = v;
            }
            else
            {
                int32_t* row = out.rowPtr<int32_t>(run.row);
                const int32_t v = signedFromUnsigned<int32_t>(label);
                for (int c = cb; c <= ce; ++c)
                    row[c] = v;
            }
        }
    }
    return out;
}

std::string imageTypeString(const Image& image)
{
    if (image.type() == PixelType::Float)
        return "real";
    return pixelTypeName(image.type());
}

Image paintRegion(const Image& image, const Region& region, double grayval,
                  const std::string& type)
{
    Image out = image.clone();
    const Region target =
        type == "margin"
            ? boundary(region, "inner", image.width(), image.height())
            : region;
    const double rounded = roundHalfAway(grayval);
    auto clampD = [](double v, double lo, double hi) {
        return std::max(lo, std::min(hi, v));
    };
    for (const Run& run : target.runs())
    {
        if (run.row < 0 || run.row >= out.height())
            continue;
        const int cb = std::max(0, run.cb);
        const int ce = std::min(out.width() - 1, run.ce);
        for (int c = cb; c <= ce; ++c)
        {
            switch (out.type())
            {
            case PixelType::Byte:
                out.rowPtr<uint8_t>(run.row)[c] =
                    static_cast<uint8_t>(clampD(rounded, 0.0, 255.0));
                break;
            case PixelType::Int1:
                out.rowPtr<int8_t>(run.row)[c] =
                    static_cast<int8_t>(clampD(rounded, -128.0, 127.0));
                break;
            case PixelType::Int2:
                out.rowPtr<int16_t>(run.row)[c] =
                    static_cast<int16_t>(clampD(rounded, -32768.0, 32767.0));
                break;
            case PixelType::UInt2:
                out.rowPtr<uint16_t>(run.row)[c] =
                    static_cast<uint16_t>(clampD(rounded, 0.0, 65535.0));
                break;
            case PixelType::Int4:
                out.rowPtr<int32_t>(run.row)[c] = static_cast<int32_t>(
                    clampD(rounded, -2147483648.0, 2147483647.0));
                break;
            case PixelType::Float:
                out.rowPtr<float>(run.row)[c] = static_cast<float>(grayval);
                break;
            default:
                throw std::invalid_argument(
                    "paint_region: unsupported image type for painting");
            }
        }
    }
    return out;
}

std::vector<double> grayHistoAbs(const Image& image, const Region& region,
                                 double quantization)
{
    requireBasicType(image, "gray_histo_abs");
    if (quantization < 1.0)
        throw std::invalid_argument(
            "gray_histo_abs: Quantization must be >= 1.0");
    double domain = 0.0, minValue = 0.0;
    switch (image.type())
    {
    case PixelType::Byte:
        domain = 256.0;
        minValue = 0.0;
        break;
    case PixelType::Int1:
        domain = 256.0;
        minValue = -128.0;
        break;
    case PixelType::Int2:
        domain = 65536.0;
        minValue = -32768.0;
        break;
    case PixelType::UInt2:
        domain = 65536.0;
        minValue = 0.0;
        break;
    default:
        throw std::invalid_argument(
            "gray_histo_abs: unsupported image type");
    }
    const size_t bins =
        size_t(std::ceil(domain / quantization - 1e-12));
    std::vector<double> hist(bins, 0.0);
    forEachRegionPixel(region, image.width(), image.height(),
                       [&](int r, int c) {
                           const double v = pixelAsDouble(image, r, c);
                           long long idx =
                               (long long)std::floor((v - minValue) /
                                                     quantization);
                           if (idx < 0)
                               idx = 0;
                           if (idx >= (long long)bins)
                               idx = (long long)bins - 1;
                           ++hist[size_t(idx)];
                       });
    return hist;
}

GrayHistoRangeResult grayHistoRange(const Image& image, const Region& region,
                                    double minGray, double maxGray,
                                    int numBins)
{
    if (numBins < 1)
        throw std::invalid_argument(
            "gray_histo_range: NumBins must be >= 1");
    if (maxGray < minGray)
        throw std::invalid_argument(
            "gray_histo_range: Max must be >= Min");
    requireBasicType(image, "gray_histo_range");
    const bool isReal = image.type() == PixelType::Float;
    const double lo = isReal ? minGray : std::floor(minGray);
    const double hi = isReal ? maxGray : std::floor(maxGray);
    GrayHistoRangeResult out;
    out.histo.assign(size_t(numBins), 0.0);
    double binSize = 0.0;
    if (isReal)
        binSize = (hi - lo) / double(numBins);
    else
        binSize = (hi - lo + 1.0) / double(numBins);
    out.binSize = binSize;
    if (binSize <= 0.0)
        return out;
    forEachRegionPixel(region, image.width(), image.height(),
                       [&](int r, int c) {
                           const double v = pixelAsDouble(image, r, c);
                           if (v < lo || v > hi)
                               return;
                           long long idx =
                               (long long)std::floor((v - lo) / binSize);
                           if (idx < 0)
                               return;
                           if (idx >= (long long)numBins)
                               idx = (long long)numBins - 1;
                           ++out.histo[size_t(idx)];
                       });
    return out;
}

GrayProjectionsResult grayProjections(const Image& image, const Region& region,
                                      const std::string& mode)
{
    if (mode != "simple")
        throw std::invalid_argument(
            "gray_projections: only 'simple' mode is implemented");
    GrayProjectionsResult out;
    if (region.empty())
        return out;
    const BBox bb = region.bbox();
    const int h = bb.height();
    const int w = bb.width();
    if (h <= 0 || w <= 0)
        return out;
    std::vector<double> rowSum(size_t(h), 0.0), colSum(size_t(w), 0.0);
    std::vector<long long> rowCnt(size_t(h), 0), colCnt(size_t(w), 0);
    forEachRegionPixel(region, image.width(), image.height(),
                       [&](int r, int c) {
                           const double v = pixelAsDouble(image, r, c);
                           const int lr = r - bb.row1;
                           const int lc = c - bb.col1;
                           if (lr >= 0 && lr < h)
                           {
                               rowSum[size_t(lr)] += v;
                               ++rowCnt[size_t(lr)];
                           }
                           if (lc >= 0 && lc < w)
                           {
                               colSum[size_t(lc)] += v;
                               ++colCnt[size_t(lc)];
                           }
                       });
    out.horizontal.assign(size_t(h), -1.0);
    out.vertical.assign(size_t(w), -1.0);
    for (int i = 0; i < h; ++i)
        if (rowCnt[size_t(i)] > 0)
            out.horizontal[size_t(i)] =
                rowSum[size_t(i)] / double(rowCnt[size_t(i)]);
    for (int i = 0; i < w; ++i)
        if (colCnt[size_t(i)] > 0)
            out.vertical[size_t(i)] =
                colSum[size_t(i)] / double(colCnt[size_t(i)]);
    return out;
}

AreaCenterGrayResult areaCenterGray(const Image& image, const Region& region)
{
    requireBasicType(image, "area_center_gray");
    AreaCenterGrayResult out;
    double sr = 0.0, sc = 0.0;
    forEachRegionPixel(region, image.width(), image.height(),
                       [&](int r, int c) {
                           const double g = pixelAsDouble(image, r, c);
                           out.area += g;
                           sr += double(r) * g;
                           sc += double(c) * g;
                       });
    if (out.area != 0.0)
    {
        out.row = sr / out.area;
        out.column = sc / out.area;
    }
    return out;
}

EllipticAxisGrayResult ellipticAxisGray(const Image& image,
                                        const Region& region)
{
    const double kPi = 3.14159265358979323846;
    requireBasicType(image, "elliptic_axis_gray");
    EllipticAxisGrayResult out;
    double area = 0.0, sr = 0.0, sc = 0.0;
    forEachRegionPixel(region, image.width(), image.height(),
                       [&](int r, int c) {
                           const double g = pixelAsDouble(image, r, c);
                           area += g;
                           sr += double(r) * g;
                           sc += double(c) * g;
                       });
    if (area == 0.0)
        return out;
    const double cr = sr / area;
    const double cc = sc / area;
    double mr2 = 0.0, mc2 = 0.0, mrc = 0.0;
    forEachRegionPixel(region, image.width(), image.height(),
                       [&](int r, int c) {
                           const double g = pixelAsDouble(image, r, c);
                           const double dr = double(r) - cr;
                           const double dc = double(c) - cc;
                           mr2 += dr * dr * g;
                           mc2 += dc * dc * g;
                           mrc += dr * dc * g;
                       });
    const double mu20 = mr2 / area;
    const double mu02 = mc2 / area;
    const double mu11 = mrc / area;
    const double half = 0.5 * (mu20 + mu02);
    const double root =
        std::sqrt(0.25 * (mu20 - mu02) * (mu20 - mu02) + mu11 * mu11);
    const double l1 = half + root;
    const double l2 = half - root;
    out.ra = 2.0 * std::sqrt(std::max(0.0, l1));
    out.rb = 2.0 * std::sqrt(std::max(0.0, l2));
    double phi = 0.5 * std::atan2(-2.0 * mu11, mu02 - mu20);
    while (phi < -0.5 * kPi)
        phi += kPi;
    while (phi >= 0.5 * kPi)
        phi -= kPi;
    out.phi = phi;
    return out;
}

EntropyGrayResult entropyGray(const Image& image, const Region& region)
{
    if (image.empty() || image.type() != PixelType::Byte)
        throw std::invalid_argument(
            "entropy_gray: only byte images are supported");
    std::vector<double> hist(256, 0.0);
    long long count = 0;
    forEachRegionPixel(region, image.width(), image.height(),
                       [&](int r, int c) {
                           ++hist[size_t(image.rowPtr<unsigned char>(r)[c])];
                           ++count;
                       });
    EntropyGrayResult out;
    if (count <= 0)
        return out;
    std::vector<double> rel(256, 0.0);
    for (size_t i = 0; i < 256; ++i)
        rel[i] = hist[i] / double(count);
    double entropy = 0.0;
    for (double p : rel)
        if (p > 0.0)
            entropy -= p * std::log2(p);
    out.entropy = entropy;
    if (entropy <= 0.0)
        return out;
    double cumulative = 0.0;
    int k = 255;
    for (int i = 0; i < 256; ++i)
    {
        cumulative += rel[size_t(i)];
        if (cumulative >= 0.5)
        {
            k = i;
            break;
        }
    }
    double numerator = 0.0;
    for (int i = 0; i <= k; ++i)
        if (rel[size_t(i)] > 0.0)
            numerator += rel[size_t(i)] * std::log2(rel[size_t(i)]);
    out.anisotropy = numerator / entropy;
    return out;
}

MomentsGrayPlaneResult momentsGrayPlane(const Image& image,
                                        const Region& region)
{
    requireBasicType(image, "moments_gray_plane");
    MomentsGrayPlaneResult out;
    const AreaInfo ac = areaCenter(region);
    const double f = double(ac.area);
    if (f <= 0.0)
        return out;
    const double rp = ac.row;
    const double cp = ac.col;
    double sum = 0.0;
    forEachRegionPixel(region, image.width(), image.height(),
                       [&](int r, int c) {
                           sum += pixelAsDouble(image, r, c);
                       });
    out.mean = sum / f;
    double sr = 0.0, sc = 0.0;
    double s20 = 0.0, s11 = 0.0, s02 = 0.0;
    forEachRegionPixel(region, image.width(), image.height(),
                       [&](int r, int c) {
                           const double g = pixelAsDouble(image, r, c);
                           const double dr = double(r) - rp;
                           const double dc = double(c) - cp;
                           sr += dr * (g - out.mean);
                           sc += dc * (g - out.mean);
                           s20 += dr * dr;
                           s11 += dr * dc;
                           s02 += dc * dc;
                       });
    out.mRow = sr / (f * f);
    out.mCol = sc / (f * f);
    const double den = s20 * s02 - s11 * s11;
    if (den != 0.0)
    {
        out.alpha = (s02 * sr - s11 * sc) / den;
        out.beta = (s20 * sc - s11 * sr) / den;
    }
    return out;
}

double planeDeviation(const Image& image, const Region& region)
{
    if (image.empty())
        throw std::invalid_argument("plane_deviation: empty image");
    const MomentsGrayPlaneResult m = momentsGrayPlane(image, region);
    const AreaInfo ac = areaCenter(region);
    if (ac.area <= 0)
        return 0.0;
    double sum = 0.0;
    long long count = 0;
    forEachRegionPixel(region, image.width(), image.height(),
                       [&](int r, int c) {
                           const double g = pixelAsDouble(image, r, c);
                           const double p = m.alpha * (double(r) - ac.row) +
                                            m.beta * (double(c) - ac.col) +
                                            m.mean;
                           const double d = p - g;
                           sum += d * d;
                           ++count;
                       });
    if (count <= 0)
        return 0.0;
    return std::sqrt(sum / double(count));
}

Image genImageSurfaceFirstOrder(PixelType type, double alpha, double beta,
                                double gamma, double row, double column,
                                int width, int height)
{
    if (width <= 0 || height <= 0)
        throw std::invalid_argument(
            "gen_image_surface_first_order: invalid size");
    if (type != PixelType::Byte && type != PixelType::UInt2 &&
        type != PixelType::Float)
        throw std::invalid_argument(
            "gen_image_surface_first_order: type must be byte/uint2/real");
    Image out = Image::create(type, width, height, false);
    for (int r = 0; r < height; ++r)
        for (int c = 0; c < width; ++c)
            storePixel(out, r, c,
                       alpha * (double(r) - row) +
                           beta * (double(c) - column) + gamma);
    return out;
}

Image genImageSurfaceSecondOrder(PixelType type, double alpha, double beta,
                                 double gamma, double delta, double epsilon,
                                 double zeta, double row, double column,
                                 int width, int height)
{
    if (width <= 0 || height <= 0)
        throw std::invalid_argument(
            "gen_image_surface_second_order: invalid size");
    if (type != PixelType::Byte && type != PixelType::UInt2 &&
        type != PixelType::Float)
        throw std::invalid_argument(
            "gen_image_surface_second_order: type must be byte/uint2/real");
    Image out = Image::create(type, width, height, false);
    for (int r = 0; r < height; ++r)
        for (int c = 0; c < width; ++c)
        {
            const double dr = double(r) - row;
            const double dc = double(c) - column;
            const double v = alpha * dr * dr + beta * dc * dc +
                             gamma * dr * dc + delta * dr +
                             epsilon * dc + zeta;
            storePixel(out, r, c, v);
        }
    return out;
}

Image regionToMean(const std::vector<Region>& regions, const Image& image)
{
    if (image.empty())
        throw std::invalid_argument("region_to_mean: empty image");
    if (image.type() != PixelType::Byte && image.type() != PixelType::UInt2)
        throw std::invalid_argument(
            "region_to_mean: only byte/uint2 images are supported");
    Image out = Image::create(image.type(), image.width(), image.height(),
                              true);
    for (const Region& region : regions)
    {
        double sum = 0.0;
        long long count = 0;
        forEachRegionPixel(region, image.width(), image.height(),
                           [&](int r, int c) {
                               sum += pixelAsDouble(image, r, c);
                               ++count;
                           });
        if (count <= 0)
            continue;
        const double mean = sum / double(count);
        forEachRegionPixel(region, image.width(), image.height(),
                           [&](int r, int c) { storePixel(out, r, c, mean); });
    }
    return out;
}

} // namespace hv

