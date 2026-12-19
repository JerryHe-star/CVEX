#include "median_separate.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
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
        i = i < 0 ? -i : 2 * n - 2 - i;
    return i;
}

double getPixel(const Image& img, int r, int c)
{
    switch (img.type())
    {
    case PixelType::Byte:
        return double(img.rowPtr<unsigned char>(r)[c]);
    case PixelType::UInt2:
        return double(img.rowPtr<uint16_t>(r)[c]);
    case PixelType::Int2:
        return double(img.rowPtr<int16_t>(r)[c]);
    case PixelType::Int4:
        return double(img.rowPtr<int32_t>(r)[c]);
    case PixelType::Float:
        return double(img.rowPtr<float>(r)[c]);
    default:
        throw std::invalid_argument("median_separate: unsupported image type");
    }
}

void setPixel(Image& img, int r, int c, double value)
{
    switch (img.type())
    {
    case PixelType::Byte:
        img.rowPtr<unsigned char>(r)[c] =
            (unsigned char)std::max(0.0, std::min(255.0, value));
        break;
    case PixelType::UInt2:
        img.rowPtr<uint16_t>(r)[c] =
            (uint16_t)std::max(0.0, std::min(65535.0, value));
        break;
    case PixelType::Int2:
        img.rowPtr<int16_t>(r)[c] =
            (int16_t)std::max(-32768.0, std::min(32767.0, value));
        break;
    case PixelType::Int4:
        img.rowPtr<int32_t>(r)[c] =
            (int32_t)std::max(-2147483648.0, std::min(2147483647.0, value));
        break;
    case PixelType::Float:
        img.rowPtr<float>(r)[c] = (float)value;
        break;
    default:
        throw std::invalid_argument("median_separate: unsupported image type");
    }
}

bool parseNumberStrict(const std::string& s, double& value)
{
    if (s.empty())
        return false;
    char* end = nullptr;
    value = std::strtod(s.c_str(), &end);
    return end && *end == '\0';
}

enum class Mode { Mirrored, Continued, Cyclic, Constant };

double sample(const Image& img, int r, int c, Mode mode, double constant)
{
    const int H = img.height(), W = img.width();
    if (r >= 0 && r < H && c >= 0 && c < W)
        return getPixel(img, r, c);
    switch (mode)
    {
    case Mode::Constant:
        return constant;
    case Mode::Continued:
        return getPixel(img, std::min(H - 1, std::max(0, r)),
                        std::min(W - 1, std::max(0, c)));
    case Mode::Cyclic:
        return getPixel(img, ((r % H) + H) % H, ((c % W) + W) % W);
    case Mode::Mirrored:
    default:
        return getPixel(img, reflectIndex(r, H), reflectIndex(c, W));
    }
}

Image pass(const Image& src, int width, int height, Mode mode,
           double constant)
{
    const int W = src.width(), H = src.height();
    const PixelType pt = src.type();
    Image dst = Image::create(pt, W, H, false);
    const bool horiz = width > 1;
    const int n = horiz ? width : height;
    const int radius = n / 2;
    const int rank = (n - 1) / 2 + 1;
    std::vector<double> values;
    values.reserve(size_t(n));
    for (int r = 0; r < H; ++r)
        for (int c = 0; c < W; ++c)
        {
            values.clear();
            if (horiz)
            {
                for (int d = -radius; d <= radius; ++d)
                    values.push_back(sample(src, r, c + d, mode, constant));
            }
            else
            {
                for (int d = -radius; d <= radius; ++d)
                    values.push_back(sample(src, r + d, c, mode, constant));
            }
            std::sort(values.begin(), values.end());
            setPixel(dst, r, c, values[size_t(rank - 1)]);
        }
    return dst;
}

} // namespace

Image medianSeparate(const Image& image, int maskWidth, int maskHeight,
                     const std::string& margin)
{
    if (maskWidth < 1 || maskHeight < 1 || (maskWidth & 1) == 0 ||
        (maskHeight & 1) == 0)
        throw std::invalid_argument(
            "median_separate: only odd mask sizes are supported");
    const PixelType pt = image.type();
    if (pt != PixelType::Byte && pt != PixelType::UInt2 &&
        pt != PixelType::Int2 && pt != PixelType::Int4 &&
        pt != PixelType::Float)
        throw std::invalid_argument("median_separate: unsupported image type");
    double constantMargin = 0.0;
    const bool isConstant = parseNumberStrict(margin, constantMargin);
    Mode mode = Mode::Mirrored;
    if (!isConstant)
    {
        if (margin == "continued")
            mode = Mode::Continued;
        else if (margin == "cyclic")
            mode = Mode::Cyclic;
        else if (margin == "mirrored")
            mode = Mode::Mirrored;
        else
            throw std::invalid_argument("median_separate: invalid Margin");
    }
    const Mode m = isConstant ? Mode::Constant : mode;
    const Image h = (maskWidth > 1)
                        ? pass(image, maskWidth, 1, m, constantMargin)
                        : image;
    const Image first = (maskHeight > 1)
                            ? pass(h, 1, maskHeight, m, constantMargin)
                            : h;
    const Image v = (maskHeight > 1)
                        ? pass(image, 1, maskHeight, m, constantMargin)
                        : image;
    const Image second = (maskWidth > 1)
                             ? pass(v, maskWidth, 1, m, constantMargin)
                             : v;
    Image out = Image::create(pt, image.width(), image.height(), false);
    for (int r = 0; r < image.height(); ++r)
        for (int c = 0; c < image.width(); ++c)
        {
            const double a = getPixel(first, r, c);
            const double b = getPixel(second, r, c);
            double value = 0.5 * (a + b);
            if (pt != PixelType::Float)
                value = std::trunc(value);
            setPixel(out, r, c, value);
        }
    return out;
}

} // namespace hv
