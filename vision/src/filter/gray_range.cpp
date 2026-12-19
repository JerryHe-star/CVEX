#include "gray_range.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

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
        throw std::invalid_argument("gray_range_rect: unsupported image type");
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
        throw std::invalid_argument("gray_range_rect: unsupported image type");
    }
}

} // namespace

Image grayRangeRect(const Image& image, int maskHeight, int maskWidth)
{
    if (maskHeight <= 0 || maskWidth <= 0)
        throw std::invalid_argument(
            "gray_range_rect: mask dimensions must be > 0");
    if ((maskHeight & 1) == 0)
        --maskHeight;
    if ((maskWidth & 1) == 0)
        --maskWidth;
    const PixelType pt = image.type();
    if (pt != PixelType::Byte && pt != PixelType::UInt2 &&
        pt != PixelType::Int2 && pt != PixelType::Int4 &&
        pt != PixelType::Float)
        throw std::invalid_argument("gray_range_rect: unsupported image type");
    const int W = image.width(), H = image.height();
    const int rh = maskHeight / 2, rw = maskWidth / 2;
    Image out = Image::create(pt, W, H, false);
    for (int r = 0; r < H; ++r)
        for (int c = 0; c < W; ++c)
        {
            double mn = 0.0, mx = 0.0;
            bool first = true;
            for (int dy = -rh; dy <= rh; ++dy)
            {
                const int rr = reflectIndex(r + dy, H);
                for (int dx = -rw; dx <= rw; ++dx)
                {
                    const int cc = reflectIndex(c + dx, W);
                    const double v = getPixel(image, rr, cc);
                    if (first)
                    {
                        mn = mx = v;
                        first = false;
                    }
                    else
                    {
                        mn = std::min(mn, v);
                        mx = std::max(mx, v);
                    }
                }
            }
            setPixel(out, r, c, mx - mn);
        }
    return out;
}

} // namespace hv
