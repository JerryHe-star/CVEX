#include "eliminate_min_max.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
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
    default:
        throw std::invalid_argument(
            "eliminate_min_max: image must be byte/uint2");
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
    default:
        throw std::invalid_argument(
            "eliminate_min_max: image must be byte/uint2");
    }
}

} // namespace

Image eliminateMinMax(const Image& image, int maskWidth, int maskHeight,
                      double gap, int mode)
{
    if (maskWidth < 3 || maskHeight < 3 || (maskWidth & 1) == 0 ||
        (maskHeight & 1) == 0)
        throw std::invalid_argument(
            "eliminate_min_max: mask sizes must be odd and >= 3");
    const PixelType pt = image.type();
    if (pt != PixelType::Byte && pt != PixelType::UInt2)
        throw std::invalid_argument(
            "eliminate_min_max: image must be byte/uint2");
    const int W = image.width(), H = image.height();
    const int rx = maskWidth / 2, ry = maskHeight / 2;
    Image out = Image::create(pt, W, H, false);
    std::vector<double> nbr;
    nbr.reserve(size_t(maskWidth) * size_t(maskHeight));
    for (int r = 0; r < H; ++r)
        for (int c = 0; c < W; ++c)
        {
            double mn = 0.0, mx = 0.0;
            bool have = false;
            double sum = 0.0;
            int count = 0;
            nbr.clear();
            for (int dy = -ry; dy <= ry; ++dy)
            {
                int rr = r + dy;
                rr = reflectIndex(rr, H);
                for (int dx = -rx; dx <= rx; ++dx)
                {
                    int cc = c + dx;
                    cc = reflectIndex(cc, W);
                    const double v = getPixel(image, rr, cc);
                    sum += v;
                    ++count;
                    nbr.push_back(v);
                    if (dy == 0 && dx == 0)
                        continue;
                    if (!have)
                    {
                        mn = mx = v;
                        have = true;
                    }
                    else
                    {
                        mn = std::min(mn, v);
                        mx = std::max(mx, v);
                    }
                }
            }
            const double cur = getPixel(image, r, c);
            double result = cur;
            if (have)
            {
                const bool isMax = cur >= gap + mx;
                const bool isMin = cur + gap <= mn;
                if (isMax || isMin)
                {
                    if (mode == 1)
                    {
                        // Probe-derived behavior: both extrema take the
                        // maximum of the other neighborhood values.
                        result = mx;
                    }
                    else if (mode == 2)
                    {
                        result = std::trunc(sum / double(count));
                    }
                    else
                    {
                        std::sort(nbr.begin(), nbr.end());
                        result = nbr[size_t(count / 2)];
                    }
                }
            }
            setPixel(out, r, c, result);
        }
    return out;
}

} // namespace hv
