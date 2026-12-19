#include "var_threshold.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

namespace hv {

namespace {

int mirror101(int i, int n)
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

double pixelAt(const Image& img, int r, int c)
{
    switch (img.type())
    {
    case PixelType::Byte:
        return double(img.rowPtr<uint8_t>(r)[c]);
    case PixelType::Int2:
        return double(img.rowPtr<int16_t>(r)[c]);
    case PixelType::UInt2:
        return double(img.rowPtr<uint16_t>(r)[c]);
    case PixelType::Int4:
        return double(img.rowPtr<int32_t>(r)[c]);
    case PixelType::Float:
        return double(img.rowPtr<float>(r)[c]);
    default:
        throw std::invalid_argument("var_threshold: unsupported pixel type");
    }
}

} // namespace

Region varThreshold(const Image& image, int maskWidth, int maskHeight,
                    double stdDevScale, double absThreshold,
                    const std::string& lightDark)
{
    if (image.empty())
        throw std::invalid_argument("var_threshold: empty image");
    switch (image.type())
    {
    case PixelType::Byte:
    case PixelType::Int2:
    case PixelType::UInt2:
    case PixelType::Int4:
    case PixelType::Float:
        break;
    default:
        throw std::invalid_argument("var_threshold: unsupported pixel type");
    }
    if (maskWidth < 1 || maskHeight < 1)
        throw std::invalid_argument("var_threshold: invalid mask size");
    if ((maskWidth & 1) == 0)
        ++maskWidth;
    if ((maskHeight & 1) == 0)
        ++maskHeight;
    const std::string ld = lightDark;
    if (ld != "light" && ld != "dark" && ld != "equal" &&
        ld != "not_equal")
        throw std::invalid_argument("var_threshold: invalid LightDark");

    const int W = image.width(), H = image.height();
    const int rx = maskWidth / 2, ry = maskHeight / 2;
    const double n = double(maskWidth) * double(maskHeight);
    std::vector<uint8_t> mask(size_t(W) * size_t(H), 0);
    for (int y = 0; y < H; ++y)
    {
        for (int x = 0; x < W; ++x)
        {
            double sum = 0.0, sum2 = 0.0;
            for (int j = 0; j < maskHeight; ++j)
            {
                const int yy = mirror101(y + j - ry, H);
                for (int i = 0; i < maskWidth; ++i)
                {
                    const double g =
                        pixelAt(image, yy, mirror101(x + i - rx, W));
                    sum += g;
                    sum2 += g * g;
                }
            }
            const double mean = sum / n;
            double var = sum2 / n - mean * mean;
            if (var < 0.0)
                var = 0.0;
            const double d = std::sqrt(var);
            const double v = stdDevScale >= 0.0
                                 ? std::max(absThreshold, stdDevScale * d)
                                 : std::min(absThreshold, stdDevScale * d);
            const double g = pixelAt(image, y, x);
            const bool light = (g - mean) > v;
            const bool dark = (mean - g) > v;
            bool selected = false;
            if (ld == "light")
                selected = light;
            else if (ld == "dark")
                selected = dark;
            else if (ld == "equal")
                selected = !light && !dark;
            else
                selected = light || dark;
            if (selected)
                mask[size_t(y) * size_t(W) + size_t(x)] = 1;
        }
    }
    return Region::fromMask(mask.data(), W, H);
}

} // namespace hv
