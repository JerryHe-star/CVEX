#include "mean_image.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace hv {

namespace {

int mirrorIndex(int i, int n)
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

void checkMask(int& w, int& h)
{
    if (w <= 0 || h <= 0)
        throw std::invalid_argument("mean_image: mask size must be > 0");
    if ((w & 1) == 0)
        ++w;
    if ((h & 1) == 0)
        ++h;
}

} // namespace

Image meanImage(const Image& src, int maskWidth, int maskHeight)
{
    if (src.empty())
        throw std::invalid_argument("mean_image: empty image");
    checkMask(maskWidth, maskHeight);
    const int W = src.width();
    const int H = src.height();
    const int rx = maskWidth / 2;
    const int ry = maskHeight / 2;
    const int64_t area = int64_t(maskWidth) * maskHeight;

    if (src.type() == PixelType::Byte)
    {
        Image dst = Image::create(PixelType::Byte, W, H, false);
        const uint8_t* in = src.plane0().ptr<uint8_t>(0);
        uint8_t* out = dst.plane0().ptr<uint8_t>(0);
        std::vector<int> xoff(maskWidth);
        for (int i = 0; i < maskWidth; ++i)
            xoff[i] = i - rx;
        for (int y = 0; y < H; ++y)
        {
            for (int x = 0; x < W; ++x)
            {
                int64_t sum = 0;
                for (int j = 0; j < maskHeight; ++j)
                {
                    const int yy = mirrorIndex(y + j - ry, H);
                    const uint8_t* row = in + size_t(yy) * W;
                    for (int i = 0; i < maskWidth; ++i)
                        sum += row[mirrorIndex(x + xoff[i], W)];
                }
                out[size_t(y) * W + x] =
                    uint8_t(std::min<int64_t>(255, (sum + area / 2) / area));
            }
        }
        return dst;
    }

    if (src.type() == PixelType::Float)
    {
        Image dst = Image::create(PixelType::Float, W, H, false);
        const float* in = src.plane0().ptr<float>(0);
        float* out = dst.plane0().ptr<float>(0);
        for (int y = 0; y < H; ++y)
        {
            for (int x = 0; x < W; ++x)
            {
                double sum = 0.0;
                for (int j = 0; j < maskHeight; ++j)
                {
                    const int yy = mirrorIndex(y + j - ry, H);
                    const float* row = in + size_t(yy) * W;
                    for (int i = 0; i < maskWidth; ++i)
                        sum += row[mirrorIndex(x + i - rx, W)];
                }
                out[size_t(y) * W + x] = float(sum / double(area));
            }
        }
        return dst;
    }

    throw std::invalid_argument("mean_image: unsupported pixel type");
}

} // namespace hv
