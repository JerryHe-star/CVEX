#include "zoom_image.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace hv {

namespace {

constexpr int64_t kShift = 20;
constexpr int64_t kOne = int64_t(1) << kShift;

int64_t floorDiv(int64_t a, int64_t b)
{
    int64_t q = a / b;
    if ((a % b != 0) && ((a < 0) != (b < 0)))
        --q;
    return q;
}

int64_t clampIndex(int64_t i, int n)
{
    if (i < 0)
        return 0;
    if (i >= n)
        return n - 1;
    return i;
}

template <typename T>
Image zoomImpl(const Image& src, double sx, double sy, const std::string& interp)
{
    const int inW = src.width();
    const int inH = src.height();
    const int outW = std::max(1, int(std::llround(inW * sx)));
    const int outH = std::max(1, int(std::llround(inH * sy)));
    Image dst = Image::create(src.type(), outW, outH, false);
    const T* in = src.plane0().ptr<T>(0);
    T* out = dst.plane0().ptr<T>(0);

    const int64_t ax = std::max<int64_t>(1, (int64_t)std::llround(double(kOne) / sx));
    const int64_t ay = std::max<int64_t>(1, (int64_t)std::llround(double(kOne) / sy));
    const bool nearest = interp == "nearest_neighbor";
    const bool constant = interp == "constant";
    const bool isByte = src.type() == PixelType::Byte;
    (void)constant;

    // HALCON 对 0.5/0.5 走独立的降采样路径：nearest/bilinear 都直接取偶数列。
    if (sx == 0.5 && sy == 0.5 && !constant)
    {
        for (int y = 0; y < outH; ++y)
            for (int x = 0; x < outW; ++x)
                out[y * outW + x] = in[(2 * y) * inW + 2 * x];
        return dst;
    }

    // nearest 使用 16 位定点：i = floor(o * round(65536/scale) / 65536)。
    const int64_t ax16 = std::max<int64_t>(1, (int64_t)std::llround(65536.0 / sx));
    const int64_t ay16 = std::max<int64_t>(1, (int64_t)std::llround(65536.0 / sy));

    for (int y = 0; y < outH; ++y)
    {
        const int64_t cy = floorDiv((2 * int64_t(y) + 1) * ay - kOne, 2);
        const int64_t iy0 = floorDiv(cy, kOne);
        const double fy = double(cy - iy0 * kOne) / double(kOne);
        for (int x = 0; x < outW; ++x)
        {
            const int64_t cx = floorDiv((2 * int64_t(x) + 1) * ax - kOne, 2);
            const int64_t ix0 = floorDiv(cx, kOne);
            const double fx = double(cx - ix0 * kOne) / double(kOne);

            if (nearest)
            {
                const int64_t ix = clampIndex(floorDiv(int64_t(x) * ax16, 65536), inW);
                const int64_t iy = clampIndex(floorDiv(int64_t(y) * ay16, 65536), inH);
                out[y * outW + x] = in[iy * inW + ix];
                continue;
            }

            double v = 0.0;
            {
                const int64_t ix1 = clampIndex(ix0 + 1, inW);
                const int64_t iy1 = clampIndex(iy0 + 1, inH);
                const int64_t ix = clampIndex(ix0, inW);
                const int64_t iy = clampIndex(iy0, inH);
                const double v00 = double(in[iy * inW + ix]);
                const double v10 = double(in[iy1 * inW + ix]);
                const double v01 = double(in[iy * inW + ix1]);
                const double v11 = double(in[iy1 * inW + ix1]);
                v = v00 * (1 - fy) * (1 - fx) + v10 * fy * (1 - fx) +
                    v01 * (1 - fy) * fx + v11 * fy * fx;
            }

            if (isByte)
            {
                const double r = std::floor(v + 0.5);
                out[y * outW + x] = T(std::min(255.0, std::max(0.0, r)));
            }
            else
            {
                out[y * outW + x] = T(v);
            }
        }
    }
    return dst;
}

} // namespace

Image zoomImageFactor(const Image& src, double scaleWidth, double scaleHeight,
                      const std::string& interpolation)
{
    if (src.empty())
        throw std::invalid_argument("zoom_image_factor: empty image");
    if (!(scaleWidth > 0.0) || !(scaleHeight > 0.0))
        throw std::invalid_argument("zoom_image_factor: scales must be > 0");
    if (interpolation != "nearest_neighbor" && interpolation != "bilinear" &&
        interpolation != "constant")
        throw std::invalid_argument(
            "zoom_image_factor: unknown interpolation '" + interpolation + "'");

    switch (src.type())
    {
    case PixelType::Byte:
        return zoomImpl<uint8_t>(src, scaleWidth, scaleHeight, interpolation);
    case PixelType::Float:
        return zoomImpl<float>(src, scaleWidth, scaleHeight, interpolation);
    case PixelType::UInt2:
        return zoomImpl<uint16_t>(src, scaleWidth, scaleHeight, interpolation);
    case PixelType::Int2:
        return zoomImpl<int16_t>(src, scaleWidth, scaleHeight, interpolation);
    case PixelType::Int1:
        return zoomImpl<int8_t>(src, scaleWidth, scaleHeight, interpolation);
    default:
        throw std::invalid_argument(
            "zoom_image_factor: unsupported pixel type");
    }
}

Image zoomImageSize(const Image& src, int width, int height,
                    const std::string& interpolation)
{
    if (src.empty())
        throw std::invalid_argument("zoom_image_size: empty image");
    if (width < 1 || height < 1)
        throw std::invalid_argument("zoom_image_size: invalid target size");
    const Image out =
        zoomImageFactor(src, double(width) / double(src.width()),
                        double(height) / double(src.height()), interpolation);
    if (out.width() != width || out.height() != height)
        throw std::runtime_error(
            "zoom_image_size: zoom_image_factor produced unexpected size");
    return out;
}

} // namespace hv
