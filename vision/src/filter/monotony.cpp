#include "monotony.h"

#include <cstdint>
#include <stdexcept>

namespace hv {

namespace {

template <typename T>
Image monotonyTyped(const Image& src)
{
    const int W = src.width(), H = src.height();
    const T* in = src.plane0().ptr<T>(0);
    Image out = Image::create(src.type(), W, H, true);
    T* dst = out.plane0().ptr<T>(0);
    for (int r = 1; r + 1 < H; ++r)
        for (int c = 1; c + 1 < W; ++c)
        {
            const T cur = in[size_t(r) * W + size_t(c)];
            int count = 0;
            for (int dr = -1; dr <= 1; ++dr)
                for (int dc = -1; dc <= 1; ++dc)
                {
                    if (dr == 0 && dc == 0)
                        continue;
                    const T v = in[size_t(r + dr) * W + size_t(c + dc)];
                    if (v < cur)
                        ++count;
                }
            dst[size_t(r) * W + size_t(c)] = T(count);
        }
    return out;
}

} // namespace

Image monotony(const Image& image)
{
    if (image.empty())
        throw std::invalid_argument("monotony: empty image");
    switch (image.type())
    {
    case PixelType::Byte:
        return monotonyTyped<unsigned char>(image);
    case PixelType::Int2:
        return monotonyTyped<int16_t>(image);
    case PixelType::UInt2:
        return monotonyTyped<uint16_t>(image);
    default:
        throw std::invalid_argument(
            "monotony: only byte/int2/uint2 images are supported");
    }
}

} // namespace hv
