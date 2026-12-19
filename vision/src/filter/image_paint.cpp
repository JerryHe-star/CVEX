#include "image_paint.h"

#include <algorithm>
#include <cstdint>
#include <stdexcept>

namespace hv {

namespace {

template <typename T>
Image paintGrayTyped(const Image& source, const Image& destination,
                     const Region& domain)
{
    const int W = destination.width(), H = destination.height();
    Image out = destination.clone();
    const T* src = source.plane0().ptr<T>(0);
    T* dst = out.plane0().ptr<T>(0);
    for (const Run& run : domain.runs())
    {
        if (run.row < 0 || run.row >= H)
            continue;
        const int cb = std::max(0, run.cb);
        const int ce = std::min(W - 1, run.ce);
        for (int c = cb; c <= ce; ++c)
        {
            const size_t idx = size_t(run.row) * W + size_t(c);
            dst[idx] = src[idx];
        }
    }
    return out;
}

} // namespace

Image paintGray(const Image& source, const Image& destination,
                const Region& sourceDomain)
{
    if (source.empty() || destination.empty())
        throw std::invalid_argument("paint_gray: empty image");
    if (source.width() != destination.width() ||
        source.height() != destination.height())
        throw std::invalid_argument("paint_gray: image sizes differ");
    if (source.type() != destination.type())
        throw std::invalid_argument("paint_gray: image types differ");
    switch (destination.type())
    {
    case PixelType::Byte:
        return paintGrayTyped<unsigned char>(source, destination,
                                             sourceDomain);
    case PixelType::Int1:
        return paintGrayTyped<signed char>(source, destination, sourceDomain);
    case PixelType::Int2:
        return paintGrayTyped<int16_t>(source, destination, sourceDomain);
    case PixelType::UInt2:
        return paintGrayTyped<uint16_t>(source, destination, sourceDomain);
    case PixelType::Int4:
        return paintGrayTyped<int32_t>(source, destination, sourceDomain);
    case PixelType::Float:
        return paintGrayTyped<float>(source, destination, sourceDomain);
    default:
        throw std::invalid_argument("paint_gray: unsupported image type");
    }
}

} // namespace hv
