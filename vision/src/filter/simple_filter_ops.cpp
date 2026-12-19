#include "simple_filter_ops.h"

#include <algorithm>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>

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

template <typename T>
Image fillInterlaceT(const Image& src, const std::string& mode)
{
    const int w = src.width(), h = src.height();
    const T* in = src.plane0().ptr<T>();
    auto avg = [&](int a, int b, int col) {
        return T((int64_t(in[size_t(a) * w + col]) +
                  int64_t(in[size_t(b) * w + col])) /
                 2);
    };
    if (mode == "rmeven" || mode == "rmodd")
    {
        const bool keepOdd = mode == "rmeven";
        int outH = 0;
        for (int r = 0; r < h; ++r)
            if (((r & 1) == 1) == keepOdd)
                ++outH;
        Image dst = Image::create(src.type(), w, outH, false);
        T* out = dst.plane0().ptr<T>();
        int y = 0;
        for (int r = 0; r < h; ++r)
        {
            if (((r & 1) == 1) != keepOdd)
                continue;
            for (int c = 0; c < w; ++c)
                out[size_t(y) * w + c] = in[size_t(r) * w + c];
            ++y;
        }
        return dst;
    }
    if (mode == "switch")
    {
        Image dst = Image::create(src.type(), w, h, false);
        T* out = dst.plane0().ptr<T>();
        for (int r = 0; r < h; ++r)
        {
            const int sr = (r + 1 < h && (r & 1) == 0) ? r + 1
                            : (r > 0 && (r & 1) == 1)   ? r - 1
                                                        : r;
            for (int c = 0; c < w; ++c)
                out[size_t(r) * w + c] = in[size_t(sr) * w + c];
        }
        return dst;
    }
    if (mode != "even" && mode != "odd")
        throw std::invalid_argument("fill_interlace: invalid Mode");
    Image dst = Image::create(src.type(), w, h, false);
    T* out = dst.plane0().ptr<T>();
    for (int r = 0; r < h; ++r)
    {
        const bool target = mode == "even" ? ((r & 1) == 0)
                                           : ((r & 1) == 1);
        const bool canAvg = target && r > 0 && r + 1 < h;
        for (int c = 0; c < w; ++c)
            out[size_t(r) * w + c] =
                canAvg ? avg(r - 1, r + 1, c) : in[size_t(r) * w + c];
    }
    return dst;
}

template <typename T>
Image bandpassT(const Image& src, const double kernel[5][5])
{
    const int w = src.width(), h = src.height();
    const T* in = src.plane0().ptr<T>();
    Image dst = Image::create(src.type(), w, h, false);
    T* out = dst.plane0().ptr<T>();
    for (int y = 0; y < h; ++y)
    {
        for (int x = 0; x < w; ++x)
        {
            double sum = 0.0;
            for (int j = -2; j <= 2; ++j)
            {
                const int yy = mirror101(y + j, h);
                for (int i = -2; i <= 2; ++i)
                {
                    const double k = kernel[j + 2][i + 2];
                    if (k == 0.0)
                        continue;
                    const int xx = mirror101(x + i, w);
                    sum += k * double(in[size_t(yy) * w + xx]);
                }
            }
            const double lo = double(std::numeric_limits<T>::min());
            const double hi = double(std::numeric_limits<T>::max());
            const double v = std::max(lo, std::min(hi, sum));
            out[size_t(y) * w + x] = T(v);
        }
    }
    return dst;
}

} // namespace

Image fillInterlace(const Image& image, const std::string& mode)
{
    if (image.empty())
        throw std::invalid_argument("fill_interlace: empty image");
    switch (image.type())
    {
    case PixelType::Byte: return fillInterlaceT<uint8_t>(image, mode);
    case PixelType::UInt2: return fillInterlaceT<uint16_t>(image, mode);
    default:
        throw std::invalid_argument("fill_interlace: unsupported pixel type");
    }
}

Image bandpassImage(const Image& image, const std::string& filterType)
{
    if (image.empty())
        throw std::invalid_argument("bandpass_image: empty image");
    if (filterType != "lines")
        throw std::invalid_argument("bandpass_image: only 'lines' is supported");
    static const double kLines[5][5] = {
        {0, -2, -2, -2, 0}, {-2, 0, 3, 0, -2}, {-2, 3, 12, 3, -2},
        {-2, 0, 3, 0, -2}, {0, -2, -2, -2, 0}};
    switch (image.type())
    {
    case PixelType::Byte: return bandpassT<uint8_t>(image, kLines);
    case PixelType::UInt2: return bandpassT<uint16_t>(image, kLines);
    default:
        throw std::invalid_argument("bandpass_image: unsupported pixel type");
    }
}

} // namespace hv
