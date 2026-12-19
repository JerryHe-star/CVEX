#include "fixed_edge_filters.h"

#include <algorithm>
#include <cmath>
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

int64_t iabs64(int64_t v)
{
    return v < 0 ? -v : v;
}

void requireEdgeType(const Image& a, const char* what)
{
    if (a.empty())
        throw std::invalid_argument(std::string(what) + ": empty image");
    if (a.type() != PixelType::Byte && a.type() != PixelType::Int2 &&
        a.type() != PixelType::UInt2)
        throw std::invalid_argument(std::string(what) +
                                    ": input must be byte/int2/uint2");
}

template <typename T>
T clampNonNegative(int64_t v)
{
    if (v <= 0)
        return T(0);
    const int64_t hi = static_cast<int64_t>(std::numeric_limits<T>::max());
    return static_cast<T>(v >= hi ? hi : v);
}

template <typename T>
Image prewittAmpT(const Image& src)
{
    const int w = src.width();
    const int h = src.height();
    const T* in = src.plane0().ptr<T>();
    Image out = Image::create(src.type(), w, h, false);
    T* o = out.plane0().ptr<T>();
    for (int y = 0; y < h; ++y)
    {
        const int ym = mirror101(y - 1, h);
        const int yp = mirror101(y + 1, h);
        for (int x = 0; x < w; ++x)
        {
            const int xm = mirror101(x - 1, w);
            const int xp = mirror101(x + 1, w);
            const int64_t tl = in[size_t(ym) * w + xm];
            const int64_t tm = in[size_t(ym) * w + x];
            const int64_t tr = in[size_t(ym) * w + xp];
            const int64_t ml = in[size_t(y) * w + xm];
            const int64_t mr = in[size_t(y) * w + xp];
            const int64_t bl = in[size_t(yp) * w + xm];
            const int64_t bm = in[size_t(yp) * w + x];
            const int64_t br = in[size_t(yp) * w + xp];
            const int64_t a = (tl + tm + tr) - (bl + bm + br);
            const int64_t b = (tl + ml + bl) - (tr + mr + br);
            const int64_t r = std::max(iabs64(a), iabs64(b));
            o[size_t(y) * w + x] = clampNonNegative<T>(r / 2);
        }
    }
    return out;
}

template <typename T>
Image kirschAmpT(const Image& src)
{
    static const int masks[8][3][3] = {
        {{-3, -3, 5}, {-3, 0, 5}, {-3, -3, 5}},
        {{-3, 5, 5}, {-3, 0, 5}, {-3, -3, -3}},
        {{5, 5, 5}, {-3, 0, -3}, {-3, -3, -3}},
        {{5, 5, -3}, {5, 0, -3}, {-3, -3, -3}},
        {{5, -3, -3}, {5, 0, -3}, {5, -3, -3}},
        {{-3, -3, -3}, {5, 0, -3}, {5, 5, -3}},
        {{-3, -3, -3}, {-3, 0, -3}, {5, 5, 5}},
        {{-3, -3, -3}, {-3, 0, 5}, {-3, 5, 5}}};
    const int w = src.width();
    const int h = src.height();
    const T* in = src.plane0().ptr<T>();
    Image out = Image::create(src.type(), w, h, false);
    T* o = out.plane0().ptr<T>();
    for (int y = 0; y < h; ++y)
    {
        const int ym = mirror101(y - 1, h);
        const int yp = mirror101(y + 1, h);
        for (int x = 0; x < w; ++x)
        {
            const int xm = mirror101(x - 1, w);
            const int xp = mirror101(x + 1, w);
            const int64_t vals[3][3] = {
                {in[size_t(ym) * w + xm], in[size_t(ym) * w + x],
                 in[size_t(ym) * w + xp]},
                {in[size_t(y) * w + xm], in[size_t(y) * w + x],
                 in[size_t(y) * w + xp]},
                {in[size_t(yp) * w + xm], in[size_t(yp) * w + x],
                 in[size_t(yp) * w + xp]}};
            int64_t best = 0;
            for (int m = 0; m < 8; ++m)
            {
                int64_t s = 0;
                for (int dy = 0; dy < 3; ++dy)
                    for (int dx = 0; dx < 3; ++dx)
                        s += vals[dy][dx] * masks[m][dy][dx];
                best = std::max(best, iabs64(s));
            }
            o[size_t(y) * w + x] = clampNonNegative<T>(best / 2);
        }
    }
    return out;
}

enum class RobertsType
{
    RobertsMax,
    GradientMax,
    GradientSum
};

template <typename T>
Image robertsT(const Image& src, RobertsType type)
{
    const int w = src.width();
    const int h = src.height();
    const T* in = src.plane0().ptr<T>();
    Image out = Image::create(src.type(), w, h, false);
    T* o = out.plane0().ptr<T>();
    for (int y = 0; y < h; ++y)
    {
        const int ym = mirror101(y - 1, h);
        for (int x = 0; x < w; ++x)
        {
            const int xm = mirror101(x - 1, w);
            const int64_t A = in[size_t(ym) * w + xm];
            const int64_t B = in[size_t(ym) * w + x];
            const int64_t C = in[size_t(y) * w + xm];
            const int64_t D = in[size_t(y) * w + x];
            int64_t v = 0;
            if (type == RobertsType::RobertsMax)
                v = std::max(iabs64(A - D), iabs64(B - C));
            else
            {
                const int64_t g1 = iabs64(A + B - (C + D));
                const int64_t g2 = iabs64(A + C - (B + D));
                v = (type == RobertsType::GradientMax) ? std::max(g1, g2)
                                                       : (g1 + g2);
            }
            o[size_t(y) * w + x] = clampNonNegative<T>(v);
        }
    }
    return out;
}

} // namespace

Image prewittAmp(const Image& a)
{
    requireEdgeType(a, "prewitt_amp");
    switch (a.type())
    {
    case PixelType::Byte: return prewittAmpT<uint8_t>(a);
    case PixelType::Int2: return prewittAmpT<int16_t>(a);
    case PixelType::UInt2: return prewittAmpT<uint16_t>(a);
    default: break;
    }
    throw std::invalid_argument("prewitt_amp: unsupported pixel type");
}

namespace {

int prewittDirectionValue(int64_t a, int64_t b)
{
    if (a == 0 && b == 0)
        return 255;
    double angle = std::atan2(double(b), double(a));
    const double pi = 3.14159265358979323846;
    if (angle < 0.0)
        angle += 2.0 * pi;
    // HALCON quantizes the edge direction to 2-degree steps. The small
    // bias reproduces HALCON's integer atan2 quantization in the probes.
    const double deg = angle * 180.0 / pi;
    int v = int(std::floor((deg + 0.3) / 2.0));
    if (v < 0)
        v = 0;
    if (v > 254)
        v = 254;
    return v;
}

template <typename T>
PrewittDirResult prewittDirT(const Image& src)
{
    const int w = src.width(), h = src.height();
    const T* in = src.plane0().ptr<T>();
    PrewittDirResult out;
    out.direction = Image::create(PixelType::Direction, w, h, false);
    uint8_t* dir = out.direction.plane0().ptr<uint8_t>();
    for (int y = 0; y < h; ++y)
    {
        const int ym = mirror101(y - 1, h);
        const int yp = mirror101(y + 1, h);
        for (int x = 0; x < w; ++x)
        {
            const int xm = mirror101(x - 1, w);
            const int xp = mirror101(x + 1, w);
            const int64_t tl = in[size_t(ym) * w + xm];
            const int64_t tm = in[size_t(ym) * w + x];
            const int64_t tr = in[size_t(ym) * w + xp];
            const int64_t ml = in[size_t(y) * w + xm];
            const int64_t mr = in[size_t(y) * w + xp];
            const int64_t bl = in[size_t(yp) * w + xm];
            const int64_t bm = in[size_t(yp) * w + x];
            const int64_t br = in[size_t(yp) * w + xp];
            const int64_t a = (tl + tm + tr) - (bl + bm + br);
            const int64_t b = (tl + ml + bl) - (tr + mr + br);
            dir[size_t(y) * w + x] = uint8_t(prewittDirectionValue(a, b));
        }
    }
    out.amplitude = prewittAmp(src);
    return out;
}

} // namespace

PrewittDirResult prewittDir(const Image& a)
{
    requireEdgeType(a, "prewitt_dir");
    switch (a.type())
    {
    case PixelType::Byte: return prewittDirT<uint8_t>(a);
    case PixelType::Int2: return prewittDirT<int16_t>(a);
    case PixelType::UInt2: return prewittDirT<uint16_t>(a);
    default: break;
    }
    throw std::invalid_argument("prewitt_dir: unsupported pixel type");
}

Image kirschAmp(const Image& a)
{
    requireEdgeType(a, "kirsch_amp");
    switch (a.type())
    {
    case PixelType::Byte: return kirschAmpT<uint8_t>(a);
    case PixelType::Int2: return kirschAmpT<int16_t>(a);
    case PixelType::UInt2: return kirschAmpT<uint16_t>(a);
    default: break;
    }
    throw std::invalid_argument("kirsch_amp: unsupported pixel type");
}

Image roberts(const Image& a, const std::string& filterTypeIn)
{
    requireEdgeType(a, "roberts");
    std::string ft;
    for (char c : filterTypeIn)
        ft.push_back((c >= 'A' && c <= 'Z') ? char(c - 'A' + 'a') : c);
    RobertsType type = RobertsType::RobertsMax;
    if (ft == "roberts_max")
        type = RobertsType::RobertsMax;
    else if (ft == "gradient_max")
        type = RobertsType::GradientMax;
    else if (ft == "gradient_sum")
        type = RobertsType::GradientSum;
    else
        throw std::invalid_argument(
            "roberts: FilterType must be roberts_max/gradient_max/gradient_sum");
    switch (a.type())
    {
    case PixelType::Byte: return robertsT<uint8_t>(a, type);
    case PixelType::Int2: return robertsT<int16_t>(a, type);
    case PixelType::UInt2: return robertsT<uint16_t>(a, type);
    default: break;
    }
    throw std::invalid_argument("roberts: unsupported pixel type");
}

} // namespace hv
