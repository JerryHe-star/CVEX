#include "image_enhancement.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <initializer_list>
#include <limits>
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

std::string lowerCopy(std::string s)
{
    for (char& c : s)
    {
        if (c >= 'A' && c <= 'Z')
            c = char(c - 'A' + 'a');
    }
    return s;
}

void checkMask(int& w, int& h, const char* what)
{
    if (w <= 0 || h <= 0)
        throw std::invalid_argument(std::string(what) +
                                    ": mask size must be > 0");
    if ((w & 1) == 0)
        ++w;
    if ((h & 1) == 0)
        ++h;
}

bool InList(PixelType t, std::initializer_list<PixelType> list)
{
    for (PixelType x : list)
        if (t == x)
            return true;
    return false;
}

// 快速 box 均值（镜像边界，mask 偶数按 +1）。输出为整数均值（round-half-up），
// 支持 byte/int2/uint2。
template <typename T>
std::vector<int> boxMeanIntT(const Image& src, int mw, int mh)
{
    const int w = src.width();
    const int h = src.height();
    const size_t n = static_cast<size_t>(w) * size_t(h);
    const int rx = mw / 2;
    const int ry = mh / 2;
    const int64_t area = int64_t(mw) * mh;
    const T* in = src.plane0().ptr<T>();
    std::vector<int64_t> hsum(n);
    std::vector<int64_t> pref(static_cast<size_t>(w + 2 * rx + 1));
    for (int y = 0; y < h; ++y)
    {
        const T* row = in + size_t(y) * w;
        pref[0] = 0;
        for (int j = 0; j < w + 2 * rx; ++j)
            pref[size_t(j) + 1] = pref[size_t(j)] + row[mirror101(j - rx, w)];
        for (int x = 0; x < w; ++x)
            hsum[size_t(y) * w + x] = pref[size_t(x + 2 * rx + 1)] - pref[size_t(x)];
    }
    std::vector<int> out(n);
    std::vector<int64_t> vpref(static_cast<size_t>(h + 2 * ry + 1));
    for (int x = 0; x < w; ++x)
    {
        vpref[0] = 0;
        for (int j = 0; j < h + 2 * ry; ++j)
            vpref[size_t(j) + 1] =
                vpref[size_t(j)] + hsum[size_t(mirror101(j - ry, h)) * w + x];
        for (int y = 0; y < h; ++y)
        {
            const int64_t sum =
                vpref[size_t(y + 2 * ry + 1)] - vpref[size_t(y)];
            out[size_t(y) * w + x] = static_cast<int>(
                std::floor(static_cast<double>(sum) / static_cast<double>(area) +
                           0.5));
        }
    }
    return out;
}

std::vector<int> boxMeanInt(const Image& src, int mw, int mh, const char* what)
{
    checkMask(mw, mh, what);
    switch (src.type())
    {
    case PixelType::Byte: return boxMeanIntT<uint8_t>(src, mw, mh);
    case PixelType::Int2: return boxMeanIntT<int16_t>(src, mw, mh);
    case PixelType::UInt2: return boxMeanIntT<uint16_t>(src, mw, mh);
    default: break;
    }
    throw std::invalid_argument(std::string(what) +
                                ": input must be byte/int2/uint2");
}

template <typename T>
T clipValue(double v)
{
    const double lo = static_cast<double>(std::numeric_limits<T>::lowest());
    const double hi = static_cast<double>(std::numeric_limits<T>::max());
    const double r = std::floor(v + 0.5);
    if (r <= lo)
        return std::numeric_limits<T>::lowest();
    if (r >= hi)
        return std::numeric_limits<T>::max();
    return static_cast<T>(r);
}

template <typename T>
Image emphasizeT(const Image& src, const std::vector<int>& means, double factor)
{
    const int w = src.width();
    const int h = src.height();
    const size_t n = static_cast<size_t>(w) * size_t(h);
    const T* in = src.plane0().ptr<T>();
    Image out = Image::create(src.type(), w, h, false);
    T* o = out.plane0().ptr<T>();
    for (size_t i = 0; i < n; ++i)
    {
        const double base = static_cast<double>(in[i]);
        const double delta = (base - static_cast<double>(means[i])) * factor;
        o[i] = clipValue<T>(base + delta);
    }
    return out;
}

template <typename T>
Image illuminateT(const Image& src, const std::vector<int>& means,
                  double factor, int val)
{
    const int w = src.width();
    const int h = src.height();
    const size_t n = static_cast<size_t>(w) * size_t(h);
    const T* in = src.plane0().ptr<T>();
    Image out = Image::create(src.type(), w, h, false);
    T* o = out.plane0().ptr<T>();
    for (size_t i = 0; i < n; ++i)
    {
        const double base = static_cast<double>(in[i]);
        const double delta =
            (static_cast<double>(val) - static_cast<double>(means[i])) * factor;
        o[i] = clipValue<T>(base + delta);
    }
    return out;
}

void requireType(const Image& a, const char* what,
                 std::initializer_list<PixelType> allowed)
{
    if (a.empty())
        throw std::invalid_argument(std::string(what) + ": empty image");
    if (!InList(a.type(), allowed))
        throw std::invalid_argument(std::string(what) +
                                    ": unsupported pixel type");
}

double pixelAsDouble(const Image& a, size_t i)
{
    switch (a.type())
    {
    case PixelType::Byte: return a.plane0().ptr<uint8_t>()[i];
    case PixelType::Int1: return a.plane0().ptr<int8_t>()[i];
    case PixelType::Int2: return a.plane0().ptr<int16_t>()[i];
    case PixelType::UInt2: return a.plane0().ptr<uint16_t>()[i];
    case PixelType::Int4: return a.plane0().ptr<int32_t>()[i];
    case PixelType::Float: return a.plane0().ptr<float>()[i];
    default: return 0.0;
    }
}

template <typename T>
Image mirrorT(const Image& src, const std::string& mode)
{
    const int w = src.width();
    const int h = src.height();
    const T* in = src.plane0().ptr<T>();
    if (mode == "diagonal")
    {
        const int ow = h;
        const int oh = w;
        Image out = Image::create(src.type(), ow, oh, false);
        T* o = out.plane0().ptr<T>();
        for (int y = 0; y < oh; ++y)
            for (int x = 0; x < ow; ++x)
                o[size_t(y) * ow + x] = in[size_t(x) * w + y];
        return out;
    }
    Image out = Image::create(src.type(), w, h, false);
    T* o = out.plane0().ptr<T>();
    if (mode == "row")
    {
        for (int y = 0; y < h; ++y)
            for (int x = 0; x < w; ++x)
                o[size_t(y) * w + x] = in[size_t(h - 1 - y) * w + x];
    }
    else
    {
        for (int y = 0; y < h; ++y)
            for (int x = 0; x < w; ++x)
                o[size_t(y) * w + x] = in[size_t(y) * w + (w - 1 - x)];
    }
    return out;
}

} // namespace

Image scaleImageMax(const Image& a)
{
    requireType(a, "scale_image_max",
                {PixelType::Byte, PixelType::Int2, PixelType::UInt2,
                 PixelType::Int4, PixelType::Float});
    cv::Mat d;
    a.plane0().convertTo(d, CV_64F);
    const double* D = d.ptr<double>();
    const size_t n = static_cast<size_t>(a.width()) * size_t(a.height());
    double mn = D[0];
    double mx = D[0];
    for (size_t i = 1; i < n; ++i)
    {
        if (D[i] < mn)
            mn = D[i];
        if (D[i] > mx)
            mx = D[i];
    }
    Image out = Image::create(PixelType::Byte, a.width(), a.height(), false);
    uint8_t* o = out.plane0().ptr<uint8_t>();
    if (mx == mn)
    {
        std::fill(o, o + n, uint8_t(128));
        return out;
    }
    const double inv = 255.0 / (mx - mn);
    for (size_t i = 0; i < n; ++i)
    {
        double v = (D[i] - mn) * inv;
        if (v <= 0.0)
            o[i] = 0;
        else if (v >= 255.0)
            o[i] = 255;
        else
            o[i] = static_cast<uint8_t>(std::floor(v + 0.5));
    }
    return out;
}

Image equHistoImage(const Image& a)
{
    requireType(a, "equ_histo_image",
                {PixelType::Byte, PixelType::UInt2});
    const int w = a.width();
    const int h = a.height();
    const size_t n = static_cast<size_t>(w) * size_t(h);
    if (a.type() == PixelType::Byte)
    {
        std::vector<uint64_t> hist(256, 0);
        const uint8_t* p = a.plane0().ptr<uint8_t>();
        for (size_t i = 0; i < n; ++i)
            ++hist[p[i]];
        std::vector<uint8_t> map(256);
        uint64_t cum = 0;
        for (int g = 0; g < 256; ++g)
        {
            cum += hist[g];
            map[g] = static_cast<uint8_t>(std::floor(
                static_cast<double>(cum) * 255.0 / static_cast<double>(n) +
                0.5));
        }
        Image out = Image::create(PixelType::Byte, w, h, false);
        uint8_t* o = out.plane0().ptr<uint8_t>();
        for (size_t i = 0; i < n; ++i)
            o[i] = map[p[i]];
        return out;
    }
    std::vector<uint64_t> hist(65536, 0);
    const uint16_t* p = a.plane0().ptr<uint16_t>();
    for (size_t i = 0; i < n; ++i)
        ++hist[p[i]];
    std::vector<uint16_t> map(65536);
    uint64_t cum = 0;
    for (int g = 0; g < 65536; ++g)
    {
        cum += hist[g];
        map[g] = static_cast<uint16_t>(std::floor(
            static_cast<double>(cum) * 65535.0 / static_cast<double>(n) + 0.5));
    }
    Image out = Image::create(PixelType::UInt2, w, h, false);
    uint16_t* o = out.plane0().ptr<uint16_t>();
    for (size_t i = 0; i < n; ++i)
        o[i] = map[p[i]];
    return out;
}

Image emphasizeImage(const Image& a, int maskWidth, int maskHeight,
                     double factor)
{
    requireType(a, "emphasize",
                {PixelType::Byte, PixelType::Int2, PixelType::UInt2});
    const std::vector<int> means =
        boxMeanInt(a, maskWidth, maskHeight, "emphasize");
    switch (a.type())
    {
    case PixelType::Byte: return emphasizeT<uint8_t>(a, means, factor);
    case PixelType::Int2: return emphasizeT<int16_t>(a, means, factor);
    case PixelType::UInt2: return emphasizeT<uint16_t>(a, means, factor);
    default: break;
    }
    throw std::invalid_argument("emphasize: unsupported pixel type");
}

Image illuminateImage(const Image& a, int maskWidth, int maskHeight,
                      double factor)
{
    requireType(a, "illuminate",
                {PixelType::Byte, PixelType::Int2, PixelType::UInt2});
    const std::vector<int> means =
        boxMeanInt(a, maskWidth, maskHeight, "illuminate");
    int val = 128;
    if (a.type() != PixelType::Byte)
    {
        const size_t n = static_cast<size_t>(a.width()) * size_t(a.height());
        double sum = 0.0;
        for (size_t i = 0; i < n; ++i)
            sum += pixelAsDouble(a, i);
        val = static_cast<int>(std::floor(sum / static_cast<double>(n) + 0.5));
    }
    switch (a.type())
    {
    case PixelType::Byte: return illuminateT<uint8_t>(a, means, factor, val);
    case PixelType::Int2: return illuminateT<int16_t>(a, means, factor, val);
    case PixelType::UInt2: return illuminateT<uint16_t>(a, means, factor, val);
    default: break;
    }
    throw std::invalid_argument("illuminate: unsupported pixel type");
}

Image mirrorImage(const Image& a, const std::string& modeIn)
{
    requireType(a, "mirror_image",
                {PixelType::Byte, PixelType::Int2, PixelType::UInt2,
                 PixelType::Int4, PixelType::Float});
    const std::string mode = lowerCopy(modeIn.empty() ? "row" : modeIn);
    if (mode != "row" && mode != "column" && mode != "diagonal")
        throw std::invalid_argument(
            "mirror_image: Mode must be row/column/diagonal");
    switch (a.type())
    {
    case PixelType::Byte: return mirrorT<uint8_t>(a, mode);
    case PixelType::Int2: return mirrorT<int16_t>(a, mode);
    case PixelType::UInt2: return mirrorT<uint16_t>(a, mode);
    case PixelType::Int4: return mirrorT<int32_t>(a, mode);
    case PixelType::Float: return mirrorT<float>(a, mode);
    default: break;
    }
    throw std::invalid_argument("mirror_image: unsupported pixel type");
}

} // namespace hv
