#include "image_stat_filters.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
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

void oddMask(int& w, int& h, const char* what)
{
    if (w <= 0 || h <= 0)
        throw std::invalid_argument(std::string(what) + ": invalid mask size");
    if ((w & 1) == 0)
        ++w;
    if ((h & 1) == 0)
        ++h;
}

template <typename T>
T clampValue(double v)
{
    const double lo = double(std::numeric_limits<T>::lowest());
    const double hi = double(std::numeric_limits<T>::max());
    if (v < lo)
        return std::numeric_limits<T>::lowest();
    if (v > hi)
        return std::numeric_limits<T>::max();
    return static_cast<T>(v);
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
        throw std::invalid_argument(
            "image statistics filter: unsupported pixel type");
    }
}

template <typename T>
Image deviationType(const Image& src, int width, int height)
{
    const int W = src.width(), H = src.height();
    const int rx = width / 2, ry = height / 2;
    const double n = double(width) * double(height);
    const T* in = src.plane0().ptr<T>();
    Image dst = Image::create(src.type(), W, H, false);
    T* out = dst.plane0().ptr<T>();
    for (int y = 0; y < H; ++y)
    {
        for (int x = 0; x < W; ++x)
        {
            double sum = 0.0;
            for (int j = 0; j < height; ++j)
            {
                const int yy = mirror101(y + j - ry, H);
                const T* row = in + size_t(yy) * W;
                for (int i = 0; i < width; ++i)
                    sum += double(row[mirror101(x + i - rx, W)]);
            }
            const double mean = sum / n;
            double ss = 0.0;
            for (int j = 0; j < height; ++j)
            {
                const int yy = mirror101(y + j - ry, H);
                const T* row = in + size_t(yy) * W;
                for (int i = 0; i < width; ++i)
                {
                    const double d =
                        double(row[mirror101(x + i - rx, W)]) - mean;
                    ss += d * d;
                }
            }
            const double sigma = n > 0.0 ? std::sqrt(ss / n) : 0.0;
            out[size_t(y) * W + x] =
                clampValue<T>(double(std::lround(sigma * 2.0)));
        }
    }
    return dst;
}

} // namespace

Image highpassImage(const Image& src, int width, int height)
{
    if (src.empty())
        throw std::invalid_argument("highpass_image: empty image");
    if (src.type() != PixelType::Byte && src.type() != PixelType::UInt2)
        throw std::invalid_argument(
            "highpass_image: input must be byte or uint2");
    if (width < 3 || (width & 1) == 0 || height < 3 || (height & 1) == 0)
        throw std::invalid_argument(
            "highpass_image: Width and Height must be odd and >= 3");
    const int W = src.width(), H = src.height();
    const int rx = width / 2, ry = height / 2;
    const int64_t area = int64_t(width) * height;
    Image dst = Image::create(src.type(), W, H, false);
    if (src.type() == PixelType::Byte)
    {
        const uint8_t* in = src.plane0().ptr<uint8_t>();
        uint8_t* out = dst.plane0().ptr<uint8_t>();
        for (int y = 0; y < H; ++y)
            for (int x = 0; x < W; ++x)
            {
                int64_t sum = 0;
                for (int j = 0; j < height; ++j)
                {
                    const int yy = mirror101(y + j - ry, H);
                    const uint8_t* row = in + size_t(yy) * W;
                    for (int i = 0; i < width; ++i)
                        sum += row[mirror101(x + i - rx, W)];
                }
                const int mean = int((sum + area / 2) / area);
                const int v = int(in[size_t(y) * W + x]) - mean + 128;
                out[size_t(y) * W + x] =
                    uint8_t(std::max(0, std::min(255, v)));
            }
        return dst;
    }
    else
    {
        const uint16_t* in = src.plane0().ptr<uint16_t>();
        uint16_t* out = dst.plane0().ptr<uint16_t>();
        for (int y = 0; y < H; ++y)
            for (int x = 0; x < W; ++x)
            {
                int64_t sum = 0;
                for (int j = 0; j < height; ++j)
                {
                    const int yy = mirror101(y + j - ry, H);
                    const uint16_t* row = in + size_t(yy) * W;
                    for (int i = 0; i < width; ++i)
                        sum += row[mirror101(x + i - rx, W)];
                }
                const int mean = int((sum + area / 2) / area);
                const int64_t v =
                    int64_t(in[size_t(y) * W + x]) - mean + 32767;
                out[size_t(y) * W + x] =
                    uint16_t(std::max<int64_t>(
                        0, std::min<int64_t>(65535, v)));
            }
        return dst;
    }
}

Image deviationImage(const Image& src, int width, int height)
{
    if (src.empty())
        throw std::invalid_argument("deviation_image: empty image");
    oddMask(width, height, "deviation_image");
    switch (src.type())
    {
    case PixelType::Byte:
        return deviationType<uint8_t>(src, width, height);
    case PixelType::Int2:
        return deviationType<int16_t>(src, width, height);
    case PixelType::UInt2:
        return deviationType<uint16_t>(src, width, height);
    case PixelType::Int4:
        return deviationType<int32_t>(src, width, height);
    case PixelType::Float:
    {
        const int W = src.width(), H = src.height();
        const int rx = width / 2, ry = height / 2;
        const double n = double(width) * double(height);
        const float* in = src.plane0().ptr<float>();
        Image dst = Image::create(PixelType::Float, W, H, false);
        float* out = dst.plane0().ptr<float>();
        for (int y = 0; y < H; ++y)
            for (int x = 0; x < W; ++x)
            {
                double sum = 0.0;
                for (int j = 0; j < height; ++j)
                {
                    const int yy = mirror101(y + j - ry, H);
                    const float* row = in + size_t(yy) * W;
                    for (int i = 0; i < width; ++i)
                        sum += row[mirror101(x + i - rx, W)];
                }
                const double mean = sum / n;
                double ss = 0.0;
                for (int j = 0; j < height; ++j)
                {
                    const int yy = mirror101(y + j - ry, H);
                    const float* row = in + size_t(yy) * W;
                    for (int i = 0; i < width; ++i)
                    {
                        const double d =
                            double(row[mirror101(x + i - rx, W)]) - mean;
                        ss += d * d;
                    }
                }
                out[size_t(y) * W + x] =
                    float((n > 0.0 ? std::sqrt(ss / n) : 0.0) * 2.0);
            }
        return dst;
    }
    default:
        throw std::invalid_argument(
            "deviation_image: unsupported pixel type");
    }
}

Image entropyImage(const Image& src, int width, int height)
{
    if (src.empty())
        throw std::invalid_argument("entropy_image: empty image");
    if (src.type() != PixelType::Byte)
        throw std::invalid_argument("entropy_image: input must be byte");
    oddMask(width, height, "entropy_image");
    const int W = src.width(), H = src.height();
    const int rx = width / 2, ry = height / 2;
    const double n = double(width) * double(height);
    const uint8_t* in = src.plane0().ptr<uint8_t>();
    Image dst = Image::create(PixelType::Byte, W, H, false);
    uint8_t* out = dst.plane0().ptr<uint8_t>();
    std::vector<int> hist(256);
    for (int y = 0; y < H; ++y)
        for (int x = 0; x < W; ++x)
        {
            std::fill(hist.begin(), hist.end(), 0);
            for (int j = 0; j < height; ++j)
            {
                const int yy = mirror101(y + j - ry, H);
                const uint8_t* row = in + size_t(yy) * W;
                for (int i = 0; i < width; ++i)
                    ++hist[row[mirror101(x + i - rx, W)]];
            }
            double e = 0.0;
            for (int k = 0; k < 256; ++k)
                if (hist[k] > 0)
                {
                    const double p = double(hist[k]) / n;
                    e -= p * std::log2(p);
                }
            const long v = std::lround(e * 32.0) - 1;
            out[size_t(y) * W + x] =
                uint8_t(std::max<long>(0, std::min<long>(255, v)));
        }
    return dst;
}

Image lutTrans(const Image& src, const std::vector<int>& lut)
{
    if (src.empty())
        throw std::invalid_argument("lut_trans: empty image");
    const int W = src.width(), H = src.height();
    if (src.type() == PixelType::Byte)
    {
        if (lut.size() != 256)
            throw std::invalid_argument(
                "lut_trans: byte image requires a 256-entry LUT");
        const uint8_t* in = src.plane0().ptr<uint8_t>();
        Image dst = Image::create(PixelType::Byte, W, H, false);
        uint8_t* out = dst.plane0().ptr<uint8_t>();
        for (size_t i = 0; i < size_t(W) * H; ++i)
            out[i] = uint8_t(std::max(0, std::min(255, lut[in[i]])));
        return dst;
    }
    if (src.type() == PixelType::Int2)
    {
        if (lut.size() < 256 || lut.size() > 65536 ||
            (lut.size() > 32768 && lut.size() != 65536))
            throw std::invalid_argument(
                "lut_trans: int2 LUT must be 256..32768 entries or 65536");
        const int16_t* in = src.plane0().ptr<int16_t>();
        Image dst = Image::create(PixelType::Int2, W, H, false);
        int16_t* out = dst.plane0().ptr<int16_t>();
        for (size_t i = 0; i < size_t(W) * H; ++i)
        {
            const int g = in[i];
            int v = 0;
            if (lut.size() == 65536)
                v = lut[size_t(g + 32768)];
            else if (g >= 0 && size_t(g) < lut.size())
                v = lut[size_t(g)];
            out[i] = int16_t(std::max(-32768, std::min(32767, v)));
        }
        return dst;
    }
    if (src.type() == PixelType::UInt2)
    {
        if (lut.size() < 256 || lut.size() > 65536)
            throw std::invalid_argument(
                "lut_trans: uint2 LUT must have 256..65536 entries");
        const uint16_t* in = src.plane0().ptr<uint16_t>();
        Image dst = Image::create(PixelType::UInt2, W, H, false);
        uint16_t* out = dst.plane0().ptr<uint16_t>();
        for (size_t i = 0; i < size_t(W) * H; ++i)
        {
            const size_t g = in[i];
            const int v = g < lut.size() ? lut[g] : 0;
            out[i] = uint16_t(std::max(0, std::min(65535, v)));
        }
        return dst;
    }
    throw std::invalid_argument(
        "lut_trans: input must be byte, int2 or uint2");
}

} // namespace hv
