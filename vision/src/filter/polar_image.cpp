#include "polar_image.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>

namespace hv {

namespace {

const double kTwoPi = 6.28318530717958647692;

template <typename T>
T castPixel(double v)
{
    if (std::numeric_limits<T>::is_integer)
    {
        const double lo = double(std::numeric_limits<T>::min());
        const double hi = double(std::numeric_limits<T>::max());
        v = std::max(lo, std::min(hi, std::floor(v + 0.5)));
        return T(v);
    }
    return T(v);
}

template <typename T>
Image polarExtT(const Image& src, double row, double column,
                double angleStart, double angleEnd, double radiusStart,
                double radiusEnd, int width, int height,
                const std::string& interp)
{
    const int w = src.width(), h = src.height();
    const T* in = src.plane0().ptr<T>();
    Image dst = Image::create(src.type(), width, height, false);
    T* out = dst.plane0().ptr<T>();
    const bool nearest = interp == "nearest_neighbor";
    for (int i = 0; i < height; ++i)
    {
        const double rv = height > 1 ? double(i) / double(height - 1) : 0.0;
        const double radius = radiusStart + rv * (radiusEnd - radiusStart);
        for (int j = 0; j < width; ++j)
        {
            const double av = width > 1 ? double(j) / double(width - 1) : 0.0;
            const double angle = angleStart + av * (angleEnd - angleStart);
            const double sr = row - radius * std::sin(angle);
            const double sc = column + radius * std::cos(angle);
            double v = 0.0;
            const double kEps = 1e-9;
            if (nearest)
            {
                if (sr >= -0.5 - kEps && sr < double(h) - 0.5 &&
                    sc >= -0.5 - kEps && sc < double(w) - 0.5)
                {
                    int ir = int(std::floor(sr + 0.5 + kEps));
                    int ic = int(std::floor(sc + 0.5 + kEps));
                    ir = std::max(0, std::min(h - 1, ir));
                    ic = std::max(0, std::min(w - 1, ic));
                    v = double(in[size_t(ir) * w + ic]);
                }
            }
            else
            {
                if (sr >= -kEps && sr < double(h - 1) - kEps &&
                    sc >= -kEps && sc < double(w - 1) - kEps)
                {
                    double sr2 = std::max(0.0, sr);
                    double sc2 = std::max(0.0, sc);
                    const int r0 = int(std::floor(sr2));
                    const int c0 = int(std::floor(sc2));
                    const double fr = sr2 - double(r0);
                    const double fc = sc2 - double(c0);
                    const double v00 = double(in[size_t(r0) * w + c0]);
                    const double v01 =
                        double(in[size_t(r0) * w + c0 + 1]);
                    const double v10 =
                        double(in[size_t(r0 + 1) * w + c0]);
                    const double v11 =
                        double(in[size_t(r0 + 1) * w + c0 + 1]);
                    v = v00 * (1.0 - fr) * (1.0 - fc) +
                        v01 * (1.0 - fr) * fc +
                        v10 * fr * (1.0 - fc) + v11 * fr * fc;
                }
            }
            out[size_t(i) * width + j] = castPixel<T>(v);
        }
    }
    return dst;
}

template <typename T>
Image polarInvT(const Image& src, double row, double column,
                double angleStart, double angleEnd, double radiusStart,
                double radiusEnd, int width, int height,
                const std::string& interp)
{
    const int pw = src.width(), ph = src.height();
    const T* in = src.plane0().ptr<T>();
    Image dst = Image::create(src.type(), width, height, false);
    T* out = dst.plane0().ptr<T>();
    const bool nearest = interp == "nearest_neighbor";
    const double span = angleEnd - angleStart;
    const double absSpan = std::fabs(span);
    const bool fullCircle = absSpan >= kTwoPi - 1e-12;
    const double lo = std::min(angleStart, angleEnd);
    const double hi = std::max(angleStart, angleEnd);
    const double rSpan = radiusEnd - radiusStart;
    for (int r = 0; r < height; ++r)
    {
        for (int c = 0; c < width; ++c)
        {
            const double dx = double(c) - column;
            const double dy = double(r) - row;
            const double radius = std::hypot(dx, dy);
            double a = std::atan2(-dy, dx);
            while (a < lo - 1e-12)
                a += kTwoPi;
            while (a >= lo + kTwoPi - 1e-12)
                a -= kTwoPi;
            bool angleOk = true;
            if (!fullCircle)
                angleOk = a >= lo - 1e-12 && a <= hi + 1e-12;
            if (!angleOk || std::fabs(span) < 1e-15)
            {
                out[size_t(r) * width + c] = T(0);
                continue;
            }
            const double pr =
                std::fabs(rSpan) < 1e-15
                    ? 0.0
                    : (radius - radiusStart) / rSpan * double(ph - 1);
            const double pc = (a - angleStart) / span * double(pw - 1);
            double v = 0.0;
            if (nearest)
            {
                const double kEps = 1e-9;
                int ir = int(std::floor(pr + 0.5 + kEps));
                int ic = int(std::floor(pc + 0.5 + kEps));
                if (fullCircle && ic == pw - 1)
                    ic = 0;
                if (ir >= 0 && ir < ph && ic >= 0 && ic < pw)
                    v = double(in[size_t(ir) * pw + ic]);
            }
            else
            {
                if (pr >= 0.0 && pr < double(ph - 1) && pc >= 0.0 &&
                    pc < double(pw - 1))
                {
                    const int r0 = int(std::floor(pr));
                    const int c0 = int(std::floor(pc));
                    const double fr = pr - double(r0);
                    const double fc = pc - double(c0);
                    const double v00 = double(in[size_t(r0) * pw + c0]);
                    const double v01 =
                        double(in[size_t(r0) * pw + c0 + 1]);
                    const double v10 =
                        double(in[size_t(r0 + 1) * pw + c0]);
                    const double v11 =
                        double(in[size_t(r0 + 1) * pw + c0 + 1]);
                    v = v00 * (1.0 - fr) * (1.0 - fc) +
                        v01 * (1.0 - fr) * fc +
                        v10 * fr * (1.0 - fc) + v11 * fr * fc;
                }
            }
            out[size_t(r) * width + c] = castPixel<T>(v);
        }
    }
    return dst;
}

} // namespace

Image polarTransImageExt(const Image& src, double row, double column,
                         double angleStart, double angleEnd,
                         double radiusStart, double radiusEnd, int width,
                         int height, const std::string& interpolation)
{
    if (src.empty())
        throw std::invalid_argument("polar_trans_image_ext: empty image");
    if (width < 1 || height < 1)
        throw std::invalid_argument(
            "polar_trans_image_ext: invalid target size");
    if (interpolation != "nearest_neighbor" && interpolation != "bilinear")
        throw std::invalid_argument(
            "polar_trans_image_ext: unsupported interpolation");
    switch (src.type())
    {
    case PixelType::Byte:
        return polarExtT<uint8_t>(src, row, column, angleStart, angleEnd,
                                  radiusStart, radiusEnd, width, height,
                                  interpolation);
    case PixelType::Int2:
        return polarExtT<int16_t>(src, row, column, angleStart, angleEnd,
                                  radiusStart, radiusEnd, width, height,
                                  interpolation);
    case PixelType::UInt2:
        return polarExtT<uint16_t>(src, row, column, angleStart, angleEnd,
                                   radiusStart, radiusEnd, width, height,
                                   interpolation);
    case PixelType::Float:
        return polarExtT<float>(src, row, column, angleStart, angleEnd,
                                radiusStart, radiusEnd, width, height,
                                interpolation);
    default:
        throw std::invalid_argument(
            "polar_trans_image_ext: unsupported pixel type");
    }
}

Image polarTransImageInv(const Image& src, double row, double column,
                         double angleStart, double angleEnd,
                         double radiusStart, double radiusEnd, int width,
                         int height, const std::string& interpolation)
{
    if (src.empty())
        throw std::invalid_argument("polar_trans_image_inv: empty image");
    if (width < 1 || height < 1)
        throw std::invalid_argument(
            "polar_trans_image_inv: invalid target size");
    if (interpolation != "nearest_neighbor" && interpolation != "bilinear")
        throw std::invalid_argument(
            "polar_trans_image_inv: unsupported interpolation");
    switch (src.type())
    {
    case PixelType::Byte:
        return polarInvT<uint8_t>(src, row, column, angleStart, angleEnd,
                                  radiusStart, radiusEnd, width, height,
                                  interpolation);
    case PixelType::Int2:
        return polarInvT<int16_t>(src, row, column, angleStart, angleEnd,
                                  radiusStart, radiusEnd, width, height,
                                  interpolation);
    case PixelType::UInt2:
        return polarInvT<uint16_t>(src, row, column, angleStart, angleEnd,
                                   radiusStart, radiusEnd, width, height,
                                   interpolation);
    case PixelType::Float:
        return polarInvT<float>(src, row, column, angleStart, angleEnd,
                                radiusStart, radiusEnd, width, height,
                                interpolation);
    default:
        throw std::invalid_argument(
            "polar_trans_image_inv: unsupported pixel type");
    }
}

} // namespace hv
