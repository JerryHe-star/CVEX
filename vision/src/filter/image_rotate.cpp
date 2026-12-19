#include "image_rotate.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>

namespace hv {

namespace {

const double kPi = 3.14159265358979323846;

double clampAndRound(double v, double lo, double hi)
{
    v = std::max(lo, std::min(hi, v));
    return std::floor(v + 0.5);
}

template <typename T>
T castValue(double v)
{
    if (std::numeric_limits<T>::is_integer)
        return T(clampAndRound(v, double(std::numeric_limits<T>::min()),
                               double(std::numeric_limits<T>::max())));
    return T(v);
}

template <typename T>
Image rotateExact(const Image& src, int turns)
{
    const int w = src.width(), h = src.height();
    const T* in = src.plane0().ptr<T>();
    int ow = w, oh = h;
    if (turns == 1 || turns == 3)
    {
        ow = h;
        oh = w;
    }
    Image dst = Image::create(src.type(), ow, oh, false);
    T* out = dst.plane0().ptr<T>();
    for (int y = 0; y < oh; ++y)
        for (int x = 0; x < ow; ++x)
        {
            int sr = 0, sc = 0;
            if (turns == 0)
            {
                sr = y;
                sc = x;
            }
            else if (turns == 1)
            {
                sr = x;
                sc = w - 1 - y;
            }
            else if (turns == 2)
            {
                sr = h - 1 - y;
                sc = w - 1 - x;
            }
            else
            {
                sr = h - 1 - x;
                sc = y;
            }
            out[size_t(y) * ow + x] = in[size_t(sr) * w + sc];
        }
    return dst;
}

template <typename T>
double sampleAt(const T* in, int w, int h, int r, int c)
{
    if (r < 0 || r >= h || c < 0 || c >= w)
        return 0.0;
    return double(in[size_t(r) * w + c]);
}

template <typename T>
Image rotateGeneral(const Image& src, double phi, const std::string& interp)
{
    const int w = src.width(), h = src.height();
    const T* in = src.plane0().ptr<T>();
    const bool nearest = interp == "nearest_neighbor";
    Image dst = Image::create(src.type(), w, h, false);
    T* out = dst.plane0().ptr<T>();
    const double cx = 0.5 * (w - 1), cy = 0.5 * (h - 1);
    const double c = std::cos(phi), s = std::sin(phi);
    for (int r = 0; r < h; ++r)
    {
        for (int col = 0; col < w; ++col)
        {
            const double dx = col - cx, dy = r - cy;
            const double sx = cx + dx * c - dy * s;
            const double sy = cy + dx * s + dy * c;
            double v = 0.0;
            if (sx >= -0.5 && sx <= w - 0.5 && sy >= -0.5 &&
                sy <= h - 0.5)
            {
                if (nearest)
                {
                    const int xi = int(std::ceil(sx - 0.5));
                    const int yi = int(std::ceil(sy - 0.5));
                    v = sampleAt(in, w, h, yi, xi);
                }
                else
                {
                    const int x0 = int(std::floor(sx));
                    const int y0 = int(std::floor(sy));
                    const double fx = sx - x0, fy = sy - y0;
                    const double p00 = sampleAt(in, w, h, y0, x0);
                    const double p10 = sampleAt(in, w, h, y0, x0 + 1);
                    const double p01 = sampleAt(in, w, h, y0 + 1, x0);
                    const double p11 =
                        sampleAt(in, w, h, y0 + 1, x0 + 1);
                    v = p00 * (1 - fx) * (1 - fy) +
                        p10 * fx * (1 - fy) + p01 * (1 - fx) * fy +
                        p11 * fx * fy;
                }
            }
            out[size_t(r) * w + col] = castValue<T>(v);
        }
    }
    return dst;
}

template <typename T>
Image rotateT(const Image& src, double phiDegrees,
              const std::string& interpolation)
{
    double a = std::fmod(phiDegrees, 360.0);
    if (a < 0.0)
        a += 360.0;
    const double q = a / 90.0;
    const int turns = int(std::llround(q));
    if (std::fabs(q - double(turns)) < 1e-12)
        return rotateExact<T>(src, turns % 4);
    return rotateGeneral<T>(src, a * kPi / 180.0, interpolation);
}

} // namespace

Image rotateImage(const Image& src, double phiDegrees,
                  const std::string& interpolation)
{
    if (src.empty())
        throw std::invalid_argument("rotate_image: empty image");
    if (interpolation != "nearest_neighbor" && interpolation != "bilinear" &&
        interpolation != "constant")
        throw std::invalid_argument(
            "rotate_image: unsupported interpolation '" + interpolation +
            "'");
    switch (src.type())
    {
    case PixelType::Byte:
        return rotateT<uint8_t>(src, phiDegrees, interpolation);
    case PixelType::Int2:
        return rotateT<int16_t>(src, phiDegrees, interpolation);
    case PixelType::UInt2:
        return rotateT<uint16_t>(src, phiDegrees, interpolation);
    case PixelType::Float:
        return rotateT<float>(src, phiDegrees, interpolation);
    default:
        throw std::invalid_argument("rotate_image: unsupported pixel type");
    }
}

} // namespace hv
