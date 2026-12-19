#include "projective_image.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace hv {

namespace {

constexpr double kPi = 3.14159265358979323846;

struct M3
{
    double v[9];
};

bool invert3(const M3& a, M3& inv)
{
    const double a00 = a.v[0], a01 = a.v[1], a02 = a.v[2];
    const double a10 = a.v[3], a11 = a.v[4], a12 = a.v[5];
    const double a20 = a.v[6], a21 = a.v[7], a22 = a.v[8];
    const double d =
        a00 * (a11 * a22 - a12 * a21) - a01 * (a10 * a22 - a12 * a20) +
        a02 * (a10 * a21 - a11 * a20);
    if (std::fabs(d) < 1e-30)
        return false;
    const double id = 1.0 / d;
    inv.v[0] = (a11 * a22 - a12 * a21) * id;
    inv.v[1] = (a02 * a21 - a01 * a22) * id;
    inv.v[2] = (a01 * a12 - a02 * a11) * id;
    inv.v[3] = (a12 * a20 - a10 * a22) * id;
    inv.v[4] = (a00 * a22 - a02 * a20) * id;
    inv.v[5] = (a02 * a10 - a00 * a12) * id;
    inv.v[6] = (a10 * a21 - a11 * a20) * id;
    inv.v[7] = (a01 * a20 - a00 * a21) * id;
    inv.v[8] = (a00 * a11 - a01 * a10) * id;
    return true;
}

M3 parseHomography(const std::vector<double>& h)
{
    if (h.size() != 9)
        throw std::invalid_argument(
            "projective_trans_image: matrix must have 9 values");
    M3 m{};
    for (int i = 0; i < 9; ++i)
        m.v[i] = h[size_t(i)];
    return m;
}

template <typename T>
T castPixel(double v)
{
    if (std::numeric_limits<T>::is_integer)
    {
        const double lo = double(std::numeric_limits<T>::min());
        const double hi = double(std::numeric_limits<T>::max());
        v = std::max(lo, std::min(hi, std::ceil(v - 0.5)));
        return T(v);
    }
    return T(v);
}

template <typename T>
double sampleNearest(const T* in, int w, int h, double sr, double sc)
{
    int ir = int(std::ceil(sr - 0.5));
    int ic = int(std::ceil(sc - 0.5));
    ir = std::max(0, std::min(h - 1, ir));
    ic = std::max(0, std::min(w - 1, ic));
    return double(in[size_t(ir) * w + ic]);
}

template <typename T>
double sampleBilinear(const T* in, int w, int h, double sr, double sc)
{
    const int r0 = int(std::floor(sr));
    const int c0 = int(std::floor(sc));
    const double fr = sr - double(r0), fc = sc - double(c0);
    auto at = [&](int r, int c) {
        r = std::max(0, std::min(h - 1, r));
        c = std::max(0, std::min(w - 1, c));
        return double(in[size_t(r) * w + c]);
    };
    return at(r0, c0) * (1.0 - fr) * (1.0 - fc) +
           at(r0 + 1, c0) * fr * (1.0 - fc) +
           at(r0, c0 + 1) * (1.0 - fr) * fc +
           at(r0 + 1, c0 + 1) * fr * fc;
}

int adaptiveDim(const M3& m, int w, int h, bool forWidth)
{
    double maxv = -std::numeric_limits<double>::infinity();
    const double xs[2] = {-0.5, double(h) - 0.5};
    const double ys[2] = {-0.5, double(w) - 0.5};
    for (double x : xs)
        for (double y : ys)
        {
            const double qw = m.v[6] * x + m.v[7] * y + m.v[8];
            if (std::fabs(qw) < 1e-30)
                continue;
            const double qx = (m.v[0] * x + m.v[1] * y + m.v[2]) / qw;
            const double qy = (m.v[3] * x + m.v[4] * y + m.v[5]) / qw;
            maxv = std::max(maxv, forWidth ? qy : qx);
        }
    if (!std::isfinite(maxv))
        return 1;
    return std::max(1, int(std::floor(maxv)) + 1);
}

template <typename T>
Image projectiveT(const Image& src, const M3& inv, const std::string& interp,
                  int outW, int outH)
{
    const int w = src.width(), h = src.height();
    const T* in = src.plane0().ptr<T>();
    Image dst = Image::create(src.type(), outW, outH, false);
    T* out = dst.plane0().ptr<T>();
    const bool nearest = interp == "nearest_neighbor";
    for (int r = 0; r < outH; ++r)
    {
        for (int c = 0; c < outW; ++c)
        {
            const double qx = double(r) + 0.5;
            const double qy = double(c) + 0.5;
            const double pw = inv.v[6] * qx + inv.v[7] * qy + inv.v[8];
            double v = 0.0;
            if (std::fabs(pw) >= 1e-30)
            {
                const double sr =
                    (inv.v[0] * qx + inv.v[1] * qy + inv.v[2]) / pw - 0.5;
                const double sc =
                    (inv.v[3] * qx + inv.v[4] * qy + inv.v[5]) / pw - 0.5;
                const bool inside =
                    nearest
                        ? (sr >= -0.5 && sr < double(h) - 0.5 &&
                           sc >= -0.5 && sc < double(w) - 0.5)
                        : (sr >= 0.0 && sr <= double(h - 1) && sc >= 0.0 &&
                           sc <= double(w - 1));
                if (inside)
                    v = nearest ? sampleNearest(in, w, h, sr, sc)
                                : sampleBilinear(in, w, h, sr, sc);
            }
            out[size_t(r) * outW + c] = castPixel<T>(v);
        }
    }
    return dst;
}

Image projectiveRun(const Image& src, const M3& m, const std::string& interp,
                    int outW, int outH)
{
    if (src.empty())
        throw std::invalid_argument("projective_trans_image: empty image");
    if (interp != "nearest_neighbor" && interp != "bilinear")
        throw std::invalid_argument(
            "projective_trans_image: unsupported interpolation");
    M3 inv{};
    if (!invert3(m, inv))
        throw std::invalid_argument(
            "projective_trans_image: singular matrix");
    switch (src.type())
    {
    case PixelType::Byte:
        return projectiveT<uint8_t>(src, inv, interp, outW, outH);
    case PixelType::UInt2:
        return projectiveT<uint16_t>(src, inv, interp, outW, outH);
    case PixelType::Float:
        return projectiveT<float>(src, inv, interp, outW, outH);
    default:
        throw std::invalid_argument(
            "projective_trans_image: unsupported pixel type");
    }
}

} // namespace

Image projectiveTransImage(const Image& src,
                           const std::vector<double>& homMat,
                           const std::string& interpolation,
                           bool adaptImageSize, bool transformDomain)
{
    if (transformDomain)
        throw std::invalid_argument(
            "projective_trans_image: TransformDomain=true is not implemented");
    const M3 m = parseHomography(homMat);
    const int w = src.width(), h = src.height();
    const int outW = adaptImageSize ? adaptiveDim(m, w, h, true) : w;
    const int outH = adaptImageSize ? adaptiveDim(m, w, h, false) : h;
    return projectiveRun(src, m, interpolation, outW, outH);
}

Image projectiveTransImageSize(const Image& src,
                               const std::vector<double>& homMat,
                               const std::string& interpolation, int width,
                               int height, bool transformDomain)
{
    if (transformDomain)
        throw std::invalid_argument(
            "projective_trans_image_size: TransformDomain=true is not implemented");
    if (width < 1 || height < 1)
        throw std::invalid_argument(
            "projective_trans_image_size: invalid target size");
    const M3 m = parseHomography(homMat);
    return projectiveRun(src, m, interpolation, width, height);
}

} // namespace hv
