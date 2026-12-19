#include "affine_image.h"

#include "hom_mat2d.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace hv {

namespace {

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
double sampleNearest(const T* in, int w, int h, double sx, double sy)
{
    int ix = int(std::floor(sx + 0.5));
    int iy = int(std::floor(sy + 0.5));
    ix = std::max(0, std::min(w - 1, ix));
    iy = std::max(0, std::min(h - 1, iy));
    return double(in[size_t(iy) * w + ix]);
}

template <typename T>
double sampleBilinearClamp(const T* in, int w, int h, double sx, double sy)
{
    const int x0 = int(std::floor(sx));
    const int y0 = int(std::floor(sy));
    const double fx = sx - double(x0), fy = sy - double(y0);
    auto at = [&](int x, int y) {
        x = std::max(0, std::min(w - 1, x));
        y = std::max(0, std::min(h - 1, y));
        return double(in[size_t(y) * w + x]);
    };
    return at(x0, y0) * (1.0 - fx) * (1.0 - fy) +
           at(x0 + 1, y0) * fx * (1.0 - fy) +
           at(x0, y0 + 1) * (1.0 - fx) * fy +
           at(x0 + 1, y0 + 1) * fx * fy;
}

int adaptiveDimension(const std::vector<double>& m, int w, int h, bool forWidth)
{
    double maxv = -std::numeric_limits<double>::infinity();
    const double edges[4][2] = {{-0.5, -0.5},
                                {-0.5, double(w) - 0.5},
                                {double(h) - 0.5, -0.5},
                                {double(h) - 0.5, double(w) - 0.5}};
    for (const auto& e : edges)
    {
        const double xr = e[0], yc = e[1];
        const double qx = m[0] * xr + m[1] * yc + m[2];
        const double qy = m[3] * xr + m[4] * yc + m[5];
        maxv = std::max(maxv, forWidth ? qy : qx);
    }
    return std::max(1, int(std::floor(maxv)) + 1);
}

template <typename T>
Image affineT(const Image& src, const std::vector<double>& homMat,
              const std::string& interpolation, int outW, int outH)
{
    if (interpolation != "nearest_neighbor" && interpolation != "bilinear" &&
        interpolation != "constant")
        throw std::invalid_argument(
            "affine_trans_image: unsupported interpolation");
    const std::vector<double> inv = homMat2dInvert(homMat);
    const int w = src.width(), h = src.height();
    const T* in = src.plane0().ptr<T>();
    Image dst = Image::create(src.type(), outW, outH, false);
    T* out = dst.plane0().ptr<T>();
    const bool nearest = interpolation == "nearest_neighbor";
    for (int r = 0; r < outH; ++r)
    {
        for (int c = 0; c < outW; ++c)
        {
            const double qx = double(r) + 0.5;
            const double qy = double(c) + 0.5;
            const double sr = inv[0] * qx + inv[1] * qy + inv[2] - 0.5;
            const double sc = inv[3] * qx + inv[4] * qy + inv[5] - 0.5;
            double v = 0.0;
            if (sr >= -0.5 && sr < double(h) - 0.5 && sc >= -0.5 &&
                sc < double(w) - 0.5)
            {
                v = nearest ? sampleNearest(in, w, h, sc, sr)
                            : sampleBilinearClamp(in, w, h, sc, sr);
            }
            out[size_t(r) * outW + c] = castPixel<T>(v);
        }
    }
    return dst;
}

} // namespace

Image affineTransImage(const Image& src, const std::vector<double>& homMat,
                       const std::string& interpolation,
                       bool adaptImageSize)
{
    if (src.empty())
        throw std::invalid_argument("affine_trans_image: empty image");
    if (homMat.size() != 6)
        throw std::invalid_argument(
            "affine_trans_image: hom_mat2d must have 6 values");
    const int w = src.width(), h = src.height();
    const int outW = adaptImageSize ? adaptiveDimension(homMat, w, h, true) : w;
    const int outH = adaptImageSize ? adaptiveDimension(homMat, w, h, false) : h;
    switch (src.type())
    {
    case PixelType::Byte:
        return affineT<uint8_t>(src, homMat, interpolation, outW, outH);
    case PixelType::Int2:
        return affineT<int16_t>(src, homMat, interpolation, outW, outH);
    case PixelType::UInt2:
        return affineT<uint16_t>(src, homMat, interpolation, outW, outH);
    case PixelType::Float:
        return affineT<float>(src, homMat, interpolation, outW, outH);
    default:
        throw std::invalid_argument(
            "affine_trans_image: unsupported pixel type");
    }
}

Image affineTransImageSize(const Image& src,
                           const std::vector<double>& homMat,
                           const std::string& interpolation, int width,
                           int height)
{
    if (src.empty())
        throw std::invalid_argument(
            "affine_trans_image_size: empty image");
    if (homMat.size() != 6)
        throw std::invalid_argument(
            "affine_trans_image_size: hom_mat2d must have 6 values");
    if (width < 1 || height < 1)
        throw std::invalid_argument(
            "affine_trans_image_size: invalid target size");
    switch (src.type())
    {
    case PixelType::Byte:
        return affineT<uint8_t>(src, homMat, interpolation, width, height);
    case PixelType::Int2:
        return affineT<int16_t>(src, homMat, interpolation, width, height);
    case PixelType::UInt2:
        return affineT<uint16_t>(src, homMat, interpolation, width, height);
    case PixelType::Float:
        return affineT<float>(src, homMat, interpolation, width, height);
    default:
        throw std::invalid_argument(
            "affine_trans_image_size: unsupported pixel type");
    }
}

} // namespace hv
