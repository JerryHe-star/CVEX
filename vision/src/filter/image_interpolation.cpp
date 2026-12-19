#include "image_interpolation.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace hv {

namespace {

int clampIndex(int i, int n)
{
    if (i < 0)
        return 0;
    if (i >= n)
        return n - 1;
    return i;
}

double pixelAt(const Image& img, int r, int c)
{
    switch (img.type())
    {
    case PixelType::Byte:
    case PixelType::Direction:
    case PixelType::Cyclic:
        return double(img.rowPtr<uint8_t>(r)[c]);
    case PixelType::Int1:
        return double(img.rowPtr<int8_t>(r)[c]);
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
            "get_grayval: unsupported pixel type");
    }
}

double cubicWeight(double t)
{
    // Keys bicubic convolution, a = -0.5.
    const double a = -0.5;
    t = std::fabs(t);
    if (t <= 1.0)
        return (a + 2.0) * t * t * t - (a + 3.0) * t * t + 1.0;
    if (t < 2.0)
        return a * t * t * t - 5.0 * a * t * t + 8.0 * a * t - 4.0 * a;
    return 0.0;
}

void typeRange(PixelType type, double& lo, double& hi, bool& clip)
{
    clip = true;
    switch (type)
    {
    case PixelType::Byte:
    case PixelType::Direction:
    case PixelType::Cyclic:
        lo = 0.0;
        hi = 255.0;
        return;
    case PixelType::Int1:
        lo = -128.0;
        hi = 127.0;
        return;
    case PixelType::Int2:
        lo = -32768.0;
        hi = 32767.0;
        return;
    case PixelType::UInt2:
        lo = 0.0;
        hi = 65535.0;
        return;
    case PixelType::Int4:
        lo = double(std::numeric_limits<int32_t>::lowest());
        hi = double(std::numeric_limits<int32_t>::max());
        return;
    case PixelType::Float:
        clip = false;
        lo = 0.0;
        hi = 0.0;
        return;
    default:
        throw std::invalid_argument(
            "get_grayval: unsupported pixel type");
    }
}

} // namespace

double grayvalInterpolated(const Image& image, double row, double column,
                           const std::string& interpolation)
{
    if (image.empty())
        throw std::invalid_argument("get_grayval_interpolated: empty image");
    const int W = image.width(), H = image.height();
    const std::string mode = interpolation == "bicubic" ||
                                     interpolation == "bicubic_clipped"
                                 ? interpolation
                                 : interpolation == "bilinear"
                                       ? "bilinear"
                                       : "";
    if (mode.empty())
        throw std::invalid_argument(
            "get_grayval_interpolated: invalid interpolation");
    if (row < -0.5 || row >= double(H) - 0.5 || column < -0.5 ||
        column >= double(W) - 0.5)
        throw std::invalid_argument(
            "get_grayval_interpolated: coordinate out of range");
    const int r0 = int(std::floor(row));
    const int c0 = int(std::floor(column));
    const double fr = row - double(r0);
    const double fc = column - double(c0);
    double value = 0.0;
    if (mode == "bilinear")
    {
        const int rr0 = clampIndex(r0, H);
        const int rr1 = clampIndex(r0 + 1, H);
        const int cc0 = clampIndex(c0, W);
        const int cc1 = clampIndex(c0 + 1, W);
        const double v00 = pixelAt(image, rr0, cc0);
        const double v01 = pixelAt(image, rr0, cc1);
        const double v10 = pixelAt(image, rr1, cc0);
        const double v11 = pixelAt(image, rr1, cc1);
        value = (1.0 - fr) * ((1.0 - fc) * v00 + fc * v01) +
                fr * ((1.0 - fc) * v10 + fc * v11);
    }
    else
    {
        for (int j = -1; j <= 2; ++j)
        {
            const int rr = clampIndex(r0 + j, H);
            const double wr = cubicWeight(fr - double(j));
            for (int i = -1; i <= 2; ++i)
            {
                const int cc = clampIndex(c0 + i, W);
                const double wc = cubicWeight(fc - double(i));
                value += pixelAt(image, rr, cc) * wr * wc;
            }
        }
    }
    if (mode == "bicubic_clipped")
    {
        double lo = 0.0, hi = 0.0;
        bool clip = false;
        typeRange(image.type(), lo, hi, clip);
        if (clip)
            value = std::max(lo, std::min(hi, value));
    }
    return value;
}

std::vector<double> grayvalInterpolatedList(
    const Image& image, const std::vector<double>& rows,
    const std::vector<double>& columns, const std::string& interpolation)
{
    if (rows.size() != columns.size())
        throw std::invalid_argument(
            "get_grayval_interpolated: Row/Column size mismatch");
    std::vector<double> out;
    out.reserve(rows.size());
    for (size_t i = 0; i < rows.size(); ++i)
        out.push_back(
            grayvalInterpolated(image, rows[i], columns[i], interpolation));
    return out;
}

std::vector<double> grayvalContourXld(
    const Image& image, const std::vector<XldCont>& contours,
    const std::string& interpolation)
{
    std::vector<double> out;
    for (const XldCont& c : contours)
        for (size_t i = 0; i < c.size(); ++i)
            out.push_back(grayvalInterpolated(image, c.y(i), c.x(i),
                                              interpolation));
    return out;
}

} // namespace hv
