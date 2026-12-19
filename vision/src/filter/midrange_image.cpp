#include "midrange_image.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <stdexcept>
#include <string>

namespace hv {

namespace {

int reflectIndex(int i, int n)
{
    if (n <= 1)
        return 0;
    while (i < 0 || i >= n)
        i = i < 0 ? -i : 2 * n - 2 - i;
    return i;
}

double getPixel(const Image& img, int r, int c)
{
    switch (img.type())
    {
    case PixelType::Byte:
        return double(img.rowPtr<unsigned char>(r)[c]);
    case PixelType::UInt2:
        return double(img.rowPtr<uint16_t>(r)[c]);
    case PixelType::Int2:
        return double(img.rowPtr<int16_t>(r)[c]);
    case PixelType::Int4:
        return double(img.rowPtr<int32_t>(r)[c]);
    case PixelType::Float:
        return double(img.rowPtr<float>(r)[c]);
    default:
        throw std::invalid_argument("midrange_image: unsupported image type");
    }
}

void setPixel(Image& img, int r, int c, double value)
{
    switch (img.type())
    {
    case PixelType::Byte:
        img.rowPtr<unsigned char>(r)[c] =
            (unsigned char)std::max(0.0, std::min(255.0, value));
        break;
    case PixelType::UInt2:
        img.rowPtr<uint16_t>(r)[c] =
            (uint16_t)std::max(0.0, std::min(65535.0, value));
        break;
    case PixelType::Int2:
        img.rowPtr<int16_t>(r)[c] =
            (int16_t)std::max(-32768.0, std::min(32767.0, value));
        break;
    case PixelType::Int4:
        img.rowPtr<int32_t>(r)[c] =
            (int32_t)std::max(-2147483648.0, std::min(2147483647.0, value));
        break;
    case PixelType::Float:
        img.rowPtr<float>(r)[c] = (float)value;
        break;
    default:
        throw std::invalid_argument("midrange_image: unsupported image type");
    }
}

bool parseNumberStrict(const std::string& s, double& value)
{
    if (s.empty())
        return false;
    char* end = nullptr;
    value = std::strtod(s.c_str(), &end);
    return end && *end == '\0';
}

} // namespace

Image midrangeImage(const Image& image, const Region& mask,
                    const std::string& margin)
{
    const PixelType pt = image.type();
    if (pt != PixelType::Byte && pt != PixelType::UInt2 &&
        pt != PixelType::Int2 && pt != PixelType::Int4 &&
        pt != PixelType::Float)
        throw std::invalid_argument("midrange_image: unsupported image type");
    if (mask.empty())
        throw std::invalid_argument("midrange_image: empty mask");
    double constantMargin = 0.0;
    const bool isConstant = parseNumberStrict(margin, constantMargin);
    if (!isConstant && margin != "mirrored" && margin != "continued" &&
        margin != "cyclic")
        throw std::invalid_argument("midrange_image: invalid Margin");
    const BBox mb = mask.bbox();
    const int refR = (mb.row1 + mb.row2) / 2;
    const int refC = (mb.col1 + mb.col2) / 2;
    const int W = image.width(), H = image.height();
    Image out = Image::create(pt, W, H, false);
    for (int r = 0; r < H; ++r)
        for (int c = 0; c < W; ++c)
        {
            double mn = 0.0, mx = 0.0;
            bool first = true;
            for (const Run& run : mask.runs())
                for (int mc = run.cb; mc <= run.ce; ++mc)
                {
                    const int sr = r + (run.row - refR);
                    const int sc = c + (mc - refC);
                    double v = 0.0;
                    if (isConstant)
                    {
                        if (sr < 0 || sr >= H || sc < 0 || sc >= W)
                            v = constantMargin;
                        else
                            v = getPixel(image, sr, sc);
                    }
                    else if (margin == "continued")
                    {
                        const int rr = std::min(H - 1, std::max(0, sr));
                        const int cc = std::min(W - 1, std::max(0, sc));
                        v = getPixel(image, rr, cc);
                    }
                    else if (margin == "cyclic")
                    {
                        const int rr = ((sr % H) + H) % H;
                        const int cc = ((sc % W) + W) % W;
                        v = getPixel(image, rr, cc);
                    }
                    else
                    {
                        const int rr = reflectIndex(sr, H);
                        const int cc = reflectIndex(sc, W);
                        v = getPixel(image, rr, cc);
                    }
                    if (first)
                    {
                        mn = mx = v;
                        first = false;
                    }
                    else
                    {
                        mn = std::min(mn, v);
                        mx = std::max(mx, v);
                    }
                }
            double value = 0.5 * (mn + mx);
            if (pt != PixelType::Float)
                value = std::trunc(value);
            setPixel(out, r, c, value);
        }
    return out;
}

} // namespace hv
