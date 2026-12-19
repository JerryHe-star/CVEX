#include "gray_morphology.h"

#include "image_arithmetic.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

namespace hv {

namespace {

struct SeOffset
{
    int dr;
    int dc;
    double s;
};

int mirrorIndex(int i, int n)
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

std::vector<SeOffset> offsetsOf(const GraySe& se)
{
    if (se.values.empty())
        throw std::invalid_argument("gray morphology: empty structuring element");
    const bool byte = se.values.type() == PixelType::Byte;
    const bool flt = se.values.type() == PixelType::Float;
    if (!byte && !flt)
        throw std::invalid_argument("gray morphology: SE must be byte or real");
    const int W = se.values.width();
    const int H = se.values.height();
    std::vector<SeOffset> offs;
    for (const Run& r : se.domain.runs())
    {
        if (r.row < 0 || r.row >= H)
            continue;
        for (int c = r.cb; c <= r.ce; ++c)
        {
            if (c < 0 || c >= W)
                continue;
            const double s =
                byte ? double(se.values.plane0().ptr<uint8_t>(r.row)[c])
                     : double(se.values.plane0().ptr<float>(r.row)[c]);
            offs.push_back({r.row - se.anchorRow, c - se.anchorCol, s});
        }
    }
    if (offs.empty())
        throw std::invalid_argument("gray morphology: empty SE domain");
    return offs;
}

void normalizeRectMask(int& w, int& h)
{
    if (w <= 0 || h <= 0)
        throw std::invalid_argument("gray morphology: mask size must be > 0");
    if ((w & 1) == 0)
        ++w;
    if ((h & 1) == 0)
        ++h;
}

void checkType(const Image& src)
{
    if (src.type() != PixelType::Byte && src.type() != PixelType::Float)
        throw std::invalid_argument("gray morphology: image must be byte or real");
}

// 对 double 中间量做 min/max 形态学；mode = -1 腐蚀 / +1 膨胀。
std::vector<double> morphValues(const std::vector<double>& in, int W, int H,
                                const std::vector<SeOffset>& offs, int mode)
{
    std::vector<double> out(size_t(W) * H);
    for (int y = 0; y < H; ++y)
    {
        for (int x = 0; x < W; ++x)
        {
            double best = (mode < 0) ? 1e300 : -1e300;
            for (const SeOffset& o : offs)
            {
                const int yy = mirrorIndex(y + o.dr, H);
                const int xx = mirrorIndex(x + o.dc, W);
                const double v = in[size_t(yy) * W + xx] + mode * o.s;
                best = (mode < 0) ? std::min(best, v) : std::max(best, v);
            }
            out[size_t(y) * W + x] = best;
        }
    }
    return out;
}

std::vector<double> toDouble(const Image& src)
{
    const int W = src.width();
    const int H = src.height();
    std::vector<double> v(size_t(W) * H);
    if (src.type() == PixelType::Byte)
    {
        const uint8_t* p = src.plane0().ptr<uint8_t>(0);
        for (size_t i = 0; i < v.size(); ++i)
            v[i] = double(p[i]);
    }
    else
    {
        const float* p = src.plane0().ptr<float>(0);
        for (size_t i = 0; i < v.size(); ++i)
            v[i] = double(p[i]);
    }
    return v;
}

Image fromDouble(const std::vector<double>& v, int W, int H, PixelType type)
{
    if (type == PixelType::Byte)
    {
        Image dst = Image::create(PixelType::Byte, W, H, false);
        uint8_t* out = dst.plane0().ptr<uint8_t>(0);
        for (size_t i = 0; i < v.size(); ++i)
            out[i] = uint8_t(std::min(255.0, std::max(0.0, v[i])));
        return dst;
    }
    Image dst = Image::create(PixelType::Float, W, H, false);
    float* out = dst.plane0().ptr<float>(0);
    for (size_t i = 0; i < v.size(); ++i)
        out[i] = float(v[i]);
    return dst;
}

Image morphAny(const Image& src, const GraySe& se, int mode)
{
    checkType(src);
    const std::vector<SeOffset> offs = offsetsOf(se);
    const std::vector<double> v = morphValues(toDouble(src), src.width(),
                                              src.height(), offs, mode);
    return fromDouble(v, src.width(), src.height(), src.type());
}

Image morphCompose(const Image& src, const GraySe& se, bool opening)
{
    checkType(src);
    const std::vector<SeOffset> offs = offsetsOf(se);
    std::vector<double> mid = morphValues(toDouble(src), src.width(),
                                          src.height(), offs,
                                          opening ? -1 : +1);
    const std::vector<double> out = morphValues(mid, src.width(), src.height(),
                                                offs, opening ? +1 : -1);
    return fromDouble(out, src.width(), src.height(), src.type());
}

Image rectMorph(const Image& src, int maskHeight, int maskWidth, int mode)
{
    normalizeRectMask(maskWidth, maskHeight);
    checkType(src);
    const int W = src.width();
    const int H = src.height();
    const int rx = maskWidth / 2;
    const int ry = maskHeight / 2;
    if (src.type() == PixelType::Byte)
    {
        Image dst = Image::create(PixelType::Byte, W, H, false);
        const uint8_t* in = src.plane0().ptr<uint8_t>(0);
        uint8_t* out = dst.plane0().ptr<uint8_t>(0);
        for (int y = 0; y < H; ++y)
        {
            for (int x = 0; x < W; ++x)
            {
                uint8_t best = (mode < 0) ? 255 : 0;
                for (int j = -ry; j <= ry; ++j)
                {
                    const int yy = std::min(H - 1, std::max(0, y + j));
                    const uint8_t* row = in + size_t(yy) * W;
                    for (int i = -rx; i <= rx; ++i)
                    {
                        const int xx = std::min(W - 1, std::max(0, x + i));
                        const uint8_t v = row[xx];
                        best = (mode < 0) ? std::min(best, v) : std::max(best, v);
                    }
                }
                out[size_t(y) * W + x] = best;
            }
        }
        return dst;
    }
    Image dst = Image::create(PixelType::Float, W, H, false);
    const float* in = src.plane0().ptr<float>(0);
    float* out = dst.plane0().ptr<float>(0);
    for (int y = 0; y < H; ++y)
    {
        for (int x = 0; x < W; ++x)
        {
            float best = (mode < 0) ? 1e30f : -1e30f;
            for (int j = -ry; j <= ry; ++j)
            {
                const int yy = std::min(H - 1, std::max(0, y + j));
                const float* row = in + size_t(yy) * W;
                for (int i = -rx; i <= rx; ++i)
                {
                    const int xx = std::min(W - 1, std::max(0, x + i));
                    const float v = row[xx];
                    best = (mode < 0) ? std::min(best, v) : std::max(best, v);
                }
            }
            out[size_t(y) * W + x] = best;
        }
    }
    return dst;
}

} // namespace

GraySe genFlatDiscSe(int width, int height, int value)
{
    if (width <= 0 || height <= 0)
        throw std::invalid_argument("genFlatDiscSe: width/height must be > 0");
    GraySe se;
    se.values = Image::create(PixelType::Byte, width, height, true);
    se.anchorRow = height / 2;
    se.anchorCol = width / 2;
    const double cx = (width - 1) / 2.0;
    const double cy = (height - 1) / 2.0;
    const double a = width / 2.0;
    const double b = height / 2.0;
    uint8_t* p = se.values.plane0().ptr<uint8_t>(0);
    for (int y = 0; y < height; ++y)
    {
        for (int x = 0; x < width; ++x)
        {
            const double q = ((x - cx) / a) * ((x - cx) / a) +
                             ((y - cy) / b) * ((y - cy) / b);
            if (q <= 1.0)
            {
                p[size_t(y) * width + x] = uint8_t(value);
                se.domain.addRun(y, x, x);
            }
        }
    }
    se.domain.normalize();
    return se;
}

Image grayErosionRect(const Image& src, int maskHeight, int maskWidth)
{
    return rectMorph(src, maskHeight, maskWidth, -1);
}

Image grayDilationRect(const Image& src, int maskHeight, int maskWidth)
{
    return rectMorph(src, maskHeight, maskWidth, +1);
}

Image grayOpeningRect(const Image& src, int maskHeight, int maskWidth)
{
    return rectMorph(grayErosionRect(src, maskHeight, maskWidth), maskHeight,
                     maskWidth, +1);
}

Image grayClosingRect(const Image& src, int maskHeight, int maskWidth)
{
    return rectMorph(grayDilationRect(src, maskHeight, maskWidth), maskHeight,
                     maskWidth, -1);
}

Image grayErosion(const Image& src, const GraySe& se)
{
    return morphAny(src, se, -1);
}

Image grayDilation(const Image& src, const GraySe& se)
{
    return morphAny(src, se, +1);
}

Image grayOpening(const Image& src, const GraySe& se)
{
    return morphCompose(src, se, true);
}

Image grayClosing(const Image& src, const GraySe& se)
{
    return morphCompose(src, se, false);
}

Image grayTophat(const Image& src, const GraySe& se)
{
    return subImage(src, grayOpening(src, se));
}

Image grayBothat(const Image& src, const GraySe& se)
{
    return subImage(grayClosing(src, se), src);
}


GraySe makeShapeSe(int maskHeight, int maskWidth, const std::string& shape)
{
    if (maskHeight <= 0 || maskWidth <= 0)
        throw std::invalid_argument(
            "gray shape morphology: mask sizes must be > 0");
    if (maskHeight % 2 == 0)
        ++maskHeight;
    if (maskWidth % 2 == 0)
        ++maskWidth;
    if (shape != "rectangle" && shape != "rhombus" &&
        shape != "octagon")
        throw std::invalid_argument(
            "gray shape morphology: unknown MaskShape");
    if ((shape == "rhombus" || shape == "octagon") &&
        maskHeight != maskWidth)
        throw std::invalid_argument(
            "gray shape morphology: rhombus/octagon need equal sizes");
    GraySe se;
    se.values = Image::create(PixelType::Byte, maskWidth, maskHeight, true);
    se.anchorRow = maskHeight / 2;
    se.anchorCol = maskWidth / 2;
    const int r = maskHeight / 2;
    for (int y = 0; y < maskHeight; ++y)
    {
        for (int x = 0; x < maskWidth; ++x)
        {
            const int dr = y - se.anchorRow;
            const int dc = x - se.anchorCol;
            bool inside = true;
            if (shape == "rhombus")
                inside = (std::abs(dr) + std::abs(dc) <= r);
            else if (shape == "octagon")
                inside = (std::abs(dr) + std::abs(dc) <= r + 1);
            if (inside)
                se.domain.addRun(y, x, x);
        }
    }
    se.domain.normalize();
    return se;
}

Image grayErosionShape(const Image& src, int maskHeight, int maskWidth,
                       const std::string& shape)
{
    return grayErosion(src, makeShapeSe(maskHeight, maskWidth, shape));
}

Image grayDilationShape(const Image& src, int maskHeight, int maskWidth,
                        const std::string& shape)
{
    return grayDilation(src, makeShapeSe(maskHeight, maskWidth, shape));
}

Image grayOpeningShape(const Image& src, int maskHeight, int maskWidth,
                       const std::string& shape)
{
    return grayOpening(src, makeShapeSe(maskHeight, maskWidth, shape));
}

Image grayClosingShape(const Image& src, int maskHeight, int maskWidth,
                       const std::string& shape)
{
    return grayClosing(src, makeShapeSe(maskHeight, maskWidth, shape));
}

} // namespace hv
