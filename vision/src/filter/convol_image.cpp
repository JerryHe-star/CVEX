#include "convol_image.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace hv {

namespace {

struct MaskSpec
{
    int h = 0, w = 0;
    double invWeight = 1.0;
    std::vector<double> weights;
};

std::vector<double> splitNumbers(const std::string& s)
{
    std::vector<double> out;
    std::stringstream ss(s);
    std::string tok;
    bool any = false;
    while (std::getline(ss, tok, ','))
    {
        any = true;
        char* end = nullptr;
        const double v = std::strtod(tok.c_str(), &end);
        if (!end || *end != '\0')
            throw std::invalid_argument(
                "convol_image: invalid filter mask tuple");
        out.push_back(v);
    }
    if (!any)
        throw std::invalid_argument("convol_image: empty filter mask");
    return out;
}

bool readFileMask(const std::string& path, MaskSpec& m)
{
    std::ifstream in(path.c_str());
    if (!in)
        return false;
    if (!(in >> m.h >> m.w >> m.invWeight))
        return false;
    if (m.h <= 0 || m.w <= 0)
        return false;
    m.weights.resize(size_t(m.h) * size_t(m.w));
    for (size_t i = 0; i < m.weights.size(); ++i)
        if (!(in >> m.weights[i]))
            return false;
    return true;
}

MaskSpec parseMask(const std::string& spec)
{
    MaskSpec m;
    if (spec == "sobel")
    {
        m.h = m.w = 3;
        m.invWeight = 1.0;
        m.weights = {-2, -2, 0, -2, 0, 2, 0, 2, 2};
        return m;
    }
    if (spec == "laplace4")
    {
        m.h = m.w = 3;
        m.invWeight = 1.0;
        m.weights = {0, -1, 0, -1, 4, -1, 0, -1, 0};
        return m;
    }
    if (spec == "lowpas_3_3")
    {
        m.h = m.w = 3;
        m.invWeight = 9.0;
        m.weights.assign(9, 1.0);
        return m;
    }
    if (spec.find(',') != std::string::npos)
    {
        const std::vector<double> v = splitNumbers(spec);
        if (v.size() < 3)
            throw std::invalid_argument(
                "convol_image: invalid filter mask tuple");
        m.h = int(std::llround(v[0]));
        m.w = int(std::llround(v[1]));
        m.invWeight = v[2];
        if (m.h <= 0 || m.w <= 0)
            throw std::invalid_argument(
                "convol_image: invalid filter mask dimensions");
        const size_t full = size_t(m.h) * size_t(m.w);
        if (v.size() == 3 + full)
        {
            m.weights.assign(v.begin() + 3, v.end());
            return m;
        }
        if (v.size() == 3 + size_t(m.h) + size_t(m.w))
        {
            m.weights.resize(full);
            for (int r = 0; r < m.h; ++r)
                for (int c = 0; c < m.w; ++c)
                    m.weights[size_t(r) * size_t(m.w) + size_t(c)] =
                        v[3 + r] * v[3 + m.h + c];
            return m;
        }
        throw std::invalid_argument(
            "convol_image: filter mask tuple size mismatch");
    }
    if (readFileMask(spec, m))
        return m;
    if (spec.find('.') == std::string::npos &&
        readFileMask(spec + ".fil", m))
        return m;
    throw std::invalid_argument("convol_image: cannot read filter mask");
}

bool parseNumberStrict(const std::string& s, double& value)
{
    if (s.empty())
        return false;
    char* end = nullptr;
    value = std::strtod(s.c_str(), &end);
    return end && *end == '\0';
}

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
    case PixelType::Int2:
        return double(img.rowPtr<int16_t>(r)[c]);
    case PixelType::UInt2:
        return double(img.rowPtr<uint16_t>(r)[c]);
    case PixelType::Float:
        return double(img.rowPtr<float>(r)[c]);
    default:
        throw std::invalid_argument("convol_image: unsupported image type");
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
    case PixelType::Float:
        img.rowPtr<float>(r)[c] = (float)value;
        break;
    default:
        throw std::invalid_argument("convol_image: unsupported image type");
    }
}

} // namespace

Image convolImage(const Image& image, const std::string& filterMask,
                  const std::string& margin)
{
    const PixelType pt = image.type();
    if (pt != PixelType::Byte && pt != PixelType::Int2 &&
        pt != PixelType::UInt2 && pt != PixelType::Float)
        throw std::invalid_argument(
            "convol_image: image must be byte/int2/uint2/real");
    const MaskSpec m = parseMask(filterMask);
    if (m.h <= 0 || m.w <= 0)
        throw std::invalid_argument("convol_image: invalid mask dimensions");
    if (m.invWeight == 0.0)
        throw std::invalid_argument("convol_image: inverse weight is zero");
    double constantMargin = 0.0;
    const bool isConstant = parseNumberStrict(margin, constantMargin);
    if (!isConstant && margin != "mirrored" && margin != "continued" &&
        margin != "cyclic")
        throw std::invalid_argument("convol_image: invalid Margin");
    double sumR = 0.0, sumC = 0.0;
    int nonzero = 0;
    for (int r = 0; r < m.h; ++r)
        for (int c = 0; c < m.w; ++c)
            if (m.weights[size_t(r) * size_t(m.w) + size_t(c)] != 0.0)
            {
                sumR += r;
                sumC += c;
                ++nonzero;
            }
    if (nonzero == 0)
    {
        sumR = double(m.h - 1) * 0.5;
        sumC = double(m.w - 1) * 0.5;
        nonzero = 1;
    }
    const int refR = int(std::floor(sumR / nonzero + 0.5));
    const int refC = int(std::floor(sumC / nonzero + 0.5));
    const int W = image.width(), H = image.height();
    Image out = Image::create(pt, W, H, false);
    for (int r = 0; r < H; ++r)
        for (int c = 0; c < W; ++c)
        {
            double sum = 0.0;
            for (int i = 0; i < m.h; ++i)
                for (int j = 0; j < m.w; ++j)
                {
                    const double kw =
                        m.weights[size_t(i) * size_t(m.w) + size_t(j)];
                    if (kw == 0.0)
                        continue;
                    const int sr = r + i - refR;
                    const int sc = c + j - refC;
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
                    sum += v * kw;
                }
            double value = sum / m.invWeight;
            if (pt != PixelType::Float)
                value = std::round(value);
            setPixel(out, r, c, value);
        }
    return out;
}

} // namespace hv
