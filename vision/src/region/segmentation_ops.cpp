#include "segmentation_ops.h"

#include "region_ops.h"
#include "region_primitives.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

namespace hv {

namespace {

double pixelValue(const Image& img, int r, int c)
{
    switch (img.type())
    {
    case PixelType::Byte:
        return double(img.rowPtr<unsigned char>(r)[c]);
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
            "segmentation: unsupported image type");
    }
}

void requireImage(const Image& image, const char* what)
{
    if (image.empty())
        throw std::invalid_argument(std::string(what) + ": empty image");
    switch (image.type())
    {
    case PixelType::Byte:
    case PixelType::Int1:
    case PixelType::Int2:
    case PixelType::UInt2:
    case PixelType::Int4:
    case PixelType::Float:
        return;
    default:
        throw std::invalid_argument(std::string(what) +
                                    ": unsupported image type");
    }
}

bool strictExtremum(const Image& img, int r, int c, bool wantMax)
{
    const double v = pixelValue(img, r, c);
    const int h = img.height(), w = img.width();
    for (int dy = -1; dy <= 1; ++dy)
    {
        const int rr = r + dy;
        if (rr < 0 || rr >= h)
            continue;
        for (int dx = -1; dx <= 1; ++dx)
        {
            if (dx == 0 && dy == 0)
                continue;
            const int cc = c + dx;
            if (cc < 0 || cc >= w)
                continue;
            const double n = pixelValue(img, rr, cc);
            if (wantMax ? (v <= n) : (v >= n))
                return false;
        }
    }
    return true;
}

bool plateauCandidate(const Image& img, int r, int c, bool wantMax)
{
    const int h = img.height(), w = img.width();
    if (r <= 0 || r >= h - 1 || c <= 0 || c >= w - 1)
        return false;
    const double v = pixelValue(img, r, c);
    for (int dy = -1; dy <= 1; ++dy)
        for (int dx = -1; dx <= 1; ++dx)
        {
            if (dx == 0 && dy == 0)
                continue;
            const double n = pixelValue(img, r + dy, c + dx);
            if (wantMax ? (v < n) : (v > n))
                return false;
        }
    return true;
}

Region extremumRegion(const Image& image, bool wantMax, const char* what)
{
    requireImage(image, what);
    const int w = image.width(), h = image.height();
    std::vector<uint8_t> mask(size_t(w) * size_t(h), 0);
    for (int r = 0; r < h; ++r)
        for (int c = 0; c < w; ++c)
            if (strictExtremum(image, r, c, wantMax))
                mask[size_t(r) * size_t(w) + size_t(c)] = 1;
    return Region::fromMask(mask.data(), w, h);
}

std::vector<Region> plateauRegions(const Image& image, bool wantMax,
                                   bool center, const char* what)
{
    requireImage(image, what);
    const int w = image.width(), h = image.height();
    std::vector<uint8_t> mask(size_t(w) * size_t(h), 0);
    for (int r = 0; r < h; ++r)
        for (int c = 0; c < w; ++c)
            if (plateauCandidate(image, r, c, wantMax))
                mask[size_t(r) * size_t(w) + size_t(c)] = 1;
    const Region candidates = Region::fromMask(mask.data(), w, h);
    std::vector<Region> comps = connection(candidates, 8);
    if (comps.empty())
        return {Region()};
    if (!center)
        return comps;
    std::vector<Region> out;
    out.reserve(comps.size());
    for (const Region& comp : comps)
    {
        const AreaInfo ac = areaCenter(comp);
        const int r = int(std::lround(ac.row));
        const int c = int(std::lround(ac.col));
        out.push_back(Region::rectangle(r, c, r, c));
    }
    return out;
}

} // namespace

Region localMaxRegion(const Image& image)
{
    return extremumRegion(image, true, "local_max");
}

Region localMinRegion(const Image& image)
{
    return extremumRegion(image, false, "local_min");
}

Region zeroCrossingRegion(const Image& image)
{
    requireImage(image, "zero_crossing");
    const int w = image.width(), h = image.height();
    std::vector<uint8_t> mask(size_t(w) * size_t(h), 0);
    auto signDiff = [](double a, double b) {
        return (a > 0.0 && b < 0.0) || (a < 0.0 && b > 0.0);
    };
    for (int r = 0; r < h; ++r)
        for (int c = 0; c < w; ++c)
        {
            const double v = pixelValue(image, r, c);
            bool hit = (v == 0.0);
            if (!hit)
            {
                for (int k = 0; k < 4 && !hit; ++k)
                {
                    static const int dr[4] = {-1, 1, 0, 0};
                    static const int dc[4] = {0, 0, -1, 1};
                    const int rr = r + dr[k], cc = c + dc[k];
                    if (rr < 0 || rr >= h || cc < 0 || cc >= w)
                        continue;
                    if (signDiff(v, pixelValue(image, rr, cc)))
                        hit = true;
                }
            }
            if (hit)
                mask[size_t(r) * size_t(w) + size_t(c)] = 1;
        }
    return Region::fromMask(mask.data(), w, h);
}

std::vector<Region> plateausRegions(const Image& image)
{
    return plateauRegions(image, true, false, "plateaus");
}

std::vector<Region> plateausCenterRegions(const Image& image)
{
    return plateauRegions(image, true, true, "plateaus_center");
}

std::vector<Region> lowlandsRegions(const Image& image)
{
    return plateauRegions(image, false, false, "lowlands");
}

std::vector<Region> lowlandsCenterRegions(const Image& image)
{
    return plateauRegions(image, false, true, "lowlands_center");
}


Region localThreshold(const Image& image, const std::string& method,
                      const std::string& lightDark, int maskSize, double scale,
                      double range)
{
    if (method != "adapted_std_deviation")
        throw std::invalid_argument("local_threshold: invalid Method");
    if (lightDark != "dark" && lightDark != "light")
        throw std::invalid_argument("local_threshold: invalid LightDark");
    if (maskSize < 1)
        throw std::invalid_argument("local_threshold: MaskSize must be >= 1");
    if (image.type() != PixelType::Byte && image.type() != PixelType::UInt2)
        throw std::invalid_argument("local_threshold: image must be byte/uint2");
    if ((maskSize & 1) == 0)
        ++maskSize;
    const double maxVal =
        image.type() == PixelType::Byte ? 255.0 : 65535.0;
    if (!(range > 0.0))
        range = image.type() == PixelType::Byte ? 128.0 : 32767.5;
    const int W = image.width(), H = image.height();
    const int rad = maskSize / 2;
    auto reflect = [](int i, int n) {
        if (n <= 1)
            return 0;
        while (i < 0 || i >= n)
            i = i < 0 ? -i : 2 * n - 2 - i;
        return i;
    };
    Region out;
    for (int r = 0; r < H; ++r)
    {
        int start = -1;
        for (int c = 0; c < W; ++c)
        {
            double sum = 0.0, sumSq = 0.0;
            const int n = maskSize * maskSize;
            for (int dy = -rad; dy <= rad; ++dy)
            {
                const int rr = reflect(r + dy, H);
                for (int dx = -rad; dx <= rad; ++dx)
                {
                    const int cc = reflect(c + dx, W);
                    double v = pixelValue(image, rr, cc);
                    if (lightDark == "light")
                        v = maxVal - v;
                    sum += v;
                    sumSq += v * v;
                }
            }
            const double mean = sum / double(n);
            double var = sumSq / double(n) - mean * mean;
            if (var < 0.0)
                var = 0.0;
            const double sd = std::sqrt(var);
            const double thr = mean * (1.0 + scale * (sd / range - 1.0));
            double pv = pixelValue(image, r, c);
            if (lightDark == "light")
                pv = maxVal - pv;
            const bool selected = pv < thr;
            if (selected && start < 0)
                start = c;
            else if (!selected && start >= 0)
            {
                out.addRun(r, start, c - 1);
                start = -1;
            }
        }
        if (start >= 0)
            out.addRun(r, start, W - 1);
    }
    return out;
}


std::vector<Region> dualThreshold(const Image& image, int minSize,
                                  double minGray, double threshold)
{
    if (minSize < 0)
        throw std::invalid_argument("dual_threshold: MinSize must be >= 0");
    if (!(minGray > 0.0))
        throw std::invalid_argument("dual_threshold: MinGray must be > 0");
    if (!(threshold >= 1.0) || threshold > minGray)
        throw std::invalid_argument(
            "dual_threshold: require 1 <= Threshold <= MinGray");
    const PixelType pt = image.type();
    if (pt != PixelType::Byte && pt != PixelType::Int1 &&
        pt != PixelType::Int2 && pt != PixelType::Int4 &&
        pt != PixelType::Float)
        throw std::invalid_argument("dual_threshold: unsupported image type");
    const bool hasNegative = pt != PixelType::Byte;
    const int W = image.width(), H = image.height();
    Region posMask, negMask;
    for (int r = 0; r < H; ++r)
    {
        int pStart = -1, nStart = -1;
        for (int c = 0; c < W; ++c)
        {
            const double v = pixelValue(image, r, c);
            const bool pos = v >= threshold;
            const bool neg = hasNegative && v <= -threshold;
            if (pos && pStart < 0)
                pStart = c;
            else if (!pos && pStart >= 0)
            {
                posMask.addRun(r, pStart, c - 1);
                pStart = -1;
            }
            if (neg && nStart < 0)
                nStart = c;
            else if (!neg && nStart >= 0)
            {
                negMask.addRun(r, nStart, c - 1);
                nStart = -1;
            }
        }
        if (pStart >= 0)
            posMask.addRun(r, pStart, W - 1);
        if (nStart >= 0)
            negMask.addRun(r, nStart, W - 1);
    }
    std::vector<Region> out;
    auto addComponents = [&](const Region& mask, bool negative) {
        if (mask.empty())
            return;
        const std::vector<Region> comps = connection(mask, 8);
        for (const Region& comp : comps)
        {
            if (comp.area() <= minSize)
                continue;
            double maxAbs = 0.0;
            for (const Run& run : comp.runs())
                for (int c = run.cb; c <= run.ce; ++c)
                {
                    const double v = pixelValue(image, run.row, c);
                    maxAbs = std::max(maxAbs, negative ? -v : v);
                }
            if (maxAbs >= minGray)
                out.push_back(comp);
        }
    };
    addComponents(posMask, false);
    addComponents(negMask, true);
    return out;
}


Region checkDifference(const Image& image, const Image& pattern,
                       const std::string& mode, int diffLowerBound,
                       int diffUpperBound, int grayOffset, int addRow,
                       int addCol)
{
    if (mode != "diff_inside" && mode != "diff_outside")
        throw std::invalid_argument("check_difference: invalid Mode");
    if (image.type() != PixelType::Byte ||
        pattern.type() != PixelType::Byte)
        throw std::invalid_argument("check_difference: images must be byte");
    const int W = image.width(), H = image.height();
    const int PW = pattern.width(), PH = pattern.height();
    Region out;
    for (int r = 0; r < H; ++r)
    {
        int start = -1;
        const int pr = r - addRow;
        for (int c = 0; c < W; ++c)
        {
            const int pc = c - addCol;
            bool selected = false;
            if (pr >= 0 && pr < PH && pc >= 0 && pc < PW)
            {
                const double go = pixelValue(image, r, c);
                const double gp = pixelValue(pattern, pr, pc);
                const double diff = go - gp - double(grayOffset);
                if (mode == "diff_inside")
                    selected = diff >= double(diffLowerBound) &&
                               diff <= double(diffUpperBound);
                else
                    selected = diff < double(diffLowerBound) ||
                               diff > double(diffUpperBound);
            }
            if (selected && start < 0)
                start = c;
            else if (!selected && start >= 0)
            {
                out.addRun(r, start, c - 1);
                start = -1;
            }
        }
        if (start >= 0)
            out.addRun(r, start, W - 1);
    }
    return out;
}

} // namespace hv
