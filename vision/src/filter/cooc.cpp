#include "cooc.h"

#include <array>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

namespace hv {

namespace {

struct Offset
{
    int dr = 0;
    int dc = 1;
};

Offset directionOffset(int direction)
{
    switch (direction)
    {
    case 0: return {0, 1};
    case 45: return {1, -1};
    case 90: return {1, 0};
    case 135: return {1, 1};
    default:
        throw std::invalid_argument("cooc: invalid Direction");
    }
}

int parseDirection(const std::string& s)
{
    if (s == "0")
        return 0;
    if (s == "45")
        return 45;
    if (s == "90")
        return 90;
    if (s == "135")
        return 135;
    throw std::invalid_argument("cooc: invalid Direction '" + s + "'");
}

double pixelAt(const Image& img, int r, int c)
{
    switch (img.type())
    {
    case PixelType::Byte:
        return double(img.rowPtr<uint8_t>(r)[c]);
    case PixelType::UInt2:
        return double(img.rowPtr<uint16_t>(r)[c]);
    case PixelType::Int2:
        return double(img.rowPtr<int16_t>(r)[c]);
    case PixelType::Int4:
        return double(img.rowPtr<int32_t>(r)[c]);
    case PixelType::Float:
        return double(img.rowPtr<float>(r)[c]);
    default:
        throw std::invalid_argument("cooc: unsupported pixel type");
    }
}

Image makeMatrix(const std::vector<double>& counts, int m)
{
    Image out = Image::create(PixelType::Float, m, m, false);
    for (int r = 0; r < m; ++r)
        for (int c = 0; c < m; ++c)
            out.rowPtr<float>(r)[c] = float(counts[size_t(r) * m + c]);
    return out;
}

std::vector<double> coocCounts(const Region& region, const Image& image,
                               int ldGray, int direction)
{
    if (image.empty() || image.type() != PixelType::Byte)
        throw std::invalid_argument("cooc: only byte images are supported");
    if (ldGray < 1 || ldGray > 8)
        throw std::invalid_argument("cooc: LdGray must be in 1..8");
    const int m = 1 << ldGray;
    const int shift = 8 - ldGray;
    const Offset off = directionOffset(direction);
    std::vector<double> counts(size_t(m) * m, 0.0);
    double total = 0.0;
    for (const Run& run : region.runs())
    {
        for (int c = int(run.cb); c <= int(run.ce); ++c)
        {
            const int r = int(run.row);
            if (r < 0 || r >= image.height() || c < 0 || c >= image.width())
                continue;
            const int nr = r + off.dr, nc = c + off.dc;
            if (nr < 0 || nr >= image.height() || nc < 0 ||
                nc >= image.width())
                continue;
            const int a = int(pixelAt(image, r, c)) >> shift;
            const int b = int(pixelAt(image, nr, nc)) >> shift;
            counts[size_t(a) * m + b] += 1.0;
            counts[size_t(b) * m + a] += 1.0;
            total += 2.0;
        }
    }
    if (total > 0.0)
        for (double& v : counts)
            v /= total;
    return counts;
}

} // namespace

std::vector<Image> genCoocMatrix(const std::vector<Region>& regions,
                                 const Image& image, int ldGray,
                                 const std::string& direction)
{
    const int dir = parseDirection(direction);
    std::vector<Image> out;
    out.reserve(regions.size());
    for (const Region& region : regions)
        out.push_back(
            makeMatrix(coocCounts(region, image, ldGray, dir), 1 << ldGray));
    return out;
}

CoocFeatures coocFeatureMatrix(const Image& matrix)
{
    if (matrix.empty())
        throw std::invalid_argument("cooc_feature_matrix: empty image");
    if (matrix.width() != matrix.height())
        throw std::invalid_argument("cooc_feature_matrix: matrix not square");
    const int m = matrix.width();
    std::vector<double> pi(size_t(m), 0.0), pj(size_t(m), 0.0);
    CoocFeatures out;
    double muI = 0.0, muJ = 0.0;
    for (int i = 0; i < m; ++i)
    {
        for (int j = 0; j < m; ++j)
        {
            const double p = pixelAt(matrix, i, j);
            if (p == 0.0)
                continue;
            pi[size_t(i)] += p;
            pj[size_t(j)] += p;
            out.energy += p * p;
            out.homogeneity += p / (1.0 + std::fabs(double(i - j)));
            out.contrast += p * double(i - j) * double(i - j);
        }
    }
    for (int i = 0; i < m; ++i)
    {
        muI += i * pi[size_t(i)];
        muJ += i * pj[size_t(i)];
    }
    double varI = 0.0, varJ = 0.0, cov = 0.0;
    for (int i = 0; i < m; ++i)
        varI += (i - muI) * (i - muI) * pi[size_t(i)];
    for (int j = 0; j < m; ++j)
        varJ += (j - muJ) * (j - muJ) * pj[size_t(j)];
    for (int i = 0; i < m; ++i)
        for (int j = 0; j < m; ++j)
        {
            const double p = pixelAt(matrix, i, j);
            if (p != 0.0)
                cov += (i - muI) * (j - muJ) * p;
        }
    if (varI > 0.0 && varJ > 0.0)
        out.correlation = cov / std::sqrt(varI * varJ);
    return out;
}

std::vector<CoocFeatures> coocFeatureImage(
    const std::vector<Region>& regions, const Image& image, int ldGray,
    const std::string& direction)
{
    std::vector<CoocFeatures> out;
    out.reserve(regions.size());
    if (direction == "mean")
    {
        const std::array<int, 4> dirs = {0, 45, 90, 135};
        for (const Region& region : regions)
        {
            CoocFeatures avg;
            for (int d : dirs)
            {
                const Image m = makeMatrix(
                    coocCounts(region, image, ldGray, d), 1 << ldGray);
                const CoocFeatures f = coocFeatureMatrix(m);
                avg.energy += f.energy / 4.0;
                avg.correlation += f.correlation / 4.0;
                avg.homogeneity += f.homogeneity / 4.0;
                avg.contrast += f.contrast / 4.0;
            }
            out.push_back(avg);
        }
        return out;
    }
    const int dir = parseDirection(direction);
    for (const Region& region : regions)
    {
        const Image m =
            makeMatrix(coocCounts(region, image, ldGray, dir), 1 << ldGray);
        out.push_back(coocFeatureMatrix(m));
    }
    return out;
}

} // namespace hv
