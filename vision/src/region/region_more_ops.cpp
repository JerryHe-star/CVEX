#include "region_more_ops.h"

#include "hom_mat2d.h"
#include "region_ops.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <unordered_set>
#include <vector>

namespace hv {

namespace {

int64_t clampToInt(int64_t v)
{
    if (v < -kMaxDim)
        return -kMaxDim;
    if (v > kMaxCoord)
        return kMaxCoord;
    return v;
}

uint64_t keyOf(int r, int c)
{
    return (uint64_t(uint32_t(r)) << 32) | uint32_t(c);
}

Region zoomOne(const Region& in, double sw, double sh)
{
    Region out;
    if (in.empty())
        return out;
    for (const Run& run : in.runs())
    {
        const int64_t pRow0 = int64_t(std::ceil(double(run.row) * sh));
        const int64_t pRow1 =
            int64_t(std::ceil(double(run.row + 1) * sh)) - 1;
        const int64_t pCol0 = int64_t(std::ceil(double(run.cb) * sw));
        const int64_t pCol1 =
            int64_t(std::ceil(double(run.ce + 1) * sw)) - 1;
        if (pRow1 < pRow0 || pCol1 < pCol0)
            continue;
        const int64_t r0 = clampToInt(pRow0), r1 = clampToInt(pRow1);
        const int64_t c0 = clampToInt(pCol0), c1 = clampToInt(pCol1);
        for (int64_t r = r0; r <= r1; ++r)
            out.addRun(int(r), int(c0), int(c1));
    }
    return out;
}

Region removeNoiseOne(const Region& in, const std::string& type)
{
    Region out;
    if (in.empty())
        return out;
    std::unordered_set<uint64_t> mask;
    mask.reserve(in.area() * 2 + 1);
    for (const Run& run : in.runs())
        for (int c = run.cb; c <= run.ce; ++c)
            mask.insert(keyOf(run.row, c));
    bool use[8];
    for (bool& b : use)
        b = false;
    if (type == "n_4")
    {
        use[0] = use[1] = use[2] = use[3] = true; // up/down/left/right
    }
    else if (type == "n_8")
    {
        use[4] = use[5] = use[6] = use[7] = true; // diagonals
    }
    else if (type == "n_48")
    {
        for (bool& b : use)
            b = true;
    }
    else
        throw std::invalid_argument("remove_noise_region: invalid Type");
    const int dr[8] = {-1, 1, 0, 0, -1, -1, 1, 1};
    const int dc[8] = {0, 0, -1, 1, -1, 1, -1, 1};
    for (const Run& run : in.runs())
    {
        int start = -1;
        for (int c = run.cb; c <= run.ce + 1; ++c)
        {
            bool keep = false;
            if (c <= run.ce)
            {
                for (int k = 0; k < 8; ++k)
                    if (use[k] &&
                        mask.find(keyOf(run.row + dr[k], c + dc[k])) !=
                            mask.end())
                    {
                        keep = true;
                        break;
                    }
            }
            if (keep && start < 0)
                start = c;
            else if (!keep && start >= 0)
            {
                out.addRun(run.row, start, c - 1);
                start = -1;
            }
        }
    }
    return out;
}

} // namespace

std::vector<Region> zoomRegions(const std::vector<Region>& regions,
                                double scaleWidth, double scaleHeight)
{
    if (!(scaleWidth > 0.0) || !(scaleHeight > 0.0))
        throw std::invalid_argument("zoom_region: scales must be > 0");
    std::vector<Region> out;
    out.reserve(regions.size());
    for (const Region& r : regions)
        out.push_back(zoomOne(r, scaleWidth, scaleHeight));
    return out;
}

std::vector<Region> removeNoiseRegions(const std::vector<Region>& regions,
                                       const std::string& type)
{
    if (type != "n_4" && type != "n_8" && type != "n_48")
        throw std::invalid_argument("remove_noise_region: invalid Type");
    std::vector<Region> out;
    out.reserve(regions.size());
    for (const Region& r : regions)
        out.push_back(removeNoiseOne(r, type));
    return out;
}

bool testRegionPoint(const std::vector<Region>& regions,
                     const std::vector<double>& rows,
                     const std::vector<double>& columns)
{
    if (rows.size() != columns.size())
        throw std::invalid_argument(
            "test_region_point: row/column length mismatch");
    for (double rv : rows)
        for (double cv : columns)
        {
            const int r = int(std::floor(rv + 0.5));
            const int c = int(std::floor(cv + 0.5));
            for (const Region& reg : regions)
                if (reg.contains(r, c))
                    return true;
        }
    return false;
}


std::vector<Region> eliminateRuns(const std::vector<Region>& regions,
                                  int elimShorter, int elimLonger)
{
    if (elimShorter < 1)
        throw std::invalid_argument(
            "eliminate_runs: ElimShorter must be >= 1");
    std::vector<Region> out;
    out.reserve(regions.size());
    for (const Region& reg : regions)
    {
        Region r;
        for (const Run& run : reg.runs())
        {
            const int64_t len = run.length();
            if (len >= elimShorter && len <= elimLonger)
                r.addRun(run.row, run.cb, run.ce);
        }
        out.push_back(r);
    }
    return out;
}

std::vector<Region> affineTransRegions(const std::vector<Region>& regions,
                                       const std::vector<double>& homMat,
                                       const std::string& interpolate)
{
    if (homMat.size() != 6)
        throw std::invalid_argument(
            "affine_trans_region: hom_mat2d must have 6 values");
    if (interpolate != "nearest_neighbor")
        throw std::invalid_argument(
            "affine_trans_region: only nearest_neighbor is implemented");
    const std::vector<double> inv = homMat2dInvert(homMat);
    std::vector<Region> out;
    out.reserve(regions.size());
    for (const Region& src : regions)
    {
        Region dst;
        if (src.empty())
        {
            out.push_back(dst);
            continue;
        }
        const BBox b = src.bbox();
        const double margin = 2.0;
        double minR = std::numeric_limits<double>::infinity();
        double maxR = -std::numeric_limits<double>::infinity();
        double minC = std::numeric_limits<double>::infinity();
        double maxC = -std::numeric_limits<double>::infinity();
        for (double rr : {double(b.row1) - margin, double(b.row2) + margin})
            for (double cc :
                 {double(b.col1) - margin, double(b.col2) + margin})
            {
                const std::vector<double> q =
                    affineTransPoint2d(homMat, rr, cc);
                minR = std::min(minR, q[0]);
                maxR = std::max(maxR, q[0]);
                minC = std::min(minC, q[1]);
                maxC = std::max(maxC, q[1]);
            }
        const int r0 = std::max(0, int(std::floor(minR)) - 2);
        const int r1 = int(std::ceil(maxR)) + 2;
        const int c0 = std::max(0, int(std::floor(minC)) - 2);
        const int c1 = int(std::ceil(maxC)) + 2;
        for (int r = r0; r <= r1; ++r)
        {
            for (int c = c0; c <= c1; ++c)
            {
                const std::vector<double> s =
                    affineTransPixel(inv, double(r), double(c));
                const int sr = int(std::floor(s[0] + 0.5));
                const int sc = int(std::floor(s[1] + 0.5));
                if (src.contains(sr, sc))
                    dst.addRun(r, c, c);
            }
        }
        out.push_back(dst);
    }
    return out;
}


bool testEqualRegion(const Region& a, const Region& b)
{
    return difference(a, b).area() == 0 && difference(b, a).area() == 0;
}

bool testSubsetRegion(const Region& a, const Region& b)
{
    return difference(a, b).area() == 0;
}


namespace {

struct RegionCenter
{
    bool valid = false;
    int64_t area = 0;
    double row = 0.0;
    double col = 0.0;
};

RegionCenter centerOf(const Region& r)
{
    RegionCenter c;
    for (const Run& run : r.runs())
    {
        const int64_t len = run.length();
        c.area += len;
        c.row += double(run.row) * double(len);
        c.col += (double(run.cb) + double(run.ce)) * 0.5 * double(len);
    }
    if (c.area > 0)
    {
        c.row /= double(c.area);
        c.col /= double(c.area);
        c.valid = true;
    }
    return c;
}

HammingDistanceResult hammingOf(const Region& a, const Region& b)
{
    HammingDistanceResult out;
    const int64_t da = a.area();
    const int64_t db = b.area();
    out.distance = symmDifference(a, b).area();
    const int64_t denom = da + db;
    out.similarity =
        denom > 0 ? 1.0 - double(out.distance) / double(denom) : 0.0;
    return out;
}

} // namespace

HammingDistanceResult hammingDistance(const Region& a, const Region& b)
{
    return hammingOf(a, b);
}

HammingDistanceResult hammingDistanceNorm(const Region& a, const Region& b,
                                          const std::string& norm)
{
    if (norm != "center")
        throw std::invalid_argument(
            "hamming_distance_norm: only center normalization is implemented");
    const RegionCenter ca = centerOf(a);
    const RegionCenter cb = centerOf(b);
    if (!ca.valid || !cb.valid)
        return hammingOf(a, b);
    const int dr = int(std::floor(cb.row - ca.row + 0.5));
    const int dc = int(std::floor(cb.col - ca.col + 0.5));
    return hammingOf(a.translated(dr, dc), b);
}

} // namespace hv
