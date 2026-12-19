#include "region_transforms_ops.h"

#include <algorithm>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace hv {

namespace {

int cliplow(int64_t v)
{
    if (v < 0)
        return -1;
    if (v > std::numeric_limits<int32_t>::max())
        throw std::out_of_range("region transform: coordinate overflow");
    return int(v);
}

int cliplow0(int64_t v)
{
    return v < 0 ? -1 : cliplow(v);
}

Region mirrorOne(const Region& in, const std::string& mode, int widthHeight)
{
    if (mode != "row" && mode != "column" && mode != "diagonal")
        throw std::invalid_argument("mirror_region: invalid Mode");
    if (mode != "diagonal" && widthHeight <= 0)
        throw std::invalid_argument(
            "mirror_region: WidthHeight must be > 0");
    Region out;
    if (mode == "diagonal")
    {
        for (const Run& r : in.runs())
        {
            if (r.row < 0)
                continue;
            for (int64_t c = r.cb; c <= r.ce; ++c)
            {
                if (c < 0)
                    continue;
                out.addRun(int(c), r.row, r.row);
            }
        }
        return out;
    }
    for (const Run& r : in.runs())
    {
        if (mode == "row")
        {
            const int64_t nr = int64_t(widthHeight) - 1 - r.row;
            if (nr < 0)
                continue;
            int c1 = r.cb, c2 = r.ce;
            if (c2 < 0)
                continue;
            c1 = std::max(c1, 0);
            if (c1 <= c2)
                out.addRun(int(nr), c1, c2);
        }
        else
        {
            if (r.row < 0)
                continue;
            int64_t nc1 = int64_t(widthHeight) - 1 - r.ce;
            int64_t nc2 = int64_t(widthHeight) - 1 - r.cb;
            if (nc2 < 0)
                continue;
            nc1 = std::max<int64_t>(nc1, 0);
            if (nc1 <= nc2)
                out.addRun(r.row, int(nc1), int(nc2));
        }
    }
    return out;
}

Region moveOne(const Region& in, int row, int column, int imageWidth,
               int imageHeight)
{
    if (imageWidth <= 0 || imageHeight <= 0)
        return in.translated(row, column);
    Region out;
    for (const Run& r : in.runs())
    {
        const int64_t nr = int64_t(r.row) + row;
        if (nr < 0 || nr >= imageHeight)
            continue;
        int64_t c1 = int64_t(r.cb) + column;
        int64_t c2 = int64_t(r.ce) + column;
        if (c2 < 0 || c1 >= imageWidth)
            continue;
        c1 = std::max<int64_t>(0, c1);
        c2 = std::min<int64_t>(imageWidth - 1, c2);
        if (c1 <= c2)
            out.addRun(int(nr), int(c1), int(c2));
    }
    return out;
}

Region transposeOne(const Region& in, int row, int column)
{
    Region out;
    for (const Run& r : in.runs())
    {
        const int64_t nr = int64_t(2) * row - r.row;
        if (nr < 0)
            continue;
        int64_t c1 = int64_t(2) * column - r.ce;
        int64_t c2 = int64_t(2) * column - r.cb;
        if (c2 < 0)
            continue;
        c1 = std::max<int64_t>(c1, 0);
        if (c1 <= c2)
            out.addRun(int(nr), int(c1), int(c2));
    }
    return out;
}

} // namespace

std::vector<Region> mirrorRegions(const std::vector<Region>& regions,
                                  const std::string& mode, int widthHeight)
{
    if (mode != "row" && mode != "column" && mode != "diagonal")
        throw std::invalid_argument("mirror_region: invalid Mode");
    if (mode != "diagonal" && widthHeight <= 0)
        throw std::invalid_argument(
            "mirror_region: WidthHeight must be > 0");
    std::vector<Region> out;
    out.reserve(regions.size());
    for (const Region& r : regions)
        out.push_back(mirrorOne(r, mode, widthHeight));
    return out;
}

std::vector<Region> moveRegions(const std::vector<Region>& regions, int row,
                                int column, int imageWidth, int imageHeight)
{
    std::vector<Region> out;
    out.reserve(regions.size());
    for (const Region& r : regions)
        out.push_back(moveOne(r, row, column, imageWidth, imageHeight));
    return out;
}

std::vector<Region> transposeRegions(const std::vector<Region>& regions,
                                     int row, int column)
{
    std::vector<Region> out;
    out.reserve(regions.size());
    for (const Region& r : regions)
        out.push_back(transposeOne(r, row, column));
    return out;
}

} // namespace hv
