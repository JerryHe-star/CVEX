#include "region_ops.h"

#include "region_primitives.h"

namespace hv {

std::vector<Region> connection(const Region& region, int connectivity,
                               int maxConnection)
{
    std::vector<Region> out = connectedComponents(region, connectivity);
    // set_system('max_connection', N)：只保留行优先连接顺序的前 N 个。
    if (maxConnection > 0 && (int)out.size() > maxConnection)
        out.resize((size_t)maxConnection);
    return out;
}

Region union1(const std::vector<Region>& regions)
{
    return unionRegions(regions);
}

std::vector<Region> union2(const std::vector<Region>& region1,
                           const std::vector<Region>& region2)
{
    const Region u2 = unionRegions(region2);
    std::vector<Region> out;
    out.reserve(region1.size());
    for (const Region& r : region1)
        out.push_back(unionRegion(r, u2));
    return out;
}

Region intersection(const Region& a, const Region& b)
{
    return intersectRegion(a, b);
}

std::vector<Region> intersection(const std::vector<Region>& region1,
                                 const std::vector<Region>& region2)
{
    const Region u2 = unionRegions(region2);
    std::vector<Region> out;
    out.reserve(region1.size());
    for (const Region& r : region1)
        out.push_back(intersectRegion(r, u2));
    return out;
}

Region difference(const Region& a, const Region& b)
{
    return differenceRegion(a, b);
}

std::vector<Region> difference(const std::vector<Region>& region1,
                               const std::vector<Region>& sub)
{
    const Region u2 = unionRegions(sub);
    std::vector<Region> out;
    out.reserve(region1.size());
    for (const Region& r : region1)
        out.push_back(differenceRegion(r, u2));
    return out;
}

Region symmDifference(const Region& a, const Region& b)
{
    return symmDifferenceRegion(a, b);
}

std::vector<Region> symmDifference(const std::vector<Region>& region1,
                                   const std::vector<Region>& region2)
{
    const Region u2 = unionRegions(region2);
    std::vector<Region> out;
    out.reserve(region1.size());
    for (const Region& r : region1)
        out.push_back(symmDifferenceRegion(r, u2));
    return out;
}

Region complement(const Region& region)
{
    return complementRegion(region);
}

std::vector<int> getRegionIndex(const std::vector<Region>& regions, int row,
                                int column)
{
    std::vector<int> out;
    for (size_t i = 0; i < regions.size(); ++i)
        if (regions[i].contains(row, column))
            out.push_back(int(i) + 1);
    return out;
}

std::vector<Region> selectRegionPoint(const std::vector<Region>& regions,
                                      int row, int column)
{
    std::vector<Region> out;
    for (const Region& r : regions)
        if (r.contains(row, column))
            out.push_back(r);
    return out;
}

} // namespace hv
