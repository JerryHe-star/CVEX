#include "region_ops.h"

#include "region_primitives.h"

namespace hv {

std::vector<Region> connection(const Region& region, int connectivity)
{
    return connectedComponents(region, connectivity);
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

} // namespace hv
