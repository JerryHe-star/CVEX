#include "skeleton.h"

#include "region_bridge.h"

namespace hv {

Region skeleton(const Region& region)
{
    if (region.isComplement())
        return Region();
    const match::regionMorph::Region in = toRegionMorph(region);
    return fromRegionMorph(match::regionMorph::Thinning(in));
}

} // namespace hv
