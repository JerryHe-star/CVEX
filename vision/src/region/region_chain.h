// HALCON 20.11 get_region_chain。
#pragma once

#include "hv_types.h"

#include <vector>

namespace hv {

struct RegionChain
{
    int row = 0;
    int col = 0;
    std::vector<int> chain;
};

RegionChain getRegionChain(const Region& region);

} // namespace hv
