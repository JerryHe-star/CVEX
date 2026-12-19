// HALCON 20.11 distance_rr_min。
#pragma once

#include "hv_types.h"

namespace hv {

struct RegionDistanceResult
{
    double distance = 0.0;
    int row1 = 0, col1 = 0;
    int row2 = 0, col2 = 0;
};

RegionDistanceResult distanceRrMin(const Region& a, const Region& b);

int distanceRrMinDil(const Region& a, const Region& b);

} // namespace hv
