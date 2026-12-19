// HALCON 20.11 get_region_polygon。
#pragma once

#include "hv_types.h"

#include <opencv2/core/types.hpp>

#include <vector>

namespace hv {

std::vector<cv::Point2i> getRegionPolygon(const Region& region,
                                          double tolerance);

} // namespace hv
