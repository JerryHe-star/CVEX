// HALCON 20.11 gray_features / select_gray。
#pragma once

#include "hv_types.h"

#include <string>
#include <vector>

namespace hv {

double grayRegionFeature(const Image& image, const Region& region,
                         const std::string& feature);

std::vector<double> grayFeatures(
    const Image& image, const std::vector<Region>& regions,
    const std::vector<std::string>& features);

std::vector<Region> selectGray(
    const Image& image, const std::vector<Region>& regions,
    const std::vector<std::string>& features, const std::string& operation,
    const std::vector<std::string>& minLimits,
    const std::vector<std::string>& maxLimits);

} // namespace hv
