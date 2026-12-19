// HALCON 20.11 spatial_relation。
#pragma once

#include "hv_types.h"

#include <string>
#include <utility>
#include <vector>

namespace hv {

struct SpatialRelationEntry
{
    int index1 = 0; // 1-based
    int index2 = 0; // 1-based
    std::string relation1; // vertical: "above"/"below"/""
    std::string relation2; // horizontal: "left"/"right"/""
};

std::vector<SpatialRelationEntry> spatialRelation(
    const std::vector<Region>& regions1,
    const std::vector<Region>& regions2, int percent);

/// 依据区域质心连线的方向选择满足 Direction 的 1-based 索引对。
std::vector<std::pair<int, int>> selectRegionSpatial(
    const std::vector<Region>& regions1,
    const std::vector<Region>& regions2, const std::string& direction);

} // namespace hv
