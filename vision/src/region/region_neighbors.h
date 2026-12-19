// HALCON 20.11 find_neighbors。
#pragma once

#include "hv_types.h"

#include <utility>
#include <vector>

namespace hv {

/// 返回 1-based (RegionIndex1, RegionIndex2) 对；Regions1 为空时对
/// Regions2 做 i<j 全排列，长度为 1 时与 Regions2 全量比较，长度与
/// Regions2 相同时逐位置比较。
std::vector<std::pair<int, int>> findNeighbors(
    const std::vector<Region>& regions1,
    const std::vector<Region>& regions2, int maxDistance);

} // namespace hv
