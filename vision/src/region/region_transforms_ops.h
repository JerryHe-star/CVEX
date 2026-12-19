// HALCON 20.11 mirror_region / move_region / transpose_region。
#pragma once

#include "hv_types.h"

#include <string>
#include <vector>

namespace hv {

std::vector<Region> mirrorRegions(const std::vector<Region>& regions,
                                  const std::string& mode, int widthHeight);

std::vector<Region> moveRegions(const std::vector<Region>& regions, int row,
                                int column, int imageWidth, int imageHeight);

std::vector<Region> transposeRegions(const std::vector<Region>& regions,
                                     int row, int column);

} // namespace hv
