// HALCON 20.11 Segmentation/Thresholding 辅助算子：
//   local_max / local_min / plateaus / plateaus_center /
//   lowlands / lowlands_center / zero_crossing。
#pragma once

#include "hv_types.h"

#include <string>
#include <vector>

namespace hv {

Region localMaxRegion(const Image& image);
Region localMinRegion(const Image& image);
Region zeroCrossingRegion(const Image& image);

Region localThreshold(const Image& image, const std::string& method,
                      const std::string& lightDark, int maskSize, double scale,
                      double range);

std::vector<Region> dualThreshold(const Image& image, int minSize,
                                  double minGray, double threshold);

Region checkDifference(const Image& image, const Image& pattern,
                       const std::string& mode, int diffLowerBound,
                       int diffUpperBound, int grayOffset, int addRow,
                       int addCol);

std::vector<Region> plateausRegions(const Image& image);
std::vector<Region> plateausCenterRegions(const Image& image);
std::vector<Region> lowlandsRegions(const Image& image);
std::vector<Region> lowlandsCenterRegions(const Image& image);

} // namespace hv
