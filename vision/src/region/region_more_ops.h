// HALCON 20.11 zoom_region / remove_noise_region / test_region_point。
#pragma once

#include "hv_types.h"

#include <string>
#include <vector>

namespace hv {

std::vector<Region> zoomRegions(const std::vector<Region>& regions,
                                double scaleWidth, double scaleHeight);

std::vector<Region> removeNoiseRegions(const std::vector<Region>& regions,
                                       const std::string& type);

/// 行/列数组任意一对点落在任意一个区域内即返回 true。
bool testRegionPoint(const std::vector<Region>& regions,
                     const std::vector<double>& rows,
                     const std::vector<double>& columns);

std::vector<Region> eliminateRuns(const std::vector<Region>& regions,
                                  int elimShorter, int elimLonger);

std::vector<Region> affineTransRegions(const std::vector<Region>& regions,
                                       const std::vector<double>& homMat,
                                       const std::string& interpolate);

bool testEqualRegion(const Region& a, const Region& b);
bool testSubsetRegion(const Region& a, const Region& b);

struct HammingDistanceResult
{
    int64_t distance = 0;
    double similarity = 0.0;
};

HammingDistanceResult hammingDistance(const Region& a, const Region& b);
HammingDistanceResult hammingDistanceNorm(const Region& a, const Region& b,
                                          const std::string& norm);

} // namespace hv
