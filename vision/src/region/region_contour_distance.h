// HALCON 20.11 Region/Contour 几何距离算子：
//   distance_pr / distance_lr / distance_sr / distance_pc / distance_lc /
//   distance_sc。
#pragma once

#include "geometry.h"
#include "hv_types.h"

#include <vector>

namespace hv {

struct DistanceRange
{
    double min = 0.0;
    double max = 0.0;
};

DistanceRange regionDistancePoint(const Region& region, double row,
                                  double col);
DistanceRange regionDistanceLine(const Region& region, double row1,
                                 double col1, double row2, double col2);
DistanceRange regionDistanceSegment(const Region& region, double row1,
                                    double col1, double row2, double col2);

/// 每个测试点返回 {DistanceMin, DistanceMax}。
std::vector<DistanceRange> contourDistancePoints(
    const XldCont& contour, const std::vector<double>& rows,
    const std::vector<double>& cols);
DistanceRange contourDistanceLine(const XldCont& contour, double row1,
                                  double col1, double row2, double col2);
DistanceRange contourDistanceSegment(const XldCont& contour, double row1,
                                     double col1, double row2, double col2);

} // namespace hv
