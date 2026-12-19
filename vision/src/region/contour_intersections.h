// HALCON 20.11 XLD 轮廓与线/线段/圆求交。
#pragma once

#include "geometry.h"
#include "hv_types.h"

#include <string>
#include <vector>

namespace hv {

GeometryIntersectionResult intersectionLineContourXld(
    const std::vector<XldCont>& contours, double lineRow1, double lineCol1,
    double lineRow2, double lineCol2);

GeometryIntersectionResult intersectionSegmentContourXld(
    const std::vector<XldCont>& contours, double segRow1, double segCol1,
    double segRow2, double segCol2);

GeometryIntersectionResult intersectionCircleContourXld(
    const std::vector<XldCont>& contours, double circleRow, double circleCol,
    double circleRadius, double startPhi, double endPhi,
    const std::string& pointOrder);

} // namespace hv
