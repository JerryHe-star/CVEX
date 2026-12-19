// HALCON 20.11 polar_trans_contour_xld（前向）。
#pragma once

#include "hv_types.h"

#include <vector>

namespace hv {

std::vector<XldCont> polarTransContourXld(
    const std::vector<XldCont>& contours, double row, double column,
    double angleStart, double angleEnd, double radiusStart, double radiusEnd,
    int width, int height);

std::vector<XldCont> polarTransContourXldInv(
    const std::vector<XldCont>& contours, double row, double column,
    double angleStart, double angleEnd, double radiusStart, double radiusEnd,
    int widthIn, int heightIn, int width, int height);

} // namespace hv
