// HALCON 20.11 亚像素灰度访问：
//   get_grayval_interpolated / get_grayval_contour_xld。
#pragma once

#include "hv_types.h"

#include <string>
#include <vector>

namespace hv {

double grayvalInterpolated(const Image& image, double row, double column,
                           const std::string& interpolation);

std::vector<double> grayvalInterpolatedList(
    const Image& image, const std::vector<double>& rows,
    const std::vector<double>& columns, const std::string& interpolation);

std::vector<double> grayvalContourXld(
    const Image& image, const std::vector<XldCont>& contours,
    const std::string& interpolation);

} // namespace hv
