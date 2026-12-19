// HALCON 20.11 XLD 几何变换/裁剪算子：
//   affine_trans_contour_xld / affine_trans_polygon_xld /
//   projective_trans_contour_xld / close_contours_xld /
//   clip_end_points_contours_xld。
#pragma once

#include "hv_types.h"

#include <string>
#include <vector>

namespace hv {

std::vector<XldCont> affineTransContourXld(
    const std::vector<XldCont>& contours, const std::vector<double>& homMat);
std::vector<XldCont> affineTransPolygonXld(
    const std::vector<XldCont>& contours, const std::vector<double>& homMat);
std::vector<XldCont> projectiveTransContourXld(
    const std::vector<XldCont>& contours, const std::vector<double>& homMat);
std::vector<XldCont> closeContoursXld(const std::vector<XldCont>& contours);
std::vector<XldCont> clipEndPointsContoursXld(
    const std::vector<XldCont>& contours, const std::string& mode,
    double length);

std::vector<XldCont> sortContoursXld(const std::vector<XldCont>& contours,
                                     const std::string& sortMode, bool order,
                                     const std::string& rowOrCol);

std::vector<XldCont> clipContoursXld(const std::vector<XldCont>& contours,
                                     int row1, int col1, int row2, int col2);

std::vector<XldCont> cropContoursXld(const std::vector<XldCont>& contours,
                                     double row1, double col1, double row2,
                                     double col2, bool closeContours);

} // namespace hv
