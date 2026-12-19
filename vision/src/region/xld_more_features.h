// HALCON 20.11 额外 XLD 特征：
//   get_contour_angle_xld / get_regress_params_xld /
//   dist_rectangle2_contour_points_xld。
#pragma once

#include "hv_types.h"

#include <string>
#include <vector>

namespace hv {

std::vector<double> getContourAngleXld(const XldCont& contour,
                                       const std::string& angleMode,
                                       const std::string& calcMode,
                                       int lookaround);

struct XldRegressParams
{
    int length = 0;
    double nx = 0.0;
    double ny = 0.0;
    double dist = 0.0;
    double fpx = 0.0;
    double fpy = 0.0;
    double lpx = 0.0;
    double lpy = 0.0;
    double mean = 0.0;
    double deviation = 0.0;
};

std::vector<XldRegressParams> getRegressParamsXld(
    const std::vector<XldCont>& contours);

std::vector<double> distRectangle2ContourPointsXld(
    const XldCont& contour, int clippingEndPoints, double row, double column,
    double phi, double length1, double length2);

std::vector<double> distEllipseContourPointsXld(
    const XldCont& contour, const std::string& distanceMode,
    int clippingEndPoints, double row, double column, double phi,
    double radius1, double radius2);

struct EllipseContourDistance
{
    double minDist = 0.0;
    double maxDist = 0.0;
    double avgDist = 0.0;
    double sigmaDist = 0.0;
};

std::vector<EllipseContourDistance> distEllipseContourXld(
    const std::vector<XldCont>& contours, const std::string& mode,
    int maxNumPoints, int clippingEndPoints, double row, double column,
    double phi, double radius1, double radius2);

} // namespace hv
