// HALCON 20.11 XLD Access 算子。
#pragma once

#include "hv_types.h"

#include <string>
#include <vector>

namespace hv {

struct ContourXldPoints
{
    std::vector<float> rows;
    std::vector<float> columns;
};

std::vector<ContourXldPoints> getContourXldPoints(
    const std::vector<XldCont>& contours);

std::vector<int> contourPointNumXld(const std::vector<XldCont>& contours);
std::vector<int> testClosedXld(const std::vector<XldCont>& contours);

struct SmallestRectangle1XldResult
{
    double row1 = 0.0;
    double column1 = 0.0;
    double row2 = 0.0;
    double column2 = 0.0;
};

std::vector<SmallestRectangle1XldResult> smallestRectangle1Xld(
    const std::vector<XldCont>& contours);

struct AreaCenterPointsXldResult
{
    double area = 0.0;
    double row = 0.0;
    double column = 0.0;
};

std::vector<AreaCenterPointsXldResult> areaCenterPointsXld(
    const std::vector<XldCont>& contours);

std::vector<double> circularityXld(const std::vector<XldCont>& contours);
std::vector<double> compactnessXld(const std::vector<XldCont>& contours);

std::vector<std::string> queryContourAttribsXld(const XldCont& contour);
std::vector<std::string> queryContourGlobalAttribsXld(
    const XldCont& contour);
std::vector<float> getContourAttribXld(const XldCont& contour,
                                       const std::string& name);
std::vector<double> getContourGlobalAttribXld(const XldCont& contour,
                                              const std::string& name);

struct XldPolygonInfo
{
    std::vector<float> row;
    std::vector<float> col;
    std::vector<float> length;
    std::vector<float> phi;
};

struct XldLinesInfo
{
    std::vector<float> beginRow;
    std::vector<float> beginCol;
    std::vector<float> endRow;
    std::vector<float> endCol;
    std::vector<float> length;
    std::vector<float> phi;
};

XldPolygonInfo getPolygonXld(const XldCont& polygon);
XldLinesInfo getLinesXld(const XldCont& polygon);

} // namespace hv
