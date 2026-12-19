// HALCON 20.11 Tools/Geometry（点/线/线段/椭圆）基础运算。
// 坐标约定：Row/Column，距离为欧氏距离；角度为数学正方向（屏幕坐标下
// row 向下，因此 angle_lx = atan2(-(row2-row1), col2-col1)）。
#pragma once

#include <string>
#include <utility>
#include <vector>

namespace hv {

double distancePp(double row1, double col1, double row2, double col2);
double distancePl(double row, double col, double row1, double col1,
                  double row2, double col2);
/// 返回 {DistanceMin, DistanceMax}：点到线段距离，以及点到两端点的最大距离。
std::vector<double> distancePs(double row, double col, double row1,
                               double col1, double row2, double col2);
/// 返回 {DistanceMin, DistanceMax}：两线段最小/最大距离。
std::vector<double> distanceSs(double a1r, double a1c, double a2r,
                               double a2c, double b1r, double b1c,
                               double b2r, double b2c);
/// 返回 {DistanceMin, DistanceMax}：线段到无限直线的正交距离范围。
std::vector<double> distanceSl(double a1r, double a1c, double a2r,
                               double a2c, double b1r, double b1c,
                               double b2r, double b2c);
/// 返回 {RowProj, ColProj}。
std::vector<double> projectionPl(double row, double col, double row1,
                                 double col1, double row2, double col2);

double angleLx(double row1, double col1, double row2, double col2);
double angleLl(double a1r, double a1c, double a2r, double a2c, double b1r,
               double b1c, double b2r, double b2c);
double lineOrientation(double row1, double col1, double row2, double col2);
struct LinePositionResult
{
    double rowCenter;
    double colCenter;
    double length;
    double phi;
};
LinePositionResult linePosition(double row1, double col1, double row2,
                                double col2);

struct GeometryIntersectionResult
{
    std::vector<double> rows;
    std::vector<double> columns;
    bool isOverlapping = false;
};
GeometryIntersectionResult intersectionLines(
    double a1r, double a1c, double a2r, double a2c, double b1r, double b1c,
    double b2r, double b2c);
GeometryIntersectionResult intersectionSegments(
    double a1r, double a1c, double a2r, double a2c, double b1r, double b1c,
    double b2r, double b2c);
GeometryIntersectionResult intersectionSegmentLine(
    double a1r, double a1c, double a2r, double a2c, double b1r, double b1c,
    double b2r, double b2c);

/// 返回 {RowPoint, ColPoint}；Angle 为椭圆参数角（主轴上角度）。
std::vector<double> getPointsEllipse(double angle, double row, double col,
                                     double phi, double radius1,
                                     double radius2);

/// 直线/线段与圆或圆弧的交点。pointOrder 为 positive/negative。
GeometryIntersectionResult intersectionLineCircle(
    double lineRow1, double lineCol1, double lineRow2, double lineCol2,
    double circleRow, double circleCol, double circleRadius,
    double startPhi, double endPhi, const std::string& pointOrder);
GeometryIntersectionResult intersectionSegmentCircle(
    double segRow1, double segCol1, double segRow2, double segCol2,
    double circleRow, double circleCol, double circleRadius,
    double startPhi, double endPhi, const std::string& pointOrder);

/// 两个圆/圆弧的交点；共同弧段存在时 isOverlapping=true，并返回共同弧端点。
GeometryIntersectionResult intersectionCircles(
    double r1, double c1, double radius1, double start1, double end1,
    const std::string& order1, double r2, double c2, double radius2,
    double start2, double end2, const std::string& order2);

/// 两个 rectangle2 的交集面积（精确多边形裁剪）。
double areaIntersectionRectangle2(double row1, double col1, double phi1,
                                  double len1a, double len1b, double row2,
                                  double col2, double phi2, double len2a,
                                  double len2b);

/// 任意两个多边形（点坐标 (row,col)）的交集面积。
double areaIntersectionPolygon(const std::vector<std::pair<double, double>>& a,
                               const std::vector<std::pair<double, double>>& b);

} // namespace hv
