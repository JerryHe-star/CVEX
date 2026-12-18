// HALCON 20.11 XLD 拟合算子族：
//   fit_line_contour_xld / fit_circle_contour_xld /
//   fit_ellipse_contour_xld / fit_rectangle2_contour_xld
//
// 语义与参数名按 HALCON 20.11；数值用 HALCON 探针对拍（见
// doc/FIT_XLD.md）。算法为总最小二乘 / 代数圆 / 直接椭圆 / 稳健重加权，
// 对干净合成轮廓与 HALCON 同量级（1e-6 内）；噪声/离群点下为同族算法。
#pragma once

#include "hv_types.h"

#include <string>
#include <vector>

namespace hv {

struct LineFitResult
{
    double rowBegin = 0.0;
    double colBegin = 0.0;
    double rowEnd = 0.0;
    double colEnd = 0.0;
    double nr = 0.0;   // 法向量 row 分量
    double nc = 0.0;   // 法向量 col 分量
    double dist = 0.0; // 直线到原点距离：nr*row + nc*col = dist
};

struct CircleFitResult
{
    double row = 0.0;
    double column = 0.0;
    double radius = 0.0;
    double startPhi = 0.0;
    double endPhi = 0.0;
    std::string pointOrder = "positive";
};

struct EllipseFitResult
{
    double row = 0.0;
    double column = 0.0;
    double phi = 0.0;
    double radius1 = 0.0;
    double radius2 = 0.0;
    double startPhi = 0.0;
    double endPhi = 0.0;
    std::string pointOrder = "positive";
};

struct Rectangle2FitResult
{
    double row = 0.0;
    double column = 0.0;
    double phi = 0.0;
    double length1 = 0.0;
    double length2 = 0.0;
    std::string pointOrder = "positive";
};

/// HALCON `fit_line_contour_xld`。
LineFitResult fitLineContourXld(const XldCont& contour,
                                const std::string& algorithm = "tukey",
                                int maxNumPoints = -1,
                                int clippingEndPoints = 0,
                                int iterations = 5,
                                double clippingFactor = 2.0);

/// HALCON `fit_circle_contour_xld`。
CircleFitResult fitCircleContourXld(const XldCont& contour,
                                    const std::string& algorithm = "algebraic",
                                    int maxNumPoints = -1,
                                    double maxClosureDist = 0.0,
                                    int clippingEndPoints = 0,
                                    int iterations = 3,
                                    double clippingFactor = 2.0);

/// HALCON `fit_ellipse_contour_xld`。
EllipseFitResult fitEllipseContourXld(
    const XldCont& contour, const std::string& algorithm = "fitzgibbon",
    int maxNumPoints = -1, double maxClosureDist = 0.0,
    int clippingEndPoints = 0, int vossTabSize = 200, int iterations = 3,
    double clippingFactor = 2.0);

/// HALCON `fit_rectangle2_contour_xld`。
Rectangle2FitResult fitRectangle2ContourXld(
    const XldCont& contour, const std::string& algorithm = "tukey",
    int maxNumPoints = -1, double maxClosureDist = 0.0,
    int clippingEndPoints = 0, int iterations = 5,
    double clippingFactor = 2.0);

// 批量版本（与 HALCON 的 Contours 元组一致）。
std::vector<LineFitResult> fitLineContourXld(
    const std::vector<XldCont>& contours, const std::string& algorithm = "tukey",
    int maxNumPoints = -1, int clippingEndPoints = 0, int iterations = 5,
    double clippingFactor = 2.0);
std::vector<CircleFitResult> fitCircleContourXld(
    const std::vector<XldCont>& contours,
    const std::string& algorithm = "algebraic", int maxNumPoints = -1,
    double maxClosureDist = 0.0, int clippingEndPoints = 0,
    int iterations = 3, double clippingFactor = 2.0);
std::vector<EllipseFitResult> fitEllipseContourXld(
    const std::vector<XldCont>& contours,
    const std::string& algorithm = "fitzgibbon", int maxNumPoints = -1,
    double maxClosureDist = 0.0, int clippingEndPoints = 0,
    int vossTabSize = 200, int iterations = 3, double clippingFactor = 2.0);
std::vector<Rectangle2FitResult> fitRectangle2ContourXld(
    const std::vector<XldCont>& contours, const std::string& algorithm = "tukey",
    int maxNumPoints = -1, double maxClosureDist = 0.0,
    int clippingEndPoints = 0, int iterations = 5,
    double clippingFactor = 2.0);

} // namespace hv
