// HALCON 20.11 XLD 算子（length_xld / smooth_contours_xld / gen_polygons_xld）。
//
// length_xld(Contours : : : Length)：逐轮廓的弧长 = Σ 相邻点欧氏距离
// （double；closed 轮廓再加末点→首点）。与 select_contours_xld 的
// 'contour_length' 完全同源（后者已与 HALCON 20.11 逐值对拍，见
// tests/data/select_contours_xld_golden.txt 与 _work/rt_probe/
// gauss_probe/probe_selcont.cpp）。
#pragma once

#include "hv_types.h"

#include <vector>

namespace hv {

/// HALCON `length_xld`：返回每条轮廓的长度（顺序与输入一致）。
std::vector<double> lengthXld(const std::vector<XldCont>& contours);

struct AreaCenterXldResult
{
    double area = 0.0;
    double row = 0.0;
    double column = 0.0;
    std::string pointOrder = "positive";
};

/// HALCON area_center_xld：闭合轮廓返回面积/质心；开放轮廓返回 0/0/0。
std::vector<AreaCenterXldResult> areaCenterXld(
    const std::vector<XldCont>& contours);

/// HALCON orientation_xld：轮廓主轴方向（图像坐标，[-π/2,π/2]）。
std::vector<double> orientationXld(const std::vector<XldCont>& contours);

struct SmallestRectangle2XldResult
{
    double row = 0.0;
    double column = 0.0;
    double phi = 0.0;
    double length1 = 0.0;
    double length2 = 0.0;
};

/// HALCON smallest_rectangle2_xld：最小外接旋转矩形（半长）。
std::vector<SmallestRectangle2XldResult> smallestRectangle2Xld(
    const std::vector<XldCont>& contours);

/// HALCON select_shape_xld 的常用特征。
std::vector<XldCont> selectShapeXld(const std::vector<XldCont>& contours,
                                    const std::string& features,
                                    const std::string& operation, double minV,
                                    double maxV);

/// HALCON `smooth_contours_xld(Contours : SmoothedContours : NumRegrPoints)`。
///
/// 语义（反编译 sub_182CE39E0 + 探针逐点验证）：
///   · NumRegrPoints 必须是奇数且 ≥3，否则 HALCON 报 error 1301；
///   · 半径 r = (k-1)/2；开轮廓窗口 = [max(0,i-r), min(n-1,i+r)]，
///     闭合轮廓按 n 取模环绕；
///   · 窗口内点做正交最小二乘直线拟合（θ=½·atan2(2Σuv, Σ(u²-v²))，
///     均值 m），把当前点投影到过 m、方向 (cosθ,sinθ) 的直线；
///   · 点数/顺序/闭合标志保持。
/// golden：tests/data/smooth_contours_xld_golden.txt（zig/bend/closed/
/// line/随机 × k=3/5/7，逐点 ≤1e-6）。
std::vector<XldCont> smoothContoursXld(const std::vector<XldCont>& contours,
                                       int numRegrPoints);

/// HALCON `gen_polygons_xld(Contours : Polygons : Type, Alpha)`，仅
/// Type='ramer'（Ramer/Douglas-Peucker）。
///
/// 语义（HALCON 20.11 探针逐点验证，见
/// _work/rt_probe/gauss_probe/probe_polyapprox*.cpp）：
///   · Alpha 必须 > 0（否则 HALCON error 1302）；
///   · 距离为**到线段**的距离（投影落在端点外时取端点的欧氏距离；
///     backtrack 探针：alpha=2.05 仍保留中点、2.3 才合并）；
///   · 每次取"首次达到最大距离"的点切分（并列取先出现的）；
///   · 闭合轮廓：先以首点 p0 的**最远点**（并列取先）作为初始切分点，
///     再对两段链分别做 RDP；输出点列以 p0 结尾（与 HALCON 的
///     npts=nseg+1 表示一致）；
///   · 开放轮廓：端点固定；1/2 点轮廓原样返回。
/// 输出用 XldCont 表示多边形折线（HALCON 的 HXLDPoly 是线段元组：
/// 起点 + 长度 + phi；点列一一对应）。
std::vector<XldCont> genPolygonsXld(const std::vector<XldCont>& contours,
                                    double alpha);

/// HALCON test_xld_point / select_xld_point。
/// 开放轮廓按首尾直线虚拟闭合；边界点按偶奇射线法判定。
std::vector<int> testXldPoint(const std::vector<XldCont>& contours,
                              const std::vector<double>& rows,
                              const std::vector<double>& cols);
std::vector<XldCont> selectXldPoint(const std::vector<XldCont>& contours,
                                    double row, double col);

} // namespace hv
