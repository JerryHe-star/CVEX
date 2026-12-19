// HALCON 20.11 XLD Creation 基础算子（本批）：
//   gen_contour_polygon_xld / gen_cross_contour_xld /
//   gen_rectangle2_contour_xld。
//
// 探针结论（HALCON 20.11 probe_xld_create）：
//   · gen_contour_polygon_xld：按给定 row/col 顺序生成开放轮廓，不额外闭合；
//   · gen_cross_contour_xld：5 点单一轮廓（两条相交线段 + 中心点）：
//       c + v1, c - v1, c, c + v2, c - v2，其中
//       v1 = (row=-sin(a)*S/2, col=cos(a)*S/2)
//       v2 = (row=cos(a)*S/2, col=sin(a)*S/2)；
//       不闭合；
//   · gen_rectangle2_contour_xld：5 点闭合轮廓，点序为
//       (+L1,-L2), (-L1,-L2), (-L1,+L2), (+L1,+L2), 首点重复，
//       在 (col,row) 平面按 -Phi 旋转；closed=true。
//   · 轮廓 point 坐标为 (row,col) 在库内 XldCont 中存为 x=col,y=row。
#pragma once

#include "hv_types.h"

#include <string>
#include <vector>

namespace hv {

XldCont genContourPolygonXld(const std::vector<double>& rows,
                             const std::vector<double>& columns);
XldCont genCrossContourXld(double row, double column, double size,
                           double angle);
XldCont genRectangle2ContourXld(double row, double column, double phi,
                                double length1, double length2);

/// gen_circle_contour_xld：按 Resolution（相邻点最大欧氏距离）采样圆弧。
/// 与 HALCON 探针一致：角步长 = 2*asin(Resolution/(2*Radius))，
/// N=ceil(span/step)，点数是 N+1；complete circle 时尾点重复首点。
XldCont genCircleContourXld(double row, double column, double radius,
                            double startPhi, double endPhi,
                            const std::string& pointOrder, double resolution);

} // namespace hv
