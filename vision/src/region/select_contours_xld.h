// HALCON 20.11 select_contours_xld 复刻（contour_length / direction /
// curvature / closed / open；maximum_extent 未复刻）。
//
// 语义（HALCON 20.11 探针，见 _work/rt_probe/gauss_probe/probe_selcont.cpp）：
//   · contour_length = Σ 相邻点欧氏距离（double；closed 轮廓再加末点→首点）；
//   · 选择条件 Min1 ≤ length ≤ Max1（两端均为**包含**：长度 5 在
//     [5,7] 中保留、5.1 起排除；长度 7 在 [5,7] 保留、6.9 排除）；
//   · Min2/Max2 对 contour_length 无影响；负阈值按普通数值比较
//     （Min1<0 等价于无下界；Max1<0 则全部排除）。
// direction / curvature / closed / open（2026-11-28 探针
// probe_selcont2..5 + golden selcont_feat_golden.txt）：
//   · direction：回归直线方向 dir = π − θ_TLS（x=col,y=row 的正交拟合），
//     归一到 [0,2π)；选择时 dir 与 dir+π **任一**落入 [Min1,Max1]
//     （Min1/Max1 也归一到 [0,2π)，端点包含，支持跨 2π 的窗口）即保留。
//     例：水平 0/π、垂直 π/2、45° 3π/4、斜率 2 2.034。
//   · curvature：d_i = 点到回归直线的带符号距离（TLS），mean = Σ|d_i|/n，
//     std = |d_i| 的**样本**标准差（n−1）。mean∈[Min1,Max1] 且
//     std∈[Min2,Max2] 才保留；(Min1=Max1=0)/(Min2=Max2=0) 表示该判据失效。
//   · closed：首尾点距 ≤ Max1；open：首尾点距 > Min1（严格）。闭合轮廓的
//     首尾距按 0（无显式收尾点）。clin/open 不使用另一端的参数，故
//     Min1>Max1 不报错；其余三种 Feature Min1>Max1 → error 1303。
//   · 闭合轮廓的回归/曲率把首点追加到末尾（收尾边参与统计）。
// `maximum_extent` 尚未复刻（HALCON 的 8 极值点 R13 语义未解），抛
// std::invalid_argument。
#pragma once

#include "hv_types.h"

#include <string>
#include <vector>

namespace hv {

/// HALCON `select_contours_xld(Contours : SelectedContours : Feature, Min1,
/// Max1, Min2, Max2)`；Feature ∈ {contour_length（'length' 为同义别名）,
/// direction, curvature, closed, open}。
std::vector<XldCont> selectContoursXld(const std::vector<XldCont>& contours,
                                       const std::string& feature,
                                       double min1, double max1, double min2,
                                       double max2);

} // namespace hv
