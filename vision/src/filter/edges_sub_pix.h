// HALCON 20.11 edges_sub_pix 复刻。
//
// 流程：滤波（sobel 3×3 / shen 5×5 / deriche·canny 平滑）→ 沿梯度方向的
// 非极大抑制 → Low/High 滞后 → 8 邻域链化（复用 genContoursSkeletonXld）
// → 沿梯度方向的抛物线亚像素。
//
// 验证状态：
//   · 12×12 阶跃图：sobel/shen/canny/deriche1/deriche2/lanser1/lanser2/mshen
//     均得到 12 点、col≈5.5 的直线；sobel/shen/mshen 逐点一致，
//     canny/deriche/lanser 的亚像素差 < 5e-3 px；
//   · 12×12 高斯斑 shen：1 条闭合链 21 点，NMS 掩膜的 12 个唯一像素与
//     HALCON 完全一致；循环对齐后最大曼哈顿误差 < 0.16 px；
//   · 12×12 高斯斑 sobel：HALCON 输出 20 条碎片链/68 点，当前仍是 1 条
//     21 点链。原因是 HALCON 的 fast 路径用归一化 Sobel 幅值、不做 NMS，
//     对厚边缘链化后按亚像素位置去重；本实现用 1px NMS + 骨架链走法。
//     sobel 的 Low/High 已按 HALCON 的归一化幅值（Sobel÷4）解释。
//   · 其余滤波为近似（canny=gauss+Sobel；deriche1/lanser1=deriche1；
//     deriche2=deriche2；lanser2=deriche1(2α) 回退），复杂图未逐链对拍。
#pragma once

#include "hv_types.h"

#include <string>
#include <vector>

namespace hv {

/// HALCON `edges_sub_pix(Image : Edges : Filter, Alpha, Low, High)`。
/// Filter 支持 "sobel"/"shen"（可带 'm' 前缀与 '_junctions' 后缀）；
/// 其他 filter 抛 std::invalid_argument（未实现，不猜）。
std::vector<XldCont> edgesSubPix(const Image& src, const std::string& filter,
                                 double alpha, double low, double high);

} // namespace hv
