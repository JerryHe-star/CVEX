// HALCON 20.11 local_max_sub_pix / local_min_sub_pix 复刻。
//
// 两条 Filter 的实现都是「全像素扫描 + 亚像素定位 + 0.5 px 位置去重」，
// 已按 HALCON 内部 CIPCriticalPoints.c 的 IPDetectCritical* 逐条复刻
//（证据见 doc/todo.md §G.52/§G.53）：
//   1. 每个像素取 5 个平面（行/列一阶导、行/列二阶导、混合二阶导）；
//   2. 用稳定二次根求 Hessian 两个特征值，|λ| > Threshold 且同号 ⇒ 极大/极小；
//   3. 亚像素偏移 = Hessian 逆 × 梯度；|偏移| > 0.6 时改用 3 点抛物线
//      （中心差分，边界 reflect-101），新偏移仍须 <= 0.6；
//   4. 按扫描序在 2×2 邻域、0.5 px 内去重，按图像灰度决胜
//      （row-1 行输掉后仍继续扫描 row 行）。
//
//   Filter="gauss"：5 个平面 = derivate_gauss 的 y/x/yy/xy/xx 分量，
//                   去重比较用原图；
//   Filter="facet"：先 derivate_gauss("none") 高斯平滑（Sigma=0 不平滑），
//                   再由 3×3 facet 最小二乘得 Ir/Ic/Irr/Irc/Icc 平面，
//                   去重比较用平滑图。
//
// 验证状态：两张真实图与合成平台阶梯上，gauss/facet × max/min 的点数与
// HALCON 完全一致，位置差 <= 1.2e-4 px（只剩上游 float 差异）。
#pragma once

#include "hv_types.h"

#include <string>
#include <vector>

namespace hv {

struct SubPixPoint
{
    double row = 0;
    double col = 0;
};

/// HALCON `local_max_sub_pix(Image : : Filter, Sigma, Threshold : Row, Col)`。
/// Filter ∈ {"facet","gauss"}；其它值抛 std::invalid_argument。
std::vector<SubPixPoint> localMaxSubPix(const Image& src,
                                        const std::string& filter,
                                        double sigma,
                                        double threshold);

/// HALCON `local_min_sub_pix(...)`。
std::vector<SubPixPoint> localMinSubPix(const Image& src,
                                        const std::string& filter,
                                        double sigma,
                                        double threshold);

} // namespace hv
