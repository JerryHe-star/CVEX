// HALCON 20.11 local_max_sub_pix / local_min_sub_pix 复刻。
//
// 在每个像素处用二次多项式 I(x,y)=a+bx+cy+dx²+exy+fy² 逼近灰度曲面，
// 求梯度零点得到亚像素偏移；再按 Hessian 的两个特征值判定极大/极小。
//
//   Filter="facet"：先用 gauss(sigma) 平滑（sigma=0 不平滑），
//                   再用 3×3 正交多项式 facet 拟合；
//   Filter="gauss"：直接用 derivate_gauss 的 x/y/xx/xy/yy 分量。
//
// 验证状态：12×12 高斯斑上 facet/gauss 各 1 个极值点，位置与 HALCON
// 的差 < 5e-3 px（facet）/< 1e-3 px（gauss）；平台区做了 1px 去重。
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
