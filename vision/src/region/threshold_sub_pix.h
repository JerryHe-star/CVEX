// HALCON 20.11 threshold_sub_pix 复刻。
//
// 把图像看作像素中心之间双线性插值的曲面，提取灰度 = Threshold 的等值线。
// 每个 2×2 像素单元用 marching squares 生成有向线段（高灰度在行进方向右侧），
// 再按端点链接成 XLD 轮廓；分叉点处拆分。
//
// 验证：12×12 阶跃图（单条 12 点直线）与 12×12 高斯斑（25 点闭合轮廓）
// 与 HALCON 20.11 XL 逐点一致（golden 见 tests/data/subpix_golden.txt）。
#pragma once

#include "hv_types.h"

#include <vector>

namespace hv {

/// HALCON `threshold_sub_pix(Image : Border : Threshold : )`。
/// 只实现 byte/float 等标量单通道图；输出 XLD 坐标 x=col、y=row。
std::vector<XldCont> thresholdSubPix(const Image& src, double threshold);

} // namespace hv
