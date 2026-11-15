// HALCON shape_trans 的复刻。
//
// 反编译结论（doc/halcon_region_features_shape_trans.md §3）：
//   - 20.11 只支持 9 个值：inner_center / rectangle1 / outer_circle /
//     circle / inner_circle / rectangle2 / ellipse / inner_rectangle1 /
//     convex；没有 inner_rectangle2。
//   - 每个模式都是“HRL 几何原语 + 绘制原语”，不在模式里写像素循环。
//   - 结果默认按 clip_region 裁到当前图像域；本库没有“当前图像”，
//     所以把裁剪尺寸作为显式参数（0 表示不裁）。
#pragma once

#include "hv_types.h"

#include <string>

namespace hv {

/// type 必须是 §3.2 的 9 个字符串之一；否则抛 std::invalid_argument。
/// clipWidth/clipHeight 都 > 0 时裁到 [0,w-1]x[0,h-1]，模拟 HALCON 的
/// clip_region=true。
Region shapeTrans(const Region& region, const std::string& type,
                  int clipWidth = 0, int clipHeight = 0);

} // namespace hv
