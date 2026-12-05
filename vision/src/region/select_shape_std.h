// HALCON 20.11 select_shape_std 复刻（部分）。
//
// 语义（HALCON 20.11 探针逐 region 对拍，见
// _work/rt_probe/gauss_probe/probe_selstd*.cpp）：
//   · 'max_area'：返回面积最大的 region；并列时取输入顺序中的**第一个**。
//   · 'rectangle1'：rect = smallest_rectangle1 的面积（(r2-r1+1)(c2-c1+1)）；
//     条件为 `100 * area / rect > Percent`（严格大于；等号排除：
//     fill=0.5 在 P=50 排除、fill=0.8 在 P=80 排除、fill=1 在 P=100 排除）。
//   · 'rectangle2'：HALCON 内部使用的 rect2 与公开 smallest_rectangle2 在
//     非凸区域上不同（L 形：内部面积 386 vs 公开栅格化 361），尚未复刻，
//     当前抛 std::invalid_argument。
//
// 空 region 的面积为 0；bbox 为空时 rectangle1 视为不通过。
#pragma once

#include "hv_types.h"

#include <string>
#include <vector>

namespace hv {

/// HALCON `select_shape_std(Regions : SelectedRegions : Shape, Percent)`。
/// Shape ∈ {"max_area", "rectangle1"}（"rectangle2" 暂未复刻）。
std::vector<Region> selectShapeStd(const std::vector<Region>& regions,
                                   const std::string& shape, double percent);

} // namespace hv
