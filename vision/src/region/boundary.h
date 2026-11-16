// HALCON 20.11 boundary 复刻（CIPBoundary → HRLBoundary）。
//
// 反编译依据：morphology/CIPMorpho.c 0x25E6EA0、morphology/HRLContour.c
// HRLBoundary 0x25EA9C0。三种 BoundaryType：
//   · "inner"        = Region \ erode(Region, 3×3 全结构元)
//   · "outer"        = dilate(Region, 3×3 全结构元) \ Region
//   · "inner_filled" = 每个 8 连通分量的外轮廓像素（孔洞忽略），即
//                      HRLToCont 的点集；等价于 outerContourPixels。
// 探针 sem_probe.txt 的边界形状（pixel/2×2/3×3/环/粗框/孔内孤岛/棋盘）
// 与上述语义逐 run 一致。
#pragma once

#include "hv_types.h"

#include <string>

namespace hv {

/// HALCON boundary：type ∈ {"inner","outer","inner_filled"}。
/// 未知 type 抛 std::invalid_argument（对应 HALCON 3406）。
Region boundary(const Region& region, const std::string& type = "inner");

} // namespace hv
