// HALCON 20.11 distance_transform 复刻。
//
// 反编译/探针依据（doc/halcon_edges_noise_dist_skeleton_trans.md §2）：
//   · 入口链【反编译】region/CIPDistTrans.c：CIPDistanceTransform（0x278B120）
//     → HRLDistanceTransform（0x278B6E0）→ sub_18278B720（0x59A0，SSE/AVX2
//     两套，按 qword_183DA4D40 分派）；输出图像类型是 int4（【探针】）。
//   · 参数【反编译 + 探针】：Metric ∈ {city-block, chessboard, octagonal}，
//     Foreground 默认 'false'，Width/Height 是输出尺寸（1..0x7FFF，
//     越界 1303/1304）；空 region → 4056。
//   · 值语义【探针】：Foreground='false' 时 region 内为 0、外部是到 region 的
//     距离；'true' 时 region 外（含图像外）为 0、内部是到背景的距离。
//   · 离散定义【探针 + 回归】：24×16 游程区域上三种 metric × 两种 Foreground
//     共 2304 个值与本实现逐值相同（tests/data/ops4_golden.txt 的 DT_RUN 段）。
//     前向/后向各扫一遍的掩膜权重：
//       city-block  4 邻域 1，对角 2（等价 L1）
//       chessboard  4 邻域 1，对角 1
//       octagonal   4 邻域 1，对角 2，马步 (2,1)/(1,2) 2
//     octagonal 不是解析式 max+min/2（§2.3），但上面这组权重能逐值复现。
#pragma once

#include "hv_types.h"

#include <string>

namespace hv {

/// HALCON `distance_transform(Region, DistanceImage, Metric, Foreground,
/// Width, Height)` 的复刻，输出 int4 图像。
///
/// metric: "city-block" / "chessboard" / "octagonal"；未知值抛
///         std::invalid_argument（对应 HALCON 1301）。
/// region 先裁剪到 [0,width-1]×[0,height-1]；空 region 抛
/// std::invalid_argument（HALCON 4056）。补集 region 不支持。
Image distanceTransform(const Region& region, const std::string& metric,
                        bool foreground, int width, int height);

} // namespace hv
