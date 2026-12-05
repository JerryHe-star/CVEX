// HALCON 20.11 partition_rectangle 复刻。
//
// 语义（HALCON 20.11 探针逐 region 对拍，见
// _work/rt_probe/gauss_probe/probe_partition.cpp）：
//   · 以 region 的包围盒为基准，逐轴决定是否切分：
//        extent < 1.5 * Size → 该轴不切（只有 1 段）；
//        否则段数 n = (int)(extent / Size + 0.5)（half-up 取整）。
//   · 包围盒按 n 段近似等分，分界点 = 包围盒起点 + (int)(k*extent/n + 0.5)
//     （k = 0..n，末段终点取包围盒终点，避免漂移）。
//   · 每个网格单元与 region 求交；**空单元也输出**（空 region 占位），
//     顺序为行优先（外层行、内层列）。
//   · 两轴都不切时输出即为原 region 的副本。
//
// 例（探针）：20×20 包围盒、7×4 → 列 [0..6][7..12][13..19]（3 段）、
// 行 5 段；10×10、4×4 → 3×3 段，宽/高 [3,4,3]；15×15、10×10 → 2×2 段
// （分界 8/7）。
#pragma once

#include "hv_types.h"

#include <vector>

namespace hv {

/// HALCON `partition_rectangle(Region : Partitioned : Width, Height)`。
/// Width/Height <= 0 抛 std::invalid_argument；空 region（或补集）输入
/// 返回空数组。
std::vector<Region> partitionRectangle(const Region& region, double width,
                                       double height);

} // namespace hv
