// HALCON 20.11 rank_region 复刻（二值 rank 算子）。
//
// 语义（HALCON 20.11 探针逐 run 对拍，见
// _work/rt_probe/gauss_probe/probe_rank*.cpp）：
//   · Width/Height 自动规整为奇数且 ≥3：<3 → 3，偶数 → +1（探针：
//     1/0/-1 → 3，2 → 3，4 → 5）。
//   · 对平面上每个坐标 (r,c)（r,c ≥ 0；负坐标不产生输出），统计以
//     (r,c) 为中心、Height×Width 窗口内的**输入 region 像素数** cnt；
//     cnt ≥ Number 时该点入选。窗口超出坐标 0 的部分自然不计（region
//     像素都在 ≥0 的平面内）。
//   · Number 必须 ∈ [1, Width·Height]（规整后）；越界 HALCON 报 error
//     1303，本实现抛 std::invalid_argument。
//   · 输出可包含输入 region 之外的像素（例如 3×3、Number=1 即 Chebyshev
//     膨胀），但坐标裁剪到 ≥0（贴边 2×2、9×9 的输出 bbox 从 (0,0) 起）。
//   · 空 region → 空 region。补集 region 暂不支持（抛异常）。
#pragma once

#include "hv_types.h"

namespace hv {

/// HALCON `rank_region(Region : RegionCount : Width, Height, Number)`。
Region rankRegion(const Region& region, int width, int height, int number);

} // namespace hv
