// HALCON 20.11 任意结构元形态学：
//   erosion1 / dilation1 / opening / closing / hit_or_miss
#pragma once

#include "hv_types.h"

namespace hv {

/// HALCON erosion1(Region, StructElement : RegionErosion : Iterations : )。
/// 结构元的参考点取其包围盒中心（与 HALCON 20.11 探针一致）。
Region erosion1(const Region& region, const Region& structElement,
                int iterations = 1);

Region dilation1(const Region& region, const Region& structElement,
                 int iterations = 1);

/// HALCON opening(Region, StructElement : RegionOpening : : )。
Region opening(const Region& region, const Region& structElement);

/// HALCON closing(Region, StructElement : RegionClosing : : )。
Region closing(const Region& region, const Region& structElement);

/// HALCON hit_or_miss(Region, StructElement1, StructElement2 :
///                    RegionHitMiss : Row, Column : )。
Region hitOrMiss(const Region& region, const Region& structElement1,
                 const Region& structElement2, int row, int column);

} // namespace hv
