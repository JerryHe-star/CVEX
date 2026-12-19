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

Region erosion2(const Region& region, const Region& structElement, int row,
                int col, int iterations = 1);
Region dilation2(const Region& region, const Region& structElement, int row,
                 int col, int iterations = 1);

Region minkowskiAdd1(const Region& region, const Region& structElement,
                     int iterations = 1);
Region minkowskiSub1(const Region& region, const Region& structElement,
                     int iterations = 1);
Region minkowskiAdd2(const Region& region, const Region& structElement,
                     int row, int col, int iterations = 1);
Region minkowskiSub2(const Region& region, const Region& structElement,
                     int row, int col, int iterations = 1);

/// HALCON opening(Region, StructElement : RegionOpening : : )。
Region opening(const Region& region, const Region& structElement);

/// HALCON closing(Region, StructElement : RegionClosing : : )。
Region closing(const Region& region, const Region& structElement);

/// HALCON top_hat(Region, StructElement : RegionTopHat : : )。
Region topHat(const Region& region, const Region& structElement);

/// HALCON bottom_hat(Region, StructElement : RegionBottomHat : : )。
Region bottomHat(const Region& region, const Region& structElement);

/// HALCON hit_or_miss(Region, StructElement1, StructElement2 :
///                    RegionHitMiss : Row, Column : )。
Region hitOrMiss(const Region& region, const Region& structElement1,
                 const Region& structElement2, int row, int column);

} // namespace hv
