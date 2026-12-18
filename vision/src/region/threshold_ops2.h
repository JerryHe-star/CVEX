// HALCON 20.11 第二批阈值算子：
//   fast_threshold / hysteresis_threshold / auto_threshold
#pragma once

#include "hv_types.h"

#include <vector>

namespace hv {

/// HALCON fast_threshold：先扫描 r % MinSize == 0 的行，再从种子点按
/// 8 邻域生长；结果与 threshold 不完全相同（快路径语义）。
Region fastThreshold(const Image& image, double minGray, double maxGray,
                     int minSize);

/// HALCON hysteresis_threshold：High 以上为种子，向 Low 以上像素生长，
/// 最多 MaxLength 步（8 邻域）。
Region hysteresisThreshold(const Image& image, double low, double high,
                           int maxLength);

/// HALCON auto_threshold：直方图平滑后按峰间谷值分段，返回各灰度段区域。
std::vector<Region> autoThreshold(const Image& image, double sigma);

} // namespace hv
