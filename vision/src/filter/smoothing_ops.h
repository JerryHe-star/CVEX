// HALCON 20.11 Filters/Smoothing 矩形核算子：
//   median_rect / rank_rect / sigma_image / mean_sp / eliminate_sp。
// 这组算子的边界按 HALCON 探针均为镜像边界（mirror-101）。
#pragma once

#include "hv_types.h"

namespace hv {

Image medianRect(const Image& src, int maskWidth, int maskHeight);
Image rankRect(const Image& src, int maskWidth, int maskHeight, int rank);
Image sigmaImage(const Image& src, int maskHeight, int maskWidth,
                 double sigma);
Image meanSp(const Image& src, int maskWidth, int maskHeight,
             double minThresh, double maxThresh);
Image eliminateSp(const Image& src, int maskWidth, int maskHeight,
                  double minThresh, double maxThresh);

} // namespace hv
