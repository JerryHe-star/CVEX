// HALCON 20.11 图像统计/增强滤波辅助算子：
//   highpass_image / deviation_image / entropy_image / lut_trans。
#pragma once

#include "hv_types.h"

#include <vector>

namespace hv {

Image highpassImage(const Image& src, int width, int height);
Image deviationImage(const Image& src, int width, int height);
Image entropyImage(const Image& src, int width, int height);
Image lutTrans(const Image& src, const std::vector<int>& lut);

} // namespace hv
