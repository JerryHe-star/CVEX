// HALCON mean_image：矩形均值滤波。
//
// 语义依据（HALCON 20.11 探针，probe_simple_ops3/4）：
//   · 掩膜尺寸为偶数时 HALCON 实际用 +1 后的奇数尺寸（4x6 → 5x7，2x2 → 3x3）；
//   · 边界为镜像（reflect-101，不重复边缘像素）；
//   · byte 输出按 floor(sum/area + 0.5) 取整（半值向上），输出仍是 byte；
//   · real 输出为浮点均值（不取整）。
#pragma once

#include "hv_types.h"

namespace hv {

Image meanImage(const Image& src, int maskWidth, int maskHeight);

} // namespace hv
