// HALCON 20.11 Filters/Enhancement + 图像镜像：
//   scale_image_max / equ_histo_image / emphasize / illuminate / mirror_image
//
// 语义依据 HALCON 20.11 probe_enhance_ops / probe_enhance_const：
//   · scale_image_max：支持 byte/int2/uint2/int4/real，输出 byte；按
//     (g-min)*255/(max-min) 缩放并 round-half-up；常量图输出 128；
//     HALCON 对非 byte 整数使用类型相关的定点/舍入路径，个别值可能与
//     本实现相差 1。
//   · equ_histo_image：仅 byte/uint2；f(g)=round(cdf(g)*maxVal/N)，
//     maxVal=255/65535，输出同类型。
//   · emphasize：byte/int2/uint2；先做 mean_image 近似低通（镜像边界，
//     mask 偶数按 +1），res = orig + round((orig-mean)*Factor)，裁剪。
//   · illuminate：byte/int2/uint2；val：byte=128，int2/uint2 为全图均值
//     （按 HALCON 20.11 探针确认，文档字面的 median 与实测不符）；
//     res = orig + round((val-mean)*Factor)，裁剪。
//   · mirror_image：支持 byte/int2/uint2/int4/real；模式 row/column/diagonal。
//   Direction/Cyclic/Int1 等未列出的类型不支持。
#pragma once

#include "hv_types.h"

#include <string>

namespace hv {

Image scaleImageMax(const Image& a);
Image equHistoImage(const Image& a);
Image emphasizeImage(const Image& a, int maskWidth = 7, int maskHeight = 7,
                     double factor = 1.0);
Image illuminateImage(const Image& a, int maskWidth = 101, int maskHeight = 101,
                      double factor = 0.7);
Image mirrorImage(const Image& a, const std::string& mode = "row");

} // namespace hv
