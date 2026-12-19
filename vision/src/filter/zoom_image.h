// HALCON zoom_image_factor：按比例缩放图像（nearest_neighbor / bilinear / constant）。
//
// 语义依据（HALCON 20.11 探针，probe_simple_ops5 / probe_simple_ops4）：
//   · 输出尺寸 = round(输入尺寸 * Scale)；
//   · 源坐标 = ((o + 0.5) / Scale - 0.5)，用 20 位定点数表示：
//       A = round(2^20 / Scale)，coord_fixed = ((2o+1) * A - 2^20) / 2
//     取整（floor）后得到整数像素与小数权重；nearest 即 floor(coord_fixed / 2^20)。
//     该模型对 0.5 / 1.0 / 1.25 / 2.0 等“二进制友好”比例逐像素一致；
//     对 0.7 / 1.3 这类比例，HALCON 的定点权重细节尚未完全复刻（±1 gray，
//     与 COMPARE_REPORT 的已知差异同级），见 doc/todo.md。
//   · 边界：bilinear/nearest 用复制（clamp）；constant 对越界样本取 0。
//   · 输出类型与输入相同；byte 输出按 floor(v+0.5) 取整并饱和。
#pragma once

#include "hv_types.h"

#include <string>

namespace hv {

/// interpolation: "nearest_neighbor" | "bilinear" | "constant"
Image zoomImageFactor(const Image& src, double scaleWidth, double scaleHeight,
                      const std::string& interpolation);

/// HALCON zoom_image_size：目标尺寸缩放。
Image zoomImageSize(const Image& src, int width, int height,
                    const std::string& interpolation);

} // namespace hv
