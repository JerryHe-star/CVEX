// HALCON 20.11 固定核边缘算子：prewitt_amp / kirsch_amp / roberts。
//
// 语义依据 HALCON 20.11 probe_edge_ops（8×8 图像，byte/int2/uint2）：
//   · 输入仅支持 byte/int2/uint2；输出同类型；
//   · 边界为 reflect-101（镜像且不重复边缘像素）；
//   · prewitt_amp = |max(|A|,|B|) / 2|，整数除法后按类型范围裁剪；
//   · kirsch_amp = 8 个 Kirsch 方向掩膜最大绝对响应 / 2，再裁剪；
//   · roberts：FilterType ∈ roberts_max/gradient_max/gradient_sum，
//     结果存于 2×2 块的 D 像素，按类型范围裁剪；
//   · byte 输出按 [0,255] 裁剪；int2/uint2 按各自最大值裁剪。
// 与 probe 的 8×8 byte/int2/uint2 输出逐值一致。
#pragma once

#include "hv_types.h"

#include <string>

namespace hv {

Image prewittAmp(const Image& a);
Image kirschAmp(const Image& a);
Image roberts(const Image& a, const std::string& filterType = "roberts_max");

struct PrewittDirResult
{
    Image amplitude;
    Image direction;
};
PrewittDirResult prewittDir(const Image& a);

} // namespace hv
