// HALCON 20.11 Filters/Arithmetic 第 1 组（无 Mult/Add 舍入争议的算子）：
// abs_image / invert_image / sqrt_image / min_image / max_image /
// exp_image / log_image / pow_image / sin_image / cos_image / tan_image /
// asin_image / acos_image / atan_image / atan2_image。
// 以及第 2 组（带 Mult/Add）：add_image / sub_image / mult_image /
// div_image / abs_diff_image / scale_image / gamma_image。
//
// 类型/语义依据 HALCON 20.11 probe_arith_ops（见 doc/ARITH_OPS.md）：
//   · abs_image: byte/uint2/real 同类型；int2/int4 同类型（符号边界按位宽回绕）；
//     int1 输出 byte（abs(-128)=128）。
//   · invert_image: byte/uint2 为 max-g；有符号/real 取负。
//   · sqrt_image: 同类型；有符号负数→0；整数结果向下截断；real 负数→0。
//   · min_image/max_image: 同类型逐像素比较。
//   · exp/log/pow、sin/cos/tan、asin/acos/atan、atan2 输出 real；
//     sin/cos/tan/asin/acos/atan 只接受 real；atan2 接受 int1/int2/int4/real；
//     exp/log/pow 接受所有整数类型和 real。
//   · Direction/Cyclic 暂不支持（对应 HALCON 的部分支持，后续单独处理）。
#pragma once

#include "hv_types.h"

#include <string>

namespace hv {

Image absImage(const Image& a);
Image invertImage(const Image& a);
Image sqrtImage(const Image& a);

Image minImage(const Image& a, const Image& b);
Image maxImage(const Image& a, const Image& b);

Image expImage(const Image& a, const std::string& base = "e");
Image logImage(const Image& a, const std::string& base = "e");
Image powImage(const Image& a, double exponent);

Image sinImage(const Image& a);
Image cosImage(const Image& a);
Image tanImage(const Image& a);
Image asinImage(const Image& a);
Image acosImage(const Image& a);
Image atanImage(const Image& a);
/// atan2(y, x) = atan(ImageY / ImageX)，角度为弧度。
Image atan2Image(const Image& y, const Image& x);

// ---- 带 Mult/Add 的算术算子 ------------------------------------------------
Image addImage(const Image& a, const Image& b, double mult = 1.0,
               double add = 0.0);
Image subImage(const Image& a, const Image& b, double mult = 1.0,
               double add = 0.0);
Image multImage(const Image& a, const Image& b, double mult = 1.0,
                double add = 0.0);
Image divImage(const Image& a, const Image& b, double mult = 1.0,
               double add = 0.0);
Image absDiffImage(const Image& a, const Image& b, double mult = 1.0);
Image scaleImage(const Image& a, double mult = 1.0, double add = 0.0);

/// 广义 gamma 编码/解码。支持 byte/uint2/real 输入，输出同类型。
/// maxGray 必须与图像类型匹配（byte 通常 255，uint2 通常 65535）。
Image gammaImage(const Image& a, double gamma, double offset,
                 double threshold, double maxGray, bool encode);

} // namespace hv
