// HALCON 20.11 Filters/Bit 算子：bit_and / bit_or / bit_xor / bit_not /
// bit_lshift / bit_rshift / bit_mask / bit_slice。
//
// 语义来自 HALCON 20.11 文档与 probe_bit_ops（byte/int1/int2/uint2/int4）：
//   · 像素类型不变；只允许整数类型（byte/int1/int2/uint2/int4）；
//   · bit_and/or/xor 要求两图同尺寸、同类型；
//   · bit_not 按 C 的 ~ 逐位取反；
//   · bit_lshift：Shift 必须 0..bits-1；正向溢出（p > max >> shift）夹到 max，
//     负值沿像素宽度回绕（按 MSVC/C 原始移位结果）；
//   · bit_rshift：算术右移（有符号）或逻辑右移（无符号）；
//   · bit_mask：p & Mask（Mask 为整数，低 width 位参与）；
//   · bit_slice：Bit 必须 1..bits；结果是 p & (1 << (Bit-1))，不归一化成 0/1。
#pragma once

#include "hv_types.h"

namespace hv {

Image bitAnd(const Image& a, const Image& b);
Image bitOr(const Image& a, const Image& b);
Image bitXor(const Image& a, const Image& b);

Image bitNot(const Image& a);
Image bitLShift(const Image& a, int shift);
Image bitRShift(const Image& a, int shift);
Image bitMask(const Image& a, int mask);
Image bitSlice(const Image& a, int bit);

} // namespace hv
