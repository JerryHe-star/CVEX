// HALCON 20.11 binomial_filter 复刻（filter/CIPBinomial.c）。
//
// 算法【反编译 + 冲激回归】：
//   掩膜 k×k（k 为奇数）等价于 (k-1)/2 遍 3×3 平滑，每遍：
//       纵：S[y][x] = I[y-1][x] + 2·I[y][x] + I[y+1][x]     （不取整）
//       横：O[y][x] = (S[x-1] + 2·S[x] + S[x+1] + 8) >> 4    （一次取整）
//   边界：镜像（reflect-101）。反编译里就是
//   `(v133 + v138 + 2*v128 + 8) >> 4`（CIPBinomial.c:1906）。
//   验证：9×9 冲激响应，k=3/5/7/9/11/15 与 HALCON 逐值相同（81/81），
//   golden 见 tests/data/filters_golden.txt 的 BINOMIAL 段。
//
// 目前只支持**正方形**掩膜（k×k）。矩形掩膜 HALCON 走不同的 pass 组合，
// 尚未逐值验证，调用时抛 std::invalid_argument。
#pragma once

#include "hv_types.h"

namespace hv {

/// HALCON `binomial_filter(Image, ImageBinomial : MaskWidth, MaskHeight)`。
/// 只支持 byte / uint2 / int2 / int4 / real 的单通道图；k 必须是奇数且 >= 1。
Image binomialFilter(const Image& src, int maskWidth, int maskHeight);

} // namespace hv
