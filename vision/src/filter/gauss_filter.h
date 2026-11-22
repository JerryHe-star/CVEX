// HALCON 20.11 gauss_filter 复刻（filter/CIPGauss.c，定点路径）。
//
// 算法【256×256 随机图 + 多尺寸冲激 + 常量图联合验证，0 误差】：
//   · 对称 Q2 核（×4 后为整数，和 1024），两遍可分离（纵向、横向）；
//   · 两遍之间**不取整**：第一遍结果以 1/1024 存 int32，第二遍累加到
//     1/1024²，最后一次 (s + 2^19) >> 20 四舍五入；
//   · 边界 reflect-101（s(-1)=s(1)、s(n)=s(n-2)）。
// Size 3/5/7/9/11 全部支持；其它值抛 std::invalid_argument（HALCON 3022）。
#pragma once

#include "hv_types.h"

namespace hv {

/// HALCON `gauss_filter(Image, ImageGauss : Size)`（byte 图）。
Image gaussFilter(const Image& src, int size);

} // namespace hv
