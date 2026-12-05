// HALCON 20.11 sobel_amp 复刻（filter/IPSobel.c）。
//
// 语义（反编译 sub_1818EEFA0/sub_1818CFD80 + HALCON 20.11 逐值探针，
// 证据见 _work/rt_probe/gauss_probe/probe_sobel_*）：
//   gx(r,c) = [I(r-1,c+1) + 2·I(r,c+1) + I(r+1,c+1)]
//           - [I(r-1,c-1) + 2·I(r,c-1) + I(r+1,c-1)]
//   gy 为其转置；边界 mirror-101（i<0 → -i，i>=n → 2n-2-i）。
//   · 'x'/'y'  → int1：gx>>2 / gy>>2（算术右移，向 -∞ 取整），
//                裁剪到 [-128,127]（逐值验证 64/64）。
//   · 'sum_abs' → byte：(|gx| + |gy|)>>2，裁剪 [0,255]（逐值验证）。
//   · 'sum_sqrt'→ byte：trunc(sqrt(gx² + gy²)/4)，裁剪 [0,255]（逐值验证）。
//   · 'thin_sum_abs' / 'thin_max_abs' → byte：可分非极大值抑制
//         gxmax = |gx| >= |gx(r,c±1)|
//         gymax = |gy| >= |gy(r±1,c)|
//         !gxmax && gymax → |gy|>>2；gxmax && !gymax → |gx|>>2；
//         gxmax && gymax  → (|gx|+|gy|)>>2 / max>>2；否则 0。
//       HALCON 的 RLE worker 对图像**最后一行**不做细化，直接输出幅值
//       （两个探针图逐像素一致），本实现同样处理。
//   · 输入为 byte 时 'x'/'y' 的输出类型为 int1，其余为 byte；与 HALCON
//     逐像素一致（8×8/10×7 探针，thin 的顶行除外，见下方残余）。
//
// 非 byte 输入（HALCON 20.11 只支持 int2/uint2/real；int1/int4 报 error
// 9001，本实现同样抛 invalid_argument）：
//   · 'x'/'y'：int2/uint2 输入 → int2（gx>>2 算术右移后饱和到
//     [-32768,32767]，与 HALCON 的 32767 饱和逐值一致）；real 输入 →
//     real 且**不做 1/4 归一化**（输出原始 Sobel 和，探针
//     probe_sobel_case/probe_sobel_edge*）。
//   · 'sum_abs'：与输入同类型，( |gx|+|gy| )>>2（real：/4）。
//   · 'sum_sqrt'：与输入同类型，trunc(sqrt(gx²+gy²)+0.5)>>2
//     （反编译 IPSobel.c:3230/3533 的 (int)(sqrt(v)+0.5) 再右移；
//     real 输入为 sqrt(gx²+gy²)/4，无 +0.5）。
//   · 'thin_*'：与输入同类型；比较与取值都用 q(v)=(v+3)>>2（“四舍五入
//     后右移”，由 probe_sobel_variant/rand16 反推），NMS 规则同 byte
//     （对 q 值取 |·| 后比较）；real 输入用 |gx|/4 比较与输出。
//     注：HALCON 的 int2/uint2 sum_sqrt 在 gx²+gy² 超出 int32 时会崩溃
//     （probe_sobel_edge：uint2 冲激 30000 → 段错误），本实现用 double，
//     无此限制。
//   · golden：tests/data/sobel_types_golden.txt（8×8 结构图 + 16×16/32×32
//     随机图 × byte/int2/uint2/real × 6 种 FilterType × Size 3/5/7/9/11/13，
//     thin 比对第 1..h-2 行）。
//
// Size > 3（5/7/9/11/13）：HALCON 参考手册给出等价管线
//     G = gauss_image(I, Size-2);  E = sobel_amp(2*G, FilterType, 3)
// 实测（本题探针）：
//   · gauss_image 的 1D 整数核（分母为 2 的幂，单位冲激可读出）：
//       3:[247,530,247]/1024   5:[11,62,110,62,11]/256
//       7:[19,57,111,138,111,57,19]/512
//       9:[140,340,635,920,1050,...]/5120
//       11:[420,900,1620,2440,3140,3440,...]/20480
//     byte 走整幅 2D 求和后一次 floor(s/D²+0.5)；int2/uint2 走纵向+横向
//     两遍、每遍 floor(s/D+0.5)（两类型实现不同，已逐值验证）。
//   · 整数类型把 ×2 折进宽中间量：x/y=(2gx)>>2、sum_abs=(2|gx|+2|gy|)>>2、
//     sum_sqrt=round(hypot(gx,gy))>>1、thin 用 (2v)>>2（byte）/
//     ((2v+3)>>2)（16 位）做 NMS；
//   · real 的 x/y 不乘 2，幅度类乘 2（sum_abs=(|gx|+|gy|)/2）。
//   · 残余：real + Size>3 的 gauss 是 float32 SIMD 累加，求和次序未复刻，
//     与 HALCON 的差在 float32 末位（实测相对误差 ≤2.5e-5）。
//
// 性能（2026-11-24，与 HALCON 同输入对比，见 doc/todo.md §F.2.1/F.2.2）：
//   · 非 thin：可分两阶段——每个源行只做一次横向预计算
//       d[c]=p[c+1]-p[c-1]、h[c]=p[c-1]+2p[c]+p[c+1]（mirror-101），
//       gx=d(r-1)+2d(r)+d(r+1)、gy=h(r+1)-h(r-1)；
//     与逐行 3×3 直算逐值等价，输入带宽 3×→1×；行缓冲用线程本地
//     scratch（避免每个并行任务反复分配）。
//   · thin：3 行 gx/gy 环形缓冲 + AVX2 可分 NMS。
//   · 真实图 9344×7000：16 线程 10–13 ms/项（HALCON 80–94 ms 的 thin、
//     17–21 ms 的 x/y/sum）；单线程除 sum_sqrt 外均与 HALCON 持平或更快。
//
// 残余（文档化）：
//   · real + Size>3 的 gauss 求和次序未复刻（float32 末位，≤2.5e-5 相对）。
//   · thin_* 的**首行/末行**在 HALCON 中取决于 NMS 对平面数组的越界读
//     （sub_1818CFD80 的 NMS 用 v111[±width] 直接索引；非 byte 路径同样
//     如此，且末行也不是“未细化”），结果依赖堆内存/相邻平面内容；本实现
//     改用 mirror-101。byte 的 10×7 探针顶部有 2 个像素不同、8×8 完全
//     一致；非 byte golden 因此只断言第 1..h-2 行（探针 rand16 证实首末
//     行的结果随上一次滤波调用变化）。
#pragma once

#include "hv_types.h"

#include <string>

namespace hv {

/// HALCON `sobel_amp(Image : EdgeAmplitude : FilterType, Size)`。
/// FilterType ∈ {"thin_sum_abs","thin_max_abs","sum_abs","sum_sqrt","x","y"}；
/// 支持 byte/int2/uint2/real 单通道输入与 Size ∈ {3,5,7,9,11,13}（其它
/// 像素类型抛 std::invalid_argument，与 HALCON 的 error 9001 对应）。
Image sobelAmp(const Image& src, const std::string& filterType, int size);

} // namespace hv
