// HALCON 20.11 smooth_image 复刻。
//
// smooth_image(Image : ImageSmooth : Filter, Alpha : )
//   Filter = "gauss" | "deriche1" | "deriche2"
//
// 验证状态：
//   · gauss    ：256×256 随机图 + 多 Alpha 冲激 + 常量图逐值一致。
//                系数表来自 HALCON info_smooth（1/1024 整数核）。
//   · deriche1 ：(1+α|d|)e^{-α|d|} 的可分离递推；9×9 冲激/常量图逐值一致，
//                64×64 随机图仅个别边界像素差（边界填充长度仍在收敛）。
//   · deriche2 ：可分离二阶 IIR。已按 IPRecFilter.c sub_18185A960 的
//                F/B 状态形式复刻：
//                  F[k]=x[k-1]+v16·x[k-2]+d1·F[k-1]+d2·F[k-2]
//                  B[k]=v17·x[k]+d2·x[k+1]+d1·B[k+1]+d2·B[k+2]
//                  out[k]=g·(F[k+1]+B[k+1])
//                v16=(sinα-cosα)E, v17=(sinα+cosα)E, d1=2Ecosα,
//                d2=-E², g=(1+E²-2Ecosα)/(2Esinα+1-E²)。
//                边界初值来自 xdest_fsize(2,0)（halcon.dll 导出符号，
//                probe_xdest 实测）：w[0]=1，
//                w[k]=(cosαk+sinαk)E^k（αk<3π/4）；
//                F[1]/F[2]（输出 out[0]/out[1] 使用）与 B[n-1]/B[n]
//                用该权重对 reflect-101 镜像样本做卷积，递推从 F[3]/
//                B[n-2] 开始。
//                验证：64×64 随机 byte 图（tests/data/der2_rand_golden.txt）
//                在 α=0.5/1.0/1.5 下逐字节 **0 失配**（含边界）；
//                9×9 冲激 golden 逐值一致。
#pragma once

#include "hv_types.h"

#include <string>

namespace hv {

/// HALCON `smooth_image`（byte 图）。Alpha > 0。
/// Filter 非法 → std::invalid_argument（HALCON 1301）；Alpha <= 0 → 1201。
Image smoothImage(const Image& src, const std::string& filter, double alpha);

/// HALCON `edges_image(..., 'deriche2', Alpha, 'none', ...)` 的幅值图
/// （等价于内部 IPEdges(filter=deriche2) 的 amp 平面），CV_64F。
///
/// 证据与推导（_work/rt_probe/gauss_probe）：
///   · 1D 核（probe_line2/3，real 输入逐值到 1e-8）：
///       smoothing s[k] = g·(cos αk + sin αk)·E^k（双边对称），
///         g=(1+E²−2Ecosα)/(2Esinα+1−E²)，E=e^{−α}；
///       derivative d[k] = −c·sin(αk)·E^k（k≥1，奇对称），
///         c = 1/Σ_{k≥1} sin(αk)E^k（单位阶跃响应峰值 = 1）；
///   · 2D 可分离：gx = S_y(H_x I)，gy = S_x(H_y I)。
///     幅值合成与 HALCON sub_181839160 一致：ratio=min/max、
///     idx=trunc(ratio·64)、deg=round(atan(idx/64)·180/π)（0..45°）、
///     coef=sec(deg)（IPCDCorrection 表），amp=floor(max·coef+0.5)。
///     平滑轴用 `deriche2Line`：反编译确认 IPFFVDSFilter(deriche2)
///     用的是 xdest_fsize(2,0) **平滑**权重，其 prologue 递推已在
///     smooth_image 的 deriche2 golden 上逐字节验证。
///   · 导数轴用 1D 核直接卷积 + mirror-101（与 HALCON 1D 实测一致；
///     内部 AmpPhi 的 end 侧 prologue 还有 ±1 的边界瞬态，见
///     doc/todo.md）。
///   · 与公开 `edges_image('deriche2')` 对比：2912/4096 完全相同、
///     平均差 0.615、最大 9；与内部 IPFBVDEAmpPhi amp 逐值 1601
///     （hypot 版分别为 2866/0.65 与 1497）。
///
/// Alpha <= 0 → std::invalid_argument。src 必须是 CV_8U。
cv::Mat deriche2Amplitude(const cv::Mat& src, double alpha);

} // namespace hv
