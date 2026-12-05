// HALCON 20.11 intensity 复刻。
//
// 语义（HALCON 20.11 探针逐值验证，证据见
// _work/rt_probe/gauss_probe/probe_intensity*.cpp）：
//   · 统计区域与图像定义域的交集（区域可越界，越界部分被裁掉）；
//   · Mean = Σv / n；
//   · Deviation = sqrt(max(0, (Σv² − Σv·Mean) / n))（总体标准差，
//     与 HRLU2Grey 的公式同源）；n = 0 时 Mean = Deviation = 0；
//   · 多通道图像按通道返回元组。
// 验证：byte/int2/real 图像、矩形/行/列/单点/越界区域与 HALCON 的
// Mean/Deviation 逐值一致（12 位有效数字）。
// 性能：单通道走无取模快路径（byte 用 AVX2 sad/madd 求 Σv/Σv²）；
// 真实图 9344×7000 上 100 个矩形一次调用 2.9 ms（HALCON 7.3 ms）。
#pragma once

#include "hv_types.h"

#include <vector>

namespace hv {

struct IntensityResult
{
    std::vector<double> mean;      // 每通道均值
    std::vector<double> deviation; // 每通道总体标准差
};

/// HALCON `intensity(Regions, Image : : : Mean, Deviation)`。
/// 支持单通道 byte/int1/int2/uint2/int4/float 以及多通道 cv::Mat
/// （按 Mat 的通道数逐通道统计）。
IntensityResult intensity(const Region& region, const Image& image);

/// 一次调用统计多个区域（对应 HALCON 把 Regions 作为元组传入）；按区域
/// 并行，结果顺序与输入一致。区域数量较多时比逐个调用快。
std::vector<IntensityResult> intensity(const std::vector<Region>& regions,
                                       const Image& image);

} // namespace hv
