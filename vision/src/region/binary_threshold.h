// HALCON binary_threshold：自动全局阈值分割（byte 图像）。
//
// 语义依据（HALCON 20.11 探针 probe_simple_ops3 + CIPThresh.c 反编译）：
//   · 'max_separability' = Otsu：在 256 bin 直方图上最大化类间方差，
//     取使 sigma_b 最大的最小灰度 t；两个峰之间平台取最小 t（探针两峰图 t=50）；
//   · 'smooth_histo' = 直方图高斯平滑 + 极小值：
//       sigma 从 1.0 开始，权重 w[k]=round(exp(-k²/2σ²)*1000)，半径 round(4σ)，
//       直方图边界镜像（reflect-101），float32 FMA 累加、乘 1/Σw 后截断；
//       找极小值（HThreshAbsHisto 的上升/下降/平台状态机），sigma *= 1.3，
//       直到极小值 ≤ 1 个（或 sigma ≥ 100）；有极小值时取第一个，否则 127；
//   · light：gray > used；dark：gray <= used（探针逐 run 验证，与文档的
//     “greater or equal” 不同）。
#pragma once

#include "hv_types.h"

#include <string>
#include <vector>

namespace hv {

struct BinaryThresholdResult
{
    Region region;
    int usedThreshold = 0;
};

BinaryThresholdResult binaryThreshold(const Image& image,
                                      const std::string& method,
                                      const std::string& lightDark);

struct CharThresholdResult
{
    Region region;
    int threshold = 0;
};

CharThresholdResult charThreshold(const Image& image,
                                  const Region& histoRegion, double sigma,
                                  double percent);

struct HistoToThreshResult
{
    std::vector<int> minThresholds;
    std::vector<int> maxThresholds;
};

HistoToThreshResult histoToThresh(const std::vector<double>& histogram,
                                  double sigma);

Region binThreshold(const Image& image);

} // namespace hv
