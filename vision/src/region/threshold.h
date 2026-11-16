// HALCON 20.11 threshold 复刻（CIPThresh.c → IP*RLThresh）。
//
// 反编译依据：segmentation/CIPThresh.c sub_18293C660(0x293C660)。
// 关键语义（探针 sem_probe.txt）：
//   · 整数图像先把 Min/Max 按类型钳位并**向零截断**成整数，再检查
//     Min<=Max；Min<0 / Max>上限 / Min>Max → HALCON 3100。
//     例：byte[0.5,254.5] → [0,254]；byte[100.9,100.1] → [100,100]。
//   · real 图像把边界转换成 float 后闭区间比较；NaN 边界返回空 region；
//     Min>Max → 3100；Min=Max=-inf 是 3100 的退化边界。
//   · 多通道图像只使用**第 0 通道**（探针：[0,50] 只选 ch0 命中的列）。
//   · 图像 domain 通过可选参数建模；默认整幅图。
#pragma once

#include "hv_types.h"

namespace hv {

/// HALCON threshold：在 image 的 [minGray,maxGray] 闭区间内取 region。
/// domain 非空时只在 domain 内取值（等价于结果再与 domain 求交）。
/// 阈值非法抛 std::invalid_argument（对应 HALCON 3100）；
/// Complex/VectorField/Int8 抛 std::invalid_argument。
Region threshold(const Image& image, double minGray, double maxGray,
                 const Region* domain = nullptr);

} // namespace hv
