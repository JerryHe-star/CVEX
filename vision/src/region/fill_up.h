// HALCON 20.11 fill_up / fill_up_shape 复刻。
//
// 反编译依据：
//   region/CIPFillUp.c  CFillUp(0x27AFBE0) / CFillUpFeat(0x27AFE40)
//   region/HRLFillUp.c  HRLFillUp(0x2806970) / HRLFillUpShape(0x2806D60)
//
// 语义（探针 sem_probe.cpp）：
//   · fill_up：填掉所有孔（4 连通背景中不接触 bbox 外扩 1 矩形的分量）。
//     游程数 <4 或带“已填充”缓存标志时原样复制；补集 region 返回空。
//   · fill_up_shape：只填 Feature 值落在 [Min,Max]（闭区间）内的孔；
//     外部背景不参与特征判断。Min>Max 时一个孔都不填（返回原 region）。
//     Feature 只接受 area/compactness/convexity/anisometry/phi/ra/rb/
//     inner_radius/outer_radius，其它字符串 HALCON 返回 1301。
#pragma once

#include "hv_types.h"

#include <string>

namespace hv {

/// HALCON fill_up：填补 region 的所有孔洞。
Region fillUp(const Region& region);

/// HALCON fill_up_shape：只填 Feature ∈ [minValue, maxValue] 的孔。
/// 未知 Feature 抛 std::invalid_argument（对应 HALCON 1301）。
Region fillUpShape(const Region& region, const std::string& feature,
                   double minValue, double maxValue);

} // namespace hv
