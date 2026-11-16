// HALCON 20.11 skeleton 复刻（CIPSkel.c → IPThinning）。
//
// 公开 skeleton 算子与 shape 模型建模链使用同一个 IPThinning
// （RVA 0x27DE500）。本库的 match::regionMorph::Thinning 已用 HALCON
// 公开 skeleton 作 oracle 在 117 组真实 NMS 输入上逐像素验证，因此这里
// 只做 hv::Region 适配。
#pragma once

#include "hv_types.h"

namespace hv {

/// HALCON skeleton：区域细化（每次迭代删除 1 像素宽的边缘）。
Region skeleton(const Region& region);

} // namespace hv
