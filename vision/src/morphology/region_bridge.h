// hv::Region <-> match::regionMorph::Region 适配层。
//
// 现有 regionMorphology 算法已经用 HALCON 20.11 验证；迁移期用它做
// “新数据结构 -> 已验证算法 -> 新数据结构”的桥，保证行为不变。
#pragma once

#include "hv_types.h"
#include "regionMorphology.h"

namespace hv {

match::regionMorph::Region toRegionMorph(const Region& region);
Region fromRegionMorph(const match::regionMorph::Region& region);

} // namespace hv
