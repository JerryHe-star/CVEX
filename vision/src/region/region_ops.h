// HALCON 20.11 region 集合算子复刻：
//   connection   （CChSeg → HRLConnectedComponents）
//   union1       （CUnion1 → HRLUnion 折叠）
//   union2       （CUnion2 → 先 union 全部 Region2，再逐个与 Region1 合并）
//
// 语义要点（反编译 + 运行时探针见 doc/halcon_region_features_shape_trans.md）：
//   · connection 的邻域由 set_system('neighborhood', 4/8) 决定，默认 8；
//     输出分量按“首个游程”的行优先顺序排列，游程内容与输入完全一致。
//   · union1 是所有输入 region 的并集；空输入返回空 Region。
//   · union2 不是逐元素配对：先把 Region2 的全部 region 并成一个 U2，
//     再对 Region1 的每个 region 计算 union(R1[i], U2)，输出个数 == |Region1|。
//     Region2 为空时 U2 为空，输出即 Region1 的副本；不交换性由此而来。
#pragma once

#include "hv_types.h"

#include <vector>

namespace hv {

/// HALCON connection：按 connectivity（4/8，默认 8）拆分连通分量。
/// 空 region 返回空数组。
std::vector<Region> connection(const Region& region, int connectivity = 8);

/// HALCON union1：所有输入 region 的并集。空输入返回空 Region。
Region union1(const std::vector<Region>& regions);

/// HALCON union2：Region2 先整体求并，再逐个并入 Region1。
/// 输出与 region1 一一对应（顺序相同）。
std::vector<Region> union2(const std::vector<Region>& region1,
                           const std::vector<Region>& region2);

} // namespace hv
