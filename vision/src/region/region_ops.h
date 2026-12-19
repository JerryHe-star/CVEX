// HALCON 20.11 region 集合算子复刻：
//   connection   （CChSeg → HRLConnectedComponents）
//   union1       （CUnion1 → HRLUnion 折叠）
//   union2       （CUnion2 → 先 union 全部 Region2，再逐个与 Region1 合并）
//   intersection （CInters → HRLInters）
//   difference   （CDifference → HRLDifference）
//   symm_difference（CSymmDifference → HRLSymmDifference）
//   complement   （CIPCompl → HRLComplement）
//
// 语义要点（反编译 + 运行时探针见 doc/halcon_region_features_shape_trans.md）：
//   · connection 的邻域由 set_system('neighborhood', 4/8) 决定，默认 8；
//     输出分量按“首个游程”的行优先顺序排列，游程内容与输入完全一致。
//   · union1 是所有输入 region 的并集；空输入返回空 Region。
//   · union2 不是逐元素配对：先把 Region2 的全部 region 并成一个 U2，
//     再对 Region1 的每个 region 计算 union(R1[i], U2)，输出个数 == |Region1|。
//     Region2 为空时 U2 为空，输出即 Region1 的副本；不交换性由此而来。
//   · intersection/difference/symm_difference 的第二个输入是元组时，先
//     整体求并（HALCON HPGetURL），再逐个与 Region1 的每个 region 运算；
//     输出个数 == |Region1|。
//   · complement 只翻转 RL 头部的“补集”标志；后续集合运算按
//     ~A∩~B=~(A∪B)、~A\B=~(A∪B)、A\~B=A∩B 等规则处理。
#pragma once

#include "hv_types.h"

#include <vector>

namespace hv {

/// HALCON connection：按 connectivity（4/8，默认 8）拆分连通分量。
/// 空 region 返回空数组。
///
/// maxConnection 对应 HALCON 的 set_system('max_connection', Num)：
/// Num>0 时最多返回 Num 个分量，取**行优先连接顺序的前 Num 个**
/// （不是按面积挑选）。证据（probe_maxconn，4 个分量 A/B/C/D，
/// 面积 4/2/2/1）：mc=2 返回 A,B；mc=3 返回 A,B,C；mc=0 返回全部。
std::vector<Region> connection(const Region& region, int connectivity = 8,
                               int maxConnection = 0);

/// HALCON union1：所有输入 region 的并集。空输入返回空 Region。
Region union1(const std::vector<Region>& regions);

/// HALCON union2：Region2 先整体求并，再逐个并入 Region1。
/// 输出与 region1 一一对应（顺序相同）。
std::vector<Region> union2(const std::vector<Region>& region1,
                           const std::vector<Region>& region2);

/// HALCON intersection：两个 region 的交集。
Region intersection(const Region& a, const Region& b);
/// HALCON intersection 的元组语义：U2=union(region2)，逐个与 region1 求交。
std::vector<Region> intersection(const std::vector<Region>& region1,
                                 const std::vector<Region>& region2);

/// HALCON difference：a \ b。
Region difference(const Region& a, const Region& b);
/// HALCON difference 的元组语义：U2=union(sub)，逐个 region1 \ U2。
std::vector<Region> difference(const std::vector<Region>& region1,
                               const std::vector<Region>& sub);

/// HALCON symm_difference：a △ b = (a \ b) ∪ (b \ a)。
Region symmDifference(const Region& a, const Region& b);
/// HALCON symm_difference 的元组语义：U2=union(region2)，逐个与 region1 运算。
std::vector<Region> symmDifference(const std::vector<Region>& region1,
                                   const std::vector<Region>& region2);

/// HALCON complement：翻转 RL 补集标志（runs 不变）。
Region complement(const Region& region);

/// HALCON get_region_index：返回包含测试像素的区域下标（1-based）。
std::vector<int> getRegionIndex(const std::vector<Region>& regions, int row,
                                int column);
/// HALCON select_region_point：返回所有包含测试像素的区域。
std::vector<Region> selectRegionPoint(const std::vector<Region>& regions,
                                      int row, int column);

} // namespace hv
