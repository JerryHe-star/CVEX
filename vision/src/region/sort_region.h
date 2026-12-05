// HALCON 20.11 sort_region 复刻（6 种点模式 + 'character' 文本行模式）。
//
// 参考点（HALCON 20.11 探针逐序对拍，见
// _work/rt_probe/gauss_probe/probe_sortreg*.cpp）：
//   · first_point ：(row1, 首个游程的 cb)
//   · last_point  ：(row2, **最后一个游程的 cb**) —— 文档写“最后一行最高列”，
//                   但实测列排序用最后游程的起点（ce 只在 upper_right 等
//                   模式下使用；例如 5×101 的块 + (1,50) 单点：列序按
//                   cb 0<50，若按 ce 100>50 会相反）。
//   · upper_left  ：bbox (row1, col1)
//   · upper_right ：bbox (row1, col2)
//   · lower_left  ：bbox (row2, col1)
//   · lower_right ：bbox (row2, col2)
//
// 排序：RowOrColumn='row' → 先 row 后 col；'column' → 先 col 后 row；
// Order='true' 递增、'false' 递减（两个键同时反向）；相同键保持输入顺序
// （稳定排序）。空 region 从输出中剔除（探针：输入 A+空 → 输出仅 A；
// 只给空 region → 空输出）。
// 残余：并列键的相对顺序。HALCON 内部用不稳定排序（实测全等键 n=2..9
// 的置换为 [1,0]/[2,1,0]/[2,3,0,1]/[3,4,2,0,1]/[3,4,5,0,1,2]/…），
// 复刻需移植其 HSort 实现；本实现按稳定排序保持输入顺序，golden 用
// 无并列键的 region 集验收键定义。
// 'character'（文本行模式，2026-11-27 探针 probe_sortchar2.cpp）：
//   · 'row'：两 region 的**行区间重叠 >= 2 像素**
//     （min(row2)-max(row1)+1 >= 2）→ 同一文本行，比较首点 cb；
//     否则比较 row1；相等则保持输入顺序。
//   · 'column' 对称：列重叠 >= 2 → 比较 row1，否则比较 cb。
//   d 扫描实测：3 行高的一对，d=1 按列（重叠 2 行）、d>=2 按行；
//   9 行 vs 3 行容差 7（正好重叠 2 行）。golden
//   tests/data/sort_region_character_golden.txt（布局整体平移消除相同
//   region，避免触发并列键不稳定排序）。
#pragma once

#include "hv_types.h"

#include <string>
#include <vector>

namespace hv {

/// HALCON `sort_region(Regions : SortedRegions : SortMode, Order, RowOrColumn)`。
/// SortMode ∈ {"first_point","last_point","upper_left","upper_right",
/// "lower_left","lower_right","character"}；Order ∈ {"true","false"}；
/// RowOrColumn ∈ {"row","column"}。
std::vector<Region> sortRegion(const std::vector<Region>& regions,
                               const std::string& sortMode,
                               const std::string& order,
                               const std::string& rowOrColumn);

} // namespace hv
