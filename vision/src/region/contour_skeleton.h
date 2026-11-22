// HALCON 20.11 gen_contours_skeleton_xld 复刻。
//
// 输入 1 像素宽骨架 region，输出按 8 邻域链走法切分的 XLD 轮廓。
// 语义来自 HALCON 20.11 反编译 + 探针：
//   · 分叉点（junction）被重复包含在每条分支里；
//   · 分支顺序 = 分支起点的扫描序；
//   · Length 是每条输出轮廓的最少点数，严格小于则丢弃；
//   · 20.11 的 Mode 只接受 "filter"（'nofilter' 也返回 1302）。
//
// 走线实现来自 vision_matching 建模链中已与 HALCON 逐点对拍的代码
// （pcb_focus L0 114 条链逐点顺序全等），此处搬为公开 API。
#pragma once

#include "hv_types.h"

#include <string>
#include <vector>

namespace hv {

/// HALCON `gen_contours_skeleton_xld(Skeleton, Contours, Length, Mode)`。
/// 输出坐标 x=col、y=row（HALCON XLD 约定）。
/// Length <= 0 或 Mode != "filter" 抛 std::invalid_argument（HALCON 1302）。
std::vector<XldCont> genContoursSkeletonXld(const Region& skeleton,
                                            int length,
                                            const std::string& mode = "filter");

} // namespace hv
