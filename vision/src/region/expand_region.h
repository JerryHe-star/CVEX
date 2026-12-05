// HALCON 20.11 expand_region 复刻（仅 Mode='image'）。
//
// 语义（HALCON 20.11 探针逐 run 对拍，见
// _work/rt_probe/gauss_probe/probe_expand*.cpp）：
//   · 实现按 HALCON 的全局波前模型（CIPExpand.c sub_1828AE4C0）：
//     标签平面（region i → i+1，重叠 → -1）→ 重叠像素释放为自由(0) →
//     按行优先把所有标注像素入 FIFO → 邻居(下/左/右/上)先到先得，
//     深度 ≤ Iterations；该模型在 35 组 golden（固定 23 + 随机 12）上
//     逐 run 一致，包含并列归属与重叠释放。
//   · 域：所有输入 region ∪ ForbiddenArea 的 [0..maxRow2] × [0..maxCol2]
//     （探针：只有 2x2 区域时只向上/左长、右/下被域边界挡住；加一面
//     (0,8)-(20,9) 的禁区墙后，向下可以长到 maxRow2=20）。
//   · 每个输出 region_i 取得“在域内、不在 ForbiddenArea 中、与 region_i
//     的 4 连通 BFS 距离 ≤ Iterations”的像素；同一像素被多个 region
//     争用时取距离更小者，距离相同取**下标更小**者（探针 tie3/vert2：
//     (5,6) 在两像素正中归第一个 region）。
//   · 距离是**受限空间**的 BFS 距离：禁区墙会挡住路径（墙另一侧的像素
//     即使曼哈顿距离更小也不会被分配到）。
//   · Iterations=0 → 原样返回；负数 HALCON 报 error 1301（抛异常）；
//     Iterations='maximal' → 迭代到收敛（等价于距离上限无穷大）。
//   · Mode='region'：HALCON 文档与探针一致——**不扩张**，只拆分相互重叠的
//     region。不重叠时输出即输入（已实现）；重叠拆分是另一套收缩-扩张
//     算法（CIPExpand.c sub_1828AE4C0），未复刻，检测到重叠即抛异常。
//   · 空 region 输出空 region，且不参与域计算。
#pragma once

#include "hv_types.h"

#include <string>
#include <vector>

namespace hv {

/// HALCON `expand_region(Regions, ForbiddenArea : RegionExpanded : Iterations,
/// Mode)`：Mode='image' 完整实现；'region' 仅支持无重叠情形。
std::vector<Region> expandRegion(const std::vector<Region>& regions,
                                 const Region& forbiddenArea, int iterations,
                                 const std::string& mode);

/// Iterations 为 HALCON 的 HTuple 形式：整数或 'maximal'（迭代到收敛）。
std::vector<Region> expandRegion(const std::vector<Region>& regions,
                                 const Region& forbiddenArea,
                                 const std::string& iterations,
                                 const std::string& mode);

} // namespace hv
