// HALCON 20.11 骨架算子族：junctions_skeleton / split_skeleton_lines /
// split_skeleton_region（skeleton 本体见 skeleton.h）。
//
// 语义来自 HALCON 20.11 文档 + 探针 + 反编译（CIPSkel.c / CIPLabel.c /
// HRLToCont.c），见 doc/SKELETON_OPS.md：
//   · junctions_skeleton：输出端点（8 邻域度数 == 1）与分叉点（度数 >= 3）
//     两个 region；
//   · split_skeleton_*：把单像素、无分支的线按“点到弦的 L1 距离”递归切分，
//     阈值 MaxDistance；split_skeleton_lines 输出每段的起止点（整数坐标，
//     方向取决于线的走线方向），split_skeleton_region 输出每段原始像素。
#pragma once

#include "hv_types.h"

#include <vector>

namespace hv {

struct SkeletonJunctions
{
    Region endPoints;
    Region junctionPoints;
};

/// HALCON `junctions_skeleton(Region : EndPoints, JuncPoints : :)`。
SkeletonJunctions junctionsSkeleton(const Region& region);

struct SkeletonLine
{
    int beginRow = 0;
    int beginCol = 0;
    int endRow = 0;
    int endCol = 0;
};

/// HALCON `split_skeleton_lines(SkeletonRegion : : MaxDistance :
///                              BeginRow, BeginCol, EndRow, EndCol)`。
/// 返回每段的起止点；MaxDistance <= 0 时按 1 处理。
std::vector<SkeletonLine> splitSkeletonLines(const Region& region,
                                             int maxDistance);

/// 批量版本：一次处理 region 数组（对应 HALCON 的 region-array 语义），
/// 复用线程内缓冲，避免“一分支一次调用”的输出分配。
std::vector<SkeletonLine> splitSkeletonLines(const std::vector<Region>& regions,
                                             int maxDistance);

/// HALCON `split_skeleton_region(SkeletonRegion : RegionLines : MaxDistance)`。
/// 返回每段的原始骨架像素；切分点本身不属于任何一段（与 HALCON 一致）。
std::vector<Region> splitSkeletonRegion(const Region& region, int maxDistance);

/// 批量版本。
std::vector<Region> splitSkeletonRegion(const std::vector<Region>& regions,
                                        int maxDistance);

} // namespace hv
