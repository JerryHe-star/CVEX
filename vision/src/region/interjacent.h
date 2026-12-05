// HALCON 20.11 interjacent 复刻（Mode='border'）。
//
// HALCON 文档给的等价管线：
//   'border'     : boundary(Region,Tmp1,'inner'); union1(Tmp1,Tmp2);
//                  skeleton(Tmp2,Result)
//   'mixed'      : erosion1(Region,cross); union1; complement('full'); skeleton
//   'medial_axis': complement('full',Region); skeleton
//
// 探针实测（_work/rt_probe/gauss_probe/probe_interj*.cpp）发现 20.11 的
// 实际行为与文档**不完全一致**：
//   · n=1：'border' 输出 = boundary(region[0],'inner')（未做 skeleton）。
//   · n≥2：只处理**前 n-1 个**输入 region（最后一个被忽略）：
//     skeleton( union1( boundary(region[0..n-2],'inner') ) )。
//     例：2 个 region → 只有第 1 个的边界骨架（角点被 skeleton 去掉，
//     5×5 → 12 像素）；3 个 → 前 2 个；4 个 → 前 3 个（实测面积 12/24/36）。
//   · 'medial_axis'：实测 = skeleton( complement(union1(Regions)) )，
//     complement 以 **128×128 的 full 域** (0,0)-(127,127) 为界
//     （complement 输出 bbox (0,0)-(127,127)，skeleton 输出 bbox 到
//     (64,64)）；与 interjacent 的 4 组探针面积/bbox 完全一致。
//   · 'mixed'（2026-12-03 闭环）：反编译 CIPInterjacent（sub_1827EEC40）
//     证实与文档管线一致，但同样只处理**前 n-1 个** region：
//     skeleton( complement( union1( erosion1(region[0..n-2], cross) ) ) )，
//     cross={(0,1),(1,0..2),(2,1)}，iteration=1，complement 相对 128×128。
//     n=1 时并集为空，输出 = skeleton(full) = 中心 2 像素。
//     golden：tests/data/interjacent_mixed_golden.txt（生成器
//     gen_interj_mixed.cpp，7 组输入逐 run 一致）。
#pragma once

#include "hv_types.h"

#include <string>
#include <vector>

namespace hv {

/// HALCON `interjacent(Region : RegionInterjacent : Mode)`，支持
/// Mode='border' / 'mixed' / 'medial_axis'（其他 Mode 抛异常）。
Region interjacent(const std::vector<Region>& regions, const std::string& mode);

} // namespace hv
