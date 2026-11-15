// HALCON 20.11 select_shape_proto 的复刻
// （CIPSelectRegion2 → sub_1827DAD13 / sub_1827DB6B2）。
//
// 语义（反编译 + 运行时探针见 doc/halcon_region_features_shape_trans.md §9）：
//   · Pattern 是 region 元组，内部先整体求并 U，再对 Regions 的每个 region
//     与 U 比较；输出保持 Regions 顺序。
//   · Feature 只有 7 个：covers / fits / overlaps_abs / overlaps_rel /
//     distance_center / distance_contour / distance_dilate。
//   · 区间为闭区间：min <= value <= max；NaN 不通过（comisd/jb 语义）。
//   · fits 忽略 Min/Max，只看 Pattern 能否平移后完全放入 region。
//   · covers/overlaps_rel 用百分比；overlaps_abs 是交集面积（int64→double）。
//   · distance_center 是两质心的欧氏距离（HRLCalcArea）。
//   · distance_contour 是两组外轮廓像素中心的最小欧氏距离
//     （distance_rr_min；孔忽略）。
//   · distance_dilate 是 distance_rr_min_dil：两边同时 3×3 膨胀直到相交，
//     结果 = 2*iterations-1；初始相交为 -1。
//   · 未知 Feature 抛 std::invalid_argument（HALCON 返回 1301）。
//   · 空 region 参与 distance_* 在 HALCON 中报错（3111）；本实现同样抛
//     std::invalid_argument。
#pragma once

#include "hv_types.h"

#include <string>
#include <vector>

namespace hv {

enum class SelectShapeProtoFeature
{
    Covers,
    DistanceCenter,
    DistanceContour,
    DistanceDilate,
    Fits,
    OverlapsAbs,
    OverlapsRel
};

/// 字符串 ↔ 枚举（HALCON 的 Feature 名，大小写敏感）。
const char* selectShapeProtoFeatureName(SelectShapeProtoFeature f) noexcept;
/// 未知名称返回 false。
bool parseSelectShapeProtoFeature(const std::string& name,
                                  SelectShapeProtoFeature& out) noexcept;

/// HALCON select_shape_proto。
std::vector<Region> selectShapeProto(const std::vector<Region>& regions,
                                     const std::vector<Region>& pattern,
                                     SelectShapeProtoFeature feature,
                                     double minValue, double maxValue);

/// 单个 region 相对 Pattern 并集的特征值（供诊断/测试；fits 返回 0/1）。
/// 距离特征遇到空 region/pattern 抛 std::invalid_argument。
double selectShapeProtoValue(const Region& region,
                              const std::vector<Region>& pattern,
                              SelectShapeProtoFeature feature);

/// 字符串重载；未知 Feature 抛 std::invalid_argument。
std::vector<Region> selectShapeProto(const std::vector<Region>& regions,
                                     const std::vector<Region>& pattern,
                                     const std::string& feature,
                                     double minValue, double maxValue);

} // namespace hv
