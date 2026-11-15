// HALCON select_shape 的复刻（CIPSelectReg.c sub_1827D49A0, RVA 0x27D49A0）。
//
// 语义（与 HALCON 20.11 逐项一致，证据见
// doc/halcon_region_features_shape_trans.md §8）：
//   · Features 与 Min/Max 长度必须相同；名称集合与 region_features 相同
//     （64 个 canonical 名 + line/line1/line2/radius 别名）。
//   · Operation: "and"（全部特征满足）或 "or"（任一特征满足）。
//   · 区间为闭区间 min <= value <= max；浮点值用
//     !(value < min || max < value)，因此 NaN 会“通过”。
//   · area/row1/column1/row2/column2 用整数比较：min 向上取整（ceil）、
//     max 向下取整（floor）后再与整数特征比较（HALCON 的 double->int 转换）。
//   · min > max 的检查是惰性的（只在真正评估到该特征时抛错），与 HALCON
//     的短路行为一致。
#pragma once

#include "hv_types.h"

#include <limits>
#include <string>
#include <vector>

namespace hv {

/// HALCON 的 Operation。
enum class SelectShapeOp
{
    And,
    Or
};

/// 一个特征及其闭区间；±infinity 表示 HALCON 的字符串 'min' / 'max'。
struct SelectShapeRange
{
    std::string feature;
    double minValue = -std::numeric_limits<double>::infinity();
    double maxValue = std::numeric_limits<double>::infinity();
};

/// 返回输入中被选中的区域（保持输入顺序）。
/// 未知特征/空 Features/长度不匹配/非法 Operation 抛 std::invalid_argument；
/// min > max 在评估到该特征时抛 std::invalid_argument。
std::vector<Region> selectShape(const std::vector<Region>& regions,
                                const std::vector<SelectShapeRange>& ranges,
                                SelectShapeOp operation);

/// HALCON 参数顺序的便捷重载：operation = "and"/"or"。
std::vector<Region> selectShape(const std::vector<Region>& regions,
                                const std::vector<std::string>& features,
                                const std::string& operation,
                                const std::vector<double>& minValues,
                                const std::vector<double>& maxValues);

} // namespace hv
