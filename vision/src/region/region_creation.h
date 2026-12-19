// HALCON 20.11 Regions/Creation 与 Access 基础算子：
//   gen_empty_region / gen_checker_region / gen_grid_region / gen_region_runs /
//   label_to_region / get_region_points。
//
// 语义依据 HALCON 20.11 probe_region_create（见 doc/REGION_CREATE_OPS.md）：
//   · gen_checker_region：从 (0,0) 开始，左上角字段为白色（不属于 region），
//     黑格按 宽度/高度 方向的奇偶交替；区域被 WidthRegion×HeightRegion 裁剪。
//   · gen_grid_region：行/列步长从 0 开始取倍数；'lines' 为整行/整列线，
//     'points' 为交点；该算子返回单个 region，lines 模式下步长可为 0。
//   · gen_region_runs：由 (row, columnBegin, columnEnd) 元组直接构造。
//   · label_to_region：每个出现过的灰度值生成一个 region，输出按灰度值升序；
//     包含 0（背景）本身；不保证连通。
//   · get_region_points：按行优先顺序返回所有像素。
//   · state 为空 region 用 Region::addRun/fromMask 构造；无 domain 信息。
#pragma once

#include "hv_types.h"

#include <string>
#include <vector>

namespace hv {

Region genEmptyRegion();
Region genCheckerRegion(int widthRegion, int heightRegion, int widthPattern,
                        int heightPattern);
Region genGridRegion(int rowSteps, int columnSteps, const std::string& type,
                     int width, int height);
Region genRegionRuns(const std::vector<int>& rows,
                     const std::vector<int>& columnBegin,
                     const std::vector<int>& columnEnd);

/// gen_region_contour_xld / gen_region_polygon_xld：XLD 点坐标四舍五入为
/// 整数，开放轮廓自动首尾闭合；mode='filled'/'margin'。两者在本库共用实现
/// （XldCont 不区分 contour/polygon 类型）。
Region genRegionContourXld(const XldCont& contour, const std::string& mode);
Region genRegionPolygonXld(const XldCont& polygon, const std::string& mode);

std::vector<Region> labelToRegion(const Image& labelImage);
void getRegionPoints(const Region& region, std::vector<int>& rows,
                     std::vector<int>& columns);

} // namespace hv
