// HALCON 20.11 get_region_contour / gen_contour_region_xld 复刻。
//
// 轮廓点链来自 HRLToCont（RVA 0x2DF00A0）：沿 8 连通分量的外边界 crack
// 环顺时针行走（区域在行进方向右侧），每经过一条单位 crack 边就输出其
// 右侧前景像素，连续重复去重；单像素分量的退化轮廓输出两个相同点。
// 起点为第一个 run 最右像素的左上角，向东出发。探针 cont_gen_probe.txt
// 覆盖 pixel/线/对角/方块/L/环/棋盘/孔内孤岛/负坐标/圆，与 HALCON 逐点一致。
//
// gen_contour_region_xld 支持三种模式：
//   · 'center'：像素链本身（x=col,y=row）；单像素退化为
//     (col-0.5,row-0.5)。
//   · 'border'：HCCFromCont 方向码 + HContourToBorder 的 8×8 偏移表
//     得到的 crack 顶点多边形（表由运行时 dump，见
//     contour_border_table.h）。
//   · 'border_holes'：外轮廓 + 用 fill_up(region)\region 递归生成的孔链。
#pragma once

#include "hv_types.h"

#include <string>
#include <vector>

namespace hv {

/// HALCON get_region_contour 的平铺点链（x=col, y=row）。
/// 每个 8 连通分量分别取外轮廓（孔洞不计），按分量顺序拼接。
std::vector<cv::Point2i> regionContour(const Region& region);

/// HALCON gen_contour_region_xld：每个 8 连通分量一条 XLD。
/// Mode ∈ {"center","border","border_holes"}；其它模式抛
/// std::invalid_argument。
std::vector<XldCont> genContourRegionXld(const Region& region,
                                         const std::string& mode = "center");

} // namespace hv
