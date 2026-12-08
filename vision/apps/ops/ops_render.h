// 结果渲染与导出：CLI 与 GUI 共用。
//
// 渲染约定（与 tests 里的 golden 无关，只用于可视化）：
//   · 图像输出先按 0.5%/99.5% 分位拉伸到 8 位灰（常数图取该常数）；
//   · 区域叠加为半透明随机色（按 region 序号稳定配色）；
//   · XLD 叠加为绿色折线（亚像素坐标 ×16 + shift=4 绘制）。
#pragma once

#include "hv_types.h"
#include "ops_registry.h"

#include <opencv2/core.hpp>

#include <map>
#include <string>
#include <vector>

namespace vops {

/// 任意单通道数值矩阵 → CV_8U（分位拉伸；NaN 视为 0）。
cv::Mat toGray8(const cv::Mat& src);

/// 单通道任意类型 → CV_8UC3（BGR）。
cv::Mat toBgr(const cv::Mat& src);

/// 在 baseBgr 上叠加区域（半透明）与 XLD（绿色），返回新图。
cv::Mat drawOverlay(const cv::Mat& baseBgr,
                    const std::vector<hv::Region>& regions,
                    const std::vector<hv::XldCont>& contours);

/// 区域标签图：每个区域一个稳定随机色，背景黑色。
cv::Mat regionLabelImage(const std::vector<hv::Region>& regions, int width,
                         int height);

/// XLD 点列 CSV（chain,point,row,col）。
std::string contoursCsv(const std::vector<hv::XldCont>& contours);

/// 结果文本（参数回显 + 统计 + 耗时）。
std::string resultText(const std::string& opId,
                       const std::map<std::string, std::string>& params,
                       const OpOutput& out, int width, int height);

} // namespace vops
