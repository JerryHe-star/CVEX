// HALCON 的 4 方向量化 NMS + 滞后 + MinContrast 过滤。
// 从 shapeMatch.cpp 抽出为 vision_core 公共原语，供 edges_sub_pix 等复用。
#pragma once

#include <opencv2/core.hpp>

namespace hv {

void edgeMaskQuantized(const cv::Mat& gx, const cv::Mat& gy, const cv::Mat& mag,
                       double low, double high, double minMag, cv::Mat& mask);

} // namespace hv
