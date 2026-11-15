// vision 工程的公共 I/O：灰度读图、PSR1 浮点格式、PNG 预览。
//
// 本工程的所有工具都遵循同一套约定：
//   · 输入是磁盘上的图片（PNG/BMP/TIFF...），不依赖 HALCON 运行库；
//   · 数值结果写成 PSR1（"PSR1" + int32 W,H,C + float32），
//     与 tools/halcon_ref、photometric_stereo、depth_from_focus 的
//     参考输出格式一致，便于逐像素对拍；
//   · 预览写成 PNG，仅供肉眼检查，不参与数值比较。
#pragma once

#include <opencv2/core.hpp>

#include <string>

namespace vision {

// 读灰度图：保留原始位深（CV_8U / CV_16U / CV_32F）。
// 多通道图取第 0 通道，与 photometric_stereo/ps_main.cpp 的约定一致。
bool loadGray(const std::string& path, cv::Mat& out, std::string& err);

// PSR1 写出（float32）。img 可为任意单通道/多通道矩阵，写出前转 CV_32F。
bool writePsr1(const cv::Mat& img, const std::string& path);

// 8 位 PNG 预览：先按 1%–99% 分位拉伸，再量化到 0..255。
// 全常数图直接输出该常数的 8 位值。
bool writePreviewPng(const cv::Mat& img, const std::string& path);

// 0/1（或 0/非0）掩膜直接转 0/255 灰度 PNG。
bool writeMaskPng(const cv::Mat& mask, const std::string& path);

// 毫秒计时辅助（steady_clock）。
double nowMs();

} // namespace vision
