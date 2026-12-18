// HALCON 20.11 基础图像算子：
//   convert_image_type / crop_rectangle1 / min_max_gray / gray_histo /
//   region_to_bin
#pragma once

#include "hv_types.h"

#include <cstdint>
#include <vector>

namespace hv {

/// HALCON `convert_image_type`：支持 byte/int1/int2/uint2/int4/real。
/// 整数→整数为饱和转换；real→整数按“四舍五入远离 0”后饱和。
Image convertImageType(const Image& image, PixelType type);

/// HALCON `crop_rectangle1`：返回 [row1..row2]×[col1..col2] 的子图。
/// 越界或 row1>row2 / col1>col2 抛 std::invalid_argument（HALCON 1301）。
Image cropRectangle1(const Image& image, int row1, int col1, int row2,
                     int col2);

struct MinMaxGrayResult
{
    double min = 0.0;
    double max = 0.0;
    double range = 0.0;
};

/// HALCON `min_max_gray`：Percent 为两端各忽略的像素百分比
/// （trim = round(area*Percent/100)，剩余为空时取中间两档的平均）。
MinMaxGrayResult minMaxGray(const Image& image, const Region& region,
                            double percent);

struct GrayHistoResult
{
    std::vector<double> absolute;
    std::vector<double> relative;
};

/// HALCON `gray_histo`：byte 256 档、uint2 65536 档；relative = 计数/面积。
GrayHistoResult grayHisto(const Image& image, const Region& region);

/// HALCON `region_to_bin`：把 region 画到 width×height 的 byte 图，
/// 区域外为 BackgroundGray，区域内为 ForegroundGray（超出画幅部分裁掉）。
Image regionToBin(const Region& region, int foregroundGray,
                  int backgroundGray, int width, int height);

} // namespace hv
