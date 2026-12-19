// HALCON 20.11 基础图像算子：
//   convert_image_type / crop_rectangle1 / min_max_gray / gray_histo /
//   region_to_bin
#pragma once

#include "hv_types.h"

#include <cstdint>
#include <string>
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

/// HALCON gray_histo_abs（byte/int1/int2/uint2；按 Quantization 量化）。
std::vector<double> grayHistoAbs(const Image& image, const Region& region,
                                 double quantization);
struct GrayHistoRangeResult
{
    std::vector<double> histo;
    double binSize = 0.0;
};
GrayHistoRangeResult grayHistoRange(const Image& image, const Region& region,
                                    double minGray, double maxGray,
                                    int numBins);
struct GrayProjectionsResult
{
    std::vector<double> horizontal;
    std::vector<double> vertical;
};
GrayProjectionsResult grayProjections(const Image& image,
                                      const Region& region,
                                      const std::string& mode);
struct AreaCenterGrayResult
{
    double area = 0.0;
    double row = 0.0;
    double column = 0.0;
};
AreaCenterGrayResult areaCenterGray(const Image& image, const Region& region);
struct EllipticAxisGrayResult
{
    double ra = 0.0;
    double rb = 0.0;
    double phi = 0.0;
};
EllipticAxisGrayResult ellipticAxisGray(const Image& image,
                                        const Region& region);
struct EntropyGrayResult
{
    double entropy = 0.0;
    double anisotropy = 0.0;
};
EntropyGrayResult entropyGray(const Image& image, const Region& region);
struct MomentsGrayPlaneResult
{
    double mRow = 0.0;
    double mCol = 0.0;
    double alpha = 0.0;
    double beta = 0.0;
    double mean = 0.0;
};
MomentsGrayPlaneResult momentsGrayPlane(const Image& image,
                                        const Region& region);
double planeDeviation(const Image& image, const Region& region);

/// HALCON `region_to_bin`：把 region 画到 width×height 的 byte 图，
/// 区域外为 BackgroundGray，区域内为 ForegroundGray（超出画幅部分裁掉）。
Image regionToBin(const Region& region, int foregroundGray,
                  int backgroundGray, int width, int height);

// ---- Image/Creation, Access, Format ---------------------------------------
Image copyImage(const Image& image);
Image genImageConst(PixelType type, int width, int height);
Image genImageProto(const Image& image, double grayval);
Image genImageGrayRamp(double alpha, double beta, double mean, int row,
                       int column, int width, int height);
Image genImageSurfaceFirstOrder(PixelType type, double alpha, double beta,
                                double gamma, double row, double column,
                                int width, int height);
Image genImageSurfaceSecondOrder(PixelType type, double alpha, double beta,
                                 double gamma, double delta, double epsilon,
                                 double zeta, double row, double column,
                                 int width, int height);
/// HALCON region_to_mean（byte/uint2；输出同类型零背景图）。
Image regionToMean(const std::vector<Region>& regions, const Image& image);
Image changeFormat(const Image& image, int width, int height);
Image cropPart(const Image& image, int row, int column, int width, int height);

std::vector<double> getGrayval(const Image& image,
                               const std::vector<int>& rows,
                               const std::vector<int>& columns);
/// HALCON set_grayval：整数值先向 0 截断，再按目标类型宽度回绕（不裁剪）。
Image setGrayval(const Image& image, const std::vector<int>& rows,
                 const std::vector<int>& columns,
                 const std::vector<double>& grayvals);

/// HALCON region_to_label：按 region 顺序画 1..n 标签，背景 0。
Image regionToLabel(const std::vector<Region>& regions, PixelType type,
                    int width, int height);

/// HALCON 图像类型名（byte/int1/int2/uint2/int4/real/...）。
std::string imageTypeString(const Image& image);

/// HALCON paint_region / overpaint_region（本库单通道、无 domain）：
/// 将 region 内像素设为 Grayval；type='fill' 用完整 region，'margin' 用
/// 其 inner 边界。整数类型四舍五入并饱和；real 直接写。图像其余像素保留。
Image paintRegion(const Image& image, const Region& region, double grayval,
                  const std::string& type = "fill");

} // namespace hv
