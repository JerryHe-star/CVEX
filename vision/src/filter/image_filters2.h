// HALCON 20.11 第二批滤波/边缘算子（近似实现，见 doc/FILTER_OPS2.md）：
//   median_image / laplace / diff_of_gauss / edges_image / points_foerstner
#pragma once

#include "hv_types.h"

#include <string>
#include <vector>

namespace hv {

Image medianImage(const Image& src, const std::string& maskType, int radius,
                  const std::string& margin);

Image laplace(const Image& src, const std::string& resultType, int maskSize,
              const std::string& filterMask);

Image diffOfGauss(const Image& src, double sigma, double sigFactor);

struct EdgesImageResult
{
    Image amplitude;
    Image direction; // Direction 类型；sobel_fast 为空
};

EdgesImageResult edgesImage(const Image& src, const std::string& filter,
                            double alpha, const std::string& nms, int low,
                            int high);

struct FoerstnerResult
{
    std::vector<double> junctionRows;
    std::vector<double> junctionColumns;
    std::vector<double> areaRows;
    std::vector<double> areaColumns;
};

FoerstnerResult pointsFoerstner(const Image& src, double sigmaGrad,
                                double sigmaInt, double sigmaPoints,
                                double threshInhom, double threshShape,
                                const std::string& smoothing,
                                bool eliminateDoublets);

} // namespace hv
