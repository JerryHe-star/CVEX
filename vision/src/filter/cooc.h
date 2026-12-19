// HALCON 20.11 co-occurrence 算子族：
//   gen_cooc_matrix / cooc_feature_image / cooc_feature_matrix。
#pragma once

#include "hv_types.h"

#include <string>
#include <vector>

namespace hv {

struct CoocFeatures
{
    double energy = 0.0;
    double correlation = 0.0;
    double homogeneity = 0.0;
    double contrast = 0.0;
};

/// gen_cooc_matrix(Regions, Image, Matrix, LdGray, Direction)
std::vector<Image> genCoocMatrix(const std::vector<Region>& regions,
                                 const Image& image, int ldGray,
                                 const std::string& direction);

/// cooc_feature_matrix(CoocMatrix, Energy, Correlation, Homogeneity, Contrast)
CoocFeatures coocFeatureMatrix(const Image& matrix);

/// cooc_feature_image(Regions, Image, LdGray, Direction, ...)
std::vector<CoocFeatures> coocFeatureImage(
    const std::vector<Region>& regions, const Image& image, int ldGray,
    const std::string& direction);

} // namespace hv
