// HALCON 20.11 projective_trans_image / projective_trans_image_size。
#pragma once

#include "hv_types.h"

#include <string>
#include <vector>

namespace hv {

Image projectiveTransImage(const Image& src,
                           const std::vector<double>& homMat,
                           const std::string& interpolation,
                           bool adaptImageSize,
                           bool transformDomain = false);

Image projectiveTransImageSize(const Image& src,
                               const std::vector<double>& homMat,
                               const std::string& interpolation, int width,
                               int height, bool transformDomain = false);

} // namespace hv
