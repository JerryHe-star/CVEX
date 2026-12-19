// HALCON 20.11 affine_trans_image / affine_trans_image_size。
#pragma once

#include "hv_types.h"

#include <string>
#include <vector>

namespace hv {

Image affineTransImage(const Image& src, const std::vector<double>& homMat,
                       const std::string& interpolation,
                       bool adaptImageSize);

Image affineTransImageSize(const Image& src,
                           const std::vector<double>& homMat,
                           const std::string& interpolation, int width,
                           int height);

} // namespace hv
