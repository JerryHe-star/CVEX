// HALCON 20.11 polar_trans_image_ext / polar_trans_image_inv。
#pragma once

#include "hv_types.h"

#include <string>

namespace hv {

Image polarTransImageExt(const Image& src, double row, double column,
                         double angleStart, double angleEnd,
                         double radiusStart, double radiusEnd, int width,
                         int height, const std::string& interpolation);

Image polarTransImageInv(const Image& src, double row, double column,
                         double angleStart, double angleEnd,
                         double radiusStart, double radiusEnd, int width,
                         int height, const std::string& interpolation);

} // namespace hv
