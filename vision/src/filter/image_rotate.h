// HALCON 20.11 rotate_image。
#pragma once

#include "hv_types.h"

#include <string>

namespace hv {

/// phi 为角度（degree），正向为逆时针（与 HALCON rotate_image 一致）。
Image rotateImage(const Image& src, double phiDegrees,
                  const std::string& interpolation);

} // namespace hv
