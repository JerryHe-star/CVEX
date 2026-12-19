// HALCON 20.11 median_separate。
#pragma once

#include "hv_types.h"

#include <string>

namespace hv {

Image medianSeparate(const Image& image, int maskWidth, int maskHeight,
                     const std::string& margin);

} // namespace hv
