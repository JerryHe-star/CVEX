// HALCON 20.11 convol_image。
#pragma once

#include "hv_types.h"

#include <string>

namespace hv {

Image convolImage(const Image& image, const std::string& filterMask,
                  const std::string& margin);

} // namespace hv
