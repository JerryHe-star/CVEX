// HALCON 20.11 var_threshold。
#pragma once

#include "hv_types.h"

#include <string>

namespace hv {

Region varThreshold(const Image& image, int maskWidth, int maskHeight,
                    double stdDevScale, double absThreshold,
                    const std::string& lightDark);

} // namespace hv
