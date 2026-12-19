// HALCON 20.11 eliminate_min_max。
#pragma once

#include "hv_types.h"

namespace hv {

Image eliminateMinMax(const Image& image, int maskWidth, int maskHeight,
                      double gap, int mode);

} // namespace hv
