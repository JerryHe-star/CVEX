// HALCON 20.11 dual_rank。
#pragma once

#include "hv_types.h"

#include <string>

namespace hv {

Image dualRank(const Image& image, const std::string& maskType, int radius,
               int modePercent, const std::string& margin);

} // namespace hv
