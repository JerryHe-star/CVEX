// HALCON 20.11 rank_image。
#pragma once

#include "hv_types.h"

#include <string>

namespace hv {

Image rankImage(const Image& image, const Region& mask, int rank,
                const std::string& margin);

} // namespace hv
