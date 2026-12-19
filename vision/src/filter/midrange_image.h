// HALCON 20.11 midrange_image。
#pragma once

#include "hv_types.h"

#include <string>

namespace hv {

Image midrangeImage(const Image& image, const Region& mask,
                    const std::string& margin);

} // namespace hv
