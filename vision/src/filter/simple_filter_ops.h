// HALCON 20.11 fill_interlace / bandpass_image。
#pragma once

#include "hv_types.h"

#include <string>

namespace hv {

Image fillInterlace(const Image& image, const std::string& mode);

Image bandpassImage(const Image& image,
                    const std::string& filterType = "lines");

} // namespace hv
