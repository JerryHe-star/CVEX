// HALCON 20.11 trimmed_mean。
#pragma once

#include "hv_types.h"

#include <string>

namespace hv {

Image trimmedMean(const Image& image, const Region& mask, int number,
                  const std::string& margin);

} // namespace hv
