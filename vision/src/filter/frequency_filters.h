// HALCON 20.11 gen_lowpass / gen_highpass。
#pragma once

#include "hv_types.h"

#include <string>

namespace hv {

Image genLowpass(double frequency, const std::string& norm,
                 const std::string& mode, int width, int height);
Image genHighpass(double frequency, const std::string& norm,
                  const std::string& mode, int width, int height);

} // namespace hv
