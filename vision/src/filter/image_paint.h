// HALCON 20.11 paint_gray / overpaint_gray。
#pragma once

#include "hv_types.h"

namespace hv {

Image paintGray(const Image& source, const Image& destination,
                const Region& sourceDomain);

} // namespace hv
