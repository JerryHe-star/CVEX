// HALCON 20.11 gen_circle_sector。
#pragma once

#include "hv_types.h"

namespace hv {

Region genCircleSector(double row, double col, double radius,
                       double startAngle, double endAngle, int width,
                       int height);

} // namespace hv
