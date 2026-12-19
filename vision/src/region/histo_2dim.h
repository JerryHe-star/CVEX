// HALCON 20.11 histo_2dim。
#pragma once

#include "hv_types.h"

namespace hv {

Image histo2dim(const Image& imageCol, const Image& imageRow,
                const Region& region);

} // namespace hv
