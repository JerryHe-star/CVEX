// HALCON 20.11 fit_surface_first_order / fit_surface_second_order。
#pragma once

#include "hv_types.h"

#include <string>

namespace hv {

struct FitSurfaceFirstResult
{
    double alpha = 0.0;
    double beta = 0.0;
    double gamma = 0.0;
};

struct FitSurfaceSecondResult
{
    double alpha = 0.0;
    double beta = 0.0;
    double gamma = 0.0;
    double delta = 0.0;
    double epsilon = 0.0;
    double zeta = 0.0;
};

FitSurfaceFirstResult fitSurfaceFirstOrder(
    const Image& image, const Region& region, const std::string& algorithm,
    int iterations, double clippingFactor);

FitSurfaceSecondResult fitSurfaceSecondOrder(
    const Image& image, const Region& region, const std::string& algorithm,
    int iterations, double clippingFactor);

} // namespace hv
