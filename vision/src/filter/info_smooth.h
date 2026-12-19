// HALCON 20.11 info_smooth。
#pragma once

#include <string>
#include <vector>

namespace hv {

struct InfoSmoothResult
{
    int size = 0;
    std::vector<double> coeffs;
};

InfoSmoothResult infoSmooth(const std::string& filter, double alpha);

} // namespace hv
