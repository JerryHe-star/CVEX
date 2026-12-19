// HALCON 20.11 moments_any_xld / moments_any_points_xld。
#pragma once

#include "hv_types.h"

#include <string>
#include <vector>

namespace hv {

struct XldMomentFrame
{
    double area = 0.0;
    double centerRow = 0.0;
    double centerCol = 0.0;
    std::string pointOrder = "positive";
};

std::vector<double> momentsAnyXld(
    const std::vector<XldCont>& contours, const std::string& mode,
    const std::vector<XldMomentFrame>& frames, const std::vector<int>& p,
    const std::vector<int>& q);

std::vector<double> momentsAnyPointsXld(
    const std::vector<XldCont>& contours, const std::string& mode,
    const std::vector<XldMomentFrame>& frames, const std::vector<int>& p,
    const std::vector<int>& q);

} // namespace hv
