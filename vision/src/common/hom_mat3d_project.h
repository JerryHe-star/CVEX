// HALCON 20.11 hom_mat3d_project。
#pragma once

#include <vector>

namespace hv {

std::vector<double> homMat3dProject(const std::vector<double>& homMat3d,
                                    double principalPointRow,
                                    double principalPointCol, double focus);

} // namespace hv
