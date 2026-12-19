// HALCON 20.11 向量/点对应生成 2D 变换矩阵：
//   vector_angle_to_rigid / vector_to_rigid /
//   vector_to_similarity / vector_to_hom_mat2d。
#pragma once

#include <vector>

namespace hv {

std::vector<double> vectorAngleToRigid(double row1, double column1,
                                       double angle1, double row2,
                                       double column2, double angle2);

std::vector<double> vectorToRigid(const std::vector<double>& px,
                                  const std::vector<double>& py,
                                  const std::vector<double>& qx,
                                  const std::vector<double>& qy);

std::vector<double> vectorToSimilarity(const std::vector<double>& px,
                                       const std::vector<double>& py,
                                       const std::vector<double>& qx,
                                       const std::vector<double>& qy);

std::vector<double> vectorToHomMat2d(const std::vector<double>& px,
                                     const std::vector<double>& py,
                                     const std::vector<double>& qx,
                                     const std::vector<double>& qy);

} // namespace hv
