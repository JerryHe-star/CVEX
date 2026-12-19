// HALCON 20.11 投影变换矩阵与点变换：
//   vector_to_proj_hom_mat2d / projective_trans_point_2d /
//   projective_trans_pixel。
#pragma once

#include <string>
#include <vector>

namespace hv {

std::vector<double> vectorToProjHomMat2d(
    const std::vector<double>& px, const std::vector<double>& py,
    const std::vector<double>& qx, const std::vector<double>& qy,
    const std::string& method = "normalized_dlt");

struct ProjectiveTransPoint2dResult
{
    std::vector<double> qx;
    std::vector<double> qy;
    std::vector<double> qw;
};

ProjectiveTransPoint2dResult projectiveTransPoint2d(
    const std::vector<double>& matrix, const std::vector<double>& px,
    const std::vector<double>& py, const std::vector<double>& pw);

struct ProjectiveTransPixelResult
{
    std::vector<double> rowTrans;
    std::vector<double> colTrans;
};

ProjectiveTransPixelResult projectiveTransPixel(
    const std::vector<double>& matrix, const std::vector<double>& rows,
    const std::vector<double>& cols);

} // namespace hv
