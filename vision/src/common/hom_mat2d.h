// HALCON 20.11 2D 齐次变换矩阵基础算子复刻（Transformations / 2D）。
//
// 矩阵约定（与 HALCON 探针一致）：
//   6 元组按 [a, b, Tx, c, d, Ty] 存储，即
//     [ a b Tx ]
//     [ c d Ty ]
//     [ 0 0 1  ]
//   点变换 Qx = a*Px + b*Py + Tx, Qy = c*Px + d*Py + Ty。
//   hom_mat2d_compose(Left,Right) = Left * Right。
//   hom_mat2d_transpose 返回完整 3x3 的 9 元组（HALCON 行为）。
//   hom_mat2d_translate/rotate/... 的 global 版本左乘，local 版本右乘。
//   affine_trans_pixel 对像素中心 (row+0.5,col+0.5) 变换后再减 0.5。
#pragma once

#include <string>
#include <vector>

namespace hv {

std::vector<double> homMat2dIdentity();
std::vector<double> homMat2dTranslate(const std::vector<double>& m, double tx,
                                      double ty, bool local = false);
std::vector<double> homMat2dRotate(const std::vector<double>& m, double phi,
                                   double px, double py, bool local = false);
std::vector<double> homMat2dScale(const std::vector<double>& m, double sx,
                                  double sy, double px, double py,
                                  bool local = false);
std::vector<double> homMat2dSlant(const std::vector<double>& m, double theta,
                                  const std::string& axis, double px,
                                  double py, bool local = false);
std::vector<double> homMat2dReflect(const std::vector<double>& m, double px,
                                    double py, double qx, double qy,
                                    bool local = false);
std::vector<double> homMat2dCompose(const std::vector<double>& left,
                                    const std::vector<double>& right);
std::vector<double> homMat2dInvert(const std::vector<double>& m);
std::vector<double> homMat2dTranspose(const std::vector<double>& m);
double homMat2dDeterminant(const std::vector<double>& m);
/// 返回 {Sx, Sy, Phi, Theta, Tx, Ty}。
std::vector<double> homMat2dToAffinePar(const std::vector<double>& m);
/// 返回 {Qx, Qy}。
std::vector<double> affineTransPoint2d(const std::vector<double>& m, double px,
                                       double py);
/// 返回 {RowTrans, ColTrans}；像素坐标按 HALCON 的 +0.5/-0.5 规则处理。
std::vector<double> affineTransPixel(const std::vector<double>& m, double row,
                                     double col);

} // namespace hv
