// HALCON 20.11 XLD 形状特征（本批）：
//   elliptic_axis_points_xld / orientation_points_xld / eccentricity_points_xld
//   elliptic_axis_xld / eccentricity_xld / height_width_ratio_xld /
//   convexity_xld / smallest_circle_xld / diameter_xld /
//   test_self_intersection_xld。
//
// 探针：apps/probe/probe_xld_features2.cpp（HALCON 20.11；open/closed/circle/
// nonconvex + bowtie）。关键公式：
//   · 点云/面积二阶矩特征值 λ1>=λ2：Ra=2*sqrt(λ1), Rb=2*sqrt(λ2)；
//   · Anisometry = Ra/Rb；
//   · Bulkiness = pi*Ra*Rb/A；
//   · StructureFactor = Anisometry*Bulkiness - 1；
//   · 点云 Phi = normalizeHalfPi(-0.5*atan2(2*mu_xy, mu_xx-mu_yy))，
//     orientation_points 再根据最远点与主轴方向的点积<0 时加 pi；
//   · Convexity = 原轮廓面积/凸包面积；
//   · Height/Width 为包围盒行/列跨度，Ratio=Height/Width。
// 点云特征在闭合（末点=首点）时剔除重复末点；面积特征会自动闭合开放轮廓。
#pragma once

#include "hv_types.h"

#include <vector>

namespace hv {

struct EllipticAxisXldResult
{
    double ra;
    double rb;
    double phi;
};

struct EccentricityXldResult
{
    double anisometry;
    double bulkiness;
    double structureFactor;
};

struct HeightWidthRatioXldResult
{
    double height;
    double width;
    double ratio;
};

struct SmallestCircleXldResult
{
    double row;
    double column;
    double radius;
};

struct DiameterXldResult
{
    double row1;
    double column1;
    double row2;
    double column2;
    double diameter;
};

/// HALCON rectangularity_xld。
std::vector<double> rectangularityXld(
    const std::vector<XldCont>& contours);

/// HALCON moments_xld / moments_points_xld：输出顺序 M11, M20, M02。
struct MomentsXldResult
{
    double m11 = 0.0;
    double m20 = 0.0;
    double m02 = 0.0;
};

std::vector<EllipticAxisXldResult> ellipticAxisPointsXld(
    const std::vector<XldCont>& contours);
std::vector<double> orientationPointsXld(const std::vector<XldCont>& contours);
std::vector<double> eccentricityPointsXld(
    const std::vector<XldCont>& contours);
std::vector<EllipticAxisXldResult> ellipticAxisXld(
    const std::vector<XldCont>& contours);
std::vector<EccentricityXldResult> eccentricityXld(
    const std::vector<XldCont>& contours);
std::vector<HeightWidthRatioXldResult> heightWidthRatioXld(
    const std::vector<XldCont>& contours);
std::vector<double> convexityXld(const std::vector<XldCont>& contours);
std::vector<SmallestCircleXldResult> smallestCircleXld(
    const std::vector<XldCont>& contours);
std::vector<DiameterXldResult> diameterXld(
    const std::vector<XldCont>& contours);

/// 面积二阶矩（Green 定理；M20=行方向，M02=列方向，M11=混合）。
std::vector<MomentsXldResult> momentsXld(
    const std::vector<XldCont>& contours);
/// 点云二阶矩（闭合轮廓重复末点不计；非归一化）。
std::vector<MomentsXldResult> momentsPointsXld(
    const std::vector<XldCont>& contours);

/// CloseXLD=true 时先将开放轮廓首尾连接，再检测自交/自接触。
std::vector<int> testSelfIntersectionXld(const std::vector<XldCont>& contours,
                                         bool closeXld);

} // namespace hv
