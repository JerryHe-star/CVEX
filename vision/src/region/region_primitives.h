// HALCON region 几何原语（HRL* / HRLCircle 等的独立复刻）。
//
// 对应反编译结论（详见 doc/halcon_region_features_shape_trans.md）：
//   HRLBorder            -> border()
//   HRLSmallestCircle    -> smallestCircle()
//   HRLInnerCircle       -> innerCircle()
//   HRLSmallestRectangle -> smallestRectangle()
//   HRLInnerRectangle1   -> innerRectangle1()
//   HRLEllipseAxis       -> ellipseAxis()
//   HRLConvex            -> convexHullRegion()
//   IPThinning           -> thinRegion()（转调已验证的 regionMorphology）
//   HRLCircle / HRLRectangle1 / HRLRectangle2 / HRLEllipse -> gen*
//
// 坐标约定：Region 坐标是整数像素中心；本层参数 (row,col) 也是像素中心，
// 内部绘制时按 HALCON 的“像素中心扫描线”规则展开（见 .cpp）。
#pragma once

#include "hv_types.h"

#include <cstdint>
#include <utility>
#include <vector>

namespace hv {

struct AreaInfo
{
    int64_t area = 0;
    double row = 0.0; // 质心行
    double col = 0.0; // 质心列
};

struct CircleParams
{
    double row = 0.0;
    double col = 0.0;
    double radius = 0.0;
};

struct Rect2Params
{
    double row = 0.0;
    double col = 0.0;
    double phi = 0.0;
    double len1 = 0.0; // 半边长（HALCON smallest_rectangle2 约定）
    double len2 = 0.0;
};

struct EllipseParams
{
    double ra = 0.0;
    double rb = 0.0;
    double phi = 0.0;
};

struct Moments2
{
    double m11 = 0.0;
    double m20 = 0.0; // sum (row-row0)^2
    double m02 = 0.0; // sum (col-col0)^2
    double ia = 0.0;  // 协方差矩阵特征值（大）
    double ib = 0.0;  // 协方差矩阵特征值（小）
};

struct Moments3
{
    double m30 = 0.0;
    double m21 = 0.0;
    double m12 = 0.0;
    double m03 = 0.0;
};

/// 形状因子（与 HALCON region_features 同名）。
struct ShapeFactors
{
    double circularity = 0.0;
    double compactness = 0.0;
    double convexity = 0.0;
    double rectangularity = 0.0;
    double maxDiameter = 0.0;
    double anisometry = 0.0;
    double bulkiness = 0.0;
    double structFactor = 0.0;
};

/// roundness 算子的四个输出。
struct RoundnessInfo
{
    double distMean = 0.0;
    double distDeviation = 0.0;
    double roundness = 0.0;
    double numSides = 0.0;
};

/// 连通性信息（默认 8 邻域前景、4 邻域背景）。
struct TopologyInfo
{
    int components = 0;
    int holes = 0;
    int64_t areaHoles = 0;
    int euler = 0;
};

// ---- 查询原语
AreaInfo areaCenter(const Region& region);
BBox border(const Region& region);

// 区域像素中心的凸包（按逆时针/顺时针顺序，首尾不重复）。
std::vector<cv::Point2d> convexHullPoints(const Region& region);
/// 凸包多边形顶点（按 HALCON HConvexHull 顺序，不含首点重复）。
std::vector<std::pair<int32_t, int32_t>> regionConvexHullVertices(
    const Region& region);
// 凸包填充后的 region（HRLConvex）。
Region convexHullRegion(const Region& region);

// 最小外接圆：像素中心的最小包围圆，半径再 +0.5（覆盖像素方块）。
CircleParams smallestCircle(const Region& region);

// 最大内切圆（HRLInnerCircle）：对整数直径 k 二分，用 HALCON 的数字圆盘
// 结构元做 Minkowski 减法（反射腐蚀）；腐蚀结果的首像素即圆心，k 为偶数
// 时圆心 +0.5。返回的 (row,col) 可能是 .5。
CircleParams innerCircle(const Region& region);

// 最小外接旋转矩形：长度是半边长，phi 是 len1 轴与列轴的夹角（弧度）。
Rect2Params smallestRectangle(const Region& region);

// 最小外接轴对齐矩形（HALCON smallest_rectangle1）：即 region 的包围盒。
// 空 region 返回全 0。
struct Rect1Params
{
    int row1 = 0;
    int col1 = 0;
    int row2 = 0;
    int col2 = 0;
};
Rect1Params smallestRectangle1(const Region& region);

// 最大内接轴对齐矩形（HRLInnerRectangle1）。
cv::Rect innerRectangle1(const Region& region);

// 等效椭圆轴（二阶中心矩）。
EllipseParams ellipseAxis(const Region& region);
Moments2 centralMoments2(const Region& region);
Moments3 centralMoments3(const Region& region);
double orientationAngle(const Region& region);
/// HALCON orientation_region：在 elliptic_axis 的 phi 基础上，用离质心
/// 最远的轮廓点决定是否加 pi。
double orientationRegion(const Region& region);

// ---- region 集合运算（HALCON HRLUnion / HRLInters / HRLDifference /
//      HRLSymmDifference 语义；自动处理 RL 头部的补集标志）
Region unionRegion(const Region& a, const Region& b);
Region unionRegions(const std::vector<Region>& regions); // union1 的底层
Region intersectRegion(const Region& a, const Region& b);
Region differenceRegion(const Region& a, const Region& b);
Region symmDifferenceRegion(const Region& a, const Region& b);
Region complementRegion(const Region& a);
int64_t intersectionArea(const Region& a, const Region& b);

// ---- region 生成 / 裁剪（HRLGen / HRLClip 语义）
/// 坐标按 HALCON 规则 round-half-away 取整；重复点合并。
Region genRegionPoints(const std::vector<double>& rows,
                       const std::vector<double>& cols);
/// 端点 round-half-away 后按 HRLInterpol 生成 1–2 像素宽的线。
Region genRegionLine(double row1, double col1, double row2, double col2);
Region genRegionHline(double orientation, double distance, int width,
                      int height);
/// 多边形轮廓：逐边 genRegionLine 后求并（首尾不自动闭合）。
Region genRegionPolygon(const std::vector<double>& rows,
                        const std::vector<double>& cols);
/// 多边形填充：先取轮廓，再把每一行相邻游程之间的空隙补满
/// （与 HALCON gen_region_polygon_filled 的逐 run 结果一致；多边形不闭合）。
Region genRegionPolygonFilled(const std::vector<double>& rows,
                              const std::vector<double>& cols);
/// HALCON clip_region：region 与 [row1..row2]×[col1..col2] 的交集。
Region clipRegion(const Region& region, int row1, int col1, int row2,
                  int col2);
/// HALCON clip_region_rel：相对自身 bbox 的边距（负值扩张）。
Region clipRegionRel(const Region& region, int top, int bottom, int left,
                     int right);

// ---- connection（HRLConnectedComponents）：按首个游程顺序输出分量。
// connectivity 只能是 4 或 8；其它值抛 std::invalid_argument。
std::vector<Region> connectedComponents(const Region& region,
                                        int connectivity = 8);
/// 只数前景连通分量个数（connect_num 用；不构造分量 region）。
int componentCount(const Region& region, int connectivity = 8);

// ---- fill_up 的底层：填掉 bbox 外扩 1 矩形内不接触边框的背景分量。
// 不做 HALCON 的 <4 游程/补集/缓存标志检查（由 fill_up.cpp 包装）。
Region fillHoles(const Region& region);
/// bbox 外扩 1 矩形内的全部背景 4 连通分量（外部分量在前）。
/// 补集 region 返回空数组。
std::vector<Region> backgroundComponents(const Region& region);

// ---- select_shape_proto 的距离原语
// 外轮廓像素集合（HRLToCont 的点集：4 邻域边界且邻接外部背景，孔不算）。
std::vector<cv::Point2i> outerContourPixels(const Region& region);
// distance_rr_min：两组轮廓像素中心的最小欧氏距离（空集合返回 -1）。
double distanceContour(const Region& a, const Region& b);
/// 已提取轮廓点集时的版本（select_shape_proto 复用 pattern 点集）。
double contourDistance(const std::vector<cv::Point2i>& a,
                       const std::vector<cv::Point2i>& b);
// distance_rr_min_dil：迭代 3×3 膨胀直到相交，返回 2*iterations-1；
// 初始相交返回 -1。空 region 抛 std::invalid_argument。
int64_t distanceDilate(const Region& a, const Region& b);

// ---- region_features 的其它原语
double contLength(const Region& region);      // 外轮廓 8 邻域链长（不含孔）
TopologyInfo topology(const Region& region);  // 8 连通前景 / 4 连通背景
ShapeFactors shapeFactors(const Region& region);
RoundnessInfo roundnessInfo(const Region& region);
double maxDiameter(const Region& region);
double circularityOf(const Region& region);
double rectangularityOf(const Region& region);

// 归一化矩/不变量（HALCON moments_region_* 的定义）。
struct MomentInvariants
{
    double m11 = 0, m20 = 0, m02 = 0;
    double m11Invar = 0, m20Invar = 0, m02Invar = 0;
    double phi1 = 0, phi2 = 0;
    double m21 = 0, m12 = 0, m03 = 0, m30 = 0;
    double m21Invar = 0, m12Invar = 0, m03Invar = 0, m30Invar = 0;
    double i1 = 0, i2 = 0, i3 = 0, i4 = 0;
    double psi1 = 0, psi2 = 0, psi3 = 0, psi4 = 0;
};
MomentInvariants momentInvariants(const Region& region);

// 骨架细化：转调 regionMorphology::Thinning（已与 HALCON 逐像素对齐）。
Region thinRegion(const Region& region);

// ---- 绘制原语（shape_trans 用）
Region genCircle(double row, double col, double radius);
Region genRectangle1(int row1, int col1, int row2, int col2);
Region genRectangle2(double row, double col, double phi, double len1,
                     double len2);
Region genEllipse(double row, double col, double phi, double ra, double rb);

} // namespace hv
