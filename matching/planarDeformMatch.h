#ifndef SHAPE_BASED_MATCHING_PLANARDEFORMMATCH_H
#define SHAPE_BASED_MATCHING_PLANARDEFORMMATCH_H

// 按 HALCON 20.11 create/find_planar_(un)calib_deformable_model 的行为复现的
// 平面透视可变形匹配（perspective deformable matching）。
//
// 原理（详见 reference 文档与 _work/halcon_decomp 的反编译记录）：
//   · 建模：先在模板图上做 Sobel + 4 方向 NMS + 双阈值滞后 + 细化，得到
//     亚像素边缘点；按金字塔层存点，角度/行尺度/列尺度按 HALCON 的自动步长
//     离散。标定版本先用相机参数把模板图校正到无畸变网格，再用参考位姿把
//     ROI 中心投影到物平面，得到模型位姿与模型坐标（米）。
//   · 查找：先用各向异性形状匹配（shapeMatch 的 FindAnisoShapeModel）在
//     (角度, 行尺度, 列尺度) 网格上做由粗到细的搜索，得到基础仿射变换；
//     再对每个候选做 8 自由度单应性最小二乘：把模型点沿其法向投影到搜索图
//     边缘上（点到线距离），迭代求解 homography。标定版本最终由 homography
//     和相机内参分解出 3D 位姿。
//
// 与 HALCON 的差异（务实取舍，测试里量化）：
//   1. 模型点/金字塔/打分复用 shapeMatch 的实现，与 HALCON 的点集不逐点相同；
//   2. 边缘对应用稠密 Sobel 梯度沿法向搜索，HALCON 内部用点到线几何
//      (IPAbstand_pl/IPProjection_pl) 做最小二乘，数学目标一致；
//   3. 标定版本的校正网格用自洽的相机模型（Sx=Sy），不保证与 HALCON 的
//      change_radial_distortion_cam_par('preserve_resolution') 逐像素相同；
//   4. CovPose 为近似误差传播，量级与 HALCON 可比，但不逐位一致。

#include "shapeMatch.h"

#include <opencv2/core.hpp>

#include <string>
#include <vector>

namespace match {
namespace planarDeform {

constexpr double kPi = 3.14159265358979323846;

/// HALCON area_scan_division 相机内参（单位：m / m^-2 / m/px / px）。
struct Camera
{
    double focus = 0.0;
    double kappa = 0.0;
    double sx = 1.0;
    double sy = 1.0;
    double cx = 0.0;
    double cy = 0.0;
    int width = 0;
    int height = 0;

    /// 从 HALCON CamParam 元组解析（'area_scan_division', f, k, sx, sy, cx, cy, w, h）
    static Camera FromHalconTuple(const std::vector<double>& t, const std::string& type = "area_scan_division");
    /// 生成 HALCON CamParam 元组（不含类型字符串）
    std::vector<double> ToHalconTuple() const;
};

/// HALCON Pose：平移 (m) + 旋转 (度)，旋转矩阵 R = Rx(rx)·Ry(ry)·Rz(rz)。
struct Pose
{
    double x = 0, y = 0, z = 0;
    double rx = 0, ry = 0, rz = 0; ///< 度，HALCON 约定，[0,360)

    cv::Matx33d Rotation() const;
    cv::Vec3d Translation() const { return {x, y, z}; }
    static Pose FromRotationTranslation(const cv::Matx33d& R, const cv::Vec3d& t);
    static Pose FromHalconTuple(const std::vector<double>& t);
    std::vector<double> ToHalconTuple() const;
};

struct CreateParams
{
    // 与 HALCON create_planar_*_deformable_model 的参数一一对应。
    int numLevels = 0;                  ///< 0 = auto（对应 'auto'）
    double angleStart = 0.0;            ///< 弧度；HALCON 建模实际总是全圆
    double angleExtent = 2 * kPi;
    double angleStep = 0.0;             ///< 0 = auto
    double scaleRMin = 1.0;
    double scaleRMax = 1.0;
    double scaleRStep = 0.0;            ///< 0 = auto
    double scaleCMin = 1.0;
    double scaleCMax = 1.0;
    double scaleCStep = 0.0;            ///< 0 = auto
    std::string optimization = "auto";  ///< auto/none/point_reduction_*
    std::string metric = "use_polarity";
    double contrastLow = 0.0;           ///< 0 = auto
    double contrastHigh = 0.0;          ///< 0 = auto
    double minContrast = 0.0;           ///< 0 = auto
    std::string partSize = "big";       ///< small/medium/big（仅记录）
    int minSize = -1;                   ///< -1 = auto
    cv::Rect roi;                       ///< 空 = 用 mask/全图
    cv::Mat mask;                       ///< CV_8U，非 0 = 参与

    // 标定版本
    bool calibrated = false;
    Camera cam;
    Pose referencePose;
};

struct Model
{
    shapeMatch::ShapeModel shape;       ///< 内部形状模型（点为模型坐标，原点=ROI 质心）
    bool calibrated = false;

    Camera cam;                         ///< 原始相机
    Camera camRect;                     ///< 内部使用的无畸变网格相机（Sx=Sy）
    Pose referencePose;                 ///< 参考位姿
    Pose modelPose;                     ///< 模型位姿（ROI 质心射线与物平面交点）
    cv::Matx33d H_metric2pix;           ///< 模型平面坐标(m) -> 校正图像素
    cv::Matx33d H_pix2metric;

    double originRow = 0, originCol = 0; ///< 模型原点在（校正）模板图中的位置
    cv::Mat templateImage;               ///< 模板（校正后）图像，调试用
    cv::Mat templateMask;                ///< 模板掩膜
    bool valid = false;
};

struct FindParams
{
    double angleStart = 0.0;
    double angleExtent = 2 * kPi;
    double scaleRMin = 1.0, scaleRMax = 1.0;
    double scaleCMin = 1.0, scaleCMax = 1.0;
    double minScore = 0.5;
    int numMatches = 1;                 ///< 0 = 全部
    double maxOverlap = 0.5;
    int numLevels = 0;                  ///< 0 = 用模型层数
    double greediness = 0.9;
    std::string subpixel = "least_squares_very_high";
    // 透视限制（对应 HALCON 的 GenParam 'angle_change_restriction' /
    // 'aniso_scale_change_restriction'）；<0 表示不限制。
    double angleChangeRestriction = -1.0;   ///< 弧度
    double anisoScaleChangeRestriction = -1.0;
    // ROI（对应 reduce_domain）；空 = 全图。用于过滤模型原点不在域内的
    // 结果（不减少搜索位置）。
    cv::Mat searchMask;

    // HALCON find_planar_*_deformable_model 未公开的 GenParam
    // （反编译 sub_1821FC214；语义与实测见算法文档 §6）。
    struct GenParams
    {
        int localSearch = 1;         ///< 0 = 关闭 part 级局部搜索（诊断）
        int maxTrackIter = 0;        ///< 0 = 默认；每层跟踪迭代次数
        int topLevelMatches = 0;     ///< 0 = 默认；顶层候选数
        double topMinScore = -1;     ///< >=0 时作为顶层最低分
        double stopThreshold = -1;   ///< >=0 时分数达到即停止该层迭代
        int minOutTrack = -1;        ///< 保留（HALCON 语义未闭环）
        int rigidUntilLevel = -1;    ///< >=0 时该层及以上只做刚性跟踪
        int expandBorderTop = 0, expandBorderBottom = 0;
        int expandBorderLeft = 0, expandBorderRight = 0;
        double deformationSmoothness = 0; ///< 0 = 关；相邻 part 位移平滑尺度(px)
        double maxProjDistortion = -1;    ///< <0 = 不限制
        double maxAngleDistortion = -1;   ///< <0 = 不限制（弧度）
        double maxAnisoScaleDistortion = -1; ///< <0 = 不限制（1-σmin/σmax）
        double angleStep = 0;        ///< >0 覆盖搜索角度步长
        double scaleRStep = 0;       ///< >0 覆盖行尺度步长
        double scaleCStep = 0;       ///< >0 覆盖列尺度步长
        double tolerance = -1;       ///< 保留（HALCON 语义未闭环）
        int subpixelLevels = 0;      ///< >0 覆盖 least_squares 迭代数
        bool covariances = false;    ///< true = 输出 36 个协方差
    } gen;
};

struct Match
{
    double score = 0.0;                 ///< 0..1
    cv::Matx33d homMat2D = cv::Matx33d::eye(); ///< 模型像素坐标 -> 搜索图（校正）像素
    Pose pose;                          ///< 标定版本：相机坐标系下的模型位姿
    double covPose[6] = {0, 0, 0, 0, 0, 0}; ///< 位姿参数标准差近似
    /// cov_pose_mode='covariances' 时的 36 个协方差（行主序 6×6）
    double covPoseMatrix[36] = {0};
    bool covPoseCovariance = false;     ///< covPoseMatrix 是否有效
    shapeMatch::Match base;             ///< 初始各向异性匹配结果
    double timeMs = 0.0;
};

/// 对应 create_planar_uncalib_deformable_model
Model CreatePlanarUncalibModel(const cv::Mat& templ, const CreateParams& params);

/// 对应 create_planar_calib_deformable_model
Model CreatePlanarCalibModel(const cv::Mat& templ, const CreateParams& params);

/// 对应 find_planar_uncalib_deformable_model
std::vector<Match> FindPlanarUncalib(const Model& model, const cv::Mat& image,
                                     const FindParams& params);

/// 对应 find_planar_calib_deformable_model
std::vector<Match> FindPlanarCalib(const Model& model, const cv::Mat& image,
                                   const FindParams& params);

/// 工具：把模型点投影到搜索图（调试/可视化）
std::vector<cv::Point2f> ProjectModelPoints(const Model& model, const cv::Matx33d& H,
                                            int level = 0);

/// 工具：计算给定 homography 下的得分（HALCON 风格：Σmax(0,cos)/N）
double ScoreAtHomography(const Model& model, const cv::Mat& image,
                         const cv::Matx33d& H,
                         const std::string& metric = "use_polarity",
                         double minContrast = 0.0);

/// part 级打分结果（诊断/顶层候选重排用）。
struct PartScoreResult
{
    double score = 0.0;        ///< 各 part 最优对齐分数的加权均值（权重=part 点数）
    double goodFraction = 0.0; ///< 分数 ≥ 0.5 的 part 占比
    int parts = 0;             ///< part 数
    int usedPoints = 0;        ///< 参与打分的点数
    cv::Matx33d refined = cv::Matx33d::eye(); ///< part 位移 DLT 后的 H
    double refinedScore = 0.0; ///< refined H 下的全局点级分数
    bool refinedOk = false;
};

/// 工具：在指定金字塔层上做 part 级局部搜索打分。
/// H 是该层的模型像素 -> 该层图像像素；image 为原始搜索图（内部按层降采样）。
PartScoreResult ScorePartsAtHomography(const Model& model, const cv::Mat& image,
                                       const cv::Matx33d& H, int level,
                                       const std::string& metric = "use_polarity",
                                       double window = -1.0, double cell = -1.0,
                                       int minPts = -1);

/// 工具：在指定金字塔层上打分。H 必须是该层的模型像素坐标 -> 该层图像像素；
/// image 必须是已经下采样 level 次的搜索图。
double ScoreAtHomographyLevel(const Model& model, const cv::Mat& image,
                              const cv::Matx33d& H, int level,
                              const std::string& metric = "use_polarity",
                              double minContrast = 0.0);

/// 工具：按模型相机参数把图像校正到内部无畸变网格（标定模型用）
cv::Mat RectifyImageForModel(const Model& model, const cv::Mat& image);

} // namespace planarDeform
} // namespace match

#endif
