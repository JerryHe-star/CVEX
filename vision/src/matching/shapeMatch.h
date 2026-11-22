#ifndef SHAPE_BASED_MATCHING_SHAPEMATCH_H
#define SHAPE_BASED_MATCHING_SHAPEMATCH_H

// 按 HALCON 20.11 的 create_shape_model / find_shape_model 反编译结果复现的
// 边缘方向形状匹配（与 line2Dup 的 Linemod 实现是两套独立算法）。
//
// 与 HALCON 的对应关系（参数语义尽量一一对应）：
//   create_shape_model : Contrast / MinContrast / Optimization / Metric /
//                        NumLevels / AngleStart / AngleExtent / AngleStep
//   find_shape_model   : MinScore / NumMatches / MaxOverlap / SubPixel /
//                        NumLevels / Greediness
//
// 与 HALCON 的差异（务实取舍，测试里会量化）：
//   1. 梯度算子用 Sobel（金字塔层上直接求导）+ 4 方向量化 NMS；
//      默认模型侧再加 GaussianBlur(0.9) + Zhang-Suen 细化 + 轮廓 stride
//      抽样（对应 HALCON IPThinning/XLD 匹配点）；旧 NMS 亚像素点/网格
//      抽样保留在 SBM_MODEL_LEGACY=1，仅用于 A/B；
//   2. 相似度 = (1/n)·Σ 方向点积，按 Metric 取：
//        use_polarity           带符号 Σcos/n（负分截断为 0）
//        ignore_global_polarity |Σcos|/n
//        ignore_local_polarity  Σ|cos|/n
//   3. Greediness 用严格上界 (sum + 剩余)/n 再按 (1-g) 放宽；
//   4. 金字塔层数、auto 角度步长按反编译公式实现（见 .cpp 顶部注释）；
//   5. 亚像素 = 3×3×3 分数曲面 LSQ + Top-K 候选的局部点到线 ICP；
//   6. 支持 scaled（各向同性缩放）与 aniso（行/列独立缩放）模型：
//      变换顺序与 HALCON 一致 —— 先按 (ScaleRow, ScaleColumn) 缩放，再旋转
//      （见 HALCON create_aniso_shape_model 文档）。自动步长沿用反编译公式：
//        scaleStep    = 2 / R
//        anisoRowStep = √2 / R_row,  anisoColStep = √2 / R_col
//      逐层步长随金字塔翻倍，每层离散化 numScale / numAniso。
//   7. 不做 deformation。
//   8. 已实现 adapt_shape_model_high_noise 的 lowest_level 估计；噪声用
//      Immerkær 快速估计（HALCON 内部为 Foerstner），层间边缘长度比值与
//      判定公式按反编译结果实现。
//
// 角度单位：弧度。Angle 输出与 HALCON 同号（正 = 逆时针，见 .cpp 的旋转约定）。

#include "templateMask.h"

#include <opencv2/core.hpp>

#include <memory>
#include <string>
#include <vector>

#ifndef SBM_EXPORTS
#define SBM_EXPORTS
#endif

namespace match {
namespace shapeMatch {

/// 视角缓存（定义在 .cpp；ShapeModel 只持 shared_ptr）。
struct ViewCache;

/// 建模参数（对应 create_shape_model 的入参）
struct CreateParams
{
    int numLevels = 0;              ///< 金字塔层数；0 = auto（见 .cpp 的 auto 公式）
    double angleStart = 0.0;        ///< 弧度
    double angleExtent = 0.0;       ///< 弧度；0 表示只训练 angleStart 一个角
    double angleStep = 0.0;         ///< 弧度；0 = auto（= 2 / 模型最大半径）
    std::string optimization = "auto";   ///< auto / none / point_reduction_low|medium|high
    std::string metric = "use_polarity"; ///< use_polarity / ignore_global_polarity
    /// Contrast 上下阈值。contrastAuto=true 时忽略两者并按 HALCON 的
    /// Contrast='auto' 估计；false 时是字面值（0 就是 0）。
    /// 只给一个值时上下阈值相等（HALCON 单值元组语义，实测 30 -> lo=hi=30）。
    double contrastLow = 0.0;       ///< Contrast 低阈值
    double contrastHigh = 0.0;      ///< Contrast 高阈值
    bool contrastAuto = true;       ///< true = HALCON 的 Contrast='auto'
    /// Contrast 元组第三项（HALCON min_size）：每层按 >>level 过滤 8 连通段。
    /// <0 = auto（仅 Contrast 为 auto 时按 3% 面积分位估计）；0 = 关闭；>0 = 字面值。
    int minSize = -1;
    double minContrast = -1.0;      ///< MinContrast；<0 = auto（IPEstimateNoise），>=0 = 字面值
    cv::Rect roi;                   ///< 模板 ROI；空 = 整幅图像
    /// 二值模板 mask（CV_8U，非 0 = 参与）。空 = ROI 内全 1。
    /// 尺寸可以是整幅 templ，也可以是 ROI 尺寸；内部会裁到 ROI 并转 RLE。
    cv::Mat mask;

    // ---- 缩放（CreateScaledShapeModel 使用，对应 create_scaled_shape_model）
    double scaleMin = 1.0;          ///< 最小尺度；1 = 原始大小
    double scaleMax = 1.0;          ///< 最大尺度
    double scaleStep = 0.0;         ///< 尺度步长；0 = auto（= 2 / 模型最大半径）

    // ---- 各向异性缩放（CreateAnisoShapeModel 使用，对应 create_aniso_shape_model）
    // 行/列方向各自独立；变换顺序：先缩放，后旋转（与 HALCON 相同）。
    double scaleRowMin = 1.0;
    double scaleRowMax = 1.0;
    double scaleRowStep = 0.0;      ///< 0 = auto（= √2 / 行向最大偏移）
    double scaleColMin = 1.0;
    double scaleColMax = 1.0;
    double scaleColStep = 0.0;      ///< 0 = auto（= √2 / 列向最大偏移）
};

/// 一个模型特征点（模型坐标系：原点 = 参考点，单位像素）
struct ModelPoint
{
    float row = 0;    ///< 相对参考点的行
    float col = 0;    ///< 相对参考点的列
    float dRow = 0;   ///< 单位梯度方向（行分量）
    float dCol = 0;   ///< 单位梯度方向（列分量）
    float mag = 0;    ///< 梯度幅值（只用于调试/抽稀排序）
};

/// 某一金字塔层的模型
struct ModelLevel
{
    int level = 0;                      ///< 0 = 原始分辨率
    std::vector<ModelPoint> points;
    /// HALCON `level+0x48` 的全分辨率轮廓点表（stage-2 用）：细化前的边缘
    /// 区域逐像素、亚像素修正后的 {x, y, dx, dy}（坐标 = 记录值 + 0.5，
    /// 与 points 同一模型系）。HALCON razors L0 = 121 点，见 GAP 第三十六轮。
    std::vector<ModelPoint> contourPoints;

    // 该层的离散化网格（与 HALCON IPModelLevel +0x18..+0x38 对应）
    int numScale = 1;                   ///< 行向尺度的离散个数
    double scaleStep = 0.0;             ///< 该层实际行向尺度步长（模型范围内）
    int numAniso = 1;                   ///< 列向尺度的离散个数（各向同性时为 1）
    double anisoStep = 0.0;             ///< 该层实际列向尺度步长
    int numAngle = 1;                   ///< 该层角度个数（仅记录，查找侧按请求范围重算）
    double angleStep = 0.0;             ///< 该层角度步长
};

/// 完整的 shape model
struct ShapeModel
{
    std::vector<ModelLevel> levels;     ///< levels[0] 是原始分辨率

    double originRow = 0;               ///< 参考点在模板图中的位置
    double originCol = 0;

    int templateWidth = 0;
    int templateHeight = 0;

    /// 最低可用金字塔层（1-based，与 HALCON 的 model+0x0C 对应）。
    /// 1 = 原始分辨率；2 = 1/2；3 = 1/4。Find* 默认只细化到这一层，
    /// 由 AdaptShapeModelHighNoise 根据样例搜索图的噪声自动设置。
    int lowestLevel = 1;

    /// 模板 mask（ROI 坐标系，level 0）；旧模型为空 = 全 1。
    TemplateMask mask;

    double angleStart = 0.0;            ///< 建模时登记的角范围（弧度）
    double angleExtent = 0.0;
    double angleStep = 0.0;             ///< 实际使用的角度步长（弧度）

    /// 尺度范围（行方向）。普通模型为 [1,1]。
    double scaleMin = 1.0;
    double scaleMax = 1.0;
    double scaleStep = 0.0;             ///< 第 0 层尺度步长（用户值或 auto）
    /// 列方向尺度范围；anisoEnabled=false 时两者为 0，列尺度 = 行尺度。
    double anisoMin = 0.0;
    double anisoMax = 0.0;
    double anisoStep = 0.0;
    bool anisoEnabled = false;

    std::string metric = "use_polarity";
    std::string optimization = "auto";

    /// 跨 find 复用的视角缓存（内部类型；首次 find 时惰性创建）。
    /// 同一个模型反复 find 且角度/尺度请求不变时，视角只构建一次。
    mutable std::shared_ptr<ViewCache> viewCache;

    double contrastLowUsed = 0;         ///< 实际使用的阈值（auto 解析后）
    double contrastHighUsed = 0;
    int minSizeUsed = 0;                ///< 实际使用的 min_size（0 = 未启用）
    double minContrastUsed = 0;

    double minRadius = 0, maxRadius = 0;  ///< 特征点到参考点的距离范围

    /// 序列化（自定义扁平格式，见 .cpp）
    void save(const std::string& path) const;
    static ShapeModel load(const std::string& path);
};

/// 对应 create_shape_model
SBM_EXPORTS ShapeModel CreateShapeModel(const cv::Mat& templ, const CreateParams& params);

/// 对应 create_scaled_shape_model（各向同性，使用 params.scaleMin/Max/Step）
SBM_EXPORTS ShapeModel CreateScaledShapeModel(const cv::Mat& templ,
                                              const CreateParams& params);

/// 对应 create_aniso_shape_model（使用 params.scaleRow*/scaleCol*）
SBM_EXPORTS ShapeModel CreateAnisoShapeModel(const cv::Mat& templ,
                                             const CreateParams& params);

/// AdaptShapeModelHighNoise 的返回值（对应 HALCON 的 ResultDict）。
struct AdaptHighNoiseResult
{
    int lowestLevel = 1;       ///< 估计出的最低层（1-based）
    double noiseSigma = 0.0;   ///< 样例图噪声估计（Immerkær）
    double lengthRatio0 = 1.0; ///< 第 2 层 / 第 1 层的边缘总长度比
    double lengthRatio1 = 1.0; ///< 第 3 层 / 第 2 层的边缘总长度比
};

/**
 * 对应 adapt_shape_model_high_noise。
 *
 * 根据样例搜索图估计模型可用的最低金字塔层，并写回 model.lowestLevel；
 * 之后 FindShapeModel / FindScaledShapeModel / FindAnisoShapeModel 默认
 * 只细化到该层。GenParam 支持 "all" 和 "lowest_level"，当前两者等价。
 *
 * @param sampleImage 样例搜索图（CV_8U，可多通道）
 * @param model       模型（会被修改）
 * @param roi         样例图中包含模型和背景的 ROI；空 = 整幅图
 * @param genParam    "all" 或 "lowest_level"
 */
SBM_EXPORTS AdaptHighNoiseResult AdaptShapeModelHighNoise(
    const cv::Mat& sampleImage, ShapeModel& model, const cv::Rect& roi = cv::Rect(),
    const std::string& genParam = "all");

/// 对应 find_shape_model 的结果
struct Match
{
    double row = 0;
    double col = 0;
    double angle = 0;    ///< 弧度
    double score = 0;    ///< 0~1
    double scale = 1.0;      ///< 各向同性尺度（scaled 模型）
    double scaleRow = 1.0;   ///< 行向尺度（aniso 模型）
    double scaleCol = 1.0;   ///< 列向尺度（aniso 模型）
};

/**
 * 对应 find_shape_model。
 *
 * @param image       搜索图像（CV_8U，可多通道）
 * @param model       CreateShapeModel 的返回值
 * @param angleStart  弧度
 * @param angleExtent 弧度
 * @param minScore    0~1
 * @param numMatches  最多返回几个；<=0 表示不限制（仍受 maxOverlap 抑制）
 * @param maxOverlap  0~1；>=1 关闭重叠抑制
 * @param subPixel    HALCON 的 SubPixel 字符串（可用逗号组合）：
 *                    "none"/"false"、"interpolation"/"true"、
 *                    "least_squares"、"_high"、"_very_high"、"least_squares_<N>"
 *                    （N=1..100，>10 按 10 轮），以及 "max_deformation <D>"（D=0..32）
 *                    例："least_squares,max_deformation 2"
 * @param numLevels   使用的金字塔层数；0 = 用模型的全部层
 * @param greediness  0~1
 * @param lowestLevel 最低层（1-based）；0 = 用 model.lowestLevel
 */
SBM_EXPORTS std::vector<Match> FindShapeModel(const cv::Mat& image,
                                              const ShapeModel& model,
                                              double angleStart,
                                              double angleExtent,
                                              double minScore,
                                              int numMatches = 1,
                                              double maxOverlap = 0.5,
                                              const std::string& subPixel = "least_squares",
                                              int numLevels = 0,
                                              double greediness = 0.9,
                                              int lowestLevel = 0);

/**
 * 对应 find_scaled_shape_model（各向同性缩放）。
 * scaleMin/scaleMax 必须与创建时的范围有交集，否则返回空。
 * 对 CreateAnisoShapeModel 创建的模型会抛异常（请用 FindAnisoShapeModel）。
 * 对普通 / CreateScaledShapeModel 的模型，查找范围为模型尺度的子集。
 */
SBM_EXPORTS std::vector<Match> FindScaledShapeModel(const cv::Mat& image,
                                                    const ShapeModel& model,
                                                    double angleStart,
                                                    double angleExtent,
                                                    double scaleMin,
                                                    double scaleMax,
                                                    double minScore,
                                                    int numMatches = 1,
                                                    double maxOverlap = 0.5,
                                                    const std::string& subPixel = "least_squares",
                                                    int numLevels = 0,
                                                    double greediness = 0.9,
                                                    int lowestLevel = 0);

/**
 * 对应 find_aniso_shape_model（行/列独立缩放）。
 * 模型由 CreateAnisoShapeModel 创建；若模型本身是各向同性的，
 * 则列范围被强制为行尺度（HALCON 的 aniso 范围 0/0 语义）。
 */
SBM_EXPORTS std::vector<Match> FindAnisoShapeModel(const cv::Mat& image,
                                                   const ShapeModel& model,
                                                   double angleStart,
                                                   double angleExtent,
                                                   double scaleRowMin,
                                                   double scaleRowMax,
                                                   double scaleColMin,
                                                   double scaleColMax,
                                                   double minScore,
                                                   int numMatches = 1,
                                                   double maxOverlap = 0.5,
                                                   const std::string& subPixel = "least_squares",
                                                   int numLevels = 0,
                                                   double greediness = 0.9,
                                                   int lowestLevel = 0);

/**
 * 只返回顶层（最粗层）候选，供平面可变形匹配的 HALCON 式逐层跟踪使用。
 * row/col 为顶层图像坐标，angle 为弧度，scaleRow/scaleCol 为顶层离散尺度，
 * score 为顶层近似分数。maxCandidates > 0 时按分数截断。
 */
SBM_EXPORTS std::vector<Match> FindAnisoShapeModelCoarse(const cv::Mat& image,
                                                         const ShapeModel& model,
                                                         double angleStart,
                                                         double angleExtent,
                                                         double scaleRowMin,
                                                         double scaleRowMax,
                                                         double scaleColMin,
                                                         double scaleColMax,
                                                         double minScore,
                                                         double greediness,
                                                         int numLevels,
                                                         int maxCandidates = 0,
                                                         double angleStepOverride = 0.0,
                                                         double scaleRStepOverride = 0.0,
                                                         double scaleCStepOverride = 0.0,
                                                         int topRowStep = 0);

/// 调试用：把某一层的模型点写成 "row col dRow dCol" 文本
SBM_EXPORTS void DumpModelPoints(const ShapeModel& model, int level, const std::string& path);

// --------------------------------------------------------- estimate_noise
// 对应 HALCON 20.11 的 estimate_noise(Image : : Method, Percent : Sigma)：
//   'foerstner'      mode 0，梯度平方阈值不动点（最准，create 的首选）
//   'immerkaer'      mode 1，Immerkær 掩膜（最快）
//   'least_squares'  mode 2，最均匀的 Percent% 像素上 3x3 平面拟合残差
//   'mean'           mode 3，最均匀的 Percent% 像素上均值滤波差分
// 方法编号与 Percent 校验（1 < Percent <= 50，否则 1302）来自反编译
// CIPNoise.c: IPEstimateNoise / sub_181114CA0 的算子包装。
//
// 当前只逐值验证并实现了 mode 0/1（25 个模板与 HALCON 误差 <1e-4）；
// mode 2/3 返回 NoiseStatus::UnsupportedMethod，不给出未验证的数值。
enum class NoiseMethod
{
    Foerstner = 0,      ///< 'foerstner'
    Immerkaer = 1,      ///< 'immerkaer'
    LeastSquares = 2,   ///< 'least_squares'（尚未移植）
    Mean = 3            ///< 'mean'（尚未移植）
};

enum class NoiseStatus
{
    Ok = 0,               ///< 估计成功，sigma 有效
    InvalidMethod,        ///< 方法名非法（HALCON 1301）
    InvalidPercent,       ///< 要求 1 < percent <= 50（HALCON 1302）
    UnsupportedMethod,    ///< 'least_squares'/'mean' 尚未移植
    EstimateFailed        ///< 均匀区域不足/不收敛（HALCON 3175）
};

struct NoiseEstimate
{
    NoiseStatus status = NoiseStatus::EstimateFailed;
    NoiseMethod method = NoiseMethod::Foerstner;
    double percent = 20.0;   ///< 采用/校验的 Percent（HALCON 默认 20）
    double sigma = 0.0;      ///< Sigma；仅 status == Ok 时有效

    bool ok() const { return status == NoiseStatus::Ok; }
};

/// Percent 默认值 20（HALCON 文档）；对 mode 0/1 不参与计算。
SBM_EXPORTS NoiseEstimate EstimateNoise(const cv::Mat& image,
                                        NoiseMethod method = NoiseMethod::Foerstner,
                                        double percent = 20.0);

/// 方法名重载：'foerstner' | 'immerkaer' | 'least_squares' | 'mean'。
SBM_EXPORTS NoiseEstimate EstimateNoise(const cv::Mat& image,
                                        const std::string& method,
                                        double percent = 20.0);

} // namespace shapeMatch
} // namespace match

#endif // SHAPE_BASED_MATCHING_SHAPEMATCH_H
