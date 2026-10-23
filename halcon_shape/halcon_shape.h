#ifndef SHAPE_BASED_MATCHING_HALCON_SHAPE_H
#define SHAPE_BASED_MATCHING_HALCON_SHAPE_H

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
//   1. 梯度算子用 Sobel（金字塔层上直接求导）+ 4 方向量化 NMS；HALCON 的
//      内部算子不可见，这是最接近的等效实现；模型点在亚像素位置重新插值方向；
//   2. 相似度 = (1/n)·Σ 方向点积，按 Metric 取：
//        use_polarity           带符号 Σcos/n（负分截断为 0）
//        ignore_global_polarity |Σcos|/n
//        ignore_local_polarity  Σ|cos|/n
//   3. Greediness 用严格上界 (sum + 剩余)/n 再按 (1-g) 放宽；
//   4. 金字塔层数、auto 角度步长按反编译公式实现（见 .cpp 顶部注释）；
//   5. 亚像素 = 3×3×3 分数曲面 LSQ + Top-K 候选的局部点到线 ICP；
//   6. 不做 scaled / aniso shape model，也不做 deformation。
//
// 角度单位：弧度。Angle 输出与 HALCON 同号（正 = 逆时针，见 .cpp 的旋转约定）。

#include <opencv2/core.hpp>

#include <string>
#include <vector>

#ifndef SBM_EXPORTS
#define SBM_EXPORTS
#endif

namespace match {
namespace halcon {

/// 建模参数（对应 create_shape_model 的入参）
struct CreateParams
{
    int numLevels = 0;              ///< 金字塔层数；0 = auto（见 .cpp 的 auto 公式）
    double angleStart = 0.0;        ///< 弧度
    double angleExtent = 0.0;       ///< 弧度；0 表示只训练 angleStart 一个角
    double angleStep = 0.0;         ///< 弧度；0 = auto（= 2 / 模型最大半径）
    std::string optimization = "auto";   ///< auto / none / point_reduction_low|medium|high
    std::string metric = "use_polarity"; ///< use_polarity / ignore_global_polarity
    double contrastLow = 0.0;       ///< Contrast 低阈值；0 = auto
    double contrastHigh = 0.0;      ///< Contrast 高阈值；0 = auto
    double minContrast = 0.0;       ///< MinContrast；0 = auto
    cv::Rect roi;                   ///< 模板 ROI；空 = 整幅图像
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
};

/// 完整的 shape model
struct ShapeModel
{
    std::vector<ModelLevel> levels;     ///< levels[0] 是原始分辨率

    double originRow = 0;               ///< 参考点在模板图中的位置
    double originCol = 0;

    int templateWidth = 0;
    int templateHeight = 0;

    double angleStart = 0.0;            ///< 建模时登记的角范围（弧度）
    double angleExtent = 0.0;
    double angleStep = 0.0;             ///< 实际使用的角度步长（弧度）

    std::string metric = "use_polarity";
    std::string optimization = "auto";

    double contrastLowUsed = 0;         ///< 实际使用的阈值（auto 解析后）
    double contrastHighUsed = 0;
    double minContrastUsed = 0;

    double minRadius = 0, maxRadius = 0;  ///< 特征点到参考点的距离范围

    /// 序列化（自定义扁平格式，见 .cpp）
    void save(const std::string& path) const;
    static ShapeModel load(const std::string& path);
};

/// 对应 create_shape_model
SBM_EXPORTS ShapeModel CreateShapeModel(const cv::Mat& templ, const CreateParams& params);

/// 对应 find_shape_model 的结果
struct Match
{
    double row = 0;
    double col = 0;
    double angle = 0;    ///< 弧度
    double score = 0;    ///< 0~1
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
 * @param subPixel    "none" / "least_squares" / "interpolation"
 * @param numLevels   使用的金字塔层数；0 = 用模型的全部层
 * @param greediness  0~1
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
                                              double greediness = 0.9);

/// 调试用：把某一层的模型点写成 "row col dRow dCol" 文本
SBM_EXPORTS void DumpModelPoints(const ShapeModel& model, int level, const std::string& path);

} // namespace halcon
} // namespace match

#endif // SHAPE_BASED_MATCHING_HALCON_SHAPE_H
