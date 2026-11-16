#ifndef SHAPE_BASED_MATCHING_NCCMATCH_H
#define SHAPE_BASED_MATCHING_NCCMATCH_H

// 按 HALCON 20.11 的 create_ncc_model / find_ncc_model 反编译结果实现的
// 归一化互相关（NCC）模板匹配。
//
// 与反编译一致的要点（见 NCC.analysis.md）：
//   · 训练时**预生成旋转模板**（每个离散角度一份），查找时不再旋转搜索图；
//   · 金字塔 + 每层角度表，角度步长逐层翻倍，上限 π/16（11.25°）；
//   · 查找时按层从粗到细，粗层全角度、细层只对候选做 ±1 角度与局部位姿；
//     位置窗口 ±2（5×5，对应 HALCON `sub_182342720`）；
//   · 整圈模型的角度请求按 2π 环绕，pattern 索引首尾相接；
//   · 局部窗口均值/方差归一化；子像素 3×3×3 分数曲面。
//
// 查找路径的工程化实现：
//   · 模板量化成 int8（1 B/像素），查找时用 AVX2 展开成 int16 后
//     `_mm256_madd_epi16` 做点积（同 HALCON vpmovzxbw + vpmaddwd 的思路）；
//     细化阶段用剩余能量上界做严格早停；
//   · 粗层在模板面积 <= 240 且工作量不大时也走 int8 全图相关（8 个输出位置
//     并行）；更大的粗层模板退回 OpenCV 浮点 matchTemplate；
//   · 非顶层 pattern 不保留 float 模板，只存 int8 系数；全 mask 为 1 B/像素，
//     部分 mask 只按 mask 内像素紧凑存储（与 HALCON 只存 region 像素一致）；
//   · 局部 ΣI/ΣI² 在 patch 内联扫描计算（需要早停时先求和，再带剪枝算点积），
//     不再为每层建积分图；只有顶层建一张小积分图供全图 mean/1σ 使用；
//     细化时位置窗口的 ΣI/ΣI² 只算一次、3 个角度共用；
//   · 顶层把相关、分数缩放、阈值、3×3 局部极大融合成滚动行扫描；
//   · 同一帧上多次 find 可用 NccSearchCache 复用金字塔。
//
// 与 HALCON 的差异：
//   · HALCON 每个视角还做训练期自标定并把 (Δrow,Δcol,Δangle) 存进记录；
//     本实现当前不做自标定（旋转矩阵解析结果已足够，见 README 对照）；
//   · 不支持 OpenCL / 多设备。
//
// NCC 只做旋转，不做缩放；角度单位弧度，逆时针为正，Row/Column 是模板中心。

#include "templateMask.h"

#include <opencv2/core.hpp>

#include <string>
#include <vector>

#ifndef SBM_EXPORTS
#define SBM_EXPORTS
#endif

namespace match {
namespace nccMatch {

/// 建模参数（对应 create_ncc_model）
struct NccCreateParams
{
    int numLevels = 0;          ///< 0 = auto（floor(log2(min_extent))-2，短边）
    double angleStart = 0.0;    ///< 弧度
    double angleExtent = 0.0;   ///< 弧度；0 = 只训练一个角
    double angleStep = 0.0;     ///< 弧度；0 = auto（= 2 / 模型最大半径）
    std::string metric = "use_polarity";  ///< use_polarity / ignore_global_polarity
    cv::Rect roi;               ///< 模板 ROI；空 = 整幅图像
    /// 二值模板 mask（CV_8U，非 0 = 参与）。空 = ROI 内全 1。
    /// 尺寸可以是整幅 templ，也可以是 ROI 尺寸；内部会裁到 ROI 并转 RLE。
    cv::Mat mask;
};

/// 一个预生成旋转模板（对应 HALCON 的每角度 pattern）
struct NccPattern
{
    cv::Mat templ;              ///< CV_32F；仅顶层全 mask 保留（浮点回退用）
    /// 全 mask 时：CV_8S 的 h×w 稠密 int8 系数；部分 mask 时为空，
    /// 系数按 mask runs 紧凑存放在 coeff 里（与 HALCON 按 region 像素存一致）。
    /// 每角度 1 B/像素；实测 HALCON Dst6 模型 ~696MB，与 1 B/像素一致。
    cv::Mat templI8;
    std::vector<signed char> coeff;    ///< 部分 mask 的紧凑 int8 系数
    std::vector<int> coeffRowOffset;   ///< 部分 mask：每行在 coeff 中的起始下标
    int width = 0;              ///< 模板宽（pattern 的坐标系尺寸）
    int height = 0;             ///< 模板高
    /// 参考点（模型模板中心）在 pattern 画布中的行列；<0 = 画布中心
    /// （默认 w×h 画布）。
    double refRow = -1.0;
    double refCol = -1.0;
    double qScale = 1.0;        ///< templ ≈ templI8 / qScale（或 coeff）
    std::vector<double> rowEnergy; ///< 量化系数的逐行累计能量（早停上界用）
    std::vector<double> rowSum;    ///< 量化系数的逐行前缀和（中心化早停用）
    double energyTotal = 0.0;   ///< 量化系数总能量（≈1）
    double angle = 0.0;         ///< 名义角度（弧度）
    double sumT = 0.0;          ///< 量化系数的 Σq/K（int8 路径用）
    double normT = 0.0;         ///< 量化系数的 sqrt(Σ(q/K)²)
    double sumTF = 0.0;         ///< 顶层 float 模板的 ΣT（浮点回退路径用）
    TemplateMask mask;          ///< 该角度旋转后的参与像素（RLE）
};

struct NccLevel
{
    int level = 0;
    cv::Mat templ;              ///< 该层模板（CV_8U），用于尺寸判断与调试
    TemplateMask mask;          ///< 该层未旋转的模板 mask（RLE）
    int numAngle = 1;
    double angleStep = 0.0;
    std::vector<NccPattern> patterns;
};

struct NccModel
{
    std::vector<NccLevel> levels;
    double originRow = 0.0;     ///< 参考点（模板 ROI 中心）
    double originCol = 0.0;
    int templateWidth = 0;
    int templateHeight = 0;
    TemplateMask mask;          ///< level 0 ROI mask（RLE）
    cv::RotatedRect maskObb;    ///< mask 在 level 0 的最小外接旋转矩形（调试用）
    cv::Rect maskBbox;          ///< mask 在 level 0 的轴对齐包围盒（NMS footprint）
    bool maskFull = true;       ///< mask 是否覆盖整个矩形
    double angleStart = 0.0;
    double angleExtent = 0.0;
    double angleStep = 0.0;     ///< 第 0 层角度步长
    std::string metric = "use_polarity";

    void save(const std::string& path) const;
    static NccModel load(const std::string& path);
};

struct NccMatch
{
    double row = 0.0;     ///< 模板中心
    double col = 0.0;
    double angle = 0.0;   ///< 弧度
    double score = 0.0;   ///< 0~1
};

/**
 * 预构建的搜索图像金字塔（对应同一帧上多次 find_ncc_model 的场景）。
 *
 * 用法：每换一帧调用 prepare(image, levels)，之后在同一帧上可以多次调用
 * FindNccModel(..., cache)，省掉灰度化 / 金字塔 / 顶层浮点图（实测 0.5–2ms）。
 * prepare 之后若原地修改了图像内容，必须重新 prepare；Find 会校验尺寸与层数。
 */
struct NccSearchCache
{
    /// 预构建灰度金字塔与顶层浮点图；levels 建议传 model.levels.size()。
    void prepare(const cv::Mat& image, int numLevels);
    void clear();
    bool empty() const { return pyr.empty(); }

    // 以下为实现细节，调用方不要直接改。
    cv::Size sourceSize;
    int levels = 0;
    std::vector<cv::Mat> pyr;       ///< CV_8U 金字塔
    cv::Mat topF;                   ///< 顶层 CV_32F；仅浮点回退路径用（int16 顶层不读）
};

/// 对应 create_ncc_model
SBM_EXPORTS NccModel CreateNccModel(const cv::Mat& templ, const NccCreateParams& params);

/**
 * 对应 find_ncc_model。
 *
 * @param image       搜索图（CV_8U，可多通道）
 * @param model       CreateNccModel 的返回值
 * @param angleStart  弧度；请求范围与模型范围求交
 * @param angleExtent 弧度
 * @param minScore    0~1
 * @param numMatches  最多返回几个；<=0 表示不限制
 * @param maxOverlap  0~1；>=1 关闭重叠抑制
 * @param subPixel    "none"/"false" 或 "interpolation"/"true"/"least_squares"
 *                    （NCC 的 HALCON 文档只区分 true/false；least_squares 是兼容别名）
 * @param numLevels   使用的金字塔层数；0 = 模型全部层
 */
SBM_EXPORTS std::vector<NccMatch> FindNccModel(const cv::Mat& image, const NccModel& model,
                                               double angleStart, double angleExtent,
                                               double minScore, int numMatches = 1,
                                               double maxOverlap = 0.5,
                                               const std::string& subPixel = "interpolation",
                                               int numLevels = 0);

/**
 * 复用 NccSearchCache 的 find。image 只用于校验尺寸（prepare 之后同一帧）；
 * numLevels 不能超过 cache.prepare 时传入的层数。
 */
SBM_EXPORTS std::vector<NccMatch> FindNccModel(const cv::Mat& image, const NccModel& model,
                                               double angleStart, double angleExtent,
                                               double minScore, int numMatches,
                                               double maxOverlap, const std::string& subPixel,
                                               int numLevels,
                                               const NccSearchCache& cache);

} // namespace nccMatch
} // namespace match

#endif // SHAPE_BASED_MATCHING_NCCMATCH_H
