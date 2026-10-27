#ifndef MATCH_NCC_MODEL_H
#define MATCH_NCC_MODEL_H

// NCC（归一化互相关）模板匹配的对外接口，与同一命名空间下的
// shape_model.h（Linemod 形状匹配）并列：两套 API 各自独立，参数与语义
// 按各自算法的习惯来，调用方按需选用。
//
// 算法内核在 ncc/ 目录（ncc_types.h / ncc_template.h / ncc_matcher.h 等），
// 命名空间是 match::ncc；本文件是薄接口层，放在 match 命名空间下。
//
// 与 Halcon 的对应关系（命名与参数顺序照 Halcon，但**不用** HObject/HTuple，
// 图像是 cv::Mat、字符串是 std::string、数值是 double/int、句柄是 int）：
//   create_ncc_model       -> CreateNccModel
//   find_ncc_model         -> FindNccModel
//   find_ncc_models        -> FindNccModels
//   write_ncc_model        -> WriteNccModel
//   read_ncc_model         -> ReadNccModel
//   clear_ncc_model        -> ClearNccModel / ClearAllNccModels
//
// 单位与约定：
//   - 角度入参与出参都是**弧度**，逆时针为正（与 shape_model.h 一致）。
//   - Row/Column 是**参考点**的坐标，即模板图像的中心（与 Halcon 的
//     "模型域中心"一致）。
//   - 图像必须是单通道 8 位（CV_8UC1）；多通道会被转灰度，其它深度会被转换。

#include <opencv2/core.hpp>
#include <string>
#include <vector>

#include "match_math.h"   // deg2rad / rad2deg（与 shape 侧共用）

#ifndef SBM_EXPORTS
#define SBM_EXPORTS
#endif

namespace match {

/// NCC 模型句柄。0 与负数永远非法，创建失败时为 -1。
using NccModelID = int;

static const NccModelID kInvalidNccModelID = -1;

/// 一条 NCC 匹配结果
struct NccMatch
{
    double row = 0;            ///< 参考点（模板中心）行坐标
    double column = 0;         ///< 参考点（模板中心）列坐标
    double angle_deg = 0;      ///< (-180, 180]，逆时针为正
    double score = 0;          ///< NCC 分数，0~1
    cv::Point2d corners[4];    ///< 左上、右上、右下、左下（界面画框直接用）
    bool subpixel_applied = false;
    bool pos_on_border = false;
    // 形状匹配（scaled/aniso）结果会填这两个值；NCC 恒为 1。
    double scale_row = 1.0;
    double scale_col = 1.0;
};

/// 顶层粗搜候选点（仅 collect_debug 时产出，界面调试窗用）
struct NccCandidate
{
    cv::Point2f pt;
    double score = 0;
    double angle_deg = 0;
};

/**
 * @brief 创建 NCC 模板（对应 Halcon create_ncc_model）
 *
 * @param Template      模板图像（CV_8UC1；其它类型会被转换）
 * @param NumLevels     金字塔层数；0 = 自动（由 MinReduceArea 推导），1~10 显式指定
 * @param AngleStart    起始角度（弧度）
 * @param AngleExtent   角度范围（弧度），可负
 * @param AngleStep     角度步长（弧度）；传 0 或负值表示自动
 *                      （atan(2/max(w,h))，且不超过 pi/16）
 * @param Metric        "use_polarity" / "ignore_global_polarity"
 *                      （后者取 |NCC|，等价于允许目标整体反相）
 * @param ModelID       输出：模型句柄
 * @param MinReduceArea 推导自动层数时的面积阈值（默认 256，与上游工具一致）
 *
 * 注意：NCC 内核**不支持模板掩码/ROI**（与 shape 侧不同），因此这里没有
 * TemplateMask 参数；需要只在局部建模时请先自行裁剪模板图。
 *
 * @throws std::invalid_argument 参数非法或模板不合要求
 * @throws std::runtime_error    建模失败
 */
SBM_EXPORTS void CreateNccModel(const cv::Mat& Template,
                                int NumLevels,
                                double AngleStart,
                                double AngleExtent,
                                double AngleStep,
                                const std::string& Metric,
                                NccModelID* ModelID,
                                int MinReduceArea = 256);

/**
 * @brief 在图像中查找 NCC 模板（对应 Halcon find_ncc_model）
 *
 * @param Image       待查找图像
 * @param ModelID     模型句柄
 * @param AngleStart  起始角度（弧度）
 * @param AngleExtent 角度范围（弧度）
 * @param MinScore    最小分数 0~1
 * @param NumMatches  最多返回多少个匹配；0 = 全部（内部上限 200）
 * @param MaxOverlap  允许的最大重叠率 0~1
 * @param SubPixel    "none" / "interpolation" / "least_squares"
 *                    （本实现的 interpolation 与 least_squares 走同一条
 *                     最小二乘路径，与 Halcon 的差异见 README）
 * @param NumLevels   搜索使用的金字塔层数范围；0 = 用模型自己的层
 * @param Greediness  贪心度 0~1；本内核没有该机制，**忽略**（非 0 时警告一次）
 * @param Row Column Angle Score  输出：四条平行数组，一条结果一个元素
 *
 * 请求的角度范围必须落在建模时的角度范围内，否则抛 std::invalid_argument。
 * @throws std::invalid_argument 句柄非法、图像为空、输出指针为空、角度范围超出模型
 */
SBM_EXPORTS void FindNccModel(const cv::Mat& Image,
                              NccModelID ModelID,
                              double AngleStart,
                              double AngleExtent,
                              double MinScore,
                              int NumMatches,
                              double MaxOverlap,
                              const std::string& SubPixel,
                              int NumLevels,
                              double Greediness,
                              std::vector<double>* Row,
                              std::vector<double>* Column,
                              std::vector<double>* Angle,
                              std::vector<double>* Score);

/**
 * @brief 一次查找多个 NCC 模型（对应 Halcon find_ncc_models）
 *        结果跨模型按分数降序合并，Model 输出每条结果属于 ModelIDs 的下标。
 *        参数语义与 FindNccModel 相同，对所有模型统一生效。
 */
SBM_EXPORTS void FindNccModels(const cv::Mat& Image,
                               const std::vector<NccModelID>& ModelIDs,
                               double AngleStart,
                               double AngleExtent,
                               double MinScore,
                               int NumMatches,
                               double MaxOverlap,
                               const std::string& SubPixel,
                               int NumLevels,
                               double Greediness,
                               std::vector<double>* Row,
                               std::vector<double>* Column,
                               std::vector<double>* Angle,
                               std::vector<double>* Score,
                               std::vector<int>* Model);

/// 扩展查找参数：覆盖上游工具界面用到的全部开关（本接口不是 Halcon 的对应物）
struct NccMatchOptions
{
    /// 最多两段搜索区间，每段 [start, end]（度，逆时针为正）。
    /// range_count = 0 表示只搜 0 度；= 1 或 2 时用前 range_count 段。
    /// 单区间的调用方填 {-tol, +tol} 即可。
    double angle_range_deg[2][2] = { { -180.0, 180.0 }, { 0.0, 0.0 } };
    int range_count = 1;

    double min_score = 0.5;
    int num_matches = 1;
    double max_overlap = 0.5;

    int start_layer = -1;        ///< -1 = 模型顶层
    int stop_layer = 0;          ///< 最低搜索层（0 = 最细层）

    std::string sub_pixel = "none";
    bool use_simd = false;       ///< 精修层是否用 SSE2 卷积（粗搜恒用 OpenCV）
    bool bitwise_not_src = false;///< 对搜索图取 255-x
    bool collect_debug = false;  ///< 是否收集顶层候选供界面画图
};

/**
 * @brief 带扩展参数的查找（供测试界面与需要上游全部开关的调用方使用）
 *        FindNccModel 内部就是转调本函数，两者结果一致。
 * @param Matches       输出：匹配结果（含四角点）
 * @param TopLevelImage 可选输出：顶层搜索图（仅 collect_debug）
 * @param TopCandidates 可选输出：顶层候选点（仅 collect_debug）
 */
SBM_EXPORTS void FindNccModelEx(const cv::Mat& Image,
                                NccModelID ModelID,
                                const NccMatchOptions& Options,
                                std::vector<NccMatch>* Matches,
                                cv::Mat* TopLevelImage = NULL,
                                std::vector<NccCandidate>* TopCandidates = NULL);

/// 释放模型（句柄非法时静默返回，便于清理路径重复调用）
SBM_EXPORTS void ClearNccModel(NccModelID ModelID);

/// 释放全部模型
SBM_EXPORTS void ClearAllNccModels();

/// 把模型写入文件（对应 Halcon write_ncc_model；扩展名 .ncm，缺省自动补）
SBM_EXPORTS void WriteNccModel(NccModelID ModelID, const std::string& FileName);

/// 从文件读取模型（对应 Halcon read_ncc_model）
SBM_EXPORTS void ReadNccModel(const std::string& FileName, NccModelID* ModelID);

/// 取模型参数（对应 Halcon get_ncc_model_params 的部分能力）
SBM_EXPORTS void GetNccModelParams(NccModelID ModelID,
                                   int* NumLevels,
                                   double* AngleStart,
                                   double* AngleExtent,
                                   double* AngleStep,
                                   std::string* Metric);

/// 全局开关：精修层是否使用 SSE2 卷积（对应上游界面的 SIMD 复选框）
SBM_EXPORTS void SetNccModelSIMD(bool Enable);
SBM_EXPORTS bool GetNccModelSIMD();

/// 当前存活模型数量
SBM_EXPORTS int GetNccModelCount();

} // namespace match

#endif // MATCH_NCC_MODEL_H
