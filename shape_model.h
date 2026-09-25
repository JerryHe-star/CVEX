#ifndef SHAPE_BASED_MATCHING_SHAPE_MODEL_H
#define SHAPE_BASED_MATCHING_SHAPE_MODEL_H

// Halcon 风格的 shape model 算子接口，实现在 line2Dup（Linemod）之上。
//
// 与 Halcon 的差异（重要，务必先读）：
//   1. 不使用 HObject / HTuple：图像是 cv::Mat（CV_8UC1 或 CV_8UC3），字符串是 std::string，
//      数值是 double，模型句柄是 int；结果通过 std::vector<double> 输出。
//   2. 角度单位与 Halcon 一致，都是**弧度**：
//        - CreateShapeModel 的 AngleStart / AngleExtent / AngleStep 是弧度；
//        - FindShapeModel 的 AngleStart / AngleExtent 是弧度；
//        - FindShapeModel 输出的 Angle 也是弧度（逆时针为正，相对模板图像的旋转量）。
//      用 deg2rad() / rad2deg() 换算。
//   3. 模型参考点（Row/Column 的含义）是**模板图像的中心**。Halcon 用的是模型区域
//      (domain) 的中心，两者在模板不带多余留白时一致；若模板 ROI 偏心，请自行补偿。
//   4. Contrast / MinContrast 的量纲与 Halcon 不同：本库比较的是平方后的 Sobel 幅值
//      dx^2+dy^2，而不是 0~255 灰度域的边缘幅值。传入值会乘 kSobelGain（见 .cpp）后
//      作为 strong/weak 阈值，传 0 表示用本库默认值（strong=60 / weak=30）。
//   5. 本库的梯度量化丢掉了极性（周期 180 度），因此原生等价于
//      Metric = "ignore_local_polarity"。传 "use_polarity" 会打印一次警告并按
//      ignore_local_polarity 处理（即匹配更宽松，不会漏检，但可能多出假匹配）。
//   6. 精度：不做亚像素时，位置落在 T=4 的图像网格上（约 ±2px），角度被量化到
//      AngleStep 网格（约 ±AngleStep/2）。SubPixel = "least_squares" 或
//      "interpolation" 时会对候选做一次 2D 刚体 ICP 精修，位置与角度可达亚像素，
//      但**不支持 scale**（本接口只覆盖 shape model，不含 scaled shape model）。

#include <opencv2/core.hpp>
#include <string>
#include <vector>

#include "match_math.h"   // deg2rad / rad2deg

// 静态库时为空的导出宏；接入动态库（例如 CVPro）时把 SBM_EXPORTS 定义为 CVEx_EXPORTS
#ifndef SBM_EXPORTS
#define SBM_EXPORTS
#endif

namespace match {

/// 模型句柄。0 与负数永远非法，创建失败时为 -1。
using ShapeModelID = int;

static const ShapeModelID kInvalidModelID = -1;

/// Contrast / MinContrast / AngleStep 传该值表示 "auto"
static const double kAuto = 0.0;

/// 角度换算（与 NCC 侧共用同一份实现，见 match_math.h）

/**
 * @brief 创建形状模板（对应 Halcon create_shape_model）
 *
 * @param Template      模板图像（CV_8UC1 或 CV_8UC3，其它类型会被转换）
 * @param NumLevels     金字塔层数；0 = 自动（按模板尺寸选 1~5 层，通常为 2 层）
 * @param AngleStart    起始角度（弧度）
 * @param AngleExtent   角度范围（弧度）；0 表示只训练 AngleStart 这一个角度，
 *                      绝对值 >= 2π 表示全周（不会重复训练首尾角度）
 * @param AngleStep     角度步长（弧度）；传 kAuto(0) 表示自动
 *                      （按最外边缘点旋转位移约 1px 选取，0.25°~5° 之间）
 * @param Optimization  点数抽稀档位："auto" / "none" / "point_reduction_low" /
 *                      "point_reduction_medium" / "point_reduction_high"
 *                      （映射到每层特征数 128 / 256 / 128 / 64 / 32）
 * @param Metric        "use_polarity" / "ignore_global_polarity" / "ignore_local_polarity"；
 *                      本库只支持极性无关的匹配，见文件头第 5 条
 * @param Contrast      模板对比度阈值（'auto' 传 kAuto），映射到 strong_threshold
 * @param MinContrast   查找时的最小对比度（'auto' 传 kAuto），映射到 weak_threshold
 * @param ModelID       输出：新模型的句柄
 * @param TemplateMask  可选 ROI：非空且为 CV_8UC1 时，只在掩码内提取特征。
 *                      模板带留白时**强烈建议传**，否则留白与背景之间的人工边缘会成为特征
 *
 * @throws std::invalid_argument 参数非法（图像为空、句柄指针为空、掩码尺寸不符等）
 * @throws std::runtime_error    模板特征太少，训练失败
 */
SBM_EXPORTS void CreateShapeModel(const cv::Mat& Template,
                                  int NumLevels,
                                  double AngleStart,
                                  double AngleExtent,
                                  double AngleStep,
                                  const std::string& Optimization,
                                  const std::string& Metric,
                                  double Contrast,
                                  double MinContrast,
                                  ShapeModelID* ModelID,
                                  const cv::Mat& TemplateMask = cv::Mat());

/**
 * @brief 在图像中查找模板（对应 Halcon find_shape_model）
 *
 * @param Image       待查找图像（CV_8UC1 或 CV_8UC3）
 * @param ModelID     模型句柄
 * @param AngleStart  起始角度（弧度）
 * @param AngleExtent 角度范围（弧度），语义同 Halcon
 * @param MinScore    最小分数，取值 0~1（传 >1 的值会按 0~100 处理并打印一次警告）
 * @param NumMatches  最多返回多少个匹配；0 = 全部
 * @param MaxOverlap  允许的最大重叠率 0~1；>=1 表示不做重叠抑制。
 *                    重叠率 = 两旋转框交集面积 / 较小框面积
 * @param SubPixel    "none" / "least_squares" / "interpolation" / "max_deformation N"；
 *                    后两者的变形量不支持，"least_squares"/"interpolation" 会做 ICP 精修，
 *                    "max_deformation N" 会警告后按 least_squares 处理
 * @param NumLevels   查找时使用的金字塔层数；0 = 用模型的全部层
 * @param Greediness  贪心度 0~1，本库无提前终止机制，**忽略**（非默认值时打印一次警告）
 * @param Row         输出：行坐标（图像坐标，y）
 * @param Column      输出：列坐标（图像坐标，x）
 * @param Angle       输出：角度（弧度）
 * @param Score       输出：分数 0~1
 *
 * 找不到匹配不算错误：四个输出数组都是空的。
 *
 * @throws std::invalid_argument 句柄非法、图像为空、输出指针为空
 */
SBM_EXPORTS void FindShapeModel(const cv::Mat& Image,
                                ShapeModelID ModelID,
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
 * @brief 一次在图像中查找多个模型（对应 Halcon find_shape_models）
 *
 * 与连续调用多次 FindShapeModel 的区别（两点都是 Halcon 的语义）：
 *   1. **重叠抑制跨模型生效**：两个不同模型不会在同一位置各报一个结果，
 *      所以可以直接用来回答"这里是 A 还是 B"；
 *   2. **响应图只构建一次**：金层数（金字塔层数）相同的模型共用一份预处理结果，
 *      而建响应图通常比模板匹配本身贵一个数量级。
 *      层数不同的模型会自动分成多组，各组各建一份。
 *
 * @param ModelIDs  模型句柄数组
 * @param Row Column Angle Score 输出：四条平行数组，一条结果一个元素
 * @param Model     输出：每条结果属于 ModelIDs 的下标（Halcon 的 Model / ModelIndex）
 *
 * 参数含义与 FindShapeModel 完全一致，都是对所有模型统一生效（Halcon 里这些参数
 * 可以传成"每模型一个值"的 tuple，本接口暂不支持，需要时请分开调用）。
 * NumMatches 的语义与 Halcon 的"单值"形式一致：跨模型取前 N 名；
 * 想要"每个模型各 N 个"请分别调用。
 *
 * @throws std::invalid_argument 句柄非法、句柄数组为空、输出指针为空
 */
SBM_EXPORTS void FindShapeModels(const cv::Mat& Image,
                                 const std::vector<ShapeModelID>& ModelIDs,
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

/**
 * @brief 取模型的特征点（对应 Halcon get_shape_model_contours）
 *
 * Halcon 返回的是模型区域边界的 XLD 轮廓；本库的模型是**特征点集**（梯度方向上的
 * 边缘点），没有存区域边界，所以返回的是这些特征点本身。用法与 Halcon 一致：
 * 坐标相对**模型原点**（模板图像中心），因此可以直接套
 * `vector_angle_to_rigid(0, 0, 0, Row, Column, Angle)` 那套变换把轮廓叠到实例上。
 *
 * @param ModelID   模型句柄
 * @param Level     金字塔层，1 = 全分辨率（Halcon 的编号方式），最大为模型的 NumLevels
 * @param Contours  输出：特征点，坐标单位是第 Level 层的像素
 *
 * @throws std::invalid_argument 句柄非法、Level 超出范围、输出指针为空
 */
SBM_EXPORTS void GetShapeModelContours(ShapeModelID ModelID, int Level,
                                       std::vector<cv::Point2f>* Contours);

/**
 * @brief 释放模型（对应 Halcon clear_shape_model）。
 *        传入非法句柄不会抛异常，只是什么都不做（便于清理路径重复调用）。
 */
/**
 * @brief 查询模型参数（对应 Halcon get_shape_model_params 的一部分）
 *
 * 各输出指针可以为 NULL，表示不关心那一项。
 * 注意 AngleStart/AngleExtent 返回的是**模型里实际烘焙的角度范围**
 * （角度表的最小/最大值，单位弧度）——由于第 0 个模板固定是"未旋转"的基础模板，
 * 当创建时 AngleStart 不为 0 时，这个范围会比请求的范围多包含 0 度。
 * Metric 没有输出参数：本库的梯度量化是极性无关的，实际行为等价于
 * ignore_local_polarity（传 use_polarity 时创建阶段会打印一次警告）。
 *
 * @throws std::invalid_argument 句柄非法
 */
SBM_EXPORTS void GetShapeModelParams(ShapeModelID ModelID,
                                     int* NumLevels,
                                     double* AngleStart,
                                     double* AngleExtent,
                                     double* AngleStep,
                                     int* NumFeatures,
                                     int* TrainWidth,
                                     int* TrainHeight);

SBM_EXPORTS void ClearShapeModel(ShapeModelID ModelID);

/**
 * @brief 把模型写入二进制文件（对应 Halcon write_shape_model）。
 *        文件是自包含的：角度表、每层特征点（含梯度方向 theta）、训练参数都在里面，
 *        不需要额外的 YAML/info 文件。
 * @throws std::invalid_argument 句柄非法 / 文件名为空
 * @throws std::runtime_error    文件无法写入
 */
SBM_EXPORTS void WriteShapeModel(ShapeModelID ModelID, const std::string& FileName);

/**
 * @brief 从二进制文件读取模型（对应 Halcon read_shape_model）
 * @throws std::invalid_argument 输出指针为空
 * @throws std::runtime_error    文件不存在 / 格式不符 / 版本不支持 / 校验失败
 */
SBM_EXPORTS void ReadShapeModel(const std::string& FileName, ShapeModelID* ModelID);

/**
 * @brief 把模型序列化到内存（对应 Halcon serialize_shape_model）。
 *        字节流与 WriteShapeModel 写出的文件内容完全一致（同样的 header + CRC）。
 * @throws std::invalid_argument 句柄非法 / 输出指针为空
 */
SBM_EXPORTS void SerializeShapeModel(ShapeModelID ModelID, std::string* SerializedItem);

/**
 * @brief 从内存字节流恢复模型（对应 Halcon deserialize_shape_model）。
 *        注意 Halcon 的 SerializedItemHandle 需要 ClearSerializedItem 释放，
 *        这里用 std::string 承载，无需释放。
 * @throws std::invalid_argument 输出指针为空
 * @throws std::runtime_error    字节流损坏 / 版本不支持 / 校验失败
 */
SBM_EXPORTS void DeserializeShapeModel(const std::string& SerializedItem, ShapeModelID* ModelID);

} // namespace match

#endif // SHAPE_BASED_MATCHING_SHAPE_MODEL_H
