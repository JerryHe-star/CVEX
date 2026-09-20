#ifndef SHAPE_BASED_MATCHING_SHAPE_MODEL_INTERNAL_H
#define SHAPE_BASED_MATCHING_SHAPE_MODEL_INTERNAL_H

// shape_model.cpp 与 shape_model_io.cpp 之间的内部约定，不属于公开 API。

#include "shape_model.h"
#include "line2Dup.h"

#include <memory>
#include <string>
#include <vector>

namespace shape_based_matching {
namespace detail {

/// 一个 Halcon 风格 shape model 的全部状态
struct Model
{
    ShapeModelID id = kInvalidModelID;
    std::string class_id = "shape_model";     ///< Detector 内部的 class 名，一个模型一个 class

    std::shared_ptr<line2Dup::Detector> detector;

    std::vector<int> T;                       ///< 每层线性内存的抽取步长（T[l] = 4 << l）
    int pyramid_levels = 0;
    float weak = 30.0f;                       ///< 查找时对搜索图做梯度量化的门限
    float strong = 60.0f;                     ///< 模板选特征的门限
    int num_features = 128;                   ///< 每层最大特征数（逐层减半）

    /// 按 template_id 索引：该模板相对**模板图像**的旋转量（度）
    std::vector<float> angles_deg;
    double angle_step_deg = 1.0;

    /// 训练时所用图像（若 AngleStart != 0 则是旋转后的画布）的尺寸，
    /// 模型参考点 = 该图像的中心
    int train_width = 0;
    int train_height = 0;
};

/// 非法句柄抛 std::invalid_argument
std::shared_ptr<Model> findModel(ShapeModelID id);

/// 分配一个从 1 开始递增的句柄并登记
ShapeModelID registerModel(const std::shared_ptr<Model>& model);

/// 释放句柄；句柄不存在返回 false（不抛异常，便于清理路径重复调用）
bool unregisterModel(ShapeModelID id);

/// 同一 key 只打印一次警告
void warnOnce(const std::string& key, const std::string& message);

// ---------------------------------------------------------------- 二进制编解码
// 序列化为字节流；文件写入与 SerializeShapeModel 共用同一份实现
void writeModelBytes(const Model& model, std::string& out);

/// 解析字节流；失败时抛 std::runtime_error
std::shared_ptr<Model> readModelBytes(const char* data, size_t size);

// ---------------------------------------------------------------- 查找实现

/// 一条查找结果（FindShapeModel / FindShapeModels 共用）
struct FoundInstance
{
    double col = 0;         ///< 原图列坐标（模型参考点）
    double row = 0;
    double angle_deg = 0;   ///< 已归一到 (-180, 180]
    double score = 0;       ///< 0~1
    size_t model_index = 0; ///< 对应传入 models 的下标
    size_t template_id = 0;
};

/**
 * 查找实现：在 image 中查找 models 里的所有模型，跨模型统一做重叠抑制。
 * 各模型按金字塔层数分组，同组共用一份响应图与 canvas。
 * 参数归一化（MinScore、SubPixel、Greediness 的告警）也在这里做。
 */
void findImpl(const cv::Mat& image,
              const std::vector<std::shared_ptr<Model>>& models,
              double angle_start_rad, double angle_extent_rad,
              double min_score_raw, int num_matches, double max_overlap,
              const std::string& sub_pixel, int num_levels, double greediness,
              std::vector<FoundInstance>& out);

// ---------------------------------------------------------------- 亚像素精修
struct IcpRefineResult
{
    bool ok = false;
    double dangle_rad = 0;   ///< 角度增量
    double pivot_x = 0;      ///< 精修后参考点（canvas 坐标系）
    double pivot_y = 0;
    double fitness = 0;      ///< 内点比例
    double rmse = 0;         ///< 内点均方误差（像素）
};

/**
 * 把 cuda_icp 的 CPU ICP 包起来，避免它的全局类型（Vec2f / Mat3x3f 等）
 * 泄漏到本文件的使用者；scene 的构建（全图 facet 亚像素边缘，较慢）
 * 只在构造时做一次，随后可以对多个候选反复 refine。
 */
class IcpScene
{
public:
    explicit IcpScene(const cv::Mat& canvas);
    ~IcpScene();
    IcpScene(const IcpScene&) = delete;
    IcpScene& operator=(const IcpScene&) = delete;

    /// modelPoints/pivot 均为 canvas 坐标系下的初始（整像素）位姿
    IcpRefineResult refine(const std::vector<cv::Point2f>& modelPoints,
                           double pivot_x, double pivot_y) const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace detail
} // namespace shape_based_matching

#endif // SHAPE_BASED_MATCHING_SHAPE_MODEL_INTERNAL_H
