// HALCON 20.11 2D Metrology（metrology model）复刻。
//
// 覆盖的算子：
//   create_metrology_model / set_metrology_model_image_size /
//   add_metrology_object_{circle,ellipse,line,rectangle2}_measure /
//   add_metrology_object_generic / apply_metrology_model /
//   get_metrology_object_result / get_metrology_object_result_contour
//
// 语义（与 HALCON 文档一致的部分）：
//   · 每个 metrology object 由初始几何参数 + 测量区域（measure regions）组成；
//     add_* 只做配置，apply_metrology_model 才在图像上提取 1D 边缘并拟合；
//   · 测量区域是沿对象边界布置的旋转矩形，中心在边界上，
//     MeasureLength1 是垂直边界的半宽（即边缘搜索范围），
//     MeasureLength2 是沿边界的半宽；
//   · 每个测量区域生成一条灰度剖面（沿主轴的整数距离采样 + 垂直方向切片平均），
//     用 σ 的高斯一阶导数卷积，取 |响应| >= threshold 的局部极值并做抛物线
//     亚像素插值；
//   · 拟合使用 RANSAC（最小样本 + 距离阈值 + score）与最终最小二乘；
//     对干净图像，最终结果与 HALCON 的差异在 0.1 px 量级（见 doc/METROLOGY.md）。
//
// 坐标/角度约定与 HALCON 一致：row 向下、column 向右；角度 phi 从 column 轴
// 起算，方向 (cos(phi), -sin(phi))（即 HALCON 的数学正方向，屏幕上逆时针）。
#pragma once

#include "hv_types.h"

#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace hv {

enum class MetrologyShape
{
    Circle,
    Ellipse,
    Line,
    Rectangle2
};

enum class MetrologyTransition
{
    All,
    Positive,
    Negative,
    Uniform
};

enum class MetrologySelect
{
    All,
    First,
    Last
};

enum class MetrologyInterpolation
{
    NearestNeighbor,
    Bilinear,
    Bicubic
};

/// 测量区域的矩形参数（HALCON gen_measure_rectangle2 语义）。
struct MetrologyMeasureRegion
{
    double row = 0.0;
    double column = 0.0;
    double phi = 0.0;
    double length1 = 0.0; // 半宽，沿主轴（垂直边界）
    double length2 = 0.0; // 半宽，沿切线
};

/// 1D 剖面提取到的一个边缘点。
struct MetrologyEdge
{
    double row = 0.0;
    double column = 0.0;
    double amplitude = 0.0; // 带符号的一阶导数幅值
};

/// 拟合结果（参数顺序与 HALCON get_metrology_object_result 的 all_param 一致）。
struct MetrologyResult
{
    bool valid = false;
    double score = 0.0;

    // circle: {row, column, radius}
    // ellipse: {row, column, phi, radius1, radius2}
    // line: {row_begin, column_begin, row_end, column_end}
    // rectangle2: {row, column, phi, length1, length2}
    std::array<double, 5> params{};
    int paramCount = 0;

    std::vector<MetrologyEdge> usedEdges;
};

/// metrology object 的通用参数（对应 set_metrology_object_param 的名称）。
struct MetrologyObjectParams
{
    // 测量区域
    double measureLength1 = 20.0;
    double measureLength2 = 5.0;
    double measureSigma = 1.0;
    double measureThreshold = 30.0;
    double measureDistance = 10.0;
    int numMeasures = 0; // 0 = 由 measureDistance 推导

    // 边缘选择
    MetrologyTransition transition = MetrologyTransition::All;
    MetrologySelect select = MetrologySelect::All;
    MetrologyInterpolation interpolation = MetrologyInterpolation::Bilinear;

    // 拟合
    double minScore = 0.7;
    int numInstances = 1;
    double distanceThreshold = 3.5;
    int maxNumIterations = -1;
    unsigned randSeed = 42;
    bool instancesOutsideMeasureRegions = false;
    bool angleDirectionPositive = true;

    // 圆弧（circle/ellipse 专用）
    double startPhi = 0.0;
    double endPhi = 6.283185307179586;
    bool pointOrderPositive = true;
    bool hasStartPhi = false;
    bool hasEndPhi = false;
};

class MetrologyObject
{
public:
    MetrologyShape shape() const noexcept { return shape_; }
    const std::vector<double>& shapeParams() const noexcept { return shapeParams_; }
    const MetrologyObjectParams& params() const noexcept { return params_; }
    MetrologyObjectParams& params() noexcept { return params_; }

    const std::vector<MetrologyMeasureRegion>& measureRegions() const noexcept
    {
        return regions_;
    }
    const std::vector<MetrologyResult>& results() const noexcept { return results_; }

    /// 已生成的测量区域数量（未生成时按 numMeasures/measureDistance 估算）。
    int measureRegionCount() const;

    /// 按图像尺寸重新生成测量区域（apply 时图像尺寸变化会调用）。
    void generateMeasureRegions(int imageWidth, int imageHeight);

    /// 在图像上执行测量并拟合；结果写入 results()。
    void apply(const Image& image);

    /// 结果参数按 HALCON 顺序输出。
    std::vector<double> resultParams(int instance) const;

    /// 结果轮廓采样（resolution = 相邻点欧氏距离）。
    std::vector<XldCont> resultContours(int instance, double resolution) const;

    /// 初始模型轮廓（add 后、apply 前可用）。
    std::vector<XldCont> modelContours(double resolution) const;

private:
    MetrologyShape shape_ = MetrologyShape::Circle;
    std::vector<double> shapeParams_;
    MetrologyObjectParams params_;
    std::vector<MetrologyMeasureRegion> regions_;
    std::vector<MetrologyResult> results_;
    int imageWidth_ = 0;
    int imageHeight_ = 0;

    friend class MetrologyModel;

    void validate() const;
    std::vector<MetrologyEdge> measureEdges(const Image& image) const;
    bool fitOneInstance(const std::vector<MetrologyEdge>& pool,
                        const std::vector<double>& initial, int minPoints,
                        int maxRegions, MetrologyResult& result,
                        std::vector<size_t>& used) const;
    void fit(const std::vector<MetrologyEdge>& edges);
};

class MetrologyModel
{
public:
    MetrologyModel() = default;

    void setImageSize(int width, int height);
    int imageWidth() const noexcept { return width_; }
    int imageHeight() const noexcept { return height_; }

    /// 添加对象；返回对象索引。shapeParams 的语义：
    ///   Circle: {row, column, radius}
    ///   Ellipse: {row, column, phi, radius1, radius2}
    ///   Line: {row_begin, column_begin, row_end, column_end}
    ///   Rectangle2: {row, column, phi, length1, length2}
    int addObject(MetrologyShape shape, const std::vector<double>& shapeParams,
                  double measureLength1, double measureLength2,
                  double measureSigma, double measureThreshold,
                  const MetrologyObjectParams& generic = MetrologyObjectParams());

    int objectCount() const noexcept { return int(objects_.size()); }
    const MetrologyObject& object(int index) const;
    MetrologyObject& object(int index);

    /// 对整幅图像执行所有对象的测量与拟合。
    void apply(const Image& image);

    void clear() noexcept;

private:
    int width_ = 640;
    int height_ = 480;
    std::vector<MetrologyObject> objects_;
};

/// 解析 shape 字符串（circle/ellipse/line/rectangle2，大小写不敏感）。
MetrologyShape parseMetrologyShape(const std::string& name);

/// 形状名（HALCON 小写）。
const char* metrologyShapeName(MetrologyShape shape) noexcept;

/// 结果参数名（与 HALCON all_param 顺序一致）。
std::vector<std::string> metrologyResultNames(MetrologyShape shape);

/// 全局 handle 表，供 ops 注册表/GUI 使用（HALCON handle 语义）。
class MetrologyModelStore
{
public:
    static MetrologyModelStore& instance();

    int create(); // 返回新 handle（从 1 开始）
    MetrologyModel* get(int handle);
    const MetrologyModel* get(int handle) const;
    bool remove(int handle);

    int current() const noexcept { return current_; }
    void setCurrent(int handle) noexcept { current_ = handle; }
    MetrologyModel* currentModel();

    void clear();

private:
    MetrologyModelStore() = default;
    std::vector<std::unique_ptr<MetrologyModel>> models_;
    std::vector<int> handles_;
    int current_ = 0;
    int nextHandle_ = 1;
};

// ---------------------------------------------------------------- 1D Measuring
//
// HALCON 1D 测量算子复刻：
//   gen_measure_rectangle2 / measure_pos / measure_pairs / close_measure
// 测量对象只保存 ROI、图像尺寸与插值方式；剖面/亚像素边缘与 metrology 共用
// 同一套代码（包括把 ROI 中心取整到像素网格的行为）。
//
// 与 HALCON 的 tuple 语义一致：measure_pos 的 Distance 比边缘少一个
// （Distance[i] = Edge[i+1] - Edge[i]），measure_pairs 的 InterDistance
// 比对数少一个（InterDistance[i] = First[i+1] - Second[i]）。

/// 模糊集合（HALCON set_fuzzy_measure 的 function_1d）：分段线性，
/// x 升序、y ∈ [0,1]，区间外按端点值常量延伸。
struct FuzzySet
{
    std::string type;
    std::vector<double> x;
    std::vector<double> y;
    double pairSize = 0.0; // > 0：归一化 pair 函数（x 除以 pairSize）
};

/// 采样计划条目：4 邻域线性索引 + 4 个双线性权重（255 定点，和 = 65025）。
struct MeasurePlanEntry
{
    int32_t idx = 0;
    uint16_t w00 = 0, w01 = 0, w10 = 0, w11 = 0;
};

/// measure 对象的预计算采样表：只在 Byte 图、双线性、且所有采样点都在
/// 图像内部时生成；用于任意角度 ROI 的第二次及以后的 measure 调用。
struct MeasureSamplingPlan
{
    int width = 0;
    int height = 0;
    int half1 = 0;
    int half2 = 0;
    bool valid = false;
    std::vector<MeasurePlanEntry> entries;
};

struct MeasureObject
{
    double row = 0.0;
    double column = 0.0;
    double phi = 0.0;
    double length1 = 0.0; // 沿 Phi 的半长（剖面方向）
    double length2 = 0.0; // 垂直 Phi 的半宽（切片平均方向）
    int width = 0;
    int height = 0;
    MetrologyInterpolation interpolation = MetrologyInterpolation::Bilinear;

    /// set_fuzzy_measure / set_fuzzy_measure_norm_pair 定义的分段线性函数。
    std::vector<FuzzySet> fuzzySets;

    // 采样表缓存（懒构建：同一 handle 的第 2 次 measure 才开始建）。
    std::shared_ptr<MeasureSamplingPlan> plan;
    bool planTried = false;
    int measureCount = 0;
};

struct MeasurePosResult
{
    std::vector<MetrologyEdge> edges;
    std::vector<double> distance; // size = edges.size()-1
};

struct MeasurePairsResult
{
    std::vector<MetrologyEdge> first;
    std::vector<MetrologyEdge> second;
    std::vector<double> intraDistance; // size = first.size()
    std::vector<double> interDistance; // size = first.size()-1
};

/// 全局 measure handle 表（HALCON handle 语义；0 = 当前对象）。
class MeasureStore
{
public:
    static MeasureStore& instance();

    int create(const MeasureObject& object); // 返回新 handle（从 1 开始）
    const MeasureObject* get(int handle) const;
    MeasureObject* get(int handle);
    bool remove(int handle);

    int current() const noexcept { return current_; }
    void setCurrent(int handle) noexcept { current_ = handle; }

    void clear();

private:
    MeasureStore() = default;
    std::vector<MeasureObject> objects_;
    std::vector<int> handles_;
    int current_ = 0;
    int nextHandle_ = 1;
};

/// gen_measure_rectangle2：创建测量对象；row/column 内部按 HALCON 取整。
int genMeasureRectangle2(double row, double column, double phi, double length1,
                         double length2, int width, int height,
                         MetrologyInterpolation interpolation);

/// measure_pos；select = first/last 时只保留一个边缘（Distance 为空）。
MeasurePosResult measurePos(const Image& image, int handle, double sigma,
                            double threshold, MetrologyTransition transition,
                            MetrologySelect select);

/// measure_pairs；transition = all/positive/negative（可带 _strongest）。
MeasurePairsResult measurePairs(const Image& image, int handle, double sigma,
                                double threshold, const std::string& transition,
                                MetrologySelect select);

/// close_measure：删除测量对象；返回是否删除成功。
bool closeMeasure(int handle);

// ---------------------------------------------------------------- fuzzy measuring
//
// HALCON fuzzy_measure_pos / fuzzy_measure_pairs / fuzzy_measure_pairing：
// 在 measure_* 的基础上用模糊函数评价边缘/边缘对，按 FuzzyThresh 过滤。
// 评分 = 所有已定义集合权重的几何平均；contrast/position 用于边缘时，对
// pair 取两边缘权重的几何平均；size/gray/position_pair* 只用于 pair。

struct FuzzyMeasurePosResult
{
    std::vector<MetrologyEdge> edges;
    std::vector<double> fuzzyScore;
    std::vector<double> distance; // size = edges.size()-1
};

struct FuzzyMeasurePairsResult
{
    std::vector<MetrologyEdge> first;
    std::vector<MetrologyEdge> second;
    std::vector<double> centerRow;
    std::vector<double> centerColumn;
    std::vector<double> fuzzyScore;
    std::vector<double> intraDistance; // size = first.size()
    std::vector<double> interDistance; // size = first.size()-1
};

struct FuzzyMeasurePairingResult
{
    std::vector<MetrologyEdge> first;
    std::vector<MetrologyEdge> second;
    std::vector<double> centerRow;
    std::vector<double> centerColumn;
    std::vector<double> fuzzyScore;
    std::vector<double> intraDistance; // size = first.size()
};

/// set_fuzzy_measure：type 见 HALCON（contrast/gray/position/…/size）。
void setFuzzyMeasure(int handle, const std::string& type,
                     const std::vector<double>& x,
                     const std::vector<double>& y);

/// set_fuzzy_measure_norm_pair：x 相对 pairSize 归一化。
void setFuzzyMeasureNormPair(int handle, double pairSize,
                             const std::string& type,
                             const std::vector<double>& x,
                             const std::vector<double>& y);

/// reset_fuzzy_measure：删除指定集合；返回是否删除成功。
bool resetFuzzyMeasure(int handle, const std::string& type);

FuzzyMeasurePosResult fuzzyMeasurePos(const Image& image, int handle,
                                      double sigma, double ampThresh,
                                      double fuzzyThresh,
                                      MetrologyTransition transition);

FuzzyMeasurePairsResult fuzzyMeasurePairs(const Image& image, int handle,
                                          double sigma, double ampThresh,
                                          double fuzzyThresh,
                                          const std::string& transition);

FuzzyMeasurePairingResult fuzzyMeasurePairing(
    const Image& image, int handle, double sigma, double ampThresh,
    double fuzzyThresh, const std::string& transition,
    const std::string& pairing, int numPairs);

} // namespace hv
