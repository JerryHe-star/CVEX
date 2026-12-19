// HALCON region_features 的复刻。
//
// 名称集合严格按 HALCON 20.11（见 doc/halcon_region_features_shape_trans.md
// §2.3/§2.4）：64 个 canonical 名 + 4 个别名（line/line1/line2/radius）。
// 裸名 `m11`、`len1` 在 HALCON 里会报 3101，本实现同样抛
// std::invalid_argument。
#pragma once

#include "hv_types.h"
#include "region_primitives.h"

#include <string>
#include <vector>
#include <cstdint>

namespace hv {

/// 一次 regionFeatures 调用内的原语缓存（等价于 HALCON 把结果缓存在 RL
/// 里的语义）：ellipse/moments/topology/roundness/contlength/矩形/内切圆/
/// 凸包等每种只计算一次，多个特征共享。
///
/// context 绑定到 region（不复制），不得比 region 活得更久。
class RegionFeatureContext
{
public:
    explicit RegionFeatureContext(const Region& region) : region_(region) {}

    /// 计算一个特征；未知名称抛 std::invalid_argument。
    double get(const std::string& feature);

private:
    const AreaInfo& area();
    int components();
    const TopologyInfo& topo();
    const RoundnessInfo& round();
    double contLen();
    const EllipseParams& ellipse();
    const Moments2& moments2();
    const MomentInvariants& invariants();
    const Rect2Params& rect2();
    const cv::Rect& innerRect();
    const CircleParams& innerCircleParams();
    const CircleParams& outerCircleParams();
    const Region& hullRegion();
    double maxDiam();
    double circularity();
    double orientation();

    const Region& region_;
    bool areaDone_ = false;
    AreaInfo area_;
    bool compDone_ = false;
    int comp_ = 0;
    bool topoDone_ = false;
    TopologyInfo topo_;
    bool roundDone_ = false;
    RoundnessInfo round_;
    bool contLenDone_ = false;
    double contLen_ = 0.0;
    bool ellipseDone_ = false;
    EllipseParams ellipse_;
    bool moments2Done_ = false;
    Moments2 moments2_;
    bool invariantsDone_ = false;
    MomentInvariants invariants_;
    bool rect2Done_ = false;
    Rect2Params rect2_;
    bool innerRectDone_ = false;
    cv::Rect innerRect_;
    bool innerCircleDone_ = false;
    CircleParams innerCircle_;
    bool outerCircleDone_ = false;
    CircleParams outerCircle_;
    bool hullDone_ = false;
    Region hull_;
    bool maxDiamDone_ = false;
    double maxDiam_ = 0.0;
    bool circularityDone_ = false;
    double circularity_ = 0.0;
    bool orientationDone_ = false;
    double orientation_ = 0.0;
};

/// 计算单个特征（内部创建一个临时 context）；未知名称抛
/// std::invalid_argument。
double regionFeature(const Region& region, const std::string& feature);

/// 按请求顺序计算多个特征（允许重复）。
std::vector<double> regionFeatures(const Region& region,
                                   const std::vector<std::string>& features);

/// HALCON 接受的全部名称（canonical + 别名），供 UI/自检使用。
const std::vector<std::string>& regionFeatureNames();

/// 把名称（含别名）规范化为 64 个 canonical 名之一；未知名称返回空串。
/// 与 HALCON 的 3101 "unknown feature" 判定一致（裸名 m11 非法）。
std::string canonicalFeatureName(const std::string& name);

/// HALCON 独立区域特征算子（circularity/compactness/moments_region_* 等）
/// 的精确输出序列。返回顺序与 HALCON 算子输出参数顺序一致。
bool isRegionFeatureOperator(const std::string& op);
std::vector<double> regionFeatureOperator(const Region& region,
                                          const std::string& op);

/// HALCON runlength_distribution。
struct RunlengthDistributionResult
{
    std::vector<int> foreground;
    std::vector<int> background;
};
RunlengthDistributionResult runlengthDistribution(const Region& region);
/// HALCON runlength_features。
struct RunlengthFeaturesResult
{
    long long numRuns = 0;
    double kFactor = 0.0;
    double lFactor = 0.0;
    double meanLength = 0.0;
    long long bytes = 0;
};
RunlengthFeaturesResult runlengthFeatures(const Region& region);
/// HALCON diameter_region：边界点最大距离及端点。
struct DiameterRegionResult
{
    int row1 = 0;
    int column1 = 0;
    int row2 = 0;
    int column2 = 0;
    double diameter = 0.0;
};
DiameterRegionResult diameterRegion(const Region& region);

} // namespace hv
