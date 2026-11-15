#include "select_shape.h"

#include "region_features.h"
#include "region_primitives.h"

#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>

namespace hv {
namespace {

constexpr double kInt64Limit = 9223372036854775808.0; // 2^63

bool isIntegerFeature(const std::string& name)
{
    return name == "area" || name == "row1" || name == "column1" ||
           name == "row2" || name == "column2";
}

int64_t intFeatureValue(const Region& region, const std::string& name)
{
    if (name == "area")
        return areaCenter(region).area;
    const BBox b = border(region);
    if (b.empty())
        return 0;
    if (name == "row1")
        return b.row1;
    if (name == "column1")
        return b.col1;
    if (name == "row2")
        return b.row2;
    return b.col2;
}

// HALCON 对整数特征的 min 用 ceil、max 用 floor（double->int 转换前），
// 使整数比较与实数区间等价；字符串 'min'/'max'（本接口的 ±inf）为
// INT64_MIN/INT64_MAX。
int64_t lowerBoundToInt(double v)
{
    if (std::isnan(v))
        throw std::invalid_argument("select_shape: NaN minimum");
    if (v <= -std::numeric_limits<double>::infinity())
        return std::numeric_limits<int64_t>::min();
    if (v >= std::numeric_limits<double>::infinity())
        return std::numeric_limits<int64_t>::max();
    const double c = std::ceil(v);
    if (c <= -kInt64Limit)
        return std::numeric_limits<int64_t>::min();
    if (c >= kInt64Limit)
        throw std::invalid_argument(
            "select_shape: minimum out of int64 range");
    return int64_t(c);
}

int64_t upperBoundToInt(double v)
{
    if (std::isnan(v))
        throw std::invalid_argument("select_shape: NaN maximum");
    if (v >= std::numeric_limits<double>::infinity())
        return std::numeric_limits<int64_t>::max();
    if (v <= -std::numeric_limits<double>::infinity())
        return std::numeric_limits<int64_t>::min();
    const double f = std::floor(v);
    if (f >= kInt64Limit)
        return std::numeric_limits<int64_t>::max();
    if (f <= -kInt64Limit)
        return std::numeric_limits<int64_t>::min();
    return int64_t(f);
}

// 与 HALCON 的 feature 评估一致：先检查 min > max（惰性），再按特征类型
// 比较。浮点比较写成 !(value < min || max < value)，NaN 因此通过。
bool featurePasses(const Region& region, RegionFeatureContext& ctx,
                   const std::string& canonical, double minValue,
                   double maxValue)
{
    if (minValue > maxValue)
        throw std::invalid_argument(
            "select_shape: min > max for feature '" + canonical + "'");

    if (isIntegerFeature(canonical))
    {
        const int64_t v = intFeatureValue(region, canonical);
        return v >= lowerBoundToInt(minValue) &&
               v <= upperBoundToInt(maxValue);
    }

    double value = ctx.get(canonical);
    // HALCON 对 euler_number / area_holes 先截断到 int（32 位）再转 double。
    if (canonical == "euler_number" || canonical == "area_holes")
        value = double(int32_t(int64_t(value)));
    return !(value < minValue || maxValue < value);
}

} // namespace

std::vector<Region> selectShape(const std::vector<Region>& regions,
                                const std::vector<SelectShapeRange>& ranges,
                                SelectShapeOp operation)
{
    if (ranges.empty())
        throw std::invalid_argument("select_shape: empty feature list");

    std::vector<std::string> canonical;
    canonical.reserve(ranges.size());
    for (const SelectShapeRange& r : ranges)
    {
        const std::string c = canonicalFeatureName(r.feature);
        if (c.empty())
            throw std::invalid_argument("select_shape: unknown feature '" +
                                        r.feature + "'");
        canonical.push_back(c);
    }

    std::vector<Region> out;
    out.reserve(regions.size());
    for (const Region& region : regions)
    {
        RegionFeatureContext ctx(region);
        bool selected = (operation == SelectShapeOp::And);
        for (size_t j = 0; j < ranges.size(); ++j)
        {
            const bool pass = featurePasses(region, ctx, canonical[j],
                                            ranges[j].minValue,
                                            ranges[j].maxValue);
            if (operation == SelectShapeOp::And)
            {
                if (!pass)
                {
                    selected = false;
                    break; // 短路：后续特征的 min>max 不再检查
                }
            }
            else
            {
                if (pass)
                {
                    selected = true;
                    break;
                }
            }
        }
        if (selected)
            out.push_back(region);
    }
    return out;
}

std::vector<Region> selectShape(const std::vector<Region>& regions,
                                const std::vector<std::string>& features,
                                const std::string& operation,
                                const std::vector<double>& minValues,
                                const std::vector<double>& maxValues)
{
    if (features.empty())
        throw std::invalid_argument("select_shape: empty feature list");
    if (minValues.size() != features.size())
        throw std::invalid_argument(
            "select_shape: Min must have the same length as Features");
    if (maxValues.size() != features.size())
        throw std::invalid_argument(
            "select_shape: Max must have the same length as Features");

    SelectShapeOp op;
    if (operation == "and")
        op = SelectShapeOp::And;
    else if (operation == "or")
        op = SelectShapeOp::Or;
    else
        throw std::invalid_argument("select_shape: Operation must be 'and' "
                                    "or 'or'");

    std::vector<SelectShapeRange> ranges(features.size());
    for (size_t i = 0; i < features.size(); ++i)
    {
        ranges[i].feature = features[i];
        ranges[i].minValue = minValues[i];
        ranges[i].maxValue = maxValues[i];
    }
    return selectShape(regions, ranges, op);
}

} // namespace hv
