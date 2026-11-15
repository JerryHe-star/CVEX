#include "select_shape_proto.h"

#include "region_bridge.h"
#include "region_primitives.h"

#include <cmath>
#include <cstdint>
#include <stdexcept>

namespace hv {
namespace {

const char* kFeatureNames[] = {"covers",          "distance_center",
                               "distance_contour", "distance_dilate",
                               "fits",            "overlaps_abs",
                               "overlaps_rel"};

// Pattern 整体平移到 (0,0)，避免结构元坐标过大；开运算的结果只用到
// 面积/非空，平移不改变这些量。
match::regionMorph::Region toStructuringElement(const Region& pattern)
{
    match::regionMorph::Region se;
    if (pattern.empty())
        return se;
    const BBox b = pattern.bbox();
    if (b.empty())
        return se;
    se.runs.reserve(pattern.runCount());
    for (const Run& r : pattern.runs())
        se.runs.push_back(
            cv::Point3i(int(r.row - b.row1), int(r.cb - b.col1),
                        int(r.ce - b.col1)));
    return se;
}

double areaOf(const Region& r)
{
    int64_t a = 0;
    for (const Run& run : r.runs())
        a += run.length();
    return double(a);
}

// HRLRegionFits：opening(region, pattern) 面积 / region 面积 * 100。
double coversPercent(const Region& region,
                     const match::regionMorph::Region& se)
{
    if (region.empty() || se.runs.empty())
        return 0.0;
    const double ar = areaOf(region);
    if (ar <= 0.0)
        return 0.0;
    const Region opened = fromRegionMorph(
        match::regionMorph::OpeningSE(toRegionMorph(region), se));
    return areaOf(opened) * 100.0 / ar;
}

// HRLRegionFitsB：erosion(region, pattern) 非空。
bool fitsRegion(const Region& region, const match::regionMorph::Region& se)
{
    if (region.empty() || se.runs.empty())
        return false;
    const Region eroded = fromRegionMorph(
        match::regionMorph::ErosionSE(toRegionMorph(region), se));
    return !eroded.empty();
}

double distanceCenter(const Region& region, const Region& pattern)
{
    const AreaInfo ar = areaCenter(region);
    const AreaInfo ap = areaCenter(pattern);
    const double dr = ar.row - ap.row;
    const double dc = ar.col - ap.col;
    return std::sqrt(dr * dr + dc * dc);
}

bool passRange(double value, double minValue, double maxValue)
{
    // HALCON：comisd value,min / jb 失败；comisd max,value / jb 失败。
    // 因此闭区间，NaN（无序）不通过。
    return value >= minValue && value <= maxValue;
}

double computeValue(const Region& region, const Region& patternUnion,
                    const match::regionMorph::Region& se,
                    SelectShapeProtoFeature feature)
{
    switch (feature)
    {
    case SelectShapeProtoFeature::Covers:
        return coversPercent(region, se);
    case SelectShapeProtoFeature::Fits:
        return fitsRegion(region, se) ? 1.0 : 0.0;
    case SelectShapeProtoFeature::OverlapsAbs:
        return double(intersectionArea(region, patternUnion));
    case SelectShapeProtoFeature::OverlapsRel:
    {
        const double ar = areaOf(region);
        return ar > 0.0
                   ? double(intersectionArea(region, patternUnion)) * 100.0 / ar
                   : 0.0;
    }
    case SelectShapeProtoFeature::DistanceCenter:
        if (region.empty() || patternUnion.empty())
            throw std::invalid_argument(
                "select_shape_proto: distance_center requires non-empty "
                "regions");
        return distanceCenter(region, patternUnion);
    case SelectShapeProtoFeature::DistanceContour:
        if (region.empty() || patternUnion.empty())
            throw std::invalid_argument(
                "select_shape_proto: distance_contour requires non-empty "
                "regions");
        return distanceContour(patternUnion, region);
    case SelectShapeProtoFeature::DistanceDilate:
        if (region.empty() || patternUnion.empty())
            throw std::invalid_argument(
                "select_shape_proto: distance_dilate requires non-empty "
                "regions");
        return double(distanceDilate(patternUnion, region));
    }
    return 0.0;
}

} // namespace

const char* selectShapeProtoFeatureName(SelectShapeProtoFeature f) noexcept
{
    return kFeatureNames[int(f)];
}

bool parseSelectShapeProtoFeature(const std::string& name,
                                  SelectShapeProtoFeature& out) noexcept
{
    for (int i = 0; i < 7; ++i)
        if (name == kFeatureNames[i])
        {
            out = SelectShapeProtoFeature(i);
            return true;
        }
    return false;
}

std::vector<Region> selectShapeProto(const std::vector<Region>& regions,
                                     const std::vector<Region>& pattern,
                                     SelectShapeProtoFeature feature,
                                     double minValue, double maxValue)
{
    const Region patternUnion = unionRegions(pattern);
    const match::regionMorph::Region se = toStructuringElement(patternUnion);

    // distance_contour 的 pattern 轮廓点集在一次调用内复用。
    std::vector<cv::Point2i> patternContour;
    if (feature == SelectShapeProtoFeature::DistanceContour &&
        !patternUnion.empty())
        patternContour = outerContourPixels(patternUnion);

    std::vector<Region> out;
    out.reserve(regions.size());
    for (const Region& region : regions)
    {
        double value;
        if (feature == SelectShapeProtoFeature::DistanceContour)
        {
            if (region.empty() || patternUnion.empty())
                throw std::invalid_argument(
                    "select_shape_proto: distance_contour requires non-empty "
                    "regions");
            value = contourDistance(patternContour, outerContourPixels(region));
        }
        else
            value = computeValue(region, patternUnion, se, feature);
        const bool pass =
            (feature == SelectShapeProtoFeature::Fits)
                ? (value != 0.0) // Min/Max 被忽略
                : passRange(value, minValue, maxValue);
        if (pass)
            out.push_back(region);
    }
    return out;
}

double selectShapeProtoValue(const Region& region,
                             const std::vector<Region>& pattern,
                             SelectShapeProtoFeature feature)
{
    const Region patternUnion = unionRegions(pattern);
    const match::regionMorph::Region se = toStructuringElement(patternUnion);
    return computeValue(region, patternUnion, se, feature);
}

std::vector<Region> selectShapeProto(const std::vector<Region>& regions,
                                     const std::vector<Region>& pattern,
                                     const std::string& feature,
                                     double minValue, double maxValue)
{
    SelectShapeProtoFeature f;
    if (!parseSelectShapeProtoFeature(feature, f))
        throw std::invalid_argument("select_shape_proto: unknown feature '" +
                                    feature + "'");
    return selectShapeProto(regions, pattern, f, minValue, maxValue);
}

} // namespace hv
