#include "gray_region_features.h"

#include "image_ops.h"
#include "intensity.h"

#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace hv {

namespace {

double boundValue(const std::string& s, bool lower)
{
    (void)lower;
    if (s == "min")
        return -std::numeric_limits<double>::infinity();
    if (s == "max")
        return std::numeric_limits<double>::infinity();
    return std::stod(s);
}

} // namespace

double grayRegionFeature(const Image& image, const Region& region,
                         const std::string& feature)
{
    if (feature == "area" || feature == "row" || feature == "column")
    {
        const AreaCenterGrayResult r = areaCenterGray(image, region);
        if (feature == "area")
            return r.area;
        if (feature == "row")
            return r.row;
        return r.column;
    }
    if (feature == "ra" || feature == "rb" || feature == "phi")
    {
        const EllipticAxisGrayResult r = ellipticAxisGray(image, region);
        if (feature == "ra")
            return r.ra;
        if (feature == "rb")
            return r.rb;
        return r.phi;
    }
    if (feature == "min" || feature == "max" || feature == "median")
    {
        const MinMaxGrayResult r =
            minMaxGray(image, region, feature == "median" ? 50.0 : 0.0);
        if (feature == "min")
            return r.min;
        if (feature == "max")
            return r.max;
        return r.min;
    }
    if (feature == "mean" || feature == "deviation")
    {
        const IntensityResult r = intensity(region, image);
        if (r.mean.empty())
            return 0.0;
        return feature == "mean" ? r.mean[0] : r.deviation[0];
    }
    if (feature == "plane_deviation")
        return planeDeviation(image, region);
    if (feature == "anisotropy" || feature == "entropy")
    {
        const EntropyGrayResult r = entropyGray(image, region);
        return feature == "anisotropy" ? r.anisotropy : r.entropy;
    }
    if (feature == "moments_row" || feature == "moments_column" ||
        feature == "alpha" || feature == "beta")
    {
        const MomentsGrayPlaneResult r = momentsGrayPlane(image, region);
        if (feature == "moments_row")
            return r.mRow;
        if (feature == "moments_column")
            return r.mCol;
        if (feature == "alpha")
            return r.alpha;
        return r.beta;
    }
    if (feature == "fuzzy_entropy" || feature == "fuzzy_perimeter")
        throw std::invalid_argument(
            "gray_features: fuzzy_entropy/fuzzy_perimeter not implemented");
    throw std::invalid_argument("gray_features: unknown feature '" + feature +
                                "'");
}

std::vector<double> grayFeatures(
    const Image& image, const std::vector<Region>& regions,
    const std::vector<std::string>& features)
{
    std::vector<double> out;
    out.reserve(regions.size() * features.size());
    for (const Region& region : regions)
        for (const std::string& feature : features)
            out.push_back(grayRegionFeature(image, region, feature));
    return out;
}

std::vector<Region> selectGray(
    const Image& image, const std::vector<Region>& regions,
    const std::vector<std::string>& features, const std::string& operation,
    const std::vector<std::string>& minLimits,
    const std::vector<std::string>& maxLimits)
{
    if (operation != "and" && operation != "or")
        throw std::invalid_argument("select_gray: invalid Operation");
    if (features.empty())
        throw std::invalid_argument("select_gray: empty Features");
    if (minLimits.size() != features.size() ||
        maxLimits.size() != features.size())
        throw std::invalid_argument(
            "select_gray: Min/Max must have one value per feature");
    std::vector<double> lows, highs;
    for (size_t i = 0; i < features.size(); ++i)
    {
        lows.push_back(boundValue(minLimits[i], true));
        highs.push_back(boundValue(maxLimits[i], false));
    }
    std::vector<Region> selected;
    for (const Region& region : regions)
    {
        bool all = true, any = false;
        for (size_t i = 0; i < features.size(); ++i)
        {
            const double v = grayRegionFeature(image, region, features[i]);
            const bool in = v >= lows[i] && v <= highs[i];
            all = all && in;
            any = any || in;
        }
        if ((operation == "and" && all) || (operation == "or" && any))
            selected.push_back(region);
    }
    return selected;
}

} // namespace hv
