#include "region_features.h"

#include "region_primitives.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <unordered_map>

namespace hv {
namespace {

const char* const kCanonical[] = {
    "area",       "row",        "column",      "circularity",
    "compactness", "connect_num", "holes_num",  "contlength",
    "convexity",  "rectangularity", "max_diameter", "anisometry",
    "bulkiness",  "struct_factor", "ra",        "rb",
    "phi",        "euler_number", "area_holes", "inner_radius",
    "outer_radius", "moments_m11", "moments_m20", "moments_m02",
    "moments_ia", "moments_ib", "moments_m11_invar", "moments_m20_invar",
    "moments_m02_invar", "moments_phi1", "moments_phi2", "moments_m21",
    "moments_m12", "moments_m03", "moments_m30", "moments_m21_invar",
    "moments_m12_invar", "moments_m03_invar", "moments_m30_invar",
    "moments_i1", "moments_i2", "moments_i3", "moments_i4",
    "moments_psi1", "moments_psi2", "moments_psi3", "moments_psi4",
    "orientation", "dist_mean", "dist_deviation", "roundness",
    "num_sides",  "row1",       "column1",     "row2",
    "column2",    "width",      "height",      "ratio",
    "rect2_phi",  "rect2_len1", "rect2_len2",  "inner_width",
    "inner_height"};

const std::unordered_map<std::string, std::string>& aliases()
{
    static const std::unordered_map<std::string, std::string> m = {
        {"line", "row"},       {"line1", "row1"},
        {"line2", "row2"},     {"radius", "outer_radius"}};
    return m;
}

std::string canonicalName(const std::string& name)
{
    const auto it = aliases().find(name);
    return it == aliases().end() ? name : it->second;
}

} // namespace

const std::vector<std::string>& regionFeatureNames()
{
    static const std::vector<std::string> names = [] {
        std::vector<std::string> v;
        v.reserve(sizeof(kCanonical) / sizeof(kCanonical[0]));
        for (const char* n : kCanonical)
            v.emplace_back(n);
        for (const auto& kv : aliases())
            v.push_back(kv.first);
        return v;
    }();
    return names;
}

std::string canonicalFeatureName(const std::string& name)
{
    static const std::unordered_map<std::string, bool> canonical = [] {
        std::unordered_map<std::string, bool> m;
        for (const char* n : kCanonical)
            m.emplace(n, true);
        return m;
    }();
    const std::string c = canonicalName(name);
    return canonical.count(c) ? c : std::string();
}

// ---- RegionFeatureContext：带惰性原语缓存的特征计算
const AreaInfo& RegionFeatureContext::area()
{
    if (!areaDone_)
    {
        area_ = areaCenter(region_);
        areaDone_ = true;
    }
    return area_;
}

int RegionFeatureContext::components()
{
    if (!compDone_)
    {
        comp_ = componentCount(region_);
        compDone_ = true;
    }
    return comp_;
}

const TopologyInfo& RegionFeatureContext::topo()
{
    if (!topoDone_)
    {
        topo_ = topology(region_);
        topoDone_ = true;
    }
    return topo_;
}

const RoundnessInfo& RegionFeatureContext::round()
{
    if (!roundDone_)
    {
        round_ = roundnessInfo(region_);
        roundDone_ = true;
    }
    return round_;
}

double RegionFeatureContext::contLen()
{
    if (!contLenDone_)
    {
        contLen_ = contLength(region_);
        contLenDone_ = true;
    }
    return contLen_;
}

const EllipseParams& RegionFeatureContext::ellipse()
{
    if (!ellipseDone_)
    {
        ellipse_ = ellipseAxis(region_);
        ellipseDone_ = true;
    }
    return ellipse_;
}

const Moments2& RegionFeatureContext::moments2()
{
    if (!moments2Done_)
    {
        moments2_ = centralMoments2(region_);
        moments2Done_ = true;
    }
    return moments2_;
}

const MomentInvariants& RegionFeatureContext::invariants()
{
    if (!invariantsDone_)
    {
        invariants_ = momentInvariants(region_);
        invariantsDone_ = true;
    }
    return invariants_;
}

const Rect2Params& RegionFeatureContext::rect2()
{
    if (!rect2Done_)
    {
        rect2_ = smallestRectangle(region_);
        rect2Done_ = true;
    }
    return rect2_;
}

const cv::Rect& RegionFeatureContext::innerRect()
{
    if (!innerRectDone_)
    {
        innerRect_ = innerRectangle1(region_);
        innerRectDone_ = true;
    }
    return innerRect_;
}

const CircleParams& RegionFeatureContext::innerCircleParams()
{
    if (!innerCircleDone_)
    {
        innerCircle_ = innerCircle(region_);
        innerCircleDone_ = true;
    }
    return innerCircle_;
}

const CircleParams& RegionFeatureContext::outerCircleParams()
{
    if (!outerCircleDone_)
    {
        outerCircle_ = smallestCircle(region_);
        outerCircleDone_ = true;
    }
    return outerCircle_;
}

const Region& RegionFeatureContext::hullRegion()
{
    if (!hullDone_)
    {
        hull_ = convexHullRegion(region_);
        hullDone_ = true;
    }
    return hull_;
}

double RegionFeatureContext::maxDiam()
{
    if (!maxDiamDone_)
    {
        maxDiam_ = maxDiameter(region_);
        maxDiamDone_ = true;
    }
    return maxDiam_;
}

double RegionFeatureContext::circularity()
{
    if (!circularityDone_)
    {
        circularity_ = circularityOf(region_);
        circularityDone_ = true;
    }
    return circularity_;
}

double RegionFeatureContext::orientation()
{
    if (!orientationDone_)
    {
        orientation_ = orientationRegion(region_);
        orientationDone_ = true;
    }
    return orientation_;
}

double RegionFeatureContext::get(const std::string& feature)
{
    const std::string name = canonicalName(feature);

    if (name == "area")
        return double(area().area);
    if (name == "row")
        return area().row;
    if (name == "column")
        return area().col;
    if (name == "circularity")
        return circularity();
    if (name == "compactness")
    {
        const AreaInfo& ac = area();
        if (ac.area <= 0)
            return 0.0;
        const double L = contLen();
        return std::max(1.0, L * L / (4.0 * 3.14159265358979323846 *
                                      double(ac.area)));
    }
    if (name == "connect_num")
        return double(components());
    if (name == "holes_num")
        return double(topo().holes);
    if (name == "contlength")
        return contLen();
    if (name == "convexity")
    {
        const AreaInfo& ac = area();
        if (ac.area <= 0)
            return 0.0;
        const double hull = double(hullRegion().area());
        return hull > 0.0 ? std::min(1.0, double(ac.area) / hull) : 0.0;
    }
    if (name == "rectangularity")
        return rectangularityOf(region_);
    if (name == "max_diameter")
        return maxDiam();
    if (name == "anisometry" || name == "bulkiness" ||
        name == "struct_factor")
    {
        const AreaInfo& ac = area();
        const EllipseParams& e = ellipse();
        if (ac.area <= 0)
            return 0.0;
        const double anis = e.rb > 0.0 ? e.ra / e.rb : 0.0;
        const double bulk = 3.14159265358979323846 * e.ra * e.rb /
                            double(ac.area);
        if (name == "anisometry")
            return anis;
        if (name == "bulkiness")
            return bulk;
        return anis * bulk - 1.0;
    }
    if (name == "ra")
        return ellipse().ra;
    if (name == "rb")
        return ellipse().rb;
    if (name == "phi")
        return ellipse().phi;
    if (name == "orientation")
        return orientation();
    if (name == "euler_number")
        return double(topo().euler);
    if (name == "area_holes")
        return double(topo().areaHoles);
    if (name == "inner_radius")
        return innerCircleParams().radius;
    if (name == "outer_radius")
        return outerCircleParams().radius;

    if (name.rfind("moments_", 0) == 0)
    {
        const MomentInvariants& m = invariants();
        if (name == "moments_m11") return m.m11;
        if (name == "moments_m20") return m.m20;
        if (name == "moments_m02") return m.m02;
        if (name == "moments_ia") return moments2().ia;
        if (name == "moments_ib") return moments2().ib;
        if (name == "moments_m11_invar") return m.m11Invar;
        if (name == "moments_m20_invar") return m.m20Invar;
        if (name == "moments_m02_invar") return m.m02Invar;
        if (name == "moments_phi1") return m.phi1;
        if (name == "moments_phi2") return m.phi2;
        if (name == "moments_m21") return m.m21;
        if (name == "moments_m12") return m.m12;
        if (name == "moments_m03") return m.m03;
        if (name == "moments_m30") return m.m30;
        if (name == "moments_m21_invar") return m.m21Invar;
        if (name == "moments_m12_invar") return m.m12Invar;
        if (name == "moments_m03_invar") return m.m03Invar;
        if (name == "moments_m30_invar") return m.m30Invar;
        if (name == "moments_i1") return m.i1;
        if (name == "moments_i2") return m.i2;
        if (name == "moments_i3") return m.i3;
        if (name == "moments_i4") return m.i4;
        if (name == "moments_psi1") return m.psi1;
        if (name == "moments_psi2") return m.psi2;
        if (name == "moments_psi3") return m.psi3;
        if (name == "moments_psi4") return m.psi4;
    }

    if (name == "dist_mean" || name == "dist_deviation" ||
        name == "roundness" || name == "num_sides")
    {
        const RoundnessInfo& r = round();
        if (name == "dist_mean")
            return r.distMean;
        if (name == "dist_deviation")
            return r.distDeviation;
        if (name == "roundness")
            return r.roundness;
        return r.numSides;
    }

    if (name == "row1" || name == "column1" || name == "row2" ||
        name == "column2" || name == "width" || name == "height" ||
        name == "ratio")
    {
        const BBox b = border(region_);
        if (b.empty())
            return 0.0;
        const double w = double(b.width());
        const double h = double(b.height());
        if (name == "row1") return double(b.row1);
        if (name == "column1") return double(b.col1);
        if (name == "row2") return double(b.row2);
        if (name == "column2") return double(b.col2);
        if (name == "width") return w;
        if (name == "height") return h;
        return w > 0.0 ? h / w : 0.0;
    }

    if (name == "rect2_phi" || name == "rect2_len1" || name == "rect2_len2")
    {
        const Rect2Params& r = rect2();
        if (name == "rect2_phi")
            return r.phi;
        if (name == "rect2_len1")
            return r.len1;
        return r.len2;
    }

    if (name == "inner_width" || name == "inner_height")
    {
        const cv::Rect& r = innerRect();
        if (r.width <= 0 || r.height <= 0)
            return 0.0;
        return name == "inner_width" ? double(r.width) : double(r.height);
    }

    throw std::invalid_argument("region_features: unknown feature '" +
                                feature + "'");
}

double regionFeature(const Region& region, const std::string& feature)
{
    RegionFeatureContext ctx(region);
    return ctx.get(feature);
}

std::vector<double> regionFeatures(const Region& region,
                                   const std::vector<std::string>& features)
{
    RegionFeatureContext ctx(region);
    std::vector<double> out;
    out.reserve(features.size());
    for (const std::string& f : features)
        out.push_back(ctx.get(f));
    return out;
}

namespace {

struct FeatureOperatorDef
{
    const char* op;
    std::vector<const char*> features;
};

const std::vector<FeatureOperatorDef>& featureOperatorDefs()
{
    static const std::vector<FeatureOperatorDef> defs = {
        {"area_holes", {"area_holes"}},
        {"circularity", {"circularity"}},
        {"compactness", {"compactness"}},
        {"connect_and_holes", {"connect_num", "holes_num"}},
        {"contlength", {"contlength"}},
        {"convexity", {"convexity"}},
        {"eccentricity", {"anisometry", "bulkiness", "struct_factor"}},
        {"euler_number", {"euler_number"}},
        {"height_width_ratio", {"height", "width", "ratio"}},
        {"moments_region_2nd",
         {"moments_m11", "moments_m20", "moments_m02", "moments_ia",
          "moments_ib"}},
        {"moments_region_2nd_invar",
         {"moments_m11_invar", "moments_m20_invar", "moments_m02_invar"}},
        {"moments_region_2nd_rel_invar", {"moments_phi1", "moments_phi2"}},
        {"moments_region_3rd",
         {"moments_m21", "moments_m12", "moments_m03", "moments_m30"}},
        {"moments_region_3rd_invar",
         {"moments_m21_invar", "moments_m12_invar", "moments_m03_invar",
          "moments_m30_invar"}},
        {"moments_region_central",
         {"moments_i1", "moments_i2", "moments_i3", "moments_i4"}},
        {"moments_region_central_invar",
         {"moments_psi1", "moments_psi2", "moments_psi3", "moments_psi4"}},
        {"orientation_region", {"orientation"}},
        {"rectangularity", {"rectangularity"}},
        {"roundness",
         {"dist_mean", "dist_deviation", "roundness", "num_sides"}}};
    return defs;
}

} // namespace

bool isRegionFeatureOperator(const std::string& op)
{
    for (const FeatureOperatorDef& d : featureOperatorDefs())
        if (op == d.op)
            return true;
    return false;
}

std::vector<double> regionFeatureOperator(const Region& region,
                                          const std::string& op)
{
    for (const FeatureOperatorDef& d : featureOperatorDefs())
    {
        if (op != d.op)
            continue;
        std::vector<std::string> features;
        features.reserve(d.features.size());
        for (const char* f : d.features)
            features.emplace_back(f);
        return regionFeatures(region, features);
    }
    throw std::invalid_argument("region_feature_operator: unknown op '" + op +
                                "'");
}

RunlengthDistributionResult runlengthDistribution(const Region& region)
{
    RunlengthDistributionResult out;
    const std::vector<Run>& runs = region.runs();
    if (runs.empty())
        return out;
    std::vector<int> fgCount;
    std::vector<int> bgCount;
    auto addCount = [](std::vector<int>& counts, int length) {
        if (length <= 0)
            return;
        if (counts.size() <= size_t(length))
            counts.resize(size_t(length) + 1, 0);
        ++counts[size_t(length)];
    };
    for (const Run& r : runs)
        addCount(fgCount, r.length());
    // Background = gaps between consecutive foreground runs in the same row.
    for (size_t i = 0; i + 1 < runs.size(); ++i)
    {
        if (runs[i].row != runs[i + 1].row)
            continue;
        const int gap = runs[i + 1].cb - runs[i].ce - 1;
        if (gap > 0)
            addCount(bgCount, gap);
    }
    if (!fgCount.empty())
    {
        fgCount[0] = 0;
        out.foreground = fgCount;
    }
    if (bgCount.empty())
        out.background = {0};
    else
    {
        bgCount[0] = 0;
        out.background = bgCount;
    }
    return out;
}

RunlengthFeaturesResult runlengthFeatures(const Region& region)
{
    RunlengthFeaturesResult out;
    const std::vector<Run>& runs = region.runs();
    out.numRuns = (long long)runs.size();
    long long area = 0;
    int occupiedRows = 0;
    for (size_t i = 0; i < runs.size(); ++i)
    {
        area += runs[i].length();
        if (i == 0 || runs[i].row != runs[i - 1].row)
            ++occupiedRows;
    }
    if (area > 0)
        out.kFactor = double(out.numRuns) / std::sqrt(double(area));
    if (occupiedRows > 0)
        out.lFactor = double(out.numRuns) / double(occupiedRows);
    if (out.numRuns > 0)
        out.meanLength = double(area) / double(out.numRuns);
    out.bytes = 6 * out.numRuns + 288;
    return out;
}

DiameterRegionResult diameterRegion(const Region& region)
{
    DiameterRegionResult out;
    const std::vector<cv::Point2d> hull = convexHullPoints(region);
    if (hull.size() < 2)
        return out;
    double bestD2 = -1.0;
    int bestR1 = 0, bestC1 = 0, bestR2 = 0, bestC2 = 0;
    for (size_t i = 0; i < hull.size(); ++i)
    {
        for (size_t j = i + 1; j < hull.size(); ++j)
        {
            const int r1 = int(std::lround(hull[i].y));
            const int c1 = int(std::lround(hull[i].x));
            const int r2 = int(std::lround(hull[j].y));
            const int c2 = int(std::lround(hull[j].x));
            int ar = r1, ac = c1, br = r2, bc = c2;
            // HALCON probe: endpoints are ordered by increasing column, then
            // increasing row. For equal distances the lexicographically
            // smallest endpoint pair is chosen.
            if (bc < ac || (bc == ac && br < ar))
            {
                std::swap(ar, br);
                std::swap(ac, bc);
            }
            const double dr = double(br) - ar;
            const double dc = double(bc) - ac;
            const double d2 = dr * dr + dc * dc;
            bool take = false;
            if (d2 > bestD2 + 1e-12)
                take = true;
            else if (std::fabs(d2 - bestD2) <= 1e-12)
            {
                if (ac < bestC1 || (ac == bestC1 && ar < bestR1) ||
                    (ac == bestC1 && ar == bestR1 &&
                     (bc < bestC2 || (bc == bestC2 && br < bestR2))))
                    take = true;
                if (bestD2 < 0.0)
                    take = true;
            }
            if (take)
            {
                bestD2 = d2;
                bestR1 = ar;
                bestC1 = ac;
                bestR2 = br;
                bestC2 = bc;
            }
        }
    }
    if (bestD2 < 0.0)
        return out;
    out.row1 = bestR1;
    out.column1 = bestC1;
    out.row2 = bestR2;
    out.column2 = bestC2;
    out.diameter = std::sqrt(bestD2);
    return out;
}

} // namespace hv
