#include "fill_up.h"

#include "region_features.h"
#include "region_primitives.h"

#include <stdexcept>

namespace hv {

namespace {

bool isFillUpShapeFeature(const std::string& f)
{
    return f == "area" || f == "compactness" || f == "convexity" ||
           f == "anisometry" || f == "phi" || f == "ra" || f == "rb" ||
           f == "inner_radius" || f == "outer_radius";
}

bool touchesRectBorder(const Region& comp, const BBox& rect)
{
    for (const Run& r : comp.runs())
        if (r.row == rect.row1 || r.row == rect.row2 || r.cb == rect.col1 ||
            r.ce == rect.col2)
            return true;
    return false;
}

} // namespace

Region fillUp(const Region& region)
{
    // HRLFillUp：补集 region 走 *a3=1 分支（探针得到空 region）；
    // 游程数 <4 时 HRLCopy（结构上不可能有孔）。
    if (region.isComplement())
        return Region();
    if (region.runCount() < 4)
        return region;
    return fillHoles(region);
}

Region fillUpShape(const Region& region, const std::string& feature,
                   double minValue, double maxValue)
{
    // CIPFillUpFeat 在进入 HRLFillUpShape 前校验 Feature（HALCON 1301）。
    if (!isFillUpShapeFeature(feature))
        throw std::invalid_argument("fill_up_shape: unknown feature '" +
                                    feature + "'");
    if (region.isComplement())
        return Region();
    if (region.runCount() < 4)
        return region;

    const std::vector<Region> comps = backgroundComponents(region);
    if (comps.size() <= 1)
        return region;

    const BBox bb = region.bbox();
    const BBox rect{bb.row1 - 1, bb.col1 - 1, bb.row2 + 1, bb.col2 + 1};

    // HRLFillUpShape：外部背景无条件保留；其余背景分量只有在 Feature
    // 不落在 [Min,Max] 时才保留（保留=不填）。等价于 region ∪ 匹配的孔。
    Region out = region;
    for (const Region& comp : comps)
    {
        if (touchesRectBorder(comp, rect))
            continue;
        const double value = regionFeature(comp, feature);
        if (value >= minValue && value <= maxValue)
            out = unionRegion(out, comp);
    }
    return out;
}

} // namespace hv
