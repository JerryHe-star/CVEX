#include "select_shape_std.h"

#include <stdexcept>

namespace hv {

namespace {

long long regionArea(const Region& r)
{
    long long a = 0;
    for (const Run& run : r.runs())
        a += run.length();
    return a;
}

} // namespace

std::vector<Region> selectShapeStd(const std::vector<Region>& regions,
                                   const std::string& shape, double percent)
{
    std::vector<Region> out;
    if (shape == "max_area")
    {
        if (regions.empty())
            return out;
        size_t best = 0;
        long long bestArea = regionArea(regions[0]);
        for (size_t i = 1; i < regions.size(); ++i)
        {
            const long long a = regionArea(regions[i]);
            if (a > bestArea) // 并列取第一个
            {
                bestArea = a;
                best = i;
            }
        }
        out.push_back(regions[best]);
        return out;
    }
    if (shape == "rectangle1")
    {
        for (const Region& r : regions)
        {
            const BBox bb = r.bbox();
            if (bb.empty())
                continue;
            const double rect = (double)bb.height() * (double)bb.width();
            if (rect <= 0.0)
                continue;
            const double fill = 100.0 * (double)regionArea(r) / rect;
            if (fill > percent) // 严格大于；等号排除（探针逐值验证）
                out.push_back(r);
        }
        return out;
    }
    if (shape == "rectangle2")
        throw std::invalid_argument(
            "selectShapeStd: 'rectangle2' is not replicated yet (HALCON's "
            "internal smallest_rectangle2 differs from the public operator "
            "for non-convex regions)");
    throw std::invalid_argument(
        "selectShapeStd: unknown Shape (expected max_area or rectangle1)");
}

} // namespace hv
