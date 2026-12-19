#include "region_spatial.h"

#include "region_primitives.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace hv {

namespace {

void relationOf(const Region& a, const Region& b, int percent,
                std::string& relVertical, std::string& relHorizontal)
{
    if (a.empty() || b.empty())
        return;
    const BBox ba = a.bbox();
    long long left = 0, right = 0, above = 0, below = 0, area = 0;
    for (const Run& run : b.runs())
    {
        const long long len = 1 + run.ce - run.cb;
        area += len;
        if (run.cb < ba.col1)
            left += std::min<long long>(run.ce, ba.col1 - 1) - run.cb + 1;
        if (run.ce > ba.col2)
            right += run.ce - std::max<long long>(run.cb, ba.col2 + 1) + 1;
        if (run.row < ba.row1)
            above += len;
        if (run.row > ba.row2)
            below += len;
    }
    if (area <= 0)
        return;
    const long long need = (static_cast<long long>(percent) * area + 99) /
                           100; // ceil(percent*area/100)
    if (std::max(left, right) >= need)
        relHorizontal = left > right ? "left" : "right";
    if (std::max(above, below) >= need)
        relVertical = above > below ? "above" : "below";
}

} // namespace

std::vector<SpatialRelationEntry> spatialRelation(
    const std::vector<Region>& regions1,
    const std::vector<Region>& regions2, int percent)
{
    if (percent < 0 || percent > 100)
        throw std::invalid_argument("spatial_relation: Percent out of range");
    if (!regions1.empty() && regions1.size() != 1 &&
        regions1.size() != regions2.size())
        throw std::invalid_argument(
            "spatial_relation: Regions1 length must be 0, 1, or Regions2 size");
    std::vector<SpatialRelationEntry> out;
    auto add = [&](int i1, const Region& a, int i2, const Region& b) {
        SpatialRelationEntry e;
        e.index1 = i1;
        e.index2 = i2;
        relationOf(a, b, percent, e.relation1, e.relation2);
        if (!e.relation1.empty() || !e.relation2.empty())
            out.push_back(std::move(e));
    };
    if (regions1.empty())
    {
        for (size_t i = 0; i < regions2.size(); ++i)
            for (size_t j = i + 1; j < regions2.size(); ++j)
                add(int(i + 1), regions2[i], int(j + 1), regions2[j]);
    }
    else if (regions1.size() == 1)
    {
        for (size_t j = 0; j < regions2.size(); ++j)
            add(1, regions1[0], int(j + 1), regions2[j]);
    }
    else
    {
        for (size_t i = 0; i < regions2.size(); ++i)
            add(int(i + 1), regions1[i], int(i + 1), regions2[i]);
    }
    return out;
}

std::vector<std::pair<int, int>> selectRegionSpatial(
    const std::vector<Region>& regions1,
    const std::vector<Region>& regions2, const std::string& direction)
{
    if (direction != "left" && direction != "right" &&
        direction != "above" && direction != "below")
        throw std::invalid_argument(
            "select_region_spatial: invalid Direction");
    if (!regions1.empty() && regions1.size() != 1 &&
        regions1.size() != regions2.size())
        throw std::invalid_argument(
            "select_region_spatial: Regions1 length must be 0, 1, or "
            "Regions2 size");
    std::vector<std::pair<int, int>> out;
    auto add = [&](int i1, const Region& a, int i2, const Region& b) {
        const AreaInfo ca = areaCenter(a);
        const AreaInfo cb = areaCenter(b);
        if (ca.area <= 0 || cb.area <= 0)
            return;
        const double dx = cb.col - ca.col;
        const double dy = cb.row - ca.row;
        if (dx == 0.0 && dy == 0.0)
            return;
        const double deg = std::atan2(dy, dx) * 180.0 / 3.14159265358979323846;
        int sector = int(std::floor((deg + 45.0) / 90.0));
        sector = ((sector % 4) + 4) % 4;
        // 0=right, 1=below, 2=left, 3=above (probe-defined half-open sectors)
        const bool ok =
            (direction == "right" && sector == 0) ||
            (direction == "below" && sector == 1) ||
            (direction == "left" && sector == 2) ||
            (direction == "above" && sector == 3);
        if (ok)
            out.emplace_back(i1, i2);
    };
    if (regions1.empty())
    {
        for (size_t i = 0; i < regions2.size(); ++i)
            for (size_t j = i + 1; j < regions2.size(); ++j)
                add(int(i + 1), regions2[i], int(j + 1), regions2[j]);
    }
    else if (regions1.size() == 1)
    {
        for (size_t j = 0; j < regions2.size(); ++j)
            add(1, regions1[0], int(j + 1), regions2[j]);
    }
    else
    {
        for (size_t i = 0; i < regions2.size(); ++i)
            add(int(i + 1), regions1[i], int(i + 1), regions2[i]);
    }
    return out;
}

} // namespace hv
