#include "region_neighbors.h"

#include <algorithm>
#include <stdexcept>

namespace hv {

namespace {

bool closeEnough(const Region& a, const Region& b, int k)
{
    if (a.empty() || b.empty())
        return false;
    const BBox ba = a.bbox();
    const BBox bb = b.bbox();
    if (ba.row1 - bb.row2 > k || bb.row1 - ba.row2 > k ||
        ba.col1 - bb.col2 > k || bb.col1 - ba.col2 > k)
        return false;
    const Region* small = &a;
    const Region* other = &b;
    if (b.area() < a.area())
        std::swap(small, other);
    const BBox ob = other->bbox();
    for (const Run& run : small->runs())
        for (int c = run.cb; c <= run.ce; ++c)
        {
            const int r1 = std::max(ob.row1, run.row - k);
            const int r2 = std::min(ob.row2, run.row + k);
            const int c1 = std::max(ob.col1, c - k);
            const int c2 = std::min(ob.col2, c + k);
            for (int r = r1; r <= r2; ++r)
                for (int cc = c1; cc <= c2; ++cc)
                    if (other->contains(r, cc))
                        return true;
        }
    return false;
}

} // namespace

std::vector<std::pair<int, int>> findNeighbors(
    const std::vector<Region>& regions1,
    const std::vector<Region>& regions2, int maxDistance)
{
    if (maxDistance < 0)
        throw std::invalid_argument("find_neighbors: MaxDistance < 0");
    if (!regions1.empty() && regions1.size() != 1 &&
        regions1.size() != regions2.size())
        throw std::invalid_argument(
            "find_neighbors: Regions1 length must be 0, 1, or Regions2 size");
    std::vector<std::pair<int, int>> out;
    if (regions2.empty())
        return out;
    if (regions1.empty())
    {
        for (size_t i = 0; i < regions2.size(); ++i)
            for (size_t j = i + 1; j < regions2.size(); ++j)
                if (closeEnough(regions2[i], regions2[j], maxDistance))
                    out.emplace_back(int(i + 1), int(j + 1));
        return out;
    }
    if (regions1.size() == 1)
    {
        for (size_t j = 0; j < regions2.size(); ++j)
            if (closeEnough(regions1[0], regions2[j], maxDistance))
                out.emplace_back(1, int(j + 1));
        return out;
    }
    for (size_t i = 0; i < regions2.size(); ++i)
        if (closeEnough(regions1[i], regions2[i], maxDistance))
            out.emplace_back(int(i + 1), int(i + 1));
    return out;
}

} // namespace hv
