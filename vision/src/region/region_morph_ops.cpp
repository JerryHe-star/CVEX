#include "region_morph_ops.h"

#include "region_bridge.h"
#include "region_ops.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <stdexcept>

namespace hv {

namespace {

match::regionMorph::Region centeredSE(const Region& se)
{
    if (se.empty())
        throw std::invalid_argument("empty structuring element");
    const BBox b = se.bbox();
    const int refRow = (b.row1 + b.row2) / 2;
    const int refCol = (b.col1 + b.col2) / 2;
    return toRegionMorph(se.translated(-refRow, -refCol));
}

} // namespace

Region erosion1(const Region& region, const Region& structElement,
                int iterations)
{
    if (iterations < 1)
        throw std::invalid_argument("erosion1: Iterations must be >= 1");
    match::regionMorph::Region cur = toRegionMorph(region);
    const match::regionMorph::Region se = centeredSE(structElement);
    for (int i = 0; i < iterations; ++i)
        cur = match::regionMorph::ErosionSE(cur, se);
    return fromRegionMorph(cur);
}

Region dilation1(const Region& region, const Region& structElement,
                 int iterations)
{
    if (iterations < 1)
        throw std::invalid_argument("dilation1: Iterations must be >= 1");
    match::regionMorph::Region cur = toRegionMorph(region);
    const match::regionMorph::Region se = centeredSE(structElement);
    for (int i = 0; i < iterations; ++i)
        cur = match::regionMorph::DilationSE(cur, se);
    return fromRegionMorph(cur);
}

Region opening(const Region& region, const Region& structElement)
{
    const match::regionMorph::Region se = centeredSE(structElement);
    return fromRegionMorph(
        match::regionMorph::OpeningSE(toRegionMorph(region), se));
}

Region closing(const Region& region, const Region& structElement)
{
    const match::regionMorph::Region se = centeredSE(structElement);
    const match::regionMorph::Region in = toRegionMorph(region);
    const match::regionMorph::Region eroded =
        match::regionMorph::ErosionSE(
            match::regionMorph::DilationSE(in, se), se);
    return fromRegionMorph(eroded);
}

Region hitOrMiss(const Region& region, const Region& structElement1,
                 const Region& structElement2, int row, int column)
{
    if (structElement1.empty() || structElement2.empty())
        throw std::invalid_argument("hit_or_miss: empty structuring element");
    const match::regionMorph::Region se1 = toRegionMorph(structElement1);
    const match::regionMorph::Region se2 = toRegionMorph(structElement2);
    const match::regionMorph::Region fg =
        match::regionMorph::ErosionSE(toRegionMorph(region), se1);

    const BBox b = region.bbox();
    const BBox b1 = structElement1.bbox();
    const BBox b2 = structElement2.bbox();
    const int pad = std::max(std::max(b1.width(), b2.width()),
                             std::max(b1.height(), b2.height())) +
                    std::abs(row) + std::abs(column) + 2;
    const Region universe = Region::rectangle(b.row1 - pad, b.col1 - pad,
                                              b.row2 + pad, b.col2 + pad);
    const Region comp = difference(universe, region);
    const match::regionMorph::Region bg =
        match::regionMorph::ErosionSE(toRegionMorph(comp), se2);
    const Region inter =
        intersection(fromRegionMorph(fg), fromRegionMorph(bg));
    return inter.translated(row, column);
}

} // namespace hv
