#include "shape_trans.h"

#include "region_primitives.h"

#include <cmath>
#include <stdexcept>

namespace hv {
namespace {

// HALCON 的取整：x>=0 用 trunc(x+0.5)，x<0 用 trunc(x-0.5)。
int32_t roundPixel(double v)
{
    return int32_t(v >= 0.0 ? std::trunc(v + 0.5) : std::trunc(v - 0.5));
}

Region singlePixel(int32_t row, int32_t col)
{
    Region r;
    r.addRun(row, col, col);
    return r;
}

// shape_trans 的圆用连续半径栅格化（像素中心到圆心的欧氏距离 <= radius）。
// 注意：公开算子 gen_circle 按 HALCON 的数字圆盘量化（直径 k=floor(2R)），
// 两者语义不同；shape_trans 的 golden 由本函数复现。
Region discContinuous(double row, double col, double radius)
{
    Region out;
    if (!(radius > 0.0))
        return out;
    const double kEps = 1e-12;
    const int32_t r1 = int32_t(std::ceil(row - radius));
    const int32_t r2 = int32_t(std::floor(row + radius));
    for (int32_t y = r1; y <= r2; ++y)
    {
        const double dy = double(y) - row;
        const double hw2 = radius * radius - dy * dy;
        if (hw2 < 0.0)
            continue;
        const double hw = std::sqrt(hw2);
        const int32_t cb = int32_t(std::ceil(col - hw - kEps));
        const int32_t ce = int32_t(std::floor(col + hw + kEps));
        if (cb <= ce)
            out.addRun(y, cb, ce);
    }
    out.setConvexPrimitive(true);
    return out;
}

Region innerCenter(const Region& region)
{
    const Region skel = thinRegion(region);
    const auto& runs = region.runs();
    if (runs.empty())
        return Region();
    if (skel.empty())
        return singlePixel(runs.front().row, runs.front().cb);

    const AreaInfo ac = areaCenter(region);
    const int32_t row0 = roundPixel(ac.row);
    const int32_t col0 = roundPixel(ac.col);

    // 骨架像素中离 (row0,col0) 最近的一个；严格更小才更新，等价于
    // 按 run 顺序取第一个最小值。
    bool found = false;
    int64_t best = 0;
    int32_t bestRow = 0, bestCol = 0;
    for (const Run& r : skel.runs())
    {
        const int64_t dr = int64_t(r.row) - row0;
        for (int32_t c = r.cb; c <= r.ce; ++c)
        {
            const int64_t dc = int64_t(c) - col0;
            const int64_t d2 = dr * dr + dc * dc;
            if (!found || d2 < best)
            {
                found = true;
                best = d2;
                bestRow = r.row;
                bestCol = c;
            }
        }
    }
    if (!found)
        return singlePixel(runs.front().row, runs.front().cb);
    return singlePixel(bestRow, bestCol);
}

Region ellipseRegion(const Region& region)
{
    const AreaInfo ac = areaCenter(region);
    if (ac.area <= 0)
        return Region();
    const EllipseParams e = ellipseAxis(region);
    return genEllipse(double(roundPixel(ac.row)), double(roundPixel(ac.col)),
                      e.phi, e.ra, e.rb);
}

} // namespace

Region shapeTrans(const Region& region, const std::string& type,
                  int clipWidth, int clipHeight)
{
    Region out;
    if (type == "inner_center")
    {
        out = innerCenter(region);
    }
    else if (type == "rectangle1")
    {
        const BBox b = border(region);
        if (b.empty())
            return Region();
        out = genRectangle1(b.row1, b.col1, b.row2, b.col2);
    }
    else if (type == "outer_circle" || type == "circle")
    {
        const CircleParams c = smallestCircle(region);
        if (region.empty())
            return Region();
        out = discContinuous(c.row, c.col, c.radius);
    }
    else if (type == "inner_circle")
    {
        const CircleParams c = innerCircle(region);
        if (region.empty())
            return Region();
        out = discContinuous(c.row, c.col, c.radius);
    }
    else if (type == "rectangle2")
    {
        const Rect2Params r = smallestRectangle(region);
        if (region.empty())
            return Region();
        out = genRectangle2(r.row, r.col, r.phi, r.len1, r.len2);
    }
    else if (type == "ellipse")
    {
        out = ellipseRegion(region);
    }
    else if (type == "inner_rectangle1")
    {
        const cv::Rect r = innerRectangle1(region);
        if (r.width <= 0 || r.height <= 0)
            return Region();
        out = genRectangle1(r.y, r.x, r.y + r.height - 1,
                            r.x + r.width - 1);
    }
    else if (type == "convex")
    {
        out = convexHullRegion(region);
    }
    else
    {
        throw std::invalid_argument(
            "shape_trans: unknown type '" + type +
            "' (HALCON 20.11 has inner_center/rectangle1/outer_circle/"
            "circle/inner_circle/rectangle2/ellipse/inner_rectangle1/"
            "convex)");
    }

    if (clipWidth > 0 && clipHeight > 0)
        out = out.clipped(clipWidth, clipHeight);
    return out;
}

} // namespace hv
