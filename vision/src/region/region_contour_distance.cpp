#include "region_contour_distance.h"

#include <cmath>
#include <limits>
#include <stdexcept>

namespace hv {

namespace {

struct Point2
{
    double r;
    double c;
};

std::vector<Point2> pointsOf(const XldCont& contour)
{
    std::vector<Point2> pts;
    pts.reserve(contour.size());
    for (size_t i = 0; i < contour.size(); ++i)
        pts.push_back({double(contour.y(i)), double(contour.x(i))});
    return pts;
}

template <typename F>
void forEachSegment(const std::vector<Point2>& pts, bool closed, F fn)
{
    if (pts.size() < 2)
        return;
    for (size_t i = 0; i + 1 < pts.size(); ++i)
        fn(pts[i], pts[i + 1]);
    if (closed && (pts.front().r != pts.back().r ||
                   pts.front().c != pts.back().c))
        fn(pts.back(), pts.front());
}

} // namespace

DistanceRange regionDistancePoint(const Region& region, double row,
                                  double col)
{
    DistanceRange out;
    if (region.empty())
        return out;
    double mn = std::numeric_limits<double>::infinity();
    double mx = 0.0;
    for (const Run& run : region.runs())
    {
        for (int c = run.cb; c <= run.ce; ++c)
        {
            const double d = std::hypot(row - double(run.row),
                                        col - double(c));
            mn = std::min(mn, d);
            mx = std::max(mx, d);
        }
    }
    if (!std::isfinite(mn))
        return out;
    out.min = mn;
    out.max = mx;
    if (region.contains(int(std::floor(row)), int(std::floor(col))))
        out.min = 0.0;
    return out;
}

DistanceRange regionDistanceLine(const Region& region, double row1,
                                 double col1, double row2, double col2)
{
    DistanceRange out;
    if (region.empty())
        return out;
    double mn = std::numeric_limits<double>::infinity();
    double mx = 0.0;
    for (const Run& run : region.runs())
    {
        for (int c = run.cb; c <= run.ce; ++c)
        {
            const double d =
                distancePl(double(run.row), double(c), row1, col1, row2, col2);
            mn = std::min(mn, d);
            mx = std::max(mx, d);
        }
    }
    if (!std::isfinite(mn))
        return out;
    out.min = mn;
    out.max = mx;
    return out;
}

DistanceRange regionDistanceSegment(const Region& region, double row1,
                                    double col1, double row2, double col2)
{
    DistanceRange out;
    if (region.empty())
        return out;
    double mn = std::numeric_limits<double>::infinity();
    double mx = 0.0;
    for (const Run& run : region.runs())
    {
        for (int c = run.cb; c <= run.ce; ++c)
        {
            const std::vector<double> d =
                distancePs(double(run.row), double(c), row1, col1, row2, col2);
            mn = std::min(mn, d[0]);
            mx = std::max(mx, d[1]);
        }
    }
    if (!std::isfinite(mn))
        return out;
    out.min = mn;
    out.max = mx;
    return out;
}

std::vector<DistanceRange> contourDistancePoints(
    const XldCont& contour, const std::vector<double>& rows,
    const std::vector<double>& cols)
{
    if (rows.size() != cols.size())
        throw std::invalid_argument(
            "distance_pc: rows/columns length mismatch");
    const std::vector<Point2> pts = pointsOf(contour);
    std::vector<DistanceRange> out;
    out.reserve(rows.size());
    for (size_t k = 0; k < rows.size(); ++k)
    {
        const double row = rows[k], col = cols[k];
        DistanceRange r;
        if (pts.empty())
        {
            out.push_back(r);
            continue;
        }
        if (pts.size() == 1)
        {
            r.min = r.max = std::hypot(row - pts[0].r, col - pts[0].c);
            out.push_back(r);
            continue;
        }
        r.min = std::numeric_limits<double>::infinity();
        r.max = 0.0;
        forEachSegment(pts, contour.closed(), [&](const Point2& a,
                                                  const Point2& b) {
            const std::vector<double> d =
                distancePs(row, col, a.r, a.c, b.r, b.c);
            r.min = std::min(r.min, d[0]);
            r.max = std::max(r.max, d[1]);
        });
        if (!std::isfinite(r.min))
            r.min = 0.0;
        out.push_back(r);
    }
    return out;
}

DistanceRange contourDistanceLine(const XldCont& contour, double row1,
                                  double col1, double row2, double col2)
{
    const std::vector<Point2> pts = pointsOf(contour);
    DistanceRange r;
    if (pts.empty())
        return r;
    if (pts.size() == 1)
    {
        r.min = r.max = distancePl(pts[0].r, pts[0].c, row1, col1, row2, col2);
        return r;
    }
    r.min = std::numeric_limits<double>::infinity();
    r.max = 0.0;
    forEachSegment(pts, contour.closed(), [&](const Point2& a,
                                              const Point2& b) {
        const std::vector<double> d =
            distanceSl(a.r, a.c, b.r, b.c, row1, col1, row2, col2);
        r.min = std::min(r.min, d[0]);
        r.max = std::max(r.max, d[1]);
    });
    if (!std::isfinite(r.min))
        r.min = 0.0;
    return r;
}

DistanceRange contourDistanceSegment(const XldCont& contour, double row1,
                                     double col1, double row2, double col2)
{
    const std::vector<Point2> pts = pointsOf(contour);
    DistanceRange r;
    if (pts.empty())
        return r;
    if (pts.size() == 1)
    {
        const std::vector<double> d =
            distancePs(pts[0].r, pts[0].c, row1, col1, row2, col2);
        r.min = d[0];
        r.max = d[1];
        return r;
    }
    r.min = std::numeric_limits<double>::infinity();
    r.max = 0.0;
    forEachSegment(pts, contour.closed(), [&](const Point2& a,
                                              const Point2& b) {
        const std::vector<double> d =
            distanceSs(a.r, a.c, b.r, b.c, row1, col1, row2, col2);
        r.min = std::min(r.min, d[0]);
        r.max = std::max(r.max, d[1]);
    });
    if (!std::isfinite(r.min))
        r.min = 0.0;
    return r;
}

} // namespace hv
