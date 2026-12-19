#include "contour_intersections.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <stdexcept>
#include <string>
#include <vector>

namespace hv {

namespace {

void forEachSegment(const XldCont& c,
                    const std::function<void(double, double, double, double)>& fn)
{
    const size_t n = c.size();
    if (n < 2)
        return;
    for (size_t i = 0; i + 1 < n; ++i)
        fn(c.y(i), c.x(i), c.y(i + 1), c.x(i + 1));
    if (c.closed() && (c.x(0) != c.x(n - 1) || c.y(0) != c.y(n - 1)))
        fn(c.y(n - 1), c.x(n - 1), c.y(0), c.x(0));
}

void addUnique(std::vector<std::pair<double, double>>& pts, double r, double c)
{
    for (const auto& p : pts)
        if (std::fabs(p.first - r) <= 1e-9 &&
            std::fabs(p.second - c) <= 1e-9)
            return;
    pts.emplace_back(r, c);
}

void sortPoints(std::vector<std::pair<double, double>>& pts)
{
    std::sort(pts.begin(), pts.end(),
              [](const std::pair<double, double>& a,
                 const std::pair<double, double>& b) {
                  if (std::fabs(a.second - b.second) > 1e-9)
                      return a.second < b.second;
                  return a.first < b.first;
              });
}

GeometryIntersectionResult makeResult(
    std::vector<std::pair<double, double>>& pts, bool overlap)
{
    sortPoints(pts);
    GeometryIntersectionResult out;
    for (const auto& p : pts)
    {
        out.rows.push_back(p.first);
        out.columns.push_back(p.second);
    }
    out.isOverlapping = overlap;
    return out;
}

} // namespace

GeometryIntersectionResult intersectionLineContourXld(
    const std::vector<XldCont>& contours, double lineRow1, double lineCol1,
    double lineRow2, double lineCol2)
{
    std::vector<std::pair<double, double>> pts;
    bool overlap = false;
    const double dr = lineRow2 - lineRow1, dc = lineCol2 - lineCol1;
    if (std::hypot(dr, dc) < 1e-18)
        throw std::invalid_argument(
            "intersection_line_contour_xld: degenerate line");
    for (const XldCont& c : contours)
        forEachSegment(c, [&](double r1, double c1, double r2, double c2) {
            const GeometryIntersectionResult r = intersectionSegmentLine(
                r1, c1, r2, c2, lineRow1, lineCol1, lineRow2, lineCol2);
            overlap = overlap || r.isOverlapping;
            for (size_t i = 0; i < r.rows.size(); ++i)
                addUnique(pts, r.rows[i], r.columns[i]);
        });
    return makeResult(pts, overlap);
}

GeometryIntersectionResult intersectionSegmentContourXld(
    const std::vector<XldCont>& contours, double segRow1, double segCol1,
    double segRow2, double segCol2)
{
    std::vector<std::pair<double, double>> pts;
    bool overlap = false;
    for (const XldCont& c : contours)
        forEachSegment(c, [&](double r1, double c1, double r2, double c2) {
            const GeometryIntersectionResult r = intersectionSegments(
                r1, c1, r2, c2, segRow1, segCol1, segRow2, segCol2);
            overlap = overlap || r.isOverlapping;
            for (size_t i = 0; i < r.rows.size(); ++i)
                addUnique(pts, r.rows[i], r.columns[i]);
        });
    return makeResult(pts, overlap);
}

GeometryIntersectionResult intersectionCircleContourXld(
    const std::vector<XldCont>& contours, double circleRow, double circleCol,
    double circleRadius, double startPhi, double endPhi,
    const std::string& pointOrder)
{
    std::vector<std::pair<double, double>> pts;
    for (const XldCont& c : contours)
        forEachSegment(c, [&](double r1, double c1, double r2, double c2) {
            const GeometryIntersectionResult r =
                intersectionSegmentCircle(r1, c1, r2, c2, circleRow,
                                          circleCol, circleRadius, startPhi,
                                          endPhi, pointOrder);
            for (size_t i = 0; i < r.rows.size(); ++i)
                addUnique(pts, r.rows[i], r.columns[i]);
        });
    return makeResult(pts, false);
}

} // namespace hv
