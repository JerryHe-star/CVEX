#include "region_polygon.h"

#include "contour.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace hv {

namespace {

double segmentDistance(double ax, double ay, double bx, double by, double px,
                       double py)
{
    const double dx = bx - ax, dy = by - ay;
    const double len2 = dx * dx + dy * dy;
    if (len2 <= 1e-30)
        return std::hypot(px - ax, py - ay);
    double t = ((px - ax) * dx + (py - ay) * dy) / len2;
    if (t < 0.0)
        t = 0.0;
    else if (t > 1.0)
        t = 1.0;
    const double qx = ax + t * dx, qy = ay + t * dy;
    return std::hypot(px - qx, py - qy);
}

void rdpMark(const std::vector<double>& xs, const std::vector<double>& ys,
             int a, int b, double alpha, std::vector<char>& keep)
{
    if (b <= a + 1)
        return;
    double best = -1.0;
    int idx = -1;
    for (int i = a + 1; i < b; ++i)
    {
        const double d =
            segmentDistance(xs[size_t(a)], ys[size_t(a)], xs[size_t(b)],
                            ys[size_t(b)], xs[size_t(i)], ys[size_t(i)]);
        if (d > best)
        {
            best = d;
            idx = i;
        }
    }
    if (idx >= 0 && best > alpha)
    {
        keep[size_t(idx)] = 1;
        rdpMark(xs, ys, a, idx, alpha, keep);
        rdpMark(xs, ys, idx, b, alpha, keep);
    }
}

} // namespace

std::vector<cv::Point2i> getRegionPolygon(const Region& region,
                                          double tolerance)
{
    if (tolerance < 0.0)
        throw std::invalid_argument("get_region_polygon: Tolerance < 0");
    const std::vector<cv::Point2i> chain = regionContour(region);
    if (chain.size() < 2)
        return chain;
    std::vector<double> xs, ys;
    xs.reserve(chain.size());
    ys.reserve(chain.size());
    for (const cv::Point2i& p : chain)
    {
        if (!xs.empty() && xs.back() == p.x && ys.back() == p.y)
            continue;
        xs.push_back(p.x);
        ys.push_back(p.y);
    }
    bool closed = xs.size() >= 2 && xs.front() == xs.back() &&
                  ys.front() == ys.back();
    if (closed)
    {
        xs.pop_back();
        ys.pop_back();
    }
    const int n = int(xs.size());
    std::vector<cv::Point2i> out;
    if (n == 0)
        return out;
    if (n == 1)
    {
        out.emplace_back(int(std::lround(xs[0])), int(std::lround(ys[0])));
        return out;
    }
    if (!closed)
    {
        std::vector<char> keep(size_t(n), 0);
        keep[0] = keep[size_t(n - 1)] = 1;
        rdpMark(xs, ys, 0, n - 1, tolerance, keep);
        for (int i = 0; i < n; ++i)
            if (keep[size_t(i)])
                out.emplace_back(int(std::lround(xs[size_t(i)])),
                                 int(std::lround(ys[size_t(i)])));
        return out;
    }
    int split = -1;
    double best = -1.0;
    for (int i = 1; i < n; ++i)
    {
        const double d = std::hypot(xs[size_t(i)] - xs[0],
                                    ys[size_t(i)] - ys[0]);
        if (d > best)
        {
            best = d;
            split = i;
        }
    }
    std::vector<double> x2(xs), y2(ys);
    x2.push_back(xs[0]);
    y2.push_back(ys[0]);
    std::vector<char> keep1(size_t(split + 1), 0);
    keep1[0] = keep1[size_t(split)] = 1;
    rdpMark(xs, ys, 0, split, tolerance, keep1);
    std::vector<char> keep2(size_t(n + 1), 0);
    keep2[size_t(split)] = keep2[size_t(n)] = 1;
    rdpMark(x2, y2, split, n, tolerance, keep2);
    for (int i = 0; i <= split; ++i)
        if (keep1[size_t(i)])
            out.emplace_back(int(std::lround(xs[size_t(i)])),
                             int(std::lround(ys[size_t(i)])));
    for (int i = split + 1; i <= n; ++i)
        if (keep2[size_t(i)])
            out.emplace_back(int(std::lround(x2[size_t(i)])),
                             int(std::lround(y2[size_t(i)])));
    return out;
}

} // namespace hv
