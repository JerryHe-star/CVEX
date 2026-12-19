#include "xld_moments_any.h"

#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

namespace hv {

namespace {

double ipow(double x, int n)
{
    double r = 1.0;
    for (int i = 0; i < n; ++i)
        r *= x;
    return r;
}

double choose(int n, int k)
{
    if (k < 0 || k > n)
        return 0.0;
    double r = 1.0;
    for (int i = 1; i <= k; ++i)
        r = r * double(n - k + i) / double(i);
    return r;
}

void validate(const std::string& mode, const std::vector<int>& p,
              const std::vector<int>& q,
              const std::vector<XldMomentFrame>& frames, size_t contours)
{
    if (mode != "unnormalized" && mode != "unnormalized_central" &&
        mode != "normalized" && mode != "central")
        throw std::invalid_argument("moments_any: invalid Mode");
    if (p.empty() || p.size() != q.size())
        throw std::invalid_argument("moments_any: P/Q must be non-empty and equal length");
    for (int v : p)
        if (v < 0)
            throw std::invalid_argument("moments_any: negative P");
    for (int v : q)
        if (v < 0)
            throw std::invalid_argument("moments_any: negative Q");
    if (frames.size() != contours)
        throw std::invalid_argument("moments_any: frame count mismatch");
}

// Area moment M(p,q)=∫ row^p col^q dA for a contour/polygon using Green's
// theorem. Coordinates are (x=col,y=row). `pointOrder` is HALCON's point
// order; the signed contour integral is corrected accordingly.
double areaMoment(const XldCont& c, int p, int q, double centerRow,
                  double centerCol, const std::string& pointOrder)
{
    const size_t n = c.size();
    if (n < 3)
        return 0.0;
    double sum = 0.0;
    for (size_t i = 0; i < n; ++i)
    {
        const size_t j = (i + 1) % n;
        const double x0 = double(c.x(i)) - centerCol;
        const double y0 = double(c.y(i)) - centerRow;
        const double x1 = double(c.x(j)) - centerCol;
        const double y1 = double(c.y(j)) - centerRow;
        const double dx = x1 - x0, dy = y1 - y0;
        double edge = 0.0;
        for (int a = 0; a <= p; ++a)
        {
            const double yterm =
                choose(p, a) * ipow(y0, p - a) * ipow(dy, a);
            for (int b = 0; b <= q + 1; ++b)
            {
                const double xterm =
                    choose(q + 1, b) * ipow(x0, q + 1 - b) * ipow(dx, b);
                edge += yterm * xterm / double(a + b + 1);
            }
        }
        edge *= dy / double(q + 1);
        sum += edge;
    }
    // HALCON's point-order sign is opposite to the standard (x=col,y=row)
    // orientation used by the contour integral above.
    return pointOrder == "positive" ? -sum : sum;
}

std::vector<double> momentsForContour(
    const XldCont& c, const std::string& mode, const XldMomentFrame& frame,
    const std::vector<int>& p, const std::vector<int>& q, bool area,
    const std::vector<std::pair<double, double>>& points)
{
    std::vector<double> out;
    out.reserve(p.size());
    const double cx = frame.centerCol, cy = frame.centerRow;
    for (size_t k = 0; k < p.size(); ++k)
    {
        double value = 0.0;
        if (area)
        {
            if (mode == "unnormalized" || mode == "normalized")
                value = areaMoment(c, p[k], q[k], 0.0, 0.0,
                                   frame.pointOrder);
            else
                value = areaMoment(c, p[k], q[k], cy, cx,
                                   frame.pointOrder);
        }
        else
        {
            const bool central =
                mode == "unnormalized_central" || mode == "central";
            for (const auto& pt : points)
            {
                const double r = (central ? pt.first - cy : pt.first);
                const double col = (central ? pt.second - cx : pt.second);
                value += ipow(r, p[k]) * ipow(col, q[k]);
            }
        }
        if (mode == "normalized" || mode == "central")
        {
            if (!(frame.area > 0.0))
                throw std::invalid_argument("moments_any: Area must be > 0");
            value /= frame.area;
        }
        out.push_back(value);
    }
    return out;
}

std::vector<std::pair<double, double>> pointList(const XldCont& c)
{
    std::vector<std::pair<double, double>> pts;
    const size_t n = c.size();
    if (n == 0)
        return pts;
    size_t count = n;
    if (n > 1 && c.x(0) == c.x(n - 1) && c.y(0) == c.y(n - 1))
        --count;
    pts.reserve(count);
    for (size_t i = 0; i < count; ++i)
        pts.emplace_back(double(c.y(i)), double(c.x(i)));
    return pts;
}

} // namespace

std::vector<double> momentsAnyXld(
    const std::vector<XldCont>& contours, const std::string& mode,
    const std::vector<XldMomentFrame>& frames, const std::vector<int>& p,
    const std::vector<int>& q)
{
    validate(mode, p, q, frames, contours.size());
    std::vector<double> out;
    for (size_t i = 0; i < contours.size(); ++i)
    {
        const std::vector<double> v =
            momentsForContour(contours[i], mode, frames[i], p, q, true, {});
        out.insert(out.end(), v.begin(), v.end());
    }
    return out;
}

std::vector<double> momentsAnyPointsXld(
    const std::vector<XldCont>& contours, const std::string& mode,
    const std::vector<XldMomentFrame>& frames, const std::vector<int>& p,
    const std::vector<int>& q)
{
    validate(mode, p, q, frames, contours.size());
    std::vector<double> out;
    for (size_t i = 0; i < contours.size(); ++i)
    {
        const std::vector<std::pair<double, double>> pts =
            pointList(contours[i]);
        const std::vector<double> v = momentsForContour(
            contours[i], mode, frames[i], p, q, false, pts);
        out.insert(out.end(), v.begin(), v.end());
    }
    return out;
}

} // namespace hv
