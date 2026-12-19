#include "xld_more_features.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace hv {

namespace {

const double kPi = 3.14159265358979323846;

double normalizeAngle(double a)
{
    a = std::fmod(a, 2.0 * kPi);
    if (a < 0.0)
        a += 2.0 * kPi;
    return a;
}

double normalizeSigned(double a)
{
    while (a > kPi)
        a -= 2.0 * kPi;
    while (a <= -kPi)
        a += 2.0 * kPi;
    return a;
}

void window(const XldCont& c, size_t i, int lookaround, size_t& start,
            size_t& end)
{
    const size_t n = c.size();
    end = std::min<size_t>(n - 1, i + size_t(lookaround));
    start = end > size_t(2 * lookaround)
                ? end - size_t(2 * lookaround)
                : 0;
}

double segmentAngle(double x1, double y1, double x2, double y2)
{
    return std::atan2(-(y2 - y1), x2 - x1);
}

double rangeAngle(const XldCont& c, size_t start, size_t end)
{
    return normalizeAngle(segmentAngle(c.x(start), c.y(start), c.x(end),
                                       c.y(end)));
}

double meanAngle(const XldCont& c, size_t start, size_t end)
{
    if (start == end)
        return 0.0;
    double sum = 0.0;
    double prev = 0.0;
    bool havePrev = false;
    for (size_t k = start; k < end; ++k)
    {
        double a = segmentAngle(c.x(k), c.y(k), c.x(k + 1), c.y(k + 1));
        if (havePrev)
            a = prev + normalizeSigned(a - prev);
        sum += a;
        prev = a;
        havePrev = true;
    }
    return normalizeAngle(sum / double(end - start));
}

double regressAngle(const XldCont& c, size_t start, size_t end)
{
    if (start >= end)
        return 0.0;
    double sx = 0.0, sy = 0.0;
    const size_t n = end - start + 1;
    for (size_t k = start; k <= end; ++k)
    {
        sx += c.x(k);
        sy += c.y(k);
    }
    const double cx = sx / double(n), cy = sy / double(n);
    double sxx = 0.0, syy = 0.0, sxy = 0.0;
    for (size_t k = start; k <= end; ++k)
    {
        const double dx = c.x(k) - cx, dy = c.y(k) - cy;
        sxx += dx * dx;
        syy += dy * dy;
        sxy += dx * dy;
    }
    double dirX = 1.0, dirY = 0.0;
    if (sxx + syy > 0.0)
    {
        const double theta = 0.5 * std::atan2(2.0 * sxy, sxx - syy);
        dirX = std::cos(theta);
        dirY = std::sin(theta);
    }
    const double chordX = double(c.x(end)) - double(c.x(start));
    const double chordY = double(c.y(end)) - double(c.y(start));
    if (dirX * chordX + dirY * chordY < 0.0)
    {
        dirX = -dirX;
        dirY = -dirY;
    }
    return normalizeAngle(std::atan2(-dirY, dirX));
}

} // namespace

std::vector<double> getContourAngleXld(const XldCont& contour,
                                       const std::string& angleMode,
                                       const std::string& calcMode,
                                       int lookaround)
{
    if (angleMode != "abs" && angleMode != "rel")
        throw std::invalid_argument("get_contour_angle_xld: invalid AngleMode");
    if (calcMode != "range" && calcMode != "mean" &&
        calcMode != "regress")
        throw std::invalid_argument("get_contour_angle_xld: invalid CalcMode");
    if (lookaround <= 0)
        throw std::invalid_argument(
            "get_contour_angle_xld: Lookaround must be > 0");
    const size_t n = contour.size();
    if (n < size_t(2 * lookaround + 2))
        throw std::invalid_argument(
            "get_contour_angle_xld: contour too short");
    std::vector<double> absAngles(n, 0.0);
    for (size_t i = 0; i < n; ++i)
    {
        size_t s = 0, e = 0;
        window(contour, i, lookaround, s, e);
        if (calcMode == "range")
            absAngles[i] = rangeAngle(contour, s, e);
        else if (calcMode == "mean")
            absAngles[i] = meanAngle(contour, s, e);
        else
            absAngles[i] = regressAngle(contour, s, e);
    }
    if (angleMode == "abs")
        return absAngles;
    std::vector<double> rel(n, 0.0);
    for (size_t i = 1; i < n; ++i)
        rel[i] = normalizeSigned(absAngles[i] - absAngles[i - 1]);
    return rel;
}

std::vector<XldRegressParams> getRegressParamsXld(
    const std::vector<XldCont>& contours)
{
    std::vector<XldRegressParams> out;
    out.reserve(contours.size());
    for (const XldCont& c : contours)
    {
        XldRegressParams r;
        r.length = int(c.size());
        const size_t n = c.size();
        if (n == 0)
        {
            out.push_back(r);
            continue;
        }
        double sx = 0.0, sy = 0.0;
        for (size_t i = 0; i < n; ++i)
        {
            sx += c.x(i);
            sy += c.y(i);
        }
        const double cx = sx / double(n), cy = sy / double(n);
        double sxx = 0.0, syy = 0.0, sxy = 0.0;
        for (size_t i = 0; i < n; ++i)
        {
            const double dx = c.x(i) - cx, dy = c.y(i) - cy;
            sxx += dx * dx;
            syy += dy * dy;
            sxy += dx * dy;
        }
        // Normal is the eigenvector of the smaller eigenvalue.
        const double theta = 0.5 * std::atan2(2.0 * sxy, sxx - syy);
        double nx = -std::sin(theta), ny = std::cos(theta);
        double d = nx * cx + ny * cy;
        if (d < 0.0)
        {
            nx = -nx;
            ny = -ny;
            d = -d;
        }
        r.nx = nx;
        r.ny = ny;
        r.dist = d;
        auto project = [&](double px, double py) {
            const double t = nx * px + ny * py - d;
            return std::pair<double, double>(px - t * nx, py - t * ny);
        };
        const auto fp = project(c.x(0), c.y(0));
        const auto lp = project(c.x(n - 1), c.y(n - 1));
        r.fpx = fp.first;
        r.fpy = fp.second;
        r.lpx = lp.first;
        r.lpy = lp.second;
        double sum = 0.0;
        std::vector<double> dists(n);
        for (size_t i = 0; i < n; ++i)
        {
            dists[i] = std::fabs(nx * c.x(i) + ny * c.y(i) - d);
            sum += dists[i];
        }
        r.mean = sum / double(n);
        if (n > 1)
        {
            double ss = 0.0;
            for (double v : dists)
                ss += (v - r.mean) * (v - r.mean);
            r.deviation = std::sqrt(ss / double(n - 1));
        }
        out.push_back(r);
    }
    return out;
}

std::vector<double> distRectangle2ContourPointsXld(
    const XldCont& contour, int clippingEndPoints, double row, double column,
    double phi, double length1, double length2)
{
    if (clippingEndPoints < 0)
        throw std::invalid_argument(
            "dist_rectangle2_contour_points_xld: negative clipping");
    if (!(length1 > 0.0 && length2 > 0.0))
        throw std::invalid_argument(
            "dist_rectangle2_contour_points_xld: invalid lengths");
    const size_t n = contour.size();
    const size_t clip = size_t(clippingEndPoints);
    if (2 * clip > n)
        return {};
    const double cphi = std::cos(phi), sphi = std::sin(phi);
    std::vector<double> out;
    out.reserve(n - 2 * clip);
    for (size_t i = clip; i + clip < n; ++i)
    {
        const double dx = double(contour.x(i)) - column;
        const double dy = double(contour.y(i)) - row;
        const double u = dx * cphi - dy * sphi;
        const double v = dx * sphi + dy * cphi;
        const double au = std::fabs(u), av = std::fabs(v);
        double dist = 0.0;
        if (au <= length1 && av <= length2)
            dist = std::min(length1 - au, length2 - av);
        else if (au > length1 && av > length2)
            dist = std::hypot(au - length1, av - length2);
        else if (au > length1)
            dist = au - length1;
        else
            dist = av - length2;
        out.push_back(dist);
    }
    return out;
}


namespace {

double ellipsePointDistanceUnsigned(double u, double v, double a, double b)
{
    if (b <= 0.0)
    {
        const double uu = std::max(-a, std::min(a, u));
        return std::hypot(u - uu, v);
    }
    auto dist2 = [&](double t) {
        const double dx = a * std::cos(t) - u;
        const double dy = b * std::sin(t) - v;
        return dx * dx + dy * dy;
    };
    constexpr int N = 360;
    constexpr double kTwoPi = 6.28318530717958647692;
    const double dt = kTwoPi / double(N);
    double best = std::numeric_limits<double>::infinity();
    bool anyMin = false;
    for (int i = 0; i < N; ++i)
    {
        const double f0 = dist2(i * dt);
        const double fm = dist2((i - 1) * dt);
        const double fp = dist2((i + 1) * dt);
        if (f0 <= fm && f0 <= fp)
        {
            anyMin = true;
            double lo = (i - 1) * dt, hi = (i + 1) * dt;
            const double gr = 0.6180339887498948482;
            double x1 = hi - gr * (hi - lo), x2 = lo + gr * (hi - lo);
            double f1 = dist2(x1), f2 = dist2(x2);
            for (int k = 0; k < 80; ++k)
            {
                if (f1 < f2)
                {
                    hi = x2;
                    x2 = x1;
                    f2 = f1;
                    x1 = hi - gr * (hi - lo);
                    f1 = dist2(x1);
                }
                else
                {
                    lo = x1;
                    x1 = x2;
                    f1 = f2;
                    x2 = lo + gr * (hi - lo);
                    f2 = dist2(x2);
                }
            }
            best = std::min(best, std::min(f1, f2));
        }
    }
    if (!anyMin)
    {
        // 退化情况下直接扫描整个区间。
        for (int i = 0; i <= N; ++i)
            best = std::min(best, dist2(i * dt));
    }
    return std::sqrt(std::max(0.0, best));
}

} // namespace

std::vector<double> distEllipseContourPointsXld(
    const XldCont& contour, const std::string& distanceMode,
    int clippingEndPoints, double row, double column, double phi,
    double radius1, double radius2)
{
    if (distanceMode != "unsigned" && distanceMode != "signed")
        throw std::invalid_argument(
            "dist_ellipse_contour_points_xld: invalid DistanceMode");
    if (clippingEndPoints < 0)
        throw std::invalid_argument(
            "dist_ellipse_contour_points_xld: negative clipping");
    if (!(radius1 > 0.0) || radius2 < 0.0 || radius2 > radius1)
        throw std::invalid_argument(
            "dist_ellipse_contour_points_xld: invalid radii");
    const size_t n = contour.size();
    const size_t clip = size_t(clippingEndPoints);
    if (2 * clip > n)
        return {};
    const double cphi = std::cos(phi), sphi = std::sin(phi);
    const bool signedMode = distanceMode == "signed";
    std::vector<double> out;
    out.reserve(n - 2 * clip);
    for (size_t i = clip; i + clip < n; ++i)
    {
        const double dx = double(contour.x(i)) - column;
        const double dy = double(contour.y(i)) - row;
        const double u = dx * cphi - dy * sphi;
        const double v = dx * sphi + dy * cphi;
        const double d = ellipsePointDistanceUnsigned(u, v, radius1, radius2);
        double sd = d;
        if (signedMode)
        {
            const double q = (u * u) / (radius1 * radius1) +
                             (radius2 > 0.0 ? (v * v) / (radius2 * radius2)
                                            : 0.0);
            if (q < 1.0)
                sd = -d;
        }
        out.push_back(sd);
    }
    return out;
}


namespace {

double ellipseLineDistance(double u, double v, double a, double b, double dx,
                           double dy)
{
    const double A = (dx * dx) / (a * a) + (dy * dy) / (b * b);
    const double B = 2.0 * ((u * dx) / (a * a) + (v * dy) / (b * b));
    const double C = (u * u) / (a * a) + (v * v) / (b * b) - 1.0;
    const double disc = B * B - 4.0 * A * C;
    if (disc < 0.0)
        return std::numeric_limits<double>::infinity();
    const double sq = std::sqrt(std::max(0.0, disc));
    const double t1 = (-B + sq) / (2.0 * A);
    const double t2 = (-B - sq) / (2.0 * A);
    return std::min(std::fabs(t1), std::fabs(t2));
}

double ellipseBisecDistance(double u, double v, double a, double b)
{
    const double c = std::sqrt(std::max(0.0, a * a - b * b));
    double d1 = std::hypot(u - c, v);
    double d2 = std::hypot(u + c, v);
    // 点恰在焦点上时角平分线无定义，退回几何距离。
    if (d1 < 1e-15 || d2 < 1e-15)
        return ellipsePointDistanceUnsigned(u, v, a, b);
    const double p1x = (u - c) / d1, p1y = v / d1;
    const double p2x = (u + c) / d2, p2y = v / d2;
    double dirs[2][2];
    int nd = 0;
    const double sx = p1x + p2x, sy = p1y + p2y;
    const double dx = p1x - p2x, dy = p1y - p2y;
    if (std::hypot(sx, sy) > 1e-14)
    {
        const double n = std::hypot(sx, sy);
        dirs[nd][0] = sx / n;
        dirs[nd][1] = sy / n;
        ++nd;
    }
    if (std::hypot(dx, dy) > 1e-14)
    {
        const double n = std::hypot(dx, dy);
        dirs[nd][0] = dx / n;
        dirs[nd][1] = dy / n;
        ++nd;
    }
    if (nd == 0)
        return ellipsePointDistanceUnsigned(u, v, a, b);
    if (nd == 1)
    {
        const double x = dirs[0][0], y = dirs[0][1];
        dirs[1][0] = -y;
        dirs[1][1] = x;
        nd = 2;
    }
    double best = std::numeric_limits<double>::infinity();
    for (int k = 0; k < nd; ++k)
        best = std::min(best, ellipseLineDistance(u, v, a, b, dirs[k][0],
                                                   dirs[k][1]));
    if (!std::isfinite(best))
        return ellipsePointDistanceUnsigned(u, v, a, b);
    return best;
}

double ellipsePointMeasure(double u, double v, double a, double b,
                           const std::string& mode)
{
    if (mode == "geometric")
        return ellipsePointDistanceUnsigned(u, v, a, b);
    if (mode == "algebraic")
        return std::fabs((u * u) / (a * a) + (v * v) / (b * b) - 1.0) * b;
    const double c = std::sqrt(std::max(0.0, a * a - b * b));
    if (mode == "focpoints")
    {
        const double d1 = std::hypot(u - c, v);
        const double d2 = std::hypot(u + c, v);
        return std::fabs(d1 + d2 - 2.0 * a);
    }
    if (mode == "bisec")
        return ellipseBisecDistance(u, v, a, b);
    throw std::invalid_argument("dist_ellipse_contour_xld: invalid Mode");
}

} // namespace

std::vector<EllipseContourDistance> distEllipseContourXld(
    const std::vector<XldCont>& contours, const std::string& mode,
    int maxNumPoints, int clippingEndPoints, double row, double column,
    double phi, double radius1, double radius2)
{
    if (mode != "geometric" && mode != "algebraic" &&
        mode != "focpoints" && mode != "bisec")
        throw std::invalid_argument("dist_ellipse_contour_xld: invalid Mode");
    if (maxNumPoints != -1 && maxNumPoints < 3)
        throw std::invalid_argument(
            "dist_ellipse_contour_xld: MaxNumPoints must be -1 or >= 3");
    if (clippingEndPoints < 0)
        throw std::invalid_argument(
            "dist_ellipse_contour_xld: negative clipping");
    if (!(radius1 > 0.0) || radius2 < 0.0 || radius2 > radius1)
        throw std::invalid_argument(
            "dist_ellipse_contour_xld: invalid radii");
    const double cphi = std::cos(phi), sphi = std::sin(phi);
    std::vector<EllipseContourDistance> out;
    out.reserve(contours.size());
    for (const XldCont& contour : contours)
    {
        const size_t n0 = contour.size();
        const size_t clip = size_t(clippingEndPoints);
        EllipseContourDistance r;
        if (2 * clip > n0)
        {
            out.push_back(r);
            continue;
        }
        const size_t n = n0 - 2 * clip;
        std::vector<size_t> indices;
        if (maxNumPoints == -1 || size_t(maxNumPoints) >= n)
        {
            indices.reserve(n);
            for (size_t i = 0; i < n; ++i)
                indices.push_back(clip + i);
        }
        else
        {
            indices.reserve(size_t(maxNumPoints));
            const double step =
                double(n - 1) / double(maxNumPoints - 1);
            for (int k = 0; k < maxNumPoints; ++k)
            {
                size_t idx = size_t(std::llround(double(k) * step));
                idx = std::min(idx, n - 1);
                indices.push_back(clip + idx);
            }
        }
        double sum = 0.0, sum2 = 0.0;
        double mn = std::numeric_limits<double>::infinity();
        double mx = -std::numeric_limits<double>::infinity();
        for (size_t idx : indices)
        {
            const double dx = double(contour.x(idx)) - column;
            const double dy = double(contour.y(idx)) - row;
            const double u = dx * cphi - dy * sphi;
            const double v = dx * sphi + dy * cphi;
            const double d = ellipsePointMeasure(u, v, radius1, radius2, mode);
            mn = std::min(mn, d);
            mx = std::max(mx, d);
            sum += d;
            sum2 += d * d;
        }
        const size_t m = indices.size();
        if (m > 0)
        {
            r.minDist = mn;
            r.maxDist = mx;
            r.avgDist = sum / double(m);
            if (m > 1)
            {
                const double var =
                    (sum2 - double(m) * r.avgDist * r.avgDist) /
                    double(m - 1);
                r.sigmaDist = std::sqrt(std::max(0.0, var));
            }
        }
        out.push_back(r);
    }
    return out;
}

} // namespace hv
