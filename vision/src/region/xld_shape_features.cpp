#include "xld_shape_features.h"

#include "geometry.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <random>
#include <utility>
#include <vector>

namespace hv {

namespace {

const double kPi = 3.14159265358979323846;

double normalizeHalfPiInclusive(double a)
{
    while (a < -0.5 * kPi)
        a += kPi;
    while (a > 0.5 * kPi)
        a -= kPi;
    return a;
}

bool endpointsEqual(const XldCont& c)
{
    const size_t n = c.size();
    if (n < 2)
        return false;
    return c.x(0) == c.x(n - 1) && c.y(0) == c.y(n - 1);
}

std::vector<cv::Point2d> pointsOf(const XldCont& c, bool dropClosedDuplicate)
{
    std::vector<cv::Point2d> pts;
    size_t n = c.size();
    if (dropClosedDuplicate && endpointsEqual(c) && n >= 2)
        --n;
    pts.reserve(n);
    for (size_t i = 0; i < n; ++i)
        pts.emplace_back(static_cast<double>(c.x(i)),
                         static_cast<double>(c.y(i)));
    return pts;
}

struct PointMoments
{
    double meanX = 0.0;
    double meanY = 0.0;
    double mxx = 0.0;
    double myy = 0.0;
    double mxy = 0.0;
    size_t n = 0;
};

PointMoments pointMoments(const std::vector<cv::Point2d>& pts)
{
    PointMoments m;
    m.n = pts.size();
    if (m.n == 0)
        return m;
    double sx = 0.0, sy = 0.0;
    for (const cv::Point2d& p : pts)
    {
        sx += p.x;
        sy += p.y;
    }
    m.meanX = sx / double(m.n);
    m.meanY = sy / double(m.n);
    for (const cv::Point2d& p : pts)
    {
        const double dx = p.x - m.meanX;
        const double dy = p.y - m.meanY;
        m.mxx += dx * dx;
        m.myy += dy * dy;
        m.mxy += dx * dy;
    }
    m.mxx /= double(m.n);
    m.myy /= double(m.n);
    m.mxy /= double(m.n);
    return m;
}

void ellipseFromMoments(double mxx, double myy, double mxy, double& ra,
                        double& rb, double& phi)
{
    const double tr = mxx + myy;
    const double diff = mxx - myy;
    const double disc = std::sqrt(diff * diff + 4.0 * mxy * mxy);
    const double lmax = 0.5 * (tr + disc);
    const double lmin = 0.5 * (tr - disc);
    ra = 2.0 * std::sqrt(std::max(0.0, lmax));
    rb = 2.0 * std::sqrt(std::max(0.0, lmin));
    phi = normalizeHalfPiInclusive(-0.5 * std::atan2(2.0 * mxy, diff));
}

struct AreaMoments
{
    bool valid = false;
    double area = 0.0;
    double cx = 0.0;
    double cy = 0.0;
    double mxx = 0.0;
    double myy = 0.0;
    double mxy = 0.0;
};

AreaMoments areaMoments(const XldCont& c)
{
    AreaMoments r;
    const std::vector<cv::Point2d> pts = pointsOf(c, true);
    const size_t n = pts.size();
    if (n < 3)
        return r;
    double a2 = 0.0, sx = 0.0, sy = 0.0;
    for (size_t i = 0; i < n; ++i)
    {
        const size_t j = (i + 1) % n;
        const double cross = pts[i].x * pts[j].y - pts[j].x * pts[i].y;
        a2 += cross;
        sx += (pts[i].x + pts[j].x) * cross;
        sy += (pts[i].y + pts[j].y) * cross;
    }
    if (std::fabs(a2) < 1e-30)
        return r;
    const double A = 0.5 * a2;
    const double cx = sx / (6.0 * A);
    const double cy = sy / (6.0 * A);
    double ixx = 0.0, iyy = 0.0, ixy = 0.0;
    for (size_t i = 0; i < n; ++i)
    {
        const size_t j = (i + 1) % n;
        const double x0 = pts[i].x - cx, y0 = pts[i].y - cy;
        const double x1 = pts[j].x - cx, y1 = pts[j].y - cy;
        const double cross = x0 * y1 - x1 * y0;
        ixx += (x0 * x0 + x0 * x1 + x1 * x1) * cross;
        iyy += (y0 * y0 + y0 * y1 + y1 * y1) * cross;
        ixy += (2.0 * x0 * y0 + x0 * y1 + x1 * y0 + 2.0 * x1 * y1) * cross;
    }
    ixx /= 12.0;
    iyy /= 12.0;
    ixy /= 24.0;
    r.area = std::fabs(A);
    r.cx = cx;
    r.cy = cy;
    r.mxx = ixx / A;
    r.myy = iyy / A;
    r.mxy = ixy / A;
    r.valid = true;
    return r;
}

double cross(const cv::Point2d& o, const cv::Point2d& a,
             const cv::Point2d& b)
{
    return (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);
}

std::vector<cv::Point2d> convexHull(std::vector<cv::Point2d> pts)
{
    std::sort(pts.begin(), pts.end(),
              [](const cv::Point2d& a, const cv::Point2d& b) {
                  return a.x < b.x || (a.x == b.x && a.y < b.y);
              });
    pts.erase(std::unique(pts.begin(), pts.end()), pts.end());
    if (pts.size() <= 2)
        return pts;
    std::vector<cv::Point2d> hull(2 * pts.size());
    size_t k = 0;
    for (size_t i = 0; i < pts.size(); ++i)
    {
        while (k >= 2 && cross(hull[k - 2], hull[k - 1], pts[i]) <= 0.0)
            --k;
        hull[k++] = pts[i];
    }
    for (size_t i = pts.size() - 1, t = k + 1; i > 0; --i)
    {
        while (k >= t && cross(hull[k - 2], hull[k - 1], pts[i - 1]) <= 0.0)
            --k;
        hull[k++] = pts[i - 1];
    }
    hull.resize(k > 0 ? k - 1 : 0);
    return hull;
}

double polygonArea(const std::vector<cv::Point2d>& pts)
{
    if (pts.size() < 3)
        return 0.0;
    double a2 = 0.0;
    for (size_t i = 0; i < pts.size(); ++i)
    {
        const size_t j = (i + 1) % pts.size();
        a2 += pts[i].x * pts[j].y - pts[j].x * pts[i].y;
    }
    return std::fabs(a2) * 0.5;
}

struct Circle
{
    double x = 0.0;
    double y = 0.0;
    double r = -1.0;
};

bool contains(const Circle& c, const cv::Point2d& p)
{
    if (c.r < 0.0)
        return false;
    const double dx = p.x - c.x;
    const double dy = p.y - c.y;
    const double dist2 = dx * dx + dy * dy;
    const double r2 = c.r * c.r;
    return dist2 <= r2 + 1e-9 * std::max(1.0, r2);
}

Circle circleFromTwo(const cv::Point2d& a, const cv::Point2d& b)
{
    Circle c;
    c.x = 0.5 * (a.x + b.x);
    c.y = 0.5 * (a.y + b.y);
    c.r = 0.5 * std::hypot(a.x - b.x, a.y - b.y);
    return c;
}

Circle circleFromThree(const cv::Point2d& a, const cv::Point2d& b,
                       const cv::Point2d& c)
{
    const double d = 2.0 * (a.x * (b.y - c.y) + b.x * (c.y - a.y) +
                            c.x * (a.y - b.y));
    if (std::fabs(d) < 1e-12)
    {
        const double dab = std::hypot(a.x - b.x, a.y - b.y);
        const double dac = std::hypot(a.x - c.x, a.y - c.y);
        const double dbc = std::hypot(b.x - c.x, b.y - c.y);
        if (dab >= dac && dab >= dbc)
            return circleFromTwo(a, b);
        if (dac >= dab && dac >= dbc)
            return circleFromTwo(a, c);
        return circleFromTwo(b, c);
    }
    const double a2 = a.x * a.x + a.y * a.y;
    const double b2 = b.x * b.x + b.y * b.y;
    const double c2 = c.x * c.x + c.y * c.y;
    Circle r;
    r.x = (a2 * (b.y - c.y) + b2 * (c.y - a.y) + c2 * (a.y - b.y)) / d;
    r.y = (a2 * (c.x - b.x) + b2 * (a.x - c.x) + c2 * (b.x - a.x)) / d;
    r.r = std::hypot(r.x - a.x, r.y - a.y);
    return r;
}

Circle minimumEnclosingCircle(std::vector<cv::Point2d> pts)
{
    if (pts.empty())
        return Circle();
    std::mt19937 rng(12345u);
    std::shuffle(pts.begin(), pts.end(), rng);
    Circle c{pts[0].x, pts[0].y, 0.0};
    for (size_t i = 1; i < pts.size(); ++i)
    {
        if (contains(c, pts[i]))
            continue;
        c = Circle{pts[i].x, pts[i].y, 0.0};
        for (size_t j = 0; j < i; ++j)
        {
            if (contains(c, pts[j]))
                continue;
            c = circleFromTwo(pts[i], pts[j]);
            for (size_t k = 0; k < j; ++k)
            {
                if (contains(c, pts[k]))
                    continue;
                c = circleFromThree(pts[i], pts[j], pts[k]);
            }
        }
    }
    return c;
}

bool onSegment(const cv::Point2d& a, const cv::Point2d& b,
               const cv::Point2d& p)
{
    const double eps = 1e-9;
    return p.x >= std::min(a.x, b.x) - eps &&
           p.x <= std::max(a.x, b.x) + eps &&
           p.y >= std::min(a.y, b.y) - eps &&
           p.y <= std::max(a.y, b.y) + eps;
}

bool segmentsIntersect(const cv::Point2d& a, const cv::Point2d& b,
                       const cv::Point2d& c, const cv::Point2d& d)
{
    const double eps = 1e-9;
    const double o1 = cross(a, b, c);
    const double o2 = cross(a, b, d);
    const double o3 = cross(c, d, a);
    const double o4 = cross(c, d, b);
    const auto opposite = [&](double x, double y) {
        return (x > eps && y < -eps) || (x < -eps && y > eps);
    };
    if (opposite(o1, o2) && opposite(o3, o4))
        return true;
    if (std::fabs(o1) <= eps && onSegment(a, b, c))
        return true;
    if (std::fabs(o2) <= eps && onSegment(a, b, d))
        return true;
    if (std::fabs(o3) <= eps && onSegment(c, d, a))
        return true;
    if (std::fabs(o4) <= eps && onSegment(c, d, b))
        return true;
    return false;
}

bool contourSelfIntersects(const XldCont& c, bool closeXld)
{
    const size_t n0 = c.size();
    if (n0 < 2)
        return false;
    bool closed = endpointsEqual(c);
    std::vector<cv::Point2d> pts;
    pts.reserve(n0 + 1);
    for (size_t i = 0; i < n0; ++i)
    {
        const cv::Point2d p(static_cast<double>(c.x(i)),
                            static_cast<double>(c.y(i)));
        if (!pts.empty() && p.x == pts.back().x && p.y == pts.back().y)
            continue;
        pts.push_back(p);
    }
    if (closeXld && !closed)
    {
        pts.push_back(pts.front());
        closed = true;
    }
    if (pts.size() < 2)
        return false;
    const size_t m = pts.size() - 1;
    for (size_t i = 0; i < m; ++i)
    {
        const cv::Point2d& a = pts[i];
        const cv::Point2d& b = pts[i + 1];
        if (a.x == b.x && a.y == b.y)
            continue;
        for (size_t j = i + 1; j < m; ++j)
        {
            if (j == i + 1)
                continue;
            if (closed && i == 0 && j == m - 1)
                continue;
            const cv::Point2d& c2 = pts[j];
            const cv::Point2d& d = pts[j + 1];
            if (c2.x == d.x && c2.y == d.y)
                continue;
            if (segmentsIntersect(a, b, c2, d))
                return true;
        }
    }
    return false;
}

} // namespace

std::vector<EllipticAxisXldResult> ellipticAxisPointsXld(
    const std::vector<XldCont>& contours)
{
    std::vector<EllipticAxisXldResult> out;
    out.reserve(contours.size());
    for (const XldCont& c : contours)
    {
        EllipticAxisXldResult r{0.0, 0.0, 0.0};
        const PointMoments m = pointMoments(pointsOf(c, true));
        if (m.n >= 2)
            ellipseFromMoments(m.mxx, m.myy, m.mxy, r.ra, r.rb, r.phi);
        out.push_back(r);
    }
    return out;
}

std::vector<double> orientationPointsXld(
    const std::vector<XldCont>& contours)
{
    std::vector<double> out;
    out.reserve(contours.size());
    for (const XldCont& c : contours)
    {
        const std::vector<cv::Point2d> pts = pointsOf(c, true);
        if (pts.size() < 2)
        {
            out.push_back(0.0);
            continue;
        }
        if (pts.size() == 2)
        {
            const double dx = pts[1].x - pts[0].x;
            const double dy = pts[1].y - pts[0].y;
            out.push_back(normalizeHalfPiInclusive(std::atan2(-dy, dx)));
            continue;
        }
        const PointMoments m = pointMoments(pts);
        double ra = 0.0, rb = 0.0, phi = 0.0;
        ellipseFromMoments(m.mxx, m.myy, m.mxy, ra, rb, phi);
        // The farthest point disambiguates the axis direction (HALCON adds pi
        // when it lies in the half-plane behind the vector represented by Phi).
        double best = -1.0;
        cv::Point2d far = pts[0];
        for (const cv::Point2d& p : pts)
        {
            const double dx = p.x - m.meanX;
            const double dy = p.y - m.meanY;
            const double d = dx * dx + dy * dy;
            if (d > best)
            {
                best = d;
                far = p;
            }
        }
        const double vx = std::cos(phi);
        const double vy = -std::sin(phi);
        const double dot = (far.x - m.meanX) * vx + (far.y - m.meanY) * vy;
        if (dot < 0.0)
            phi += kPi;
        out.push_back(phi);
    }
    return out;
}

std::vector<double> eccentricityPointsXld(
    const std::vector<XldCont>& contours)
{
    const std::vector<EllipticAxisXldResult> axes =
        ellipticAxisPointsXld(contours);
    std::vector<double> out;
    out.reserve(axes.size());
    for (const EllipticAxisXldResult& a : axes)
        out.push_back(a.rb > 0.0 ? a.ra / a.rb : 0.0);
    return out;
}

std::vector<EllipticAxisXldResult> ellipticAxisXld(
    const std::vector<XldCont>& contours)
{
    std::vector<EllipticAxisXldResult> out;
    out.reserve(contours.size());
    for (const XldCont& c : contours)
    {
        EllipticAxisXldResult r{0.0, 0.0, 0.0};
        const AreaMoments m = areaMoments(c);
        if (m.valid)
            ellipseFromMoments(m.mxx, m.myy, m.mxy, r.ra, r.rb, r.phi);
        out.push_back(r);
    }
    return out;
}

std::vector<EccentricityXldResult> eccentricityXld(
    const std::vector<XldCont>& contours)
{
    std::vector<EccentricityXldResult> out;
    out.reserve(contours.size());
    for (const XldCont& c : contours)
    {
        EccentricityXldResult r{0.0, 0.0, 0.0};
        const AreaMoments m = areaMoments(c);
        if (m.valid && m.area > 0.0)
        {
            double ra = 0.0, rb = 0.0, phi = 0.0;
            ellipseFromMoments(m.mxx, m.myy, m.mxy, ra, rb, phi);
            r.anisometry = rb > 0.0 ? ra / rb : 0.0;
            r.bulkiness = kPi * ra * rb / m.area;
            r.structureFactor = r.anisometry * r.bulkiness - 1.0;
        }
        out.push_back(r);
    }
    return out;
}

std::vector<HeightWidthRatioXldResult> heightWidthRatioXld(
    const std::vector<XldCont>& contours)
{
    std::vector<HeightWidthRatioXldResult> out;
    out.reserve(contours.size());
    for (const XldCont& c : contours)
    {
        HeightWidthRatioXldResult r{0.0, 0.0, 0.0};
        if (!c.empty())
        {
            double rmin = c.y(0), rmax = c.y(0);
            double cmin = c.x(0), cmax = c.x(0);
            for (size_t i = 1; i < c.size(); ++i)
            {
                rmin = std::min(rmin, double(c.y(i)));
                rmax = std::max(rmax, double(c.y(i)));
                cmin = std::min(cmin, double(c.x(i)));
                cmax = std::max(cmax, double(c.x(i)));
            }
            r.height = rmax - rmin;
            r.width = cmax - cmin;
            r.ratio = r.width != 0.0 ? r.height / r.width : 0.0;
        }
        out.push_back(r);
    }
    return out;
}

std::vector<double> convexityXld(const std::vector<XldCont>& contours)
{
    std::vector<double> out;
    out.reserve(contours.size());
    for (const XldCont& c : contours)
    {
        const AreaMoments m = areaMoments(c);
        const std::vector<cv::Point2d> hull =
            convexHull(pointsOf(c, true));
        const double hullArea = polygonArea(hull);
        out.push_back(m.valid && hullArea > 0.0 ? m.area / hullArea : 0.0);
    }
    return out;
}

std::vector<SmallestCircleXldResult> smallestCircleXld(
    const std::vector<XldCont>& contours)
{
    std::vector<SmallestCircleXldResult> out;
    out.reserve(contours.size());
    for (const XldCont& c : contours)
    {
        SmallestCircleXldResult r{0.0, 0.0, 0.0};
        const std::vector<cv::Point2d> pts = pointsOf(c, true);
        if (!pts.empty())
        {
            const Circle circle = minimumEnclosingCircle(pts);
            r.row = circle.y;
            r.column = circle.x;
            r.radius = circle.r;
        }
        out.push_back(r);
    }
    return out;
}

std::vector<DiameterXldResult> diameterXld(
    const std::vector<XldCont>& contours)
{
    std::vector<DiameterXldResult> out;
    out.reserve(contours.size());
    for (const XldCont& c : contours)
    {
        DiameterXldResult r{0.0, 0.0, 0.0, 0.0, 0.0};
        const std::vector<cv::Point2d> pts = pointsOf(c, true);
        if (pts.size() >= 2)
        {
            const std::vector<cv::Point2d> hull = convexHull(pts);
            cv::Point2d bestA = hull[0], bestB = hull[1];
            double best = -1.0;
            for (size_t i = 0; i < hull.size(); ++i)
                for (size_t j = i + 1; j < hull.size(); ++j)
                {
                    const double d = std::hypot(hull[i].x - hull[j].x,
                                                hull[i].y - hull[j].y);
                    if (d > best)
                    {
                        best = d;
                        bestA = hull[i];
                        bestB = hull[j];
                    }
                }
            if (best < 0.0)
                best = 0.0;
            // HALCON reports the diameter endpoints with increasing column,
            // then increasing row.
            if (bestA.x > bestB.x ||
                (bestA.x == bestB.x && bestA.y > bestB.y))
                std::swap(bestA, bestB);
            r.row1 = bestA.y;
            r.column1 = bestA.x;
            r.row2 = bestB.y;
            r.column2 = bestB.x;
            r.diameter = best;
        }
        out.push_back(r);
    }
    return out;
}

std::vector<int> testSelfIntersectionXld(const std::vector<XldCont>& contours,
                                         bool closeXld)
{
    std::vector<int> out;
    out.reserve(contours.size());
    for (const XldCont& c : contours)
        out.push_back(contourSelfIntersects(c, closeXld) ? 1 : 0);
    return out;
}

std::vector<MomentsXldResult> momentsXld(
    const std::vector<XldCont>& contours)
{
    std::vector<MomentsXldResult> out;
    out.reserve(contours.size());
    for (const XldCont& c : contours)
    {
        MomentsXldResult r;
        const AreaMoments m = areaMoments(c);
        if (m.valid && m.area > 0.0)
        {
            r.m11 = m.area * m.mxy;
            r.m20 = m.area * m.myy;
            r.m02 = m.area * m.mxx;
        }
        out.push_back(r);
    }
    return out;
}

std::vector<MomentsXldResult> momentsPointsXld(
    const std::vector<XldCont>& contours)
{
    std::vector<MomentsXldResult> out;
    out.reserve(contours.size());
    for (const XldCont& c : contours)
    {
        MomentsXldResult r;
        const std::vector<cv::Point2d> pts = pointsOf(c, true);
        if (!pts.empty())
        {
            double sr = 0.0, sc = 0.0;
            for (const cv::Point2d& p : pts)
            {
                sr += p.y;
                sc += p.x;
            }
            const double mr = sr / double(pts.size());
            const double mc = sc / double(pts.size());
            for (const cv::Point2d& p : pts)
            {
                const double dr = p.y - mr;
                const double dc = p.x - mc;
                r.m11 += dr * dc;
                r.m20 += dr * dr;
                r.m02 += dc * dc;
            }
        }
        out.push_back(r);
    }
    return out;
}


std::vector<double> rectangularityXld(const std::vector<XldCont>& contours)
{
    std::vector<double> out;
    out.reserve(contours.size());
    for (const XldCont& c : contours)
    {
        const AreaMoments m = areaMoments(c);
        if (!m.valid || !(m.area > 0.0))
        {
            out.push_back(0.0);
            continue;
        }
        double ra = 0.0, rb = 0.0, phi = 0.0;
        ellipseFromMoments(m.mxx, m.myy, m.mxy, ra, rb, phi);
        // HALCON 20.11 的矩形度使用 0.866 作为短/长轴缩放因子；探针表明
        // 这是 XLD 多边形版本的实际取值（而非 sqrt(3)/2）。
        const double a = 0.866 * ra;
        const double b = 0.866 * rb;
        if (!(a > 0.0) || !(b > 0.0))
        {
            out.push_back(0.0);
            continue;
        }
        const std::vector<cv::Point2d> pts = pointsOf(c, true);
        std::vector<std::pair<double, double>> poly;
        poly.reserve(pts.size());
        for (const cv::Point2d& p : pts)
            poly.emplace_back(p.y, p.x);
        const double rectArea = 4.0 * a * b;
        auto makeRect = [&](double ang) {
            const double uR = -std::sin(ang) * a;
            const double uC = std::cos(ang) * a;
            const double vR = std::cos(ang) * b;
            const double vC = std::sin(ang) * b;
            return std::vector<std::pair<double, double>>{
                {m.cy + uR + vR, m.cx + uC + vC},
                {m.cy - uR + vR, m.cx - uC + vC},
                {m.cy - uR - vR, m.cx - uC - vC},
                {m.cy + uR - vR, m.cx + uC - vC}};
        };
        auto symDiff = [&](double ang) {
            const auto rect = makeRect(ang);
            const double inter = areaIntersectionPolygon(poly, rect);
            return m.area + rectArea - 2.0 * inter;
        };
        const double rmax = std::max(ra, rb);
        const double rmin = std::min(ra, rb);
        const double ratio = rmax > 0.0 ? rmin / rmax : 0.0;
        double best = std::numeric_limits<double>::infinity();
        if (ratio >= 0.95)
        {
            double base = phi + 0.125 * kPi;
            double off = 0.25 * kPi;
            for (int it = 0; it < 3; ++it)
            {
                off *= 0.5;
                const double d1 = symDiff(base + off);
                const double d2 = symDiff(base - off);
                best = std::min(best, std::min(d1, d2));
                base = (d1 >= d2) ? base - off : base + off;
            }
        }
        else
        {
            best = symDiff(phi);
        }
        const double v = 1.0 - best / rectArea;
        out.push_back(std::min(1.0, std::max(0.0, v)));
    }
    return out;
}

} // namespace hv
