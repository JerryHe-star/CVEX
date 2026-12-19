#include "geometry.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

namespace hv {

namespace {

const double kPi = 3.14159265358979323846;

struct P
{
    double r;
    double c;
};

P operator+(const P& a, const P& b) { return {a.r + b.r, a.c + b.c}; }
P operator-(const P& a, const P& b) { return {a.r - b.r, a.c - b.c}; }
P operator*(const P& a, double s) { return {a.r * s, a.c * s}; }

double dot(const P& a, const P& b) { return a.r * b.r + a.c * b.c; }
double cross(const P& a, const P& b) { return a.r * b.c - a.c * b.r; }
double norm(const P& a) { return std::hypot(a.r, a.c); }
double dist(const P& a, const P& b) { return norm(a - b); }

P normalize(const P& a)
{
    const double l = norm(a);
    if (l < 1e-18)
        throw std::invalid_argument("geometry: degenerate line/segment");
    return {a.r / l, a.c / l};
}

double lineDistance(const P& p, const P& a, const P& b)
{
    const P d = b - a;
    const double l = norm(d);
    if (l < 1e-18)
        throw std::invalid_argument("geometry: degenerate line");
    return std::fabs(cross(p - a, d)) / l;
}

double pointSegmentDistance(const P& p, const P& a, const P& b)
{
    const P d = b - a;
    const double l2 = dot(d, d);
    if (l2 < 1e-30)
        return dist(p, a);
    double t = dot(p - a, d) / l2;
    t = std::max(0.0, std::min(1.0, t));
    return dist(p, a + d * t);
}

double pointLineDistance(const P& p, const P& a, const P& b)
{
    return lineDistance(p, a, b);
}

bool earlier(const P& a, const P& b) { return a.r < b.r; }

} // namespace

double distancePp(double row1, double col1, double row2, double col2)
{
    return std::hypot(row2 - row1, col2 - col1);
}

double distancePl(double row, double col, double row1, double col1,
                  double row2, double col2)
{
    return pointLineDistance({row, col}, {row1, col1}, {row2, col2});
}

std::vector<double> distancePs(double row, double col, double row1,
                               double col1, double row2, double col2)
{
    const P p{row, col};
    const P a{row1, col1};
    const P b{row2, col2};
    const double minD = pointSegmentDistance(p, a, b);
    const double maxD = std::max(dist(p, a), dist(p, b));
    return {minD, maxD};
}

std::vector<double> distanceSs(double a1r, double a1c, double a2r, double a2c,
                               double b1r, double b1c, double b2r, double b2c)
{
    const P a1{a1r, a1c}, a2{a2r, a2c}, b1{b1r, b1c}, b2{b2r, b2c};
    const GeometryIntersectionResult inter =
        intersectionSegments(a1r, a1c, a2r, a2c, b1r, b1c, b2r, b2c);
    const double minD =
        !inter.rows.empty()
            ? 0.0
            : std::min({pointSegmentDistance(a1, b1, b2),
                        pointSegmentDistance(a2, b1, b2),
                        pointSegmentDistance(b1, a1, a2),
                        pointSegmentDistance(b2, a1, a2)});
    const double maxD = std::max({dist(a1, b1), dist(a1, b2), dist(a2, b1),
                                  dist(a2, b2)});
    return {minD, maxD};
}

std::vector<double> distanceSl(double a1r, double a1c, double a2r, double a2c,
                               double b1r, double b1c, double b2r, double b2c)
{
    const P a1{a1r, a1c}, a2{a2r, a2c}, b1{b1r, b1c}, b2{b2r, b2c};
    const GeometryIntersectionResult inter =
        intersectionSegmentLine(a1r, a1c, a2r, a2c, b1r, b1c, b2r, b2c);
    const double d1 = pointLineDistance(a1, b1, b2);
    const double d2 = pointLineDistance(a2, b1, b2);
    const double minD = !inter.rows.empty() ? 0.0 : std::min(d1, d2);
    return {minD, std::max(d1, d2)};
}

std::vector<double> projectionPl(double row, double col, double row1,
                                 double col1, double row2, double col2)
{
    const P p{row, col};
    const P a{row1, col1};
    const P d{row2 - row1, col2 - col1};
    const double l2 = dot(d, d);
    if (l2 < 1e-30)
        throw std::invalid_argument("projection_pl: degenerate line");
    const double t = dot(p - a, d) / l2;
    const P q = a + d * t;
    return {q.r, q.c};
}

double angleLx(double row1, double col1, double row2, double col2)
{
    return std::atan2(-(row2 - row1), col2 - col1);
}

double angleLl(double a1r, double a1c, double a2r, double a2c, double b1r,
               double b1c, double b2r, double b2c)
{
    const P da{a2r - a1r, a2c - a1c};
    const P db{b2r - b1r, b2c - b1c};
    return std::atan2(cross(da, db), dot(da, db));
}

double lineOrientation(double row1, double col1, double row2, double col2)
{
    double phi = angleLx(row1, col1, row2, col2);
    const double half = 0.5 * kPi;
    while (phi <= -half)
        phi += kPi;
    while (phi > half)
        phi -= kPi;
    return phi;
}

LinePositionResult linePosition(double row1, double col1, double row2,
                                double col2)
{
    LinePositionResult r;
    r.rowCenter = 0.5 * (row1 + row2);
    r.colCenter = 0.5 * (col1 + col2);
    r.length = std::hypot(row2 - row1, col2 - col1);
    r.phi = lineOrientation(row1, col1, row2, col2);
    return r;
}

GeometryIntersectionResult intersectionLines(
    double a1r, double a1c, double a2r, double a2c, double b1r, double b1c,
    double b2r, double b2c)
{
    GeometryIntersectionResult out;
    const P a1{a1r, a1c}, a2{a2r, a2c}, b1{b1r, b1c}, b2{b2r, b2c};
    const P da = a2 - a1;
    const P db = b2 - b1;
    const double la = norm(da), lb = norm(db);
    if (la < 1e-18 || lb < 1e-18)
        throw std::invalid_argument("intersection_lines: degenerate line");
    const double cv = cross(da, db);
    const double tol = 1e-12 * la * lb;
    if (std::fabs(cv) <= tol)
    {
        // Parallel: identical lines are reported as overlapping.
        const double distance = std::fabs(cross(b1 - a1, da)) / la;
        out.isOverlapping = distance <= 1e-9;
        return out;
    }
    const double t = cross(b1 - a1, db) / cv;
    const P p = a1 + da * t;
    out.rows.push_back(p.r);
    out.columns.push_back(p.c);
    return out;
}

GeometryIntersectionResult intersectionSegments(
    double a1r, double a1c, double a2r, double a2c, double b1r, double b1c,
    double b2r, double b2c)
{
    GeometryIntersectionResult out;
    const P a1{a1r, a1c}, a2{a2r, a2c}, b1{b1r, b1c}, b2{b2r, b2c};
    const P da = a2 - a1;
    const P db = b2 - b1;
    const double la = norm(da), lb = norm(db);
    const double tolDist = 1e-9;
    if (la < 1e-18 && lb < 1e-18)
    {
        if (dist(a1, b1) <= tolDist)
        {
            out.rows.push_back(a1.r);
            out.columns.push_back(a1.c);
        }
        return out;
    }
    if (la < 1e-18)
    {
        if (pointSegmentDistance(a1, b1, b2) <= tolDist)
        {
            out.rows.push_back(a1.r);
            out.columns.push_back(a1.c);
        }
        return out;
    }
    if (lb < 1e-18)
    {
        if (pointSegmentDistance(b1, a1, a2) <= tolDist)
        {
            out.rows.push_back(b1.r);
            out.columns.push_back(b1.c);
        }
        return out;
    }
    const double cv = cross(da, db);
    const double tol = 1e-12 * la * lb;
    if (std::fabs(cv) <= tol)
    {
        const double lineDist = std::fabs(cross(b1 - a1, da)) / la;
        if (lineDist > tolDist)
            return out;
        // Collinear: intersect parameter intervals along segment A.
        const double t1 = dot(b1 - a1, da) / dot(da, da);
        const double t2 = dot(b2 - a1, da) / dot(da, da);
        const double lo = std::max(0.0, std::min(t1, t2));
        const double hi = std::min(1.0, std::max(t1, t2));
        if (hi < lo - 1e-9)
            return out;
        if (hi - lo <= 1e-9)
        {
            const P p = a1 + da * lo;
            out.rows.push_back(p.r);
            out.columns.push_back(p.c);
            return out;
        }
        const P p0 = a1 + da * lo;
        const P p1 = a1 + da * hi;
        out.rows = {p0.r, p1.r};
        out.columns = {p0.c, p1.c};
        out.isOverlapping = true;
        return out;
    }
    double t = cross(b1 - a1, db) / cv;
    const double u = cross(b1 - a1, da) / cv;
    if (t >= -1e-9 && t <= 1.0 + 1e-9 && u >= -1e-9 && u <= 1.0 + 1e-9)
    {
        t = std::max(0.0, std::min(1.0, t));
        const P p = a1 + da * t;
        out.rows.push_back(p.r);
        out.columns.push_back(p.c);
    }
    return out;
}

GeometryIntersectionResult intersectionSegmentLine(
    double a1r, double a1c, double a2r, double a2c, double b1r, double b1c,
    double b2r, double b2c)
{
    GeometryIntersectionResult out;
    const P a1{a1r, a1c}, a2{a2r, a2c}, b1{b1r, b1c}, b2{b2r, b2c};
    const P da = a2 - a1;
    const P db = b2 - b1;
    const double la = norm(da), lb = norm(db);
    if (lb < 1e-18)
        throw std::invalid_argument("intersection_segment_line: degenerate line");
    if (la < 1e-18)
    {
        if (pointLineDistance(a1, b1, b2) <= 1e-9)
        {
            out.rows.push_back(a1.r);
            out.columns.push_back(a1.c);
        }
        return out;
    }
    const double cv = cross(da, db);
    const double tol = 1e-12 * la * lb;
    if (std::fabs(cv) <= tol)
    {
        const double lineDist = std::fabs(cross(a1 - b1, db)) / lb;
        if (lineDist > 1e-9)
            return out;
        out.rows = {a1.r, a2.r};
        out.columns = {a1.c, a2.c};
        out.isOverlapping = true;
        return out;
    }
    double t = cross(b1 - a1, db) / cv;
    if (t >= -1e-9 && t <= 1.0 + 1e-9)
    {
        t = std::max(0.0, std::min(1.0, t));
        const P p = a1 + da * t;
        out.rows.push_back(p.r);
        out.columns.push_back(p.c);
    }
    return out;
}

std::vector<double> getPointsEllipse(double angle, double row, double col,
                                     double phi, double radius1,
                                     double radius2)
{
    const double sa = std::sin(angle);
    const double ca = std::cos(angle);
    const double dr = -radius2 * sa;
    const double dc = radius1 * ca;
    const double cp = std::cos(phi);
    const double sp = std::sin(phi);
    const double rowPoint = row + dr * cp - dc * sp;
    const double colPoint = col + dr * sp + dc * cp;
    return {rowPoint, colPoint};
}

namespace {

struct ArcData
{
    bool full = false;
    bool positive = true;
    double geoStart = 0.0; // coverage start in CCW direction
    double span = 0.0;
};

double norm2pi(double a)
{
    a = std::fmod(a, 2.0 * kPi);
    if (a < 0.0)
        a += 2.0 * kPi;
    return a;
}

ArcData makeArc(double start, double end, bool positive)
{
    const double eps = 1e-14;
    ArcData a;
    a.positive = positive;
    double e = end;
    double span = 0.0;
    if (positive)
    {
        while (e - start < -eps)
            e += 2.0 * kPi;
        span = e - start;
        a.geoStart = norm2pi(start);
    }
    else
    {
        while (start - e < -eps)
            e -= 2.0 * kPi;
        span = start - e;
        a.geoStart = norm2pi(start - span);
    }
    if (span >= 2.0 * kPi - 1e-12)
    {
        a.full = true;
        a.span = 2.0 * kPi;
        a.geoStart = 0.0;
    }
    else
    {
        a.span = std::max(0.0, std::min(span, 2.0 * kPi));
    }
    return a;
}

bool arcHasAngle(const ArcData& a, double phi)
{
    if (a.full)
        return true;
    const double d = norm2pi(phi - a.geoStart);
    return d <= a.span + 1e-9;
}

std::vector<std::pair<double, double>> arcIntervals(const ArcData& a)
{
    std::vector<std::pair<double, double>> out;
    if (a.full)
    {
        out.emplace_back(0.0, 2.0 * kPi);
        return out;
    }
    if (a.span <= 1e-14)
        return out;
    const double s = a.geoStart;
    const double e = s + a.span;
    if (e <= 2.0 * kPi + 1e-14)
        out.emplace_back(s, std::min(e, 2.0 * kPi));
    else
    {
        out.emplace_back(s, 2.0 * kPi);
        out.emplace_back(0.0, e - 2.0 * kPi);
    }
    return out;
}

std::vector<std::pair<double, double>> intersectIntervals(
    const std::vector<std::pair<double, double>>& a,
    const std::vector<std::pair<double, double>>& b)
{
    std::vector<std::pair<double, double>> out;
    for (const auto& x : a)
        for (const auto& y : b)
        {
            const double lo = std::max(x.first, y.first);
            const double hi = std::min(x.second, y.second);
            if (hi - lo > 1e-12)
                out.emplace_back(lo, hi);
        }
    std::sort(out.begin(), out.end());
    std::vector<std::pair<double, double>> merged;
    for (const auto& x : out)
    {
        if (!merged.empty() && x.first <= merged.back().second + 1e-12)
            merged.back().second = std::max(merged.back().second, x.second);
        else
            merged.push_back(x);
    }
    return merged;
}

double intervalsMeasure(const std::vector<std::pair<double, double>>& v)
{
    double m = 0.0;
    for (const auto& x : v)
        m += x.second - x.first;
    return m;
}

bool arcSubset(const ArcData& inner, const ArcData& outer)
{
    if (inner.full)
        return outer.full;
    if (outer.full)
        return true;
    const std::vector<std::pair<double, double>> common =
        intersectIntervals(arcIntervals(inner), arcIntervals(outer));
    return std::fabs(intervalsMeasure(common) - inner.span) <= 1e-8;
}

double pointArcPhi(double row, double col, double cr, double cc)
{
    return std::atan2(-(row - cr), col - cc);
}

std::vector<double> offsetPoint(double row, double col, double dr, double dc,
                                double h)
{
    return {row + dr * h, col + dc * h};
}

struct DP
{
    double r, c;
};

double crossD(const DP& a, const DP& b)
{
    return a.r * b.c - a.c * b.r;
}

double signedArea(const std::vector<DP>& p)
{
    double s = 0.0;
    for (size_t i = 0; i < p.size(); ++i)
    {
        const DP& a = p[i];
        const DP& b = p[(i + 1) % p.size()];
        s += a.r * b.c - a.c * b.r;
    }
    return 0.5 * s;
}

std::vector<DP> clipPolygon(const std::vector<DP>& subject,
                            std::vector<DP> clip)
{
    if (subject.empty() || clip.size() < 3)
        return {};
    if (signedArea(clip) < 0.0)
        std::reverse(clip.begin(), clip.end());
    std::vector<DP> out = subject;
    for (size_t i = 0; i < clip.size(); ++i)
    {
        const DP a = clip[i];
        const DP b = clip[(i + 1) % clip.size()];
        const DP d{b.r - a.r, b.c - a.c};
        const double eps = 1e-12;
        std::vector<DP> next;
        auto value = [&](const DP& p) { return crossD(d, DP{p.r - a.r, p.c - a.c}); };
        for (size_t j = 0; j < out.size(); ++j)
        {
            const DP s = out[j];
            const DP e = out[(j + 1) % out.size()];
            const double fs = value(s);
            const double fe = value(e);
            const bool inS = fs >= -eps;
            const bool inE = fe >= -eps;
            if (inS)
                next.push_back(s);
            if (inS != inE)
            {
                const double t = fs / (fs - fe);
                next.push_back(DP{s.r + (e.r - s.r) * t,
                                  s.c + (e.c - s.c) * t});
            }
        }
        out = std::move(next);
        if (out.empty())
            break;
    }
    return out;
}

} // namespace

GeometryIntersectionResult intersectionLineCircle(
    double lineRow1, double lineCol1, double lineRow2, double lineCol2,
    double circleRow, double circleCol, double circleRadius, double startPhi,
    double endPhi, const std::string& pointOrder)
{
    GeometryIntersectionResult out;
    const P p1{lineRow1, lineCol1}, p2{lineRow2, lineCol2};
    const P center{circleRow, circleCol};
    if (circleRadius < 0.0)
        throw std::invalid_argument(
            "intersection_line_circle: negative radius");
    const std::string po = pointOrder == "negative" ? "negative" : "positive";
    const ArcData arc = makeArc(startPhi, endPhi, po == "positive");
    const P d = p2 - p1;
    const double ld = norm(d);
    if (ld < 1e-18)
    {
        const double dc = dist(center, p1);
        if (std::fabs(dc - circleRadius) <= 1e-9 &&
            arcHasAngle(arc, pointArcPhi(p1.r, p1.c, circleRow, circleCol)))
        {
            out.rows.push_back(p1.r);
            out.columns.push_back(p1.c);
        }
        return out;
    }
    const P u{d.r / ld, d.c / ld};
    const P v = center - p1;
    const double t = dot(v, u);
    const P foot = p1 + u * t;
    const double h2 = circleRadius * circleRadius - dot(center - foot, center - foot);
    if (h2 < -1e-9)
        return out;
    const double h = h2 > 0.0 ? std::sqrt(h2) : 0.0;
    const P first = foot + u * h;
    const P second = foot - u * h;
    if (h <= 1e-12)
    {
        if (arcHasAngle(arc, pointArcPhi(first.r, first.c, circleRow, circleCol)))
        {
            out.rows.push_back(first.r);
            out.columns.push_back(first.c);
        }
        return out;
    }
    if (arcHasAngle(arc, pointArcPhi(first.r, first.c, circleRow, circleCol)))
    {
        out.rows.push_back(first.r);
        out.columns.push_back(first.c);
    }
    if (arcHasAngle(arc, pointArcPhi(second.r, second.c, circleRow, circleCol)))
    {
        out.rows.push_back(second.r);
        out.columns.push_back(second.c);
    }
    return out;
}

GeometryIntersectionResult intersectionSegmentCircle(
    double segRow1, double segCol1, double segRow2, double segCol2,
    double circleRow, double circleCol, double circleRadius, double startPhi,
    double endPhi, const std::string& pointOrder)
{
    GeometryIntersectionResult out;
    const P p1{segRow1, segCol1}, p2{segRow2, segCol2};
    const P d = p2 - p1;
    const double l2 = dot(d, d);
    const std::string po = pointOrder == "negative" ? "negative" : "positive";
    const ArcData arc = makeArc(startPhi, endPhi, po == "positive");
    if (l2 < 1e-30)
    {
        const double dd = dist(P{circleRow, circleCol}, p1);
        if (std::fabs(dd - circleRadius) <= 1e-9 &&
            arcHasAngle(arc, pointArcPhi(p1.r, p1.c, circleRow, circleCol)))
        {
            out.rows.push_back(p1.r);
            out.columns.push_back(p1.c);
        }
        return out;
    }
    GeometryIntersectionResult line = intersectionLineCircle(
        segRow1, segCol1, segRow2, segCol2, circleRow, circleCol,
        circleRadius, startPhi, endPhi, pointOrder);
    for (size_t i = 0; i < line.rows.size(); ++i)
    {
        const P p{line.rows[i], line.columns[i]};
        const double t = dot(p - p1, d) / l2;
        if (t >= -1e-9 && t <= 1.0 + 1e-9)
        {
            out.rows.push_back(p.r);
            out.columns.push_back(p.c);
        }
    }
    return out;
}

GeometryIntersectionResult intersectionCircles(
    double r1, double c1, double radius1, double start1, double end1,
    const std::string& order1, double r2, double c2, double radius2,
    double start2, double end2, const std::string& order2)
{
    GeometryIntersectionResult out;
    if (radius1 < 0.0 || radius2 < 0.0)
        throw std::invalid_argument("intersection_circles: negative radius");
    const bool pos1 = order1 != "negative";
    const bool pos2 = order2 != "negative";
    ArcData a1 = makeArc(start1, end1, pos1);
    ArcData a2 = makeArc(start2, end2, pos2);
    // HALCON treats a negative arc with start=0,end=2*pi as a full circle
    // in intersection_circles (line_circle/segment_circle differ at this
    // degenerate boundary).
    if (!pos1 && std::fabs(end1 - start1) >= 2.0 * kPi - 1e-12)
        a1 = makeArc(0.0, 2.0 * kPi, true);
    if (!pos2 && std::fabs(end2 - start2) >= 2.0 * kPi - 1e-12)
        a2 = makeArc(0.0, 2.0 * kPi, true);
    const DP c1p{r1, c1}, c2p{r2, c2};
    const double dr = r2 - r1, dc = c2 - c1;
    const double d = std::hypot(dr, dc);
    const double eps = 1e-9;
    if (d <= eps)
    {
        if (std::fabs(radius1 - radius2) > eps)
            return out;
        const std::vector<std::pair<double, double>> common =
            intersectIntervals(arcIntervals(a1), arcIntervals(a2));
        if (common.empty() ||
            intervalsMeasure(common) <= 1e-10)
            return out;
        out.isOverlapping = true;
        bool forward = arcSubset(a1, a2) || arcSubset(a2, a1);
        const bool fullCommon = common.size() == 1 &&
                                common[0].first <= 1e-12 &&
                                common[0].second >= 2.0 * kPi - 1e-12;
        if (fullCommon)
        {
            const std::vector<double> p =
                {r1, c1 + radius1};
            out.rows.push_back(p[0]);
            out.columns.push_back(p[1]);
            out.rows.push_back(p[0]);
            out.columns.push_back(p[1]);
            return out;
        }
        std::vector<std::pair<double, double>> comps = common;
        bool wrap = false;
        double wrapStart = 0.0, wrapEnd = 0.0;
        if (comps.size() >= 2 && comps.front().first <= 1e-12 &&
            comps.back().second >= 2.0 * kPi - 1e-12)
        {
            wrap = true;
            wrapStart = comps.back().first;
            wrapEnd = comps.front().second;
            comps.erase(comps.begin());
            comps.pop_back();
        }
        auto addPoint = [&](double phi) {
            out.rows.push_back(r1 - radius1 * std::sin(phi));
            out.columns.push_back(c1 + radius1 * std::cos(phi));
        };
        auto emit = [&](double s, double e) {
            if (forward)
            {
                addPoint(s);
                addPoint(e);
            }
            else
            {
                addPoint(e);
                addPoint(s);
            }
        };
        if (wrap)
            emit(wrapStart, wrapEnd);
        for (const auto& comp : comps)
            emit(comp.first, comp.second);
        return out;
    }
    if (d > radius1 + radius2 + eps ||
        d < std::fabs(radius1 - radius2) - eps)
        return out;
    const double a = (radius1 * radius1 - radius2 * radius2 + d * d) / (2.0 * d);
    const double h2 = radius1 * radius1 - a * a;
    if (h2 < -1e-7)
        return out;
    const double h = h2 > 0.0 ? std::sqrt(h2) : 0.0;
    const DP base{r1 + dr * (a / d), c1 + dc * (a / d)};
    const DP perp{-dc * (h / d), dr * (h / d)};
    const std::vector<DP> pts = {DP{base.r + perp.r, base.c + perp.c},
                                 DP{base.r - perp.r, base.c - perp.c}};
    const double hEps = 1e-9;
    if (h <= 1e-12)
    {
        if (arcHasAngle(a1, pointArcPhi(pts[0].r, pts[0].c, r1, c1)) &&
            arcHasAngle(a2, pointArcPhi(pts[0].r, pts[0].c, r2, c2)))
        {
            out.rows.push_back(pts[0].r);
            out.columns.push_back(pts[0].c);
        }
        return out;
    }
    for (const DP& p : pts)
        if (arcHasAngle(a1, pointArcPhi(p.r, p.c, r1, c1)) &&
            arcHasAngle(a2, pointArcPhi(p.r, p.c, r2, c2)))
        {
            out.rows.push_back(p.r);
            out.columns.push_back(p.c);
        }
    (void)hEps;
    return out;
}

double areaIntersectionRectangle2(double row1, double col1, double phi1,
                                  double len1a, double len1b, double row2,
                                  double col2, double phi2, double len2a,
                                  double len2b)
{
    if (len1a <= 0.0 || len1b <= 0.0 || len2a <= 0.0 || len2b <= 0.0)
        return 0.0;
    auto rectangle = [](double row, double col, double phi, double l1,
                        double l2) {
        const double uR = -std::sin(phi) * l1;
        const double uC = std::cos(phi) * l1;
        const double vR = std::cos(phi) * l2;
        const double vC = std::sin(phi) * l2;
        return std::vector<DP>{{row + uR + vR, col + uC + vC},
                               {row - uR + vR, col - uC + vC},
                               {row - uR - vR, col - uC - vC},
                               {row + uR - vR, col + uC - vC}};
    };
    const std::vector<DP> p1 = rectangle(row1, col1, phi1, len1a, len1b);
    const std::vector<DP> p2 = rectangle(row2, col2, phi2, len2a, len2b);
    const std::vector<DP> inter = clipPolygon(p1, p2);
    return std::fabs(signedArea(inter));
}

double areaIntersectionPolygon(const std::vector<std::pair<double, double>>& a,
                               const std::vector<std::pair<double, double>>& b)
{
    std::vector<DP> pa, pb;
    pa.reserve(a.size());
    pb.reserve(b.size());
    for (const auto& p : a)
        pa.push_back(DP{p.first, p.second});
    for (const auto& p : b)
        pb.push_back(DP{p.first, p.second});
    const std::vector<DP> inter = clipPolygon(pa, pb);
    return std::fabs(signedArea(inter));
}

} // namespace hv

