// HALCON 20.11 crop_contours_xld。
#include "xld_transform_ops.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>
#include <vector>

namespace hv {

namespace {

const double kEps = 1e-7;

struct Pt
{
    double r;
    double c;
};

bool near(double a, double b)
{
    return std::fabs(a - b) <= kEps;
}

bool samePt(const Pt& a, const Pt& b)
{
    return near(a.r, b.r) && near(a.c, b.c);
}

struct Rect
{
    double r1, c1, r2, c2;
    double h() const { return r2 - r1; }
    double w() const { return c2 - c1; }
};

bool inside(const Pt& p, const Rect& q)
{
    return p.r >= q.r1 - kEps && p.r <= q.r2 + kEps &&
           p.c >= q.c1 - kEps && p.c <= q.c2 + kEps;
}

bool clipSegment(const Pt& a, const Pt& b, const Rect& q, double& t0,
                 double& t1)
{
    t0 = 0.0;
    t1 = 1.0;
    const double dr = b.r - a.r, dc = b.c - a.c;
    auto edge = [&](double p, double qv) -> bool {
        if (std::fabs(p) < 1e-15)
            return qv >= -1e-12;
        const double t = qv / p;
        if (p < 0.0)
        {
            if (t > t1 + 1e-12)
                return false;
            if (t > t0)
                t0 = t;
        }
        else
        {
            if (t < t0 - 1e-12)
                return false;
            if (t < t1)
                t1 = t;
        }
        return true;
    };
    if (!edge(-dr, a.r - q.r1) || !edge(dr, q.r2 - a.r) ||
        !edge(-dc, a.c - q.c1) || !edge(dc, q.c2 - a.c))
        return false;
    if (t0 > t1 + 1e-12)
        return false;
    t0 = std::max(0.0, std::min(1.0, t0));
    t1 = std::max(0.0, std::min(1.0, t1));
    return t0 <= t1 + 1e-12;
}

Pt at(const Pt& a, const Pt& b, double t)
{
    if (t <= 1e-12)
        return a;
    if (t >= 1.0 - 1e-12)
        return b;
    return {a.r + t * (b.r - a.r), a.c + t * (b.c - a.c)};
}

bool isCorner(const Pt& p, const Rect& q)
{
    const Pt cs[4] = {{q.r1, q.c1}, {q.r1, q.c2}, {q.r2, q.c2},
                      {q.r2, q.c1}};
    for (const Pt& c : cs)
        if (samePt(p, c))
            return true;
    return false;
}

double perimeterPos(const Pt& p, const Rect& q)
{
    const double w = q.w(), h = q.h();
    const Pt cs[4] = {{q.r1, q.c1}, {q.r1, q.c2}, {q.r2, q.c2},
                      {q.r2, q.c1}};
    const double ss[4] = {0.0, w, w + h, 2.0 * w + h};
    for (int i = 0; i < 4; ++i)
        if (samePt(p, cs[i]))
            return ss[i];
    if (near(p.r, q.r1))
        return p.c - q.c1;
    if (near(p.c, q.c2))
        return w + (p.r - q.r1);
    if (near(p.r, q.r2))
        return w + h + (q.c2 - p.c);
    if (near(p.c, q.c1))
        return 2.0 * w + h + (q.r2 - p.r);
    return 0.0;
}

bool pointInPolygon(const std::vector<Pt>& poly, const Pt& p)
{
    bool in = false;
    const size_t n = poly.size();
    if (n < 3)
        return false;
    for (size_t i = 0, j = n - 1; i < n; j = i++)
    {
        const Pt& a = poly[i];
        const Pt& b = poly[j];
        const bool cross =
            ((a.r > p.r) != (b.r > p.r)) &&
            (p.c < (b.c - a.c) * (p.r - a.r) / (b.r - a.r) + a.c);
        if (cross)
            in = !in;
    }
    return in;
}

XldCont makeContour(const std::vector<Pt>& pts, bool closed)
{
    std::vector<float> xs, ys;
    xs.reserve(pts.size());
    ys.reserve(pts.size());
    for (const Pt& p : pts)
    {
        xs.push_back(float(p.c));
        ys.push_back(float(p.r));
    }
    if (xs.empty())
        return XldCont();
    return XldCont::fromArrays(xs.data(), ys.data(), xs.size(), closed);
}

std::vector<Pt> closeAlongRectangle(const std::vector<Pt>& c,
                                    const Rect& q)
{
    if (c.size() < 2)
        return c;
    Pt start = c.front(), exit = c.back();
    const double w = q.w(), h = q.h(), P = 2.0 * (w + h);
    if (P <= kEps)
        return c;
    const double se = perimeterPos(exit, q);
    const double ss = perimeterPos(start, q);
    double fwd = std::fmod(ss - se + P, P);
    if (fwd < 0.0)
        fwd += P;
    const double back = P - fwd;
    const bool forward = fwd <= back + kEps;
    const double dist = forward ? fwd : back;
    const Pt cs[4] = {{q.r1, q.c1}, {q.r1, q.c2}, {q.r2, q.c2},
                      {q.r2, q.c1}};
    const double sval[4] = {0.0, w, w + h, 2.0 * w + h};
    std::vector<std::pair<double, Pt>> mids;
    for (int i = 0; i < 4; ++i)
    {
        double d = forward ? std::fmod(sval[i] - se + P, P)
                           : std::fmod(se - sval[i] + P, P);
        if (d < 0.0)
            d += P;
        if (d > kEps && d < dist - kEps)
            mids.emplace_back(d, cs[i]);
    }
    std::sort(mids.begin(), mids.end(),
              [](const auto& a, const auto& b) {
                  return a.first < b.first;
              });
    std::vector<Pt> L;
    L.push_back(exit);
    for (const auto& m : mids)
        L.push_back(m.second);
    for (size_t i = 0; i + 1 < c.size(); ++i)
        L.push_back(c[i]);
    // Rotate to the first rectangle corner on the boundary path
    // (exit, intermediate corners, start); fall back to index 0.
    size_t boundaryCount = 2 + mids.size();
    size_t rot = 0;
    for (size_t i = 0; i < boundaryCount && i < L.size(); ++i)
        if (isCorner(L[i], q))
        {
            rot = i;
            break;
        }
    std::vector<Pt> out;
    out.reserve(L.size() + 1);
    for (size_t i = 0; i < L.size(); ++i)
        out.push_back(L[(rot + i) % L.size()]);
    out.push_back(out.front());
    return out;
}

std::vector<XldCont> cropOne(const XldCont& c, const Rect& q,
                             bool closeContours)
{
    const size_t n = c.size();
    if (n == 0)
        return {};
    std::vector<Pt> p;
    p.reserve(n);
    for (size_t i = 0; i < n; ++i)
        p.push_back({double(c.y(i)), double(c.x(i))});
    if (n == 1)
    {
        if (inside(p[0], q))
            return {c};
        return {};
    }
    const bool closedInput = samePt(p.front(), p.back());
    std::vector<std::vector<Pt>> pieces;
    std::vector<Pt> active;
    auto flush = [&]() {
        if (!active.empty())
        {
            pieces.push_back(active);
            active.clear();
        }
    };
    for (size_t i = 0; i + 1 < n; ++i)
    {
        const Pt a = p[i], b = p[i + 1];
        const bool inA = inside(a, q), inB = inside(b, q);
        double t0 = 0.0, t1 = 1.0;
        if (!clipSegment(a, b, q, t0, t1))
        {
            flush();
            continue;
        }
        if (t1 - t0 <= 1e-12)
        {
            const Pt pt = at(a, b, t0);
            const bool atStart = t0 <= 1e-12;
            const bool atEnd = t1 >= 1.0 - 1e-12;
            if (atEnd && inB)
            {
                // Segment reaches an inside vertex only at its end;
                // keep the active contour open so the next edge can
                // continue from that vertex.
                if (active.empty())
                    active.push_back(b);
                else if (!samePt(active.back(), b))
                {
                    flush();
                    active.push_back(b);
                }
            }
            else if (atStart && inA)
            {
                if (active.empty())
                    active.push_back(a);
                else if (!samePt(active.back(), a))
                {
                    flush();
                    active.push_back(a);
                }
                flush();
            }
            else
            {
                flush();
                active.push_back(pt);
                flush();
            }
            continue;
        }
        const bool startInside = t0 <= 1e-12;
        const bool endInside = t1 >= 1.0 - 1e-12;
        const Pt entry = startInside ? a : at(a, b, t0);
        const Pt exitPt = endInside ? b : at(a, b, t1);
        if (!active.empty() && !startInside)
            flush();
        if (active.empty())
            active.push_back(entry);
        else if (!samePt(active.back(), entry))
        {
            flush();
            active.push_back(entry);
        }
        active.push_back(exitPt);
        if (!endInside)
            flush();
    }
    flush();

    // Closed input: merge the last and first clipped pieces across the
    // cyclic seam (they share p0 when p0 lies inside the rectangle).
    if (closedInput && pieces.size() > 1 &&
        samePt(pieces.back().back(), pieces.front().front()))
    {
        std::vector<Pt> merged = pieces.back();
        const std::vector<Pt>& first = pieces.front();
        for (size_t k = 1; k < first.size(); ++k)
            merged.push_back(first[k]);
        std::vector<std::vector<Pt>> next;
        next.push_back(std::move(merged));
        if (pieces.size() > 2)
            for (size_t k = 1; k + 1 < pieces.size(); ++k)
                next.push_back(pieces[k]);
        pieces = std::move(next);
    }

    if (closeContours && closedInput)
    {
        if (pieces.empty())
        {
            const Pt center{0.5 * (q.r1 + q.r2), 0.5 * (q.c1 + q.c2)};
            if (pointInPolygon(p, center))
            {
                std::vector<Pt> rect = {{q.r1, q.c1},
                                        {q.r1, q.c2},
                                        {q.r2, q.c2},
                                        {q.r2, q.c1},
                                        {q.r1, q.c1}};
                return {makeContour(rect, true)};
            }
            return {};
        }
        for (size_t i = 0; i < pieces.size(); ++i)
        {
            if (pieces[i].size() >= 2 &&
                samePt(pieces[i].front(), pieces[i].back()))
                continue;
            pieces[i] = closeAlongRectangle(pieces[i], q);
        }
    }
    std::vector<XldCont> out;
    out.reserve(pieces.size());
    for (const auto& pc : pieces)
    {
        if (pc.empty())
            continue;
        const bool closed = pc.size() >= 2 && samePt(pc.front(), pc.back());
        out.push_back(makeContour(pc, closed));
    }
    return out;
}

} // namespace

std::vector<XldCont> cropContoursXld(const std::vector<XldCont>& contours,
                                     double row1, double col1, double row2,
                                     double col2, bool closeContours)
{
    Rect q{row1, col1, row2, col2};
    if (q.r2 < q.r1)
        std::swap(q.r1, q.r2);
    if (q.c2 < q.c1)
        std::swap(q.c1, q.c2);
    std::vector<XldCont> out;
    for (const XldCont& c : contours)
    {
        const std::vector<XldCont> cropped = cropOne(c, q, closeContours);
        out.insert(out.end(), cropped.begin(), cropped.end());
    }
    return out;
}

} // namespace hv
