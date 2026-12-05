#include "xld_features.h"

#include <cmath>
#include <stdexcept>

namespace hv {

std::vector<double> lengthXld(const std::vector<XldCont>& contours)
{
    std::vector<double> out;
    out.reserve(contours.size());
    for (const XldCont& c : contours)
        out.push_back(c.length());
    return out;
}

namespace {

// ---- smooth_contours_xld：局部正交最小二乘直线拟合 + 投影 ----
void smoothOne(const XldCont& in, XldCont& out, int k)
{
    const int n = (int)in.size();
    const bool closed = in.closed();
    // 闭合轮廓：窗口半径上限 (n-1)/2（探针：n=4 的 k=5 与 k=3 相同、
    // n=5/6 的 k=7 与 k=5 相同），避免环绕窗口重复取样。
    int r = (k - 1) / 2;
    if (closed && r > (n - 1) / 2)
        r = (n - 1) / 2;
    out.clear();
    out.setClosed(closed);
    out.reserve((size_t)n);
    for (int i = 0; i < n; ++i)
    {
        int lo, hi;
        if (closed)
        {
            lo = i - r;
            hi = i + r;
        }
        else
        {
            lo = i - r < 0 ? 0 : i - r;
            hi = i + r > n - 1 ? n - 1 : i + r;
        }
        double mx = 0.0, my = 0.0;
        int cnt = 0;
        for (int j = lo; j <= hi; ++j)
        {
            const int jj = closed ? ((j % n) + n) % n : j;
            mx += in.x((size_t)jj);
            my += in.y((size_t)jj);
            ++cnt;
        }
        if (cnt <= 0)
        {
            out.push_back(in.x((size_t)i), in.y((size_t)i));
            continue;
        }
        mx /= cnt;
        my /= cnt;
        double A = 0.0, B = 0.0;
        for (int j = lo; j <= hi; ++j)
        {
            const int jj = closed ? ((j % n) + n) % n : j;
            const double u = (double)in.x((size_t)jj) - mx;
            const double v = (double)in.y((size_t)jj) - my;
            A += u * v;
            B += u * u - v * v;
        }
        const double th = 0.5 * std::atan2(2.0 * A, B);
        const double c = std::cos(th), s = std::sin(th);
        const double u = (double)in.x((size_t)i) - mx;
        const double v = (double)in.y((size_t)i) - my;
        const double t = u * c + v * s;
        out.push_back((float)(mx + t * c), (float)(my + t * s));
    }
    // HALCON 的闭合轮廓在输出末尾重复首点（n → n+1）。
    if (closed && out.size() > 0)
        out.push_back(out.x(0), out.y(0));
}

// ---- gen_polygons_xld('ramer') ----

// 点到线段 (a,b) 的欧氏距离（投影落在端点外时取端点距离）。
double segDist(double ax, double ay, double bx, double by, double px,
               double py)
{
    const double dx = bx - ax, dy = by - ay;
    const double len2 = dx * dx + dy * dy;
    if (len2 <= 0.0)
        return std::hypot(px - ax, py - ay);
    double t = ((px - ax) * dx + (py - ay) * dy) / len2;
    if (t < 0.0)
        t = 0.0;
    else if (t > 1.0)
        t = 1.0;
    const double qx = ax + t * dx, qy = ay + t * dy;
    return std::hypot(px - qx, py - qy);
}

// 开放链 [a, b] 的 RDP；keep 标记保留的索引（含 a/b）。
void rdpMark(const std::vector<double>& xs, const std::vector<double>& ys,
             int a, int b, double alpha, std::vector<char>& keep)
{
    double best = -1.0;
    int idx = -1;
    for (int i = a + 1; i < b; ++i)
    {
        const double d = segDist(xs[(size_t)a], ys[(size_t)a],
                                 xs[(size_t)b], ys[(size_t)b],
                                 xs[(size_t)i], ys[(size_t)i]);
        if (d > best) // 首次达到最大（并列取先）
        {
            best = d;
            idx = i;
        }
    }
    if (idx >= 0 && best > alpha)
    {
        keep[(size_t)idx] = 1;
        rdpMark(xs, ys, a, idx, alpha, keep);
        rdpMark(xs, ys, idx, b, alpha, keep);
    }
}

} // namespace

std::vector<XldCont> smoothContoursXld(const std::vector<XldCont>& contours,
                                       int numRegrPoints)
{
    if (numRegrPoints < 3 || (numRegrPoints & 1) == 0)
        throw std::invalid_argument(
            "smoothContoursXld: NumRegrPoints must be odd and >= 3 (HALCON "
            "error 1301)");
    std::vector<XldCont> out;
    out.reserve(contours.size());
    for (const XldCont& c : contours)
    {
        if (c.size() <= 1)
        {
            out.push_back(c);
            continue;
        }
        XldCont o;
        smoothOne(c, o, numRegrPoints);
        out.push_back(o);
    }
    return out;
}

std::vector<XldCont> genPolygonsXld(const std::vector<XldCont>& contours,
                                    double alpha)
{
    if (!(alpha > 0.0))
        throw std::invalid_argument(
            "genPolygonsXld: Alpha must be > 0 (HALCON error 1302)");
    std::vector<XldCont> out;
    out.reserve(contours.size());
    for (const XldCont& c : contours)
    {
        std::vector<double> xs, ys;
        const size_t raw = c.size();
        for (size_t i = 0; i < raw; ++i)
        {
            xs.push_back((double)c.x(i));
            ys.push_back((double)c.y(i));
        }
        bool closed = c.closed();
        // 闭合输入若末尾重复首点，去掉重复点（与我们其它算子的表示差异）。
        if (closed && xs.size() >= 2 && xs.front() == xs.back() &&
            ys.front() == ys.back())
        {
            xs.pop_back();
            ys.pop_back();
        }
        const int n = (int)xs.size();
        XldCont p;
        p.setClosed(closed);
        if (n <= 2)
        {
            for (int i = 0; i < n; ++i)
                p.push_back((float)xs[(size_t)i], (float)ys[(size_t)i]);
            if (closed && n >= 2)
                p.push_back((float)xs[0], (float)ys[0]);
            out.push_back(p);
            continue;
        }
        if (!closed)
        {
            std::vector<char> keep((size_t)n, 0);
            keep[0] = keep[(size_t)n - 1] = 1;
            rdpMark(xs, ys, 0, n - 1, alpha, keep);
            for (int i = 0; i < n; ++i)
                if (keep[(size_t)i])
                    p.push_back((float)xs[(size_t)i], (float)ys[(size_t)i]);
            out.push_back(p);
            continue;
        }
        // 闭合：首点 p0 的最远点作为初始切分点（并列取先）。
        int split = -1;
        double best = -1.0;
        for (int i = 1; i < n; ++i)
        {
            const double d =
                std::hypot(xs[(size_t)i] - xs[0], ys[(size_t)i] - ys[0]);
            if (d > best)
            {
                best = d;
                split = i;
            }
        }
        // 两段链：[0, split] 与 [split, n]（索引 n 代表 p0）。
        std::vector<double> x2(xs), y2(ys);
        x2.push_back(xs[0]);
        y2.push_back(ys[0]);
        std::vector<char> keep1((size_t)split + 1, 0);
        keep1[0] = keep1[(size_t)split] = 1;
        rdpMark(xs, ys, 0, split, alpha, keep1);
        // keep2 与 x2 同索引（0..n），rdpMark 写入的是绝对下标。
        std::vector<char> keep2((size_t)n + 1, 0);
        keep2[(size_t)split] = keep2[(size_t)n] = 1;
        rdpMark(x2, y2, split, n, alpha, keep2);
        for (int i = 0; i <= split; ++i)
            if (keep1[(size_t)i])
                p.push_back((float)xs[(size_t)i], (float)ys[(size_t)i]);
        for (int i = split + 1; i <= n; ++i)
            if (keep2[(size_t)i])
                p.push_back((float)x2[(size_t)i], (float)y2[(size_t)i]);
        out.push_back(p);
    }
    return out;
}

} // namespace hv
