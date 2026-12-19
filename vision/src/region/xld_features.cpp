#include "xld_features.h"

#include "geometry.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace hv {

std::vector<double> lengthXld(const std::vector<XldCont>& contours)
{
    std::vector<double> out;
    out.reserve(contours.size());
    for (const XldCont& c : contours)
    {
        const size_t n = c.size();
        double len = 0.0;
        const float* xs = c.xData();
        const float* ys = c.yData();
        for (size_t i = 1; i < n; ++i)
        {
            const double dx = double(xs[i]) - xs[i - 1];
            const double dy = double(ys[i]) - ys[i - 1];
            len += std::sqrt(dx * dx + dy * dy);
        }
        out.push_back(len);
    }
    return out;
}

namespace {

bool contourClosed(const XldCont& c)
{
    if (c.closed())
        return true;
    if (c.size() < 2)
        return false;
    return std::fabs(c.x(0) - c.x(c.size() - 1)) < 1e-6 &&
           std::fabs(c.y(0) - c.y(c.size() - 1)) < 1e-6;
}

/// 闭合轮廓的面积（带符号）与质心。
void polygonAreaCentroid(const XldCont& c, double& area, double& cy,
                         double& cx)
{
    area = 0.0;
    cy = 0.0;
    cx = 0.0;
    const size_t n = c.size();
    if (n < 3)
        return;
    double a2 = 0.0, sy = 0.0, sx = 0.0;
    for (size_t i = 0; i < n; ++i)
    {
        const size_t j = (i + 1) % n;
        const double x0 = c.x(i), y0 = c.y(i);
        const double x1 = c.x(j), y1 = c.y(j);
        const double cross = x0 * y1 - x1 * y0;
        a2 += cross;
        sx += (x0 + x1) * cross;
        sy += (y0 + y1) * cross;
    }
    area = 0.5 * a2;
    if (std::fabs(a2) > 1e-12)
    {
        cx = sx / (3.0 * a2);
        cy = sy / (3.0 * a2);
    }
}

std::vector<cv::Point2d> convexHull(const XldCont& c)
{
    std::vector<cv::Point2d> pts;
    pts.reserve(c.size());
    for (size_t i = 0; i < c.size(); ++i)
        pts.emplace_back((double)c.x(i), (double)c.y(i));
    std::sort(pts.begin(), pts.end(),
              [](const cv::Point2d& a, const cv::Point2d& b) {
                  return a.x < b.x || (a.x == b.x && a.y < b.y);
              });
    pts.erase(std::unique(pts.begin(), pts.end()), pts.end());
    if (pts.size() <= 2)
        return pts;
    auto cross = [](const cv::Point2d& o, const cv::Point2d& a,
                    const cv::Point2d& b) {
        return (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);
    };
    std::vector<cv::Point2d> hull(2 * pts.size());
    size_t k = 0;
    for (size_t i = 0; i < pts.size(); ++i)
    {
        while (k >= 2 && cross(hull[k - 2], hull[k - 1], pts[i]) <= 0)
            --k;
        hull[k++] = pts[i];
    }
    for (size_t i = pts.size() - 1, t = k + 1; i > 0; --i)
    {
        while (k >= t && cross(hull[k - 2], hull[k - 1], pts[i - 1]) <= 0)
            --k;
        hull[k++] = pts[i - 1];
    }
    hull.resize(k > 0 ? k - 1 : 0);
    return hull;
}

double normalizeHalfPi(double a)
{
    const double pi = 3.14159265358979323846;
    while (a <= -0.5 * pi)
        a += pi;
    while (a > 0.5 * pi)
        a -= pi;
    return a;
}

} // namespace

std::vector<AreaCenterXldResult> areaCenterXld(
    const std::vector<XldCont>& contours)
{
    std::vector<AreaCenterXldResult> out;
    out.reserve(contours.size());
    for (const XldCont& c : contours)
    {
        AreaCenterXldResult r;
        if (!contourClosed(c))
        {
            out.push_back(r);
            continue;
        }
        double a = 0.0, cy = 0.0, cx = 0.0;
        polygonAreaCentroid(c, a, cy, cx);
        r.area = std::fabs(a);
        r.row = cy;
        r.column = cx;
        r.pointOrder = a > 0.0 ? "negative" : "positive";
        out.push_back(r);
    }
    return out;
}

std::vector<double> orientationXld(const std::vector<XldCont>& contours)
{
    const double pi = 3.14159265358979323846;
    std::vector<double> out;
    out.reserve(contours.size());
    for (const XldCont& c : contours)
    {
        if (!contourClosed(c) || c.size() < 3)
        {
            out.push_back(0.0);
            continue;
        }
        // 面积二阶矩（相对质心）。
        double a = 0.0, cy = 0.0, cx = 0.0;
        polygonAreaCentroid(c, a, cy, cx);
        double mu20 = 0.0, mu02 = 0.0, mu11 = 0.0;
        const size_t n = c.size();
        for (size_t i = 0; i < n; ++i)
        {
            const size_t j = (i + 1) % n;
            const double x0 = c.x(i) - cx, y0 = c.y(i) - cy;
            const double x1 = c.x(j) - cx, y1 = c.y(j) - cy;
            const double cross = x0 * y1 - x1 * y0;
            mu20 += (x0 * x0 + x0 * x1 + x1 * x1) * cross;
            mu02 += (y0 * y0 + y0 * y1 + y1 * y1) * cross;
            mu11 += (2 * x0 * y0 + x0 * y1 + x1 * y0 + 2 * x1 * y1) * cross;
        }
        const double theta = 0.5 * std::atan2(mu11, mu20 - mu02);
        out.push_back(normalizeHalfPi(-theta));
    }
    return out;
}

std::vector<SmallestRectangle2XldResult> smallestRectangle2Xld(
    const std::vector<XldCont>& contours)
{
    std::vector<SmallestRectangle2XldResult> out;
    out.reserve(contours.size());
    for (const XldCont& c : contours)
    {
        SmallestRectangle2XldResult r;
        const std::vector<cv::Point2d> hull = convexHull(c);
        if (hull.size() < 2)
        {
            out.push_back(r);
            continue;
        }
        double bestArea = 1e300;
        double bphi = 0.0, brx = 0.0, bry = 0.0, bl1 = 0.0, bl2 = 0.0;
        for (size_t i = 0; i < hull.size(); ++i)
        {
            const cv::Point2d& p = hull[i];
            const cv::Point2d& q = hull[(i + 1) % hull.size()];
            double dx = q.x - p.x, dy = q.y - p.y;
            const double len = std::hypot(dx, dy);
            if (len < 1e-12)
                continue;
            dx /= len;
            dy /= len;
            double umin = 1e300, umax = -1e300, vmin = 1e300, vmax = -1e300;
            for (const cv::Point2d& h : hull)
            {
                const double u = h.x * dx + h.y * dy;
                const double v = -h.x * dy + h.y * dx;
                umin = std::min(umin, u);
                umax = std::max(umax, u);
                vmin = std::min(vmin, v);
                vmax = std::max(vmax, v);
            }
            const double area = (umax - umin) * (vmax - vmin);
            if (area < bestArea)
            {
                bestArea = area;
                bphi = std::atan2(dy, dx); // 图像坐标
                const double uc = 0.5 * (umin + umax);
                const double vc = 0.5 * (vmin + vmax);
                brx = uc * dx - vc * dy;
                bry = uc * dy + vc * dx;
                bl1 = 0.5 * (umax - umin);
                bl2 = 0.5 * (vmax - vmin);
            }
        }
        if (bl1 < bl2)
        {
            std::swap(bl1, bl2);
            bphi += 3.14159265358979323846 * 0.5;
        }
        r.row = bry;
        r.column = brx;
        r.phi = normalizeHalfPi(-bphi);
        r.length1 = bl1;
        r.length2 = bl2;
        out.push_back(r);
    }
    return out;
}

std::vector<XldCont> selectShapeXld(const std::vector<XldCont>& contours,
                                    const std::string& features,
                                    const std::string& operation, double minV,
                                    double maxV)
{
    const bool useOr = operation == "or";
    std::vector<std::string> names;
    size_t start = 0;
    while (start <= features.size())
    {
        const size_t comma = features.find(',', start);
        std::string item = features.substr(
            start, comma == std::string::npos ? std::string::npos
                                              : comma - start);
        while (!item.empty() && item.front() == ' ')
            item.erase(item.begin());
        while (!item.empty() && item.back() == ' ')
            item.pop_back();
        if (!item.empty())
            names.push_back(item);
        if (comma == std::string::npos)
            break;
        start = comma + 1;
    }
    if (names.empty())
        throw std::invalid_argument("select_shape_xld: empty feature list");

    bool needAC = false, needLen = false, needPhi = false, needRect = false;
    for (const std::string& f : names)
    {
        if (f == "area" || f == "row" || f == "column" ||
            f == "circularity")
        {
            needAC = true;
            if (f == "circularity")
                needLen = true;
        }
        else if (f == "contlength")
            needLen = true;
        else if (f == "phi")
            needPhi = true;
        else if (f == "width" || f == "height")
            needRect = true;
        else
            throw std::invalid_argument(
                "select_shape_xld: unsupported feature " + f);
    }
    const std::vector<AreaCenterXldResult> ac =
        needAC ? areaCenterXld(contours)
               : std::vector<AreaCenterXldResult>();
    const std::vector<double> len =
        needLen ? lengthXld(contours) : std::vector<double>();
    const std::vector<double> phi =
        needPhi ? orientationXld(contours) : std::vector<double>();
    const std::vector<SmallestRectangle2XldResult> rect =
        needRect ? smallestRectangle2Xld(contours)
                 : std::vector<SmallestRectangle2XldResult>();

    auto valueOf = [&](const std::string& f, size_t i) {
        if (f == "area")
            return ac[i].area;
        if (f == "row")
            return ac[i].row;
        if (f == "column")
            return ac[i].column;
        if (f == "contlength")
            return len[i];
        if (f == "phi")
            return phi[i];
        if (f == "width")
            return 2.0 * rect[i].length1;
        if (f == "height")
            return 2.0 * rect[i].length2;
        if (f == "circularity")
            return len[i] > 1e-12
                       ? 4.0 * 3.14159265358979323846 * ac[i].area /
                             (len[i] * len[i])
                       : 0.0;
        throw std::invalid_argument("select_shape_xld: unsupported feature " +
                                    f);
    };

    std::vector<XldCont> out;
    for (size_t i = 0; i < contours.size(); ++i)
    {
        bool all = true, any = false;
        for (const std::string& f : names)
        {
            const double v = valueOf(f, i);
            const bool inside = v >= minV && v <= maxV;
            all = all && inside;
            any = any || inside;
        }
        if (useOr ? any : all)
            out.push_back(contours[i]);
    }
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

namespace {

struct Point2D
{
    double r;
    double c;
};

bool pointInsideContour(const XldCont& contour, double row, double col)
{
    std::vector<Point2D> pts;
    pts.reserve(contour.size() + 1);
    for (size_t i = 0; i < contour.size(); ++i)
        pts.push_back({double(contour.y(i)), double(contour.x(i))});
    if (pts.size() < 2)
        return false;
    if (pts.front().r != pts.back().r || pts.front().c != pts.back().c)
        pts.push_back(pts.front());
    if (pts.size() < 4)
        return false;
    // HALCON 的 IsInside 实际上采用偶奇射线法，点落在边/顶点上时
    // 结果取决于边与射线的相对位置（探针：top 边/左上顶点=1，
    // 左下顶点=0）。因此不对边界做统一的“inside”特判。
    bool inside = false;
    for (size_t i = 0; i + 1 < pts.size(); ++i)
    {
        const Point2D& a = pts[i];
        const Point2D& b = pts[i + 1];
        if ((a.r > row) != (b.r > row))
        {
            const double xint =
                a.c + (row - a.r) * (b.c - a.c) / (b.r - a.r);
            if (col < xint)
                inside = !inside;
        }
    }
    return inside;
}

} // namespace

std::vector<int> testXldPoint(const std::vector<XldCont>& contours,
                              const std::vector<double>& rows,
                              const std::vector<double>& cols)
{
    if (rows.size() != cols.size())
        throw std::invalid_argument(
            "test_xld_point: rows/columns length mismatch");
    std::vector<int> out;
    if (contours.empty() || rows.empty())
        return out;
    if (contours.size() == 1)
    {
        for (size_t i = 0; i < rows.size(); ++i)
            out.push_back(pointInsideContour(contours[0], rows[i], cols[i])
                              ? 1
                              : 0);
        return out;
    }
    if (rows.size() == 1)
    {
        for (const XldCont& c : contours)
            out.push_back(pointInsideContour(c, rows[0], cols[0]) ? 1 : 0);
        return out;
    }
    if (contours.size() != rows.size())
        throw std::invalid_argument(
            "test_xld_point: number of points must equal number of contours");
    for (size_t i = 0; i < contours.size(); ++i)
        out.push_back(pointInsideContour(contours[i], rows[i], cols[i]) ? 1
                                                                         : 0);
    return out;
}

std::vector<XldCont> selectXldPoint(const std::vector<XldCont>& contours,
                                    double row, double col)
{
    std::vector<XldCont> out;
    for (const XldCont& c : contours)
        if (pointInsideContour(c, row, col))
            out.push_back(c);
    return out;
}

} // namespace hv
