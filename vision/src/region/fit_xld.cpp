#include "fit_xld.h"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <vector>

namespace hv {

namespace {

constexpr double kPi = 3.14159265358979323846;

double normAngle(double a);

struct Pt
{
    double x = 0.0; // col
    double y = 0.0; // row
    Pt() = default;
    Pt(double cx, double cy) : x(cx), y(cy) {}
};

std::vector<Pt> contourPoints(const XldCont& c)
{
    std::vector<Pt> pts;
    pts.reserve(c.size());
    for (size_t i = 0; i < c.size(); ++i)
        pts.emplace_back((double)c.x(i), (double)c.y(i));
    return pts;
}

/// 按 HALCON 语义取拟合点：去掉两端 ClippingEndPoints，MaxNumPoints 均匀抽样。
std::vector<Pt> samplePoints(const std::vector<Pt>& pts, int maxNumPoints,
                             int clippingEndPoints)
{
    const int n = (int)pts.size();
    if (n <= 0)
        return {};
    const int clip = std::max(0, clippingEndPoints);
    int lo = std::min(clip, n);
    int hi = std::max(lo, n - clip);
    if (hi - lo < 2)
        return {};
    std::vector<Pt> out;
    if (maxNumPoints > 0 && hi - lo > maxNumPoints)
    {
        // HALCON 的均匀抽样：包含首尾两点，索引四舍五入。
        out.reserve(size_t(maxNumPoints));
        if (maxNumPoints == 1)
        {
            out.push_back(pts[size_t(lo)]);
        }
        else
        {
            const double step = double(hi - lo - 1) / double(maxNumPoints - 1);
            for (int k = 0; k < maxNumPoints; ++k)
            {
                int idx = lo + (int)std::lround(k * step);
                if (idx >= hi)
                    idx = hi - 1;
                out.push_back(pts[size_t(idx)]);
            }
        }
    }
    else
    {
        out.assign(pts.begin() + lo, pts.begin() + hi);
    }
    return out;
}

double median(std::vector<double> v)
{
    if (v.empty())
        return 0.0;
    const size_t m = v.size() / 2;
    std::nth_element(v.begin(), v.begin() + m, v.end());
    double med = v[m];
    if ((v.size() & 1) == 0)
    {
        std::nth_element(v.begin(), v.begin() + m - 1, v.end());
        med = 0.5 * (med + v[m - 1]);
    }
    return med;
}

/// 稳健尺度：1.4826 * MAD。
double robustScale(const std::vector<double>& r)
{
    std::vector<double> a;
    a.reserve(r.size());
    for (double v : r)
        a.push_back(std::fabs(v));
    return 1.4826 * median(std::move(a));
}

bool solve3(double A[3][3], double b[3], double x[3])
{
    double m[3][4];
    for (int i = 0; i < 3; ++i)
    {
        for (int j = 0; j < 3; ++j)
            m[i][j] = A[i][j];
        m[i][3] = b[i];
    }
    for (int col = 0; col < 3; ++col)
    {
        int piv = col;
        for (int r = col + 1; r < 3; ++r)
            if (std::fabs(m[r][col]) > std::fabs(m[piv][col]))
                piv = r;
        if (std::fabs(m[piv][col]) < 1e-18)
            return false;
        if (piv != col)
            for (int j = col; j < 4; ++j)
                std::swap(m[piv][j], m[col][j]);
        const double d = m[col][col];
        for (int j = col; j < 4; ++j)
            m[col][j] /= d;
        for (int r = 0; r < 3; ++r)
        {
            if (r == col)
                continue;
            const double f = m[r][col];
            if (f == 0.0)
                continue;
            for (int j = col; j < 4; ++j)
                m[r][j] -= f * m[col][j];
        }
    }
    for (int i = 0; i < 3; ++i)
        x[i] = m[i][3];
    return true;
}

/// 高斯消元解 n×n（n<=6）。
bool solveN(std::vector<std::vector<double>> A, std::vector<double> b,
            std::vector<double>& x)
{
    const int n = (int)b.size();
    for (int col = 0; col < n; ++col)
    {
        int piv = col;
        for (int r = col + 1; r < n; ++r)
            if (std::fabs(A[r][col]) > std::fabs(A[piv][col]))
                piv = r;
        if (std::fabs(A[piv][col]) < 1e-18)
            return false;
        if (piv != col)
        {
            std::swap(A[piv], A[col]);
            std::swap(b[piv], b[col]);
        }
        const double d = A[col][col];
        for (int j = col; j < n; ++j)
            A[col][j] /= d;
        b[col] /= d;
        for (int r = 0; r < n; ++r)
        {
            if (r == col)
                continue;
            const double f = A[r][col];
            if (f == 0.0)
                continue;
            for (int j = col; j < n; ++j)
                A[r][j] -= f * A[col][j];
            b[r] -= f * b[col];
        }
    }
    x = b;
    return true;
}

struct Conic
{
    double A = 0, B = 0, C = 0, D = 0, E = 0, F = 0;
};

/// 加权二次曲线拟合：归一化坐标下令 F=-1，解 5 个系数。
bool fitConic(const std::vector<Pt>& pts, const std::vector<double>& w,
              Conic& out)
{
    double mx = 0, my = 0, sw = 0;
    for (size_t i = 0; i < pts.size(); ++i)
    {
        mx += w[i] * pts[i].x;
        my += w[i] * pts[i].y;
        sw += w[i];
    }
    if (!(sw > 0.0))
        return false;
    mx /= sw;
    my /= sw;
    double s2 = 0;
    for (size_t i = 0; i < pts.size(); ++i)
    {
        const double dx = pts[i].x - mx, dy = pts[i].y - my;
        s2 += w[i] * (dx * dx + dy * dy);
    }
    const double s = std::sqrt(s2 / sw);
    if (!(s > 0.0))
        return false;

    double M[5][5] = {};
    double rhs[5] = {};
    for (size_t i = 0; i < pts.size(); ++i)
    {
        const double x = (pts[i].x - mx) / s;
        const double y = (pts[i].y - my) / s;
        const double row[5] = {x * x, x * y, y * y, x, y};
        for (int a = 0; a < 5; ++a)
        {
            rhs[a] += w[i] * row[a];
            for (int b = 0; b < 5; ++b)
                M[a][b] += w[i] * row[a] * row[b];
        }
    }
    std::vector<std::vector<double>> A(5, std::vector<double>(5));
    std::vector<double> b(5), sol;
    for (int i = 0; i < 5; ++i)
    {
        for (int j = 0; j < 5; ++j)
            A[i][j] = M[i][j];
        b[i] = rhs[i];
    }
    if (!solveN(A, b, sol))
        return false;
    const double a = sol[0], bb = sol[1], c = sol[2], d = sol[3], e = sol[4];
    // 反归一化：x'=(x-mx)/s。
    out.A = a / (s * s);
    out.B = bb / (s * s);
    out.C = c / (s * s);
    out.D = d / s - 2.0 * a * mx / (s * s) - bb * my / (s * s);
    out.E = e / s - bb * mx / (s * s) - 2.0 * c * my / (s * s);
    out.F = a * mx * mx / (s * s) + bb * mx * my / (s * s) +
            c * my * my / (s * s) - d * mx / s - e * my / s - 1.0;
    return true;
}

/// 二次曲线 → 椭圆参数（HALCON 的 Phi 以 y 向上为正）。
bool conicToEllipse(const Conic& k, double& cx, double& cy, double& phi,
                    double& r1, double& r2)
{
    const double den = k.B * k.B - 4.0 * k.A * k.C;
    if (!(den < 0.0))
        return false;
    cx = (2.0 * k.C * k.D - k.B * k.E) / den;
    cy = (2.0 * k.A * k.E - k.B * k.D) / den;
    const double f0 = k.A * cx * cx + k.B * cx * cy + k.C * cy * cy +
                      k.D * cx + k.E * cy + k.F;
    const double theta = 0.5 * std::atan2(k.B, k.A - k.C);
    const double c = std::cos(theta), s = std::sin(theta);
    const double a2 = k.A * c * c + k.B * c * s + k.C * s * s;
    const double c2 = k.A * s * s - k.B * c * s + k.C * c * c;
    if (!(a2 > 0.0) || !(c2 > 0.0) || !(f0 < 0.0))
        return false;
    r1 = std::sqrt(-f0 / a2);
    r2 = std::sqrt(-f0 / c2);
    double th = theta;
    if (r1 < r2)
    {
        std::swap(r1, r2);
        th += kPi * 0.5;
    }
    phi = -th; // y-up
    phi = normAngle(phi);
    if (phi > kPi * 0.5)
        phi -= kPi;
    return true;
}

/// 单位方向（dy,dx）→ 法向（nr,nc），并保证 dist >= 0。
void normalFromDirection(double dy, double dx, double rowMean, double colMean,
                         double& nr, double& nc, double& dist)
{
    const double len = std::hypot(dy, dx);
    if (len <= 0.0)
    {
        nr = 1.0;
        nc = 0.0;
        dist = rowMean;
        return;
    }
    // 法向 = (dx, -dy) / len
    nr = dx / len;
    nc = -dy / len;
    dist = nr * rowMean + nc * colMean;
    if (dist < 0.0)
    {
        nr = -nr;
        nc = -nc;
        dist = -dist;
    }
}

/// 加权总最小二乘直线：返回 (dy,dx) 方向与中心。
void fitLineTls(const std::vector<Pt>& pts, const std::vector<double>& w,
                double& dy, double& dx, double& cy, double& cx)
{
    double sw = 0.0, sy = 0.0, sx = 0.0;
    for (size_t i = 0; i < pts.size(); ++i)
    {
        sw += w[i];
        sy += w[i] * pts[i].y;
        sx += w[i] * pts[i].x;
    }
    cy = sy / sw;
    cx = sx / sw;
    double syy = 0.0, sxx = 0.0, sxy = 0.0;
    for (size_t i = 0; i < pts.size(); ++i)
    {
        const double yy = pts[i].y - cy;
        const double xx = pts[i].x - cx;
        syy += w[i] * yy * yy;
        sxx += w[i] * xx * xx;
        sxy += w[i] * xx * yy;
    }
    // 2x2 对称阵的主特征向量。
    const double tr = syy + sxx;
    const double dif = syy - sxx;
    const double disc = std::sqrt(dif * dif + 4.0 * sxy * sxy);
    const double l1 = 0.5 * (tr + disc);
    // (syy - l1) * vy + sxy * vx = 0
    dy = sxy;
    dx = l1 - syy;
    if (std::fabs(dy) + std::fabs(dx) < 1e-15)
    {
        dy = 0.0;
        dx = 1.0;
    }
    const double len = std::hypot(dy, dx);
    dy /= len;
    dx /= len;
}

std::vector<double> unitWeights(size_t n)
{
    return std::vector<double>(n, 1.0);
}

/// 稳健重加权：mode = 1 huber, 2 tukey。
void reweight(const std::vector<double>& resid, double clippingFactor,
              int mode, std::vector<double>& w)
{
    const double sigma = robustScale(resid);
    if (!(sigma > 0.0))
    {
        std::fill(w.begin(), w.end(), 1.0);
        return;
    }
    const double c = clippingFactor * sigma;
    for (size_t i = 0; i < resid.size(); ++i)
    {
        const double a = std::fabs(resid[i]);
        if (mode == 2)
        {
            if (a >= c)
                w[i] = 0.0;
            else
            {
                const double t = a / c;
                w[i] = (1.0 - t * t) * (1.0 - t * t);
            }
        }
        else
        {
            w[i] = (a <= c) ? 1.0 : c / a;
        }
    }
}

bool isClosed(const std::vector<Pt>& pts, double maxClosureDist)
{
    if (pts.size() < 2)
        return false;
    const double d = std::hypot(pts.front().x - pts.back().x,
                                pts.front().y - pts.back().y);
    return d <= maxClosureDist;
}

double signedArea(const std::vector<Pt>& pts)
{
    double a = 0.0;
    for (size_t i = 0; i + 1 < pts.size(); ++i)
        a += pts[i].x * pts[i + 1].y - pts[i + 1].x * pts[i].y;
    if (pts.size() > 1)
        a += pts.back().x * pts.front().y - pts.front().x * pts.back().y;
    return 0.5 * a;
}

std::string pointOrder(const std::vector<Pt>& pts)
{
    // HALCON 的角度以“y 向上”为正；图像坐标 y 向下，因此有向面积符号相反。
    return signedArea(pts) <= 0.0 ? "positive" : "negative";
}

double normAngle(double a)
{
    while (a < 0.0)
        a += 2.0 * kPi;
    while (a >= 2.0 * kPi)
        a -= 2.0 * kPi;
    return a;
}

} // namespace

LineFitResult fitLineContourXld(const XldCont& contour,
                                const std::string& algorithm, int maxNumPoints,
                                int clippingEndPoints, int iterations,
                                double clippingFactor)
{
    const std::vector<Pt> all = contourPoints(contour);
    const std::vector<Pt> pts =
        samplePoints(all, maxNumPoints, clippingEndPoints);
    if (pts.size() < 2)
        throw std::invalid_argument("fit_line_contour_xld: too few points");

    const bool huber = algorithm == "huber";
    const bool tukey = algorithm == "tukey";
    if (!huber && !tukey && algorithm != "regression")
        throw std::invalid_argument("fit_line_contour_xld: invalid algorithm");

    std::vector<double> w = unitWeights(pts.size());
    double dy = 0.0, dx = 1.0, cy = 0.0, cx = 0.0;
    fitLineTls(pts, w, dy, dx, cy, cx);

    if (huber || tukey)
    {
        const int iters = std::max(0, iterations);
        for (int it = 0; it < iters; ++it)
        {
            double nr, nc, dist;
            normalFromDirection(dy, dx, cy, cx, nr, nc, dist);
            std::vector<double> resid(pts.size());
            for (size_t i = 0; i < pts.size(); ++i)
                resid[i] = nr * pts[i].y + nc * pts[i].x - dist;
            reweight(resid, clippingFactor, tukey ? 2 : 1, w);
            fitLineTls(pts, w, dy, dx, cy, cx);
        }
    }

    double nr, nc, dist;
    normalFromDirection(dy, dx, cy, cx, nr, nc, dist);

    auto project = [&](const Pt& p) {
        const double d = nr * p.y + nc * p.x - dist;
        return Pt{p.x - d * nc, p.y - d * nr};
    };
    const Pt b = all.empty() ? project(pts.front()) : project(all.front());
    const Pt e = all.empty() ? project(pts.back()) : project(all.back());

    LineFitResult r;
    r.rowBegin = b.y;
    r.colBegin = b.x;
    r.rowEnd = e.y;
    r.colEnd = e.x;
    r.nr = nr;
    r.nc = nc;
    r.dist = dist;
    return r;
}

CircleFitResult fitCircleContourXld(const XldCont& contour,
                                    const std::string& algorithm,
                                    int maxNumPoints, double maxClosureDist,
                                    int clippingEndPoints, int iterations,
                                    double clippingFactor)
{
    const std::vector<Pt> all = contourPoints(contour);
    const std::vector<Pt> pts =
        samplePoints(all, maxNumPoints, clippingEndPoints);
    if (pts.size() < 3)
        throw std::invalid_argument("fit_circle_contour_xld: too few points");

    const bool huber = algorithm == "ahuber" || algorithm == "geohuber";
    const bool tukey = algorithm == "atukey" || algorithm == "geotukey";
    const bool geometric = algorithm == "geometric" || huber || tukey;
    if (!geometric && algorithm != "algebraic" && !huber && !tukey)
        throw std::invalid_argument("fit_circle_contour_xld: invalid algorithm");

    std::vector<double> w = unitWeights(pts.size());
    double cx = 0.0, cy = 0.0, rad = 0.0;

    auto algebraic = [&]() -> bool {
        double Sx = 0, Sy = 0, Sxx = 0, Syy = 0, Sxy = 0;
        double Sxz = 0, Syz = 0, Sz = 0, Sw = 0;
        for (size_t i = 0; i < pts.size(); ++i)
        {
            const double x = pts[i].x, y = pts[i].y;
            const double z = x * x + y * y;
            Sw += w[i];
            Sx += w[i] * x;
            Sy += w[i] * y;
            Sxx += w[i] * x * x;
            Syy += w[i] * y * y;
            Sxy += w[i] * x * y;
            Sxz += w[i] * x * z;
            Syz += w[i] * y * z;
            Sz += w[i] * z;
        }
        double A[3][3] = {{Sxx, Sxy, Sx}, {Sxy, Syy, Sy}, {Sx, Sy, Sw}};
        double b[3] = {-Sxz, -Syz, -Sz};
        double sol[3];
        if (!solve3(A, b, sol))
            return false;
        const double ncx = -0.5 * sol[0];
        const double ncy = -0.5 * sol[1];
        const double c = sol[2];
        const double r2v = ncx * ncx + ncy * ncy - c;
        if (!(r2v > 1e-12))
            return false;
        const double nr = std::sqrt(r2v);
        if (!std::isfinite(ncx) || !std::isfinite(ncy) || !std::isfinite(nr))
            return false;
        cx = ncx;
        cy = ncy;
        rad = nr;
        return true;
    };

    auto geometricStep = [&]() {
        double A[3][3] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}};
        double b[3] = {0, 0, 0};
        for (size_t i = 0; i < pts.size(); ++i)
        {
            const double dx = pts[i].x - cx;
            const double dy = pts[i].y - cy;
            const double d = std::hypot(dx, dy);
            if (d < 1e-12)
                continue;
            const double J[3] = {-dx / d, -dy / d, -1.0};
            const double res = d - rad;
            for (int r = 0; r < 3; ++r)
            {
                b[r] -= w[i] * J[r] * res;
                for (int c = 0; c < 3; ++c)
                    A[r][c] += w[i] * J[r] * J[c];
            }
        }
        double sol[3];
        if (!solve3(A, b, sol))
            return;
        cx += sol[0];
        cy += sol[1];
        rad += sol[2];
    };

    if (!algebraic())
        throw std::runtime_error("fit_circle_contour_xld: fit failed");
    if (geometric)
    {
        for (int it = 0; it < 5; ++it)
            geometricStep();
    }
    if (huber || tukey)
    {
        const int iters = std::max(0, iterations);
        for (int it = 0; it < iters; ++it)
        {
            std::vector<double> resid(pts.size());
            for (size_t i = 0; i < pts.size(); ++i)
                resid[i] = std::hypot(pts[i].x - cx, pts[i].y - cy) - rad;
            reweight(resid, clippingFactor, tukey ? 2 : 1, w);
            const double oldCx = cx, oldCy = cy, oldR = rad;
            if (!algebraic())
            {
                cx = oldCx;
                cy = oldCy;
                rad = oldR;
                break;
            }
            if (geometric)
                for (int k = 0; k < 3; ++k)
                    geometricStep();
            if (!(rad > 1e-9) || !std::isfinite(cx) || !std::isfinite(cy) ||
                !std::isfinite(rad))
            {
                cx = oldCx;
                cy = oldCy;
                rad = oldR;
                break;
            }
        }
    }

    CircleFitResult r;
    r.row = cy;
    r.column = cx;
    r.radius = rad;
    r.pointOrder = pointOrder(all);
    if (isClosed(all, maxClosureDist))
    {
        r.startPhi = 0.0;
        r.endPhi = 2.0 * kPi;
    }
    else
    {
        const Pt& p0 = all.front();
        const Pt& p1 = all.back();
        double sp = normAngle(std::atan2(-(p0.y - cy), p0.x - cx));
        double ep = normAngle(std::atan2(-(p1.y - cy), p1.x - cx));
        if (ep < sp)
            ep += 2.0 * kPi;
        r.startPhi = sp;
        r.endPhi = ep;
    }
    return r;
}

EllipseFitResult fitEllipseContourXld(
    const XldCont& contour, const std::string& algorithm, int maxNumPoints,
    double maxClosureDist, int clippingEndPoints, int vossTabSize,
    int iterations, double clippingFactor)
{
    (void)vossTabSize;
    const std::vector<Pt> all = contourPoints(contour);
    const std::vector<Pt> pts =
        samplePoints(all, maxNumPoints, clippingEndPoints);
    if (pts.size() < 5)
        throw std::invalid_argument("fit_ellipse_contour_xld: too few points");

    const bool geometric = algorithm == "geometric" ||
                           algorithm == "geohuber" ||
                           algorithm == "geotukey";
    const bool huber = algorithm == "fhuber" || algorithm == "geohuber";
    const bool tukey = algorithm == "ftukey" || algorithm == "geotukey";
    if (!geometric && !huber && !tukey && algorithm != "fitzgibbon" &&
        algorithm != "voss" && algorithm != "focpoints")
        throw std::invalid_argument("fit_ellipse_contour_xld: invalid algorithm");

    std::vector<double> w = unitWeights(pts.size());
    Conic k;
    double cx = 0.0, cy = 0.0, r1 = 0.0, r2 = 0.0, phi = 0.0;
    if (!fitConic(pts, w, k) || !conicToEllipse(k, cx, cy, phi, r1, r2))
        throw std::runtime_error("fit_ellipse_contour_xld: fit failed");

    if (huber || tukey)
    {
        const int iters = std::max(0, iterations);
        for (int it = 0; it < iters; ++it)
        {
            std::vector<double> resid(pts.size());
            const double c = std::cos(phi), s = std::sin(phi);
            for (size_t i = 0; i < pts.size(); ++i)
            {
                const double dx = pts[i].x - cx, dy = pts[i].y - cy;
                const double u = dx * c - dy * s;
                const double v = -dx * s - dy * c;
                const double q = (u * u) / (r1 * r1) + (v * v) / (r2 * r2);
                resid[i] = (q - 1.0) * std::min(r1, r2);
            }
            reweight(resid, clippingFactor, tukey ? 2 : 1, w);
            if (!fitConic(pts, w, k) || !conicToEllipse(k, cx, cy, phi, r1, r2))
                break;
        }
    }

    EllipseFitResult r;
    r.row = cy;
    r.column = cx;
    r.phi = phi;
    r.radius1 = r1;
    r.radius2 = r2;
    r.pointOrder = pointOrder(all);
    if (isClosed(all, maxClosureDist))
    {
        r.startPhi = 0.0;
        r.endPhi = 2.0 * kPi;
    }
    else
    {
        auto angleOf = [&](const Pt& p) {
            const double dx = p.x - cx, dy = p.y - cy;
            // HALCON Phi 以 y 向上为正：u 沿 Radius1，v 沿 Radius2。
            const double u = dx * std::cos(phi) - dy * std::sin(phi);
            const double v = -dx * std::sin(phi) - dy * std::cos(phi);
            return normAngle(std::atan2(v / r2, u / r1));
        };
        double sp = angleOf(all.front());
        double ep = angleOf(all.back());
        if (ep < sp)
            ep += 2.0 * kPi;
        r.startPhi = sp;
        r.endPhi = ep;
    }
    return r;
}

Rectangle2FitResult fitRectangle2ContourXld(
    const XldCont& contour, const std::string& algorithm, int maxNumPoints,
    double maxClosureDist, int clippingEndPoints, int iterations,
    double clippingFactor)
{
    const std::vector<Pt> all = contourPoints(contour);
    const std::vector<Pt> pts =
        samplePoints(all, maxNumPoints, clippingEndPoints);
    if (pts.size() < 4)
        throw std::invalid_argument(
            "fit_rectangle2_contour_xld: too few points");
    const bool huber = algorithm == "huber";
    const bool tukey = algorithm == "tukey";
    if (!huber && !tukey && algorithm != "regression")
        throw std::invalid_argument(
            "fit_rectangle2_contour_xld: invalid algorithm");

    double mx = 0.0, my = 0.0;
    for (const Pt& p : pts)
    {
        mx += p.x;
        my += p.y;
    }
    mx /= double(pts.size());
    my /= double(pts.size());
    double sxx = 0.0, syy = 0.0, sxy = 0.0;
    for (const Pt& p : pts)
    {
        const double dx = p.x - mx, dy = p.y - my;
        sxx += dx * dx;
        syy += dy * dy;
        sxy += dx * dy;
    }
    double phi = 0.5 * std::atan2(2.0 * sxy, sxx - syy);

    // 在 (u,v) 坐标系里迭代：按最近边分配点，边位置取加权均值。
    double umin = 0.0, umax = 0.0, vmin = 0.0, vmax = 0.0;
    std::vector<double> w = unitWeights(pts.size());
    const bool robust = huber || tukey;
    const int outer = robust ? 12 : 1;
    for (int it = 0; it < outer; ++it)
    {
        const double c = std::cos(phi), s = std::sin(phi);
        double sumU[2] = {0, 0}, sumV[2] = {0, 0}, wU[2] = {0, 0}, wV[2] = {0, 0};
        for (size_t i = 0; i < pts.size(); ++i)
        {
            const double dx = pts[i].x - mx, dy = pts[i].y - my;
            const double u = dx * c + dy * s;
            const double v = -dx * s + dy * c;
            const double du = std::min(std::fabs(u - umin), std::fabs(u - umax));
            const double dv = std::min(std::fabs(v - vmin), std::fabs(v - vmax));
            if (du <= dv)
            {
                const int side = std::fabs(u - umin) <= std::fabs(u - umax) ? 0 : 1;
                sumU[side] += w[i] * u;
                wU[side] += w[i];
            }
            else
            {
                const int side = std::fabs(v - vmin) <= std::fabs(v - vmax) ? 0 : 1;
                sumV[side] += w[i] * v;
                wV[side] += w[i];
            }
        }
        double nUmin = wU[0] > 0 ? sumU[0] / wU[0] : umin;
        double nUmax = wU[1] > 0 ? sumU[1] / wU[1] : umax;
        double nVmin = wV[0] > 0 ? sumV[0] / wV[0] : vmin;
        double nVmax = wV[1] > 0 ? sumV[1] / wV[1] : vmax;
        if (it == 0)
        {
            nUmin = 1e300;
            nUmax = -1e300;
            nVmin = 1e300;
            nVmax = -1e300;
            for (const Pt& p : pts)
            {
                const double dx = p.x - mx, dy = p.y - my;
                const double u = dx * c + dy * s;
                const double v = -dx * s + dy * c;
                nUmin = std::min(nUmin, u);
                nUmax = std::max(nUmax, u);
                nVmin = std::min(nVmin, v);
                nVmax = std::max(nVmax, v);
            }
        }
        umin = nUmin;
        umax = nUmax;
        vmin = nVmin;
        vmax = nVmax;
        mx += 0.5 * (umin + umax) * c - 0.5 * (vmin + vmax) * s;
        my += 0.5 * (umin + umax) * s + 0.5 * (vmin + vmax) * c;
        umin -= 0.5 * (umin + umax);
        umax -= 0.5 * (umin + umax);
        vmin -= 0.5 * (vmin + vmax);
        vmax -= 0.5 * (vmin + vmax);

        if (huber || tukey)
        {
            std::vector<double> resid(pts.size());
            for (size_t i = 0; i < pts.size(); ++i)
            {
                const double dx = pts[i].x - mx, dy = pts[i].y - my;
                const double u = dx * c + dy * s;
                const double v = -dx * s + dy * c;
                resid[i] = std::min(
                    std::min(std::fabs(u - umin), std::fabs(u - umax)),
                    std::min(std::fabs(v - vmin), std::fabs(v - vmax)));
            }
            reweight(resid, clippingFactor, tukey ? 2 : 1, w);
            (void)iterations;
        }
    }

    Rectangle2FitResult r;
    r.row = my;
    r.column = mx;
    r.phi = -phi;
    while (r.phi <= -kPi * 0.5)
        r.phi += kPi;
    while (r.phi > kPi * 0.5)
        r.phi -= kPi;
    r.length1 = 0.5 * (umax - umin);
    r.length2 = 0.5 * (vmax - vmin);
    r.pointOrder = pointOrder(all);
    (void)maxClosureDist;
    return r;
}

// ---- 批量版本

std::vector<LineFitResult> fitLineContourXld(
    const std::vector<XldCont>& contours, const std::string& algorithm,
    int maxNumPoints, int clippingEndPoints, int iterations,
    double clippingFactor)
{
    std::vector<LineFitResult> out;
    out.reserve(contours.size());
    for (const XldCont& c : contours)
        out.push_back(fitLineContourXld(c, algorithm, maxNumPoints,
                                        clippingEndPoints, iterations,
                                        clippingFactor));
    return out;
}

std::vector<CircleFitResult> fitCircleContourXld(
    const std::vector<XldCont>& contours, const std::string& algorithm,
    int maxNumPoints, double maxClosureDist, int clippingEndPoints,
    int iterations, double clippingFactor)
{
    std::vector<CircleFitResult> out;
    out.reserve(contours.size());
    for (const XldCont& c : contours)
        out.push_back(fitCircleContourXld(c, algorithm, maxNumPoints,
                                          maxClosureDist, clippingEndPoints,
                                          iterations, clippingFactor));
    return out;
}

std::vector<EllipseFitResult> fitEllipseContourXld(
    const std::vector<XldCont>& contours, const std::string& algorithm,
    int maxNumPoints, double maxClosureDist, int clippingEndPoints,
    int vossTabSize, int iterations, double clippingFactor)
{
    std::vector<EllipseFitResult> out;
    out.reserve(contours.size());
    for (const XldCont& c : contours)
        out.push_back(fitEllipseContourXld(
            c, algorithm, maxNumPoints, maxClosureDist, clippingEndPoints,
            vossTabSize, iterations, clippingFactor));
    return out;
}

std::vector<Rectangle2FitResult> fitRectangle2ContourXld(
    const std::vector<XldCont>& contours, const std::string& algorithm,
    int maxNumPoints, double maxClosureDist, int clippingEndPoints,
    int iterations, double clippingFactor)
{
    std::vector<Rectangle2FitResult> out;
    out.reserve(contours.size());
    for (const XldCont& c : contours)
        out.push_back(fitRectangle2ContourXld(
            c, algorithm, maxNumPoints, maxClosureDist, clippingEndPoints,
            iterations, clippingFactor));
    return out;
}

} // namespace hv
