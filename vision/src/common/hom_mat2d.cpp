#include "hom_mat2d.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

namespace hv {

namespace {

const double kPi = 3.14159265358979323846;

struct M3
{
    double v[9]; // row-major 3x3
};

M3 identity3()
{
    return M3{{1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0}};
}

M3 mul(const M3& a, const M3& b)
{
    M3 r{};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            for (int k = 0; k < 3; ++k)
                r.v[i * 3 + j] += a.v[i * 3 + k] * b.v[k * 3 + j];
    return r;
}

M3 transpose3(const M3& a)
{
    M3 r{};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            r.v[i * 3 + j] = a.v[j * 3 + i];
    return r;
}

double det3(const M3& a)
{
    return a.v[0] * (a.v[4] * a.v[8] - a.v[5] * a.v[7]) -
           a.v[1] * (a.v[3] * a.v[8] - a.v[5] * a.v[6]) +
           a.v[2] * (a.v[3] * a.v[7] - a.v[4] * a.v[6]);
}

M3 invert3(const M3& a)
{
    const double d = det3(a);
    if (std::fabs(d) < 1e-18)
        throw std::invalid_argument("hom_mat2d_invert: singular matrix");
    M3 r{};
    r.v[0] = (a.v[4] * a.v[8] - a.v[5] * a.v[7]) / d;
    r.v[1] = (a.v[2] * a.v[7] - a.v[1] * a.v[8]) / d;
    r.v[2] = (a.v[1] * a.v[5] - a.v[2] * a.v[4]) / d;
    r.v[3] = (a.v[5] * a.v[6] - a.v[3] * a.v[8]) / d;
    r.v[4] = (a.v[0] * a.v[8] - a.v[2] * a.v[6]) / d;
    r.v[5] = (a.v[2] * a.v[3] - a.v[0] * a.v[5]) / d;
    r.v[6] = (a.v[3] * a.v[7] - a.v[4] * a.v[6]) / d;
    r.v[7] = (a.v[1] * a.v[6] - a.v[0] * a.v[7]) / d;
    r.v[8] = (a.v[0] * a.v[4] - a.v[1] * a.v[3]) / d;
    return r;
}

M3 parseAny(const std::vector<double>& m)
{
    if (m.size() == 9)
        return M3{{m[0], m[1], m[2], m[3], m[4], m[5], m[6], m[7], m[8]}};
    if (m.size() == 6)
        return M3{{m[0], m[1], m[2], m[3], m[4], m[5], 0.0, 0.0, 1.0}};
    throw std::invalid_argument(
        "hom_mat2d: expected 6 (affine) or 9 (projective) matrix values");
}

M3 parseAffine(const std::vector<double>& m)
{
    if (m.size() != 6)
        throw std::invalid_argument(
            "hom_mat2d: affine operator expects 6 matrix values");
    return M3{{m[0], m[1], m[2], m[3], m[4], m[5], 0.0, 0.0, 1.0}};
}

std::vector<double> affineOut(const M3& m)
{
    return {m.v[0], m.v[1], m.v[2], m.v[3], m.v[4], m.v[5]};
}

std::vector<double> fullOut(const M3& m)
{
    return {m.v[0], m.v[1], m.v[2], m.v[3], m.v[4],
            m.v[5], m.v[6], m.v[7], m.v[8]};
}

M3 translateMat(double tx, double ty)
{
    M3 r = identity3();
    r.v[2] = tx;
    r.v[5] = ty;
    return r;
}

M3 rotateMat(double phi)
{
    const double c = std::cos(phi);
    const double s = std::sin(phi);
    M3 r = identity3();
    r.v[0] = c;
    r.v[1] = -s;
    r.v[3] = s;
    r.v[4] = c;
    return r;
}

M3 scaleMat(double sx, double sy)
{
    M3 r = identity3();
    r.v[0] = sx;
    r.v[4] = sy;
    return r;
}

M3 slantMat(double theta, const std::string& axisIn)
{
    const std::string axis = axisIn.empty() ? "x" : axisIn;
    const double c = std::cos(theta);
    const double s = std::sin(theta);
    M3 r = identity3();
    if (axis == "x")
    {
        r.v[0] = c;
        r.v[3] = s;
    }
    else if (axis == "y")
    {
        r.v[1] = -s;
        r.v[4] = c;
    }
    else
        throw std::invalid_argument("hom_mat2d_slant: Axis must be x or y");
    return r;
}

M3 reflectMat(double px, double py)
{
    const double len = std::hypot(px, py);
    if (len < 1e-18)
        throw std::invalid_argument(
            "hom_mat2d_reflect: reflection axis undefined");
    const double ux = px / len;
    const double uy = py / len;
    M3 r = identity3();
    r.v[0] = 2.0 * ux * ux - 1.0;
    r.v[1] = 2.0 * ux * uy;
    r.v[3] = r.v[1];
    r.v[4] = 2.0 * uy * uy - 1.0;
    return r;
}

M3 about(const M3& op, double px, double py)
{
    return mul(translateMat(px, py), mul(op, translateMat(-px, -py)));
}

} // namespace

std::vector<double> homMat2dIdentity()
{
    return affineOut(identity3());
}

std::vector<double> homMat2dTranslate(const std::vector<double>& m, double tx,
                                      double ty, bool local)
{
    const M3 base = parseAffine(m);
    const M3 op = translateMat(tx, ty);
    return affineOut(local ? mul(base, op) : mul(op, base));
}

std::vector<double> homMat2dRotate(const std::vector<double>& m, double phi,
                                   double px, double py, bool local)
{
    const M3 base = parseAffine(m);
    M3 op = rotateMat(phi);
    if (local)
        return affineOut(mul(base, op));
    op = about(op, px, py);
    return affineOut(mul(op, base));
}

std::vector<double> homMat2dScale(const std::vector<double>& m, double sx,
                                  double sy, double px, double py, bool local)
{
    const M3 base = parseAffine(m);
    M3 op = scaleMat(sx, sy);
    if (local)
        return affineOut(mul(base, op));
    op = about(op, px, py);
    return affineOut(mul(op, base));
}

std::vector<double> homMat2dSlant(const std::vector<double>& m, double theta,
                                  const std::string& axis, double px,
                                  double py, bool local)
{
    const M3 base = parseAffine(m);
    M3 op = slantMat(theta, axis);
    if (local)
        return affineOut(mul(base, op));
    op = about(op, px, py);
    return affineOut(mul(op, base));
}

std::vector<double> homMat2dReflect(const std::vector<double>& m, double px,
                                    double py, double qx, double qy, bool local)
{
    const M3 base = parseAffine(m);
    if (local)
        return affineOut(mul(base, reflectMat(px, py)));
    M3 op = reflectMat(qx - px, qy - py);
    op = about(op, px, py);
    return affineOut(mul(op, base));
}

std::vector<double> homMat2dCompose(const std::vector<double>& left,
                                    const std::vector<double>& right)
{
    return affineOut(mul(parseAffine(left), parseAffine(right)));
}

std::vector<double> homMat2dInvert(const std::vector<double>& m)
{
    return affineOut(invert3(parseAffine(m)));
}

std::vector<double> homMat2dTranspose(const std::vector<double>& m)
{
    return fullOut(transpose3(parseAny(m)));
}

double homMat2dDeterminant(const std::vector<double>& m)
{
    return det3(parseAny(m));
}

std::vector<double> homMat2dToAffinePar(const std::vector<double>& m)
{
    const M3 a = parseAffine(m);
    const double aa = a.v[0], b = a.v[1], tx = a.v[2];
    const double c = a.v[3], d = a.v[4], ty = a.v[5];
    const double sx = std::hypot(aa, c);
    const double sy = std::hypot(b, d);
    double phi = 0.0, theta = 0.0;
    if (sx > 0.0)
        phi = std::atan2(c, aa);
    if (sy > 0.0)
    {
        const double cp = std::cos(phi);
        const double sp = std::sin(phi);
        const double xp = b * cp + d * sp;
        const double yp = -b * sp + d * cp;
        theta = std::atan2(-xp, yp);
        // HALCON reports a reflection as Theta = -pi.
        if (theta > kPi - 1e-12)
            theta -= 2.0 * kPi;
    }
    return {sx, sy, phi, theta, tx, ty};
}

std::vector<double> affineTransPoint2d(const std::vector<double>& m, double px,
                                       double py)
{
    const M3 a = parseAffine(m);
    return {a.v[0] * px + a.v[1] * py + a.v[2],
            a.v[3] * px + a.v[4] * py + a.v[5]};
}

std::vector<double> affineTransPixel(const std::vector<double>& m, double row,
                                     double col)
{
    const std::vector<double> q = affineTransPoint2d(m, row + 0.5, col + 0.5);
    return {q[0] - 0.5, q[1] - 0.5};
}

} // namespace hv
