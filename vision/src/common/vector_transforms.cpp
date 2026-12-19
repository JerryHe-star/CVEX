#include "vector_transforms.h"

#include <cmath>
#include <stdexcept>
#include <vector>

namespace hv {

namespace {

void validateSizes(const std::vector<double>& px,
                   const std::vector<double>& py,
                   const std::vector<double>& qx,
                   const std::vector<double>& qy, size_t minPoints)
{
    if (px.size() != py.size() || px.size() != qx.size() ||
        px.size() != qy.size())
        throw std::invalid_argument("vector_to_*: point arrays differ in length");
    if (px.size() < minPoints)
        throw std::invalid_argument("vector_to_*: too few point correspondences");
}

std::vector<double> similarityOrRigid(const std::vector<double>& px,
                                      const std::vector<double>& py,
                                      const std::vector<double>& qx,
                                      const std::vector<double>& qy,
                                      bool similarity)
{
    validateSizes(px, py, qx, qy, 2);
    const size_t n = px.size();
    double pxm = 0.0, pym = 0.0, qxm = 0.0, qym = 0.0;
    for (size_t i = 0; i < n; ++i)
    {
        pxm += px[i];
        pym += py[i];
        qxm += qx[i];
        qym += qy[i];
    }
    pxm /= double(n);
    pym /= double(n);
    qxm /= double(n);
    qym /= double(n);
    double a = 0.0, b = 0.0, denom = 0.0;
    for (size_t i = 0; i < n; ++i)
    {
        const double x = px[i] - pxm, y = py[i] - pym;
        const double u = qx[i] - qxm, v = qy[i] - qym;
        a += x * u + y * v;
        b += x * v - y * u;
        denom += x * x + y * y;
    }
    if (!(denom > 0.0))
        throw std::invalid_argument("vector_to_*: degenerate source points");
    const double theta = std::atan2(b, a);
    const double c = std::cos(theta), s = std::sin(theta);
    double scale = 1.0;
    if (similarity)
        scale = (a * c + b * s) / denom;
    const double aa = scale * c, ab = -scale * s;
    const double ac = scale * s, ad = scale * c;
    const double tx = qxm - (aa * pxm + ab * pym);
    const double ty = qym - (ac * pxm + ad * pym);
    return {aa, ab, tx, ac, ad, ty};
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

} // namespace

std::vector<double> vectorAngleToRigid(double row1, double column1,
                                       double angle1, double row2,
                                       double column2, double angle2)
{
    const double phi = angle2 - angle1;
    const double c = std::cos(phi), s = std::sin(phi);
    const double tx = row2 - (c * row1 - s * column1);
    const double ty = column2 - (s * row1 + c * column1);
    return {c, -s, tx, s, c, ty};
}

std::vector<double> vectorToRigid(const std::vector<double>& px,
                                  const std::vector<double>& py,
                                  const std::vector<double>& qx,
                                  const std::vector<double>& qy)
{
    return similarityOrRigid(px, py, qx, qy, false);
}

std::vector<double> vectorToSimilarity(const std::vector<double>& px,
                                       const std::vector<double>& py,
                                       const std::vector<double>& qx,
                                       const std::vector<double>& qy)
{
    return similarityOrRigid(px, py, qx, qy, true);
}

std::vector<double> vectorToHomMat2d(const std::vector<double>& px,
                                     const std::vector<double>& py,
                                     const std::vector<double>& qx,
                                     const std::vector<double>& qy)
{
    validateSizes(px, py, qx, qy, 3);
    const size_t n = px.size();
    double Ax[3][3] = {}, bx[3] = {};
    double Ay[3][3] = {}, by[3] = {};
    for (size_t i = 0; i < n; ++i)
    {
        const double f[3] = {px[i], py[i], 1.0};
        for (int r = 0; r < 3; ++r)
        {
            for (int c = 0; c < 3; ++c)
            {
                Ax[r][c] += f[r] * f[c];
                Ay[r][c] += f[r] * f[c];
            }
            bx[r] += f[r] * qx[i];
            by[r] += f[r] * qy[i];
        }
    }
    double cx[3] = {}, cy[3] = {};
    if (!solve3(Ax, bx, cx) || !solve3(Ay, by, cy))
        throw std::invalid_argument("vector_to_hom_mat2d: singular points");
    return {cx[0], cx[1], cx[2], cy[0], cy[1], cy[2]};
}

} // namespace hv
