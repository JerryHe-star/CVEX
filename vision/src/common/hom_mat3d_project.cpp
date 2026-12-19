#include "hom_mat3d_project.h"

#include <stdexcept>

namespace hv {

namespace {

std::vector<double> mul3x4x4(const double a[3][3], const double b[3][4],
                             const double c[4][4])
{
    double t[3][4] = {};
    double r[3][4] = {};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 4; ++j)
            for (int k = 0; k < 3; ++k)
                t[i][j] += a[i][k] * b[k][j];
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 4; ++j)
            for (int k = 0; k < 4; ++k)
                r[i][j] += t[i][k] * c[k][j];
    std::vector<double> out(12);
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 4; ++j)
            out[size_t(i * 4 + j)] = r[i][j];
    return out;
}

std::vector<double> mul3x4x4x3(const std::vector<double>& q,
                               const double m[4][3])
{
    std::vector<double> r(9, 0.0);
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            for (int k = 0; k < 4; ++k)
                r[size_t(i * 3 + j)] += q[size_t(i * 4 + k)] * m[k][j];
    return r;
}

std::vector<double> swapRowsCols(const std::vector<double>& r)
{
    static const int j[3] = {1, 0, 2};
    std::vector<double> p(9);
    for (int i = 0; i < 3; ++i)
        for (int k = 0; k < 3; ++k)
            p[size_t(i * 3 + k)] = r[size_t(j[i] * 3 + j[k])];
    return p;
}

} // namespace

std::vector<double> homMat3dProject(const std::vector<double>& homMat3d,
                                    double principalPointRow,
                                    double principalPointCol, double focus)
{
    if (homMat3d.size() != 12)
        throw std::invalid_argument(
            "hom_mat3d_project: hom_mat3d must have 12 values");
    if (focus <= 0.0)
        throw std::invalid_argument(
            "hom_mat3d_project: Focus must be > 0");
    const double f = focus;
    const double r = principalPointRow;
    const double c = principalPointCol;
    const double k[3][3] = {{f, 0.0, c}, {0.0, f, r}, {0.0, 0.0, 1.0}};
    const double t[3][4] = {{1.0, 0.0, 0.0, -c},
                            {0.0, 1.0, 0.0, -r},
                            {0.0, 0.0, 1.0, 0.0}};
    const double h[4][4] = {{homMat3d[0], homMat3d[1], homMat3d[2],
                             homMat3d[3]},
                            {homMat3d[4], homMat3d[5], homMat3d[6],
                             homMat3d[7]},
                            {homMat3d[8], homMat3d[9], homMat3d[10],
                             homMat3d[11]},
                            {0.0, 0.0, 0.0, 1.0}};
    const std::vector<double> q = mul3x4x4(k, t, h);
    const double m[4][3] = {{1.0, 0.0, 0.0},
                            {0.0, 1.0, 0.0},
                            {0.0, 0.0, f},
                            {0.0, 0.0, 1.0}};
    const std::vector<double> rmat = mul3x4x4x3(q, m);
    return swapRowsCols(rmat);
}

} // namespace hv
