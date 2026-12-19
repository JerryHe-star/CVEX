#include "projective_transforms.h"

#include <opencv2/core.hpp>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

namespace hv {

namespace {

void validatePoints(const std::vector<double>& px,
                    const std::vector<double>& py,
                    const std::vector<double>& qx,
                    const std::vector<double>& qy, size_t minPoints)
{
    if (px.size() != py.size() || px.size() != qx.size() ||
        px.size() != qy.size())
        throw std::invalid_argument("vector_to_proj_hom_mat2d: length mismatch");
    if (px.size() < minPoints)
        throw std::invalid_argument(
            "vector_to_proj_hom_mat2d: at least 4 point pairs required");
}

cv::Mat dltSystem(const std::vector<double>& px,
                  const std::vector<double>& py,
                  const std::vector<double>& qx,
                  const std::vector<double>& qy, bool normalized)
{
    const size_t n = px.size();
    cv::Mat A(int(2 * n), 9, CV_64F, cv::Scalar(0));
    for (size_t i = 0; i < n; ++i)
    {
        const double x = px[i], y = py[i], u = qx[i], v = qy[i];
        A.at<double>(int(2 * i), 0) = -x;
        A.at<double>(int(2 * i), 1) = -y;
        A.at<double>(int(2 * i), 2) = -1.0;
        A.at<double>(int(2 * i), 6) = u * x;
        A.at<double>(int(2 * i), 7) = u * y;
        A.at<double>(int(2 * i), 8) = u;
        A.at<double>(int(2 * i + 1), 3) = -x;
        A.at<double>(int(2 * i + 1), 4) = -y;
        A.at<double>(int(2 * i + 1), 5) = -1.0;
        A.at<double>(int(2 * i + 1), 6) = v * x;
        A.at<double>(int(2 * i + 1), 7) = v * y;
        A.at<double>(int(2 * i + 1), 8) = v;
    }
    (void)normalized;
    return A;
}

std::vector<double> nullVector(const cv::Mat& A)
{
    cv::Mat w, u, vt;
    cv::SVD::compute(A, w, u, vt, cv::SVD::FULL_UV);
    const cv::Mat vec = vt.row(vt.rows - 1);
    std::vector<double> h(9);
    for (int i = 0; i < 9; ++i)
        h[size_t(i)] = vec.at<double>(0, i);
    return h;
}

void normalizePoints(const std::vector<double>& px,
                     const std::vector<double>& py, std::vector<double>& nx,
                     std::vector<double>& ny, double T[3][3])
{
    const size_t n = px.size();
    double cx = 0.0, cy = 0.0;
    for (size_t i = 0; i < n; ++i)
    {
        cx += px[i];
        cy += py[i];
    }
    cx /= double(n);
    cy /= double(n);
    double dist = 0.0;
    for (size_t i = 0; i < n; ++i)
        dist += std::hypot(px[i] - cx, py[i] - cy);
    dist /= double(n);
    if (!(dist > 0.0))
        throw std::invalid_argument("vector_to_proj_hom_mat2d: degenerate points");
    const double s = std::sqrt(2.0) / dist;
    T[0][0] = s;
    T[0][1] = 0.0;
    T[0][2] = -s * cx;
    T[1][0] = 0.0;
    T[1][1] = s;
    T[1][2] = -s * cy;
    T[2][0] = 0.0;
    T[2][1] = 0.0;
    T[2][2] = 1.0;
    nx.resize(n);
    ny.resize(n);
    for (size_t i = 0; i < n; ++i)
    {
        nx[i] = s * px[i] - s * cx;
        ny[i] = s * py[i] - s * cy;
    }
}

void mul3(const double A[3][3], const double B[3][3], double C[3][3])
{
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
        {
            C[i][j] = 0.0;
            for (int k = 0; k < 3; ++k)
                C[i][j] += A[i][k] * B[k][j];
        }
}

void inverseNormalization(const double T[3][3], double inv[3][3])
{
    // T = [s 0 -s cx; 0 s -s cy; 0 0 1]
    const double s = T[0][0];
    inv[0][0] = 1.0 / s;
    inv[0][1] = 0.0;
    inv[0][2] = -T[0][2] / s;
    inv[1][0] = 0.0;
    inv[1][1] = 1.0 / s;
    inv[1][2] = -T[1][2] / s;
    inv[2][0] = 0.0;
    inv[2][1] = 0.0;
    inv[2][2] = 1.0;
}

} // namespace

std::vector<double> vectorToProjHomMat2d(
    const std::vector<double>& px, const std::vector<double>& py,
    const std::vector<double>& qx, const std::vector<double>& qy,
    const std::string& method)
{
    validatePoints(px, py, qx, qy, 4);
    if (method != "dlt" && method != "normalized_dlt")
        throw std::invalid_argument(
            "vector_to_proj_hom_mat2d: only dlt/normalized_dlt supported");
    std::vector<double> h;
    if (method == "dlt")
    {
        h = nullVector(dltSystem(px, py, qx, qy, false));
        double norm = 0.0;
        for (double v : h)
            norm += v * v;
        norm = std::sqrt(norm);
        if (norm > 0.0)
            for (double& v : h)
                v /= norm;
        if (h[8] < 0.0)
            for (double& v : h)
                v = -v;
        return h;
    }
    double T1[3][3], T2[3][3];
    std::vector<double> npx, npy, nqx, nqy;
    normalizePoints(px, py, npx, npy, T1);
    normalizePoints(qx, qy, nqx, nqy, T2);
    const std::vector<double> hn = nullVector(dltSystem(npx, npy, nqx, nqy, true));
    double Hn[3][3], H[3][3];
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            Hn[i][j] = hn[size_t(i * 3 + j)];
    double T2inv[3][3], tmp[3][3];
    inverseNormalization(T2, T2inv);
    mul3(T2inv, Hn, tmp);
    mul3(tmp, T1, H);
    h.resize(9);
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            h[size_t(i * 3 + j)] = H[i][j];
    if (h[8] > 0.0)
        for (double& v : h)
            v = -v;
    return h;
}

ProjectiveTransPoint2dResult projectiveTransPoint2d(
    const std::vector<double>& m, const std::vector<double>& px,
    const std::vector<double>& py, const std::vector<double>& pw)
{
    if (m.size() != 9)
        throw std::invalid_argument("projective_trans_point_2d: matrix must be 9 values");
    if (px.size() != py.size() || px.size() != pw.size())
        throw std::invalid_argument("projective_trans_point_2d: length mismatch");
    ProjectiveTransPoint2dResult out;
    for (size_t i = 0; i < px.size(); ++i)
    {
        out.qx.push_back(m[0] * px[i] + m[1] * py[i] + m[2] * pw[i]);
        out.qy.push_back(m[3] * px[i] + m[4] * py[i] + m[5] * pw[i]);
        out.qw.push_back(m[6] * px[i] + m[7] * py[i] + m[8] * pw[i]);
    }
    return out;
}

ProjectiveTransPixelResult projectiveTransPixel(
    const std::vector<double>& m, const std::vector<double>& rows,
    const std::vector<double>& cols)
{
    if (m.size() != 9)
        throw std::invalid_argument("projective_trans_pixel: matrix must be 9 values");
    if (rows.size() != cols.size())
        throw std::invalid_argument("projective_trans_pixel: length mismatch");
    ProjectiveTransPixelResult out;
    for (size_t i = 0; i < rows.size(); ++i)
    {
        const double x = rows[i] + 0.5, y = cols[i] + 0.5;
        const double w = m[6] * x + m[7] * y + m[8];
        if (std::fabs(w) < 1e-18)
            throw std::invalid_argument("projective_trans_pixel: zero w");
        out.rowTrans.push_back((m[0] * x + m[1] * y + m[2]) / w - 0.5);
        out.colTrans.push_back((m[3] * x + m[4] * y + m[5]) / w - 0.5);
    }
    return out;
}

} // namespace hv
