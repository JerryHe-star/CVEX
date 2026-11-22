#include "local_extrema.h"

#include "deriv_core.h"
#include "smooth_image.h"

#include <opencv2/core.hpp>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

namespace hv {

namespace {

void evalQuadratic(double ix, double iy, double ixx, double ixy, double iyy,
                   int r, int c, bool maxima, double threshold,
                   std::vector<SubPixPoint>& out)
{
    const double a = ixx, b = ixy, d = iyy;
    const double det = a * d - b * b;
    if (!(det > 0.0))
        return;
    const double tr = 0.5 * (a + d);
    const double disc = std::sqrt(std::max(0.0, 0.25 * (a - d) * (a - d) + b * b));
    const double e1 = tr - disc, e2 = tr + disc;
    if (maxima)
    {
        if (!(e1 < -threshold && e2 < -threshold))
            return;
    }
    else
    {
        if (!(e1 > threshold && e2 > threshold))
            return;
    }
    const double dx = -(d * ix - b * iy) / det;
    const double dy = -(-b * ix + a * iy) / det;
    if (!(std::isfinite(dx) && std::isfinite(dy)))
        return;
    out.push_back({r + dy, c + dx});
}

/// 整数域极值候选：>= 8 邻域、且至少有一个更小的邻居；同一平台
///（相同灰度的 8 连通分量）只保留扫描序第一个像素。对应 HALCON 的
/// IPBLocalMax/IPAnyPlateaus/IPBPlateaus 的前置筛选。
std::vector<cv::Point> plateauRepresentatives(const cv::Mat& base, bool maxima)
{
    const int rows = base.rows, cols = base.cols;
    std::vector<cv::Point> cand;
    for (int r = 1; r < rows - 1; ++r)
        for (int c = 1; c < cols - 1; ++c)
        {
            const double v = base.at<double>(r, c);
            bool okAll = true, okSome = false;
            for (int dr = -1; dr <= 1 && okAll; ++dr)
                for (int dc = -1; dc <= 1; ++dc)
                {
                    if (!dr && !dc)
                        continue;
                    const double u = base.at<double>(r + dr, c + dc);
                    const bool outside = maxima ? (u > v) : (u < v);
                    const bool better = maxima ? (u < v) : (u > v);
                    if (outside)
                    {
                        okAll = false;
                        break;
                    }
                    if (better)
                        okSome = true;
                }
            if (okAll && okSome)
                cand.emplace_back(c, r);
        }

    std::vector<cv::Point> reps;
    std::vector<char> visited((size_t)rows * cols, 0);
    std::vector<cv::Point> stack;
    for (const cv::Point& p0 : cand)
    {
        if (visited[(size_t)p0.y * cols + (size_t)p0.x])
            continue;
        reps.push_back(p0);
        stack.clear();
        stack.push_back(p0);
        visited[(size_t)p0.y * cols + (size_t)p0.x] = 1;
        const double v = base.at<double>(p0.y, p0.x);
        while (!stack.empty())
        {
            const cv::Point q = stack.back();
            stack.pop_back();
            for (int dr = -1; dr <= 1; ++dr)
                for (int dc = -1; dc <= 1; ++dc)
                {
                    if (!dr && !dc)
                        continue;
                    const int rr = q.y + dr, cc = q.x + dc;
                    if (rr < 0 || cc < 0 || rr >= rows || cc >= cols)
                        continue;
                    const size_t k = (size_t)rr * cols + (size_t)cc;
                    if (!visited[k] && base.at<double>(rr, cc) == v)
                    {
                        visited[k] = 1;
                        stack.emplace_back(cc, rr);
                    }
                }
        }
    }
    return reps;
}

std::vector<SubPixPoint> localExtrema(const Image& src, const std::string& filter,
                                      double sigma, double threshold, bool maxima)
{
    if (filter != "facet" && filter != "gauss")
        throw std::invalid_argument(
            "local_max/min_sub_pix: Filter must be \"facet\" or \"gauss\"");
    if (sigma < 0.0)
        throw std::invalid_argument("local_max/min_sub_pix: Sigma must be >= 0");
    if (filter == "gauss" && !(sigma > 0.0))
        throw std::invalid_argument(
            "local_max/min_sub_pix: Sigma must be > 0 for Filter=\"gauss\"");
    if (src.empty())
        return {};

    std::vector<SubPixPoint> pts;
    cv::Mat base;
    cv::Mat ix, iy, ixx, ixy, iyy;
    if (filter == "gauss")
    {
        src.plane0().convertTo(base, CV_64F);
        DerivOptions opt;
        opt.sigmaCol = sigma;
        opt.sigmaRow = sigma;
        std::string err;
        const cv::Mat& in = src.plane0();
        if (!derivateGauss(in, "x", opt, ix, err) ||
            !derivateGauss(in, "y", opt, iy, err) ||
            !derivateGauss(in, "xx", opt, ixx, err) ||
            !derivateGauss(in, "xy", opt, ixy, err) ||
            !derivateGauss(in, "yy", opt, iyy, err))
            throw std::runtime_error("local_extrema: derivateGauss failed: " + err);
    }
    else
    {
        if (sigma > 0.0)
        {
            const Image blurred = smoothImage(src, "gauss", sigma);
            blurred.plane0().convertTo(base, CV_64F);
        }
        else
            src.plane0().convertTo(base, CV_64F);
    }

    const std::vector<cv::Point> reps = plateauRepresentatives(base, maxima);
    for (const cv::Point& p : reps)
    {
        const int r = p.y, c = p.x;
        if (filter == "gauss")
        {
            evalQuadratic(ix.at<float>(r, c), iy.at<float>(r, c),
                          ixx.at<float>(r, c), ixy.at<float>(r, c),
                          iyy.at<float>(r, c), r, c, maxima, threshold, pts);
            continue;
        }
        const double z00 = base.at<double>(r - 1, c - 1);
        const double z01 = base.at<double>(r - 1, c);
        const double z02 = base.at<double>(r - 1, c + 1);
        const double z10 = base.at<double>(r, c - 1);
        const double z11 = base.at<double>(r, c);
        const double z12 = base.at<double>(r, c + 1);
        const double z20 = base.at<double>(r + 1, c - 1);
        const double z21 = base.at<double>(r + 1, c);
        const double z22 = base.at<double>(r + 1, c + 1);
        // 3×3 正交多项式（x=col, y=row）：
        // I = a0 + a1 x + a2 y + a3(x²-2/3) + a4 xy + a5(y²-2/3)
        const double a1 = ((z02 + z12 + z22) - (z00 + z10 + z20)) / 6.0;
        const double a2 = ((z20 + z21 + z22) - (z00 + z01 + z02)) / 6.0;
        const double a3 =
            (((z00 + z10 + z20) - 2.0 * (z01 + z11 + z21) +
              (z02 + z12 + z22)) /
             3.0) /
            2.0;
        const double a4 = (z00 - z02 - z20 + z22) / 4.0;
        const double a5 =
            (((z00 + z01 + z02) - 2.0 * (z10 + z11 + z12) +
              (z20 + z21 + z22)) /
             3.0) /
            2.0;
        evalQuadratic(a1, a2, 2.0 * a3, a4, 2.0 * a5, r, c, maxima, threshold, pts);
    }
    return pts;
}

} // namespace

std::vector<SubPixPoint> localMaxSubPix(const Image& src, const std::string& filter,
                                        double sigma, double threshold)
{
    return localExtrema(src, filter, sigma, threshold, true);
}

std::vector<SubPixPoint> localMinSubPix(const Image& src, const std::string& filter,
                                        double sigma, double threshold)
{
    return localExtrema(src, filter, sigma, threshold, false);
}

} // namespace hv
