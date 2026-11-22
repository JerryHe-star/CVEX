#include "edges_sub_pix.h"

#include "contour_skeleton.h"
#include "smooth_image.h"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

namespace hv {

namespace {

double sampleBilinear(const cv::Mat& m, double r, double c)
{
    const int rows = m.rows, cols = m.cols;
    r = std::min(std::max(r, 0.0), rows - 1.0);
    c = std::min(std::max(c, 0.0), cols - 1.0);
    int r0 = (int)std::floor(r), c0 = (int)std::floor(c);
    if (r0 >= rows - 1)
        r0 = rows - 2;
    if (c0 >= cols - 1)
        c0 = cols - 2;
    const double fr = r - r0, fc = c - c0;
    const double a = m.at<double>(r0, c0), b = m.at<double>(r0, c0 + 1);
    const double d = m.at<double>(r0 + 1, c0), e = m.at<double>(r0 + 1, c0 + 1);
    return (a * (1 - fc) + b * fc) * (1 - fr) + (d * (1 - fc) + e * fc) * fr;
}

} // namespace

std::vector<XldCont> edgesSubPix(const Image& src, const std::string& filter,
                                 double alpha, double low, double high)
{
    if (src.empty())
        return {};

    std::string f = filter;
    if (!f.empty() && f[0] == 'm')
        f = f.substr(1);
    static const std::string kJunc = "_junctions";
    if (f.size() > kJunc.size() &&
        f.compare(f.size() - kJunc.size(), kJunc.size(), kJunc) == 0)
        f.resize(f.size() - kJunc.size());
    const bool isShen = (f == "shen");
    if (!isShen && f != "sobel" && f != "canny" && f != "deriche1" &&
        f != "deriche2" && f != "lanser1" && f != "lanser2")
        throw std::invalid_argument("edges_sub_pix: unsupported Filter");

    // HALCON 的 Filter 是“边缘提取前的平滑/导数滤波器”。当前：
    //   sobel/shen  : 直接 3×3/5×5 导数（sobel 幅值按 HALCON 归一化到
    //                 Sobel÷4，Low/High 与 HALCON 同尺度）；
    //   canny       : gauss(alpha) 平滑后 Sobel；
    //   deriche1    : deriche1(alpha) 平滑后 Sobel（链方向与 sobel 相反）；
    //   deriche2    : deriche2(alpha) 平滑后 Sobel；
    //   lanser1/2   : 无独立实现，用 deriche1(alpha) / deriche1(2·alpha) 近似。
    // 除 sobel/shen 外，BLOB 等复杂场景尚未逐链对拍。
    const double a = std::max(alpha, 0.01);
    bool reverseOrder = false;
    cv::Mat gray;
    if (f == "canny")
        smoothImage(src, "gauss", a).plane0().convertTo(gray, CV_64F);
    else if (f == "deriche1" || f == "lanser1")
    {
        smoothImage(src, "deriche1", a).plane0().convertTo(gray, CV_64F);
        reverseOrder = true;
    }
    else if (f == "deriche2")
        smoothImage(src, "deriche2", a).plane0().convertTo(gray, CV_64F);
    else if (f == "lanser2")
        smoothImage(src, "deriche1", std::max(0.02, 2.0 * a))
            .plane0()
            .convertTo(gray, CV_64F);
    else
        src.plane0().convertTo(gray, CV_64F);

    cv::Mat kx, ky;
    if (!isShen)
    {
        kx = (cv::Mat_<double>(3, 3) << -1, 0, 1, -2, 0, 2, -1, 0, 1);
        ky = (cv::Mat_<double>(3, 3) << -1, -2, -1, 0, 0, 0, 1, 2, 1);
    }
    else
    {
        kx = (cv::Mat_<double>(5, 5) << -1, -2, 0, 2, 1, -2, -3, 0, 3, 2,
              -3, -5, 0, 5, 3, -2, -3, 0, 3, 2, -1, -2, 0, 2, 1);
        ky = kx.t();
    }
    cv::Mat gx, gy, mag;
    cv::filter2D(gray, gx, CV_64F, kx, cv::Point(-1, -1), 0, cv::BORDER_REFLECT_101);
    cv::filter2D(gray, gy, CV_64F, ky, cv::Point(-1, -1), 0, cv::BORDER_REFLECT_101);
    // HALCON 的 sobel 幅值来自 IPEdges/edges_image('sobel_fast')：Sobel
    // 核归一化到 ÷4，再取 sqrt(gx²+gy²)；Low/High 也按该尺度解释。
    if (f == "sobel")
    {
        gx *= 0.25;
        gy *= 0.25;
    }
    cv::magnitude(gx, gy, mag);

    const int rows = gray.rows, cols = gray.cols;
    const double highEff = std::max(low, high);

    // 沿梯度方向的非极大抑制。前向用严格 >，后向用 >=，使 2 像素平台
    // 只保留一个像素（HALCON 的阶跃响应）。
    cv::Mat keep = cv::Mat::zeros(rows, cols, CV_8U);
    for (int r = 0; r < rows; ++r)
        for (int c = 0; c < cols; ++c)
        {
            const double x = gx.at<double>(r, c), y = gy.at<double>(r, c);
            const double n = std::sqrt(x * x + y * y);
            if (!(n > 0))
                continue;
            const double ux = x / n, uy = y / n;
            const double m0 = mag.at<double>(r, c);
            if (m0 < low)
                continue;
            const double mf = sampleBilinear(mag, r + uy, c + ux);
            const double mb = sampleBilinear(mag, r - uy, c - ux);
            if (m0 > mf && m0 >= mb)
                keep.at<uchar>(r, c) = 1;
        }

    // 滞后：high 种子 + 8 邻域按 low 生长。
    cv::Mat mask = cv::Mat::zeros(rows, cols, CV_8U);
    std::vector<cv::Point> stack;
    for (int r = 0; r < rows; ++r)
        for (int c = 0; c < cols; ++c)
            if (keep.at<uchar>(r, c) && mag.at<double>(r, c) >= highEff)
            {
                mask.at<uchar>(r, c) = 1;
                stack.emplace_back(c, r);
            }
    for (size_t i = 0; i < stack.size(); ++i)
    {
        const int r = stack[i].y, c = stack[i].x;
        for (int dr = -1; dr <= 1; ++dr)
            for (int dc = -1; dc <= 1; ++dc)
            {
                const int rr = r + dr, cc = c + dc;
                if (rr < 0 || cc < 0 || rr >= rows || cc >= cols)
                    continue;
                if (!mask.at<uchar>(rr, cc) && keep.at<uchar>(rr, cc) &&
                    mag.at<double>(rr, cc) >= low)
                {
                    mask.at<uchar>(rr, cc) = 1;
                    stack.emplace_back(cc, rr);
                }
            }
    }

    // 链化：复用骨架链走法（1 像素宽边缘 → 8 邻域链）。
    const Region reg = Region::fromMask(mask);
    const std::vector<XldCont> chains = genContoursSkeletonXld(reg, 1, "filter");

    std::vector<XldCont> out;
    for (const XldCont& ch : chains)
    {
        if (ch.size() < 2)
            continue;
        std::vector<std::pair<double, double>> pts;   // (col, row)
        std::vector<std::pair<double, double>> grads; // (gx, gy)
        std::vector<std::pair<int, int>> pix;         // (col, row) 掩膜像素
        pts.reserve(ch.size());
        grads.reserve(ch.size());
        pix.reserve(ch.size());
        for (size_t i = 0; i < ch.size(); ++i)
        {
            const int c = std::min(std::max((int)(ch.x(i) + 0.5f), 0), cols - 1);
            const int r = std::min(std::max((int)(ch.y(i) + 0.5f), 0), rows - 1);
            const double x = gx.at<double>(r, c), y = gy.at<double>(r, c);
            const double n = std::sqrt(x * x + y * y);
            if (n > 0)
            {
                const double ux = x / n, uy = y / n;
                const double m0 = mag.at<double>(r, c);
                const double mf = sampleBilinear(mag, r + uy, c + ux);
                const double mb = sampleBilinear(mag, r - uy, c - ux);
                const double den = mb - 2 * m0 + mf;
                double t = 0.0;
                if (std::fabs(den) > 1e-12)
                    t = 0.5 * (mb - mf) / den;
                t = std::min(0.5, std::max(-0.5, t));
                pts.emplace_back(c + t * ux, r + t * uy);
            }
            else
                pts.emplace_back(ch.x(i), ch.y(i));
            grads.emplace_back(x, y);
            pix.emplace_back(c, r);
        }
        // HALCON 的边缘链方向：梯度（高灰度）在行进方向右侧。
        double cross = 0.0;
        for (size_t i = 1; i < pts.size(); ++i)
        {
            const double dc = pts[i].first - pts[i - 1].first;
            const double dr = pts[i].second - pts[i - 1].second;
            cross += dc * grads[i].second - dr * grads[i].first; // d × g
        }
        if (cross < 0.0)
        {
            std::reverse(pts.begin(), pts.end());
            std::reverse(pix.begin(), pix.end());
        }

        // HALCON 的亚像素轮廓在 8 邻域对角步进处插入一个中间点
        // （12 像素的闭合环 → 21 点：12 顶点 + 8 对角中点 + 重复首点）。
        std::vector<std::pair<double, double>> dense;
        dense.reserve(pts.size() * 2);
        for (size_t i = 0; i < pts.size(); ++i)
        {
            dense.push_back(pts[i]);
            if (i + 1 < pts.size() &&
                std::abs(pix[i + 1].first - pix[i].first) == 1 &&
                std::abs(pix[i + 1].second - pix[i].second) == 1)
                dense.push_back({0.5 * (pts[i].first + pts[i + 1].first),
                                 0.5 * (pts[i].second + pts[i + 1].second)});
        }

        if (reverseOrder)
            std::reverse(dense.begin(), dense.end());

        XldCont e;
        e.reserve(dense.size());
        for (const auto& p : dense)
            e.push_back((float)p.first, (float)p.second);
        out.push_back(std::move(e));
    }
    return out;
}

} // namespace hv
