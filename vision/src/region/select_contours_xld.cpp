#include "select_contours_xld.h"

#include <cmath>
#include <stdexcept>

namespace hv {

namespace {

constexpr double kPi = 3.14159265358979323846;

double modTwoPi(double v)
{
    v = std::fmod(v, 2.0 * kPi);
    if (v < 0.0)
        v += 2.0 * kPi;
    return v;
}

// 回归直线（正交/TLS）的主轴角：theta = ½·atan2(2Σuv, Σ(u²−v²))，
// 坐标系为 x=col、y=row（与 smooth_contours_xld 的 TLS 同源）。
// 闭合轮廓把首点追加到末尾（等价于把收尾边计入回归；探针：闭合方块的
// direction 由 0 变为 3π/4，与 golden 的 [1.5,2.4]/[4.6,5.6] 吻合）。
struct LineFit
{
    std::vector<double> xs, ys; // 参与统计的点（闭合时含重复首点）
    double theta = 0.0;
    bool ok = false;
};

LineFit fitLine(const XldCont& c)
{
    LineFit f;
    const size_t n = c.size();
    if (n == 0)
        return f;
    f.xs.reserve(n + 1);
    f.ys.reserve(n + 1);
    for (size_t i = 0; i < n; ++i)
    {
        f.xs.push_back((double)c.x(i));
        f.ys.push_back((double)c.y(i));
    }
    if (c.closed())
    {
        f.xs.push_back((double)c.x(0));
        f.ys.push_back((double)c.y(0));
    }
    const size_t m = f.xs.size();
    double mx = 0.0, my = 0.0;
    for (size_t i = 0; i < m; ++i)
    {
        mx += f.xs[i];
        my += f.ys[i];
    }
    mx /= (double)m;
    my /= (double)m;
    double A = 0.0, B = 0.0;
    for (size_t i = 0; i < m; ++i)
    {
        const double u = f.xs[i] - mx;
        const double v = f.ys[i] - my;
        A += u * v;
        B += u * u - v * v;
    }
    f.theta = 0.5 * std::atan2(2.0 * A, B);
    f.ok = true;
    return f;
}

} // namespace

std::vector<XldCont> selectContoursXld(const std::vector<XldCont>& contours,
                                       const std::string& feature,
                                       double min1, double max1, double min2,
                                       double max2)
{
    // 'length' 是 'contour_length' 的别名（探针 probe_selcont6/7：
    // 两者对同一轮廓、同一窗口的选择完全一致，Min2/Max2 均无影响）。
    const bool isLength =
        (feature == "contour_length" || feature == "length");
    const bool isDirection = (feature == "direction");
    const bool isCurvature = (feature == "curvature");
    const bool isClosed = (feature == "closed");
    const bool isOpen = (feature == "open");
    if (!isLength && !isDirection && !isCurvature && !isClosed && !isOpen)
        throw std::invalid_argument(
            "selectContoursXld: Feature must be contour_length/direction/"
            "curvature/closed/open");
    // closed/open 只用 Max1 / Min1 之一，Min1>Max1 不报错（探针）；
    // 其余三种 Feature 会报 error 1303。
    if ((isLength || isDirection || isCurvature) && min1 > max1)
        throw std::invalid_argument(
            "selectContoursXld: Min1 must not exceed Max1 (HALCON error "
            "1303)");

    std::vector<XldCont> out;
    out.reserve(contours.size());
    for (const XldCont& c : contours)
    {
        bool keep = false;
        if (isLength)
        {
            const double len = c.length();
            keep = (len >= min1 && len <= max1);
        }
        else if (isClosed || isOpen)
        {
            // 闭合轮廓首尾相接 → 距离按 0（探针：闭合方块在 closed≤5
            // 与 closed≤4.999 中都被选中）。
            const double d =
                (!c.closed() && c.size() >= 2)
                    ? std::hypot((double)c.x(0) - (double)c.x(c.size() - 1),
                                 (double)c.y(0) - (double)c.y(c.size() - 1))
                    : 0.0;
            keep = isClosed ? (d <= max1) : (d > min1);
        }
        else
        {
            const LineFit f = fitLine(c);
            if (!f.ok)
                continue;
            // 回归直线方向：dir = π − θ（探针：水平 → 0/π、垂直 → π/2、
            // 45° → 3π/4、斜率 2 → 2.034）；对方向做 mod π 比较，即
            // dir 与 dir+π 任一落入 [Min1,Max1]（端点包含）即保留。
            const double dir = modTwoPi(kPi - f.theta);
            const double m1 = modTwoPi(min1);
            const double m2 = modTwoPi(max1);
            auto inRange = [&](double v) {
                if (m1 <= m2)
                    return v >= m1 && v <= m2;
                return v >= m1 || v <= m2;
            };
            if (isDirection)
            {
                keep = inRange(dir) || inRange(modTwoPi(dir + kPi));
            }
            else
            {
                const size_t n = f.xs.size();
                const double cn = std::cos(f.theta), sn = std::sin(f.theta);
                // 均值 = Σ|d|/n（到回归直线的距离绝对值）；
                // 标准差 = |d| 的**样本**标准差（n−1；探针：三角形
                // 0.13608 ∈ [0.13,0.14)，总体值 0.1111 被排除）。
                double mx = 0.0, my = 0.0;
                for (size_t i = 0; i < n; ++i)
                {
                    mx += f.xs[i];
                    my += f.ys[i];
                }
                mx /= (double)n;
                my /= (double)n;
                double sumAbs = 0.0;
                for (size_t i = 0; i < n; ++i)
                    sumAbs += std::fabs(-sn * (f.xs[i] - mx) +
                                        cn * (f.ys[i] - my));
                const double mean = sumAbs / (double)n;
                double var = 0.0;
                if (n > 1)
                {
                    for (size_t i = 0; i < n; ++i)
                    {
                        const double d =
                            std::fabs(-sn * (f.xs[i] - mx) +
                                      cn * (f.ys[i] - my));
                        var += (d - mean) * (d - mean);
                    }
                    var /= (double)(n - 1);
                }
                const double sd = std::sqrt(var);
                const bool meanOff = (min1 == 0.0 && max1 == 0.0);
                const bool sdOff = (min2 == 0.0 && max2 == 0.0);
                const bool meanOk = meanOff || (mean >= min1 && mean <= max1);
                const bool sdOk = sdOff || (sd >= min2 && sd <= max2);
                keep = meanOk && sdOk;
            }
        }
        if (keep)
            out.push_back(c);
    }
    return out;
}

} // namespace hv
