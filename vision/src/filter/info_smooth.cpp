#include "info_smooth.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace hv {

namespace {

struct GaussInfo
{
    double alpha;
    int size;
    int half[25];
};

const GaussInfo kGauss[] = {
    {0.1, 1, {1024}},
    {0.25, 1, {1024}},
    {0.5, 3, {806, 109}},
    {0.75, 3, {562, 231}},
    {1.0, 5, {412, 250, 56}},
    {1.5, 7, {278, 222, 114, 37}},
    {2.0, 9, {210, 184, 127, 68, 28}},
    {2.5, 13, {166, 152, 120, 80, 46, 22, 9}},
    {3.0, 15, {138, 130, 110, 84, 57, 34, 19, 9}},
    {3.5, 17, {118, 114, 100, 82, 62, 43, 27, 16, 9}},
    {4.0, 19, {104, 101, 92, 78, 63, 48, 34, 22, 14, 8}},
    {5.0, 25, {84, 81, 76, 69, 60, 50, 40, 31, 23, 17, 11, 7, 5}},
    {7.0, 35, {60, 58, 57, 54, 50, 46, 41, 36, 31, 26, 21, 17, 14, 10, 8, 6, 4, 3}},
    {10.0, 49, {42, 41, 41, 40, 38, 37, 35, 32, 30, 28, 25, 23, 20, 18,
                 15, 13, 11, 10, 8, 7, 6, 4, 3, 2}},
};

std::vector<int> gaussHalf(double alpha)
{
    for (const GaussInfo& g : kGauss)
        if (std::fabs(alpha - g.alpha) < 1e-12)
            return std::vector<int>(g.half, g.half + (g.size + 1) / 2);
    int r = 0;
    if (alpha > 1e-12)
    {
        int d = 1;
        while (std::exp(-(double)d * d / (2.0 * alpha * alpha)) >= 0.05)
            ++d;
        r = d - 1;
    }
    std::vector<double> w(size_t(r) + 1);
    for (int d = 0; d <= r; ++d)
        w[size_t(d)] = std::exp(-(double)d * d / (2.0 * alpha * alpha));
    double full = w[0];
    for (int d = 1; d <= r; ++d)
        full += 2.0 * w[size_t(d)];
    std::vector<int> half(size_t(r) + 1, 0);
    int outerSum = 0;
    for (int d = 1; d <= r; ++d)
    {
        half[size_t(d)] =
            int(std::floor(w[size_t(d)] * 1024.0 / full + 0.5));
        outerSum += half[size_t(d)];
    }
    half[0] = 1024 - 2 * outerSum;
    if (half[0] < 0)
        return std::vector<int>{1024};
    return half;
}

int deriche1Size(double alpha)
{
    static const double alphas[] = {0.1, 0.25, 0.5, 0.75, 1.0, 1.5, 2.0,
                                    2.5, 3.0, 3.5, 4.0, 5.0, 7.0, 10.0};
    static const int sizes[] = {95, 37, 19, 13, 9, 7, 5, 3, 3, 3, 3, 1, 1, 1};
    for (size_t i = 0; i < sizeof(alphas) / sizeof(alphas[0]); ++i)
        if (std::fabs(alpha - alphas[i]) < 1e-12)
            return sizes[i];
    if (alpha <= 0.0)
        return 95;
    return std::max(1, 2 * int(std::ceil(4.0 / alpha)) + 1);
}

int deriche2Size(double alpha)
{
    static const double alphas[] = {0.1, 0.25, 0.5, 0.75, 1.0, 1.5, 2.0,
                                    2.5, 3.0, 3.5, 4.0, 5.0, 7.0, 10.0};
    static const int sizes[] = {41, 17, 9, 5, 5, 3, 3, 1, 1, 1, 1, 1, 1, 1};
    for (size_t i = 0; i < sizeof(alphas) / sizeof(alphas[0]); ++i)
        if (std::fabs(alpha - alphas[i]) < 1e-12)
            return sizes[i];
    if (alpha <= 0.0)
        return 41;
    return std::max(1, 2 * int(std::ceil(2.0 / alpha)) + 1);
}

int shenSize(double alpha)
{
    static const double alphas[] = {0.1, 0.25, 0.5, 0.75, 1.0, 1.5, 2.0,
                                    2.5, 3.0, 3.5, 4.0, 5.0, 7.0, 10.0};
    static const int sizes[] = {59, 23, 11, 7, 5, 3, 3, 3, 1, 1, 1, 1, 1, 1};
    for (size_t i = 0; i < sizeof(alphas) / sizeof(alphas[0]); ++i)
        if (std::fabs(alpha - alphas[i]) < 1e-12)
            return sizes[i];
    if (alpha >= 3.0)
        return 1;
    if (alpha <= 0.0)
        return 59;
    const int r = std::max(1, int(std::floor(3.0 / alpha)) - 1);
    return 2 * r + 1;
}

} // namespace

InfoSmoothResult infoSmooth(const std::string& filter, double alpha)
{
    if (alpha <= 0.0)
        throw std::invalid_argument("info_smooth: Alpha must be > 0");
    InfoSmoothResult out;
    if (filter == "gauss")
    {
        const std::vector<int> half = gaussHalf(alpha);
        out.size = 2 * (int(half.size()) - 1) + 1;
        out.coeffs.reserve(half.size());
        for (int v : half)
            out.coeffs.push_back(double(v));
    }
    else if (filter == "deriche1")
        out.size = deriche1Size(alpha);
    else if (filter == "deriche2")
        out.size = deriche2Size(alpha);
    else if (filter == "shen")
        out.size = shenSize(alpha);
    else
        throw std::invalid_argument("info_smooth: unknown Filter");
    return out;
}

} // namespace hv
