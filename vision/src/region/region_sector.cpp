#include "region_sector.h"

#include <algorithm>
#include <cmath>

namespace hv {

namespace {

const double kPi = 3.14159265358979323846;
const double kEps = 1e-12;

double adaptHalf(double v)
{
    // Nearest value with fractional part 0.5; ties go to the smaller value.
    const double t = v * 2.0;
    const long long m = static_cast<long long>(std::floor(t));
    long long odd = m;
    if ((m & 1LL) == 0)
    {
        const double f = t - double(m);
        if (f <= 0.0)
            odd = m - 1;
        else if (f > 0.0)
            odd = m + 1;
    }
    return double(odd) * 0.5;
}

double normAngle(double a)
{
    a = std::fmod(a, 2.0 * kPi);
    if (a < 0.0)
        a += 2.0 * kPi;
    return a;
}

bool inSector(double angle, double start, double end)
{
    const double s = normAngle(start);
    const double e = normAngle(end);
    if (std::fabs(s - e) <= kEps)
        return false; // HALCON: StartAngle == EndAngle (or rad(360)) => empty
    if (s < e)
        return angle >= s - kEps && angle <= e + kEps;
    return angle >= s - kEps || angle <= e + kEps;
}

} // namespace

Region genCircleSector(double row, double col, double radius,
                       double startAngle, double endAngle, int width,
                       int height)
{
    Region out;
    const int k = int(std::floor(2.0 * radius + kEps));
    if (k <= 0)
        return out;
    const double r = 0.5 * k;
    const double cy = (k & 1) ? std::floor(row + 0.5) : adaptHalf(row);
    const double cx = (k & 1) ? std::floor(col + 0.5) : adaptHalf(col);
    const int y1 = int(std::ceil(cy - r - kEps));
    const int y2 = int(std::floor(cy + r + kEps));
    for (int y = y1; y <= y2; ++y)
    {
        const double dy = double(y) - cy;
        const double hw2 = r * r - dy * dy;
        if (hw2 < 0.0)
            continue;
        const double hw = std::sqrt(hw2);
        int cb = int(std::ceil(cx - hw - kEps));
        int ce = int(std::floor(cx + hw + kEps));
        if (width > 0)
        {
            cb = std::max(cb, 0);
            ce = std::min(ce, width - 1);
        }
        if (height > 0 && (y < 0 || y >= height))
            continue;
        if (cb > ce)
            continue;
        int start = -1;
        for (int x = cb; x <= ce; ++x)
        {
            const double dx = double(x) - col;
            const double dyOrig = double(y) - row;
            double ang = std::atan2(-dyOrig, dx);
            if (ang < 0.0)
                ang += 2.0 * kPi;
            const bool inside = inSector(ang, startAngle, endAngle);
            if (inside && start < 0)
                start = x;
            else if (!inside && start >= 0)
            {
                out.addRun(y, start, x - 1);
                start = -1;
            }
        }
        if (start >= 0)
            out.addRun(y, start, ce);
    }
    return out;
}

} // namespace hv
