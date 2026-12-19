#include "region_distance.h"

#include "region_chain.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <stdexcept>
#include <vector>

namespace hv {

namespace {

std::vector<cv::Point2i> contourPixels(const Region& region)
{
    std::vector<cv::Point2i> pts;
    if (region.empty())
        return pts;
    RegionChain ch = getRegionChain(region);
    int r = ch.row, c = ch.col;
    pts.emplace_back(c, r);
    static const int dr[8] = {0, -1, -1, -1, 0, 1, 1, 1};
    static const int dc[8] = {1, 1, 0, -1, -1, -1, 0, 1};
    for (int code : ch.chain)
    {
        if (code >= 0 && code < 8)
        {
            r += dr[code];
            c += dc[code];
            pts.emplace_back(c, r);
        }
    }
    return pts;
}

} // namespace

RegionDistanceResult distanceRrMin(const Region& a, const Region& b)
{
    const std::vector<cv::Point2i> pa = contourPixels(a);
    const std::vector<cv::Point2i> pb = contourPixels(b);
    if (pa.empty() || pb.empty())
        throw std::invalid_argument("distance_rr_min: empty region");
    RegionDistanceResult out;
    double best = std::numeric_limits<double>::infinity();
    for (const cv::Point2i& p : pa)
        for (const cv::Point2i& q : pb)
        {
            const double dx = double(p.x - q.x);
            const double dy = double(p.y - q.y);
            const double d2 = dx * dx + dy * dy;
            if (d2 < best)
            {
                best = d2;
                out.row1 = p.y;
                out.col1 = p.x;
                out.row2 = q.y;
                out.col2 = q.x;
            }
        }
    out.distance = std::sqrt(best);
    return out;
}

int distanceRrMinDil(const Region& a, const Region& b)
{
    if (a.empty() || b.empty())
        throw std::invalid_argument("distance_rr_min_dil: empty region");
    // Minimum chessboard distance between pixel sets.
    const Region* small = &a;
    const Region* other = &b;
    if (b.area() < a.area())
        std::swap(small, other);
    int64_t best = std::numeric_limits<int64_t>::max();
    for (const Run& run : small->runs())
        for (int c = run.cb; c <= run.ce; ++c)
        {
            for (const Run& orun : other->runs())
            {
                int64_t dc = 0;
                if (c < orun.cb)
                    dc = int64_t(orun.cb) - c;
                else if (c > orun.ce)
                    dc = int64_t(c) - orun.ce;
                const int64_t dr = std::llabs(int64_t(run.row) - orun.row);
                const int64_t d = std::max(dr, dc);
                if (d < best)
                {
                    best = d;
                    if (best == 0)
                        return -1;
                }
            }
        }
    if (best == std::numeric_limits<int64_t>::max())
        throw std::invalid_argument("distance_rr_min_dil: empty region");
    const int d = int(best);
    return 2 * ((d + 1) / 2) - 1;
}

} // namespace hv
