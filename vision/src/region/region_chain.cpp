#include "region_chain.h"

#include "contour.h"

#include <cstdlib>

namespace hv {

namespace {

int codeFor(int dr, int dc)
{
    if (dr < 0 && dc > 0)
        return 1;
    if (dr < 0 && dc == 0)
        return 2;
    if (dr < 0 && dc < 0)
        return 3;
    if (dr == 0 && dc < 0)
        return 4;
    if (dr > 0 && dc < 0)
        return 5;
    if (dr > 0 && dc == 0)
        return 6;
    if (dr > 0 && dc > 0)
        return 7;
    return 0;
}

} // namespace

RegionChain getRegionChain(const Region& region)
{
    RegionChain out;
    if (region.empty())
        return out;
    const std::vector<cv::Point2i> pts = regionContour(region);
    if (pts.empty())
        return out;
    out.col = pts.front().x;
    out.row = pts.front().y;
    for (size_t i = 0; i + 1 < pts.size(); ++i)
    {
        int dr = pts[i + 1].y - pts[i].y;
        int dc = pts[i + 1].x - pts[i].x;
        if (dr == 0 && dc == 0)
            continue;
        if (dr != 0 && dc != 0)
        {
            const int n = std::abs(dr);
            if (n != std::abs(dc))
            {
                // Decompose an arbitrary run into diagonal/cardinal steps.
                while (dr != 0 && dc != 0)
                {
                    const int sr = dr > 0 ? 1 : -1;
                    const int sc = dc > 0 ? 1 : -1;
                    out.chain.push_back(codeFor(sr, sc));
                    dr -= sr;
                    dc -= sc;
                }
                if (dr != 0)
                    for (int k = 0; k < std::abs(dr); ++k)
                        out.chain.push_back(codeFor(dr > 0 ? 1 : -1, 0));
                if (dc != 0)
                    for (int k = 0; k < std::abs(dc); ++k)
                        out.chain.push_back(codeFor(0, dc > 0 ? 1 : -1));
                continue;
            }
            const int sr = dr > 0 ? 1 : -1;
            const int sc = dc > 0 ? 1 : -1;
            for (int k = 0; k < n; ++k)
                out.chain.push_back(codeFor(sr, sc));
        }
        else if (dr != 0)
        {
            const int sr = dr > 0 ? 1 : -1;
            for (int k = 0; k < std::abs(dr); ++k)
                out.chain.push_back(codeFor(sr, 0));
        }
        else
        {
            const int sc = dc > 0 ? 1 : -1;
            for (int k = 0; k < std::abs(dc); ++k)
                out.chain.push_back(codeFor(0, sc));
        }
    }
    return out;
}

} // namespace hv
