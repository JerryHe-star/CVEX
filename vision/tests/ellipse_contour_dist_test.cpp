// HALCON 20.11 dist_ellipse_contour_xld 回归。
#include "hv_types.h"
#include "xld_more_features.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#ifndef VISION_SOURCE_DIR
#define VISION_SOURCE_DIR "."
#endif

namespace {

int failCount = 0;
int checks = 0;

std::string dataPath(const std::string& name)
{
    return std::string(VISION_SOURCE_DIR) + "/tests/data/" + name;
}

hv::XldCont makeContour(const std::vector<double>& rows,
                        const std::vector<double>& cols)
{
    hv::XldCont c;
    for (size_t i = 0; i < rows.size(); ++i)
        c.push_back(float(cols[i]), float(rows[i]));
    return c;
}

struct Golden
{
    double mn = 0.0, mx = 0.0, avg = 0.0, sigma = 0.0;
};

} // namespace

int runEllipseContourDistTest(int, char**)
{
    std::map<std::string, Golden> golden;
    {
        std::ifstream in(dataPath("halcon_ellipse_contour_golden.txt").c_str());
        if (!in)
        {
            std::printf("FAIL cannot open ellipse contour golden\n");
            return 1;
        }
        std::string line;
        while (std::getline(in, line))
        {
            if (line.empty() || line[0] == '#')
                continue;
            std::istringstream ls(line);
            std::string key;
            Golden g;
            if (ls >> key >> g.mn >> g.mx >> g.avg >> g.sigma)
                golden[key] = g;
        }
    }

    const hv::XldCont c1 = makeContour(
        {10, 10, 10, 10, 7, 6, 12, 5, 10},
        {15, 16, 10, 10, 10, 10, 12, 5, 15});
    const hv::XldCont c2 = makeContour(
        {10, 10, 12, 8, 10, 9.5, 11.5, 7, 13},
        {10, 15, 14, 6, 14.5, 7, 12.5, 9, 11});

    auto check = [&](const std::string& name, const hv::XldCont& c,
                     const std::string& mode, int maxNum, int clip) {
        ++checks;
        const auto v = hv::distEllipseContourXld({c}, mode, maxNum, clip, 10,
                                                  10, 0, 5, 3);
        const auto it = golden.find(name);
        bool ok = it != golden.end() && v.size() == 1;
        double worst = 0.0;
        if (ok)
        {
            const Golden& g = it->second;
            const double vals[4] = {v[0].minDist, v[0].maxDist, v[0].avgDist,
                                    v[0].sigmaDist};
            const double wants[4] = {g.mn, g.mx, g.avg, g.sigma};
            for (int i = 0; i < 4; ++i)
            {
                worst = std::max(worst, std::fabs(vals[i] - wants[i]));
                if (std::fabs(vals[i] - wants[i]) > 1e-6)
                    ok = false;
            }
        }
        std::printf("%s %s", ok ? "PASS" : "FAIL", name.c_str());
        if (v.size() == 1)
            std::printf(" min=%.12g max=%.12g avg=%.12g sigma=%.12g worst=%.3g",
                        v[0].minDist, v[0].maxDist, v[0].avgDist,
                        v[0].sigmaDist, worst);
        std::printf("\n");
        if (!ok)
            ++failCount;
    };

    for (const char* mode : {"geometric", "algebraic", "focpoints", "bisec"})
        check(std::string("c1_") + mode, c1, mode, -1, 0);
    for (int maxn : {-1, 3, 4, 5, 6})
        check("c2_maxn" + std::to_string(maxn), c2, "geometric", maxn, 0);
    for (int clip : {0, 1, 2})
        check("c2_clip" + std::to_string(clip), c2, "geometric", -1, clip);
    check("c2_maxn5_clip1", c2, "geometric", 5, 1);
    check("c2_maxn5_clip2", c2, "geometric", 5, 2);

    std::printf("ellipse-contour-dist: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
