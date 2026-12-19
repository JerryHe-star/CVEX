// HALCON 20.11 dist_ellipse_contour_points_xld 回归。
#include "hv_types.h"
#include "xld_more_features.h"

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

} // namespace

int runEllipseDistTest(int, char**)
{
    std::map<std::string, std::vector<double>> golden;
    {
        std::ifstream in(dataPath("halcon_ellipse_dist_golden.txt").c_str());
        if (!in)
        {
            std::printf("FAIL cannot open ellipse dist golden\n");
            return 1;
        }
        std::string line;
        while (std::getline(in, line))
        {
            if (line.empty() || line[0] == '#')
                continue;
            std::istringstream ls(line);
            std::string key;
            ls >> key;
            std::vector<double> v;
            double x = 0.0;
            while (ls >> x)
                v.push_back(x);
            golden[key] = v;
        }
    }

    auto check = [&](const std::string& name, const hv::XldCont& c,
                     const std::string& mode, int clip, double row,
                     double col, double phi, double r1, double r2) {
        ++checks;
        const auto got = hv::distEllipseContourPointsXld(c, mode, clip, row,
                                                         col, phi, r1, r2);
        const auto it = golden.find(name);
        bool ok = it != golden.end() && it->second.size() == got.size();
        double worst = 0.0;
        if (ok)
            for (size_t i = 0; i < got.size(); ++i)
            {
                const double d = std::fabs(got[i] - it->second[i]);
                worst = std::max(worst, d);
                if (d > 1e-6)
                    ok = false;
            }
        std::printf("%s %s n=%zu worst=%.3g\n", ok ? "PASS" : "FAIL",
                    name.c_str(), got.size(), worst);
        if (!ok)
            ++failCount;
    };

    const hv::XldCont c1 = makeContour(
        {10, 10, 10, 10, 7, 6, 12, 5, 10},
        {15, 16, 10, 10, 10, 10, 12, 5, 15});
    check("ellipse_unsigned_clip0", c1, "unsigned", 0, 10, 10, 0, 5, 3);
    check("ellipse_unsigned_clip2", c1, "unsigned", 2, 10, 10, 0, 5, 3);
    check("ellipse_signed_clip0", c1, "signed", 0, 10, 10, 0, 5, 3);
    check("ellipse_signed_clip2", c1, "signed", 2, 10, 10, 0, 5, 3);

    const hv::XldCont c2 = makeContour(
        {10, 10, 12, 8, 10, 9.5, 11.5},
        {10, 15, 14, 6, 14.5, 7, 12.5});
    check("ellipse_rot_unsigned", c2, "unsigned", 0, 10, 10, 0.5, 5, 3);
    check("ellipse_rot_signed", c2, "signed", 0, 10, 10, 0.5, 5, 3);

    std::printf("ellipse-dist: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
