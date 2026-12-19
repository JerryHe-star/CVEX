// HALCON 20.11 clip_contours_xld 回归。
#include "hv_types.h"
#include "xld_transform_ops.h"

#include <cmath>
#include <cstdio>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#ifndef VISION_SOURCE_DIR
#define VISION_SOURCE_DIR "."
#endif

namespace {

int failCount = 0;
int checks = 0;

hv::XldCont makeContour(const std::vector<double>& rows,
                        const std::vector<double>& cols)
{
    hv::XldCont c;
    for (size_t i = 0; i < rows.size(); ++i)
        c.push_back(float(cols[i]), float(rows[i]));
    return c;
}

} // namespace

int runClipContoursTest(int, char**)
{
    std::map<std::string, std::vector<std::vector<std::pair<double, double>>>>
        golden;
    {
        std::ifstream in((std::string(VISION_SOURCE_DIR) +
                          "/tests/data/halcon_clip_contours_golden.txt")
                             .c_str());
        if (!in)
        {
            std::printf("FAIL cannot open clip contours golden\n");
            return 1;
        }
        std::string line;
        while (std::getline(in, line))
        {
            if (line.empty() || line[0] == '#')
                continue;
            std::istringstream ls(line);
            std::string key;
            int nc = 0;
            ls >> key >> nc;
            std::vector<std::vector<std::pair<double, double>>> contours;
            for (int i = 0; i < nc; ++i)
            {
                int np = 0;
                ls >> np;
                std::vector<std::pair<double, double>> pts;
                for (int j = 0; j < np; ++j)
                {
                    double r = 0.0, c = 0.0;
                    ls >> r >> c;
                    pts.emplace_back(r, c);
                }
                contours.push_back(pts);
            }
            golden[key] = contours;
        }
    }

    struct Case
    {
        const char* key;
        std::vector<double> rows, cols;
        int r1, c1, r2, c2;
    };
    const std::vector<Case> cases = {
        {"horiz_rect", {3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3},
         {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10}, 2, 2, 5, 6},
        {"diag_rect", {1, 2, 3, 4, 5, 6, 7}, {1, 2, 3, 4, 5, 6, 7}, 2, 2, 5,
         5},
        {"zig_rect", {3, 3, 7, 7, 3, 3}, {3, 7, 3, 7, 3, 7}, 2, 2, 5, 5},
        {"boundary", {1.5, 2, 2.5, 5, 5.5, 6}, {3, 3, 3, 3, 3, 3}, 2, 2, 5,
         5},
        {"closed_inside", {2, 2, 5, 5, 2, 2}, {2, 5, 5, 2, 2, 2}, 2, 2, 5, 5},
        {"closed_cross", {1, 1, 6, 6, 1}, {1, 6, 6, 1, 1}, 2, 2, 5, 5},
    };
    for (const Case& cs : cases)
    {
        const auto got = hv::clipContoursXld(
            {makeContour(cs.rows, cs.cols)}, cs.r1, cs.c1, cs.r2, cs.c2);
        const auto it = golden.find(cs.key);
        bool ok = it != golden.end() && got.size() == it->second.size();
        if (ok)
            for (size_t i = 0; i < got.size(); ++i)
            {
                if (got[i].size() != it->second[i].size())
                {
                    ok = false;
                    break;
                }
                for (size_t j = 0; j < got[i].size(); ++j)
                {
                    const auto& want = it->second[i][j];
                    if (std::fabs(double(got[i].y(j)) - want.first) > 1e-9 ||
                        std::fabs(double(got[i].x(j)) - want.second) > 1e-9)
                        ok = false;
                }
            }
        ++checks;
        std::printf("%s %s\n", ok ? "PASS" : "FAIL", cs.key);
        if (!ok)
            ++failCount;
    }

    std::printf("clip-contours: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
