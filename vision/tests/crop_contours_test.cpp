// HALCON 20.11 crop_contours_xld 回归。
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

int runCropContoursTest(int, char**)
{
    using Contour = std::vector<std::pair<double, double>>;
    std::map<std::string, std::vector<Contour>> golden;
    {
        std::ifstream in((std::string(VISION_SOURCE_DIR) +
                          "/tests/data/halcon_crop_contours_golden.txt")
                             .c_str());
        if (!in)
        {
            std::printf("FAIL cannot open crop contours golden\n");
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
            std::vector<Contour> contours;
            for (int i = 0; i < nc; ++i)
            {
                int np = 0;
                ls >> np;
                Contour pts;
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
        double r1, c1, r2, c2;
        bool close;
    };
    const std::vector<Case> cases = {
        {"horiz",
         {3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3},
         {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10},
         2, 2, 5, 5, false},
        {"horiz_close",
         {3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3},
         {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10},
         2, 2, 5, 5, true},
        {"diag", {1, 2, 3, 4, 5, 6, 7}, {1, 2, 3, 4, 5, 6, 7}, 2, 2, 5, 5,
         false},
        {"zig", {3, 3, 7, 7, 3, 3}, {3, 7, 3, 7, 3, 7}, 2, 2, 5, 5, false},
        {"closed_inside_false", {2, 2, 5, 5, 2, 2},
         {2, 5, 5, 2, 2, 2}, 2, 2, 5, 5, false},
        {"closed_inside_true", {2, 2, 5, 5, 2, 2},
         {2, 5, 5, 2, 2, 2}, 2, 2, 5, 5, true},
        {"closed_cross_false", {1, 1, 6, 6, 1}, {1, 6, 6, 1, 1}, 2, 2, 5, 5,
         false},
        {"closed_cross_true", {1, 1, 6, 6, 1}, {1, 6, 6, 1, 1}, 2, 2, 5, 5,
         true},
        {"closed_partial_false", {4, 4, 7, 7, 4}, {4, 7, 7, 4, 4}, 2, 2, 5,
         5, false},
        {"closed_partial_true", {4, 4, 7, 7, 4}, {4, 7, 7, 4, 4}, 2, 2, 5, 5,
         true},
        {"cross_twice", {1, 1}, {1, 8}, 2, 2, 5, 5, false},
        {"cross_twice2", {3.2, 3.2}, {0, 8}, 2.5, 2.25, 5.5, 5.75, false},
        {"diag_cross", {4, 0, 8}, {4, 0, 8}, 2.5, 2.25, 5.5, 5.75, false},
        {"closed_multi_false", {3, 3, 7, 7, 3, 3, 3, 3},
         {3, 5, 5, 3, 3, 5, 5, 3}, 2, 2, 5, 5, false},
        {"closed_multi_true", {3, 3, 7, 7, 3, 3, 3, 3},
         {3, 5, 5, 3, 3, 5, 5, 3}, 2, 2, 5, 5, true},
        {"closed_out_false", {6, 6, 8, 8, 6}, {6, 8, 8, 6, 6}, 2, 2, 5, 5,
         false},
        {"closed_out_true", {6, 6, 8, 8, 6}, {6, 8, 8, 6, 6}, 2, 2, 5, 5,
         true},
        {"closed_touch_false", {2, 2, 5, 5, 2}, {2, 5, 5, 2, 2}, 2, 2, 5, 5,
         false},
        {"closed_touch_true", {2, 2, 5, 5, 2}, {2, 5, 5, 2, 2}, 2, 2, 5, 5,
         true},
    };

    for (const Case& cs : cases)
    {
        const auto got = hv::cropContoursXld(
            {makeContour(cs.rows, cs.cols)}, cs.r1, cs.c1, cs.r2, cs.c2,
            cs.close);
        const auto it = golden.find(cs.key);
        bool ok = it != golden.end() && got.size() == it->second.size();
        double worst = 0.0;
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
                    const double er =
                        std::fabs(double(got[i].y(j)) -
                                  it->second[i][j].first);
                    const double ec =
                        std::fabs(double(got[i].x(j)) -
                                  it->second[i][j].second);
                    worst = std::max(worst, std::max(er, ec));
                    if (er > 1e-5 || ec > 1e-5)
                        ok = false;
                }
            }
        ++checks;
        std::printf("%s %s", ok ? "PASS" : "FAIL", cs.key);
        if (!ok)
            std::printf(" (worst=%.3g)", worst);
        std::printf("\n");
        if (!ok)
            ++failCount;
    }

    std::printf("crop-contours: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
