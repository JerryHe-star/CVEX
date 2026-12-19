// HALCON 20.11 Region/Contour 几何距离 6 算子回归。
#include "hv_types.h"
#include "region_contour_distance.h"
#include "xld_creation.h"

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

bool near(double got, double want)
{
    return std::fabs(got - want) <= 1e-5 * std::max(1.0, std::fabs(want));
}

std::vector<double> flatten(const std::vector<hv::DistanceRange>& r)
{
    std::vector<double> v;
    for (const hv::DistanceRange& d : r)
    {
        v.push_back(d.min);
        v.push_back(d.max);
    }
    return v;
}

void check(const std::string& label, const std::vector<double>& got,
           const std::map<std::string, std::vector<double>>& golden)
{
    ++checks;
    auto it = golden.find(label);
    if (it == golden.end())
    {
        std::printf("FAIL missing golden %s\n", label.c_str());
        ++failCount;
        return;
    }
    const std::vector<double>& want = it->second;
    bool ok = got.size() == want.size();
    if (ok)
        for (size_t i = 0; i < got.size(); ++i)
            if (!near(got[i], want[i]))
            {
                ok = false;
                break;
            }
    if (!ok)
    {
        std::printf("FAIL %s: got %zu want %zu\n", label.c_str(), got.size(),
                    want.size());
        for (size_t i = 0; i < got.size() && i < want.size(); ++i)
            if (!near(got[i], want[i]))
                std::printf("  [%zu] got %.12g want %.12g\n", i, got[i],
                            want[i]);
        ++failCount;
    }
}

} // namespace

int runRegionContourDistanceTest(int, char**)
{
    std::string path =
        std::string(VISION_SOURCE_DIR) + "/tests/data/halcon_distance_rc_golden.txt";
    std::ifstream in(path.c_str());
    if (!in)
    {
        std::printf("FAIL cannot open distance golden\n");
        return 1;
    }
    std::map<std::string, std::vector<double>> golden;
    std::string line;
    while (std::getline(in, line))
    {
        if (line.empty() || line[0] == '#')
            continue;
        std::istringstream ls(line);
        std::string label;
        if (!(ls >> label))
            continue;
        std::vector<double> v;
        double x = 0.0;
        while (ls >> x)
            v.push_back(x);
        golden[label] = v;
    }

    const hv::Region reg = hv::Region::rectangle(10, 20, 20, 30);
    const hv::XldCont contour = hv::genContourPolygonXld(
        {10.0, 10.0, 20.0, 20.0, 10.0},
        {20.0, 30.0, 30.0, 20.0, 20.0});

    check("distance_pr_inside",
          {hv::regionDistancePoint(reg, 15, 25).min,
           hv::regionDistancePoint(reg, 15, 25).max},
          golden);
    check("distance_pr_outside",
          {hv::regionDistancePoint(reg, 15, 40).min,
           hv::regionDistancePoint(reg, 15, 40).max},
          golden);
    check("distance_pr_far",
          {hv::regionDistancePoint(reg, 5, 5).min,
           hv::regionDistancePoint(reg, 5, 5).max},
          golden);
    check("distance_lr_above",
          {hv::regionDistanceLine(reg, 5, 0, 5, 50).min,
           hv::regionDistanceLine(reg, 5, 0, 5, 50).max},
          golden);
    check("distance_lr_cross",
          {hv::regionDistanceLine(reg, 15, 0, 15, 50).min,
           hv::regionDistanceLine(reg, 15, 0, 15, 50).max},
          golden);
    check("distance_lr_diag",
          {hv::regionDistanceLine(reg, 6, 0, 20, 30).min,
           hv::regionDistanceLine(reg, 6, 0, 20, 30).max},
          golden);
    check("distance_sr_above",
          {hv::regionDistanceSegment(reg, 5, 0, 5, 50).min,
           hv::regionDistanceSegment(reg, 5, 0, 5, 50).max},
          golden);
    check("distance_sr_cross",
          {hv::regionDistanceSegment(reg, 15, 0, 15, 50).min,
           hv::regionDistanceSegment(reg, 15, 0, 15, 50).max},
          golden);
    check("distance_sr_inside",
          {hv::regionDistanceSegment(reg, 15, 24, 15, 26).min,
           hv::regionDistanceSegment(reg, 15, 24, 15, 26).max},
          golden);
    check("distance_pc_center",
          flatten(hv::contourDistancePoints(contour, {15.0}, {25.0})), golden);
    check("distance_pc_outside",
          flatten(hv::contourDistancePoints(contour, {30.0}, {40.0})), golden);
    check("distance_pc_two_points",
          flatten(hv::contourDistancePoints(contour, {15.0, 30.0},
                                            {25.0, 40.0})),
          golden);
    check("distance_lc_above",
          {hv::contourDistanceLine(contour, 5, 0, 5, 50).min,
           hv::contourDistanceLine(contour, 5, 0, 5, 50).max},
          golden);
    check("distance_lc_cross",
          {hv::contourDistanceLine(contour, 15, 0, 15, 50).min,
           hv::contourDistanceLine(contour, 15, 0, 15, 50).max},
          golden);
    check("distance_sc_above",
          {hv::contourDistanceSegment(contour, 5, 0, 5, 50).min,
           hv::contourDistanceSegment(contour, 5, 0, 5, 50).max},
          golden);
    check("distance_sc_cross",
          {hv::contourDistanceSegment(contour, 15, 0, 15, 50).min,
           hv::contourDistanceSegment(contour, 15, 0, 15, 50).max},
          golden);
    check("distance_sc_inside",
          {hv::contourDistanceSegment(contour, 15, 24, 15, 26).min,
           hv::contourDistanceSegment(contour, 15, 24, 15, 26).max},
          golden);

    std::printf("region-contour-distance: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
