// HALCON 20.11 distance_rr_min 回归。
#include "region_distance.h"
#include "hv_types.h"
#include "region_primitives.h"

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

} // namespace

int runDistanceRrMinTest(int, char**)
{
    struct Want
    {
        double dist = 0.0;
        int r1 = 0, c1 = 0, r2 = 0, c2 = 0;
    };
    std::map<std::string, Want> golden;
    std::ifstream in((std::string(VISION_SOURCE_DIR) +
                      "/tests/data/halcon_distance_rr_min_golden.txt")
                         .c_str());
    if (!in)
    {
        std::printf("FAIL cannot open distance_rr_min golden\n");
        return 1;
    }
    std::string line;
    while (std::getline(in, line))
    {
        if (line.empty() || line[0] == '#')
            continue;
        std::istringstream ls(line);
        std::string key;
        Want w;
        if (!(ls >> key >> w.dist >> w.r1 >> w.c1 >> w.r2 >> w.c2))
            continue;
        golden[key] = w;
    }
    const hv::Region a = hv::genRectangle1(2, 2, 4, 4);
    const hv::Region b = hv::genRectangle1(2, 6, 4, 8);
    const hv::Region c = hv::genRegionPoints({3.0}, {3.0});
    const hv::Region circleA = hv::genCircle(9.5, 9.5, 5);
    const hv::Region circleB = hv::genCircle(9.5, 16.5, 4);
    struct Case
    {
        const char* key;
        hv::Region a, b;
    };
    const std::vector<Case> cases = {
        {"rects", a, b}, {"nested", a, c}, {"circles", circleA, circleB}};
    for (const Case& cs : cases)
    {
        const hv::RegionDistanceResult got =
            hv::distanceRrMin(cs.a, cs.b);
        const auto it = golden.find(cs.key);
        const bool ok = it != golden.end() &&
                        std::fabs(got.distance - it->second.dist) < 1e-9 &&
                        got.row1 == it->second.r1 &&
                        got.col1 == it->second.c1 &&
                        got.row2 == it->second.r2 &&
                        got.col2 == it->second.c2;
        ++checks;
        std::printf("%s %s\n", ok ? "PASS" : "FAIL", cs.key);
        if (!ok)
            ++failCount;
    }
    std::printf("distance-rr-min: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
