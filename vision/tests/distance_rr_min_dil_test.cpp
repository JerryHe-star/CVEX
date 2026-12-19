// HALCON 20.11 distance_rr_min_dil 回归。
#include "region_distance.h"
#include "hv_types.h"
#include "region_primitives.h"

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

int runDistanceRrMinDilTest(int, char**)
{
    std::map<std::string, long long> golden;
    std::ifstream in((std::string(VISION_SOURCE_DIR) +
                      "/tests/data/halcon_distance_rr_min_dil_golden.txt")
                         .c_str());
    if (!in)
    {
        std::printf("FAIL cannot open distance_rr_min_dil golden\n");
        return 1;
    }
    std::string line;
    while (std::getline(in, line))
    {
        if (line.empty() || line[0] == '#')
            continue;
        std::istringstream ls(line);
        std::string key;
        long long v = 0;
        if (ls >> key >> v)
            golden[key] = v;
    }
    auto point = [](int r, int c) {
        return hv::genRegionPoints({double(r)}, {double(c)});
    };
    const hv::Region p0 = point(0, 0);
    const hv::Region p01 = point(0, 1);
    const hv::Region p02 = point(0, 2);
    const hv::Region p10 = point(1, 0);
    const hv::Region p11 = point(1, 1);
    const hv::Region p22 = point(2, 2);
    const hv::Region rectA = hv::genRectangle1(2, 2, 4, 4);
    const hv::Region rectB = hv::genRectangle1(2, 6, 4, 8);
    struct Case
    {
        const char* key;
        hv::Region a, b;
    };
    std::vector<Case> cases = {
        {"same", p0, p0}, {"side1", p0, p01}, {"side2", p0, p02},
        {"side1b", p0, p10}, {"diag1", p0, p11}, {"diag2", p0, p22},
        {"rects", rectA, rectB}};
    for (int d = 3; d <= 6; ++d)
    {
        static std::string keys[4] = {"d3", "d4", "d5", "d6"};
        cases.push_back({keys[d - 3].c_str(), p0, point(0, d)});
    }
    for (const Case& cs : cases)
    {
        const int got = hv::distanceRrMinDil(cs.a, cs.b);
        const auto it = golden.find(cs.key);
        const bool ok = it != golden.end() && got == it->second;
        ++checks;
        std::printf("%s %s\n", ok ? "PASS" : "FAIL", cs.key);
        if (!ok)
            ++failCount;
    }
    std::printf("distance-rr-min-dil: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
