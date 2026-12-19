// HALCON 20.11 gen_region_hline 回归。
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

struct Golden
{
    int w = 0, h = 0;
    std::vector<int> vals;
};

} // namespace

int runGenRegionHlineTest(int, char**)
{
    std::map<std::string, Golden> golden;
    std::ifstream in((std::string(VISION_SOURCE_DIR) +
                      "/tests/data/halcon_gen_region_hline_golden.txt")
                         .c_str());
    if (!in)
    {
        std::printf("FAIL cannot open gen_region_hline golden\n");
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
        if (!(ls >> key >> g.w >> g.h))
            continue;
        int v = 0;
        while (ls >> v)
            g.vals.push_back(v);
        golden[key] = g;
    }
    const double pi = 3.14159265358979323846;
    struct Case
    {
        const char* key;
        double orientation, distance;
    };
    const std::vector<Case> cases = {
        {"v0", 0.0, 10.0},
        {"v0_0", 0.0, 0.0},
        {"h90", pi / 2, 10.0},
        {"h90_0", pi / 2, 0.0},
        {"d45", pi / 4, 10.0},
        {"d45_0", pi / 4, 0.0},
        {"d-45", -pi / 4, 10.0},
        {"v7", 0.0, 7.5},
        {"a03", 0.3, 10.0},
        {"a10", 1.0, 10.0},
        {"a13", 1.3, 10.0},
        {"a22", 2.2, 10.0},
        {"a03_55", 0.3, 5.5},
    };
    for (const Case& cs : cases)
    {
        const hv::Region got =
            hv::genRegionHline(cs.orientation, cs.distance, 20, 20);
        const auto it = golden.find(cs.key);
        bool ok = it != golden.end() && it->second.vals.size() == 400;
        int ones = 0;
        if (ok)
            for (int r = 0; r < 20; ++r)
                for (int c = 0; c < 20; ++c)
                {
                    const int want = it->second.vals[size_t(r) * 20 + c];
                    const int val = got.contains(r, c) ? 1 : 0;
                    ones += val;
                    if (val != want)
                        ok = false;
                }
        if (got.area() != ones)
            ok = false;
        ++checks;
        std::printf("%s %s\n", ok ? "PASS" : "FAIL", cs.key);
        if (!ok)
            ++failCount;
    }
    std::printf("gen-region-hline: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
