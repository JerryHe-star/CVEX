// HALCON 20.11 eliminate_runs / affine_trans_region 回归。
#include "hv_types.h"
#include "region_more_ops.h"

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

struct GoldenMask
{
    int w = 0, h = 0;
    std::vector<int> v;
};

std::map<std::string, GoldenMask> loadGolden(const std::string& file)
{
    std::map<std::string, GoldenMask> golden;
    std::ifstream in((std::string(VISION_SOURCE_DIR) + "/tests/data/" + file)
                         .c_str());
    if (!in)
        return golden;
    std::string line;
    while (std::getline(in, line))
    {
        if (line.empty() || line[0] == '#')
            continue;
        std::istringstream ls(line);
        std::string key;
        GoldenMask g;
        if (!(ls >> key >> g.w >> g.h))
            continue;
        int x = 0;
        while (ls >> x)
            g.v.push_back(x);
        golden[key] = g;
    }
    return golden;
}

void checkMask(const std::string& key, const hv::Region& got,
               const std::map<std::string, GoldenMask>& golden)
{
    ++checks;
    const auto it = golden.find(key);
    bool ok = it != golden.end();
    if (ok)
    {
        const int w = it->second.w, h = it->second.h;
        ok = it->second.v.size() == size_t(w * h);
        int ones = 0;
        if (ok)
            for (int r = 0; r < h; ++r)
                for (int c = 0; c < w; ++c)
                {
                    const int want = it->second.v[size_t(r) * w + c];
                    const int g = got.contains(r, c) ? 1 : 0;
                    ones += g;
                    if (g != want)
                        ok = false;
                }
        if (got.area() != ones)
            ok = false;
    }
    std::printf("%s %s\n", ok ? "PASS" : "FAIL", key.c_str());
    if (!ok)
        ++failCount;
}

} // namespace

int runRegionMore2Test(int, char**)
{
    const auto affineGolden =
        loadGolden("halcon_affine_region_golden.txt");
    const auto elimGolden =
        loadGolden("halcon_eliminate_runs_golden.txt");
    if (affineGolden.empty() || elimGolden.empty())
    {
        std::printf("FAIL cannot open region more2 golden\n");
        return 1;
    }

    const hv::Region base = hv::Region::rectangle(1, 1, 2, 3);
    struct ACase
    {
        const char* key;
        std::vector<double> m;
    };
    const std::vector<ACase> acases = {
        {"id", {1, 0, 0, 0, 1, 0}},
        {"trans", {1, 0, 1, 0, 1, 2}},
        {"scale2", {2, 0, 0, 0, 2, 0}},
        {"rot90", {0, -1, 0, 1, 0, 0}},
        {"rot45",
         {0.7071067811865476, -0.7071067811865476, 0,
          0.7071067811865476, 0.7071067811865476, 0}},
    };
    for (const ACase& cs : acases)
    {
        const auto out = hv::affineTransRegions({base}, cs.m,
                                                "nearest_neighbor");
        if (!out.empty())
            checkMask(cs.key, out[0], affineGolden);
    }
    ++checks;
    bool throws = false;
    try
    {
        hv::affineTransRegions({base}, {1, 0, 0, 0, 1, 0}, "constant");
    }
    catch (const std::invalid_argument&)
    {
        throws = true;
    }
    std::printf("%s affine_constant_unimplemented\n",
                throws ? "PASS" : "FAIL");
    if (!throws)
        ++failCount;

    hv::Region runs;
    const int cols[] = {0, 2, 3, 5, 6, 7, 9, 10, 11, 12, 14, 15, 16, 17, 18};
    for (int c : cols)
        runs.addRun(0, c, c);
    struct ECase
    {
        const char* key;
        int a, b;
    };
    const std::vector<ECase> ecases = {{"elim_3_4", 3, 4},
                                       {"elim_1_1000", 1, 1000},
                                       {"elim_4_1000", 4, 1000},
                                       {"elim_1_3", 1, 3}};
    for (const ECase& cs : ecases)
    {
        const auto out = hv::eliminateRuns({runs}, cs.a, cs.b);
        if (!out.empty())
            checkMask(cs.key, out[0], elimGolden);
    }

    std::printf("region-more2: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
