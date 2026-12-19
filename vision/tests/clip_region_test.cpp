// HALCON 20.11 clip_region / clip_region_rel 回归。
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

struct GoldenMask
{
    int w = 0, h = 0;
    std::vector<int> v;
};

void checkMask(const std::string& name, const hv::Region& region,
               const std::map<std::string, GoldenMask>& golden)
{
    ++checks;
    const auto it = golden.find(name);
    const int w = 8, h = 7;
    bool ok = it != golden.end() && it->second.w == w &&
              it->second.h == h &&
              it->second.v.size() == size_t(w * h);
    if (ok)
    {
        int ones = 0;
        for (int r = 0; r < h; ++r)
            for (int c = 0; c < w; ++c)
            {
                const int want = it->second.v[size_t(r) * w + c];
                const int got = region.contains(r, c) ? 1 : 0;
                ones += got;
                if (got != want)
                    ok = false;
            }
        if (region.area() != ones)
            ok = false;
    }
    std::printf("%s %s\n", ok ? "PASS" : "FAIL", name.c_str());
    if (!ok)
        ++failCount;
}

} // namespace

int runClipRegionTest(int, char**)
{
    std::map<std::string, GoldenMask> golden;
    {
        std::ifstream in((std::string(VISION_SOURCE_DIR) +
                          "/tests/data/halcon_clip_region_golden.txt")
                             .c_str());
        if (!in)
        {
            std::printf("FAIL cannot open clip region golden\n");
            return 1;
        }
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
    }

    const hv::Region base = hv::Region::rectangle(1, 2, 4, 6);
    struct AbsCase
    {
        const char* name;
        int r1, c1, r2, c2;
    } abs[] = {
        {"clip_inside", 2, 3, 3, 5},   {"clip_partial", 0, 0, 2, 3},
        {"clip_outside", 6, 6, 7, 7},  {"clip_same", 1, 2, 4, 6},
        {"clip_invalid", 4, 6, 1, 2},  {"clip_neg", -1, -1, 1, 3},
    };
    for (const AbsCase& cs : abs)
        checkMask(cs.name, hv::clipRegion(base, cs.r1, cs.c1, cs.r2, cs.c2),
                  golden);

    struct RelCase
    {
        const char* name;
        int top, bottom, left, right;
    } rel[] = {
        {"rel_1111", 1, 1, 1, 1}, {"rel_0000", 0, 0, 0, 0},
        {"rel_2300", 2, 3, 0, 0}, {"rel_0101", 0, 1, 0, 1},
        {"rel_4444", 4, 4, 4, 4}, {"rel_neg", -1, 0, 0, 0},
    };
    for (const RelCase& cs : rel)
        checkMask(cs.name,
                  hv::clipRegionRel(base, cs.top, cs.bottom, cs.left,
                                    cs.right),
                  golden);

    // 空区域与裁剪参数越界直接得到空 region。
    checks += 2;
    const hv::Region empty = hv::Region();
    bool ok = hv::clipRegion(empty, 0, 0, 5, 5).empty();
    ok = ok && hv::clipRegionRel(empty, 1, 1, 1, 1).empty();
    std::printf("%s empty_region\n", ok ? "PASS" : "FAIL");
    if (!ok)
        ++failCount;

    std::printf("clip-region: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
