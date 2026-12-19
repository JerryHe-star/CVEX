// HALCON 20.11 top_hat / bottom_hat 回归。
#include "hv_types.h"
#include "region_morph_ops.h"
#include "region_ops.h"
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

int runTopBottomHatTest(int, char**)
{
    std::map<std::string, std::vector<int>> golden;
    std::ifstream in((std::string(VISION_SOURCE_DIR) +
                      "/tests/data/halcon_top_bottom_hat_golden.txt")
                         .c_str());
    if (!in)
    {
        std::printf("FAIL cannot open top_hat/bottom_hat golden\n");
        return 1;
    }
    std::string line;
    while (std::getline(in, line))
    {
        if (line.empty() || line[0] == '#')
            continue;
        std::istringstream ls(line);
        std::string key;
        int w = 0, h = 0;
        if (!(ls >> key >> w >> h))
            continue;
        int v = 0;
        std::vector<int> vals;
        while (ls >> v)
            vals.push_back(v);
        golden[key] = vals;
    }
    const hv::Region base = hv::genRectangle1(2, 2, 8, 8);
    const hv::Region prot = hv::genRectangle1(9, 4, 10, 6);
    const hv::Region A = hv::union1({base, prot});
    const hv::Region hole = hv::genRectangle1(4, 4, 5, 5);
    const hv::Region B = hv::difference(base, hole);
    const hv::Region se = hv::genRectangle1(0, 0, 2, 2);
    struct Case
    {
        const char* key;
        const char* label;
        hv::Region reg;
        bool top;
    };
    const std::vector<Case> cases = {
        {"top_A", "top_A", A, true},
        {"bottom_A", "bottom_A", A, false},
        {"top_B", "top_B", B, true},
        {"bottom_B", "bottom_B", B, false},
    };
    for (const Case& cs : cases)
    {
        const hv::Region got =
            cs.top ? hv::topHat(cs.reg, se) : hv::bottomHat(cs.reg, se);
        const auto it = golden.find(cs.key);
        bool ok = it != golden.end() && it->second.size() == 225;
        int ones = 0;
        if (ok)
            for (int r = 0; r < 15; ++r)
                for (int c = 0; c < 15; ++c)
                {
                    const int want = it->second[size_t(r) * 15 + c];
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
    std::printf("top-bottom-hat: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
