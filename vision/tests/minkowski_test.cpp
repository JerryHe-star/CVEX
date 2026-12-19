// HALCON 20.11 minkowski_add/sub 回归。
#include "hv_types.h"
#include "region_morph_ops.h"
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

int runMinkowskiTest(int, char**)
{
    std::map<std::string, std::vector<int>> golden;
    std::ifstream in((std::string(VISION_SOURCE_DIR) +
                      "/tests/data/halcon_minkowski_golden.txt")
                         .c_str());
    if (!in)
    {
        std::printf("FAIL cannot open minkowski golden\n");
        return 1;
    }
    std::string line;
    while (std::getline(in, line))
    {
        if (line.empty() || line[0] == '#')
            continue;
        std::istringstream ls(line);
        std::string key;
        if (!(ls >> key))
            continue;
        int v = 0;
        std::vector<int> vals;
        while (ls >> v)
            vals.push_back(v);
        golden[key] = vals;
    }
    const hv::Region base = hv::genRectangle1(2, 2, 5, 6);
    const hv::Region se = hv::genRectangle1(0, 0, 1, 2);
    struct Case
    {
        const char* key;
        int op;
    };
    const std::vector<Case> cases = {
        {"madd1", 0}, {"msub1", 1}, {"madd2", 2}, {"msub2", 3}};
    for (const Case& cs : cases)
    {
        hv::Region got;
        if (cs.op == 0)
            got = hv::minkowskiAdd1(base, se);
        else if (cs.op == 1)
            got = hv::minkowskiSub1(base, se);
        else if (cs.op == 2)
            got = hv::minkowskiAdd2(base, se, 0, 0);
        else
            got = hv::minkowskiSub2(base, se, 0, 0);
        const auto it = golden.find(cs.key);
        bool ok = it != golden.end() && it->second.size() == 100;
        int ones = 0;
        if (ok)
            for (int r = 0; r < 10; ++r)
                for (int c = 0; c < 10; ++c)
                {
                    const int want = it->second[size_t(r) * 10 + c];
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
    std::printf("minkowski: %d checks, %d failure(s)\n", checks, failCount);
    return failCount ? 1 : 0;
}
