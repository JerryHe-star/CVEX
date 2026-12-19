// HALCON 20.11 gen_circle_sector 回归。
#include "hv_types.h"
#include "region_sector.h"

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

int runGenCircleSectorTest(int, char**)
{
    std::map<std::string, std::vector<int>> golden;
    std::ifstream in((std::string(VISION_SOURCE_DIR) +
                      "/tests/data/halcon_gen_circle_sector_golden.txt")
                         .c_str());
    if (!in)
    {
        std::printf("FAIL cannot open gen_circle_sector golden\n");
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
    const double pi = 3.14159265358979323846;
    struct Case
    {
        const char* key;
        double row, col, radius, start, end;
    };
    const std::vector<Case> cases = {
        {"full5", 10, 10, 5.0, 0.0, 2.0 * pi},
        {"full45", 10, 10, 4.5, 0.0, 2.0 * pi},
        {"quarter5", 10, 10, 5.0, 0.0, pi / 2.0},
        {"quarter45", 10, 10, 4.5, 0.0, pi / 2.0},
        {"half5", 10, 10, 5.0, 0.0, pi},
        {"rev", 10, 10, 5.0, pi / 2.0, 0.0},
    };
    for (const Case& cs : cases)
    {
        const hv::Region got = hv::genCircleSector(
            cs.row, cs.col, cs.radius, cs.start, cs.end, 20, 20);
        const auto it = golden.find(cs.key);
        bool ok = it != golden.end() && it->second.size() == 400;
        int ones = 0;
        if (ok)
            for (int r = 0; r < 20; ++r)
                for (int c = 0; c < 20; ++c)
                {
                    const int want = it->second[size_t(r) * 20 + c];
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
    std::printf("gen-circle-sector: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
