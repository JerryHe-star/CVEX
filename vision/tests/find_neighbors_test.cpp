// HALCON 20.11 find_neighbors 回归。
#include "region_neighbors.h"
#include "hv_types.h"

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

} // namespace

int runFindNeighborsTest(int, char**)
{
    std::map<std::string, std::vector<std::pair<int, int>>> golden;
    std::ifstream in((std::string(VISION_SOURCE_DIR) +
                      "/tests/data/halcon_find_neighbors_golden.txt")
                         .c_str());
    if (!in)
    {
        std::printf("FAIL cannot open find_neighbors golden\n");
        return 1;
    }
    std::string line;
    while (std::getline(in, line))
    {
        if (line.empty() || line[0] == '#')
            continue;
        std::istringstream ls(line);
        std::string key;
        int n = 0;
        if (!(ls >> key >> n))
            continue;
        std::vector<std::pair<int, int>> pairs;
        for (int i = 0; i < n; ++i)
        {
            int a = 0, b = 0;
            ls >> a >> b;
            pairs.emplace_back(a, b);
        }
        golden[key] = pairs;
    }
    const hv::Region A = hv::Region::rectangle(1, 1, 1, 1);
    const hv::Region B = hv::Region::rectangle(1, 2, 1, 2);
    const hv::Region C = hv::Region::rectangle(2, 2, 2, 2);
    const hv::Region D = hv::Region::rectangle(8, 8, 8, 8);
    const std::vector<hv::Region> all = {A, B, C, D};
    const std::vector<hv::Region> swapped = {A, C, D, B};
    struct Case
    {
        const char* key;
        std::vector<hv::Region> r1;
        std::vector<hv::Region> r2;
        int maxDist;
    };
    std::vector<Case> cases = {
        {"empty_max1", {}, all, 1},
        {"empty_max2", {}, all, 2},
        {"single_max1", {A}, all, 1},
        {"samecount_max1", all, swapped, 1},
    };
    for (const Case& cs : cases)
    {
        const auto got = hv::findNeighbors(cs.r1, cs.r2, cs.maxDist);
        const auto it = golden.find(cs.key);
        bool ok = it != golden.end() && got == it->second;
        ++checks;
        std::printf("%s %s\n", ok ? "PASS" : "FAIL", cs.key);
        if (!ok)
            ++failCount;
    }
    std::printf("find-neighbors: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
