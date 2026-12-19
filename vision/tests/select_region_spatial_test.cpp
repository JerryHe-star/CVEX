// HALCON 20.11 select_region_spatial 回归。
#include "region_spatial.h"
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

int runSelectRegionSpatialTest(int, char**)
{
    std::map<std::string, std::vector<std::pair<int, int>>> golden;
    std::ifstream in((std::string(VISION_SOURCE_DIR) +
                      "/tests/data/halcon_select_region_spatial_golden.txt")
                         .c_str());
    if (!in)
    {
        std::printf("FAIL cannot open select_region_spatial golden\n");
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
    const hv::Region A = hv::Region::rectangle(10, 10, 14, 14);
    const hv::Region B = hv::Region::rectangle(10, 20, 14, 24);
    const hv::Region C = hv::Region::rectangle(20, 10, 24, 14);
    const hv::Region D = hv::Region::rectangle(20, 20, 24, 24);
    const std::vector<hv::Region> all = {A, B, C, D};
    const std::vector<hv::Region> AB = {A, B};
    struct Case
    {
        const char* key;
        std::vector<hv::Region> r1;
        std::vector<hv::Region> r2;
        const char* dir;
    };
    const std::vector<Case> cases = {
        {"empty_left", {}, all, "left"},
        {"empty_right", {}, all, "right"},
        {"empty_above", {}, all, "above"},
        {"empty_below", {}, all, "below"},
        {"singleA_left", {A}, AB, "left"},
        {"singleA_right", {A}, AB, "right"},
        {"singleA_above", {A}, AB, "above"},
        {"singleA_below", {A}, AB, "below"},
    };
    for (const Case& cs : cases)
    {
        const auto got = hv::selectRegionSpatial(cs.r1, cs.r2, cs.dir);
        const auto it = golden.find(cs.key);
        const bool ok = it != golden.end() && got == it->second;
        ++checks;
        std::printf("%s %s\n", ok ? "PASS" : "FAIL", cs.key);
        if (!ok)
            ++failCount;
    }
    std::printf("select-region-spatial: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
