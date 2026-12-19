// HALCON 20.11 spatial_relation 回归。
#include "region_spatial.h"
#include "hv_types.h"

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

int runSpatialRelationTest(int, char**)
{
    struct Entry
    {
        int i1 = 0, i2 = 0;
        std::string r1, r2;
        bool operator==(const Entry& o) const
        {
            return i1 == o.i1 && i2 == o.i2 && r1 == o.r1 && r2 == o.r2;
        }
    };
    std::map<std::string, std::vector<Entry>> golden;
    std::ifstream in((std::string(VISION_SOURCE_DIR) +
                      "/tests/data/halcon_spatial_relation_golden.txt")
                         .c_str());
    if (!in)
    {
        std::printf("FAIL cannot open spatial_relation golden\n");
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
        std::string rest;
        std::getline(ls, rest);
        std::vector<Entry> entries;
        size_t pos = 0;
        for (int k = 0; k < n; ++k)
        {
            const size_t bar = rest.find('|', pos);
            const std::string chunk = rest.substr(
                pos, bar == std::string::npos ? std::string::npos : bar - pos);
            std::istringstream cs(chunk);
            Entry e;
            std::string a, b;
            cs >> e.i1 >> e.i2 >> a >> b;
            e.r1 = a == "-" ? "" : a;
            e.r2 = b == "-" ? "" : b;
            entries.push_back(e);
            if (bar == std::string::npos)
                break;
            pos = bar + 1;
        }
        golden[key] = entries;
    }
    const hv::Region A = hv::Region::rectangle(10, 10, 14, 14);
    const hv::Region B = hv::Region::rectangle(10, 20, 14, 24);
    const hv::Region C = hv::Region::rectangle(20, 10, 24, 14);
    const std::vector<hv::Region> all = {A, B, C};
    const std::vector<hv::Region> AB = {A, B};
    struct Case
    {
        const char* key;
        std::vector<hv::Region> r1;
        std::vector<hv::Region> r2;
        int percent;
    };
    const std::vector<Case> cases = {
        {"empty_pct50", {}, all, 50},
        {"empty_pct0", {}, all, 0},
        {"empty_pct100", {}, all, 100},
        {"singleA_pct50", {A}, AB, 50},
        {"singleB_pct50", {B}, AB, 50},
    };
    for (const Case& cs : cases)
    {
        const auto got = hv::spatialRelation(cs.r1, cs.r2, cs.percent);
        std::vector<Entry> gotEntries;
        for (const hv::SpatialRelationEntry& e : got)
            gotEntries.push_back({e.index1, e.index2, e.relation1,
                                  e.relation2});
        const auto it = golden.find(cs.key);
        const bool ok = it != golden.end() && gotEntries == it->second;
        ++checks;
        std::printf("%s %s\n", ok ? "PASS" : "FAIL", cs.key);
        if (!ok)
            ++failCount;
    }
    std::printf("spatial-relation: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
