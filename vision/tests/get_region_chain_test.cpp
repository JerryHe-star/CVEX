// HALCON 20.11 get_region_chain 回归。
#include "region_chain.h"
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

int runGetRegionChainTest(int, char**)
{
    struct Want
    {
        int row = 0, col = 0;
        std::string chain;
    };
    std::map<std::string, Want> golden;
    std::ifstream in((std::string(VISION_SOURCE_DIR) +
                      "/tests/data/halcon_get_region_chain_golden.txt")
                         .c_str());
    if (!in)
    {
        std::printf("FAIL cannot open get_region_chain golden\n");
        return 1;
    }
    std::string line;
    while (std::getline(in, line))
    {
        if (line.empty() || line[0] == '#')
            continue;
        std::istringstream ls(line);
        std::string key;
        Want w;
        if (!(ls >> key >> w.row >> w.col))
            continue;
        ls >> w.chain;
        golden[key] = w;
    }
    const hv::Region rect = hv::genRectangle1(2, 3, 5, 7);
    const hv::Region circle = hv::genCircle(9.5, 9.5, 5);
    const hv::Region empty;
    struct Case
    {
        const char* key;
        hv::Region reg;
    };
    const std::vector<Case> cases = {
        {"rect", rect}, {"circle", circle}, {"empty", empty}};
    for (const Case& cs : cases)
    {
        const hv::RegionChain got = hv::getRegionChain(cs.reg);
        std::string chain;
        for (int c : got.chain)
            chain.push_back(char('0' + c));
        const auto it = golden.find(cs.key);
        bool ok = it != golden.end() && got.row == it->second.row &&
                  got.col == it->second.col &&
                  chain == it->second.chain;
        ++checks;
        std::printf("%s %s\n", ok ? "PASS" : "FAIL", cs.key);
        if (!ok)
            ++failCount;
    }
    std::printf("get-region-chain: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
