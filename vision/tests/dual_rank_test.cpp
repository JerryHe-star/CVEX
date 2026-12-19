// HALCON 20.11 dual_rank 回归。
#include "dual_rank.h"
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

int runDualRankTest(int, char**)
{
    std::map<std::string, std::vector<int>> golden;
    std::ifstream in((std::string(VISION_SOURCE_DIR) +
                      "/tests/data/halcon_dual_rank_golden.txt")
                         .c_str());
    if (!in)
    {
        std::printf("FAIL cannot open dual_rank golden\n");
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
    hv::Image img = hv::Image::create(hv::PixelType::Byte, 7, 7, false);
    for (int r = 0; r < 7; ++r)
        for (int c = 0; c < 7; ++c)
            img.rowPtr<unsigned char>(r)[c] =
                (unsigned char)((r * 7 + c) * 3 % 200);
    struct Case
    {
        const char* key;
        int mp;
    };
    const Case cases[] = {{"mp0", 0}, {"mp50", 50}, {"mp100", 100}};
    for (const Case& cs : cases)
    {
        const hv::Image got =
            hv::dualRank(img, "square", 1, cs.mp, "mirrored");
        const auto it = golden.find(cs.key);
        bool ok = it != golden.end() && it->second.size() == 49;
        if (ok)
            for (int r = 0; r < 7; ++r)
                for (int c = 0; c < 7; ++c)
                    if (got.rowPtr<unsigned char>(r)[c] !=
                        (unsigned char)it->second[size_t(r) * 7 + c])
                        ok = false;
        ++checks;
        std::printf("%s %s\n", ok ? "PASS" : "FAIL", cs.key);
        if (!ok)
            ++failCount;
    }
    std::printf("dual-rank: %d checks, %d failure(s)\n", checks, failCount);
    return failCount ? 1 : 0;
}
