// HALCON 20.11 mirror_region / move_region / transpose_region 回归。
#include "hv_types.h"
#include "region_transforms_ops.h"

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

void checkMask(const std::string& key, const hv::Region& got,
               const std::map<std::string, GoldenMask>& golden)
{
    ++checks;
    const auto it = golden.find(key);
    bool ok = it != golden.end() && it->second.w == 10 &&
              it->second.h == 10 &&
              it->second.v.size() == size_t(100);
    if (ok)
    {
        int ones = 0;
        for (int r = 0; r < 10; ++r)
            for (int c = 0; c < 10; ++c)
            {
                const int want = it->second.v[size_t(r) * 10 + c];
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

int runRegionTransformsTest(int, char**)
{
    std::map<std::string, GoldenMask> golden;
    {
        std::ifstream in((std::string(VISION_SOURCE_DIR) +
                          "/tests/data/halcon_region_transforms_golden.txt")
                             .c_str());
        if (!in)
        {
            std::printf("FAIL cannot open region transforms golden\n");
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

    const hv::Region base = hv::Region::rectangle(1, 1, 3, 4);
    for (const auto& kv : golden)
    {
        const std::string& key = kv.first;
        std::string mode;
        int a = 0, b = 0;
        if (key.rfind("mirror_", 0) == 0)
        {
            const size_t p = key.rfind('_');
            mode = key.substr(7, p - 7);
            a = std::stoi(key.substr(p + 1));
            const auto out = hv::mirrorRegions({base}, mode, a);
            if (!out.empty())
                checkMask(key, out[0], golden);
        }
        else if (key.rfind("move_", 0) == 0)
        {
            const std::string rest = key.substr(5);
            const size_t p = rest.find('_');
            a = std::stoi(rest.substr(0, p));
            b = std::stoi(rest.substr(p + 1));
            const auto out = hv::moveRegions({base}, a, b, 8, 6);
            if (!out.empty())
                checkMask(key, out[0], golden);
        }
        else if (key.rfind("transpose_", 0) == 0)
        {
            const std::string rest = key.substr(10);
            const size_t p = rest.find('_');
            a = std::stoi(rest.substr(0, p));
            b = std::stoi(rest.substr(p + 1));
            const auto out = hv::transposeRegions({base}, a, b);
            if (!out.empty())
                checkMask(key, out[0], golden);
        }
    }

    std::printf("region-transforms: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
