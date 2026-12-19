// HALCON 20.11 zoom_region / remove_noise_region / test_region_point 回归。
#include "hv_types.h"
#include "region_more_ops.h"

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
    bool ok = it != golden.end();
    if (ok)
    {
        const int w = it->second.w, h = it->second.h;
        ok = it->second.v.size() == size_t(w * h);
        int ones = 0;
        if (ok)
            for (int r = 0; r < h; ++r)
                for (int c = 0; c < w; ++c)
                {
                    const int want = it->second.v[size_t(r) * w + c];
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

int runRegionMoreTest(int, char**)
{
    std::map<std::string, GoldenMask> golden;
    {
        std::ifstream in((std::string(VISION_SOURCE_DIR) +
                          "/tests/data/halcon_region_more_golden.txt")
                             .c_str());
        if (!in)
        {
            std::printf("FAIL cannot open region more golden\n");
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

    const hv::Region base = hv::Region::rectangle(1, 1, 2, 3);
    for (const auto& kv : golden)
    {
        const std::string& key = kv.first;
        if (key.rfind("zoom_", 0) == 0 && key != "zoom_edge")
        {
            const std::string rest = key.substr(5);
            const size_t p = rest.find('_');
            const double sw = std::stod(rest.substr(0, p));
            const double sh = std::stod(rest.substr(p + 1));
            const auto out = hv::zoomRegions({base}, sw, sh);
            if (!out.empty())
                checkMask(key, out[0], golden);
        }
        else if (key == "zoom_edge")
        {
            const hv::Region edge = hv::Region::rectangle(8, 8, 9, 9);
            const auto out = hv::zoomRegions({edge}, 2.0, 2.0);
            if (!out.empty())
                checkMask(key, out[0], golden);
        }
        else if (key.rfind("noise_", 0) == 0)
        {
            hv::Region noisy;
            const int rows[8] = {3, 3, 4, 4, 5, 5, 2, 3};
            const int cols[8] = {3, 4, 4, 5, 5, 6, 4, 2};
            for (int i = 0; i < 8; ++i)
                noisy.addRun(rows[i], cols[i], cols[i]);
            const auto out = hv::removeNoiseRegions(
                {noisy}, key.substr(6));
            if (!out.empty())
                checkMask(key, out[0], golden);
        }
    }

    // 探针点测试结果（base = rows1..2, cols1..3）
    const bool p1 = hv::testRegionPoint({base}, {1.0}, {2.0});
    const bool p2 = hv::testRegionPoint({base}, {1.6}, {2.0});
    const bool p3 = hv::testRegionPoint({base}, {2.4}, {2.0});
    const bool outside =
        hv::testRegionPoint({base}, {100.0}, {100.0});
    checks += 4;
    const bool ok = p1 && p2 && p3 && !outside;
    std::printf("%s region_point results 1/1/1/0\n", ok ? "PASS" : "FAIL");
    if (!ok)
        ++failCount;

    std::printf("region-more: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
