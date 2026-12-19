// HALCON 20.11 local_threshold 回归。
#include "hv_types.h"
#include "segmentation_ops.h"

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

hv::Image makeImage(int w, int h, const std::vector<int>& vals)
{
    hv::Image img = hv::Image::create(hv::PixelType::Byte, w, h, false);
    for (int r = 0; r < h; ++r)
        for (int c = 0; c < w; ++c)
            img.rowPtr<unsigned char>(r)[c] =
                static_cast<unsigned char>(vals[size_t(r) * w + c]);
    return img;
}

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

int runLocalThresholdTest(int, char**)
{
    std::map<std::string, GoldenMask> golden;
    {
        std::ifstream in((std::string(VISION_SOURCE_DIR) +
                          "/tests/data/halcon_local_threshold_golden.txt")
                             .c_str());
        if (!in)
        {
            std::printf("FAIL cannot open local_threshold golden\n");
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

    struct Case
    {
        const char* key;
        int w, h;
        std::vector<int> vals;
    };
    const int randVals[] = {110, 216, 14, 113, 224, 253, 119, 176, 118,
                            112, 235, 148, 11,  213, 51,  95,  151, 61,
                            170, 216, 97,  155, 145, 255, 201};
    std::vector<Case> cases;
    {
        std::vector<int> v(49, 100);
        v[2 * 7 + 3] = 20;
        v[3 * 7 + 2] = 20;
        v[3 * 7 + 3] = 20;
        v[3 * 7 + 4] = 20;
        v[4 * 7 + 3] = 20;
        cases.push_back({"cross", 7, 7, v});
    }
    {
        std::vector<int> v(49, 100);
        v[0] = v[6] = v[6 * 7] = v[6 * 7 + 6] = 0;
        v[0 * 7 + 3] = 60;
        v[3 * 7 + 0] = 60;
        cases.push_back({"corner", 7, 7, v});
    }
    {
        std::vector<int> v(25);
        for (int r = 0; r < 5; ++r)
            for (int c = 0; c < 5; ++c)
                v[r * 5 + c] = (r * 37 + c * 53 + 11) % 101;
        cases.push_back({"pattern", 5, 5, v});
    }
    {
        std::vector<int> v(randVals, randVals + 25);
        cases.push_back({"rand", 5, 5, v});
    }

    for (const Case& cs : cases)
    {
        const hv::Image img = makeImage(cs.w, cs.h, cs.vals);
        for (const char* ld : {"dark", "light"})
        {
            const hv::Region got = hv::localThreshold(
                img, "adapted_std_deviation", ld, 3, 0.2, 128.0);
            checkMask(std::string(cs.key) + "_" + ld, got, golden);
        }
    }

    std::printf("local-threshold: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
