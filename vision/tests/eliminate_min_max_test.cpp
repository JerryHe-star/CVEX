// HALCON 20.11 eliminate_min_max 回归。
#include "eliminate_min_max.h"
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

hv::Image makeByte(int w, int h, const std::vector<int>& vals)
{
    hv::Image img = hv::Image::create(hv::PixelType::Byte, w, h, false);
    for (int r = 0; r < h; ++r)
        for (int c = 0; c < w; ++c)
            img.rowPtr<unsigned char>(r)[c] =
                (unsigned char)vals[size_t(r) * w + c];
    return img;
}

} // namespace

int runEliminateMinMaxTest(int, char**)
{
    std::map<std::string, std::vector<int>> golden;
    std::ifstream in((std::string(VISION_SOURCE_DIR) +
                      "/tests/data/halcon_eliminate_min_max_golden.txt")
                         .c_str());
    if (!in)
    {
        std::printf("FAIL cannot open eliminate_min_max golden\n");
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
    const std::vector<int> a = {15, 10, 10, 10, 10,
                                10, 10, 10, 10, 10,
                                10, 10, 25, 10, 10,
                                10, 10, 10, 0, 10,
                                10, 10, 10, 10, 10};
    std::vector<int> b(49, 10);
    b[2 * 7 + 2] = 25;
    b[4 * 7 + 4] = 0;
    const hv::Image imgA = makeByte(5, 5, a);
    const hv::Image imgB = makeByte(7, 7, b);
    struct Case
    {
        std::string key;
        const hv::Image* img;
        int mode;
        int w, h;
    };
    std::vector<Case> cases;
    for (int mode : {1, 2, 3})
        cases.push_back({"first_mode" + std::to_string(mode), &imgA, mode,
                         5, 5});
    for (int mode : {1, 2, 3})
        cases.push_back({"second_mode" + std::to_string(mode), &imgB, mode,
                         7, 7});
    for (const Case& cs : cases)
    {
        const hv::Image got =
            hv::eliminateMinMax(*cs.img, 3, 3, 1.0, cs.mode);
        const auto it = golden.find(cs.key);
        bool ok = it != golden.end() &&
                  it->second.size() == size_t(cs.w * cs.h);
        if (ok)
            for (int r = 0; r < cs.h; ++r)
                for (int c = 0; c < cs.w; ++c)
                    if (got.rowPtr<unsigned char>(r)[c] !=
                        it->second[size_t(r) * cs.w + c])
                        ok = false;
        ++checks;
        std::printf("%s %s\n", ok ? "PASS" : "FAIL", cs.key.c_str());
        if (!ok)
            ++failCount;
    }
    std::printf("eliminate-min-max: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
