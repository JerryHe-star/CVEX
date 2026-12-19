// HALCON 20.11 check_difference 回归。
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

struct Golden
{
    int w = 0, h = 0;
    std::vector<int> vals;
};

hv::Image makeByte(int w, int h, const std::vector<int>& vals)
{
    hv::Image img = hv::Image::create(hv::PixelType::Byte, w, h, false);
    for (int r = 0; r < h; ++r)
        for (int c = 0; c < w; ++c)
            img.rowPtr<unsigned char>(r)[c] =
                static_cast<unsigned char>(vals[size_t(r) * w + c]);
    return img;
}

} // namespace

int runCheckDifferenceTest(int, char**)
{
    std::map<std::string, Golden> golden;
    std::ifstream in((std::string(VISION_SOURCE_DIR) +
                      "/tests/data/halcon_check_difference_golden.txt")
                         .c_str());
    if (!in)
    {
        std::printf("FAIL cannot open check_difference golden\n");
        return 1;
    }
    std::string line;
    while (std::getline(in, line))
    {
        if (line.empty() || line[0] == '#')
            continue;
        std::istringstream ls(line);
        std::string key;
        Golden g;
        if (!(ls >> key >> g.w >> g.h))
            continue;
        int v = 0;
        while (ls >> v)
            g.vals.push_back(v);
        golden[key] = g;
    }
    const hv::Image zero5 = makeByte(5, 5, std::vector<int>(25, 0));
    const hv::Image zero3 = makeByte(3, 3, std::vector<int>(9, 0));
    const hv::Image gray3 =
        makeByte(3, 3, {10, 12, 14, 16, 18, 20, 22, 24, 26});
    const hv::Image ten3 = makeByte(3, 3, std::vector<int>(9, 10));

    struct Case
    {
        const char* key;
        hv::Image img;
        hv::Image pat;
        const char* mode;
        int lower, upper, offset, addRow, addCol;
    };
    std::vector<Case> cases = {
        {"trans_1_2_inside", zero5, zero3, "diff_inside", 0, 0, 0, 1, 2},
        {"diff_bounds_inside", gray3, ten3, "diff_inside", 2, 6, 0, 0, 0},
        {"diff_bounds_outside", gray3, ten3, "diff_outside", 2, 6, 0, 0, 0},
        {"offset_inside", gray3, ten3, "diff_inside", 0, 0, 5, 0, 0},
        {"trans_n1_0", zero5, zero3, "diff_inside", 0, 0, 0, -1, 0},
    };
    for (const Case& cs : cases)
    {
        const hv::Region got = hv::checkDifference(
            cs.img, cs.pat, cs.mode, cs.lower, cs.upper, cs.offset,
            cs.addRow, cs.addCol);
        const auto it = golden.find(cs.key);
        bool ok = it != golden.end() && it->second.w > 0 &&
                  it->second.h > 0 &&
                  it->second.vals.size() ==
                      size_t(it->second.w * it->second.h);
        int ones = 0;
        if (ok)
            for (int r = 0; r < it->second.h; ++r)
                for (int c = 0; c < it->second.w; ++c)
                {
                    const int want =
                        it->second.vals[size_t(r) * it->second.w + c];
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
    std::printf("check-difference: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
