// HALCON 20.11 monotony 回归。
#include "monotony.h"
#include "hv_types.h"

#include <cstdio>
#include <fstream>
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

int runMonotonyTest(int, char**)
{
    // HALCON leaves the image border uninitialized; verify the interior only.
    std::ifstream in((std::string(VISION_SOURCE_DIR) +
                      "/tests/data/halcon_monotony_golden.txt")
                         .c_str());
    if (!in)
    {
        std::printf("FAIL cannot open monotony golden\n");
        return 1;
    }
    std::vector<int> want;
    std::string line;
    while (std::getline(in, line))
    {
        if (line.empty() || line[0] == '#')
            continue;
        int v = 0;
        std::istringstream ls(line);
        while (ls >> v)
            want.push_back(v);
    }
    hv::Image img = hv::Image::create(hv::PixelType::Byte, 5, 5, false);
    for (int r = 0; r < 5; ++r)
        for (int c = 0; c < 5; ++c)
            img.rowPtr<unsigned char>(r)[c] = (unsigned char)(r * 5 + c + 1);
    const hv::Image got = hv::monotony(img);
    bool ok = got.width() == 5 && got.height() == 5 &&
              got.type() == hv::PixelType::Byte && want.size() == 9;
    if (ok)
        for (int r = 1; r <= 3; ++r)
            for (int c = 1; c <= 3; ++c)
                if (got.rowPtr<unsigned char>(r)[c] !=
                    (unsigned char)want[size_t(r - 1) * 3 + size_t(c - 1)])
                    ok = false;
    ++checks;
    std::printf("%s monotony\n", ok ? "PASS" : "FAIL");
    if (!ok)
        ++failCount;
    std::printf("monotony: %d checks, %d failure(s)\n", checks, failCount);
    return failCount ? 1 : 0;
}
