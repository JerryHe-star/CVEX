// HALCON 20.11 erosion2 / dilation2 回归。
#include "hv_types.h"
#include "region_morph_ops.h"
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

int runErosion2Test(int, char**)
{
    struct Want
    {
        int area = 0, r1 = 0, c1 = 0, r2 = 0, c2 = 0;
    };
    std::map<std::string, Want> golden;
    std::ifstream in((std::string(VISION_SOURCE_DIR) +
                      "/tests/data/halcon_erosion2_golden.txt")
                         .c_str());
    if (!in)
    {
        std::printf("FAIL cannot open erosion2 golden\n");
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
        if (!(ls >> key >> w.area >> w.r1 >> w.c1 >> w.r2 >> w.c2))
            continue;
        golden[key] = w;
    }
    const hv::Region base = hv::genRectangle1(2, 2, 6, 6);
    const hv::Region se = hv::genRectangle1(0, 0, 2, 2);
    for (int row = 0; row <= 2; ++row)
        for (int col = 0; col <= 2; ++col)
            for (int erosion = 1; erosion >= 0; --erosion)
            {
                const hv::Region got =
                    erosion ? hv::erosion2(base, se, row, col)
                            : hv::dilation2(base, se, row, col);
                char key[32];
                std::snprintf(key, sizeof key, "e%d%d_%s", row, col,
                              erosion ? "erosion" : "dilation");
                const auto it = golden.find(key);
                const hv::BBox b = got.bbox();
                const bool ok = it != golden.end() &&
                                got.area() == it->second.area &&
                                b.row1 == it->second.r1 &&
                                b.col1 == it->second.c1 &&
                                b.row2 == it->second.r2 &&
                                b.col2 == it->second.c2;
                ++checks;
                std::printf("%s %s\n", ok ? "PASS" : "FAIL", key);
                if (!ok)
                    ++failCount;
            }
    std::printf("erosion2: %d checks, %d failure(s)\n", checks, failCount);
    return failCount ? 1 : 0;
}
