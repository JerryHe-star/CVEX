// HALCON 20.11 gray_*_shape 回归。
#include "gray_morphology.h"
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

int runGrayShapeOpsTest(int, char**)
{
    std::map<std::string, std::vector<int>> golden;
    std::ifstream in((std::string(VISION_SOURCE_DIR) +
                      "/tests/data/halcon_gray_shape_ops_golden.txt")
                         .c_str());
    if (!in)
    {
        std::printf("FAIL cannot open gray shape golden\n");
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
                (unsigned char)((r * 37 + c * 17 + 50) % 200 + 10);
    struct Shape
    {
        const char* name;
        int w, h;
    };
    const Shape shapes[] = {{"rectangle", 7, 5},
                            {"rhombus", 5, 5},
                            {"octagon", 5, 5}};
    for (const Shape& sh : shapes)
        for (int op = 0; op < 4; ++op)
        {
            hv::Image got;
            if (op == 0)
                got = hv::grayErosionShape(img, sh.h, sh.w, sh.name);
            else if (op == 1)
                got = hv::grayDilationShape(img, sh.h, sh.w, sh.name);
            else if (op == 2)
                got = hv::grayOpeningShape(img, sh.h, sh.w, sh.name);
            else
                got = hv::grayClosingShape(img, sh.h, sh.w, sh.name);
            char key[64];
            const char* opName[] = {"erosion", "dilation", "opening",
                                    "closing"};
            std::snprintf(key, sizeof key, "%s_%s_%dx%d", opName[op],
                          sh.name, sh.w, sh.h);
            const auto it = golden.find(key);
            bool ok = it != golden.end() && it->second.size() == 49;
            if (ok)
                for (int r = 0; r < 7; ++r)
                    for (int c = 0; c < 7; ++c)
                        if (got.rowPtr<unsigned char>(r)[c] !=
                            (unsigned char)it->second[size_t(r) * 7 + c])
                            ok = false;
            ++checks;
            std::printf("%s %s\n", ok ? "PASS" : "FAIL", key);
            if (!ok)
                ++failCount;
        }
    std::printf("gray-shape-ops: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
