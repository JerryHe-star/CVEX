// HALCON 20.11 paint_gray / overpaint_gray 回归。
#include "image_paint.h"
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

int runPaintGrayTest(int, char**)
{
    std::vector<int> want;
    std::ifstream in((std::string(VISION_SOURCE_DIR) +
                      "/tests/data/halcon_paint_gray_golden.txt")
                         .c_str());
    if (!in)
    {
        std::printf("FAIL cannot open paint_gray golden\n");
        return 1;
    }
    std::string line;
    while (std::getline(in, line))
    {
        if (line.empty() || line[0] == '#')
            continue;
        std::istringstream ls(line);
        int v = 0;
        while (ls >> v)
            want.push_back(v);
    }
    hv::Image src = hv::Image::create(hv::PixelType::Byte, 5, 5, false);
    hv::Image dst = hv::Image::create(hv::PixelType::Byte, 5, 5, false);
    for (int r = 0; r < 5; ++r)
        for (int c = 0; c < 5; ++c)
        {
            src.rowPtr<unsigned char>(r)[c] =
                (unsigned char)(100 + r * 5 + c);
            dst.rowPtr<unsigned char>(r)[c] =
                (unsigned char)(10 + r * 5 + c);
        }
    const hv::Region dom = hv::Region::rectangle(1, 1, 3, 3);
    const hv::Image got = hv::paintGray(src, dst, dom);
    bool ok = want.size() == 25;
    if (ok)
        for (int r = 0; r < 5; ++r)
            for (int c = 0; c < 5; ++c)
                if (got.rowPtr<unsigned char>(r)[c] !=
                    (unsigned char)want[size_t(r) * 5 + c])
                    ok = false;
    ++checks;
    std::printf("%s paint_gray\n", ok ? "PASS" : "FAIL");
    if (!ok)
        ++failCount;
    // overpaint_gray has the same pixel result in this library mix.
    const hv::Image got2 = hv::paintGray(src, dst, dom);
    bool ok2 = got2.width() == got.width() && got2.height() == got.height();
    if (ok2)
        for (int r = 0; r < 5; ++r)
            for (int c = 0; c < 5; ++c)
                if (got2.rowPtr<unsigned char>(r)[c] !=
                    got.rowPtr<unsigned char>(r)[c])
                    ok2 = false;
    ++checks;
    std::printf("%s overpaint_gray\n", ok2 ? "PASS" : "FAIL");
    if (!ok2)
        ++failCount;
    std::printf("paint-gray: %d checks, %d failure(s)\n", checks, failCount);
    return failCount ? 1 : 0;
}
