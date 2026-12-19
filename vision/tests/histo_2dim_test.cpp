// HALCON 20.11 histo_2dim 回归。
#include "histo_2dim.h"
#include "hv_types.h"

#include <cstdio>
#include <fstream>
#include <string>
#include <vector>

namespace {

int failCount = 0;
int checks = 0;

} // namespace

int runHisto2dimTest(int, char**)
{
    hv::Image col = hv::Image::create(hv::PixelType::Byte, 3, 3, false);
    hv::Image row = hv::Image::create(hv::PixelType::Byte, 3, 3, false);
    const int cv[9] = {1, 2, 3, 4, 5, 6, 7, 8, 9};
    const int rv[9] = {9, 8, 7, 6, 5, 4, 3, 2, 1};
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c)
        {
            col.rowPtr<unsigned char>(r)[c] =
                (unsigned char)cv[r * 3 + c];
            row.rowPtr<unsigned char>(r)[c] =
                (unsigned char)rv[r * 3 + c];
        }
    const hv::Region region = hv::Region::rectangle(0, 0, 2, 2);
    const hv::Image hist = hv::histo2dim(col, row, region);
    const bool shapeOk = hist.width() == 256 && hist.height() == 256 &&
                         hist.type() == hv::PixelType::Int4;
    std::vector<std::vector<int>> expected = {
        {1, 9, 1}, {2, 8, 1}, {3, 7, 1}, {4, 6, 1}, {5, 5, 1},
        {6, 4, 1}, {7, 3, 1}, {8, 2, 1}, {9, 1, 1}};
    bool ok = shapeOk;
    int total = 0;
    for (int r = 0; r < 256; ++r)
    {
        const int* p = hist.plane0().ptr<int>(r);
        for (int c = 0; c < 256; ++c)
            total += p[c];
    }
    if (total != 9)
        ok = false;
    for (const auto& e : expected)
    {
        if (hist.plane0().ptr<int>(e[0])[e[1]] != e[2])
            ok = false;
    }
    ++checks;
    std::printf("%s histo_2dim\n", ok ? "PASS" : "FAIL");
    if (!ok)
        ++failCount;
    std::printf("histo-2dim: %d checks, %d failure(s)\n", checks, failCount);
    return failCount ? 1 : 0;
}
