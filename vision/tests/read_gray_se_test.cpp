// HALCON 20.11 read_gray_se 回归。
#include "gray_se_io.h"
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

int runReadGraySeTest(int, char**)
{
    int wantW = 0, wantH = 0, wantArea = 0, r1 = 0, c1 = 0, r2 = 0, c2 = 0;
    std::vector<int> vals;
    std::ifstream in((std::string(VISION_SOURCE_DIR) +
                      "/tests/data/halcon_read_gray_se_golden.txt")
                         .c_str());
    if (!in)
    {
        std::printf("FAIL cannot open read_gray_se golden\n");
        return 1;
    }
    std::string line;
    bool header = false;
    while (std::getline(in, line))
    {
        if (line.empty() || line[0] == '#')
            continue;
        std::istringstream ls(line);
        if (!header)
        {
            ls >> wantW >> wantH >> wantArea >> r1 >> c1 >> r2 >> c2;
            header = true;
        }
        else
        {
            int v = 0;
            while (ls >> v)
                vals.push_back(v);
        }
    }
    const std::string path = std::string(VISION_SOURCE_DIR) +
                             "/tests/data/test_se";
    bool ok = false;
    try
    {
        const hv::GraySe se = hv::readGraySe(path);
        const hv::BBox b = se.domain.bbox();
        ok = se.values.width() == wantW && se.values.height() == wantH &&
             se.values.type() == hv::PixelType::Byte &&
             se.domain.area() == wantArea && b.row1 == r1 &&
             b.col1 == c1 && b.row2 == r2 && b.col2 == c2 &&
             vals.size() == size_t(wantW * wantH);
        if (ok)
            for (int r = 0; r < wantH; ++r)
                for (int c = 0; c < wantW; ++c)
                    if (se.values.rowPtr<unsigned char>(r)[c] !=
                        (unsigned char)vals[size_t(r) * wantW + c])
                        ok = false;
    }
    catch (const std::exception& e)
    {
        std::printf("FAIL exception: %s\n", e.what());
    }
    ++checks;
    std::printf("%s read_gray_se\n", ok ? "PASS" : "FAIL");
    if (!ok)
        ++failCount;
    std::printf("read-gray-se: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
