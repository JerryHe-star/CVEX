// HALCON 20.11 rank_image 回归。
#include "rank_image.h"
#include "hv_types.h"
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

int runRankImageTest(int, char**)
{
    std::map<std::string, std::vector<int>> golden;
    std::ifstream in((std::string(VISION_SOURCE_DIR) +
                      "/tests/data/halcon_rank_image_golden.txt")
                         .c_str());
    if (!in)
    {
        std::printf("FAIL cannot open rank_image golden\n");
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
    const std::vector<int> vals = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10,
                                   11, 12, 20, 14, 15, 16, 17, 18,
                                   19, 21, 22, 23, 24, 25, 26};
    const hv::Image img = makeByte(5, 5, vals);
    const hv::Region mask = hv::genRectangle1(0, 0, 2, 2);
    const char* margins[] = {"mirrored", "continued", "cyclic"};
    for (int rank : {1, 5, 9})
        for (const char* margin : margins)
        {
            std::string key =
                "r" + std::to_string(rank) + "_" + margin;
            const hv::Image got = hv::rankImage(img, mask, rank, margin);
            const auto it = golden.find(key);
            bool ok = it != golden.end() &&
                      got.type() == hv::PixelType::Byte &&
                      got.width() == 5 && got.height() == 5 &&
                      it->second.size() == 25;
            if (ok)
                for (int r = 0; r < 5; ++r)
                    for (int c = 0; c < 5; ++c)
                        if (got.rowPtr<unsigned char>(r)[c] !=
                            it->second[size_t(r) * 5 + c])
                            ok = false;
            ++checks;
            std::printf("%s %s\n", ok ? "PASS" : "FAIL", key.c_str());
            if (!ok)
                ++failCount;
        }
    std::printf("rank-image: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
