// HALCON 20.11 gray_tophat / gray_bothat 回归。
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

int runGrayHatTest(int, char**)
{
    std::map<std::string, std::vector<int>> golden;
    std::ifstream in((std::string(VISION_SOURCE_DIR) +
                      "/tests/data/halcon_gray_hat_golden.txt")
                         .c_str());
    if (!in)
    {
        std::printf("FAIL cannot open gray_hat golden\n");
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
    hv::GraySe se;
    se.values = hv::Image::create(hv::PixelType::Byte, 3, 3, true);
    se.domain = hv::Region::rectangle(0, 0, 2, 2);
    se.anchorRow = 1;
    se.anchorCol = 1;
    struct Case
    {
        const char* key;
        bool top;
    };
    const std::vector<Case> cases = {{"top", true}, {"bottom", false}};
    for (const Case& cs : cases)
    {
        const hv::Image got =
            cs.top ? hv::grayTophat(img, se) : hv::grayBothat(img, se);
        const auto it = golden.find(cs.key);
        bool ok = it != golden.end() && it->second.size() == 25;
        if (ok)
            for (int r = 0; r < 5; ++r)
                for (int c = 0; c < 5; ++c)
                    if (got.rowPtr<unsigned char>(r)[c] !=
                        it->second[size_t(r) * 5 + c])
                        ok = false;
        ++checks;
        std::printf("%s %s\n", ok ? "PASS" : "FAIL", cs.key);
        if (!ok)
            ++failCount;
    }
    std::printf("gray-hat: %d checks, %d failure(s)\n", checks, failCount);
    return failCount ? 1 : 0;
}
