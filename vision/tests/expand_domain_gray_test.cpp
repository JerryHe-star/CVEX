// HALCON 20.11 expand_domain_gray 回归。
#include "domain_ops.h"
#include "hv_types.h"
#include "region_ops.h"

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

int runExpandDomainGrayTest(int, char**)
{
    struct Want
    {
        int area = 0, r1 = 0, c1 = 0, r2 = 0, c2 = 0;
        std::vector<int> vals;
    };
    std::map<std::string, Want> golden;
    std::ifstream in((std::string(VISION_SOURCE_DIR) +
                      "/tests/data/halcon_expand_domain_gray_golden.txt")
                         .c_str());
    if (!in)
    {
        std::printf("FAIL cannot open expand_domain_gray golden\n");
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
        int v = 0;
        while (ls >> v)
            w.vals.push_back(v);
        golden[key] = w;
    }
    hv::Image rectImg = hv::Image::create(hv::PixelType::Byte, 7, 7, false);
    hv::Image lImg = hv::Image::create(hv::PixelType::Byte, 7, 7, false);
    for (int r = 0; r < 7; ++r)
        for (int c = 0; c < 7; ++c)
        {
            rectImg.rowPtr<unsigned char>(r)[c] =
                (unsigned char)(r * 7 + c);
            lImg.rowPtr<unsigned char>(r)[c] =
                (unsigned char)(r * 10 + c);
        }
    const hv::Region rectDom = hv::Region::rectangle(2, 2, 4, 4);
    const hv::Region lDom = hv::union1(
        {hv::Region::rectangle(2, 2, 2, 4),
         hv::Region::rectangle(3, 2, 4, 2)});
    struct Case
    {
        const char* key;
        const hv::Image* img;
        hv::Region dom;
        int range;
    };
    const std::vector<Case> cases = {
        {"rect1", &rectImg, rectDom, 1},
        {"rect2", &rectImg, rectDom, 2},
        {"L1", &lImg, lDom, 1}};
    for (const Case& cs : cases)
    {
        hv::Region outDom;
        const hv::Image got =
            hv::expandDomainGray(*cs.img, cs.dom, cs.range, &outDom);
        const auto it = golden.find(cs.key);
        const hv::BBox b = outDom.bbox();
        bool ok = it != golden.end() && it->second.vals.size() == 49 &&
                  outDom.area() == it->second.area &&
                  b.row1 == it->second.r1 && b.col1 == it->second.c1 &&
                  b.row2 == it->second.r2 && b.col2 == it->second.c2;
        if (ok)
            for (int r = 0; r < 7; ++r)
                for (int c = 0; c < 7; ++c)
                    if (got.rowPtr<unsigned char>(r)[c] !=
                        (unsigned char)it->second.vals[size_t(r) * 7 + c])
                        ok = false;
        ++checks;
        std::printf("%s %s\n", ok ? "PASS" : "FAIL", cs.key);
        if (!ok)
            ++failCount;
    }
    std::printf("expand-domain-gray: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
