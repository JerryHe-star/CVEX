// HALCON 20.11 char_threshold 回归。
#include "binary_threshold.h"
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

int runCharThresholdTest(int, char**)
{
    struct Want
    {
        int threshold = 0, area = 0, r1 = 0, c1 = 0, r2 = 0, c2 = 0;
    };
    std::map<std::string, Want> golden;
    std::ifstream in((std::string(VISION_SOURCE_DIR) +
                      "/tests/data/halcon_char_threshold_golden.txt")
                         .c_str());
    if (!in)
    {
        std::printf("FAIL cannot open char_threshold golden\n");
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
        if (!(ls >> key >> w.threshold >> w.area >> w.r1 >> w.c1 >> w.r2 >>
              w.c2))
            continue;
        golden[key] = w;
    }
    std::vector<int> ramp(25);
    for (int i = 0; i < 25; ++i)
        ramp[i] = i;
    const hv::Image rampImg = makeByte(5, 5, ramp);
    std::vector<int> dark(100, 200);
    for (int r = 2; r <= 4; ++r)
        for (int c = 2; c <= 4; ++c)
            dark[size_t(r) * 10 + c] = 20;
    const hv::Image darkImg = makeByte(10, 10, dark);
    const hv::Region rampRegion = hv::Region::rectangle(0, 0, 4, 4);
    const hv::Region darkRegion =
        hv::Region::rectangle(0, 0, 9, 9);
    struct Case
    {
        std::string key;
        const hv::Image* img;
        const hv::Region* histo;
        double sigma;
        double percent;
    };
    std::vector<Case> cases;
    for (double sigma : {0.0, 2.0})
        for (double pct : {50.0, 95.0})
        {
            std::string k = "ramp_s" + std::to_string(int(sigma)) + "_p" +
                            std::to_string(int(pct));
            cases.push_back({k, &rampImg, &rampRegion, sigma, pct});
        }
    for (double sigma : {0.0, 2.0})
        for (double pct : {50.0, 95.0})
        {
            std::string k = "dark_s" + std::to_string(int(sigma)) + "_p" +
                            std::to_string(int(pct));
            cases.push_back({k, &darkImg, &darkRegion, sigma, pct});
        }
    for (const Case& cs : cases)
    {
        const hv::CharThresholdResult got =
            hv::charThreshold(*cs.img, *cs.histo, cs.sigma, cs.percent);
        const auto it = golden.find(cs.key);
        const hv::BBox b = got.region.bbox();
        const bool ok = it != golden.end() &&
                        got.threshold == it->second.threshold &&
                        got.region.area() == it->second.area &&
                        b.row1 == it->second.r1 &&
                        b.col1 == it->second.c1 &&
                        b.row2 == it->second.r2 &&
                        b.col2 == it->second.c2;
        ++checks;
        std::printf("%s %s\n", ok ? "PASS" : "FAIL", cs.key.c_str());
        if (!ok)
            ++failCount;
    }
    std::printf("char-threshold: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
