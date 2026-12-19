// HALCON 20.11 fill_interlace / bandpass_image 回归。
#include "hv_types.h"
#include "simple_filter_ops.h"

#include <algorithm>
#include <cmath>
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

struct GoldenImage
{
    int w = 0;
    int h = 0;
    std::vector<double> v;
};

bool near(double a, double b)
{
    return std::fabs(a - b) <= 1e-9 * std::max(1.0, std::fabs(b));
}

void checkImage(const std::string& label, const hv::Image& img,
                const std::map<std::string, GoldenImage>& golden)
{
    ++checks;
    auto it = golden.find(label);
    bool ok = it != golden.end() && it->second.w == img.width() &&
              it->second.h == img.height() &&
              it->second.v.size() == size_t(img.width() * img.height());
    if (ok)
        for (int r = 0; r < img.height(); ++r)
            for (int c = 0; c < img.width(); ++c)
                if (!near(double(img.rowPtr<uint8_t>(r)[c]),
                          it->second.v[size_t(r) * img.width() + c]))
                    ok = false;
    if (!ok)
    {
        std::printf("FAIL %s\n", label.c_str());
        ++failCount;
    }
}

hv::Image makeByte(const std::vector<int>& vals, int w, int h)
{
    hv::Image img = hv::Image::create(hv::PixelType::Byte, w, h, false);
    for (int r = 0; r < h; ++r)
        for (int c = 0; c < w; ++c)
            img.rowPtr<uint8_t>(r)[c] = uint8_t(vals[size_t(r * w + c)]);
    return img;
}

} // namespace

int runSimpleFilterOpsTest(int, char**)
{
    std::map<std::string, GoldenImage> golden;
    {
        std::ifstream in((std::string(VISION_SOURCE_DIR) +
                          "/tests/data/halcon_simple_filters_golden.txt")
                             .c_str());
        if (!in)
        {
            std::printf("FAIL cannot open simple filter golden\n");
            return 1;
        }
        std::string line;
        while (std::getline(in, line))
        {
            if (line.empty() || line[0] == '#')
                continue;
            std::istringstream ls(line);
            std::string label;
            GoldenImage g;
            if (!(ls >> label >> g.w >> g.h))
                continue;
            double x = 0.0;
            while (ls >> x)
                g.v.push_back(x);
            golden[label] = g;
        }
    }

    const hv::Image f6 = makeByte(
        {0, 0, 0, 0, 10, 10, 10, 10, 30, 30, 30, 30, 60, 60, 60, 60, 100,
         100, 100, 100, 150, 150, 150, 150}, 4, 6);
    for (const char* m : {"even", "odd", "rmeven", "rmodd", "switch"})
        checkImage(std::string("fill_") + m, hv::fillInterlace(f6, m),
                   golden);
    const hv::Image f4 = makeByte({0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 4, 4,
                                   4, 4}, 4, 4);
    checkImage("fill_round_even", hv::fillInterlace(f4, "even"), golden);
    checkImage("fill_round_odd", hv::fillInterlace(f4, "odd"), golden);
    const hv::Image f5 = makeByte({0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3,
                                   3, 3, 4, 4, 4, 4}, 4, 5);
    checkImage("fill_oddh_rmeven", hv::fillInterlace(f5, "rmeven"), golden);
    checkImage("fill_oddh_rmodd", hv::fillInterlace(f5, "rmodd"), golden);
    checkImage("fill_oddh_switch", hv::fillInterlace(f5, "switch"), golden);
    const hv::Image f3 = makeByte({1, 2, 3, 4, 5, 6, 7, 8, 9}, 3, 3);
    checkImage("fill_3x3_even", hv::fillInterlace(f3, "even"), golden);
    checkImage("fill_3x3_odd", hv::fillInterlace(f3, "odd"), golden);

    const hv::Image ramp = makeByte(
        {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19,
         20, 21, 22, 23, 24, 25}, 5, 5);
    checkImage("bandpass_ramp", hv::bandpassImage(ramp, "lines"), golden);
    const hv::Image spike = makeByte(
        {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 255, 0, 0, 0, 0, 0, 0, 0, 0, 0,
         0, 0, 0}, 5, 5);
    checkImage("bandpass_spike", hv::bandpassImage(spike, "lines"), golden);

    std::printf("simple-filter-ops: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
