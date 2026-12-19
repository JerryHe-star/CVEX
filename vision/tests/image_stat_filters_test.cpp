// HALCON 20.11 highpass_image / deviation_image / entropy_image / lut_trans 回归。
#include "hv_types.h"
#include "image_stat_filters.h"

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

bool near(double got, double want)
{
    return std::fabs(got - want) <= 1e-6 * std::max(1.0, std::fabs(want));
}

void checkImage(const std::string& label, const hv::Image& img, int n,
                const std::map<std::string, std::vector<double>>& golden)
{
    ++checks;
    auto it = golden.find(label);
    if (it == golden.end())
    {
        std::printf("FAIL missing golden %s\n", label.c_str());
        ++failCount;
        return;
    }
    const std::vector<double>& want = it->second;
    bool ok = want.size() == size_t(n) && img.type() == hv::PixelType::Byte;
    if (ok)
        for (int r = 0; r < 5; ++r)
            for (int c = 0; c < 5; ++c)
                if (!near(img.rowPtr<uint8_t>(r)[c],
                          want[size_t(r * 5 + c)]))
                {
                    ok = false;
                    break;
                }
    if (!ok)
    {
        std::printf("FAIL %s type=%d\n", label.c_str(), int(img.type()));
        for (int r = 0; r < 5; ++r)
        {
            for (int c = 0; c < 5; ++c)
                std::printf("%s%.0f", c ? " " : "",
                            double(img.rowPtr<uint8_t>(r)[c]));
            std::printf("   want:");
            for (int c = 0; c < 5; ++c)
                std::printf("%s%.0f", c ? " " : "",
                            want.empty() ? 0.0
                                         : want[size_t(r * 5 + c)]);
            std::printf("\n");
        }
        ++failCount;
    }
}

hv::Image makeRamp()
{
    hv::Image img = hv::Image::create(hv::PixelType::Byte, 5, 5, false);
    for (int r = 0; r < 5; ++r)
        for (int c = 0; c < 5; ++c)
            img.rowPtr<uint8_t>(r)[c] = (uint8_t)(r * 5 + c);
    return img;
}

} // namespace

int runImageStatFiltersTest(int, char**)
{
    std::string path = std::string(VISION_SOURCE_DIR) +
                       "/tests/data/halcon_enhancement_filters_golden.txt";
    std::ifstream in(path.c_str());
    if (!in)
    {
        std::printf("FAIL cannot open enhancement golden\n");
        return 1;
    }
    std::map<std::string, std::vector<double>> golden;
    std::string line;
    while (std::getline(in, line))
    {
        if (line.empty() || line[0] == '#')
            continue;
        std::istringstream ls(line);
        std::string label;
        if (!(ls >> label))
            continue;
        std::vector<double> v;
        double x = 0.0;
        while (ls >> x)
            v.push_back(x);
        golden[label] = v;
    }

    const hv::Image ramp = makeRamp();
    checkImage("highpass_3x3", hv::highpassImage(ramp, 3, 3), 25, golden);
    checkImage("deviation_3x3", hv::deviationImage(ramp, 3, 3), 25, golden);
    checkImage("deviation_4x4", hv::deviationImage(ramp, 4, 4), 25, golden);
    checkImage("entropy_3x3", hv::entropyImage(ramp, 3, 3), 25, golden);
    std::vector<int> inv(256);
    for (int i = 0; i < 256; ++i)
        inv[size_t(i)] = 255 - i;
    checkImage("lut_invert", hv::lutTrans(ramp, inv), 25, golden);

    std::string ppath = std::string(VISION_SOURCE_DIR) +
                        "/tests/data/halcon_entropy_patterns_golden.txt";
    std::ifstream pin(ppath.c_str());
    if (!pin)
    {
        std::printf("FAIL cannot open entropy pattern golden\n");
        return 1;
    }
    const std::vector<std::pair<std::string, std::vector<int>>> cases = {
        {"uniform9", {1, 2, 3, 4, 5, 6, 7, 8, 9}},
        {"uniform8_dup", {1, 2, 3, 4, 5, 6, 7, 8, 8}},
        {"binary_9_0", {0, 0, 0, 0, 0, 0, 0, 0, 0}},
        {"binary_8_1", {1, 0, 0, 0, 0, 0, 0, 0, 0}},
        {"binary_7_2", {1, 1, 0, 0, 0, 0, 0, 0, 0}},
        {"binary_6_3", {1, 1, 1, 0, 0, 0, 0, 0, 0}},
        {"binary_5_4", {1, 1, 1, 1, 0, 0, 0, 0, 0}},
        {"three_3_3_3", {1, 1, 1, 2, 2, 2, 3, 3, 3}},
        {"three_5_3_1", {1, 1, 1, 1, 1, 2, 2, 2, 3}},
        {"eight_2_1", {1, 1, 2, 3, 4, 5, 6, 7, 8}}};
    std::map<std::string, double> patternGolden;
    std::string p;
    double val = 0.0;
    while (pin >> p >> val)
        patternGolden[p] = val;
    for (const auto& cs : cases)
    {
        hv::Image img = hv::Image::create(hv::PixelType::Byte, 7, 7, false);
        img.plane0().setTo(cv::Scalar(0));
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 3; ++c)
                img.rowPtr<uint8_t>(r + 2)[c + 2] =
                    (uint8_t)cs.second[size_t(r * 3 + c)];
        const hv::Image out = hv::entropyImage(img, 3, 3);
        ++checks;
        auto it = patternGolden.find(cs.first);
        if (it == patternGolden.end() ||
            !near(out.rowPtr<uint8_t>(3)[3], it->second))
        {
            std::printf("FAIL entropy pattern %s\n", cs.first.c_str());
            ++failCount;
        }
    }

    std::printf("image-stat-filters: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
