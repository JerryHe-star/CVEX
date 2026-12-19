// HALCON 20.11 projective_trans_image / projective_trans_image_size 回归。
#include "hv_types.h"
#include "projective_image.h"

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
    int w = 0, h = 0;
    std::vector<double> v;
};

void checkImage(const std::string& key, const hv::Image& img,
                const std::map<std::string, GoldenImage>& golden)
{
    ++checks;
    const auto it = golden.find(key);
    bool ok = it != golden.end() && it->second.w == img.width() &&
              it->second.h == img.height() &&
              it->second.v.size() == size_t(img.width() * img.height());
    double worst = 0.0;
    if (ok)
        for (int r = 0; r < img.height(); ++r)
            for (int c = 0; c < img.width(); ++c)
            {
                const double want =
                    it->second.v[size_t(r) * img.width() + c];
                const double got = double(img.rowPtr<uint8_t>(r)[c]);
                worst = std::max(worst, std::fabs(got - want));
                if (std::fabs(got - want) > 1e-9)
                    ok = false;
            }
    std::printf("%s %s", ok ? "PASS" : "FAIL", key.c_str());
    if (!ok)
        std::printf(" (worst=%.3g)", worst);
    std::printf("\n");
    if (!ok)
        ++failCount;
}

} // namespace

int runProjectiveImageTest(int, char**)
{
    std::map<std::string, GoldenImage> golden;
    {
        std::ifstream in((std::string(VISION_SOURCE_DIR) +
                          "/tests/data/halcon_projective_image_golden.txt")
                             .c_str());
        if (!in)
        {
            std::printf("FAIL cannot open projective image golden\n");
            return 1;
        }
        std::string line;
        while (std::getline(in, line))
        {
            if (line.empty() || line[0] == '#')
                continue;
            std::istringstream ls(line);
            std::string key;
            GoldenImage g;
            if (!(ls >> key >> g.w >> g.h))
                continue;
            double x = 0.0;
            while (ls >> x)
                g.v.push_back(x);
            golden[key] = g;
        }
    }

    hv::Image img = hv::Image::create(hv::PixelType::Byte, 4, 4, false);
    for (int r = 0; r < 4; ++r)
        for (int c = 0; c < 4; ++c)
            img.rowPtr<uint8_t>(r)[c] = uint8_t(r * 4 + c);

    struct Mat
    {
        const char* name;
        double m[9];
    };
    const Mat mats[] = {
        {"id", {1, 0, 0, 0, 1, 0, 0, 0, 1}},
        {"row1", {1, 0, 1, 0, 1, 0, 0, 0, 1}},
        {"col1", {1, 0, 0, 0, 1, 1, 0, 0, 1}},
        {"scale2", {2, 0, 0, 0, 2, 0, 0, 0, 1}},
        {"warp_row", {1, 0, 0, 0, 1, 0, 0.1, 0, 1}},
        {"warp_off", {1, 0.1, 0, 0, 1, 0, 0, 0.05, 1}},
    };
    for (const Mat& mc : mats)
    {
        const std::vector<double> m(mc.m, mc.m + 9);
        for (const char* interp : {"nearest_neighbor", "bilinear"})
            for (int adapt = 0; adapt <= 1; ++adapt)
            {
                const std::string key =
                    std::string("proj_") + mc.name + "_" + interp + "_a" +
                    std::to_string(adapt);
                checkImage(
                    key,
                    hv::projectiveTransImage(img, m, interp, adapt != 0),
                    golden);
            }
    }

    struct SizeCase
    {
        const char* name;
        double m[9];
        int w, h;
    };
    const SizeCase sizes[] = {
        {"id_5x4", {1, 0, 0, 0, 1, 0, 0, 0, 1}, 5, 4},
        {"row1_5x4", {1, 0, 1, 0, 1, 0, 0, 0, 1}, 5, 4},
        {"scale2_8x8", {2, 0, 0, 0, 2, 0, 0, 0, 1}, 8, 8},
        {"scale2_6x6", {2, 0, 0, 0, 2, 0, 0, 0, 1}, 6, 6},
    };
    for (const SizeCase& sc : sizes)
    {
        const std::vector<double> m(sc.m, sc.m + 9);
        for (const char* interp : {"nearest_neighbor", "bilinear"})
        {
            const std::string key =
                std::string("proj_size_") + sc.name + "_" + interp;
            checkImage(key,
                       hv::projectiveTransImageSize(img, m, interp, sc.w,
                                                    sc.h),
                       golden);
        }
    }

    std::printf("projective-image: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
