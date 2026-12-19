// HALCON 20.11 polar_trans_image_ext / polar_trans_image_inv 回归。
#include "hv_types.h"
#include "polar_image.h"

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

hv::Image makeImage(const std::vector<int>& vals, int w, int h)
{
    hv::Image img = hv::Image::create(hv::PixelType::Byte, w, h, false);
    for (int r = 0; r < h; ++r)
        for (int c = 0; c < w; ++c)
            img.rowPtr<uint8_t>(r)[c] = uint8_t(vals[size_t(r) * w + c]);
    return img;
}

} // namespace

int runPolarImageTest(int, char**)
{
    std::map<std::string, GoldenImage> golden;
    {
        std::ifstream in((std::string(VISION_SOURCE_DIR) +
                          "/tests/data/halcon_polar_image_golden.txt")
                             .c_str());
        if (!in)
        {
            std::printf("FAIL cannot open polar image golden\n");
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

    std::vector<int> vals;
    for (int r = 0; r < 9; ++r)
        for (int c = 0; c < 9; ++c)
            vals.push_back(r * 9 + c);
    const hv::Image img = makeImage(vals, 9, 9);
    const double pi = 3.14159265358979323846;

    checkImage("ext_arc_nn",
               hv::polarTransImageExt(img, 4, 4, 0, pi / 2, 1, 4, 5, 4,
                                      "nearest_neighbor"),
               golden);
    checkImage("ext_arc_bilinear",
               hv::polarTransImageExt(img, 4, 4, 0, pi / 2, 1, 4, 5, 4,
                                      "bilinear"),
               golden);
    checkImage("ext_full_nn",
               hv::polarTransImageExt(img, 4, 4, 0, 2 * pi, 1, 4, 8, 2,
                                      "nearest_neighbor"),
               golden);
    checkImage("ext_out_nn",
               hv::polarTransImageExt(img, 2, 2, 0, 2 * pi, 0, 5, 4, 6,
                                      "nearest_neighbor"),
               golden);
    checkImage("ext_out_bilinear",
               hv::polarTransImageExt(img, 2, 2, 0, 2 * pi, 0, 5, 4, 6,
                                      "bilinear"),
               golden);
    checkImage("ext_desc_nn",
               hv::polarTransImageExt(img, 4, 4, 2 * pi, 0, 0, 4, 8, 5,
                                      "nearest_neighbor"),
               golden);

    std::vector<int> pvals;
    for (int r = 0; r < 5; ++r)
        for (int c = 0; c < 8; ++c)
            pvals.push_back(r * 10 + c);
    const hv::Image pimg = makeImage(pvals, 8, 5);
    checkImage("inv_full_nn",
               hv::polarTransImageInv(pimg, 4, 4, 0, 2 * pi, 1, 4, 9, 9,
                                      "nearest_neighbor"),
               golden);
    checkImage("inv_full_bilinear",
               hv::polarTransImageInv(pimg, 4, 4, 0, 2 * pi, 1, 4, 9, 9,
                                      "bilinear"),
               golden);

    std::printf("polar-image: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
