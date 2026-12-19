// HALCON 20.11 zoom_image_size / rotate_image 回归。
#include "hv_types.h"
#include "image_rotate.h"
#include "zoom_image.h"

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
        std::printf("FAIL %s got %dx%d\n", label.c_str(), img.width(),
                    img.height());
        for (int r = 0; r < img.height(); ++r)
        {
            std::printf("  ");
            for (int c = 0; c < img.width(); ++c)
                std::printf(" %g", double(img.rowPtr<uint8_t>(r)[c]));
            std::printf("\n");
        }
        if (it != golden.end())
        {
            std::printf(" want %dx%d\n", it->second.w, it->second.h);
            for (int r = 0; r < it->second.h; ++r)
            {
                std::printf("  ");
                for (int c = 0; c < it->second.w; ++c)
                    std::printf(" %g",
                                it->second.v[size_t(r) * it->second.w + c]);
                std::printf("\n");
            }
        }
        ++failCount;
    }
}

} // namespace

int runImageTransformsTest(int, char**)
{
    std::map<std::string, GoldenImage> golden;
    {
        std::ifstream in((std::string(VISION_SOURCE_DIR) +
                          "/tests/data/halcon_image_transforms_golden.txt")
                             .c_str());
        if (!in)
        {
            std::printf("FAIL cannot open image transforms golden\n");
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
    hv::Image img = hv::Image::create(hv::PixelType::Byte, 4, 4, false);
    for (int r = 0; r < 4; ++r)
        for (int c = 0; c < 4; ++c)
            img.rowPtr<uint8_t>(r)[c] = uint8_t(r * 4 + c);

    checkImage("zoom_8x8_nn",
               hv::zoomImageSize(img, 8, 8, "nearest_neighbor"), golden);
    checkImage("zoom_8x8_bilinear",
               hv::zoomImageSize(img, 8, 8, "bilinear"), golden);
    checkImage("zoom_8x8_constant",
               hv::zoomImageSize(img, 8, 8, "constant"), golden);
    checkImage("zoom_2x2_bilinear",
               hv::zoomImageSize(img, 2, 2, "bilinear"), golden);

    checkImage("rotate_90_nn", hv::rotateImage(img, 90, "nearest_neighbor"),
               golden);
    checkImage("rotate_180_nn",
               hv::rotateImage(img, 180, "nearest_neighbor"), golden);
    checkImage("rotate_270_nn",
               hv::rotateImage(img, 270, "nearest_neighbor"), golden);
    checkImage("rotate_45_bilinear", hv::rotateImage(img, 45, "bilinear"),
               golden);
    checkImage("rotate_45_constant", hv::rotateImage(img, 45, "constant"),
               golden);

    std::printf("image-transforms: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
