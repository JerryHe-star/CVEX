// HALCON 20.11 affine_trans_image / affine_trans_image_size 回归。
#include "hv_types.h"
#include "affine_image.h"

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

int runAffineImageTest(int, char**)
{
    std::map<std::string, GoldenImage> golden;
    {
        std::ifstream in((std::string(VISION_SOURCE_DIR) +
                          "/tests/data/halcon_affine_image_golden.txt")
                             .c_str());
        if (!in)
        {
            std::printf("FAIL cannot open affine image golden\n");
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

    const std::vector<double> identity = {1, 0, 0, 0, 1, 0};
    const std::vector<double> rowShift = {1, 0, 1, 0, 1, 0};
    const std::vector<double> colShift = {1, 0, 0, 0, 1, 1};
    const std::vector<double> rowHalf = {1, 0, 0.5, 0, 1, 0};
    const std::vector<double> scale2 = {2, 0, 0, 0, 2, 0};
    const std::vector<double> rot90 = {0, -1, 0, 1, 0, 0};

    checkImage("affine_identity_nn",
               hv::affineTransImage(img, identity, "nearest_neighbor", false),
               golden);
    checkImage("affine_identity_bilinear",
               hv::affineTransImage(img, identity, "bilinear", false), golden);
    checkImage("affine_row1_a0_nn",
               hv::affineTransImage(img, rowShift, "nearest_neighbor", false),
               golden);
    checkImage("affine_row1_a1_nn",
               hv::affineTransImage(img, rowShift, "nearest_neighbor", true),
               golden);
    checkImage("affine_col1_a0_nn",
               hv::affineTransImage(img, colShift, "nearest_neighbor", false),
               golden);
    checkImage("affine_col1_a1_nn",
               hv::affineTransImage(img, colShift, "nearest_neighbor", true),
               golden);
    checkImage("affine_rowhalf_a0_nn",
               hv::affineTransImage(img, rowHalf, "nearest_neighbor", false),
               golden);
    checkImage("affine_rowhalf_a0_bilinear",
               hv::affineTransImage(img, rowHalf, "bilinear", false), golden);
    checkImage("affine_rowhalf_a1_nn",
               hv::affineTransImage(img, rowHalf, "nearest_neighbor", true),
               golden);
    checkImage("affine_rowhalf_a1_bilinear",
               hv::affineTransImage(img, rowHalf, "bilinear", true), golden);
    checkImage("affine_scale2_a0_nn",
               hv::affineTransImage(img, scale2, "nearest_neighbor", false),
               golden);
    checkImage("affine_scale2_a0_bilinear",
               hv::affineTransImage(img, scale2, "bilinear", false), golden);
    checkImage("affine_scale2_a1_nn",
               hv::affineTransImage(img, scale2, "nearest_neighbor", true),
               golden);
    checkImage("affine_scale2_a1_bilinear",
               hv::affineTransImage(img, scale2, "bilinear", true), golden);
    checkImage("affine_rot90_a0_nn",
               hv::affineTransImage(img, rot90, "nearest_neighbor", false),
               golden);

    checkImage("affine_size_id4_nn",
               hv::affineTransImageSize(img, identity, "nearest_neighbor", 4,
                                        4),
               golden);
    checkImage("affine_size_id4_bilinear",
               hv::affineTransImageSize(img, identity, "bilinear", 4, 4),
               golden);
    checkImage("affine_size_id5x4_nn",
               hv::affineTransImageSize(img, identity, "nearest_neighbor", 5,
                                        4),
               golden);
    checkImage("affine_size_id5x4_bilinear",
               hv::affineTransImageSize(img, identity, "bilinear", 5, 4),
               golden);
    checkImage("affine_size_rowshift_nn",
               hv::affineTransImageSize(img, rowShift, "nearest_neighbor", 5,
                                        4),
               golden);
    checkImage("affine_size_rowshift_bilinear",
               hv::affineTransImageSize(img, rowShift, "bilinear", 5, 4),
               golden);
    checkImage("affine_size_scale2_8_nn",
               hv::affineTransImageSize(img, scale2, "nearest_neighbor", 8, 8),
               golden);
    checkImage("affine_size_scale2_8_bilinear",
               hv::affineTransImageSize(img, scale2, "bilinear", 8, 8),
               golden);
    checkImage("affine_size_scale2_6_nn",
               hv::affineTransImageSize(img, scale2, "nearest_neighbor", 6, 6),
               golden);
    checkImage("affine_size_scale2_6_bilinear",
               hv::affineTransImageSize(img, scale2, "bilinear", 6, 6),
               golden);

    std::printf("affine-image: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
