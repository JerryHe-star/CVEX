// HALCON 20.11 Image/Features + Image/Creation 回归。
#include "hv_types.h"
#include "image_ops.h"
#include "region_ops.h"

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
    return std::fabs(got - want) <= 1e-5 * std::max(1.0, std::fabs(want));
}

std::string dataPath(const std::string& name)
{
    return std::string(VISION_SOURCE_DIR) + "/tests/data/" + name;
}

std::vector<double> imageValues(const hv::Image& img)
{
    std::vector<double> v;
    v.reserve(size_t(img.width()) * size_t(img.height()));
    for (int r = 0; r < img.height(); ++r)
        for (int c = 0; c < img.width(); ++c)
        {
            if (img.type() == hv::PixelType::Byte)
                v.push_back(double(img.rowPtr<unsigned char>(r)[c]));
            else if (img.type() == hv::PixelType::UInt2)
                v.push_back(double(img.rowPtr<uint16_t>(r)[c]));
            else if (img.type() == hv::PixelType::Float)
                v.push_back(double(img.rowPtr<float>(r)[c]));
            else
                throw std::invalid_argument("imageValues: unsupported type");
        }
    return v;
}

void check(const std::string& label, const std::vector<double>& got,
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
    bool ok = got.size() == want.size();
    if (ok)
        for (size_t i = 0; i < got.size(); ++i)
            if (!near(got[i], want[i]))
            {
                ok = false;
                break;
            }
    if (!ok)
    {
        std::printf("FAIL %s: got %zu want %zu\n", label.c_str(), got.size(),
                    want.size());
        for (size_t i = 0; i < got.size() && i < want.size(); ++i)
            if (!near(got[i], want[i]))
                std::printf("  [%zu] got %.12g want %.12g\n", i, got[i],
                            want[i]);
        ++failCount;
    }
}

} // namespace

int runImageFeaturesTest(int, char**)
{
    std::ifstream in(dataPath("halcon_image_features_golden.txt").c_str());
    if (!in)
    {
        std::printf("FAIL cannot open image features golden\n");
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

    hv::Image img = hv::Image::create(hv::PixelType::Byte, 16, 16, false);
    for (int r = 0; r < 16; ++r)
        for (int c = 0; c < 16; ++c)
            img.rowPtr<unsigned char>(r)[c] =
                (unsigned char)((r * 17 + c * 5 + 3) % 256);
    hv::Image rimg = hv::Image::create(hv::PixelType::Float, 16, 16, false);
    for (int r = 0; r < 16; ++r)
        for (int c = 0; c < 16; ++c)
            rimg.rowPtr<float>(r)[c] =
                float(0.25 + double((r * 7 + c * 3) % 29) * 0.37);
    const hv::Region reg = hv::union1(
        {hv::Region::rectangle(2, 3, 10, 12),
         hv::Region::rectangle(10, 3, 14, 8)});
    const hv::Region sparse = hv::union1(
        {hv::Region::rectangle(2, 5, 2, 6),
         hv::Region::rectangle(5, 5, 5, 6)});

    check("gray_histo_abs_q1", hv::grayHistoAbs(img, reg, 1.0), golden);
    check("gray_histo_abs_q5", hv::grayHistoAbs(img, reg, 5.0), golden);
    check("gray_histo_abs_q2.5", hv::grayHistoAbs(img, reg, 2.5), golden);
    {
        const hv::GrayHistoRangeResult r =
            hv::grayHistoRange(img, reg, 10.9, 200.9, 7);
        check("gray_histo_range_byte", r.histo, golden);
        check("gray_histo_range_byte_binsize", {r.binSize}, golden);
    }
    {
        const hv::GrayHistoRangeResult r =
            hv::grayHistoRange(rimg, reg, 0.5, 7.25, 5);
        check("gray_histo_range_real", r.histo, golden);
        check("gray_histo_range_real_binsize", {r.binSize}, golden);
    }
    {
        const hv::GrayProjectionsResult r =
            hv::grayProjections(img, reg, "simple");
        check("gray_projections_simple_hor", r.horizontal, golden);
        check("gray_projections_simple_ver", r.vertical, golden);
        const hv::GrayProjectionsResult s =
            hv::grayProjections(img, sparse, "simple");
        check("gray_projections_sparse_simple_hor", s.horizontal, golden);
        check("gray_projections_sparse_simple_ver", s.vertical, golden);
    }
    {
        const hv::AreaCenterGrayResult r = hv::areaCenterGray(img, reg);
        check("area_center_gray", {r.area, r.row, r.column}, golden);
    }
    {
        const hv::EllipticAxisGrayResult r = hv::ellipticAxisGray(img, reg);
        check("elliptic_axis_gray", {r.ra, r.rb, r.phi}, golden);
    }
    {
        const hv::EntropyGrayResult r = hv::entropyGray(img, reg);
        check("entropy_gray", {r.entropy, r.anisotropy}, golden);
    }
    {
        const hv::MomentsGrayPlaneResult r =
            hv::momentsGrayPlane(img, reg);
        check("moments_gray_plane",
              {r.mRow, r.mCol, r.alpha, r.beta, r.mean}, golden);
    }
    check("plane_deviation", {hv::planeDeviation(img, reg)}, golden);

    {
        hv::Image out = hv::genImageSurfaceFirstOrder(
            hv::PixelType::Float, 0.5, -1.25, 3.0, 2.0, 1.0, 4, 3);
        check("gen_image_surface_first_order_real", imageValues(out), golden);
        out = hv::genImageSurfaceFirstOrder(
            hv::PixelType::Byte, 0.5, -1.25, 3.0, 2.0, 1.0, 4, 3);
        check("gen_image_surface_first_order_byte", imageValues(out), golden);
    }
    {
        hv::Image out = hv::genImageSurfaceSecondOrder(
            hv::PixelType::Float, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 4,
            3);
        check("gen_image_surface_second_delta", imageValues(out), golden);
        out = hv::genImageSurfaceSecondOrder(
            hv::PixelType::Float, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 4,
            3);
        check("gen_image_surface_second_epsilon", imageValues(out), golden);
        out = hv::genImageSurfaceSecondOrder(
            hv::PixelType::Float, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 4,
            3);
        check("gen_image_surface_second_zeta", imageValues(out), golden);
        out = hv::genImageSurfaceSecondOrder(
            hv::PixelType::Float, 0.2, -0.1, 1.0, 0.01, -0.02, 0.03, 2.0, 1.0,
            4, 3);
        check("gen_image_surface_second_all", imageValues(out), golden);
    }
    {
        const hv::Image out = hv::regionToMean({reg}, img);
        check("region_to_mean_byte", imageValues(out), golden);
        hv::Image half = hv::Image::create(hv::PixelType::Byte, 2, 1, false);
        half.rowPtr<unsigned char>(0)[0] = 0;
        half.rowPtr<unsigned char>(0)[1] = 1;
        const hv::Region halfReg = hv::Region::rectangle(0, 0, 0, 1);
        const hv::Image outHalf = hv::regionToMean({halfReg}, half);
        check("region_to_mean_half_byte", imageValues(outHalf), golden);
    }

    std::printf("image-features: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
