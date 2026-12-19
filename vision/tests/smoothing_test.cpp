// HALCON 20.11 Filters/Smoothing 5 个矩形核算子回归。
#include "hv_types.h"
#include "smoothing_ops.h"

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
            v.push_back(double(img.rowPtr<unsigned char>(r)[c]));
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

int runSmoothingTest(int, char**)
{
    std::ifstream in(dataPath("halcon_smoothing_golden.txt").c_str());
    if (!in)
    {
        std::printf("FAIL cannot open smoothing golden\n");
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

    hv::Image img = hv::Image::create(hv::PixelType::Byte, 6, 6, false);
    for (int r = 0; r < 6; ++r)
        for (int c = 0; c < 6; ++c)
            img.rowPtr<unsigned char>(r)[c] = (unsigned char)(r * 6 + c);

    check("median_rect_3x3", imageValues(hv::medianRect(img, 3, 3)),
          golden);
    check("rank_rect_3x3_r1", imageValues(hv::rankRect(img, 3, 3, 1)),
          golden);
    check("rank_rect_3x3_r5", imageValues(hv::rankRect(img, 3, 3, 5)),
          golden);
    check("rank_rect_3x3_r9", imageValues(hv::rankRect(img, 3, 3, 9)),
          golden);
    check("sigma_image_3x3_s1",
          imageValues(hv::sigmaImage(img, 3, 3, 1.0)), golden);
    check("sigma_image_3x3_s2",
          imageValues(hv::sigmaImage(img, 3, 3, 2.0)), golden);
    check("mean_sp_3x3_5_30",
          imageValues(hv::meanSp(img, 3, 3, 5, 30)), golden);
    check("eliminate_sp_3x3_5_30",
          imageValues(hv::eliminateSp(img, 3, 3, 5, 30)), golden);
    {
        hv::Image img3 = hv::Image::create(hv::PixelType::Byte, 5, 5, false);
        for (int r = 0; r < 5; ++r)
            for (int c = 0; c < 5; ++c)
                img3.rowPtr<unsigned char>(r)[c] = 100;
        img3.rowPtr<unsigned char>(1)[1] = 1;
        img3.rowPtr<unsigned char>(1)[2] = 2;
        img3.rowPtr<unsigned char>(1)[3] = 3;
        img3.rowPtr<unsigned char>(2)[1] = 4;
        img3.rowPtr<unsigned char>(2)[2] = 0;
        img3.rowPtr<unsigned char>(2)[3] = 5;
        img3.rowPtr<unsigned char>(3)[1] = 6;
        img3.rowPtr<unsigned char>(3)[2] = 7;
        img3.rowPtr<unsigned char>(3)[3] = 250;
        check("eliminate_sp_mean_vs_median",
              imageValues(hv::eliminateSp(img3, 3, 3, 1, 255)), golden);
        const int b[9] = {200, 0, 200, 10, 20, 30, 40, 50, 60};
        hv::Image img4 = hv::Image::create(hv::PixelType::Byte, 3, 3, false);
        for (int i = 0; i < 9; ++i)
            img4.rowPtr<unsigned char>(i / 3)[i % 3] = (unsigned char)b[i];
        check("eliminate_sp_border_probe",
              imageValues(hv::eliminateSp(img4, 3, 3, 1, 255)), golden);
        const int f[9] = {100, 100, 100, 100, 0, 100, 100, 100, 100};
        hv::Image img5 = hv::Image::create(hv::PixelType::Byte, 3, 3, false);
        for (int i = 0; i < 9; ++i)
            img5.rowPtr<unsigned char>(i / 3)[i % 3] = (unsigned char)f[i];
        check("eliminate_sp_flat_probe",
              imageValues(hv::eliminateSp(img5, 3, 3, 1, 255)), golden);
    }

    std::printf("smoothing: %d checks, %d failure(s)\n", checks, failCount);
    return failCount ? 1 : 0;
}
