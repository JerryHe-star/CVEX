// HALCON 20.11 get_grayval_interpolated / get_grayval_contour_xld 回归。
#include "hv_types.h"
#include "image_interpolation.h"
#include "xld_creation.h"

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
    return std::fabs(got - want) <= 2e-4 * std::max(1.0, std::fabs(want));
}

bool readGolden(const std::string& path,
                std::map<std::string, std::vector<double>>& golden)
{
    std::ifstream in(path.c_str());
    if (!in)
        return false;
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
        std::string tok;
        while (ls >> tok)
        {
            if (tok.rfind("n=", 0) == 0)
                continue;
            v.push_back(std::stod(tok));
        }
        golden[label] = v;
    }
    return true;
}

void checkValues(const std::string& label, const std::vector<double>& got,
                 const std::map<std::string, std::vector<double>>& golden)
{
    ++checks;
    auto it = golden.find(label);
    if (it == golden.end() || it->second.size() != got.size())
    {
        std::printf("FAIL %s size\n", label.c_str());
        ++failCount;
        return;
    }
    for (size_t i = 0; i < got.size(); ++i)
    {
        ++checks;
        if (!near(got[i], it->second[i]))
        {
            std::printf("FAIL %s[%zu] got %.12g want %.12g\n", label.c_str(),
                        i, got[i], it->second[i]);
            ++failCount;
        }
    }
}

hv::Image makeImage()
{
    hv::Image img = hv::Image::create(hv::PixelType::Byte, 8, 8, false);
    for (int r = 0; r < 8; ++r)
        for (int c = 0; c < 8; ++c)
            img.rowPtr<uint8_t>(r)[c] =
                (uint8_t)((r * 37 + c * 17 + 5) % 256);
    return img;
}

} // namespace

int runGrayvalInterpolationTest(int, char**)
{
    const std::string path = std::string(VISION_SOURCE_DIR) +
                             "/tests/data/halcon_grayval_interpolated_golden.txt";
    std::map<std::string, std::vector<double>> golden;
    if (!readGolden(path, golden))
    {
        std::printf("FAIL cannot open grayval golden\n");
        return 1;
    }
    const hv::Image img = makeImage();
    const std::vector<double> rows = {1.3, 3.8, 5.1, 0.2, 7.4, 0.0,
                                      7.0, 0.49, 6.51, 7.49, 0.0, 3.3};
    const std::vector<double> cols = {2.7, 4.2, 5.9, 7.4, 0.2, 0.0,
                                      7.0, 7.0, 0.0, 7.49, 7.0, 3.3};
    for (const char* interp : {"bilinear", "bicubic", "bicubic_clipped"})
        checkValues(interp,
                    hv::grayvalInterpolatedList(img, rows, cols, interp),
                    golden);

    const hv::XldCont contour = hv::genContourPolygonXld(
        {0.0, 1.3, 3.8, 5.1, 7.0}, {0.0, 2.7, 4.2, 5.9, 7.0});
    for (const char* interp : {"bilinear", "bicubic", "bicubic_clipped"})
        checkValues(std::string("contour_") + interp,
                    hv::grayvalContourXld(img, {contour}, interp), golden);

    std::printf("grayval-interpolation: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
