// HALCON 20.11 fit_surface_first_order / fit_surface_second_order 回归。
#include "hv_types.h"
#include "fit_surface.h"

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
    return std::fabs(got - want) >= 0.0 &&
           std::fabs(got - want) <= 1e-3 * std::max(1.0, std::fabs(want));
}

void check(const std::string& label, const std::vector<double>& got,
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
        if (!near(got[i], it->second[i]))
        {
            std::printf("FAIL %s[%zu] got %.12g want %.12g\n", label.c_str(),
                        i, got[i], it->second[i]);
            ++failCount;
            return;
        }
}

hv::Image makeImage(bool secondOrder, bool outlier)
{
    hv::Image img = hv::Image::create(hv::PixelType::Float, 7, 7, false);
    for (int r = 0; r < 7; ++r)
        for (int c = 0; c < 7; ++c)
        {
            const double dr = r - 3.0, dc = c - 3.0;
            double v = secondOrder
                           ? 2.0 * dr * dr + 4.0 * dr * dc + 5.0 * dc * dc +
                                 7.0 * dr + 11.0 * dc + 13.0
                           : 2.0 * dr + 3.0 * dc + 10.0;
            if (outlier && r == 3 && c == 3)
                v = 10000.0;
            img.rowPtr<float>(r)[c] = float(v);
        }
    return img;
}

} // namespace

int runFitSurfaceTest(int, char**)
{
    const std::string path = std::string(VISION_SOURCE_DIR) +
                             "/tests/data/halcon_fit_surface_golden.txt";
    std::ifstream in(path.c_str());
    if (!in)
    {
        std::printf("FAIL cannot open fit_surface golden\n");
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
    const hv::Region region = hv::Region::rectangle(1, 1, 5, 5);
    for (int second = 0; second <= 1; ++second)
        for (int outlier = 0; outlier <= 1; ++outlier)
            for (const char* algo : {"regression", "huber", "tukey"})
            {
                const hv::Image img = makeImage(second != 0, outlier != 0);
                const std::string label =
                    std::string(second ? "second" : "first") + "_" +
                    (outlier ? "outlier" : "clean") + "_" + algo;
                std::vector<double> got;
                if (!second)
                {
                    const hv::FitSurfaceFirstResult r =
                        hv::fitSurfaceFirstOrder(img, region, algo, 5, 2.0);
                    got = {r.alpha, r.beta, r.gamma};
                }
                else
                {
                    const hv::FitSurfaceSecondResult r =
                        hv::fitSurfaceSecondOrder(img, region, algo, 5, 2.0);
                    got = {r.alpha, r.beta, r.gamma, r.delta, r.epsilon,
                           r.zeta};
                }
                check(label, got, golden);
            }

    std::printf("fit-surface: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
