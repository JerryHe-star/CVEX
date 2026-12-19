// HALCON 20.11 投影变换生成/点变换回归。
#include "projective_transforms.h"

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

bool near(double a, double b)
{
    return std::fabs(a - b) <= 1e-6 * std::max(1.0, std::fabs(b));
}

void check(const std::string& label, const std::vector<double>& got,
           const std::map<std::string, std::vector<double>>& golden)
{
    ++checks;
    auto it = golden.find(label);
    bool ok = it != golden.end() && it->second.size() == got.size();
    if (ok)
        for (size_t i = 0; i < got.size(); ++i)
            if (!near(got[i], it->second[i]))
                ok = false;
    if (!ok)
    {
        std::printf("FAIL %s\n", label.c_str());
        ++failCount;
    }
}

} // namespace

int runProjectiveTransformsTest(int, char**)
{
    std::map<std::string, std::vector<double>> golden;
    {
        std::ifstream in((std::string(VISION_SOURCE_DIR) +
                          "/tests/data/halcon_projective_golden.txt")
                             .c_str());
        if (!in)
        {
            std::printf("FAIL cannot open projective golden\n");
            return 1;
        }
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
    }
    const std::vector<double> h1 = {1, 0.2, 1, 0.05, 1, 0.3, 0.001, 0.002, 1};
    const std::vector<double> h2 = {1, 0.2, 1, 0.05, 1, 0.3, 0.001, 0.002, -1};
    const std::vector<double> h3 = {1, 0.2, 1, 0.05, 1, 0.3, 0, 0, 1};
    const std::vector<double> h4 = {-1, -0.2, -1, -0.05, -1, -0.3, -0.001,
                                    -0.002, -1};
    const std::vector<double> h5 = {2, 0.4, 2, 0.1, 2, 0.6, 0.002, 0.004, 2};
    const std::vector<double> px = {0, 0, 10, 10};
    const std::vector<double> py = {0, 10, 0, 10};
    auto makeQ = [&](const std::vector<double>& h, std::vector<double>& qx,
                     std::vector<double>& qy) {
        for (size_t i = 0; i < px.size(); ++i)
        {
            const double w = h[6] * px[i] + h[7] * py[i] + h[8];
            qx.push_back((h[0] * px[i] + h[1] * py[i] + h[2]) / w);
            qy.push_back((h[3] * px[i] + h[4] * py[i] + h[5]) / w);
        }
    };
    const std::vector<std::vector<double>> hs = {h1, h2, h3, h4, h5};
    for (size_t k = 0; k < hs.size(); ++k)
    {
        std::vector<double> qx, qy;
        makeQ(hs[k], qx, qy);
        for (const char* method : {"dlt", "normalized_dlt"})
        {
            const std::string label = "h" + std::to_string(k + 1) + "_" +
                                      method;
            check(label,
                  hv::vectorToProjHomMat2d(px, py, qx, qy, method), golden);
        }
    }
    {
        const hv::ProjectiveTransPoint2dResult r =
            hv::projectiveTransPoint2d(h1, {1, 2, 0}, {2, 3, 1}, {1, 2, 1});
        check("pt2d_qx", r.qx, golden);
        check("pt2d_qy", r.qy, golden);
        check("pt2d_qw", r.qw, golden);
    }
    {
        const hv::ProjectiveTransPixelResult r =
            hv::projectiveTransPixel(h1, {1, 2}, {2, 3});
        check("pixel_row", r.rowTrans, golden);
        check("pixel_col", r.colTrans, golden);
    }

    std::printf("projective-transforms: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
