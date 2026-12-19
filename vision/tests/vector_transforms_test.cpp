// HALCON 20.11 vector_* 变换矩阵生成算子回归。
#include "vector_transforms.h"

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

int runVectorTransformsTest(int, char**)
{
    std::map<std::string, std::vector<double>> golden;
    {
        std::ifstream in((std::string(VISION_SOURCE_DIR) +
                          "/tests/data/halcon_vector_transforms_golden.txt")
                             .c_str());
        if (!in)
        {
            std::printf("FAIL cannot open vector transform golden\n");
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
    const double pi = 3.14159265358979323846;
    check("angle_identity",
          hv::vectorAngleToRigid(0, 0, 0, 0, 0, 0), golden);
    check("angle_translate",
          hv::vectorAngleToRigid(0, 0, 0, 10, 20, 0), golden);
    check("angle_rotate90",
          hv::vectorAngleToRigid(0, 0, 0, 0, 0, 0.5 * pi), golden);
    check("angle_general",
          hv::vectorAngleToRigid(1, 2, 0.3, 4, 5, 0.8), golden);

    check("rigid_translate",
          hv::vectorToRigid({0, 1}, {0, 0}, {0, 1}, {1, 1}), golden);
    check("rigid_rot90",
          hv::vectorToRigid({0, 1}, {0, 0}, {0, 0}, {0, 1}), golden);
    check("rigid_3pt",
          hv::vectorToRigid({0, 1, 0}, {0, 0, 1}, {3, 2, -2},
                            {4, 5, 2}),
          golden);
    check("sim_3pt",
          hv::vectorToSimilarity({0, 1, 0}, {0, 0, 1}, {3, 2, -2},
                                 {4, 5, 2}),
          golden);
    check("sim_scale2",
          hv::vectorToSimilarity({0, 1, 0}, {0, 0, 1}, {1, 3, 1},
                                 {2, 2, 4}),
          golden);
    check("affine_3pt",
          hv::vectorToHomMat2d({0, 1, 0}, {0, 0, 1}, {3, 5, 1},
                               {4, 6, -1}),
          golden);
    check("affine_5pt",
          hv::vectorToHomMat2d({0, 1, 0, 1, 2}, {0, 0, 1, 1, -1},
                               {3, 5, 4, 6, 6}, {6, 10, 1, 5, 19}),
          golden);

    std::printf("vector-transforms: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
