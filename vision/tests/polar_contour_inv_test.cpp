// HALCON 20.11 polar_trans_contour_xld_inv 回归。
#include "polar_contour.h"
#include "hv_types.h"

#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#ifndef VISION_SOURCE_DIR
#define VISION_SOURCE_DIR "."
#endif

namespace {

int failCount = 0;
int checks = 0;

} // namespace

int runPolarContourInvTest(int, char**)
{
    std::vector<std::pair<double, double>> want;
    std::ifstream in((std::string(VISION_SOURCE_DIR) +
                      "/tests/data/halcon_polar_contour_inv_golden.txt")
                         .c_str());
    if (!in)
    {
        std::printf("FAIL cannot open polar contour inverse golden\n");
        return 1;
    }
    std::string line;
    while (std::getline(in, line))
    {
        if (line.empty() || line[0] == '#')
            continue;
        std::istringstream ls(line);
        double r = 0.0, c = 0.0;
        if (ls >> r >> c)
            want.emplace_back(r, c);
    }
    hv::XldCont c({0.0f, 100.0f}, {50.0f, 50.0f}, false);
    const std::vector<hv::XldCont> got = hv::polarTransContourXldInv(
        {c}, 0.0, 0.0, -1.5707963267948966, 0.0, 5.0, 15.0, 101, 101, 512,
        512);
    bool ok = got.size() == 1 && got[0].size() == 2 && want.size() == 2;
    if (ok)
        for (int i = 0; i < 2; ++i)
        {
            const auto p = got[0].toPoints()[size_t(i)];
            if (std::fabs(p.y - want[size_t(i)].first) > 1e-3 ||
                std::fabs(p.x - want[size_t(i)].second) > 1e-3)
                ok = false;
        }
    ++checks;
    std::printf("%s polar_trans_contour_xld_inv\n", ok ? "PASS" : "FAIL");
    if (!ok)
        ++failCount;
    std::printf("polar-contour-inv: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
