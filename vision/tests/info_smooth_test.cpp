// HALCON 20.11 info_smooth 回归。
#include "info_smooth.h"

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

} // namespace

int runInfoSmoothTest(int, char**)
{
    struct Want
    {
        int size = 0;
        std::vector<double> coeffs;
    };
    std::map<std::string, Want> golden;
    std::ifstream in((std::string(VISION_SOURCE_DIR) +
                      "/tests/data/halcon_info_smooth_golden.txt")
                         .c_str());
    if (!in)
    {
        std::printf("FAIL cannot open info_smooth golden\n");
        return 1;
    }
    std::string line;
    while (std::getline(in, line))
    {
        if (line.empty() || line[0] == '#')
            continue;
        std::istringstream ls(line);
        std::string key;
        Want w;
        int n = 0;
        if (!(ls >> key >> w.size >> n))
            continue;
        for (int i = 0; i < n; ++i)
        {
            double v = 0.0;
            ls >> v;
            w.coeffs.push_back(v);
        }
        golden[key] = w;
    }
    struct Case
    {
        const char* key;
        const char* filter;
        double alpha;
    };
    std::vector<Case> cases;
    const char* filters[] = {"gauss", "deriche1", "deriche2", "shen"};
    const double alphas[] = {0.5, 1.0, 2.0, 5.0};
    static std::string keys[16];
    int idx = 0;
    for (const char* f : filters)
        for (double a : alphas)
        {
            keys[idx] = std::string(f) + "_" +
                        (a == 1.0 ? "1" : a == 2.0 ? "2" : a == 5.0 ? "5"
                                                                : "0.5");
            cases.push_back({keys[idx].c_str(), f, a});
            ++idx;
        }
    for (const Case& cs : cases)
    {
        const hv::InfoSmoothResult got = hv::infoSmooth(cs.filter, cs.alpha);
        const auto it = golden.find(cs.key);
        bool ok = it != golden.end() && got.size == it->second.size &&
                  got.coeffs.size() == it->second.coeffs.size();
        if (ok)
            for (size_t i = 0; i < got.coeffs.size(); ++i)
                if (std::fabs(got.coeffs[i] - it->second.coeffs[i]) > 1e-9)
                    ok = false;
        ++checks;
        std::printf("%s %s\n", ok ? "PASS" : "FAIL", cs.key);
        if (!ok)
            ++failCount;
    }
    std::printf("info-smooth: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
