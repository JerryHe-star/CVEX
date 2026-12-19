// HALCON 20.11 histo_to_thresh 回归。
#include "binary_threshold.h"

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

int runHistoToThreshTest(int, char**)
{
    struct Want
    {
        double sigma = 0.0;
        std::vector<int> mn, mx;
    };
    std::map<std::string, Want> golden;
    std::ifstream in((std::string(VISION_SOURCE_DIR) +
                      "/tests/data/halcon_histo_to_thresh_golden.txt")
                         .c_str());
    if (!in)
    {
        std::printf("FAIL cannot open histo_to_thresh golden\n");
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
        int nMin = 0, nMax = 0;
        if (!(ls >> key >> w.sigma >> nMin))
            continue;
        for (int i = 0; i < nMin; ++i)
        {
            int v = 0;
            ls >> v;
            w.mn.push_back(v);
        }
        if (!(ls >> nMax))
            continue;
        for (int i = 0; i < nMax; ++i)
        {
            int v = 0;
            ls >> v;
            w.mx.push_back(v);
        }
        golden[key] = w;
    }
    std::vector<double> histA(256, 0.0), histB(256, 0.0);
    histA[50] = 100;
    histA[150] = 100;
    histB[30] = 100;
    histB[100] = 60;
    histB[200] = 100;
    struct Case
    {
        const char* key;
        const std::vector<double>* hist;
    };
    const std::vector<Case> cases = {
        {"histA_s0", &histA}, {"histA_s2", &histA},
        {"histB_s0", &histB}, {"histB_s2", &histB}};
    for (const Case& cs : cases)
    {
        const Want& w = golden[cs.key];
        const hv::HistoToThreshResult got =
            hv::histoToThresh(*cs.hist, w.sigma);
        const bool ok = got.minThresholds == w.mn &&
                        got.maxThresholds == w.mx;
        ++checks;
        std::printf("%s %s\n", ok ? "PASS" : "FAIL", cs.key);
        if (!ok)
            ++failCount;
    }
    std::printf("histo-to-thresh: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
