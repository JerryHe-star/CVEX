// HALCON 20.11 hom_mat3d_project 回归。
#include "hom_mat3d_project.h"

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

int runHomMat3dProjectTest(int, char**)
{
    struct Case
    {
        const char* key;
        std::vector<double> h;
        double r, c, f;
    };
    const std::vector<Case> cases = {
        {"id", {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0}, 0, 0, 100},
        {"id_pp", {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0}, 100, 200, 50},
        {"id_f1", {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0}, 100, 200, 1},
        {"tx10", {1, 0, 0, 10, 0, 1, 0, 0, 0, 0, 1, 0}, 100, 200, 50},
        {"ty10", {1, 0, 0, 0, 0, 1, 0, 10, 0, 0, 1, 0}, 100, 200, 50},
        {"tz10", {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 10}, 100, 200, 50},
        {"s2", {2, 0, 0, 0, 0, 2, 0, 0, 0, 0, 1, 0}, 0, 0, 100},
        {"rot", {0, -1, 0, 0, 1, 0, 0, 0, 0, 0, 1, 0}, 0, 0, 100},
    };
    std::ifstream in((std::string(VISION_SOURCE_DIR) +
                      "/tests/data/halcon_hom_mat3d_project_golden.txt")
                         .c_str());
    if (!in)
    {
        std::printf("FAIL cannot open hom_mat3d_project golden\n");
        return 1;
    }
    std::map<std::string, std::vector<double>> golden;
    std::string line;
    while (std::getline(in, line))
    {
        if (line.empty() || line[0] == '#')
            continue;
        const size_t colon = line.find(':');
        if (colon == std::string::npos)
            continue;
        std::string key = line.substr(0, colon);
        const size_t sp = key.find(' ');
        if (sp != std::string::npos)
            key = key.substr(0, sp);
        std::istringstream vs(line.substr(colon + 1));
        std::vector<double> vals;
        double v = 0.0;
        while (vs >> v)
            vals.push_back(v);
        golden[key] = vals;
    }
    for (const Case& cs : cases)
    {
        const std::vector<double> got =
            hv::homMat3dProject(cs.h, cs.r, cs.c, cs.f);
        const auto it = golden.find(cs.key);
        bool ok = it != golden.end() && it->second.size() == 9 &&
                  got.size() == 9;
        if (ok)
            for (size_t i = 0; i < 9; ++i)
            {
                const double want = it->second[i];
                if (std::fabs(got[i] - want) >
                    1e-8 * std::max(1.0, std::fabs(want)))
                {
                    ok = false;
                    break;
                }
            }
        ++checks;
        std::printf("%s %s\n", ok ? "PASS" : "FAIL", cs.key);
        if (!ok)
            ++failCount;
    }
    std::printf("hom-mat3d-project: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
