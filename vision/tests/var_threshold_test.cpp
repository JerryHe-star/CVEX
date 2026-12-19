// HALCON 20.11 var_threshold 回归。
#include "hv_types.h"
#include "var_threshold.h"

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

void checkRegion(
    const std::string& label, const hv::Region& r,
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
    std::vector<double> got;
    for (const hv::Run& run : r.runs())
    {
        got.push_back(double(run.row));
        got.push_back(double(run.cb));
        got.push_back(double(run.ce));
    }
    bool ok = want.size() == 1 + got.size() &&
              size_t(want[0]) == r.runs().size();
    if (ok)
        for (size_t i = 0; i < got.size(); ++i)
            if (got[i] != want[1 + i])
            {
                ok = false;
                break;
            }
    if (!ok)
    {
        std::printf("FAIL %s runs=%zu\n", label.c_str(), r.runs().size());
        ++failCount;
    }
}

} // namespace

int runVarThresholdTest(int, char**)
{
    std::string path = std::string(VISION_SOURCE_DIR) +
                       "/tests/data/halcon_var_threshold_golden.txt";
    std::ifstream in(path.c_str());
    if (!in)
    {
        std::printf("FAIL cannot open var_threshold golden\n");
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

    const int vals[25] = {10, 10, 10, 10, 10, 10, 20, 20, 20, 10,
                          10, 20, 100, 20, 10, 10, 20, 20, 20, 10,
                          10, 10, 10, 10, 10};
    hv::Image img = hv::Image::create(hv::PixelType::Byte, 5, 5, false);
    for (int r = 0; r < 5; ++r)
        for (int c = 0; c < 5; ++c)
            img.rowPtr<uint8_t>(r)[c] = uint8_t(vals[r * 5 + c]);

    checkRegion("var_light",
                hv::varThreshold(img, 3, 3, 0.2, 2, "light"), golden);
    checkRegion("var_dark",
                hv::varThreshold(img, 3, 3, 0.2, 2, "dark"), golden);
    checkRegion("var_equal",
                hv::varThreshold(img, 3, 3, 0.2, 2, "equal"), golden);
    checkRegion("var_not_equal",
                hv::varThreshold(img, 3, 3, 0.2, 2, "not_equal"), golden);
    checkRegion("var_neg_light",
                hv::varThreshold(img, 3, 3, -0.2, -2, "light"), golden);
    checkRegion("var_zero_light",
                hv::varThreshold(img, 3, 3, 0, 0, "light"), golden);
    checkRegion("var_even_light",
                hv::varThreshold(img, 4, 4, 0.2, 2, "light"), golden);
    checkRegion("var_abs100_light",
                hv::varThreshold(img, 3, 3, 0.2, 100, "light"), golden);

    std::printf("var-threshold: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
