// HALCON 20.11 gray_features / select_gray 回归。
#include "hv_types.h"
#include "gray_region_features.h"
#include "image_ops.h"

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
    return std::fabs(got - want) <= 1e-9 * std::max(1.0, std::fabs(want));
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
            v.push_back(std::stod(tok));
        golden[label] = v;
    }
    return true;
}

} // namespace

int runGrayFeaturesTest(int, char**)
{
    std::map<std::string, std::vector<double>> golden;
    if (!readGolden(std::string(VISION_SOURCE_DIR) +
                        "/tests/data/halcon_gray_features_golden.txt",
                    golden))
    {
        std::printf("FAIL cannot open gray feature golden\n");
        return 1;
    }
    hv::Image img = hv::Image::create(hv::PixelType::Byte, 10, 10, false);
    for (int r = 0; r < 10; ++r)
        for (int c = 0; c < 10; ++c)
            img.rowPtr<uint8_t>(r)[c] =
                uint8_t((r * 10 + c) % 256);
    const hv::Region r1 = hv::Region::rectangle(1, 1, 3, 3);
    const hv::Region r2 = hv::Region::rectangle(5, 5, 7, 7);
    const hv::Region r4 = hv::Region::rectangle(1, 1, 2, 2);
    const std::vector<hv::Region> regions = {r1, r2};

    const std::vector<std::string> oneFeatures = {
        "area", "row", "column", "ra", "rb", "phi", "min", "max",
        "median", "mean", "deviation", "plane_deviation", "anisotropy",
        "entropy", "moments_row", "moments_column", "alpha", "beta"};
    for (const std::string& f : oneFeatures)
    {
        const std::vector<double> got = hv::grayFeatures(img, regions, {f});
        auto it = golden.find(f);
        ++checks;
        if (it == golden.end() || it->second.size() != 2 ||
            !near(got[0], it->second[0]) || !near(got[1], it->second[1]))
        {
            std::printf("FAIL feature %s\n", f.c_str());
            ++failCount;
        }
    }

    ++checks;
    {
        const std::vector<double> got =
            hv::grayFeatures(img, regions, {"mean", "max", "min"});
        auto it = golden.find("multi");
        bool ok = it != golden.end() && it->second.size() == 6;
        if (ok)
            for (size_t i = 0; i < 6; ++i)
                if (!near(got[i], it->second[i]))
                    ok = false;
        if (!ok)
        {
            std::printf("FAIL multi feature order\n");
            ++failCount;
        }
    }
    ++checks;
    {
        const hv::MinMaxGrayResult mm = hv::minMaxGray(img, r4, 50.0);
        const double med = hv::grayRegionFeature(img, r4, "median");
        auto it = golden.find("median4");
        if (it == golden.end() || it->second.size() != 3 ||
            !near(med, it->second[0]) || !near(mm.min, it->second[1]) ||
            !near(mm.max, it->second[2]))
        {
            std::printf("FAIL median4\n");
            ++failCount;
        }
    }
    ++checks;
    {
        const std::vector<double> got =
            hv::grayFeatures(img, {r4}, {"mean", "median"});
        auto it = golden.find("median4_multi");
        if (it == golden.end() || it->second.size() != 2 ||
            !near(got[0], it->second[0]) || !near(got[1], it->second[1]))
        {
            std::printf("FAIL median4 multi\n");
            ++failCount;
        }
    }

    struct SelCase
    {
        const char* label;
        std::vector<std::string> features;
        std::string operation;
        std::vector<std::string> mins;
        std::vector<std::string> maxs;
    };
    const std::vector<SelCase> cases = {
        {"select_mean_50_60", {"mean"}, "and", {"50"}, {"60"}},
        {"select_mean_20_60", {"mean"}, "and", {"20"}, {"60"}},
        {"select_mean_20_70", {"mean"}, "and", {"20"}, {"70"}},
        {"select_mean_22_22", {"mean"}, "and", {"22"}, {"22"}},
        {"select_mean_22_23", {"mean"}, "and", {"22"}, {"23"}},
        {"select_or_simple", {"mean"}, "or", {"50"}, {"60"}},
        {"select_multi_or", {"mean", "max"}, "or", {"60", "30"},
         {"70", "40"}},
        {"select_multi_and", {"mean", "max"}, "and", {"60", "30"},
         {"70", "40"}},
        {"select_multi_and2", {"mean", "max"}, "and", {"20", "70"},
         {"60", "80"}},
        {"select_multi_or2", {"mean", "max"}, "or", {"20", "70"},
         {"60", "80"}},
        {"select_minmax_strings", {"mean"}, "and", {"min"}, {"max"}}};
    for (const SelCase& c : cases)
    {
        const std::vector<hv::Region> sel = hv::selectGray(
            img, regions, c.features, c.operation, c.mins, c.maxs);
        ++checks;
        auto it = golden.find(c.label);
        bool ok = it != golden.end() && it->second.size() >= 1 &&
                  int(it->second[0]) == int(sel.size());
        if (ok)
            for (size_t i = 0; i < sel.size(); ++i)
            {
                const int idx = int(it->second[1 + i]);
                if (idx < 0 || idx > 1 || !(sel[i] == (idx == 0 ? r1 : r2)))
                    ok = false;
            }
        if (!ok)
        {
            std::printf("FAIL %s\n", c.label);
            ++failCount;
        }
    }

    std::printf("gray-features: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
