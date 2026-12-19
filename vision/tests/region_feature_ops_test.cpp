// HALCON 20.11 独立区域特征算子回归：
//   area_holes / circularity / compactness / connect_and_holes / contlength /
//   convexity / eccentricity / euler_number / height_width_ratio /
//   moments_region_2nd（及 invar/rel_invar/3rd/central）/ orientation_region /
//   rectangularity / roundness。
#include "hv_types.h"
#include "region_features.h"
#include "region_ops.h"
#include "region_primitives.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#ifndef VISION_SOURCE_DIR
#define VISION_SOURCE_DIR "."
#endif

namespace {

int failCount = 0;
int checks = 0;

std::string dataPath(const std::string& name)
{
    return std::string(VISION_SOURCE_DIR) + "/tests/data/" + name;
}

bool near(double got, double want)
{
    return std::fabs(got - want) <= 1e-4 * std::max(1.0, std::fabs(want));
}

} // namespace

int runRegionFeatureOpsTest(int, char**)
{
    hv::Region rect = hv::Region::rectangle(10, 20, 60, 80);
    hv::Region rectHole = hv::differenceRegion(
        hv::Region::rectangle(10, 10, 60, 60),
        hv::Region::rectangle(25, 25, 45, 45));
    hv::Region lshape = hv::union1(
        {hv::Region::rectangle(10, 20, 30, 60),
         hv::Region::rectangle(30, 20, 60, 35)});

    std::ifstream in(dataPath("halcon_region_feature_ops.txt").c_str());
    if (!in)
    {
        std::printf("FAIL cannot open region feature golden\n");
        return 1;
    }
    std::string line;
    while (std::getline(in, line))
    {
        if (line.empty() || line[0] == '#')
            continue;
        std::istringstream ls(line);
        std::string regionName, op;
        if (!(ls >> regionName >> op))
            continue;
        std::vector<double> want;
        double v = 0.0;
        while (ls >> v)
            want.push_back(v);

        const hv::Region* region = nullptr;
        if (regionName == "rect")
            region = &rect;
        else if (regionName == "recthole")
            region = &rectHole;
        else if (regionName == "lshape")
            region = &lshape;
        if (!region)
        {
            std::printf("FAIL unknown region %s\n", regionName.c_str());
            ++failCount;
            continue;
        }
        const std::vector<double> got = hv::regionFeatureOperator(*region, op);
        ++checks;
        bool ok = got.size() == want.size();
        if (ok)
            for (size_t i = 0; i < got.size(); ++i)
                if (!near(got[i], want[i]))
                {
                    ok = false;
                    break;
                }
        if (!ok)
        {
            std::printf("FAIL %s %s: got %zu values, want %zu values\n",
                        regionName.c_str(), op.c_str(), got.size(), want.size());
            for (size_t i = 0; i < got.size() && i < want.size(); ++i)
                if (!near(got[i], want[i]))
                    std::printf("  [%zu] got %.12g want %.12g\n", i, got[i],
                                want[i]);
            ++failCount;
        }
    }

    std::printf("region-feature-ops: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
