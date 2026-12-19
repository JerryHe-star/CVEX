// HALCON 20.11 Regions/Features 剩余算子回归：
//   get_region_index / select_region_point / runlength_distribution /
//   runlength_features / diameter_region。
#include "hv_types.h"
#include "region_features.h"
#include "region_ops.h"
#include "region_primitives.h"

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
    return std::fabs(got - want) <= 1e-5 * std::max(1.0, std::fabs(want));
}

std::vector<double> asDouble(const std::vector<int>& v)
{
    return std::vector<double>(v.begin(), v.end());
}

void check(const std::string& label, const std::vector<double>& got,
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
        std::printf("FAIL %s: got %zu want %zu\n", label.c_str(), got.size(),
                    want.size());
        for (size_t i = 0; i < got.size() && i < want.size(); ++i)
            if (!near(got[i], want[i]))
                std::printf("  [%zu] got %.12g want %.12g\n", i, got[i],
                            want[i]);
        ++failCount;
    }
}

hv::Region polygonFilled(std::vector<double> rows, std::vector<double> cols)
{
    return hv::genRegionPolygonFilled(rows, cols);
}

} // namespace

int runRegionMiscTest(int, char**)
{
    std::string path =
        std::string(VISION_SOURCE_DIR) + "/tests/data/halcon_region_misc_golden.txt";
    std::ifstream in(path.c_str());
    if (!in)
    {
        std::printf("FAIL cannot open region misc golden\n");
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

    const hv::Region A = hv::Region::rectangle(10, 20, 20, 30);
    const hv::Region B = hv::Region::rectangle(15, 25, 25, 35);
    const hv::Region hole = hv::Region::rectangle(13, 23, 17, 27);
    const hv::Region C = hv::differenceRegion(A, hole);
    const hv::Region L = hv::union1(
        {hv::Region::rectangle(0, 0, 5, 20),
         hv::Region::rectangle(5, 0, 15, 6)});
    const hv::Region D = hv::Region::rectangle(0, 0, 10, 20);
    const hv::Region tri = polygonFilled({0, 10, 0}, {0, 0, 15});
    const hv::Region Dv = hv::Region::rectangle(0, 0, 10, 0);
    const hv::Region p1 = hv::Region::rectangle(0, 0, 0, 0);
    const hv::Region p2 = hv::Region::rectangle(0, 0, 0, 4);
    const hv::Region p3 = hv::Region::rectangle(0, 0, 1, 1);
    const hv::Region p4 = hv::union1(
        {hv::Region::rectangle(0, 0, 0, 0),
         hv::Region::rectangle(0, 2, 0, 2)});

    {
        const std::vector<hv::Region> regs = {A, B};
        check("region_index_one_inside",
              asDouble(hv::getRegionIndex(regs, 12, 22)), golden);
        check("region_index_two_inside",
              asDouble(hv::getRegionIndex(regs, 17, 27)), golden);
        check("region_index_none",
              asDouble(hv::getRegionIndex(regs, 30, 30)), golden);
        check("select_region_point_count",
              {double(hv::selectRegionPoint(regs, 17, 27).size())}, golden);
    }
    for (const std::pair<const char*, const hv::Region*> r :
         {std::make_pair("A", &A), std::make_pair("C", &C),
          std::make_pair("L", &L)})
    {
        const hv::RunlengthDistributionResult d =
            hv::runlengthDistribution(*r.second);
        const std::string p = std::string("runlength_dist_") + r.first;
        check(p + "_fg", asDouble(d.foreground), golden);
        check(p + "_bg", asDouble(d.background), golden);
    }
    for (const std::pair<const char*, const hv::Region*> r :
         {std::make_pair("A", &A), std::make_pair("C", &C),
          std::make_pair("L", &L)})
    {
        const hv::RunlengthFeaturesResult f =
            hv::runlengthFeatures(*r.second);
        const std::string p = std::string("runlength_feat_") + r.first;
        check(p + "_nr", {double(f.numRuns)}, golden);
        check(p + "_kf", {f.kFactor}, golden);
        check(p + "_lf", {f.lFactor}, golden);
        check(p + "_ml", {f.meanLength}, golden);
        check(p + "_bytes", {double(f.bytes)}, golden);
    }
    for (const std::pair<const char*, const hv::Region*> r :
         {std::make_pair("p1", &p1), std::make_pair("p2", &p2),
          std::make_pair("p3", &p3), std::make_pair("p4", &p4)})
    {
        const hv::RunlengthFeaturesResult f =
            hv::runlengthFeatures(*r.second);
        check(std::string("runlength_feat_") + r.first + "_bytes",
              {double(f.bytes)}, golden);
    }
    for (const std::pair<const char*, const hv::Region*> r :
         {std::make_pair("A", &A), std::make_pair("C", &C),
          std::make_pair("D", &D), std::make_pair("tri", &tri),
          std::make_pair("L", &L), std::make_pair("Dv", &Dv)})
    {
        const hv::DiameterRegionResult d = hv::diameterRegion(*r.second);
        check(std::string("diameter_") + r.first,
              {double(d.row1), double(d.column1), double(d.row2),
               double(d.column2), d.diameter},
              golden);
    }

    std::printf("region-misc: %d checks, %d failure(s)\n", checks, failCount);
    return failCount ? 1 : 0;
}
