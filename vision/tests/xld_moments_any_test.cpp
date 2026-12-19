// HALCON 20.11 moments_any_xld / moments_any_points_xld 回归。
#include "hv_types.h"
#include "xld_moments_any.h"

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

int runXldMomentsAnyTest(int, char**)
{
    std::map<std::string, std::vector<double>> golden;
    {
        std::ifstream in((std::string(VISION_SOURCE_DIR) +
                          "/tests/data/halcon_moments_any_golden.txt")
                             .c_str());
        if (!in)
        {
            std::printf("FAIL cannot open moments_any golden\n");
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

    const hv::XldCont square(
        std::vector<float>{0, 10, 10, 0, 0},
        std::vector<float>{0, 0, 10, 10, 0});
    const hv::XldCont rect(
        std::vector<float>{0, 10, 10, 0, 0},
        std::vector<float>{0, 0, 4, 4, 0});
    const std::vector<int> P6 = {0, 1, 2, 0, 1, 2};
    const std::vector<int> Q6 = {0, 0, 0, 1, 1, 1};
    const std::vector<int> P2 = {1, 0};
    const std::vector<int> Q2 = {0, 1};
    const hv::XldMomentFrame sqArea{100, 5, 5, "negative"};
    const hv::XldMomentFrame sqPts{4, 5, 5, "negative"};
    const hv::XldMomentFrame rectArea{40, 2, 5, "negative"};
    const hv::XldMomentFrame rectPts{4, 2, 5, "negative"};
    const hv::XldMomentFrame rectCentralArea{40, 1, 2, "negative"};
    const hv::XldMomentFrame rectCentralPts{4, 1, 2, "negative"};

    check("square_any_unnormalized",
          hv::momentsAnyXld({square}, "unnormalized", {sqArea}, P6, Q6),
          golden);
    check("square_any_unnormalized_central",
          hv::momentsAnyXld({square}, "unnormalized_central", {sqArea}, P6,
                            Q6),
          golden);
    check("square_any_normalized",
          hv::momentsAnyXld({square}, "normalized", {sqArea}, P6, Q6),
          golden);
    check("square_any_central",
          hv::momentsAnyXld({square}, "central", {sqArea}, P6, Q6), golden);

    check("square_points_unnormalized",
          hv::momentsAnyPointsXld({square}, "unnormalized", {sqPts}, P6, Q6),
          golden);
    check("square_points_unnormalized_central",
          hv::momentsAnyPointsXld({square}, "unnormalized_central", {sqPts},
                                  P6, Q6),
          golden);
    check("square_points_normalized",
          hv::momentsAnyPointsXld({square}, "normalized", {sqPts}, P6, Q6),
          golden);
    check("square_points_central",
          hv::momentsAnyPointsXld({square}, "central", {sqPts}, P6, Q6),
          golden);

    check("rect_any_unnormalized",
          hv::momentsAnyXld({rect}, "unnormalized", {rectArea}, P2, Q2),
          golden);
    check("rect_any_central_1_2",
          hv::momentsAnyXld({rect}, "unnormalized_central",
                            {rectCentralArea}, P2, Q2),
          golden);
    check("rect_any_normalized",
          hv::momentsAnyXld({rect}, "normalized", {rectArea}, P2, Q2), golden);
    check("rect_points_unnormalized",
          hv::momentsAnyPointsXld({rect}, "unnormalized", {rectPts}, P2, Q2),
          golden);
    check("rect_points_central_1_2",
          hv::momentsAnyPointsXld({rect}, "unnormalized_central",
                                  {rectCentralPts}, P2, Q2),
          golden);
    check("rect_points_normalized",
          hv::momentsAnyPointsXld({rect}, "normalized", {rectPts}, P2, Q2),
          golden);

    std::printf("xld-moments-any: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
