// HALCON 20.11 get_contour_angle_xld / get_regress_params_xld /
// dist_rectangle2_contour_points_xld 回归。
#include "hv_types.h"
#include "contour.h"
#include "region_primitives.h"
#include "xld_more_features.h"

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
const double kPi = 3.14159265358979323846;

bool near(double got, double want)
{
    return std::fabs(got - want) <= 1e-5 * std::max(1.0, std::fabs(want));
}

void checkValues(const std::string& label, const std::vector<double>& got,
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
        std::printf("FAIL %s\n got:", label.c_str());
        for (double v : got)
            std::printf(" %.9g", v);
        if (it != golden.end())
        {
            std::printf("\n want:");
            for (double v : it->second)
                std::printf(" %.9g", v);
        }
        std::printf("\n");
        ++failCount;
    }
}

} // namespace

int runXldMoreFeaturesTest(int, char**)
{
    std::map<std::string, std::vector<double>> golden;
    {
        std::ifstream in((std::string(VISION_SOURCE_DIR) +
                          "/tests/data/halcon_xld_more_features_golden.txt")
                             .c_str());
        if (!in)
        {
            std::printf("FAIL cannot open xld_more_features golden\n");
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

    const std::vector<float> rows = {0, 0, 0, 0, 0, 1, 2, 3, 4,
                                     4, 4, 4, 4, 3, 2, 1};
    const std::vector<float> cols = {0, 1, 2, 3, 4, 4, 4, 4, 4,
                                     3, 2, 1, 0, 0, 0, 0};
    const hv::XldCont u(cols, rows);
    for (int l : {1, 2})
        for (const char* calc : {"range", "mean", "regress"})
            for (const char* mode : {"abs", "rel"})
            {
                const std::string label = std::string("angle_") + mode + "_" +
                                          calc + "_l" + std::to_string(l);
                checkValues(label,
                            hv::getContourAngleXld(u, mode, calc, l), golden);
            }

    {
        const std::vector<float> pr = {0, 0, 0, 1, 0, 2, 3, 3};
        const std::vector<float> pc = {0, 5, 2, 0, 3, 0, 3, 2};
        const hv::XldCont rc(pc, pr);
        for (int clip : {0, 1, 2})
        {
            checkValues("distrect_clip" + std::to_string(clip),
                        hv::distRectangle2ContourPointsXld(rc, clip, 0, 0, 0,
                                                           2, 1),
                        golden);
        }
        checkValues("distrect_phi0",
                    hv::distRectangle2ContourPointsXld(rc, 0, 0, 0, 0, 2, 1),
                    golden);
        checkValues("distrect_phi1p5708",
                    hv::distRectangle2ContourPointsXld(
                        rc, 0, 0, 0, 0.5 * kPi, 2, 1),
                    golden);
        checkValues("distrect_phi0p785398",
                    hv::distRectangle2ContourPointsXld(
                        rc, 0, 0, 0, 0.25 * kPi, 2, 1),
                    golden);
    }

    auto checkRegress = [&](const std::string& label,
                            const std::vector<hv::XldCont>& contours) {
        const std::vector<hv::XldRegressParams> rs =
            hv::getRegressParamsXld(contours);
        ++checks;
        if (rs.empty())
        {
            std::printf("FAIL %s no contour\n", label.c_str());
            ++failCount;
            return;
        }
        const std::vector<double> got = {
            double(rs[0].length), rs[0].nx,  rs[0].ny,    rs[0].dist,
            rs[0].fpx,            rs[0].fpy, rs[0].lpx,   rs[0].lpy,
            rs[0].mean,           rs[0].deviation};
        checkValues(label, got, golden);
    };
    {
        const hv::Region rect = hv::Region::rectangle(1, 1, 5, 10);
        checkRegress("regress_rect", hv::genContourRegionXld(rect, "center"));
        const hv::Region lshape = hv::unionRegion(
            hv::Region::rectangle(1, 1, 8, 4),
            hv::Region::rectangle(1, 1, 4, 10));
        checkRegress("regress_L", hv::genContourRegionXld(lshape, "center"));
    }

    std::printf("xld-more-features: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
