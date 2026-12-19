// XLD 形状特征回归（HALCON probe_xld_features2）：
//   elliptic_axis_points_xld / orientation_points_xld / eccentricity_points_xld /
//   elliptic_axis_xld / eccentricity_xld / height_width_ratio_xld /
//   convexity_xld / smallest_circle_xld / diameter_xld /
//   test_self_intersection_xld。
#include "xld_shape_features.h"
#include "hv_types.h"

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

bool loadPoints(const std::string& name, std::vector<float>& rows,
                std::vector<float>& cols)
{
    std::ifstream in(dataPath(name).c_str());
    if (!in)
        return false;
    std::string first;
    if (!std::getline(in, first) || first.rfind("n=", 0) != 0)
        return false;
    rows.clear();
    cols.clear();
    float r = 0.0f, c = 0.0f;
    while (in >> r >> c)
    {
        rows.push_back(r);
        cols.push_back(c);
    }
    return true;
}

hv::XldCont contourFromPoints(const std::vector<float>& rows,
                              const std::vector<float>& cols)
{
    hv::XldCont c;
    c.reserve(rows.size());
    for (size_t i = 0; i < rows.size(); ++i)
        c.push_back(cols[i], rows[i]);
    return c;
}

bool near(double got, double want)
{
    return std::fabs(got - want) <= 1e-4 * std::max(1.0, std::fabs(want));
}

void expectVal(bool ok, const std::string& msg)
{
    ++checks;
    if (!ok)
    {
        std::printf("FAIL %s\n", msg.c_str());
        ++failCount;
    }
}

} // namespace

int runXldShapeTest(int, char**)
{
    const char* names[] = {"open", "closed", "circle", "nonconvex"};
    std::vector<hv::XldCont> contours;
    for (int i = 0; i < 3; ++i)
    {
        std::vector<float> r, c;
        if (!loadPoints(std::string("halcon_xld_") + names[i] + ".points.txt",
                        r, c))
        {
            std::printf("FAIL cannot read points %s\n", names[i]);
            return 1;
        }
        contours.push_back(contourFromPoints(r, c));
    }
    contours.push_back(contourFromPoints({2, 2, 10, 10, 6, 2},
                                         {2, 10, 10, 4, 4, 2}));

    const auto ap = hv::ellipticAxisPointsXld(contours);
    const auto orient = hv::orientationPointsXld(contours);
    const auto ep = hv::eccentricityPointsXld(contours);
    const auto ax = hv::ellipticAxisXld(contours);
    const auto ex = hv::eccentricityXld(contours);
    const auto hw = hv::heightWidthRatioXld(contours);
    const auto convex = hv::convexityXld(contours);
    const auto sc = hv::smallestCircleXld(contours);
    const auto diam = hv::diameterXld(contours);
    const auto self = hv::testSelfIntersectionXld(contours, true);

    const hv::XldCont bowtie =
        contourFromPoints({2, 2, 10, 10}, {2, 10, 2, 10});

    std::ifstream in(dataPath("xld_shape_golden.txt").c_str());
    if (!in)
    {
        std::printf("FAIL cannot open xld_shape_golden.txt\n");
        return 1;
    }
    std::string line;
    while (std::getline(in, line))
    {
        if (line.empty() || line[0] == '#')
            continue;
        std::istringstream ls(line);
        std::string name, feature;
        if (!(ls >> name >> feature))
            continue;
        std::vector<double> want;
        double v = 0.0;
        while (ls >> v)
            want.push_back(v);

        if (name == "bowtie")
        {
            if (feature == "selfintersect_false")
            {
                const auto r = hv::testSelfIntersectionXld({bowtie}, false);
                expectVal(r.size() == 1 && want.size() == 1 &&
                              r[0] == (int)want[0],
                          "bowtie self-intersection close=false");
            }
            else if (feature == "selfintersect_true")
            {
                const auto r = hv::testSelfIntersectionXld({bowtie}, true);
                expectVal(r.size() == 1 && want.size() == 1 &&
                              r[0] == (int)want[0],
                          "bowtie self-intersection close=true");
            }
            continue;
        }

        int idx = -1;
        for (int i = 0; i < 4; ++i)
            if (name == names[i])
                idx = i;
        if (idx < 0)
            continue;

        bool ok = false;
        if (feature == "axis_points" || feature == "axis_xld")
        {
            const auto& a = feature == "axis_points" ? ap[idx] : ax[idx];
            ok = want.size() == 3 && near(a.ra, want[0]) &&
                 near(a.rb, want[1]) && near(a.phi, want[2]);
        }
        else if (feature == "ecc_points")
            ok = want.size() == 1 && near(ep[idx], want[0]);
        else if (feature == "ecc_xld")
            ok = want.size() == 3 && near(ex[idx].anisometry, want[0]) &&
                 near(ex[idx].bulkiness, want[1]) &&
                 near(ex[idx].structureFactor, want[2]);
        else if (feature == "hw")
            ok = want.size() == 3 && near(hw[idx].height, want[0]) &&
                 near(hw[idx].width, want[1]) && near(hw[idx].ratio, want[2]);
        else if (feature == "convexity")
            ok = want.size() == 1 && near(convex[idx], want[0]);
        else if (feature == "orientation_points")
            ok = want.size() == 1 && near(orient[idx], want[0]);
        else if (feature == "smallest_circle")
            ok = want.size() == 3 && near(sc[idx].row, want[0]) &&
                 near(sc[idx].column, want[1]) &&
                 near(sc[idx].radius, want[2]);
        else if (feature == "diameter")
        {
            // 近圆轮廓存在多对距离仅差 1e-7 的“直径”端点；HALCON 与逐对
            // 枚举可能选择不同的一对。这里只对 circle 放宽端点、仍校验距离；
            // open/closed/nonconvex 仍逐端点校验。
            ok = want.size() == 5 && near(diam[idx].diameter, want[4]);
            if (ok && idx != 2)
                ok = near(diam[idx].row1, want[0]) &&
                     near(diam[idx].column1, want[1]) &&
                     near(diam[idx].row2, want[2]) &&
                     near(diam[idx].column2, want[3]);
        }
        else if (feature == "selfintersect")
            ok = want.size() == 1 && self[idx] == (int)want[0];
        else
            ok = false;
        expectVal(ok, name + " " + feature);
    }

    std::printf("xld-shape: %d checks, %d failure(s)\n", checks, failCount);
    return failCount ? 1 : 0;
}
