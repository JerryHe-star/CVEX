// HALCON 20.11 XLD 点/矩特征（moments_xld / moments_points_xld /
// test_xld_point / select_xld_point）回归。
#include "hv_types.h"
#include "xld_creation.h"
#include "xld_features.h"
#include "xld_shape_features.h"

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

hv::XldCont rectContour(double row1, double col1, double row2, double col2)
{
    return hv::genContourPolygonXld(
        {row1, row1, row2, row2, row1},
        {col1, col2, col2, col1, col1});
}

} // namespace

int runXldPointMomentsTest(int, char**)
{
    std::string path =
        std::string(VISION_SOURCE_DIR) +
        "/tests/data/halcon_xld_point_moments_golden.txt";
    std::ifstream in(path.c_str());
    if (!in)
    {
        std::printf("FAIL cannot open XLD point/moment golden\n");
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

    const hv::XldCont rect = rectContour(10, 20, 20, 30);
    const hv::XldCont wide = rectContour(10, 20, 20, 40);
    const hv::XldCont rect2 = rectContour(30, 40, 40, 50);
    const std::vector<hv::XldCont> contours = {rect, rect2};

    {
        const hv::MomentsXldResult r = hv::momentsXld({rect})[0];
        check("moments_xld_m11", {r.m11}, golden);
        check("moments_xld_m20", {r.m20}, golden);
        check("moments_xld_m02", {r.m02}, golden);
        const hv::MomentsXldResult rp = hv::momentsPointsXld({rect})[0];
        check("moments_points_xld_m11", {rp.m11}, golden);
        check("moments_points_xld_m20", {rp.m20}, golden);
        check("moments_points_xld_m02", {rp.m02}, golden);
        const hv::MomentsXldResult rw = hv::momentsXld({wide})[0];
        check("moments_wide_m11", {rw.m11}, golden);
        check("moments_wide_m20", {rw.m20}, golden);
        check("moments_wide_m02", {rw.m02}, golden);
        const hv::MomentsXldResult rpw = hv::momentsPointsXld({wide})[0];
        check("moments_points_wide_m11", {rpw.m11}, golden);
        check("moments_points_wide_m20", {rpw.m20}, golden);
        check("moments_points_wide_m02", {rpw.m02}, golden);
    }

    check("test_xld_point_rect_multi",
          [&]() {
              std::vector<double> v;
              for (int x : hv::testXldPoint(
                       {rect}, {15, 5, 10, 10, 20}, {25, 5, 25, 20, 20}))
                  v.push_back(double(x));
              return v;
          }(),
          golden);
    check("test_xld_point_inside",
          {double(hv::testXldPoint({rect}, {15}, {25})[0])}, golden);
    check("test_xld_point_outside",
          {double(hv::testXldPoint({rect}, {5}, {5})[0])}, golden);
    check("test_xld_point_edge",
          {double(hv::testXldPoint({rect}, {10}, {25})[0])}, golden);
    check("test_xld_point_vertex",
          {double(hv::testXldPoint({rect}, {10}, {20})[0])}, golden);
    check("test_xld_point_inside2",
          {double(hv::testXldPoint({rect}, {15}, {25})[0])}, golden);
    check("test_xld_point_two_contours_one_point",
          [&]() {
              std::vector<double> v;
              for (int x : hv::testXldPoint(contours, {15}, {25}))
                  v.push_back(double(x));
              return v;
          }(),
          golden);
    check("test_xld_point_two_contours_two_points",
          [&]() {
              std::vector<double> v;
              for (int x :
                   hv::testXldPoint(contours, {15, 35}, {25, 45}))
                  v.push_back(double(x));
              return v;
          }(),
          golden);

    const std::vector<hv::XldCont> selected =
        hv::selectXldPoint(contours, 15, 25);
    check("select_xld_point_count",
          {double(selected.size())}, golden);
    ++checks;
    if (selected.size() != 1 || selected[0].size() != rect.size() ||
        selected[0].x(0) != rect.x(0) || selected[0].y(0) != rect.y(0))
    {
        std::printf("FAIL select_xld_point selected wrong contour\n");
        ++failCount;
    }

    std::printf("xld-point-moments: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
