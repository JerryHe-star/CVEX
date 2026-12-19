// HALCON 20.11 Tools/Geometry（点/线/线段/椭圆）回归。
#include "geometry.h"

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

std::string dataPath(const std::string& name)
{
    return std::string(VISION_SOURCE_DIR) + "/tests/data/" + name;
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

void checkIntersection(
    const std::string& prefix, const hv::GeometryIntersectionResult& r,
    const std::map<std::string, std::vector<double>>& golden)
{
    auto nIt = golden.find(prefix + ".n");
    auto ovIt = golden.find(prefix + ".ov");
    auto rowIt = golden.find(prefix + ".row");
    auto colIt = golden.find(prefix + ".col");
    ++checks;
    if (nIt == golden.end() || ovIt == golden.end() ||
        rowIt == golden.end() || colIt == golden.end())
    {
        std::printf("FAIL missing intersection golden %s\n", prefix.c_str());
        ++failCount;
        return;
    }
    bool ok = r.rows.size() == r.columns.size() &&
              r.rows.size() == size_t(nIt->second.empty() ? 0 : nIt->second[0]) &&
              rowIt->second.size() == r.rows.size() &&
              colIt->second.size() == r.columns.size() &&
              (r.isOverlapping ? 1.0 : 0.0) == ovIt->second[0];
    if (ok)
        for (size_t i = 0; i < r.rows.size(); ++i)
            if (!near(r.rows[i], rowIt->second[i]) ||
                !near(r.columns[i], colIt->second[i]))
            {
                ok = false;
                break;
            }
    if (!ok)
    {
        std::printf("FAIL %s: n=%zu ov=%d\n", prefix.c_str(), r.rows.size(),
                    r.isOverlapping ? 1 : 0);
        ++failCount;
    }
}

} // namespace

int runGeometryOpsTest(int, char**)
{
    std::ifstream in(dataPath("halcon_geometry_golden.txt").c_str());
    if (!in)
    {
        std::printf("FAIL cannot open geometry golden\n");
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

    // Intersection cases with full arrays and overlap flags.
    const std::vector<std::string> interNames = {
        "lines_cross", "lines_identical", "lines_parallel",
        "segs_cross", "segs_overlap", "segs_touch", "segs_disjoint",
        "segs_parallel", "segl_cross", "segl_cross2", "segl_overlap",
        "segl_parallel"};
    for (const std::string& name : interNames)
    {
        if (golden.find(name + ".n") == golden.end())
            continue;
        hv::GeometryIntersectionResult r;
        if (name == "lines_cross")
            r = hv::intersectionLines(0, 0, 10, 10, 0, 10, 10, 0);
        else if (name == "lines_identical")
            r = hv::intersectionLines(0, 0, 10, 10, 1, 1, 11, 11);
        else if (name == "lines_parallel")
            r = hv::intersectionLines(0, 0, 10, 0, 0, 5, 10, 5);
        else if (name == "segs_cross")
            r = hv::intersectionSegments(0, 0, 10, 10, 0, 10, 10, 0);
        else if (name == "segs_overlap")
            r = hv::intersectionSegments(0, 0, 10, 0, 5, 0, 15, 0);
        else if (name == "segs_touch")
            r = hv::intersectionSegments(0, 0, 10, 0, 10, 0, 20, 0);
        else if (name == "segs_disjoint")
            r = hv::intersectionSegments(0, 0, 10, 0, 15, 0, 20, 0);
        else if (name == "segs_parallel")
            r = hv::intersectionSegments(0, 0, 10, 0, 5, 5, 15, 5);
        else if (name == "segl_cross" || name == "segl_cross2")
            r = hv::intersectionSegmentLine(0, 0, 10, 0, 5, -5, 5, 5);
        else if (name == "segl_overlap")
            r = hv::intersectionSegmentLine(0, 0, 10, 0, 0, 0, 10, 0);
        else if (name == "segl_parallel")
            r = hv::intersectionSegmentLine(0, 0, 10, 0, 5, 5, 15, 5);
        else
            continue;
        checkIntersection(name, r, golden);
    }

    check("angle_lx_horizontal", {hv::angleLx(10, 20, 10, 30)}, golden);
    check("angle_lx_down", {hv::angleLx(10, 20, 30, 20)}, golden);
    check("angle_lx_up", {hv::angleLx(30, 20, 10, 20)}, golden);
    check("angle_lx_diag", {hv::angleLx(10, 20, 20, 30)}, golden);
    check("angle_ll_0to90", {hv::angleLl(10, 20, 20, 30, 10, 20, 30, 20)},
          golden);
    check("angle_ll_90to45", {hv::angleLl(10, 20, 30, 20, 10, 20, 20, 30)},
          golden);
    check("line_orientation_horizontal", {hv::lineOrientation(10, 20, 10, 30)},
          golden);
    check("line_orientation_vertical", {hv::lineOrientation(10, 20, 30, 20)},
          golden);
    check("line_orientation_diag", {hv::lineOrientation(10, 20, 20, 30)},
          golden);
    {
        const hv::LinePositionResult r = hv::linePosition(10, 20, 20, 30);
        check("line_position_diag", {r.rowCenter, r.colCenter, r.length, r.phi},
              golden);
    }
    check("distance_pp", {hv::distancePp(10, 20, 30, 50)}, golden);
    check("distance_pl", {hv::distancePl(10, 20, 10, 20, 30, 50)}, golden);
    check("distance_pl_origin_xaxis", {hv::distancePl(0, 0, 0, 0, 10, 0)},
          golden);
    check("distance_ps_origin_xseg", hv::distancePs(0, 0, 0, 0, 10, 0), golden);
    check("distance_ps_outside", hv::distancePs(20, 20, 0, 0, 10, 0), golden);
    check("distance_ps_between", hv::distancePs(5, 5, 0, 0, 10, 0), golden);
    check("distance_ss_parallel", hv::distanceSs(0, 0, 10, 0, 0, 5, 10, 5),
          golden);
    check("distance_ss_cross", hv::distanceSs(0, 0, 10, 0, 5, -5, 5, 5),
          golden);
    check("distance_ss_overlap", hv::distanceSs(0, 0, 10, 0, 5, 0, 15, 0),
          golden);
    check("distance_sl_parallel", hv::distanceSl(0, 0, 10, 0, 0, 5, 10, 5),
          golden);
    check("distance_sl_cross", hv::distanceSl(0, 0, 10, 0, 5, -5, 5, 5),
          golden);
    check("projection_pl", hv::projectionPl(20, 20, 0, 0, 10, 0), golden);
    check("dist_ss_disjoint_collinear",
          hv::distanceSs(0, 0, 10, 0, 15, 0, 20, 0), golden);
    check("dist_ss_touch", hv::distanceSs(0, 0, 10, 0, 10, 0, 20, 0), golden);

    // points_ellipse_0[0..2] / points_ellipse_rot[0..2]
    {
        const double angles[] = {0.0, kPi / 2.0, kPi};
        for (int i = 0; i < 3; ++i)
        {
            check("points_ellipse_0[" + std::to_string(i) + "]",
                  hv::getPointsEllipse(angles[i], 10, 20, 0.0, 5, 3), golden);
            check("points_ellipse_rot[" + std::to_string(i) + "]",
                  hv::getPointsEllipse(angles[i], 10, 20, 0.5, 5, 3), golden);
        }
    }

    // Simple intersection labels in the basic probe file.
    {
        const hv::GeometryIntersectionResult r =
            hv::intersectionLines(0, 0, 10, 10, 0, 10, 10, 0);
        check("intersection_lines_cross",
              {r.rows[0], r.columns[0], r.isOverlapping ? 1.0 : 0.0}, golden);
    }

    std::printf("geometry-ops: %d checks, %d failure(s)\n", checks, failCount);
    return failCount ? 1 : 0;
}
