// HALCON 20.11 Tools/Geometry 圆/线段/矩形交集回归。
#include "geometry.h"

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
    return std::fabs(got - want) <= 1e-6 * std::max(1.0, std::fabs(want));
}

void checkResult(
    const std::string& label, const hv::GeometryIntersectionResult& r,
    const std::map<std::string, std::vector<double>>& golden,
    bool checkOverlap = false)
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
    bool ok = want.size() == 1 + 2 * r.rows.size() &&
              size_t(want[0]) == r.rows.size() &&
              r.columns.size() == r.rows.size();
    if (ok)
        for (size_t i = 0; i < r.rows.size(); ++i)
            if (!near(r.rows[i], want[1 + 2 * i]) ||
                !near(r.columns[i], want[2 + 2 * i]))
            {
                ok = false;
                break;
            }
    if (checkOverlap && ok)
    {
        auto oit = golden.find(label + ".overlap");
        if (oit == golden.end() || oit->second.size() != 1 ||
            double(r.isOverlapping ? 1 : 0) != oit->second[0])
            ok = false;
    }
    if (!ok)
    {
        std::printf("FAIL %s n=%zu\n", label.c_str(), r.rows.size());
        ++failCount;
    }
}

void checkArea(const std::string& label, double got,
               const std::map<std::string, std::vector<double>>& golden)
{
    ++checks;
    auto it = golden.find(label);
    if (it == golden.end() || it->second.size() != 1 ||
        !near(got, it->second[0]))
    {
        std::printf("FAIL %s got %.12g\n", label.c_str(), got);
        ++failCount;
    }
}

} // namespace

int runGeometryIntersectionsTest(int, char**)
{
    std::string path = std::string(VISION_SOURCE_DIR) +
                       "/tests/data/halcon_geometry_intersections_golden.txt";
    std::ifstream in(path.c_str());
    if (!in)
    {
        std::printf("FAIL cannot open geometry intersections golden\n");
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

    checkResult("line_circle_full_row0",
                hv::intersectionLineCircle(0, -20, 0, 20, 0, 0, 10, 0,
                                           2 * kPi, "positive"),
                golden);
    checkResult("line_circle_full_row-5",
                hv::intersectionLineCircle(-5, -20, -5, 20, 0, 0, 10, 0,
                                           2 * kPi, "positive"),
                golden);
    checkResult("line_circle_arc_pos",
                hv::intersectionLineCircle(-5, -20, -5, 20, 0, 0, 10, 0,
                                           0.5 * kPi, "positive"),
                golden);
    checkResult("line_circle_arc_neg",
                hv::intersectionLineCircle(-5, -20, -5, 20, 0, 0, 10,
                                           0.5 * kPi, 0, "negative"),
                golden);
    checkResult("line_circle_miss",
                hv::intersectionLineCircle(100, -20, 100, 20, 0, 0, 10, 0,
                                           2 * kPi, "positive"),
                golden);
    checkResult("line_circle_full_neg",
                hv::intersectionLineCircle(0, -20, 0, 20, 0, 0, 10, 0,
                                           2 * kPi, "negative"),
                golden);
    checkResult("line_circle_arc_neg2",
                hv::intersectionLineCircle(-5, -20, -5, 20, 0, 0, 10,
                                           0.5 * kPi, 0, "negative"),
                golden);
    checkResult("line_circle_arc_neg_upper",
                hv::intersectionLineCircle(-5, -20, -5, 20, 0, 0, 10, kPi,
                                           0, "negative"),
                golden);
    checkResult("line_circle_arc_neg_lower",
                hv::intersectionLineCircle(5, -20, 5, 20, 0, 0, 10, 0, kPi,
                                           "negative"),
                golden);

    checkResult("segment_circle_full",
                hv::intersectionSegmentCircle(20, 0, -20, 0, 0, 0, 10, 0,
                                              2 * kPi, "positive"),
                golden);
    checkResult("segment_circle_full2",
                hv::intersectionSegmentCircle(0, 20, 0, -20, 0, 0, 10, 0,
                                              2 * kPi, "positive"),
                golden);
    checkResult("segment_circle_half",
                hv::intersectionSegmentCircle(0, 20, 0, 0, 0, 0, 10, 0,
                                              2 * kPi, "positive"),
                golden);
    checkResult("segment_circle_arc",
                hv::intersectionSegmentCircle(-5, -20, -5, 20, 0, 0, 10, 0,
                                              0.5 * kPi, "positive"),
                golden);

    checkResult("circles_two",
                hv::intersectionCircles(0, 0, 10, 0, 2 * kPi, "positive", 0,
                                        12, 10, 0, 2 * kPi, "positive"),
                golden, true);
    checkResult("circles_same",
                hv::intersectionCircles(0, 0, 10, 0, 2 * kPi, "positive", 0,
                                        0, 10, 0, 2 * kPi, "positive"),
                golden, true);
    checkResult("circles_same_arc",
                hv::intersectionCircles(0, 0, 10, 0, 2 * kPi, "positive", 0,
                                        0, 10, 0, 0.5 * kPi, "positive"),
                golden, true);
    checkResult("circles_two_arc",
                hv::intersectionCircles(0, 0, 10, 0, 2 * kPi, "positive", 0,
                                        12, 10, 0, 0.5 * kPi, "positive"),
                golden, true);
    checkResult("circles_overlap_partial",
                hv::intersectionCircles(0, 0, 10, 0, kPi, "positive", 0, 0,
                                        10, 0.5 * kPi, 1.5 * kPi,
                                        "positive"),
                golden, true);
    checkResult("circles_overlap_none",
                hv::intersectionCircles(0, 0, 10, 0, 0.5 * kPi, "positive", 0,
                                        0, 10, kPi, 1.5 * kPi, "positive"),
                golden, true);
    checkResult("circles_two_neg",
                hv::intersectionCircles(0, 0, 10, 0, 2 * kPi, "negative", 0,
                                        12, 10, 0, 2 * kPi, "negative"),
                golden, true);
    checkResult("circles_two_row12",
                hv::intersectionCircles(0, 0, 10, 0, 2 * kPi, "positive",
                                        12, 0, 10, 0, 2 * kPi, "positive"),
                golden, true);
    checkResult("circles_overlap_partial2",
                hv::intersectionCircles(0, 0, 10, 0.25 * kPi, 0.75 * kPi,
                                        "positive", 0, 0, 10, 0.5 * kPi,
                                        kPi, "positive"),
                golden, true);
    checkResult("circles_overlap_inside",
                hv::intersectionCircles(0, 0, 10, 0, kPi, "positive", 0, 0,
                                        10, 0.25 * kPi, 0.75 * kPi,
                                        "positive"),
                golden, true);

    checkArea("area_same",
              hv::areaIntersectionRectangle2(0, 0, 0, 10, 5, 0, 0, 0, 10, 5),
              golden);
    checkArea("area_shift_row5",
              hv::areaIntersectionRectangle2(0, 0, 0, 10, 5, 5, 0, 0, 10, 5),
              golden);
    checkArea("area_shift_col5",
              hv::areaIntersectionRectangle2(0, 0, 0, 10, 5, 0, 5, 0, 10, 5),
              golden);
    checkArea("area_rot90",
              hv::areaIntersectionRectangle2(0, 0, 0, 10, 5, 0, 0, 0.5 * kPi,
                                             10, 5),
              golden);
    checkArea("area_rot45",
              hv::areaIntersectionRectangle2(0, 0, 0, 10, 5, 0, 0,
                                             0.25 * kPi, 10, 5),
              golden);
    checkArea("area_disjoint",
              hv::areaIntersectionRectangle2(0, 0, 0, 10, 5, 100, 0, 0, 10, 5),
              golden);

    std::printf("geometry-intersections: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
