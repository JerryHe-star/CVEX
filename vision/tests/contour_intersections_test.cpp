// HALCON 20.11 intersection_*_contour_xld 回归。
#include "contour_intersections.h"
#include "hv_types.h"
#include "xld_creation.h"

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
    bool checkOverlap)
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

} // namespace

int runContourIntersectionsTest(int, char**)
{
    std::string path = std::string(VISION_SOURCE_DIR) +
                       "/tests/data/halcon_contour_intersections_golden.txt";
    std::ifstream in(path.c_str());
    if (!in)
    {
        std::printf("FAIL cannot open contour intersection golden\n");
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

    const hv::XldCont poly = hv::genContourPolygonXld(
        {0.0, 0.0, 10.0, 10.0}, {0.0, 10.0, 10.0, 0.0});
    const hv::XldCont closed = hv::genContourPolygonXld(
        {0.0, 0.0, 10.0, 10.0, 0.0}, {0.0, 10.0, 10.0, 0.0, 0.0});

    checkResult("line_poly_row5",
                hv::intersectionLineContourXld({poly}, 5, -5, 5, 15),
                golden, true);
    checkResult("line_poly_overlap",
                hv::intersectionLineContourXld({poly}, 0, -5, 0, 15),
                golden, true);
    checkResult("line_poly_miss",
                hv::intersectionLineContourXld({poly}, 15, -5, 15, 15),
                golden, true);
    checkResult("line_closed_row5",
                hv::intersectionLineContourXld({closed}, 5, -5, 5, 15),
                golden, true);
    checkResult("line_closed_row15",
                hv::intersectionLineContourXld({closed}, 15, -5, 15, 15),
                golden, true);
    checkResult("line_poly_col5",
                hv::intersectionLineContourXld({poly}, -5, 5, 15, 5),
                golden, true);

    checkResult("seg_poly_row5",
                hv::intersectionSegmentContourXld({poly}, 5, -1, 5, 4),
                golden, true);
    checkResult("seg_poly_overlap",
                hv::intersectionSegmentContourXld({poly}, 0, 2, 0, 8),
                golden, true);
    checkResult("seg_poly_degenerate",
                hv::intersectionSegmentContourXld({poly}, 5, 5, 5, 5),
                golden, true);

    checkResult("circle_poly",
                hv::intersectionCircleContourXld({poly}, 0, 0, 5, 0,
                                                 2 * kPi, "positive"),
                golden, false);
    checkResult("circle_poly_arc",
                hv::intersectionCircleContourXld({poly}, 0, 0, 5, 0,
                                                 0.5 * kPi, "positive"),
                golden, false);
    checkResult("circle_closed",
                hv::intersectionCircleContourXld({closed}, 0, 0, 5, 0,
                                                 2 * kPi, "positive"),
                golden, false);

    std::printf("contour-intersections: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
