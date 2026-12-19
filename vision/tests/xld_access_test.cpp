// XLD Access / 点云特征回归：
//   get_contour_xld / contour_point_num_xld / test_closed_xld /
//   smallest_rectangle1_xld / area_center_points_xld / circularity_xld /
//   compactness_xld vs HALCON 20.11 probe_xld_access。
#include "xld_access.h"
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

bool loadContour(const std::string& name, hv::XldCont& contour,
                 std::vector<float>& rows, std::vector<float>& cols)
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
    contour = hv::XldCont(cols, rows, false);
    return true;
}

bool close(double got, double want, double tol = 1e-5)
{
    return std::fabs(got - want) <= tol * std::max(1.0, std::fabs(want));
}

} // namespace

int runXldAccessTest(int, char**)
{
    const char* names[] = {"open", "closed", "circle"};
    std::vector<hv::XldCont> contours;
    std::vector<std::vector<float>> allRows, allCols;
    for (const char* name : names)
    {
        hv::XldCont c;
        std::vector<float> rows, cols;
        const std::string file =
            std::string("halcon_xld_") + name + ".points.txt";
        if (!loadContour(file, c, rows, cols))
        {
            std::printf("FAIL cannot load %s\n", file.c_str());
            return 1;
        }
        contours.push_back(c);
        allRows.push_back(rows);
        allCols.push_back(cols);
    }

    // get_contour_xld
    {
        const auto pts = hv::getContourXldPoints(contours);
        ++checks;
        bool ok = pts.size() == 3;
        for (size_t i = 0; i < pts.size() && ok; ++i)
        {
            if (pts[i].rows.size() != allRows[i].size() ||
                pts[i].columns.size() != allCols[i].size())
            {
                ok = false;
                break;
            }
            for (size_t k = 0; k < pts[i].rows.size(); ++k)
                if (pts[i].rows[k] != allRows[i][k] ||
                    pts[i].columns[k] != allCols[i][k])
                {
                    ok = false;
                    break;
                }
        }
        if (!ok)
        {
            std::printf("FAIL get_contour_xld points\n");
            ++failCount;
        }
    }

    const std::vector<int> nums = hv::contourPointNumXld(contours);
    const std::vector<int> closed = hv::testClosedXld(contours);
    const auto rects = hv::smallestRectangle1Xld(contours);
    const auto centers = hv::areaCenterPointsXld(contours);
    const std::vector<double> circ = hv::circularityXld(contours);
    const std::vector<double> compact = hv::compactnessXld(contours);

    std::ifstream in(dataPath("xld_access_golden.txt").c_str());
    if (!in)
    {
        std::printf("FAIL cannot open xld_access_golden.txt\n");
        return 1;
    }
    std::string line;
    while (std::getline(in, line))
    {
        if (line.empty() || line[0] == '#')
            continue;
        std::istringstream ls(line);
        std::string name, op;
        if (!(ls >> name >> op))
            continue;
        std::vector<double> want;
        double v = 0.0;
        while (ls >> v)
            want.push_back(v);
        size_t idx = 3;
        for (size_t i = 0; i < 3; ++i)
            if (name == names[i])
                idx = i;
        if (idx == 3)
        {
            std::printf("FAIL unknown contour %s\n", name.c_str());
            ++failCount;
            continue;
        }
        ++checks;
        bool ok = true;
        if (op == "num")
            ok = want.size() == 1 && nums[idx] == (int)want[0];
        else if (op == "closed")
            ok = want.size() == 1 && closed[idx] == (int)want[0];
        else if (op == "rect1")
            ok = want.size() == 4 && close(rects[idx].row1, want[0]) &&
                 close(rects[idx].column1, want[1]) &&
                 close(rects[idx].row2, want[2]) &&
                 close(rects[idx].column2, want[3]);
        else if (op == "points")
            ok = want.size() == 3 && close(centers[idx].area, want[0]) &&
                 close(centers[idx].row, want[1]) &&
                 close(centers[idx].column, want[2]);
        else if (op == "circularity")
            ok = want.size() == 1 && close(circ[idx], want[0]);
        else if (op == "compactness")
            ok = want.size() == 1 && close(compact[idx], want[0]);
        else
            ok = false;
        if (!ok)
        {
            std::printf("FAIL %s %s\n", name.c_str(), op.c_str());
            ++failCount;
        }
    }

    // Empty input is still defined for these access/feature operators.
    {
        ++checks;
        const std::vector<hv::XldCont> empty;
        if (!hv::contourPointNumXld(empty).empty() ||
            !hv::testClosedXld(empty).empty() ||
            !hv::smallestRectangle1Xld(empty).empty() ||
            !hv::areaCenterPointsXld(empty).empty() ||
            !hv::circularityXld(empty).empty() ||
            !hv::compactnessXld(empty).empty())
        {
            std::printf("FAIL empty contour handling\n");
            ++failCount;
        }
    }

    std::printf("xld-access: %d checks, %d failure(s)\n", checks, failCount);
    return failCount ? 1 : 0;
}
