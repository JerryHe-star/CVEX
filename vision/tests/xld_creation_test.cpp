// XLD Creation（polygon/cross/rectangle2）与属性访问回归。
#include "xld_access.h"
#include "xld_creation.h"
#include "hv_types.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <functional>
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

bool readPoints(const std::string& name, std::vector<float>& rows,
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

bool readValues(const std::string& name, std::vector<float>& values)
{
    std::ifstream in(dataPath(name).c_str());
    if (!in)
        return false;
    std::string first;
    if (!std::getline(in, first) || first.rfind("n=", 0) != 0)
        return false;
    values.clear();
    float v = 0.0f;
    while (in >> v)
        values.push_back(v);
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

bool close(double a, double b, double tol = 1e-5)
{
    return std::fabs(a - b) <= tol * std::max(1.0, std::fabs(b));
}

void compareContour(const hv::XldCont& got, const std::string& file,
                    int expectedClosed)
{
    ++checks;
    std::vector<float> rows, cols;
    if (!readPoints(file, rows, cols))
    {
        std::printf("FAIL cannot read %s\n", file.c_str());
        ++failCount;
        return;
    }
    if (got.size() != rows.size())
    {
        std::printf("FAIL %s: count %zu want %zu\n", file.c_str(), got.size(),
                    rows.size());
        ++failCount;
        return;
    }
    for (size_t i = 0; i < rows.size(); ++i)
    {
        if (!close(got.y(i), rows[i]) || !close(got.x(i), cols[i]))
        {
            std::printf("FAIL %s: point %zu got (%.9g,%.9g) want (%.9g,%.9g)\n",
                        file.c_str(), i, double(got.y(i)), double(got.x(i)),
                        double(rows[i]), double(cols[i]));
            ++failCount;
            return;
        }
    }
    if (hv::testClosedXld({got})[0] != expectedClosed)
    {
        std::printf("FAIL %s: closed flag\n", file.c_str());
        ++failCount;
    }
}

void expectThrow(const char* name, const std::function<void()>& fn)
{
    ++checks;
    try
    {
        fn();
        std::printf("FAIL %s: expected exception\n", name);
        ++failCount;
    }
    catch (const std::exception&)
    {
    }
}

} // namespace

int runXldCreationTest(int, char**)
{
    // gen_contour_polygon_xld
    compareContour(hv::genContourPolygonXld({2, 2, 6, 8}, {2, 8, 5, 1}),
                   "halcon_xld_poly.points.txt", 0);

    // gen_cross_contour_xld
    const double angles[] = {0.0, 0.5, 1.0};
    for (int i = 0; i < 3; ++i)
    {
        const std::string file =
            "halcon_xld_cross" + std::to_string(i) + ".points.txt";
        compareContour(hv::genCrossContourXld(10.0, 10.0, 4.0, angles[i]),
                       file, 0);
    }

    // gen_rectangle2_contour_xld
    for (int i = 0; i < 3; ++i)
    {
        const std::string file =
            "halcon_xld_rect" + std::to_string(i) + ".points.txt";
        compareContour(
            hv::genRectangle2ContourXld(10.0, 10.0, angles[i], 5.0, 3.0), file,
            1);
    }

    // Attribute access: reconstruct the HALCON edges_sub_pix contour
    // (points and point attributes dumped by probe_xld_attrib).
    {
        std::vector<float> rows, cols;
        if (!readPoints("halcon_xld_attr_pts.txt", rows, cols))
        {
            std::printf("FAIL cannot read attribute contour\n");
            return 1;
        }
        hv::XldCont c = contourFromPoints(rows, cols);
        const char* attrNames[] = {"angle", "response", "edge_direction"};
        for (const char* name : attrNames)
        {
            std::vector<float> values;
            const std::string file =
                std::string("halcon_xld_attr_") + name + ".txt";
            if (!readValues(file, values))
            {
                std::printf("FAIL cannot read %s\n", file.c_str());
                return 1;
            }
            c.setPointAttrib(name, values);
        }

        ++checks;
        const std::vector<std::string> names = hv::queryContourAttribsXld(c);
        if (names.size() != 3 || names[0] != "angle" ||
            names[1] != "response" || names[2] != "edge_direction")
        {
            std::printf("FAIL query_contour_attribs_xld\n");
            ++failCount;
        }
        ++checks;
        if (!hv::queryContourGlobalAttribsXld(c).empty())
        {
            std::printf("FAIL query global empty\n");
            ++failCount;
        }
        for (const char* name : attrNames)
        {
            ++checks;
            std::vector<float> want;
            readValues(std::string("halcon_xld_attr_") + name + ".txt", want);
            const std::vector<float> got = hv::getContourAttribXld(c, name);
            if (got != want)
            {
                std::printf("FAIL get_contour_attrib_xld %s\n", name);
                ++failCount;
            }
        }
        // Global attributes (synthetic; HALCON edges_sub_pix contour has none).
        c.setGlobalAttrib("regr_norm_row", {1.25});
        c.setGlobalAttrib("bright_dark", {0.5, 1.5});
        ++checks;
        const std::vector<std::string> gnames =
            hv::queryContourGlobalAttribsXld(c);
        if (gnames.size() != 2 || gnames[0] != "regr_norm_row" ||
            gnames[1] != "bright_dark")
        {
            std::printf("FAIL query global\n");
            ++failCount;
        }
        ++checks;
        const std::vector<double> gv =
            hv::getContourGlobalAttribXld(c, "bright_dark");
        if (gv.size() != 2 || gv[0] != 0.5 || gv[1] != 1.5)
        {
            std::printf("FAIL get_contour_global_attrib_xld\n");
            ++failCount;
        }
        expectThrow("missing attrib", [&] {
            hv::getContourAttribXld(c, "missing");
        });
        expectThrow("missing global attrib", [&] {
            hv::getContourGlobalAttribXld(c, "missing");
        });
    }

    std::printf("xld-create: %d checks, %d failure(s)\n", checks, failCount);
    return failCount ? 1 : 0;
}
