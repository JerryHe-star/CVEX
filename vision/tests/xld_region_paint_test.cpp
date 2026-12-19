// XLD 圆生成 + XLD→区域转换 + get_region_convex + paint/overpaint_region 回归。
#include "image_ops.h"
#include "hv_types.h"
#include "region_creation.h"
#include "region_primitives.h"
#include "xld_access.h"
#include "xld_creation.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#ifndef VISION_SOURCE_DIR
#define VISION_SOURCE_DIR "."
#endif

namespace {

int failCount = 0;
int checks = 0;
const double kPi = 3.14159265358979323846;

std::string dataPath(const std::string& name)
{
    return std::string(VISION_SOURCE_DIR) + "/tests/data/" + name;
}

bool near(double got, double want, double tol = 1e-4)
{
    return std::fabs(got - want) <= tol * std::max(1.0, std::fabs(want));
}

void expect(bool ok, const std::string& msg)
{
    ++checks;
    if (!ok)
    {
        std::printf("FAIL %s\n", msg.c_str());
        ++failCount;
    }
}

// HALCON circle point dump: first line "n=<n> closed=<0/1>", then row col.
bool readCircleDump(const std::string& name, int& n, int& closed,
                    std::vector<float>& rows, std::vector<float>& cols)
{
    std::ifstream in(dataPath(name).c_str());
    if (!in)
        return false;
    std::string ntag, ctag;
    if (!(in >> ntag >> ctag))
        return false;
    if (ntag.rfind("n=", 0) != 0 || ctag.rfind("closed=", 0) != 0)
        return false;
    n = std::stoi(ntag.substr(2));
    closed = std::stoi(ctag.substr(7));
    rows.clear();
    cols.clear();
    float r = 0.0f, c = 0.0f;
    while (in >> r >> c)
    {
        rows.push_back(r);
        cols.push_back(c);
    }
    return (int)rows.size() == n;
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

bool readMask(const std::string& name, int& w, int& h,
              std::vector<int>& values)
{
    std::ifstream in(dataPath(name).c_str());
    if (!in)
        return false;
    if (!(in >> w >> h))
        return false;
    values.assign(size_t(w) * h, 0);
    for (size_t i = 0; i < values.size(); ++i)
        if (!(in >> values[i]))
            return false;
    return true;
}

bool compareMask(const hv::Region& region, const std::string& file, int width,
                 int height)
{
    int w = 0, h = 0;
    std::vector<int> want;
    if (!readMask(file, w, h, want) || w != width || h != height)
        return false;
    if (region.empty())
        return false;
    const cv::Mat got = region.toMask(width, height, 1);
    for (int y = 0; y < height; ++y)
        for (int x = 0; x < width; ++x)
            if (got.ptr<uint8_t>()[y * width + x] !=
                want[size_t(y) * width + x])
                return false;
    return true;
}

bool readImageDump(const std::string& name, int& w, int& h,
                   std::vector<int>& values)
{
    std::ifstream in(dataPath(name).c_str());
    if (!in)
        return false;
    std::string type;
    if (!(in >> w >> h >> type) || type != "byte")
        return false;
    values.assign(size_t(w) * h, 0);
    for (size_t i = 0; i < values.size(); ++i)
        if (!(in >> values[i]))
            return false;
    return true;
}

bool comparePainted(const hv::Image& got, const std::string& file, int width,
                    int height)
{
    int w = 0, h = 0;
    std::vector<int> want;
    if (!readImageDump(file, w, h, want) || w != width || h != height ||
        got.width() != width || got.height() != height)
        return false;
    if (got.type() != hv::PixelType::Byte)
        return false;
    for (int y = 0; y < height; ++y)
        for (int x = 0; x < width; ++x)
            if (got.plane0().ptr<uint8_t>(y)[x] !=
                want[size_t(y) * width + x])
                return false;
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

} // namespace

int runXldRegionPaintTest(int, char**)
{
    // ---- gen_circle_contour_xld ----
    struct CircleCase
    {
        const char* file;
        double row, col, radius, start, end, res;
        const char* order;
    };
    const CircleCase cases[] = {
        {"halcon_ce_c_full_p05.txt", 10, 10, 5, 0, 2 * kPi, 0.5, "positive"},
        {"halcon_ce_c_arc_p05.txt", 10, 10, 5, 0, kPi / 2, 0.5, "positive"},
        {"halcon_ce_c_arc_n05.txt", 10, 10, 5, 0, kPi / 2, 0.5, "negative"},
        {"halcon_ce_c_arc2_p1.txt", 10, 10, 5, kPi / 2, kPi, 1.0, "positive"},
        {"halcon_ce_c_full_n05.txt", 10, 10, 5, 0, 2 * kPi, 0.5, "negative"},
        {"halcon_ce_c_frac.txt", 10, 10, 3.7, -0.3, 2.4, 0.2, "positive"}};
    for (const CircleCase& tc : cases)
    {
        int n = 0, closed = -1;
        std::vector<float> rows, cols;
        if (!readCircleDump(tc.file, n, closed, rows, cols))
        {
            std::printf("FAIL cannot read %s\n", tc.file);
            return 1;
        }
        const hv::XldCont c = hv::genCircleContourXld(
            tc.row, tc.col, tc.radius, tc.start, tc.end, tc.order, tc.res);
        bool ok = (int)c.size() == n;
        if (ok)
            for (int i = 0; i < n; ++i)
                if (!near(c.y(i), rows[i]) || !near(c.x(i), cols[i]))
                {
                    ok = false;
                    break;
                }
        if (ok)
            ok = hv::testClosedXld({c})[0] == closed;
        expect(ok, std::string("gen_circle_contour_xld ") + tc.file);
    }

    // ---- gen_region_contour_xld / polygon_xld ----
    const hv::XldCont circle =
        hv::genCircleContourXld(5.0, 5.0, 4.0, 0.0, 2 * kPi, "positive", 0.5);
    expect(compareMask(hv::genRegionContourXld(circle, "filled"),
                       "halcon_regxldconv_contour_filled.txt", 12, 10),
           "gen_region_contour_xld filled");
    expect(compareMask(hv::genRegionContourXld(circle, "margin"),
                       "halcon_regxldconv_contour_margin.txt", 12, 10),
           "gen_region_contour_xld margin");

    std::vector<float> polyRows, polyCols;
    if (!readPoints("halcon_regxldconv_polygon.points.txt", polyRows, polyCols))
    {
        std::printf("FAIL cannot read polygon points\n");
        return 1;
    }
    const hv::XldCont poly = contourFromPoints(polyRows, polyCols);
    expect(compareMask(hv::genRegionPolygonXld(poly, "filled"),
                       "halcon_regxldconv_polygon_filled.txt", 12, 10),
           "gen_region_polygon_xld filled");
    expect(compareMask(hv::genRegionPolygonXld(poly, "margin"),
                       "halcon_regxldconv_polygon_margin.txt", 12, 10),
           "gen_region_polygon_xld margin");

    std::vector<float> rhRows, rhCols;
    if (!readPoints("halcon_regxldconv_roundhalf.points.txt", rhRows, rhCols))
    {
        std::printf("FAIL cannot read rounding points\n");
        return 1;
    }
    expect(compareMask(
               hv::genRegionPolygonXld(contourFromPoints(rhRows, rhCols),
                                       "filled"),
               "halcon_regxldconv_roundhalf.txt", 12, 10),
           "gen_region_polygon_xld rounding .5");

    // ---- get_region_convex ----
    {
        const hv::Region filled = hv::genRegionPolygonXld(poly, "filled");
        const auto verts = hv::regionConvexHullVertices(filled);
        std::vector<int> rows, cols;
        for (const auto& v : verts)
        {
            rows.push_back(v.first);
            cols.push_back(v.second);
        }
        if (!verts.empty())
        {
            rows.push_back(verts.front().first);
            cols.push_back(verts.front().second);
        }
        std::ifstream in(dataPath("halcon_regxldconv_convex.txt").c_str());
        std::string first;
        std::getline(in, first);
        const int n = std::stoi(first.substr(2));
        std::vector<int> wantR, wantC;
        int r = 0, c = 0;
        while (in >> r >> c)
        {
            wantR.push_back(r);
            wantC.push_back(c);
        }
        expect((int)rows.size() == n && rows == wantR && cols == wantC,
               "get_region_convex vertices/order");
    }
    // Load and compare HALCON get_region_convex for a rectangle (also
    // verifies the top-right start / reversed traversal convention).
    for (const auto& tc :
         {std::pair<const char*, hv::Region>{
             "halcon_regxldconv_rect_convex.txt",
             hv::Region::rectangle(2, 3, 5, 7)}})
    {
        const auto verts = hv::regionConvexHullVertices(tc.second);
        std::vector<int> rows, cols;
        for (const auto& v : verts)
        {
            rows.push_back(v.first);
            cols.push_back(v.second);
        }
        if (!verts.empty())
        {
            rows.push_back(verts.front().first);
            cols.push_back(verts.front().second);
        }
        std::ifstream in(dataPath(tc.first).c_str());
        std::string first;
        std::getline(in, first);
        const int n = std::stoi(first.substr(2));
        std::vector<int> wantR, wantC;
        int r = 0, c = 0;
        while (in >> r >> c)
        {
            wantR.push_back(r);
            wantC.push_back(c);
        }
        expect((int)rows.size() == n && rows == wantR && cols == wantC,
               tc.first);
    }

    // ---- paint_region / overpaint_region (via library) ----
    {
        hv::Image img = hv::Image::create(hv::PixelType::Byte, 8, 8, true);
        img.plane0().setTo(cv::Scalar(10));
        const hv::Region region = hv::Region::rectangle(2, 2, 5, 6);
        expect(comparePainted(hv::paintRegion(img, region, 100.7, "fill"),
                              "halcon_paint_fill.txt", 8, 8),
               "paint_region fill");
        expect(comparePainted(hv::paintRegion(img, region, 100.7, "margin"),
                              "halcon_paint_margin.txt", 8, 8),
               "paint_region margin");
        expect(comparePainted(hv::paintRegion(img, region, 100.7, "fill"),
                              "halcon_overpaint_fill.txt", 8, 8),
               "overpaint_region fill");
        expect(comparePainted(hv::paintRegion(img, region, 100.7, "margin"),
                              "halcon_overpaint_margin.txt", 8, 8),
               "overpaint_region margin");
    }

    std::printf("xld-region-paint: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
