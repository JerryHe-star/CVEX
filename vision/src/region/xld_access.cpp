#include "xld_access.h"

#include <cmath>
#include <stdexcept>

namespace hv {

namespace {

const double kPi = 3.14159265358979323846;

bool samePoint(float r0, float c0, float r1, float c1)
{
    return r0 == r1 && c0 == c1;
}

bool endpointClosed(const XldCont& c)
{
    return c.size() >= 2 &&
           samePoint(c.y(0), c.x(0), c.y(c.size() - 1), c.x(c.size() - 1));
}

struct PolygonMoments
{
    double area = 0.0;
    double centerRow = 0.0;
    double centerCol = 0.0;
    double perimeter = 0.0;
};

PolygonMoments polygonMoments(const XldCont& c)
{
    PolygonMoments m;
    const size_t n = c.size();
    if (n == 0)
        return m;
    for (size_t i = 0; i + 1 < n; ++i)
    {
        const double dr = double(c.y(i + 1)) - double(c.y(i));
        const double dc = double(c.x(i + 1)) - double(c.x(i));
        m.perimeter += std::sqrt(dr * dr + dc * dc);
    }
    if (n >= 2)
    {
        const double dr = double(c.y(0)) - double(c.y(n - 1));
        const double dc = double(c.x(0)) - double(c.x(n - 1));
        m.perimeter += std::sqrt(dr * dr + dc * dc);
    }
    double twiceArea = 0.0;
    double sumRow = 0.0, sumCol = 0.0;
    for (size_t i = 0; i < n; ++i)
    {
        const size_t j = (i + 1) % n;
        const double r0 = c.y(i), c0 = c.x(i);
        const double r1 = c.y(j), c1 = c.x(j);
        const double cr = c0 * r1 - c1 * r0;
        twiceArea += cr;
        sumCol += (c0 + c1) * cr;
        sumRow += (r0 + r1) * cr;
    }
    m.area = std::fabs(twiceArea) * 0.5;
    if (std::fabs(twiceArea) > 1e-15)
    {
        m.centerCol = sumCol / (3.0 * twiceArea);
        m.centerRow = sumRow / (3.0 * twiceArea);
    }
    return m;
}

float linePhi(float row0, float col0, float row1, float col1)
{
    const double dr = double(row1) - double(row0);
    const double dc = double(col1) - double(col0);
    double phi = std::atan2(dc, dr);
    phi = std::fmod(phi, kPi);
    if (phi < 0.0)
        phi += kPi;
    return float(phi);
}

} // namespace

std::vector<ContourXldPoints> getContourXldPoints(
    const std::vector<XldCont>& contours)
{
    std::vector<ContourXldPoints> out;
    out.reserve(contours.size());
    for (const XldCont& c : contours)
    {
        ContourXldPoints p;
        p.rows.resize(c.size());
        p.columns.resize(c.size());
        for (size_t i = 0; i < c.size(); ++i)
        {
            p.rows[i] = c.y(i);
            p.columns[i] = c.x(i);
        }
        out.push_back(std::move(p));
    }
    return out;
}

std::vector<int> contourPointNumXld(const std::vector<XldCont>& contours)
{
    std::vector<int> out;
    out.reserve(contours.size());
    for (const XldCont& c : contours)
        out.push_back(int(c.size()));
    return out;
}

std::vector<int> testClosedXld(const std::vector<XldCont>& contours)
{
    std::vector<int> out;
    out.reserve(contours.size());
    for (const XldCont& c : contours)
        out.push_back((c.closed() || endpointClosed(c)) ? 1 : 0);
    return out;
}

std::vector<SmallestRectangle1XldResult> smallestRectangle1Xld(
    const std::vector<XldCont>& contours)
{
    std::vector<SmallestRectangle1XldResult> out;
    out.reserve(contours.size());
    for (const XldCont& c : contours)
    {
        SmallestRectangle1XldResult r;
        if (c.size() > 0)
        {
            r.row1 = r.row2 = c.y(0);
            r.column1 = r.column2 = c.x(0);
            for (size_t i = 1; i < c.size(); ++i)
            {
                r.row1 = std::min(r.row1, double(c.y(i)));
                r.row2 = std::max(r.row2, double(c.y(i)));
                r.column1 = std::min(r.column1, double(c.x(i)));
                r.column2 = std::max(r.column2, double(c.x(i)));
            }
        }
        out.push_back(r);
    }
    return out;
}

std::vector<AreaCenterPointsXldResult> areaCenterPointsXld(
    const std::vector<XldCont>& contours)
{
    std::vector<AreaCenterPointsXldResult> out;
    out.reserve(contours.size());
    for (const XldCont& c : contours)
    {
        AreaCenterPointsXldResult r;
        size_t n = c.size();
        if (n >= 2 && endpointClosed(c))
            --n;
        if (n > 0)
        {
            double sr = 0.0, sc = 0.0;
            for (size_t i = 0; i < n; ++i)
            {
                sr += double(c.y(i));
                sc += double(c.x(i));
            }
            r.area = double(n);
            r.row = sr / double(n);
            r.column = sc / double(n);
        }
        out.push_back(r);
    }
    return out;
}

std::vector<double> circularityXld(const std::vector<XldCont>& contours)
{
    std::vector<double> out;
    out.reserve(contours.size());
    for (const XldCont& c : contours)
    {
        if (c.size() < 3)
        {
            out.push_back(0.0);
            continue;
        }
        const PolygonMoments m = polygonMoments(c);
        double maxDist = 0.0;
        for (size_t i = 0; i < c.size(); ++i)
        {
            const double dr = double(c.y(i)) - m.centerRow;
            const double dc = double(c.x(i)) - m.centerCol;
            maxDist = std::max(maxDist, std::sqrt(dr * dr + dc * dc));
        }
        out.push_back(maxDist > 0.0
                          ? m.area / (kPi * maxDist * maxDist)
                          : 0.0);
    }
    return out;
}

std::vector<double> compactnessXld(const std::vector<XldCont>& contours)
{
    std::vector<double> out;
    out.reserve(contours.size());
    for (const XldCont& c : contours)
    {
        if (c.size() < 3)
        {
            out.push_back(0.0);
            continue;
        }
        const PolygonMoments m = polygonMoments(c);
        out.push_back(m.area > 0.0
                          ? (m.perimeter * m.perimeter) /
                                (4.0 * kPi * m.area)
                          : 0.0);
    }
    return out;
}

std::vector<std::string> queryContourAttribsXld(const XldCont& contour)
{
    std::vector<std::string> out;
    for (const XldCont::PointAttrib& a : contour.pointAttribs())
        out.push_back(a.name);
    return out;
}

std::vector<std::string> queryContourGlobalAttribsXld(
    const XldCont& contour)
{
    std::vector<std::string> out;
    for (const XldCont::GlobalAttrib& a : contour.globalAttribs())
        out.push_back(a.name);
    return out;
}

std::vector<float> getContourAttribXld(const XldCont& contour,
                                       const std::string& name)
{
    const std::vector<float>* v = contour.pointAttrib(name);
    if (!v)
        throw std::invalid_argument("get_contour_attrib_xld: unknown attrib");
    return *v;
}

std::vector<double> getContourGlobalAttribXld(const XldCont& contour,
                                              const std::string& name)
{
    const std::vector<double>* v = contour.globalAttrib(name);
    if (!v)
        throw std::invalid_argument(
            "get_contour_global_attrib_xld: unknown attrib");
    return *v;
}

XldPolygonInfo getPolygonXld(const XldCont& polygon)
{
    XldPolygonInfo out;
    const size_t n = polygon.size();
    out.row.resize(n);
    out.col.resize(n);
    out.length.assign(n, 0.0f);
    out.phi.assign(n, 0.0f);
    for (size_t i = 0; i < n; ++i)
    {
        out.row[i] = polygon.y(i);
        out.col[i] = polygon.x(i);
    }
    for (size_t i = 0; i + 1 < n; ++i)
    {
        const double dr = double(polygon.y(i + 1)) - double(polygon.y(i));
        const double dc = double(polygon.x(i + 1)) - double(polygon.x(i));
        out.length[i] = float(std::sqrt(dr * dr + dc * dc));
        out.phi[i] = linePhi(polygon.y(i), polygon.x(i), polygon.y(i + 1),
                             polygon.x(i + 1));
    }
    return out;
}

XldLinesInfo getLinesXld(const XldCont& polygon)
{
    XldLinesInfo out;
    if (polygon.size() < 2)
        return out;
    const size_t m = polygon.size() - 1;
    out.beginRow.resize(m);
    out.beginCol.resize(m);
    out.endRow.resize(m);
    out.endCol.resize(m);
    out.length.resize(m);
    out.phi.resize(m);
    for (size_t i = 0; i < m; ++i)
    {
        out.beginRow[i] = polygon.y(i);
        out.beginCol[i] = polygon.x(i);
        out.endRow[i] = polygon.y(i + 1);
        out.endCol[i] = polygon.x(i + 1);
        const double dr = double(out.endRow[i]) - double(out.beginRow[i]);
        const double dc = double(out.endCol[i]) - double(out.beginCol[i]);
        out.length[i] = float(std::sqrt(dr * dr + dc * dc));
        out.phi[i] = linePhi(out.beginRow[i], out.beginCol[i],
                             out.endRow[i], out.endCol[i]);
    }
    return out;
}

} // namespace hv
