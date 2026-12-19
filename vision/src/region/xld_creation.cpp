#include "xld_creation.h"

#include <cmath>
#include <stdexcept>

namespace hv {

XldCont genContourPolygonXld(const std::vector<double>& rows,
                             const std::vector<double>& columns)
{
    if (rows.size() != columns.size())
        throw std::invalid_argument("gen_contour_polygon_xld: tuple size mismatch");
    XldCont c;
    c.reserve(rows.size());
    for (size_t i = 0; i < rows.size(); ++i)
        c.push_back(static_cast<float>(columns[i]),
                    static_cast<float>(rows[i]));
    return c;
}

XldCont genCrossContourXld(double row, double column, double size,
                           double angle)
{
    const double h = size * 0.5;
    const double s = std::sin(angle);
    const double co = std::cos(angle);
    // v1 沿“顺时针旋转后的列方向”，v2 沿“顺时针旋转后的行方向”。
    const double v1r = -s * h;
    const double v1c = co * h;
    const double v2r = co * h;
    const double v2c = s * h;
    XldCont c;
    c.reserve(5);
    c.push_back(static_cast<float>(column + v1c),
                static_cast<float>(row + v1r));
    c.push_back(static_cast<float>(column - v1c),
                static_cast<float>(row - v1r));
    c.push_back(static_cast<float>(column), static_cast<float>(row));
    c.push_back(static_cast<float>(column + v2c),
                static_cast<float>(row + v2r));
    c.push_back(static_cast<float>(column - v2c),
                static_cast<float>(row - v2r));
    return c;
}

XldCont genRectangle2ContourXld(double row, double column, double phi,
                                double length1, double length2)
{
    const double co = std::cos(phi);
    const double si = std::sin(phi);
    auto add = [&](XldCont& c, double x, double y) {
        // 在 (x=col, y=row) 平面按 -phi 旋转。
        const double xr = x * co + y * si;
        const double yr = -x * si + y * co;
        c.push_back(static_cast<float>(column + xr),
                    static_cast<float>(row + yr));
    };
    XldCont c;
    c.reserve(5);
    add(c, length1, -length2);
    add(c, -length1, -length2);
    add(c, -length1, length2);
    add(c, length1, length2);
    add(c, length1, -length2);
    c.setClosed(true);
    return c;
}

XldCont genCircleContourXld(double row, double column, double radius,
                            double startPhi, double endPhi,
                            const std::string& pointOrder, double resolution)
{
    const double pi = 3.14159265358979323846;
    if (radius <= 0.0)
        throw std::invalid_argument("gen_circle_contour_xld: radius <= 0");
    if (resolution <= 0.0)
        throw std::invalid_argument(
            "gen_circle_contour_xld: resolution <= 0");
    const bool positive = pointOrder != "negative";
    const double dir = positive ? 1.0 : -1.0;
    // 相邻点最大欧氏距离给定；圆周步长由弦长公式反推。
    double s = resolution / (2.0 * radius);
    if (s > 1.0)
        s = 1.0;
    const double step = 2.0 * std::asin(s);
    double endAdj = endPhi;
    if (positive)
    {
        while (endAdj - startPhi < 0.0)
            endAdj += 2.0 * pi;
    }
    else
    {
        while (startPhi - endAdj < 0.0)
            endAdj -= 2.0 * pi;
    }
    const double span = positive ? (endAdj - startPhi) : (startPhi - endAdj);
    const int nSeg = span > 0.0 ? int(std::ceil(span / step)) : 0;
    XldCont c;
    c.reserve(size_t(nSeg + 1));
    for (int k = 0; k < nSeg; ++k)
    {
        const double a = startPhi + dir * k * step;
        c.push_back(static_cast<float>(column + radius * std::cos(a)),
                    static_cast<float>(row - radius * std::sin(a)));
    }
    c.push_back(static_cast<float>(column + radius * std::cos(endAdj)),
                static_cast<float>(row - radius * std::sin(endAdj)));
    if (nSeg == 0 ||
        (c.x(0) == c.x(c.size() - 1) && c.y(0) == c.y(c.size() - 1)))
        c.setClosed(true);
    return c;
}

} // namespace hv
