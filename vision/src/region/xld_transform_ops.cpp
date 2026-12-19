#include "xld_transform_ops.h"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>
#include <string>
#include <vector>

namespace hv {

namespace {

struct M3
{
    double v[9];
};

M3 parseMatrix(const std::vector<double>& m, bool projective)
{
    M3 r{};
    if (m.size() == 6)
    {
        r.v[0] = m[0];
        r.v[1] = m[1];
        r.v[2] = m[2];
        r.v[3] = m[3];
        r.v[4] = m[4];
        r.v[5] = m[5];
        r.v[6] = 0.0;
        r.v[7] = 0.0;
        r.v[8] = 1.0;
        return r;
    }
    if (m.size() == 9)
    {
        for (int i = 0; i < 9; ++i)
            r.v[i] = m[size_t(i)];
        return r;
    }
    throw std::invalid_argument(
        projective ? "projective_trans_contour_xld: matrix must have 9 values"
                   : "affine_trans_contour_xld: matrix must have 6 values");
}

XldCont selectPoints(const XldCont& src, const std::vector<size_t>& idx,
                     bool closed)
{
    std::vector<float> xs, ys;
    xs.reserve(idx.size());
    ys.reserve(idx.size());
    for (size_t i : idx)
    {
        xs.push_back(src.x(i));
        ys.push_back(src.y(i));
    }
    XldCont out = XldCont::fromArrays(xs.data(), ys.data(), xs.size(), closed);
    for (const XldCont::GlobalAttrib& a : src.globalAttribs())
        out.setGlobalAttrib(a.name, a.values);
    for (const XldCont::PointAttrib& a : src.pointAttribs())
    {
        std::vector<float> vals;
        vals.reserve(idx.size());
        for (size_t i : idx)
            if (i < a.values.size())
                vals.push_back(a.values[i]);
        if (vals.size() == idx.size())
            out.setPointAttrib(a.name, vals);
    }
    return out;
}

bool endpointsEqual(const XldCont& c)
{
    return c.size() >= 1 && c.x(0) == c.x(c.size() - 1) &&
           c.y(0) == c.y(c.size() - 1);
}

} // namespace

std::vector<XldCont> affineTransContourXld(
    const std::vector<XldCont>& contours, const std::vector<double>& homMat)
{
    const M3 m = parseMatrix(homMat, false);
    std::vector<XldCont> out;
    out.reserve(contours.size());
    for (const XldCont& c : contours)
    {
        XldCont t = c;
        for (size_t i = 0; i < c.size(); ++i)
        {
            // HALCON affine_trans_contour_xld uses pixel coordinates:
            // transform (r+0.5,c+0.5), then subtract 0.5.
            const double r = double(c.y(i)) + 0.5;
            const double cc = double(c.x(i)) + 0.5;
            const double nr = m.v[0] * r + m.v[1] * cc + m.v[2] - 0.5;
            const double nc = m.v[3] * r + m.v[4] * cc + m.v[5] - 0.5;
            t.xData()[i] = float(nc);
            t.yData()[i] = float(nr);
        }
        out.push_back(std::move(t));
    }
    return out;
}

std::vector<XldCont> affineTransPolygonXld(
    const std::vector<XldCont>& contours, const std::vector<double>& homMat)
{
    return affineTransContourXld(contours, homMat);
}

std::vector<XldCont> projectiveTransContourXld(
    const std::vector<XldCont>& contours, const std::vector<double>& homMat)
{
    const M3 m = parseMatrix(homMat, true);
    std::vector<XldCont> out;
    out.reserve(contours.size());
    for (const XldCont& c : contours)
    {
        XldCont t = c;
        for (size_t i = 0; i < c.size(); ++i)
        {
            const double r = double(c.y(i)) + 0.5;
            const double cc = double(c.x(i)) + 0.5;
            const double w = m.v[6] * r + m.v[7] * cc + m.v[8];
            if (std::fabs(w) < 1e-18)
                throw std::invalid_argument(
                    "projective_trans_contour_xld: point at infinity");
            const double nr =
                (m.v[0] * r + m.v[1] * cc + m.v[2]) / w - 0.5;
            const double nc =
                (m.v[3] * r + m.v[4] * cc + m.v[5]) / w - 0.5;
            t.xData()[i] = float(nc);
            t.yData()[i] = float(nr);
        }
        out.push_back(std::move(t));
    }
    return out;
}

std::vector<XldCont> closeContoursXld(const std::vector<XldCont>& contours)
{
    std::vector<XldCont> out;
    out.reserve(contours.size());
    for (const XldCont& c : contours)
    {
        XldCont t = c;
        if (t.size() >= 2 && !endpointsEqual(t))
            t.push_back(t.x(0), t.y(0));
        if (t.size() >= 1)
            t.setClosed(true);
        out.push_back(std::move(t));
    }
    return out;
}

std::vector<XldCont> clipEndPointsContoursXld(
    const std::vector<XldCont>& contours, const std::string& mode,
    double length)
{
    if (mode != "length" && mode != "num_points")
        throw std::invalid_argument(
            "clip_end_points_contours_xld: Mode must be length or num_points");
    std::vector<XldCont> out;
    for (const XldCont& c : contours)
    {
        const size_t n = c.size();
        if (n == 0)
            continue;
        std::vector<size_t> idx;
        bool clipped = false;
        if (mode == "num_points")
        {
            const long long k = (long long)length;
            if (k < 0)
                throw std::invalid_argument(
                    "clip_end_points_contours_xld: negative Length");
            if (k * 2 >= (long long)n)
                continue;
            idx.resize(n - size_t(2 * k));
            for (size_t i = 0; i < idx.size(); ++i)
                idx[i] = size_t(k) + i;
            clipped = (k > 0);
        }
        else
        {
            if (length <= 0.0)
            {
                idx.resize(n);
                for (size_t i = 0; i < n; ++i)
                    idx[i] = i;
            }
            else
            {
                std::vector<double> cum(n, 0.0);
                for (size_t i = 1; i < n; ++i)
                    cum[i] = cum[i - 1] +
                             std::hypot(double(c.x(i) - c.x(i - 1)),
                                        double(c.y(i) - c.y(i - 1)));
                const double total = cum.back();
                size_t first = n, last = 0;
                bool have = false;
                for (size_t i = 0; i < n; ++i)
                    if (cum[i] >= length)
                    {
                        first = i;
                        break;
                    }
                for (size_t i = n; i-- > 0;)
                    if (total - cum[i] >= length)
                    {
                        last = i;
                        break;
                    }
                if (first == n || total - cum[last] < length ||
                    first > last)
                    continue;
                idx.reserve(last - first + 1);
                for (size_t i = first; i <= last; ++i)
                    idx.push_back(i);
                clipped = (first > 0 || last + 1 < n);
            }
        }
        bool closed = endpointsEqual(c);
        if (clipped)
        {
            closed = false;
            if (idx.size() >= 1)
                closed = (c.x(idx.front()) == c.x(idx.back()) &&
                          c.y(idx.front()) == c.y(idx.back()));
        }
        out.push_back(selectPoints(c, idx, closed));
    }
    return out;
}


std::vector<XldCont> sortContoursXld(const std::vector<XldCont>& contours,
                                     const std::string& sortMode, bool order,
                                     const std::string& rowOrCol)
{
    if (rowOrCol != "row" && rowOrCol != "column")
        throw std::invalid_argument(
            "sort_contours_xld: RowOrCol must be row or column");
    if (sortMode != "upper_left" && sortMode != "upper_right" &&
        sortMode != "lower_left" && sortMode != "lower_right" &&
        sortMode != "character")
        throw std::invalid_argument("sort_contours_xld: invalid SortMode");
    if (sortMode == "character")
        throw std::invalid_argument(
            "sort_contours_xld: SortMode 'character' is not implemented");
    struct Box
    {
        double r1 = 0.0, c1 = 0.0, r2 = -1.0, c2 = -1.0;
    };
    std::vector<Box> boxes(contours.size());
    for (size_t i = 0; i < contours.size(); ++i)
    {
        const XldCont& c = contours[i];
        if (c.size() == 0)
            continue;
        Box& b = boxes[i];
        b.r1 = b.r2 = c.y(0);
        b.c1 = b.c2 = c.x(0);
        for (size_t k = 1; k < c.size(); ++k)
        {
            b.r1 = std::min(b.r1, double(c.y(k)));
            b.r2 = std::max(b.r2, double(c.y(k)));
            b.c1 = std::min(b.c1, double(c.x(k)));
            b.c2 = std::max(b.c2, double(c.x(k)));
        }
    }
    auto ref = [&](size_t i) {
        const Box& b = boxes[i];
        const bool upper = sortMode == "upper_left" ||
                           sortMode == "upper_right";
        const bool left = sortMode == "upper_left" ||
                          sortMode == "lower_left";
        const double br = upper ? b.r1 : b.r2;
        const double bc = left ? b.c1 : b.c2;
        return rowOrCol == "row" ? std::pair<double, double>{br, bc}
                                 : std::pair<double, double>{bc, br};
    };
    std::vector<size_t> idx(contours.size());
    std::iota(idx.begin(), idx.end(), 0);
    std::stable_sort(idx.begin(), idx.end(), [&](size_t a, size_t b) {
        const auto ka = ref(a), kb = ref(b);
        if (ka.first != kb.first)
            return order ? ka.first < kb.first : ka.first > kb.first;
        if (ka.second != kb.second)
            return order ? ka.second < kb.second : ka.second > kb.second;
        return false;
    });
    std::vector<XldCont> out;
    out.reserve(idx.size());
    for (size_t i : idx)
        out.push_back(contours[i]);
    return out;
}

std::vector<XldCont> clipContoursXld(const std::vector<XldCont>& contours,
                                     int row1, int col1, int row2, int col2)
{
    if (row1 > row2 || col1 > col2)
        return {};
    const double rmin = double(row1) - 0.5;
    const double rmax = double(row2) + 0.5;
    const double cmin = double(col1) - 0.5;
    const double cmax = double(col2) + 0.5;
    std::vector<XldCont> out;
    for (const XldCont& c : contours)
    {
        std::vector<size_t> run;
        for (size_t i = 0; i < c.size(); ++i)
        {
            const double r = double(c.y(i)), col = double(c.x(i));
            const bool inside = r >= rmin && r < rmax && col >= cmin &&
                                col < cmax;
            if (inside)
                run.push_back(i);
            else if (!run.empty())
            {
                out.push_back(selectPoints(c, run, false));
                run.clear();
            }
        }
        if (!run.empty())
            out.push_back(selectPoints(c, run, false));
    }
    return out;
}

} // namespace hv
