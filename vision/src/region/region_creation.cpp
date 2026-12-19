#include "region_creation.h"

#include "region_primitives.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

namespace hv {

namespace {

bool isNumericType(PixelType type)
{
    switch (type)
    {
    case PixelType::Byte:
    case PixelType::Int1:
    case PixelType::Int2:
    case PixelType::UInt2:
    case PixelType::Int4:
    case PixelType::Float:
        return true;
    default:
        return false;
    }
}

double pixelAt(const Image& img, int row, int col)
{
    switch (img.type())
    {
    case PixelType::Byte: return img.rowPtr<uint8_t>(row)[col];
    case PixelType::Int1: return img.rowPtr<int8_t>(row)[col];
    case PixelType::Int2: return img.rowPtr<int16_t>(row)[col];
    case PixelType::UInt2: return img.rowPtr<uint16_t>(row)[col];
    case PixelType::Int4: return img.rowPtr<int32_t>(row)[col];
    case PixelType::Float: return img.rowPtr<float>(row)[col];
    default: throw std::invalid_argument("label_to_region: unsupported type");
    }
}

std::string lowerCopy(std::string s)
{
    for (char& c : s)
        if (c >= 'A' && c <= 'Z')
            c = char(c - 'A' + 'a');
    return s;
}

} // namespace

Region genEmptyRegion()
{
    return Region();
}

Region genCheckerRegion(int widthRegion, int heightRegion, int widthPattern,
                        int heightPattern)
{
    if (widthRegion <= 0 || heightRegion <= 0 || widthPattern <= 0 ||
        heightPattern <= 0)
        throw std::invalid_argument("gen_checker_region: invalid size");
    std::vector<uint8_t> mask(static_cast<size_t>(widthRegion) * heightRegion,
                              0);
    for (int y = 0; y < heightRegion; ++y)
    {
        const int by = y / heightPattern;
        for (int x = 0; x < widthRegion; ++x)
        {
            const int bx = x / widthPattern;
            if (((by + bx) & 1) != 0)
                mask[static_cast<size_t>(y) * widthRegion + x] = 1;
        }
    }
    return Region::fromMask(mask.data(), widthRegion, heightRegion);
}

Region genGridRegion(int rowSteps, int columnSteps, const std::string& typeIn,
                     int width, int height)
{
    if (width <= 0 || height <= 0)
        throw std::invalid_argument("gen_grid_region: invalid size");
    const std::string type = lowerCopy(typeIn.empty() ? "lines" : typeIn);
    if (type != "lines" && type != "points")
        throw std::invalid_argument("gen_grid_region: Type must be lines/points");
    if (rowSteps < 0 || columnSteps < 0)
        throw std::invalid_argument("gen_grid_region: negative step");
    if (type == "points")
    {
        if (rowSteps <= 1 || columnSteps <= 1)
            throw std::invalid_argument(
                "gen_grid_region: points mode requires steps > 1");
    }
    else
    {
        if (rowSteps == 1 || columnSteps == 1)
            throw std::invalid_argument(
                "gen_grid_region: lines mode steps must be 0 or > 1");
        if (rowSteps == 0 && columnSteps == 0)
            throw std::invalid_argument("gen_grid_region: both steps are 0");
    }
    std::vector<uint8_t> mask(static_cast<size_t>(width) * height, 0);
    for (int y = 0; y < height; ++y)
    {
        const bool rowHit = rowSteps > 0 && (y % rowSteps == 0);
        for (int x = 0; x < width; ++x)
        {
            const bool colHit = columnSteps > 0 && (x % columnSteps == 0);
            if (type == "lines" ? (rowHit || colHit) : (rowHit && colHit))
                mask[static_cast<size_t>(y) * width + x] = 1;
        }
    }
    return Region::fromMask(mask.data(), width, height);
}

Region genRegionRuns(const std::vector<int>& rows,
                     const std::vector<int>& columnBegin,
                     const std::vector<int>& columnEnd)
{
    if (rows.size() != columnBegin.size() ||
        rows.size() != columnEnd.size())
        throw std::invalid_argument("gen_region_runs: tuple size mismatch");
    Region region;
    for (size_t i = 0; i < rows.size(); ++i)
        region.addRun(rows[i], columnBegin[i], columnEnd[i]);
    return region;
}

namespace {

Region xldToRegion(const XldCont& contour, const std::string& modeIn)
{
    const std::string mode = lowerCopy(modeIn.empty() ? "filled" : modeIn);
    if (mode != "filled" && mode != "margin")
        throw std::invalid_argument(
            "gen_region_*_xld: Mode must be filled/margin");
    std::vector<double> rows, cols;
    rows.reserve(contour.size() + 1);
    cols.reserve(contour.size() + 1);
    for (size_t i = 0; i < contour.size(); ++i)
    {
        rows.push_back(std::round(static_cast<double>(contour.y(i))));
        cols.push_back(std::round(static_cast<double>(contour.x(i))));
    }
    if (rows.empty())
        return Region();
    if (rows.size() >= 2 &&
        (rows.front() != rows.back() || cols.front() != cols.back()))
    {
        rows.push_back(rows.front());
        cols.push_back(cols.front());
    }
    return mode == "filled" ? genRegionPolygonFilled(rows, cols)
                            : genRegionPolygon(rows, cols);
}

// gen_region_polygon_xld samples the polygon edges at their *subpixel*
// positions: for an edge, step over the integer major coordinate and round the
// interpolated minor coordinate. This matches HALCON's XLD polygon conversion
// (probe_region_xld_convert) and differs from first rounding the vertices and
// then using integer Bresenham.
void addSubpixelEdge(Region& outline, double r0, double c0, double r1,
                     double c1)
{
    if (r0 == r1 && c0 == c1)
    {
        outline.addRun(int(std::lround(r0)), int(std::lround(c0)),
                       int(std::lround(c0)));
        return;
    }
    const double dr = r1 - r0;
    const double dc = c1 - c0;
    if (std::fabs(dr) >= std::fabs(dc))
    {
        const int ra = int(std::lround(r0));
        const int rb = int(std::lround(r1));
        const int step = rb >= ra ? 1 : -1;
        for (int r = ra;; r += step)
        {
            const double t = dr != 0.0 ? (double(r) - r0) / dr : 0.0;
            const int c = int(std::lround(c0 + t * dc));
            outline.addRun(r, c, c);
            if (r == rb)
                break;
        }
    }
    else
    {
        const int ca = int(std::lround(c0));
        const int cb = int(std::lround(c1));
        const int step = cb >= ca ? 1 : -1;
        for (int c = ca;; c += step)
        {
            const double t = dc != 0.0 ? (double(c) - c0) / dc : 0.0;
            const int r = int(std::lround(r0 + t * dr));
            outline.addRun(r, c, c);
            if (c == cb)
                break;
        }
    }
}

Region fillOutlineRows(const Region& outline)
{
    const std::vector<Run>& runs = outline.runs();
    std::vector<Run> filled;
    filled.reserve(runs.size() + runs.size() / 2);
    size_t i = 0;
    while (i < runs.size())
    {
        const int32_t row = runs[i].row;
        size_t j = i;
        while (j + 1 < runs.size() && runs[j + 1].row == row)
            ++j;
        filled.push_back(runs[i]);
        for (size_t k = i + 1; k <= j; ++k)
        {
            const int32_t gapStart = runs[k - 1].ce + 1;
            const int32_t gapEnd = runs[k].cb - 1;
            if (gapStart <= gapEnd)
                filled.emplace_back(row, gapStart, gapEnd);
            filled.push_back(runs[k]);
        }
        i = j + 1;
    }
    Region out(std::move(filled), false);
    out.normalize();
    return out;
}

Region xldPolygonToRegion(const XldCont& polygon, const std::string& modeIn)
{
    const std::string mode = lowerCopy(modeIn.empty() ? "filled" : modeIn);
    if (mode != "filled" && mode != "margin")
        throw std::invalid_argument(
            "gen_region_polygon_xld: Mode must be filled/margin");
    if (polygon.size() < 2)
    {
        Region r;
        if (polygon.size() == 1)
            r.addRun(int(std::lround(polygon.y(0))),
                     int(std::lround(polygon.x(0))),
                     int(std::lround(polygon.x(0))));
        return r;
    }
    Region outline;
    const size_t n = polygon.size();
    for (size_t i = 0; i + 1 < n; ++i)
        addSubpixelEdge(outline, polygon.y(i), polygon.x(i), polygon.y(i + 1),
                        polygon.x(i + 1));
    const bool closed = polygon.x(0) == polygon.x(n - 1) &&
                        polygon.y(0) == polygon.y(n - 1);
    if (!closed)
        addSubpixelEdge(outline, polygon.y(n - 1), polygon.x(n - 1),
                        polygon.y(0), polygon.x(0));
    outline.normalize();
    return mode == "filled" ? fillOutlineRows(outline) : outline;
}

} // namespace

Region genRegionContourXld(const XldCont& contour, const std::string& mode)
{
    return xldToRegion(contour, mode);
}

Region genRegionPolygonXld(const XldCont& polygon, const std::string& mode)
{
    return xldPolygonToRegion(polygon, mode);
}

std::vector<Region> labelToRegion(const Image& labelImage)
{
    if (labelImage.empty())
        throw std::invalid_argument("label_to_region: empty image");
    if (!isNumericType(labelImage.type()))
        throw std::invalid_argument("label_to_region: unsupported pixel type");
    const int w = labelImage.width();
    const int h = labelImage.height();
    std::map<double, std::vector<Run>> byValue;
    for (int y = 0; y < h; ++y)
    {
        int start = 0;
        double cur = pixelAt(labelImage, y, 0);
        for (int x = 1; x <= w; ++x)
        {
            const double v = (x < w) ? pixelAt(labelImage, y, x) : cur;
            if (x == w || v != cur)
            {
                byValue[cur].emplace_back(y, start, x - 1);
                if (x < w)
                {
                    cur = v;
                    start = x;
                }
            }
        }
    }
    std::vector<Region> out;
    out.reserve(byValue.size());
    for (auto& kv : byValue)
    {
        Region r;
        r.addRuns(kv.second.data(), kv.second.size());
        out.push_back(std::move(r));
    }
    return out;
}

void getRegionPoints(const Region& region, std::vector<int>& rows,
                     std::vector<int>& columns)
{
    rows.clear();
    columns.clear();
    const std::vector<Run>& runs = region.runs();
    size_t total = 0;
    for (const Run& run : runs)
        if (run.ce >= run.cb)
            total += static_cast<size_t>(run.ce - run.cb + 1);
    rows.reserve(total);
    columns.reserve(total);
    for (const Run& run : runs)
        for (int c = run.cb; c <= run.ce; ++c)
        {
            rows.push_back(run.row);
            columns.push_back(c);
        }
}

} // namespace hv
