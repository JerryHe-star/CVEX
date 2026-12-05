#include "partition.h"

#include "region_ops.h"

#include <cmath>
#include <stdexcept>

namespace hv {

namespace {

int splitCount(long long extent, double size)
{
    if (extent < 1.5 * size)
        return 1;
    const int n = (int)((double)extent / size + 0.5);
    return n < 1 ? 1 : n;
}

} // namespace

std::vector<Region> partitionRectangle(const Region& region, double width,
                                       double height)
{
    if (!(width > 0.0) || !(height > 0.0))
        throw std::invalid_argument(
            "partitionRectangle: Width and Height must be > 0");
    std::vector<Region> out;
    if (region.isComplement() || region.empty())
        return out;

    const BBox bb = region.bbox();
    if (bb.empty())
        return out;
    const long long extH = bb.height();
    const long long extW = bb.width();
    const int nRows = splitCount(extH, height);
    const int nCols = splitCount(extW, width);

    // 分界点：rowLo[k]（k = 0..nRows），最后一段终点取包围盒终点。
    std::vector<int> rowLo((size_t)nRows + 1), colLo((size_t)nCols + 1);
    for (int k = 0; k <= nRows; ++k)
        rowLo[(size_t)k] =
            (k == nRows)
                ? (int)(bb.row2 + 1)
                : (int)(bb.row1 + (long long)((double)k * extH / nRows + 0.5));
    for (int k = 0; k <= nCols; ++k)
        colLo[(size_t)k] =
            (k == nCols)
                ? (int)(bb.col2 + 1)
                : (int)(bb.col1 + (long long)((double)k * extW / nCols + 0.5));

    out.reserve((size_t)nRows * nCols);
    for (int r = 0; r < nRows; ++r)
        for (int c = 0; c < nCols; ++c)
        {
            const Region tile = Region::rectangle(
                rowLo[(size_t)r], colLo[(size_t)c],
                rowLo[(size_t)r + 1] - 1, colLo[(size_t)c + 1] - 1);
            out.push_back(intersection(region, tile));
        }
    return out;
}

} // namespace hv
