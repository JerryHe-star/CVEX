#include "rank_region.h"

#include <algorithm>
#include <stdexcept>
#include <vector>

namespace hv {

namespace {

int normalizeExtent(int v)
{
    if (v < 3)
        return 3;
    if ((v & 1) == 0)
        ++v;
    return v;
}

} // namespace

Region rankRegion(const Region& region, int width, int height, int number)
{
    const int w = normalizeExtent(width);
    const int h = normalizeExtent(height);
    if (number < 1 || number > w * h)
        throw std::invalid_argument(
            "rankRegion: Number must be in [1, Width*Height]");
    if (region.isComplement())
        throw std::invalid_argument(
            "rankRegion: complement regions are not supported");
    if (region.empty())
        return Region();

    const BBox bb = region.bbox();
    const int rx = (w - 1) / 2; // 列半径
    const int ry = (h - 1) / 2; // 行半径
    // 候选坐标：region bbox 外扩半径，裁剪到 >= 0（负坐标不产生输出）。
    const int r0 = std::max(0, bb.row1 - ry);
    const int r1 = bb.row2 + ry;
    const int c0 = std::max(0, bb.col1 - rx);
    const int c1 = bb.col2 + rx;
    const int rows = r1 - r0 + 1;
    const int cols = c1 - c0 + 1;

    // 每行的游程（裁剪到 bbox），用于纵向滑窗增量更新。
    std::vector<std::vector<Run>> rowRuns((size_t)bb.height());
    for (const Run& run : region.runs())
    {
        const size_t idx = (size_t)(run.row - bb.row1);
        rowRuns[idx].push_back(run);
    }
    auto addRow = [&](int y, int delta, std::vector<int>& acc) {
        if (y < bb.row1 || y > bb.row2)
            return; // 平面外（或 bbox 外）没有 region 像素
        for (const Run& run : rowRuns[(size_t)(y - bb.row1)])
        {
            const int lo = std::max(run.cb, c0);
            const int hi = std::min(run.ce, c1);
            for (int c = lo; c <= hi; ++c)
                acc[(size_t)(c - c0)] += delta;
        }
    };

    std::vector<int> colAcc((size_t)cols, 0);
    std::vector<int> counts((size_t)rows * cols, 0);
    // 初始化 r0 的窗口 [r0-ry, r0+ry]
    for (int y = r0 - ry; y <= r0 + ry; ++y)
        addRow(y, 1, colAcc);
    for (int r = r0; r <= r1; ++r)
    {
        if (r > r0)
        {
            addRow(r + ry, 1, colAcc);      // 进入窗口
            addRow(r - ry - 1, -1, colAcc); // 离开窗口
        }
        // 横向滑窗：counts[r][c] = Σ_{k=c-rx..c+rx} colAcc[k]
        int cur = 0;
        for (int k = c0; k <= std::min(c1, c0 + rx); ++k)
            cur += colAcc[(size_t)(k - c0)];
        for (int c = c0; c <= c1; ++c)
        {
            if (c > c0)
            {
                if (c + rx <= c1)
                    cur += colAcc[(size_t)(c + rx - c0)];
                if (c - rx - 1 >= c0)
                    cur -= colAcc[(size_t)(c - rx - 1 - c0)];
            }
            counts[(size_t)(r - r0) * cols + (size_t)(c - c0)] = cur;
        }
    }

    std::vector<Run> outRuns;
    for (int r = r0; r <= r1; ++r)
    {
        int c = c0;
        while (c <= c1)
        {
            while (c <= c1 &&
                   counts[(size_t)(r - r0) * cols + (size_t)(c - c0)] < number)
                ++c;
            if (c > c1)
                break;
            const int start = c;
            while (c <= c1 &&
                   counts[(size_t)(r - r0) * cols + (size_t)(c - c0)] >= number)
                ++c;
            outRuns.emplace_back(r, start, c - 1);
        }
    }
    return Region(outRuns);
}

} // namespace hv
