#include "expand_region.h"

#include "region_ops.h"

#include <algorithm>
#include <cstdint>
#include <deque>
#include <limits>
#include <stdexcept>

namespace hv {

namespace {

// 把 owner 网格的一行行转成 Region 的游程。
Region runsFromGrid(const std::vector<uint8_t>& mark, int rows, int cols)
{
    std::vector<Run> runs;
    for (int r = 0; r < rows; ++r)
    {
        int c = 0;
        const uint8_t* line = mark.data() + (size_t)r * cols;
        while (c < cols)
        {
            while (c < cols && !line[c])
                ++c;
            if (c >= cols)
                break;
            const int cb = c;
            while (c < cols && line[c])
                ++c;
            runs.emplace_back(r, cb, c - 1);
        }
    }
    return Region(std::move(runs), true);
}

} // namespace

std::vector<Region> expandRegion(const std::vector<Region>& regions,
                                 const Region& forbiddenArea, int iterations,
                                 const std::string& mode)
{
    if (iterations < 0)
        throw std::invalid_argument(
            "expandRegion: Iterations must be >= 0 (HALCON error 1301)");
    if (mode == "region")
    {
        // HALCON 文档：'region' 模式**不扩张**，只拆分相互重叠的 region。
        // 不重叠时输出即输入（探针 14 组一致）。
        // 重叠拆分的规则尚未完全解出：单步“独占部分 + 邻接独占的重叠
        // 像素（冲突取小下标）”能解释 h1..h5/v1..v3/c1..c4，但随机用例
        // r6（R0=(11..12,8..10)、R1=(12..16,5..7)、R2=(8..12,6..8)）
        // 中 4 个重叠像素全部被丢弃，与模型不符。检测到重叠即抛异常。
        for (size_t i = 0; i < regions.size(); ++i)
            for (size_t j = i + 1; j < regions.size(); ++j)
                if (!regions[i].empty() && !regions[j].empty())
                {
                    const Region inter = intersection(regions[i], regions[j]);
                    if (!inter.empty())
                        throw std::invalid_argument(
                            "expandRegion: Mode='region' overlap splitting is "
                            "not replicated yet");
                }
        return regions;
    }
    if (mode != "image")
        throw std::invalid_argument(
            "expandRegion: Mode must be 'image' or 'region' (HALCON error 1302)");

    // 域：所有输入 region ∪ ForbiddenArea 的 [0..maxRow2] × [0..maxCol2]。
    int maxR = -1, maxC = -1;
    auto include = [&](const Region& reg) {
        if (reg.empty())
            return;
        const BBox bb = reg.bbox();
        maxR = std::max(maxR, bb.row2);
        maxC = std::max(maxC, bb.col2);
    };
    for (const Region& r : regions)
        include(r);
    include(forbiddenArea);
    if (maxR < 0 || maxC < 0)
    {
        // 没有任何像素：输出与输入等长的空 region。
        std::vector<Region> out(regions.size());
        return out;
    }
    const int rows = maxR + 1;
    const int cols = maxC + 1;
    const size_t n = (size_t)rows * cols;

    // 禁区掩码（只在域内）。
    std::vector<uint8_t> blocked(n, 0);
    if (!forbiddenArea.empty())
        for (const Run& run : forbiddenArea.runs())
        {
            if (run.row < 0 || run.row >= rows)
                continue;
            const int cb = std::max(0, run.cb);
            const int ce = std::min(cols - 1, run.ce);
            for (int c = cb; c <= ce; ++c)
                blocked[(size_t)run.row * cols + c] = 1;
        }

    // HALCON 20.11 的算法（CIPExpand.c sub_1828AE4C0 复刻 + 探针验证）：
    //   1) 标签平面：region i 的像素记为 i+1；多 region 重叠的像素记 -1；
    //      其余为 0（未标记）；
    //   2) 按行优先把**所有已标记像素**放入 FIFO 种子队列；
    //   3) 依次出队，把标签复制到 4 邻域中仍为 0 的像素（先到先得，
    //      不覆盖；-1 重叠像素永远不会被改写），深度 ≤ Iterations；
    //   4) 输出 region i = 标签为 i+1 的像素。
    // 该“全局 BFS + 先到先得”与探针的并列归属一致（如 (7,5) 归更早的
    // 波前、tie3 的 (5,6) 归第一个 region），随机 12 组 golden 也能全过。
    std::vector<int> label(n, 0);
    for (size_t i = 0; i < regions.size(); ++i)
        for (const Run& run : regions[i].runs())
        {
            if (run.row < 0 || run.row >= rows)
                continue;
            const int cb = std::max(0, run.cb);
            const int ce = std::min(cols - 1, run.ce);
            for (int c = cb; c <= ce; ++c)
            {
                int& v = label[(size_t)run.row * cols + c];
                v = (v == 0) ? (int)i + 1 : -1;
            }
        }
    // 重叠像素（-1）在 'image' 模式下会被释放为“可竞争”的自由像素，
    // 由波前先到先得（探针 rand6：R1/R3 在 row11 的 2 像素重叠最终归 R1，
    // R3 的同一行像素被 R1 抢走）。'region' 模式在更早的分支返回，不受影响。
    for (size_t k = 0; k < n; ++k)
        if (label[k] == -1)
            label[k] = 0;
    std::vector<int> dist(n, -1);
    std::deque<int> q;
    for (int r = 0; r < rows; ++r)
        for (int c = 0; c < cols; ++c)
        {
            const size_t idx = (size_t)r * cols + c;
            if (label[idx] != 0 && !blocked[idx])
            {
                dist[idx] = 0;
                q.push_back((int)idx);
            }
        }
    const int dr[4] = {1, 0, 0, -1};
    const int dc[4] = {0, -1, 1, 0};
    while (!q.empty())
    {
        const int idx = q.front();
        q.pop_front();
        const int d = dist[(size_t)idx];
        if (d >= iterations)
            continue;
        const int r = idx / cols;
        const int c = idx % cols;
        const int lab = label[(size_t)idx];
        for (int k = 0; k < 4; ++k)
        {
            const int nr = r + dr[k];
            const int nc = c + dc[k];
            if (nr < 0 || nr >= rows || nc < 0 || nc >= cols)
                continue;
            const size_t nidx = (size_t)nr * cols + nc;
            if (blocked[nidx] || label[nidx] != 0)
                continue;
            label[nidx] = lab;
            dist[nidx] = d + 1;
            q.push_back((int)nidx);
        }
    }

    std::vector<Region> out;
    out.reserve(regions.size());
    std::vector<uint8_t> mark(n, 0);
    for (size_t i = 0; i < regions.size(); ++i)
    {
        std::fill(mark.begin(), mark.end(), 0);
        const int lab = (int)i + 1;
        for (size_t k = 0; k < n; ++k)
            if (label[k] == lab)
                mark[k] = 1;
        out.push_back(runsFromGrid(mark, rows, cols));
    }
    return out;
}

std::vector<Region> expandRegion(const std::vector<Region>& regions,
                                 const Region& forbiddenArea,
                                 const std::string& iterations,
                                 const std::string& mode)
{
    if (iterations == "maximal")
        return expandRegion(regions, forbiddenArea,
                            std::numeric_limits<int>::max(), mode);
    size_t used = 0;
    int value = 0;
    try
    {
        value = std::stoi(iterations, &used);
    }
    catch (const std::exception&)
    {
        throw std::invalid_argument(
            "expandRegion: Iterations must be an integer or 'maximal' "
            "(HALCON error 1301)");
    }
    if (used != iterations.size())
        throw std::invalid_argument(
            "expandRegion: Iterations must be an integer or 'maximal' "
            "(HALCON error 1301)");
    return expandRegion(regions, forbiddenArea, value, mode);
}

} // namespace hv
