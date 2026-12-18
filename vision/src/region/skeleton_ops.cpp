#include "skeleton_ops.h"

#include <opencv2/core.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <utility>
#include <vector>

namespace hv {

namespace {

const int kDr[8] = {-1, -1, -1, 0, 1, 1, 1, 0};
const int kDc[8] = {-1, 0, 1, 1, 1, 0, -1, -1};

// HALCON 20.11 junctions_skeleton 的 3x3 邻域判定（256 种图案逐位 oracle，
// 见 doc/SKELETON_OPS.md §3）。位序：N, NE, E, SE, S, SW, W, NW。
const unsigned char kEndLut[32] = {
    0x5e, 0x11, 0x01, 0x01, 0x01, 0x00, 0x01, 0x00,
    0x01, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00,
    0x03, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
const unsigned char kJuncLut[32] = {
    0x00, 0x00, 0x20, 0x00, 0xa0, 0xee, 0x60, 0x0e,
    0x20, 0x6e, 0xfe, 0x2e, 0x28, 0x6e, 0x24, 0x04,
    0x00, 0x6c, 0x7c, 0x5c, 0xfc, 0xff, 0x7c, 0x5f,
    0x00, 0x4e, 0x74, 0x05, 0x54, 0x5f, 0x04, 0x04};

inline bool lutBit(const unsigned char* lut, int pattern)
{
    return (lut[pattern >> 3] >> (pattern & 7)) & 1;
}

using Pixel = std::pair<int, int>;

} // namespace

SkeletonJunctions junctionsSkeleton(const Region& region)
{
    SkeletonJunctions out;
    if (region.empty() || region.isComplement())
        return out;

    const BBox b = region.bbox();
    if (b.empty())
        return out;
    const int row0 = b.row1, col0 = b.col1;
    const int w = (int)b.width(), h = (int)b.height();
    const int stride = w + 2;
    // 只分配 bbox+1 圈；按 run 遍历，避免扫描整个 bbox。
    std::vector<uint8_t> mask(size_t(stride) * size_t(h + 2), 0);
    for (const Run& run : region.runs())
    {
        uint8_t* row = mask.data() + size_t(run.row - row0 + 1) * stride + 1;
        for (int c = run.cb; c <= run.ce; ++c)
            row[c - col0] = 1;
    }

    Region ends, juncs;
    for (const Run& run : region.runs())
    {
        const uint8_t* base =
            mask.data() + size_t(run.row - row0 + 1) * stride + 1;
        for (int c = run.cb; c <= run.ce; ++c)
        {
            const int off = c - col0;
            // 位序 N, NE, E, SE, S, SW, W, NW。
            const int pattern =
                (base[off - stride] ? 1 : 0) |
                (base[off - stride + 1] ? 2 : 0) |
                (base[off + 1] ? 4 : 0) |
                (base[off + stride + 1] ? 8 : 0) |
                (base[off + stride] ? 16 : 0) |
                (base[off + stride - 1] ? 32 : 0) |
                (base[off - 1] ? 64 : 0) |
                (base[off - stride - 1] ? 128 : 0);
            if (lutBit(kEndLut, pattern))
                ends.addRun(run.row, c, c);
            else if (lutBit(kJuncLut, pattern))
                juncs.addRun(run.row, c, c);
        }
    }
    ends.normalize();
    juncs.normalize();
    out.endPoints = std::move(ends);
    out.junctionPoints = std::move(juncs);
    return out;
}

namespace {

/// 每个线程复用的大缓冲：split_* 会被 connection 后的上千条分支反复调用。
struct Scratch
{
    std::vector<Pixel> pts;
    std::vector<Pixel> path;
    std::vector<uint8_t> mask;
    std::vector<Pixel> stack;
    std::vector<std::pair<int, int>> splitStack;
    std::vector<int> splitSplits;
    std::vector<int> bounds;
};

Scratch& scratch()
{
    static thread_local Scratch s;
    return s;
}

/// 局部位图视图：bbox 外围补一圈 0；值 1=未访问，2=已访问，3=走线已用。
struct LocalMask
{
    int row0 = 0, col0 = 0, stride = 0;
    std::vector<uint8_t>* m = nullptr;

    void reset(const Region& region, const std::vector<Pixel>& pts,
               std::vector<uint8_t>& buf)
    {
        const BBox b = region.bbox();
        row0 = b.row1;
        col0 = b.col1;
        stride = (int)b.width() + 2;
        buf.assign(size_t(stride) * size_t(b.height() + 2), 0);
        m = &buf;
        for (const Pixel& p : pts)
            at(p.first, p.second) = 1;
    }
    uint8_t& at(int r, int c)
    {
        return (*m)[size_t(r - row0 + 1) * stride + size_t(c - col0 + 1)];
    }
    uint8_t at(int r, int c) const
    {
        return (*m)[size_t(r - row0 + 1) * stride + size_t(c - col0 + 1)];
    }
};

/// 8 邻域连通分量；输入点按 (row,col) 升序（只用于多分量回退）。
std::vector<std::vector<Pixel>> components(const std::vector<Pixel>& pts,
                                           LocalMask& mask)
{
    std::vector<std::vector<Pixel>> out;
    std::vector<Pixel> stack;
    for (const Pixel& p : pts)
    {
        if (mask.at(p.first, p.second) != 1)
            continue;
        std::vector<Pixel> comp;
        stack.clear();
        stack.push_back(p);
        mask.at(p.first, p.second) = 2;
        while (!stack.empty())
        {
            const Pixel q = stack.back();
            stack.pop_back();
            comp.push_back(q);
            for (int k = 0; k < 8; ++k)
            {
                const int rr = q.first + kDr[k], cc = q.second + kDc[k];
                if (mask.at(rr, cc) != 1)
                    continue;
                mask.at(rr, cc) = 2;
                stack.emplace_back(rr, cc);
            }
        }
        out.push_back(std::move(comp));
    }
    return out;
}

/// 从给定起点走一条链；mask 中 3 表示已用。path 由调用方复用。
void traceFrom(Pixel start, bool isEnd, LocalMask& mask,
               std::vector<Pixel>& path)
{
    path.clear();
    Pixel cur = start;
    int pdr = 0, pdc = 0;
    const int stride = mask.stride;
    const int off[8] = {-stride - 1, -stride, -stride + 1, 1,
                        stride + 1,  stride,  stride - 1,  -1};
    path.push_back(cur);
    uint8_t* mp = &mask.at(cur.first, cur.second);
    *mp = 3;
    for (;;)
    {
        int best = -1;
        int cand[8];
        int nc = 0;
        for (int k = 0; k < 8; ++k)
        {
            const uint8_t v = mp[off[k]];
            if (v == 0 || v == 3)
                continue;
            cand[nc++] = k;
        }
        if (nc == 0)
            break;
        if (nc == 1)
        {
            best = cand[0];
        }
        else
        {
            // 优先直行，其次 45°，再次 90°，最后反向。
            int bestScore = -1000;
            for (int t = 0; t < nc; ++t)
            {
                const int k = cand[t];
                int score = 0;
                if (pdr != 0 || pdc != 0)
                {
                    if (kDr[k] == pdr && kDc[k] == pdc)
                        score = 4;
                    else if (kDr[k] == -pdr && kDc[k] == -pdc)
                        score = 0;
                    else
                    {
                        const int dot = kDr[k] * pdr + kDc[k] * pdc;
                        score = (dot == 0) ? 1 : 2;
                    }
                }
                if (score > bestScore)
                {
                    bestScore = score;
                    best = k;
                }
            }
        }
        pdr = kDr[best];
        pdc = kDc[best];
        cur.first += pdr;
        cur.second += pdc;
        mp += off[best];
        *mp = 3;
        path.push_back(cur);
    }
    if (!isEnd && path.size() > 2)
    {
        const Pixel& a = path.front();
        const Pixel& b = path.back();
        if (std::abs(a.first - b.first) <= 1 &&
            std::abs(a.second - b.second) <= 1 &&
            (a.first != b.first || a.second != b.second))
            path.push_back(a);
    }
}

/// 找分量端点（度数 1）；没有端点时取扫描序首点。
Pixel findStart(const std::vector<Pixel>& comp, LocalMask& mask, bool& isEnd)
{
    isEnd = false;
    Pixel start = comp[0];
    for (const Pixel& p : comp)
    {
        int deg = 0;
        for (int k = 0; k < 8; ++k)
            deg += mask.at(p.first + kDr[k], p.second + kDc[k]) != 0 ? 1 : 0;
        if (deg == 1)
        {
            isEnd = true;
            return p;
        }
    }
    return *std::min_element(comp.begin(), comp.end());
}

/// 把 region 拆成有序链并逐条回调（避免一次物化所有链）。
template <typename F>
void forEachPath(const Region& region, F&& fn)
{
    if (region.empty() || region.isComplement())
        return;
    Scratch& s = scratch();
    std::vector<Pixel>& pts = s.pts;
    pts.clear();
    for (const Run& run : region.runs())
        for (int c = run.cb; c <= run.ce; ++c)
            pts.emplace_back(run.row, c);
    if (pts.size() < 2)
        return;

    LocalMask mask;
    mask.reset(region, pts, s.mask);

    // 常见情况：整个 region 就是一条链。直接从端点走完，省掉连通分量扫描。
    const int stride = mask.stride;
    const int off[8] = {-stride - 1, -stride, -stride + 1, 1,
                        stride + 1,  stride,  stride - 1,  -1};
    Pixel start = pts[0];
    bool isEnd = false;
    for (const Pixel& p : pts)
    {
        const uint8_t* mp = &mask.at(p.first, p.second);
        int deg = 0;
        for (int k = 0; k < 8; ++k)
            deg += mp[off[k]] != 0 ? 1 : 0;
        if (deg == 1)
        {
            start = p;
            isEnd = true;
            break;
        }
    }
    traceFrom(start, isEnd, mask, s.path);
    if (s.path.size() >= pts.size())
    {
        fn(s.path);
        return;
    }
    if (s.path.size() >= 2)
        fn(s.path);

    for (const std::vector<Pixel>& comp : components(pts, mask))
    {
        if (comp.size() < 2)
            continue;
        bool end = false;
        const Pixel st = findStart(comp, mask, end);
        traceFrom(st, end, mask, s.path);
        fn(s.path);
    }
}

Region pointsToRegion(const std::vector<Pixel>& pts, size_t begin, size_t end)
{
    if (begin >= end)
        return Region();
    // 常见情况：线段按行单调、每行像素连续 → 直接生成已排序 run。
    std::vector<Run> runs;
    runs.reserve(end - begin);
    bool ok = true;
    int prevRow = pts[begin].first;
    size_t i = begin;
    while (i < end)
    {
        const int r = pts[i].first;
        if (r < prevRow)
        {
            ok = false;
            break;
        }
        prevRow = r;
        int cb = pts[i].second, ce = cb;
        size_t j = i + 1;
        while (j < end && pts[j].first == r)
        {
            const int c = pts[j].second;
            if (c < cb)
                cb = c;
            if (c > ce)
                ce = c;
            ++j;
        }
        if (int64_t(j - i) != int64_t(ce) - cb + 1)
        {
            ok = false;
            break;
        }
        runs.emplace_back(r, cb, ce);
        i = j;
    }
    if (ok)
        return Region(std::move(runs), true);

    // 行不单调（圆弧等）：按行分桶、桶内排序后合并，避免全局排序。
    const size_t n = end - begin;
    int minRow = pts[begin].first, maxRow = minRow;
    for (size_t k = begin + 1; k < end; ++k)
    {
        minRow = std::min(minRow, pts[k].first);
        maxRow = std::max(maxRow, pts[k].first);
    }
    const int rows = maxRow - minRow + 1;
    if (rows > 0 && size_t(rows) <= 4 * n && rows <= 1000000)
    {
        std::vector<int> count(size_t(rows), 0);
        std::vector<int> start(size_t(rows) + 1, 0);
        for (size_t k = begin; k < end; ++k)
            ++count[size_t(pts[k].first - minRow)];
        for (int r = 0; r < rows; ++r)
            start[size_t(r) + 1] = start[size_t(r)] + count[size_t(r)];
        std::vector<int> cols(n);
        std::vector<int> pos(start.begin(), start.end() - 1);
        for (size_t k = begin; k < end; ++k)
        {
            const int r = pts[k].first - minRow;
            cols[size_t(pos[size_t(r)]++)] = pts[k].second;
        }
        std::vector<Run> bruns;
        bruns.reserve(n);
        for (int r = 0; r < rows; ++r)
        {
            if (!count[size_t(r)])
                continue;
            int* b = cols.data() + start[size_t(r)];
            int* e = cols.data() + start[size_t(r) + 1];
            std::sort(b, e);
            int cb = b[0], ce = b[0];
            for (int* it = b + 1; it != e; ++it)
            {
                if (*it == ce + 1)
                {
                    ce = *it;
                    continue;
                }
                bruns.emplace_back(minRow + r, cb, ce);
                cb = ce = *it;
            }
            bruns.emplace_back(minRow + r, cb, ce);
        }
        return Region(std::move(bruns), true);
    }

    Region out;
    for (size_t k = begin; k < end; ++k)
        out.addRun(pts[k].first, pts[k].second, pts[k].second);
    out.normalize();
    return out;
}

struct Splitter
{
    const std::vector<Pixel>& pts;
    int maxDistance;
    std::vector<int>& splits;                    // 升序，调用方复用
    std::vector<std::pair<int, int>>& stack;     // 调用方复用

    Splitter(const std::vector<Pixel>& p, int md, std::vector<int>& s,
             std::vector<std::pair<int, int>>& st)
        : pts(p), maxDistance(std::max(1, md)), splits(s), stack(st)
    {
        splits.clear();
        stack.clear();
    }

    /// 递归切分（显式栈，避免长线递归爆栈）。
    void run(int begin, int end)
    {
        stack.emplace_back(begin, end);
        while (!stack.empty())
        {
            const int i = stack.back().first;
            const int j = stack.back().second;
            stack.pop_back();
            if (j <= i + 1)
                continue;
            const int dx = pts[j].second - pts[i].second;
            const int dy = pts[j].first - pts[i].first;
            if (dx == 0 && dy == 0)
            {
                const int mid = (i + j) / 2;
                if (mid > i && mid < j)
                {
                    splits.push_back(mid);
                    stack.emplace_back(mid, j);
                    stack.emplace_back(i, mid);
                }
                continue;
            }
            const double invDenom = 1.0 / (double(dx) * dx + double(dy) * dy);
            int best = -1, bestDist = -1;
            for (int k = i + 1; k < j; ++k)
            {
                const int px = pts[k].second - pts[i].second;
                const int py = pts[k].first - pts[i].first;
                const double t = (double(px) * dx + double(py) * dy) * invDenom;
                const int ox = (int)(t * dx);
                const int oy = (int)(t * dy);
                const int d = std::abs(pts[i].second + ox - pts[k].second) +
                              std::abs(pts[i].first + oy - pts[k].first);
                if (d > bestDist)
                {
                    bestDist = d;
                    best = k;
                }
            }
            if (best > i && best < j && bestDist > maxDistance)
            {
                splits.push_back(best);
                stack.emplace_back(best, j);
                stack.emplace_back(i, best);
            }
        }
        std::sort(splits.begin(), splits.end());
    }

    void boundaries(int n, std::vector<int>& b) const
    {
        b.clear();
        b.push_back(0);
        for (int s : splits)
            if (s > 0 && s < n - 1)
                b.push_back(s);
        b.push_back(n - 1);
    }
};

} // namespace

namespace {

void appendSkeletonLines(const Region& region, int maxDistance,
                         std::vector<SkeletonLine>& out)
{
    Scratch& s = scratch();
    forEachPath(region, [&](const std::vector<Pixel>& path) {
        Splitter sp(path, maxDistance, s.splitSplits, s.splitStack);
        sp.run(0, (int)path.size() - 1);
        sp.boundaries((int)path.size(), s.bounds);
        const std::vector<int>& b = s.bounds;
        for (size_t i = 0; i + 1 < b.size(); ++i)
        {
            // 近似线段的端点：切分点前一像素作为相邻两段的公共端点。
            const int bi = (i == 0) ? 0 : b[i] - 1;
            const int ei =
                (i + 2 == b.size()) ? (int)path.size() - 1 : b[i + 1] - 1;
            SkeletonLine line;
            line.beginRow = path[bi].first;
            line.beginCol = path[bi].second;
            line.endRow = path[ei].first;
            line.endCol = path[ei].second;
            out.push_back(line);
        }
    });
}

void appendSkeletonRegions(const Region& region, int maxDistance,
                           std::vector<Region>& out)
{
    Scratch& s = scratch();
    forEachPath(region, [&](const std::vector<Pixel>& path) {
        Splitter sp(path, maxDistance, s.splitSplits, s.splitStack);
        sp.run(0, (int)path.size() - 1);
        sp.boundaries((int)path.size(), s.bounds);
        const std::vector<int>& b = s.bounds;
        for (size_t i = 0; i + 1 < b.size(); ++i)
        {
            const bool last = (i + 2 == b.size());
            const int from = (i == 0) ? b[i] : b[i] + 1;
            const int to = last ? (int)path.size() - 1 : b[i + 1] - 1;
            if (from > to)
                continue;
            out.push_back(pointsToRegion(path, size_t(from), size_t(to) + 1));
        }
    });
}

} // namespace

std::vector<SkeletonLine> splitSkeletonLines(const Region& region,
                                             int maxDistance)
{
    std::vector<SkeletonLine> out;
    appendSkeletonLines(region, maxDistance, out);
    return out;
}

std::vector<SkeletonLine> splitSkeletonLines(const std::vector<Region>& regions,
                                             int maxDistance)
{
    std::vector<SkeletonLine> out;
    out.reserve(regions.size() * 2);
    for (const Region& r : regions)
        appendSkeletonLines(r, maxDistance, out);
    return out;
}

std::vector<Region> splitSkeletonRegion(const Region& region, int maxDistance)
{
    std::vector<Region> out;
    appendSkeletonRegions(region, maxDistance, out);
    return out;
}

std::vector<Region> splitSkeletonRegion(const std::vector<Region>& regions,
                                        int maxDistance)
{
    std::vector<Region> out;
    out.reserve(regions.size() * 2);
    for (const Region& r : regions)
        appendSkeletonRegions(r, maxDistance, out);
    return out;
}

} // namespace hv
