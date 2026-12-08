#include "boundary.h"

#include "region_primitives.h"

#include <algorithm>
#include <cstdint>
#include <chrono>
#include <cstring>
#include <cstdio>
#include <stdexcept>
#include <vector>

namespace hv {

namespace {

struct RowSpans
{
    const std::vector<Run>* runs = nullptr;
    int32_t row1 = 0;
    int32_t height = 0;
    std::vector<int32_t> start;

    void build(const Region& region)
    {
        runs = &region.runs();
        const BBox bb = region.bbox();
        row1 = bb.row1;
        height = int32_t(bb.height());
        start.assign(size_t(height) + 1, 0);
        for (const Run& r : *runs)
            ++start[size_t(r.row - row1) + 1];
        for (int32_t y = 0; y < height; ++y)
            start[size_t(y) + 1] += start[size_t(y)];
    }

    bool get(int64_t y, size_t& b, size_t& e) const
    {
        if (!runs || y < row1 || y >= int64_t(row1) + height)
        {
            b = e = 0;
            return false;
        }
        b = size_t(start[size_t(y - row1)]);
        e = size_t(start[size_t(y - row1) + 1]);
        return b < e;
    }

    // 行内只有一个游程时直接返回，供常见情形走无 vector 快路径。
    bool single(int64_t y, const Run*& run) const
    {
        size_t b, e;
        if (!get(y, b, e) || e - b != 1)
            return false;
        run = &(*runs)[b];
        return true;
    }
};

// 3x3 全结构元腐蚀 + region\eroded 融合：逐行对每个 region 游程求出
// 腐蚀后的子区间，再输出原游程中未被腐蚀的部分。
// 输出按 (row,cb) 递增且已合并，直接以 normalized 构造，省掉 addRun 的
// 逐条校验/缓存失效和 normalize() 的整块排序。
Region boundaryInner(const Region& region, const RowSpans& idx)
{
    const auto& runs = region.runs();
    const BBox bb = region.bbox();
    std::vector<Run> outRuns;
    outRuns.reserve(runs.size());
    std::vector<std::pair<int32_t, int32_t>> acc, next;
    acc.reserve(4);
    next.reserve(4);

    auto emit = [&](int32_t row, int32_t cb, int32_t ce) {
        if (ce < cb)
            return;
        Run r;
        r.row = row;
        r.cb = cb;
        r.ce = ce;
        outRuns.push_back(r);
    };

    auto intersectSpans = [&](int64_t y) {
        size_t b, e;
        next.clear();
        if (!idx.get(y, b, e))
        {
            acc.clear();
            return;
        }
        for (const auto& seg : acc)
        {
            // 行内 run 按 cb 升序且不重叠 ⇒ ce 也升序；
            // 二分找第一个 ce-1 >= seg.first 的 run，避免从行首扫。
            size_t lo2 = b, hi2 = e;
            while (lo2 < hi2)
            {
                const size_t mid = (lo2 + hi2) / 2;
                if (runs[mid].ce - 1 < seg.first)
                    lo2 = mid + 1;
                else
                    hi2 = mid;
            }
            for (size_t m = lo2; m < e && runs[m].cb + 1 <= seg.second; ++m)
            {
                const int32_t l = std::max(seg.first, runs[m].cb + 1);
                const int32_t r = std::min(seg.second, runs[m].ce - 1);
                if (l <= r)
                    next.emplace_back(l, r);
            }
        }
        acc.swap(next);
    };

    for (int32_t y = bb.row1; y <= bb.row2; ++y)
    {
        size_t b, e;
        if (!idx.get(y, b, e))
            continue;
        const Run* prev = nullptr;
        const Run* cur = nullptr;
        const Run* nextRow = nullptr;
        const bool fast = idx.single(int64_t(y) - 1, prev) &&
                          idx.single(y, cur) &&
                          idx.single(int64_t(y) + 1, nextRow);
        for (size_t k = b; k < e; ++k)
        {
            const Run& A = runs[k];
            int32_t lo = A.cb + 1;
            int32_t hi = A.ce - 1;
            if (lo > hi)
            {
                emit(y, A.cb, A.ce);
                continue;
            }
            acc.clear();
            if (fast)
            {
                lo = std::max(lo, std::max(prev->cb + 1, cur->cb + 1));
                hi = std::min(hi, std::min(prev->ce - 1, cur->ce - 1));
                lo = std::max(lo, nextRow->cb + 1);
                hi = std::min(hi, nextRow->ce - 1);
                if (lo <= hi)
                    acc.emplace_back(lo, hi);
            }
            else
            {
                acc.emplace_back(lo, hi);
                // acc 已是本行腐蚀区间；与本行再求交是恒等，
                // 省掉（减少 1/3 次 intersectSpans）。
                intersectSpans(int64_t(y) - 1);
                intersectSpans(int64_t(y) + 1);
            }
            int32_t c = A.cb;
            for (const auto& seg : acc)
            {
                if (seg.first > c)
                    emit(y, c, seg.first - 1);
                c = std::max(c, seg.second + 1);
            }
            if (c <= A.ce)
                emit(y, c, A.ce);
        }
    }
    return Region(std::move(outRuns), true);
}

// 3x3 全结构元膨胀 + dilated\region 融合：逐行合并三行扩 1 的区间，
// 再扣掉同一行的 region 游程。输出同样按 (row,cb) 递增且已合并。
Region boundaryOuter(const Region& region, const RowSpans& idx)
{
    const auto& runs = region.runs();
    const BBox bb = region.bbox();
    std::vector<Run> outRuns;
    outRuns.reserve(runs.size() * 2 + 8);
    std::vector<std::pair<int32_t, int32_t>> spans, segs;
    spans.reserve(8);
    segs.reserve(4);

    struct Span
    {
        int32_t cb, ce;
    };
    std::vector<Span> raw;
    raw.reserve(8);

    auto emit = [&](int32_t row, int32_t cb, int32_t ce) {
        if (ce < cb)
            return;
        Run r;
        r.row = row;
        r.cb = cb;
        r.ce = ce;
        outRuns.push_back(r);
    };

    for (int64_t y = int64_t(bb.row1) - 1; y <= int64_t(bb.row2) + 1; ++y)
    {
        raw.clear();
        const Run* a = nullptr;
        const Run* b = nullptr;
        const Run* c = nullptr;
        const bool fast = idx.single(y - 1, a) && idx.single(y, b) &&
                          idx.single(y + 1, c);
        bool pushed = false;
        if (fast)
        {
            // 三个扩 1 区间必须相接/重叠才能合成一个 span。只有 3 个元素，
            // 手写排序（std::sort 在这里的函数调用开销比比较本身还大）。
            const Run* t[3] = {a, b, c};
            auto swapPtr = [&](int i, int j) {
                const Run* tmp = t[i];
                t[i] = t[j];
                t[j] = tmp;
            };
            if (t[1]->cb < t[0]->cb)
                swapPtr(0, 1);
            if (t[2]->cb < t[1]->cb)
                swapPtr(1, 2);
            if (t[1]->cb < t[0]->cb)
                swapPtr(0, 1);
            int32_t uce = t[0]->ce + 1;
            bool contiguous = true;
            for (int k = 1; k < 3; ++k)
            {
                if (t[k]->cb - 1 > uce + 1)
                    contiguous = false;
                uce = std::max(uce, t[k]->ce + 1);
            }
            if (contiguous)
            {
                raw.push_back(Span{t[0]->cb - 1, uce});
                pushed = true;
            }
        }
        if (!pushed)
        {
            size_t n1 = 0, n12 = 0;
            for (int32_t dy = -1; dy <= 1; ++dy)
            {
                size_t rb, re;
                if (!idx.get(y + dy, rb, re))
                    continue;
                for (size_t k = rb; k < re; ++k)
                    raw.push_back(Span{runs[k].cb - 1, runs[k].ce + 1});
                if (dy == -1)
                    n1 = raw.size();
                else if (dy == 0)
                    n12 = raw.size();
            }
            // 三段各自按 cb 有序，两次归并代替 std::sort。
            if (n1 > 0 && n12 > n1)
                std::inplace_merge(
                    raw.begin(), raw.begin() + n1, raw.begin() + n12,
                    [](const Span& x, const Span& z) { return x.cb < z.cb; });
            if (n12 > 0 && raw.size() > n12)
                std::inplace_merge(
                    raw.begin(), raw.begin() + n12, raw.end(),
                    [](const Span& x, const Span& z) { return x.cb < z.cb; });
            else if (n1 > 0 && n12 == 0 && raw.size() > n1)
                std::inplace_merge(
                    raw.begin(), raw.begin() + n1, raw.end(),
                    [](const Span& x, const Span& z) { return x.cb < z.cb; });
        }

        // 合并 raw -> spans
        spans.clear();
        for (const Span& s : raw)
        {
            if (!spans.empty() && s.cb <= spans.back().second + 1)
                spans.back().second = std::max(spans.back().second, s.ce);
            else
                spans.emplace_back(s.cb, s.ce);
        }

        // 取 region 该行游程
        segs.clear();
        size_t rb, re;
        if (idx.get(y, rb, re))
            for (size_t k = rb; k < re; ++k)
                segs.emplace_back(runs[k].cb, runs[k].ce);

        // spans \ segs
        size_t j = 0;
        for (const auto& s : spans)
        {
            int32_t cur = s.first;
            while (j < segs.size() && segs[j].second < cur)
                ++j;
            size_t m = j;
            while (m < segs.size() && segs[m].first <= s.second)
            {
                if (segs[m].first > cur)
                    emit(int32_t(y), cur, segs[m].first - 1);
                cur = std::max(cur, segs[m].second + 1);
                if (cur > s.second)
                    break;
                ++m;
            }
            if (cur <= s.second)
                emit(int32_t(y), cur, s.second);
        }
    }
    return Region(std::move(outRuns), true);
}

} // namespace

static Region boundaryImpl(const Region& region, const std::string& type)
{
    if (type != "inner" && type != "outer" && type != "inner_filled")
        throw std::invalid_argument("boundary: unknown type '" + type + "'");
    if (region.isComplement())
        return Region();
    if (region.runs().empty())
        return Region();

    Region out;
    const bool bprof2 = std::getenv("HV_BOUND_PROF") != nullptr;
    const auto t1 = std::chrono::steady_clock::now();
    if (type == "inner" || type == "outer")
    {
        RowSpans idx;
        idx.build(region);
        const auto t2 = std::chrono::steady_clock::now();
        Region r2 = (type == "inner") ? boundaryInner(region, idx)
                                      : boundaryOuter(region, idx);
        if (bprof2)
            std::fprintf(stderr,
                         "[bound.prof] %s idx=%.3f body=%.3f runs=%zu outRuns=%zu\n",
                         type.c_str(),
                         std::chrono::duration<double, std::milli>(t2 - t1).count(),
                         std::chrono::duration<double, std::milli>(
                             std::chrono::steady_clock::now() - t2).count(),
                         region.runs().size(), r2.runs().size());
        return r2;
    }

    // inner_filled：HRLToCont 的外轮廓点集（每个分量各自取环，孔不算）。
    // 点集不是按行有序的，直接排序合并要 50–60 µs；改用 bbox 位图 +
    // 整字跳零扫行（与 skeleton 的输出扫描同一套做法）更快。
    const bool bprof = std::getenv("HV_BOUND_PROF") != nullptr;
    const auto tb0 = std::chrono::steady_clock::now();
    const std::vector<cv::Point2i> pts = outerContourPixels(region);
    if (bprof)
        std::fprintf(stderr, "[bound.prof] contour pts=%zu %.3f ms\n", pts.size(),
                     std::chrono::duration<double, std::milli>(
                         std::chrono::steady_clock::now() - tb0).count());
    if (pts.empty())
        return out;
    const BBox bb = region.bbox();
    const int w = int(bb.width()) + 2;
    const int h = int(bb.height()) + 2;
    std::vector<uint8_t> grid(size_t(w) * size_t(h), 0);
    for (const cv::Point2i& p : pts)
        grid[size_t(p.y - bb.row1 + 1) * size_t(w) +
             size_t(p.x - bb.col1 + 1)] = 1;
    std::vector<Run> outRuns;
    outRuns.reserve(pts.size());
    for (int r = 1; r < h - 1; ++r)
    {
        const uint8_t* row = grid.data() + size_t(r) * size_t(w);
        int c = 1;
        while (c < w - 1)
        {
            while (c + 8 <= w - 1)
            {
                uint64_t word = 0;
                std::memcpy(&word, row + c, sizeof word);
                if (word)
                    break;
                c += 8;
            }
            if (c >= w - 1)
                break;
            if (!row[c])
            {
                ++c;
                continue;
            }
            const int cb = c;
            while (c < w - 1 && row[c])
                ++c;
            Run run;
            run.row = bb.row1 + r - 1;
            run.cb = bb.col1 + cb - 1;
            run.ce = bb.col1 + c - 2;
            outRuns.push_back(run);
        }
    }
    return Region(std::move(outRuns), true);
}

Region boundary(const Region& region, const std::string& type, int clipWidth,
                int clipHeight)
{
    Region out = boundaryImpl(region, type);
    // HALCON 的 boundary 默认 clip_region='true'：结果裁到当前图像域。
    // 'outer' 在区域贴边时会向外扩 1 像素（512² 上约 2*(w+h)-4 个），
    // 不裁会与 HALCON 相差一圈（COMPARE_REPORT 的 symdiff=1927 即此）。
    if (clipWidth > 0 && clipHeight > 0 && !out.empty())
        out.clip(clipWidth, clipHeight);
    return out;
}

} // namespace hv
