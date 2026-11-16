// HALCON region 形态学算子复现实现。
//
// 数据结构：游程（run-length）region，每段 (row, cb, ce) 闭区间。
// 结构元用“偏移集合”表示：SE = { (dr, dc) }，按行存成连续列区间。
//
// 实现结构对齐 HALCON 的反编译：
//   · 矩形：HRLEroDilRect 的可分离算法——宽度做一次 1D 行段操作，
//     高度用“自身平移求交/求并”的倍增（O(log h) 次 region 级操作），
//     不对每个输出行重复扫结构元；宽度不进入主循环。
//     形状为矩形（Region::shape=1，对应 gen_rectangle1）时走 bbox 快速
//     路径，对应 HRLEroDilRect 的矩形分支。
//   · 圆/任意 SE：HRLMinkowskiAdd2/Sub2——按 SE 的每一行做 1D 行段
//     膨胀/腐蚀，得到中间 region，再与累计结果做 region 级并/交。
//     腐蚀先处理最宽的 SE 行，便于有空集时尽早退出（结果与顺序无关）。
//   · opening/closing：按 HRLOpenClose 的顺序组合，中间结果不裁剪。
//
// 方向约定（实测）：
//   · 膨胀：out = A ⊕ B = ∪_{b∈B} (A + b)，直接用 B 的偏移。
//   · erosion_circle：out = {p | p + (-B) ⊆ A}（Minkowski subtraction，
//     HALCON 文档明确 erosion_circle 不是普通 erosion）；矩形腐蚀以及
//     opening/closing 内部的腐蚀都用 B 本身，偶数尺寸时右侧/下侧多蚀一像素。
//   · 0.5 ≤ R < 1.0（单像素 SE）时 opening/closing 直接返回输入副本，
//     且不执行 clip_region（HALCON 快速路径，实测）。

#include "regionMorphology.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <intrin.h>
#include <limits>
#include <stdexcept>
#include <vector>

namespace match {
namespace regionMorph {
namespace {

using Iv = std::pair<int, int>; // 闭区间 [first, second]

constexpr double kEps = 1e-9;

void normalizeRuns(std::vector<Run>& runs)
{
    if (runs.empty())
        return;
    std::sort(runs.begin(), runs.end(), [](const Run& a, const Run& b) {
        return a.x != b.x ? a.x < b.x : a.y < b.y;
    });
    std::vector<Run> out;
    out.reserve(runs.size());
    for (const Run& r : runs)
    {
        if (r.z < r.y)
            continue;
        if (!out.empty() && out.back().x == r.x && r.y <= out.back().z + 1)
            out.back().z = std::max(out.back().z, r.z);
        else
            out.push_back(r);
    }
    runs.swap(out);
}

// ---------------------------------------------------------------- RL 基础操作

/// 行号平移：所有段 row += dr（不改变行内顺序与规范化状态）。
Region shiftRows(const Region& a, int dr)
{
    if (dr == 0)
        return a;
    Region out;
    out.runs = a.runs;
    for (Run& r : out.runs)
        r.x += dr;
    return out;
}

/// region 并：A ∪ (B + db)，O(段数)。行段都已按 (row,cb) 排序，
/// 同行直接做有序归并；db 在比较行号时加到 B 上，避免整块复制。
Region unionRegionsShift(const Region& a, const Region& b, int db)
{
    Region out;
    out.runs.reserve(a.runs.size() + b.runs.size());
    const Run* pa = a.runs.data();
    const Run* pb = b.runs.data();
    const Run* ea = pa + a.runs.size();
    const Run* eb = pb + b.runs.size();
    while (pa < ea || pb < eb)
    {
        const int rowA = pa < ea ? pa->x : std::numeric_limits<int>::max();
        const int rowB = pb < eb ? pb->x + db : std::numeric_limits<int>::max();
        const int row = std::min(rowA, rowB);
        bool have = false;
        int cb = 0, ce = 0;
        while ((pa < ea && pa->x == row) || (pb < eb && pb->x + db == row))
        {
            const bool takeA =
                (pb >= eb || pb->x + db != row) ||
                (pa < ea && pa->x == row && pa->y <= pb->y);
            const int xcb = takeA ? pa->y : pb->y;
            const int xce = takeA ? pa->z : pb->z;
            if (takeA)
                ++pa;
            else
                ++pb;
            if (!have)
            {
                cb = xcb;
                ce = xce;
                have = true;
            }
            else if (xcb <= ce + 1)
            {
                if (xce > ce)
                    ce = xce;
            }
            else
            {
                out.runs.push_back(Run{row, cb, ce});
                cb = xcb;
                ce = xce;
            }
        }
        if (have)
            out.runs.push_back(Run{row, cb, ce});
    }
    return out;
}

Region unionRegions(const Region& a, const Region& b)
{
    return unionRegionsShift(a, b, 0);
}

/// region 交：A ∩ (B + db)，O(段数)。
Region intersectRegionsShift(const Region& a, const Region& b, int db)
{
    Region out;
    out.runs.reserve(std::min(a.runs.size(), b.runs.size()));
    size_t i = 0, j = 0;
    const size_t na = a.runs.size(), nb = b.runs.size();
    while (i < na && j < nb)
    {
        const int ra = a.runs[i].x, rb = b.runs[j].x + db;
        if (ra < rb)
        {
            ++i;
            continue;
        }
        if (rb < ra)
        {
            ++j;
            continue;
        }
        // 同一行：两个有序区间列表求交
        size_t ia = i, ja = j;
        while (ia < na && a.runs[ia].x == ra)
            ++ia;
        while (ja < nb && b.runs[ja].x + db == rb)
            ++ja;
        size_t pa = i, pb = j;
        while (pa < ia && pb < ja)
        {
            const int lo = std::max(a.runs[pa].y, b.runs[pb].y);
            const int hi = std::min(a.runs[pa].z, b.runs[pb].z);
            if (lo <= hi)
                out.runs.push_back(Run{ra, lo, hi});
            if (a.runs[pa].z < b.runs[pb].z)
                ++pa;
            else
                ++pb;
        }
        i = ia;
        j = ja;
    }
    return out;
}

Region intersectRegions(const Region& a, const Region& b)
{
    return intersectRegionsShift(a, b, 0);
}

/// 水平线膨胀 + 行平移：段 -> [cb+L, ce+R] 且 row += dr；同行合并。
Region dilateLineShift(const Region& a, int L, int R, int dr)
{
    Region out;
    out.runs.reserve(a.runs.size());
    for (const Run& r : a.runs)
    {
        const int row = r.x + dr;
        const int lo = r.y + L, hi = r.z + R;
        if (!out.runs.empty() && out.runs.back().x == row &&
            lo <= out.runs.back().z + 1)
            out.runs.back().z = std::max(out.runs.back().z, hi);
        else
            out.runs.push_back(Run{row, lo, hi});
    }
    return out;
}

/// 水平线腐蚀 + 行平移：段 -> [cb-L, ce-R] 且 row += dr；丢弃空段。
Region erodeLineShift(const Region& a, int L, int R, int dr)
{
    Region out;
    out.runs.reserve(a.runs.size());
    for (const Run& r : a.runs)
    {
        const int lo = r.y - L, hi = r.z - R;
        if (lo <= hi)
            out.runs.push_back(Run{r.x + dr, lo, hi});
    }
    return out;
}

Region dilateLine(const Region& a, int L, int R)
{
    return dilateLineShift(a, L, R, 0);
}

Region erodeLine(const Region& a, int L, int R)
{
    return erodeLineShift(a, L, R, 0);
}

/// 垂直方向按行区间 [lo..hi] 膨胀：∪_{d=lo..hi} shiftRows(A,d)。
/// 用二进制倍增，region 级并操作 O(log n) 次。
Region dilateRows(const Region& a, int lo, int hi)
{
    Region out;
    if (a.runs.empty() || hi < lo)
        return out;
    const long long n = (long long)hi - lo + 1;
    // B[k] = ∪_{d=0..2^k-1} shiftRows(a,d)
    std::vector<Region> B;
    B.push_back(a);
    long long coveredPow = 1;
    int k = 0;
    // 只需要 2^k <= n 的幂；多建一层会引入与结果无关的平移副本。
    while ((coveredPow << 1) <= n)
    {
        B.push_back(unionRegionsShift(B[k], B[k], (int)coveredPow));
        coveredPow <<= 1;
        ++k;
    }
    // 按 n 的二进制块组合
    bool first = true;
    long long covered = 0;
    for (int bit = (int)B.size() - 1; bit >= 0; --bit)
    {
        const long long block = 1LL << bit;
        if ((n & block) == 0)
            continue;
        if (first)
        {
            out = shiftRows(B[bit], lo + (int)covered);
            first = false;
        }
        else
            out = unionRegionsShift(out, B[bit], lo + (int)covered);
        covered += block;
    }
    return out;
}

/// 垂直方向按行区间 [lo..hi] 腐蚀：∩_{d=lo..hi} shiftRows(A,d)。
Region erodeRows(const Region& a, int lo, int hi)
{
    Region out;
    if (a.runs.empty() || hi < lo)
        return out;
    const long long n = (long long)hi - lo + 1;
    std::vector<Region> C;
    C.push_back(a);
    long long coveredPow = 1;
    int k = 0;
    // 只需要 2^k <= n 的幂；多建一层会导致与结果无关的平移交集为空。
    while ((coveredPow << 1) <= n)
    {
        C.push_back(intersectRegionsShift(C[k], C[k], (int)coveredPow));
        if (C.back().runs.empty())
            return out;
        coveredPow <<= 1;
        ++k;
    }
    bool first = true;
    long long covered = 0;
    for (int bit = (int)C.size() - 1; bit >= 0; --bit)
    {
        const long long block = 1LL << bit;
        if ((n & block) == 0)
            continue;
        // C[bit] 是 ∩_{e=0..2^bit-1} shift(a,e) 的“反向”平移约定
        // （第 r 行取 a(r-e)）。要覆盖偏移 [lo+covered .. +block-1]，
        // 需要 shift t 满足 a(r-t-e) = a(r+lo+covered+e')，故
        // t = -(lo+covered+block-1)。偶数高度时这个符号很关键。
        const int t = -(lo + (int)covered + (int)block - 1);
        if (first)
        {
            out = shiftRows(C[bit], t);
            first = false;
        }
        else
            out = intersectRegionsShift(out, C[bit], t);
        if (out.runs.empty())
            return out;
        covered += block;
    }
    return out;
}

// ---------------------------------------------------------------- 结构元

/// 结构元：按行偏移存连续列偏移。rowOffset=dr，区间 [cb,ce] 是 dc 范围。
struct StructuringElement
{
    std::vector<int> rowOffsets;
    std::vector<Iv> colRanges;
};

StructuringElement makeSE(const std::vector<Run>& offsets)
{
    StructuringElement se;
    for (const Run& r : offsets)
    {
        se.rowOffsets.push_back(r.x);
        se.colRanges.emplace_back(r.y, r.z);
    }
    return se;
}

StructuringElement reflectSE(const StructuringElement& se)
{
    StructuringElement out;
    out.rowOffsets.reserve(se.rowOffsets.size());
    out.colRanges.reserve(se.colRanges.size());
    for (size_t i = 0; i < se.rowOffsets.size(); ++i)
    {
        out.rowOffsets.push_back(-se.rowOffsets[i]);
        out.colRanges.emplace_back(-se.colRanges[i].second, -se.colRanges[i].first);
    }
    return out;
}

/// 段列表版水平线腐蚀 + 行平移（不构造 Region，避免逐 SE 行分配）。
inline void erodeLineShiftInto(const std::vector<Run>& a, int L, int R, int dr,
                               std::vector<Run>& out)
{
    out.clear();
    for (const Run& r : a)
    {
        const int lo = r.y - L, hi = r.z - R;
        if (lo <= hi)
            out.push_back(Run{r.x + dr, lo, hi});
    }
}

/// 段列表版 region 交（假定两者都按 (row,cb) 升序）。
inline void intersectInto(const std::vector<Run>& a, const std::vector<Run>& b,
                          std::vector<Run>& out)
{
    out.clear();
    size_t i = 0, j = 0;
    const size_t na = a.size(), nb = b.size();
    while (i < na && j < nb)
    {
        const int ra = a[i].x, rb = b[j].x;
        if (ra < rb)
        {
            ++i;
            continue;
        }
        if (rb < ra)
        {
            ++j;
            continue;
        }
        size_t ia = i, ja = j;
        while (ia < na && a[ia].x == ra)
            ++ia;
        while (ja < nb && b[ja].x == rb)
            ++ja;
        size_t pa = i, pb = j;
        while (pa < ia && pb < ja)
        {
            const int lo = std::max(a[pa].y, b[pb].y);
            const int hi = std::min(a[pa].z, b[pb].z);
            if (lo <= hi)
                out.push_back(Run{ra, lo, hi});
            if (a[pa].z < b[pb].z)
                ++pa;
            else
                ++pb;
        }
        i = ia;
        j = ja;
    }
}

/// 任意 SE 的腐蚀：∩_{dr} erodeLine(shiftRows(A,dr), L,R)。
/// O(SE 行数 × 段数)，与 HALCON HRLMinkowskiSub2 的逐 SE 行结构一致。
/// 中间结果复用三块缓冲（HALCON 也是预分配 RL 后原地求交），
/// 大圆盘（k≈100 行）时省掉约 2000 次/算子 的 vector 分配。
Region erodeSE(const Region& in, const StructuringElement& O)
{
    Region out;
    if (in.runs.empty() || O.rowOffsets.empty())
        return out;
    // 先处理最宽的 SE 行：宽行要求最长连续段，最容易先把交集判空
    // （常见于噪声/细碎区域）。交集与顺序无关，结果不变。
    std::vector<int> order(O.rowOffsets.size());
    for (size_t k = 0; k < order.size(); ++k)
        order[k] = (int)k;
    std::sort(order.begin(), order.end(), [&](int a, int b) {
        const int wa = O.colRanges[a].second - O.colRanges[a].first;
        const int wb = O.colRanges[b].second - O.colRanges[b].first;
        return wa != wb ? wa > wb : O.rowOffsets[a] < O.rowOffsets[b];
    });

    std::vector<Run> cur, part, tmp;
    const size_t cap = in.runs.size() + 8;
    cur.reserve(cap);
    part.reserve(cap);
    tmp.reserve(cap);

    // 约束是 A(r+dr, c+dc)；把输入行平移 -dr，使 A(r+dr) 落到第 r 行。
    erodeLineShiftInto(in.runs, O.colRanges[order[0]].first,
                       O.colRanges[order[0]].second, -O.rowOffsets[order[0]],
                       cur);
    if (cur.empty())
        return out;
    for (size_t oi = 1; oi < order.size(); ++oi)
    {
        const int k = order[oi];
        erodeLineShiftInto(in.runs, O.colRanges[k].first, O.colRanges[k].second,
                           -O.rowOffsets[k], part);
        // 这一 SE 行没有任何可行位置 → 全局交集必为空。
        if (part.empty())
            return Region();
        intersectInto(cur, part, tmp);
        if (tmp.empty())
            return Region();
        cur.swap(tmp);
    }
    out.runs = std::move(cur);
    return out;
}

/// 段列表版水平线膨胀 + 行平移（同行自动合并）。
inline void dilateLineShiftInto(const std::vector<Run>& a, int L, int R, int dr,
                                std::vector<Run>& out)
{
    out.clear();
    for (const Run& r : a)
    {
        const int row = r.x + dr;
        const int lo = r.y + L, hi = r.z + R;
        if (!out.empty() && out.back().x == row && lo <= out.back().z + 1)
            out.back().z = std::max(out.back().z, hi);
        else
            out.push_back(Run{row, lo, hi});
    }
}

/// 段列表版 region 并（两者都按 (row,cb) 升序，同行合并）。
inline void unionInto(const std::vector<Run>& a, const std::vector<Run>& b,
                      std::vector<Run>& out)
{
    out.clear();
    size_t i = 0, j = 0;
    const size_t na = a.size(), nb = b.size();
    int row = 0, cb = 0, ce = 0;
    bool have = false;
    while (i < na || j < nb)
    {
        bool takeA;
        if (i >= na)
            takeA = false;
        else if (j >= nb)
            takeA = true;
        else if (a[i].x != b[j].x)
            takeA = a[i].x < b[j].x;
        else
            takeA = a[i].y <= b[j].y;
        const Run& r = takeA ? a[i] : b[j];
        if (takeA)
            ++i;
        else
            ++j;
        if (!have)
        {
            row = r.x;
            cb = r.y;
            ce = r.z;
            have = true;
        }
        else if (r.x == row && r.y <= ce + 1)
        {
            if (r.z > ce)
                ce = r.z;
        }
        else
        {
            out.push_back(Run{row, cb, ce});
            row = r.x;
            cb = r.y;
            ce = r.z;
        }
    }
    if (have)
        out.push_back(Run{row, cb, ce});
}

/// 任意 SE 的膨胀：∪_{dr} shiftRows(dilateLine(A,L,R), dr)。
Region dilateSE(const Region& in, const StructuringElement& O)
{
    Region out;
    if (in.runs.empty() || O.rowOffsets.empty())
        return out;
    // 先处理最宽的 SE 行：宽行会把同一行内的碎段合并掉，后续 region 并的
    // 中间结果小得多（噪声区域尤其明显）。并集与顺序无关，结果不变。
    std::vector<int> order(O.rowOffsets.size());
    for (size_t k = 0; k < order.size(); ++k)
        order[k] = (int)k;
    std::sort(order.begin(), order.end(), [&](int a, int b) {
        const int wa = O.colRanges[a].second - O.colRanges[a].first;
        const int wb = O.colRanges[b].second - O.colRanges[b].first;
        return wa != wb ? wa > wb : O.rowOffsets[a] < O.rowOffsets[b];
    });

    std::vector<Run> cur, part, tmp;
    const size_t cap = in.runs.size() * 2 + 8;
    cur.reserve(cap);
    part.reserve(cap);
    tmp.reserve(cap);

    bool first = true;
    for (int k : order)
    {
        dilateLineShiftInto(in.runs, O.colRanges[k].first, O.colRanges[k].second,
                            O.rowOffsets[k], part);
        if (part.empty())
            continue;
        if (first)
        {
            cur.swap(part);
            first = false;
        }
        else
        {
            unionInto(cur, part, tmp);
            cur.swap(tmp);
        }
    }
    if (!cur.empty())
        out.runs = std::move(cur);
    return out;
}

Region clipRegion(const Region& in, const Options& opt)
{
    if (!opt.clip)
        return in;
    Region out;
    const int w = opt.imageWidth, h = opt.imageHeight;
    if (w <= 0 || h <= 0)
        return out;
    // 矩形 region 裁剪后仍是矩形：保留形状标志（对应 HALCON 的快速路径）。
    if (in.shape == 1 && !in.runs.empty())
    {
        const int r1 = std::max(0, in.runs.front().x);
        const int r2 = std::min(h - 1, in.runs.back().x);
        const int c1 = std::max(0, in.runs.front().y);
        const int c2 = std::min(w - 1, in.runs.front().z);
        if (r1 <= r2 && c1 <= c2)
        {
            out.runs.reserve((size_t)(r2 - r1 + 1));
            for (int r = r1; r <= r2; ++r)
                out.runs.push_back(Run{r, c1, c2});
            out.shape = 1;
        }
        return out;
    }
    for (const Run& r : in.runs)
    {
        if (r.x < 0 || r.x >= h)
            continue;
        const int lo = std::max(0, r.y), hi = std::min(w - 1, r.z);
        if (lo <= hi)
            out.runs.push_back(Run{r.x, lo, hi});
    }
    return out;
}

// ---------------------------------------------------------------- 矩形快速路径
//
// HALCON 的矩形 worker（HRLEroDilRect）对“形状=矩形”的输入直接做 bbox
// 算术（反编译 sub_1825EEB20 的快速分支）；这里用 Region::shape 复刻。

struct RectBox
{
    int r1 = 0, c1 = 0, r2 = -1, c2 = -1;
};

bool rectBox(const Region& in, RectBox& b)
{
    if (in.shape != 1 || in.runs.empty())
        return false;
    b.r1 = in.runs.front().x;
    b.r2 = in.runs.back().x;
    b.c1 = in.runs.front().y;
    b.c2 = in.runs.front().z;
    return b.r1 <= b.r2 && b.c1 <= b.c2;
}

Region rectFromBox(const RectBox& b)
{
    Region out;
    if (b.r1 > b.r2 || b.c1 > b.c2)
        return out;
    out.runs.reserve((size_t)(b.r2 - b.r1 + 1));
    for (int r = b.r1; r <= b.r2; ++r)
        out.runs.push_back(Run{r, b.c1, b.c2});
    out.shape = 1;
    return out;
}

Region rectErodeFast(const Region& in, int cLo, int cHi, int rLo, int rHi)
{
    RectBox b;
    if (!rectBox(in, b))
        return Region();
    RectBox o;
    o.r1 = b.r1 - rLo;
    o.r2 = b.r2 - rHi;
    o.c1 = b.c1 - cLo;
    o.c2 = b.c2 - cHi;
    return rectFromBox(o);
}

Region rectDilateFast(const Region& in, int cLo, int cHi, int rLo, int rHi)
{
    RectBox b;
    if (!rectBox(in, b))
        return Region();
    RectBox o;
    o.r1 = b.r1 + rLo;
    o.r2 = b.r2 + rHi;
    o.c1 = b.c1 + cLo;
    o.c2 = b.c2 + cHi;
    return rectFromBox(o);
}

void validateClip(const Options& opt)
{
    if (opt.clip && (opt.imageWidth < 0 || opt.imageHeight < 0))
        throw std::invalid_argument("regionMorph: negative image size");
}

} // namespace

// ------------------------------------------------------------------ Region

double Region::area() const
{
    double a = 0;
    for (const Run& r : runs)
        a += (double)(r.z - r.y + 1);
    return a;
}

void Region::normalize()
{
    normalizeRuns(runs);
}

Region MakeRectangle(int row1, int col1, int row2, int col2)
{
    if (row2 < row1)
        std::swap(row1, row2);
    if (col2 < col1)
        std::swap(col1, col2);
    Region out;
    if (row1 > row2 || col1 > col2)
        return out;
    out.runs.reserve((size_t)(row2 - row1 + 1));
    for (int r = row1; r <= row2; ++r)
        out.runs.push_back(Run{r, col1, col2});
    out.shape = 1;
    return out;
}

Region FromMask(const uint8_t* mask, int width, int height)
{
    Region out;
    if (!mask || width <= 0 || height <= 0)
        return out;
    for (int r = 0; r < height; ++r)
    {
        int c = 0;
        while (c < width)
        {
            while (c < width && mask[(size_t)r * width + c] == 0)
                ++c;
            if (c >= width)
                break;
            const int cb = c;
            while (c < width && mask[(size_t)r * width + c] != 0)
                ++c;
            out.runs.push_back(Run{r, cb, c - 1});
        }
    }
    return out;
}

void ToMask(const Region& region, int width, int height, uint8_t* mask)
{
    if (!mask || width <= 0 || height <= 0)
        return;
    std::fill(mask, mask + (size_t)width * height, 0);
    for (const Run& r : region.runs)
    {
        if (r.x < 0 || r.x >= height)
            continue;
        const int lo = std::max(0, r.y), hi = std::min(width - 1, r.z);
        for (int c = lo; c <= hi; ++c)
            mask[(size_t)r.x * width + c] = 1;
    }
}

// ------------------------------------------------------------- 结构元

int CircleSEIndex(double radius)
{
    if (!(radius >= 0.5) || radius > 32768.0)
        throw std::invalid_argument("regionMorph: circle radius must be in [0.5, 32768]");
    return (int)std::floor(2.0 * radius + kEps);
}

std::vector<Run> CircleStructuringElement(double radius)
{
    const int k = CircleSEIndex(radius);
    std::vector<Run> out;
    if (k == 1)
    {
        out.push_back(Run{0, 0, 0});
        return out;
    }
    if (k == 3)
    {
        // HALCON 的特殊小圆：5 像素十字。
        out.push_back(Run{-1, 0, 0});
        out.push_back(Run{0, -1, 1});
        out.push_back(Run{1, 0, 0});
        return out;
    }
    // 每行的列范围解析求（避免 O(k²) 扫描）。整数 sqrt 用 double 估值后
    // 修正，保证与逐像素条件完全一致。
    auto isqrt = [](long long v) -> long long {
        long long r = (long long)std::sqrt(double(v));
        while (r > 0 && r * r > v)
            --r;
        while ((r + 1) * (r + 1) <= v)
            ++r;
        return r;
    };
    const long long k2 = (long long)k * k;
    if ((k & 1) == 0)
    {
        // 圆直径偶数：圆心在两像素之间；条件
        // (2r+1)^2 + (2c+1)^2 <= k^2
        // => |2c+1| <= s = floor(sqrt(k^2 - (2r+1)^2))
        // => c ∈ [-(s+1)/2, (s-1)/2]（整数除法）。
        const int m = k / 2;
        for (int r = -m; r <= m - 1; ++r)
        {
            const long long dr = 2LL * r + 1;
            const long long rem = k2 - dr * dr;
            if (rem <= 0)
                continue;
            const long long s = isqrt(rem);
            if (s <= 0)
                continue;
            const int cLo = int(-((s + 1) / 2));
            const int cHi = int((s - 1) / 2);
            if (cHi >= cLo)
                out.push_back(Run{r, cLo, cHi});
        }
    }
    else
    {
        // 圆直径奇数：圆心在像素中心；条件 4(r^2+c^2) <= k^2
        // => |c| <= floor(sqrt(k^2 - 4r^2)/2)。
        const int m = k / 2;
        for (int r = -m; r <= m; ++r)
        {
            const long long rem = k2 - 4LL * r * r;
            if (rem < 0)
                continue;
            const int cHi = int(isqrt(rem) / 2);
            if (cHi >= 0)
                out.push_back(Run{r, -cHi, cHi});
        }
    }
    return out;
}

std::vector<Run> RectangleStructuringElement(int width, int height)
{
    std::vector<Run> out;
    if (width <= 0 || height <= 0)
        return out;
    // HALCON: 列偏移 [-(w-1)/2 .. w/2]，行偏移 [-(h-1)/2 .. h/2]。
    // 偶数尺寸时右侧/下侧多一像素。
    const int cLo = -((width - 1) / 2), cHi = width / 2;
    const int rLo = -((height - 1) / 2), rHi = height / 2;
    for (int r = rLo; r <= rHi; ++r)
        out.push_back(Run{r, cLo, cHi});
    return out;
}

// ------------------------------------------------------------- 8 个算子

Region ErosionCircle(const Region& in, double radius, const Options& opt)
{
    validateClip(opt);
    const StructuringElement B = makeSE(CircleStructuringElement(radius));
    // erosion_circle = Minkowski subtraction：使用结构元的反射。
    return clipRegion(erodeSE(in, reflectSE(B)), opt);
}

Region DilationCircle(const Region& in, double radius, const Options& opt)
{
    validateClip(opt);
    const StructuringElement B = makeSE(CircleStructuringElement(radius));
    return clipRegion(dilateSE(in, B), opt);
}

Region OpeningCircle(const Region& in, double radius, const Options& opt)
{
    validateClip(opt);
    // 实测：k=1（0.5 <= R < 1，单像素结构元）时 HALCON 直接返回输入的
    // 副本，**不执行 clip_region**（rect(-3..3) 在 clip=1 下仍是 -3..3）。
    // 这是 HRLOpening 对单位结构元的快速路径；erosion_circle/dilation_circle
    // 没有这个行为，仍会裁剪。
    if (CircleSEIndex(radius) == 1)
        return in;
    const StructuringElement B = makeSE(CircleStructuringElement(radius));
    // HALCON opening_circle = erosion1 + minkowski_add1（文档 C 示例），
    // 内部腐蚀用结构元 B 本身（不是 erosion_circle 的 Minkowski 反射）。
    // 中间结果不裁剪，最终裁剪。
    const Region e = erodeSE(in, B);
    return clipRegion(dilateSE(e, B), opt);
}

Region ClosingCircle(const Region& in, double radius, const Options& opt)
{
    validateClip(opt);
    if (CircleSEIndex(radius) == 1)
        return in; // 同 opening_circle：单位结构元的快速路径，不裁剪
    const StructuringElement B = makeSE(CircleStructuringElement(radius));
    // closing = dilation + Minkowski subtraction；实测内部腐蚀使用 B 本身。
    const Region d = dilateSE(in, B);
    return clipRegion(erodeSE(d, B), opt);
}

Region ErosionRectangle1(const Region& in, int width, int height, const Options& opt)
{
    validateClip(opt);
    if (width <= 0 || height <= 0)
        return Region();
    const int cLo = -((width - 1) / 2), cHi = width / 2;
    const int rLo = -((height - 1) / 2), rHi = height / 2;
    if (in.shape == 1)
        return clipRegion(rectErodeFast(in, cLo, cHi, rLo, rHi), opt);
    // 可分离：水平线腐蚀 + 垂直方向倍增交集（HRLEroDilRect 的结构）。
    const Region h = erodeLine(in, cLo, cHi);
    return clipRegion(erodeRows(h, rLo, rHi), opt);
}

Region DilationRectangle1(const Region& in, int width, int height, const Options& opt)
{
    validateClip(opt);
    if (width <= 0 || height <= 0)
        return Region();
    const int cLo = -((width - 1) / 2), cHi = width / 2;
    const int rLo = -((height - 1) / 2), rHi = height / 2;
    if (in.shape == 1)
        return clipRegion(rectDilateFast(in, cLo, cHi, rLo, rHi), opt);
    const Region h = dilateLine(in, cLo, cHi);
    return clipRegion(dilateRows(h, rLo, rHi), opt);
}

Region OpeningRectangle1(const Region& in, int width, int height, const Options& opt)
{
    validateClip(opt);
    if (width <= 0 || height <= 0)
        return Region();
    const int cLo = -((width - 1) / 2), cHi = width / 2;
    const int rLo = -((height - 1) / 2), rHi = height / 2;
    if (in.shape == 1)
        return clipRegion(rectDilateFast(rectErodeFast(in, cLo, cHi, rLo, rHi), cLo, cHi,
                                         rLo, rHi),
                          opt);
    const Region e = erodeRows(erodeLine(in, cLo, cHi), rLo, rHi);
    return clipRegion(dilateRows(dilateLine(e, cLo, cHi), rLo, rHi), opt);
}

Region ClosingRectangle1(const Region& in, int width, int height, const Options& opt)
{
    validateClip(opt);
    if (width <= 0 || height <= 0)
        return Region();
    const int cLo = -((width - 1) / 2), cHi = width / 2;
    const int rLo = -((height - 1) / 2), rHi = height / 2;
    if (in.shape == 1)
        return clipRegion(rectErodeFast(rectDilateFast(in, cLo, cHi, rLo, rHi), cLo, cHi,
                                        rLo, rHi),
                          opt);
    const Region d = dilateRows(dilateLine(in, cLo, cHi), rLo, rHi);
    return clipRegion(erodeRows(erodeLine(d, cLo, cHi), rLo, rHi), opt);
}

// ------------------------------------------------------------- 细化

// HALCON IPThinning（CIPSkel.c 反编译）的直译实现。
// 网格在输入 region 的 bbox 外扩一圈 0；值 1/2 的语义见 HALCON 源码注释。
namespace {

struct ThinGrid
{
    std::vector<uint8_t> cell;
    int width = 0;
    uint8_t& at(int r, int c) { return cell[(size_t)r * width + c]; }
    uint8_t at(int r, int c) const { return cell[(size_t)r * width + c]; }
};

// 候选像素在网格里的线性偏移（HALCON sub_1827DE540 的 v20 缓冲就是
// int32 偏移数组）。邻域用 p[±1]/p[±w] 访问，省掉每次 (r*w+c) 乘法。
using ThinCell = int32_t;

// 每行 run 的下标区间（用于按行求交，避免逐像素扫描）。
struct RowSpan
{
    int first = 0;
    int last = 0;
};

// 主迭代的 0/1/2 邻域删除规则见下面 thinDecideOffBranch
// （CIPSkel.c LABEL_48 决策块的直译，用 int32 偏移访问邻居）。

// 主迭代判定：CIPSkel.c LABEL_48 决策块直译。HALCON 的候选缓冲是
// int32 线性偏移，邻居全用 p[±1]/p[±w] 访问（省掉 r*w+c 乘法）。
inline bool thinDecideOffBranch(const uint8_t* cell, size_t w, int32_t off)
{
    const uint8_t* p = cell + off;
    const uint8_t v77 = p[1], v78 = p[-1];
    const uint8_t v79 = p[-w], v80 = p[-w + 1], v81 = p[-w - 1];
    const uint8_t v82 = p[w - 1], v83 = p[w], v84 = p[w + 1];

    if (v77 == 2)
    {
        if (!v78)
        {
            if ((v79 || !v81) && (v83 || !v82))
                return true;
        }
        else
        {
            if (v79 == 2 && !v83)
                return true;
            if (v78 == 2)
            {
                if (v83 == 2 && !v79)
                    return true;
            }
        }
    }
    else
    {
        if (v79 == 2)
        {
            if (v83)
            {
                if (v78 == 2 && !v77)
                    return true;
            }
            else if ((v78 || !v82) && (v77 || !v84))
            {
                return true;
            }
        }
        else
        {
            if (v78 == 2)
            {
                if (!v77)
                {
                    if ((v83 || !v84) && (v79 || !v80))
                        return true;
                }
                else if (v83 == 2 && !v79)
                    return true;
            }
        }
    }

    if (v83 == 2 && !v79)
    {
        if (v77)
        {
            if (v78 || !v81)
                return true;
        }
        else if (!v80)
        {
            if (!v78 && v81)
            {
                if (v81 != 2 || (v77 | v84 | v83))
                {
                    if (v82 != 2 || (v79 | v80 | v77))
                        return v84 == 2 && !(v78 | v81 | v79);
                    return true;
                }
                return true;
            }
            return true;
        }
    }

    if (v80 == 2 && !(v83 | v82 | v78))
        return true;
    if (v81 != 2 || (v77 | v84 | v83))
    {
        if (v82 != 2 || (v79 | v80 | v77))
            return v84 == 2 && !(v78 | v81 | v79);
        return true;
    }
    return true;
}

// 端点清理的第二趟（LABEL_183）公共判定。
bool thinLabel183(uint8_t up, uint8_t left, uint8_t right, uint8_t down,
                  uint8_t dr, uint8_t dl)
{
    if (up)
    {
        if (left)
            return (right || down || !dr) != 0;
        return (right && (down || !dl)) != 0;
    }
    return false;
}

// 清理第一/第二趟的判定都是 8 邻居的纯函数，做成 3^8 LUT。
// 编码：idx = E + 3W + 9N + 27NE + 81NW + 243SW + 729S + 2187SE。
bool thinCleanup1Pure(uint8_t right, uint8_t left, uint8_t up, uint8_t ur,
                      uint8_t ul, uint8_t dl, uint8_t down, uint8_t dr)
{
    bool special = false, goto153 = false;
    if (down && dl && dr)
    {
        if (!up)
        {
            if (right || !ur)
            {
                if (!left && ul)
                    special = true;
                else
                    return true;
            }
            else
                goto153 = true;
        }
        else
            special = true;
    }
    else
        special = true;
    if (special)
    {
        if (right && dr && ur && !left && (up || !ul) && (down || !dl))
            return true;
        goto153 = true;
    }
    if (goto153)
    {
        const bool cond1 =
            up && ur && ul && !down && (left || !dl) && (right || !dr);
        const bool cond2 =
            left && ul && dl && !right && (down || !dr) && (up || !ur);
        if (cond1 || cond2)
            return true;
    }
    return false;
}

bool thinCleanup2Pure(uint8_t right, uint8_t left, uint8_t up, uint8_t ur,
                      uint8_t ul, uint8_t dl, uint8_t down, uint8_t dr)
{
    if (right && down)
    {
        if (!up && !left && ul)
            return thinLabel183(up, left, right, down, dr, dl);
        return true;
    }
    if (left && down && (up || right || !ur))
        return true;
    return thinLabel183(up, left, right, down, dr, dl);
}

template <bool (*Fn)(uint8_t, uint8_t, uint8_t, uint8_t, uint8_t, uint8_t,
                     uint8_t, uint8_t)>
const uint8_t* cleanupLut()
{
    static const std::vector<uint8_t> lut = [] {
        std::vector<uint8_t> t(6561, 0);
        for (int idx = 0; idx < 6561; ++idx)
        {
            uint8_t v[8];
            int x = idx;
            for (int k = 0; k < 8; ++k)
            {
                v[k] = uint8_t(x % 3);
                x /= 3;
            }
            // v = {E,W,N,NE,NW,SW,S,SE}
            t[size_t(idx)] = Fn(v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7])
                                 ? 1
                                 : 0;
        }
        return t;
    }();
    return lut.data();
}

inline unsigned thinNeighborIndexOff(const uint8_t* cell, size_t w, int32_t off)
{
    const uint8_t* p = cell + off;
    return unsigned(p[1]) + 3u * unsigned(p[-1]) + 9u * unsigned(p[-w]) +
           27u * unsigned(p[-w + 1]) + 81u * unsigned(p[-w - 1]) +
           243u * unsigned(p[w - 1]) + 729u * unsigned(p[w]) +
           2187u * unsigned(p[w + 1]);
}

/// 一趟清理：两次扫描 + 存活/提升，返回是否有删除（CIPSkel.c 785-950 行）。
bool thinCleanupPass(ThinGrid& g, std::vector<ThinCell>& cells)
{
    const int n = (int)cells.size();
    const uint8_t* lut1 = cleanupLut<&thinCleanup1Pure>();
    const uint8_t* lut2 = cleanupLut<&thinCleanup2Pure>();
    uint8_t* const cell = g.cell.data();
    const size_t w = size_t(g.width);

    // ---- 第一趟扫描
    for (int i = 0; i < n; ++i)
    {
        const ThinCell p = cells[i];
        if (lut1[thinNeighborIndexOff(cell, w, p)])
            cell[p] = 0;
    }

    // ---- 第二趟扫描
    for (int j = 0; j < n; ++j)
    {
        const ThinCell p = cells[j];
        if (lut2[thinNeighborIndexOff(cell, w, p)])
            cell[p] = 0;
    }

    // ---- 保留存活像素，被删像素的 4 邻域 2→1 提升为下一轮候选
    std::vector<ThinCell> next;
    next.reserve(cells.size());
    bool changed = false;
    for (const ThinCell p : cells)
    {
        if (cell[p])
            next.push_back(p);
        else
        {
            changed = true;
            const int32_t nb[4] = {p + 1, p - 1, p + int32_t(w),
                                   p - int32_t(w)};
            for (int k = 0; k < 4; ++k)
                if (cell[nb[k]] == 2)
                {
                    cell[nb[k]] = 1;
                    next.push_back(nb[k]);
                }
        }
    }
    cells.swap(next);
    return changed;
}

} // namespace

Region Thinning(const Region& in)
{
    Region out;
    if (in.runs.empty())
        return out;

    int row0 = in.runs[0].x, row1 = row0;
    int col0 = in.runs[0].y, col1 = in.runs[0].z;
    for (const Run& r : in.runs)
    {
        row0 = std::min(row0, r.x);
        row1 = std::max(row1, r.x);
        col0 = std::min(col0, r.y);
        col1 = std::max(col1, r.z);
    }

    ThinGrid g;
    g.width = col1 - col0 + 3; // 左右各 1 像素背景
    g.cell.assign((size_t)(row1 - row0 + 3) * g.width, 0);
    auto grid = [&](int row, int col) -> uint8_t& {
        return g.at(row - row0 + 1, col - col0 + 1);
    };

    // 网格初始化：每段首尾为 1，内部为 2。
    for (const Run& run : in.runs)
    {
        if (run.z < run.y)
            continue;
        grid(run.x, run.y) = 1;
        grid(run.x, run.z) = 1;
        const int inner = run.z - run.y - 1;
        if (inner > 0)
            std::memset(&grid(run.x, run.y + 1), 2, size_t(inner));
    }

    // 候选：每段首尾，以及“上方或下方为空”的内部像素（标为 1）。
    // 旧实现逐像素扫描整段内部（O(area)）；这里用相邻两行的 run 区间
    // 求交，再对段内部做区间差——只在真正是边界的位置产生候选。
    // 判据 up(c)==0 || down(c)==0 等价于“c 不在 (上 ∩ 下) 里”。
    std::vector<RowSpan> rowIdx(size_t(row1 - row0 + 1));
    for (int i = 0; i < (int)in.runs.size(); ++i)
    {
        RowSpan& ri = rowIdx[size_t(in.runs[i].x - row0)];
        if (ri.last == 0)
        {
            ri.first = i;
            ri.last = i + 1;
        }
        else
            ri.last = i + 1;
    }

    std::vector<ThinCell> cand;
    cand.reserve((size_t)in.runs.size() * 2 + 64);
    std::vector<std::pair<int, int>> overlap;
    overlap.reserve(16);
    for (int i = 0; i < (int)in.runs.size(); ++i)
    {
        const Run& run = in.runs[i];
        if (run.z < run.y)
            continue;
        const int gr = run.x - row0 + 1;
        const int gw = g.width;
        const int gl = run.y - col0 + 1; // 段左端（网格列）
        cand.push_back(gr * gw + gl);
        if (run.z == run.y)
            continue;
        cand.push_back(gr * gw + (run.z - col0 + 1));
        const int inner = run.z - run.y - 1;
        if (inner <= 0)
            continue;

        // 上/下两行覆盖区间的交集（列坐标，闭区间）。
        overlap.clear();
        const RowSpan* up = (run.x > row0) ? &rowIdx[size_t(run.x - row0 - 1)]
                                           : nullptr;
        const RowSpan* dn = (run.x < row1) ? &rowIdx[size_t(run.x - row0 + 1)]
                                           : nullptr;
        const std::vector<Run>* rv = &in.runs;
        if (up && up->last > up->first && dn && dn->last > dn->first)
        {
            int a = up->first, b = dn->first;
            while (a < up->last && b < dn->last)
            {
                const Run& ra = (*rv)[a];
                const Run& rb = (*rv)[b];
                const int lo = std::max(int(ra.y), int(rb.y));
                const int hi = std::min(int(ra.z), int(rb.z));
                if (lo <= hi)
                    overlap.emplace_back(lo, hi);
                if (ra.z < rb.z)
                    ++a;
                else
                    ++b;
            }
        }

        // 在 [run.y+1, run.z-1] 里减去 overlap，剩下的就是候选。
        int seg = run.y + 1;
        const int segEnd = run.z - 1;
        for (const auto& iv : overlap)
        {
            if (iv.second < seg)
                continue;
            if (iv.first > segEnd)
                break;
            if (iv.first > seg)
            {
                const int gapEnd = std::min(iv.first - 1, segEnd);
                for (int c = seg; c <= gapEnd; ++c)
                {
                    const int off = gr * gw + (c - col0 + 1);
                    cand.push_back(off);
                    g.cell[size_t(off)] = 1;
                }
            }
            seg = std::max(seg, iv.second + 1);
            if (seg > segEnd)
                break;
        }
        if (seg <= segEnd)
        {
            for (int c = seg; c <= segEnd; ++c)
            {
                const int off = gr * gw + (c - col0 + 1);
                cand.push_back(off);
                g.cell[size_t(off)] = 1;
            }
        }
    }

    // 主体迭代。
    uint8_t* const cell = g.cell.data();
    const size_t w = size_t(g.width);
    std::vector<ThinCell> removed;
    std::vector<ThinCell> promoted;
    removed.reserve(cand.size());
    promoted.reserve(cand.size());
    while (true)
    {
        removed.clear();
        for (const ThinCell p : cand)
            // 扫描阶段不修改网格（删除在 promoted 阶段统一做），所以
            // 候选中心必然仍是 1；不再重复读 cell[p]。
            if (thinDecideOffBranch(cell, w, p))
                removed.push_back(p);
        if (removed.empty())
            break;
        promoted.clear();
        for (const ThinCell p : removed)
        {
            cell[p] = 0;
            const int32_t nb[4] = {p + 1, p + int32_t(w), p - 1,
                                   p - int32_t(w)};
            for (int k = 0; k < 4; ++k)
                if (cell[nb[k]] == 2)
                {
                    cell[nb[k]] = 1;
                    promoted.push_back(nb[k]);
                }
        }
        cand.swap(promoted);
    }

    // 一次性 2×2 角点预清理（CIPSkel.c 755-793 行）。
    std::vector<ThinCell> cells;
    cells.reserve(g.cell.size() / 8);
    const size_t gwid = size_t(g.width);
    const int gh = (int)g.cell.size() / g.width;
    for (int r = 1; r < gh - 1; ++r)
    {
        const uint8_t* row = g.cell.data() + size_t(r) * size_t(g.width);
        int c = 1;
        // 骨架很稀疏：整字为 0 时一次跳 8 列，再用最低置位定位到具体字节。
        while (c + 8 <= g.width - 1)
        {
            uint64_t w = 0;
            std::memcpy(&w, row + c, sizeof w);
            if (!w)
            {
                c += 8;
                continue;
            }
            unsigned long bit = 0;
            _BitScanForward64(&bit, w);
            c += int(bit >> 3);
            cells.push_back(int32_t(size_t(r) * gwid + size_t(c)));
            ++c;
        }
        for (; c < g.width - 1; ++c)
            if (row[c])
                cells.push_back(int32_t(size_t(r) * gwid + size_t(c)));
    }
    for (const ThinCell p : cells)
    {
        const int32_t wo = int32_t(gwid);
        const uint8_t dn = cell[p + wo], dr = cell[p + wo + 1],
                      dl = cell[p + wo - 1];
        const uint8_t up = cell[p - wo], ur = cell[p - wo + 1],
                      ul = cell[p - wo - 1];
        const uint8_t lf = cell[p - 1], rt = cell[p + 1];
        const bool cond = (dr && dn && rt && !up && !ul && !lf) ||
                          (ur && rt && up && !lf && !dl && !dn) ||
                          (ul && up && lf && !dn && !dr && !rt) ||
                          (dl && lf && dn && !rt && !ur && !up);
        if (cond)
            cell[p] = 0;
    }
    cells.erase(std::remove_if(cells.begin(), cells.end(),
                              [&](const ThinCell p) { return !cell[p]; }),
                cells.end());

    // 迭代清理直到稳定。
    while (!cells.empty())
    {
        if (!thinCleanupPass(g, cells) || cells.empty())
            break;
    }

    // 输出区域（恢复原始坐标）。
    out.runs.reserve(cells.size());
    for (int r = 1; r < gh - 1; ++r)
    {
        const uint8_t* row = g.cell.data() + size_t(r) * size_t(g.width);
        int c = 1;
        while (c < g.width - 1)
        {
            // 与 cells 收集相同：整字为 0 时跳 8 列。
            while (c + 8 <= g.width - 1)
            {
                uint64_t w = 0;
                std::memcpy(&w, row + c, sizeof w);
                if (w)
                    break;
                c += 8;
            }
            if (c >= g.width - 1)
                break;
            if (!row[c])
            {
                ++c;
                continue;
            }
            const int cb = c;
            while (c < g.width - 1 && row[c])
                ++c;
            out.runs.push_back(Run{row0 + r - 1, col0 + cb - 1, col0 + c - 2});
        }
    }
    return out;
}

// ---------------------------------------------------------------- 任意结构元

Region ErosionSE(const Region& in, const Region& se)
{
    if (in.empty() || se.empty())
        return Region();
    return erodeSE(in, makeSE(se.runs));
}

Region DilationSE(const Region& in, const Region& se)
{
    if (in.empty() || se.empty())
        return Region();
    return dilateSE(in, makeSE(se.runs));
}

Region OpeningSE(const Region& in, const Region& se)
{
    if (in.empty() || se.empty())
        return Region();
    const StructuringElement O = makeSE(se.runs);
    return dilateSE(erodeSE(in, O), O);
}

} // namespace regionMorph
} // namespace match
