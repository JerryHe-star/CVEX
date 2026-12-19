#include <chrono>
#include <cstdio>
#include <cstdlib>
#include "region_primitives.h"

#include "region_bridge.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <memory>
#include <stdexcept>

#include <opencv2/imgproc.hpp>

namespace hv {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kEps = 1e-9;

struct Pt
{
    double x = 0.0; // col
    double y = 0.0; // row
};

double dist2(const Pt& a, const Pt& b)
{
    const double dx = a.x - b.x;
    const double dy = a.y - b.y;
    return dx * dx + dy * dy;
}

// ---------------------------------------------------------------- MEC

Pt circleCenter2(const Pt& a, const Pt& b)
{
    return {0.5 * (a.x + b.x), 0.5 * (a.y + b.y)};
}

bool inside(const Pt& c, double r2, const Pt& p)
{
    return dist2(c, p) <= r2 + 1e-7;
}

// 三点外接圆；退化时返回最大两点圆。
void circleFrom3(const Pt& a, const Pt& b, const Pt& c, Pt& center,
                 double& r2)
{
    const double ax = a.x, ay = a.y, bx = b.x, by = b.y, cx = c.x, cy = c.y;
    const double d = 2.0 * (ax * (by - cy) + bx * (cy - ay) + cx * (ay - by));
    if (std::abs(d) < 1e-12)
    {
        // 共线：取最远两点
        const double ab = dist2(a, b), ac = dist2(a, c), bc = dist2(b, c);
        if (ab >= ac && ab >= bc)
        {
            center = circleCenter2(a, b);
            r2 = ab * 0.25;
        }
        else if (ac >= bc)
        {
            center = circleCenter2(a, c);
            r2 = ac * 0.25;
        }
        else
        {
            center = circleCenter2(b, c);
            r2 = bc * 0.25;
        }
        return;
    }
    const double ux = ((ax * ax + ay * ay) * (by - cy) +
                       (bx * bx + by * by) * (cy - ay) +
                       (cx * cx + cy * cy) * (ay - by)) /
                      d;
    const double uy = ((ax * ax + ay * ay) * (cx - bx) +
                       (bx * bx + by * by) * (ax - cx) +
                       (cx * cx + cy * cy) * (bx - ax)) /
                      d;
    center = {ux, uy};
    r2 = dist2(center, a);
}

// 最小包围圆（像素中心）。
CircleParams mec(std::vector<Pt> pts)
{
    if (pts.empty())
        return {0.0, 0.0, 0.0};
    // 固定洗牌，保证可复现
    uint32_t state = 12345u;
    for (size_t i = pts.size(); i > 1; --i)
    {
        state = state * 1664525u + 1013904223u;
        size_t j = size_t(state % i);
        std::swap(pts[i - 1], pts[j]);
    }
    Pt c{0.0, 0.0};
    double r2 = -1.0;
    for (size_t i = 0; i < pts.size(); ++i)
    {
        if (r2 >= 0.0 && inside(c, r2, pts[i]))
            continue;
        c = pts[i];
        r2 = 0.0;
        for (size_t j = 0; j < i; ++j)
        {
            if (inside(c, r2, pts[j]))
                continue;
            c = circleCenter2(pts[i], pts[j]);
            r2 = dist2(c, pts[i]);
            for (size_t k = 0; k < j; ++k)
            {
                if (inside(c, r2, pts[k]))
                    continue;
                circleFrom3(pts[i], pts[j], pts[k], c, r2);
            }
        }
    }
    return {c.y, c.x, std::sqrt(std::max(0.0, r2))};
}

// ---------------------------------------------------------------- 凸包

double cross(const Pt& o, const Pt& a, const Pt& b)
{
    return (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);
}

std::vector<Pt> hull(std::vector<Pt> pts)
{
    if (pts.size() <= 1)
        return pts;
    // 前提：pts 已按 (y,x) 升序——rowExtremePoints 逐行输出 (cb,row)、(ce,row)，
    // 天然满足。这样可以用“y 为主序”的单调链，省掉 std::sort（在 300 区域
    // 基准上凸包从 17 µs 降到 5 µs；顶点集与 x 主序版本逐点相同）。
    // 与 x 主序镜像：共线时 pop 的条件变成 cross >= 0。
    // 注意：这里用下标写预分配缓冲（vector(2n) 的零初始化是顺序写，很快），
    // reserve + push_back 反而因逐元素容量检查更慢（实测 rect2_len1 6.4→6.9）。
    std::vector<Pt> h(2 * pts.size());
    size_t k = 0;
    for (size_t i = 0; i < pts.size(); ++i)
    {
        while (k >= 2 && cross(h[k - 2], h[k - 1], pts[i]) >= 0)
            --k;
        h[k++] = pts[i];
    }
    const size_t lower = k + 1;
    for (size_t i = pts.size() - 1; i-- > 0;)
    {
        while (k >= lower && cross(h[k - 2], h[k - 1], pts[i]) >= 0)
            --k;
        h[k++] = pts[i];
    }
    h.resize(k - 1);
    return h;
}

double wrapPiHalfOpen(double phi)
{
    // (-pi/2, pi/2]
    while (phi <= -0.5 * kPi)
        phi += kPi;
    while (phi > 0.5 * kPi)
        phi -= kPi;
    return phi;
}

double wrapPiHalfClosed(double phi)
{
    // [-pi/2, pi/2)
    while (phi < -0.5 * kPi)
        phi += kPi;
    while (phi >= 0.5 * kPi)
        phi -= kPi;
    return phi;
}

} // namespace

// ---------------------------------------------------------------- 查询

AreaInfo areaCenter(const Region& region)
{
    AreaInfo info;
    double sr = 0.0, sc = 0.0;
    for (const Run& r : region.runs())
    {
        const double len = double(r.length());
        info.area += r.length();
        sr += double(r.row) * len;
        sc += 0.5 * (double(r.cb) + double(r.ce)) * len;
    }
    if (info.area > 0)
    {
        info.row = sr / double(info.area);
        info.col = sc / double(info.area);
    }
    if (region.isComplement())
        info.area = -info.area;
    return info;
}

BBox border(const Region& region)
{
    return region.bbox();
}

namespace {

// 凸包顶点只可能来自每行的最左/最右像素（行内其他 run 端点落在该行
// 两极端点之间的线段上）。按“行极值”构造可把输入从 2·runs 降到 2·rows；
// 与“所有 run 端点”的凸包顶点集相同。输出严格按 (row,col) 升序，
// hull() 依赖这个前提（省掉排序，见 hull 的注释）。
std::vector<Pt> rowExtremePoints(const Region& region)
{
    std::vector<Pt> pts;
    const std::vector<Run>& runs = region.runs();
    pts.reserve(size_t(region.bbox().height()) * 2);
    size_t i = 0;
    while (i < runs.size())
    {
        const int32_t row = runs[i].row;
        const double cb = double(runs[i].cb);
        double ce = double(runs[i].ce);
        size_t j = i + 1;
        while (j < runs.size() && runs[j].row == row)
        {
            ce = double(runs[j].ce);
            ++j;
        }
        pts.push_back({cb, double(row)});
        if (ce != cb)
            pts.push_back({ce, double(row)});
        i = j;
    }
    return pts;
}

} // namespace

std::vector<cv::Point2d> convexHullPoints(const Region& region)
{
    std::vector<Pt> h = hull(rowExtremePoints(region));
    std::vector<cv::Point2d> out;
    out.reserve(h.size());
    for (const Pt& p : h)
        out.emplace_back(p.x, p.y);
    return out;
}

namespace {

// HRLInterpol（RVA 0x2866400）的逐行槽值。
// 输入一条从 (r1,c1) 到 (r2,c2) 的边（会按行交换成 r1<=r2），输出一槽一行
// （row 升序）：行主导时是 Bresenham 列；列主导时取该行所有 Bresenham 列的
// 最左（right=false）或最右（right=true）——对应 a8 标志的 0/1 语义。
void interpolSlots(int32_t r1, int32_t c1, int32_t r2, int32_t c2, bool right,
                   std::vector<std::pair<int32_t, int32_t>>& out)
{
    if (r1 == r2 && c1 == c2)
    {
        out.emplace_back(r1, c1);
        return;
    }
    if (r2 < r1)
    {
        std::swap(r1, r2);
        std::swap(c1, c2);
    }
    const int32_t dr = r2 - r1;
    const int32_t dc = c2 - c1;
    const int32_t dca = std::abs(dc);
    if (dca <= dr)
    {
        // 行主导：每行一个 Bresenham 列。HALCON 对 dc>0 用 err>=0 步进，
        // 对 dc<0 用 err>0 步进（严格/非严格差是原码的取整约定）。
        int32_t col = c1;
        int32_t err = 2 * dca - dr;
        const int32_t delta = 2 * (dca - dr);
        const bool inc = dc >= 0;
        for (int32_t y = r1; y <= r2; ++y)
        {
            out.emplace_back(y, col);
            if (y == r2)
                break;
            const bool step = inc ? (err >= 0) : (err > 0);
            if (step)
            {
                col += inc ? 1 : -1;
                err += delta;
            }
            else
            {
                err += 2 * dca;
            }
        }
        return;
    }

    // 列主导：按列生成 Bresenham 点，再按行取最左/最右列。
    // 行号单调（step=±1），故边扫边归并每行的 min/max，无需按行
    // 分配的 lo/hi 数组（原实现对每条边两次堆分配）。
    int32_t col = dc > 0 ? c1 : c2;
    int32_t row = dc > 0 ? r1 : r2;
    const int32_t step = dc > 0 ? 1 : -1;
    const bool strict = dc <= 0; // dc<0 时 err>0 才换行
    int32_t err = 2 * dr - dca;
    const int32_t delta = 2 * (dr - dca);
    const size_t start = out.size();

    int32_t curRow = row;
    int32_t mn = col;
    int32_t mx = col;
    auto emit = [&](int32_t y, int32_t c) {
        if (y != curRow)
        {
            out.emplace_back(curRow, right ? mx : mn);
            curRow = y;
            mn = c;
            mx = c;
        }
        else
        {
            if (c < mn)
                mn = c;
            if (c > mx)
                mx = c;
        }
    };
    auto stepCond = [&](int32_t e) { return strict ? (e > 0) : (e >= 0); };

    const int32_t ncol = dca + 1;
    int32_t i = 0;
    while (i + 1 < ncol)
    {
        emit(row, col);
        if (stepCond(err))
        {
            row += step;
            err += delta;
        }
        else
        {
            err += 2 * dr;
        }
        emit(row, col + 1);
        if (stepCond(err))
        {
            row += step;
            err += delta;
        }
        else
        {
            err += 2 * dr;
        }
        col += 2;
        i += 2;
    }
    if (i < ncol)
        emit(row, col);
    out.emplace_back(curRow, right ? mx : mn);

    // dc<0 时沿列从右往左走，行号递减；翻转子区间得到行升序。
    if (dc < 0)
        std::reverse(out.begin() + std::ptrdiff_t(start), out.end());
}

// HConvexHull（RVA 0x27FBAA0）的顶点：左端点下凸包 + 底点 + 右端点上凸包。
// 斜率比较用 (dy << 15) / dx 的整数除法（向零截断），与 HALCON 逐位一致。
std::vector<std::pair<int32_t, int32_t>> convexHullVertices(const Region& region)
{
    const std::vector<Run>& runs = region.runs();
    // 单个 vector 同时承载 (row,col)，省掉 pr/pc/out 三次分配。
    std::vector<std::pair<int32_t, int32_t>> h;
    h.reserve(runs.size() + 2);
    auto slope = [](int32_t dy, int32_t dx) -> int64_t {
        if (dx == 0)
            return 0;
        return (int64_t(dy) << 15) / dx;
    };
    auto addLower = [&](int32_t row, int32_t col) {
        while (h.size() >= 2)
        {
            const int64_t s1 = slope(h[h.size() - 1].second - h[h.size() - 2].second,
                                     h[h.size() - 1].first - h[h.size() - 2].first);
            const int64_t s2 = slope(col - h.back().second, row - h.back().first);
            if (s1 >= s2)
                h.pop_back();
            else
                break;
        }
        h.emplace_back(row, col);
    };

    h.emplace_back(runs.front().row, runs.front().cb);
    int32_t lastRow = runs.front().row;
    for (size_t i = 1; i < runs.size(); ++i)
    {
        const Run& r = runs[i];
        if (r.row > lastRow)
        {
            addLower(r.row, r.cb);
            lastRow = r.row;
        }
    }

    const Run& last = runs.back();
    if (last.ce != h.back().second)
        h.emplace_back(last.row, last.ce);

    // 上凸包：从倒数第二个 run 反向扫描，只处理 row 严格变小的行。
    const size_t base = h.size();
    int32_t v19 = last.row;
    for (size_t i = runs.size() - 1; i-- > 0;)
    {
        const Run& r = runs[i];
        if (r.row < v19)
        {
            while (h.size() > base)
            {
                const int64_t s1 =
                    slope(h[h.size() - 1].second - h[h.size() - 2].second,
                          h[h.size() - 1].first - h[h.size() - 2].first);
                const int64_t s2 = slope(r.ce - h.back().second, r.row - h.back().first);
                if (s1 >= s2)
                    h.pop_back();
                else
                    break;
            }
            h.emplace_back(r.row, r.ce);
            v19 = r.row;
        }
    }

    if (!h.empty() && h.front().second == h.back().second)
        h.pop_back();
    return h;
}

} // namespace

std::vector<std::pair<int32_t, int32_t>> regionConvexHullVertices(
    const Region& region)
{
    std::vector<std::pair<int32_t, int32_t>> v = convexHullVertices(region);
    // HALCON get_region_convex returns the hull in the opposite traversal
    // direction, starting at the rightmost vertex of the topmost row.
    std::reverse(v.begin(), v.end());
    if (!v.empty())
    {
        size_t best = 0;
        for (size_t i = 1; i < v.size(); ++i)
        {
            if (v[i].first < v[best].first ||
                (v[i].first == v[best].first &&
                 v[i].second > v[best].second))
                best = i;
        }
        std::rotate(v.begin(), v.begin() + best, v.end());
    }
    return v;
}

Region convexHullRegion(const Region& region)
{
    // HRLConvex（RVA 0x27FB5C0）的快速路径：单个游程，或带“凸原始
    // region”标志（gen_circle/gen_ellipse/gen_rectangle*）时直接返回输入。
    if (region.runs().size() <= 1 || region.isRectangle() ||
        region.convexPrimitive())
        return region;

    const std::vector<std::pair<int32_t, int32_t>> verts =
        convexHullVertices(region);
    if (verts.empty())
        return Region();
    if (verts.size() == 1)
    {
        Region out;
        out.addRun(verts[0].first, verts[0].second, verts[0].second);
        return out;
    }

    // HRLConvex 的两条槽链：
    //   · 左链写 (row, cb)（下凸包边，a8=0，每行取首个槽）；
    //   · 右链写 (row, ce)（上凸包边，a8=1，每行取末个槽）。
    // 相邻边共享顶点行：后一条边的首槽覆盖前一条边的末槽（反编译里
    // out.nruns += slots - 1 的语义），这决定了顶点行最终取哪条边的值。
    // 直接写入 left/right（每条边先弹掉共享顶点），省掉中间 slots 与 insert。
    std::vector<std::pair<int32_t, int32_t>> left, right;
    const size_t hcap = size_t(region.bbox().height()) + 2;
    left.reserve(hcap);
    right.reserve(hcap);
    auto addEdge = [](std::vector<std::pair<int32_t, int32_t>>& dst,
                      int32_t r1, int32_t c1, int32_t r2, int32_t c2,
                      bool rightChain) {
        if (!dst.empty())
            dst.pop_back(); // 共享顶点：由本条边覆盖
        interpolSlots(r1, c1, r2, c2, rightChain, dst);
    };

    if (verts.size() == 2)
    {
        // count==2 走 HRLConvex 的单独分支：同一线段分别按 a8=0/1 写两遍。
        addEdge(left, verts[0].first, verts[0].second, verts[1].first,
                verts[1].second, false);
        addEdge(right, verts[0].first, verts[0].second, verts[1].first,
                verts[1].second, true);
    }
    else
    {
        for (size_t i = 0; i + 1 < verts.size(); ++i)
        {
            if (verts[i + 1].first <= verts[i].first)
                continue;
            addEdge(left, verts[i].first, verts[i].second, verts[i + 1].first,
                    verts[i + 1].second, false);
        }
        if (verts.front().first != verts.back().first)
            addEdge(right, verts.front().first, verts.front().second,
                    verts.back().first, verts.back().second, true);
        for (size_t j = verts.size() - 1; j > 0; --j)
        {
            if (verts[j - 1].first <= verts[j].first)
                continue;
            addEdge(right, verts[j].first, verts[j].second, verts[j - 1].first,
                    verts[j - 1].second, true);
        }
    }

    // 同一槽位被左右两链各写一次：row 由后写的右链决定。
    // 两条链的行号严格递增（相邻边共享顶点已覆盖），故可直接构造
    // 已归一化的 Region，跳过逐行 addRun 的检查与缓存失效。
    std::vector<Run> hullRuns;
    hullRuns.reserve(std::min(left.size(), right.size()));
    const size_t n = std::min(left.size(), right.size());
    for (size_t k = 0; k < n; ++k)
    {
        const int32_t row = right[k].first;
        const int32_t cb = left[k].second;
        const int32_t ce = right[k].second;
        if (cb <= ce)
            hullRuns.emplace_back(row, cb, ce);
    }
    return Region(std::move(hullRuns), true);
}

CircleParams smallestCircle(const Region& region)
{
    std::vector<Pt> pts;
    for (const Run& r : region.runs())
    {
        pts.push_back({double(r.cb), double(r.row)});
        pts.push_back({double(r.ce), double(r.row)});
    }
    CircleParams c = mec(std::move(pts));
    c.radius += 0.5;
    if (region.runs().size() == 1 && region.runs()[0].length() >= 1)
    {
        // 单 run 的闭式解与 HALCON 一致，同时避免 MEC 的数值抖动。
        const Run& r = region.runs()[0];
        c.row = double(r.row);
        c.col = 0.5 * (double(r.cb) + double(r.ce));
        c.radius = 0.5 * double(r.length() - 1) + 0.5;
    }
    if (c.radius < 0.5)
        c.radius = 0.5;
    return c;
}

CircleParams innerCircle(const Region& region)
{
    // HRLInnerCircle（RVA 0x28584E0，size 0x420）的逐行复刻。
    //
    // 原理：HALCON 不在连续距离场上求圆心，而是对整数“直径” k 做二分：
    //   · 结构元是 HRLCircle(0,0,k/2) 生成的数字圆盘（与形态学
    //     CircleStructuringElement 相同：k=floor(2R)，偶数直径的圆心在
    //     两像素之间、奇数直径在像素中心）；
    //   · 用 HRLMinkowskiSub2 做 Minkowski 减法（即按反射结构元腐蚀）；
    //     结果非空 ⇔ 圆盘能放在某个整数位置；
    //   · 腐蚀结果的“首个像素”（行优先、同行取最左）就是 HALCON 返回的
    //     圆心；k 为偶数时圆心再 +0.5（数字圆盘圆心在两像素之间）。
    // 二分按反编译的原始步进（含失败分支对 mid+1 的复测），保证与 HALCON
    // 同样的边界行为；退化分支（单游程 / bbox 高为 1 / 上界为 1）返回 0.5。
    const std::vector<Run>& runs = region.runs();
    if (runs.empty())
        return {0.0, 0.0, 0.0};

    const BBox bb = region.bbox();
    if (runs.size() == 1 || bb.height() <= 1)
        return {double(runs.front().row), double(runs.front().cb), 0.5};

    // 直径上界：数字圆盘在行/列方向的跨度都等于 k，故
    // k <= min(bbox 宽, bbox 高)。HALCON 用 min(高, 最大弦长)；
    // max chord <= bbox 宽，因此这个上界不会截掉可行解。
    const int64_t maxK = std::min(bb.width(), bb.height());
    if (maxK <= 1)
        return {double(runs.front().row), double(runs.front().cb), 0.5};

    const match::regionMorph::Region morphIn = toRegionMorph(region);
    auto erodeDisk = [&](int64_t k) {
        // ErosionCircle = erodeSE(in, reflect(CircleSE(R)))，正是
        // HRLMinkowskiSub2 的反射结构元语义。R=k/2 时 floor(2R)=k。
        return match::regionMorph::ErosionCircle(morphIn, 0.5 * double(k));
    };


    int64_t lo = 1; // 反编译 v20：已知可行直径的下界
    int64_t hi = maxK; // 反编译 v19：min(bbox 高, 最大弦长)
    int64_t centerRow = runs.front().row;
    int64_t centerCol = runs.front().cb;
    int64_t bestK = 1;

    while (true)
    {
        const int64_t mid = (lo + hi) / 2;
        const match::regionMorph::Region er = erodeDisk(mid + 1);
        if (!er.runs.empty())
        {
            lo = mid + 1;
            centerRow = er.runs.front().x;
            centerCol = er.runs.front().y;
        }
        else
        {
            // 失败分支：反编译还额外测一次 mid+1（直径 mid+2），命中即
            // 以 k=mid+2 结束（0x28586D2–0x2858756）。
            if (mid + 1 < hi)
            {
                const match::regionMorph::Region er2 = erodeDisk(mid + 2);
                if (!er2.runs.empty())
                {
                    centerRow = er2.runs.front().x;
                    centerCol = er2.runs.front().y;
                    bestK = mid + 2;
                    break;
                }
            }
            hi = mid;
        }
        if (!(hi > lo))
        {
            bestK = lo;
            break;
        }
    }

    double row = double(centerRow);
    double col = double(centerCol);
    if ((bestK % 2) == 0)
    {
        row += 0.5;
        col += 0.5;
    }
    return {row, col, 0.5 * double(bestK)};
}

Rect2Params smallestRectangle(const Region& region)
{
    std::vector<Pt> h = hull(rowExtremePoints(region));
    Rect2Params out;
    if (h.empty())
        return out;
    if (h.size() == 1)
    {
        out.row = h[0].y;
        out.col = h[0].x;
        return out;
    }

    // 候选矩形的 phi/len；len1 是长边，phi 用 HALCON 约定。
    auto candidate = [](double ux, double uy, double w, double hh,
                        double& len1, double& len2, double& phi) {
        if (w >= hh)
        {
            len1 = 0.5 * w;
            len2 = 0.5 * hh;
            phi = std::abs(w - hh) < 1e-9 ? 0.5 * kPi
                                          : -std::atan2(uy, ux);
        }
        else
        {
            len1 = 0.5 * hh;
            len2 = 0.5 * w;
            phi = -std::atan2(ux, -uy);
        }
        phi = wrapPiHalfOpen(phi);
        if (phi <= -0.5 * kPi + 1e-12)
            phi = 0.5 * kPi;
    };
    auto axisScore = [](double phi) {
        double r = std::fmod(std::fabs(phi), 0.5 * kPi);
        return std::min(r, 0.5 * kPi - r);
    };

    double bestArea = std::numeric_limits<double>::infinity();
    double bestScore = std::numeric_limits<double>::infinity();
    double bestPhi = 0.0;
    double bux = 1.0, buy = 0.0; // 最佳 u 方向（col,row）
    double bcu = 0.0, bcv = 0.0, bw = 0.0, bh = 0.0;
    for (size_t i = 0; i < h.size(); ++i)
    {
        const Pt& a = h[i];
        const Pt& b = h[(i + 1) % h.size()];
        double ux = b.x - a.x, uy = b.y - a.y;
        const double len = std::sqrt(ux * ux + uy * uy);
        if (len < kEps)
            continue;
        ux /= len;
        uy /= len;
        const double vx = -uy, vy = ux;
        double minu = std::numeric_limits<double>::infinity(), maxu = -minu;
        double minv = minu, maxv = -minu;
        for (const Pt& p : h)
        {
            const double pu = p.x * ux + p.y * uy;
            const double pv = p.x * vx + p.y * vy;
            minu = std::min(minu, pu);
            maxu = std::max(maxu, pu);
            minv = std::min(minv, pv);
            maxv = std::max(maxv, pv);
        }
        const double w = maxu - minu, hh = maxv - minv;
        const double area = w * hh;
        double l1 = 0.0, l2 = 0.0, ph = 0.0;
        candidate(ux, uy, w, hh, l1, l2, ph);
        const double score = axisScore(ph);
        const bool better =
            area < bestArea - 1e-9 ||
            (area <= bestArea + 1e-9 &&
             (score < bestScore - 1e-12 ||
              (std::abs(score - bestScore) <= 1e-12 &&
               std::fabs(ph) > std::fabs(bestPhi) + 1e-12)));
        if (better)
        {
            bestArea = area;
            bestScore = score;
            bestPhi = ph;
            bux = ux;
            buy = uy;
            bcu = 0.5 * (minu + maxu);
            bcv = 0.5 * (minv + maxv);
            bw = w;
            bh = hh;
        }
    }

    double phi;
    double len1, len2;
    candidate(bux, buy, bw, bh, len1, len2, phi);
    // v = (-uy, ux)（col,row）
    out.row = bcu * buy + bcv * bux;
    out.col = bcu * bux - bcv * buy;
    out.phi = phi;
    out.len1 = len1;
    out.len2 = len2;
    return out;
}

cv::Rect innerRectangle1(const Region& region)
{
    const BBox bb = region.bbox();
    if (region.empty() || bb.empty())
        return {};
    const int w = int(bb.width());
    const int h = int(bb.height());
    cv::Mat mask = cv::Mat::zeros(h, w, CV_8U);
    for (const Run& r : region.runs())
    {
        const int y = int(r.row - bb.row1);
        mask.row(y).colRange(int(r.cb - bb.col1),
                             int(r.ce - bb.col1) + 1)
            .setTo(1);
    }

    // 直方图法求最大全 1 矩形；tie 时优先更大的 row2（HALCON 实测）。
    std::vector<int> height(w, 0);
    int bestArea = 0, bestR1 = 0, bestC1 = 0, bestR2 = -1, bestC2 = -1;
    for (int y = 0; y < h; ++y)
    {
        for (int x = 0; x < w; ++x)
            height[x] = mask.at<uint8_t>(y, x) ? height[x] + 1 : 0;
        std::vector<int> st;
        for (int x = 0; x <= w; ++x)
        {
            const int cur = (x == w) ? 0 : height[x];
            while (!st.empty() && height[st.back()] >= cur)
            {
                const int hh = height[st.back()];
                st.pop_back();
                const int left = st.empty() ? 0 : st.back() + 1;
                const int area = hh * (x - left);
                const int width = x - left;
                const int r2 = y;
                const int r1 = y - hh + 1;
                const int bestWidth = bestC2 - bestC1 + 1;
                if (area > bestArea ||
                    (area == bestArea &&
                     (width > bestWidth ||
                      (width == bestWidth && r2 > bestR2))))
                {
                    bestArea = area;
                    bestR1 = r1;
                    bestC1 = left;
                    bestR2 = r2;
                    bestC2 = x - 1;
                }
            }
            st.push_back(x);
        }
    }
    if (bestR2 < 0)
        return {};
    return cv::Rect(bestC1 + bb.col1, bestR1 + bb.row1,
                    bestC2 - bestC1 + 1, bestR2 - bestR1 + 1);
}

Moments2 centralMoments2(const Region& region)
{
    const AreaInfo ac = areaCenter(region);
    Moments2 m;
    if (ac.area <= 0)
        return m;
    double m20 = 0.0, m02 = 0.0, m11 = 0.0;
    for (const Run& r : region.runs())
    {
        const int64_t n = r.length();
        const double dr = double(r.row) - ac.row;
        const double cb = double(r.cb) - ac.col;
        const double ce = double(r.ce) - ac.col;
        // sum_{k=0}^{n-1} (cb + k) 与平方和
        const double sum = double(n) * cb + 0.5 * double(n) * double(n - 1);
        const double sum2 =
            double(n) * cb * cb +
            2.0 * cb * (0.5 * double(n) * double(n - 1)) +
            (double(n - 1) * double(n) * double(2 * n - 1)) / 6.0;
        m20 += dr * dr * double(n);
        m02 += sum2;
        m11 += dr * sum;
    }
    m.m20 = m20;
    m.m02 = m02;
    m.m11 = m11;
    // HALCON moments_region_2nd 的 ia/ib 是二阶矩矩阵（未除以面积）
    // 的特征值；elliptic_axis 才把矩除以面积。
    const double half = 0.5 * (m20 + m02);
    const double root = std::sqrt(0.25 * (m20 - m02) * (m20 - m02) +
                                  m11 * m11);
    m.ia = half + root;
    m.ib = half - root;
    return m;
}

EllipseParams ellipseAxis(const Region& region)
{
    EllipseParams e;
    const AreaInfo ac = areaCenter(region);
    if (ac.area <= 0)
        return e;
    const Moments2 m = centralMoments2(region);
    const double mu20 = m.m20 / double(ac.area);
    const double mu02 = m.m02 / double(ac.area);
    const double mu11 = m.m11 / double(ac.area);
    const double half = 0.5 * (mu20 + mu02);
    const double root =
        std::sqrt(0.25 * (mu20 - mu02) * (mu20 - mu02) + mu11 * mu11);
    const double l1 = half + root;
    const double l2 = half - root;
    e.ra = 2.0 * std::sqrt(std::max(0.0, l1));
    e.rb = 2.0 * std::sqrt(std::max(0.0, l2));
    // HALCON 的 phi：主轴的“屏幕角”取反，且 pi/2 归一化到 -pi/2。
    double phi = 0.5 * std::atan2(-2.0 * mu11, mu02 - mu20);
    phi = wrapPiHalfClosed(phi);
    if (phi == 0.5 * kPi)
        phi = -0.5 * kPi;
    e.phi = phi;
    return e;
}

double orientationAngle(const Region& region)
{
    return ellipseAxis(region).phi;
}

double orientationRegion(const Region& region)
{
    if (region.empty())
        return 0.0;
    const AreaInfo ac = areaCenter(region);
    if (ac.area <= 0)
        return 0.0;
    const EllipseParams e = ellipseAxis(region);
    // 点、以及水平/垂直直线没有可用的方向翻转；斜线仍按轮廓点判定。
    if (e.ra <= 0.0)
        return e.phi;
    if (e.rb <= 0.0)
    {
        const double ax = std::fabs(std::fmod(std::fabs(e.phi), kPi));
        const double d0 = std::min(ax, kPi - ax);
        const double d90 = std::fabs(d0 - 0.5 * kPi);
        if (d0 < 1e-9 || d90 < 1e-9)
            return e.phi;
    }

    // 离质心最远的像素；行优先、严格更大，取第一个。
    // 行内距离平方是凸二次函数，最大值只可能在 run 端点取得，
    // 因此只需检查每行每个 run 的 cb/ce（顺序仍是行优先、列升序）。
    bool found = false;
    double best = -1.0;
    int32_t br = 0, bc = 0;
    for (const Run& r : region.runs())
    {
        const double dy = double(r.row) - ac.row;
        for (int32_t c : {r.cb, r.ce})
        {
            const double dx = double(c) - ac.col;
            const double d2 = dx * dx + dy * dy;
            if (!found || d2 > best)
            {
                found = true;
                best = d2;
                br = r.row;
                bc = c;
            }
        }
    }
    if (!found)
        return e.phi;
    const double dx = double(bc) - ac.col;
    const double dy = double(br) - ac.row;
    // 旋转坐标系的列坐标：x' = dx*cos(phi) - dy*sin(phi)
    const double xr = dx * std::cos(e.phi) - dy * std::sin(e.phi);
    double phi = e.phi;
    if (xr < 0.0)
        phi += kPi;
    while (phi >= kPi)
        phi -= 2.0 * kPi;
    while (phi < -kPi)
        phi += 2.0 * kPi;
    return phi;
}

// ------------------------------------------------- region_features 原语

namespace {

int64_t intersectionAreaImpl(const Region& a, const Region& b)
{
    const auto& ra = a.runs();
    const auto& rb = b.runs();
    size_t i = 0, j = 0;
    int64_t total = 0;
    while (i < ra.size() && j < rb.size())
    {
        if (ra[i].row < rb[j].row)
        {
            ++i;
            continue;
        }
        if (ra[i].row > rb[j].row)
        {
            ++j;
            continue;
        }
        // 同一行：两两求区间交
        const int32_t row = ra[i].row;
        size_t iEnd = i, jEnd = j;
        while (iEnd < ra.size() && ra[iEnd].row == row)
            ++iEnd;
        while (jEnd < rb.size() && rb[jEnd].row == row)
            ++jEnd;
        for (size_t x = i; x < iEnd; ++x)
            for (size_t y = j; y < jEnd; ++y)
            {
                const int32_t lo = std::max(ra[x].cb, rb[y].cb);
                const int32_t hi = std::min(ra[x].ce, rb[y].ce);
                if (lo <= hi)
                    total += int64_t(hi) - lo + 1;
            }
        i = iEnd;
        j = jEnd;
    }
    return total;
}

} // namespace

namespace {

// 简易并查集（run 数最多几万，路径压缩即可）。
class UnionFind
{
public:
    explicit UnionFind(size_t n) : parent_(n)
    {
        for (size_t i = 0; i < n; ++i)
            parent_[i] = int32_t(i);
    }
    int32_t find(int32_t x)
    {
        int32_t r = x;
        while (parent_[size_t(r)] != r)
            r = parent_[size_t(r)];
        while (parent_[size_t(x)] != r)
        {
            const int32_t next = parent_[size_t(x)];
            parent_[size_t(x)] = r;
            x = next;
        }
        return r;
    }
    void unite(int32_t a, int32_t b)
    {
        const int32_t ra = find(a), rb = find(b);
        if (ra != rb)
            parent_[size_t(ra)] = rb;
    }

private:
    std::vector<int32_t> parent_;
};

// 行号 -> run 下标区间（runs 已按 (row,cb) 排序）。
struct RowIndex
{
    const std::vector<Run>& runs;
    int32_t row1;
    int32_t height;
    std::vector<int32_t> start;

    explicit RowIndex(const Region& region)
        : runs(region.runs()), row1(region.bbox().row1),
          height(int32_t(region.bbox().height())),
          start(size_t(height) + 1, 0)
    {
        for (const Run& r : runs)
            ++start[size_t(r.row - row1) + 1];
        for (int32_t y = 0; y < height; ++y)
            start[size_t(y) + 1] += start[size_t(y)];
    }
    bool row(int64_t y, size_t& b, size_t& e) const
    {
        if (y < row1 || y >= int64_t(row1) + height)
        {
            b = e = 0;
            return false;
        }
        b = size_t(start[size_t(y - row1)]);
        e = size_t(start[size_t(y - row1) + 1]);
        return b < e;
    }
};

// 快速判定“每行一个游程且相邻行重叠”的 region 必然单连通（环形等多
// 游程行返回 false，由调用方回退到并查集）。避免为常见的大块区域付出
// 一次并查集分配。
bool sureSingleComponent(const Region& region)
{
    const std::vector<Run>& runs = region.runs();
    if (runs.empty())
        return true;
    size_t i = 0;
    bool have = false;
    int32_t prevRow = 0, prevCb = 0, prevCe = 0;
    while (i < runs.size())
    {
        const int32_t row = runs[i].row;
        size_t j = i + 1;
        while (j < runs.size() && runs[j].row == row)
            ++j;
        if (j - i != 1)
            return false;
        if (have)
        {
            if (row != prevRow + 1)
                return false;
            if (runs[i].cb > prevCe + 1 || runs[i].ce + 1 < prevCb)
                return false;
        }
        prevRow = row;
        prevCb = runs[i].cb;
        prevCe = runs[i].ce;
        have = true;
        i = j;
    }
    return true;
}

// 填孔后的 region（HALCON contlength 只算外轮廓；孔洞的内部边界不计）。
// 背景按 4 连通分解，不接触 bbox 外一圈的背景分量视为孔。
Region filledRegion(const Region& region)
{
    const std::vector<Run>& runs = region.runs();
    if (runs.empty())
        return region;
    const BBox bb = region.bbox();
    const int32_t r0 = bb.row1 - 1, r1 = bb.row2 + 1;
    const int32_t c0 = bb.col1 - 1, c1 = bb.col2 + 1;

    std::vector<Run> bg;
    {
        const RowIndex idx(region);
        bg.reserve(runs.size() + size_t(r1 - r0 + 1));
        for (int32_t y = r0; y <= r1; ++y)
        {
            size_t b, e;
            const bool has = idx.row(y, b, e);
            int32_t cur = c0;
            if (has)
            {
                for (size_t k = b; k < e; ++k)
                {
                    const int32_t lo = std::max(runs[k].cb, c0);
                    const int32_t hi = std::min(runs[k].ce, c1);
                    if (lo > cur)
                        bg.push_back(Run{y, cur, lo - 1});
                    cur = std::max(cur, hi + 1);
                    if (cur > c1)
                        break;
                }
            }
            if (cur <= c1)
                bg.push_back(Run{y, cur, c1});
        }
    }

    std::vector<int32_t> bgStart(size_t(r1 - r0) + 2, 0);
    for (const Run& r : bg)
        ++bgStart[size_t(r.row - r0) + 1];
    for (size_t y = 0; y < size_t(r1 - r0) + 1; ++y)
        bgStart[y + 1] += bgStart[y];
    auto bgRow = [&](int32_t y, size_t& b, size_t& e) {
        b = size_t(bgStart[size_t(y - r0)]);
        e = size_t(bgStart[size_t(y - r0) + 1]);
    };

    UnionFind uf(bg.size());
    for (int32_t y = r0; y < r1; ++y)
    {
        size_t a0, a1, b0, b1;
        bgRow(y, a0, a1);
        bgRow(y + 1, b0, b1);
        size_t p = a0, q = b0;
        while (p < a1 && q < b1)
        {
            if (bg[p].ce < bg[q].cb)
            {
                ++p;
                continue;
            }
            if (bg[q].ce < bg[p].cb)
            {
                ++q;
                continue;
            }
            uf.unite(int32_t(p), int32_t(q));
            if (bg[p].ce < bg[q].ce)
                ++p;
            else if (bg[q].ce < bg[p].ce)
                ++q;
            else
            {
                ++p;
                ++q;
            }
        }
    }
    std::vector<char> border(bg.size(), 0);
    for (size_t i = 0; i < bg.size(); ++i)
    {
        const Run& r = bg[i];
        if (r.row == r0 || r.row == r1 || r.cb == c0 || r.ce == c1)
            border[size_t(uf.find(int32_t(i)))] = 1;
    }

    std::vector<Run> holeRuns;
    holeRuns.reserve(bg.size());
    for (size_t i = 0; i < bg.size(); ++i)
        if (!border[size_t(uf.find(int32_t(i)))])
            holeRuns.push_back(bg[i]);
    return unionRegion(region, Region(std::move(holeRuns), true));
}

} // namespace

TopologyInfo topology(const Region& region)
{
    TopologyInfo info;
    const std::vector<Run>& runs = region.runs();
    if (runs.empty())
        return info;

    // ---- 前景：8 连通（相邻行 run 区间在 ±1 内相接）
    UnionFind fg(runs.size());
    {
        const RowIndex idx(region);
        for (int64_t y = region.bbox().row1; y < region.bbox().row2; ++y)
        {
            size_t a0, a1, b0, b1;
            if (!idx.row(y, a0, a1) || !idx.row(y + 1, b0, b1))
                continue;
            size_t i = a0, j = b0;
            while (i < a1 && j < b1)
            {
                const Run& A = runs[i];
                const Run& B = runs[j];
                if (A.ce + 1 < B.cb)
                {
                    ++i;
                    continue;
                }
                if (B.ce + 1 < A.cb)
                {
                    ++j;
                    continue;
                }
                fg.unite(int32_t(i), int32_t(j));
                if (A.ce < B.ce)
                    ++i;
                else if (B.ce < A.ce)
                    ++j;
                else
                {
                    ++i;
                    ++j;
                }
            }
        }
    }
    std::vector<bool> seen(runs.size(), false);
    for (size_t i = 0; i < runs.size(); ++i)
    {
        const int32_t root = fg.find(int32_t(i));
        if (!seen[size_t(root)])
        {
            seen[size_t(root)] = true;
            ++info.components;
        }
    }

    // ---- 背景：4 连通（补齐 bbox 外一圈，洞=不接触外框的背景分量）
    const BBox bb = region.bbox();
    const int32_t r0 = bb.row1 - 1, r1 = bb.row2 + 1;
    const int32_t c0 = bb.col1 - 1, c1 = bb.col2 + 1;
    std::vector<Run> bg;
    {
        const RowIndex idx(region);
        bg.reserve(runs.size() + size_t(r1 - r0 + 1));
        for (int32_t y = r0; y <= r1; ++y)
        {
            size_t b, e;
            const bool has = idx.row(y, b, e);
            int32_t cur = c0;
            if (has)
            {
                for (size_t k = b; k < e; ++k)
                {
                    const int32_t lo = std::max(runs[k].cb, c0);
                    const int32_t hi = std::min(runs[k].ce, c1);
                    if (lo > cur)
                        bg.push_back(Run{y, cur, lo - 1});
                    cur = std::max(cur, hi + 1);
                    if (cur > c1)
                        break;
                }
            }
            if (cur <= c1)
                bg.push_back(Run{y, cur, c1});
        }
    }

    // 背景 run 的行索引
    std::vector<int32_t> bgStart(size_t(r1 - r0) + 2, 0);
    for (const Run& r : bg)
        ++bgStart[size_t(r.row - r0) + 1];
    for (size_t y = 0; y < size_t(r1 - r0) + 1; ++y)
        bgStart[y + 1] += bgStart[y];
    auto bgRow = [&](int32_t y, size_t& b, size_t& e) {
        b = size_t(bgStart[size_t(y - r0)]);
        e = size_t(bgStart[size_t(y - r0) + 1]);
    };

    UnionFind bgUf(bg.size());
    for (int32_t y = r0; y < r1; ++y)
    {
        size_t a0, a1, b0, b1;
        bgRow(y, a0, a1);
        bgRow(y + 1, b0, b1);
        size_t i = a0, j = b0;
        while (i < a1 && j < b1)
        {
            const Run& A = bg[i];
            const Run& B = bg[j];
            if (A.ce < B.cb)
            {
                ++i;
                continue;
            }
            if (B.ce < A.cb)
            {
                ++j;
                continue;
            }
            bgUf.unite(int32_t(i), int32_t(j));
            if (A.ce < B.ce)
                ++i;
            else if (B.ce < A.ce)
                ++j;
            else
            {
                ++i;
                ++j;
            }
        }
    }

    std::vector<char> border(bg.size(), 0);
    std::vector<int64_t> area(bg.size(), 0);
    for (size_t i = 0; i < bg.size(); ++i)
    {
        const Run& r = bg[i];
        area[size_t(bgUf.find(int32_t(i)))] += r.length();
        if (r.row == r0 || r.row == r1 || r.cb == c0 || r.ce == c1)
            border[size_t(bgUf.find(int32_t(i)))] = 1;
    }
    std::vector<bool> counted(bg.size(), false);
    for (size_t i = 0; i < bg.size(); ++i)
    {
        const int32_t root = bgUf.find(int32_t(i));
        if (counted[size_t(root)])
            continue;
        counted[size_t(root)] = true;
        if (!border[size_t(root)])
        {
            ++info.holes;
            info.areaHoles += area[size_t(root)];
        }
    }

    info.euler = info.components - info.holes;
    return info;
}

// contlength：HRLToCont 的轮廓是「外边界 crack 环 → 每条边界边取相邻前景像素、
// 连续重复去重」得到的像素链。链上相邻点只会差 1 或对角，因此长度只取决于
// 两类网格顶点：
//   · 2 个边相邻前景像素：轮廓直穿，贡献 1 个轴向步；
//   · 3 个前景像素（凹角）：贡献 1 个对角步；
//   · 2 个对角前景像素：轮廓两次经过该顶点，贡献 2 个对角步；
//   · 1 个前景像素（凸角）：前后是同一像素，不产生步。
// 孔洞不计 → 先填孔；孤立单像素的退化轮廓 HALCON 记长度 1。
// 注意：HALCON 按 8 连通分量分别求外轮廓再求和，所以嵌套在别的分量
// 孔洞里的孤岛也要单独计算（见公开的 contLength 包装）。
namespace {

/// 一行游程的“状态翻转”流：每个游程在 cb 处 0→1、在 ce+1 处 1→0。
/// 两行翻转流归并、去重后，相邻翻转之间的列上两行状态都恒定，
/// 于是逐列判定可压缩成「段内列数 × (a≠b)」一次累加，只需在
/// 翻转列上做 2×2 顶点判定。
struct ToggleStream
{
    const Run* runs;
    size_t i;
    size_t end;
    int phase; // 0: cb（→1），1: ce+1（→0）

    bool done() const { return i >= end; }

    int64_t pos() const
    {
        return phase == 0 ? int64_t(runs[i].cb) : int64_t(runs[i].ce) + 1;
    }

    int nextState() const { return phase == 0 ? 1 : 0; }

    void bump()
    {
        if (++phase == 2)
        {
            phase = 0;
            ++i;
        }
    }
};

/// 网格顶点（列 s 与 s+1 之间）的轮廓长度贡献：4 个相邻像素里
/// 2 个边相邻前景 → 1 个轴向步；3 个前景（凹角）→ 1 个对角步；
/// 2 个对角前景 → 2 个对角步；0/1/4 个 → 0。
inline void addCorner(int64_t& axis, int64_t& diag, int a0, int a1, int b0,
                      int b1)
{
    const int n = a0 + a1 + b0 + b1;
    if (n == 3)
    {
        diag += 1;
        return;
    }
    if (n != 2)
        return;
    if ((a0 && a1) || (b0 && b1) || (a0 && b0) || (a1 && b1))
        axis += 1;
    else
        diag += 2;
}

double contLengthComponent(const Region& region)
{
    if (region.empty())
        return 0.0;

    int64_t axis = 0, diag = 0;

    // 每行只有一个游程时不可能有孔（孔必然在某行内形成两段前景），
    // 于是 filledRegion 是恒等变换，可以整段跳过（它要建背景游程 +
    // 并查集 + 合并）。199/300 个基准形状含多游程行，其余走快路。
    bool singleRunRows = true;
    {
        const std::vector<Run>& rr = region.runs();
        for (size_t i = 1; i < rr.size(); ++i)
            if (rr[i].row == rr[i - 1].row)
            {
                singleRunRows = false;
                break;
            }
    }
    Region filledStorage;
    const Region* filled = &region;
    if (!singleRunRows)
    {
        filledStorage = filledRegion(region);
        filled = &filledStorage;
    }
    const std::vector<Run>& runs = filled->runs();
    const BBox bb = filled->bbox();
    const RowIndex idx(*filled);

    for (int64_t y = bb.row1 - 1; y <= bb.row2; ++y)
    {
        size_t x0, x1, y0, y1;
        const bool hx = idx.row(y, x0, x1);
        const bool hy = idx.row(y + 1, y0, y1);
        if (!hx && !hy)
            continue;

        ToggleStream ta{runs.data(), x0, x1, 0};
        ToggleStream tb{runs.data(), y0, y1, 0};
        int a = 0, b = 0;
        int64_t p = 0;
        bool first = true;

        for (;;)
        {
            bool ok = false;
            int64_t k = 0;
            if (!ta.done())
            {
                k = ta.pos();
                ok = true;
            }
            if (!tb.done())
            {
                const int64_t w = tb.pos();
                if (!ok || w < k)
                {
                    k = w;
                    ok = true;
                }
            }
            if (!ok)
                break;

            int a2 = a, b2 = b;
            while (!ta.done() && ta.pos() == k)
            {
                a2 = ta.nextState();
                ta.bump();
            }
            while (!tb.done() && tb.pos() == k)
            {
                b2 = tb.nextState();
                tb.bump();
            }

            // 段 [p, k-1] 内两行状态恒为 (a,b)：每个列顶点贡献
            // 「恰好一行覆盖」的 1 个轴向步（k-1-p 个顶点）。
            if (!first)
            {
                const int64_t cnt = k - 1 - p;
                if (cnt > 0 && a != b)
                    axis += cnt;
            }
            addCorner(axis, diag, a, a2, b, b2);
            a = a2;
            b = b2;
            p = k;
            first = false;
        }
    }

    // 孤立单像素分量：HContLength 对「两点重合」的退化轮廓返回 1。
    int64_t isolated = 0;
    for (size_t i = 0; i < runs.size(); ++i)
    {
        if (runs[i].length() != 1)
            continue;
        bool conn = false;
        for (int dr = -1; dr <= 1 && !conn; dr += 2)
        {
            size_t b, e;
            if (!idx.row(int64_t(runs[i].row) + dr, b, e))
                continue;
            for (size_t k = b; k < e; ++k)
            {
                if (int64_t(runs[k].cb) > int64_t(runs[i].ce) + 1)
                    break;
                if (int64_t(runs[k].ce) >= int64_t(runs[i].cb) - 1)
                {
                    conn = true;
                    break;
                }
            }
        }
        if (!conn)
            ++isolated;
    }

    return double(axis + isolated) + double(diag) * std::sqrt(2.0);
}

} // namespace

// ------------------------------------------------- region 集合运算 / 距离

int64_t intersectionArea(const Region& a, const Region& b)
{
    return intersectionAreaImpl(a, b);
}

namespace {

Region intersectRegionPlain(const Region& a, const Region& b);
Region unionRegionPlain(const Region& a, const Region& b);
Region differenceRegionPlain(const Region& a, const Region& b);

} // namespace

Region intersectRegion(const Region& a, const Region& b)
{
    // HALCON HRLInters 的标志分派：
    //   ~A ∩ ~B = ~(A ∪ B)；~A ∩ B = B \ A；A ∩ ~B = A \ B。
    if (a.isComplement() && b.isComplement())
    {
        Region out = unionRegionPlain(a, b);
        out.setComplement(true);
        return out;
    }
    if (a.isComplement())
        return differenceRegionPlain(b, a);
    if (b.isComplement())
        return differenceRegionPlain(a, b);
    return intersectRegionPlain(a, b);
}

namespace {

// 普通（非补集）region 的并集：HRLMergePacked 的单遍归并。
Region unionRegionPlain(const Region& a, const Region& b)
{
    const auto& ra = a.runs();
    const auto& rb = b.runs();
    std::vector<Run> out;
    out.reserve(ra.size() + rb.size());

    // 单指针归并：按 (row,cb) 取下一个游程，能并进当前输出游程就并，
    // 否则落盘并开启新游程。比逐行分组更少分支（对应 HRLMergePacked）。
    size_t i = 0, j = 0;
    int32_t curRow = 0, curCb = 0, curCe = 0;
    bool have = false;
    while (i < ra.size() || j < rb.size())
    {
        const Run* r;
        if (j >= rb.size() ||
            (i < ra.size() && (ra[i].row < rb[j].row ||
                               (ra[i].row == rb[j].row && ra[i].cb <= rb[j].cb))))
            r = &ra[i++];
        else
            r = &rb[j++];

        if (have && r->row == curRow && r->cb <= curCe + 1)
        {
            if (r->ce > curCe)
                curCe = r->ce;
            continue;
        }
        if (have)
        {
            out.emplace_back();
            out.back().row = curRow;
            out.back().cb = curCb;
            out.back().ce = curCe;
        }
        curRow = r->row;
        curCb = r->cb;
        curCe = r->ce;
        have = true;
    }
    if (have)
    {
        out.emplace_back();
        out.back().row = curRow;
        out.back().cb = curCb;
        out.back().ce = curCe;
    }
    return Region(std::move(out), true);
}

// 普通 region 的 A \ B：按行分组，对每个 A 游程扣掉所有 B 游程。
Region differenceRegionPlain(const Region& a, const Region& b)
{
    const auto& ra = a.runs();
    const auto& rb = b.runs();
    Region out;
    // A\B 最多 nA+nB 段（与 HRLSymmDifference 的临时 RL 容量一致）。
    out.reserve(ra.size() + rb.size());
    size_t j = 0;
    for (size_t i = 0; i < ra.size(); ++i)
    {
        const Run& A = ra[i];
        while (j < rb.size() && rb[j].row < A.row)
            ++j;
        if (j >= rb.size() || rb[j].row > A.row)
        {
            out.addRun(A.row, A.cb, A.ce);
            continue;
        }
        int32_t cur = A.cb;
        const int32_t end = A.ce;
        size_t k = j;
        for (; k < rb.size() && rb[k].row == A.row; ++k)
        {
            const Run& B = rb[k];
            if (B.ce < cur)
                continue;
            if (B.cb > end)
                break;
            if (B.cb > cur)
                out.addRun(A.row, cur, B.cb - 1);
            if (B.ce >= end)
            {
                cur = end + 1;
                break;
            }
            cur = std::max(cur, B.ce + 1);
        }
        if (cur <= end)
            out.addRun(A.row, cur, end);
    }
    // 输出天然按 (row,cb) 升序、同行已由 addRun 合并，无需 normalize()
    // （它会再 sort + 整表拷贝一次）。
    return out;
}

// a △ b 的单遍按行 XOR（两输入均非补集）：逐行扫两边的边界翻转，
// 只在 (a xor b) 的 0→1 / 1→0 处开合游程。与 (A\B) ∪ (B\A) 的
// 像素集合完全等价，但只需一次输出分配、不回写中间 Region；
// HALCON 的 HRLSymmDifference 走两个临时 RL 再合并。
Region symmDifferencePlain(const Region& a, const Region& b)
{
    const auto& ra = a.runs();
    const auto& rb = b.runs();
    std::vector<Run> out;
    out.reserve(ra.size() + rb.size());
    size_t i = 0, j = 0;
    constexpr int32_t kMax = std::numeric_limits<int32_t>::max();
    while (i < ra.size() || j < rb.size())
    {
        int32_t row;
        if (i >= ra.size())
            row = rb[j].row;
        else if (j >= rb.size())
            row = ra[i].row;
        else
            row = std::min(ra[i].row, rb[j].row);

        const size_t aj = [&] {
            size_t k = i;
            while (k < ra.size() && ra[k].row == row)
                ++k;
            return k;
        }();
        const size_t bj = [&] {
            size_t k = j;
            while (k < rb.size() && rb[k].row == row)
                ++k;
            return k;
        }();

        size_t p = i, q = j;
        bool inA = false, inB = false, open = false;
        int32_t start = 0;
        while (p < aj || q < bj)
        {
            int32_t pos = kMax;
            if (p < aj)
                pos = std::min(pos, inA ? ra[p].ce + 1 : ra[p].cb);
            if (q < bj)
                pos = std::min(pos, inB ? rb[q].ce + 1 : rb[q].cb);

            if (p < aj && (inA ? ra[p].ce + 1 : ra[p].cb) == pos)
            {
                if (inA)
                {
                    inA = false;
                    ++p;
                }
                else
                    inA = true;
            }
            if (q < bj && (inB ? rb[q].ce + 1 : rb[q].cb) == pos)
            {
                if (inB)
                {
                    inB = false;
                    ++q;
                }
                else
                    inB = true;
            }

            const bool cur = inA != inB;
            if (cur && !open)
            {
                start = pos;
                open = true;
            }
            else if (!cur && open)
            {
                out.emplace_back(row, start, pos - 1);
                open = false;
            }
        }
        if (open)
            out.emplace_back(row, start, kMax);

        i = aj;
        j = bj;
    }
    return Region(std::move(out), true);
}

} // namespace

namespace {

Region intersectRegionPlain(const Region& a, const Region& b)
{
    const auto& ra = a.runs();
    const auto& rb = b.runs();
    Region out;
    out.reserve(std::min(ra.size(), rb.size()));
    size_t i = 0, j = 0;
    while (i < ra.size() && j < rb.size())
    {
        if (ra[i].row < rb[j].row)
        {
            ++i;
            continue;
        }
        if (ra[i].row > rb[j].row)
        {
            ++j;
            continue;
        }
        const int32_t row = ra[i].row;
        size_t iEnd = i, jEnd = j;
        while (iEnd < ra.size() && ra[iEnd].row == row)
            ++iEnd;
        while (jEnd < rb.size() && rb[jEnd].row == row)
            ++jEnd;
        for (size_t x = i; x < iEnd; ++x)
            for (size_t y = j; y < jEnd; ++y)
            {
                const int32_t lo = std::max(ra[x].cb, rb[y].cb);
                const int32_t hi = std::min(ra[x].ce, rb[y].ce);
                if (lo <= hi)
                    out.addRun(row, lo, hi);
            }
        i = iEnd;
        j = jEnd;
    }
    // 同上：行升序、同行为升序且不相邻（输入游程互不相邻），免 normalize()。
    return out;
}

} // namespace

Region differenceRegion(const Region& a, const Region& b)
{
    // HALCON HRLDifference 的标志分派：
    //   ~A \ ~B = B \ A；~A \ B = ~(A ∪ B)；A \ ~B = A ∩ B。
    if (a.isComplement() && b.isComplement())
        return differenceRegionPlain(b, a);
    if (a.isComplement())
    {
        Region out = unionRegionPlain(a, b);
        out.setComplement(true);
        return out;
    }
    if (b.isComplement())
        return intersectRegionPlain(a, b);
    return differenceRegionPlain(a, b);
}

Region symmDifferenceRegion(const Region& a, const Region& b)
{
    // 非补集：单遍按行 XOR（结果与 (A\B) ∪ (B\A) 等价）。
    if (!a.isComplement() && !b.isComplement())
        return symmDifferencePlain(a, b);
    // 补集：HRLSymmDifference = (A \ B) ∪ (B \ A)，中间结果保留补集标志。
    return unionRegion(differenceRegion(a, b), differenceRegion(b, a));
}

Region complementRegion(const Region& a)
{
    // HRLComplement 只翻转头部标志，游程原样保留。
    Region out = a;
    out.setComplement(!out.isComplement());
    return out;
}

Region unionRegion(const Region& a, const Region& b)
{
    // HALCON HRLUnion 的标志分派：
    //   ~A ∪ ~B = ~(A ∩ B)；~A ∪ B = ~(A \ B)；A ∪ ~B = ~(B \ A)。
    if (a.isComplement() && b.isComplement())
    {
        Region out = intersectRegionPlain(a, b);
        out.setComplement(true);
        return out;
    }
    if (a.isComplement())
    {
        Region out = differenceRegionPlain(a, b);
        out.setComplement(true);
        return out;
    }
    if (b.isComplement())
    {
        Region out = differenceRegionPlain(b, a);
        out.setComplement(true);
        return out;
    }
    if (a.runs().empty())
        return b;
    if (b.runs().empty())
        return a;
    return unionRegionPlain(a, b);
}

namespace {

// union1 的临时游程：POD 且无默认成员初始化，`new PackedRun[n]` 不会
// 像 std::vector<Run>(n) 那样把整块缓冲区初始化一遍。
struct PackedRun
{
    int32_t row, cb, ce;
};

/// 归并两个有序游程数组到 out（容量至少 na+nb），返回输出游程数。
/// 与 HRLMergePacked 相同的单遍合并：能并进当前游程就并，否则落盘。
size_t mergeRunArrays(const PackedRun* a, size_t na, const PackedRun* b,
                      size_t nb, PackedRun* out)
{
    size_t i = 0, j = 0, o = 0;
    int32_t curRow = 0, curCb = 0, curCe = 0;
    bool have = false;
    while (i < na || j < nb)
    {
        const PackedRun* r;
        if (j >= nb || (i < na && (a[i].row < b[j].row ||
                                   (a[i].row == b[j].row && a[i].cb <= b[j].cb))))
            r = &a[i++];
        else
            r = &b[j++];
        if (have && r->row == curRow && r->cb <= curCe + 1)
        {
            if (r->ce > curCe)
                curCe = r->ce;
            continue;
        }
        if (have)
        {
            out[o].row = curRow;
            out[o].cb = curCb;
            out[o].ce = curCe;
            ++o;
        }
        curRow = r->row;
        curCb = r->cb;
        curCe = r->ce;
        have = true;
    }
    if (have)
    {
        out[o].row = curRow;
        out[o].cb = curCb;
        out[o].ce = curCe;
        ++o;
    }
    return o;
}

} // namespace

Region unionRegions(const std::vector<Region>& regions)
{
    // 含补集标志时退回逐对 HRLUnion 语义；普通 region 走下面的锦标赛快路径。
    for (const Region& r : regions)
    {
        if (r.isComplement())
        {
            Region acc;
            bool first = true;
            for (const Region& x : regions)
            {
                if (first)
                {
                    acc = x;
                    first = false;
                }
                else
                    acc = unionRegion(acc, x);
            }
            return acc;
        }
    }

    // HALCON union1：两两配对的锦标赛归并（HRLUnion 线性 merge），每轮
    // region 数减半。这里用两块扁平缓冲区乒乓，避免每次 merge 都分配
    // vector/Region，也跳过逐轮 Region 构造校验。
    struct Span
    {
        size_t off, n;
        int32_t firstRow, lastRow;
    };
    size_t total = 0;
    size_t live = 0;
    for (const Region& r : regions)
        if (!r.empty())
        {
            total += r.runCount();
            ++live;
        }
    if (total == 0)
        return Region();
    if (live == 1)
        for (const Region& r : regions)
            if (!r.empty())
                return r;

    // 两块乒乓缓冲。HALCON 的 HXAllocRLNumTmp 从临时 RL 池取内存，重复
    // 调用不会再为 2×total×12 B 的大块反复触发缺页；这里同样按线程复用
    // （基准 300 区域 48 997 游程时，0.55 ms 里约 0.25 ms 是这部分）。
    // 只对不超过 kUnionCacheRuns 的规模保留缓存，避免长期占住大内存。
    constexpr size_t kUnionCacheRuns = size_t(1) << 20; // 1M 游程 = 12 MB/块
    struct Scratch
    {
        std::unique_ptr<PackedRun[]> a, b;
        size_t capA = 0, capB = 0;
    };
    PackedRun* bufA = nullptr;
    PackedRun* bufB = nullptr;
    std::unique_ptr<PackedRun[]> ownA, ownB;
    if (total <= kUnionCacheRuns)
    {
        static thread_local Scratch scratch;
        if (scratch.capA < total)
        {
            scratch.a.reset(new PackedRun[total]);
            scratch.capA = total;
        }
        if (scratch.capB < total)
        {
            scratch.b.reset(new PackedRun[total]);
            scratch.capB = total;
        }
        bufA = scratch.a.get();
        bufB = scratch.b.get();
    }
    else
    {
        ownA.reset(new PackedRun[total]);
        ownB.reset(new PackedRun[total]);
        bufA = ownA.get();
        bufB = ownB.get();
    }
    std::vector<Span> cur;
    cur.reserve(live);
    size_t pos = 0;
    for (const Region& r : regions)
    {
        if (r.empty())
            continue;
        const auto& runs = r.runs();
        for (size_t k = 0; k < runs.size(); ++k)
            bufA[pos + k] =
                PackedRun{runs[k].row, runs[k].cb, runs[k].ce};
        cur.push_back(
            Span{pos, runs.size(), runs.front().row, runs.back().row});
        pos += runs.size();
    }

    bool inA = true;
    while (cur.size() > 1)
    {
        const PackedRun* src = inA ? bufA : bufB;
        PackedRun* dst = inA ? bufB : bufA;
        std::vector<Span> next;
        next.reserve((cur.size() + 1) / 2);
        size_t outPos = 0;
        size_t i = 0;
        for (; i + 1 < cur.size(); i += 2)
        {
            const Span& A = cur[i];
            const Span& B = cur[i + 1];
            size_t n;
            int32_t firstRow, lastRow;
            if (A.lastRow < B.firstRow || B.lastRow < A.firstRow)
            {
                // 行范围不相交：直接拼接，无需逐游程比较。
                const Span& f = (A.lastRow < B.firstRow) ? A : B;
                const Span& s = (A.lastRow < B.firstRow) ? B : A;
                std::copy(src + f.off, src + f.off + f.n, dst + outPos);
                std::copy(src + s.off, src + s.off + s.n, dst + outPos + f.n);
                n = f.n + s.n;
                firstRow = f.firstRow;
                lastRow = s.lastRow;
            }
            else
            {
                n = mergeRunArrays(src + A.off, A.n, src + B.off, B.n,
                                   dst + outPos);
                firstRow = A.firstRow < B.firstRow ? A.firstRow : B.firstRow;
                lastRow = A.lastRow > B.lastRow ? A.lastRow : B.lastRow;
            }
            next.push_back(Span{outPos, n, firstRow, lastRow});
            outPos += n;
        }
        if (i < cur.size())
        {
            const Span& A = cur[i];
            std::copy(src + A.off, src + A.off + A.n, dst + outPos);
            next.push_back(Span{outPos, A.n, A.firstRow, A.lastRow});
            outPos += A.n;
        }
        cur.swap(next);
        inA = !inA;
    }
    const PackedRun* src = inA ? bufA : bufB;
    std::vector<Run> out(cur[0].n);
    for (size_t k = 0; k < cur[0].n; ++k)
    {
        out[k].row = src[cur[0].off + k].row;
        out[k].cb = src[cur[0].off + k].cb;
        out[k].ce = src[cur[0].off + k].ce;
    }
    return Region(std::move(out), true);
}

std::vector<Region> connectedComponents(const Region& region, int connectivity)
{
    if (connectivity != 4 && connectivity != 8)
        throw std::invalid_argument(
            "connectedComponents: connectivity must be 4 or 8");
    const std::vector<Run>& runs = region.runs();
    std::vector<Region> comps;
    if (runs.empty())
        return comps;

    // 与 HALCON sub_1827F8E80 相同的段级并查集：只合并相邻行，
    // 8 连通时列区间允许 1 像素对角容差。根取最小游程下标，
    // 输出顺序因此等于“各分量首个游程”的行优先顺序。
    std::vector<int32_t> parent(runs.size());
    for (size_t i = 0; i < parent.size(); ++i)
        parent[i] = int32_t(i);
    auto find = [&](int32_t x) {
        int32_t r = x;
        while (parent[size_t(r)] != r)
            r = parent[size_t(r)];
        while (parent[size_t(x)] != r)
        {
            const int32_t next = parent[size_t(x)];
            parent[size_t(x)] = r;
            x = next;
        }
        return r;
    };
    auto unite = [&](int32_t a, int32_t b) {
        const int32_t ra = find(a), rb = find(b);
        if (ra == rb)
            return;
        if (ra < rb)
            parent[size_t(rb)] = ra;
        else
            parent[size_t(ra)] = rb;
    };

    const int32_t tol = (connectivity == 8) ? 1 : 0;
    // 与 HALCON sub_1827F8E80 相同的行组扫描（不构造 RowIndex）。
    size_t i = 0, prevStart = 0, prevEnd = 0;
    int32_t prevRow = 0;
    bool havePrev = false;
    while (i < runs.size())
    {
        const int32_t row = runs[i].row;
        const size_t start = i;
        while (i < runs.size() && runs[i].row == row)
            ++i;
        const size_t end = i;
        if (havePrev && prevRow + 1 == row)
        {
            size_t p = prevStart, q = start;
            while (p < prevEnd && q < end)
            {
                if (runs[p].ce + tol < runs[q].cb)
                {
                    ++p;
                    continue;
                }
                if (runs[q].ce + tol < runs[p].cb)
                {
                    ++q;
                    continue;
                }
                unite(int32_t(p), int32_t(q));
                if (runs[p].ce < runs[q].ce)
                    ++p;
                else if (runs[q].ce < runs[p].ce)
                    ++q;
                else
                {
                    ++p;
                    ++q;
                }
            }
        }
        prevStart = start;
        prevEnd = end;
        prevRow = row;
        havePrev = true;
    }

    // 两遍重建：先按根统计游程数（容量精确），再填充。对应 HALCON
    // HRLConnectedComponents 的 count+1 / HXAllocRLNum / 逐段复制。
    std::vector<int32_t> rootToComp(runs.size(), -1);
    std::vector<size_t> counts;
    for (size_t k = 0; k < runs.size(); ++k)
    {
        const int32_t root = find(int32_t(k));
        int32_t& c = rootToComp[size_t(root)];
        if (c < 0)
        {
            c = int32_t(counts.size());
            counts.push_back(0);
        }
        ++counts[size_t(c)];
    }
    std::vector<std::vector<Run>> compRuns(counts.size());
    for (size_t c = 0; c < counts.size(); ++c)
        compRuns[c].reserve(counts[c]);
    for (size_t k = 0; k < runs.size(); ++k)
    {
        const int32_t root = find(int32_t(k));
        compRuns[size_t(rootToComp[size_t(root)])].push_back(runs[k]);
    }
    comps.reserve(compRuns.size());
    for (std::vector<Run>& cr : compRuns)
        comps.emplace_back(Region(std::move(cr), true)); // 子序列仍有序
    return comps;
}

int componentCount(const Region& region, int connectivity)
{
    if (connectivity != 4 && connectivity != 8)
        throw std::invalid_argument(
            "componentCount: connectivity must be 4 or 8");
    const std::vector<Run>& runs = region.runs();
    if (runs.empty())
        return 0;
    std::vector<int32_t> parent(runs.size());
    for (size_t i = 0; i < parent.size(); ++i)
        parent[i] = int32_t(i);
    auto find = [&](int32_t x) {
        int32_t r = x;
        while (parent[size_t(r)] != r)
            r = parent[size_t(r)];
        while (parent[size_t(x)] != r)
        {
            const int32_t next = parent[size_t(x)];
            parent[size_t(x)] = r;
            x = next;
        }
        return r;
    };
    const int32_t tol = (connectivity == 8) ? 1 : 0;
    // 按行组扫描，不构造 RowIndex；只合并相邻行。
    size_t i = 0, prevStart = 0, prevEnd = 0;
    int32_t prevRow = 0;
    bool havePrev = false;
    while (i < runs.size())
    {
        const int32_t row = runs[i].row;
        const size_t start = i;
        while (i < runs.size() && runs[i].row == row)
            ++i;
        const size_t end = i;
        if (havePrev && prevRow + 1 == row)
        {
            size_t p = prevStart, q = start;
            while (p < prevEnd && q < end)
            {
                if (runs[p].ce + tol < runs[q].cb)
                {
                    ++p;
                    continue;
                }
                if (runs[q].ce + tol < runs[p].cb)
                {
                    ++q;
                    continue;
                }
                const int32_t ra = find(int32_t(p)), rb = find(int32_t(q));
                if (ra != rb)
                {
                    if (ra < rb)
                        parent[size_t(rb)] = ra;
                    else
                        parent[size_t(ra)] = rb;
                }
                if (runs[p].ce < runs[q].ce)
                    ++p;
                else if (runs[q].ce < runs[p].ce)
                    ++q;
                else
                {
                    ++p;
                    ++q;
                }
            }
        }
        prevStart = start;
        prevEnd = end;
        prevRow = row;
        havePrev = true;
    }
    int count = 0;
    for (size_t i = 0; i < runs.size(); ++i)
        if (find(int32_t(i)) == int32_t(i))
            ++count;
    return count;
}

double contLength(const Region& region)
{
    if (region.empty())
        return 0.0;
    // 8 连通分量分别计算外轮廓长度后求和（HRLContLength 的 HRLSeg 循环）。
    if (sureSingleComponent(region) || componentCount(region, 8) <= 1)
        return contLengthComponent(region);
    double total = 0.0;
    for (const Region& c : connectedComponents(region, 8))
        total += contLengthComponent(c);
    return total;
}

Region fillHoles(const Region& region)
{
    if (region.isComplement() || region.runs().empty())
        return region;
    return filledRegion(region);
}

std::vector<Region> backgroundComponents(const Region& region)
{
    std::vector<Region> comps;
    const std::vector<Run>& runs = region.runs();
    if (region.isComplement() || runs.empty())
        return comps;
    const BBox bb = region.bbox();
    const int32_t r0 = bb.row1 - 1, r1 = bb.row2 + 1;
    const int32_t c0 = bb.col1 - 1, c1 = bb.col2 + 1;

    std::vector<Run> bg;
    {
        const RowIndex idx(region);
        bg.reserve(runs.size() + size_t(r1 - r0 + 1));
        for (int32_t y = r0; y <= r1; ++y)
        {
            size_t b, e;
            const bool has = idx.row(y, b, e);
            int32_t cur = c0;
            if (has)
            {
                for (size_t k = b; k < e; ++k)
                {
                    const int32_t lo = std::max(runs[k].cb, c0);
                    const int32_t hi = std::min(runs[k].ce, c1);
                    if (lo > cur)
                        bg.push_back(Run{y, cur, lo - 1});
                    cur = std::max(cur, hi + 1);
                    if (cur > c1)
                        break;
                }
            }
            if (cur <= c1)
                bg.push_back(Run{y, cur, c1});
        }
    }
    return connectedComponents(Region(std::move(bg), true), 4);
}

namespace {

namespace {

// 位图快路径（2026-12-06 第五十二轮）：小 bbox 组件用「4 邻域 BFS 标外部背景」
// 求外轮廓，逐步开销是 run 版（RowIndex + 背景 run + UnionFind）的一个常数
// 比例。输出顺序与 run 版一致：按 run 行序、run 内列升序。
bool outerContourPixelsComponentBitmap(const Region& region,
                                      std::vector<cv::Point2i>& pts)
{
    const std::vector<Run>& runs = region.runs();
    if (runs.empty())
        return true;
    const BBox bb = region.bbox();
    const int32_t r0 = bb.row1 - 1, r1 = bb.row2 + 1;
    const int32_t c0 = bb.col1 - 1, c1 = bb.col2 + 1;
    const int32_t W = c1 - c0 + 1, H = r1 - r0 + 1;
    const size_t cells = (size_t)W * (size_t)H;
    if (cells > ((size_t)1 << 20))
        return false; // 大 bbox 交回 run 版
    static thread_local std::vector<unsigned char> grid;
    static thread_local std::vector<int32_t> bfs;
    grid.assign(cells, 0);
    for (const Run& r : runs)
    {
        const int32_t y = r.row - r0;
        if (y < 0 || y >= H)
            continue;
        const int32_t xa = std::max(r.cb, c0), xb = std::min(r.ce, c1);
        unsigned char* row = grid.data() + (size_t)y * W;
        for (int32_t x = xa; x <= xb; ++x)
            row[x - c0] = 1;
    }
    bfs.clear();
    auto push = [&](int32_t x, int32_t y) {
        const size_t i = (size_t)y * W + x;
        if (grid[i] == 0)
        {
            grid[i] = 2;
            bfs.push_back((int32_t)i);
        }
    };
    for (int32_t x = 0; x < W; ++x)
    {
        push(x, 0);
        push(x, H - 1);
    }
    for (int32_t y = 0; y < H; ++y)
    {
        push(0, y);
        push(W - 1, y);
    }
    while (!bfs.empty())
    {
        const int32_t i = bfs.back();
        bfs.pop_back();
        const int32_t y = i / W, x = i - y * W;
        if (x > 0 && grid[i - 1] == 0)
        {
            grid[i - 1] = 2;
            bfs.push_back(i - 1);
        }
        if (x + 1 < W && grid[i + 1] == 0)
        {
            grid[i + 1] = 2;
            bfs.push_back(i + 1);
        }
        if (y > 0 && grid[i - W] == 0)
        {
            grid[i - W] = 2;
            bfs.push_back(i - W);
        }
        if (y + 1 < H && grid[i + W] == 0)
        {
            grid[i + W] = 2;
            bfs.push_back(i + W);
        }
    }
    for (const Run& r : runs)
    {
        const int32_t y = r.row - r0;
        if (y < 0 || y >= H)
            continue;
        const int32_t xa = std::max(r.cb, c0), xb = std::min(r.ce, c1);
        const unsigned char* row = grid.data() + (size_t)y * W;
        for (int32_t x = xa; x <= xb; ++x)
        {
            const size_t i = (size_t)(x - c0);
            if (row[i] != 1)
                continue;
            const bool ext = (i > 0 && row[i - 1] == 2) ||
                             (i + 1 < (size_t)W && row[i + 1] == 2) ||
                             (y > 0 && row[i - W] == 2) ||
                             (y + 1 < H && row[i + W] == 2);
            if (ext)
                pts.emplace_back(x, r.row);
        }
    }
    return true;
}

} // namespace

std::vector<cv::Point2i> outerContourPixelsComponent(const Region& region)
{
    std::vector<cv::Point2i> pts;
    const std::vector<Run>& runs = region.runs();
    if (runs.empty())
        return pts;
    const BBox bb = region.bbox();
    const int32_t r0 = bb.row1 - 1, r1 = bb.row2 + 1;
    const int32_t c0 = bb.col1 - 1, c1 = bb.col2 + 1;

    // 背景（region 的补集，裁到 bbox 外一圈）；与 topology 一致用 4 连通。
    std::vector<Run> bg;
    {
        const RowIndex idx(region);
        bg.reserve(runs.size() + size_t(r1 - r0 + 1));
        for (int32_t y = r0; y <= r1; ++y)
        {
            size_t b, e;
            const bool has = idx.row(y, b, e);
            int32_t cur = c0;
            if (has)
            {
                for (size_t k = b; k < e; ++k)
                {
                    const int32_t lo = std::max(runs[k].cb, c0);
                    const int32_t hi = std::min(runs[k].ce, c1);
                    if (lo > cur)
                        bg.push_back(Run{y, cur, lo - 1});
                    cur = std::max(cur, hi + 1);
                    if (cur > c1)
                        break;
                }
            }
            if (cur <= c1)
                bg.push_back(Run{y, cur, c1});
        }
    }

    std::vector<int32_t> bgStart(size_t(r1 - r0) + 2, 0);
    for (const Run& r : bg)
        ++bgStart[size_t(r.row - r0) + 1];
    for (size_t y = 0; y < size_t(r1 - r0) + 1; ++y)
        bgStart[y + 1] += bgStart[y];
    auto bgRow = [&](int32_t y, size_t& b, size_t& e) {
        b = size_t(bgStart[size_t(y - r0)]);
        e = size_t(bgStart[size_t(y - r0) + 1]);
    };

    UnionFind uf(bg.size());
    for (int32_t y = r0; y < r1; ++y)
    {
        size_t a0, a1, b0, b1;
        bgRow(y, a0, a1);
        bgRow(y + 1, b0, b1);
        size_t p = a0, q = b0;
        while (p < a1 && q < b1)
        {
            if (bg[p].ce < bg[q].cb)
            {
                ++p;
                continue;
            }
            if (bg[q].ce < bg[p].cb)
            {
                ++q;
                continue;
            }
            uf.unite(int32_t(p), int32_t(q));
            if (bg[p].ce < bg[q].ce)
                ++p;
            else if (bg[q].ce < bg[p].ce)
                ++q;
            else
            {
                ++p;
                ++q;
            }
        }
    }
    int32_t ext = -1;
    for (size_t i = 0; i < bg.size() && ext < 0; ++i)
        if (bg[i].row == r0 || bg[i].row == r1 || bg[i].cb == c0 ||
            bg[i].ce == c1)
            ext = uf.find(int32_t(i));
    if (ext < 0)
        return pts;

    // 判断某列在给定行是否是外部背景像素。
    auto exteriorAt = [&](int32_t y, int32_t c) {
        if (y < r0 || y > r1 || c < c0 || c > c1)
            return false;
        size_t b, e;
        bgRow(y, b, e);
        for (size_t k = b; k < e; ++k)
        {
            if (bg[k].cb > c)
                break;
            if (bg[k].ce >= c)
                return uf.find(int32_t(k)) == ext;
        }
        return false;
    };

    for (const Run& r : runs)
    {
        std::vector<std::pair<int32_t, int32_t>> iv;
        for (int32_t dy = -1; dy <= 1; ++dy)
        {
            const int32_t y = r.row + dy;
            if (y < r0 || y > r1)
                continue;
            size_t b, e;
            bgRow(y, b, e);
            for (size_t k = b; k < e; ++k)
            {
                if (uf.find(int32_t(k)) != ext)
                    continue;
                const int32_t lo = std::max(bg[k].cb, r.cb);
                const int32_t hi = std::min(bg[k].ce, r.ce);
                if (lo <= hi)
                    iv.emplace_back(lo, hi);
            }
        }
        // 同一行左右两侧的背景像素只影响 run 端点本身。
        if (exteriorAt(r.row, r.cb - 1))
            iv.emplace_back(r.cb, r.cb);
        if (exteriorAt(r.row, r.ce + 1))
            iv.emplace_back(r.ce, r.ce);
        if (iv.empty())
            continue;
        std::sort(iv.begin(), iv.end());
        int32_t lo = iv[0].first, hi = iv[0].second;
        for (size_t k = 1; k <= iv.size(); ++k)
        {
            const bool last = (k == iv.size());
            if (!last && iv[k].first <= hi + 1)
            {
                hi = std::max(hi, iv[k].second);
                continue;
            }
            for (int32_t c = lo; c <= hi; ++c)
                pts.emplace_back(c, r.row); // cv::Point2i(x=col, y=row)
            if (!last)
            {
                lo = iv[k].first;
                hi = iv[k].second;
            }
        }
    }
    return pts;
}

} // namespace

std::vector<cv::Point2i> outerContourPixels(const Region& region)
{
    if (region.empty())
        return {};
    // 与 HRLToCont 一致：每个 8 连通分量取自己的外轮廓（孔洞不计），
    // 再拼成一个点集；嵌套在孔里的孤岛也单独出现。
    if (sureSingleComponent(region) || componentCount(region, 8) <= 1)
        return outerContourPixelsComponent(region);
    const bool prof = std::getenv("HV_BOUND_PROF") != nullptr;
    const auto t0 = std::chrono::steady_clock::now();
    const std::vector<Region> cc = connectedComponents(region, 8);
    if (prof)
        std::fprintf(stderr, "[bound.prof]   components=%zu %.3f ms\n", cc.size(),
                     std::chrono::duration<double, std::milli>(
                         std::chrono::steady_clock::now() - t0).count());
    std::vector<cv::Point2i> pts;
    long long nTiny = 0;
    for (const Region& c : cc)
    {
        // 小分量快路径：面积 <= 4 的 8 连通分量不可能围出孔，因此它的
        // 外轮廓就是它自己的全部像素（拓扑算法会等价地返回同一集合，
        // 只是要多跑一遍 bbox 背景 + union-find）。点集的顺序对本函数的
        // 三个调用方（boundary 的位图、select_shape 的最近点距离）都无影响。
        long long area = 0;
        for (const Run& r : c.runs())
            area += r.ce - r.cb + 1;
        if (area <= 4)
        {
            ++nTiny;
            for (const Run& r : c.runs())
                for (int32_t x = r.cb; x <= r.ce; ++x)
                    pts.emplace_back(x, int32_t(r.row));
            continue;
        }
        // bitmap 快路径：按组件 bbox 格数自适应（小 bbox 用 run 版更省固定
        // 开销；大 bbox 避免 RowIndex/UnionFind）。HV_BOUND_BITMAP_MIN 是阈值
        // 格数：0=全 run、1=全 bitmap。
        // bitmap 的成本 ~ bbox 格数，run 版 ~ run 数 + 背景 run；因此只对
        // 「稠密」组件（cells <= F*runs）用 bitmap。F 由 HV_BOUND_BITMAP_MIN
        // 调（0=全 run，-1=全 bitmap）。
        static const long long bitmapFactor = [ ] {
            if (const char* e2 = std::getenv("HV_BOUND_BITMAP_MIN"))
                return std::atoll(e2);
            return 128LL;
        }();
        bool done = false;
        if (bitmapFactor != 0)
        {
            const BBox cbb = c.bbox();
            const long long cells =
                (long long)(cbb.width() + 2) * (long long)(cbb.height() + 2);
            const long long runsC = (long long)c.runs().size();
            if (bitmapFactor < 0 || cells <= bitmapFactor * runsC)
                done = outerContourPixelsComponentBitmap(c, pts);
        }
        if (!done)
        {
            const std::vector<cv::Point2i> part =
                outerContourPixelsComponent(c);
            pts.insert(pts.end(), part.begin(), part.end());
        }
    }
    if (prof)
        std::fprintf(stderr, "[bound.prof]   tiny=%lld trace %.3f ms\n", nTiny,
                     std::chrono::duration<double, std::milli>(
                         std::chrono::steady_clock::now() - t0).count());
    return pts;
}

double contourDistance(const std::vector<cv::Point2i>& pa,
                       const std::vector<cv::Point2i>& pb)
{
    if (pa.empty() || pb.empty())
        return -1.0;

    // 把较小集合按行建桶，对每个点只检查 |dy|<=sqrt(best) 的行，
    // 每行取最近的两个列（列已排序）。
    const std::vector<cv::Point2i>& small =
        (pa.size() <= pb.size()) ? pa : pb;
    const std::vector<cv::Point2i>& large =
        (pa.size() <= pb.size()) ? pb : pa;
    std::map<int32_t, std::vector<int32_t>> rows;
    for (const cv::Point2i& p : small)
        rows[p.y].push_back(p.x);
    for (auto& kv : rows)
        std::sort(kv.second.begin(), kv.second.end());

    int64_t best = std::numeric_limits<int64_t>::max();
    {
        const cv::Point2i& a0 = small[0];
        const cv::Point2i& b0 = large[0];
        const int64_t dx = int64_t(a0.x) - b0.x;
        const int64_t dy = int64_t(a0.y) - b0.y;
        best = dx * dx + dy * dy;
    }
    for (const cv::Point2i& p : large)
    {
        if (best == 0)
            break;
        const int64_t reach = int64_t(std::sqrt(double(best)));
        auto it = rows.lower_bound(int32_t(p.y - reach));
        for (; it != rows.end() && int64_t(it->first) <= int64_t(p.y) + reach;
             ++it)
        {
            const int64_t dy = int64_t(it->first) - p.y;
            if (dy * dy >= best)
                continue;
            const std::vector<int32_t>& cols = it->second;
            auto c = std::lower_bound(cols.begin(), cols.end(), p.x);
            if (c != cols.end())
            {
                const int64_t dx = int64_t(*c) - p.x;
                const int64_t d = dx * dx + dy * dy;
                if (d < best)
                    best = d;
            }
            if (c != cols.begin())
            {
                --c;
                const int64_t dx = int64_t(*c) - p.x;
                const int64_t d = dx * dx + dy * dy;
                if (d < best)
                    best = d;
            }
        }
    }
    return std::sqrt(double(best));
}

double distanceContour(const Region& a, const Region& b)
{
    return contourDistance(outerContourPixels(a), outerContourPixels(b));
}

int64_t distanceDilate(const Region& a, const Region& b)
{
    if (a.empty() || b.empty())
        throw std::invalid_argument(
            "distanceDilate: regions must not be empty");
    // HRLDistance1 = 两边同时做 3×3 膨胀直到相交，值 2*iterations-1。
    // 等价于：d = min over 像素对 max(|dr|,|dc|)，d=0 → -1，否则
    // d 为奇数取 d、偶数取 d-1。下面直接在 run 上求 Chebyshev 距离。
    const bool aSmall = a.runCount() <= b.runCount();
    const Region& x = aSmall ? a : b;
    const Region& y = aSmall ? b : a;
    const std::vector<Run>& ra = x.runs();
    const std::vector<Run>& rb = y.runs();

    std::map<int32_t, std::vector<std::pair<int32_t, int32_t>>> rowsB;
    for (const Run& r : rb)
        rowsB[r.row].push_back({r.cb, r.ce});

    // 两段像素中心的列距：最近像素列之差（不是中间背景像素个数）。
    auto gapTo = [&](const Run& run, int32_t cb, int32_t ce) -> int64_t {
        return std::max<int64_t>(
            0, std::max<int64_t>(int64_t(run.cb) - ce, int64_t(cb) - run.ce));
    };
    auto pairVal = [&](const Run& run, int32_t row, int32_t cb,
                       int32_t ce) -> int64_t {
        const int64_t dr = std::llabs(int64_t(run.row) - row);
        return std::max(dr, gapTo(run, cb, ce));
    };

    int64_t best = pairVal(ra[0], rb[0].row, rb[0].cb, rb[0].ce);
    for (const Run& run : ra)
    {
        if (best == 0)
            break;
        const int64_t reach = best - 1; // dy == best 不可能改进
        auto it = rowsB.lower_bound(int32_t(int64_t(run.row) - reach));
        for (; it != rowsB.end() && int64_t(it->first) <= int64_t(run.row) + reach;
             ++it)
        {
            const int64_t dr = std::llabs(int64_t(run.row) - it->first);
            if (dr >= best)
                continue;
            const auto& intervals = it->second;
            auto c = std::lower_bound(
                intervals.begin(), intervals.end(), run.cb,
                [](const std::pair<int32_t, int32_t>& p, int32_t v) {
                    return p.first < v;
                });
            if (c != intervals.end())
                best = std::min(best,
                                std::max(dr, gapTo(run, c->first, c->second)));
            if (best != 0 && c != intervals.begin())
            {
                --c;
                best = std::min(best,
                                std::max(dr, gapTo(run, c->first, c->second)));
            }
            if (best == 0)
                break;
        }
    }
    if (best == 0)
        return -1;
    return (best % 2) ? best : best - 1;
}

Moments3 centralMoments3(const Region& region)
{
    const AreaInfo ac = areaCenter(region);
    Moments3 m;
    if (ac.area <= 0)
        return m;
    for (const Run& r : region.runs())
    {
        const double n = double(r.length());
        const double dr = double(r.row) - ac.row;
        const double cb = double(r.cb) - ac.col;
        const double s1 = 0.5 * n * (n - 1.0);
        const double s2 = (n - 1.0) * n * (2.0 * n - 1.0) / 6.0;
        const double s3 = s1 * s1;
        const double sum1 = n * cb + s1;
        const double sum2 = n * cb * cb + 2.0 * cb * s1 + s2;
        const double sum3 =
            n * cb * cb * cb + 3.0 * cb * cb * s1 + 3.0 * cb * s2 + s3;
        m.m30 += dr * dr * dr * n;
        m.m21 += dr * dr * sum1;
        m.m12 += dr * sum2;
        m.m03 += sum3;
    }
    return m;
}

double maxDiameter(const Region& region)
{
    std::vector<cv::Point2d> h = convexHullPoints(region);
    const size_t n = h.size();
    if (n < 2)
        return 0.0;
    if (n == 2)
        return std::hypot(h[0].x - h[1].x, h[0].y - h[1].y);

    // 旋转卡壳 O(h)：凸包直径必在一对对踵点上取得（与 O(h²) 结果相同）。
    double area2 = 0.0;
    for (size_t i = 0; i < n; ++i)
    {
        const cv::Point2d& a = h[i];
        const cv::Point2d& b = h[(i + 1) % n];
        area2 += a.x * b.y - b.x * a.y;
    }
    if (area2 < 0.0)
        std::reverse(h.begin(), h.end());

    auto cross2 = [](const cv::Point2d& a, const cv::Point2d& b,
                     const cv::Point2d& p) {
        return (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x);
    };
    double best = 0.0;
    size_t j = 1;
    for (size_t i = 0; i < n; ++i)
    {
        const size_t ni = (i + 1) % n;
        while (true)
        {
            const size_t nj = (j + 1) % n;
            if (cross2(h[i], h[ni], h[nj]) > cross2(h[i], h[ni], h[j]))
                j = nj;
            else
                break;
        }
        best = std::max(best, std::hypot(h[i].x - h[j].x, h[i].y - h[j].y));
        best = std::max(best,
                        std::hypot(h[ni].x - h[j].x, h[ni].y - h[j].y));
    }
    return best;
}

double circularityOf(const Region& region)
{
    const AreaInfo ac = areaCenter(region);
    if (ac.area <= 0)
        return 0.0;
    // 离质心最远点必在凸包顶点上，而凸包顶点只可能是行极值像素；
    // 行内距离平方是凸二次函数，最大值在 run 端点取得。
    double rmax2 = 0.0;
    for (const Run& r : region.runs())
    {
        const double dy = double(r.row) - ac.row;
        for (int32_t c : {r.cb, r.ce})
        {
            const double dx = double(c) - ac.col;
            rmax2 = std::max(rmax2, dx * dx + dy * dy);
        }
    }
    const double rmax = std::sqrt(rmax2);
    if (rmax < 0.1)
        return 0.0;
    return std::min(1.0, double(ac.area) / (kPi * rmax * rmax));
}

double rectangularityOf(const Region& region)
{
    if (region.empty())
        return 0.0;
    const AreaInfo ac = areaCenter(region);
    if (ac.area <= 0)
        return 0.0;
    const EllipseParams e = ellipseAxis(region);
    double a = e.ra * 0.866 - 0.5;
    double b = e.rb * 0.866 - 0.5;
    a = std::max(0.0, a);
    b = std::max(0.0, b);

    // HRLRectangularity（RVA 0x2861C80）有两条分支：
    //   · ra/rb 的短长比 < 0.95：只评估 angle=phi 的一个矩形；
    //   · 短长比 >= 0.95（近圆）：以 phi+π/8 为起点、π/4 起步做 3 轮
    //     ±step 爬山（每轮 step 减半），取对称差最小的矩形。
    const double areaF = double(ac.area);
    auto symDiff = [&](const Region& rect) {
        const double inter = double(intersectionAreaImpl(region, rect));
        return areaF + double(rect.area()) - 2.0 * inter;
    };

    const double rmax = std::max(e.ra, e.rb);
    const double rmin = std::min(e.ra, e.rb);
    const double ratio = rmax > 0.0 ? rmin / rmax : 0.0;
    double bestDiff = std::numeric_limits<double>::infinity();
    if (ratio >= 0.95)
    {
        double base = e.phi + 0.125 * kPi;
        double off = 0.25 * kPi;
        for (int it = 0; it < 3; ++it)
        {
            off *= 0.5;
            const double d1 =
                symDiff(genRectangle2(ac.row, ac.col, base + off, a, b));
            const double d2 =
                symDiff(genRectangle2(ac.row, ac.col, base - off, a, b));
            bestDiff = std::min(bestDiff, std::min(d1, d2));
            // 反编译：if (diffPlus >= diffMinus) base -= step; else base += step;
            base = (d1 >= d2) ? base - off : base + off;
        }
    }
    else
    {
        bestDiff = symDiff(genRectangle2(ac.row, ac.col, e.phi, a, b));
    }
    const double rectArea = std::trunc((2.0 * a + 1.0) * (2.0 * b + 1.0));
    if (!(rectArea > 0.0))
        return 1.0;
    return std::min(1.0, std::max(0.0, 1.0 - bestDiff / rectArea));
}

ShapeFactors shapeFactors(const Region& region)
{
    ShapeFactors f;
    if (region.empty())
        return f;
    const AreaInfo ac = areaCenter(region);
    if (ac.area <= 0)
        return f;
    f.circularity = circularityOf(region);
    const double L = contLength(region);
    f.compactness =
        (ac.area > 0) ? std::max(1.0, L * L / (4.0 * kPi * double(ac.area)))
                      : 0.0;
    const double hullArea = double(convexHullRegion(region).area());
    f.convexity =
        hullArea > 0.0 ? std::min(1.0, double(ac.area) / hullArea) : 0.0;
    f.rectangularity = rectangularityOf(region);
    f.maxDiameter = maxDiameter(region);
    const EllipseParams e = ellipseAxis(region);
    f.anisometry = e.rb > 0.0 ? e.ra / e.rb : 0.0;
    f.bulkiness = kPi * e.ra * e.rb / double(ac.area);
    f.structFactor = f.anisometry * f.bulkiness - 1.0;
    return f;
}

RoundnessInfo roundnessInfo(const Region& region)
{
    RoundnessInfo info;
    const std::vector<Run>& runs = region.runs();
    if (runs.empty())
        return info;
    const AreaInfo ac = areaCenter(region);
    if (ac.area <= 0)
        return info;

    // 4 邻域边界像素（HALCON HRLContour2/HRLContour3 的语义）。
    // 逐像素 contains 是 O(面积·log runs)；这里按 run 计算：
    //   · run 的 cb/ce 一定是边界（run 极大，左右邻列是背景）；
    //   · 中间列只有在“上下邻行同时覆盖”时才不是边界，
    //     即待补充区间 = [cb,ce] \ (covAbove ∩ covBelow)。
    const BBox bb = region.bbox();
    const int32_t height = int32_t(bb.height());
    std::vector<int32_t> rowStart(size_t(height) + 1, 0);
    for (const Run& r : runs)
        ++rowStart[size_t(r.row - bb.row1) + 1];
    for (int32_t y = 0; y < height; ++y)
        rowStart[size_t(y) + 1] += rowStart[size_t(y)];
    auto rowRuns = [&](int64_t row, size_t& b, size_t& e) {
        if (row < bb.row1 || row > bb.row2)
        {
            b = e = 0;
            return false;
        }
        b = size_t(rowStart[size_t(row - bb.row1)]);
        e = size_t(rowStart[size_t(row - bb.row1) + 1]);
        return b < e;
    };

    double sum = 0.0, sum2 = 0.0;
    int64_t count = 0;
    // HRLContDist（RVA 0x2857DA0）逐轮廓像素累加 Σd、Σd²：
    //   dx = trunc(centroidCol - c)，dy = trunc(centroidRow - row)（整数），
    //   d = sqrt(dx² + dy²)。同一行 dy 恒定，且列每 +1 时 dx 恰好 -1，
    //   因此按列区间成批累加（省掉逐像素 trunc 与 hypot，和 HALCON 同构）。
    auto addRange = [&](int32_t row, int32_t c0, int32_t c1) {
        if (c0 > c1)
            return;
        const double dy = std::trunc(ac.row - double(row));
        const double dy2 = dy * dy;
        double x = ac.col - double(c0);
        const int64_t n = int64_t(c1) - int64_t(c0) + 1;
        for (int64_t k = 0; k < n; ++k, x -= 1.0)
        {
            // dx = trunc(centroidCol - c)：跨过 0 时 trunc 不是恒定 -1
            // （trunc(0.5)=0、trunc(-0.5)=0），故按列递推 double 再截断。
            const double ddx = std::trunc(x);
            const double d2 = ddx * ddx + dy2;
            sum += std::sqrt(d2);
            sum2 += d2;
        }
        count += n;
    };

    std::vector<std::pair<int32_t, int32_t>> both; // 上下同时覆盖的列区间
    both.reserve(8);
    for (const Run& r : runs)
    {
        size_t a0, a1, b0, b1;
        const bool hasA = rowRuns(int64_t(r.row) - 1, a0, a1);
        const bool hasB = rowRuns(int64_t(r.row) + 1, b0, b1);
        both.clear();
        if (hasA && hasB)
        {
            size_t i = a0, j = b0;
            while (i < a1 && j < b1)
            {
                const Run& A = runs[i];
                const Run& B = runs[j];
                if (A.ce < B.cb)
                {
                    ++i;
                    continue;
                }
                if (B.ce < A.cb)
                {
                    ++j;
                    continue;
                }
                const int32_t lo = std::max(std::max(A.cb, B.cb), r.cb);
                const int32_t hi = std::min(std::min(A.ce, B.ce), r.ce);
                if (lo <= hi)
                {
                    if (!both.empty() && lo <= both.back().second + 1)
                        both.back().second =
                            std::max(both.back().second, hi);
                    else
                        both.emplace_back(lo, hi);
                }
                if (A.ce < B.ce)
                    ++i;
                else if (B.ce < A.ce)
                    ++j;
                else
                {
                    ++i;
                    ++j;
                }
            }
        }

        // 游程两端永远是边界像素（左右邻列是背景）；中间列只有在
        // 「上下邻行同时覆盖」时才不是边界。
        addRange(r.row, r.cb, r.cb);
        if (r.ce > r.cb)
        {
            const int32_t end = r.ce - 1;
            int32_t cur = r.cb + 1;
            for (const auto& iv : both)
            {
                if (iv.second < cur)
                    continue;
                if (iv.first > end)
                    break;
                const int32_t lo = std::max(iv.first, cur);
                if (lo > cur)
                    addRange(r.row, cur, lo - 1);
                cur = std::max(cur, iv.second + 1);
                if (cur > end)
                    break;
            }
            if (cur <= end)
                addRange(r.row, cur, end);
            addRange(r.row, r.ce, r.ce);
        }
    }

    const double F = double(count);
    if (F <= 0.0)
        return info;
    info.distMean = sum / F;
    const double var = std::max(0.0, sum2 / F -
                                         info.distMean * info.distMean);
    info.distDeviation = std::sqrt(var);
    if (info.distMean > 0.0)
        info.roundness =
            std::min(1.0, std::max(0.0,
                                   1.0 - info.distDeviation / info.distMean));
    else
        info.roundness = 1.0;
    if (info.distDeviation > 0.0)
        info.numSides = 1.4111 * std::pow(info.distMean /
                                              info.distDeviation,
                                          0.4724);
    return info;
}

MomentInvariants momentInvariants(const Region& region)
{
    MomentInvariants out;
    const AreaInfo ac = areaCenter(region);
    if (ac.area <= 0)
        return out;
    const Moments2 m2 = centralMoments2(region);
    const Moments3 m3 = centralMoments3(region);
    const double A = double(ac.area);
    out.m11 = m2.m11;
    out.m20 = m2.m20;
    out.m02 = m2.m02;
    out.m11Invar = m2.m11 / (A * A);
    out.m20Invar = m2.m20 / (A * A);
    out.m02Invar = m2.m02 / (A * A);
    out.phi1 = (m2.m20 + m2.m02) / (A * A);
    out.phi2 = ((m2.m20 - m2.m02) * (m2.m20 - m2.m02) +
                4.0 * m2.m11 * m2.m11) /
               (A * A * A * A);
    out.m21 = m3.m21;
    out.m12 = m3.m12;
    out.m03 = m3.m03;
    out.m30 = m3.m30;
    const double A3 = A * A * A;
    out.m21Invar = m3.m21 / A3;
    out.m12Invar = m3.m12 / A3;
    out.m03Invar = m3.m03 / A3;
    out.m30Invar = m3.m30 / A3;

    const double m11 = m2.m11, m20 = m2.m20, m02 = m2.m02;
    const double m30 = m3.m30, m21 = m3.m21, m12 = m3.m12, m03 = m3.m03;
    const double X = m30 * m12 - m21 * m21;
    const double Y = m21 * m03 - m12 * m12;
    const double Z = m30 * m03 - m21 * m12;
    out.i1 = m20 * m02 - m11 * m11;
    out.i2 = Z * Z - 4.0 * X * Y;
    out.i3 = m20 * Y - m11 * Z + m02 * X;
    out.i4 =
        m30 * m30 * m02 * m02 * m02 -
        6.0 * m30 * m21 * m11 * m02 * m02 +
        6.0 * m30 * m12 * m02 * (2.0 * m11 * m11 - m20 * m02) +
        m30 * m03 * (6.0 * m20 * m11 * m02 - 8.0 * m11 * m11 * m11) +
        9.0 * m21 * m21 * m20 * m02 * m02 -
        18.0 * m21 * m12 * m20 * m11 * m02 +
        6.0 * m21 * m03 * m20 * (2.0 * m11 * m11 - m20 * m02) +
        9.0 * m12 * m12 * m20 * m20 * m02 -
        6.0 * m12 * m03 * m11 * m20 * m20 +
        m03 * m03 * m20 * m20 * m20;
    out.psi1 = out.i1 / (A * A * A * A);
    out.psi2 = out.i2 / (A * A * A * A * A * A * A * A * A * A);
    out.psi3 = out.i3 / (A * A * A * A * A * A * A);
    out.psi4 = out.i4 /
               (A * A * A * A * A * A * A * A * A * A * A);
    return out;
}

Region thinRegion(const Region& region)
{
    return fromRegionMorph(match::regionMorph::Thinning(toRegionMorph(region)));
}

// ---------------------------------------------------------------- 绘制

Region genRegionPoints(const std::vector<double>& rows,
                       const std::vector<double>& cols)
{
    if (rows.size() != cols.size())
        throw std::invalid_argument("genRegionPoints: tuple length mismatch");
    Region out;
    out.reserve(rows.size());
    for (size_t i = 0; i < rows.size(); ++i)
    {
        // CStoreCoord 的取整是 (int)(v+0.5)（C 截断），不是 round-half-away：
        // 负数半值 -25.5 -> -25（ceil），与 gen_region_line/polygon 不同。
        const int32_t r = int32_t(rows[i] + 0.5);
        const int32_t c = int32_t(cols[i] + 0.5);
        out.addRun(r, c, c);
    }
    out.normalize();
    return out;
}

Region genRegionLine(double row1, double col1, double row2, double col2)
{
    const int32_t r1 = int32_t(std::round(row1));
    const int32_t c1 = int32_t(std::round(col1));
    const int32_t r2 = int32_t(std::round(row2));
    const int32_t c2 = int32_t(std::round(col2));
    Region out;
    if (r1 == r2)
    {
        out.addRun(r1, std::min(c1, c2), std::max(c1, c2));
        out.normalize();
        return out;
    }

    std::vector<std::pair<int32_t, int32_t>> left, right;
    interpolSlots(r1, c1, r2, c2, false, left);
    interpolSlots(r1, c1, r2, c2, true, right);
    size_t i = 0, j = 0;
    out.reserve(std::max(left.size(), right.size()));
    while (i < left.size() || j < right.size())
    {
        int32_t row, lo, hi;
        if (j >= right.size() ||
            (i < left.size() && left[i].first < right[j].first))
        {
            row = left[i].first;
            lo = hi = left[i].second;
            ++i;
        }
        else if (i >= left.size() || right[j].first < left[i].first)
        {
            row = right[j].first;
            lo = hi = right[j].second;
            ++j;
        }
        else
        {
            row = left[i].first;
            lo = std::min(left[i].second, right[j].second);
            hi = std::max(left[i].second, right[j].second);
            ++i;
            ++j;
        }
        out.addRun(row, lo, hi);
    }
    out.normalize();
    return out;
}


Region genRegionHline(double orientation, double distance, int width,
                      int height)
{
    if (width <= 0 || height <= 0)
        return Region();
    const double cs = std::cos(orientation);
    const double sn = std::sin(orientation);
    const double eps = 1e-9;
    struct P { double r; double c; };
    std::vector<P> cand;
    auto add = [&](double r, double c) {
        if (r < -eps || r > double(height - 1) + eps ||
            c < -eps || c > double(width - 1) + eps)
            return;
        for (const P& p : cand)
            if (std::fabs(p.r - r) <= 1e-8 && std::fabs(p.c - c) <= 1e-8)
                return;
        cand.push_back({std::max(0.0, std::min(double(height - 1), r)),
                        std::max(0.0, std::min(double(width - 1), c))});
    };
    if (std::fabs(cs) > 1e-12)
    {
        add(0.0, (distance - 0.0 * sn) / cs);
        add(double(height - 1), (distance - double(height - 1) * sn) / cs);
    }
    if (std::fabs(sn) > 1e-12)
    {
        add((distance - 0.0 * cs) / sn, 0.0);
        add((distance - double(width - 1) * cs) / sn, double(width - 1));
    }
    if (cand.empty())
        return Region();
    size_t ia = 0, ib = cand.size() > 1 ? 1 : 0;
    if (cand.size() > 2)
    {
        double best = -1.0;
        for (size_t i = 0; i < cand.size(); ++i)
            for (size_t j = i + 1; j < cand.size(); ++j)
            {
                const double dr = cand[i].r - cand[j].r;
                const double dc = cand[i].c - cand[j].c;
                const double d2 = dr * dr + dc * dc;
                if (d2 > best)
                {
                    best = d2;
                    ia = i;
                    ib = j;
                }
            }
    }
    return genRegionLine(cand[ia].r, cand[ia].c, cand[ib].r, cand[ib].c);
}

Region genRegionPolygon(const std::vector<double>& rows,
                        const std::vector<double>& cols)
{
    if (rows.size() != cols.size())
        throw std::invalid_argument("genRegionPolygon: tuple length mismatch");
    if (rows.empty())
        return Region();
    if (rows.size() == 1)
        return genRegionPoints(rows, cols);
    std::vector<Region> lines;
    lines.reserve(rows.size() - 1);
    for (size_t i = 0; i + 1 < rows.size(); ++i)
        lines.push_back(
            genRegionLine(rows[i], cols[i], rows[i + 1], cols[i + 1]));
    return unionRegions(lines);
}

Region clipRegion(const Region& region, int row1, int col1, int row2, int col2)
{
    if (row1 > row2 || col1 > col2)
        return Region();
    Region rect;
    rect.reserve(size_t(row2 - row1) + 1);
    for (int r = row1; r <= row2; ++r)
        rect.addRun(r, col1, col2);
    rect.normalize();
    return intersectRegion(region, rect);
}

Region clipRegionRel(const Region& region, int top, int bottom, int left,
                     int right)
{
    if (region.isComplement() || region.runs().empty())
        return Region();
    const BBox bb = region.bbox();
    return clipRegion(region, int(bb.row1) + top, int(bb.col1) + left,
                      int(bb.row2) - bottom, int(bb.col2) - right);
}

Region genCircle(double row, double col, double radius)
{
    Region out;
    if (!(radius > 0.0))
        return out;
    // HALCON 的数字圆盘：直径 k = floor(2R) 量化。
    //   k 为奇数：圆心在 (row+0.5, col+0.5)，半径 k/2（.5）；
    //   k 为偶数：圆心在 (row, col)，半径 k/2（整数）。
    // 像素中心按整数坐标判定（探针 probe_simple_ops 的 gen_circle golden）。
    const int k = int(std::floor(2.0 * radius + kEps));
    if (k <= 0)
        return out;
    const double r = 0.5 * k;
    const double cy = (k & 1) ? row + 0.5 : row;
    const double cx = (k & 1) ? col + 0.5 : col;
    const int32_t r1 = int32_t(std::ceil(cy - r));
    const int32_t r2 = int32_t(std::floor(cy + r));
    for (int32_t y = r1; y <= r2; ++y)
    {
        const double dy = double(y) - cy;
        const double hw2 = r * r - dy * dy;
        if (hw2 < 0.0)
            continue;
        const double hw = std::sqrt(hw2);
        int32_t cb = int32_t(std::ceil(cx - hw - kEps));
        int32_t ce = int32_t(std::floor(cx + hw + kEps));
        if (cb <= ce)
            out.addRun(y, cb, ce);
    }
    out.setConvexPrimitive(true); // HRLSCircle 设置的凸标志
    return out;
}

Region genRectangle1(int row1, int col1, int row2, int col2)
{
    if (row1 > row2)
        std::swap(row1, row2);
    if (col1 > col2)
        std::swap(col1, col2);
    Region out;
    for (int r = row1; r <= row2; ++r)
        out.addRun(r, col1, col2);
    out.setConvexPrimitive(true);
    return out;
}

Region genRectangle2(double row, double col, double phi, double len1,
                     double len2)
{
    // HRLRectangle2（RVA 0x2860540 / worker 0x2860540，size 0x880）的复刻。
    // 角度先归一到 [0,π)；phi>=π/2 时减 π/2 并交换两条半边长。四角用
    // round-half-away 取整后，用 HRLInterpol（a8=0/1）对两条折线做
    // 逐行槽填充，相邻边共享顶点槽（后边首槽覆盖前边末槽）。
    double l1 = std::fabs(len1);
    double l2 = std::fabs(len2);
    while (phi < 0.0)
        phi += kPi;
    while (phi > kPi)
        phi -= kPi;
    if (phi >= 0.5 * kPi)
    {
        phi -= 0.5 * kPi;
        std::swap(l1, l2);
    }

    const double s = std::sin(phi), c = std::cos(phi);
    const double ur = -s, uc = c; // len1 轴 (row,col)
    const double vr = c, vc = s;  // len2 轴 (row,col)
    auto corner = [&](double a, double b) {
        return std::make_pair(
            int32_t(std::round(row + a * l1 * ur + b * l2 * vr)),
            int32_t(std::round(col + a * l1 * uc + b * l2 * vc)));
    };
    const auto c1 = corner(1, -1);
    const auto c2 = corner(-1, -1);
    const auto c3 = corner(-1, 1);
    const auto c4 = corner(1, 1);

    // 与 convexHullRegion 相同的写法：槽直接写入左/右链（每条边先弹掉
    // 共享顶点），最后用 Region(runs, assumeNormalized=true) 直接构造。
    std::vector<std::pair<int32_t, int32_t>> left, right;
    const int32_t rLo = std::min(std::min(c1.first, c2.first),
                                 std::min(c3.first, c4.first));
    const int32_t rHi = std::max(std::max(c1.first, c2.first),
                                 std::max(c3.first, c4.first));
    const size_t hcap = size_t(std::max(0, rHi - rLo)) + 2;
    left.reserve(hcap);
    right.reserve(hcap);
    auto addEdge = [](std::vector<std::pair<int32_t, int32_t>>& dst, int32_t r1,
                      int32_t c1s, int32_t r2, int32_t c2s, bool rightChain) {
        if (!dst.empty())
            dst.pop_back(); // 共享顶点：由本条边覆盖
        interpolSlots(r1, c1s, r2, c2s, rightChain, dst);
    };
    addEdge(left, c1.first, c1.second, c2.first, c2.second, false);
    addEdge(left, c2.first, c2.second, c3.first, c3.second, false);
    addEdge(right, c1.first, c1.second, c4.first, c4.second, true);
    addEdge(right, c4.first, c4.second, c3.first, c3.second, true);

    std::vector<Run> runs;
    const size_t n = std::min(left.size(), right.size());
    runs.reserve(n);
    for (size_t k = 0; k < n; ++k)
    {
        const int32_t rr = right[k].first;
        const int32_t cb = left[k].second;
        const int32_t ce = right[k].second;
        if (cb <= ce)
            runs.emplace_back(rr, cb, ce);
    }
    Region out(std::move(runs), true);
    out.setConvexPrimitive(true);
    return out;
}

Region genEllipse(double row, double col, double phi, double ra, double rb)
{
    Region out;
    if (!(ra > 0.0) || !(rb > 0.0))
        return out;
    // HALCON 的 phi=+a 对应屏幕上的 -a；半轴按像素方块外扩 0.5。
    const double c = std::cos(phi), s = -std::sin(phi);
    const double ha = ra + 0.5;
    const double hb = rb + 0.5;
    const double ext = std::max(ha, hb);
    const int32_t r1 = int32_t(std::ceil(row - ext));
    const int32_t r2 = int32_t(std::floor(row + ext));
    for (int32_t y = r1; y <= r2; ++y)
    {
        const double dy = double(y) - row;
        // u = c*dx - s*dy, v = s*dx + c*dy
        // (u/ha)^2 + (v/hb)^2 <= 1
        const double A = (c * c) / (ha * ha) + (s * s) / (hb * hb);
        const double B = 2.0 * c * s * dy *
                         (1.0 / (ha * ha) - 1.0 / (hb * hb));
        const double C = (s * s) * dy * dy / (ha * ha) +
                         (c * c) * dy * dy / (hb * hb) - 1.0;
        if (A <= 0.0)
            continue;
        const double disc = B * B - 4.0 * A * C;
        if (disc < 0.0)
            continue;
        const double sq = std::sqrt(disc);
        const double x1 = (-B - sq) / (2.0 * A);
        const double x2 = (-B + sq) / (2.0 * A);
        const int32_t cb = int32_t(std::ceil(col + x1 - kEps));
        const int32_t ce = int32_t(std::floor(col + x2 + kEps));
        if (cb <= ce)
            out.addRun(y, cb, ce);
    }
    out.setConvexPrimitive(true);
    return out;
}

Region genRegionPolygonFilled(const std::vector<double>& rows,
                              const std::vector<double>& cols)
{
    const Region outline = genRegionPolygon(rows, cols);
    if (outline.empty())
        return outline;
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

Rect1Params smallestRectangle1(const Region& region)
{
    Rect1Params out;
    if (region.empty())
        return out;
    const BBox b = region.bbox();
    out.row1 = b.row1;
    out.col1 = b.col1;
    out.row2 = b.row2;
    out.col2 = b.col2;
    return out;
}

} // namespace hv
