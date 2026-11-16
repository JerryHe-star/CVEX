#include "contour.h"
#include "contour_border_table.h"

#include "region_primitives.h"

#include <cstdint>
#include <stdexcept>
#include <vector>

namespace hv {

namespace {

// 逐行 run 索引：把“像素是否前景”的查询从 bbox 位图改成 run 区间查找。
// HALCON 的 HRLToCont 也是直接在 run 上走轮廓，不建位图；本库此前按
// bbox 建 uint8 位图，对 11.1M 像素/300 区域的基准要多写 ~4 千万字节。
struct RowIndex
{
    int first = 0; // runs 中的下标区间 [first,last)
    int last = 0;
};

struct RunGrid
{
    int row0 = 0, col0 = 0;
    int height = 0, width = 0;
    const std::vector<Run>* runs = nullptr;
    std::vector<RowIndex> rows; // 每行对应的 run 下标区间

    // grid 行号 -> 该行的 run 区间；越界返回 nullptr（即背景）。
    const RowIndex* rowAt(int gr) const
    {
        const int r = gr + row0 - 1;
        if (r < row0 || r >= row0 + height)
            return nullptr;
        return &rows[size_t(r - row0)];
    }

    // 一次扫描同时得到 c-1 与 c 两列的前景状态（轮廓行走只要这两列）。
    // 返回值：(c 列) | (c-1 列) << 1，省掉 4 个 bool 参数。
    unsigned pairBits(const RowIndex* ri, int gc) const
    {
        if (!ri)
            return 0;
        const int cr = gc + col0 - 1;      // 右列
        const int cl = cr - 1;             // 左列
        if (cr < col0 || cl >= col0 + width)
            return 0;
        const std::vector<Run>& rv = *runs;
        int i = ri->first;
        // 一行 run 很多时（复杂形状可达几十个）先用二分跳到 cl 所在的 run，
        // 否则每步都要从行首线性扫，单步成本随 run 数线性上升。
        if (ri->last - ri->first > 8)
        {
            int lo = ri->first, hi = ri->last - 1, pos = ri->last;
            while (lo <= hi)
            {
                const int mid = (lo + hi) >> 1;
                if (rv[mid].ce < cl)
                    lo = mid + 1;
                else
                {
                    pos = mid;
                    hi = mid - 1;
                }
            }
            i = pos;
        }
        unsigned bits = 0;
        for (; i < ri->last; ++i)
        {
            const Run& run = rv[i];
            if (run.ce < cl)
                continue;
            if (run.cb > cr)
                break;
            if (run.cb <= cl && cl <= run.ce)
                bits |= 2u;
            if (run.cb <= cr && cr <= run.ce)
                bits |= 1u;
            if (bits == 3u)
                break;
        }
        return bits;
    }

    // 定位绝对列 c 所在的 run 下标；不在任何 run 内返回 -1。
    // 行内 run 少时线性、多时二分（复杂形状一行可达几十个）。
    int findRun(const RowIndex* ri, int32_t c) const
    {
        if (!ri)
            return -1;
        const std::vector<Run>& rv = *runs;
        if (ri->last - ri->first <= 8)
        {
            for (int i = ri->first; i < ri->last; ++i)
            {
                if (c < rv[i].cb)
                    return -1;
                if (c <= rv[i].ce)
                    return i;
            }
            return -1;
        }
        int lo = ri->first, hi = ri->last - 1, pos = -1;
        while (lo <= hi)
        {
            const int mid = (lo + hi) >> 1;
            if (rv[mid].ce < c)
                lo = mid + 1;
            else
            {
                pos = mid;
                hi = mid - 1;
            }
        }
        return (pos >= 0 && rv[pos].cb <= c) ? pos : -1;
    }

    // grid 列 gc 所在 run 的右端（grid 列）；不在任何 run 内返回 gc-1。
    int runCeAt(const RowIndex* ri, int gc) const
    {
        const int i = findRun(ri, gc + col0 - 1);
        if (i < 0)
            return gc - 1;
        return int((*runs)[i].ce - col0 + 1);
    }

    // grid 列 gc 所在 run 的左端（grid 列）；不在任何 run 内返回 width+2。
    int runCbAt(const RowIndex* ri, int gc) const
    {
        const int i = findRun(ri, gc + col0 - 1);
        if (i < 0)
            return width + 2;
        return int((*runs)[i].cb - col0 + 1);
    }

    // 第一个 >= gc 的前景 grid 列；没有返回 width+2（越界即视为背景）。
    int nextFgAt(const RowIndex* ri, int gc) const
    {
        if (!ri || gc > width)
            return width + 2;
        const int32_t c = gc + col0 - 1;
        const std::vector<Run>& rv = *runs;
        if (ri->last - ri->first <= 8)
        {
            for (int i = ri->first; i < ri->last; ++i)
            {
                const Run& run = rv[i];
                if (run.ce < c)
                    continue;
                return int(run.cb - col0 + 1) < gc ? gc
                                                   : int(run.cb - col0 + 1);
            }
            return width + 2;
        }
        int lo = ri->first, hi = ri->last - 1, pos = ri->last;
        while (lo <= hi)
        {
            const int mid = (lo + hi) >> 1;
            if (rv[mid].ce < c)
                lo = mid + 1;
            else
            {
                pos = mid;
                hi = mid - 1;
            }
        }
        if (pos >= ri->last)
            return width + 2;
        return int(rv[pos].cb - col0 + 1) < gc ? gc : int(rv[pos].cb - col0 + 1);
    }

    // 最后一个 <= gc 的前景 grid 列；没有返回 0。
    int prevFgAt(const RowIndex* ri, int gc) const
    {
        if (!ri)
            return 0;
        if (gc > width)
            gc = width;
        const int32_t c = gc + col0 - 1;
        const std::vector<Run>& rv = *runs;
        int i;
        if (ri->last - ri->first <= 8)
        {
            i = ri->last - 1;
            for (; i >= ri->first; --i)
                if (rv[i].cb <= c)
                    break;
        }
        else
        {
            // 二分找最后一个 cb <= c 的 run
            int lo = ri->first, hi = ri->last - 1, pos = ri->first - 1;
            while (lo <= hi)
            {
                const int mid = (lo + hi) >> 1;
                if (rv[mid].cb <= c)
                {
                    pos = mid;
                    lo = mid + 1;
                }
                else
                    hi = mid - 1;
            }
            i = pos;
        }
        if (i < ri->first)
            return 0;
        return int(std::min<int32_t>(rv[i].ce, c) - col0 + 1);
    }
};

RunGrid makeGrid(const Region& comp)
{
    const BBox bb = comp.bbox();
    RunGrid g;
    g.row0 = bb.row1;
    g.col0 = bb.col1;
    g.height = int(bb.height());
    g.width = int(bb.width());
    g.runs = &comp.runs();
    g.rows.assign(size_t(g.height), RowIndex{});
    const std::vector<Run>& runs = comp.runs();
    for (int i = 0; i < int(runs.size()); ++i)
    {
        RowIndex& ri = g.rows[size_t(runs[i].row - g.row0)];
        if (ri.first == 0 && ri.last == 0)
        {
            ri.first = i;
            ri.last = i + 1;
        }
        else
            ri.last = i + 1;
    }
    return g;
}

struct Vertex
{
    int r, c;
};

// 每步的方向选择只取决于 (上一方向 d, 4 邻域位 A/B/C/D)，共 4×16 = 64 种：
//   east = A&&!C  south = B&&!A  west = D&&!B  north = C&&!D
// 候选顺序 [右转, 直行, 左转]；鞍点（两个对角前景）时选“右侧像素 ≠ 上一条
// 边右侧像素”的分支——上一条边的右侧像素在当前顶点上恒是 A/B/C/D 之一
// （E→B、S→D、W→C、N→A），所以鞍点规则同样只依赖 d。
// 表值 = 下一方向 0..3，-1 表示无路可走（行走结束）。
const signed char* contourDirLut()
{
    static const std::vector<signed char> lut = [] {
        std::vector<signed char> t(64, -1);
        const int prevIdx[4] = {1, 3, 2, 0};  // E→B S→D W→C N→A
        const int rightIdx[4] = {0, 1, 3, 2}; // E→A S→B W→D N→C
        for (int d = 0; d < 4; ++d)
            for (int bits = 0; bits < 16; ++bits)
            {
                const int A = bits & 1, B = (bits >> 1) & 1;
                const int C = (bits >> 2) & 1, D = (bits >> 3) & 1;
                const bool ok[4] = {A && !C, B && !A, D && !B, C && !D};
                const int cand[3] = {(d + 1) & 3, d, (d + 3) & 3};
                int valid[3], nv = 0;
                for (int k = 0; k < 3; ++k)
                    if (ok[cand[k]])
                        valid[nv++] = cand[k];
                if (nv == 0)
                    continue;
                int nd = valid[0];
                if (nv > 1)
                    for (int k = 0; k < nv; ++k)
                        if (rightIdx[valid[k]] != prevIdx[d])
                        {
                            nd = valid[k];
                            break;
                        }
                t[size_t(d * 16 + bits)] = signed char(nd);
            }
        return t;
    }();
    return lut.data();
}

const int kDr[4] = {0, 1, 0, -1}; // east, south, west, north
const int kDc[4] = {1, 0, -1, 0};

// 把分量轮廓点追加到 pts。regionContour 直接把所有分量写进同一个输出
// vector（省掉每分量一个临时 vector + insert 拷贝 + 反复扩容）。
void traceComponentInto(const Region& comp, std::vector<cv::Point2i>& pts)
{
    const size_t compStart = pts.size();
    const std::vector<Run>& runs = comp.runs();
    if (runs.empty())
        return;
    if (comp.runCount() == 1 && runs[0].length() == 1)
    {
        const cv::Point2i p(int(runs[0].ce), int(runs[0].row));
        pts.push_back(p);
        pts.push_back(p);
        return;
    }

    const RunGrid g = makeGrid(comp);

    // 起点：第一个 run 的最右像素的左上角（grid 坐标含 1 像素边框）。
    const Run& first = runs.front();
    const Vertex start{int(first.row - g.row0 + 1),
                       int(first.ce - g.col0 + 1)};
    Vertex v = start;
    int d = 0;
    int64_t steps = 0;
    const int64_t maxSteps = 16 * (comp.area() + 8);

    // 顶点周围只需 4 个像素：A=(r,c) B=(r,c-1) C=(r-1,c) D=(r-1,c-1)。
    // 四条边的“右侧前景 && 左侧背景”可以全部由这 4 个值组合出来，
    // 每步只做 2 次行扫描（旧实现最多 12 次像素查询）。
    //   east  = A && !C    south = B && !A
    //   west  = D && !B    north = C && !D
    pts.reserve(size_t(runs.size()) * 8 + 16);
    const RowIndex* rowCur = nullptr;
    const RowIndex* rowUp = nullptr;
    int cachedRow = 0;
    int lastEmitR = -1000000, lastEmitC = -1000000;
    const signed char* const dirLut = contourDirLut();
    while (true)
    {
        if (steps == 0 || v.r != cachedRow)
        {
            rowCur = g.rowAt(v.r);
            rowUp = g.rowAt(v.r - 1);
            cachedRow = v.r;
        }
        // bits = A | B<<1 | C<<2 | D<<3（A=(r,c) B=(r,c-1) C=(r-1,c) D=(r-1,c-1)）
        const unsigned bits = g.pairBits(rowCur, v.c) |
                              (g.pairBits(rowUp, v.c) << 2);
        const int nd = dirLut[(d << 4) + int(bits)];
        if (nd < 0)
            break;

        if (v.r == start.r && v.c == start.c && nd == 0 && steps > 0)
            break;

        // east/west 整段批处理：只要“本行前景 && 相邻行背景”连续成立，
        // 该处唯一可走方向就是 east（west 同理），可以一次产出整段点，
        // 省掉逐点的两次邻域查询。南/北需要列方向游程，仍逐点走。
        if (nd == 0)
        {
            int ce = g.runCeAt(rowCur, v.c);
            const int up = g.nextFgAt(rowUp, v.c);
            if (up - 1 < ce)
                ce = up - 1;
            if (ce > g.width)
                ce = g.width;
            if (steps > 0 && v.r == start.r && start.c > v.c && ce >= start.c)
                ce = start.c - 1;
            const int cnt = ce - v.c + 1;
            if (cnt > 0)
            {
                if (v.r != lastEmitR || v.c != lastEmitC)
                    pts.emplace_back(int(v.c + g.col0 - 1),
                                     int(v.r + g.row0 - 1));
                for (int x = v.c + 1; x <= ce; ++x)
                    pts.emplace_back(int(x + g.col0 - 1),
                                     int(v.r + g.row0 - 1));
                lastEmitR = v.r;
                lastEmitC = ce;
                v.c = ce + 1;
                d = 0;
                steps += cnt;
                if (steps > maxSteps)
                    break;
                continue;
            }
        }
        else if (nd == 2)
        {
            int xEnd = g.runCbAt(rowUp, v.c - 1); // 上一行前景 run 的左端
            // west 只要求 D fg && B bg（不要求 A fg），所以还必须在
            // “本行左侧最近前景”处停下，否则会跨过本行的其它 run。
            const int leftFg = g.prevFgAt(rowCur, v.c - 1);
            if (leftFg + 1 > xEnd)
                xEnd = leftFg + 1;
            if (xEnd < 1)
                xEnd = 1;
            if (steps > 0 && v.r == start.r && start.c < v.c && xEnd <= start.c)
                xEnd = start.c;
            const int cnt = v.c - xEnd;
            if (cnt > 0)
            {
                if (v.r - 1 != lastEmitR || v.c - 1 != lastEmitC)
                    pts.emplace_back(int(v.c - 1 + g.col0 - 1),
                                     int(v.r - 1 + g.row0 - 1));
                for (int x = v.c - 1; x > xEnd; --x)
                    pts.emplace_back(int(x - 1 + g.col0 - 1),
                                     int(v.r - 1 + g.row0 - 1));
                lastEmitR = v.r - 1;
                lastEmitC = xEnd;
                v.c = xEnd;
                d = 2;
                steps += cnt;
                if (steps > maxSteps)
                    break;
                continue;
            }
        }

        const int rr = (nd >= 2) ? v.r - 1 : v.r;
        const int rc = (nd == 1 || nd == 2) ? v.c - 1 : v.c;
        if (rr != lastEmitR || rc != lastEmitC)
        {
            pts.emplace_back(int(rc + g.col0 - 1), int(rr + g.row0 - 1));
            lastEmitR = rr;
            lastEmitC = rc;
        }
        v.r += kDr[nd];
        v.c += kDc[nd];
        d = nd;

        if (++steps > maxSteps)
            break;
    }

    if (pts.size() > size_t(compStart) && pts.back() != pts[size_t(compStart)])
        pts.push_back(pts[size_t(compStart)]);
}

std::vector<cv::Point2i> traceComponent(const Region& comp)
{
    std::vector<cv::Point2i> pts;
    traceComponentInto(comp, pts);
    return pts;
}

int chainCode(int dr, int dc)
{
    static const int map[3][3] = {
        {3, 2, 1}, // dr=-1: NW,N,NE
        {4, 0, 0}, // dr=0:  W,dup,E
        {5, 6, 7}, // dr=1:  SW,S,SE
    };
    return map[dr + 1][dc + 1];
}

// 像素链 -> crack 顶点多边形（HContourToBorder 的 a4!=1 分支）。
std::vector<cv::Point2d> borderFromChain(const std::vector<cv::Point2i>& chain)
{
    std::vector<cv::Point2d> out;
    if (chain.size() < 2)
        return out;
    if (chain.size() == 2 && chain[0] == chain[1])
    {
        const double x = chain[0].x, y = chain[0].y;
        out = {{x - 0.5, y - 0.5}, {x + 0.5, y - 0.5}, {x + 0.5, y + 0.5},
               {x - 0.5, y + 0.5}, {x - 0.5, y - 0.5}};
        return out;
    }
    std::vector<uint8_t> codes(chain.size() - 1);
    for (size_t i = 0; i + 1 < chain.size(); ++i)
        codes[i] = uint8_t(chainCode(chain[i + 1].y - chain[i].y,
                                     chain[i + 1].x - chain[i].x));
    uint8_t prev = codes.back();
    for (size_t i = 0; i + 1 < chain.size(); ++i)
    {
        const uint8_t cur = codes[i];
        const BorderOffset& off = kBorder[prev][cur];
        for (int k = 0; k < off.n; ++k)
            out.emplace_back(double(chain[i].x) + 0.5 * double(off.d[k][1]),
                             double(chain[i].y) + 0.5 * double(off.d[k][0]));
        prev = cur;
    }
    if (!out.empty())
        out.push_back(out.front());
    return out;
}

void appendBorderHoles(const Region& comp, std::vector<XldCont>& out)
{
    const std::vector<cv::Point2i> chain = traceComponent(comp);
    const std::vector<cv::Point2d> border = borderFromChain(chain);
    if (!border.empty())
    {
        XldCont x;
        x.reserve(border.size());
        for (const cv::Point2d& p : border)
            x.push_back(float(p.x), float(p.y));
        out.push_back(std::move(x));
    }
    const Region filled = fillHoles(comp);
    const Region diff = differenceRegion(filled, comp);
    for (const Region& hole : connectedComponents(diff, 8))
        appendBorderHoles(hole, out);
}

} // namespace

std::vector<cv::Point2i> regionContour(const Region& region)
{
    std::vector<cv::Point2i> out;
    if (region.isComplement() || region.runs().empty())
        return out;
    const std::vector<Region> comps = connectedComponents(region, 8);
    // 轮廓点数与 bbox 周长同量级（复杂形状会更多）；按周长 + run 数估个
    // 初值，让所有分量共用同一个输出 buffer，避免每分量 vector + insert
    // 拷贝与反复扩容（1M 点级别时能省 2–3 ms）。
    const BBox bb = region.bbox();
    out.reserve(size_t(4) * (size_t(bb.height()) + size_t(bb.width())) +
                region.runs().size() * 2 + 16);
    for (const Region& c : comps)
        traceComponentInto(c, out);
    return out;
}

std::vector<XldCont> genContourRegionXld(const Region& region,
                                         const std::string& mode)
{
    if (mode != "center" && mode != "border" && mode != "border_holes")
        throw std::invalid_argument(
            "genContourRegionXld: unknown Mode='" + mode + "'");
    std::vector<XldCont> out;
    if (region.isComplement() || region.runs().empty())
        return out;
    const std::vector<Region> comps = connectedComponents(region, 8);
    for (const Region& c : comps)
    {
        if (mode == "border_holes")
        {
            appendBorderHoles(c, out);
            continue;
        }
        const std::vector<cv::Point2i> pts = traceComponent(c);
        if (pts.empty())
            continue;
        if (mode == "border")
        {
            const std::vector<cv::Point2d> border = borderFromChain(pts);
            if (!border.empty())
            {
                XldCont x;
                x.reserve(border.size());
                for (const cv::Point2d& p : border)
                    x.push_back(float(p.x), float(p.y));
                out.push_back(std::move(x));
            }
            continue;
        }
        if (pts.size() == 2 && pts[0] == pts[1])
        {
            // 单像素退化：一个点 (col-0.5,row-0.5)。
            XldCont x;
            x.push_back(float(pts[0].x) - 0.5f, float(pts[0].y) - 0.5f);
            out.push_back(std::move(x));
        }
        else
        {
            XldCont x;
            x.reserve(pts.size());
            for (const cv::Point2i& p : pts)
                x.push_back(float(p.x), float(p.y));
            out.push_back(std::move(x));
        }
    }
    return out;
}

} // namespace hv
