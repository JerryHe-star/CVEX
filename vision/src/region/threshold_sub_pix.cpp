#include "threshold_sub_pix.h"

#include <opencv2/core.hpp>

#include <algorithm>
#include <map>
#include <utility>
#include <vector>

namespace hv {

namespace {

struct Pt
{
    double r = 0, c = 0;
};

struct Seg
{
    Pt a, b;
};

using Key = std::pair<double, double>;

inline Key keyOf(const Pt& p) { return {p.r, p.c}; }
inline bool samePt(const Pt& a, const Pt& b) { return a.r == b.r && a.c == b.c; }

// marching squares 的边序（高灰度在行进方向右侧），与 HALCON 20.11
// 的 threshold_sub_pix 在阶跃/高斯斑上逐点反推得到：
//   0=上 1=右 2=下 3=左。表项为 (起点边, 终点边)。
const int kEdgeOrder[16][2] = {
    {-1, -1}, {3, 0}, {0, 1}, {3, 1},
    {1, 2},   {-1, -1}, {0, 2}, {3, 2},
    {2, 3},   {2, 0}, {-1, -1}, {2, 1},
    {1, 3},   {1, 0}, {0, 3}, {-1, -1},
};

Pt edgePoint(int r, int c, int e, const double v[4], double T)
{
    // v[0]=左上, v[1]=右上, v[2]=右下, v[3]=左下
    switch (e)
    {
    case 0: return {double(r), c + (T - v[0]) / (v[1] - v[0])};
    case 1: return {r + (T - v[1]) / (v[2] - v[1]), double(c + 1)};
    case 2: return {double(r + 1), c + (T - v[3]) / (v[2] - v[3])};
    default: return {r + (T - v[0]) / (v[3] - v[0]), double(c)};
    }
}

std::vector<std::vector<Pt>> traceSegments(const std::vector<Seg>& segs)
{
    std::map<Key, std::vector<int>> byStart, byEnd;
    for (int i = 0; i < (int)segs.size(); ++i)
    {
        byStart[keyOf(segs[(size_t)i].a)].push_back(i);
        byEnd[keyOf(segs[(size_t)i].b)].push_back(i);
    }

    std::vector<char> used(segs.size(), 0);
    std::vector<std::vector<Pt>> chains;
    for (int i = 0; i < (int)segs.size(); ++i)
    {
        if (used[(size_t)i])
            continue;
        used[(size_t)i] = 1;
        const Pt a = segs[(size_t)i].a, b = segs[(size_t)i].b;
        std::vector<Pt> fwd{a, b};
        Pt pt = b;
        bool closed = false;
        while (true)
        {
            auto it = byStart.find(keyOf(pt));
            if (it == byStart.end())
                break;
            int next = -1;
            for (int cand : it->second)
                if (!used[(size_t)cand])
                {
                    next = cand;
                    break;
                }
            if (next < 0)
                break;
            used[(size_t)next] = 1;
            const Pt nxt = segs[(size_t)next].b;
            fwd.push_back(nxt);
            if (samePt(nxt, a))
            {
                closed = true;
                break;
            }
            pt = nxt;
        }
        if (!closed)
        {
            std::vector<Pt> back;
            Pt q = a;
            while (true)
            {
                auto it = byEnd.find(keyOf(q));
                if (it == byEnd.end())
                    break;
                int prev = -1;
                for (int cand : it->second)
                    if (!used[(size_t)cand])
                    {
                        prev = cand;
                        break;
                    }
                if (prev < 0)
                    break;
                used[(size_t)prev] = 1;
                const Pt prv = segs[(size_t)prev].a;
                back.push_back(prv);
                q = prv;
            }
            std::reverse(back.begin(), back.end());
            back.insert(back.end(), fwd.begin(), fwd.end());
            fwd.swap(back);
            // HALCON 的开放链从“无后继”的那一端输出（与有向线段反向）。
            std::reverse(fwd.begin(), fwd.end());
        }

        // 去掉相邻重复点（闭合链保留首尾重复）。
        std::vector<Pt> chain;
        for (const Pt& p : fwd)
            if (chain.empty() || !samePt(chain.back(), p))
                chain.push_back(p);
        if (closed && chain.size() > 1 && samePt(chain.front(), chain.back()))
            chain.pop_back();  // 先去掉重复尾，下面统一补回
        if (closed && !chain.empty())
            chain.push_back(chain.front());
        chains.push_back(std::move(chain));
    }
    return chains;
}

} // namespace

std::vector<XldCont> thresholdSubPix(const Image& src, double threshold)
{
    std::vector<XldCont> out;
    if (src.empty())
        return out;
    cv::Mat gray;
    src.plane0().convertTo(gray, CV_64F);
    const int rows = gray.rows, cols = gray.cols;
    if (rows < 2 || cols < 2)
        return out;

    std::vector<Seg> segs;
    segs.reserve((size_t)(rows - 1) * (cols - 1));
    for (int r = 0; r < rows - 1; ++r)
    {
        const double* p0 = gray.ptr<double>(r);
        const double* p1 = gray.ptr<double>(r + 1);
        for (int c = 0; c < cols - 1; ++c)
        {
            const double v[4] = {p0[c], p0[c + 1], p1[c + 1], p1[c]};
            const bool b0 = v[0] > threshold;
            const bool b1 = v[1] > threshold;
            const bool b2 = v[2] > threshold;
            const bool b3 = v[3] > threshold;
            const int cs = (b0 ? 1 : 0) | (b1 ? 2 : 0) | (b2 ? 4 : 0) | (b3 ? 8 : 0);
            if (cs == 0 || cs == 15)
                continue;
            int pairs[2][2];
            int np = 1;
            if (cs == 5 || cs == 10)
            {
                const double vc = 0.25 * (v[0] + v[1] + v[2] + v[3]);
                np = 2;
                if (cs == 5)
                {
                    if (vc > threshold)
                    {
                        pairs[0][0] = 1; pairs[0][1] = 0;
                        pairs[1][0] = 3; pairs[1][1] = 2;
                    }
                    else
                    {
                        pairs[0][0] = 3; pairs[0][1] = 0;
                        pairs[1][0] = 1; pairs[1][1] = 2;
                    }
                }
                else
                {
                    if (vc > threshold)
                    {
                        pairs[0][0] = 0; pairs[0][1] = 3;
                        pairs[1][0] = 2; pairs[1][1] = 1;
                    }
                    else
                    {
                        pairs[0][0] = 0; pairs[0][1] = 1;
                        pairs[1][0] = 2; pairs[1][1] = 3;
                    }
                }
            }
            else
            {
                pairs[0][0] = kEdgeOrder[cs][0];
                pairs[0][1] = kEdgeOrder[cs][1];
            }
            for (int k = 0; k < np; ++k)
            {
                Seg s;
                s.a = edgePoint(r, c, pairs[k][0], v, threshold);
                s.b = edgePoint(r, c, pairs[k][1], v, threshold);
                segs.push_back(s);
            }
        }
    }

    const std::vector<std::vector<Pt>> chains = traceSegments(segs);
    for (const std::vector<Pt>& ch : chains)
    {
        if (ch.size() < 2)
            continue;
        XldCont cont;
        cont.reserve(ch.size());
        for (const Pt& p : ch)
            cont.push_back((float)p.c, (float)p.r);
        cont.setClosed(samePt(ch.front(), ch.back()));
        out.push_back(std::move(cont));
    }
    return out;
}

} // namespace hv
