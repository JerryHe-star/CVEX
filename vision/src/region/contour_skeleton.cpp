#include "contour_skeleton.h"

#include <opencv2/core.hpp>

#include <array>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>
#include <unordered_map>
#include <utility>
#include <vector>

namespace hv {

namespace {

/// HALCON gen_contours_skeleton_xld 的预处理（HXLDGenCont 依次调用
/// sub_182CE93E0 与 sub_182CE8EC0）：先编码 1=背景、2=前景，再填补
/// “上下左右四邻域全为前景”的背景像素，最后按行优先顺序删除 8 连通
/// 冗余像素。原地修改 mask（0/1）。
void preprocessXldSkeleton(cv::Mat& thin)
{
    const int rows = thin.rows, cols = thin.cols;
    std::vector<uchar> buf((size_t)rows * cols, 1);
    for (int r = 0; r < rows; ++r)
    {
        const uchar* pt = thin.ptr<uchar>(r);
        uchar* pb = &buf[(size_t)r * cols];
        for (int c = 0; c < cols; ++c)
            pb[c] = pt[c] ? 2 : 1;
    }
    auto at = [&](int r, int c) -> int {
        if (r < 0 || c < 0 || r >= rows || c >= cols)
            return 1;
        return buf[(size_t)r * cols + c];
    };
    for (int r = 0; r < rows; ++r)
        for (int c = 0; c < cols; ++c)
            if (buf[(size_t)r * cols + c] == 1 &&
                at(r - 1, c) != 1 && at(r + 1, c) != 1 &&
                at(r, c - 1) != 1 && at(r, c + 1) != 1)
                buf[(size_t)r * cols + c] = 2;

    for (int r = 0; r < rows; ++r)
        for (int c = 0; c < cols; ++c)
        {
            if (buf[(size_t)r * cols + c] != 2)
                continue;
            const int U = at(r - 1, c), UL = at(r - 1, c - 1), UR = at(r - 1, c + 1);
            const int L = at(r, c - 1), R = at(r, c + 1);
            const int DL = at(r + 1, c - 1), D = at(r + 1, c), DR = at(r + 1, c + 1);
            bool eval = false;
            if (U != 1)
                eval = (R != 1) ? true : (L != 1);
            else
                eval = (R != 1) ? (D != 1) : (D != 1 && L != 1);
            if (!eval)
                continue;
            if (UL + UR + DR + DL == 4 && (D + L) + (R + U) == 8)
                continue;
            const int v88 = R + U, v87 = D + L;
            bool keep = false;
            if (D + v88 == 6)
                keep = (L + DL + DR + UL + UR == 5);
            if (v88 == 2 && UR == 2)
                keep = true;
            if (L + R + D == 6 && U + UL + DL + UR + DR == 5)
                keep = true;
            if (R + D == 2 && DR == 2)
                keep = true;
            if (U + v87 == 6 && R + UR + UL + DR + DL == 5)
                keep = true;
            if (v87 == 2 && DL == 2)
                keep = true;
            const int v66 = L + U;
            if ((v66 + R == 6 && DR + D + UR + UL + DL == 5) ||
                (v66 == 2 && UL == 2))
                keep = true;
            if (!keep)
                buf[(size_t)r * cols + c] = 1;
        }
    for (int r = 0; r < rows; ++r)
    {
        uchar* pt = thin.ptr<uchar>(r);
        const uchar* pb = &buf[(size_t)r * cols];
        for (int c = 0; c < cols; ++c)
            pt[c] = (pb[c] == 2) ? 1 : 0;
    }
}

/// 8 邻域链走法：junction 模板 + 线性游标 + 固定方向序。
/// contours 的点为 (x=col, y=row)。
void skeletonChains(cv::Mat thin, std::vector<std::vector<cv::Point>>& contours)
{
    preprocessXldSkeleton(thin);
    const int rows = thin.rows, cols = thin.cols;
    if (std::getenv("SBM_DEBUG_XLD"))
    {
        std::fprintf(stderr, "[xld] preprocessed %dx%d\n", cols, rows);
        for (int r = 0; r < rows; ++r)
        {
            std::fprintf(stderr, "  ");
            for (int c = 0; c < cols; ++c)
                std::fputc(thin.at<uchar>(r, c) ? '#' : '.', stderr);
            std::fputc('\n', stderr);
        }
    }

    const int kDirR[8] = {-1, -1, -1, 0, 1, 1, 1, 0};
    const int kDirC[8] = {-1, 0, 1, 1, 1, 0, -1, -1};
    static const int kBaseTpl[6][9] = {
        {1, 0, 1, 0, 2, 0, 0, 0, 1},
        {1, 0, 1, 0, 2, 0, 1, 0, 1},
        {1, 0, 0, 0, 2, 1, 0, 1, 0},
        {1, 0, 0, 0, 2, 1, 1, 0, 0},
        {0, 1, 0, 0, 2, 1, 0, 1, 0},
        {0, 1, 0, 1, 2, 1, 0, 1, 0},
    };
    std::array<std::array<int, 9>, 24> tpls{};
    int nTpl = 0;
    for (int b = 0; b < 6; ++b)
    {
        std::array<int, 9> t;
        for (int i = 0; i < 9; ++i)
            t[i] = kBaseTpl[b][i];
        for (int rot = 0; rot < 4; ++rot)
        {
            bool dup = false;
            for (int u = 0; u < nTpl; ++u)
                if (tpls[u] == t)
                {
                    dup = true;
                    break;
                }
            if (!dup)
                tpls[nTpl++] = t;
            const std::array<int, 9> o = t;
            t = {o[6], o[3], o[0], o[7], o[4], o[1], o[8], o[5], o[2]};
        }
    }
    cv::Mat junction = cv::Mat::zeros(thin.size(), CV_8U);
    for (int r = 1; r < rows - 1; ++r)
    {
        const uchar* pt = thin.ptr<uchar>(r);
        for (int c = 1; c < cols - 1; ++c)
        {
            if (!pt[c])
                continue;
            std::array<int, 9> pat{};
            for (int d = 0; d < 9; ++d)
                pat[d] = thin.at<uchar>(r - 1 + d / 3, c - 1 + d % 3) ? 1 : 0;
            pat[4] = 2;
            for (int u = 0; u < nTpl; ++u)
            {
                bool ok = true;
                for (int i = 0; i < 9; ++i)
                    if (tpls[u][i] != 2 && tpls[u][i] != pat[i])
                    {
                        ok = false;
                        break;
                    }
                if (ok)
                {
                    junction.at<uchar>(r, c) = 1;
                    break;
                }
            }
        }
    }

    cv::Mat state(rows, cols, CV_8U, cv::Scalar(0));
    for (int r = 0; r < rows; ++r)
    {
        const uchar* pt = thin.ptr<uchar>(r);
        uchar* ps = state.ptr<uchar>(r);
        const uchar* pj = junction.ptr<uchar>(r);
        for (int c = 0; c < cols; ++c)
            ps[c] = pt[c] ? (pj[c] ? 3 : 2) : 0;
    }
    auto stateAt = [&](int r, int c) -> int {
        if (r < 0 || c < 0 || r >= rows || c >= cols)
            return 0;
        return state.at<uchar>(r, c);
    };
    auto bestDir = [&](int r, int c, int pr, int pc) -> int {
        int score[8] = {0, 0, 0, 0, 0, 0, 0, 0};
        for (int k = 0; k < 8; ++k)
        {
            const int v = stateAt(r + kDirR[k], c + kDirC[k]);
            if (v > 1)
            {
                score[k] = 1;
                if (v == 2)
                    score[k] = 3;
                else if (v == 3)
                    score[k] = 2;
            }
        }
        for (int k = 0; k < 8; ++k)
            if (stateAt(r + kDirR[k], c + kDirC[k]) == 3)
            {
                score[(k + 7) % 8] = 0;
                score[(k + 1) % 8] = 0;
            }
        if (pr >= 0)
            for (int k = 0; k < 8; ++k)
                if (r + kDirR[k] == pr && c + kDirC[k] == pc)
                    score[k] = 0;
        int bk = -1, best = -1;
        for (int k = 0; k < 8; ++k)
            if (score[k] > 0 && score[k] >= best)
            {
                best = score[k];
                bk = k;
            }
        return bk;
    };
    auto junctionDir = [&](int r, int c, int pr, int pc) -> int {
        int score[8] = {0, 0, 0, 0, 0, 0, 0, 0};
        for (int k = 0; k < 8; ++k)
        {
            const int v = stateAt(r + kDirR[k], c + kDirC[k]);
            if (v == 2)
                score[k] = (k & 1) ? 3 : 2;
            else if (v == 3)
                score[k] = 1;
        }
        for (int k = 0; k < 8; ++k)
            if (stateAt(r + kDirR[k], c + kDirC[k]) == 3)
            {
                score[(k + 7) % 8] = 0;
                score[(k + 1) % 8] = 0;
            }
        if (pr >= 0)
            for (int k = 0; k < 8; ++k)
                if (r + kDirR[k] == pr && c + kDirC[k] == pc)
                    score[k] = 0;
        int bk = -1, best = -1;
        for (int k = 0; k < 8; ++k)
            if (score[k] > 0 && score[k] >= best)
            {
                best = score[k];
                bk = k;
            }
        return bk;
    };
    auto activeNbr = [&](int r, int c) -> int {
        int n = 0;
        for (int k = 0; k < 8; ++k)
            if (stateAt(r + kDirR[k], c + kDirC[k]) > 0)
                ++n;
        return n;
    };

    static const int kPrio[8] = {1, 3, 5, 7, 0, 2, 4, 6};
    const long long total = (long long)rows * cols;
    long long cursor = 0;
    int lastLen = 0;
    std::vector<int> preSeen((size_t)total, 0);
    int preGen = 0;
    while (true)
    {
        if (cursor > 0 && lastLen > 2)
        {
            const long long p = cursor - 1;
            if (state.at<uchar>((int)(p / cols), (int)(p % cols)) > 1)
                --cursor;
        }
        lastLen = 0;
        if (cursor >= total)
            break;
        int sr = (int)(cursor / cols), sc = (int)(cursor % cols);
        if (state.at<uchar>(sr, sc) == 0)
        {
            ++cursor;
            continue;
        }
        const long long base = cursor;
        int cr = sr, cc = sc, pr = -1, pc = -1;
        bool closed = false;
        ++preGen;
        for (int steps = 1;; ++steps)
        {
            if (activeNbr(cr, cc) <= 1 || junction.at<uchar>(cr, cc))
            {
                closed = (steps > 1 && cr == sr && cc == sc);
                break;
            }
            if (steps > 1 && cr == sr && cc == sc)
            {
                closed = true;
                break;
            }
            const int pidx = cr * cols + cc;
            if (preSeen[(size_t)pidx] == preGen)
                break;
            preSeen[(size_t)pidx] = preGen;
            int k = -1;
            for (int t = 0; t < 8 && k < 0; ++t)
            {
                const int kk = kPrio[t];
                const int nr = cr + kDirR[kk], nc = cc + kDirC[kk];
                if (nr < 0 || nc < 0 || nr >= rows || nc >= cols)
                    continue;
                if (state.at<uchar>(nr, nc) == 0)
                    continue;
                if (steps > 1 && nr == pr && nc == pc)
                    continue;
                k = kk;
            }
            if (k < 0)
                break;
            pr = cr;
            pc = cc;
            cr += kDirR[k];
            cc += kDirC[k];
        }
        const int startR = cr, startC = cc;
        const bool isJunction = junction.at<uchar>(startR, startC) != 0;
        const int nbr0 = activeNbr(startR, startC);
        if (isJunction && nbr0 == 0)
        {
            state.at<uchar>(startR, startC) = 0;
            cursor = base + 1;
            continue;
        }
        std::vector<cv::Point> path;
        path.emplace_back(startC, startR);
        if (!isJunction || nbr0 == 1)
            state.at<uchar>(startR, startC) = 0;
        int wr = startR, wc = startC;
        int prevR = startR, prevC = startC;
        bool consumedAny = false;
        bool firstStep = true;
        int walkGuard = 0;
        for (;;)
        {
            if (++walkGuard > (int)total + 16)
                break;
            const int k = (firstStep && isJunction && nbr0 > 1)
                              ? junctionDir(wr, wc, prevR, prevC)
                              : bestDir(wr, wc, prevR, prevC);
            firstStep = false;
            if (k < 0)
                break;
            const int nr = wr + kDirR[k], nc = wc + kDirC[k];
            path.emplace_back(nc, nr);
            prevR = wr;
            prevC = wc;
            wr = nr;
            wc = nc;
            if (junction.at<uchar>(wr, wc))
                break;
            state.at<uchar>(wr, wc) = 0;
            consumedAny = true;
        }
        const int pathLen = (int)path.size();
        if (closed && pathLen > 1)
            path.emplace_back(path.front().x, path.front().y);
        contours.push_back(std::move(path));
        if (isJunction)
        {
            bool any = false;
            for (int k = 0; k < 8 && !any; ++k)
                any = stateAt(startR + kDirR[k], startC + kDirC[k]) > 0;
            if (!consumedAny || !any)
                state.at<uchar>(startR, startC) = 0;
        }
        lastLen = pathLen;
        cursor = base + 1;
    }

    // junction 出现次数补齐到 8 邻域度数（HALCON 的 T 形 junction 是
    // 3 次行走 + 1 个单点；合并分支的走法少计的用单点轮廓补）。
    std::unordered_map<int, int> juncApp;
    for (const std::vector<cv::Point>& ch : contours)
        for (const cv::Point& p : ch)
            if (junction.at<uchar>(p.y, p.x))
                ++juncApp[p.y * cols + p.x];
    for (int r = 1; r < rows - 1; ++r)
        for (int c = 1; c < cols - 1; ++c)
        {
            if (!junction.at<uchar>(r, c))
                continue;
            int deg = 0;
            for (int k = 0; k < 8; ++k)
                if (thin.at<uchar>(r + kDirR[k], c + kDirC[k]))
                    ++deg;
            int& a = juncApp[r * cols + c];
            while (a < deg)
            {
                contours.push_back({cv::Point(c, r)});
                ++a;
            }
        }
}

} // namespace

std::vector<XldCont> genContoursSkeletonXld(const Region& skeleton,
                                            int length,
                                            const std::string& mode)
{
    if (length <= 0)
        throw std::invalid_argument(
            "gen_contours_skeleton_xld: Length must be > 0 (HALCON 1302)");
    if (mode != "filter")
        throw std::invalid_argument(
            "gen_contours_skeleton_xld: Mode must be \"filter\" (HALCON 1302)");

    std::vector<XldCont> out;
    const BBox b = skeleton.bbox();
    if (b.empty())
        return out;

    const int w = (int)b.width(), h = (int)b.height();
    Region shifted = skeleton.translated(-b.row1, -b.col1);
    // Junction 检测与走线只扫描 1..n-2；region 的 bbox 可能把骨架端/分叉
    // 放在边界上，因此显式补一圈背景（与 HALCON 带 domain 的图一致）。
    cv::Mat mask = cv::Mat::zeros(h + 2, w + 2, CV_8U);
    shifted.toMask(w, h, 1).copyTo(mask(cv::Rect(1, 1, w, h)));

    std::vector<std::vector<cv::Point>> chains;
    skeletonChains(mask, chains);

    for (const std::vector<cv::Point>& ch : chains)
    {
        if ((int)ch.size() < length)
            continue;
        XldCont c;
        c.reserve(ch.size());
        for (const cv::Point& p : ch)
            c.push_back((float)(p.x - 1 + b.col1), (float)(p.y - 1 + b.row1));
        out.push_back(std::move(c));
    }
    return out;
}

} // namespace hv
