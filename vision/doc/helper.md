#include <vector>
#include <cmath>
#include <cstdint>
#include <algorithm>
#include <limits>
#include <stdexcept>

// 假设已有：
//   struct Run { int row, cb, ce; };  // 行号、起始列、结束列（含）
//   struct BBox { int r1, c1, r2, c2; ... };
//   class Region { ... };             // 你给的接口

struct Circle {
    double cx, cy, r;
};

namespace {

// 圆盘某一行的列偏移范围：dx^2 + dy^2 <= r2
// 返回 [lo, hi]（含），若该行无覆盖返回 false
inline bool diskRowSpan(int dy, double r2, int& lo, int& hi) {
    double rem = r2 - double(dy) * double(dy);
    if (rem < 0.0) return false;
    int d = int(std::floor(std::sqrt(rem)));
    lo = -d;
    hi =  d;
    return true;
}

// 判断 Region 在行 row 上是否完整包含列区间 [cb, ce]（含）
// 利用游程已归一化、按 (row, cb) 排序的特性做二分。
// 返回 true 表示完全包含。
bool rowCovers(const std::vector<Run>& runs, int row, int cb, int ce) {
    // 找到该行第一个 cb >= 目标 cb 的位置，再回退一个检查是否覆盖
    // 游程按 (row, cb) 升序；先定位 row 的区间 [first, last)
    // 简化：用 lower_bound 按 (row, cb) 找。
    struct Key { int row, cb; };
    auto it = std::lower_bound(runs.begin(), runs.end(), Key{row, cb},
        [](const Run& a, const Key& k) {
            return a.row < k.row || (a.row == k.row && a.cb < k.cb);
        });
    // 回退：可能前一个游程覆盖 cb
    if (it != runs.begin()) {
        auto prev = std::prev(it);
        if (prev->row == row && prev->cb <= cb && prev->ce >= cb) {
            // 从 prev 开始向后合并覆盖
            int cur = cb;
            auto jt = prev;
            while (jt != runs.end() && jt->row == row && jt->cb <= cur + 1) {
                if (jt->ce >= ce) return true;
                cur = std::max(cur, jt->ce);
                if (cur >= ce) return true;
                ++jt;
            }
            return false;
        }
    }
    // 从 it 开始（it 的 cb >= 目标 cb，通常意味着不覆盖起点）
    if (it == runs.end() || it->row != row) return false;
    if (it->cb > cb) return false;
    int cur = cb;
    auto jt = it;
    while (jt != runs.end() && jt->row == row && jt->cb <= cur + 1) {
        if (jt->ce >= ce) return true;
        cur = std::max(cur, jt->ce);
        if (cur >= ce) return true;
        ++jt;
    }
    return false;
}

// 判断以整数像素 (px, py) 为圆心、半径 r = k/2 的圆盘是否完全在 Region 内
bool diskFits(const Region& reg, const std::vector<Run>& runs,
              int px, int py, int k) {
    double r  = k * 0.5;
    double r2 = r * r;
    // 圆盘覆盖 dy ∈ [-floor(r), floor(r)]
    int dmax = int(std::floor(r));
    for (int dy = -dmax; dy <= dmax; ++dy) {
        int lo, hi;
        if (!diskRowSpan(dy, r2, lo, hi)) continue; // 该行无覆盖
        int row = py + dy;
        int cb  = px + lo;
        int ce  = px + hi;
        if (!rowCovers(runs, row, cb, ce)) return false;
    }
    return true;
}

} // namespace

Circle innerCircle(const Region& reg) {
    if (reg.empty()) return {0.0, 0.0, 0.0};

    BBox bb = reg.bbox();
    int64_t w = bb.width();
    int64_t h = bb.height();
    if (w <= 0 || h <= 0) return {0.0, 0.0, 0.0};

    // 退化：单点 / 单行 / 单列 → 半径 0.5（对齐原算法退化分支）
    // 原算法在首尾重合、最小弦为 1 时返回 0.5。这里用 bbox 尺寸保守判断。
    if (w == 1 && h == 1) {
        return {double(bb.c1), double(bb.r1), 0.5};
    }

    const std::vector<Run>& runs = reg.runs(); // 保证已归一化

    // 初始圆心：取第一个游程的第一个像素（对齐原算法取首顶点）
    int cx0 = runs.front().cb;
    int cy0 = runs.front().row;

    // 半径上界：不超过 bbox 短边的一半（保守），原算法用弦长上界
    int64_t halfShort = std::min(w, h) / 2;
    int kHi = int(std::max<int64_t>(1, halfShort)); // k=2*半径，k 上界
    // 原算法 k 对应 v15，半径 = k/2；这里 k 直接是“半半径”的 2 倍
    // 为对齐：k 为整数，半径 = k * 0.5，k 最大约 2*short/2 = short
    // 修正：半径 r <= short/2  =>  k = 2r <= short
    kHi = int(std::max<int64_t>(1, std::min(w, h))); // 上界

    // 先检查 k=1（半径 0.5）是否可行；不可行则退化为 0.5 默认
    // （原算法退化分支返回 0.5，这里保持一致）
    int kBest = 1;
    int bestX = cx0, bestY = cy0;

    // 二分搜索最大可行 k
    int lo = 1, hi = kHi;
    // 先探测 lo 是否可行；不可行直接返回 0.5 默认圆心
    if (!diskFits(reg, runs, cx0, cy0, 1)) {
        return {double(cx0), double(cy0), 0.5};
    }
    // 二分：找最大可行 k
    // 注意可行性对 k 单调（k 越大越难满足），可二分。
    int lastGoodK = 1;
    int lastGoodX = cx0, lastGoodY = cy0;

    // 在 bbox 内搜索候选圆心（网格扫描 + 二分 k）
    // 候选点：bbox 内每个像素都试代价高；这里用“先粗后细”：
    // 对每个候选圆心，二分 k。候选圆心取游程起点 + bbox 中心附近。
    // 为控制复杂度，候选点集合 = 每个游程的前几个像素 + bbox 中心。
    std::vector<std::pair<int,int>> cand;
    cand.reserve(runs.size() * 2 + 5);
    for (size_t i = 0; i < runs.size(); ++i) {
        const Run& r = runs[i];
        cand.emplace_back(r.cb, r.row);
        cand.emplace_back((r.cb + r.ce) / 2, r.row);
        if (cand.size() > 4096) break; // 防御性上限
    }
    cand.emplace_back((bb.c1 + bb.c2) / 2, (bb.r1 + bb.r2) / 2);

    for (auto [px, py] : cand) {
        // 该候选点的可行 k 上界：受 bbox 距离限制（粗估）
        int maxK = kHi;
        // 二分 k
        int l = 1, h2 = maxK;
        int goodK = 0, goodX = px, goodY = py;
        while (l <= h2) {
            int mid = l + (h2 - l) / 2;
            if (diskFits(reg, runs, px, py, mid)) {
                goodK = mid; goodX = px; goodY = py;
                l = mid + 1;
            } else {
                h2 = mid - 1;
            }
        }
        if (goodK > lastGoodK) {
            lastGoodK = goodK;
            lastGoodX = goodX;
            lastGoodY = goodY;
        }
    }

    double r = lastGoodK * 0.5;
    double cx = double(lastGoodX);
    double cy = double(lastGoodY);
    // 半像素对齐：k 为偶数时圆心 +0.5（对齐原算法）
    if ((lastGoodK % 2) == 0) {
        cx += 0.5;
        cy += 0.5;
    }
    return {cx, cy, r};
}