#include "facet_chain.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace hv {

std::vector<std::vector<std::pair<double, double>>>
sliceFacetChainsByRecords(
    const std::vector<std::vector<std::pair<double, double>>>& raw,
    const std::vector<FacetChainRecord>& records)
{
    // 每个 mainChain 的切分点（index 升序、去重）。
    std::vector<std::vector<int>> cuts(raw.size());
    const bool cutFlag1 =
        std::getenv("HV_FACET_FLAGSLICE") != nullptr;
    for (const FacetChainRecord& r : records)
    {
        if (cutFlag1 && r.flag != 1)
            continue;
        if (r.mainChain < 0 || (size_t)r.mainChain >= raw.size())
            continue;
        cuts[(size_t)r.mainChain].push_back(r.index);
    }
    if (std::getenv("HV_FACET_CUTSTATS"))
    {
        size_t rawCuts = 0, distinct = 0, bounded = 0;
        for (size_t ci = 0; ci < cuts.size(); ++ci)
        {
            rawCuts += cuts[ci].size();
            // 边界检查：只统计 0<idx<len-1
            std::vector<int> ok;
            for (int k : cuts[ci])
                if (k > 0 && k < (int)raw[ci].size() - 1)
                    ok.push_back(k);
            std::sort(ok.begin(), ok.end());
            ok.erase(std::unique(ok.begin(), ok.end()), ok.end());
            bounded += ok.size();
            distinct += cuts[ci].size();
        }
        std::fprintf(stderr,
                     "[facet.cuts] records=%zu rawCutEntries=%zu "
                     "distinctBeforeBound=%zu bounded=%zu\n",
                     records.size(), rawCuts, distinct, bounded);
    }
    for (auto& v : cuts)
    {
        std::sort(v.begin(), v.end());
        v.erase(std::unique(v.begin(), v.end()), v.end());
    }

    // 按 raw 链下标并行切分，再按原顺序拼接（输出顺序与串行版一致）。
    std::vector<std::vector<std::vector<std::pair<double, double>>>> segs(
        raw.size());
#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
    for (long long ci = 0; ci < (long long)raw.size(); ++ci)
    {
        const size_t i = (size_t)ci;
        const auto& chain = raw[i];
        if (chain.empty())
            continue;
        auto& mine = segs[i];
        const int n = (int)chain.size();
        if (cuts[i].empty())
        {
            mine.push_back(chain);
            continue;
        }
        int start = 0;
        for (int k : cuts[i])
        {
            if (k < start)
                continue;
            if (k > n - 1)
                k = n - 1;
            mine.emplace_back(chain.begin() + start, chain.begin() + k + 1);
            start = k;
        }
        if (start < n - 1)
            mine.emplace_back(chain.begin() + start, chain.end());
    }
    size_t total = 0;
    for (const auto& s : segs)
        total += s.size();
    std::vector<std::vector<std::pair<double, double>>> out;
    out.reserve(total);
    for (auto& s : segs)
        for (auto& seg : s)
            out.push_back(std::move(seg));
    return out;
}

// 合并模式（uint2 amp 路径：shen/deriche1/lanser1）：
//   BLOB shen 的原始链 = 21 点主链 + 4 条 2 点角链；HALCON 输出 21 点
//   （短链丢弃）。密集图（512² blister）上我们的原始链总计 57720 点，
//   与 HALCON 输出的 57240 点几乎一致——旧实现“丢弃 attach 链”只剩
//   30817 点，是点数缺口的直接原因。
//   采用「丢弃 < minAttachLen 的短链、其余原始链原样输出」：
//   BLOB 仍为 21 点（4 条 2 点短链被丢），密集图点数约 53406、链数约
//   5135（HALCON 8986，剩余差距来自行走器的原始链生成，见 todo §G.30）。
//   `records` 保留给切片模式（float amp）使用，本函数不再拼接。
std::vector<std::vector<std::pair<double, double>>>
mergeFacetChainsByRecords(
    const std::vector<std::vector<std::pair<double, double>>>& raw,
    const std::vector<FacetChainRecord>& records, size_t minAttachLen)
{
    (void)records;
    std::vector<std::vector<std::pair<double, double>>> out;
    out.reserve(raw.size());
    for (const std::vector<std::pair<double, double>>& chain : raw)
    {
        if (chain.size() < minAttachLen)
            continue;
        out.push_back(chain);
    }
    return out;
}

// ===========================================================================
// facet 链化行走（见 facet_chain.h 的证据与语义说明）
// ===========================================================================
namespace {

constexpr float kPiF = 3.14159274f;
constexpr float kTwoPiF = 6.28318548f;
constexpr float kFourOverPiF = 1.27323949f;
constexpr float kHalfPiF = 1.57079637f;
constexpr float kSixthPiF = 0.52359879f;

// T8：8 个方向码 × 3 个候选偏移 (drow, dcol)。
constexpr int kSteps[8][3][2] = {
    {{1, 0}, {1, -1}, {1, 1}},    {{1, 1}, {1, 0}, {0, 1}},
    {{0, 1}, {1, 1}, {-1, 1}},    {{-1, 1}, {0, 1}, {-1, 0}},
    {{-1, 0}, {-1, 1}, {-1, -1}}, {{-1, -1}, {-1, 0}, {0, -1}},
    {{0, -1}, {-1, -1}, {1, -1}}, {{1, -1}, {0, -1}, {1, 0}}};
// T4：8 个方向码 × 2 个标记邻域偏移。
constexpr int kOwner[8][2][2] = {
    {{0, 1}, {0, -1}},   {{-1, 1}, {1, -1}}, {{-1, 0}, {1, 0}},
    {{-1, -1}, {1, 1}},  {{0, -1}, {0, 1}},  {{1, -1}, {-1, 1}},
    {{1, 0}, {-1, 0}},   {{1, 1}, {-1, -1}}};

// mod-π 折角差 |Δθ|，与 HALCON 的 float32 折叠加法一致。
inline float foldAngle(float a)
{
    a = std::fabs(a);
    if (a > kPiF)
        a -= kPiF;
    const float d = kPiF - a;
    return a < d ? a : d;
}

struct WalkState
{
    int width = 0;
    int height = 0;
    float low = 0.0f;
    const FacetChainPlanes* p = nullptr;
    std::vector<float> theta;       // [0, π)
    std::vector<int> owner;         // 0 = free，否则 chainId+1
    bool skipArm2OnHit = false;     // HV_FACET_ARM2=1: arm1 命中 owner 后不走 arm2
    std::vector<std::vector<int>> chains;
    std::vector<FacetChainRecord> records;

    bool inside(int r, int c) const
    {
        return r >= 0 && r < height && c >= 0 && c < width;
    }
    int idx(int r, int c) const { return r * width + c; }
    bool isOn(int r, int c) const
    {
        return inside(r, c) && p->valid[idx(r, c)];
    }
    float ampAt(int i) const { return p->amp[i]; }
    float rowAt(int i) const { return p->row[i]; }
    float colAt(int i) const { return p->col[i]; }
    float thetaAt(int i) const { return theta[(size_t)i]; }

    int baseCode(int i) const
    {
        float t = thetaAt(i);
        int q = (int)std::floorf(kFourOverPiF * t + 0.5f);
        if (q < 0)
            q = 0;
        if (q > 7)
            q = 7;
        return q;
    }

    static int remap(int c, int prev)
    {
        if (c == 0 && prev >= 3 && prev <= 5)
            return 4;
        if (c == 1 && prev >= 4 && prev <= 6)
            return 5;
        if (c == 2 && prev >= 4 && prev <= 7)
            return 6;
        if (c == 3 && (prev == 0 || prev >= 6))
            return 7;
        if (c == 4 && (prev <= 1 || prev == 7))
            return 0;
        return c;
    }

    float dist(int a, int b) const
    {
        const float dr = rowAt(a) - rowAt(b);
        const float dc = colAt(a) - colAt(b);
        return std::sqrtf(dr * dr + dc * dc);
    }

    // 以 p 为中心、方向码 code 的 T4 邻域标记。
    void markNeighbours(int cid, int pIdx, int code)
    {
        const int r = pIdx / width, c = pIdx % width;
        for (int k = 0; k < 2; ++k)
        {
            const int rr = r + kOwner[code][k][0];
            const int cc = c + kOwner[code][k][1];
            if (!isOn(rr, cc))
                continue;
            const int m = idx(rr, cc);
            if (!(ampAt(m) > low))
                continue;
            if (foldAngle(thetaAt(m) - thetaAt(pIdx)) >= kSixthPiF)
                continue;
            owner[(size_t)m] = cid + 1;
        }
    }

    // 一臂行走。返回臂内像素序列（含种子）。
    // closedAtSeed：本臂回到种子（闭环）。HALCON 在 end=1 闭环时终止，
    // 不再走另一臂（0xECAF6D 的 r14d=2 分支）。
    // chains/records 用调用方的**分量局部**容器（链 id 为分量内下标），
    // 以便按 8 连通分量并行；合并时再统一加前缀偏移。
    std::vector<int> walk(int cid, int seed, int initPrev, bool& closedAtSeed,
                          std::vector<std::vector<int>>& chains,
                          std::vector<FacetChainRecord>& records,
                          bool* endedByOwner = nullptr, int ctxFirst = -1)
    {
        closedAtSeed = false;
        if (endedByOwner)
            *endedByOwner = false;
        std::vector<int> arm;
        arm.push_back(seed);
        int pIdx = seed;
        int prev = initPrev;
        for (;;)
        {
            const int code = remap(baseCode(pIdx), prev);
            const int r = pIdx / width, c = pIdx % width;
            int best = -1;
            float bestScore = 0.0f;
            for (int k = 0; k < 3; ++k)
            {
                const int rr = r + kSteps[code][k][0];
                const int cc = c + kSteps[code][k][1];
                if (!isOn(rr, cc))
                    continue;
                const int m = idx(rr, cc);
                if (!(ampAt(m) > low))
                    continue;
                const float score =
                    dist(pIdx, m) + foldAngle(thetaAt(m) - thetaAt(pIdx));
                if (best < 0 || score < bestScore)
                {
                    best = m;
                    bestScore = score;
                }
            }
            if (best < 0)
            {
                // 开链端点：HALCON 在退出前仍以当前码做一次 T4 标记
                // （否则端点另一侧的相邻像素会成为新的种子，产生多余
                // 的 2 点链；STEP 上 (11,5)→(11,6) 即此情形）。
                markNeighbours(cid, pIdx, code);
                break;
            }
            const int q = best;
            // HALCON 先以 T4[code] 标记 p 的邻域，再 append q、检查 owner
            // （0xEC89C0 在 0xEC8CD0 之前）。闭环前的最后一步也要标记
            // （deriche2 BLOB：p=(8,6) code2 标记 (7,6)，缺此步会多出种子）。
            markNeighbours(cid, pIdx, code);
            arm.push_back(q);
            if (owner[(size_t)q] != 0)
            {
                const int o = owner[(size_t)q] - 1;
                // arm2 首步：HALCON 缓存 v130-3 指向 arm1 的第一步点
                // （反转后的 v130-3）——若重复同样 --v130。
                if (o == cid && ctxFirst >= 0 && arm.size() == 2 &&
                    rowAt(ctxFirst) == rowAt(q) &&
                    colAt(ctxFirst) == colAt(q))
                {
                    arm.pop_back();
                    break;
                }
                // 自连接且本点 == 两步前的点（decompiled 32608-32614）：
                // HALCON 会 --v130 弹掉刚 append 的重复点并结束该臂。
                if (o == cid && arm.size() >= 3 &&
                    rowAt(arm[arm.size() - 3]) == rowAt(q) &&
                    colAt(arm[arm.size() - 3]) == colAt(q))
                {
                    arm.pop_back();
                    break;
                }
                if (o == cid && rowAt(q) == rowAt(seed) &&
                    colAt(q) == colAt(seed))
                    closedAtSeed = true;
                if (o != cid)
                {
                    const std::vector<int>& oc = chains[(size_t)o];
                    int k = -1;
                    for (size_t i = 0; i < oc.size(); ++i)
                        if (rowAt(oc[i]) == rowAt(q))
                        {
                            k = (int)i;
                            break;
                        }
                    bool copied = false;
                    if (k < 0)
                    {
                        copied = true;
                        k = 0;
                        float bd = 0.0f;
                        for (size_t i = 0; i < oc.size(); ++i)
                        {
                            const float d = dist(q, oc[i]);
                            if (i == 0 || d < bd)
                            {
                                bd = d;
                                k = (int)i;
                            }
                        }
                        arm.push_back(oc[(size_t)k]);
                    }
                    // 记录：0 < k < 对方长度-1（0xEC98C0 的 rbp<=0 /
                    // rbp>=len-1 跳过规则）。
                    if (k > 0 && k < (int)oc.size() - 1)
                    {
                        FacetChainRecord rec;
                        rec.mainChain = o;
                        rec.attachChain = cid;
                        rec.index = k;
                        rec.row = rowAt(q);
                        rec.col = colAt(q);
                        // 试验：HALCON 的 flag 可能区分「row 匹配」(1) 与
                        // 「复制最近点」(0)；切分只用 flag==1。
                        rec.flag = copied ? 0 : 1;
                        records.push_back(rec);
                    }
                    if (endedByOwner)
                        *endedByOwner = true;
                    break;
                }
                // 自连接（0xECAE51）：结束该臂；若回到种子则闭环。
                break;
            }
            owner[(size_t)q] = cid + 1;
            prev = code;
            pIdx = q;
        }
        return arm;
    }
};

// HQSort（0x7F8610，与 lines_gauss 的 0x7F8660 同一显式栈快排）：
// 按 amp 降序；相等元素的次序由算法本身决定（复刻 HALCON）。
struct SeedRec
{
    int r;
    int c;
    float amp;
};

void hqSortSeeds(std::vector<SeedRec>& seeds)
{
    std::vector<std::pair<int, int>> stk;
    if (!seeds.empty())
        stk.emplace_back(0, (int)seeds.size() - 1);
    while (!stk.empty())
    {
        int lo = stk.back().first, hi = stk.back().second;
        stk.pop_back();
        if (hi - lo + 1 <= 5)
        {
            for (int k = lo + 1; k <= hi; ++k)
            {
                SeedRec v = seeds[(size_t)k];
                int m = k - 1;
                while (m >= lo && v.amp > seeds[(size_t)m].amp)
                {
                    seeds[(size_t)(m + 1)] = seeds[(size_t)m];
                    --m;
                }
                seeds[(size_t)(m + 1)] = v;
            }
            continue;
        }
        const int n = hi - lo + 1;
        const int mid = lo + (n - 1) / 2;
        if (seeds[(size_t)mid].amp > seeds[(size_t)lo].amp)
            std::swap(seeds[(size_t)lo], seeds[(size_t)mid]);
        if (seeds[(size_t)hi].amp > seeds[(size_t)mid].amp)
            std::swap(seeds[(size_t)hi], seeds[(size_t)mid]);
        // 标量 HQSort（0x7F96E0，本机 CPU 掩码走此分支）的 median-of-3
        // 是三次比较交换（与 0x7F8660 的两次不同）；缺第三次会在相等
        // 幅值的并列组上产生不同排列（deriche2 BLOB 的 24 条记录实测）。
        if (seeds[(size_t)mid].amp > seeds[(size_t)lo].amp)
            std::swap(seeds[(size_t)lo], seeds[(size_t)mid]);
        const float pivot = seeds[(size_t)mid].amp;
        int i = lo + 1, j = hi - 1;
        for (;;)
        {
            while (seeds[(size_t)i].amp > pivot)
                ++i;
            while (pivot > seeds[(size_t)j].amp)
                --j;
            if (i > j)
                break;
            std::swap(seeds[(size_t)i], seeds[(size_t)j]);
            ++i;
            --j;
        }
        const int ls = j - lo, rs = hi - i;
        if (ls > rs)
        {
            stk.emplace_back(lo, j);
            stk.emplace_back(i, hi);
        }
        else
        {
            stk.emplace_back(i, hi);
            stk.emplace_back(lo, j);
        }
    }
}

} // namespace

FacetChainResult buildFacetChains(int width, int height, float low,
                                  float high, const FacetChainPlanes& planes)
{
    FacetChainResult result;
    if (width <= 0 || height <= 0 || planes.amp == nullptr ||
        planes.dirU == nullptr || planes.dirV == nullptr ||
        planes.row == nullptr || planes.col == nullptr ||
        planes.valid == nullptr)
        return result;

    auto fNow = [] { return std::chrono::steady_clock::now(); };
    const auto fStart = fNow();
    WalkState st;
    st.skipArm2OnHit = std::getenv("HV_FACET_ARM2") != nullptr;
    st.width = width;
    st.height = height;
    st.low = low;
    st.p = &planes;
    const size_t np = (size_t)width * height;
    st.theta.assign(np, 0.0f);
    st.owner.assign(np, 0);

#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
    for (long long i = 0; i < (long long)np; ++i)
    {
        if (!planes.valid[i])
            continue;
        float a = std::atan2f(planes.dirU[i], -planes.dirV[i]);
        if (a < 0.0f)
            a += kTwoPiF;
        if (a >= kPiF)
            a -= kPiF;
        st.theta[i] = a;
    }

    // 记录/种子：HALCON 按 facet 有效像素的 **8 连通分量**分别调用链
    // 构建器（sub_180EA9FC0 对每个分量调用一次 7660）。每个分量的记录
    // = 该分量内 amp >= high 的像素（行优先序），HQSort 按 amp 降序后
    // 依序取未占用像素作种子；分量之间互不影响（owner 区域不相交）。
    //
    // 证据（2026-12-01，probe_sort_step / probe_sort_case0）：
    //   · STEP（12×12 竖直边）：记录 24 = 12 行 × 2 列（含首末行 0/11，
    //     无“内缩 2 像素”）；
    //   · 16×16 噪声阶跃（case0）：7660 的第一分量（竖直边带）记录 32
    //     = 16 行 × 2 列；水平弱边在**另外的分量**里各自成为一条链；
    //   · BLOB：主分量 48 像素中 amp>=40 的 40 个记录，与 golden 的
    //     40 条排序记录一致（其余 2/3/1/1 像素的碎分量 amp<=1，无种子）。
    // 旧实现的 [2,h-3] 内缩会把 case0 右半水平段的种子 (10,14) 排除，
    // 导致缺少整条链。
    // 先按行优先收集 8 连通分量（顺序即 HALCON 的分量处理顺序），
    // 再对分量并行行走：分量之间 owner 像素不相交、链/记录互不引用。
    // 分量像素放在一段连续缓冲里（begin/end 为下标区间），避免
    // 密集图上数万个小 vector 的分配/搬移。
    struct CompSpan
    {
        size_t begin, end;
    };
    std::vector<int> compPixels;
    std::vector<CompSpan> comps;
    {
        std::vector<char> compSeen(np, 0);
        std::vector<int> stk;
        for (int sr = 0; sr < height; ++sr)
            for (int sc = 0; sc < width; ++sc)
            {
                const int si = sr * width + sc;
                if (!planes.valid[(size_t)si] || compSeen[(size_t)si])
                    continue;
                const size_t begin = compPixels.size();
                stk.assign(1, si);
                compSeen[(size_t)si] = 1;
                while (!stk.empty())
                {
                    const int p = stk.back();
                    stk.pop_back();
                    compPixels.push_back(p);
                    const int r = p / width, c = p % width;
                    for (int dr = -1; dr <= 1; ++dr)
                        for (int dc = -1; dc <= 1; ++dc)
                        {
                            const int rr = r + dr, cc = c + dc;
                            if (rr < 0 || cc < 0 || rr >= height ||
                                cc >= width)
                                continue;
                            const int q = rr * width + cc;
                            if (planes.valid[(size_t)q] &&
                                !compSeen[(size_t)q])
                            {
                                compSeen[(size_t)q] = 1;
                                stk.push_back(q);
                            }
                        }
                }
                // 记录按行优先（先排序分量像素下标）。
                std::sort(compPixels.begin() + (ptrdiff_t)begin,
                          compPixels.end());
                comps.push_back({begin, compPixels.size()});
            }
    }

    // 调试开关只读一次：每分量调用 getenv 在密集图上可达数十万次。
    const bool traceSeeds = std::getenv("HV_FACET_TRACE") != nullptr;
    const bool fprof = std::getenv("HV_FACET_PROF") != nullptr;
    const auto fT0 = fNow();
    std::vector<std::vector<std::vector<int>>> compChains(comps.size());
    std::vector<std::vector<FacetChainRecord>> compRecs(comps.size());
    std::vector<std::vector<int>> compSeeds(comps.size());
    std::vector<int> chainSeeds; // cid -> seed pixel index（诊断）
    const bool globalSeed = std::getenv("HV_FACET_GLOBALSEED") != nullptr;
    if (globalSeed)
    {
        // 试验：HALCON 的链构建器只调用一次（不论多少 8 连通分量），
        // 因此 seed 可能是**全局** HQSort 顺序而不是按分量分别排序。
        std::vector<SeedRec> seeds;
        seeds.reserve((size_t)np / 4);
        for (int p = 0; p < np; ++p)
            if (planes.valid[(size_t)p] && planes.amp[(size_t)p] >= high)
                seeds.push_back({p / width, p % width, planes.amp[(size_t)p]});
        hqSortSeeds(seeds);
        std::vector<std::vector<int>> chains;
        std::vector<FacetChainRecord> records;
        for (const SeedRec& sd : seeds)
        {
            const int seed = sd.r * width + sd.c;
            if (st.owner[(size_t)seed] != 0)
                continue;
            const int cid = (int)chains.size();
            chainSeeds.push_back(seed);
            chains.emplace_back();
            st.owner[(size_t)seed] = cid + 1;
            const int b = st.baseCode(seed);
            st.markNeighbours(cid, seed, b);
            bool closed1 = false;
            bool hit1 = false;
            std::vector<int> a1 = st.walk(cid, seed, b, closed1, chains,
                                          records, &hit1);
            chains[(size_t)cid].assign(a1.rbegin(), a1.rend());
            if (!closed1 && !(st.skipArm2OnHit && hit1))
            {
                bool closed2 = false;
                const int ctxFirst = a1.size() >= 2 ? a1[1] : -1;
                std::vector<int> a2 = st.walk(cid, seed, (b + 4) % 8,
                                             closed2, chains, records,
                                             nullptr, ctxFirst);
                for (size_t i = 1; i < a2.size(); ++i)
                    chains[(size_t)cid].push_back(a2[i]);
            }
        }
        st.chains = std::move(chains);
        st.records = std::move(records);
    }
    else
    {
#ifdef _OPENMP
#pragma omp parallel for schedule(dynamic, 4)
#endif
    for (int ci = 0; ci < (int)comps.size(); ++ci)
    {
        const CompSpan& span = comps[(size_t)ci];
        std::vector<std::vector<int>>& chains = compChains[(size_t)ci];
        std::vector<FacetChainRecord>& records = compRecs[(size_t)ci];
        std::vector<SeedRec> seeds;
        for (size_t k = span.begin; k < span.end; ++k)
        {
            const int p = compPixels[k];
            if (!(planes.amp[p] >= high))
                continue;
            seeds.push_back({p / width, p % width, planes.amp[p]});
        }
        hqSortSeeds(seeds);

        if (traceSeeds && ci == 0)
        {
            std::fprintf(stderr, "[facet.seeds] comp=%zu n=%zu\n",
                         span.end - span.begin, seeds.size());
            for (const SeedRec& sd : seeds)
                std::fprintf(stderr, "  seed r=%d c=%d amp=%.4f\n", sd.r, sd.c,
                             (double)sd.amp);
        }

        std::vector<int>& localSeeds = compSeeds[(size_t)ci];
        for (const SeedRec& sd : seeds)
        {
            const int seed = sd.r * width + sd.c;
            if (st.owner[(size_t)seed] != 0)
                continue;
            const int cid = (int)chains.size();
            localSeeds.push_back(seed);
            chains.emplace_back();
            st.owner[(size_t)seed] = cid + 1;
            const int b = st.baseCode(seed);
            st.markNeighbours(cid, seed, b);

            // 臂 1，然后反转点列作为链的起始段；臂 2 继续追加。
            // 臂 1 闭环（回到种子）时 HALCON 终止整条链，不再走臂 2。
            bool closed1 = false;
            bool hit1 = false;
            std::vector<int> a1 = st.walk(cid, seed, b, closed1, chains,
                                          records, &hit1);
            chains[(size_t)cid].assign(a1.rbegin(), a1.rend());
            if (!closed1 && !(st.skipArm2OnHit && hit1))
            {
                bool closed2 = false;
                std::vector<int> a2 =
                    st.walk(cid, seed, (b + 4) % 8, closed2, chains, records);
                for (size_t i = 1; i < a2.size(); ++i)
                    chains[(size_t)cid].push_back(a2[i]);
            }
        }
    }

    // 按分量顺序合并：链 id 加前缀偏移，记录顺序与串行版一致。
    size_t chainBase = 0;
    for (size_t ci = 0; ci < comps.size(); ++ci)
    {
        const size_t nChains = compChains[ci].size();
        for (std::vector<int>& ch : compChains[ci])
            st.chains.push_back(std::move(ch));
        for (int sd2 : compSeeds[ci])
            chainSeeds.push_back(sd2);
        for (FacetChainRecord r : compRecs[ci])
        {
            r.mainChain += (int)chainBase;
            r.attachChain += (int)chainBase;
            st.records.push_back(r);
        }
        chainBase += nChains;
    }
    } // else (globalSeed)
    const auto fT1 = fNow();

    // 原始链 + 切分（坐标为 (col, row)）。按链并行转换，顺序不变。
    std::vector<std::vector<std::pair<double, double>>> raw(st.chains.size());
#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
    for (long long ci = 0; ci < (long long)st.chains.size(); ++ci)
    {
        const std::vector<int>& ch = st.chains[(size_t)ci];
        std::vector<std::pair<double, double>>& pts = raw[(size_t)ci];
        pts.reserve(ch.size());
        for (int i : ch)
            pts.emplace_back((double)planes.col[i], (double)planes.row[i]);
    }
    const auto fT2 = fNow();
    if (std::getenv("HV_FACET_DUMP_SEEDS"))
    {
        FILE* fs = std::fopen("build/facet_seeds.txt", "w");
        if (fs)
        {
            for (size_t ci = 0; ci < raw.size(); ++ci)
            {
                const int seed = (ci < chainSeeds.size())
                                     ? chainSeeds[ci]
                                     : -1;
                const float th = seed >= 0 ? st.theta[(size_t)seed] : 0.0f;
                const double q = 4.0 / 3.14159265358979323846 *
                                  (double)th + 0.5;
                const double bdist = std::fabs(q - std::floor(q + 0.5));
                // 链末点/次末点的 amp 双线性插值。
                auto ampBilin = [&](const std::pair<double, double>& p3) {
                    const double pr = p3.second, pc = p3.first;
                    const int r0 = (int)std::floor(pr), c0 = (int)std::floor(pc);
                    const double fr = pr - r0, fc = pc - c0;
                    auto at = [&](int rr, int cc) -> double {
                        rr = std::max(0, std::min(height - 1, rr));
                        cc = std::max(0, std::min(width - 1, cc));
                        return (double)planes.amp[(size_t)rr * width + cc];
                    };
                    return (1 - fr) * ((1 - fc) * at(r0, c0) +
                                       fc * at(r0, c0 + 1)) +
                           fr * ((1 - fc) * at(r0 + 1, c0) +
                                 fc * at(r0 + 1, c0 + 1));
                };
                double ampLast = -1.0, ampPrev = -1.0;
                if (!raw[ci].empty())
                    ampLast = ampBilin(raw[ci].back());
                if (raw[ci].size() >= 2)
                    ampPrev = ampBilin(raw[ci][raw[ci].size() - 2]);
                // v102 候选代理：链末点处 (Ir,Ic) 双线性插值的模长。
                auto iricBilin = [&](const std::pair<double, double>& p3) {
                    if (!planes.ir || !planes.ic)
                        return -1.0;
                    const double pr = p3.second, pc = p3.first;
                    const int r0 = (int)std::floor(pr), c0 = (int)std::floor(pc);
                    const double fr = pr - r0, fc = pc - c0;
                    auto sample = [&](const float* pl, int rr, int cc) -> double {
                        rr = std::max(0, std::min(height - 1, rr));
                        cc = std::max(0, std::min(width - 1, cc));
                        return (double)pl[(size_t)rr * width + cc];
                    };
                    const double irV =
                        (1 - fr) * ((1 - fc) * sample(planes.ir, r0, c0) +
                                    fc * sample(planes.ir, r0, c0 + 1)) +
                        fr * ((1 - fc) * sample(planes.ir, r0 + 1, c0) +
                              fc * sample(planes.ir, r0 + 1, c0 + 1));
                    const double icV =
                        (1 - fr) * ((1 - fc) * sample(planes.ic, r0, c0) +
                                    fc * sample(planes.ic, r0, c0 + 1)) +
                        fr * ((1 - fc) * sample(planes.ic, r0 + 1, c0) +
                              fc * sample(planes.ic, r0 + 1, c0 + 1));
                    return std::sqrt(irV * irV + icV * icV);
                };
                double v102Last = -1.0, v102Prev = -1.0, v102Seed = -1.0;
                if (!raw[ci].empty())
                    v102Last = iricBilin(raw[ci].back());
                if (raw[ci].size() >= 2)
                    v102Prev = iricBilin(raw[ci][raw[ci].size() - 2]);
                if (seed >= 0 && planes.ir && planes.ic)
                {
                    const double pr = (double)planes.row[(size_t)seed];
                    const double pc = (double)planes.col[(size_t)seed];
                    const int r0 = (int)std::floor(pr), c0 = (int)std::floor(pc);
                    const double fr = pr - r0, fc = pc - c0;
                    auto smp = [&](const float* pl, int rr, int cc) -> double {
                        rr = std::max(0, std::min(height - 1, rr));
                        cc = std::max(0, std::min(width - 1, cc));
                        return (double)pl[(size_t)rr * width + cc];
                    };
                    const double irV =
                        (1 - fr) * ((1 - fc) * smp(planes.ir, r0, c0) +
                                    fc * smp(planes.ir, r0, c0 + 1)) +
                        fr * ((1 - fc) * smp(planes.ir, r0 + 1, c0) +
                              fc * smp(planes.ir, r0 + 1, c0 + 1));
                    const double icV =
                        (1 - fr) * ((1 - fc) * smp(planes.ic, r0, c0) +
                                    fc * smp(planes.ic, r0, c0 + 1)) +
                        fr * ((1 - fc) * smp(planes.ic, r0 + 1, c0) +
                              fc * smp(planes.ic, r0 + 1, c0 + 1));
                    v102Seed = std::sqrt(irV * irV + icV * icV);
                }
                std::fprintf(
                    fs,
                    "%zu %d %d %zu %.9g %.9g %.6f %.6f %.6f %.6f %.6f "
                    "%.6f %.6f",
                    ci, seed >= 0 ? seed / width : -1,
                    seed >= 0 ? seed % width : -1, raw[ci].size(),
                    (double)th, bdist, ampLast, ampPrev, v102Last, v102Prev,
                    v102Seed,
                    seed >= 0 ? (double)planes.row[(size_t)seed] : -1.0,
                    seed >= 0 ? (double)planes.col[(size_t)seed] : -1.0);
                for (const FacetChainRecord& r : st.records)
                    if (r.attachChain == (int)ci)
                        std::fprintf(fs, " %d@%d", r.mainChain, r.index);
                std::fprintf(fs, "\n");
            }
            std::fclose(fs);
        }
    }
    result.records = st.records;
    result.raw = std::move(raw);
    if (const char* sc = std::getenv("HV_FACET_SHORTCUT"))
    {
        const int K = std::atoi(sc);
        size_t dropped = 0;
        for (FacetChainRecord& r : result.records)
        {
            const bool shortMain =
                r.mainChain >= 0 &&
                (size_t)r.mainChain < st.chains.size() &&
                (int)st.chains[(size_t)r.mainChain].size() <= K;
            const bool shortAtt =
                r.attachChain >= 0 &&
                (size_t)r.attachChain < st.chains.size() &&
                (int)st.chains[(size_t)r.attachChain].size() <= K;
            int smode = 2;
            if (const char* mm2 = std::getenv("HV_FACET_SHORTCUT_MODE"))
                smode = std::atoi(mm2);
            const bool bad = (smode == 1) ? shortAtt
                                          : (shortMain || shortAtt);
            if (bad)
            {
                r.flag = 0;
                ++dropped;
            }
        }
        std::fprintf(stderr, "[facet.shortcut] K=%d dropped=%zu/%zu\n", K,
                     dropped, result.records.size());
    }
    if (std::getenv("HV_FACET_LIVESLICE"))
    {
        // 试验：HALCON 转换 XLD 时丢弃 <=1 点的链（v130>1），并把指向
        // 被丢弃链的 records 视为无效（不参与切分）。
        std::vector<unsigned char> live(result.raw.size(), 0);
        const bool dropLE3 = std::getenv("HV_FACET_DROPLE3") != nullptr;
        size_t liveMin = 2;
        if (const char* lm = std::getenv("HV_FACET_LIVE_MIN"))
            liveMin = (size_t)std::max(1, std::atoi(lm));
        for (size_t i = 0; i < result.raw.size(); ++i)
        {
            const size_t n = result.raw[i].size();
            if (!dropLE3)
            {
                live[i] = n >= liveMin ? 1 : 0;
                continue;
            }
            // HALCON 转换条件：len>1 && (len>3 || Low/2 > v102)。
            // v102 用链末点像素的 facet amp 作代理（梯度的近似）。
            if (n <= 1)
            {
                live[i] = 0;
                continue;
            }
            if (n > 3)
            {
                live[i] = 1;
                continue;
            }
            // v102 精确位置（decompiled 32111-32195）：HALCON 在链
            // 创建时用 **seed 像素的亚像素坐标**（行列小数部分）
            // 对 (Ir,Ic) 平面做双线性插值并取模长。
            double v102 = -1.0;
            if (planes.ir && planes.ic && i < chainSeeds.size() &&
                chainSeeds[i] >= 0)
            {
                const int seedPx = chainSeeds[i];
                const double pr = (double)planes.row[(size_t)seedPx];
                const double pc = (double)planes.col[(size_t)seedPx];
                const int r0 = (int)std::floor(pr), c0 = (int)std::floor(pc);
                const double fr = pr - r0, fc = pc - c0;
                auto sampleP = [&](const float* pl, int rr, int cc) -> double {
                    rr = std::max(0, std::min(height - 1, rr));
                    cc = std::max(0, std::min(width - 1, cc));
                    return (double)pl[(size_t)rr * width + cc];
                };
                const double irV =
                    (1 - fr) * ((1 - fc) * sampleP(planes.ir, r0, c0) +
                                fc * sampleP(planes.ir, r0, c0 + 1)) +
                    fr * ((1 - fc) * sampleP(planes.ir, r0 + 1, c0) +
                          fc * sampleP(planes.ir, r0 + 1, c0 + 1));
                const double icV =
                    (1 - fr) * ((1 - fc) * sampleP(planes.ic, r0, c0) +
                                fc * sampleP(planes.ic, r0, c0 + 1)) +
                    fr * ((1 - fc) * sampleP(planes.ic, r0 + 1, c0) +
                          fc * sampleP(planes.ic, r0 + 1, c0 + 1));
                v102 = std::sqrt(irV * irV + icV * icV);
                if (const char* sv = std::getenv("HV_FACET_DROPSCALE"))
                    v102 *= std::atof(sv);
            }
            double vthr = low * 0.5;
            if (const char* vt = std::getenv("HV_FACET_DROPVT"))
                vthr = std::atof(vt);
            live[i] = (v102 < vthr) ? 1 : 0;
        }
        if (std::getenv("HV_FACET_DROPSTATS"))
        {
            size_t kept = 0, drop1 = 0, drop23 = 0, keep23 = 0;
            for (size_t i = 0; i < result.raw.size(); ++i)
            {
                const size_t n = result.raw[i].size();
                if (live[i])
                    ++kept;
                else if (n <= 1)
                    ++drop1;
                else if (n <= 3)
                    ++drop23;
                else
                    ++keep23;
            }
            std::fprintf(stderr,
                         "[facet.drop] kept=%zu drop1=%zu drop23=%zu "
                         "dropLong=%zu\n",
                         kept, drop1, drop23, keep23);
        }
        std::vector<std::vector<std::pair<double, double>>> liveRaw;
        std::vector<int> remap(result.raw.size(), -1);
        for (size_t i = 0; i < result.raw.size(); ++i)
            if (live[i])
            {
                remap[i] = (int)liveRaw.size();
                liveRaw.push_back(result.raw[i]);
            }
        std::vector<FacetChainRecord> liveRecs;
        const bool flagOnly = std::getenv("HV_FACET_FLAGSLICE") != nullptr;
        for (const FacetChainRecord& r : result.records)
        {
            if (flagOnly && r.flag != 1)
                continue;
            if (r.mainChain < 0 ||
                (size_t)r.mainChain >= live.size())
                continue;
            if (r.attachChain < 0 ||
                (size_t)r.attachChain >= live.size())
                continue;
            if (!live[(size_t)r.mainChain] ||
                !live[(size_t)r.attachChain])
                continue;
            FacetChainRecord q2 = r;
            q2.mainChain = remap[(size_t)r.mainChain];
            q2.attachChain = remap[(size_t)r.attachChain];
            liveRecs.push_back(q2);
        }
        result.sliced = sliceFacetChainsByRecords(liveRaw, liveRecs);
    }
    else
    {
        result.sliced = sliceFacetChainsByRecords(result.raw, st.records);
    }
    const auto fT3 = fNow();
    // 合并模式（uint2 amp 调用方）：attach 链 >=3 点按记录 index 并入主链，
    // <3 点的短链丢弃（与 HALCON 的 BLOB 21 点 golden 一致）。
    result.merged =
        mergeFacetChainsByRecords(result.raw, st.records, /*minAttachLen=*/3);
    if (std::getenv("HV_FACET_STATS"))
    {
        size_t attachPts = 0, keepPts = 0;
        std::fprintf(stderr,
                     "[facet.stats] chains=%zu records=%zu merged=%zu\n",
                     result.raw.size(), result.records.size(),
                     result.merged.size());
        for (size_t i = 0; i < result.raw.size(); ++i)
            std::fprintf(stderr, "  raw[%zu]=%zu\n", i, result.raw[i].size());
        for (const FacetChainRecord& r : result.records)
        {
            const size_t as =
                (r.attachChain >= 0 &&
                 (size_t)r.attachChain < result.raw.size())
                    ? result.raw[(size_t)r.attachChain].size()
                    : 0;
            attachPts += as;
            std::fprintf(stderr,
                         "  rec main=%d attach=%d idx=%d mainSize=%zu "
                         "attachSize=%zu\n",
                         r.mainChain, r.attachChain, r.index,
                         (r.mainChain >= 0 &&
                          (size_t)r.mainChain < result.raw.size())
                             ? result.raw[(size_t)r.mainChain].size()
                             : 0,
                         as);
        }
        for (const auto& m : result.merged)
            keepPts += m.size();
        std::fprintf(stderr, "[facet.stats] attachPts=%zu mergedPts=%zu\n",
                     attachPts, keepPts);
    }
    if (fprof)
    {
        const auto fT4 = fNow();
        auto ms = [](auto a, auto b) {
            return std::chrono::duration<double, std::milli>(b - a).count();
        };
        std::fprintf(stderr,
                     "[facet.prof] prep=%.1fms walk+merge=%.1fms raw=%.1fms "
                     "slice=%.1fms merged=%.1fms chains=%zu recs=%zu\n",
                     ms(fStart, fT0), ms(fT0, fT1), ms(fT1, fT2), ms(fT2, fT3),
                     ms(fT3, fT4), result.raw.size(), result.records.size());
    }
    return result;
}

} // namespace hv
