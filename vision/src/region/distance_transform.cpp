#include "distance_transform.h"

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <vector>

#if defined(__AVX2__)
#include <immintrin.h>
#endif

namespace hv {

namespace {

// 不可达距离：比任何真实距离都大，又不会在 +1/+2 时溢出。
constexpr int32_t kInf = 1 << 29;

// 掩膜只保留“上一行/上两行”的邻居；同一行内的左右传播由第二段
// running-min 扫描完成（步长恒为 1）。后向扫描把偏移取反。
struct Step
{
    int dr;
    int dc;
    int32_t w;
};

const Step kCityBlock[] = {{-1, 0, 1}};
const Step kChessboard[] = {{-1, 0, 1}, {-1, -1, 1}, {-1, 1, 1}};
const Step kOctagonal[] = {{-1, 0, 1},  {-1, -1, 2}, {-1, 1, 2},
                           {-2, -1, 2}, {-2, 1, 2},  {-1, -2, 2},
                           {-1, 2, 2}};

// 第一段：把“上一/两行”的邻居合并进来（可向量化）。
// dir=+1 前向（dr/dc 按掩膜），dir=-1 后向（偏移取反）。
void mergeAbove(int32_t* row, int c0, int c1, const Step* steps, int nsteps,
                long stride, int dir)
{
    int c = c0;
#if defined(__AVX2__)
    const __m256i one = _mm256_set1_epi32(1);
    for (; c + 8 <= c1; c += 8)
    {
        __m256i v = _mm256_loadu_si256((const __m256i*)(row + c));
        for (int k = 0; k < nsteps; ++k)
        {
            const long off = dir * (long(steps[k].dr) * stride + steps[k].dc);
            const __m256i* src = (const __m256i*)(row + c + off);
            __m256i t = _mm256_loadu_si256(src);
            const int32_t w = steps[k].w;
            if (w == 1)
                t = _mm256_add_epi32(t, one);
            else
                t = _mm256_add_epi32(t, _mm256_set1_epi32(w));
            v = _mm256_min_epi32(v, t);
        }
        _mm256_storeu_si256((__m256i*)(row + c), v);
    }
#endif
    for (; c < c1; ++c)
    {
        int32_t v = row[c];
        for (int k = 0; k < nsteps; ++k)
        {
            const long off = dir * (long(steps[k].dr) * stride + steps[k].dc);
            const int32_t t = row[c + off] + steps[k].w;
            v = t < v ? t : v;
        }
        row[c] = v;
    }
}

// 第二段：同一行内左右传播（d[c] = min(d[c], d[c-1]+1)），有循环依赖，
// 只能顺序扫；每像素一次加法 + 一次比较。
void propagateRow(int32_t* row, int c0, int c1, int dir)
{
    if (dir > 0)
    {
        for (int c = c0 + 1; c < c1; ++c)
        {
            const int32_t t = row[c - 1] + 1;
            if (t < row[c])
                row[c] = t;
        }
    }
    else
    {
        for (int c = c1 - 2; c >= c0; --c)
        {
            const int32_t t = row[c + 1] + 1;
            if (t < row[c])
                row[c] = t;
        }
    }
}

} // namespace

Image distanceTransform(const Region& region, const std::string& metric,
                        bool foreground, int width, int height)
{
    const Step* steps = nullptr;
    int nsteps = 0;
    if (metric == "city-block")
    {
        steps = kCityBlock;
        nsteps = int(sizeof(kCityBlock) / sizeof(kCityBlock[0]));
    }
    else if (metric == "chessboard")
    {
        steps = kChessboard;
        nsteps = int(sizeof(kChessboard) / sizeof(kChessboard[0]));
    }
    else if (metric == "octagonal")
    {
        steps = kOctagonal;
        nsteps = int(sizeof(kOctagonal) / sizeof(kOctagonal[0]));
    }
    else
    {
        throw std::invalid_argument("distance_transform: unknown metric '" +
                                    metric + "' (HALCON 1301)");
    }

    if (width <= 0 || height <= 0)
        throw std::invalid_argument(
            "distance_transform: Width/Height must be positive (HALCON 1303/"
            "1304)");
    if (region.isComplement())
        throw std::invalid_argument(
            "distance_transform: complement region is not supported");

    const Region clipped = region.clipped(width, height);
    if (clipped.runCount() == 0)
        throw std::invalid_argument(
            "distance_transform: empty region (HALCON 4056)");

    // 外面包两圈：Foreground='true' 时图像外算背景（种子 0），
    // 'false' 时图像外既不是 region 也不可达。2 圈是因为 octagonal 的
    // 马步掩膜要读 r-2/c-2。
    const int pad = 2;
    const long stride = width + 2 * pad;
    std::vector<int32_t> d(size_t(stride) * size_t(height + 2 * pad),
                           foreground ? 0 : kInf);

    const int32_t seed = foreground ? kInf : 0;
    const int c0 = pad, c1 = width + pad;
    const int r0 = pad, r1 = height + pad;

    // 背景像素（foreground=false 时需要求距离的那些像素）的 run 列表。
    // 喊叫规则：只有背景像素需要更新，region 像素恒为种子 0。
    std::vector<Run> bgRuns;
    const size_t totalPixels = (size_t)width * (size_t)height;
    const size_t bgCount = totalPixels - (size_t)clipped.area();
    bool runPath = false;
    if (!foreground)
    {
        static const int forceRun = [ ] {
            if (const char* e2 = std::getenv("HV_DT_RUNPATH"))
                return std::atoi(e2);
            return -1;
        }();
        runPath = (forceRun > 0) ||
                  (forceRun < 0 && bgCount * 8 < totalPixels);
    }
    if (runPath)
    {
        bgRuns.reserve(clipped.runs().size() + (size_t)height);
        int row0 = -1;
        int cur = 0;
        const auto& cr = clipped.runs();
        for (const Run& r : cr)
        {
            if (r.row != row0)
            {
                if (row0 >= 0)
                {
                    if (cur < width)
                        bgRuns.push_back(Run{row0, cur, width - 1});
                    for (int y2 = row0 + 1; y2 < r.row; ++y2)
                        bgRuns.push_back(Run{y2, 0, width - 1});
                }
                else
                {
                    for (int y2 = 0; y2 < r.row; ++y2)
                        bgRuns.push_back(Run{y2, 0, width - 1});
                }
                row0 = r.row;
                cur = 0;
            }
            if (r.cb > cur)
                bgRuns.push_back(Run{row0, cur, r.cb - 1});
            cur = std::max(cur, r.ce + 1);
        }
        if (row0 < 0)
            for (int y2 = 0; y2 < height; ++y2)
                bgRuns.push_back(Run{y2, 0, width - 1});
        else
        {
            if (cur < width)
                bgRuns.push_back(Run{row0, cur, width - 1});
            for (int y2 = row0 + 1; y2 < height; ++y2)
                bgRuns.push_back(Run{y2, 0, width - 1});
        }
    }
    if (runPath)
    {
        // 背景很少：全图置 kInf，region 处 0，只对 bg run 做 chamfer。
        std::fill(d.begin(), d.end(), kInf);
        for (const Run& r : clipped.runs())
        {
            int32_t* row =
                d.data() + size_t(r.row + pad) * size_t(stride);
            std::fill(row + (r.cb + pad), row + (r.ce + pad + 1), 0);
        }
        for (size_t bi = 0; bi < bgRuns.size(); ++bi)
        {
            const Run& r = bgRuns[bi];
            int32_t* row =
                d.data() + size_t(r.row + pad) * size_t(stride);
            const int cb = r.cb + pad, ce = r.ce + pad;
            for (int c = cb; c <= ce; ++c)
            {
                int32_t v = row[c];
                for (int k = 0; k < nsteps; ++k)
                {
                    const long off =
                        (long(steps[k].dr) * stride + steps[k].dc);
                    const int32_t t = row[c + off] + steps[k].w;
                    v = t < v ? t : v;
                }
                row[c] = v;
            }
            for (int c = cb; c <= ce; ++c)
            {
                const int32_t t = row[c - 1] + 1;
                if (t < row[c])
                    row[c] = t;
            }
        }
        for (size_t bi = bgRuns.size(); bi-- > 0;)
        {
            const Run& r = bgRuns[bi];
            int32_t* row =
                d.data() + size_t(r.row + pad) * size_t(stride);
            const int cb = r.cb + pad, ce = r.ce + pad;
            for (int c = cb; c <= ce; ++c)
            {
                int32_t v = row[c];
                for (int k = 0; k < nsteps; ++k)
                {
                    const long off =
                        -(long(steps[k].dr) * stride + steps[k].dc);
                    const int32_t t = row[c + off] + steps[k].w;
                    v = t < v ? t : v;
                }
                row[c] = v;
            }
            for (int c = ce; c >= cb; --c)
            {
                const int32_t t = row[c + 1] + 1;
                if (t < row[c])
                    row[c] = t;
            }
        }
    }
    else
    {
    for (const Run& r : clipped.runs())
    {
        int32_t* row = d.data() + size_t(r.row + pad) * size_t(stride);
        std::fill(row + (r.cb + pad), row + (r.ce + pad + 1), seed);
    }

    // 前向：上/上两行 + 行内向右传播。
    for (int r = r0; r < r1; ++r)
    {
        int32_t* row = d.data() + size_t(r) * size_t(stride);
        mergeAbove(row, c0, c1, steps, nsteps, stride, +1);
        propagateRow(row, c0, c1, +1);
    }
    // 后向：下/下两行 + 行内向左传播。
    for (int r = r1 - 1; r >= r0; --r)
    {
        int32_t* row = d.data() + size_t(r) * size_t(stride);
        mergeAbove(row, c0, c1, steps, nsteps, stride, -1);
        propagateRow(row, c0, c1, -1);
    }
    }

    Image out = Image::create(PixelType::Int4, width, height, false);
    int32_t* dst = out.plane0().ptr<int32_t>();
    for (int r = 0; r < height; ++r)
        std::memcpy(dst + size_t(r) * size_t(width),
                    d.data() + size_t(r + pad) * size_t(stride) + pad,
                    sizeof(int32_t) * size_t(width));
    return out;
}

} // namespace hv
