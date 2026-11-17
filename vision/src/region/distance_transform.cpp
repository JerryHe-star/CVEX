#include "distance_transform.h"

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <vector>

namespace hv {

namespace {

// 不可达距离：比任何真实距离都大，又不会在 +1/+2 时溢出。
constexpr int32_t kInf = 1 << 29;

struct Step
{
    int dr;
    int dc;
    int32_t w;
};

// 前向掩膜（只含左上方向的邻居）；后向用取反的同一组。
const Step kCityBlock[] = {{-1, 0, 1}, {0, -1, 1}, {-1, -1, 2}, {-1, 1, 2}};
const Step kChessboard[] = {{-1, 0, 1}, {0, -1, 1}, {-1, -1, 1}, {-1, 1, 1}};
const Step kOctagonal[] = {{-1, 0, 1},  {0, -1, 1},  {-1, -1, 2}, {-1, 1, 2},
                           {-2, -1, 2}, {-2, 1, 2},  {-1, -2, 2}, {-1, 2, 2}};

int32_t lo(int32_t v, const int32_t* src, int32_t w)
{
    const int32_t t = *src + w;
    return t < v ? t : v;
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

    // 外面再包两圈：Foreground='true' 时图像外算背景（种子 0），
    // 'false' 时图像外既不是 region 也不可达。2 圈是因为 octagonal 的
    // 马步掩膜要读 r-2/c-2。
    const int pad = 2;
    const int stride = width + 2 * pad;
    std::vector<int32_t> d(size_t(stride) * size_t(height + 2 * pad),
                           foreground ? 0 : kInf);

    const int32_t seed = foreground ? kInf : 0;
    for (const Run& r : clipped.runs())
    {
        int32_t* row = d.data() + size_t(r.row + pad) * stride;
        std::fill(row + (r.cb + pad), row + (r.ce + pad + 1), seed);
    }

    if (metric == "city-block")
    {
        // L1 可分离：先每行做两向 1D 距离，再每列做两向 1D 距离。
        // 4 遍线性扫描，每像素 1 次加法 + 1 次比较（HALCON 的 AVX2 版
        // 也是按行/列分离，见 HRLDistanceTransform 的 run 级实现）。
        for (int r = pad; r < height + pad; ++r)
        {
            int32_t* row = d.data() + size_t(r) * stride;
            for (int c = pad; c < width + pad; ++c)
            {
                const int32_t t = row[c - 1] + 1;
                if (t < row[c])
                    row[c] = t;
            }
            for (int c = width + pad - 1; c >= pad; --c)
            {
                const int32_t t = row[c + 1] + 1;
                if (t < row[c])
                    row[c] = t;
            }
        }
        for (int r = pad; r < height + pad; ++r)
        {
            int32_t* row = d.data() + size_t(r) * stride;
            const int32_t* up = row - stride;
            for (int c = pad; c < width + pad; ++c)
            {
                const int32_t t = up[c] + 1;
                if (t < row[c])
                    row[c] = t;
            }
        }
        for (int r = height + pad - 1; r >= pad; --r)
        {
            int32_t* row = d.data() + size_t(r) * stride;
            const int32_t* dn = row + stride;
            for (int c = pad; c < width + pad; ++c)
            {
                const int32_t t = dn[c] + 1;
                if (t < row[c])
                    row[c] = t;
            }
        }
    }
    else
    {
        // 前向：上、左、左上、右上（+ octagonal 的马步）。
        for (int r = pad; r < height + pad; ++r)
        {
            int32_t* row = d.data() + size_t(r) * stride;
            for (int c = pad; c < width + pad; ++c)
            {
                int32_t v = row[c];
                if (v == 0)
                    continue;
                const int32_t* base = row + c;
                for (int k = 0; k < nsteps; ++k)
                    v = lo(v, base + steps[k].dr * stride + steps[k].dc,
                           steps[k].w);
                row[c] = v;
            }
        }

        // 后向：下、右、右下、左下（掩膜取反）。
        for (int r = height + pad - 1; r >= pad; --r)
        {
            int32_t* row = d.data() + size_t(r) * stride;
            for (int c = width + pad - 1; c >= pad; --c)
            {
                int32_t v = row[c];
                if (v == 0)
                    continue;
                const int32_t* base = row + c;
                for (int k = 0; k < nsteps; ++k)
                    v = lo(v, base - steps[k].dr * stride - steps[k].dc,
                           steps[k].w);
                row[c] = v;
            }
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
