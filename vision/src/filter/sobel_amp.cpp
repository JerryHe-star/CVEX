#include "sobel_amp.h"

#include <opencv2/core.hpp>

#if defined(__AVX2__)
#include <immintrin.h>
#endif

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace hv {

namespace {

// mirror-101：i<0 → -i；i>=n → 2n-2-i。
inline int mirrorIdx(int i, int n)
{
    if (n <= 1)
        return 0;
    if (i < 0)
        return -i;
    if (i >= n)
        return 2 * n - 2 - i;
    return i;
}

inline int clampI(int v, int lo, int hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

// 单个源行的横向预计算（可分 Sobel 的第一阶段）：
//   d[c] = p[c+1] - p[c-1]（±510）
//   h[c] = p[c-1] + 2·p[c] + p[c+1]（0..1020）
// 边界列取 mirror-101（i<0→-i，i>=n→2n-2-i），与 HALCON 的边界一致。
// 纵向合成：gx = d(r-1) + 2·d(r) + d(r+1)，gy = h(r+1) - h(r-1)。
// 与逐行 3×3 直算逐值等价（原实现的 cs/dr halo 镜像恰好等于逐像素
// 镜像），但每个源行只读/算一次，输入带宽从 3× 降到 1×。
// 线程本地行缓冲：避免每个 OpenCV 并行任务都向池申请/释放 3 行缓冲
// （实测大图上这类分配抖动会让 16 线程比单线程还慢）。同一线程上的
// 嵌套调用不受支持（本算子不会被自身嵌套调用）。
struct RowScratch
{
    std::vector<int16_t> buf[4]; // d3 / h3 / gx3 / gy3
};

thread_local RowScratch t_rowScratch;

inline int16_t* scratchBuf(int idx, size_t need)
{
    std::vector<int16_t>& v = t_rowScratch.buf[idx];
    if (v.size() < need)
        v.resize(need);
    return v.data();
}

void prepareRowDH(const uint8_t* p, int cols, int16_t* d, int16_t* h)
{
    if (cols <= 0)
        return;
    // 两端点（需要镜像列），内部走 SIMD 或标量。
    {
        const int l = mirrorIdx(-1, cols), r = mirrorIdx(1, cols);
        d[0] = (int16_t)((int)p[r] - (int)p[l]);
        h[0] = (int16_t)((int)p[l] + 2 * (int)p[0] + (int)p[r]);
    }
    if (cols > 1)
    {
        const int c = cols - 1;
        const int l = c - 1, r = mirrorIdx(cols, cols);
        d[c] = (int16_t)((int)p[r] - (int)p[l]);
        h[c] = (int16_t)((int)p[l] + 2 * (int)p[c] + (int)p[r]);
    }
    int c = 1;
#if defined(__AVX2__)
    for (; c + 16 <= cols - 1; c += 16)
    {
        const __m256i a =
            _mm256_cvtepu8_epi16(_mm_loadu_si128((const __m128i*)(p + c - 1)));
        const __m256i b =
            _mm256_cvtepu8_epi16(_mm_loadu_si128((const __m128i*)(p + c)));
        const __m256i e =
            _mm256_cvtepu8_epi16(_mm_loadu_si128((const __m128i*)(p + c + 1)));
        _mm256_storeu_si256((__m256i*)(d + c), _mm256_sub_epi16(e, a));
        _mm256_storeu_si256(
            (__m256i*)(h + c),
            _mm256_add_epi16(_mm256_add_epi16(a, _mm256_slli_epi16(b, 1)), e));
    }
#endif
    for (; c < cols - 1; ++c)
    {
        d[c] = (int16_t)((int)p[c + 1] - (int)p[c - 1]);
        h[c] = (int16_t)((int)p[c - 1] + 2 * (int)p[c] + (int)p[c + 1]);
    }
}

// ---- 非 byte 类型（int2/uint2/real）的标量实现 ----
//
// HALCON 20.11 只接受 byte/int2/uint2/real 输入（int1/int4 报 error 9001
// “Image to process has wrong gray value type”；探针 probe_int4.cpp）。
// 3×3 Sobel 与边界 mirror-101 和 byte 路径完全相同（probe_sobel_type_imp
// 的冲激/斜坡在 int2/uint2/real 上逐值一致），差别只在缩放与输出类型
// （probe_sobel_case/probe_sobel_edge*）：
//   · 'x'/'y'   → int2（输入 int2/uint2；gx>>2 算术右移后饱和到
//                 [-32768,32767]）；real 输入 → real（gx/4，不截断）。
//   · 'sum_abs' → 与输入同类型：(|gx|+|gy|)>>2（real：/4）。
//   · 'sum_sqrt'→ 与输入同类型：trunc(sqrt(gx²+gy²)/4)。
//   · 'thin_*'  → 与输入同类型，NMS 规则同 byte；最后一行不细化。
// 注：HALCON 的 int2/uint2 sum_sqrt 在 gx²+gy² 超出 int32 时崩溃
//   （probe_sobel_edge：uint2 冲激 30000 → 段错误），本实现用 double
//   计算，无此限制。
enum class SobelOp
{
    X = 0,
    Y = 1,
    SumAbs = 2,
    SumSqrt = 3,
    ThinSum = 4,
    ThinMax = 5
};

inline long long clampLL(long long v, long long lo, long long hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

// 整数类型（byte/int2/uint2）的标量 3×3 实现；mul 把 Size>3 管线的
// ×2 折进宽中间量（见上方注释）。
template <typename T, typename OutT>
void sobelAmpInt(const cv::Mat& img, OutT* dst, int rows, int cols,
                 const std::vector<int>& rowUp, const std::vector<int>& rowDn,
                 const std::vector<int>& colL, const std::vector<int>& colR,
                 SobelOp op, long long mul, bool plus3)
{
    const long long lo = std::numeric_limits<OutT>::min();
    const long long hi = std::numeric_limits<OutT>::max();
    const bool thin = (op == SobelOp::ThinSum || op == SobelOp::ThinMax);
    const bool isThinSum = (op == SobelOp::ThinSum);
    const bool xy = (op == SobelOp::X || op == SobelOp::Y);
    const int axis = (op == SobelOp::X) ? 0 : 1;

    auto convert = [&](long long gx0, long long gy0) -> long long {
        switch (op)
        {
        case SobelOp::X:
        case SobelOp::Y:
            return clampLL(((axis == 0 ? gx0 : gy0) * mul) >> 2, lo, hi);
        case SobelOp::SumAbs:
            return clampLL((std::llabs(gx0 * mul) + std::llabs(gy0 * mul)) >>
                               2,
                           0, hi);
        case SobelOp::SumSqrt:
        {
            // 先对 hypot 四舍五入，再右移。Size>3（mul=2）时 HALCON 是在
            // 未乘 2 的梯度上取整后右移 1 位（probe_rand/sobel_types golden
            // 验证：int2/uint2 × size 5/7/9 × 8/16/32 全 0 差异）。
            const double h =
                std::sqrt((double)gx0 * (double)gx0 + (double)gy0 * (double)gy0);
            const long long q = (long long)(h + 0.5);
            return clampLL(q >> (mul == 2 ? 1 : 2), 0, hi);
        }
        default:
            return 0;
        }
    };

    if (!thin)
    {
        cv::parallel_for_(cv::Range(0, rows), [&](const cv::Range& range) {
            std::vector<long long> gxv((size_t)cols), gyv((size_t)cols);
            for (int r = range.start; r < range.end; ++r)
            {
                const T* up = img.ptr<T>(rowUp[(size_t)r]);
                const T* mid = img.ptr<T>(r);
                const T* dn = img.ptr<T>(rowDn[(size_t)r]);
                long long* gx = gxv.data();
                long long* gy = gyv.data();
                for (int c = 0; c < cols; ++c)
                {
                    const int cl = colL[(size_t)c], cr = colR[(size_t)c];
                    gx[c] = (long long)up[cr] + 2 * (long long)mid[cr] +
                            (long long)dn[cr] - (long long)up[cl] -
                            2 * (long long)mid[cl] - (long long)dn[cl];
                    gy[c] = (long long)dn[cl] + 2 * (long long)dn[c] +
                            (long long)dn[cr] - (long long)up[cl] -
                            2 * (long long)up[c] - (long long)up[cr];
                }
                OutT* o = dst + (size_t)r * cols;
                for (int c = 0; c < cols; ++c)
                    o[c] = (OutT)convert(gx[c], gy[c]);
            }
        });
        return;
    }

    // thin：3 行 gx/gy 环形缓冲 + 可分 NMS；最后一行不细化（同 byte）。
    cv::parallel_for_(cv::Range(0, rows), [&](const cv::Range& range) {
        static thread_local std::vector<long long> gx3, gy3;
        if (gx3.size() < (size_t)3 * cols)
        {
            gx3.resize((size_t)3 * cols);
            gy3.resize((size_t)3 * cols);
        }
        int slotRow[3] = {-1, -1, -1};
        auto fill = [&](int rr, int slot) {
            const T* up = img.ptr<T>(rowUp[(size_t)rr]);
            const T* mid = img.ptr<T>(rr);
            const T* dn = img.ptr<T>(rowDn[(size_t)rr]);
            long long* gxr = gx3.data() + (size_t)slot * cols;
            long long* gyr = gy3.data() + (size_t)slot * cols;
            for (int c = 0; c < cols; ++c)
            {
                const int cl = colL[(size_t)c], cr = colR[(size_t)c];
                long long gx =
                    (long long)up[cr] + 2 * (long long)mid[cr] +
                    (long long)dn[cr] - (long long)up[cl] -
                    2 * (long long)mid[cl] - (long long)dn[cl];
                long long gy =
                    (long long)dn[cl] + 2 * (long long)dn[c] +
                    (long long)dn[cr] - (long long)up[cl] -
                    2 * (long long)up[c] - (long long)up[cr];
                gx *= mul;
                gy *= mul;
                // 16 位输入的 thin 用 q(v)=(v+3)>>2 量化后再比较；byte
                // 输入的 NMS 直接比较原始幅值，最后统一 >>2
                // （见 probe_sobel_variant/rand16 与 byte golden）。
                gxr[c] = plus3 ? (gx + 3) >> 2 : gx;
                gyr[c] = plus3 ? (gy + 3) >> 2 : gy;
            }
        };
        auto rowOf = [&](int rr, std::vector<long long>& buf) -> long long* {
            const int s = rr % 3;
            if (slotRow[s] != rr)
            {
                fill(rr, s);
                slotRow[s] = rr;
            }
            return buf.data() + (size_t)s * cols;
        };
        for (int r = range.start; r < range.end; ++r)
        {
            const int ru = rowUp[(size_t)r], rd = rowDn[(size_t)r];
            const long long* gxr = rowOf(r, gx3);
            const long long* gyr = rowOf(r, gy3);
            const long long* gxu = rowOf(ru, gx3);
            const long long* gxd = rowOf(rd, gx3);
            const long long* gyu = rowOf(ru, gy3);
            const long long* gyd = rowOf(rd, gy3);
            OutT* o = dst + (size_t)r * cols;
            for (int c = 0; c < cols; ++c)
            {
                const long long a = std::llabs(gxr[c]);
                const long long b = std::llabs(gyr[c]);
                const int cl = colL[(size_t)c], cr = colR[(size_t)c];
                const bool gxMax = !(a < std::llabs(gxr[cl]) ||
                                     a < std::llabs(gxr[cr]));
                const bool gyMax = !(b < std::llabs(gyu[c]) ||
                                     b < std::llabs(gyd[c]));
                long long v = 0;
                if (gxMax && gyMax)
                    v = isThinSum ? a + b : std::max(a, b);
                else if (gxMax)
                    v = a;
                else if (gyMax)
                    v = b;
                if (!plus3)
                    v >>= 2;
                o[c] = (OutT)clampLL(v, 0, hi);
            }
        }
    });
}

// real 输入：float 计算，无裁剪。
void sobelAmpReal(const cv::Mat& img, float* dst, int rows, int cols,
                  const std::vector<int>& rowUp, const std::vector<int>& rowDn,
                  const std::vector<int>& colL, const std::vector<int>& colR,
                  SobelOp op, bool amp2 = false)
{
    const bool thin = (op == SobelOp::ThinSum || op == SobelOp::ThinMax);
    const bool isThinSum = (op == SobelOp::ThinSum);
    // Size>3 的 real 管线：x/y 输出原始梯度，幅度类再乘 2（探针
    // sobel_types golden 验证：sum_abs=(|gx|+|gy|)/2、sum_sqrt=hypot/2、
    // thin 同比例）。
    const float amp = amp2 ? 0.5f : 0.25f;

    auto gxOf = [&](const float* up, const float* mid, const float* dn, int c,
                    int cl, int cr) {
        return (up[cr] + 2.0f * mid[cr] + dn[cr]) -
               (up[cl] + 2.0f * mid[cl] + dn[cl]);
    };
    auto gyOf = [&](const float* up, const float* mid, const float* dn, int c,
                    int cl, int cr) {
        return (dn[cl] + 2.0f * dn[c] + dn[cr]) -
               (up[cl] + 2.0f * up[c] + up[cr]);
    };
    auto convert = [&](float gx, float gy) -> float {
        switch (op)
        {
        // real 的 x/y 不做 1/4 归一化（HALCON 探针：golden 值与 Sobel
        // 原始和逐值一致），sum_abs/sum_sqrt/thin 才除以 4。
        case SobelOp::X: return gx;
        case SobelOp::Y: return gy;
        case SobelOp::SumAbs: return (std::fabs(gx) + std::fabs(gy)) * amp;
        case SobelOp::SumSqrt:
            return std::sqrt(gx * gx + gy * gy) * amp;
        default: return 0.0f;
        }
    };

    if (!thin)
    {
        cv::parallel_for_(cv::Range(0, rows), [&](const cv::Range& range) {
            for (int r = range.start; r < range.end; ++r)
            {
                const float* up = img.ptr<float>(rowUp[(size_t)r]);
                const float* mid = img.ptr<float>(r);
                const float* dn = img.ptr<float>(rowDn[(size_t)r]);
                float* o = dst + (size_t)r * cols;
                for (int c = 0; c < cols; ++c)
                {
                    const int cl = colL[(size_t)c], cr = colR[(size_t)c];
                    o[c] = convert(gxOf(up, mid, dn, c, cl, cr),
                                   gyOf(up, mid, dn, c, cl, cr));
                }
            }
        });
        return;
    }

    cv::parallel_for_(cv::Range(0, rows), [&](const cv::Range& range) {
        static thread_local std::vector<float> gx3, gy3;
        if (gx3.size() < (size_t)3 * cols)
        {
            gx3.resize((size_t)3 * cols);
            gy3.resize((size_t)3 * cols);
        }
        int slotRow[3] = {-1, -1, -1};
        auto fill = [&](int rr, int slot) {
            const float* up = img.ptr<float>(rowUp[(size_t)rr]);
            const float* mid = img.ptr<float>(rr);
            const float* dn = img.ptr<float>(rowDn[(size_t)rr]);
            float* gxr = gx3.data() + (size_t)slot * cols;
            float* gyr = gy3.data() + (size_t)slot * cols;
            for (int c = 0; c < cols; ++c)
            {
                const int cl = colL[(size_t)c], cr = colR[(size_t)c];
                gxr[c] = gxOf(up, mid, dn, c, cl, cr);
                gyr[c] = gyOf(up, mid, dn, c, cl, cr);
            }
        };
        auto rowOf = [&](int rr, std::vector<float>& buf) -> float* {
            const int s = rr % 3;
            if (slotRow[s] != rr)
            {
                fill(rr, s);
                slotRow[s] = rr;
            }
            return buf.data() + (size_t)s * cols;
        };
        for (int r = range.start; r < range.end; ++r)
        {
            const int ru = rowUp[(size_t)r], rd = rowDn[(size_t)r];
            const float* gxr = rowOf(r, gx3);
            const float* gyr = rowOf(r, gy3);
            const float* gxu = rowOf(ru, gx3);
            const float* gxd = rowOf(rd, gx3);
            const float* gyu = rowOf(ru, gy3);
            const float* gyd = rowOf(rd, gy3);
            float* o = dst + (size_t)r * cols;
            for (int c = 0; c < cols; ++c)
            {
                const float a = std::fabs(gxr[c]);
                const float b = std::fabs(gyr[c]);
                const int cl = colL[(size_t)c], cr = colR[(size_t)c];
                const bool gxMax = !(a < std::fabs(gxr[cl]) ||
                                     a < std::fabs(gxr[cr]));
                const bool gyMax = !(b < std::fabs(gyu[c]) ||
                                     b < std::fabs(gyd[c]));
                float v = 0.0f;
                if (gxMax && gyMax)
                    v = (isThinSum ? a + b : std::max(a, b)) * amp;
                else if (gxMax)
                    v = a * amp;
                else if (gyMax)
                    v = b * amp;
                o[c] = v;
            }
        }
    });
}

// ---- Size > 3：HALCON 文档给出的等价管线 ----
//
// sobel_amp(I,E,FilterType,S), S>3 等价于
//     G = gauss_image(I, S-2);  E = sobel_amp(2*G, FilterType, 3)
// （HALCON 20.11 参考手册 sobel_amp 页；实现在整数类型上把 ×2 放进
// 3×3 Sobel 的宽中间量里，避免 scale_image 到 byte 时饱和丢信息）。
// 对 real 输入不乘 2（探针：size 5/7 的冲激响应恰为 gauss⊗sobel3）。
//
// gauss_image(S=gauss 尺寸 3/5/7/9/11) 的 1D 整数核与分母（单位冲激探针
// probe_gimage 逐值反推，real 图输出直接等于核系数）：
//   3 : {247,530,247}                       / 1024
//   5 : {11,62,110,62,11}                   / 256
//   7 : {19,57,111,138,111,57,19}           / 512
//   9 : {140,340,635,920,1050,920,635,340,140}                    / 5120
//   11: {420,900,1620,2440,3140,3440,3140,2440,1620,900,420}      / 20480
// 语义：整幅 2D 求和（可分两段但不中间取整）→ floor(s/D² + 0.5)，
// 边界 reflect-101（probe_rand_sz 的 17×17 随机图 size 5..13 逐值 0 差异）。
struct GaussImageKernel
{
    const int* taps;
    int radius;
    long long denom; // D（1D 核和）
};

bool gaussKernelFor(int size, GaussImageKernel& k)
{
    static const int k3[] = {247, 530, 247};
    static const int k5[] = {11, 62, 110, 62, 11};
    static const int k7[] = {19, 57, 111, 138, 111, 57, 19};
    static const int k9[] = {140, 340, 635, 920, 1050, 920, 635, 340, 140};
    static const int k11[] = {420, 900, 1620, 2440, 3140, 3440,
                              3140, 2440, 1620, 900, 420};
    switch (size)
    {
    case 3: k = {k3, 1, 1024}; return true;
    case 5: k = {k5, 2, 256}; return true;
    case 7: k = {k7, 3, 512}; return true;
    case 9: k = {k9, 4, 5120}; return true;
    case 11: k = {k11, 5, 20480}; return true;
    default: return false;
    }
}

inline long long floorDiv(long long a, long long b)
{
    long long q = a / b;
    if ((a % b) != 0 && ((a < 0) != (b < 0)))
        --q;
    return q;
}

// gauss_image（与输入同类型）。byte 与 16 位类型的实现不同（探针实测）：
//   · byte：整幅 2D 求和后只取整一次，floor(s/D² + 0.5)
//     （17×17 随机图 size 5..13 逐值 0 差异）；
//   · int2/uint2：先纵向、再横向两遍，每遍 floor(s/D + 0.5)
//     （8×8/16×16 随机图逐值 0 差异）。
template <typename T>
void gaussImageInt(const cv::Mat& src, cv::Mat& dst, int rows, int cols,
                   const GaussImageKernel& k)
{
    const int r = k.radius;
    const long long D = k.denom;
    const long long D2 = D * D;
    const long long lo = std::numeric_limits<T>::min();
    const long long hi = std::numeric_limits<T>::max();
    const bool twoPass = !std::is_same<T, uint8_t>::value;

    // floor(s/D + 0.5) == floor((2s + D) / (2D))
    auto roundDiv = [](long long s, long long d) {
        return floorDiv(2 * s + d, 2 * d);
    };

    cv::parallel_for_(cv::Range(0, rows), [&](const cv::Range& range) {
        std::vector<long long> tmp((size_t)(2 * r + 1) * cols);
        std::vector<int> tmpRow(2 * r + 1, -1);
        auto tmpFor = [&](int y) -> long long* {
            const int slot = ((y % (2 * r + 1)) + (2 * r + 1)) % (2 * r + 1);
            if (tmpRow[slot] != y)
            {
                const T* row = src.ptr<T>(y);
                long long* out = tmp.data() + (size_t)slot * cols;
                if (twoPass)
                {
                    // 纵向一遍（已取整）
                    for (int x = 0; x < cols; ++x)
                    {
                        long long s = 0;
                        for (int dy = -r; dy <= r; ++dy)
                            s += (long long)src.ptr<T>(
                                     mirrorIdx(y + dy, rows))[x] *
                                 k.taps[dy + r];
                        out[x] = roundDiv(s, D);
                    }
                }
                else
                {
                    // byte：横向部分和（不取整）
                    for (int x = 0; x < cols; ++x)
                    {
                        long long s = 0;
                        for (int dx = -r; dx <= r; ++dx)
                            s += (long long)row[mirrorIdx(x + dx, cols)] *
                                 k.taps[dx + r];
                        out[x] = s;
                    }
                }
                tmpRow[slot] = y;
            }
            return tmp.data() + (size_t)slot * cols;
        };
        for (int y = range.start - r; y <= range.start + r; ++y)
            if (y >= 0 && y < rows)
                tmpFor(y);
        for (int y = range.start; y < range.end; ++y)
        {
            if (y + r < rows)
                tmpFor(y + r);
            T* o = dst.ptr<T>(y);
            for (int x = 0; x < cols; ++x)
            {
                if (twoPass)
                {
                    // 横向一遍（取整）
                    long long s = 0;
                    for (int dx = -r; dx <= r; ++dx)
                        s += tmpFor(y)[mirrorIdx(x + dx, cols)] *
                             k.taps[dx + r];
                    const long long v = roundDiv(s, D);
                    o[x] = (T)(v < lo ? lo : (v > hi ? hi : v));
                }
                else
                {
                    // byte：纵向求和后一次取整
                    long long s = 0;
                    for (int dy = -r; dy <= r; ++dy)
                        s += tmpFor(mirrorIdx(y + dy, rows))[x] *
                             k.taps[dy + r];
                    const long long v = roundDiv(s, D2);
                    o[x] = (T)(v < lo ? lo : (v > hi ? hi : v));
                }
            }
        }
    });
}

// real 版本：双精度累加，不取整（HALCON 的 real 路径）。
void gaussImageReal(const cv::Mat& src, cv::Mat& dst, int rows, int cols,
                    const GaussImageKernel& k)
{
    const int r = k.radius;
    const double D2 = (double)k.denom * (double)k.denom;
    cv::parallel_for_(cv::Range(0, rows), [&](const cv::Range& range) {
        std::vector<double> tmp((size_t)(2 * r + 1) * cols);
        std::vector<int> tmpRow(2 * r + 1, -1);
        auto tmpFor = [&](int y) -> double* {
            const int slot = ((y % (2 * r + 1)) + (2 * r + 1)) % (2 * r + 1);
            if (tmpRow[slot] != y)
            {
                const float* row = src.ptr<float>(y);
                double* out = tmp.data() + (size_t)slot * cols;
                for (int x = 0; x < cols; ++x)
                {
                    double s = 0.0;
                    for (int dx = -r; dx <= r; ++dx)
                        s += (double)row[mirrorIdx(x + dx, cols)] *
                             (double)k.taps[dx + r];
                    out[x] = s;
                }
                tmpRow[slot] = y;
            }
            return tmp.data() + (size_t)slot * cols;
        };
        for (int y = range.start - r; y <= range.start + r; ++y)
            if (y >= 0 && y < rows)
                tmpFor(y);
        for (int y = range.start; y < range.end; ++y)
        {
            if (y + r < rows)
                tmpFor(y + r);
            float* o = dst.ptr<float>(y);
            for (int x = 0; x < cols; ++x)
            {
                double s = 0.0;
                for (int dy = -r; dy <= r; ++dy)
                {
                    const int yy = mirrorIdx(y + dy, rows);
                    s += tmpFor(yy)[x] * (double)k.taps[dy + r];
                }
                o[x] = (float)(s / D2);
            }
        }
    });
}

} // namespace

Image sobelAmp(const Image& src, const std::string& filterType, int size)
{
    if (src.empty())
        throw std::invalid_argument("sobel_amp: empty image");
    if (size != 3 && size != 5 && size != 7 && size != 9 && size != 11 &&
        size != 13)
        throw std::invalid_argument(
            "sobel_amp: Size must be 3, 5, 7, 9, 11 or 13");
    const cv::Mat& img0 = src.plane0();
    if (img0.channels() != 1)
        throw std::invalid_argument(
            "sobel_amp: only single-channel images are implemented");
    const int depth = img0.depth();
    if (depth != CV_8U && depth != CV_16S && depth != CV_16U &&
        depth != CV_32F)
        throw std::invalid_argument(
            "sobel_amp: unsupported pixel type (HALCON 20.11 accepts "
            "byte/int2/uint2/real and raises error 9001 otherwise)");

    const bool isX = (filterType == "x");
    const bool isY = (filterType == "y");
    const bool isSumAbs = (filterType == "sum_abs");
    const bool isSumSqrt = (filterType == "sum_sqrt");
    const bool isThinSum = (filterType == "thin_sum_abs");
    const bool isThinMax = (filterType == "thin_max_abs");
    if (!isX && !isY && !isSumAbs && !isSumSqrt && !isThinSum && !isThinMax)
        throw std::invalid_argument(
            "sobel_amp: unknown FilterType (expected thin_sum_abs, "
            "thin_max_abs, sum_abs, sum_sqrt, x or y; HALCON rejects x_y)");

    const int rows = src.height(), cols = src.width();
    const cv::Mat& img = src.plane0();

    std::vector<int> rowUp((size_t)rows), rowDn((size_t)rows);
    std::vector<int> colL((size_t)cols), colR((size_t)cols);
    for (int r = 0; r < rows; ++r)
    {
        rowUp[(size_t)r] = mirrorIdx(r - 1, rows);
        rowDn[(size_t)r] = mirrorIdx(r + 1, rows);
    }
    for (int c = 0; c < cols; ++c)
    {
        colL[(size_t)c] = mirrorIdx(c - 1, cols);
        colR[(size_t)c] = mirrorIdx(c + 1, cols);
    }

    const SobelOp op = isX ? SobelOp::X
                           : isY ? SobelOp::Y
                                 : isSumAbs ? SobelOp::SumAbs
                                            : isSumSqrt
                                                  ? SobelOp::SumSqrt
                                                  : isThinSum
                                                        ? SobelOp::ThinSum
                                                        : SobelOp::ThinMax;
    const bool xy = (isX || isY);

    // ---- Size > 3：gauss_image(S-2) → 3×3 Sobel ----
    if (size > 3)
    {
        GaussImageKernel k;
        if (!gaussKernelFor(size - 2, k))
            throw std::invalid_argument(
                "sobel_amp: Size must be 3, 5, 7, 9, 11 or 13 (HALCON's "
                "gauss_image supports mask sizes 3..11)");
        Image g = Image::create(src.type(), cols, rows, false);
        cv::Mat& gm = g.plane0();
        if (depth == CV_8U)
            gaussImageInt<uint8_t>(img, gm, rows, cols, k);
        else if (depth == CV_16S)
            gaussImageInt<int16_t>(img, gm, rows, cols, k);
        else if (depth == CV_16U)
            gaussImageInt<uint16_t>(img, gm, rows, cols, k);
        else
            gaussImageReal(img, gm, rows, cols, k);

        if (depth == CV_32F)
        {
            // real：x/y 不乘 2，幅度类用 amp2=2 的 3×3 公式。
            Image out = Image::create(PixelType::Float, cols, rows, false);
            sobelAmpReal(g.plane0(), out.plane0().ptr<float>(), rows, cols,
                         rowUp, rowDn, colL, colR, op, true);
            return out;
        }

        PixelType outType;
        if (depth == CV_8U)
            outType = xy ? PixelType::Int1 : PixelType::Byte;
        else if (xy)
            outType = PixelType::Int2;
        else
            outType = (depth == CV_16U) ? PixelType::UInt2 : PixelType::Int2;
        Image out = Image::create(outType, cols, rows, false);
        cv::Mat& dst = out.plane0();
        const long long mul = 2;
        const bool plus3 = (depth != CV_8U);
        if (depth == CV_8U)
        {
            if (xy)
                sobelAmpInt<uint8_t, int8_t>(
                    gm, dst.ptr<int8_t>(), rows, cols, rowUp, rowDn, colL,
                    colR, op, mul, plus3);
            else
                sobelAmpInt<uint8_t, uint8_t>(
                    gm, dst.ptr<uint8_t>(), rows, cols, rowUp, rowDn, colL,
                    colR, op, mul, plus3);
        }
        else if (depth == CV_16S)
        {
            sobelAmpInt<int16_t, int16_t>(gm, dst.ptr<int16_t>(), rows, cols,
                                          rowUp, rowDn, colL, colR, op, mul,
                                          plus3);
        }
        else
        {
            if (xy)
                sobelAmpInt<uint16_t, int16_t>(
                    gm, dst.ptr<int16_t>(), rows, cols, rowUp, rowDn, colL,
                    colR, op, mul, plus3);
            else
                sobelAmpInt<uint16_t, uint16_t>(
                    gm, dst.ptr<uint16_t>(), rows, cols, rowUp, rowDn, colL,
                    colR, op, mul, plus3);
        }
        return out;
    }

    // ---- Size=3，非 byte：int2/uint2/real（语义见上方注释） ----
    if (depth != CV_8U)
    {
        const bool isFloat = (depth == CV_32F);
        PixelType outType;
        if (isFloat)
            outType = PixelType::Float;
        else if (xy)
            outType = PixelType::Int2; // uint2 的 'x'/'y' 输出也是 int2
        else
            outType = (depth == CV_16U) ? PixelType::UInt2
                                        : PixelType::Int2;
        Image out = Image::create(outType, cols, rows, false);
        cv::Mat& dst = out.plane0();
        if (isFloat)
        {
            sobelAmpReal(img, dst.ptr<float>(), rows, cols, rowUp, rowDn,
                         colL, colR, op);
        }
        else if (depth == CV_16S)
        {
            sobelAmpInt<int16_t, int16_t>(img, dst.ptr<int16_t>(), rows, cols,
                                          rowUp, rowDn, colL, colR, op, 1,
                                          true);
        }
        else
        {
            if (xy)
                sobelAmpInt<uint16_t, int16_t>(
                    img, dst.ptr<int16_t>(), rows, cols, rowUp, rowDn, colL,
                    colR, op, 1, true);
            else
                sobelAmpInt<uint16_t, uint16_t>(
                    img, dst.ptr<uint16_t>(), rows, cols, rowUp, rowDn, colL,
                    colR, op, 1, true);
        }
        return out;
    }

    const bool thin = isThinSum || isThinMax;

    // ---- 非 thin：可分两阶段（每个源行只做一次横向预计算） ----
    if (!thin)
    {
        const bool isInt1 = isX || isY;
        // 每个像素都会被写入：跳过零初始化（与 HALCON 的分配行为一致，
        // 也避免大图的页错误/清页开销）。
        Image out = Image::create(
            isInt1 ? PixelType::Int1 : PixelType::Byte, cols, rows, false);
        cv::Mat& dst = out.plane0();
        const int op = isX ? 0 : (isY ? 1 : 2);
        cv::parallel_for_(cv::Range(0, rows), [&](const cv::Range& range) {
            // 3 行 d/h 环形缓冲：源图每行只读取/预计算一次。
            int16_t* d3 = scratchBuf(0, (size_t)3 * cols);
            int16_t* h3 = scratchBuf(1, (size_t)3 * cols);
            int haveRow[3] = {-1, -1, -1};
            auto rowOf = [&](int m, int16_t*& d, int16_t*& h) {
                const int slot = m % 3;
                if (haveRow[slot] != m)
                {
                    prepareRowDH(img.ptr<uint8_t>(m), cols,
                                 d3 + (size_t)slot * cols,
                                 h3 + (size_t)slot * cols);
                    haveRow[slot] = m;
                }
                d = d3 + (size_t)slot * cols;
                h = h3 + (size_t)slot * cols;
            };
            for (int r = range.start; r < range.end; ++r)
            {
                int16_t *dUp, *hUp, *dMid, *hMid, *dDn, *hDn;
                rowOf(rowUp[(size_t)r], dUp, hUp);
                rowOf(r, dMid, hMid);
                rowOf(rowDn[(size_t)r], dDn, hDn);
                if (isSumSqrt)
                {
                    uint8_t* o = dst.ptr<uint8_t>(r);
#if defined(__AVX2__)
                    // 浮点 sqrt + 截断（与 HALCON 的 SIMD 路径一致；
                    // gx²+gy² ≤ 2·2040² 在 float 中可精确表示）。
                    int c = 0;
                    const __m256 half = _mm256_set1_ps(0.5f);
                    for (; c + 16 <= cols; c += 16)
                    {
                        const __m256i gxi = _mm256_add_epi16(
                            _mm256_add_epi16(
                                _mm256_loadu_si256((const __m256i*)(dUp + c)),
                                _mm256_slli_epi16(
                                    _mm256_loadu_si256(
                                        (const __m256i*)(dMid + c)),
                                    1)),
                            _mm256_loadu_si256((const __m256i*)(dDn + c)));
                        const __m256i gyi = _mm256_sub_epi16(
                            _mm256_loadu_si256((const __m256i*)(hDn + c)),
                            _mm256_loadu_si256((const __m256i*)(hUp + c)));
                        // gx²+gy² 用 pmaddwd 精确计算：交错 (gx,gy) 后
                        // madd 得到每像素 int32 的和（|gx|,|gy|≤1020，
                        // 平方和 <2^31），比 4 次 int→float 转换 + 4 次
                        // float 乘法更快。
                        const __m256i pairsLo = _mm256_unpacklo_epi16(gxi, gyi);
                        const __m256i pairsHi = _mm256_unpackhi_epi16(gxi, gyi);
                        const __m256i sqLo = _mm256_madd_epi16(pairsLo, pairsLo);
                        const __m256i sqHi = _mm256_madd_epi16(pairsHi, pairsHi);
                        const __m256 s0 =
                            _mm256_sqrt_ps(_mm256_cvtepi32_ps(sqLo));
                        const __m256 s1 =
                            _mm256_sqrt_ps(_mm256_cvtepi32_ps(sqHi));
                        // HALCON：先对 hypot 四舍五入，再 >>2（反编译
                        // IPSobel.c 的 (int)(sqrt(v)+0.5)，随后右移）。
                        __m256i v0 = _mm256_srai_epi32(
                            _mm256_cvttps_epi32(_mm256_add_ps(s0, half)), 2);
                        __m256i v1 = _mm256_srai_epi32(
                            _mm256_cvttps_epi32(_mm256_add_ps(s1, half)), 2);
                        v0 = _mm256_max_epi32(v0, _mm256_setzero_si256());
                        v1 = _mm256_max_epi32(v1, _mm256_setzero_si256());
                        v0 = _mm256_min_epi32(v0, _mm256_set1_epi32(255));
                        v1 = _mm256_min_epi32(v1, _mm256_set1_epi32(255));
                        // sqLo 的 lane 顺序为 [p0..p3 | p8..p11]，
                        // sqHi 为 [p4..p7 | p12..p15]；packs 后每个
                        // 128 位 lane 恰好是顺序的 8 个像素，无需 permute。
                        const __m256i p16 = _mm256_packs_epi32(v0, v1);
                        const __m128i p8 = _mm_packus_epi16(
                            _mm256_castsi256_si128(p16),
                            _mm256_extracti128_si256(p16, 1));
                        _mm_storeu_si128((__m128i*)(o + c), p8);
                    }
                    for (; c < cols; ++c)
                    {
                        const float gxv = (float)((int)dUp[c] + 2 * (int)dMid[c] +
                                                  (int)dDn[c]);
                        const float gyv = (float)((int)hDn[c] - (int)hUp[c]);
                        o[c] = (uint8_t)clampI(
                            (int)(std::sqrt(gxv * gxv + gyv * gyv) + 0.5f) >> 2,
                            0, 255);
                    }
#else
                    for (int c = 0; c < cols; ++c)
                    {
                        const int gxv = (int)dUp[c] + 2 * (int)dMid[c] +
                                        (int)dDn[c];
                        const int gyv = (int)hDn[c] - (int)hUp[c];
                        const double gxd = gxv, gyd = gyv;
                        o[c] = (uint8_t)clampI(
                            (int)(std::sqrt(gxd * gxd + gyd * gyd) + 0.5) >> 2,
                            0, 255);
                    }
#endif
                    continue;
                }
                if (isInt1)
                {
                    int8_t* o = dst.ptr<int8_t>(r);
#if defined(__AVX2__)
                    int c = 0;
                    for (; c + 16 <= cols; c += 16)
                    {
                        const __m256i gx = _mm256_add_epi16(
                            _mm256_add_epi16(
                                _mm256_loadu_si256((const __m256i*)(dUp + c)),
                                _mm256_slli_epi16(
                                    _mm256_loadu_si256(
                                        (const __m256i*)(dMid + c)),
                                    1)),
                            _mm256_loadu_si256((const __m256i*)(dDn + c)));
                        const __m256i gy = _mm256_sub_epi16(
                            _mm256_loadu_si256((const __m256i*)(hDn + c)),
                            _mm256_loadu_si256((const __m256i*)(hUp + c)));
                        const __m256i v = _mm256_srai_epi16(
                            op == 0 ? gx : gy, 2);
                        const __m128i lo = _mm256_castsi256_si128(v);
                        const __m128i hi = _mm256_extracti128_si256(v, 1);
                        _mm_storeu_si128((__m128i*)(o + c),
                                         _mm_packs_epi16(lo, hi));
                    }
                    for (; c < cols; ++c)
                    {
                        const int gxv = (int)dUp[c] + 2 * (int)dMid[c] +
                                        (int)dDn[c];
                        const int gyv = (int)hDn[c] - (int)hUp[c];
                        o[c] = (int8_t)clampI(
                            (op == 0 ? gxv : gyv) >> 2, -128, 127);
                    }
#else
                    for (int c = 0; c < cols; ++c)
                    {
                        const int gxv = (int)dUp[c] + 2 * (int)dMid[c] +
                                        (int)dDn[c];
                        const int gyv = (int)hDn[c] - (int)hUp[c];
                        o[c] = (int8_t)clampI(
                            (op == 0 ? gxv : gyv) >> 2, -128, 127);
                    }
#endif
                }
                else // sum_abs
                {
                    uint8_t* o = dst.ptr<uint8_t>(r);
#if defined(__AVX2__)
                    int c = 0;
                    for (; c + 16 <= cols; c += 16)
                    {
                        const __m256i gx = _mm256_add_epi16(
                            _mm256_add_epi16(
                                _mm256_loadu_si256((const __m256i*)(dUp + c)),
                                _mm256_slli_epi16(
                                    _mm256_loadu_si256(
                                        (const __m256i*)(dMid + c)),
                                    1)),
                            _mm256_loadu_si256((const __m256i*)(dDn + c)));
                        const __m256i gy = _mm256_sub_epi16(
                            _mm256_loadu_si256((const __m256i*)(hDn + c)),
                            _mm256_loadu_si256((const __m256i*)(hUp + c)));
                        __m256i v = _mm256_add_epi16(_mm256_abs_epi16(gx),
                                                     _mm256_abs_epi16(gy));
                        v = _mm256_srli_epi16(v, 2);
                        const __m128i lo = _mm256_castsi256_si128(v);
                        const __m128i hi = _mm256_extracti128_si256(v, 1);
                        _mm_storeu_si128((__m128i*)(o + c),
                                         _mm_packus_epi16(lo, hi));
                    }
                    for (; c < cols; ++c)
                    {
                        const int gxv = (int)dUp[c] + 2 * (int)dMid[c] +
                                        (int)dDn[c];
                        const int gyv = (int)hDn[c] - (int)hUp[c];
                        o[c] = (uint8_t)clampI(
                            (std::abs(gxv) + std::abs(gyv)) >> 2, 0, 255);
                    }
#else
                    for (int c = 0; c < cols; ++c)
                    {
                        const int gxv = (int)dUp[c] + 2 * (int)dMid[c] +
                                        (int)dDn[c];
                        const int gyv = (int)hDn[c] - (int)hUp[c];
                        o[c] = (uint8_t)clampI(
                            (std::abs(gxv) + std::abs(gyv)) >> 2, 0, 255);
                    }
#endif
                }
            }
        });
        return out;
    }

    // ---- thin_*：按行带融合（每线程维护 3 行 gx/gy 环形缓冲） ----
    Image out = Image::create(PixelType::Byte, cols, rows, false);
    cv::Mat& dst = out.plane0();
    cv::parallel_for_(cv::Range(0, rows), [&](const cv::Range& range) {
        int16_t* gx3 = scratchBuf(2, (size_t)3 * cols);
        int16_t* gy3 = scratchBuf(3, (size_t)3 * cols);
        int16_t* d3 = scratchBuf(0, (size_t)3 * cols);
        int16_t* h3 = scratchBuf(1, (size_t)3 * cols);
        int slotRow[3] = {-1, -1, -1};
        int dRow[3] = {-1, -1, -1};
        auto prepRow = [&](int m, int16_t*& d, int16_t*& h) {
            const int s = m % 3;
            if (dRow[s] != m)
            {
                prepareRowDH(img.ptr<uint8_t>(m), cols,
                             d3 + (size_t)s * cols,
                             h3 + (size_t)s * cols);
                dRow[s] = m;
            }
            d = d3 + (size_t)s * cols;
            h = h3 + (size_t)s * cols;
        };
        auto fillRow = [&](int rr, int slot) {
            int16_t *dU, *hU, *dM, *hM, *dN, *hN;
            prepRow(rowUp[(size_t)rr], dU, hU);
            prepRow(rr, dM, hM);
            prepRow(rowDn[(size_t)rr], dN, hN);
            int16_t* gxr = gx3 + (size_t)slot * cols;
            int16_t* gyr = gy3 + (size_t)slot * cols;
#if defined(__AVX2__)
            int c = 0;
            for (; c + 16 <= cols; c += 16)
            {
                const __m256i gx = _mm256_add_epi16(
                    _mm256_add_epi16(
                        _mm256_loadu_si256((const __m256i*)(dU + c)),
                        _mm256_slli_epi16(
                            _mm256_loadu_si256((const __m256i*)(dM + c)), 1)),
                    _mm256_loadu_si256((const __m256i*)(dN + c)));
                const __m256i gy = _mm256_sub_epi16(
                    _mm256_loadu_si256((const __m256i*)(hN + c)),
                    _mm256_loadu_si256((const __m256i*)(hU + c)));
                _mm256_storeu_si256((__m256i*)(gxr + c), gx);
                _mm256_storeu_si256((__m256i*)(gyr + c), gy);
            }
            for (; c < cols; ++c)
            {
                gxr[c] = (int16_t)((int)dU[c] + 2 * (int)dM[c] + (int)dN[c]);
                gyr[c] = (int16_t)((int)hN[c] - (int)hU[c]);
            }
#else
            for (int c = 0; c < cols; ++c)
            {
                gxr[c] = (int16_t)((int)dU[c] + 2 * (int)dM[c] + (int)dN[c]);
                gyr[c] = (int16_t)((int)hN[c] - (int)hU[c]);
            }
#endif
        };
        auto rowPtr = [&](int rr, int16_t* buf) -> int16_t* {
            const int s = rr % 3;
            if (slotRow[s] != rr)
            {
                fillRow(rr, s);
                slotRow[s] = rr;
            }
            return buf + (size_t)s * cols;
        };
        for (int r = range.start; r < range.end; ++r)
        {
            const int ru = rowUp[(size_t)r];
            const int rd = rowDn[(size_t)r];
            const int16_t* gxr = rowPtr(r, gx3);
            const int16_t* gyr = rowPtr(r, gy3);
            const int16_t* gxu = rowPtr(ru, gx3);
            const int16_t* gxd = rowPtr(rd, gx3);
            const int16_t* gyu = rowPtr(ru, gy3);
            const int16_t* gyd = rowPtr(rd, gy3);
            uint8_t* o = dst.ptr<uint8_t>(r);
            int c = 0;
            if (r != rows - 1)
            {
#if defined(__AVX2__)
                // 内部列 16 个一组：可分 NMS 的 SIMD 版本。
                const __m256i zero = _mm256_setzero_si256();
                for (; c + 16 <= cols - 1; c += 16)
                {
                    const __m256i a =
                        _mm256_abs_epi16(_mm256_loadu_si256(
                            (const __m256i*)(gxr + c)));
                    const __m256i b =
                        _mm256_abs_epi16(_mm256_loadu_si256(
                            (const __m256i*)(gyr + c)));
                    const __m256i aL =
                        _mm256_abs_epi16(_mm256_loadu_si256(
                            (const __m256i*)(gxr + c - 1)));
                    const __m256i aR =
                        _mm256_abs_epi16(_mm256_loadu_si256(
                            (const __m256i*)(gxr + c + 1)));
                    const __m256i bU =
                        _mm256_abs_epi16(_mm256_loadu_si256(
                            (const __m256i*)(gyu + c)));
                    const __m256i bD =
                        _mm256_abs_epi16(_mm256_loadu_si256(
                            (const __m256i*)(gyd + c)));
                    const __m256i violX = _mm256_or_si256(
                        _mm256_cmpgt_epi16(aL, a), _mm256_cmpgt_epi16(aR, a));
                    const __m256i violY = _mm256_or_si256(
                        _mm256_cmpgt_epi16(bU, b), _mm256_cmpgt_epi16(bD, b));
                    const __m256i gxMax = _mm256_cmpeq_epi16(violX, zero);
                    const __m256i gyMax = _mm256_cmpeq_epi16(violY, zero);
                    const __m256i both =
                        isThinSum ? _mm256_add_epi16(a, b)
                                  : _mm256_max_epi16(a, b);
                    const __m256i vA = _mm256_blendv_epi8(both, a, violY);
                    const __m256i vB = _mm256_blendv_epi8(zero, b, gyMax);
                    __m256i v = _mm256_blendv_epi8(vB, vA, gxMax);
                    v = _mm256_srli_epi16(v, 2);
                    const __m128i lo = _mm256_castsi256_si128(v);
                    const __m128i hi = _mm256_extracti128_si256(v, 1);
                    _mm_storeu_si128((__m128i*)(o + c), _mm_packus_epi16(lo, hi));
                }
#endif
                for (; c < cols - 1; ++c)
                {
                    const int a = std::abs((int)gxr[c]);
                    const int b = std::abs((int)gyr[c]);
                    const int cL = colL[(size_t)c], cR = colR[(size_t)c];
                    const bool gxMax =
                        !(a < std::abs((int)gxr[cL]) ||
                          a < std::abs((int)gxr[cR]));
                    const bool gyMax =
                        !(b < std::abs((int)gyu[c]) ||
                          b < std::abs((int)gyd[c]));
                    int v;
                    if (!gxMax)
                        v = gyMax ? (b >> 2) : 0;
                    else if (!gyMax)
                        v = a >> 2;
                    else
                        v = (isThinSum ? (a + b) : (a > b ? a : b)) >> 2;
                    o[c] = (uint8_t)clampI(v, 0, 255);
                }
                // 首列/末列（镜像邻域）
                o[0] = 0;
                o[cols - 1] = 0;
                for (int cc : {0, cols - 1})
                {
                    const int a = std::abs((int)gxr[cc]);
                    const int b = std::abs((int)gyr[cc]);
                    const int cL = colL[(size_t)cc], cR = colR[(size_t)cc];
                    const bool gxMax =
                        !(a < std::abs((int)gxr[cL]) ||
                          a < std::abs((int)gxr[cR]));
                    const bool gyMax =
                        !(b < std::abs((int)gyu[cc]) ||
                          b < std::abs((int)gyd[cc]));
                    int v;
                    if (!gxMax)
                        v = gyMax ? (b >> 2) : 0;
                    else if (!gyMax)
                        v = a >> 2;
                    else
                        v = (isThinSum ? (a + b) : (a > b ? a : b)) >> 2;
                    o[cc] = (uint8_t)clampI(v, 0, 255);
                }
            }
            else
            {
                // HALCON 的最后一行不做细化（RLE worker 的越界读使两侧
                // 比较都会通过），输出未细化的幅值。
                for (; c < cols; ++c)
                {
                    const int a = std::abs((int)gxr[c]);
                    const int b = std::abs((int)gyr[c]);
                    const int v =
                        (isThinSum ? (a + b) : (a > b ? a : b)) >> 2;
                    o[c] = (uint8_t)clampI(v, 0, 255);
                }
            }
        }
    });
    return out;
    return out;
}

} // namespace hv
