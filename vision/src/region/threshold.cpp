#include "threshold.h"

#include "region_primitives.h"

#include <cmath>
#if defined(_M_X64) || defined(__SSE2__)
#include <emmintrin.h>
#include <intrin.h>
#endif
#include <cstdint>
#include <limits>
#include <stdexcept>

namespace hv {

namespace {

// HALCON 的双精度边界转换：NaN 在 MSVC 下转成 INT_MIN，从而落进
// “Min<0”错误分支（与探针 byte[nan,nan] → 3100 一致）。
int64_t truncClamp(double v, double lo, double hi)
{
    if (std::isnan(v))
        return std::numeric_limits<int64_t>::min();
    v = std::max(v, lo);
    v = std::min(v, hi);
    return int64_t(v);
}

struct IntBounds
{
    int64_t lo, hi;
};

void requireOrder(const IntBounds& b)
{
    if (b.lo > b.hi)
        throw std::invalid_argument("threshold: MinGray > MaxGray");
}

IntBounds byteBounds(double minGray, double maxGray)
{
    const IntBounds b{truncClamp(minGray, 0.0, 2147483647.0),
                      truncClamp(maxGray, -2147483648.0, 255.0)};
    if (b.lo < 0 || b.hi > 255)
        throw std::invalid_argument("threshold: byte bounds out of range");
    requireOrder(b);
    return b;
}

IntBounds int1Bounds(double minGray, double maxGray)
{
    const IntBounds b{truncClamp(minGray, -128.0, 2147483647.0),
                      truncClamp(maxGray, -2147483648.0, 127.0)};
    if (b.lo < -128 || b.hi > 127)
        throw std::invalid_argument("threshold: int1 bounds out of range");
    requireOrder(b);
    return b;
}

IntBounds int2Bounds(double minGray, double maxGray)
{
    const IntBounds b{truncClamp(minGray, -32768.0, 2147483647.0),
                      truncClamp(maxGray, -2147483648.0, 32767.0)};
    if (b.lo < -32768 || b.hi > 32767)
        throw std::invalid_argument("threshold: int2 bounds out of range");
    requireOrder(b);
    return b;
}

IntBounds uint2Bounds(double minGray, double maxGray)
{
    const IntBounds b{truncClamp(minGray, 0.0, 2147483647.0),
                      truncClamp(maxGray, -2147483648.0, 65535.0)};
    if (b.lo < 0 || b.hi > 65535)
        throw std::invalid_argument("threshold: uint2 bounds out of range");
    requireOrder(b);
    return b;
}

IntBounds int4Bounds(double minGray, double maxGray)
{
    const IntBounds b{truncClamp(minGray, -2147483648.0, 2147483647.0),
                      truncClamp(maxGray, -2147483648.0, 2147483647.0)};
    requireOrder(b);
    return b;
}

template <typename T>
Region scanPlane(const cv::Mat& mat, T lo, T hi)
{
    // 用 OpenCV 的 SIMD 比较生成掩膜，再把掩膜转成游程。只取第 0 通道
    // （HALCON threshold 在多通道图像上也只看 ch0）。
    //
    // byte/int1 不走这里：见下面的 thresholdRuns（HALCON IPBRLThresh 直译）。
    // 2026-11-15 试过“融合直扫”（不建掩膜，两遍直接读灰度产 run）：
    // 同进程 A/B 在 bench_vision 的 2048² 输入上 fused=7.05 ms、本路径
    // 6.45 ms——掩膜刚写完还在 L3，第二遍读掩膜比冷读灰度更快，已放弃。
    // 最终按 HALCON 的 AVX2/SSE 内核改成“单遍掩码→位图→64 位 bsf 配对”。
    const int baseType = CV_MAKETYPE(mat.depth(), 1);
    cv::Mat ch0(mat.rows, mat.cols, baseType, mat.data, mat.step);
    cv::Mat mask;
    cv::inRange(ch0, cv::Scalar(lo), cv::Scalar(hi), mask);
    return Region::fromMask(mask);
}

// ---------------------------------------------------------------------
// HALCON IPBRLThresh 的快速路径直译（byte/int1）。
//
// 反编译依据（halcon.dll 20.11）：
//   · 入口 IPBRLThresh @RVA 0x2997F20 按 CPU 特性分派：
//     stride>=32 → sub_1829C6C80（AVX2，@0x29C6C80），
//     stride>=16 → sub_1829C2700（SSE），否则标量 sub_182999000；
//   · AVX2 内核（sub_1829C79A0）每 32 像素用
//       vpmaxub(lo,v) / vpminub(hi,v) / vpcmpeqb ×2 / vpand / vpmovmskb
//     得到 32 位前景掩码（即 lo<=v && v<=hi，无查表、无中间掩膜）；
//   · 掩码攒成 64 位后，用 _BitScanForward64 在“前景/背景”两个掩码上
//     两两配对直接写 run（跨 64 位组用 carry 标志延续）；
//   · 输出容量上界 ceil(width/2)*height，HALCON 用 HXAllocRLNumLocal
//     一次分配，之后不再扩容。
//
// 本实现：SSE2 的 max/min/eq 出 16 位掩码（4 段拼 64 位），其余同构。
// 与旧路径（inRange + fromMask）逐 run 一致（bench_threshold 校验）。
inline unsigned mask16u(const uint8_t* p, __m128i lo, __m128i hi)
{
    const __m128i v = _mm_loadu_si128((const __m128i*)p);
    // lo <= v <= hi：
    //   min(lo,v)==lo ⟺ v>=lo；max(hi,v)==hi ⟺ v<=hi（HALCON AVX2 同款）。
    const __m128i geLo = _mm_cmpeq_epi8(lo, _mm_min_epu8(lo, v));
    const __m128i leHi = _mm_cmpeq_epi8(hi, _mm_max_epu8(hi, v));
    return unsigned(_mm_movemask_epi8(_mm_and_si128(geLo, leHi))) & 0xFFFFu;
}

// int1（有符号 8 位）：8 位有符号比较，lo/hi 已在 [-128,127]。
inline unsigned mask16s(const uint8_t* p, __m128i lo, __m128i hi)
{
    const __m128i v = _mm_loadu_si128((const __m128i*)p);
    const __m128i ones = _mm_set1_epi8(char(-1));
    const __m128i geLo = _mm_xor_si128(_mm_cmplt_epi8(v, lo), ones);
    const __m128i leHi = _mm_xor_si128(_mm_cmplt_epi8(hi, v), ones);
    return unsigned(_mm_movemask_epi8(_mm_and_si128(geLo, leHi))) & 0xFFFFu;
}

template <typename T, bool IsUnsigned>
Region thresholdRuns(const cv::Mat& mat, int lo, int hi)
{
    const int baseType = CV_MAKETYPE(mat.depth(), 1);
    cv::Mat ch0(mat.rows, mat.cols, baseType, mat.data, mat.step);
    const int width = ch0.cols;
    const int height = ch0.rows;
    if (width <= 0 || height <= 0)
        return Region();
    if (width > kMaxDim || height > kMaxDim)
        throw std::out_of_range("hv: threshold exceeds HALCON XL MAX_FORMAT");
    const uint8_t* base = ch0.data;
    const size_t stride = ch0.step;

    // 一行最多 ceil(width/2) 条 run（run 之间至少隔 1 个背景像素）。
    // HALCON 用这个上界一次分配（HXAllocRLNumLocal）；超大图封顶，
    // 超出时 vector 自然扩容。
    size_t cap = (size_t(width) + 1) / 2 * size_t(height);
    const size_t kMaxCap = size_t(1) << 22; // 4.2M 条 = 50 MB
    if (cap > kMaxCap)
        cap = kMaxCap;

    std::vector<Run> out;
    out.reserve(cap);
    // 注意：reserve 后不能写 data() 再 resize（resize 会默认构造并覆盖
    // 成 ce=-1）；统一 emplace_back + 写字段。
    const auto openRun = [&out](int row, int cb) {
        out.emplace_back();
        Run& q = out.back();
        q.row = row;
        q.cb = cb;
    };
    const auto closeRun = [&out](int ce) { out.back().ce = ce; };

    const auto inRange1 = [lo, hi](int v) -> bool {
        return IsUnsigned ? (unsigned(v - lo) <= unsigned(hi - lo))
                          : (v >= lo && v <= hi);
    };

    // 每行前景位图（HALCON 的 v205 行缓冲）：w/8 字节，2048 宽仅 256 B，
    // 常驻 L1；掩码阶段与产 run 阶段分开，各自循环更紧凑。
    const size_t words = (size_t(width) + 63) / 64;
    std::vector<uint64_t> rowMask(words + 1);

#if defined(_M_X64) || defined(__SSE2__)
    const __m128i sLo = _mm_set1_epi8(char(lo));
    const __m128i sHi = _mm_set1_epi8(char(hi));
#endif

    for (int r = 0; r < height; ++r)
    {
        const uint8_t* p = base + size_t(r) * stride;
        // ---- 阶段 1：本行 64 位前景掩码
        size_t wn = 0;
        int c = 0;
#if defined(_M_X64) || defined(__SSE2__)
        for (; c + 64 <= width; c += 64, ++wn)
        {
            uint64_t m = 0;
            for (int k = 0; k < 4; ++k)
            {
                const unsigned part =
                    IsUnsigned ? mask16u(p + c + 16 * k, sLo, sHi)
                               : mask16s(p + c + 16 * k, sLo, sHi);
                m |= uint64_t(part) << (16 * k);
            }
            rowMask[wn] = m;
        }
#endif
        if (c < width)
        {
            uint64_t m = 0;
            const T* tp = reinterpret_cast<const T*>(p);
            for (int x = 0; c + x < width; ++x)
                if (inRange1(int(tp[c + x])))
                    m |= uint64_t(1) << x;
            rowMask[wn++] = m;
        }

        // ---- 阶段 2：位图 → run（每 64 位 2 次 bsf 配对，跨字用 carry）
        int openCb = -1;
        for (size_t k = 0; k < wn; ++k)
        {
            const int baseC = int(k) * 64;
            const uint64_t w = rowMask[k];
            if (openCb >= 0 && !(w & 1u))
            {
                closeRun(baseC - 1);
                openCb = -1;
            }
            uint64_t rem = w;
            while (rem)
            {
                unsigned long s = 0;
                _BitScanForward64(&s, rem);
                const uint64_t bgAfter = ~(rem >> s);
                unsigned long len = 0;
                if (bgAfter == 0)
                    len = 64 - s; // 全 1：延伸到字末（bsf(0) 索引未定义）
                else
                    _BitScanForward64(&len, bgAfter);
                const int start = baseC + int(s);
                if (openCb < 0)
                {
                    openCb = start;
                    openRun(r, start);
                }
                if (s + len >= 64)
                    break; // 贯穿到字末：留到下一字闭合
                closeRun(start + int(len) - 1);
                openCb = -1;
                rem &= ~(((uint64_t(1) << (s + len)) - 1));
            }
        }
        if (openCb >= 0)
            closeRun(width - 1);
    }
    return Region(std::move(out), true);
}

} // namespace

Region threshold(const Image& image, double minGray, double maxGray,
                 const Region* domain)
{
    if (image.empty())
        return Region();
    const cv::Mat& mat = image.plane0();

    Region out;
    switch (image.type())
    {
    case PixelType::Byte:
    case PixelType::Direction:
    case PixelType::Cyclic:
    {
        const IntBounds b = byteBounds(minGray, maxGray);
        out = thresholdRuns<uint8_t, true>(mat, int(b.lo), int(b.hi));
        break;
    }
    case PixelType::Int1:
    {
        const IntBounds b = int1Bounds(minGray, maxGray);
        out = thresholdRuns<int8_t, false>(mat, int(b.lo), int(b.hi));
        break;
    }
    case PixelType::Int2:
    {
        const IntBounds b = int2Bounds(minGray, maxGray);
        out = scanPlane<int16_t>(mat, int16_t(b.lo), int16_t(b.hi));
        break;
    }
    case PixelType::UInt2:
    {
        const IntBounds b = uint2Bounds(minGray, maxGray);
        out = scanPlane<uint16_t>(mat, uint16_t(b.lo), uint16_t(b.hi));
        break;
    }
    case PixelType::Int4:
    {
        const IntBounds b = int4Bounds(minGray, maxGray);
        out = scanPlane<int32_t>(mat, int32_t(b.lo), int32_t(b.hi));
        break;
    }
    case PixelType::Float:
    {
        const float lo = float(minGray);
        const float hi = float(maxGray);
        if (std::isnan(lo) || std::isnan(hi))
            return Region();
        if (!(lo <= hi) || (std::isinf(lo) && lo < 0.0f && lo == hi))
            throw std::invalid_argument(
                "threshold: invalid real threshold");
        out = scanPlane<float>(mat, lo, hi);
        break;
    }
    default:
        throw std::invalid_argument(
            "threshold: unsupported pixel type (complex/vector_field/int8)");
    }

    if (domain && !domain->runs().empty())
        out = intersectRegion(out, *domain);
    return out;
}

} // namespace hv
