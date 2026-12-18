#include "image_filters2.h"

#include <opencv2/imgproc.hpp>

#if defined(_M_X64) || defined(__SSE2__)
#include <emmintrin.h>
#endif

#if defined(__AVX2__)
#include <immintrin.h>
// HALCON 20.11 IPBMedian5x5AVX2 的 25 输入中值网络（32 像素/块）。
#include "median25_avx2.inc"
#define HV_MEDIAN_AVX2 1
#endif

#include <algorithm>
#include <cmath>
#include <cstring>
#include <stdexcept>
#include <vector>

namespace hv {

namespace {

cv::Mat toFloat(const Image& src)
{
    cv::Mat out(src.height(), src.width(), CV_32F);
    for (int r = 0; r < src.height(); ++r)
    {
        float* d = out.ptr<float>(r);
        switch (src.type())
        {
        case PixelType::Byte:
        {
            const unsigned char* s = src.rowPtr<unsigned char>(r);
            for (int c = 0; c < src.width(); ++c)
                d[c] = s[c];
            break;
        }
        case PixelType::UInt2:
        {
            const uint16_t* s = src.rowPtr<uint16_t>(r);
            for (int c = 0; c < src.width(); ++c)
                d[c] = s[c];
            break;
        }
        case PixelType::Int2:
        {
            const int16_t* s = src.rowPtr<int16_t>(r);
            for (int c = 0; c < src.width(); ++c)
                d[c] = s[c];
            break;
        }
        case PixelType::Float:
            std::copy(src.rowPtr<float>(r), src.rowPtr<float>(r) + src.width(),
                      d);
            break;
        default:
            throw std::invalid_argument("unsupported image type");
        }
    }
    return out;
}

int reflectIndex(int i, int n)
{
    if (n <= 1)
        return 0;
    while (i < 0 || i >= n)
    {
        if (i < 0)
            i = -i;
        else
            i = 2 * n - 2 - i;
    }
    return i;
}

int marginIndex(int i, int n, const std::string& margin)
{
    if (margin == "mirrored")
        return reflectIndex(i, n);
    if (margin == "cyclic")
        return ((i % n) + n) % n;
    return std::max(0, std::min(n - 1, i)); // continued
}

enum class MarginMode
{
    Mirrored,
    Cyclic,
    Continued
};

MarginMode toMarginMode(const std::string& margin)
{
    if (margin == "mirrored")
        return MarginMode::Mirrored;
    if (margin == "cyclic")
        return MarginMode::Cyclic;
    return MarginMode::Continued;
}

// 与 marginIndex 相同，但用枚举避免每像素字符串比较。
inline int marginIndexM(int i, int n, MarginMode mode)
{
    if ((unsigned)i < (unsigned)n)
        return i;
    switch (mode)
    {
    case MarginMode::Mirrored:
        return reflectIndex(i, n);
    case MarginMode::Cyclic:
        return ((i % n) + n) % n;
    default:
        return std::max(0, std::min(n - 1, i));
    }
}

// 通用 byte 中值：256 桶滑窗直方图 + 中值桶指针增量移动（HALCON IPRank 思路）。
// 每右移一列，窗口每一行的左端移出、右端移入，O(窗口行数)/像素。
Image medianByteHistogram(const Image& src,
                          const std::vector<std::pair<int, int>>& offsets,
                          MarginMode mode)
{
    const int W = src.width(), H = src.height();
    Image out = Image::create(PixelType::Byte, W, H, false);

    struct Span
    {
        int dy, lo, hi;
    };
    std::vector<Span> spans;
    int total = 0;
    for (size_t i = 0; i < offsets.size();)
    {
        const int dy = offsets[i].first;
        int lo = offsets[i].second, hi = lo;
        size_t j = i + 1;
        for (; j < offsets.size() && offsets[j].first == dy; ++j)
        {
            lo = std::min(lo, offsets[j].second);
            hi = std::max(hi, offsets[j].second);
        }
        spans.push_back({dy, lo, hi});
        total += hi - lo + 1;
        i = j;
    }
    const int target = total / 2;
    const int nSpans = (int)spans.size();
    std::vector<const unsigned char*> rowPtrs((size_t)nSpans);
    unsigned hist[256];

    for (int r = 0; r < H; ++r)
    {
        for (int s = 0; s < nSpans; ++s)
            rowPtrs[(size_t)s] = src.rowPtr<unsigned char>(
                marginIndexM(r + spans[(size_t)s].dy, H, mode));

        std::memset(hist, 0, sizeof(hist));
        for (int s = 0; s < nSpans; ++s)
        {
            const unsigned char* row = rowPtrs[(size_t)s];
            const int lo = spans[(size_t)s].lo, hi = spans[(size_t)s].hi;
            for (int dx = lo; dx <= hi; ++dx)
                ++hist[row[marginIndexM(dx, W, mode)]];
        }
        int median = 0, below = 0;
        while (median < 255 && below + (int)hist[median] <= target)
        {
            below += (int)hist[median];
            ++median;
        }

        unsigned char* d = out.rowPtr<unsigned char>(r);
        for (int c = 0; c < W; ++c)
        {
            d[c] = (unsigned char)median;
            if (c + 1 == W)
                break;
            for (int s = 0; s < nSpans; ++s)
            {
                const unsigned char* row = rowPtrs[(size_t)s];
                const unsigned char ov =
                    row[marginIndexM(c + spans[(size_t)s].lo, W, mode)];
                const unsigned char nv =
                    row[marginIndexM(c + 1 + spans[(size_t)s].hi, W, mode)];
                --hist[ov];
                if (ov < median)
                    --below;
                ++hist[nv];
                if (nv < median)
                    ++below;
            }
            while (below > target)
            {
                --median;
                below -= (int)hist[median];
            }
            while (below + (int)hist[median] <= target)
            {
                below += (int)hist[median];
                ++median;
            }
        }
    }
    return out;
}

#if defined(HV_MEDIAN_AVX2)

// 32 像素/块的字节比较交换宏（无符号）。
#define HV_MM(a, b)                                  \
    do                                               \
    {                                                \
        const __m256i hv_lo_ = _mm256_min_epu8((a), (b)); \
        const __m256i hv_hi_ = _mm256_max_epu8((a), (b)); \
        (a) = hv_lo_;                                \
        (b) = hv_hi_;                                \
    } while (0)

// 3x3 byte 中值：19 组比较器（与 OpenCV 3x3 medianBlur 同网络），32 像素/块。
inline void median9x32(const unsigned char* r0, const unsigned char* r1,
                       const unsigned char* r2, int c, unsigned char* dst)
{
    __m256i p0 = _mm256_loadu_si256((const __m256i*)(r0 + c - 1));
    __m256i p1 = _mm256_loadu_si256((const __m256i*)(r0 + c));
    __m256i p2 = _mm256_loadu_si256((const __m256i*)(r0 + c + 1));
    __m256i p3 = _mm256_loadu_si256((const __m256i*)(r1 + c - 1));
    __m256i p4 = _mm256_loadu_si256((const __m256i*)(r1 + c));
    __m256i p5 = _mm256_loadu_si256((const __m256i*)(r1 + c + 1));
    __m256i p6 = _mm256_loadu_si256((const __m256i*)(r2 + c - 1));
    __m256i p7 = _mm256_loadu_si256((const __m256i*)(r2 + c));
    __m256i p8 = _mm256_loadu_si256((const __m256i*)(r2 + c + 1));
    HV_MM(p1, p2);
    HV_MM(p4, p5);
    HV_MM(p7, p8);
    HV_MM(p0, p1);
    HV_MM(p3, p4);
    HV_MM(p6, p7);
    HV_MM(p1, p2);
    HV_MM(p4, p5);
    HV_MM(p7, p8);
    HV_MM(p0, p3);
    HV_MM(p5, p8);
    HV_MM(p4, p7);
    HV_MM(p3, p6);
    HV_MM(p1, p4);
    HV_MM(p2, p5);
    HV_MM(p4, p7);
    HV_MM(p4, p2);
    HV_MM(p6, p4);
    HV_MM(p4, p2);
    _mm256_storeu_si256((__m256i*)dst, p4);
}

// circle r=1（5 点十字）中值：7 组比较器，32 像素/块。
// a,b,c,d 先排成 a<=b<=c<=d，结果 = clamp(e, b, c)。
inline void median5x32(const unsigned char* up, const unsigned char* mid,
                       const unsigned char* down, int c, unsigned char* dst)
{
    __m256i a = _mm256_loadu_si256((const __m256i*)(mid + c - 1));
    __m256i b = _mm256_loadu_si256((const __m256i*)(up + c));
    __m256i d = _mm256_loadu_si256((const __m256i*)(mid + c));
    __m256i e = _mm256_loadu_si256((const __m256i*)(mid + c + 1));
    __m256i f = _mm256_loadu_si256((const __m256i*)(down + c));
    HV_MM(a, b);
    HV_MM(d, e);
    HV_MM(a, d);
    HV_MM(b, e);
    HV_MM(b, d);
    HV_MM(b, f);
    HV_MM(f, d);
    _mm256_storeu_si256((__m256i*)dst, f);
}

#undef HV_MM

// 通用块调度（r=1/2 的 AVX2 内核）：每块 32 像素。
// 边框不拷贝整图：首/末块（及可能的补齐块）用 5x36 字节条带按 Margin 映射，
// 中间块直接读源行；W<32 时写到栈临时区再拷回 W 字节。
template <typename Kernel>
Image medianBlockByte(const Image& src, MarginMode mode, Kernel kernel)
{
    const int W = src.width(), H = src.height();
    Image out = Image::create(PixelType::Byte, W, H, false);

    alignas(32) unsigned char strip[5][40];
    const int lc0 = marginIndexM(-2, W, mode);
    const int lc1 = marginIndexM(-1, W, mode);
    const int rc0 = marginIndexM(W, W, mode);
    const int rc1 = marginIndexM(W + 1, W, mode);

    // strip[j][0..35] = 第 j 行源列 s-2 .. s+33
    const auto buildStrip = [&](const unsigned char* rows[5], int s) {
        if (s == 0 && W >= 34)
        {
            for (int j = 0; j < 5; ++j)
            {
                strip[j][0] = rows[j][lc0];
                strip[j][1] = rows[j][lc1];
                std::memcpy(&strip[j][2], rows[j], 34);
            }
        }
        else if (s == W - 32 && W >= 34)
        {
            for (int j = 0; j < 5; ++j)
            {
                std::memcpy(&strip[j][0], rows[j] + W - 34, 34);
                strip[j][34] = rows[j][rc0];
                strip[j][35] = rows[j][rc1];
            }
        }
        else
        {
            for (int j = 0; j < 5; ++j)
                for (int k = 0; k < 36; ++k)
                {
                    const int cc = s - 2 + k;
                    strip[j][k] = rows[j][(unsigned)cc < (unsigned)W
                                              ? cc
                                              : marginIndexM(cc, W, mode)];
                }
        }
    };

    const auto runRow = [&](const unsigned char* rows[5], unsigned char* d) {
        const unsigned char* srows[5] = {strip[0], strip[1], strip[2], strip[3],
                                         strip[4]};
        if (W < 32)
        {
            alignas(32) unsigned char tmp[32];
            buildStrip(rows, 0);
            kernel(srows, 2, tmp);
            std::memcpy(d, tmp, (size_t)W);
            return;
        }
        buildStrip(rows, 0);
        kernel(srows, 2, d);
        int covered = 31;
        int s = 32;
        for (; s + 33 <= W - 1; s += 32)
        {
            kernel(rows, s, d + s);
            covered = s + 31;
        }
        if (covered < W - 33)
        {
            // 末块之前最多剩 31 列，用一个重叠条带块补齐
            buildStrip(rows, covered + 1);
            kernel(srows, 2, d + covered + 1);
        }
        buildStrip(rows, W - 32);
        kernel(srows, 2, d + W - 32);
    };

    for (int r = 0; r < H; ++r)
    {
        const unsigned char* rows[5];
        const bool inner = r >= 2 && r + 2 < H;
        for (int j = 0; j < 5; ++j)
            rows[j] = src.rowPtr<unsigned char>(
                inner ? r - 2 + j : marginIndexM(r - 2 + j, H, mode));
        runRow(rows, out.rowPtr<unsigned char>(r));
    }
    return out;
}

Image medianSquareR2Byte(const Image& src, MarginMode mode)
{
    return medianBlockByte(
        src, mode, [](const unsigned char* const* rows, int c,
                      unsigned char* d) {
            median25x32(rows[0], rows[1], rows[2], rows[3], rows[4], c, d);
        });
}

Image medianCircleR2Byte(const Image& src, MarginMode mode)
{
    return medianBlockByte(
        src, mode, [](const unsigned char* const* rows, int c,
                      unsigned char* d) {
            medianCircle2x32(rows[0], rows[1], rows[2], rows[3], rows[4], c,
                             d);
        });
}

Image medianSquareR1Byte(const Image& src, MarginMode mode)
{
    return medianBlockByte(
        src, mode, [](const unsigned char* const* rows, int c,
                      unsigned char* d) {
            median9x32(rows[1], rows[2], rows[3], c, d);
        });
}

Image medianCircleR1Byte(const Image& src, MarginMode mode)
{
    return medianBlockByte(
        src, mode, [](const unsigned char* const* rows, int c,
                      unsigned char* d) {
            median5x32(rows[1], rows[2], rows[3], c, d);
        });
}

#endif // HV_MEDIAN_AVX2

#if defined(_M_X64) || defined(__SSE2__)
/// byte n_4 拉普拉斯绝对值，SSE2 单遍（16 像素/块）。
Image laplaceAbsN4ByteSse(const Image& src)
{
    const int W = src.width(), H = src.height();
    Image out = Image::create(PixelType::Byte, W, H, false);
    const __m128i zero = _mm_setzero_si128();
    const __m128i four = _mm_set1_epi16(4);
    auto abs16 = [&](__m128i v) {
        return _mm_max_epi16(v, _mm_sub_epi16(zero, v));
    };
    for (int r = 0; r < H; ++r)
    {
        const unsigned char* p0 =
            src.rowPtr<unsigned char>(reflectIndex(r - 1, H));
        const unsigned char* p1 = src.rowPtr<unsigned char>(r);
        const unsigned char* p2 =
            src.rowPtr<unsigned char>(reflectIndex(r + 1, H));
        unsigned char* d = out.rowPtr<unsigned char>(r);
        // 左/右边界
        for (int c : {0, W - 1})
        {
            if (c < 0 || c >= W)
                continue;
            const int cl = c == 0 ? std::min(1, W - 1) : W - 2;
            const int cr = c == W - 1 ? std::max(0, W - 2) : 1;
            const int v = int(p0[c]) + p1[cl] + p1[cr] + p2[c] -
                          4 * int(p1[c]);
            d[c] = (unsigned char)std::min(255, std::abs(v));
        }
        int c = 1;
        for (; c + 15 <= W - 2; c += 16)
        {
            const __m128i upB = _mm_loadu_si128((const __m128i*)(p0 + c));
            const __m128i ctB = _mm_loadu_si128((const __m128i*)(p1 + c));
            const __m128i dnB = _mm_loadu_si128((const __m128i*)(p2 + c));
            const __m128i lfB =
                _mm_loadu_si128((const __m128i*)(p1 + c - 1));
            const __m128i rtB =
                _mm_loadu_si128((const __m128i*)(p1 + c + 1));
            for (int half = 0; half < 2; ++half)
            {
                __m128i up = half ? _mm_unpackhi_epi8(upB, zero)
                                  : _mm_unpacklo_epi8(upB, zero);
                __m128i ct = half ? _mm_unpackhi_epi8(ctB, zero)
                                  : _mm_unpacklo_epi8(ctB, zero);
                __m128i dn = half ? _mm_unpackhi_epi8(dnB, zero)
                                  : _mm_unpacklo_epi8(dnB, zero);
                __m128i lf = half ? _mm_unpackhi_epi8(lfB, zero)
                                  : _mm_unpacklo_epi8(lfB, zero);
                __m128i rt = half ? _mm_unpackhi_epi8(rtB, zero)
                                  : _mm_unpacklo_epi8(rtB, zero);
                __m128i sum = _mm_add_epi16(
                    _mm_add_epi16(up, dn), _mm_add_epi16(lf, rt));
                __m128i v = _mm_sub_epi16(sum, _mm_mullo_epi16(ct, four));
                const __m128i a = abs16(v);
                if (half == 0)
                {
                    const __m128i packed = _mm_packus_epi16(a, a);
                    _mm_storel_epi64((__m128i*)(d + c), packed);
                }
                else
                {
                    const __m128i packed = _mm_packus_epi16(a, a);
                    _mm_storel_epi64((__m128i*)(d + c + 8), packed);
                }
            }
        }
        for (; c <= W - 2; ++c)
        {
            const int v = int(p0[c]) + p1[c - 1] + p1[c + 1] + p2[c] -
                          4 * int(p1[c]);
            d[c] = (unsigned char)std::min(255, std::abs(v));
        }
    }
    return out;
}
#endif

} // namespace

Image medianImage(const Image& src, const std::string& maskType, int radius,
                  const std::string& margin)
{
    if (src.empty())
        throw std::invalid_argument("median_image: empty image");
    if (radius < 1)
        throw std::invalid_argument("median_image: Radius must be >= 1");
    if (maskType != "square" && maskType != "circle")
        throw std::invalid_argument("median_image: invalid MaskType");
    if (margin != "mirrored" && margin != "cyclic" && margin != "continued")
        throw std::invalid_argument("median_image: invalid Margin");
    if (src.width() < 2 * radius + 1 || src.height() < 2 * radius + 1)
        throw std::invalid_argument("median_image: image smaller than mask");

    // HALCON 的 circle 掩膜：r=1 为 5 点十字（d^2<=1）；r>=2 为
    // d^2 <= r^2 + r（等价于半径 r+0.5 的像素中心判定）。
    const int circleLimit = radius * radius + (radius >= 2 ? radius : 0);
    std::vector<std::pair<int, int>> offsets;
    for (int dy = -radius; dy <= radius; ++dy)
        for (int dx = -radius; dx <= radius; ++dx)
            if (maskType == "square" || dx * dx + dy * dy <= circleLimit)
                offsets.emplace_back(dy, dx);

    // byte 主路径
    if (src.type() == PixelType::Byte)
    {
        const MarginMode mode = toMarginMode(margin);
#if defined(HV_MEDIAN_AVX2)
        // r=1：3x3（19 比较器）/ 5 点十字（7 比较器），32 像素/块
        if (radius == 1)
            return maskType == "square" ? medianSquareR1Byte(src, mode)
                                        : medianCircleR1Byte(src, mode);
        // r=2：HALCON IPBMedian5x5AVX2 网络（25 点 / 21 点哨兵）
        if (radius == 2)
            return maskType == "square" ? medianSquareR2Byte(src, mode)
                                        : medianCircleR2Byte(src, mode);
#endif
        // r>=3（及未启用 AVX2 的 r=1/2）：滑窗直方图，O(r)/像素
        return medianByteHistogram(src, offsets, mode);
    }

    const cv::Mat f = toFloat(src);
    cv::Mat out(f.rows, f.cols, CV_32F);
    std::vector<float> vals;
    vals.reserve(offsets.size());
    for (int r = 0; r < f.rows; ++r)
    {
        float* d = out.ptr<float>(r);
        for (int c = 0; c < f.cols; ++c)
        {
            vals.clear();
            for (const auto& o : offsets)
            {
                const int rr = marginIndex(r + o.first, f.rows, margin);
                const int cc = marginIndex(c + o.second, f.cols, margin);
                vals.push_back(f.at<float>(rr, cc));
            }
            std::nth_element(vals.begin(), vals.begin() + vals.size() / 2,
                             vals.end());
            d[c] = vals[vals.size() / 2];
        }
    }

    Image outImg = Image::create(src.type(), src.width(), src.height(), false);
    for (int r = 0; r < out.rows; ++r)
    {
        const float* s = out.ptr<float>(r);
        switch (src.type())
        {
        case PixelType::Byte:
            for (int c = 0; c < out.cols; ++c)
                outImg.rowPtr<unsigned char>(r)[c] = (unsigned char)s[c];
            break;
        case PixelType::UInt2:
            for (int c = 0; c < out.cols; ++c)
                outImg.rowPtr<uint16_t>(r)[c] = (uint16_t)s[c];
            break;
        case PixelType::Int2:
            // 中值来自整数输入（toFloat 精确），直接还原；不能 +0.5 再向零截断，
            // 否则负奇数值会被抬 1（如 -5 -> -4）。
            for (int c = 0; c < out.cols; ++c)
                outImg.rowPtr<int16_t>(r)[c] = (int16_t)s[c];
            break;
        case PixelType::Float:
            for (int c = 0; c < out.cols; ++c)
                outImg.rowPtr<float>(r)[c] = s[c];
            break;
        default:
            throw std::invalid_argument("median_image: unsupported type");
        }
    }
    return outImg;
}

Image laplace(const Image& src, const std::string& resultType, int maskSize,
              const std::string& filterMask)
{
    if (src.empty())
        throw std::invalid_argument("laplace: empty image");
    if (resultType != "absolute" && resultType != "signed")
        throw std::invalid_argument("laplace: invalid ResultType");
    if (filterMask != "n_4" && filterMask != "n_8")
        throw std::invalid_argument("laplace: invalid FilterMask");
    if (maskSize < 3 || maskSize > 39 || (maskSize & 1) == 0)
        throw std::invalid_argument("laplace: invalid MaskSize");

    // byte + 3x3：OpenCV SIMD 滤波路径。
    if (src.type() == PixelType::Byte && maskSize == 3)
    {
        const bool n8 = filterMask == "n_8";
        cv::Mat lapF;
        if (n8)
        {
            const cv::Mat k = (cv::Mat_<float>(3, 3) << 0.5f, 0.5f, 0.5f,
                               0.5f, -4.0f, 0.5f, 0.5f, 0.5f, 0.5f);
            cv::filter2D(src.plane0(), lapF, CV_32F, k, cv::Point(-1, -1),
                         0.0, cv::BORDER_REFLECT_101);
        }
        else
        {
#if defined(_M_X64) || defined(__SSE2__)
            if (resultType == "absolute")
                return laplaceAbsN4ByteSse(src);
#endif
            cv::Mat lap16;
            cv::Laplacian(src.plane0(), lap16, CV_16S, 1, 1.0, 0.0,
                          cv::BORDER_REFLECT_101);
            if (resultType == "absolute")
            {
                cv::Mat out8;
                cv::convertScaleAbs(lap16, out8);
                return Image::wrap(out8, PixelType::Byte);
            }
            return Image::wrap(lap16, PixelType::Int2);
        }
        if (resultType == "absolute")
        {
            cv::Mat a;
            cv::absdiff(lapF, cv::Scalar(0), a);
            cv::Mat out8;
            a.convertTo(out8, CV_8U, 1.0, 0.5);
            return Image::wrap(out8, PixelType::Byte);
        }
        cv::Mat out16;
        lapF.convertTo(out16, CV_16S);
        return Image::wrap(out16, PixelType::Int2);
    }

    cv::Mat f = toFloat(src);
    if (maskSize > 3)
    {
        const double sigma = (maskSize - 3) / 6.0;
        cv::GaussianBlur(f, f, cv::Size(maskSize, maskSize), sigma,
                         sigma, cv::BORDER_REFLECT_101);
    }
    cv::Mat lap(f.rows, f.cols, CV_32F, cv::Scalar(0));
    const double k4[3][3] = {{0, 1, 0}, {1, -4, 1}, {0, 1, 0}};
    const double k8[3][3] = {{0.5, 0.5, 0.5},
                             {0.5, -4.0, 0.5},
                             {0.5, 0.5, 0.5}};
    const double(*k)[3] = filterMask == "n_4" ? k4 : k8;
    for (int r = 0; r < f.rows; ++r)
        for (int c = 0; c < f.cols; ++c)
        {
            double s = 0.0;
            for (int dy = -1; dy <= 1; ++dy)
                for (int dx = -1; dx <= 1; ++dx)
                {
                    const int rr = reflectIndex(r + dy, f.rows);
                    const int cc = reflectIndex(c + dx, f.cols);
                    s += k[dy + 1][dx + 1] * f.at<float>(rr, cc);
                }
            lap.at<float>(r, c) = (float)s;
        }

    if (resultType == "absolute")
    {
        Image out = Image::create(PixelType::Byte, src.width(), src.height(),
                                  false);
        for (int r = 0; r < lap.rows; ++r)
            for (int c = 0; c < lap.cols; ++c)
            {
                const float v = std::fabs(lap.at<float>(r, c));
                out.rowPtr<unsigned char>(r)[c] =
                    (unsigned char)std::min(255.0f, v + 0.5f);
            }
        return out;
    }
    Image out =
        Image::create(PixelType::Int2, src.width(), src.height(), false);
    for (int r = 0; r < lap.rows; ++r)
        for (int c = 0; c < lap.cols; ++c)
        {
            const float v = lap.at<float>(r, c);
            out.rowPtr<int16_t>(r)[c] = (int16_t)std::max(
                -32768.0f, std::min(32767.0f, v >= 0 ? v + 0.5f : v - 0.5f));
        }
    return out;
}

Image diffOfGauss(const Image& src, double sigma, double sigFactor)
{
    if (src.empty())
        throw std::invalid_argument("diff_of_gauss: empty image");
    if (sigma <= 0.0 || sigFactor <= 0.0)
        throw std::invalid_argument("diff_of_gauss: invalid sigma");
    cv::Mat f = toFloat(src);
    cv::Mat g1, g2;
    const int k1 = std::max(3, (int)std::ceil(sigma * 3.0) * 2 + 1);
    const int k2 =
        std::max(3, (int)std::ceil(sigma * sigFactor * 3.0) * 2 + 1);
    cv::GaussianBlur(f, g1, cv::Size(k1, k1), sigma, sigma,
                     cv::BORDER_REFLECT_101);
    cv::GaussianBlur(f, g2, cv::Size(k2, k2), sigma * sigFactor,
                     sigma * sigFactor, cv::BORDER_REFLECT_101);
    cv::Mat d = g2 - g1;
    Image out =
        Image::create(PixelType::Int2, src.width(), src.height(), false);
    for (int r = 0; r < d.rows; ++r)
        for (int c = 0; c < d.cols; ++c)
        {
            const float v = d.at<float>(r, c);
            out.rowPtr<int16_t>(r)[c] = (int16_t)std::max(
                -32768.0f, std::min(32767.0f, v >= 0 ? v + 0.5f : v - 0.5f));
        }
    return out;
}

EdgesImageResult edgesImage(const Image& src, const std::string& filter,
                            double alpha, const std::string& nms, int low,
                            int high)
{
    if (src.empty())
        throw std::invalid_argument("edges_image: empty image");
    if (alpha <= 0.0)
        throw std::invalid_argument("edges_image: Alpha must be > 0");
    if (nms != "none" && nms != "nms" && nms != "inms" && nms != "hvnms")
        throw std::invalid_argument("edges_image: invalid NMS");

    cv::Mat f = toFloat(src);
    cv::Mat g = f;
    if (filter == "canny" || filter == "deriche1" || filter == "deriche2" ||
        filter == "lanser1" || filter == "lanser2")
    {
        const int k = std::max(3, (int)std::ceil(alpha * 3.0) * 2 + 1);
        cv::GaussianBlur(f, g, cv::Size(k, k), alpha, alpha,
                         cv::BORDER_REFLECT_101);
    }
    else if (filter != "sobel" && filter != "sobel_fast" &&
             filter != "shen" && filter != "mshen")
        throw std::invalid_argument("edges_image: unsupported filter");

    cv::Mat gx, gy;
    cv::Sobel(g, gx, CV_32F, 1, 0, 3, 1.0 / 4.0, 0, cv::BORDER_REFLECT_101);
    cv::Sobel(g, gy, CV_32F, 0, 1, 3, 1.0 / 4.0, 0, cv::BORDER_REFLECT_101);
    cv::Mat amp(g.rows, g.cols, CV_32F);
    cv::Mat dir(g.rows, g.cols, CV_32F);
    for (int r = 0; r < g.rows; ++r)
        for (int c = 0; c < g.cols; ++c)
        {
            const float x = gx.at<float>(r, c);
            const float y = gy.at<float>(r, c);
            amp.at<float>(r, c) = std::sqrt(x * x + y * y);
            dir.at<float>(r, c) = std::atan2(y, x);
        }

    cv::Mat keep = cv::Mat::ones(amp.size(), CV_8U) * 255;
    if (nms != "none")
    {
        for (int r = 1; r + 1 < amp.rows; ++r)
            for (int c = 1; c + 1 < amp.cols; ++c)
            {
                const float a = amp.at<float>(r, c);
                const float th = dir.at<float>(r, c);
                const int sector = (int)((th + 3.14159265358979323846) /
                                         (3.14159265358979323846 / 4.0)) %
                                   4;
                float n1 = 0, n2 = 0;
                if (sector == 0)
                {
                    n1 = amp.at<float>(r, c - 1);
                    n2 = amp.at<float>(r, c + 1);
                }
                else if (sector == 1)
                {
                    n1 = amp.at<float>(r - 1, c + 1);
                    n2 = amp.at<float>(r + 1, c - 1);
                }
                else if (sector == 2)
                {
                    n1 = amp.at<float>(r - 1, c);
                    n2 = amp.at<float>(r + 1, c);
                }
                else
                {
                    n1 = amp.at<float>(r - 1, c - 1);
                    n2 = amp.at<float>(r + 1, c + 1);
                }
                if (!(a >= n1 && a >= n2))
                    keep.at<unsigned char>(r, c) = 0;
            }
        // 滞后阈值
        if (high > 0 && low > 0)
        {
            cv::Mat strong = cv::Mat::zeros(amp.size(), CV_8U);
            cv::Mat weak = cv::Mat::zeros(amp.size(), CV_8U);
            for (int r = 0; r < amp.rows; ++r)
                for (int c = 0; c < amp.cols; ++c)
                {
                    if (keep.at<unsigned char>(r, c) == 0)
                        continue;
                    const float a = amp.at<float>(r, c);
                    if (a >= high)
                        strong.at<unsigned char>(r, c) = 1;
                    else if (a >= low)
                        weak.at<unsigned char>(r, c) = 1;
                }
            cv::Mat outMask = cv::Mat::zeros(amp.size(), CV_8U);
            std::vector<cv::Point> stack;
            for (int r = 0; r < amp.rows; ++r)
                for (int c = 0; c < amp.cols; ++c)
                    if (strong.at<unsigned char>(r, c))
                    {
                        outMask.at<unsigned char>(r, c) = 1;
                        stack.emplace_back(c, r);
                    }
            while (!stack.empty())
            {
                const cv::Point p = stack.back();
                stack.pop_back();
                for (int dy = -1; dy <= 1; ++dy)
                    for (int dx = -1; dx <= 1; ++dx)
                    {
                        const int rr = p.y + dy, cc = p.x + dx;
                        if (rr < 0 || cc < 0 || rr >= amp.rows || cc >= amp.cols)
                            continue;
                        if (weak.at<unsigned char>(rr, cc) &&
                            !outMask.at<unsigned char>(rr, cc))
                        {
                            outMask.at<unsigned char>(rr, cc) = 1;
                            stack.emplace_back(cc, rr);
                        }
                    }
            }
            keep = outMask * 255;
        }
    }

    EdgesImageResult out;
    out.amplitude =
        Image::create(PixelType::Byte, src.width(), src.height(), false);
    out.direction =
        Image::create(PixelType::Direction, src.width(), src.height(), false);
    for (int r = 0; r < amp.rows; ++r)
        for (int c = 0; c < amp.cols; ++c)
        {
            float a = amp.at<float>(r, c);
            if (nms != "none" && keep.at<unsigned char>(r, c) == 0)
                a = 0.0f;
            out.amplitude.rowPtr<unsigned char>(r)[c] =
                (unsigned char)std::min(255.0f, a + 0.5f);
            double ang = dir.at<float>(r, c);
            while (ang < 0.0)
                ang += 2.0 * 3.14159265358979323846;
            out.direction.rowPtr<uint16_t>(r)[c] = (uint16_t)(
                std::min(65535.0, ang / (2.0 * 3.14159265358979323846) *
                                      65536.0));
        }
    return out;
}

FoerstnerResult pointsFoerstner(const Image& src, double sigmaGrad,
                                double sigmaInt, double sigmaPoints,
                                double threshInhom, double threshShape,
                                const std::string& smoothing,
                                bool eliminateDoublets)
{
    (void)sigmaPoints;
    (void)threshInhom;
    (void)eliminateDoublets;
    FoerstnerResult out;
    if (src.empty())
        throw std::invalid_argument("points_foerstner: empty image");
    cv::Mat f = toFloat(src);
    cv::Mat gx, gy;
    cv::Sobel(f, gx, CV_32F, 1, 0, 3, 1.0, 0, cv::BORDER_REFLECT_101);
    cv::Sobel(f, gy, CV_32F, 0, 1, 3, 1.0, 0, cv::BORDER_REFLECT_101);
    cv::Mat gxx = gx.mul(gx), gyy = gy.mul(gy), gxy = gx.mul(gy);
    if (smoothing == "gauss" || smoothing == "mean")
    {
        const int k = std::max(3, (int)std::ceil(sigmaGrad * 3.0) * 2 + 1);
        const int kt = std::max(3, (int)std::ceil(sigmaInt * 3.0) * 2 + 1);
        cv::GaussianBlur(gxx, gxx, cv::Size(k, k), sigmaGrad, sigmaGrad,
                         cv::BORDER_REFLECT_101);
        cv::GaussianBlur(gyy, gyy, cv::Size(k, k), sigmaGrad, sigmaGrad,
                         cv::BORDER_REFLECT_101);
        cv::GaussianBlur(gxy, gxy, cv::Size(k, k), sigmaGrad, sigmaGrad,
                         cv::BORDER_REFLECT_101);
        cv::GaussianBlur(gxx, gxx, cv::Size(kt, kt), sigmaInt, sigmaInt,
                         cv::BORDER_REFLECT_101);
        cv::GaussianBlur(gyy, gyy, cv::Size(kt, kt), sigmaInt, sigmaInt,
                         cv::BORDER_REFLECT_101);
        cv::GaussianBlur(gxy, gxy, cv::Size(kt, kt), sigmaInt, sigmaInt,
                         cv::BORDER_REFLECT_101);
    }
    cv::Mat score(f.rows, f.cols, CV_32F);
    for (int r = 0; r < f.rows; ++r)
        for (int c = 0; c < f.cols; ++c)
        {
            const float a = gxx.at<float>(r, c);
            const float b = gyy.at<float>(r, c);
            const float d = gxy.at<float>(r, c);
            const float tr = a + b;
            const float det = a * b - d * d;
            score.at<float>(r, c) =
                tr > 1e-9f ? det / tr : 0.0f;
        }
    double maxScore = 0.0, minScore = 0.0;
    cv::minMaxLoc(score, &minScore, &maxScore);
    if (maxScore <= 0.0)
        return out;
    for (int r = 1; r + 1 < f.rows; ++r)
        for (int c = 1; c + 1 < f.cols; ++c)
        {
            const float v = score.at<float>(r, c);
            if (v < threshShape * maxScore)
                continue;
            bool isMax = true;
            for (int dy = -1; dy <= 1 && isMax; ++dy)
                for (int dx = -1; dx <= 1; ++dx)
                {
                    if (dy == 0 && dx == 0)
                        continue;
                    if (score.at<float>(r + dy, c + dx) > v)
                    {
                        isMax = false;
                        break;
                    }
                }
            if (isMax)
            {
                out.junctionRows.push_back(r);
                out.junctionColumns.push_back(c);
                out.areaRows.push_back(r);
                out.areaColumns.push_back(c);
            }
        }
    return out;
}

} // namespace hv
