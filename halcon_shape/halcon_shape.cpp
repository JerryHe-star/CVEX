// HALCON 20.11 create_shape_model / find_shape_model 的复现实现。
//
// 反编译来源：reference/halcon_shape_model_decompiled.c
// （对应报告 reference/halcon_shape_model_逆向报告.md）
//
// 本版按 2026-10 的进一步反编译结论重写了搜索内核，目标是与 HALCON
// 的速度/精度对齐：
//
//   建模侧
//     · 4 方向量化 NMS（|gx| / |gy| / |gx±gy|·√½，>= 保留），与 HALCON
//       的模型 NMS 一致（不再对每个像素做 bilinear + sqrt）；
//     · 沿梯度方向对 3×3 幅值做二次拟合，把模型点推到亚像素位置，并在
//       该位置重新插值梯度得到法向（HALCON 的 IPGradientSubpixel 同类做法）；
//     · auto 角度步长 step·R_max = 2；金字塔层数仍按反编译公式；
//     · 模型角度范围按半步向外扩（HALCON get_shape_model_params 实测行为）。
//
//   查找侧
//     · 每个角度预生成"旋转视图"（整数偏移 + 双线性权重 + 单位方向），
//       搜索时不再逐点做 sin/cos 与旋转乘法；
//     · 顶层用 AVX2 一次并行 8 个候选列（8 lane），每 8 个模型点检查
//       一次严格上界（sum + 剩余，再按 1-g 放宽），全部 lane 低于阈值
//       即整组停止 —— 与 HALCON 的 16/8 列 SIMD + 8 点早停同构；
//     · 搜索图每层按"模型最大半径 + 16"扩边，候选覆盖整幅图；模板贴满
//       整图时也能匹配（case1 的整图自匹配）；
//     · Sobel 一次遍历同时算 gx/gy：AVX2 每轮 16 像素（int16 加减后批量转
//       float），第 0 层用非临时存储跳过写分配；OpenMP 按行并行，且已在
//       并行区内时自动退化为串行（ICP 的 70×70 ROI 不再付 team 开销）；
//     · 每层细化：位置 5×5（粗层坐标 ×2 ±2）+ 角度 ±1 个该层步长；
//       5 个相邻列合并成一次 8 lane 打分；3×3 子像素网格同理；
//     · 亚像素第一级：对最终候选取 3×3 位置 × 3 个角度 = 27 个分数，
//       二次曲面 LSQ（10 参数）解 (Δrow, Δcol, Δangle)；越界/非极大时
//       退回逐轴抛物线 —— 与 HALCON 的 ±1 网格 + 抛物线兜底一致；
//     · 亚像素第二级：对 Top-K 候选在局部 ROI 提亚像素边缘，做点到线
//       ICP（HALCON 的 IPAbstand_pl + 直线拟合等价做法），修正弱匹配/
//       实拍件的角度与位置；
//     · 结果 NMS 用旋转矩形交集面积 / min(面积)（HALCON MaxOverlap 语义），
//       不再用 AABB 近似。
//
// 未复现：scaled / aniso shape model、deformation、彩色路径。
//
// 角度单位：弧度。Angle 输出与 HALCON 同号（正 = 逆时针）。

#define _CRT_SECURE_NO_WARNINGS

#include "halcon_shape.h"

#include <opencv2/imgproc.hpp>
#include <opencv2/imgcodecs.hpp>

#include <immintrin.h>
#ifdef _OPENMP
#include <omp.h>
#endif

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace match {
namespace halcon {
namespace {

const double kPi = 3.14159265358979323846;
const float kDiagScale = 0.70710678118654752f;  // 724/1024

bool sbmDebug()
{
    static const bool v = std::getenv("SBM_DEBUG") != nullptr;
    return v;
}

double nowMs()
{
    using namespace std::chrono;
    return duration<double, std::milli>(steady_clock::now().time_since_epoch()).count();
}

// ---------------------------------------------------------------- 基础工具

cv::Mat toGray(const cv::Mat& src)
{
    if (src.empty())
        throw std::invalid_argument("halcon_shape: empty image");
    cv::Mat img;
    if (src.channels() == 1)
        img = src;
    else if (src.channels() == 3)
        cv::cvtColor(src, img, cv::COLOR_BGR2GRAY);
    else if (src.channels() == 4)
        cv::cvtColor(src, img, cv::COLOR_BGRA2GRAY);
    else
        throw std::invalid_argument("halcon_shape: unsupported channel count");

    if (img.depth() != CV_8U)
    {
        cv::Mat tmp;
        img.convertTo(tmp, CV_8U);
        img = tmp;
    }
    return img;
}

/// 金字塔：level 0 为原图，之后每层 cv::pyrDown（5 抽头 Gaussian + 隔点）
std::vector<cv::Mat> buildPyramid(const cv::Mat& gray, int levels)
{
    std::vector<cv::Mat> pyr(levels);
    pyr[0] = gray;
    for (int l = 1; l < levels; ++l)
        cv::pyrDown(pyr[l - 1], pyr[l]);
    return pyr;
}

void sobelBoth(const cv::Mat& img8u, cv::Mat& gx, cv::Mat& gy, bool clampEdges);
void magnitude2(const cv::Mat& gx, const cv::Mat& gy, cv::Mat& mag);

/// Sobel 梯度（Sobel 3x3 的增益是 8，这里不归一化，Contrast 直接比幅值）。
/// 金字塔层本身已经平滑过，这里不再额外做 5 抽头平滑 —— 与 HALCON 的
/// IPU2SobelXYNMS 在金字塔层上直接求导一致，也省掉一次全图 5×5 卷积。
void gradients(const cv::Mat& img8u, cv::Mat& gx, cv::Mat& gy, cv::Mat& mag)
{
    sobelBoth(img8u, gx, gy, /*clampEdges=*/true);
    magnitude2(gx, gy, mag);
}

/// 单行 Sobel（c ∈ [1, cols-2]，clampEdges 时补首尾两列；nt 用流式存储）。
inline void sobelRow(const uchar* p0, const uchar* p1, const uchar* p2, float* gxr, float* gyr,
                     int cols, bool clampEdges, bool nt)
{
    // 标量像素（边界用）
    auto pixel = [&](int cm, int c0, int cp) {
        gxr[c0] = (float)((p0[cp] + 2 * p1[cp] + p2[cp]) - (p0[cm] + 2 * p1[cm] + p2[cm]));
        gyr[c0] = (float)((p2[cm] + 2 * p2[c0] + p2[cp]) - (p0[cm] + 2 * p0[c0] + p0[cp]));
    };

    if (clampEdges)
        pixel(0, 0, std::min(1, cols - 1));

    int c = 1;
    if (nt)
    {
        // 走到 32B 对齐的起点（最多 7 个标量）
        const int c0 = ((int)((32 - ((uintptr_t)gxr & 31)) & 31)) / 4;
        const int cAligned = c0 == 0 ? 8 : c0;
        for (; c < cAligned; ++c)
        {
            const int a = p0[c - 1], b = p0[c], d = p0[c + 1];
            const int e = p1[c - 1], h = p1[c + 1];
            const int i = p2[c - 1], j = p2[c], k = p2[c + 1];
            gxr[c] = (float)((d + 2 * h + k) - (a + 2 * e + i));
            gyr[c] = (float)((i + 2 * j + k) - (a + 2 * b + d));
        }
    }
    for (; c + 15 <= cols - 2; c += 16)
    {
        const __m256i a0 = _mm256_cvtepu8_epi16(_mm_loadu_si128((const __m128i*)(p0 + c - 1)));
        const __m256i b0 = _mm256_cvtepu8_epi16(_mm_loadu_si128((const __m128i*)(p0 + c)));
        const __m256i d0 = _mm256_cvtepu8_epi16(_mm_loadu_si128((const __m128i*)(p0 + c + 1)));
        const __m256i a1 = _mm256_cvtepu8_epi16(_mm_loadu_si128((const __m128i*)(p1 + c - 1)));
        const __m256i d1 = _mm256_cvtepu8_epi16(_mm_loadu_si128((const __m128i*)(p1 + c + 1)));
        const __m256i a2 = _mm256_cvtepu8_epi16(_mm_loadu_si128((const __m128i*)(p2 + c - 1)));
        const __m256i b2 = _mm256_cvtepu8_epi16(_mm_loadu_si128((const __m128i*)(p2 + c)));
        const __m256i d2 = _mm256_cvtepu8_epi16(_mm_loadu_si128((const __m128i*)(p2 + c + 1)));

        // gx = (d0 + 2d1 + d2) - (a0 + 2a1 + a2)
        const __m256i gx16 = _mm256_sub_epi16(
            _mm256_add_epi16(_mm256_add_epi16(d0, d2), _mm256_slli_epi16(d1, 1)),
            _mm256_add_epi16(_mm256_add_epi16(a0, a2), _mm256_slli_epi16(a1, 1)));
        // gy = (a2 + 2b2 + d2) - (a0 + 2b0 + d0)
        const __m256i gy16 = _mm256_sub_epi16(
            _mm256_add_epi16(_mm256_add_epi16(a2, d2), _mm256_slli_epi16(b2, 1)),
            _mm256_add_epi16(_mm256_add_epi16(a0, d0), _mm256_slli_epi16(b0, 1)));

        const __m256 gxLo = _mm256_cvtepi32_ps(
            _mm256_cvtepi16_epi32(_mm256_castsi256_si128(gx16)));
        const __m256 gxHi = _mm256_cvtepi32_ps(
            _mm256_cvtepi16_epi32(_mm256_extracti128_si256(gx16, 1)));
        const __m256 gyLo = _mm256_cvtepi32_ps(
            _mm256_cvtepi16_epi32(_mm256_castsi256_si128(gy16)));
        const __m256 gyHi = _mm256_cvtepi32_ps(
            _mm256_cvtepi16_epi32(_mm256_extracti128_si256(gy16, 1)));
        if (nt)
        {
            _mm256_stream_ps(gxr + c, gxLo);
            _mm256_stream_ps(gxr + c + 8, gxHi);
            _mm256_stream_ps(gyr + c, gyLo);
            _mm256_stream_ps(gyr + c + 8, gyHi);
        }
        else
        {
            _mm256_storeu_ps(gxr + c, gxLo);
            _mm256_storeu_ps(gxr + c + 8, gxHi);
            _mm256_storeu_ps(gyr + c, gyLo);
            _mm256_storeu_ps(gyr + c + 8, gyHi);
        }
    }
    for (; c < cols - 1; ++c)
    {
        const int a = p0[c - 1], b = p0[c], d = p0[c + 1];
        const int e = p1[c - 1], h = p1[c + 1];
        const int i = p2[c - 1], j = p2[c], k = p2[c + 1];
        gxr[c] = (float)((d + 2 * h + k) - (a + 2 * e + i));
        gyr[c] = (float)((i + 2 * j + k) - (a + 2 * b + d));
    }
    if (clampEdges && cols >= 2)
        pixel(cols - 2, cols - 1, cols - 1);
    if (nt)
        _mm_sfence();
}

/// 一次遍历同时算 gx/gy（OpenMP 按行并行 + AVX2 每轮 16 像素）。
/// 与 cv::Sobel ksize=3 的核完全一致（dx=[-1 0 1;-2 0 2;-1 0 1]，dy=其转置负号），
/// 但省掉一次全图读；在 3648² 上比两次 cv::Sobel 快一个数量级。
///
/// SIMD 走到 16 位：所有中间量（单边最多 4×255=1020）都在 int16 内，
/// 每轮 8 次 vpmovzxbw 之后只做加减，最后才扩成 float 落盘。
/// clampEdges=true 时按 replicate 语义补齐第一/最后一行与列（模型侧、ICP 的
/// 小 ROI 用，它们会读到边界）；搜索图的金字塔不需要，边界处的值永远不会被采样。
void sobelBoth(const cv::Mat& img8u, cv::Mat& gx, cv::Mat& gy, bool clampEdges)
{
    const int rows = img8u.rows, cols = img8u.cols;
    gx.create(rows, cols, CV_32F);
    gy.create(rows, cols, CV_32F);

    // 只给第 0 层（2×55MB）用非临时存储：普通 store 会先 RFO 读一遍，写一遍
    // 等于两倍流量；NT store 跳过 RFO。第 1 层（2×14MB）紧接着要被细化反复读，
    // 留在 L3 里更划算 —— 实测 L1 也走 NT 时 sobel 快 1ms，refine 却慢回去更多。
    static const bool sbmNT = std::getenv("SBM_NO_NT") == nullptr;
    const size_t planeBytes = (size_t)rows * cols * sizeof(float);
    const bool ntRows = sbmNT && planeBytes >= (16u << 20);

    const int rBegin = clampEdges ? 0 : 1;
    const int rEnd = clampEdges ? rows : rows - 1;

    auto doRow = [&](int r) {
        const uchar* p0 = img8u.ptr<uchar>(clampEdges ? std::max(r - 1, 0) : r - 1);
        const uchar* p1 = img8u.ptr<uchar>(r);
        const uchar* p2 = img8u.ptr<uchar>(clampEdges ? std::min(r + 1, rows - 1) : r + 1);
        float* gxr = gx.ptr<float>(r);
        float* gyr = gy.ptr<float>(r);
        // 两个平面必须同余 mod 32 才能共用一个对齐起点
        const bool nt = ntRows && cols > 32 && ((((uintptr_t)gxr - (uintptr_t)gyr) & 31) == 0);
        sobelRow(p0, p1, p2, gxr, gyr, cols, clampEdges, nt);
    };

    // 已经在 OpenMP 区域里（ICP 的 ROI）就串行：嵌套并行的 team 建立开销
    // 在 73 行的图上比计算本身还大。
#ifdef _OPENMP
    const bool inPar = omp_in_parallel() != 0;
#else
    const bool inPar = false;
#endif
    if (inPar || rows < 128)
    {
        for (int r = rBegin; r < rEnd; ++r)
            doRow(r);
    }
    else
    {
#pragma omp parallel for schedule(static)
        for (int r = rBegin; r < rEnd; ++r)
            doRow(r);
    }
}

/// |(gx,gy)|，AVX2；与 cv::magnitude 等价（IEEE sqrt）。
void magnitude2(const cv::Mat& gx, const cv::Mat& gy, cv::Mat& mag)
{
    const int rows = gx.rows, cols = gx.cols;
    mag.create(rows, cols, CV_32F);
    for (int r = 0; r < rows; ++r)
    {
        const float* px = gx.ptr<float>(r);
        const float* py = gy.ptr<float>(r);
        float* pm = mag.ptr<float>(r);
        int c = 0;
        for (; c + 7 < cols; c += 8)
        {
            const __m256 vx = _mm256_loadu_ps(px + c);
            const __m256 vy = _mm256_loadu_ps(py + c);
            _mm256_storeu_ps(pm + c, _mm256_sqrt_ps(_mm256_add_ps(
                                        _mm256_mul_ps(vx, vx), _mm256_mul_ps(vy, vy))));
        }
        for (; c < cols; ++c)
            pm[c] = std::sqrt(px[c] * px[c] + py[c] * py[c]);
    }
}

// ---------------------------------------------------------------- 模型边缘提取

struct EdgeParams
{
    double low = 0;
    double high = 0;
    double minContrast = 0;
};

/** auto Contrast：HALCON 的实现不可见。这里取梯度幅值分布的 90 分位作为高阈值，
 *  低阈值取高阈值的一半；MinContrast 取低阈值的 1/4（= 强边缘的 12.5%）。
 *  实测（白色圆盘、白色矩形）与 HALCON auto 的特征点数同量级。 */
EdgeParams autoContrast(const cv::Mat& mag, double minContrastHint)
{
    std::vector<float> v;
    v.reserve((size_t)mag.rows * mag.cols);
    for (int r = 0; r < mag.rows; ++r)
    {
        const float* p = mag.ptr<float>(r);
        for (int c = 0; c < mag.cols; ++c)
            if (p[c] > 0)
                v.push_back(p[c]);
    }
    if (v.empty())
        throw std::runtime_error("halcon_shape: template has no gradient");

    std::nth_element(v.begin(), v.begin() + v.size() * 9 / 10, v.end());
    const float p90 = v[v.size() * 9 / 10];
    EdgeParams p;
    p.high = std::max(1.0f, 0.35f * p90);
    p.low = p.high * 0.5;
    p.minContrast = minContrastHint > 0 ? minContrastHint : p.low * 0.25;
    return p;
}

/// 梯度幅值的 q 分位数（只看非零值），用于自动对比度的补充判据
double magPercentile(const cv::Mat& mag, double q)
{
    std::vector<float> v;
    v.reserve((size_t)mag.rows * mag.cols / 4);
    for (int r = 0; r < mag.rows; ++r)
    {
        const float* p = mag.ptr<float>(r);
        for (int c = 0; c < mag.cols; ++c)
            if (p[c] > 0)
                v.push_back(p[c]);
    }
    if (v.empty())
        return 0;
    const size_t k = std::min(v.size() - 1, (size_t)(v.size() * q));
    std::nth_element(v.begin(), v.begin() + k, v.end());
    return v[k];
}

/**
 * HALCON 的 4 方向量化 NMS：
 *   方向取 |gx|、|gy|、|gx+gy|·√½、|gx-gy|·√½ 中最大者，
 *   沿该方向比较 ±1 邻居的幅值，m >= 两个邻居才保留（平台不删）。
 * 之后再做双阈值滞后与 MinContrast 过滤。
 */
void edgeMaskQuantized(const cv::Mat& gx, const cv::Mat& gy, const cv::Mat& mag, double low,
                       double high, double minMag, cv::Mat& mask)
{
    const int rows = gx.rows, cols = gx.cols;
    cv::Mat keep(rows, cols, CV_8U, cv::Scalar(0));

    // 8 位比较掩码 -> 8 个 0/1 字节（lane q 占第 q 个字节）
    static const std::array<uint64_t, 256> kExpandBits = [] {
        std::array<uint64_t, 256> a{};
        for (int m = 0; m < 256; ++m)
        {
            uint64_t v = 0;
            for (int q = 0; q < 8; ++q)
                v |= (uint64_t)((m >> q) & 1) << (8 * q);
            a[m] = v;
        }
        return a;
    }();

    const __m256 vlow = _mm256_set1_ps((float)low);
    const __m256 vk = _mm256_set1_ps(kDiagScale);
    const __m256 vsign = _mm256_set1_ps(-0.f);
    const __m256 vtrue = _mm256_castsi256_ps(_mm256_set1_epi32(-1));

    for (int r = 1; r < rows - 1; ++r)
    {
        const float* pm = mag.ptr<float>(r);
        const float* pu = mag.ptr<float>(r - 1);
        const float* pd = mag.ptr<float>(r + 1);
        const float* px = gx.ptr<float>(r);
        const float* py = gy.ptr<float>(r);
        uchar* pk = keep.ptr<uchar>(r);

        int c = 1;
        for (; c + 7 < cols - 1; c += 8)
        {
            const __m256 m = _mm256_loadu_ps(pm + c);
            const __m256 gxv = _mm256_loadu_ps(px + c);
            const __m256 gyv = _mm256_loadu_ps(py + c);
            const __m256 ax = _mm256_andnot_ps(vsign, gxv);
            const __m256 ay = _mm256_andnot_ps(vsign, gyv);
            const __m256 ad =
                _mm256_mul_ps(_mm256_andnot_ps(vsign, _mm256_add_ps(gxv, gyv)), vk);
            const __m256 as =
                _mm256_mul_ps(_mm256_andnot_ps(vsign, _mm256_sub_ps(gxv, gyv)), vk);

            // 与标量版同序判定四个方向（>= 保留平台）
            const __m256 c0 = _mm256_and_ps(
                _mm256_and_ps(_mm256_cmp_ps(ax, ay, _CMP_GE_OQ),
                              _mm256_cmp_ps(ax, ad, _CMP_GE_OQ)),
                _mm256_cmp_ps(ax, as, _CMP_GE_OQ));
            const __m256 c1 = _mm256_and_ps(
                _mm256_and_ps(_mm256_cmp_ps(ay, ad, _CMP_GE_OQ),
                              _mm256_cmp_ps(ay, as, _CMP_GE_OQ)),
                _mm256_andnot_ps(c0, vtrue));
            const __m256 c2 = _mm256_and_ps(_mm256_cmp_ps(ad, as, _CMP_GE_OQ),
                                            _mm256_andnot_ps(_mm256_or_ps(c0, c1), vtrue));
            const __m256 c3 = _mm256_andnot_ps(_mm256_or_ps(_mm256_or_ps(c0, c1), c2), vtrue);

            __m256 m0 = _mm256_loadu_ps(pm + c - 1);
            m0 = _mm256_blendv_ps(m0, _mm256_loadu_ps(pu + c), c1);
            m0 = _mm256_blendv_ps(m0, _mm256_loadu_ps(pu + c - 1), c2);
            m0 = _mm256_blendv_ps(m0, _mm256_loadu_ps(pu + c + 1), c3);
            __m256 m1 = _mm256_loadu_ps(pm + c + 1);
            m1 = _mm256_blendv_ps(m1, _mm256_loadu_ps(pd + c), c1);
            m1 = _mm256_blendv_ps(m1, _mm256_loadu_ps(pd + c + 1), c2);
            m1 = _mm256_blendv_ps(m1, _mm256_loadu_ps(pd + c - 1), c3);

            const __m256 ok = _mm256_and_ps(
                _mm256_and_ps(_mm256_cmp_ps(m, m0, _CMP_GE_OQ), _mm256_cmp_ps(m, m1, _CMP_GE_OQ)),
                _mm256_cmp_ps(m, vlow, _CMP_GE_OQ));
            const uint32_t bits = (uint32_t)_mm256_movemask_ps(ok);
            std::memcpy(pk + c, &kExpandBits[bits], 8);
        }
        for (; c < cols - 1; ++c)
        {
            const float m = pm[c];
            if (m < (float)low)
                continue;
            const float gxv = px[c], gyv = py[c];
            const float ax = std::fabs(gxv);
            const float ay = std::fabs(gyv);
            const float ad = std::fabs(gxv + gyv) * kDiagScale;
            const float as = std::fabs(gxv - gyv) * kDiagScale;

            float m0, m1;
            if (ax >= ay && ax >= ad && ax >= as)
            {
                m0 = pm[c - 1];
                m1 = pm[c + 1];
            }
            else if (ay >= ad && ay >= as)
            {
                m0 = pu[c];
                m1 = pd[c];
            }
            else if (ad >= as)
            {
                // 梯度方向 (row+, col+) / (row-, col-)
                m0 = pu[c - 1];
                m1 = pd[c + 1];
            }
            else
            {
                // 梯度方向 (row+, col-) / (row-, col+)
                m0 = pu[c + 1];
                m1 = pd[c - 1];
            }
            if (m >= m0 && m >= m1)
                pk[c] = 1;
        }
    }

    // 滞后：强种子 + 8 邻域扩散
    cv::Mat strong(rows, cols, CV_8U, cv::Scalar(0));
    for (int r = 0; r < rows; ++r)
    {
        const float* pm = mag.ptr<float>(r);
        const uchar* pk = keep.ptr<uchar>(r);
        uchar* ps = strong.ptr<uchar>(r);
        for (int c = 0; c < cols; ++c)
            ps[c] = (pk[c] && pm[c] >= high) ? 1 : 0;
    }

    std::vector<cv::Point> stack;
    for (int r = 0; r < rows; ++r)
        for (int c = 0; c < cols; ++c)
            if (strong.at<uchar>(r, c))
                stack.push_back(cv::Point(c, r));
    for (size_t i = 0; i < stack.size(); ++i)
    {
        const int r = stack[i].y, c = stack[i].x;
        for (int dr = -1; dr <= 1; ++dr)
            for (int dc = -1; dc <= 1; ++dc)
            {
                const int rr = r + dr, cc = c + dc;
                if (rr < 0 || cc < 0 || rr >= rows || cc >= cols)
                    continue;
                if (strong.at<uchar>(rr, cc) == 0 && keep.at<uchar>(rr, cc) &&
                    mag.at<float>(rr, cc) >= low)
                {
                    strong.at<uchar>(rr, cc) = 1;
                    stack.push_back(cv::Point(cc, rr));
                }
            }
    }

    mask.create(rows, cols, CV_8U);
    for (int r = 0; r < rows; ++r)
    {
        const float* pm = mag.ptr<float>(r);
        const uchar* ps = strong.ptr<uchar>(r);
        uchar* pm2 = mask.ptr<uchar>(r);
        for (int c = 0; c < cols; ++c)
            pm2[c] = (ps[c] && pm[c] >= minMag) ? 1 : 0;
    }
}

// ---------------------------------------------------------------- 局部亚像素边缘（ICP 用）

struct ImageEdge
{
    float row = 0, col = 0;
    float nRow = 0, nCol = 0;
};

/**
 * 只在候选附近的小 ROI 上提亚像素边缘点：
 *   · 位置：量化 NMS + 滞后得到一像素宽边缘，再沿梯度方向对 |grad| 做抛物线插值；
 *   · 法向：该像素的归一化 Sobel 方向。
 * 与整幅图提取的分工：只在最终 Top-K 候选上做，避免 3648² 全图 NMS/滞后的开销。
 */
void extractImageEdgesROI(const cv::Mat& gray, const cv::Rect& roiIn, double low, double high,
                          double minMag, std::vector<ImageEdge>& out, cv::Rect& roiOut)
{
    out.clear();
    cv::Rect roi = roiIn & cv::Rect(0, 0, gray.cols, gray.rows);
    roiOut = roi;
    if (roi.width < 3 || roi.height < 3)
        return;

    cv::Mat crop = gray(roi);
    // 21KB 的 float 平面超过 Windows LFH 的 16KB 上限，每次新建都会走
    // VirtualAlloc/VirtualFree（首次触碰还缺页）——300 个候选光分配就 ~10ms。
    // 这里按线程复用同尺寸缓冲区。
    static thread_local cv::Mat tGx, tGy, tMag;
    cv::Mat& gx = tGx;
    cv::Mat& gy = tGy;
    cv::Mat& mag = tMag;
    // 不用 cv::Sobel/cv::magnitude：它们每个 ROI 都会进一次 OpenCV 的并行派发，
    // 70×70 的小图上调度开销比计算本身还大（300 个候选合计 ~10ms）。
    gradients(crop, gx, gy, mag);

    cv::Mat mask;
    edgeMaskQuantized(gx, gy, mag, low, high, minMag, mask);

    const int rows = gx.rows, cols = gx.cols;
    auto magAt = [&](double r, double c) {
        const int r1 = std::min(std::max((int)std::floor(r), 0), rows - 2);
        const int c1 = std::min(std::max((int)std::floor(c), 0), cols - 2);
        const float fy = (float)(r - r1), fx = (float)(c - c1);
        const float* a = mag.ptr<float>(r1);
        const float* b = mag.ptr<float>(r1 + 1);
        return a[c1] * (1 - fx) * (1 - fy) + a[c1 + 1] * fx * (1 - fy) + b[c1] * (1 - fx) * fy +
               b[c1 + 1] * fx * fy;
    };

    for (int r = 1; r < rows - 1; ++r)
    {
        const uchar* pm = mask.ptr<uchar>(r);
        const float* px = gx.ptr<float>(r);
        const float* py = gy.ptr<float>(r);
        for (int c = 1; c < cols - 1; ++c)
        {
            if (!pm[c])
                continue;
            const float x = px[c], y = py[c];
            const float n = std::sqrt(x * x + y * y);
            if (n <= 0)
                continue;
            const float ux = x / n, uy = y / n;
            const double m0 = mag.at<float>(r, c);
            const double mp = magAt(r + uy, c + ux);
            const double mm = magAt(r - uy, c - ux);
            const double den = mm - 2 * m0 + mp;
            double t = (std::fabs(den) > 1e-9) ? 0.5 * (mm - mp) / den : 0.0;
            t = std::max(-0.5, std::min(0.5, t));

            ImageEdge e;
            e.row = (float)(roi.y + r + uy * t);
            e.col = (float)(roi.x + c + ux * t);
            e.nRow = uy;
            e.nCol = ux;
            out.push_back(e);
        }
    }
}

/**
 * 沿梯度方向对 3×3 幅值做二次曲面拟合，返回峰值偏移 t*。
 *   f(i,j) = c + a·i + b·j + d·i² + e·ij + f·j²
 *   t* = -(a·uy + b·ux) / (2(d·uy² + e·uy·ux + f·ux²))
 * 这是 HALCON 模型侧 IPGradientSubpixel 的等价做法；|t*|>1.5 时放弃修正。
 */
double gradientSubpixel(const cv::Mat& mag, int r, int c, double uy, double ux)
{
    double sf = 0, sif = 0, sjf = 0, siif = 0, sjjf = 0, sijf = 0;
    for (int i = -1; i <= 1; ++i)
        for (int j = -1; j <= 1; ++j)
        {
            const double f = mag.at<float>(r + i, c + j);
            sf += f;
            sif += i * f;
            sjf += j * f;
            siif += (double)(i * i) * f;
            sjjf += (double)(j * j) * f;
            sijf += (double)(i * j) * f;
        }
    const double a = sif / 6.0;
    const double b = sjf / 6.0;
    const double d = (siif - (2.0 / 3.0) * sf) * 0.5;
    const double f2 = (sjjf - (2.0 / 3.0) * sf) * 0.5;
    const double e = sijf / 36.0;

    const double den = 2.0 * (d * uy * uy + e * uy * ux + f2 * ux * ux);
    if (den >= -1e-12)
        return 0.0;
    const double t = -(a * uy + b * ux) / den;
    if (std::fabs(t) > 1.5)
        return 0.0;
    return t;
}

/**
 * 模型侧边缘点：量化 NMS + 滞后 + 亚像素位置/方向。
 */
void extractEdges(const cv::Mat& img8u, const EdgeParams& ep, std::vector<ModelPoint>& out)
{
    out.clear();
    cv::Mat gx, gy, mag;
    gradients(img8u, gx, gy, mag);

    const int rows = img8u.rows, cols = img8u.cols;
    cv::Mat strong;
    edgeMaskQuantized(gx, gy, mag, ep.low, ep.high, std::max(ep.low, ep.minContrast), strong);

    const double minMag = std::max(ep.low, ep.minContrast);
    for (int r = 1; r < rows - 1; ++r)
    {
        const float* pm = mag.ptr<float>(r);
        const float* px = gx.ptr<float>(r);
        const float* py = gy.ptr<float>(r);
        const uchar* ps = strong.ptr<uchar>(r);
        for (int c = 1; c < cols - 1; ++c)
        {
            if (!ps[c] || pm[c] < minMag)
                continue;
            const float n = std::sqrt(px[c] * px[c] + py[c] * py[c]);
            if (n <= 0)
                continue;
            double uy = py[c] / n;
            double ux = px[c] / n;
            const double t = gradientSubpixel(mag, r, c, uy, ux);

            const double nr = r + uy * t;
            const double nc = c + ux * t;
            // 在亚像素位置重新插值梯度，得到该位置的法向。HALCON 的模型方向
            // 精度比单像素 Sobel 高，这一步让弧线自匹配分数不虚高。
            if (std::fabs(t) > 1e-9)
            {
                const int r0 = std::min(std::max((int)std::floor(nr), 0), rows - 2);
                const int c0 = std::min(std::max((int)std::floor(nc), 0), cols - 2);
                const float fr = (float)(nr - r0), fc = (float)(nc - c0);
                const float* a = gx.ptr<float>(r0);
                const float* b = gx.ptr<float>(r0 + 1);
                const float gxs = a[c0] * (1 - fc) * (1 - fr) + a[c0 + 1] * fc * (1 - fr) +
                                  b[c0] * (1 - fc) * fr + b[c0 + 1] * fc * fr;
                const float* a2 = gy.ptr<float>(r0);
                const float* b2 = gy.ptr<float>(r0 + 1);
                const float gys = a2[c0] * (1 - fc) * (1 - fr) + a2[c0 + 1] * fc * (1 - fr) +
                                  b2[c0] * (1 - fc) * fr + b2[c0 + 1] * fc * fr;
                const double nn = std::sqrt((double)gxs * gxs + (double)gys * gys);
                if (nn > 0)
                {
                    uy = gys / nn;
                    ux = gxs / nn;
                }
            }

            ModelPoint p;
            p.row = (float)nr;
            p.col = (float)nc;
            p.dRow = (float)uy;
            p.dCol = (float)ux;
            p.mag = pm[c];
            out.push_back(p);
        }
    }
}

/// 抽稀：把模型包围盒按 cell 像素分成网格，每格保留幅值最大的点
void reducePoints(std::vector<ModelPoint>& pts, int cell)
{
    if (cell <= 1 || pts.empty())
        return;
    float minR = pts[0].row, maxR = pts[0].row, minC = pts[0].col, maxC = pts[0].col;
    for (const ModelPoint& p : pts)
    {
        minR = std::min(minR, p.row);
        maxR = std::max(maxR, p.row);
        minC = std::min(minC, p.col);
        maxC = std::max(maxC, p.col);
    }
    const int gh = (int)((maxR - minR) / cell) + 1;
    const int gw = (int)((maxC - minC) / cell) + 1;
    std::vector<int> best((size_t)gh * gw, -1);
    for (int i = 0; i < (int)pts.size(); ++i)
    {
        const int gy = std::min(gh - 1, (int)((pts[i].row - minR) / cell));
        const int gx = std::min(gw - 1, (int)((pts[i].col - minC) / cell));
        int& b = best[(size_t)gy * gw + gx];
        if (b < 0 || pts[i].mag > pts[b].mag)
            b = i;
    }
    std::vector<ModelPoint> keep;
    keep.reserve(pts.size());
    for (int b : best)
        if (b >= 0)
            keep.push_back(pts[b]);
    std::sort(keep.begin(), keep.end(), [](const ModelPoint& a, const ModelPoint& b) {
        return a.row != b.row ? a.row < b.row : a.col < b.col;
    });
    pts.swap(keep);
}

int optimizationCell(const std::string& opt)
{
    if (opt == "none")
        return 1;
    if (opt == "point_reduction_low")
        return 2;
    if (opt == "point_reduction_medium")
        return 3;
    if (opt == "point_reduction_high")
        return 4;
    return 3;  // auto
}

double autoAngleStep(double maxRadius)
{
    if (maxRadius <= 1)
        return kPi / 36.0;  // 5 度
    // 实测 HALCON：step · R_max = 2（见文件头）
    double s = 2.0 / maxRadius;
    s = std::min(s, kPi / 12.0);   // 上限 15 度
    s = std::max(s, kPi / 720.0);  // 下限 0.25 度
    return s;
}

} // namespace

// ---------------------------------------------------------------- 建模

ShapeModel CreateShapeModel(const cv::Mat& templ, const CreateParams& params)
{
    cv::Mat gray = toGray(templ);

    cv::Rect roi = params.roi;
    if (roi.width <= 0 || roi.height <= 0)
        roi = cv::Rect(0, 0, gray.cols, gray.rows);
    roi &= cv::Rect(0, 0, gray.cols, gray.rows);
    if (roi.width < 8 || roi.height < 8)
        throw std::invalid_argument("halcon_shape: template ROI too small");

    ShapeModel model;
    model.templateWidth = roi.width;
    model.templateHeight = roi.height;
    model.originCol = roi.x + (roi.width - 1) * 0.5;
    model.originRow = roi.y + (roi.height - 1) * 0.5;
    model.metric = params.metric;
    model.optimization = params.optimization;

    // --- 金字塔层数（反编译公式）
    const int maxExtent = std::max(roi.width, roi.height);
    int maxLevels = (int)std::floor(std::log((double)maxExtent) / std::log(2.0));
    int autoLevels = (maxLevels <= 3) ? 1 : (maxLevels - 2);
    if (autoLevels < 1)
        autoLevels = 1;
    int levels = params.numLevels > 0 ? std::min(params.numLevels, autoLevels) : autoLevels;

    // --- 逐层提边缘
    std::vector<cv::Mat> pyr = buildPyramid(gray, levels);
    const int cell = optimizationCell(params.optimization);

    std::vector<ModelLevel> modelLevels(levels);
    double maxRadius = 0;

    for (int l = 0; l < levels; ++l)
    {
        cv::Mat levelImg = pyr[l];

        cv::Mat gx, gy, mag;
        gradients(levelImg, gx, gy, mag);

        EdgeParams ep;
        if (params.contrastLow > 0 || params.contrastHigh > 0)
        {
            ep.high = params.contrastHigh > 0 ? params.contrastHigh : params.contrastLow * 2;
            ep.low = params.contrastLow > 0 ? params.contrastLow : ep.high * 0.5;
            ep.minContrast = params.minContrast > 0 ? params.minContrast : ep.low * 0.25;
        }
        else
        {
            ep = autoContrast(mag, params.minContrast);
        }

        std::vector<ModelPoint> pts;
        extractEdges(levelImg, ep, pts);
        if (l == 0)
        {
            model.contrastLowUsed = ep.low;
            model.contrastHighUsed = ep.high;
            model.minContrastUsed = ep.minContrast;
        }

        // 自动 Contrast 的补充：纹理模板（瓶盖、印刷面）会用弱纹理填满模型，
        // 这些点的方向在实拍图暗部会翻转，把正确位姿的分数从 0.8 拖到 0.3。
        // 判据：若 >50% 的点幅值不足该层 P99 的一半，说明存在大片弱纹理，
        // 只保留 >=0.85·P99 的强边点。
        // 再加一个"强边数量"门槛：模糊/低对比模板（case0 的眼睛）弱边比例也高
        // （0.88），但强边只剩百来个，过滤后反而变成通用圆形 → 假匹配；
        // 只有强边足够多（>=8000 个原始点）才过滤。
        // 实测：瓶盖 L0 原始 53963 点 / 弱 0.78 → 触发；圆环 450/0.39、
        // case2 612/0.02、case0 4121/0.88（点数不够）→ 都不触发。
        if (params.contrastLow <= 0 && params.contrastHigh <= 0 && pts.size() >= 8000)
        {
            const double p99 = magPercentile(mag, 0.99);
            if (p99 > 0)
            {
                size_t weak = 0;
                for (const ModelPoint& p : pts)
                    if (p.mag < 0.5f * p99)
                        ++weak;
                const double weakFrac = (double)weak / (double)pts.size();
                if (sbmDebug())
                    std::fprintf(stderr, "[dbg] L%d auto-contrast weak=%.2f p99=%.1f pts=%zu\n", l,
                                 weakFrac, p99, pts.size());
                if (weakFrac > 0.50)
                {
                    std::vector<ModelPoint> strong;
                    strong.reserve(pts.size());
                    for (const ModelPoint& p : pts)
                        if (p.mag >= 0.85f * p99)
                            strong.push_back(p);
                    pts.swap(strong);
                }
            }
        }

        // 只保留 ROI 内的点（金字塔层坐标 = 原图 / 2^l）
        const double scale = 1.0 / (1 << l);
        std::vector<ModelPoint> kept;
        kept.reserve(pts.size());
        for (const ModelPoint& p : pts)
        {
            const double gr = p.row / scale;  // 回到原图坐标
            const double gc = p.col / scale;
            if (gr < roi.y || gr >= roi.y + roi.height || gc < roi.x || gc >= roi.x + roi.width)
                continue;
            ModelPoint q;
            q.row = (float)(p.row - model.originRow * scale);
            q.col = (float)(p.col - model.originCol * scale);
            q.dRow = p.dRow;
            q.dCol = p.dCol;
            q.mag = p.mag;
            kept.push_back(q);
        }

        const std::vector<ModelPoint> rawKept = kept;   // 抽稀前的点（已去模型原点）
        reducePoints(kept, cell);
        // 点数预算：550px 的纹理模板在 auto 档下会留下 17000+ 个点，
        // 而查找期每个角度视图都要复制一份（0–360° 就是几百份 × 上万点 × 32B），
        // makeView 本身就能吃掉 200ms。按层设上限，超了就加大网格重抽。
        {
            const int capPts = std::max(64, 3000 >> l);
            int c2 = cell;
            while ((int)kept.size() > capPts && c2 < 64)
            {
                std::vector<ModelPoint> again = rawKept;
                c2 *= 2;
                reducePoints(again, c2);
                if (again.size() >= kept.size())
                    break;                              // 再抽也不减少，放弃
                kept.swap(again);
            }
        }
        if (l == 0)
        {
            for (const ModelPoint& p : kept)
            {
                const double r = std::sqrt((double)p.row * p.row + (double)p.col * p.col);
                maxRadius = std::max(maxRadius, r);
            }
        }
        modelLevels[l].level = l;
        modelLevels[l].points.swap(kept);
    }

    // 高层点数太少时直接砍掉（HALCON 也会做同样的事）。
    // 阈值取 8：顶层只有 7 个点时分数面太糙，粗层会给出大量假候选/漏候选
    // （550px 模板实测：7 层时顶层 7 点，9 张测试图里 5 张完全找不到；
    //  砍成 6 层后与 HALCON 的层数一致）。
    while (modelLevels.size() > 1 && modelLevels.back().points.size() < 8)
        modelLevels.pop_back();

    model.levels.swap(modelLevels);
    model.maxRadius = maxRadius;

    double minR = std::numeric_limits<double>::max();
    for (const ModelPoint& p : model.levels[0].points)
        minR = std::min(minR, std::sqrt((double)p.row * p.row + (double)p.col * p.col));
    model.minRadius = (minR == std::numeric_limits<double>::max()) ? 0 : minR;

    if (model.levels[0].points.empty())
        throw std::runtime_error("halcon_shape: no model points extracted");

    // --- 角度：HALCON 实测会把范围向外扩半个步长（get_shape_model_params）
    const double step = params.angleStep > 0 ? params.angleStep : autoAngleStep(maxRadius);
    model.angleStep = step;
    if (params.angleExtent > 1e-12)
    {
        model.angleStart = params.angleStart - 0.5 * step;
        model.angleExtent = params.angleExtent + step;
    }
    else
    {
        model.angleStart = params.angleStart;
        model.angleExtent = 0.0;
    }

    return model;
}

// ---------------------------------------------------------------- 查找

namespace {

struct Pose
{
    double row = 0;    ///< 模型原点在搜索图中的位置
    double col = 0;
    double angle = 0;  ///< 弧度
    double score = 0;
    int j = 0;         ///< 角度网格索引
    // 分数降序；同分时按位置/角度索引打破平局，保证多线程合并后结果可重复
    bool operator<(const Pose& o) const
    {
        if (score != o.score)
            return score > o.score;
        if (row != o.row)
            return row < o.row;
        if (col != o.col)
            return col < o.col;
        return j < o.j;
    }
};

/// 统计候选覆盖多少个互不相同的 cell（即"多少个可能的目标位置"）。
/// 用来给每个位置保留固定数量的角度假设，见下面两个调用点。
inline int countCells(const std::vector<Pose>& v, double cell)
{
    std::unordered_set<uint64_t> s;
    s.reserve(v.size());
    for (const Pose& p : v)
    {
        const int64_t r = (int64_t)std::floor(p.row / cell);
        const int64_t c = (int64_t)std::floor(p.col / cell);
        s.insert(((uint64_t)(uint32_t)(int32_t)r << 32) | (uint32_t)(int32_t)c);
    }
    return (int)s.size();
}

/// 候选名额按"空间位置"轮转分配：先给每个位置（cell 网格）发它分数最高的
/// 假设，再发第二高的，直到 cap。角度范围一宽（比如 360°），同一个物体会
/// 产生几十个角度副本，直接用全局分数截断会让少数目标吃光名额，其余目标
/// 在细化前就被丢掉（实测 0–360° 只剩 93–115/161）。
/// 注意只在候选数超过 cap 时才轮转：不超限时保持原样，避免对称件
/// （矩形 90°/180° 多个等价角度）的合法假设被误删。
inline std::vector<Pose> pickByPosition(const std::vector<Pose>& sortedByScore, int cap,
                                        double cell)
{
    if ((int)sortedByScore.size() <= cap)
        return sortedByScore;

    std::unordered_map<uint64_t, int> idOf;
    std::vector<std::vector<int>> bins;
    bins.reserve(sortedByScore.size() / 2 + 1);
    for (int i = 0; i < (int)sortedByScore.size(); ++i)
    {
        const int64_t r = (int64_t)std::floor(sortedByScore[i].row / cell);
        const int64_t c = (int64_t)std::floor(sortedByScore[i].col / cell);
        const uint64_t key = ((uint64_t)(uint32_t)(int32_t)r << 32) | (uint32_t)(int32_t)c;
        auto it = idOf.find(key);
        int id;
        if (it == idOf.end())
        {
            id = (int)bins.size();
            idOf.emplace(key, id);
            bins.emplace_back();
        }
        else
        {
            id = it->second;
        }
        bins[id].push_back(i);
    }

    std::vector<Pose> keep;
    keep.reserve(cap);
    for (size_t k = 0; (int)keep.size() < cap; ++k)
    {
        bool any = false;
        for (const std::vector<int>& b : bins)
        {
            if (k >= b.size())
                continue;
            keep.push_back(sortedByScore[b[k]]);
            any = true;
            if ((int)keep.size() >= cap)
                break;
        }
        if (!any)
            break;
    }
    return keep;
}

/// 预旋转视图中的一个模型点：整数偏移 + 双线性权重 + 旋转后的单位方向
struct KPoint
{
    int iR, iC;
    float w00, w01, w10, w11;
    float dR, dC;
};

struct View
{
    std::vector<KPoint> pts;  ///< 尾部补零到 8 的倍数
    int n = 0;                ///< 真实点数（算分时除以它）
};

View makeView(const std::vector<ModelPoint>& mp, double ang)
{
    View v;
    v.n = (int)mp.size();
    v.pts.reserve((size_t)v.n + 7);
    const double ca = std::cos(ang), sa = std::sin(ang);
    for (const ModelPoint& p : mp)
    {
        const float offR = (float)(-sa * p.col + ca * p.row);
        const float offC = (float)(ca * p.col + sa * p.row);
        const float dR = (float)(-sa * p.dCol + ca * p.dRow);
        const float dC = (float)(ca * p.dCol + sa * p.dRow);

        const int iR = (int)std::floor(offR);
        const int iC = (int)std::floor(offC);
        const float fR = offR - iR;
        const float fC = offC - iC;
        KPoint kp;
        kp.iR = iR;
        kp.iC = iC;
        kp.w00 = (1.f - fC) * (1.f - fR);
        kp.w01 = fC * (1.f - fR);
        kp.w10 = (1.f - fC) * fR;
        kp.w11 = fC * fR;
        kp.dR = dR;
        kp.dC = dC;
        v.pts.push_back(kp);
    }
    while (v.pts.size() % 8)
    {
        KPoint z;
        std::memset(&z, 0, sizeof(z));
        v.pts.push_back(z);
    }
    return v;
}

/// 局部边缘网格：桶只覆盖候选 ROI，避免全图 370k 个空桶
class EdgeGrid
{
public:
    // CSR 桶（计数 + 前缀和 + 索引），不用 vector<vector<int>>：后者每个候选
    // 要建 600 多个小 vector，分配开销比 ICP 本身还大。
    EdgeGrid(const std::vector<ImageEdge>& pts, const cv::Rect& roi, int cell = 3)
        : pts_(pts), roi_(roi), cell_(cell)
    {
        gw_ = std::max(1, (roi.width + cell - 1) / cell);
        gh_ = std::max(1, (roi.height + cell - 1) / cell);
        const size_t nb = (size_t)gw_ * gh_;
        start_.assign(nb + 1, 0);
        auto binOf = [&](int i) {
            const int gx = std::min(gw_ - 1, std::max(0, (int)((pts[i].col - roi.x) / cell)));
            const int gy = std::min(gh_ - 1, std::max(0, (int)((pts[i].row - roi.y) / cell)));
            return (size_t)gy * gw_ + gx;
        };
        for (int i = 0; i < (int)pts.size(); ++i)
            ++start_[binOf(i) + 1];
        for (size_t b = 1; b <= nb; ++b)
            start_[b] += start_[b - 1];
        items_.resize(pts.size());
        std::vector<int> cursor(start_.begin(), start_.end() - 1);
        for (int i = 0; i < (int)pts.size(); ++i)
            items_[cursor[binOf(i)]++] = i;
    }

    int nearest(double r, double c, double maxDist) const
    {
        const double lr = r - roi_.y, lc = c - roi_.x;
        if (lr < -maxDist || lc < -maxDist || lr > roi_.height + maxDist ||
            lc > roi_.width + maxDist)
            return -1;
        // 只扫真正可能落在 maxDist 方框内的桶。原来固定扫 3×3 桶，cell=6 时
        // 相当于每次比较 18×18 区域，而搜索半径只有 3px —— 多扫了 4 倍的点。
        const int x0 = std::max(0, (int)std::floor((lc - maxDist) / cell_));
        const int x1 = std::min(gw_ - 1, (int)std::floor((lc + maxDist) / cell_));
        const int y0 = std::max(0, (int)std::floor((lr - maxDist) / cell_));
        const int y1 = std::min(gh_ - 1, (int)std::floor((lr + maxDist) / cell_));
        int best = -1;
        double bd = maxDist * maxDist;
        for (int yy = y0; yy <= y1; ++yy)
            for (int xx = x0; xx <= x1; ++xx)
            {
                const size_t b = (size_t)yy * gw_ + xx;
                for (int k = start_[b]; k < start_[b + 1]; ++k)
                {
                    const int idx = items_[k];
                    const double dr = pts_[idx].row - r;
                    const double dc = pts_[idx].col - c;
                    const double d2 = dr * dr + dc * dc;
                    if (d2 < bd)
                    {
                        bd = d2;
                        best = idx;
                    }
                }
            }
        return best;
    }

    const ImageEdge& edge(int i) const { return pts_[i]; }

private:
    const std::vector<ImageEdge>& pts_;
    cv::Rect roi_;
    int cell_ = 3, gw_ = 1, gh_ = 1;
    std::vector<int> start_;  // 桶前缀和，长度 nbins+1
    std::vector<int> items_;  // 每个桶里的点下标
};

/**
 * 点到线 ICP：对每个模型点找最近的亚像素边缘点，用
 * 「模型点到该边缘切线的距离」做残差，解 (dRow, dCol, dAngle) 的
 * 加权最小二乘并迭代。HALCON 的 IPAbstand_pl + 直线拟合等价做法。
 */
inline Pose refinePose(const std::vector<ModelPoint>& pts, const EdgeGrid& grid, Pose p,
                       double maxCorrespond)
{
    const int n = (int)pts.size();
    if (n < 6)
        return p;

    for (int iter = 0; iter < 15; ++iter)
    {
        const double ca = std::cos(p.angle), sa = std::sin(p.angle);
        double A00 = 0, A01 = 0, A02 = 0, A11 = 0, A12 = 0, A22 = 0;
        double b0 = 0, b1 = 0, b2 = 0;
        int used = 0;

        for (int i = 0; i < n; ++i)
        {
            const ModelPoint& mp = pts[i];
            const double pr = p.row + (-sa * mp.col + ca * mp.row);
            const double pc = p.col + (ca * mp.col + sa * mp.row);
            const int ei = grid.nearest(pr, pc, maxCorrespond);
            if (ei < 0)
                continue;
            const ImageEdge& e = grid.edge(ei);

            const double res = e.nRow * (e.row - pr) + e.nCol * (e.col - pc);
            const double jt = -e.nRow * (-ca * mp.col - sa * mp.row) -
                              e.nCol * (-sa * mp.col + ca * mp.row);
            const double j0 = -e.nRow;
            const double j1 = -e.nCol;

            A00 += j0 * j0;
            A01 += j0 * j1;
            A02 += j0 * jt;
            A11 += j1 * j1;
            A12 += j1 * jt;
            A22 += jt * jt;
            b0 -= j0 * res;
            b1 -= j1 * res;
            b2 -= jt * res;
            ++used;
        }
        if (used < 6)
            break;

        A00 += 1e-3 * used;
        A11 += 1e-3 * used;
        A22 += 1e-4 * used;

        const double det = A00 * (A11 * A22 - A12 * A12) - A01 * (A01 * A22 - A12 * A02) +
                           A02 * (A01 * A12 - A11 * A02);
        if (std::fabs(det) < 1e-12)
            break;
        const double x0 = (b0 * (A11 * A22 - A12 * A12) - A01 * (b1 * A22 - A12 * b2) +
                           A02 * (b1 * A12 - A11 * b2)) / det;
        const double x1 = (A00 * (b1 * A22 - A12 * b2) - b0 * (A01 * A22 - A12 * A02) +
                           A02 * (A01 * b2 - b1 * A02)) / det;
        const double x2 = (A00 * (A11 * b2 - b1 * A12) - A01 * (A01 * b2 - b1 * A02) +
                           b0 * (A01 * A12 - A11 * A02)) / det;

        const double step = std::sqrt(x0 * x0 + x1 * x1);
        const double k = (step > 2.0) ? 2.0 / step : 1.0;
        p.row += k * x0;
        p.col += k * x1;
        p.angle += std::max(-0.05, std::min(0.05, k * x2));

        if (step < 1e-4 && std::fabs(x2) < 1e-6)
            break;
    }
    return p;
}

enum MetricMode
{
    kSigned = 0,
    kGlobal = 1,
    kLocal = 2
};

inline float finalizeScore(float sum, int n, int mode)
{
    if (n <= 0)
        return 0.f;
    float s = sum / (float)n;
    if (mode == kGlobal)
        s = std::fabs(s);
    else if (mode == kSigned)
        s = s < 0.f ? 0.f : s;
    return s > 1.f ? 1.f : s;
}

/// 标量打分（细化 / 子像素用）。rowP/colP 是加过 padding 的坐标。
inline float scoreViewScalar(const View& v, const float* gx, const float* gy, int stride,
                             int rowP, int colP, float minContrast2, int mode)
{
    const int n = v.n;
    if (n <= 0)
        return 0.f;
    float sum = 0.f;
    for (int i = 0; i < n; ++i)
    {
        const KPoint& p = v.pts[i];
        const int base = (rowP + p.iR) * stride + (colP + p.iC);
        const float* gp = gx + base;
        const float* hp = gy + base;
        const float vx = p.w00 * gp[0] + p.w01 * gp[1] + p.w10 * gp[stride] + p.w11 * gp[stride + 1];
        const float vy = p.w00 * hp[0] + p.w01 * hp[1] + p.w10 * hp[stride] + p.w11 * hp[stride + 1];
        const float m2 = vx * vx + vy * vy;
        if (m2 > minContrast2)
        {
            float dot = p.dR * vy + p.dC * vx;
            if (mode == kLocal)
                dot = std::fabs(dot);
            sum += dot * (1.f / std::sqrt(m2));
        }
    }
    return sum;
}

/// 连续位姿打分（子像素输出用）：按解析旋转 + 双线性采样，不依赖预生成视图。
inline float scoreContinuous(const std::vector<ModelPoint>& pts, const cv::Mat& gxP,
                             const cv::Mat& gyP, int stride, double row, double col, double ang,
                             int pad, float minContrast2, int mode)
{
    const int n = (int)pts.size();
    if (n <= 0)
        return 0.f;
    const double ca = std::cos(ang), sa = std::sin(ang);
    const float* gp = gxP.ptr<float>(0);
    const float* hp = gyP.ptr<float>(0);
    float sum = 0.f;
    for (int i = 0; i < n; ++i)
    {
        const ModelPoint& p = pts[i];
        const double pr = row + (-sa * p.col + ca * p.row);
        const double pc = col + (ca * p.col + sa * p.row);
        const double rr = pr + pad, cc = pc + pad;
        const int r0 = (int)std::floor(rr), c0 = (int)std::floor(cc);
        const float fr = (float)(rr - r0), fc = (float)(cc - c0);
        const int idx = r0 * stride + c0;
        const float vx = (1 - fc) * (1 - fr) * gp[idx] + fc * (1 - fr) * gp[idx + 1] +
                         (1 - fc) * fr * gp[idx + stride] + fc * fr * gp[idx + stride + 1];
        const float vy = (1 - fc) * (1 - fr) * hp[idx] + fc * (1 - fr) * hp[idx + 1] +
                         (1 - fc) * fr * hp[idx + stride] + fc * fr * hp[idx + stride + 1];
        const float m2 = vx * vx + vy * vy;
        if (m2 > minContrast2)
        {
            const double mdr = -sa * p.dCol + ca * p.dRow;
            const double mdc = ca * p.dCol + sa * p.dRow;
            float dot = (float)(mdr * vy + mdc * vx);
            if (mode == kLocal)
                dot = std::fabs(dot);
            sum += dot * (1.f / std::sqrt(m2));
        }
    }
    return finalizeScore(sum, n, mode);
}

// FMA：MSVC 在 /arch:AVX2 下提供 _mm256_fmadd_ps；GCC/Clang 需要 __FMA__。
#if defined(__FMA__) || (defined(_MSC_VER) && defined(__AVX2__))
#define SBM_HAS_FMA 1
#endif

// 打分内核里的三个收缩式。都依赖调用处的局部名（w00..w11 / stride / p），
// 这是本文件内部的私有约定，宏紧跟内核定义，不外泄。
#ifdef SBM_HAS_FMA
// vx = w00*x[0] + w01*x[1] + w10*x[s] + w11*x[s+1]
#define SBM_BILINEAR(dst, ptr)                                                             \
    const __m256 dst = _mm256_fmadd_ps(                                                    \
        w11, _mm256_loadu_ps((ptr) + stride + 1),                                          \
        _mm256_fmadd_ps(w10, _mm256_loadu_ps((ptr) + stride),                              \
                        _mm256_fmadd_ps(w01, _mm256_loadu_ps((ptr) + 1),                   \
                                        _mm256_mul_ps(w00, _mm256_loadu_ps(ptr)))))
#define SBM_M2(dst, x, y)                                                                  \
    const __m256 dst = _mm256_fmadd_ps((y), (y), _mm256_mul_ps((x), (x)))
#define SBM_DOT(dst, x, y)                                                                 \
    dst = _mm256_fmadd_ps(_mm256_set1_ps(p.dC), (x), _mm256_mul_ps(_mm256_set1_ps(p.dR), (y)))
#else
#define SBM_BILINEAR(dst, ptr)                                                             \
    const __m256 dst = _mm256_add_ps(                                                      \
        _mm256_add_ps(_mm256_mul_ps(w00, _mm256_loadu_ps(ptr)),                            \
                      _mm256_mul_ps(w01, _mm256_loadu_ps((ptr) + 1))),                     \
        _mm256_add_ps(_mm256_mul_ps(w10, _mm256_loadu_ps((ptr) + stride)),                 \
                      _mm256_mul_ps(w11, _mm256_loadu_ps((ptr) + stride + 1))))
#define SBM_M2(dst, x, y)                                                                  \
    const __m256 dst = _mm256_add_ps(_mm256_mul_ps((x), (x)), _mm256_mul_ps((y), (y)))
#define SBM_DOT(dst, x, y)                                                                 \
    dst = _mm256_add_ps(_mm256_mul_ps(_mm256_set1_ps(p.dR), (y)),                          \
                        _mm256_mul_ps(_mm256_set1_ps(p.dC), (x)))
#endif

/**
 * AVX2：一次给同一行的 8 个候选列打分。
 * 每个模型点用两次 8 宽 load + 双线性权重（权重对整行恒定，见 makeView）。
 * 每处理 8 个模型点检查一次贪心阈值；8 个 lane 全部低于阈值就整组停止。
 * 输出 -1 表示该 lane 已被早停淘汰（分数不完整，不能作为候选）。
 *
 * 也可当"无早停的 8 列批量打分"用（target<0 时阈值恒不触发），
 * 细化阶段的 5 个相邻列、子像素 3×3 都用它一次算完。
 */
inline void scoreRow8(const View& v, const float* gx, const float* gy, int stride, int rowP,
                      int c0P, float minContrast2, int mode, float target, float greediness,
                      float* out8)
{
    const int n = v.n;
    if (n <= 0)
    {
        for (int q = 0; q < 8; ++q)
            out8[q] = -1.f;
        return;
    }
    const int np = (int)v.pts.size();
    // 早停阈值。默认照 HALCON（Greediness.analysis.md，已确证）：
    //   g' = min(g, 0.99999988),  e = (1 - g'·s)/(1 - g')
    //   thr(k) = min(k·s, k·e + (s-1)·n)          // 每 8 个模型点检查一次
    // 旧公式 s·n - (n-k)(2-g) 几乎不剪枝（实测细层慢 2–4 倍），
    // 用 SBM_GREEDY_LINEAR=1 可切回做 A/B。
    // target < 0 表示“批量打分、不早停”（细化/3×3 复用内核），直接跳过检查。
    static const bool kLinearGreedy = std::getenv("SBM_GREEDY_LINEAR") != nullptr;
    const bool noPrune = (target < 0.f);
    const float gs = std::max(0.f, std::min(greediness, 0.99999988f));
    const float eLine = (1.f - gs * target) / (1.f - gs);
    const __m256 vmin2 = _mm256_set1_ps(minContrast2);
    const __m256 veps = _mm256_set1_ps(1e-12f);
    const __m256 vsign = _mm256_set1_ps(-0.0f);
    __m256 sum = _mm256_setzero_ps();
    __m256 valid = _mm256_castsi256_ps(_mm256_set1_epi32(-1));

#define SBM_ACC(KP)                                                                          \
    do {                                                                                     \
        const KPoint& p = (KP);                                                              \
        const int base = (rowP + p.iR) * stride + (c0P + p.iC);                              \
        const float* gp = gx + base;                                                         \
        const float* hp = gy + base;                                                         \
        const __m256 w00 = _mm256_set1_ps(p.w00), w01 = _mm256_set1_ps(p.w01);               \
        const __m256 w10 = _mm256_set1_ps(p.w10), w11 = _mm256_set1_ps(p.w11);               \
        /* 双线性 = w00*g00 + w01*g01 + w10*g10 + w11*g11，用 FMA 收缩成 1 mul + 3 fma */ \
        SBM_BILINEAR(vx, gp);                                                                \
        SBM_BILINEAR(vy, hp);                                                                \
        SBM_M2(m2, vx, vy);                                                                  \
        const __m256 mask = _mm256_cmp_ps(m2, vmin2, _CMP_GT_OQ);                            \
        const __m256 inv = _mm256_rsqrt_ps(_mm256_max_ps(m2, veps));                         \
        __m256 dot;                                                                          \
        SBM_DOT(dot, vx, vy);                                                                \
        if (mode == kLocal)                                                                  \
            dot = _mm256_andnot_ps(vsign, dot);                                              \
        sum = _mm256_add_ps(sum, _mm256_and_ps(mask, _mm256_mul_ps(dot, inv)));              \
    } while (0)

    for (int i = 0; i < np; i += 8)
    {
        SBM_ACC(v.pts[i + 0]);
        SBM_ACC(v.pts[i + 1]);
        SBM_ACC(v.pts[i + 2]);
        SBM_ACC(v.pts[i + 3]);
        SBM_ACC(v.pts[i + 4]);
        SBM_ACC(v.pts[i + 5]);
        SBM_ACC(v.pts[i + 6]);
        SBM_ACC(v.pts[i + 7]);

        if (!noPrune)
        {
            const int k = std::min(i + 8, n);
            float thr;
            if (kLinearGreedy)
                thr = target * (float)n - (float)(n - k) * (2.f - gs);
            else
                thr = std::min((float)k * target,
                               (float)k * eLine + (target - 1.f) * (float)n);
            const __m256 cur = (mode == kGlobal) ? _mm256_andnot_ps(vsign, sum) : sum;
            const __m256 alive = _mm256_cmp_ps(cur, _mm256_set1_ps(thr), _CMP_GE_OQ);
            valid = _mm256_and_ps(valid, alive);
            if (_mm256_movemask_ps(valid) == 0)
            {
                for (int q = 0; q < 8; ++q)
                    out8[q] = -1.f;
                return;
            }
        }
    }
#undef SBM_ACC

    __m256 res = _mm256_mul_ps(sum, _mm256_set1_ps(1.f / (float)n));
    if (mode == kGlobal)
        res = _mm256_andnot_ps(vsign, res);
    else if (mode == kSigned)
        res = _mm256_max_ps(res, _mm256_setzero_ps());
    res = _mm256_min_ps(res, _mm256_set1_ps(1.f));
    res = _mm256_blendv_ps(_mm256_set1_ps(-1.f), res, valid);
    _mm256_storeu_ps(out8, res);
}

// ---------------------------------------------------------------- 子像素 LSQ

/// 3×3×3 二次曲面设计矩阵的伪逆（只算一次）
struct QuadraticDesign
{
    double P3[10][27];  // [1,x,y,t,x²,y²,t²,xy,xt,yt]
    double P2[6][9];    // [1,x,y,x²,y²,xy]

    QuadraticDesign()
    {
        // 27 个样本：dt,dy,dx ∈ {-1,0,1}
        double A[27][10];
        int row = 0;
        for (int dt = -1; dt <= 1; ++dt)
            for (int dy = -1; dy <= 1; ++dy)
                for (int dx = -1; dx <= 1; ++dx)
                {
                    const double x = dx, y = dy, t = dt;
                    A[row][0] = 1;
                    A[row][1] = x;
                    A[row][2] = y;
                    A[row][3] = t;
                    A[row][4] = x * x;
                    A[row][5] = y * y;
                    A[row][6] = t * t;
                    A[row][7] = x * y;
                    A[row][8] = x * t;
                    A[row][9] = y * t;
                    ++row;
                }
        pseudoInverse(&A[0][0], 27, 10, &P3[0][0]);

        double B[9][6];
        row = 0;
        for (int dy = -1; dy <= 1; ++dy)
            for (int dx = -1; dx <= 1; ++dx)
            {
                const double x = dx, y = dy;
                B[row][0] = 1;
                B[row][1] = x;
                B[row][2] = y;
                B[row][3] = x * x;
                B[row][4] = y * y;
                B[row][5] = x * y;
                ++row;
            }
        pseudoInverse(&B[0][0], 9, 6, &P2[0][0]);
    }

    static void pseudoInverse(const double* A, int rows, int cols, double* P)
    {
        // G = AᵀA, 求 G⁻¹, P = G⁻¹Aᵀ
        double G[10][10] = {{0}};
        for (int i = 0; i < cols; ++i)
            for (int j = 0; j < cols; ++j)
            {
                double s = 0;
                for (int k = 0; k < rows; ++k)
                    s += A[k * cols + i] * A[k * cols + j];
                G[i][j] = s;
            }
        double inv[10][10];
        invert(G, cols, inv);

        for (int i = 0; i < cols; ++i)
            for (int k = 0; k < rows; ++k)
            {
                double s = 0;
                for (int j = 0; j < cols; ++j)
                    s += inv[i][j] * A[k * cols + j];
                P[i * rows + k] = s;
            }
    }

    static void invert(double M[10][10], int n, double out[10][10])
    {
        double aug[10][20] = {{0}};
        for (int i = 0; i < n; ++i)
        {
            for (int j = 0; j < n; ++j)
                aug[i][j] = M[i][j];
            aug[i][n + i] = 1.0;
        }
        for (int col = 0; col < n; ++col)
        {
            int piv = col;
            for (int r = col + 1; r < n; ++r)
                if (std::fabs(aug[r][col]) > std::fabs(aug[piv][col]))
                    piv = r;
            if (std::fabs(aug[piv][col]) < 1e-14)
                continue;
            if (piv != col)
                for (int j = 0; j < 2 * n; ++j)
                    std::swap(aug[piv][j], aug[col][j]);
            const double d = aug[col][col];
            for (int j = 0; j < 2 * n; ++j)
                aug[col][j] /= d;
            for (int r = 0; r < n; ++r)
            {
                if (r == col)
                    continue;
                const double f = aug[r][col];
                if (f == 0)
                    continue;
                for (int j = 0; j < 2 * n; ++j)
                    aug[r][j] -= f * aug[col][j];
            }
        }
        for (int i = 0; i < n; ++i)
            for (int j = 0; j < n; ++j)
                out[i][j] = aug[i][n + j];
    }
};

const QuadraticDesign& quadDesign()
{
    static const QuadraticDesign d;
    return d;
}

inline double parabPeak(double a, double b, double c)
{
    const double den = a - 2.0 * b + c;
    if (den >= -1e-12)
        return 0.0;
    const double t = 0.5 * (a - c) / den;
    return std::fabs(t) <= 0.5 ? t : 0.0;
}

/**
 * 对 27 个分数（dt,dy,dx ∈ {-1,0,1}）做二次曲面拟合。
 * 返回 (dx, dy, dt)；失败时退回逐轴抛物线。
 */
void fitQuadratic(const double s[27], bool hasAngle, double& dx, double& dy, double& dt)
{
    const QuadraticDesign& D = quadDesign();
    const int C = hasAngle ? 10 : 6;

    double coeff[10] = {0};
    if (hasAngle)
    {
        for (int i = 0; i < 10; ++i)
        {
            double v = 0;
            for (int k = 0; k < 27; ++k)
                v += D.P3[i][k] * s[k];
            coeff[i] = v;
        }
    }
    else
    {
        // 只取中间角度切片（索引 9..17），按 9 个样本拟合
        double s9[9];
        for (int k = 0; k < 9; ++k)
            s9[k] = s[9 + k];
        for (int i = 0; i < 6; ++i)
        {
            double v = 0;
            for (int k = 0; k < 9; ++k)
                v += D.P2[i][k] * s9[k];
            coeff[i] = v;
        }
    }

    bool ok = false;
    if (hasAngle)
    {
        const double c1 = coeff[1], c2 = coeff[2], c3 = coeff[3];
        const double c4 = coeff[4], c5 = coeff[5], c6 = coeff[6];
        const double c7 = coeff[7], c8 = coeff[8], c9 = coeff[9];
        const double h00 = 2 * c4, h11 = 2 * c5, h22 = 2 * c6;
        const double h01 = c7, h02 = c8, h12 = c9;
        const double det = h00 * (h11 * h22 - h12 * h12) - h01 * (h01 * h22 - h12 * h02) +
                           h02 * (h01 * h12 - h11 * h02);
        if (h00 < 0 && (h00 * h11 - h01 * h01) > 0 && det < 0 && std::fabs(det) > 1e-12)
        {
            const double g0 = -c1, g1 = -c2, g2 = -c3;
            dx = (g0 * (h11 * h22 - h12 * h12) - h01 * (g1 * h22 - h12 * g2) +
                  h02 * (g1 * h12 - h11 * g2)) / det;
            dy = (h00 * (g1 * h22 - h12 * g2) - g0 * (h01 * h22 - h12 * h02) +
                  h02 * (h01 * g2 - g1 * h02)) / det;
            dt = (h00 * (h11 * g2 - g1 * h12) - h01 * (h01 * g2 - g1 * h02) +
                  g0 * (h01 * h12 - h11 * h02)) / det;
            ok = std::fabs(dx) <= 0.501 && std::fabs(dy) <= 0.501 && std::fabs(dt) <= 0.501;
        }
    }
    else
    {
        const double c1 = coeff[1], c2 = coeff[2];
        const double c3 = coeff[3], c4 = coeff[4], c5 = coeff[5];
        const double h00 = 2 * c3, h11 = 2 * c4, h01 = c5;
        const double det = h00 * h11 - h01 * h01;
        if (h00 < 0 && det > 0 && std::fabs(det) > 1e-12)
        {
            const double g0 = -c1, g1 = -c2;
            dx = (g0 * h11 - h01 * g1) / det;
            dy = (h00 * g1 - h01 * g0) / det;
            ok = std::fabs(dx) <= 0.501 && std::fabs(dy) <= 0.501;
        }
    }

    if (!ok)
    {
        // 逐轴抛物线：中心行/列/角度
        const double center = s[13];
        dx = parabPeak(s[12], center, s[14]);
        dy = parabPeak(s[10], center, s[16]);
        dt = hasAngle ? parabPeak(s[4], center, s[22]) : 0.0;
    }
}

// ---------------------------------------------------------------- 结果重叠抑制

struct PtD
{
    double x, y;
};

inline double cross3(const PtD& a, const PtD& b, const PtD& c)
{
    return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
}

void clipConvex(const std::vector<PtD>& subj, const std::vector<PtD>& clip,
                std::vector<PtD>& out)
{
    out = subj;
    for (size_t i = 0; i < clip.size() && !out.empty(); ++i)
    {
        const PtD& a = clip[i];
        const PtD& b = clip[(i + 1) % clip.size()];
        std::vector<PtD> in;
        in.reserve(out.size() + 4);
        PtD prev = out.back();
        double prevSide = cross3(a, b, prev);
        for (size_t j = 0; j < out.size(); ++j)
        {
            const PtD& cur = out[j];
            const double curSide = cross3(a, b, cur);
            if (prevSide >= 0 && curSide >= 0)
                in.push_back(cur);
            else if (prevSide >= 0 && curSide < 0)
            {
                const double t = prevSide / (prevSide - curSide);
                in.push_back({prev.x + t * (cur.x - prev.x), prev.y + t * (cur.y - prev.y)});
            }
            else if (prevSide < 0 && curSide >= 0)
            {
                const double t = prevSide / (prevSide - curSide);
                in.push_back({prev.x + t * (cur.x - prev.x), prev.y + t * (cur.y - prev.y)});
                in.push_back(cur);
            }
            prev = cur;
            prevSide = curSide;
        }
        out.swap(in);
    }
}

double polyArea(const std::vector<PtD>& p)
{
    if (p.size() < 3)
        return 0;
    double a = 0;
    for (size_t i = 0; i < p.size(); ++i)
    {
        const PtD& q = p[i];
        const PtD& r = p[(i + 1) % p.size()];
        a += q.x * r.y - r.x * q.y;
    }
    return std::fabs(a) * 0.5;
}

struct ModelRect
{
    double rMin = 0, rMax = 0, cMin = 0, cMax = 0;
};

ModelRect modelRect(const ShapeModel& m)
{
    ModelRect r;
    const std::vector<ModelPoint>& pts = m.levels[0].points;
    r.rMin = r.cMin = std::numeric_limits<double>::max();
    r.rMax = r.cMax = -std::numeric_limits<double>::max();
    for (const ModelPoint& p : pts)
    {
        r.rMin = std::min(r.rMin, (double)p.row);
        r.rMax = std::max(r.rMax, (double)p.row);
        r.cMin = std::min(r.cMin, (double)p.col);
        r.cMax = std::max(r.cMax, (double)p.col);
    }
    return r;
}

void rectCorners(const ModelRect& m, double row, double col, double ang, PtD out[4])
{
    const double ca = std::cos(ang), sa = std::sin(ang);
    const double rc[4] = {m.rMin, m.rMin, m.rMax, m.rMax};
    const double cc[4] = {m.cMin, m.cMax, m.cMax, m.cMin};
    for (int i = 0; i < 4; ++i)
    {
        out[i].y = row + (-sa * cc[i] + ca * rc[i]);
        out[i].x = col + (ca * cc[i] + sa * rc[i]);
    }
}

double rectOverlapRatio(const ModelRect& m, const Pose& a, const Pose& b, double minArea)
{
    PtD ca[4], cb[4];
    rectCorners(m, a.row, a.col, a.angle, ca);
    rectCorners(m, b.row, b.col, b.angle, cb);

    double ay0 = ca[0].y, ay1 = ca[0].y, ax0 = ca[0].x, ax1 = ca[0].x;
    double by0 = cb[0].y, by1 = cb[0].y, bx0 = cb[0].x, bx1 = cb[0].x;
    for (int i = 1; i < 4; ++i)
    {
        ay0 = std::min(ay0, ca[i].y);
        ay1 = std::max(ay1, ca[i].y);
        ax0 = std::min(ax0, ca[i].x);
        ax1 = std::max(ax1, ca[i].x);
        by0 = std::min(by0, cb[i].y);
        by1 = std::max(by1, cb[i].y);
        bx0 = std::min(bx0, cb[i].x);
        bx1 = std::max(bx1, cb[i].x);
    }
    if (ay1 <= by0 || by1 <= ay0 || ax1 <= bx0 || bx1 <= ax0)
        return 0;

    std::vector<PtD> sa(ca, ca + 4), sb(cb, cb + 4), inter;
    clipConvex(sa, sb, inter);
    const double area = polyArea(inter);
    return minArea > 0 ? area / minArea : 0;
}

} // namespace

std::vector<Match> FindShapeModel(const cv::Mat& image, const ShapeModel& model,
                                  double angleStart, double angleExtent, double minScore,
                                  int numMatches, double maxOverlap, const std::string& subPixel,
                                  int numLevels, double greediness)
{
    if (model.levels.empty())
        throw std::invalid_argument("halcon_shape: empty model");
    if (image.empty())
        throw std::invalid_argument("halcon_shape: empty search image");

    cv::Mat gray = toGray(image);

    const double tStart = nowMs();

    int useLevels = (numLevels > 0) ? numLevels : (int)model.levels.size();
    useLevels = std::min(useLevels, (int)model.levels.size());
    useLevels = std::max(useLevels, 1);

    // ---------------- 角度网格（以请求范围为基准，与查询参数一一对应）
    double step0 = model.angleStep > 0 ? model.angleStep : autoAngleStep(model.maxRadius);
    if (angleExtent < 0)
        angleExtent = -angleExtent;
    int nAngles = 1;
    if (angleExtent > 1e-12)
        nAngles = std::max(1, (int)std::lround(angleExtent / step0) + 1);
    const double angleStepEff = (nAngles > 1) ? angleExtent / (nAngles - 1) : 0.0;

    if (sbmDebug())
        std::fprintf(stderr, "[dbg] useLevels=%d img=%dx%d nAngles=%d stepEff=%.6f levels=%d\n",
                     useLevels, gray.cols, gray.rows, nAngles, angleStepEff,
                     (int)model.levels.size());

    // ---------------- 搜索图金字塔 + 每层梯度（带小 padding，省掉内核边界判断）
    std::vector<cv::Mat> pyr = buildPyramid(gray, useLevels);
    const double tPyr = nowMs();

    std::vector<cv::Mat> gxP(useLevels), gyP(useLevels);
    std::vector<int> padP(useLevels), strideP(useLevels), rowsP(useLevels), colsP(useLevels);
    std::vector<int> rLo(useLevels), rHi(useLevels), cLo(useLevels), cHi(useLevels);

    for (int l = 0; l < useLevels; ++l)
    {
        double maxRad = 0;
        for (const ModelPoint& p : model.levels[l].points)
            maxRad = std::max(maxRad, std::sqrt((double)p.row * p.row + (double)p.col * p.col));
        // 按该层模型最大半径扩边：候选位置可以覆盖整幅图，模板贴满整图时
        // 也能匹配（case1 的整图自匹配）。多扩 16 给双线性/8 lane 留余量。
        const int pad = (int)std::ceil(maxRad) + 16;
        padP[l] = pad;
        cv::Mat padded;
        const double tb0 = nowMs();
        cv::copyMakeBorder(pyr[l], padded, pad, pad, pad, pad, cv::BORDER_REPLICATE);
        const double tb1 = nowMs();
        sobelBoth(padded, gxP[l], gyP[l], /*clampEdges=*/false);
        const double tb2 = nowMs();
        if (sbmDebug())
            std::fprintf(stderr, "[dbg] L%d border=%.1f sobel=%.1f\n", l, tb1 - tb0, tb2 - tb1);
        strideP[l] = gxP[l].cols;
        rowsP[l] = pyr[l].rows;
        colsP[l] = pyr[l].cols;
        rLo[l] = 1;
        rHi[l] = rowsP[l] - 2;
        cLo[l] = 1;
        cHi[l] = colsP[l] - 2;
        if (sbmDebug())
            std::fprintf(stderr, "[dbg] L%d rad=%.2f pad=%d size=%dx%d pts=%zu\n", l, maxRad,
                         pad, colsP[l], rowsP[l], model.levels[l].points.size());
    }
    const double tGrad = nowMs();

    // ---------------- 预旋转视图：按需生成
    // 宽角度范围 + 大模板时（0–360°、550px），全量预生成 = 几百个角度 × 上万点，
    // 光 makeView 就要 200ms 以上。这里只生成真正会被用到的角度：
    //   顶层 = 粗角度网格；第 l 层 = 当前候选的 j ± idxStep；第 0 层 = c.j 与 c.j±1。
    std::vector<std::vector<View>> views(useLevels);
    std::vector<std::vector<char>> viewBuilt(useLevels);
    for (int l = 0; l < useLevels; ++l)
    {
        views[l].resize(nAngles);
        viewBuilt[l].assign(nAngles, 0);
    }
    auto ensureViews = [&](int l, const std::vector<int>& js) {
        std::vector<int> need;
        need.reserve(js.size());
        for (int j : js)
            if (j >= 0 && j < nAngles && !viewBuilt[l][j])
            {
                viewBuilt[l][j] = 1;
                need.push_back(j);
            }
        if (need.empty())
            return;
#pragma omp parallel for schedule(static)
        for (int k = 0; k < (int)need.size(); ++k)
            views[l][need[k]] =
                makeView(model.levels[l].points, angleStart + need[k] * angleStepEff);
    };

    const int mode = (model.metric == "ignore_local_polarity")
                         ? kLocal
                         : (model.metric == "ignore_global_polarity" ? kGlobal : kSigned);

    float minContrast2 = (float)(model.minContrastUsed * model.minContrastUsed);
    if (minContrast2 <= 0)
        minContrast2 = 1e-6f;

    // ---------------- 顶层：全区域扫描（AVX2 8 列）+ 分数图局部极大
    const int top = useLevels - 1;
    const int strideAng = 1 << top;
    const int nCoarse = (nAngles + strideAng - 1) / strideAng;
    const double coarseThresh = std::max(0.30, minScore - 0.15);

    std::vector<Pose> coarse;
    {
        const int rows = rowsP[top], cols = colsP[top];
        cv::Mat1f scoreMap(rows, cols, -1.f);

        {
            std::vector<int> js;
            js.reserve(nCoarse);
            for (int ai = 0; ai < nCoarse; ++ai)
            {
                const int j = ai * strideAng;
                if (j < nAngles)
                    js.push_back(j);
            }
            ensureViews(top, js);
        }

        for (int ai = 0; ai < nCoarse; ++ai)
        {
            const int j = ai * strideAng;
            if (j >= nAngles)
                break;
            const View& view = views[top][j];
            if (view.n == 0)
                continue;

#pragma omp parallel for schedule(static)
            for (int r = rLo[top]; r <= rHi[top]; ++r)
            {
                float* rowp = scoreMap.ptr<float>(r);
                const int rowP = r + padP[top];
                int c0 = cLo[top];
                for (; c0 + 7 <= cHi[top]; c0 += 8)
                {
                    float s8[8];
                    scoreRow8(view, gxP[top].ptr<float>(0), gyP[top].ptr<float>(0), strideP[top],
                              rowP, c0 + padP[top], minContrast2, mode, (float)coarseThresh,
                              (float)greediness, s8);
                    for (int q = 0; q < 8; ++q)
                        rowp[c0 + q] = s8[q];
                }
                for (; c0 <= cHi[top]; ++c0)
                {
                    const float ss = scoreViewScalar(view, gxP[top].ptr<float>(0),
                                                     gyP[top].ptr<float>(0), strideP[top], rowP,
                                                     c0 + padP[top], minContrast2, mode);
                    rowp[c0] = finalizeScore(ss, view.n, mode);
                }
            }

            // 3×3 局部极大
            std::vector<std::vector<Pose>> tls;
#ifdef _OPENMP
            tls.resize(omp_get_max_threads());
#else
            tls.resize(1);
#endif
#pragma omp parallel for schedule(static)
            for (int r = rLo[top]; r <= rHi[top]; ++r)
            {
#ifdef _OPENMP
                std::vector<Pose>& out = tls[omp_get_thread_num()];
#else
                std::vector<Pose>& out = tls[0];
#endif
                const float* pm = scoreMap.ptr<float>(r);
                const float* pu = scoreMap.ptr<float>(r - 1);
                const float* pd = scoreMap.ptr<float>(r + 1);
                for (int c = cLo[top]; c <= cHi[top]; ++c)
                {
                    const float s = pm[c];
                    if (s < (float)coarseThresh)
                        continue;
                    if (s >= pm[c - 1] && s >= pm[c + 1] && s >= pu[c - 1] && s >= pu[c] &&
                        s >= pu[c + 1] && s >= pd[c - 1] && s >= pd[c] && s >= pd[c + 1])
                        out.push_back(Pose{(double)r, (double)c, angleStart + j * angleStepEff,
                                           (double)s, j});
                }
            }
            for (size_t t = 0; t < tls.size(); ++t)
                coarse.insert(coarse.end(), tls[t].begin(), tls[t].end());

            if (sbmDebug())
            {
                double mn = 0, mx = 0;
                cv::minMaxLoc(scoreMap, &mn, &mx);
                std::fprintf(stderr, "[dbg] angle j=%d mapmax=%.4f\n", j, mx);
            }
        }
    }

    const double tTop = nowMs();

    if (sbmDebug())
    {
        std::sort(coarse.begin(), coarse.end());
        std::fprintf(stderr, "[dbg] coarse raw=%zu top:\n", coarse.size());
        for (size_t i = 0; i < std::min<size_t>(coarse.size(), 5); ++i)
            std::fprintf(stderr, "  s=%.4f r=%.2f c=%.2f j=%d\n", coarse[i].score,
                         coarse[i].row, coarse[i].col, coarse[i].j);
    }

    if (coarse.empty())
        return {};

    // 候选/细化名额的下限按模型大小分档：
    //   小模型（≤600 点）细化一个候选只要几千次点乘，可以养 800/600 个候选
    //   把对称件的真角度一路带到 L0；大模型（几千点）每个候选就是几十万次
    //   运算，名额必须收紧（550px 瓶盖：16 个候选就能稳定找到）。
    const int ptsL0 = (int)model.levels[0].points.size();

    // ---------------- 跨角度候选 NMS（位置 1.5px + 角度 1.5 个粗步长）
    // 不能只按位置抑制：非对称件在同一个粗位置可能有多个角度假设，
    // 正确角度的分数不一定最高，必须把邻近角度都留给细化去判。
    std::sort(coarse.begin(), coarse.end());
    {
        const int floorCand = (ptsL0 <= 600) ? 800 : 128;
        const int candCap = (numMatches > 0) ? std::max(floorCand, numMatches * 8) : 4000;
        std::unordered_map<uint64_t, std::vector<int>> grid;
        std::vector<Pose> keep;
        keep.reserve(coarse.size());
        for (const Pose& p : coarse)
        {
            const int gr = (int)std::floor(p.row * 0.5);
            const int gc = (int)std::floor(p.col * 0.5);
            bool ok = true;
            for (int dr = -1; dr <= 1 && ok; ++dr)
                for (int dc = -1; dc <= 1 && ok; ++dc)
                {
                    const uint64_t key = ((uint64_t)(uint32_t)(gr + dr) << 32) |
                                         (uint32_t)(gc + dc);
                    auto it = grid.find(key);
                    if (it == grid.end())
                        continue;
                    for (int idx : it->second)
                    {
                        const Pose& q = keep[idx];
                        if (std::fabs(p.row - q.row) <= 1.5 &&
                            std::fabs(p.col - q.col) <= 1.5 &&
                            std::abs(p.j - q.j) <= (int)(1.5 * strideAng + 0.5))
                        {
                            ok = false;
                            break;
                        }
                    }
                }
            if (ok)
            {
                keep.push_back(p);
                grid[((uint64_t)(uint32_t)gr << 32) | (uint32_t)gc].push_back((int)keep.size() - 1);
            }
        }
        // 超限时按位置轮转截断，保证每个目标都留住自己的最优角度假设。
        // 每个位置至少给 ~12 个角度名额：对称件（0/90/180/270 多个等价角度）
        // 在粗层的分数几乎一样，按全局分数截断会把真角度挤掉（实测 case2
        // 宽角度搜索会退化成 90°）。
        const int posN = countCells(keep, 5.0);
        const int effCap = std::min(candCap, std::max(64, posN * 12));
        coarse = pickByPosition(keep, effCap, 4.0);
    }

    if (sbmDebug())
    {
        std::fprintf(stderr, "[dbg] coarse after NMS=%zu top:\n", coarse.size());
        for (size_t i = 0; i < std::min<size_t>(coarse.size(), 5); ++i)
            std::fprintf(stderr, "  s=%.4f r=%.2f c=%.2f j=%d\n", coarse[i].score,
                         coarse[i].row, coarse[i].col, coarse[i].j);
    }
    const double tNms = nowMs();

    // ---------------- 逐层细化：5×5 位置 + ±1 个该层角度步长
    for (int l = top - 1; l >= 0; --l)
    {
        const int idxStep = 1 << l;
        const int rows = rowsP[l], cols = colsP[l];
        std::vector<Pose> next(coarse.size());

        {
            std::vector<int> needJ;
            needJ.reserve(coarse.size() * 3);
            for (const Pose& c : coarse)
            {
                needJ.push_back(c.j - idxStep);
                needJ.push_back(c.j);
                needJ.push_back(c.j + idxStep);
            }
            ensureViews(l, needJ);
        }

#pragma omp parallel for schedule(dynamic, 4)
        for (int ci = 0; ci < (int)coarse.size(); ++ci)
        {
            const Pose& c = coarse[ci];
            Pose best;
            best.score = -1;
            const int rr0 = (int)std::lround(c.row * 2.0);
            const int cc0 = (int)std::lround(c.col * 2.0);
            // 同一行的 5 个候选列（cc0-2..cc0+2）用一次 8 lane 打分算完：
            // 75 次标量打分（5×5×3）压成 15 次向量调用。lane 5..7 落在 padding
            // 里但用不到（target<0 关掉早停，不影响结果）。
            for (int da = -1; da <= 1; ++da)
            {
                const int j = c.j + da * idxStep;
                if (j < 0 || j >= nAngles)
                    continue;
                const View& v = views[l][j];
                if (v.n == 0)
                    continue;
                for (int dr = -2; dr <= 2; ++dr)
                {
                    const int rr = rr0 + dr;
                    if (rr < rLo[l] || rr > rHi[l])
                        continue;
                    float s8[8];
                    scoreRow8(v, gxP[l].ptr<float>(0), gyP[l].ptr<float>(0), strideP[l],
                              rr + padP[l], cc0 - 2 + padP[l], minContrast2, mode, -1.f, 1.f, s8);
                    for (int dc = -2; dc <= 2; ++dc)
                    {
                        const int cc = cc0 + dc;
                        if (cc < cLo[l] || cc > cHi[l])
                            continue;
                        const float s = s8[dc + 2];
                        if (s > best.score)
                        {
                            best.row = rr;
                            best.col = cc;
                            best.angle = angleStart + j * angleStepEff;
                            best.score = s;
                            best.j = j;
                        }
                    }
                }
            }
            next[ci] = best;
        }

        std::sort(next.begin(), next.end());
        // 细化名额：小模型保底 600（与候选下限同样的理由，360° 搜索时真角度
        // 在粗层可能排在几百名之后），大模型保底 16。
        const int floorRefine = (ptsL0 <= 600) ? 600 : 16;
        const int refineCap = (numMatches > 0) ? std::max(floorRefine, numMatches * 4) : 3000;
        std::vector<Pose> keep;
        keep.reserve(next.size());
        const double angTol = (int)(1.5 * idxStep + 0.5) * angleStepEff + 1e-12;
        for (const Pose& p : next)
        {
            if (p.score < 0)
                continue;
            bool ok = true;
            for (const Pose& q : keep)
            {
                if (std::fabs(p.row - q.row) <= 2 && std::fabs(p.col - q.col) <= 2 &&
                    std::fabs(p.angle - q.angle) <= angTol)
                {
                    ok = false;
                    break;
                }
            }
            if (ok)
                keep.push_back(p);
        }
        // 与顶层同样按位置轮转，并给每个位置留 ~6 个角度假设。全局截断会把
        // 粗层分数不高的"真角度"砍掉（它在 L0 才反超对称角度），这里按位置
        // 保底；同时大模板的细化候选数也被压到"位置数 × 6"。
        const int posN = countCells(keep, 4.0);
        const int effCap = std::min(refineCap, std::max(16, posN * 6));
        coarse = pickByPosition(keep, effCap, 4.0);
        if (sbmDebug())
            std::fprintf(stderr, "[dbg] refine L%d -> %zu top s=%.4f r=%.2f c=%.2f j=%d\n", l,
                         coarse.size(), coarse.empty() ? -1.0 : coarse[0].score,
                         coarse.empty() ? -1.0 : coarse[0].row,
                         coarse.empty() ? -1.0 : coarse[0].col,
                         coarse.empty() ? -1 : coarse[0].j);
        if (coarse.empty())
            return {};
    }

    const double tRef = nowMs();

    // ---------------- 第 0 层 + 亚像素
    const int n0 = (int)model.levels[0].points.size();
    std::vector<Pose> finalPoses(coarse.size());
    for (size_t i = 0; i < finalPoses.size(); ++i)
        finalPoses[i].score = -1;

    const bool doSubpixel = (subPixel != "none");

    {
        // 第 0 层只生成候选用得到的角度：c.j 与两侧 c.j±1（3×3 子像素用）
        std::vector<int> needJ;
        needJ.reserve(coarse.size() * 3);
        for (const Pose& c : coarse)
        {
            needJ.push_back(c.j);
            if (c.j > 0)
                needJ.push_back(c.j - 1);
            if (c.j + 1 < nAngles)
                needJ.push_back(c.j + 1);
        }
        ensureViews(0, needJ);
    }

#pragma omp parallel for schedule(dynamic, 4)
    for (int ci = 0; ci < (int)coarse.size(); ++ci)
    {
        Pose c = coarse[ci];
        const int rr = (int)std::lround(c.row);
        const int cc = (int)std::lround(c.col);
        const View& v0 = views[0][c.j];
        const float sum = scoreViewScalar(v0, gxP[0].ptr<float>(0), gyP[0].ptr<float>(0),
                                          strideP[0], rr + padP[0], cc + padP[0], minContrast2, mode);
        c.score = finalizeScore(sum, v0.n, mode);
        if (c.score < minScore)
            continue;

        Pose out = c;
        if (doSubpixel && n0 >= 6)
        {
            const bool hasAngle = (angleStepEff > 0 && c.j > 0 && c.j < nAngles - 1);
            double s27[27];
            for (int i = 0; i < 27; ++i)
                s27[i] = c.score;

            // 3×3 位置 × 3 角度：每行 3 个相邻列用一次 8 lane 打分（9 次调用
            // 代替 27 次标量），与细化阶段同一内核，分数口径一致。
            auto scoreRow3 = [&](const View& vv, int r2, float* s8) {
                scoreRow8(vv, gxP[0].ptr<float>(0), gyP[0].ptr<float>(0), strideP[0],
                          r2 + padP[0], cc - 1 + padP[0], minContrast2, mode, -1.f, 1.f, s8);
            };
            // 中心角度
            for (int dy = -1; dy <= 1; ++dy)
            {
                const int r2 = rr + dy;
                if (r2 < rLo[0] || r2 > rHi[0])
                    continue;
                float s8[8];
                scoreRow3(v0, r2, s8);
                for (int dx = -1; dx <= 1; ++dx)
                {
                    const int c2 = cc + dx;
                    if (c2 < cLo[0] || c2 > cHi[0])
                        continue;
                    s27[9 + (dy + 1) * 3 + (dx + 1)] = s8[dx + 1];
                }
            }
            // 两侧角度：各自的 3×3 位置
            if (hasAngle)
            {
                for (int dt = -1; dt <= 1; dt += 2)
                {
                    const View& vv = views[0][c.j + dt];
                    for (int dy = -1; dy <= 1; ++dy)
                    {
                        const int r2 = rr + dy;
                        if (r2 < rLo[0] || r2 > rHi[0])
                            continue;
                        float s8[8];
                        scoreRow3(vv, r2, s8);
                        for (int dx = -1; dx <= 1; ++dx)
                        {
                            const int c2 = cc + dx;
                            if (c2 < cLo[0] || c2 > cHi[0])
                                continue;
                            s27[(dt + 1) * 9 + (dy + 1) * 3 + (dx + 1)] = s8[dx + 1];
                        }
                    }
                }
            }

            double dx = 0, dy = 0, dt = 0;
            fitQuadratic(s27, hasAngle, dx, dy, dt);

            const double nr = c.row + dy;
            const double nc = c.col + dx;
            const double na = c.angle + (hasAngle ? dt * angleStepEff : 0.0);
            if (nr >= rLo[0] && nr <= rHi[0] && nc >= cLo[0] && nc <= cHi[0])
            {
                const float sCont = scoreContinuous(model.levels[0].points, gxP[0], gyP[0],
                                                    strideP[0], nr, nc, na, padP[0], minContrast2,
                                                    mode);
                if (sCont >= c.score)
                {
                    out.row = nr;
                    out.col = nc;
                    out.angle = na;
                    out.score = sCont;
                }
            }
        }
        if (out.score >= minScore)
            finalPoses[ci] = out;
    }

    finalPoses.erase(std::remove_if(finalPoses.begin(), finalPoses.end(),
                                    [](const Pose& p) { return p.score < 0; }),
                     finalPoses.end());
    if (sbmDebug())
    {
        std::sort(finalPoses.begin(), finalPoses.end());
        std::fprintf(stderr, "[dbg] final=%zu top:\n", finalPoses.size());
        for (size_t i = 0; i < std::min<size_t>(finalPoses.size(), 5); ++i)
            std::fprintf(stderr, "  s=%.4f r=%.2f c=%.2f a=%.3f\n", finalPoses[i].score,
                         finalPoses[i].row, finalPoses[i].col, finalPoses[i].angle);
    }
    if (finalPoses.empty())
        return {};

    // ---------------- 亚像素第二级：Top-K 候选的局部点到线 ICP
    // 分数曲面 LSQ 给出连续位姿；对真实图像，点到线残差更接近 HALCON 的
    // IPAbstand_pl，能把 case2 这类实拍件的位置误差从 ~0.3px 压到 ~0.03px。
    // 只在候选附近的小 ROI 提边缘，避免整幅 3648² 图的 NMS/滞后。
    // 大模板（ROI > 15 万像素）跳过 ICP：550px 模板单候选要提 60 万像素的 ROI
    // 边缘、跑 15 轮迭代，实测 4ms/候选，而位姿只改善 0.05–0.2px（LSQ 已经足够）。
    // 小/中模板（圆环 5k、case2 42k）保留 ICP —— case2 的 0.03px 精度靠它。
    const int halfIcp = (int)std::ceil(model.maxRadius) + 12;
    const double roiAreaIcp = (2.0 * halfIcp + 1.0) * (2.0 * halfIcp + 1.0);
    if (doSubpixel && subPixel != "interpolation" && roiAreaIcp <= 150000.0)
    {
        std::sort(finalPoses.begin(), finalPoses.end());
        const double eLow = model.contrastLowUsed * 0.5;
        const double eHigh = model.contrastHighUsed * 0.5;
        const double eMin = std::max(eLow, model.minContrastUsed * 0.5);
        const int half = halfIcp;

        // Top-K 才做 ICP，并且给 ICP 的总像素工作量设预算：
        // 每个候选要提一遍 (2·maxRadius)² 的 ROI 边缘，550px 模板一个候选就是
        // 60 万像素（~2ms）。小模板（圆环 ROI 5k 像素）不设限，大模板自动少做。
        const double roiArea = (2.0 * half + 1.0) * (2.0 * half + 1.0);
        const int kCapByN = std::max(8, numMatches * 2);
        const int kCapByArea = std::max(2, (int)(3.0e6 / std::max(1.0, roiArea)));
        const int K = std::min(std::min((int)finalPoses.size(), kCapByN), kCapByArea);

        // 同一 4px 位置通常有 2 个角度假设（对称件更多），它们会落到同一个
        // ROI、找到同一批边缘点。只对分数最高的那个跑 ICP，其余保留 LSQ 位姿，
        // 交结果 NMS 处理 —— 实测把 314 次 ICP 降到 ~160 次。
        std::vector<char> firstAtPos(K, 0);
        {
            std::unordered_map<uint64_t, char> seen;
            for (int k = 0; k < K; ++k)
            {
                const Pose& p = finalPoses[k];
                const int gr = (int)std::floor(p.row / 4.0);
                const int gc = (int)std::floor(p.col / 4.0);
                bool dup = false;
                for (int dr = -1; dr <= 1 && !dup; ++dr)
                    for (int dc = -1; dc <= 1 && !dup; ++dc)
                    {
                        const uint64_t key = ((uint64_t)(uint32_t)(gr + dr) << 32) |
                                             (uint32_t)(gc + dc);
                        if (seen.find(key) != seen.end())
                            dup = true;
                    }
                if (!dup)
                {
                    firstAtPos[k] = 1;
                    seen[((uint64_t)(uint32_t)gr << 32) | (uint32_t)gc] = 1;
                }
            }
        }

#pragma omp parallel for schedule(dynamic, 4)
        for (int k = 0; k < K; ++k)
        {
            if (!firstAtPos[k])
                continue;
            Pose& p = finalPoses[k];
            cv::Rect roi((int)std::lround(p.col) - half, (int)std::lround(p.row) - half,
                         2 * half + 1, 2 * half + 1);
            // 复用线程本地缓冲：每候选 8KB，避免反复分配
            static thread_local std::vector<ImageEdge> tEdges;
            std::vector<ImageEdge>& edges = tEdges;
            cv::Rect roiUsed;
            extractImageEdgesROI(gray, roi, eLow, eHigh, eMin, edges, roiUsed);
            if (edges.size() < 8)
                continue;

            EdgeGrid grid(edges, roiUsed);
            Pose q = refinePose(model.levels[0].points, grid, p, 3.0);
            if (angleStepEff <= 1e-12)
                q.angle = angleStart;
            else
                q.angle = std::max(angleStart, std::min(angleStart + angleExtent, q.angle));

            const float s = scoreContinuous(model.levels[0].points, gxP[0], gyP[0], strideP[0],
                                            q.row, q.col, q.angle, padP[0], minContrast2, mode);
            // 允许分数略降 0.3%：弱匹配/对称件的分数面很平，ICP 的位姿比
            // 分数曲面 LSQ 更可信；0.3% 以内的下降视为数值噪声。
            if (s >= p.score - 0.003f)
            {
                q.score = s;
                p = q;
            }
        }
    }
    const double tSub = nowMs();

    // ---------------- 结果 NMS（旋转矩形重叠比）+ NumMatches
    std::sort(finalPoses.begin(), finalPoses.end());
    if (const char* dumpPath = std::getenv("SBM_DUMP"))
    {
        // 诊断用：把结果 NMS 之前的全部最终位姿写出来（row col angleDeg score）
        if (FILE* f = std::fopen(dumpPath, "w"))
        {
            for (const Pose& p : finalPoses)
                std::fprintf(f, "%.4f %.4f %.4f %.6f\n", p.row, p.col,
                             p.angle * (180.0 / kPi), p.score);
            std::fclose(f);
        }
    }
    const ModelRect mrect = modelRect(model);
    const double rectArea = std::max(1e-9, (mrect.rMax - mrect.rMin) * (mrect.cMax - mrect.cMin));

    std::vector<Pose> outPoses;
    for (const Pose& p : finalPoses)
    {
        if (numMatches > 0 && (int)outPoses.size() >= numMatches)
            break;
        bool skip = false;
        if (maxOverlap < 1.0)
        {
            for (const Pose& q : outPoses)
            {
                if (rectOverlapRatio(mrect, p, q, rectArea) > maxOverlap)
                {
                    skip = true;
                    break;
                }
            }
        }
        if (!skip)
            outPoses.push_back(p);
    }

    std::vector<Match> res;
    res.reserve(outPoses.size());
    for (const Pose& p : outPoses)
    {
        Match m;
        m.row = p.row;
        m.col = p.col;
        m.angle = p.angle;
        m.score = p.score;
        res.push_back(m);
    }
    if (sbmDebug())
    {
        const double tEnd = nowMs();
        std::fprintf(stderr,
                     "[time] pyr=%.1f grad=%.1f top=%.1f nms=%.1f refine=%.1f sub=%.1f "
                     "nms2=%.1f total=%.1f\n",
                     tPyr - tStart, tGrad - tPyr, tTop - tGrad, tNms - tTop, tRef - tNms,
                     tSub - tRef, tEnd - tSub, tEnd - tStart);
    }
    return res;
}

// ---------------------------------------------------------------- 调试 / 序列化

void DumpModelPoints(const ShapeModel& model, int level, const std::string& path)
{
    if (level < 0 || level >= (int)model.levels.size())
        return;
    std::ofstream f(path.c_str());
    if (!f)
        return;
    for (const ModelPoint& p : model.levels[level].points)
        f << p.row << ' ' << p.col << ' ' << p.dRow << ' ' << p.dCol << '\n';
}

namespace {
const char kMagic[8] = {'H', 'S', 'M', 'O', 'D', 'E', 'L', '1'};
template <typename T>
void wr(std::ofstream& f, const T& v) { f.write((const char*)&v, sizeof(T)); }
template <typename T>
void rd(std::ifstream& f, T& v) { f.read((char*)&v, sizeof(T)); }
} // namespace

void ShapeModel::save(const std::string& path) const
{
    std::ofstream f(path.c_str(), std::ios::binary);
    if (!f)
        throw std::runtime_error("halcon_shape: cannot write " + path);
    f.write(kMagic, 8);
    auto wd = [&](double v) { wr(f, v); };
    wd(originRow); wd(originCol);
    wd(angleStart); wd(angleExtent); wd(angleStep);
    wd(contrastLowUsed); wd(contrastHighUsed); wd(minContrastUsed);
    wd(minRadius); wd(maxRadius);
    wr(f, (int)templateWidth); wr(f, (int)templateHeight);
    wr(f, (int)levels.size());
    int ml = (int)metric.size(); wr(f, ml); f.write(metric.data(), ml);
    int ol = (int)optimization.size(); wr(f, ol); f.write(optimization.data(), ol);
    for (const ModelLevel& lv : levels)
    {
        wr(f, (int)lv.level);
        wr(f, (int)lv.points.size());
        for (const ModelPoint& p : lv.points)
        {
            wr(f, p.row); wr(f, p.col); wr(f, p.dRow); wr(f, p.dCol); wr(f, p.mag);
        }
    }
}

ShapeModel ShapeModel::load(const std::string& path)
{
    std::ifstream f(path.c_str(), std::ios::binary);
    if (!f)
        throw std::runtime_error("halcon_shape: cannot read " + path);
    char magic[8];
    f.read(magic, 8);
    if (std::memcmp(magic, kMagic, 8) != 0)
        throw std::runtime_error("halcon_shape: bad model file " + path);
    ShapeModel m;
    auto rdv = [&](double& v) { rd(f, v); };
    rdv(m.originRow); rdv(m.originCol);
    rdv(m.angleStart); rdv(m.angleExtent); rdv(m.angleStep);
    rdv(m.contrastLowUsed); rdv(m.contrastHighUsed); rdv(m.minContrastUsed);
    rdv(m.minRadius); rdv(m.maxRadius);
    int w = 0, h = 0, nl = 0;
    rd(f, w); rd(f, h); rd(f, nl);
    m.templateWidth = w; m.templateHeight = h;
    int ml = 0; rd(f, ml); m.metric.resize(ml); f.read(&m.metric[0], ml);
    int ol = 0; rd(f, ol); m.optimization.resize(ol); f.read(&m.optimization[0], ol);
    m.levels.resize(nl);
    for (int i = 0; i < nl; ++i)
    {
        int lv = 0, n = 0;
        rd(f, lv); rd(f, n);
        m.levels[i].level = lv;
        m.levels[i].points.resize(n);
        for (int j = 0; j < n; ++j)
        {
            ModelPoint& p = m.levels[i].points[j];
            rd(f, p.row); rd(f, p.col); rd(f, p.dRow); rd(f, p.dCol); rd(f, p.mag);
        }
    }
    return m;
}

} // namespace halcon
} // namespace match
