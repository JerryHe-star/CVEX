// HALCON 20.11 create_shape_model / find_shape_model 的复现实现。
//
// 反编译来源：reference/halcon_shape_model_decompiled.c
// （对应报告 reference/halcon_shape_model_逆向报告.md）
//
// 本版按 2026-10 的进一步反编译结论重写了搜索内核，目标是与 HALCON
// 的速度/精度对齐：
//
//   建模侧（2026-10 起默认 HALCON 风格）
//     · 模板先 GaussianBlur(sigma=0.9)（对应 auto Contrast 的 IPGauss）；
//     · 4 方向量化 NMS（|gx| / |gy| / |gx±gy|·√½，>= 保留）+ 双阈值滞后；
//     · Zhang-Suen 细化（对应 IPThinning），findContours 后按 optimization
//       的 stride 等间隔抽样；点取像素中心 +0.5，方向取 Sobel 单位方向；
//     · 旧的“NMS 点 + 网格取最大 + 3000>>level 上限”保留在
//       SBM_MODEL_LEGACY=1 分支，仅用于 A/B；
//     · auto 角度步长 step·R_max = 2；金字塔层数仍按反编译公式；
//     · 模型角度范围按半步向外扩（HALCON get_shape_model_params 实测行为）。
//
//   查找侧
//     · 每个角度预生成"旋转视图"：顶层是整数偏移 + Q9 方向，细化层是
//       整数偏移 + 双线性权重 + float 方向；搜索时不再逐点做 sin/cos；
//     · 顶层默认走 int16 内核：搜索图预存归一化单位梯度 (nx,ny) 的
//       CV_16SC2 交错平面（4B/px），8 个候选列一次 _mm256_madd_epi16，
//       每个模型点只读 1 个像素对；每 8 个模型点检查一次严格上界，
//       全部 lane 低于阈值即整组停止。小图/窄角度时自动退回 float
//       双线性内核（按顶层像素数×视角数判断），SBM_TOPI16=0/1 可强制；
//     · 顶层默认隔行粗扫（SBM_TOP_ROWSTEP=2），下一层 5×5 细化覆盖
//       1 个粗层像素的偏差；只有 1 层时自动退回逐行；
//     · 顶层之外仍是 AVX2 float 8 lane + 双线性，保证细化/子像素精度；
//     · 搜索图每层按"模型最大半径 + 16"扩边，候选覆盖整幅图；模板贴满
//       整图时也能匹配（case1 的整图自匹配）；
//     · 搜索侧梯度走 sobelPadded：只在原图上做 Sobel，不再用
//       copyMakeBorder 复制整幅图；内部直接写进 padded 平面（L0 用 NT
//       store），最后把边缘梯度复制到 padding。梯度平面按线程缓存复用；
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
// scaled / aniso（各向同性 / 行、列独立缩放）：
//   · 变换顺序与 HALCON 文档一致：先按 (ScaleRow, ScaleColumn) 缩放，再旋转；
//   · 自动步长照反编译公式：2/R、√2/R_row、√2/R_col，逐层翻倍；
//   · 查找时按 (角度, 行尺度, 列尺度) 三维网格逐层细化，顶层全枚举；
//   · 亚像素 LSQ 扩到 4/5 元（81/243 样本），ICP 也同时解尺度。
//
// 未复现：deformation、彩色路径。
//
// 高噪声模型自适应：AdaptShapeModelHighNoise 用样例图估计 lowest_level 并
// 写回 ShapeModel::lowestLevel；查找侧从顶层细化到该层即停止，输出坐标再
// 乘回原图尺度。噪声估计用 Immerkær（HALCON 内部为 Foerstner）。
//
// 角度单位：弧度。Angle 输出与 HALCON 同号（正 = 逆时针）。

#define _CRT_SECURE_NO_WARNINGS

#include "shapeMatch.h"

#include "regionMorphology.h"

#include <opencv2/imgproc.hpp>
#include <opencv2/imgcodecs.hpp>

#include <immintrin.h>
#ifdef _OPENMP
#include <omp.h>
#endif

#include <algorithm>
#include <array>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <functional>
#include <limits>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace match {
namespace shapeMatch {
namespace {

#ifdef _OPENMP
// 关闭动态线程调整，保证同一输入的结果可复现（线程数改变会改变逐点求和
// 的合并顺序）。SBM_DYNAMIC_OMP=1 可恢复运行时默认（A/B 用）。
const bool kOmpDynamicOff = []() {
    if (std::getenv("SBM_DYNAMIC_OMP") == nullptr)
        omp_set_dynamic(0);
    return true;
}();
#endif

const double kPi = 3.14159265358979323846;
const float kDiagScale = 0.70710678118654752f;  // 724/1024

bool sbmDebug()
{
    static const bool v = std::getenv("SBM_DEBUG") != nullptr;
    return v;
}

/// find_shape_model 的 SubPixel 参数（HALCON 支持一个字符串元组）。
///   none / false
///   interpolation / true
///   least_squares / least_squares_high / least_squares_very_high
///   least_squares_<N>            (N = 1..100)
///   max_deformation <D>          (D = 0..32，可与上面的模式组合)
struct SubPixelSpec
{
    bool enabled = false;       ///< 是否做亚像素
    bool leastSquares = false;  ///< true = 点到线最小二乘（ICP）；false = 仅分数面插值
    int accuracy = 1;           ///< least_squares 的精度档（1/2/3/N）
    int maxDeformation = 0;     ///< 允许的法向形变（像素）
};

SubPixelSpec parseSubPixel(const std::string& s)
{
    SubPixelSpec r;
    std::string norm = s;
    for (char& c : norm)
        if (c == ',')
            c = ' ';
    std::istringstream iss(norm);
    std::string tok;
    bool sawMode = false;
    while (iss >> tok)
    {
        std::transform(tok.begin(), tok.end(), tok.begin(),
                       [](unsigned char c) { return (char)std::tolower(c); });
        if (tok == "none" || tok == "false")
        {
            r.enabled = false;
            r.leastSquares = false;
            r.accuracy = 1;
            sawMode = true;
        }
        else if (tok == "interpolation" || tok == "true")
        {
            r.enabled = true;
            r.leastSquares = false;
            r.accuracy = 1;
            sawMode = true;
        }
        else if (tok == "least_squares")
        {
            r.enabled = true;
            r.leastSquares = true;
            r.accuracy = 1;
            sawMode = true;
        }
        else if (tok == "least_squares_high")
        {
            r.enabled = true;
            r.leastSquares = true;
            r.accuracy = 2;
            sawMode = true;
        }
        else if (tok == "least_squares_very_high")
        {
            r.enabled = true;
            r.leastSquares = true;
            r.accuracy = 3;
            sawMode = true;
        }
        else if (tok.rfind("least_squares_", 0) == 0)
        {
            const std::string num = tok.substr(14);
            char* end = nullptr;
            const long v = std::strtol(num.c_str(), &end, 10);
            if (end == num.c_str() || *end != '\0' || v <= 0)
                throw std::invalid_argument("shapeMatch: invalid SubPixel " + s);
            r.enabled = true;
            r.leastSquares = true;
            r.accuracy = (int)std::min<long>(v, 100);
            sawMode = true;
        }
        else if (tok == "max_deformation")
        {
            std::string num;
            if (!(iss >> num))
                throw std::invalid_argument("shapeMatch: invalid SubPixel " + s);
            char* end = nullptr;
            const long v = std::strtol(num.c_str(), &end, 10);
            if (end == num.c_str() || *end != '\0' || v < 0 || v > 32)
                throw std::invalid_argument("shapeMatch: invalid SubPixel " + s);
            r.maxDeformation = (int)v;
            // 只给形变、没给模式时，按最小二乘 + 形变处理（HALCON 推荐组合）
            if (!sawMode)
            {
                r.enabled = true;
                r.leastSquares = true;
                r.accuracy = 1;
            }
        }
        else
        {
            throw std::invalid_argument("shapeMatch: unsupported SubPixel value " + tok);
        }
    }
    return r;
}

double nowMs()
{
    using namespace std::chrono;
    return duration<double, std::milli>(steady_clock::now().time_since_epoch()).count();
}

// ---------------------------------------------------------------- 基础工具

/// HALCON `rgb1_to_gray` 的逐像素公式（反编译 IPBGreyFromRGB，sub_18199B21E）：
///   gray = (9797*R + 19234*G + 3735*B + 0x4000) >> 15，>=255 截断到 255。
/// 三个系数之和是 32766 而不是 32768，因此与 OpenCV 的 BT.601（浮点系数、
/// 不同舍入）在约 0.3% 的彩色像素上差 1。输入为 OpenCV 的 BGR/BGRA。
static bool rgb1ToGrayHalcon(const cv::Mat& src, cv::Mat& out)
{
    if (src.depth() != CV_8U || (src.channels() != 3 && src.channels() != 4))
        return false;
    const int cn = src.channels();
    out.create(src.rows, src.cols, CV_8U);
    for (int r = 0; r < src.rows; ++r)
    {
        const uchar* s = src.ptr<uchar>(r);
        uchar* d = out.ptr<uchar>(r);
        for (int c = 0; c < src.cols; ++c, s += cn)
        {
            const int v = (9797 * s[2] + 19234 * s[1] + 3735 * s[0] + 0x4000) >> 15;
            d[c] = (uchar)(v < 255 ? v : 255);
        }
    }
    return true;
}

cv::Mat toGray(const cv::Mat& src)
{
    if (src.empty())
        throw std::invalid_argument("shapeMatch: empty image");
    cv::Mat img;
    if (src.channels() == 1)
    {
        img = src;
    }
    else if (src.channels() == 3 || src.channels() == 4)
    {
        // HALCON 对齐模式使用与 Rgb1ToGray 逐像素一致的整数公式；默认仍是
        // OpenCV 的 BT.601，避免改变既有默认结果。
        static const bool halconGray = [] {
            const char* e = std::getenv("SBM_AUTO_CONTRAST");
            return e != nullptr && std::strcmp(e, "halcon") == 0;
        }();
        if (!(halconGray && rgb1ToGrayHalcon(src, img)))
            cv::cvtColor(src, img, src.channels() == 3 ? cv::COLOR_BGR2GRAY : cv::COLOR_BGRA2GRAY);
    }
    else
        throw std::invalid_argument("shapeMatch: unsupported channel count");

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

/// 覆盖式降采样 mask。细带模板（车门 ROI 是 1–2 px 宽的轮廓带）用最近邻
/// 隔点采样会在高层丢掉大部分像素，导致模型点在 L1/L2 被误删（实测车门
/// L1 只剩 28 点，HALCON 有 372 点）。这里用 INTER_AREA 后取非零：一个
/// 降采样块里只要有前景就保留，和 HALCON 高层域仍覆盖细结构一致。
TemplateMask downsampleMaskCoverage(const TemplateMask& m, int w, int h)
{
    if (w <= 0 || h <= 0)
        return m;
    if (w == m.width && h == m.height)
        return m;
    cv::Mat src = m.toMat();
    cv::Mat dst;
    cv::resize(src, dst, cv::Size(w, h), 0, 0, cv::INTER_AREA);
    cv::threshold(dst, dst, 0, 255, cv::THRESH_BINARY);
    return TemplateMask::fromMat(dst, w, h);
}

// ---------------------------------------------------------------- 噪声/边缘统计
// adapt_shape_model_high_noise 用。HALCON 内部先调用 IPEstimateNoise(mode=0,
// percent=10)，mode 0 对应 estimate_noise 的 'foerstner'。完整 Foerstner 迭代
// 实现较复杂，这里用同样假设高斯噪声的 Immerkær 快速估计；两者在示例图上
// 都远高于 2.0 的判定阈值（HALCON foerstner≈6.45，Immerkær≈4.92）。
double estimateNoiseImmerkaer(const cv::Mat& gray)
{
    if (gray.rows < 3 || gray.cols < 3)
        return 0.0;
    cv::Mat f;
    gray.convertTo(f, CV_32F);
    double sum = 0.0;
    size_t n = 0;
    for (int r = 1; r < f.rows - 1; ++r)
    {
        const float* a = f.ptr<float>(r - 1);
        const float* b = f.ptr<float>(r);
        const float* c = f.ptr<float>(r + 1);
        for (int x = 1; x < f.cols - 1; ++x)
        {
            const double m = (double)a[x - 1] - 2.0 * a[x] + a[x + 1] -
                             2.0 * b[x - 1] + 4.0 * b[x] - 2.0 * b[x + 1] +
                             c[x - 1] - 2.0 * c[x] + c[x + 1];
            sum += std::fabs(m);
            ++n;
        }
    }
    if (n == 0)
        return 0.0;
    return std::sqrt(kPi * 0.5) * sum / (6.0 * (double)n);
}

/// 与 HALCON 内部 IPEdgesSubPix('canny', 1.0, 1.0, 1.0) 对应的边缘总长度/最长轮廓。
/// 注意：这里只用总长度做层间比值；HALCON 的最长轮廓提前退出条件依赖其内部
/// XLD 的连通方式，用 OpenCV 轮廓复现会因噪声连通域偏大而误触发，故不复现。
void edgeLengthStats(const cv::Mat& gray, double& total, double& maxLen)
{
    total = 0.0;
    maxLen = 0.0;
    if (gray.empty() || gray.rows < 3 || gray.cols < 3)
        return;
    cv::Mat edges;
    cv::Canny(gray, edges, 1, 1, 3, true);
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(edges, contours, cv::RETR_LIST, cv::CHAIN_APPROX_NONE);
    for (const std::vector<cv::Point>& c : contours)
    {
        const double len = cv::arcLength(c, false);
        total += len;
        maxLen = std::max(maxLen, len);
    }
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
/// 小 ROI 用）。搜索图改用 `sobelPadded`：同样 clamp 边界，但只对原图求导，
/// 再把边缘梯度复制进 padding，避免整幅 copyMakeBorder。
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

/// 带 padding 的搜索图梯度：只在原图上做 Sobel，再把最外一圈梯度按
/// BORDER_REPLICATE 扩到 padding 平面。旧实现用 copyMakeBorder 复制整幅
/// 图像后再对扩边图做 Sobel，L0 多算 20%+ 像素、还多一次 5MP 拷贝；
/// 这里保持 `gx/gy` 的 padded 尺寸和 stride 不变，评分路径无需改动。
void sobelPadded(const cv::Mat& img8u, int pad, cv::Mat& gx, cv::Mat& gy)
{
    const int rows = img8u.rows, cols = img8u.cols;
    const int W = cols + 2 * pad, H = rows + 2 * pad;
    gx.create(H, W, CV_32F);
    gy.create(H, W, CV_32F);
    const double tG0 = nowMs();

#ifdef _OPENMP
    const bool inPar = omp_in_parallel() != 0;
#else
    const bool inPar = false;
#endif

    // 原图内部：每行直接写进 padding 平面的 (r+pad, pad..pad+cols)。
    static const bool sbmNT = std::getenv("SBM_NO_NT") == nullptr;
    const size_t planeBytes = (size_t)rows * cols * sizeof(float);
    const bool ntRows = sbmNT && planeBytes >= (16u << 20);
    auto doRow = [&](int r) {
        const uchar* p0 = img8u.ptr<uchar>(std::max(r - 1, 0));
        const uchar* p1 = img8u.ptr<uchar>(r);
        const uchar* p2 = img8u.ptr<uchar>(std::min(r + 1, rows - 1));
        float* gxr = gx.ptr<float>(r + pad) + pad;
        float* gyr = gy.ptr<float>(r + pad) + pad;
        const bool nt = ntRows && cols > 32 &&
                        ((((uintptr_t)gxr - (uintptr_t)gyr) & 31) == 0);
        sobelRow(p0, p1, p2, gxr, gyr, cols, /*clampEdges=*/true, nt);
    };
    if (inPar || rows < 128)
    {
        for (int r = 0; r < rows; ++r)
            doRow(r);
    }
    else
    {
#pragma omp parallel for schedule(static)
        for (int r = 0; r < rows; ++r)
            doRow(r);
    }
    const double tG1 = nowMs();

    // 左右 padding：把最外侧的内点值复制 pad 次。
    auto fillLR = [&](int r) {
        float* gxr = gx.ptr<float>(r);
        float* gyr = gy.ptr<float>(r);
        std::fill_n(gxr, pad, gxr[pad]);
        std::fill_n(gyr, pad, gyr[pad]);
        std::fill_n(gxr + pad + cols, pad, gxr[pad + cols - 1]);
        std::fill_n(gyr + pad + cols, pad, gyr[pad + cols - 1]);
    };
    if (inPar || rows < 128)
    {
        for (int r = pad; r < pad + rows; ++r)
            fillLR(r);
    }
    else
    {
#pragma omp parallel for schedule(static)
        for (int r = pad; r < pad + rows; ++r)
            fillLR(r);
    }

    // 上下 padding：整段连续内存复制，一次 memcpy 覆盖整个上/下边。
    const size_t padPlane = (size_t)pad * (size_t)W;
    std::memcpy(gx.ptr<float>(0), gx.ptr<float>(pad), padPlane * sizeof(float));
    std::memcpy(gy.ptr<float>(0), gy.ptr<float>(pad), padPlane * sizeof(float));
    std::memcpy(gx.ptr<float>(pad + rows), gx.ptr<float>(pad + rows - 1),
                padPlane * sizeof(float));
    std::memcpy(gy.ptr<float>(pad + rows), gy.ptr<float>(pad + rows - 1),
                padPlane * sizeof(float));
    if (sbmDebug())
        std::fprintf(stderr, "[dbg]   grad build: interior=%.1f fill=%.1f\n",
                     tG1 - tG0, nowMs() - tG1);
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

// ------------------------------------------------- HALCON auto Contrast 复刻
// 2026-11-06 反编译闭环，bigModel1 上逐项验证：
//   · 扫描用梯度 = 原始 3×3 Sobel >>2，幅值 floor(sqrt(gx²+gy²))；
//     内部像素与 HALCON 内存 dump 逐像素一致（边界除外）。
//   · 候选生成用梯度 = IPGauss（Q16 核 [15808,33920,15808]）后再 Sobel；
//     数值来自 HALCON 内存 dump 的最小二乘标定 + 逐像素验证。
//   · IPThinning / F / 高阈值扫描规则均与 HALCON 一致：
//     F 序列 0.00733/0.00452/0.00342 与内部轨迹完全相同，高阈值=63。
// 该实现用 SBM_AUTO_CONTRAST=halcon 启用；默认仍是 P90 近似。

struct HalconAutoContrast
{
    double low = 0;   // HALCON 对比度刻度
    double high = 0;
    int candidate = 0;
    bool ok = false;
};

/// IPGauss 的 Q16 平滑核：1D [15808, 33920, 15808] / 2^16，
/// 二维一次舍入 ((Σ K·I) + 2^31) >> 32。边界是**镜像反射**
/// （reflect，不重复边缘：s(-1)=s(1)、s(n)=s(n-2)）；
/// 2026-11-07 用 brake 的内存 dump 逐像素验证：镜像后 a2/a3/a4
/// 全图 100% 一致，边缘复制则行 1 只有 53%。
static void acGaussSmooth(const cv::Mat& gray, cv::Mat& sm)
{
    static const int64_t k0 = 15808, k1 = 33920;
    const int rows = gray.rows, cols = gray.cols;
    std::vector<int64_t> h((size_t)rows * cols);
    for (int r = 0; r < rows; ++r)
    {
        const uchar* p = gray.ptr<uchar>(r);
        int64_t* q = h.data() + (size_t)r * cols;
        for (int c = 0; c < cols; ++c)
        {
            int cl = (c > 0) ? c - 1 : 1;
            int cr = (c + 1 < cols) ? c + 1 : cols - 2;
            if (cl < 0) cl = 0;
            if (cr < 0) cr = 0;
            if (cr >= cols) cr = cols - 1;
            q[c] = k0 * p[cl] + k1 * p[c] + k0 * p[cr];
        }
    }
    sm.create(rows, cols, CV_32S);
    for (int r = 0; r < rows; ++r)
    {
        int ru = (r > 0) ? r - 1 : 1;
        int rd = (r + 1 < rows) ? r + 1 : rows - 2;
        if (ru < 0) ru = 0;
        if (rd < 0) rd = 0;
        if (rd >= rows) rd = rows - 1;
        const int64_t* pu = h.data() + (size_t)ru * cols;
        const int64_t* pm = h.data() + (size_t)r * cols;
        const int64_t* pd = h.data() + (size_t)rd * cols;
        int* q = sm.ptr<int>(r);
        for (int c = 0; c < cols; ++c)
            q[c] = (int)((k0 * pu[c] + k1 * pm[c] + k0 * pd[c] + ((int64_t)1 << 31)) >> 32);
    }
}

/// HALCON 的 Sobel：gRow/gCol 为 int，算术右移 2；
/// mag = floor(sqrt(gRow²+gCol²))（对应内部 a2/a3/a4）。
static void acGradients(const cv::Mat& src, cv::Mat& gRow, cv::Mat& gCol, cv::Mat& mag)
{
    const int rows = src.rows, cols = src.cols;
    gRow.create(rows, cols, CV_32S);
    gCol.create(rows, cols, CV_32S);
    mag.create(rows, cols, CV_32S);
    for (int r = 0; r < rows; ++r)
    {
        const int ru = (r > 0) ? r - 1 : 0;
        const int rd = (r + 1 < rows) ? r + 1 : rows - 1;
        const int* pu = src.ptr<int>(ru);
        const int* pm = src.ptr<int>(r);
        const int* pd = src.ptr<int>(rd);
        int* px = gRow.ptr<int>(r);
        int* py = gCol.ptr<int>(r);
        int* pmag = mag.ptr<int>(r);
        for (int c = 0; c < cols; ++c)
        {
            const int cl = (c > 0) ? c - 1 : 0;
            const int cr = (c + 1 < cols) ? c + 1 : cols - 1;
            const int gxv = (pd[cl] + 2 * pd[c] + pd[cr]) - (pu[cl] + 2 * pu[c] + pu[cr]);
            const int gyv = (pu[cr] + 2 * pm[cr] + pd[cr]) - (pu[cl] + 2 * pm[cl] + pd[cl]);
            const int a = gxv >> 2;
            const int b = gyv >> 2;
            px[c] = a;
            py[c] = b;
            pmag[c] = (int)std::floor(std::sqrt((double)a * (double)a + (double)b * (double)b));
        }
    }
    // HALCON 的 IPU2I4SobelXYOffs 只写有效区域，最外圈保持 0
    // （2026-11-07 内存 dump 确认：grad1/grad2 的 a2/a3/a4 四边全 0）。
    // 这会影响 NMS 在第 1/倒数第 2 行的比较，必须逐像素对齐。
    for (int c = 0; c < cols; ++c)
    {
        gRow.at<int>(0, c) = gCol.at<int>(0, c) = mag.at<int>(0, c) = 0;
        gRow.at<int>(rows - 1, c) = gCol.at<int>(rows - 1, c) =
            mag.at<int>(rows - 1, c) = 0;
    }
    for (int r = 0; r < rows; ++r)
    {
        gRow.at<int>(r, 0) = gCol.at<int>(r, 0) = mag.at<int>(r, 0) = 0;
        gRow.at<int>(r, cols - 1) = gCol.at<int>(r, cols - 1) =
            mag.at<int>(r, cols - 1) = 0;
    }
}

/// HALCON 的 4 方向 NMS（IPB3SobelXYNMS 的标量规则）。
/// 方向判据（反编译 + 合成边缘 dump 验证）：NMS 的 a3=列梯度、
/// a4=行梯度，dir2（上下比较）当 |a4| > |a3|，即 |gRow| > |gCol|。
/// 保留平台（>=）。阈值只是掩膜：候选像素 mag >= thr，邻居用阈值化后的
/// 幅值比较；**thr=0 时零幅值像素也是候选**（平坦区整片进入细化，
/// wire_single t=0 的 HALCON 细化输入面积 16296 由此复现）。
static void acNms(const cv::Mat& gRow, const cv::Mat& gCol, const cv::Mat& mag, int thr,
                  cv::Mat& mask)
{
    const int rows = mag.rows, cols = mag.cols;
    mask = cv::Mat::zeros(rows, cols, CV_8U);
    auto tv = [thr](int x) { return (x >= thr) ? x : 0; };
    for (int r = 1; r < rows - 1; ++r)
    {
        const int* m = mag.ptr<int>(r);
        const int* mu = mag.ptr<int>(r - 1);
        const int* md = mag.ptr<int>(r + 1);
        const int* gx = gCol.ptr<int>(r);
        const int* gy = gRow.ptr<int>(r);
        uchar* out = mask.ptr<uchar>(r);
        for (int c = 1; c < cols - 1; ++c)
        {
            const int v = tv(m[c]);
            if (v < thr)
                continue;
            const int a = gx[c], b = gy[c];
            const int ax = std::abs(a), ay = std::abs(b);
            const int base = 1024 * std::max(ax, ay);
            int v29 = std::max(base, 724 * std::abs(a + b));
            int dir = 0;
            if (724 * std::abs(a + b) > base)
                dir = 1;
            if (724 * std::abs(a - b) > v29)
                dir = 3;
            if (dir == 0 && ay > ax)
                dir = 2;
            int n1, n2;
            if (dir == 0)
            {
                n1 = tv(m[c - 1]);
                n2 = tv(m[c + 1]);
            }
            else if (dir == 2)
            {
                n1 = tv(mu[c]);
                n2 = tv(md[c]);
            }
            else if (dir == 1)
            {
                n1 = tv(mu[c - 1]);
                n2 = tv(md[c + 1]);
            }
            else
            {
                n1 = tv(mu[c + 1]);
                n2 = tv(md[c - 1]);
            }
            if (n1 <= v && v >= n2)
                out[c] = 1;
        }
    }
}

/// 掩膜细化：regionMorph 的 IPThinning 复刻。
static void acThinMask(const cv::Mat& mask, cv::Mat& thin)
{
    const regionMorph::Region in = regionMorph::FromMask(mask.data, mask.cols, mask.rows);
    const regionMorph::Region out = regionMorph::Thinning(in);
    thin = cv::Mat::zeros(mask.size(), CV_8U);
    regionMorph::ToMask(out, mask.cols, mask.rows, thin.data);
}

/// 碎片度 F = 连通分量数 / Σ round(area^1.25)，
/// D = R \ ∪(4 个 3 像素结构元腐蚀)，与 sub_1823F0F60 一致。
/// 4 个结构元（反编译 + HALCON 区域验证）：
///   M1{(0,0),(1,-1),(1,1)}  M2{(-1,-1),(0,0),(1,-1)}
///   M3{(-1,-1),(-1,1),(0,0)} M4{(-1,1),(0,0),(1,1)}
/// 2026-11-07 修正：此前 M2/M3 抄成了旋转 90° 的形状，F 系统性偏低
/// （wafer_rot t=0: 0.0730 vs 正确的 0.0925/HALCON 0.0930）。
static double acFragmentation(const cv::Mat& thin)
{
    const int rows = thin.rows, cols = thin.cols;
    const int dr1[4] = {0, -1, -1, -1};
    const int dc1[4] = {0, -1, -1, 1};
    const int dr2[4] = {1, 0, -1, 0};
    const int dc2[4] = {-1, 0, 1, 0};
    const int dr3[4] = {1, 1, 0, 1};
    const int dc3[4] = {1, -1, 0, 1};
    std::vector<uint8_t> D((size_t)rows * cols, 0);
    double L = 0.0;
    int ncomp = 0;
    for (int r = 1; r < rows - 1; ++r)
    {
        const uchar* p = thin.ptr<uchar>(r);
        for (int c = 1; c < cols - 1; ++c)
        {
            if (!p[c])
                continue;
            bool inU = false;
            for (int k = 0; k < 4 && !inU; ++k)
            {
                if (thin.at<uchar>(r + dr1[k], c + dc1[k]) &&
                    thin.at<uchar>(r + dr2[k], c + dc2[k]) &&
                    thin.at<uchar>(r + dr3[k], c + dc3[k]))
                    inU = true;
            }
            if (!inU)
                D[(size_t)r * cols + c] = 1;
        }
    }
    std::vector<uint8_t> seen(D.size(), 0);
    std::vector<std::pair<int, int>> stack;
    for (int r = 1; r < rows - 1; ++r)
    {
        for (int c = 1; c < cols - 1; ++c)
        {
            if (!D[(size_t)r * cols + c] || seen[(size_t)r * cols + c])
                continue;
            ++ncomp;
            int area = 0;
            stack.clear();
            stack.push_back({r, c});
            seen[(size_t)r * cols + c] = 1;
            while (!stack.empty())
            {
                const auto p = stack.back();
                stack.pop_back();
                ++area;
                for (int dr = -1; dr <= 1; ++dr)
                    for (int dc = -1; dc <= 1; ++dc)
                    {
                        if (!dr && !dc)
                            continue;
                        const int rr = p.first + dr, cc = p.second + dc;
                        if (rr < 0 || cc < 0 || rr >= rows || cc >= cols)
                            continue;
                        const size_t k = (size_t)rr * cols + cc;
                        if (D[k] && !seen[k])
                        {
                            seen[k] = 1;
                            stack.push_back({rr, cc});
                        }
                    }
            }
            L += std::floor(std::pow((double)area, 1.25) + 0.5);
        }
    }
    return (ncomp > 0 && L > 0) ? (double)ncomp / L : 0.0;
}

/// 组件级滞后（sub_1823F0C80）：细化区域的 8 连通组件中，
/// 只要有一个像素幅值 ≥ high，就保留整个组件。
static void acHysteresis(const cv::Mat& thin, const cv::Mat& mag, int high, cv::Mat& out)
{
    const int rows = thin.rows, cols = thin.cols;
    out = cv::Mat::zeros(rows, cols, CV_8U);
    std::vector<uint8_t> seen((size_t)rows * cols, 0);
    std::vector<std::pair<int, int>> stack, comp;
    for (int r = 0; r < rows; ++r)
    {
        const uchar* p = thin.ptr<uchar>(r);
        for (int c = 0; c < cols; ++c)
        {
            if (!p[c] || seen[(size_t)r * cols + c])
                continue;
            stack.clear();
            comp.clear();
            stack.push_back({r, c});
            seen[(size_t)r * cols + c] = 1;
            bool strong = false;
            while (!stack.empty())
            {
                const auto q = stack.back();
                stack.pop_back();
                comp.push_back(q);
                if (mag.at<int>(q.first, q.second) >= high)
                    strong = true;
                for (int dr = -1; dr <= 1; ++dr)
                    for (int dc = -1; dc <= 1; ++dc)
                    {
                        if (!dr && !dc)
                            continue;
                        const int rr = q.first + dr, cc = q.second + dc;
                        if (rr < 0 || cc < 0 || rr >= rows || cc >= cols)
                            continue;
                        const size_t k = (size_t)rr * cols + cc;
                        if (thin.at<uchar>(rr, cc) && !seen[k])
                        {
                            seen[k] = 1;
                            stack.push_back({rr, cc});
                        }
                    }
            }
            if (strong)
                for (const auto& q : comp)
                    out.at<uchar>(q.first, q.second) = 1;
        }
    }
}

/// 3×3 矩形膨胀（sub_1825ED380 的 HRLDilationRectClip）。
static void acDilate3(const cv::Mat& in, cv::Mat& out)
{
    out = in.clone();
    const int rows = in.rows, cols = in.cols;
    for (int r = 0; r < rows; ++r)
    {
        const uchar* p = in.ptr<uchar>(r);
        uchar* o = out.ptr<uchar>(r);
        for (int c = 0; c < cols; ++c)
        {
            if (!p[c])
                continue;
            for (int dr = -1; dr <= 1; ++dr)
            {
                const int rr = r + dr;
                if (rr < 0 || rr >= rows)
                    continue;
                for (int dc = -1; dc <= 1; ++dc)
                {
                    const int cc = c + dc;
                    if (cc >= 0 && cc < cols)
                        out.at<uchar>(rr, cc) = 1;
                }
            }
        }
    }
}

static int acCount(const cv::Mat& m)
{
    return cv::countNonZero(m);
}

static double acSymDiffScore(const cv::Mat& a, const cv::Mat& b)
{
    const int mx = std::max(acCount(a), acCount(b));
    if (mx <= 0)
        return 2.0;
    int sym = 0;
    for (int r = 0; r < a.rows; ++r)
    {
        const uchar* pa = a.ptr<uchar>(r);
        const uchar* pb = b.ptr<uchar>(r);
        for (int c = 0; c < a.cols; ++c)
            if ((pa[c] != 0) != (pb[c] != 0))
                ++sym;
    }
    return 2.0 - (double)sym / (double)mx;
}

// ------------------------------------------------- sub_1823F2140 候选生成
// 反编译依据（2026-11-06，IPMatchShape.c:43939-45005）：
//   1. 对 F(t) 数组做高斯平滑，σ 初值 max(min((n-1)/7.7979, max(n/75,1)·5), 0.3)，
//      每轮 ×0.9，直到 σ ≤ 3.0；首个有候选的 σ 会再缩小 0.9 复算一次后采用。
//   2. 平滑曲线的内部局部极小是候选；平台取中点。候选需满足
//      t ≥ MinContrast 且细化面积 ∈ [sqrt(maskArea), 0.3·maskArea]。
//   3. 突显度 score = 1 − F(min)/min(F(左峰), F(右峰))，相邻同盆地且
//      score ≤ 0.1 的极小合并；score/maxScore < 0.005 的候选丢弃。
//   4. 最后在原始 F 上从极小向右走到谷底，再向左退到 1% 平台左沿；
//      结果 ≤ 2 或 < MinContrast 时回退到谷底。
static const double kAcUnset = -3.402823466385289e38;

static void acSmoothVec(const std::vector<double>& in, double sigma,
                        std::vector<double>& out)
{
    const int n = (int)in.size();
    out.assign((size_t)n, 0.0);
    const int rad = (int)std::ceil(3.0 * sigma);
    std::vector<double> w((size_t)(2 * rad + 1));
    double wsum = 0.0;
    for (int k = -rad; k <= rad; ++k)
    {
        w[(size_t)(k + rad)] = std::exp(-(double)k * k / (2.0 * sigma * sigma));
        wsum += w[(size_t)(k + rad)];
    }
    for (int i = 0; i < n; ++i)
    {
        double acc = 0.0;
        for (int k = -rad; k <= rad; ++k)
        {
            const int j = std::max(0, std::min(n - 1, i + k));
            acc += w[(size_t)(k + rad)] * in[(size_t)j];
        }
        out[(size_t)i] = acc / wsum;
    }
}

/// 局部极值（平台取中点，返回 gray 阈值坐标）。端点平台不返回。
static void acExtrema(const std::vector<double>& y, bool wantMin,
                      std::vector<double>& xs)
{
    xs.clear();
    const int n = (int)y.size();
    int i = 0;
    while (i < n)
    {
        int j = i;
        while (j + 1 < n && y[(size_t)j + 1] == y[(size_t)i])
            ++j;
        const bool leftOk = (i == 0) || (wantMin ? (y[(size_t)i - 1] > y[(size_t)i])
                                                 : (y[(size_t)i - 1] < y[(size_t)i]));
        const bool rightOk =
            (j == n - 1) || (wantMin ? (y[(size_t)j] < y[(size_t)j + 1])
                                     : (y[(size_t)j] > y[(size_t)j + 1]));
        if (leftOk && rightOk && !(i == 0 && j == n - 1))
            xs.push_back(0.5 * (double)(i + j));
        i = j + 1;
    }
}

static int acClampInt(int v, int lo, int hi)
{
    return std::max(lo, std::min(hi, v));
}

/// sub_1823F2140 的核心：对长度为 n 的曲线（F(t) 或灰度直方图）做高斯
/// 平滑、内部极小/平台中点、面积过滤、突显度合并、1% 平台左沿。
/// sigmaMax：正常候选 = max(n/75,1)·5；直方图回退 = 5.0。
static std::vector<int> acSelectCandidates(const std::vector<double>& F,
                                           double sigmaMax, double maskArea,
                                           double minContrast,
                                           const std::function<int(int)>& areaAt)
{
    std::vector<int> empty;
    const int n = (int)F.size();
    if (n <= 1)
        return empty;
    const double aLo = std::sqrt(maskArea);
    const double aHi = 0.3 * maskArea;
    double sigma = std::max(std::min((double)(n - 1) / 7.7979, sigmaMax), 0.3);
    if (sigma <= 3.0)
        return empty;

    std::vector<double> Fs, mins, maxs, kept;
    bool flag = false;
    bool accepted = false;
    while (true)
    {
        acSmoothVec(F, sigma, Fs);
        acExtrema(Fs, true, mins);
        kept.clear();
        for (double x : mins)
        {
            if (x <= 0.0 || x >= (double)(n - 1))
                continue;
            if (x < minContrast)
                continue;
            const int ar =
                areaAt(acClampInt((int)std::floor(x + 0.5), 0, n - 1));
            if ((double)ar < aLo || (double)ar > aHi)
                continue;
            kept.push_back(x);
        }
        if (sbmDebug())
        {
            std::fprintf(stderr, "[dbg] acSel sigma=%.4f mins=%d kept=", sigma,
                         (int)mins.size());
            for (double x : kept)
                std::fprintf(stderr, " %.1f", x);
            std::fputc(10, stderr);
        }
        if (!kept.empty())
        {
            if (flag)
            {
                accepted = true;
                break;
            }
            flag = true;
            sigma *= 0.9;
        }
        else
        {
            flag = false;
            sigma *= 0.9;
            if (sigma <= 3.0)
                break;
        }
    }
    if (!accepted || kept.empty())
        return empty;

    acExtrema(Fs, false, maxs);
    struct Mc
    {
        double x, sc, left, right;
    };
    std::vector<Mc> list;
    for (double x : kept)
    {
        double left = 0.0;
        for (double m : maxs)
        {
            if (m >= x)
                break;
            left = m;
        }
        double right = (double)(n - 1);
        for (auto it = maxs.rbegin(); it != maxs.rend(); ++it)
        {
            if (*it <= x)
                break;
            right = *it;
        }
        const int li = acClampInt((int)std::floor(left + 0.5), 0, n - 1);
        const int ri = acClampInt((int)std::floor(right + 0.5), 0, n - 1);
        const double den = std::min(Fs[(size_t)li], Fs[(size_t)ri]);
        const int xi = acClampInt((int)std::floor(x + 0.5), 0, n - 1);
        const double sc =
            den > 0.0 ? std::max(1.0 - Fs[(size_t)xi] / den, 0.0) : 0.0;
        list.push_back(Mc{x, sc, left, right});
    }
    // 合并同盆地、双方突显度都 <= 0.1 的相邻极小（保留较低阈值）。
    std::vector<Mc> merged;
    for (const Mc& c : list)
    {
        if (!merged.empty())
        {
            Mc& p = merged.back();
            if (p.left == c.left && p.right == c.right && p.sc <= 0.1 && c.sc <= 0.1)
            {
                p.x = std::min(p.x, c.x);
                p.sc = std::max(p.sc, c.sc);
                continue;
            }
        }
        merged.push_back(c);
    }
    double smax = 0.0;
    for (const Mc& c : merged)
        smax = std::max(smax, c.sc);

    std::vector<int> out;
    for (const Mc& c : merged)
    {
        if (sbmDebug())
        {
            std::fprintf(stderr, "[dbg] acSel merged x=%.2f sc=%.4f L=%.1f R=%.1f", c.x,
                         c.sc, c.left, c.right);
            std::fputc(10, stderr);
        }
        int v = acClampInt((int)std::floor(c.x + 0.5), 0, n - 1);
        while (v < n - 1 && F[(size_t)v] > F[(size_t)v + 1])
            ++v;
        if (v == n - 1)
            v = acClampInt((int)std::floor(c.x + 0.5), 0, n - 1);
        int v139 = v, v140 = v;
        double v141 = F[(size_t)v];
        // HALCON 只在 F[n] > 0 时做向左的 1% 平台回溯；F[n] == 0
        // （直方图空 bin）直接跳过，此时 v143 = n + 1。
        if (1.01 * v141 > v141)
        {
            while (true)
            {
                if (v <= 1)
                    break;
                const bool le = v141 <= F[(size_t)v];
                v141 = std::min(v141, F[(size_t)v]);
                if (!le)
                    v140 = v;
                --v;
                if (!(1.01 * v141 > F[(size_t)v]))
                    break;
            }
            v139 = v;
        }
        int v143 = v139 + 1;
        if (v143 <= 2 || (double)v143 < minContrast)
            v143 = v140;
        if (!out.empty() && out.back() >= v143)
            continue;
        if (smax > 0.0 && c.sc / smax >= 0.005)
            out.push_back(v143);
    }
    return out;
}

/// 正常候选路径：F(t) 曲线按 gray 阈值展开（偶数实测、奇数线性插值），
/// 面积用相邻偶数样本近似（HALCON 对奇数阈值现算，只影响面积过滤）。
static std::vector<int> acBuildCandidates(const std::vector<int>& cts,
                                          const std::vector<double>& cfs,
                                          const std::vector<int>& cas, int n,
                                          double maskArea, double minContrast)
{
    if (cts.empty())
        return {};
    // HALCON 的数组长度 = 最后一个非空偶数下标 + 1（sub_1823F1AE0 的
    // *a9 = v28 - 1，v28 是 2×采样数）。下标是“灰度阈值”，真实梯度阈值
    // 由调用方乘 scale。
    if (n <= 1)
        return {};
    std::vector<double> F((size_t)n, 0.0);
    std::vector<int> A((size_t)n, -1);
    for (size_t i = 0; i < cts.size(); ++i)
    {
        F[(size_t)cts[i]] = cfs[i];
        A[(size_t)cts[i]] = cas[i];
    }
    for (int t = 1; t + 1 < n; t += 2)
        F[(size_t)t] = 0.5 * (F[(size_t)t - 1] + F[(size_t)t + 1]);
    for (int t = 0; t < n; ++t)
    {
        if (A[(size_t)t] >= 0)
            continue;
        if (t > 0 && A[(size_t)t - 1] >= 0)
            A[(size_t)t] = A[(size_t)t - 1];
        else if (t + 1 < n && A[(size_t)t + 1] >= 0)
            A[(size_t)t] = A[(size_t)t + 1];
    }
    auto areaAt = [&](int t) { return A[(size_t)acClampInt(t, 0, n - 1)]; };
    return acSelectCandidates(F, std::max((double)n / 75.0, 1.0) * 5.0, maskArea,
                              minContrast, areaAt);
}

/// 完整复刻 sub_1823EDC80 的 auto Contrast：候选（sub_1823F2140 的平滑 F 极小）
/// → 低阈值稳定性扫描（原始 Sobel 梯度，候选区域 3×3 膨胀的对称差，0.9/0.99）
/// → 高阈值 F 扫描（前向 1.08·Fmin / 0.95·area0，回退 1.02·area/1.1·F）
/// → 低阈值 F 细化（高阈值固定，向下灰度步长 4 → 灰度步长 1 → 真实阈值
///   步长 1（scale>1），取 1.1 容差内的 F 极小）。
/// F 曲线与候选生成在“灰度阈值”下标空间进行（真实梯度阈值 = 下标×scale），
/// scale = 2^(bitlen(max 原始梯度幅值)−8)，即 sub_1823EDC80 的 v35。
static HalconAutoContrast acEstimate(const cv::Mat& gray, int minContrast,
                                     const cv::Mat& domain)
{
    HalconAutoContrast r;
    if (gray.empty() || gray.type() != CV_8U)
        return r;
    cv::Mat grayI;
    gray.convertTo(grayI, CV_32S);
    // HALCON 的 image domain：PNG alpha 通道会被 read_image 用作域，
    // 阈值/NMS/IPThinning 全部裁剪到域内（实测瓶盖 alpha>0 区域
    // 237608 px；不裁剪会让 F 在背景边缘多出 900+ 像素、分量数减半）。
    const bool hasDomain =
        !domain.empty() && domain.size() == gray.size() && domain.type() == CV_8U;
    auto clipDomain = [&](cv::Mat& m) {
        if (hasDomain)
            cv::bitwise_and(m, domain, m);
    };
    const double domainArea =
        hasDomain ? (double)cv::countNonZero(domain) : (double)gray.rows * gray.cols;

    // 原始 Sobel 梯度（扫描/直方图回退都用这一套；候选区域另用平滑梯度）
    cv::Mat gRow, gCol, mag;
    acGradients(grayI, gRow, gCol, mag);

    // 1) 平滑梯度上的 F(t) 曲线：候选阈值 = F 最小平台的下沿
    cv::Mat sm, gRowS, gColS, magS;
    acGaussSmooth(gray, sm);
    acGradients(sm, gRowS, gColS, magS);
    int maxS = 0;
    for (int rr = 0; rr < magS.rows; ++rr)
    {
        const int* p = magS.ptr<int>(rr);
        for (int cc = 0; cc < magS.cols; ++cc)
            maxS = std::max(maxS, p[cc]);
    }
    if (maxS <= 0)
        return r;
    // HALCON 的阈值刻度：v35 = 1 << (bitlen(max raw |grad|) + 24)（32 位移位
    // 回绕后即 2^(bitlen-8)，bitlen<=8 时为 1）。F 数组用“灰度阈值”作下标，
    // 第 i 个样本的真实梯度阈值是 i*scale（sub_1823F1AE0 里 v26 += 2*a6）。
    int maxRaw = 0;
    for (int rr = 0; rr < mag.rows; ++rr)
    {
        const int* p = mag.ptr<int>(rr);
        const uchar* dm = hasDomain ? domain.ptr<uchar>(rr) : nullptr;
        for (int cc = 0; cc < mag.cols; ++cc)
            if (!dm || dm[cc])
                maxRaw = std::max(maxRaw, p[cc]);
    }
    int magBits = 0;
    for (int v = maxRaw; v > 0; v >>= 1)
        ++magBits;
    const int scale = 1 << std::max(magBits - 8, 0);
    std::vector<int> cts;
    std::vector<double> cfs;
    std::vector<int> cas;
    std::vector<int> cns;
    int lastEven = -1;
    for (int i = 0; i * scale <= maxS && i <= 255; i += 2)
    {
        const int t = i * scale;
        cv::Mat mask, thin;
        acNms(gRowS, gColS, magS, t, mask);
        clipDomain(mask);
        const int area = acCount(mask);
        if (area <= 0)
            break;  // HALCON 在第一个空区域处结束 F 曲线
        lastEven = i;
        acThinMask(mask, thin);
        const int thinArea = acCount(thin);
        const double f = acFragmentation(thin);
        // 研究探针：SBM_DUMP_ACF=<前缀> 时按阈值 dump NMS/细化掩膜。
        if (const char* dumpAcf = std::getenv("SBM_DUMP_ACF"))
        {
            if (t == 0 || t == 2 * scale)
            {
                char path[512];
                std::snprintf(path, sizeof(path), "%s_nms_%d.pgm", dumpAcf, t);
                cv::imwrite(path, mask * 255);
                std::snprintf(path, sizeof(path), "%s_thin_%d.pgm", dumpAcf, t);
                cv::imwrite(path, thin * 255);
            }
        }
        if (f > 0)
        {
            cts.push_back(i);
            cfs.push_back(f);
            cas.push_back(thinArea);
            cns.push_back(area);
        }
    }
    if (cts.empty())
        return r;
    if (sbmDebug())
    {
        for (size_t i = 0; i < cts.size(); ++i)
        {
            std::fprintf(stderr, "[dbg] acF t=%d F=%.5f area=%d nms=%d", cts[i], cfs[i],
                         cas[i], cns[i]);
            std::fputc(10, stderr);
        }
    }
    // 候选生成（sub_1823F2140，见上方的反编译说明）。n 是 gray 阈值数组长度
    // maxS+1（HALCON 的 a7），不是采样点数。
    bool candFromHistogram = false;
    std::vector<int> cands = acBuildCandidates(
        cts, cfs, cas, lastEven + 1, domainArea,
        (double)minContrast / (double)scale);
    for (int& c : cands)
        c = (int)std::floor((double)c * (double)scale + 0.5);
    if (cands.empty())
    {
        // HALCON 的直方图回退（LABEL_184..194）：F 曲线无候选时，用
        // **原始梯度幅值**的 256 bin 直方图（区域内）再调用一次
        // sub_1823F2140，σmax=5.0。wire_single → candidate=17。
        std::vector<double> hist(256, 0.0);
        for (int rr = 0; rr < mag.rows; ++rr)
        {
            const int* p = mag.ptr<int>(rr);
            const uchar* dm = hasDomain ? domain.ptr<uchar>(rr) : nullptr;
            for (int cc = 0; cc < mag.cols; ++cc)
            {
                if (dm && !dm[cc])
                    continue;
                // HRLHistoAbs(…, (float)scale, 256, …)：bin j 覆盖原始值
                // [j*scale, (j+1)*scale)，超出 256 bin 的幅值不统计。
                const int v = p[cc];
                if (v < 0)
                    continue;
                const int bin = v / scale;
                if (bin > 255)
                    continue;
                hist[(size_t)bin] += 1.0;
            }
        }
        hist[0] = hist[1];
        std::unordered_map<int, int> areaCache;
        auto areaAt = [&](int t) {
            auto it = areaCache.find(t);
            if (it != areaCache.end())
                return it->second;
            cv::Mat mm, th;
            acNms(gRow, gCol, mag, t * scale, mm);
            clipDomain(mm);
            acThinMask(mm, th);
            const int a = acCount(th);
            areaCache.emplace(t, a);
            return a;
        };
        cands = acSelectCandidates(hist, 5.0, domainArea,
                                   (double)minContrast / (double)scale, areaAt);
        for (int& c : cands)
            c = (int)std::floor((double)c * (double)scale + 0.5);
        candFromHistogram = !cands.empty();
        if (sbmDebug())
        {
            std::fprintf(stderr, "[dbg] acC histogram fallback -> %d candidates",
                         (int)cands.size());
            for (int c : cands)
                std::fprintf(stderr, " %d", c);
            std::fputc(10, stderr);
        }
    }
    if (cands.empty())
    {
        // 直方图回退仍失败时，sub_1823EDC80 用区域灰度均值兜底：
        // 阈值 = round(1.6 × mean)，score = 1（LABEL_195..197）。
        const double mean = cv::mean(gray)[0];
        const int thr = (int)std::floor(1.6 * mean + 0.5);
        cands.push_back(std::max(1, thr));
        if (sbmDebug())
        {
            std::fprintf(stderr, "[dbg] acC fallback mean=%.3f thr=%d", mean, thr);
            std::fputc(10, stderr);
        }
    }
    if (sbmDebug())
    {
        std::fprintf(stderr, "[dbg] acC candidates=");
        for (size_t i = 0; i < cands.size(); ++i)
            std::fprintf(stderr, " %d", cands[i]);
        std::fputc(10, stderr);
    }
    int cand = cands.front();
    r.candidate = cand;

    // 区域缓存：候选/扫描/细化会重复用到同一阈值。
    std::unordered_map<int, cv::Mat> regCache;
    auto regionAt = [&](int t) -> const cv::Mat& {
        auto it = regCache.find(t);
        if (it != regCache.end())
            return it->second;
        cv::Mat mask, thin;
        acNms(gRow, gCol, mag, t, mask);
        clipDomain(mask);
        acThinMask(mask, thin);
        return regCache.emplace(t, std::move(thin)).first->second;
    };
    // 候选区域用**平滑梯度**生成（sub_1823EDC80 的 v253），
    // 扫描区域用原始梯度（v274/v273/v267）——两套梯度不能混用。
    cv::Mat candMaskS, candReg;
    acNms(gRowS, gColS, magS, cand, candMaskS);
    clipDomain(candMaskS);
    acThinMask(candMaskS, candReg);
    cv::Mat candDil;
    acDilate3(candReg, candDil);
    auto scoreAt = [&](int t) { return acSymDiffScore(candDil, regionAt(t)); };

    // --- 低阈值稳定性扫描（sub_1823EDC80 第一阶段）
    // 第 1 趟：t = max(candidate, MinContrast) 起，步长 3，向上 60（≤255）；
    // 分数是“候选区域的 3×3 膨胀”与 t 区域（未膨胀）的对称差，
    // 低于当前最优 0.9 时立即结束该趟。
    // 直方图回退产生的候选**不跑稳定性扫描**（HALCON 实测：wire/Dst11
    // 的 [r] 只出现在高扫/细化段，low 直接取候选值）。
    int low = cand;
    if (!candFromHistogram)
    {
    const int scanStart = std::max(cand, minContrast);
    int scanEnd = std::min(cand + 60, 255);
    if (scanEnd < scanStart)
        scanEnd = scanStart;
    std::vector<double> scores((size_t)(scanEnd - scanStart + 1), kAcUnset);
    double best = kAcUnset;
    int bestT = -1;
    auto eval = [&](int t) {
        const double s = scoreAt(t);
        if (s > best + 2.220446049250313e-16)
        {
            best = s;
            bestT = t;
        }
        return s;
    };
    for (int t = scanStart; t <= scanEnd; t += 3)
    {
        const double s = eval(t);
        if (sbmDebug())
        {
            std::fprintf(stderr, "[dbg] acS t=%d score=%.5f areas=%d/%d/%d", t, s,
                         acCount(candReg), acCount(candDil), acCount(regionAt(t)));
            std::fputc(10, stderr);
        }
        if (0.9 * best <= s)
            scores[(size_t)(t - scanStart)] = s;
        else
            break;
    }
    // 第 2 趟：最优阈值 ±2 内步长 1 精化（v57=2 → LABEL_93）。
    if (bestT >= 0)
    {
        const int s0 = std::max(scanStart, bestT - 2);
        const int e0 = std::min(scanEnd, bestT + 2);
        for (int t = s0; t <= e0; ++t)
        {
            if (t == bestT)
                continue;
            const double s = eval(t);
            if (sbmDebug())
            {
                std::fprintf(stderr, "[dbg] acS2 t=%d score=%.5f", t, s);
                std::fputc(10, stderr);
            }
            if (0.9 * best <= s)
                scores[(size_t)(t - scanStart)] = s;
            else
                break;
        }
    }
    if (bestT < 0)
        return r;
    // 0.99 回溯：从最优阈值向下找第一个 ≤0.99·best 的已存分数；
    // 未存（-3.4e38）的阈值跳过。到 0 仍未找到时进入下扫。
    const double thr99 = 0.99 * best;
    int idx = bestT - scanStart;
    while (true)
    {
        const double v = scores[(size_t)idx];
        if (v <= thr99 && v != kAcUnset)
            break;
        if (idx <= 0)
            break;
        --idx;
    }
    low = cand;
    if (idx == 0 && (scores[0] > thr99 || scores[0] == kAcUnset))
    {
        // 下扫（unstable 模板）：第 1 趟从 scanStart-3 向下步长 3 到
        // MinContrast，第 2 趟在最后一格内步长 1 精化（case1/case2）。
        int t = scanStart - 3;
        int lowDown = scanStart;
        bool failed = false;
        while (t >= minContrast)
        {
            const double s = scoreAt(t);
            if (sbmDebug())
            {
                std::fprintf(stderr, "[dbg] acD t=%d score=%.5f thr=%.5f", t, s, thr99);
                std::fputc(10, stderr);
            }
            if (!(s > thr99))
            {
                lowDown = t + 3;
                failed = true;
                break;
            }
            lowDown = t;
            t -= 3;
        }
        (void)failed;
        const int bound = std::max(minContrast, lowDown - 3);
        for (int t2 = lowDown - 1; t2 >= bound; --t2)
        {
            const double s = scoreAt(t2);
            if (sbmDebug())
            {
                std::fprintf(stderr, "[dbg] acD2 t=%d score=%.5f thr=%.5f", t2, s, thr99);
                std::fputc(10, stderr);
            }
            if (!(s > thr99))
            {
                lowDown = t2 + 1;
                break;
            }
            lowDown = t2;
        }
        low = lowDown;
    }
    else
    {
        int j = idx;
        do
            ++j;
        while (j < (int)scores.size() && scores[(size_t)j] == kAcUnset);
        if (j >= (int)scores.size())
            j = idx;
        low = scanStart + j;
    }
    }  // end !candFromHistogram
    if (low < 1)
        low = 1;
    const cv::Mat& lowReg = regionAt(low);

    // --- 高阈值扫描（sub_1823EDC80 第二段，2026-11-06 逐行移植）
    // 第 1 趟：high = low..min(2·low,255)，步长 4；area <0.95·area0 或
    //          F >1.08·Fmin 停止（v140 停在失败点，正常结束则越过末点）。
    // 第 2 趟：max(low, v140-3) .. min(end, v140-1)，步长 1，运行最小值延续。
    // 回退：参考点 refIdx=max(low,v140-1)，在已测阈值中向下跳过未测项，
    //       只要 area <1.02·areaRef 且 F <1.1·Fref 就接受。
    // 复验：从回退结果-1 起用 fresh 滞后调用逐档下探，首个不满足
    //       1.02/1.1 的阈值处停止，取最后一个通过值（v170=1 分支）。
    std::vector<int> hArea(256, -1);
    std::vector<double> hF(256, -1.0);
    auto hystAt = [&](int t, int& a, double& f) {
        cv::Mat reg;
        acHysteresis(lowReg, mag, t, reg);
        a = acCount(reg);
        f = acFragmentation(reg);
    };
    const int hEnd = std::min(2 * low, 255);
    int area0 = 0;
    double runMinF = -1.0;
    int lastT = low;
    {
        int t = low;
        while (true)
        {
            int a;
            double f;
            hystAt(t, a, f);
            hArea[(size_t)t] = a;
            hF[(size_t)t] = f;
            if (sbmDebug())
            {
                std::fprintf(stderr, "[dbg] acH p1 t=%d area=%d F=%.5f", t, a, f);
                std::fputc(10, stderr);
            }
            if (t == low)
            {
                area0 = a;
                runMinF = f;
            }
            else
                runMinF = std::min(runMinF, f);
            lastT = t;
            if (f > 1.08 * runMinF || (double)a < 0.95 * (double)area0)
                break;
            t += 4;
            lastT = t;
            if (t > hEnd)
                break;
        }
    }
    {
        const int lastT1 = lastT;
        int p2s = lastT1 - 3;
        if (low >= p2s)
            p2s = low;
        const int p2e = std::min(hEnd, lastT1 - 1);
        lastT = p2s;  // v140 = v145（即使第 2 趟不执行也要写入）
        for (int t = p2s; t <= p2e; ++t)
        {
            int a;
            double f;
            hystAt(t, a, f);
            hArea[(size_t)t] = a;
            hF[(size_t)t] = f;
            if (sbmDebug())
            {
                std::fprintf(stderr, "[dbg] acH p2 t=%d area=%d F=%.5f", t, a, f);
                std::fputc(10, stderr);
            }
            runMinF = std::min(runMinF, f);
            lastT = t;
            if (f > 1.08 * runMinF || (double)a < 0.95 * (double)area0)
                break;
            lastT = t + 1;
        }
    }
    const int refIdx = std::max(low, lastT - 1);
    const int areaRef = hArea[(size_t)refIdx];
    const double fRef = hF[(size_t)refIdx];
    int accepted = refIdx;
    {
        int v = refIdx - 1;
        while (true)
        {
            while (v > low && hArea[(size_t)v] == -1 && hF[(size_t)v] == -1.0)
                --v;
            if (v <= low)
                break;
            if (!(1.02 * (double)areaRef > (double)hArea[(size_t)v] &&
                  1.1 * fRef > hF[(size_t)v]))
                break;
            accepted = v;
            --v;
        }
    }
    int high = std::max(low, accepted);
    for (int t = high - 1; t > low; --t)
    {
        int a;
        double f;
        hystAt(t, a, f);
        if (sbmDebug())
        {
            std::fprintf(stderr,
                         "[dbg] acH rv t=%d area=%d F=%.5f ref=(%d,%.5f)", t, a, f,
                         areaRef, fRef);
            std::fputc(10, stderr);
        }
        if (!(1.02 * (double)areaRef > (double)a && 1.1 * fRef > f))
            break;
        high = t;
    }

    // --- 低阈值 F 细化（sub_1823EDC80 最后一段，v181=1..3）
    // 高阈值固定，把低阈值从 low 向下扫：先步长 4 直到 MinContrast，
    // 再在最后一格内步长 1。新的低阈值用 region(low=t) + 滞后(high) 的
    // 碎片度 F 决定：F 更小就更新；当前 F ≥ 1.1×运行最小值时停止。
    auto refinedF = [&](int t) {
        cv::Mat thin = regionAt(t);
        cv::Mat reg;
        acHysteresis(thin, mag, high, reg);
        return acFragmentation(reg);
    };
    int lowOut = low;
    double fminC = refinedF(lowOut);
    // 粗扫在“灰度阈值”空间步长 4（真实阈值步长 4*scale，scale=1 时不变）
    for (int t = lowOut - 4 * scale; t >= minContrast; t -= 4 * scale)
    {
        const double f = refinedF(t);
        if (sbmDebug())
        {
            std::fprintf(stderr, "[dbg] acP c1 t=%d F=%.5f min=%.5f", t, f, fminC);
            std::fputc(10, stderr);
        }
        if (fminC > f)
        {
            fminC = f;
            lowOut = t;
        }
        if (!(fminC * 1.1 > f))
            break;
    }
    {
        // 中扫：灰度步长 1（真实阈值步长 scale），覆盖最后一格的 3 个位置
        const int bound = std::max(minContrast, lowOut - 3 * scale);
        for (int t = lowOut - scale; t >= bound; t -= scale)
        {
            const double f = refinedF(t);
            if (sbmDebug())
            {
                std::fprintf(stderr, "[dbg] acP c2 t=%d F=%.5f min=%.5f", t, f, fminC);
                std::fputc(10, stderr);
            }
            if (fminC > f)
            {
                fminC = f;
                lowOut = t;
            }
            if (!(fminC * 1.1 > f))
                break;
        }
    }
    if (scale > 1)
    {
        // 细扫：真实阈值步长 1，靠近当前低阈值再试 3 个位置（HALCON 在
        // scale>1 时把 v63 切回 1 后做的最后一段）。
        const int bound = std::max(minContrast, lowOut - 3);
        for (int t = lowOut - 1; t >= bound; --t)
        {
            const double f = refinedF(t);
            if (sbmDebug())
            {
                std::fprintf(stderr, "[dbg] acP c3 t=%d F=%.5f min=%.5f", t, f, fminC);
                std::fputc(10, stderr);
            }
            if (fminC > f)
            {
                fminC = f;
                lowOut = t;
            }
            if (!(fminC * 1.1 > f))
                break;
        }
    }

    r.low = lowOut;
    r.high = high;
    r.ok = true;
    if (sbmDebug())
    {
        std::fprintf(stderr,
                     "[dbg] halcon auto-contrast candidate=%d low=%d high=%d "
                     "(stability low=%d)",
                     cand, lowOut, high, low);
        std::fputc(10, stderr);
    }
    return r;
}

/** auto Contrast：HALCON 的 IPEstimateShapeModelContrast 在平滑后的梯度幅值
 *  直方图上做阈值稳定性扫描（3×3 膨胀后的区域对称差 + 0.9/0.99 平台选择），
 *  完整的候选阈值扫描顺序尚未逐行还原。默认仍用已验证的近似：
 *  high = 0.35 × P90(非零梯度幅值)、low = high/2。
 *
 *  注意：2026-11-05 曾把默认改成 Otsu，虽然改善了 1105 电池托盘的区分度，
 *  但 test_angle（印刷瓶盖）模型的点数和分布被改变，9 张图分数从
 *  0.894–0.998 掉到 0.640–0.858，find 时间也变长——属于“修好一个、坏了
 *  另一个”的启发式，已回退。Otsu 仅保留为 `SBM_AUTO_CONTRAST=otsu` 实验。
 *  正确做法是按反编译实现稳定平台扫描，而不是换一个分位数近似。 */
EdgeParams autoContrast(const cv::Mat& mag, double minContrastHint)
{
    std::vector<float> v;
    v.reserve((size_t)mag.rows * mag.cols);
    float maxMag = 0;
    for (int r = 0; r < mag.rows; ++r)
    {
        const float* p = mag.ptr<float>(r);
        for (int c = 0; c < mag.cols; ++c)
            if (p[c] > 0)
            {
                v.push_back(p[c]);
                maxMag = std::max(maxMag, p[c]);
            }
    }
    if (v.empty() || maxMag <= 0)
        throw std::runtime_error("shapeMatch: template has no gradient");

    static const bool useP90 = [] {
        const char* e = std::getenv("SBM_AUTO_CONTRAST");
        return e == nullptr || std::strcmp(e, "otsu") != 0;
    }();
    // A/B：HALCON auto Contrast 的阈值通常比我们 0.35×P90 低，模型点更密。
    // SBM_AUTO_CONTRAST_P90=<f> 覆盖该系数（默认 0.35）。
    static const float p90Factor = [] {
        const char* e = std::getenv("SBM_AUTO_CONTRAST_P90");
        return e ? std::max(0.01f, std::min(2.f, (float)std::atof(e))) : 0.35f;
    }();

    EdgeParams p;
    if (useP90)
    {
        std::nth_element(v.begin(), v.begin() + v.size() * 9 / 10, v.end());
        const float p90 = v[v.size() * 9 / 10];
        p.high = std::max(1.0f, p90Factor * p90);
    }
    else
    {
        const int kBins = 256;
        double hist[kBins] = {0};
        for (float m : v)
        {
            int b = (int)((double)m / (double)maxMag * kBins);
            if (b >= kBins)
                b = kBins - 1;
            hist[b] += 1.0;
        }
        const double total = (double)v.size();
        double sumAll = 0.0;
        for (int i = 0; i < kBins; ++i)
            sumAll += i * hist[i];
        double sumB = 0.0, wB = 0.0, bestVar = -1.0;
        int bestBin = 0;
        for (int i = 0; i < kBins; ++i)
        {
            wB += hist[i];
            if (wB <= 0)
                continue;
            const double wF = total - wB;
            if (wF <= 0)
                break;
            sumB += i * hist[i];
            const double mB = sumB / wB;
            const double mF = (sumAll - sumB) / wF;
            const double var = wB * wF * (mB - mF) * (mB - mF);
            if (var > bestVar)
            {
                bestVar = var;
                bestBin = i;
            }
        }
        if (bestVar > 0)
            p.high = std::max(1.0, (bestBin + 0.5) * (double)maxMag / kBins);
        else
        {
            // 几乎无梯度（直方图退化）：退回分位数，保证仍能建出模型。
            std::nth_element(v.begin(), v.begin() + v.size() * 9 / 10, v.end());
            p.high = std::max(1.0f, 0.35f * v[v.size() * 9 / 10]);
        }
    }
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
 * Zhang-Suen 细化：把 NMS 后的多像素边缘带压成单像素脊线。
 * 对应 HALCON IPFinishShapeModelSub 里的 IPThinning。
 */
void thinEdgeMask(const cv::Mat& src, cv::Mat& dst)
{
    dst = src.clone();
    if (dst.empty())
        return;
    const int rows = dst.rows, cols = dst.cols;
    std::vector<cv::Point> del;
    bool changed = true;
    while (changed)
    {
        changed = false;
        for (int step = 0; step < 2; ++step)
        {
            del.clear();
            for (int r = 1; r < rows - 1; ++r)
            {
                const uchar* pm = dst.ptr<uchar>(r);
                const uchar* pu = dst.ptr<uchar>(r - 1);
                const uchar* pd = dst.ptr<uchar>(r + 1);
                for (int c = 1; c < cols - 1; ++c)
                {
                    if (!pm[c])
                        continue;
                    const int p2 = pu[c] != 0, p3 = pu[c + 1] != 0, p4 = pm[c + 1] != 0,
                              p5 = pd[c + 1] != 0, p6 = pd[c] != 0, p7 = pd[c - 1] != 0,
                              p8 = pm[c - 1] != 0, p9 = pu[c - 1] != 0;
                    const int b = p2 + p3 + p4 + p5 + p6 + p7 + p8 + p9;
                    if (b < 2 || b > 6)
                        continue;
                    const int a = (p2 == 0 && p3) + (p3 == 0 && p4) + (p4 == 0 && p5) +
                                  (p5 == 0 && p6) + (p6 == 0 && p7) + (p7 == 0 && p8) +
                                  (p8 == 0 && p9) + (p9 == 0 && p2);
                    if (a != 1)
                        continue;
                    if (step == 0)
                    {
                        if (p2 * p4 * p6 != 0 || p4 * p6 * p8 != 0)
                            continue;
                    }
                    else
                    {
                        if (p2 * p4 * p8 != 0 || p2 * p6 * p8 != 0)
                            continue;
                    }
                    del.push_back(cv::Point(c, r));
                }
            }
            for (const cv::Point& p : del)
                dst.at<uchar>(p.y, p.x) = 0;
            if (!del.empty())
                changed = true;
        }
    }
}

/**
 * 细化入口：默认 Zhang-Suen；SBM_HALCON_THIN=1 时改用 regionMorphology
 * 里逐像素复刻的 IPThinning（HALCON skeleton 内部算法）。
 * 复刻版在 HALCON 建模的 117 组真实 NMS 输入上与 skeleton 输出逐像素一致。
 */
void thinMaskDispatch(const cv::Mat& src, cv::Mat& dst)
{
    static const bool useHalconThin = std::getenv("SBM_HALCON_THIN") != nullptr;
    if (!useHalconThin)
    {
        thinEdgeMask(src, dst);
        return;
    }
    const regionMorph::Region in = regionMorph::FromMask(src.data, src.cols, src.rows);
    const regionMorph::Region out = regionMorph::Thinning(in);
    dst = cv::Mat::zeros(src.size(), CV_8U);
    regionMorph::ToMask(out, src.cols, src.rows, dst.data);
}

/**
 * HALCON 风格的模型点提取：NMS + 滞后 + Zhang-Suen 细化 + 轮廓按 stride 抽样。
 * HALCON 的匹配点来自 IPThinning 后的 XLD 轮廓；这里用 OpenCV 轮廓等价实现。
 * 点坐标按 HALCON 的记录方式取像素中心 +0.5，方向取该点 Sobel 单位方向。
 */
/// 在细化后的单像素轮廓上做滞后生长，对应 HALCON sub_1823F1660 的顺序：
/// 阈值(low) → NMS → IPThinning → 若 high!=low，再以 high 为种子、
/// 在 low 的细化轮廓内做 8 邻域扩散（sub_1823F0C80）。
/// 旧路径是先对粗边缘做滞后再细化，候选点/点数会多约 20%。
void thinHysteresis(const cv::Mat& thin, const cv::Mat& mag, double low, double high,
                    cv::Mat& out)
{
    out = cv::Mat::zeros(thin.size(), CV_8U);
    std::vector<cv::Point> stack;
    for (int r = 0; r < thin.rows; ++r)
    {
        const uchar* pt = thin.ptr<uchar>(r);
        const float* pm = mag.ptr<float>(r);
        uchar* po = out.ptr<uchar>(r);
        for (int c = 0; c < thin.cols; ++c)
            if (pt[c] && pm[c] >= high)
            {
                po[c] = 1;
                stack.push_back(cv::Point(c, r));
            }
    }
    for (size_t i = 0; i < stack.size(); ++i)
    {
        const int r = stack[i].y, c = stack[i].x;
        for (int dr = -1; dr <= 1; ++dr)
            for (int dc = -1; dc <= 1; ++dc)
            {
                const int rr = r + dr, cc = c + dc;
                if (rr < 0 || cc < 0 || rr >= thin.rows || cc >= thin.cols)
                    continue;
                if (!out.at<uchar>(rr, cc) && thin.at<uchar>(rr, cc) &&
                    mag.at<float>(rr, cc) >= low)
                {
                    out.at<uchar>(rr, cc) = 1;
                    stack.push_back(cv::Point(cc, rr));
                }
            }
    }
}

void extractEdgesHalcon(const cv::Mat& img8u, const EdgeParams& ep, int stride,
                        std::vector<ModelPoint>& out, int* thinAreaOut = nullptr,
                        const cv::Mat& domain = cv::Mat())
{
    out.clear();
    cv::Mat gx, gy, mag;
    gradients(img8u, gx, gy, mag);

    cv::Mat edge, thin;
    // HALCON 的 image domain 在阈值/NMS 之后、IPThinning 之前裁剪；
    // alpha 域（PNG 透明区）不参与细化，否则边界渗色会改变轮廓拓扑。
    auto clipDomain = [&](cv::Mat& m) {
        if (!domain.empty() && domain.size() == m.size())
            cv::bitwise_and(m, domain, m);
    };
    static const bool halconHyst = std::getenv("SBM_HALCON_HYST") != nullptr;
    if (halconHyst)
    {
        // HALCON 顺序：先在 low 上 NMS+细化，再在细化轮廓内做 high→low 滞后。
        edgeMaskQuantized(gx, gy, mag, ep.low, ep.low,
                          std::max(ep.low, ep.minContrast), edge);
        clipDomain(edge);
        thinMaskDispatch(edge, thin);
        cv::Mat grown;
        thinHysteresis(thin, mag, ep.low, ep.high, grown);
        if (ep.minContrast > ep.low)
        {
            for (int r = 0; r < grown.rows; ++r)
            {
                uchar* pg = grown.ptr<uchar>(r);
                const float* pm = mag.ptr<float>(r);
                for (int c = 0; c < grown.cols; ++c)
                    if (pg[c] && pm[c] < ep.minContrast)
                        pg[c] = 0;
            }
        }
        thin = grown;
    }
    else
    {
        edgeMaskQuantized(gx, gy, mag, ep.low, ep.high,
                          std::max(ep.low, ep.minContrast), edge);
        clipDomain(edge);
        thinMaskDispatch(edge, thin);
    }
    if (sbmDebug())
        std::fprintf(stderr, "[dbg] extract: edge=%d thin=%d stride=%d\n",
                     cv::countNonZero(edge), cv::countNonZero(thin), stride);
    // 研究探针：dump 细化后的区域（SBM_DUMP_THIN=<前缀>），用于和 HALCON
    // sub_1823F0F60 的真实 F 输入区域逐像素对比。默认不写任何文件。
    if (const char* dumpThin = std::getenv("SBM_DUMP_THIN"))
    {
        static int dumpIdx = 0;
        const int idx = dumpIdx++;
        char path[512];
        std::snprintf(path, sizeof(path), "%s_%d.pgm", dumpThin, idx);
        cv::Mat vis;
        thin.convertTo(vis, CV_8U, 255);
        cv::imwrite(path, vis);
        std::snprintf(path, sizeof(path), "%s_edge_%d.pgm", dumpThin, idx);
        edge.convertTo(vis, CV_8U, 255);
        cv::imwrite(path, vis);
    }
    // HALCON `Optimization='auto'` 用细化轮廓区域（IPThinning 后的区域）的
    // 面积选点缩减档位（IPCheckShapeModelParams，IPMatchShape.c:36829-36848）。
    // 这里输出同一量：细化掩膜的像素数。
    if (thinAreaOut)
        *thinAreaOut = cv::countNonZero(thin);

    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(thin, contours, cv::RETR_LIST, cv::CHAIN_APPROX_NONE);
    stride = std::max(1, stride);
    const int rows = thin.rows, cols = thin.cols;
    // 去重键用“细化轮廓的原始像素”，不能用亚像素坐标 floor：亚像素细化后
    // 相邻轮廓点会落进同一个 floor 格子，按幅值二选一会丢掉另一侧的点，
    // 使模型点集质心偏移（pcb_focus 031 的 col 峰值因此偏 +2px）。
    std::vector<uint64_t> keyOf;
    for (const std::vector<cv::Point>& c : contours)
    {
        for (int i = 0; i < (int)c.size(); i += stride)
        {
            const int r = c[i].y, col = c[i].x;
            // 默认丢弃最外一圈：梯度/亚像素拟合在边界不稳定。SBM_MODEL_KEEP_BORDER=1
            // 保留，用于验证边界点丢弃是否造成模型点集质心偏移。
            static const bool keepBorder =
                std::getenv("SBM_MODEL_KEEP_BORDER") != nullptr;
            if (keepBorder)
            {
                if (r < 0 || col < 0 || r >= rows || col >= cols)
                    continue;
            }
            else if (r < 1 || col < 1 || r >= rows - 1 || col >= cols - 1)
                continue;
            const float x = gx.at<float>(r, col), y = gy.at<float>(r, col);
            const float n = std::sqrt(x * x + y * y);
            if (n <= 0)
                continue;
            // HALCON 的模型点来自细化后的 XLD 轮廓，并沿梯度做
            // IPGradientSubpixel 亚像素细化、在亚像素位置重算法向。
            // SBM_MODEL_SUBPIX=1 启用（与旧 NMS 路径同一套实现）。
            static const bool subPix = std::getenv("SBM_MODEL_SUBPIX") != nullptr;
            static const bool subPixRawNormal =
                std::getenv("SBM_MODEL_SUBPIX_RAWNORMAL") != nullptr;
            double uy = y / n, ux = x / n;
            double nr = r, nc = col;
            if (subPix)
            {
                const double t = gradientSubpixel(mag, r, col, uy, ux);
                nr = r + uy * t;
                nc = col + ux * t;
                if (std::fabs(t) > 1e-9 && !subPixRawNormal)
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
            }
            ModelPoint p;
            // HALCON 的匹配点记录是整数偏移（16B: int 偏移 + 方向），
            // SBM_MODEL_INT=1 用整数点做 A/B；默认保留 +0.5 连续坐标。
            static const bool intPoints = std::getenv("SBM_MODEL_INT") != nullptr;
            p.row = subPix ? (float)nr : (float)r + (intPoints ? 0.f : 0.5f);
            p.col = subPix ? (float)nc : (float)col + (intPoints ? 0.f : 0.5f);
            p.dRow = (float)uy;
            p.dCol = (float)ux;
            p.mag = n;
            out.push_back(p);
            keyOf.push_back(((uint64_t)(uint32_t)r << 32) | (uint32_t)col);
        }
    }
    // 同一像素可能被多条轮廓重复收录（细化后在粗层/掩膜边界尤其明显）。
    // 重复点会放大该方向的权重、在粗层制造虚假峰（64×64 小模板的
    // self-test 曾因此在顶层偏 2.5 px）。按像素去重，保留幅值最大者。
    // SBM_NO_DEDUP=1 可恢复旧行为做 A/B。
    if (std::getenv("SBM_NO_DEDUP") == nullptr)
    {
        std::unordered_map<uint64_t, int> seen;
        std::vector<ModelPoint> uniq;
        uniq.reserve(out.size());
        for (size_t i = 0; i < out.size(); ++i)
        {
            const ModelPoint& p = out[i];
            const uint64_t key = keyOf[i];
            auto it = seen.find(key);
            if (it == seen.end())
            {
                seen[key] = (int)uniq.size();
                uniq.push_back(p);
            }
            else if (p.mag > uniq[it->second].mag)
                uniq[it->second] = p;
        }
        out.swap(uniq);
    }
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

/// HALCON 自动尺度步长：最远点移动 2px 对应的缩放量。
/// 反编译 IPFinishShapeModelSub.analysis.md §3.4：scaleStep = 2 / sqrt(R²)。
double autoScaleStep(double radius)
{
    if (radius <= 1e-6)
        return 0.02;
    double s = 2.0 / radius;
    return std::max(1e-4, std::min(s, 0.5));
}

/// aniso 的行/列自动步长：sqrt(2) / 该方向最大偏移。
double autoAnisoStep(double radius)
{
    if (radius <= 1e-6)
        return 0.02;
    return std::max(1e-4, std::min(1.4142135623730951 / radius, 0.5));
}

/**
 * HALCON 创建 scaled/aniso 模型时会把范围略微扩张，保证 1.0 落在尺度网格上
 * （create_scaled_shape_model 文档）。若 1.0 已经是网格点（允许 n=0）则不动；
 * 否则把下限降到最近的网格点，上限补足到范围总长增加一个 step。
 */
void alignScaleRangeToOne(double& lo, double& hi, double step)
{
    if (!(step > 1e-12) || hi <= lo + 1e-12)
        return;
    const double ratio = (1.0 - lo) / step;
    const double n = std::round(ratio);
    if (n >= 0.0 && std::fabs(lo + n * step - 1.0) <= 1e-9 * std::max(1.0, std::fabs(lo)))
        return;

    // 只允许把下限向下移动最多一个 step；并且修正后的区间必须仍然
    // 包含 1.0。否则（例如请求 [1.75,1.95] 或 [0.9,0.95]）保持原范围，
    // 不能把整个搜索范围拖到 1.0 附近。
    const double nn = std::ceil(ratio);
    const double newLo = 1.0 - nn * step;
    const double d = lo - newLo;          // 正常应在 [0, step]
    const double newHi = hi + (step - d);
    if (d < -1e-12 || d > step + 1e-12)
        return;
    if (newLo > 1.0 + 1e-9 || newHi < 1.0 - 1e-9)
        return;
    lo = newLo;
    hi = newHi;
}

/// 按 HALCON 的格子规则离散化一个参数范围：n = max(2, round(range/step)+1)。
/// 返回离散个数 n 与端点对齐后的实际步长；range=0 时 n=1、step=0。
void discretizeRange(double lo, double hi, double step, int& n, double& stepEff)
{
    const double range = hi - lo;
    if (range <= 1e-12 || step <= 1e-12)
    {
        n = 1;
        stepEff = 0.0;
        return;
    }
    n = (int)std::lround(range / step) + 1;
    if (n < 2)
        n = 2;
    stepEff = range / (n - 1);
}

/// 每层网格上第 i 个尺度的值。
inline double gridValue(double start, double step, int n, int i)
{
    if (n <= 1)
        return start;
    if (i < 0)
        i = 0;
    if (i >= n)
        i = n - 1;
    return start + step * i;
}

/// 连续尺度 -> 该层网格索引（最近邻，clamp）。
inline int gridIndex(double value, double start, double step, int n)
{
    if (n <= 1 || step <= 1e-12)
        return 0;
    int i = (int)std::lround((value - start) / step);
    return std::max(0, std::min(n - 1, i));
}

} // namespace

// ---------------------------------------------------------------- 建模

namespace {
enum ScaleKind
{
    kScaleNone = 0,
    kScaleUniform = 1,
    kScaleAniso = 2
};

ShapeModel createShapeModelImpl(const cv::Mat& templ, const CreateParams& params, int scaleKind)
{
    cv::Mat gray = toGray(templ);

    cv::Rect roi = params.roi;
    if (roi.width <= 0 || roi.height <= 0)
        roi = cv::Rect(0, 0, gray.cols, gray.rows);
    roi &= cv::Rect(0, 0, gray.cols, gray.rows);
    if (roi.width < 8 || roi.height < 8)
        throw std::invalid_argument("shapeMatch: template ROI too small");

    // 模板 mask：空 = ROI 内全 1；支持整幅 templ 尺寸或 ROI 尺寸。
    TemplateMask roiMask;
    if (params.mask.empty())
    {
        roiMask = TemplateMask::fullMask(roi.width, roi.height);
    }
    else
    {
        cv::Mat maskRoi;
        if (params.mask.size() == templ.size())
            maskRoi = params.mask(roi);
        else if (params.mask.size() == roi.size())
            maskRoi = params.mask;
        else
        {
            cv::resize(params.mask, maskRoi, roi.size(), 0, 0, cv::INTER_NEAREST);
        }
        roiMask = TemplateMask::fromMat(maskRoi, roi.width, roi.height);
    }

    ShapeModel model;
    model.templateWidth = roi.width;
    model.templateHeight = roi.height;
    model.mask = roiMask;
    // 旧约定 (width-1)/2 与 HALCON 的 get_shape_model_origin 一致，作为默认。
    // SBM_ORIGIN_HALF=1 用几何中心 width/2 做 A/B：它修正了部分系统性
    // -0.5px 偏差（wire/bigModel1），但会让 pcb_focus/Dst5 的亚像素结果
    // 变差，尚未达到零回归，所以不设为默认。
    static const bool halfOrigin = std::getenv("SBM_ORIGIN_HALF") != nullptr;
    model.originCol = roi.x + (halfOrigin ? roi.width * 0.5 : (roi.width - 1) * 0.5);
    model.originRow = roi.y + (halfOrigin ? roi.height * 0.5 : (roi.height - 1) * 0.5);
    model.metric = params.metric;
    model.optimization = params.optimization;

    // --- 尺度范围（HALCON 的三个创建算子只在范围过滤与自动步长上不同）
    double scaleLo = 1.0, scaleHi = 1.0;
    double anisoLo = 0.0, anisoHi = 0.0;
    if (scaleKind == kScaleUniform)
    {
        scaleLo = params.scaleMin;
        scaleHi = params.scaleMax;
        if (scaleLo <= 0 || scaleHi <= 0)
            throw std::invalid_argument("shapeMatch: scale range must be positive");
        if (scaleHi < scaleLo)
            std::swap(scaleLo, scaleHi);
    }
    else if (scaleKind == kScaleAniso)
    {
        scaleLo = params.scaleRowMin;
        scaleHi = params.scaleRowMax;
        anisoLo = params.scaleColMin;
        anisoHi = params.scaleColMax;
        if (scaleLo <= 0 || scaleHi <= 0 || anisoLo <= 0 || anisoHi <= 0)
            throw std::invalid_argument("shapeMatch: aniso scale range must be positive");
        if (scaleHi < scaleLo)
            std::swap(scaleLo, scaleHi);
        if (anisoHi < anisoLo)
            std::swap(anisoLo, anisoHi);
        model.anisoEnabled = true;
    }

    // --- 金字塔层数（反编译公式）
    const int maxExtent = std::max(roi.width, roi.height);
    int maxLevels = (int)std::floor(std::log((double)maxExtent) / std::log(2.0));
    int autoLevels = (maxLevels <= 3) ? 1 : (maxLevels - 2);
    if (autoLevels < 1)
        autoLevels = 1;
    int levels = params.numLevels > 0 ? std::min(params.numLevels, autoLevels) : autoLevels;

    // --- 逐层提边缘
    // 默认走 HALCON 风格：先按 auto Contrast 的高斯平滑，再细化成单像素
    // 轮廓并按 stride 抽样。SBM_MODEL_LEGACY=1 可切回旧的 NMS + 网格取最大。
    const bool halconModel = std::getenv("SBM_MODEL_LEGACY") == nullptr;
    // 注意：toGray() 对单通道模板返回的是原 Mat 的浅拷贝。如果这里用
    // `cv::Mat edgeGray = gray`，GaussianBlur(src, dst) 会复用同一块数据，
    // 把调用者的模板图本身逐次模糊；界面每次 Execute 重建模型时模板会越来越糊，
    // 特征点/匹配数量逐次变化。必须让 dst 为空，由 OpenCV 重新分配。
    cv::Mat edgeGray;
    if (halconModel && std::getenv("SBM_MODEL_RAW") == nullptr)
    {
        // HALCON 的自动 Contrast 先 IPGauss 再 Sobel；这里用同样的预平滑，
        // 避免把模板 L0 的高频噪声当成模型点。SBM_MODEL_RAW=1 可 A/B；
        // SBM_MODEL_SIGMA 可覆盖平滑尺度（默认 0.9）。
        double sigma = 0.9;
        if (const char* e = std::getenv("SBM_MODEL_SIGMA"))
            sigma = std::max(0.1, std::atof(e));
        cv::GaussianBlur(gray, edgeGray, cv::Size(0, 0), sigma);
    }
    else
    {
        edgeGray = gray;
    }
    std::vector<cv::Mat> pyr = buildPyramid(edgeGray, levels);
    // Optimization='auto'：HALCON 先按 stride=1 提取最细层轮廓，再按细化
    // 轮廓区域的面积决定点缩减档位（IPCheckShapeModelParams，
    // IPMatchShape.c:36829-36848）：
    //   area <= 1400 → none(1)，<= 2100 → low(2)，
    //   <= 2800 → medium(3)，else → high(4)。
    // 这里 L0 先按 stride 1 提取，拿到面积后若需要缩减则重提 L0，
    // 高层沿用同一 stride（与 IPFinishShapeModel 的逐层点缩减一致）。
    //
    // 默认关闭：把 case2 从 stride 3 换成 HALCON 的 none 后，360° 搜索曾
    // 漏掉 0° 真位姿、先出 90° 镜像峰；根因是稠密模型的细化候选下限 16
    // 剪掉了同位置的多角度假设，已改为“整圈搜索 64”（见 refine 处）。
    // 修复后 case2 360° 能回到 0° 0.9991；但在 221 案例全量套件上，面积
    // 规则默认开启仍会让 pcb_focus 部分亚像素变差、Dst4 少 2 个匹配，
    // 所以仍保留为 SBM_AUTO_OPT_AREA=1 实验开关，等误差源解决后再评估。
    static const bool halconAutoOpt = std::getenv("SBM_AUTO_OPT_AREA") != nullptr;
    const bool autoOptimization =
        halconAutoOpt && (params.optimization.empty() || params.optimization == "auto");
    int cell = autoOptimization ? 1 : optimizationCell(params.optimization);
    // HALCON 的 MinContrast 与 Contrast 是两个独立参数：
    //   MinContrast('auto') = round(2.5 × 噪声 RMS)（IPEstimateNoise），
    //   且当 Contrast 是显式值（或 MinContrast='auto'）时再钳到 contrastLow：
    //   minContrast = min(minContrast, contrastLow)。
    // 旧实现把 MinContrast 绑定成 contrastLow/4（= high/8），手动调高 Contrast
    // 会把搜索侧 MinContrast 一起抬高，弱纹理槽位的场景点贡献 0 但分母仍算，
    // 分数反而下降——这就是“调 Contrast 没效果/越调越差”的原因。
    // SBM_MINCONTRAST_LEGACY=1 可切回旧行为做 A/B。
    static const bool legacyMinContrast = [] {
        const char* e = std::getenv("SBM_MINCONTRAST_LEGACY");
        return e != nullptr && std::strcmp(e, "0") != 0;
    }();
    const bool contrastGiven = (params.contrastLow > 0 || params.contrastHigh > 0);
    double autoMinContrast = 0.0;
    if (!legacyMinContrast && params.minContrast <= 0)
    {
        const double noise = estimateNoiseImmerkaer(gray);
        autoMinContrast = std::max(1.0, std::round(2.5 * std::max(noise, 1.0)));
    }

    // 把 ROI mask 放回整幅模板坐标，再逐层缩放，用于过滤每层的边缘点。
    cv::Mat maskFull0 = cv::Mat::zeros(gray.size(), CV_8U);
    roiMask.toMat().copyTo(maskFull0(roi));
    TemplateMask maskFull = TemplateMask::fromMat(maskFull0);
    std::vector<TemplateMask> levelMasks(levels);
    for (int l = 0; l < levels; ++l)
        levelMasks[l] = halconModel
                            ? downsampleMaskCoverage(maskFull, pyr[l].cols, pyr[l].rows)
                            : maskFull.resized(pyr[l].cols, pyr[l].rows);
    const bool maskIsFull = roiMask.full();

    std::vector<ModelLevel> modelLevels(levels);
    double maxRadius = 0;
    // 最细层是否被"弱纹理"过滤（引擎等纹理/噪声主导的模板会触发）。
    // 只有这类模板才需要在高层限制点数；轮廓型模板（车门细带）不受影响。
    bool textureFiltered = false;

    // HALCON auto Contrast 复刻（SBM_AUTO_CONTRAST=halcon）：只在最细层算一次，
    // 阈值按 4× 梯度刻度换算到本实现的对比度单位（与 determine 参数实验一致）。
    static const bool halconAutoContrast = [] {
        const char* e = std::getenv("SBM_AUTO_CONTRAST");
        return e != nullptr && std::strcmp(e, "halcon") == 0;
    }();
    bool haReady = false;
    EdgeParams haParams;

    for (int l = 0; l < levels; ++l)
    {
        cv::Mat levelImg = pyr[l];

        cv::Mat gx, gy, mag;
        gradients(levelImg, gx, gy, mag);

        EdgeParams ep;
        if (contrastGiven)
        {
            ep.high = params.contrastHigh > 0 ? params.contrastHigh : params.contrastLow * 2;
            ep.low = params.contrastLow > 0 ? params.contrastLow : ep.high * 0.5;
        }
        else if (halconAutoContrast)
        {
            if (!haReady)
            {
                const double mcHint = params.minContrast > 0 ? params.minContrast
                                                             : autoMinContrast;
                const HalconAutoContrast ac = acEstimate(
                    gray, (int)std::max(1.0, mcHint), maskFull0);
                if (ac.ok)
                {
                    haParams.low = 4.0 * ac.low;
                    haParams.high = 4.0 * ac.high;
                }
                else
                {
                    haParams = autoContrast(mag, params.minContrast);
                }
                haReady = true;
            }
            ep = haParams;
        }
        else
        {
            ep = autoContrast(mag, params.minContrast);
        }
        if (legacyMinContrast)
            ep.minContrast = params.minContrast > 0 ? params.minContrast : ep.low * 0.25;
        else if (params.minContrast > 0)
            ep.minContrast = params.minContrast;
        else
            ep.minContrast = autoMinContrast > 0 ? autoMinContrast : ep.low * 0.25;
        if (!legacyMinContrast && (contrastGiven || params.minContrast <= 0))
            ep.minContrast = std::min(ep.minContrast, ep.low);

        std::vector<ModelPoint> pts;
        if (halconModel)
        {
            // 非全幅 ROI 时把 alpha/ROI 域传到细化前裁剪（HALCON 的
            // image domain 语义）。全幅 mask 不传，保持原来的快速路径。
            const cv::Mat levelDomain =
                maskIsFull ? cv::Mat() : levelMasks[l].toMat();
            int thinArea = 0;
            extractEdgesHalcon(levelImg, ep, cell, pts, &thinArea, levelDomain);
            if (l == 0 && autoOptimization)
            {
                const int autoStride = thinArea <= 1400 ? 1
                                     : thinArea <= 2100 ? 2
                                     : thinArea <= 2800 ? 3
                                                        : 4;
                if (sbmDebug())
                    std::fprintf(stderr, "[dbg] auto optimization area=%d -> stride=%d\n",
                                 thinArea, autoStride);
                if (autoStride != cell)
                {
                    cell = autoStride;
                    pts.clear();
                    extractEdgesHalcon(levelImg, ep, cell, pts, nullptr,
                                       levelDomain);
                }
            }
        }
        else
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
        // 注意：这是为纹理模板（shapeMatch 通用路径）调的启发式。对 HALCON
        // 建模路径只保留最细层：高层上轮廓是主要结构，过滤会把整层削掉
        // （车门 L1 pts=10778/弱 0.66，过滤后只剩 991，再经 mask 只剩 28；
        // HALCON 有 372）。引擎 L0 是纹理/噪声主导（弱边 0.97），保留过滤可
        // 避免模型点暴涨（1264 -> 417）。
        static const bool noWeakFilter = std::getenv("SBM_NO_WEAK_FILTER") != nullptr;
        if (!noWeakFilter && (!halconModel || l == 0) && params.contrastLow <= 0 &&
            params.contrastHigh <= 0 && pts.size() >= 8000)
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
                    if (l == 0)
                        textureFiltered = true;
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
            if (!maskIsFull &&
                !levelMasks[l].contains((int)std::floor(p.row), (int)std::floor(p.col)))
                continue;
            ModelPoint q;
            q.row = (float)(p.row - model.originRow * scale);
            q.col = (float)(p.col - model.originCol * scale);
            q.dRow = p.dRow;
            q.dCol = p.dCol;
            q.mag = p.mag;
            kept.push_back(q);
        }

        // 高层点数上限：纹理型模板（L0 被弱纹理过滤）的模型点每层约减半
        // （engine 774/341/136），覆盖式 mask 会让高层点数偏多，而粗层打分
        // 点数直接决定基础搜索耗时；均匀抽稀到 HALCON 量级。轮廓型模板
        // （car door 824/401/175/89）保持自然点数，避免破坏搜索。
        static const int coarseCaps[] = {0, 384, 160, 96};
        if (halconModel && textureFiltered && l >= 1 && l <= 3 &&
            (int)kept.size() > coarseCaps[l])
        {
            std::vector<ModelPoint> sub;
            sub.reserve(coarseCaps[l]);
            const double st = (double)kept.size() / coarseCaps[l];
            for (int k = 0; k < coarseCaps[l]; ++k)
                sub.push_back(kept[(size_t)(k * st)]);
            kept.swap(sub);
        }
        if (sbmDebug())
            std::fprintf(stderr, "[dbg] L%d raw=%zu kept=%zu maskArea=%d\n", l, pts.size(),
                         kept.size(), levelMasks[l].area);
        if (!halconModel)
        {
            const std::vector<ModelPoint> rawKept = kept;   // 抽稀前的点（已去模型原点）
            reducePoints(kept, cell);
            // 点数预算：550px 的纹理模板在 auto 档下会留下 17000+ 个点，
            // 而查找期每个角度视图都要复制一份（0–360° 就是几百份 × 上万点 × 32B），
            // makeView 本身就能吃掉 200ms。按层设上限，超了就加大网格重抽。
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
        throw std::runtime_error("shapeMatch: no model points extracted");

    // --- 每层的最大半径 / 行向、列向最大偏移（自动尺度步长用）
    const int nLevels = (int)model.levels.size();
    std::vector<double> lvlRadius(nLevels), lvlRowR(nLevels), lvlColR(nLevels);
    for (int l = 0; l < nLevels; ++l)
    {
        double r2 = 0, rr = 0, cc = 0;
        for (const ModelPoint& p : model.levels[l].points)
        {
            r2 = std::max(r2, (double)p.row * p.row + (double)p.col * p.col);
            rr = std::max(rr, (double)p.row * p.row);
            cc = std::max(cc, (double)p.col * p.col);
        }
        lvlRadius[l] = std::sqrt(r2);
        lvlRowR[l] = std::sqrt(rr);
        lvlColR[l] = std::sqrt(cc);
    }

    // --- 尺度：自动步长 + HALCON 的"1.0 必须落在网格上"范围修正
    double scaleStep0 = 0.0, anisoStep0 = 0.0;
    if (scaleKind == kScaleUniform)
    {
        scaleStep0 = params.scaleStep > 0 ? params.scaleStep : autoScaleStep(lvlRadius[0]);
        alignScaleRangeToOne(scaleLo, scaleHi, scaleStep0);
    }
    else if (scaleKind == kScaleAniso)
    {
        scaleStep0 =
            params.scaleRowStep > 0 ? params.scaleRowStep : autoAnisoStep(lvlRowR[0]);
        anisoStep0 =
            params.scaleColStep > 0 ? params.scaleColStep : autoAnisoStep(lvlColR[0]);
        alignScaleRangeToOne(scaleLo, scaleHi, scaleStep0);
        alignScaleRangeToOne(anisoLo, anisoHi, anisoStep0);
    }
    model.scaleMin = scaleLo;
    model.scaleMax = scaleHi;
    model.scaleStep = scaleStep0;
    model.anisoMin = anisoLo;
    model.anisoMax = anisoHi;
    model.anisoStep = anisoStep0;

    // --- 角度：HALCON 实测会把范围向外扩半个步长（get_shape_model_params）。
    // 自动角度步长按"缩放后"的最大半径取：放大 2 倍时弦长也应保持 2px。
    const double angleRadius =
        maxRadius * std::max(1.0, std::max(scaleHi, model.anisoEnabled ? anisoHi : 0.0));
    const double step = params.angleStep > 0 ? params.angleStep : autoAngleStep(angleRadius);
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

    // --- 逐层离散化：尺度步长随金字塔翻倍；每层各自把范围端点对齐。
    for (int l = 0; l < nLevels; ++l)
    {
        ModelLevel& lv = model.levels[l];
        const double lvlFactor = (double)(1 << l);

        double sBase = 0.0, asBase = 0.0;
        if (scaleKind == kScaleUniform)
            sBase = params.scaleStep > 0 ? params.scaleStep * lvlFactor
                                         : autoScaleStep(lvlRadius[l]);
        else if (scaleKind == kScaleAniso)
        {
            sBase = params.scaleRowStep > 0 ? params.scaleRowStep * lvlFactor
                                             : autoAnisoStep(lvlRowR[l]);
            asBase = params.scaleColStep > 0 ? params.scaleColStep * lvlFactor
                                              : autoAnisoStep(lvlColR[l]);
        }
        discretizeRange(scaleLo, scaleHi, sBase, lv.numScale, lv.scaleStep);
        if (scaleKind == kScaleAniso)
            discretizeRange(anisoLo, anisoHi, asBase, lv.numAniso, lv.anisoStep);
        else
        {
            lv.numAniso = 1;
            lv.anisoStep = 0.0;
        }

        // 角度网格：只记录（查找侧按请求范围重算），与 HALCON 的逐层翻倍一致。
        int nA = 1;
        double angEff = 0.0;
        discretizeRange(0.0, model.angleExtent, step * lvlFactor, nA, angEff);
        lv.numAngle = (model.angleExtent > 1e-12) ? nA : 1;
        lv.angleStep = (model.angleExtent > 1e-12) ? angEff : 0.0;
    }

    return model;
}
} // namespace

ShapeModel CreateShapeModel(const cv::Mat& templ, const CreateParams& params)
{
    return createShapeModelImpl(templ, params, kScaleNone);
}

ShapeModel CreateScaledShapeModel(const cv::Mat& templ, const CreateParams& params)
{
    return createShapeModelImpl(templ, params, kScaleUniform);
}

ShapeModel CreateAnisoShapeModel(const cv::Mat& templ, const CreateParams& params)
{
    return createShapeModelImpl(templ, params, kScaleAniso);
}

AdaptHighNoiseResult AdaptShapeModelHighNoise(const cv::Mat& sampleImage, ShapeModel& model,
                                              const cv::Rect& roiIn,
                                              const std::string& genParam)
{
    if (genParam != "all" && genParam != "lowest_level")
        throw std::invalid_argument("shapeMatch: invalid adapt GenParam " + genParam);
    if (sampleImage.empty())
        throw std::invalid_argument("shapeMatch: empty sample image");
    if (model.levels.empty())
        throw std::invalid_argument("shapeMatch: empty model");

    cv::Mat gray = toGray(sampleImage);
    cv::Rect roi = roiIn;
    if (roi.width <= 0 || roi.height <= 0)
        roi = cv::Rect(0, 0, gray.cols, gray.rows);
    roi &= cv::Rect(0, 0, gray.cols, gray.rows);
    if (roi.width < 8 || roi.height < 8)
        throw std::invalid_argument("shapeMatch: sample ROI too small");

    const cv::Mat sample = gray(roi);
    AdaptHighNoiseResult result;
    result.noiseSigma = estimateNoiseImmerkaer(sample);

    // HALCON：sigma < 2.0 保持 lowest=1。
    if (result.noiseSigma < 2.0 || model.levels.size() < 2)
    {
        result.lowestLevel = 1;
        model.lowestLevel = 1;
        return result;
    }

    // 与 HALCON 一致，最多看 3 层；本项目的模型/搜索金字塔都用 pyrDown。
    const int nLevels = std::min(3, (int)model.levels.size());
    std::vector<cv::Mat> pyr = buildPyramid(sample, nLevels);
    std::vector<double> total(nLevels, 0.0), maxLen(nLevels, 0.0);
    for (int l = 0; l < nLevels; ++l)
        edgeLengthStats(pyr[l], total[l], maxLen[l]);

    if (total[0] <= 1e-9)
    {
        result.lowestLevel = 1;
        model.lowestLevel = 1;
        return result;
    }
    if (nLevels >= 2 && total[1] > 1e-9)
        result.lengthRatio0 = total[1] / total[0];
    if (nLevels >= 3 && total[2] > 1e-9 && total[1] > 1e-9)
        result.lengthRatio1 = total[2] / total[1];

    // 反编译公式（IPMatchShape.c:51687-51695）：
    //   if (r1 <= r0 || r0 >= 0.5) lowest = 1; else lowest = 2;
    //   if (r0 > r1 && r1 < 0.5)   lowest = 3;
    // 其中 r0 = L2/L1，r1 = L3/L2。
    int lowest = 1;
    if (!(result.lengthRatio1 <= result.lengthRatio0 || result.lengthRatio0 >= 0.5))
        lowest = 2;
    if (result.lengthRatio0 > result.lengthRatio1 && result.lengthRatio1 < 0.5)
        lowest = 3;

    lowest = std::max(1, std::min(lowest, (int)model.levels.size()));
    result.lowestLevel = lowest;
    model.lowestLevel = lowest;

    if (sbmDebug())
        std::fprintf(stderr,
                     "[dbg] adapt: sigma=%.4f L1=%.1f L2=%.1f L3=%.1f "
                     "r0=%.4f r1=%.4f lowest=%d\n",
                     result.noiseSigma, total[0], nLevels > 1 ? total[1] : 0.0,
                     nLevels > 2 ? total[2] : 0.0, result.lengthRatio0,
                     result.lengthRatio1, lowest);
    return result;
}

// ---------------------------------------------------------------- 查找

namespace {

struct Pose
{
    double row = 0;    ///< 模型原点在搜索图中的位置
    double col = 0;
    double angle = 0;  ///< 弧度
    double score = 0;
    int j = 0;         ///< 角度网格索引（第 0 层网格）
    double scaleR = 1.0;  ///< 行向尺度
    double scaleC = 1.0;  ///< 列向尺度
    int js = 0;           ///< 当前层行尺度网格索引
    int jc = 0;           ///< 当前层列尺度网格索引
    /// 第一段 HALCON 二次曲面 LSQ 已给出可接受的亚像素更新。
    /// SBM_ICP_FAIL_ONLY=1 时，额外 ICP 只处理没有这个标记的候选。
    bool lsqTrust = false;
    // 分数降序；同分时按位置/角度索引打破平局，保证多线程合并后结果可重复
    bool operator<(const Pose& o) const
    {
        if (score != o.score)
            return score > o.score;
        if (row != o.row)
            return row < o.row;
        if (col != o.col)
            return col < o.col;
        if (j != o.j)
            return j < o.j;
        if (scaleR != o.scaleR)
            return scaleR < o.scaleR;
        return scaleC < o.scaleC;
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

View makeView(const std::vector<ModelPoint>& mp, double ang, double scaleR = 1.0,
              double scaleC = 1.0)
{
    View v;
    v.n = (int)mp.size();
    v.pts.reserve((size_t)v.n + 7);
    const double ca = std::cos(ang), sa = std::sin(ang);
    const bool aniso = std::fabs(scaleR - scaleC) > 1e-9;
    const double invR = (scaleR > 1e-12) ? 1.0 / scaleR : 1.0;
    const double invC = (scaleC > 1e-12) ? 1.0 / scaleC : 1.0;
    for (const ModelPoint& p : mp)
    {
        // HALCON 的变换顺序：先在模型坐标系按 (ScaleRow, ScaleColumn) 缩放，
        // 再旋转。法向按 A^{-T} 变换（A = R·S），即先逐轴除以尺度再旋转。
        const double sr0 = scaleR * p.row, sc0 = scaleC * p.col;
        const float offR = (float)(-sa * sc0 + ca * sr0);
        const float offC = (float)(ca * sc0 + sa * sr0);
        float dR, dC;
        if (aniso)
        {
            const double nr = -sa * (p.dCol * invC) + ca * (p.dRow * invR);
            const double nc = ca * (p.dCol * invC) + sa * (p.dRow * invR);
            const double nn = std::sqrt(nr * nr + nc * nc);
            const double k = (nn > 1e-12) ? 1.0 / nn : 0.0;
            dR = (float)(nr * k);
            dC = (float)(nc * k);
        }
        else
        {
            dR = (float)(-sa * p.dCol + ca * p.dRow);
            dC = (float)(ca * p.dCol + sa * p.dRow);
        }

        // HALCON 的细层视图记录是 16B 的“整数偏移 + 方向”，没有双线性
        // 权重；SBM_VIEW_NO_BILINEAR=floor|round 用整数偏移做 A/B。
        static const int noBilinear = [] {
            const char* e = std::getenv("SBM_VIEW_NO_BILINEAR");
            if (!e)
                return 0;
            return std::strcmp(e, "round") == 0 ? 2 : 1;
        }();
        KPoint kp;
        if (noBilinear == 1)
        {
            kp.iR = (int)std::floor(offR);
            kp.iC = (int)std::floor(offC);
            kp.w00 = 1.f;
            kp.w01 = kp.w10 = kp.w11 = 0.f;
        }
        else if (noBilinear == 2)
        {
            kp.iR = (int)std::lround(offR);
            kp.iC = (int)std::lround(offC);
            kp.w00 = 1.f;
            kp.w01 = kp.w10 = kp.w11 = 0.f;
        }
        else
        {
            const int iR = (int)std::floor(offR);
            const int iC = (int)std::floor(offC);
            const float fR = offR - iR;
            const float fC = offC - iC;
            kp.iR = iR;
            kp.iC = iC;
            kp.w00 = (1.f - fC) * (1.f - fR);
            kp.w01 = fC * (1.f - fR);
            kp.w10 = (1.f - fC) * fR;
            kp.w11 = fC * fR;
        }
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

enum MetricMode
{
    kSigned = 0,
    kGlobal = 1,
    kLocal = 2
};

// ---------------------------------------------------------------- int16 顶层打分
//
// HALCON 的搜索侧梯度是两平面 int32，粗层内核用 vcvtdq2ps 转 float 后打分；
// 模型点记录是 16B（int 偏移 + float dx/dy），顶层**不做双线性**，直接按整数
// 偏移取值。本实现照这个结构做 int16 版本：
//   · 每个像素预存归一化单位梯度 (nx,ny)，Q9 量化后交错成 int16；
//   · 每个模型点只存整数偏移 + Q9 方向 (dR,dC)；
//   · 8 个候选列一次 _mm256_madd_epi16，时间复杂度约为原来 float 双线性的 1/4。
// 顶层只影响候选排序，细化/子像素仍用 float 全精度打分。

struct KPointI16
{
    int iR, iC;      ///< 相对候选位置的整数偏移
    short dR, dC;    ///< 单位方向，Q9（±512）
};

struct ViewI16
{
    std::vector<KPointI16> pts;  ///< 尾部补零到 8 的倍数
    int n = 0;                   ///< 真实点数
};

/// 与 makeView 相同的变换，但偏移取整、方向量化到 Q9。
ViewI16 makeViewI16(const std::vector<ModelPoint>& mp, double ang, double scaleR,
                    double scaleC)
{
    ViewI16 v;
    v.n = (int)mp.size();
    v.pts.reserve((size_t)v.n + 7);
    const double ca = std::cos(ang), sa = std::sin(ang);
    const bool aniso = std::fabs(scaleR - scaleC) > 1e-9;
    const double invR = (scaleR > 1e-12) ? 1.0 / scaleR : 1.0;
    const double invC = (scaleC > 1e-12) ? 1.0 / scaleC : 1.0;
    for (const ModelPoint& p : mp)
    {
        const double sr0 = scaleR * p.row, sc0 = scaleC * p.col;
        const double offR = -sa * sc0 + ca * sr0;
        const double offC = ca * sc0 + sa * sr0;
        double nr, nc;
        if (aniso)
        {
            nr = -sa * (p.dCol * invC) + ca * (p.dRow * invR);
            nc = ca * (p.dCol * invC) + sa * (p.dRow * invR);
            const double nn = std::sqrt(nr * nr + nc * nc);
            if (nn > 1e-12)
            {
                nr /= nn;
                nc /= nn;
            }
        }
        else
        {
            nr = -sa * p.dCol + ca * p.dRow;
            nc = ca * p.dCol + sa * p.dRow;
        }
        KPointI16 kp;
        kp.iR = (int)std::lround(offR);
        kp.iC = (int)std::lround(offC);
        int qr = (int)std::lround(nr * 512.0);
        int qc = (int)std::lround(nc * 512.0);
        kp.dR = (short)std::max(-512, std::min(512, qr));
        kp.dC = (short)std::max(-512, std::min(512, qc));
        v.pts.push_back(kp);
    }
    while (v.pts.size() % 8)
    {
        KPointI16 z;
        z.iR = z.iC = 0;
        z.dR = z.dC = 0;
        v.pts.push_back(z);
    }
    return v;
}

/// 预计算归一化单位梯度：CV_16SC2，像素内 [nx, ny]，Q9。
/// 幅值低于 MinContrast 的像素写成 (0,0)，等价于该模型点贡献 0。
cv::Mat buildNormI16(const cv::Mat& gx, const cv::Mat& gy, float minContrast2)
{
    CV_Assert(gx.size() == gy.size() && gx.type() == CV_32F && gy.type() == CV_32F);
    cv::Mat out(gx.rows, gx.cols, CV_16SC2);
    const int rows = gx.rows, cols = gx.cols;
#pragma omp parallel for schedule(static)
    for (int r = 0; r < rows; ++r)
    {
        const float* px = gx.ptr<float>(r);
        const float* py = gy.ptr<float>(r);
        cv::Vec2s* po = out.ptr<cv::Vec2s>(r);
        for (int c = 0; c < cols; ++c)
        {
            const float m2 = px[c] * px[c] + py[c] * py[c];
            if (m2 <= minContrast2)
            {
                po[c][0] = 0;
                po[c][1] = 0;
                continue;
            }
            const float inv = 512.0f / std::sqrt(m2);
            int nx = (int)std::lround(px[c] * inv);
            int ny = (int)std::lround(py[c] * inv);
            nx = std::max(-512, std::min(512, nx));
            ny = std::max(-512, std::min(512, ny));
            po[c][0] = (short)nx;
            po[c][1] = (short)ny;
        }
    }
    return out;
}

/// 标量 int16 打分（行尾 / 小窗口）。
inline float scoreViewScalarI16(const ViewI16& v, const short* nrm, int stride,
                                int rowP, int colP, int mode)
{
    const int n = v.n;
    if (n <= 0)
        return 0.f;
    int64_t sum = 0;
    for (int i = 0; i < n; ++i)
    {
        const KPointI16& p = v.pts[i];
        const short* q = nrm + 2 * ((rowP + p.iR) * stride + (colP + p.iC));
        // q = [nx, ny]，模型方向是 (row,col) = (dR,dC)，点积要配成
        // dC*nx + dR*ny。
        int dot = (int)p.dC * q[0] + (int)p.dR * q[1];
        if (mode == kLocal)
            dot = std::abs(dot);
        sum += dot;
    }
    float s = (float)((double)sum / (262144.0 * (double)n));  // 512*512*n
    if (mode == kGlobal)
        s = std::fabs(s);
    else if (mode == kSigned)
        s = s < 0.f ? 0.f : s;
    return s > 1.f ? 1.f : s;
}

/// AVX2：同一行 8 个候选列，按 int16 交错梯度做 madd。
/// 早停规则与 scoreRow8 完全一致（每 8 个模型点检查一次）。
inline void scoreRow8I16(const ViewI16& v, const short* nrm, int stride, int rowP, int c0P,
                         int mode, float target, float greediness, float* out8)
{
    const int n = v.n;
    if (n <= 0)
    {
        for (int q = 0; q < 8; ++q)
            out8[q] = -1.f;
        return;
    }
    const int np = (int)v.pts.size();
    static const bool kLinearGreedy = std::getenv("SBM_GREEDY_LINEAR") != nullptr;
    const bool noPrune = (target < 0.f);
    const float gs = std::max(0.f, std::min(greediness, 0.99999988f));
    const float eLine = (1.f - gs * target) / (1.f - gs);
    const float invQ2 = 1.f / 262144.f;
    const float invQ2n = invQ2 / (float)n;
    const __m256 vsign = _mm256_set1_ps(-0.0f);
    __m256i sum = _mm256_setzero_si256();
    __m256 valid = _mm256_castsi256_ps(_mm256_set1_epi32(-1));

    for (int i = 0; i < np; i += 8)
    {
        for (int t = 0; t < 8; ++t)
        {
            const KPointI16& p = v.pts[i + t];
            const short* q = nrm + 2 * ((rowP + p.iR) * stride + (c0P + p.iC));
            const __m256i img = _mm256_loadu_si256((const __m256i*)q);
            // 内存里 norm 是 [nx, ny]；模型系数按 [dC, dR] 交错。
            const uint32_t packed = (uint32_t)(uint16_t)p.dC |
                                    ((uint32_t)(uint16_t)p.dR << 16);
            const __m256i mdl = _mm256_set1_epi32((int)packed);
            __m256i dot = _mm256_madd_epi16(img, mdl);
            if (mode == kLocal)
                dot = _mm256_abs_epi32(dot);
            sum = _mm256_add_epi32(sum, dot);
        }

        if (!noPrune)
        {
            const int k = std::min(i + 8, n);
            float thr;
            if (kLinearGreedy)
                thr = target * (float)n - (float)(n - k) * (2.f - gs);
            else
                thr = std::min((float)k * target,
                               (float)k * eLine + (target - 1.f) * (float)n);
            // 早停阈值是"原始点积和"的量纲（HALCON 的 thr 公式），
            // 不是除以 n 后的平均分；这里只除 Q²。
            __m256 cur = _mm256_mul_ps(_mm256_cvtepi32_ps(sum), _mm256_set1_ps(invQ2));
            if (mode == kGlobal)
            {
                // |Σ| 的合法上界 = |已累加| + 剩余点数；不能直接用 |部分和| 剪枝。
                cur = _mm256_add_ps(_mm256_andnot_ps(vsign, cur),
                                    _mm256_set1_ps((float)(n - k)));
            }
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

    __m256 res = _mm256_mul_ps(_mm256_cvtepi32_ps(sum), _mm256_set1_ps(invQ2n));
    if (mode == kGlobal)
        res = _mm256_andnot_ps(vsign, res);
    else if (mode == kSigned)
        res = _mm256_max_ps(res, _mm256_setzero_ps());
    res = _mm256_min_ps(res, _mm256_set1_ps(1.f));
    res = _mm256_blendv_ps(_mm256_set1_ps(-1.f), res, valid);
    _mm256_storeu_ps(out8, res);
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

/// 小规模稠密线性方程组（n ≤ 5）：Gauss 消元 + 部分主元。
inline bool solveSmall(int n, double A[5][5], const double b[5], double x[5])
{
    double M[5][6];
    for (int i = 0; i < n; ++i)
    {
        for (int j = 0; j < n; ++j)
            M[i][j] = A[i][j];
        M[i][n] = b[i];
    }
    for (int col = 0; col < n; ++col)
    {
        int piv = col;
        for (int r = col + 1; r < n; ++r)
            if (std::fabs(M[r][col]) > std::fabs(M[piv][col]))
                piv = r;
        if (std::fabs(M[piv][col]) < 1e-12)
            return false;
        if (piv != col)
            for (int j = 0; j <= n; ++j)
                std::swap(M[piv][j], M[col][j]);
        const double d = M[col][col];
        for (int j = col; j <= n; ++j)
            M[col][j] /= d;
        for (int r = 0; r < n; ++r)
        {
            if (r == col)
                continue;
            const double f = M[r][col];
            if (f == 0)
                continue;
            for (int j = col; j <= n; ++j)
                M[r][j] -= f * M[col][j];
        }
    }
    for (int i = 0; i < n; ++i)
        x[i] = M[i][n];
    return true;
}

/**
 * 点到线 ICP：对每个模型点找最近的亚像素边缘点，用
 * 「模型点到该边缘切线的距离」做残差，解 (dRow, dCol, dAngle[, dScale[, dScaleC]])
 * 的加权最小二乘并迭代。HALCON 的 IPAbstand_pl + 直线拟合等价做法。
 *
 * scaleParams: 0 = 固定尺度，1 = 各向同性（行/列同增量），2 = 行/列独立。
 */
inline Pose refinePose(const std::vector<ModelPoint>& pts, const EdgeGrid& grid, Pose p,
                       double maxCorrespond, int scaleParams = 0, double sMinR = 1.0,
                       double sMaxR = 1.0, double sMinC = 1.0, double sMaxC = 1.0,
                       int accuracy = 1, int maxDeformation = 0)
{
    const int n = (int)pts.size();
    if (n < 6)
        return p;
    if (scaleParams == 1)
        p.scaleC = p.scaleR;

    const int np = 3 + scaleParams;
    // accuracy 控制"迭代细化"的轮数：least_squares=1、high=2、very_high=3、
    // least_squares_N=N。每轮缩小对应半径，后一轮在前一轮位姿上继续收敛。
    const int rounds = std::max(1, std::min(accuracy, 10));
    bool stop = false;

    // 迭代上限：15 是原来的固定值；收敛通常更早，SBM_ICP_ITERS 可做 A/B。
    static const int icpIterCap = [] {
        const char* e = std::getenv("SBM_ICP_ITERS");
        return e ? std::max(1, std::atoi(e)) : 15;
    }();
    for (int round = 0; round < rounds && !stop; ++round)
    {
        const double corrRadius =
            std::max(std::max(1.0, maxCorrespond - 0.75 * round),
                     maxDeformation > 0 ? 1.0 + 0.5 * maxDeformation : 0.0);
        for (int iter = 0; iter < icpIterCap; ++iter)
        {
        const double ca = std::cos(p.angle), sa = std::sin(p.angle);
        double A[5][5] = {{0}};
        double b[5] = {0};
        int used = 0;

        for (int i = 0; i < n; ++i)
        {
            const ModelPoint& mp = pts[i];
            const double sr0 = p.scaleR * mp.row, sc0 = p.scaleC * mp.col;
            const double pr = p.row + (-sa * sc0 + ca * sr0);
            const double pc = p.col + (ca * sc0 + sa * sr0);
            const int ei = grid.nearest(pr, pc, corrRadius);
            if (ei < 0)
                continue;
            const ImageEdge& e = grid.edge(ei);

            const double res = e.nRow * (e.row - pr) + e.nCol * (e.col - pc);
            // max_deformation：大残差视为"局部形变"，用 Huber 权降权，
            // 不让它把整体位姿拉走。
            double w = 1.0;
            if (maxDeformation > 0)
            {
                const double c = 1.0 + 0.5 * maxDeformation;
                const double ar = std::fabs(res);
                if (ar > c)
                    w = c / ar;
            }
            double J[5];
            J[0] = -e.nRow;  // dRow
            J[1] = -e.nCol;  // dCol
            // dAngle：先缩放后旋转，对 θ 求导
            J[2] = -e.nRow * (-ca * sc0 - sa * sr0) - e.nCol * (-sa * sc0 + ca * sr0);
            if (scaleParams == 1)
            {
                const double dpr = -sa * mp.col + ca * mp.row;
                const double dpc = ca * mp.col + sa * mp.row;
                J[3] = -e.nRow * dpr - e.nCol * dpc;
            }
            else if (scaleParams == 2)
            {
                // 行尺度：d(R·(row,0))/dsR = (-sa·row, ca·row)
                // 列尺度：d(R·(0,col))/dsC = (-sa·col, ca·col)
                J[3] = -e.nRow * (ca * mp.row) - e.nCol * (sa * mp.row);
                J[4] = -e.nRow * (-sa * mp.col) - e.nCol * (ca * mp.col);
            }

            for (int r = 0; r < np; ++r)
            {
                b[r] -= w * J[r] * res;
                for (int c = r; c < np; ++c)
                    A[r][c] += w * J[r] * J[c];
            }
            ++used;
        }
        if (used < 6)
        {
            stop = true;
            break;
        }
        for (int r = 0; r < np; ++r)
            for (int c = 0; c < r; ++c)
                A[r][c] = A[c][r];

        // 位置/角度/尺度的正则：尺度约束更强，避免弱纹理下解出离谱的缩放。
        A[0][0] += 1e-3 * used;
        A[1][1] += 1e-3 * used;
        A[2][2] += 1e-4 * used;
        for (int r = 3; r < np; ++r)
            A[r][r] += 1e-2 * used;

        double x[5] = {0};
        if (!solveSmall(np, A, b, x))
        {
            stop = true;
            break;
        }

        const double posStep = std::sqrt(x[0] * x[0] + x[1] * x[1]);
        const double k = (posStep > 2.0) ? 2.0 / posStep : 1.0;
        p.row += k * x[0];
        p.col += k * x[1];
        p.angle += std::max(-0.05, std::min(0.05, k * x[2]));
        double dScale = 0.0;
        if (scaleParams == 1)
        {
            const double ds = std::max(-0.03, std::min(0.03, x[3]));
            p.scaleR = std::max(sMinR, std::min(sMaxR, p.scaleR + ds));
            p.scaleC = p.scaleR;
            dScale = ds;
        }
        else if (scaleParams == 2)
        {
            const double dsr = std::max(-0.03, std::min(0.03, x[3]));
            const double dsc = std::max(-0.03, std::min(0.03, x[4]));
            p.scaleR = std::max(sMinR, std::min(sMaxR, p.scaleR + dsr));
            p.scaleC = std::max(sMinC, std::min(sMaxC, p.scaleC + dsc));
            dScale = std::max(std::fabs(dsr), std::fabs(dsc));
        }

        if (posStep < 1e-4 && std::fabs(x[2]) < 1e-6 && dScale < 1e-6)
            break;
        }
    }
    return p;
}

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

/// 连续位姿打分（子像素输出用）：按解析缩放/旋转 + 双线性采样，不依赖预生成视图。
inline float scoreContinuous(const std::vector<ModelPoint>& pts, const cv::Mat& gxP,
                             const cv::Mat& gyP, int stride, double row, double col, double ang,
                             double scaleR, double scaleC, int pad, float minContrast2, int mode,
                             int maxDeform = 0)
{
    const int n = (int)pts.size();
    if (n <= 0)
        return 0.f;
    const double ca = std::cos(ang), sa = std::sin(ang);
    const bool aniso = std::fabs(scaleR - scaleC) > 1e-9;
    const double invR = (scaleR > 1e-12) ? 1.0 / scaleR : 1.0;
    const double invC = (scaleC > 1e-12) ? 1.0 / scaleC : 1.0;
    const float* gp = gxP.ptr<float>(0);
    const float* hp = gyP.ptr<float>(0);
    const int rows = gxP.rows, cols = gxP.cols;
    auto sample = [&](double rr, double cc, float& vx, float& vy) {
        rr = std::max(0.0, std::min((double)rows - 2.0, rr));
        cc = std::max(0.0, std::min((double)cols - 2.0, cc));
        const int r0 = (int)std::floor(rr), c0 = (int)std::floor(cc);
        const float fr = (float)(rr - r0), fc = (float)(cc - c0);
        const int idx = r0 * stride + c0;
        vx = (1 - fc) * (1 - fr) * gp[idx] + fc * (1 - fr) * gp[idx + 1] +
             (1 - fc) * fr * gp[idx + stride] + fc * fr * gp[idx + stride + 1];
        vy = (1 - fc) * (1 - fr) * hp[idx] + fc * (1 - fr) * hp[idx + 1] +
             (1 - fc) * fr * hp[idx + stride] + fc * fr * hp[idx + stride + 1];
    };

    float sum = 0.f;
    for (int i = 0; i < n; ++i)
    {
        const ModelPoint& p = pts[i];
        const double sr0 = scaleR * p.row, sc0 = scaleC * p.col;
        const double pr = row + (-sa * sc0 + ca * sr0);
        const double pc = col + (ca * sc0 + sa * sr0);
        const double rr = pr + pad, cc = pc + pad;
        float vx, vy;
        sample(rr, cc, vx, vy);
        const float m2 = vx * vx + vy * vy;
        if (m2 > minContrast2)
        {
            double mdr, mdc;
            if (aniso)
            {
                // n' ∝ R·S^{-1}·n，再归一化
                mdr = -sa * (p.dCol * invC) + ca * (p.dRow * invR);
                mdc = ca * (p.dCol * invC) + sa * (p.dRow * invR);
                const double nn = std::sqrt(mdr * mdr + mdc * mdc);
                if (nn > 1e-12)
                {
                    mdr /= nn;
                    mdc /= nn;
                }
            }
            else
            {
                mdr = -sa * p.dCol + ca * p.dRow;
                mdc = ca * p.dCol + sa * p.dRow;
            }

            float dot = (float)(mdr * vy + mdc * vx) * (1.f / std::sqrt(m2));
            if (mode == kLocal)
                dot = std::fabs(dot);
            if (maxDeform > 0)
            {
                // 沿模型法向允许 ±D 像素的局部形变：取该范围内最好的方向匹配。
                // 这是 HALCON max_deformation 的"更多模型点能找到对应边缘"语义。
                float best = dot;
                for (int t = -maxDeform; t <= maxDeform; ++t)
                {
                    if (t == 0)
                        continue;
                    float sx, sy;
                    sample(rr + t * mdr, cc + t * mdc, sx, sy);
                    const float sm2 = sx * sx + sy * sy;
                    if (sm2 <= minContrast2)
                        continue;
                    float d = (float)(mdr * sy + mdc * sx) * (1.f / std::sqrt(sm2));
                    if (mode == kLocal)
                        d = std::fabs(d);
                    if (d > best)
                        best = d;
                }
                dot = best;
            }
            sum += dot;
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
            __m256 cur = sum;
            if (mode == kGlobal)
                // 同上：全局极性模式下，剩余点最多还能贡献 n-k。
                cur = _mm256_add_ps(_mm256_andnot_ps(vsign, cur),
                                    _mm256_set1_ps((float)(n - k)));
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

/**
 * n 维（n = 3/4/5）二次曲面拟合，样本位于 {-1,0,1}^n 全因子网格上。
 * 维度含义固定为 [dCol, dRow, dAngle, dScaleRow, dScaleCol]（dim 0 最快变化）。
 *
 * 全因子网格上基函数 {1, x_i, x_i²-2/3, x_i·x_j} 两两正交，因此正则方程
 * 可以逐系数直接求和（不需要构造伪逆）：
 *   b_i = Σ x_i f / (2·3^(n-1))
 *   c_i = Σ (x_i²-2/3) f / ((2/3)·3^(n-1))
 *   d_ij = Σ x_i x_j f / (4·3^(n-2))
 * 峰值由 H·Δ = -b 解出，H_ii = 2c_i、H_ij = d_ij。
 * 与 HALCON 的 LU 回代（SubPixelLeastSquares.analysis.md §3.2）等价。
 */
bool fitQuadraticND(const double* s, int dims, double* delta)
{
    const int total = (int)std::pow(3, dims);
    const double n1 = std::pow(3.0, dims - 1);
    const double n2 = (dims >= 2) ? std::pow(3.0, dims - 2) : 1.0;

    double b[5] = {0}, c[5] = {0};
    double dd[5][5] = {{0}};
    int stride[5];
    stride[0] = 1;
    for (int i = 1; i < dims; ++i)
        stride[i] = stride[i - 1] * 3;

    int x[5];
    for (int idx = 0; idx < total; ++idx)
    {
        int t = idx;
        for (int d = 0; d < dims; ++d)
        {
            x[d] = t % 3 - 1;
            t /= 3;
        }
        const double f = s[idx];
        for (int i = 0; i < dims; ++i)
        {
            b[i] += x[i] * f;
            c[i] += (x[i] * x[i] - 2.0 / 3.0) * f;
            for (int j = i + 1; j < dims; ++j)
                dd[i][j] += x[i] * x[j] * f;
        }
    }
    for (int i = 0; i < dims; ++i)
    {
        b[i] /= 2.0 * n1;
        c[i] /= (2.0 / 3.0) * n1;
        for (int j = i + 1; j < dims; ++j)
            dd[i][j] /= 4.0 * n2;
    }

    // A = -H（H 负定时 A 正定），解 A·Δ = b
    double A[5][5] = {{0}};
    for (int i = 0; i < dims; ++i)
    {
        A[i][i] = -2.0 * c[i];
        for (int j = i + 1; j < dims; ++j)
        {
            A[i][j] = -dd[i][j];
            A[j][i] = -dd[i][j];
        }
    }

    // LDL^T 检查正定性
    double L[5][5] = {{0}}, D[5] = {0};
    for (int i = 0; i < dims; ++i)
    {
        double d = A[i][i];
        for (int k = 0; k < i; ++k)
            d -= L[i][k] * L[i][k] * D[k];
        if (d <= 1e-12)
            return false;
        D[i] = d;
        L[i][i] = 1.0;
        for (int j = i + 1; j < dims; ++j)
        {
            double v = A[j][i];
            for (int k = 0; k < i; ++k)
                v -= L[j][k] * L[i][k] * D[k];
            L[j][i] = v / d;
        }
    }

    double rhs[5];
    for (int i = 0; i < dims; ++i)
        rhs[i] = b[i];
    double xout[5] = {0};
    if (!solveSmall(dims, A, rhs, xout))
        return false;
    for (int i = 0; i < dims; ++i)
    {
        if (!std::isfinite(xout[i]) || std::fabs(xout[i]) > 0.501)
            return false;
        delta[i] = xout[i];
    }
    return true;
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

void rectCorners(const ModelRect& m, double row, double col, double ang, double scaleR,
                 double scaleC, PtD out[4])
{
    const double ca = std::cos(ang), sa = std::sin(ang);
    const double rc[4] = {m.rMin, m.rMin, m.rMax, m.rMax};
    const double cc[4] = {m.cMin, m.cMax, m.cMax, m.cMin};
    for (int i = 0; i < 4; ++i)
    {
        const double sr0 = scaleR * rc[i], sc0 = scaleC * cc[i];
        out[i].y = row + (-sa * sc0 + ca * sr0);
        out[i].x = col + (ca * sc0 + sa * sr0);
    }
}

/// 交集面积 / 两个旋转矩形中较小的面积（HALCON MaxOverlap 语义）。
double rectOverlapRatio(const ModelRect& m, const Pose& a, const Pose& b)
{
    PtD ca[4], cb[4];
    rectCorners(m, a.row, a.col, a.angle, a.scaleR, a.scaleC, ca);
    rectCorners(m, b.row, b.col, b.angle, b.scaleR, b.scaleC, cb);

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
    const double minArea = std::min(polyArea(sa), polyArea(sb));
    return minArea > 1e-12 ? area / minArea : 0;
}

} // namespace

namespace {

struct ViewKey
{
    int j;
    int js;
    int jc;
};

struct AxisGrid
{
    int n = 1;
    double start = 1.0;
    double step = 0.0;
    int lo = 0;
    int hi = 0;
    double value(int i) const { return gridValue(start, step, n, i); }
    int indexOf(double v) const { return gridIndex(v, start, step, n); }
};

std::vector<Match> findShapeModelImpl(const cv::Mat& image, const ShapeModel& model,
                                      double angleStart, double angleExtent, double reqScaleMin,
                                      double reqScaleMax, double reqAnisoMin, double reqAnisoMax,
                                      double minScore, int numMatches, double maxOverlap,
                                      const std::string& subPixel, int numLevels,
                                      double greediness, bool anisoRequest, int lowestLevelParam,
                                      bool coarseOnly = false, int maxCoarse = 0,
                                      double angleStepOverride = 0.0,
                                      double scaleRStepOverride = 0.0,
                                      double scaleCStepOverride = 0.0,
                                      int topRowStepOverride = 0)
{
    if (model.levels.empty())
        throw std::invalid_argument("shapeMatch: empty model");
    if (image.empty())
        throw std::invalid_argument("shapeMatch: empty search image");

    const bool useAniso = anisoRequest && model.anisoEnabled;
    if (model.anisoEnabled && !anisoRequest)
        throw std::invalid_argument(
            "shapeMatch: aniso model must be searched with FindAnisoShapeModel");

    // ---------------- 请求范围与模型范围求交（HALCON CIPMatchShape.c:5538 / 6564）
    if (reqScaleMax < reqScaleMin)
        std::swap(reqScaleMin, reqScaleMax);
    const double effScaleLo = std::max(reqScaleMin, model.scaleMin);
    const double effScaleHi = std::min(reqScaleMax, model.scaleMax);
    if (effScaleLo > effScaleHi + 1e-12 || effScaleLo <= 0)
        return {};

    double effAnisoLo = 1.0, effAnisoHi = 1.0;
    if (useAniso)
    {
        if (reqAnisoMax < reqAnisoMin)
            std::swap(reqAnisoMin, reqAnisoMax);
        effAnisoLo = std::max(reqAnisoMin, model.anisoMin);
        effAnisoHi = std::min(reqAnisoMax, model.anisoMax);
        if (effAnisoLo > effAnisoHi + 1e-12 || effAnisoLo <= 0)
            return {};
    }

    cv::Mat gray = toGray(image);
    const double tStart = nowMs();

    int useLevels = (numLevels > 0) ? numLevels : (int)model.levels.size();
    useLevels = std::min(useLevels, (int)model.levels.size());
    useLevels = std::max(useLevels, 1);

    // HALCON 的 lowest pyramid level 是 1-based，model.lowestLevel 默认 1。
    // 这里换算成 0-based；显式 lowestLevel 参数可覆盖模型里估计出的值。
    int lowestLevel = (lowestLevelParam > 0) ? lowestLevelParam : model.lowestLevel;
    int lowest0 = std::max(0, lowestLevel - 1);
    const int top = useLevels - 1;
    if (lowest0 > top)
        lowest0 = top;

    // ---------------- 角度网格（以请求范围为基准，与查询参数一一对应）
    double step0 = model.angleStep > 0 ? model.angleStep : autoAngleStep(model.maxRadius);
    if (angleStepOverride > 0)
        step0 = angleStepOverride;
    if (angleExtent < 0)
        angleExtent = -angleExtent;
    int nAngles = 1;
    if (angleExtent > 1e-12)
        nAngles = std::max(1, (int)std::lround(angleExtent / step0) + 1);
    const double angleStepEff = (nAngles > 1) ? angleExtent / (nAngles - 1) : 0.0;

    // ---------------- 逐层尺度网格
    // 与角度一样，按"请求子区间 + 该层步长"重新离散化，而不是在模型网格上
    // 取最近索引。这样窄范围（尤其是 FindShapeModel 的 [1,1]）在粗层也能
    // 精确落在请求值上，不会因为粗层网格端点恰好不包含 1.0 而选错尺度。
    std::vector<AxisGrid> sg(useLevels), cg(useLevels);
    std::vector<double> lvlMaxRad(useLevels, 0.0);
    for (int l = 0; l < useLevels; ++l)
    {
        const ModelLevel& lv = model.levels[l];
        for (const ModelPoint& p : lv.points)
            lvlMaxRad[l] = std::max(lvlMaxRad[l],
                                    std::sqrt((double)p.row * p.row + (double)p.col * p.col));

        // find 侧的 angle_step/scale_r_step/scale_c_step 覆盖：按模型自身的
        // 逐层倍数缩放（HALCON 每层步长翻倍）。
        double sStep = lv.scaleStep;
        if (scaleRStepOverride > 0)
            sStep = (model.scaleStep > 0)
                        ? scaleRStepOverride * (lv.scaleStep / model.scaleStep)
                        : scaleRStepOverride * (double)(1 << l);
        double aStep = lv.anisoStep;
        if (scaleCStepOverride > 0)
            aStep = (model.anisoStep > 0)
                        ? scaleCStepOverride * (lv.anisoStep / model.anisoStep)
                        : scaleCStepOverride * (double)(1 << l);

        AxisGrid& S = sg[l];
        discretizeRange(effScaleLo, effScaleHi, sStep, S.n, S.step);
        S.start = effScaleLo;
        S.lo = 0;
        S.hi = S.n - 1;

        AxisGrid& C = cg[l];
        if (useAniso)
        {
            discretizeRange(effAnisoLo, effAnisoHi, aStep, C.n, C.step);
            C.start = effAnisoLo;
        }
        else
        {
            C.n = 1;
            C.start = 0.0;
            C.step = 0.0;
        }
        C.lo = 0;
        C.hi = C.n - 1;
    }

    double maxAbsScale =
        std::max(1.0, std::max(std::fabs(effScaleLo), std::fabs(effScaleHi)));
    if (useAniso)
        maxAbsScale =
            std::max(maxAbsScale, std::max(std::fabs(effAnisoLo), std::fabs(effAnisoHi)));

    if (sbmDebug())
        std::fprintf(stderr,
                     "[dbg] useLevels=%d img=%dx%d nAngles=%d stepEff=%.6f levels=%d "
                     "scale=[%.4f,%.4f] aniso=[%.4f,%.4f]%s\n",
                     useLevels, gray.cols, gray.rows, nAngles, angleStepEff,
                     (int)model.levels.size(), effScaleLo, effScaleHi, effAnisoLo, effAnisoHi,
                     useAniso ? " aniso" : "");

    // ---------------- 搜索图金字塔 + 每层梯度（padding 按最大放大尺度扩边）
    std::vector<cv::Mat> pyr = buildPyramid(gray, useLevels);
    const double tPyr = nowMs();

    std::vector<cv::Mat> gxP(useLevels), gyP(useLevels);
    std::vector<int> padP(useLevels), strideP(useLevels), rowsP(useLevels), colsP(useLevels);
    std::vector<int> rLo(useLevels), rHi(useLevels), cLo(useLevels), cHi(useLevels);

    // 同一线程连续查找同一尺寸图像时复用梯度平面，省掉 50–70MB 的
    // VirtualAlloc/首次触页。SBM_NO_CACHE=1 可关闭（多线程各持一份缓存）。
    static thread_local std::vector<cv::Mat> tlsGx, tlsGy;
    const bool useGradCache = std::getenv("SBM_NO_CACHE") == nullptr;
    if (useGradCache)
    {
        tlsGx.resize(useLevels);
        tlsGy.resize(useLevels);
    }

    for (int l = lowest0; l < useLevels; ++l)
    {
        const int pad = (int)std::ceil(lvlMaxRad[l] * maxAbsScale) + 16;
        padP[l] = pad;
        if (useGradCache)
        {
            gxP[l] = tlsGx[l];
            gyP[l] = tlsGy[l];
        }
        const double tb0 = nowMs();
        sobelPadded(pyr[l], pad, gxP[l], gyP[l]);
        if (useGradCache)
        {
            tlsGx[l] = gxP[l];
            tlsGy[l] = gyP[l];
        }
        const double tb1 = nowMs();
        if (sbmDebug())
            std::fprintf(stderr, "[dbg] L%d grad=%.1f\n", l, tb1 - tb0);
        strideP[l] = gxP[l].cols;
        rowsP[l] = pyr[l].rows;
        colsP[l] = pyr[l].cols;
        rLo[l] = 1;
        rHi[l] = rowsP[l] - 2;
        cLo[l] = 1;
        cHi[l] = colsP[l] - 2;
        if (sbmDebug())
            std::fprintf(stderr, "[dbg] L%d rad=%.2f pad=%d size=%dx%d pts=%zu\n", l, lvlMaxRad[l],
                         pad, colsP[l], rowsP[l], model.levels[l].points.size());
    }
    const double tGrad = nowMs();

    // ---------------- 视角缓存：按需生成 (angle, scaleRow, scaleCol)
    std::vector<int> nScaleL(useLevels), nColL(useLevels);
    std::vector<std::vector<View>> views(useLevels);
    std::vector<std::vector<char>> viewBuilt(useLevels);
    for (int l = 0; l < useLevels; ++l)
    {
        nScaleL[l] = std::max(1, sg[l].n);
        nColL[l] = useAniso ? std::max(1, cg[l].n) : 1;
        const size_t count = (size_t)nAngles * nScaleL[l] * nColL[l];
        views[l].resize(count);
        viewBuilt[l].assign(count, 0);
    }

    auto viewIndex = [&](int l, int j, int js, int jc) -> size_t {
        return ((size_t)j * nScaleL[l] + js) * nColL[l] + jc;
    };
    auto scaleAt = [&](int l, int js) { return sg[l].value(js); };
    auto colAt = [&](int l, int js, int jc) {
        return useAniso ? cg[l].value(jc) : scaleAt(l, js);
    };

    auto ensureViews = [&](int l, const std::vector<ViewKey>& keys) {
        std::vector<size_t> need;
        need.reserve(keys.size());
        for (const ViewKey& k : keys)
        {
            if (k.j < 0 || k.j >= nAngles || k.js < 0 || k.js >= nScaleL[l] || k.jc < 0 ||
                k.jc >= nColL[l])
                continue;
            const size_t idx = viewIndex(l, k.j, k.js, k.jc);
            if (viewBuilt[l][idx])
                continue;
            viewBuilt[l][idx] = 1;
            need.push_back(idx);
        }
        if (need.empty())
            return;
#pragma omp parallel for schedule(static)
        for (int k = 0; k < (int)need.size(); ++k)
        {
            const size_t idx = need[k];
            const int jc = (int)(idx % nColL[l]);
            const size_t t = idx / nColL[l];
            const int js = (int)(t % nScaleL[l]);
            const int j = (int)(t / nScaleL[l]);
            views[l][idx] =
                makeView(model.levels[l].points, angleStart + j * angleStepEff, scaleAt(l, js),
                         colAt(l, js, jc));
        }
    };

    const int mode = (model.metric == "ignore_local_polarity")
                         ? kLocal
                         : (model.metric == "ignore_global_polarity" ? kGlobal : kSigned);

    float minContrast2 = (float)(model.minContrastUsed * model.minContrastUsed);
    if (minContrast2 <= 0)
        minContrast2 = 1e-6f;

    // ---------------- 顶层：角度 × 行尺度 × 列尺度 全区域扫描
    const int strideAng = 1 << top;
    const int nCoarse = (nAngles + strideAng - 1) / strideAng;
    // 顶层目标分数：HALCON 的每模型 s = x·pow(0.9+0.1y, NumLevels-1)
    // （Greediness.analysis.md §7）。x/y 的确切语义未完全闭环，这里取
    // x=y=MinScore；比旧的 minScore-0.15 更严格，粗层早停更早。
    // SBM_COARSE_LEGACY=1 可切回旧阈值做 A/B。
    double coarseThresh = std::max(0.30, minScore - 0.15);
    if (std::getenv("SBM_COARSE_LEGACY") == nullptr)
    {
        const double base = 0.9 + 0.1 * minScore;
        const int usedLevels = top - lowest0 + 1;
        coarseThresh = minScore * std::pow(base, (double)std::max(0, usedLevels - 1));
        coarseThresh = std::max(0.30, std::min(minScore, coarseThresh));
    }
    // 顶层行抽样：粗层只扫隔行，下一层 5×5 细化覆盖 ±2 像素
    //（粗层坐标 ×2 ±2），足以找回 1 个粗层像素的偏差。
    // 顶层就是 lowest 层时没有细化层，保持逐行。SBM_TOP_ROWSTEP 可覆盖（1–4）。
    int topRowStep = (top > lowest0) ? 2 : 1;
    if (const char* e = std::getenv("SBM_TOP_ROWSTEP"))
        topRowStep = std::max(1, std::min(4, std::atoi(e)));
    if (topRowStepOverride > 0)
        topRowStep = std::max(1, std::min(8, topRowStepOverride));

    std::vector<Pose> coarse;
    {
        const int rows = rowsP[top], cols = colsP[top];
        cv::Mat1f scoreMap(rows, cols, -1.f);

        cv::Mat normTop;
        const short* normPtr = nullptr;
        int normStride = 0;
        std::vector<ViewI16> viewsTop;
        bool kTopI16 = false;

        // 顶层视角抽稀（只影响粗搜候选的生成；细化层仍用完整网格）。
        // coarseOnly 是平面可变形匹配专用的顶层候选接口：尺度按 2 抽稀，
        // 尺度误差由 part 级 DLT 吸收（车门 20/20 不变、耗时约 −20%）。
        // SBM_COARSE_SCALE_STRIDE / SBM_COARSE_ANGLE_STRIDE 可覆盖。
        int scaleStride = coarseOnly ? 2 : 1;
        if (const char* e = std::getenv("SBM_COARSE_SCALE_STRIDE"))
            scaleStride = std::max(1, std::min(4, std::atoi(e)));
        int angStride2 = 1;
        if (const char* e = std::getenv("SBM_COARSE_ANGLE_STRIDE"))
            angStride2 = std::max(1, std::min(4, std::atoi(e)));
        // 一次性生成顶层所有 (angle, scale, aniso) 组合的视图
        std::vector<ViewKey> keys;
        keys.reserve((size_t)nCoarse * (sg[top].hi - sg[top].lo + 1) *
                     (cg[top].hi - cg[top].lo + 1));
        for (int ai = 0; ai < nCoarse; ++ai)
        {
            const int j = ai * strideAng * angStride2;
            if (j >= nAngles)
                break;
            for (int js = sg[top].lo; js <= sg[top].hi; js += scaleStride)
                for (int jc = cg[top].lo; jc <= cg[top].hi; jc += scaleStride)
                    keys.push_back(ViewKey{j, js, jc});
        }
        // int16 路径要先把顶层梯度归一化成一平面（一次性成本），
        // 小图/窄角度时这笔成本可能超过收益，所以按"顶层像素数 × 视角数"自适应。
        // SBM_TOPI16=0/1 可强制 A/B；默认阈值 2M。
        {
            const char* e = std::getenv("SBM_TOPI16");
            if (e != nullptr && std::strcmp(e, "0") == 0)
                kTopI16 = false;
            else if (e != nullptr && std::strcmp(e, "1") == 0)
                kTopI16 = true;
            else
                kTopI16 = ((double)rows * (double)cols * (double)keys.size() >= 2.0e6);
        }
        if (kTopI16)
        {
            normTop = buildNormI16(gxP[top], gyP[top], minContrast2);
            normPtr = (const short*)normTop.ptr<short>(0);
            normStride = normTop.cols;
            viewsTop.resize(views[top].size());
#pragma omp parallel for schedule(static)
            for (int k = 0; k < (int)keys.size(); ++k)
            {
                const ViewKey& key = keys[k];
                const size_t idx = viewIndex(top, key.j, key.js, key.jc);
                viewsTop[idx] = makeViewI16(model.levels[top].points,
                                            angleStart + key.j * angleStepEff,
                                            scaleAt(top, key.js), colAt(top, key.js, key.jc));
            }
        }
        else
        {
            ensureViews(top, keys);
        }

        for (int ai = 0; ai < nCoarse; ++ai)
        {
            const int j = ai * strideAng * angStride2;
            if (j >= nAngles)
                break;
            for (int js = sg[top].lo; js <= sg[top].hi; js += scaleStride)
            {
                for (int jc = cg[top].lo; jc <= cg[top].hi; jc += scaleStride)
                {
                    const size_t vidx = viewIndex(top, j, js, jc);
                    if (kTopI16)
                    {
                        const ViewI16& view = viewsTop[vidx];
                        if (view.n == 0)
                            continue;
#pragma omp parallel for schedule(static)
                        for (int r = rLo[top]; r <= rHi[top]; r += topRowStep)
                        {
                            float* rowp = scoreMap.ptr<float>(r);
                            const int rowP = r + padP[top];
                            int c0 = cLo[top];
                            for (; c0 + 7 <= cHi[top]; c0 += 8)
                            {
                                float s8[8];
                                scoreRow8I16(view, normPtr, normStride, rowP,
                                             c0 + padP[top], mode, (float)coarseThresh,
                                             (float)greediness, s8);
                                for (int q = 0; q < 8; ++q)
                                    rowp[c0 + q] = s8[q];
                            }
                            for (; c0 <= cHi[top]; ++c0)
                                rowp[c0] = scoreViewScalarI16(view, normPtr, normStride,
                                                              rowP, c0 + padP[top], mode);
                        }
                    }
                    else
                    {
                        const View& view = views[top][vidx];
                        if (view.n == 0)
                            continue;
#pragma omp parallel for schedule(static)
                        for (int r = rLo[top]; r <= rHi[top]; r += topRowStep)
                        {
                            float* rowp = scoreMap.ptr<float>(r);
                            const int rowP = r + padP[top];
                            int c0 = cLo[top];
                            for (; c0 + 7 <= cHi[top]; c0 += 8)
                            {
                                float s8[8];
                                scoreRow8(view, gxP[top].ptr<float>(0),
                                          gyP[top].ptr<float>(0), strideP[top], rowP,
                                          c0 + padP[top], minContrast2, mode,
                                          (float)coarseThresh, (float)greediness, s8);
                                for (int q = 0; q < 8; ++q)
                                    rowp[c0 + q] = s8[q];
                            }
                            for (; c0 <= cHi[top]; ++c0)
                            {
                                const float ss =
                                    scoreViewScalar(view, gxP[top].ptr<float>(0),
                                                    gyP[top].ptr<float>(0), strideP[top],
                                                    rowP, c0 + padP[top], minContrast2, mode);
                                rowp[c0] = finalizeScore(ss, view.n, mode);
                            }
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
                    for (int r = rLo[top]; r <= rHi[top]; r += topRowStep)
                    {
#ifdef _OPENMP
                        std::vector<Pose>& out = tls[omp_get_thread_num()];
#else
                        std::vector<Pose>& out = tls[0];
#endif
                        const float* pm = scoreMap.ptr<float>(r);
                        const float* pu = (r - topRowStep >= rLo[top])
                                              ? scoreMap.ptr<float>(r - topRowStep)
                                              : nullptr;
                        const float* pd = (r + topRowStep <= rHi[top])
                                              ? scoreMap.ptr<float>(r + topRowStep)
                                              : nullptr;
                        for (int c = cLo[top]; c <= cHi[top]; ++c)
                        {
                            const float s = pm[c];
                            if (s < (float)coarseThresh)
                                continue;
                            const float ul = pu ? pu[c - 1] : -1.f;
                            const float um = pu ? pu[c] : -1.f;
                            const float ur = pu ? pu[c + 1] : -1.f;
                            const float dl = pd ? pd[c - 1] : -1.f;
                            const float dm = pd ? pd[c] : -1.f;
                            const float dr = pd ? pd[c + 1] : -1.f;
                            if (s >= pm[c - 1] && s >= pm[c + 1] && s >= ul && s >= um &&
                                s >= ur && s >= dl && s >= dm && s >= dr)
                            {
                                Pose pose;
                                pose.row = (double)r;
                                pose.col = (double)c;
                                pose.angle = angleStart + j * angleStepEff;
                                pose.score = (double)s;
                                pose.j = j;
                                pose.scaleR = scaleAt(top, js);
                                pose.scaleC = colAt(top, js, jc);
                                pose.js = js;
                                pose.jc = jc;
                                out.push_back(pose);
                            }
                        }
                    }
                    for (size_t t = 0; t < tls.size(); ++t)
                        coarse.insert(coarse.end(), tls[t].begin(), tls[t].end());
                }
            }
        }
    }

    const double tTop = nowMs();

    if (sbmDebug())
    {
        std::sort(coarse.begin(), coarse.end());
        std::fprintf(stderr, "[dbg] coarse raw=%zu top:\n", coarse.size());
        for (size_t i = 0; i < std::min<size_t>(coarse.size(), 5); ++i)
            std::fprintf(stderr, "  s=%.4f r=%.2f c=%.2f j=%d sr=%.4f sc=%.4f\n",
                         coarse[i].score, coarse[i].row, coarse[i].col, coarse[i].j,
                         coarse[i].scaleR, coarse[i].scaleC);
    }

    if (coarse.empty())
        return {};

    const int ptsL0 = (int)model.levels[lowest0].points.size();
    const int scaleCombosTop =
        (sg[top].hi - sg[top].lo + 1) * (useAniso ? (cg[top].hi - cg[top].lo + 1) : 1);

    // ---------------- 跨角度/尺度候选 NMS
    std::sort(coarse.begin(), coarse.end());
    {
        const int candBoost = std::max(1, std::min(4, scaleCombosTop));
        const int floorCand = (ptsL0 <= 600) ? 800 : 128;
        const int candCap =
            ((numMatches > 0) ? std::max(floorCand, numMatches * 8) : 4000) * candBoost;
        const double sTol = (sg[top].n > 1) ? 1.5 * sg[top].step : 0.0;
        const double cTol = (useAniso && cg[top].n > 1) ? 1.5 * cg[top].step : 0.0;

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
                            std::abs(p.j - q.j) <= (int)(1.5 * strideAng + 0.5) &&
                            std::fabs(p.scaleR - q.scaleR) <= sTol + 1e-9 &&
                            std::fabs(p.scaleC - q.scaleC) <= cTol + 1e-9)
                        {
                            ok = false;
                            break;
                        }
                    }
                }
            if (ok)
            {
                keep.push_back(p);
                grid[((uint64_t)(uint32_t)gr << 32) | (uint32_t)gc].push_back(
                    (int)keep.size() - 1);
            }
        }
        const int posN = countCells(keep, 5.0);
        const int effCap = std::min(
            candCap, std::max(64, posN * 12) * std::max(1, std::min(3, scaleCombosTop)));
        coarse = pickByPosition(keep, effCap, 4.0);
    }

    if (sbmDebug())
    {
        std::fprintf(stderr, "[dbg] coarse after NMS=%zu top:\n", coarse.size());
        for (size_t i = 0; i < std::min<size_t>(coarse.size(), 5); ++i)
            std::fprintf(stderr, "  s=%.4f r=%.2f c=%.2f j=%d sr=%.4f sc=%.4f\n",
                         coarse[i].score, coarse[i].row, coarse[i].col, coarse[i].j,
                         coarse[i].scaleR, coarse[i].scaleC);
    }
    const double tNms = nowMs();

    // 只返回顶层候选（供平面可变形匹配的 HALCON 式逐层跟踪使用）。
    // 此时 row/col 是顶层图像坐标，angle/scaleR/scaleC 是顶层离散值。
    if (coarseOnly)
    {
        std::vector<Match> out;
        out.reserve(coarse.size());
        for (const Pose& p : coarse)
        {
            Match m;
            m.row = p.row;
            m.col = p.col;
            m.angle = p.angle;
            m.scaleRow = p.scaleR;
            m.scaleCol = p.scaleC;
            m.score = p.score;
            out.push_back(m);
        }
        std::sort(out.begin(), out.end(),
                  [](const Match& a, const Match& b) { return a.score > b.score; });
        if (maxCoarse > 0 && (int)out.size() > maxCoarse)
            out.resize((size_t)maxCoarse);
        if (sbmDebug())
            std::fprintf(stderr, "[dbg] coarse-only returns %zu candidates\n", out.size());
        return out;
    }

    // ---------------- 逐层细化：5×5 位置 + 角度 ±1 档 + 行/列尺度 ±1 档
    // HALCON 的 lowest level 就是细化终点；lowest0 > 0 时不再往更细层走。
    for (int l = top - 1; l >= lowest0; --l)
    {
        const int idxStep = 1 << l;
        const int rows = rowsP[l], cols = colsP[l];
        std::vector<Pose> next(coarse.size());

        {
            std::vector<ViewKey> need;
            need.reserve(coarse.size() * 27);
            for (const Pose& c : coarse)
            {
                const int js0 = sg[l].indexOf(c.scaleR);
                const int jc0 = useAniso ? cg[l].indexOf(c.scaleC) : 0;
                for (int da = -1; da <= 1; ++da)
                {
                    const int j = c.j + da * idxStep;
                    if (j < 0 || j >= nAngles)
                        continue;
                    for (int ds = (sg[l].n > 1 ? -1 : 0); ds <= (sg[l].n > 1 ? 1 : 0); ++ds)
                    {
                        const int js = js0 + ds;
                        if (js < sg[l].lo || js > sg[l].hi)
                            continue;
                        for (int dc = (useAniso && cg[l].n > 1 ? -1 : 0);
                             dc <= (useAniso && cg[l].n > 1 ? 1 : 0); ++dc)
                        {
                            const int jc = useAniso ? jc0 + dc : 0;
                            if (useAniso && (jc < cg[l].lo || jc > cg[l].hi))
                                continue;
                            need.push_back(ViewKey{j, js, jc});
                        }
                    }
                }
            }
            ensureViews(l, need);
        }

#pragma omp parallel for schedule(dynamic, 4)
        for (int ci = 0; ci < (int)coarse.size(); ++ci)
        {
            const Pose& c = coarse[ci];
            Pose best;
            best.score = -1;
            const int rr0 = (int)std::lround(c.row * 2.0);
            const int cc0 = (int)std::lround(c.col * 2.0);
            const int js0 = sg[l].indexOf(c.scaleR);
            const int jc0 = useAniso ? cg[l].indexOf(c.scaleC) : 0;
            for (int da = -1; da <= 1; ++da)
            {
                const int j = c.j + da * idxStep;
                if (j < 0 || j >= nAngles)
                    continue;
                for (int ds = (sg[l].n > 1 ? -1 : 0); ds <= (sg[l].n > 1 ? 1 : 0); ++ds)
                {
                    const int js = js0 + ds;
                    if (js < sg[l].lo || js > sg[l].hi)
                        continue;
                    for (int dc = (useAniso && cg[l].n > 1 ? -1 : 0);
                         dc <= (useAniso && cg[l].n > 1 ? 1 : 0); ++dc)
                    {
                        const int jc = useAniso ? jc0 + dc : 0;
                        if (useAniso && (jc < cg[l].lo || jc > cg[l].hi))
                            continue;
                        const View& v = views[l][viewIndex(l, j, js, jc)];
                        if (v.n == 0)
                            continue;
                        for (int dr = -2; dr <= 2; ++dr)
                        {
                            const int rr = rr0 + dr;
                            if (rr < rLo[l] || rr > rHi[l])
                                continue;
                            float s8[8];
                            // 细化阶段也启用早停，但 greediness 固定为 0：
                            // g>0 的 HALCON 启发式阈值会剪掉"粗层分数低、细层才
                            // 反超"的真候选（实测 0.85 缩放的十字在 L1 就丢了）。
                            // g=0 时阈值退化为保守下界，只剪掉确定到不了 minScore 的。
                            // 全局极性模式下部分和可能变号，fabs 后的前缀
                            // 不再是严格下界，保持完整打分。
                            const float refTarget = (float)minScore;
                            scoreRow8(v, gxP[l].ptr<float>(0), gyP[l].ptr<float>(0), strideP[l],
                                      rr + padP[l], cc0 - 2 + padP[l], minContrast2, mode,
                                      refTarget, 0.f, s8);
                            for (int dcpos = -2; dcpos <= 2; ++dcpos)
                            {
                                const int cc = cc0 + dcpos;
                                if (cc < cLo[l] || cc > cHi[l])
                                    continue;
                                const float s = s8[dcpos + 2];
                                if (s > best.score)
                                {
                                    best.row = rr;
                                    best.col = cc;
                                    best.angle = angleStart + j * angleStepEff;
                                    best.score = s;
                                    best.j = j;
                                    best.js = js;
                                    best.jc = jc;
                                    best.scaleR = scaleAt(l, js);
                                    best.scaleC = colAt(l, js, jc);
                                }
                            }
                        }
                    }
                }
            }
            next[ci] = best;
        }

        std::sort(next.begin(), next.end());
        // 大模板的细化候选预算。固定 16 对 550px 瓶盖是速度关键；但整圈
        // 搜索时同一位置常有多个角度假设（case2 稠密模型在 0°/270° 都有
        // 粗层峰），只留 16 个会把其它角度路径全丢掉——这正是 HALCON
        // auto Optimization=none 时 case2 360° 先出 90° 镜像峰的原因。
        // 因此只对“稠密模型 + 整圈搜索”放宽到 64；0°/窄角度和 550px
        // 瓶盖的实测耗时/精度不变。SBM_REFINE_FLOOR 仍可强制 A/B。
        int floorRefine = (ptsL0 <= 600) ? 600
                          : (angleExtent > 3.141592653589793 ? 64 : 16);
        if (const char* e = std::getenv("SBM_REFINE_FLOOR"))
            floorRefine = std::max(1, std::atoi(e));
        const int scaleCombosL =
            (sg[l].hi - sg[l].lo + 1) * (useAniso ? (cg[l].hi - cg[l].lo + 1) : 1);
        const int refineCap =
            ((numMatches > 0) ? std::max(floorRefine, numMatches * 4) : 3000) *
            std::max(1, std::min(4, scaleCombosL));
        const double angTol = (int)(1.5 * idxStep + 0.5) * angleStepEff + 1e-12;
        const double sTol = (sg[l].n > 1) ? 1.5 * sg[l].step : 0.0;
        const double cTol = (useAniso && cg[l].n > 1) ? 1.5 * cg[l].step : 0.0;
        std::vector<Pose> keep;
        keep.reserve(next.size());
        for (const Pose& p : next)
        {
            if (p.score < 0)
                continue;
            bool ok = true;
            for (const Pose& q : keep)
            {
                if (std::fabs(p.row - q.row) <= 2 && std::fabs(p.col - q.col) <= 2 &&
                    std::fabs(p.angle - q.angle) <= angTol &&
                    std::fabs(p.scaleR - q.scaleR) <= sTol + 1e-9 &&
                    std::fabs(p.scaleC - q.scaleC) <= cTol + 1e-9)
                {
                    ok = false;
                    break;
                }
            }
            if (ok)
                keep.push_back(p);
        }
        const int posN = countCells(keep, 4.0);
        const int effCap = std::min(
            refineCap, std::max(16, posN * 6) * std::max(1, std::min(3, scaleCombosL)));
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

    // ---------------- 最低层（lowest0）+ 亚像素
    const int n0 = (int)model.levels[lowest0].points.size();
    std::vector<Pose> finalPoses(coarse.size());
    for (size_t i = 0; i < finalPoses.size(); ++i)
        finalPoses[i].score = -1;

    const SubPixelSpec subSpec = parseSubPixel(subPixel);
    const bool doSubpixel = subSpec.enabled;

    {
        // 第 0 层：每个候选的 (角度, 行尺度, 列尺度) 及其 ±1 邻居
        std::vector<ViewKey> need;
        need.reserve(coarse.size() * 27);
        for (const Pose& c : coarse)
        {
            const bool hasA = (angleStepEff > 0 && c.j > 0 && c.j < nAngles - 1);
            const bool hasS = (sg[lowest0].n > 1 && c.js > sg[lowest0].lo &&
                               c.js < sg[lowest0].hi);
            const bool hasC = (useAniso && cg[lowest0].n > 1 && c.jc > cg[lowest0].lo &&
                               c.jc < cg[lowest0].hi);
            for (int da = hasA ? -1 : 0; da <= (hasA ? 1 : 0); ++da)
                for (int ds = hasS ? -1 : 0; ds <= (hasS ? 1 : 0); ++ds)
                    for (int dc = hasC ? -1 : 0; dc <= (hasC ? 1 : 0); ++dc)
                        need.push_back(ViewKey{c.j + da, c.js + ds, useAniso ? c.jc + dc : 0});
        }
        ensureViews(lowest0, need);
    }

#pragma omp parallel for schedule(dynamic, 4)
    for (int ci = 0; ci < (int)coarse.size(); ++ci)
    {
        Pose c = coarse[ci];
        const int rr = (int)std::lround(c.row);
        const int cc = (int)std::lround(c.col);
        const View& v0 =
            views[lowest0].at(viewIndex(lowest0, c.j, c.js, useAniso ? c.jc : 0));
        const float sum = scoreViewScalar(v0, gxP[lowest0].ptr<float>(0),
                                          gyP[lowest0].ptr<float>(0), strideP[lowest0],
                                          rr + padP[lowest0], cc + padP[lowest0],
                                          minContrast2, mode);
        c.score = finalizeScore(sum, v0.n, mode);
        if (c.score < minScore)
            continue;

        Pose out = c;
        const bool hasA = (angleStepEff > 0 && c.j > 0 && c.j < nAngles - 1);
        const bool hasS = (sg[lowest0].n > 1 && c.js > sg[lowest0].lo &&
                           c.js < sg[lowest0].hi);
        const bool hasC = (useAniso && cg[lowest0].n > 1 && c.jc > cg[lowest0].lo &&
                           c.jc < cg[lowest0].hi);

        // HALCON 的 IPFitShapeModelLeastSquares 支持 2 元（仅 row/col）：
        // 角度范围为 0、无尺度搜索的模型（如 pcb_focus）也要做位置 LSQ。
        // 原条件要求至少一个角度/尺度邻居，导致这些模型完全跳过亚像素。
        // 默认仍保持旧行为（全量回归 pcb_focus 有 7 个边界退化）；
        // SBM_LSQ_2D=1 启用 HALCON 的 2 元路径做继续对齐。
        static const bool lsq2D = std::getenv("SBM_LSQ_2D") != nullptr;
        if (doSubpixel && n0 >= 6 && (hasA || hasS || hasC || lsq2D))
        {
            const int nA = hasA ? 3 : 1;
            const int nS = hasS ? 3 : 1;
            const int nC = hasC ? 3 : 1;
            // 位置采样间距（像素）。HALCON 的 ±1 采样单位在反编译里未闭环；
            // SBM_LSQ_STEP=2/3 可验证“候选离峰 >0.5px”的边界案例。
            static const int lsqStep = [] {
                const char* e = std::getenv("SBM_LSQ_STEP");
                return std::max(1, std::min(3, e ? std::atoi(e) : 1));
            }();
            const int dims = 2 + (hasA ? 1 : 0) + (hasS ? 1 : 0) + (hasC ? 1 : 0);
            const int total = 9 * nA * nS * nC;
            std::vector<double> samples((size_t)total, (double)c.score);

            // 3×3 位置 × 3 个角度 × 3 个行尺度 × 3 个列尺度
            // 样本索引：dim0=dx 最快，其后 dy / angle / scaleRow / scaleCol
            for (int ia = 0; ia < nA; ++ia)
                for (int isr = 0; isr < nS; ++isr)
                    for (int isc = 0; isc < nC; ++isc)
                    {
                        const int j = c.j + (hasA ? ia - 1 : 0);
                        const int js = c.js + (hasS ? isr - 1 : 0);
                        const int jc = useAniso ? c.jc + (hasC ? isc - 1 : 0) : 0;
                        const View& vv = views[lowest0].at(viewIndex(lowest0, j, js, jc));
                        if (vv.n == 0)
                            continue;
                        for (int iy = 0; iy < 3; ++iy)
                        {
                            const int r2 = rr + (iy - 1) * lsqStep;
                            if (r2 < rLo[lowest0] || r2 > rHi[lowest0])
                                continue;
                            float s8[8];
                            scoreRow8(vv, gxP[lowest0].ptr<float>(0),
                                      gyP[lowest0].ptr<float>(0), strideP[lowest0],
                                      r2 + padP[lowest0], cc - lsqStep + padP[lowest0],
                                      minContrast2, mode, -1.f, 1.f, s8);
                            for (int ix = 0; ix < 3; ++ix)
                            {
                                const int c2 = cc + (ix - 1) * lsqStep;
                                if (c2 < cLo[lowest0] || c2 > cHi[lowest0])
                                    continue;
                                // 压缩维度：只有启用的轴才占一个 3 进制位。
                                // （dims=3 且只有行尺度时，尺度步长是 9 而不是 27）
                                int idx = ix + 3 * iy;
                                int stride = 9;
                                if (hasA)
                                {
                                    idx += stride * ia;
                                    stride *= 3;
                                }
                                if (hasS)
                                {
                                    idx += stride * isr;
                                    stride *= 3;
                                }
                                if (hasC)
                                    idx += stride * isc;
                                samples[(size_t)idx] = (double)s8[ix * lsqStep];
                            }
                        }
                    }

            double delta[5] = {0};
            bool ok = fitQuadraticND(samples.data(), dims, delta);
            if (std::getenv("SBM_LSQ_TRACE") && c.score > 0.85)
                std::fprintf(stderr, "[lsq] r=%.1f c=%.1f a=%.2f s=%.4f ok=%d d=%.3f,%.3f,%.3f\n",
                             c.row, c.col, c.angle, c.score, (int)ok, delta[0], delta[1],
                             hasA ? delta[2] : 0.0);
            if (!ok)
            {
                // 逐轴抛物线兜底（与 HALCON 的 |Δ|>0.501 / 奇异矩阵路径一致）
                const int center = (total - 1) / 2;
                int stride = 9;
                delta[0] = parabPeak(samples[center - 1], samples[center], samples[center + 1]);
                delta[1] =
                    parabPeak(samples[center - 3], samples[center], samples[center + 3]);
                if (hasA)
                {
                    delta[2] = parabPeak(samples[center - stride], samples[center],
                                         samples[center + stride]);
                    stride *= 3;
                }
                if (hasS)
                {
                    delta[2 + (hasA ? 1 : 0)] = parabPeak(samples[center - stride],
                                                         samples[center],
                                                         samples[center + stride]);
                    stride *= 3;
                }
                if (hasC)
                {
                    delta[2 + (hasA ? 1 : 0) + (hasS ? 1 : 0)] =
                        parabPeak(samples[center - stride], samples[center],
                                  samples[center + stride]);
                }
            }

            int di = 0;
            const double dx = delta[di++];
            const double dy = delta[di++];
            const double da = hasA ? delta[di++] : 0.0;
            const double dsr = hasS ? delta[di++] : 0.0;
            const double dsc = hasC ? delta[di++] : 0.0;
            const bool lsqMoved =
                std::fabs(dx) + std::fabs(dy) + std::fabs(da) + std::fabs(dsr) + std::fabs(dsc) >
                1e-9;

            const double nr = c.row + dy * lsqStep;
            const double nc = c.col + dx * lsqStep;
            const double na = c.angle + da * angleStepEff;
            double nsr =
                c.scaleR + dsr * (sg[lowest0].n > 1 ? sg[lowest0].step : 0.0);
            double nsc = useAniso
                             ? c.scaleC + dsc * (cg[lowest0].n > 1 ? cg[lowest0].step : 0.0)
                             : nsr;
            nsr = std::max(effScaleLo, std::min(effScaleHi, nsr));
            if (useAniso)
                nsc = std::max(effAnisoLo, std::min(effAnisoHi, nsc));
            else
                nsc = nsr;

            if (nr >= rLo[lowest0] && nr <= rHi[lowest0] && nc >= cLo[lowest0] &&
                nc <= cHi[lowest0])
            {
                const float sCont =
                    scoreContinuous(model.levels[lowest0].points, gxP[lowest0],
                                    gyP[lowest0], strideP[lowest0], nr, nc, na, nsr, nsc,
                                    padP[lowest0], minContrast2, mode,
                                    subSpec.maxDeformation);
                if (sCont >= c.score)
                {
                    out.row = nr;
                    out.col = nc;
                    out.angle = na;
                    out.scaleR = nsr;
                    out.scaleC = nsc;
                    out.score = sCont;
                    out.lsqTrust = (ok || lsqMoved);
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
            std::fprintf(stderr, "  s=%.4f r=%.2f c=%.2f a=%.3f sr=%.4f sc=%.4f\n",
                         finalPoses[i].score, finalPoses[i].row, finalPoses[i].col,
                         finalPoses[i].angle, finalPoses[i].scaleR, finalPoses[i].scaleC);
    }
    if (finalPoses.empty())
        return {};

    // ---------------- 亚像素收尾：最终位姿上的二次曲面 LSQ
    // 第一段 LSQ 在候选层完成；这里对最终候选再采样一次 3×3×3 分数，
    // 补偿“候选层离散化 + 视图角度网格”带来的残余偏差。与 HALCON 的
    // IPFitShapeModelLeastSquares 同一数学模型（fitQuadratic）。SBM_LSQ_FINAL=1 启用。
    static const bool lsqFinal = std::getenv("SBM_LSQ_FINAL") != nullptr;
    if (doSubpixel && subSpec.leastSquares && lsqFinal && !finalPoses.empty())
    {
        std::sort(finalPoses.begin(), finalPoses.end());
        const int K = std::min((int)finalPoses.size(),
                               numMatches > 0 ? numMatches : (int)finalPoses.size());
        const bool hasAng = (angleStepEff > 1e-12);
        const std::vector<ModelPoint>& ptsFinal = model.levels[lowest0].points;
#pragma omp parallel for schedule(dynamic, 4)
        for (int k = 0; k < K; ++k)
        {
            Pose& p = finalPoses[k];
            double s[27];
            for (int t = -1; t <= 1; ++t)
                for (int dy = -1; dy <= 1; ++dy)
                    for (int dx = -1; dx <= 1; ++dx)
                        s[(t + 1) * 9 + (dy + 1) * 3 + (dx + 1)] =
                            scoreContinuous(ptsFinal, gxP[lowest0], gyP[lowest0],
                                            strideP[lowest0], p.row + dy, p.col + dx,
                                            p.angle + t * angleStepEff, p.scaleR, p.scaleC,
                                            padP[lowest0], minContrast2, mode,
                                            subSpec.maxDeformation);
            double dx = 0, dy = 0, dt = 0;
            fitQuadratic(s, hasAng, dx, dy, dt);
            const double nr = p.row + dy;
            const double nc = p.col + dx;
            const double na = p.angle + dt * angleStepEff;
            if (nr >= rLo[lowest0] && nr <= rHi[lowest0] && nc >= cLo[lowest0] &&
                nc <= cHi[lowest0])
            {
                p.row = nr;
                p.col = nc;
                if (hasAng)
                    p.angle = std::max(angleStart, std::min(angleStart + angleExtent, na));
            }
        }
    }

    // ---------------- 亚像素第二级：Top-K 的局部点到线 ICP（可同时解尺度）
    const double levelFactor = (double)(1 << lowest0);
    const int halfIcp = (int)std::ceil(lvlMaxRad[lowest0] * maxAbsScale) + 12;
    // 大模板默认仍跳过局部 ICP：test_angle 的 550px 瓶盖若强制 ICP，
    // find 从 16–22ms 涨到 23–30ms（ROI 面积 >150k）。SBM_ICP_BIG=1 可开，
    // 用于 477×354 这类需要把位姿从整像素拉出来的场景。
    const double roiAreaIcp = (2.0 * halfIcp + 1.0) * (2.0 * halfIcp + 1.0);
    static const bool allowBigIcp = std::getenv("SBM_ICP_BIG") != nullptr;
    // HALCON 的 find_shape_model 只有上一段“评分采样 + 二次曲面”LSQ，没有这里
    // 额外的图像边缘 ICP。ICP 是早期的精度补丁，耗时随 L0 点数线性增长
    // （wafer 200² 模板 43ms、bigModel1 22ms），也是和 HALCON 相比最大的
    // 耗时差。SBM_DISABLE_ICP=1 关闭做 A/B；全量回归验证无退化后默认关闭。
    static const bool disableIcp = std::getenv("SBM_DISABLE_ICP") != nullptr;
    if (!disableIcp && doSubpixel && subSpec.leastSquares &&
        (roiAreaIcp <= 150000.0 || allowBigIcp))
    {
        std::sort(finalPoses.begin(), finalPoses.end());
        // 粗层梯度幅值随 pyrDown 约减半，阈值同步缩放。
        const double eLow = model.contrastLowUsed * 0.5 / levelFactor;
        const double eHigh = model.contrastHighUsed * 0.5 / levelFactor;
        const double eMin = std::max(eLow, model.minContrastUsed * 0.5 / levelFactor);
        const int half = halfIcp;
        const int scaleParams = (useAniso && cg[lowest0].n > 1)
                                    ? 2
                                    : ((sg[lowest0].n > 1) ? 1 : 0);

        const double roiArea = (2.0 * half + 1.0) * (2.0 * half + 1.0);
        const int kCapByN = std::max(8, numMatches * 2);
        const int kCapByArea = std::max(2, (int)(3.0e6 / std::max(1.0, roiArea)));
        int K = std::min(std::min((int)finalPoses.size(), kCapByN), kCapByArea);
        // A/B：额外 ICP 只细化分数最高的前 K 个候选（Top-K 之外的候选
        // 仍保留第一段 HALCON LSQ 的结果）。SBM_ICP_K>0 可强制更小的 K。
        if (const char* e = std::getenv("SBM_ICP_K"))
        {
            const int v = std::atoi(e);
            if (v > 0)
                K = std::min(K, v);
        }
        if (sbmDebug())
        {
            int nTrust = 0;
            for (const Pose& q : finalPoses)
                nTrust += q.lsqTrust ? 1 : 0;
            std::fprintf(stderr, "[dbg] icp K=%d roiArea=%.0f ptsL0=%zu trust=%d/%zu\n", K,
                         roiArea, model.levels[lowest0].points.size(), nTrust,
                         finalPoses.size());
        }

        // 额外 ICP 的点数预算。HALCON 没有这一级；这里对轮廓点做等间隔
        // 抽样，最小二乘的解基本不变，但密集模型（wafer 200² 有 4619 点）
        // 的耗时从 40ms 级降到几毫秒。SBM_ICP_POINT_CAP=0 关闭抽样。
        static const size_t icpPointCap = [] {
            const char* e = std::getenv("SBM_ICP_POINT_CAP");
            return e ? (size_t)std::max(0L, std::atol(e)) : (size_t)0;
        }();
        const std::vector<ModelPoint>& allIcpPts = model.levels[lowest0].points;
        std::vector<ModelPoint> icpPts;
        const std::vector<ModelPoint>* icpPtsPtr = &allIcpPts;
        if (icpPointCap > 0 && allIcpPts.size() > icpPointCap)
        {
            const size_t step = (allIcpPts.size() + icpPointCap - 1) / icpPointCap;
            icpPts.reserve((allIcpPts.size() + step - 1) / step);
            for (size_t i = 0; i < allIcpPts.size(); i += step)
                icpPts.push_back(allIcpPts[i]);
            icpPtsPtr = &icpPts;
        }
        const std::vector<ModelPoint>& icpPtsUse = *icpPtsPtr;

        // 只在第一段 HALCON LSQ 没有给出有效更新时，才用图像边缘 ICP 兜底。
        // 这样既保留 ICP 对“LSQ 失败”案例的精度，又避免对已经收敛的候选
        // 重复做昂贵的 ROI 边缘提取。SBM_ICP_FAIL_ONLY=1 启用该策略。
        static const bool icpFailOnly = std::getenv("SBM_ICP_FAIL_ONLY") != nullptr;
        std::vector<char> firstAtPos(K, 0);
        {
            std::unordered_map<uint64_t, char> seen;
            for (int k = 0; k < K; ++k)
            {
                const Pose& p = finalPoses[k];
                if (icpFailOnly && p.lsqTrust)
                    continue;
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
            if (icpFailOnly && finalPoses[k].lsqTrust)
                continue;
            Pose& p = finalPoses[k];
            // 默认用最大半径的正方形 ROI；SBM_ICP_TIGHT_ROI=1 改成按当前
            // 位姿角度算出的模型点包围盒（margin 仍为 12px）。细长模型
            // （bigModel1 251×156、wafer 200×200）面积约减半，位姿不变。
            int halfR = half, halfC = half;
            static const bool tightRoi = std::getenv("SBM_ICP_TIGHT_ROI") != nullptr;
            if (tightRoi)
            {
                const double ca = std::cos(p.angle), sa = std::sin(p.angle);
                double maxR = 0, maxC = 0;
                for (const ModelPoint& mp : icpPtsUse)
                {
                    const double sr0 = p.scaleR * mp.row, sc0 = p.scaleC * mp.col;
                    const double rp = -sa * sc0 + ca * sr0;
                    const double cp = ca * sc0 + sa * sr0;
                    maxR = std::max(maxR, std::fabs(rp));
                    maxC = std::max(maxC, std::fabs(cp));
                }
                halfR = (int)std::ceil(maxR) + 12;
                halfC = (int)std::ceil(maxC) + 12;
            }
            cv::Rect roi((int)std::lround(p.col) - halfC, (int)std::lround(p.row) - halfR,
                         2 * halfC + 1, 2 * halfR + 1);
            static thread_local std::vector<ImageEdge> tEdges;
            std::vector<ImageEdge>& edges = tEdges;
            cv::Rect roiUsed;
            extractImageEdgesROI(pyr[lowest0], roi, eLow, eHigh, eMin, edges, roiUsed);
            if (edges.size() < 8)
                continue;

            EdgeGrid grid(edges, roiUsed);
            Pose q = refinePose(icpPtsUse, grid, p, 3.0, scaleParams,
                                effScaleLo, effScaleHi,
                                useAniso ? effAnisoLo : effScaleLo,
                                useAniso ? effAnisoHi : effScaleHi, subSpec.accuracy,
                                subSpec.maxDeformation);
            if (angleStepEff <= 1e-12)
                q.angle = angleStart;
            else
                q.angle = std::max(angleStart, std::min(angleStart + angleExtent, q.angle));

            const float s = scoreContinuous(
                icpPtsUse, gxP[lowest0], gyP[lowest0],
                strideP[lowest0], q.row, q.col, q.angle, q.scaleR, q.scaleC,
                padP[lowest0], minContrast2, mode, subSpec.maxDeformation);
            if (s >= p.score - 0.003f)
            {
                q.score = s;
                p = q;
            }
        }
    }
    const double tSub = nowMs();

    // 最终位姿目前是最低层坐标，转回原图（level 0）坐标。
    if (lowest0 > 0)
    {
        for (Pose& p : finalPoses)
        {
            p.row *= levelFactor;
            p.col *= levelFactor;
        }
    }

    // ---------------- 结果 NMS（旋转矩形重叠比）+ NumMatches
    std::sort(finalPoses.begin(), finalPoses.end());
    if (const char* dumpPath = std::getenv("SBM_DUMP"))
    {
        if (FILE* f = std::fopen(dumpPath, "w"))
        {
            for (const Pose& p : finalPoses)
                std::fprintf(f, "%.4f %.4f %.4f %.6f %.6f %.6f\n", p.row, p.col,
                             p.angle * (180.0 / kPi), p.score, p.scaleR, p.scaleC);
            std::fclose(f);
        }
    }
    const ModelRect mrect = modelRect(model);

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
                if (rectOverlapRatio(mrect, p, q) > maxOverlap)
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
        m.scaleRow = p.scaleR;
        m.scaleCol = p.scaleC;
        m.scale = p.scaleR;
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

} // namespace

std::vector<Match> FindShapeModel(const cv::Mat& image, const ShapeModel& model,
                                  double angleStart, double angleExtent, double minScore,
                                  int numMatches, double maxOverlap, const std::string& subPixel,
                                  int numLevels, double greediness, int lowestLevel)
{
    return findShapeModelImpl(image, model, angleStart, angleExtent, 1.0, 1.0, 0.0, 0.0,
                              minScore, numMatches, maxOverlap, subPixel, numLevels, greediness,
                              /*anisoRequest=*/false, lowestLevel);
}

std::vector<Match> FindScaledShapeModel(const cv::Mat& image, const ShapeModel& model,
                                        double angleStart, double angleExtent, double scaleMin,
                                        double scaleMax, double minScore, int numMatches,
                                        double maxOverlap, const std::string& subPixel,
                                        int numLevels, double greediness, int lowestLevel)
{
    return findShapeModelImpl(image, model, angleStart, angleExtent, scaleMin, scaleMax, 0.0,
                              0.0, minScore, numMatches, maxOverlap, subPixel, numLevels,
                              greediness, /*anisoRequest=*/false, lowestLevel);
}

std::vector<Match> FindAnisoShapeModel(const cv::Mat& image, const ShapeModel& model,
                                       double angleStart, double angleExtent, double scaleRowMin,
                                       double scaleRowMax, double scaleColMin, double scaleColMax,
                                       double minScore, int numMatches, double maxOverlap,
                                       const std::string& subPixel, int numLevels,
                                       double greediness, int lowestLevel)
{
    return findShapeModelImpl(image, model, angleStart, angleExtent, scaleRowMin, scaleRowMax,
                              scaleColMin, scaleColMax, minScore, numMatches, maxOverlap,
                              subPixel, numLevels, greediness, /*anisoRequest=*/true,
                              lowestLevel);
}

std::vector<Match> FindAnisoShapeModelCoarse(const cv::Mat& image, const ShapeModel& model,
                                             double angleStart, double angleExtent,
                                             double scaleRowMin, double scaleRowMax,
                                             double scaleColMin, double scaleColMax,
                                             double minScore, double greediness, int numLevels,
                                             int maxCandidates, double angleStepOverride,
                                             double scaleRStepOverride,
                                             double scaleCStepOverride, int topRowStep)
{
    return findShapeModelImpl(image, model, angleStart, angleExtent, scaleRowMin, scaleRowMax,
                              scaleColMin, scaleColMax, minScore, 0, 1.0, "none", numLevels,
                              greediness, /*anisoRequest=*/true, /*lowestLevel=*/0,
                              /*coarseOnly=*/true, maxCandidates, angleStepOverride,
                              scaleRStepOverride, scaleCStepOverride, topRowStep);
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
const char kMagicV1[8] = {'H', 'S', 'M', 'O', 'D', 'E', 'L', '1'};
const char kMagicV2[8] = {'H', 'S', 'M', 'O', 'D', 'E', 'L', '2'};
const char kMagicV3[8] = {'H', 'S', 'M', 'O', 'D', 'E', 'L', '3'};
const char kMagicV4[8] = {'H', 'S', 'M', 'O', 'D', 'E', 'L', '4'};
template <typename T>
void wr(std::ofstream& f, const T& v) { f.write((const char*)&v, sizeof(T)); }
template <typename T>
void rd(std::ifstream& f, T& v) { f.read((char*)&v, sizeof(T)); }
} // namespace

void ShapeModel::save(const std::string& path) const
{
    std::ofstream f(path.c_str(), std::ios::binary);
    if (!f)
        throw std::runtime_error("shapeMatch: cannot write " + path);
    f.write(kMagicV4, 8);
    auto wd = [&](double v) { wr(f, v); };
    wd(originRow); wd(originCol);
    wd(angleStart); wd(angleExtent); wd(angleStep);
    wd(contrastLowUsed); wd(contrastHighUsed); wd(minContrastUsed);
    wd(minRadius); wd(maxRadius);
    wd(scaleMin); wd(scaleMax); wd(scaleStep);
    wd(anisoMin); wd(anisoMax); wd(anisoStep);
    wr(f, (int)(anisoEnabled ? 1 : 0));
    wr(f, (int)templateWidth); wr(f, (int)templateHeight);
    mask.write(f);
    wr(f, (int)lowestLevel);
    wr(f, (int)levels.size());
    int ml = (int)metric.size(); wr(f, ml); f.write(metric.data(), ml);
    int ol = (int)optimization.size(); wr(f, ol); f.write(optimization.data(), ol);
    for (const ModelLevel& lv : levels)
    {
        wr(f, (int)lv.level);
        wr(f, (int)lv.points.size());
        wr(f, lv.numScale); wr(f, lv.scaleStep);
        wr(f, lv.numAniso); wr(f, lv.anisoStep);
        wr(f, lv.numAngle); wr(f, lv.angleStep);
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
        throw std::runtime_error("shapeMatch: cannot read " + path);
    char magic[8];
    f.read(magic, 8);
    const bool v4 = std::memcmp(magic, kMagicV4, 8) == 0;
    const bool v3 = v4 || std::memcmp(magic, kMagicV3, 8) == 0;
    const bool v2 = v3 || std::memcmp(magic, kMagicV2, 8) == 0;
    if (!v2 && std::memcmp(magic, kMagicV1, 8) != 0)
        throw std::runtime_error("shapeMatch: bad model file " + path);
    ShapeModel m;
    auto rdv = [&](double& v) { rd(f, v); };
    rdv(m.originRow); rdv(m.originCol);
    rdv(m.angleStart); rdv(m.angleExtent); rdv(m.angleStep);
    rdv(m.contrastLowUsed); rdv(m.contrastHighUsed); rdv(m.minContrastUsed);
    rdv(m.minRadius); rdv(m.maxRadius);
    if (v2)
    {
        rdv(m.scaleMin); rdv(m.scaleMax); rdv(m.scaleStep);
        rdv(m.anisoMin); rdv(m.anisoMax); rdv(m.anisoStep);
        int ae = 0;
        rd(f, ae);
        m.anisoEnabled = ae != 0;
    }
    int w = 0, h = 0, nl = 0;
    rd(f, w); rd(f, h);
    m.templateWidth = w; m.templateHeight = h;
    if (v3)
        m.mask = TemplateMask::read(f);
    if (v4)
    {
        int ll = 1;
        rd(f, ll);
        m.lowestLevel = std::max(1, ll);
    }
    rd(f, nl);
    int ml = 0; rd(f, ml); m.metric.resize(ml); f.read(&m.metric[0], ml);
    int ol = 0; rd(f, ol); m.optimization.resize(ol); f.read(&m.optimization[0], ol);
    m.levels.resize(nl);
    for (int i = 0; i < nl; ++i)
    {
        int lv = 0, n = 0;
        rd(f, lv); rd(f, n);
        m.levels[i].level = lv;
        if (v2)
        {
            rd(f, m.levels[i].numScale); rd(f, m.levels[i].scaleStep);
            rd(f, m.levels[i].numAniso); rd(f, m.levels[i].anisoStep);
            rd(f, m.levels[i].numAngle); rd(f, m.levels[i].angleStep);
        }
        else
        {
            m.levels[i].numScale = 1;
            m.levels[i].numAniso = 1;
            m.levels[i].numAngle = 1;
        }
        m.levels[i].points.resize(n);
        for (int j = 0; j < n; ++j)
        {
            ModelPoint& p = m.levels[i].points[j];
            rd(f, p.row); rd(f, p.col); rd(f, p.dRow); rd(f, p.dCol); rd(f, p.mag);
        }
    }
    return m;
}

} // namespace shapeMatch
} // namespace match
