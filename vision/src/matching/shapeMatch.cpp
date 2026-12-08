// HALCON 20.11 create_shape_model / find_shape_model 的复现实现。
//
// 反编译来源：reference/halcon_shape_model_decompiled.c
// （对应报告 reference/halcon_shape_model_逆向报告.md）
//
// 本版按 2026-10 的进一步反编译结论重写了搜索内核，目标是与 HALCON
// 的速度/精度对齐：
//
//   建模侧（2026-11 起 HALCON 语义，无行为开关）
//     · 原始图 Sobel（整数 >>2，即 HALCON 的 1/4 归一化），不做预平滑；
//       auto Contrast 的 IPGauss 只用于阈值估计；
//     · 4 方向量化 NMS（|gx| / |gy| / |gx±gy|·√½，>= 保留）→ IPThinning
//       （regionMorphology 复刻）→ high→low 滞后；findContours 后按
//       optimization 的 stride 等间隔抽样；点沿梯度做 IPGradientSubpixel
//       （原始 Sobel 法向），坐标取像素中心 +0.5；
//     · Optimization='auto' 按细化面积选 stride；无弱纹理过滤；按像素去重；
//     · auto 角度步长 step·R_max = 2；金字塔层数按反编译公式；
//     · 模型角度范围按半步向外扩（HALCON get_shape_model_params 实测行为）。
//
//   查找侧
//     · 每个角度预生成"旋转视图"：整数偏移（行 round、列 floor，
//       对应 HALCON ScoreCore 的 cvtss2si(x-0.5)）+ 方向，无插值权重；
//     · 顶层与细化共用 float32 AVX2 内核：8 个候选列一次打分，每个模型点
//       只读 1 个像素对（整数偏移）；每 8 个模型点检查一次贪心阈值，
//       全部 lane 低于阈值即整组停止；
//     · 每层逐行全扫，下一层 5×5 细化覆盖 1 个粗层像素的偏差；
//     · LSQ 只更新位姿，分数保留该层离散分数（HALCON 记录 +56 不随 LSQ 改变）；
//     · 搜索图每层按"模型最大半径 + 16"扩边，候选覆盖整幅图；模板贴满
//       整图时也能匹配（case1 的整图自匹配）；
//     · 搜索侧梯度走 sobelPadded：只在原图上做 Sobel，不再用
//       copyMakeBorder 复制整幅图；内部直接写进 padded 平面（L0 用 NT
//       store），最后把边缘梯度复制到 padding。梯度平面按线程缓存复用；
//     · Sobel 一次遍历同时算 gx/gy：AVX2 每轮 16 像素（int16 加减后批量转
//       float），第 0 层用非临时存储跳过写分配；OpenMP 按行并行，且已在
//       并行区内时自动退化为串行；
//     · 每层细化：位置 5×5（粗层坐标 ×2 ±2）+ 角度 ±1 个该层步长；
//       5 个相邻列合并成一次 8 lane 打分；3×3 子像素网格同理；
//     · 亚像素：对最终候选取 3×3 位置 × 3 个角度 = 27 个分数，二次曲面
//       LSQ（10 参数）解 (Δrow, Δcol, Δangle)；越界/非极大时退回逐轴
//       抛物线 —— 与 HALCON 的 ±1 网格 + 抛物线兜底一致；无第二级 ICP；
//     · 结果 NMS 用旋转矩形交集面积 / min(面积)（HALCON MaxOverlap 语义），
//       不再用 AABB 近似。
//
// scaled / aniso（各向同性 / 行、列独立缩放）：
//   · 变换顺序与 HALCON 文档一致：先按 (ScaleRow, ScaleColumn) 缩放，再旋转；
//   · 自动步长照反编译公式：2/R、√2/R_row、√2/R_col，逐层翻倍；
//   · 查找时按 (角度, 行尺度, 列尺度) 三维网格逐层细化，顶层全枚举；
//   · 亚像素 LSQ 扩到 4/5 元（81/243 样本）。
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
#include "contour_skeleton.h"
#include "edge_mask_quantized.h"
#include "smooth_image.h"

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
#include <atomic>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace match {
namespace shapeMatch {
namespace {

#ifdef _OPENMP
// 关闭动态线程调整，保证同一输入的结果可复现（线程数改变会改变逐点求和
// 的合并顺序）。
const bool kOmpDynamicOff = []() {
    omp_set_dynamic(0);
    return true;
}();
#endif

const double kPi = 3.14159265358979323846;
// HALCON 创建侧判断“整圈”用的 float 化 2π（2π - 2^-23）。
const double kTwoPiFloat = 6.283185187970297;
const float kDiagScale = 0.70710678118654752f;  // 724/1024

bool sbmDebug()
{
    static const bool v = std::getenv("SBM_DEBUG") != nullptr;
    return v;
}

/// HALCON 的 NumMatches 逐层配额 / 最终层空间合并（2026-11-08 闭环，
/// 见 HALCON_CANDIDATES_NMS.md §9）。2026-11-08 起默认开启；
/// `SBM_HALCON_QUOTA=0` 可回退到旧的 pickByPosition/结果 NMS 路径。
bool sbmHalconQuota()
{
    static const bool v = []() {
        const char* e = std::getenv("SBM_HALCON_QUOTA");
        return !(e && e[0] == '0' && e[1] == '\0');
    }();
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
        int c = 0;
#if defined(__AVX2__)
        // AVX2：每批 8 像素，整数公式与标量完全相同（int32 中间值，
        // 系数和 32766 + 0x4000 舍入，>>15 后截 255）。3 通道时 8 像素
        // = 24B，读两个 16B 向量会多读 8B，只在本行剩余 ≥32B 时走该
        // 分支；4 通道时 8 像素正好 32B。
        const __m256i kR = _mm256_set1_epi32(9797);
        const __m256i kG = _mm256_set1_epi32(19234);
        const __m256i kB = _mm256_set1_epi32(3735);
        const __m256i kRound = _mm256_set1_epi32(0x4000);
        const __m256i k255 = _mm256_set1_epi32(255);
        auto emit8 = [&](__m128i vb, __m128i vg, __m128i vr, int pos) {
            const __m256i B = _mm256_cvtepu8_epi32(vb);
            const __m256i G = _mm256_cvtepu8_epi32(vg);
            const __m256i R = _mm256_cvtepu8_epi32(vr);
            __m256i v = _mm256_add_epi32(
                _mm256_add_epi32(_mm256_mullo_epi32(R, kR), _mm256_mullo_epi32(G, kG)),
                _mm256_add_epi32(_mm256_mullo_epi32(B, kB), kRound));
            v = _mm256_min_epi32(_mm256_srli_epi32(v, 15), k255);
            const __m128i p16 = _mm_packus_epi32(_mm256_castsi256_si128(v),
                                                 _mm256_extracti128_si256(v, 1));
            const __m128i p8 = _mm_packus_epi16(p16, p16);
            _mm_storel_epi64((__m128i*)(d + pos), p8);
        };
        if (cn == 3)
        {
            const __m128i mb0 = _mm_setr_epi8(0, 3, 6, 9, 12, 15, -1, -1, -1, -1, -1, -1,
                                              -1, -1, -1, -1);
            const __m128i mb1 = _mm_setr_epi8(2, 5, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,
                                              -1, -1, -1, -1);
            const __m128i mg0 = _mm_setr_epi8(1, 4, 7, 10, 13, -1, -1, -1, -1, -1, -1, -1,
                                              -1, -1, -1, -1);
            const __m128i mg1 = _mm_setr_epi8(0, 3, 6, -1, -1, -1, -1, -1, -1, -1, -1, -1,
                                              -1, -1, -1, -1);
            const __m128i mr0 = _mm_setr_epi8(2, 5, 8, 11, 14, -1, -1, -1, -1, -1, -1, -1,
                                              -1, -1, -1, -1);
            const __m128i mr1 = _mm_setr_epi8(1, 4, 7, -1, -1, -1, -1, -1, -1, -1, -1, -1,
                                              -1, -1, -1, -1);
            const int rowBytes = src.cols * 3;
            for (; c + 8 <= src.cols && c * 3 + 32 <= rowBytes; c += 8)
            {
                const __m128i x0 = _mm_loadu_si128((const __m128i*)(s + c * 3));
                const __m128i x1 = _mm_loadu_si128((const __m128i*)(s + c * 3 + 16));
                const __m128i vb = _mm_or_si128(_mm_shuffle_epi8(x0, mb0),
                                                _mm_slli_si128(_mm_shuffle_epi8(x1, mb1), 6));
                const __m128i vg = _mm_or_si128(_mm_shuffle_epi8(x0, mg0),
                                                _mm_slli_si128(_mm_shuffle_epi8(x1, mg1), 5));
                const __m128i vr = _mm_or_si128(_mm_shuffle_epi8(x0, mr0),
                                                _mm_slli_si128(_mm_shuffle_epi8(x1, mr1), 5));
                emit8(vb, vg, vr, c);
            }
        }
        else
        {
            const __m128i m0 = _mm_setr_epi8(0, 4, 8, 12, -1, -1, -1, -1, -1, -1, -1, -1,
                                             -1, -1, -1, -1);
            const __m128i m1 = _mm_setr_epi8(1, 5, 9, 13, -1, -1, -1, -1, -1, -1, -1, -1,
                                             -1, -1, -1, -1);
            const __m128i m2 = _mm_setr_epi8(2, 6, 10, 14, -1, -1, -1, -1, -1, -1, -1, -1,
                                             -1, -1, -1, -1);
            for (; c + 8 <= src.cols; c += 8)
            {
                const __m128i x0 = _mm_loadu_si128((const __m128i*)(s + c * 4));
                const __m128i x1 = _mm_loadu_si128((const __m128i*)(s + c * 4 + 16));
                const __m128i vb = _mm_or_si128(_mm_shuffle_epi8(x0, m0),
                                                _mm_slli_si128(_mm_shuffle_epi8(x1, m0), 4));
                const __m128i vg = _mm_or_si128(_mm_shuffle_epi8(x0, m1),
                                                _mm_slli_si128(_mm_shuffle_epi8(x1, m1), 4));
                const __m128i vr = _mm_or_si128(_mm_shuffle_epi8(x0, m2),
                                                _mm_slli_si128(_mm_shuffle_epi8(x1, m2), 4));
                emit8(vb, vg, vr, c);
            }
        }
#endif
        for (int cc = c; cc < src.cols; ++cc)
        {
            const uchar* p = s + (size_t)cc * cn;
            const int v = (9797 * p[2] + 19234 * p[1] + 3735 * p[0] + 0x4000) >> 15;
            d[cc] = (uchar)(v < 255 ? v : 255);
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
        // 与 HALCON Rgb1ToGray 逐像素一致的整数公式。
        if (!rgb1ToGrayHalcon(src, img))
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

/// HALCON IPCreatePyramid（CIPPyramid.c: sub_1812482C0/sub_181248B80）的
/// 2x2 均值下采样：
///   out(r,c) = (I(2r,2c) + I(2r,2c+1) + I(2r+1,2c) + I(2r+1,2c+1) + 2) >> 2
/// 尺寸 floor(w/2) x floor(h/2)（奇数行/列直接丢弃）。
/// 已用 dump_pyramid 探针 dump HALCON 内部金字塔逐像素验证（0 差异）。
///
/// 注意：**不能**用 cv::resize(INTER_AREA) 替代——
///   1) 取整：HALCON 是整数 (s+2)>>2；INTER_AREA 是浮点加权 + saturate_cast，
///      对 s%4==2 的块可能差 1；
///   2) 奇数尺寸：INTER_AREA 在 dsize=floor(w/2) 时 scale=w/floor(w/2)≠2
///      （如 87→43 为 2.023），采样窗口与“严格 2×2 + 丢最后一行/列”不同。
static cv::Mat reduceHalfHalconScalar(const cv::Mat& src)
{
    const int w = src.cols, h = src.rows;
    const int ow = w / 2, oh = h / 2;
    cv::Mat dst(oh, ow, CV_8U);
    for (int r = 0; r < oh; ++r)
    {
        const uchar* r0 = src.ptr<uchar>(2 * r);
        const uchar* r1 = src.ptr<uchar>(2 * r + 1);
        uchar* d = dst.ptr<uchar>(r);
        for (int c = 0; c < ow; ++c)
        {
            const int c0 = 2 * c;
            const int s = (int)r0[c0] + (int)r0[c0 + 1] +
                          (int)r1[c0] + (int)r1[c0 + 1];
            d[c] = (uchar)((s + 2) >> 2);
        }
    }
    return dst;
}

#if defined(__AVX2__)
/// SIMD 版：每次 8 个输出（16 个输入像素/行）。
/// `_mm_maddubs_epi16(a, 1)` 把相邻两字节相加到 int16；两行相加、+2、>>2、
/// `packus` 回 u8——与标量式逐位相同（无浮点）。
static cv::Mat reduceHalfHalconSimd(const cv::Mat& src)
{
    const int w = src.cols, h = src.rows;
    const int ow = w / 2, oh = h / 2;
    cv::Mat dst(oh, ow, CV_8U);
    const __m128i ones = _mm_set1_epi8(1);
    const __m128i two = _mm_set1_epi16(2);
    for (int r = 0; r < oh; ++r)
    {
        const uchar* r0 = src.ptr<uchar>(2 * r);
        const uchar* r1 = src.ptr<uchar>(2 * r + 1);
        uchar* d = dst.ptr<uchar>(r);
        int c = 0;
        for (; c + 8 <= ow; c += 8)
        {
            const __m128i a = _mm_loadu_si128((const __m128i*)(r0 + 2 * c));
            const __m128i b = _mm_loadu_si128((const __m128i*)(r1 + 2 * c));
            __m128i s = _mm_add_epi16(_mm_maddubs_epi16(a, ones),
                                      _mm_maddubs_epi16(b, ones));
            s = _mm_add_epi16(s, two);
            s = _mm_srli_epi16(s, 2);
            const __m128i p = _mm_packus_epi16(s, s);
            _mm_storel_epi64((__m128i*)(d + c), p);
        }
        for (; c < ow; ++c)
        {
            const int c0 = 2 * c;
            const int s = (int)r0[c0] + (int)r0[c0 + 1] +
                          (int)r1[c0] + (int)r1[c0 + 1];
            d[c] = (uchar)((s + 2) >> 2);
        }
    }
    return dst;
}
#endif

static cv::Mat reduceHalfHalcon(const cv::Mat& src)
{
#if defined(__AVX2__)
    static const bool forceScalar =
        std::getenv("SBM_NO_REDUCE_SIMD") != nullptr;
    static const bool simdOk = []() {
        // 一次性自检：合成 65×67 图（含奇数尺寸）逐位对比标量与 SIMD。
        cv::Mat t(65, 67, CV_8U);
        for (int y = 0; y < t.rows; ++y)
            for (int x = 0; x < t.cols; ++x)
                t.at<uchar>(y, x) =
                    (uchar)((x * 7 + y * 13 + (x * y) % 251) & 0xFF);
        const cv::Mat a = reduceHalfHalconScalar(t);
        const cv::Mat b = reduceHalfHalconSimd(t);
        if (a.size() != b.size() || a.total() != b.total())
            return false;
        if (std::memcmp(a.data, b.data, a.total()) != 0)
        {
            std::fprintf(stderr,
                         "[shapeMatch] reduceHalf SIMD self-check failed; "
                         "falling back to scalar\n");
            return false;
        }
        return true;
    }();
    if (!forceScalar && simdOk)
        return reduceHalfHalconSimd(src);
#endif
    return reduceHalfHalconScalar(src);
}

/// 金字塔：level 0 为原图，之后每层 HALCON 的 2x2 均值 + 隔点。
std::vector<cv::Mat> buildPyramid(const cv::Mat& gray, int levels)
{
    std::vector<cv::Mat> pyr(levels);
    pyr[0] = gray;
    for (int l = 1; l < levels; ++l)
        pyr[l] = reduceHalfHalcon(pyr[l - 1]);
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
// 仅 adapt_shape_model_high_noise 的旧路径使用；create_shape_model 的 auto
// MinContrast 已改为下面的 estimateNoiseHalcon（IPEstimateNoise 复刻）。
// HALCON 的 adapt 也调用 IPEstimateNoise(mode=0, percent=10)，此处仍保留
// Immerkær 快速估计（两者在示例图上都高于 2.0 的判定阈值）。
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

// HALCON estimate_noise(Image : : Method, Percent : Sigma) 复刻。
// 反编译依据（source/hlib/filter/CIPNoise.c）：
//   IPEstimateNoise @RVA 0x01110260 -> sub_1811102A0 / sub_1811119E0；
//   签名 (proc, image, region, int mode, int percent, double* sigma)。
//   方法字符串在算子包装里解析为整数 0..3：
//     'foerstner'=0, 'immerkaer'=1, 'least_squares'=2, 'mean'=3；
//   Percent 的合法区间在包装里检查为 1 < Percent <= 50（否则 1302），
//   文档默认值 20。
//   mode 0/1 的实现完全不读 Percent（文档亦明示结果与 Percent 无关）；
//   mode 2/3 才用它选“最均匀的 Percent% 像素”
//   （sub_181119E20 / sub_181119480：IPEdges -> HPercentRange -> 阈值区域，
//    之后分别做 3x3 平面拟合残差 / 均值滤波差分）。
//
// 与 HALCON 20.11 的 estimate_noise('foerstner'/'immerkaer') 在 25 个模板上
// 逐值一致（<1e-4）。mode 2/3 为近似实现：按 CIPNoise.c 的
// IPEdges + HPercentRange + IPBRLThresh 选区；least_squares 在探针上
// 误差 <2%，mean 的选区/均值滤波仍有偏差，作为近似值返回
// （不再返回 UnsupportedMethod）。shape model 内部只用 mode 0/1。
//
// 公共前置（mode 0/1 都做）：
//   1) 对输入区域做 256 bin 灰度直方图；首/末非空 bin 记为 f/l，
//      [f,l] 内非空 bin 数 < 3 → 失败（HALCON 返回错误）。
//   2) 若 hist[l]/hist[l-1] > 2（或 hist[l-1] 为空）则上界取 l-1；
//      下界同理取 f+1；仅当两端都内移（lo>0 且 hi<255）时把图像按
//      [lo,hi] 阈值化作为区域，否则用整幅区域。
//   3) 区域做 3x3 腐蚀（HALCON sub_1825EEB20(...,3,3,0)），面积 < 50 → 失败。
// mode 0（'foerstner'，create 的首选）：
//   |g|^2 = (I(c+1)-I(c-1))^2 + (I(r+1)-I(r-1))^2（整数），迭代
//   tau <- 2.39221119 * mean(|g|^2 | |g|^2 <= trunc(tau+0.5))，
//   初值 4σ_i^2（σ_i = 区域上的 Immerkær 估计）；|Δtau| <= 0.05 收敛，
//   振荡时取中点，最多 100 轮；首轮选不到 50 个像素时 tau 跳到 16σ_i^2
//   重试一次，再失败即返回错误。输出 σ0 = 0.5*sqrt(tau)。
// mode 1（'immerkaer'，mode 0 失败或 σ0==0 时调用方使用）：
//   σ1 = sqrt(pi/2) * Σ|M*I| / (6·|R|)，同样只在区域 R 上求和。

struct NoiseContext
{
    cv::Mat gray;           // 只引用（OpenCV 引用计数），不拷贝像素
    int w = 0, h = 0;
    std::vector<int> pix;   // 腐蚀后区域的线性下标（row-major）
    struct Span { int row, x0, x1; };   // 同一行内连续的一段（含两端）
    std::vector<Span> spans;            // immerkaer 的 SIMD 扫描用
    bool ok = false;
};

/// 公共前置 1)~3)：直方图选带 -> 阈值化 -> 3x3 腐蚀 -> 像素列表。
///
/// 【2026-12-06 第四十轮】这个区域 R 就是 estimate_noise **所有 Method** 的
/// 统计/选区区域：probe_noise_chain 抓到算子真正传给 m1b（least_squares 的
/// 选区函数）的 region 与这里逐像素一致（blister 512²：4598 runs /
/// 240390 px），m1b 的输出 region（9353 runs / 49641 px）又原样进入统计函数。
/// 此前误以为 mode 2/3 用整个 inner domain 统计，是真实图残差的根源。
static NoiseContext buildNoiseContext(const cv::Mat& gray)
{
    NoiseContext c;
    if (gray.empty() || gray.type() != CV_8U || gray.cols < 3 || gray.rows < 3)
        return c;
    const int w = gray.cols, h = gray.rows;
    c.gray = gray;
    c.w = w;
    c.h = h;

    // ---- 1) 灰度直方图 -> 选带
    long long hist[256] = {};
    for (int y = 0; y < h; ++y)
    {
        const uchar* p = gray.ptr<uchar>(y);
        for (int x = 0; x < w; ++x)
            ++hist[p[x]];
    }
    int first = -1, last = -1, nonEmpty = 0;
    for (int i = 0; i < 256; ++i)
        if (hist[i])
        {
            if (first < 0)
                first = i;
            last = i;
            ++nonEmpty;
        }
    if (first < 0 || nonEmpty < 3)
        return c;

    int lo = 0, hi = 255;
    if (last - first > 1)
    {
        if (hist[last - 1] <= 0 || (double)hist[last] > 2.0 * (double)hist[last - 1])
            hi = last - 1;
        if (hist[first + 1] <= 0 || (double)hist[first] > 2.0 * (double)hist[first + 1])
            lo = first + 1;
    }
    const bool useBand = (lo != 0 && hi != 255);

    // ---- 2) 区域 + 3x3 腐蚀
    cv::Mat mask(h, w, CV_8U);
    for (int y = 0; y < h; ++y)
    {
        const uchar* src = gray.ptr<uchar>(y);
        uchar* dst = mask.ptr<uchar>(y);
        for (int x = 0; x < w; ++x)
            dst[x] = (!useBand || (src[x] >= lo && src[x] <= hi)) ? 255 : 0;
    }
    cv::Mat R;
    cv::erode(mask, R, cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3)),
              cv::Point(-1, -1), 1, cv::BORDER_CONSTANT, cv::Scalar(0));

    std::vector<int> pix;
    pix.reserve((size_t)w * h);
    std::vector<NoiseContext::Span> spans;
    for (int y = 0; y < h; ++y)
    {
        const uchar* row = R.ptr<uchar>(y);
        int x = 0;
        while (x < w)
        {
            while (x < w && !row[x])
                ++x;
            if (x >= w)
                break;
            const int x0 = x;
            while (x < w && row[x])
            {
                pix.push_back(y * w + x);
                ++x;
            }
            // 腐蚀保证 x0>=1、x-1<=w-2，3x3 邻域读取安全。
            spans.push_back({y, x0, x - 1});
        }
    }
    if (pix.size() < 50)
        return c;

    c.pix = std::move(pix);
    c.spans = std::move(spans);
    c.ok = true;
    return c;
}

/// mode 1：σ1 = sqrt(pi/2)·Σ|M*I|/(6·|R|)，只在区域 R 上求和。
///
/// 性能：区域是腐蚀后的连续行段（spans），逐段用 AVX2 一拍 8 像素
/// （`_mm256_cvtepu8_epi32` + 整数加减），每 2048 像素把 int32 累加器
/// 回写 int64（最大 |m| = 16·255 = 4080，2048·4080 = 8.4e6 不溢出）。
/// 整数和与累加顺序无关，结果与标量逐位相同。
static double immerkaerNoise(const NoiseContext& c)
{
    const cv::Mat& gray = c.gray;
    int64_t sumAbs = 0;

#if defined(__AVX2__)
    if (!c.spans.empty())
    {
        __m256i acc = _mm256_setzero_si256();
        int pending = 0;
        auto flush = [&]() {
            alignas(32) int32_t v[8];
            _mm256_store_si256((__m256i*)v, acc);
            for (int i = 0; i < 8; ++i)
                sumAbs += v[i];
            acc = _mm256_setzero_si256();
            pending = 0;
        };
        for (const NoiseContext::Span& s : c.spans)
        {
            const uchar* pa = gray.ptr<uchar>(s.row - 1);
            const uchar* pb = gray.ptr<uchar>(s.row);
            const uchar* pc = gray.ptr<uchar>(s.row + 1);
            int x = s.x0;
            for (; x + 8 <= s.x1 + 1; x += 8)
            {
                const __m256i a0 = _mm256_cvtepu8_epi32(
                    _mm_loadl_epi64((const __m128i*)(pa + x - 1)));
                const __m256i a1 = _mm256_cvtepu8_epi32(
                    _mm_loadl_epi64((const __m128i*)(pa + x)));
                const __m256i a2 = _mm256_cvtepu8_epi32(
                    _mm_loadl_epi64((const __m128i*)(pa + x + 1)));
                const __m256i b0 = _mm256_cvtepu8_epi32(
                    _mm_loadl_epi64((const __m128i*)(pb + x - 1)));
                const __m256i b1 = _mm256_cvtepu8_epi32(
                    _mm_loadl_epi64((const __m128i*)(pb + x)));
                const __m256i b2 = _mm256_cvtepu8_epi32(
                    _mm_loadl_epi64((const __m128i*)(pb + x + 1)));
                const __m256i c0 = _mm256_cvtepu8_epi32(
                    _mm_loadl_epi64((const __m128i*)(pc + x - 1)));
                const __m256i c1 = _mm256_cvtepu8_epi32(
                    _mm_loadl_epi64((const __m128i*)(pc + x)));
                const __m256i c2 = _mm256_cvtepu8_epi32(
                    _mm_loadl_epi64((const __m128i*)(pc + x + 1)));

                // (a0-2a1+a2) + (c0-2c1+c2) + (4b1-2(b0+b2))
                const __m256i t0 = _mm256_sub_epi32(
                    _mm256_add_epi32(a0, a2), _mm256_slli_epi32(a1, 1));
                const __m256i t1 = _mm256_sub_epi32(
                    _mm256_add_epi32(c0, c2), _mm256_slli_epi32(c1, 1));
                const __m256i t2 = _mm256_sub_epi32(
                    _mm256_slli_epi32(b1, 2),
                    _mm256_slli_epi32(_mm256_add_epi32(b0, b2), 1));
                const __m256i m =
                    _mm256_add_epi32(_mm256_add_epi32(t0, t1), t2);
                acc = _mm256_add_epi32(acc, _mm256_abs_epi32(m));
                if (++pending == 256)
                    flush();
            }
            for (; x <= s.x1; ++x)
            {
                const int m = (int)pa[x - 1] - 2 * (int)pa[x] + (int)pa[x + 1]
                            - 2 * (int)pb[x - 1] + 4 * (int)pb[x] - 2 * (int)pb[x + 1]
                            + (int)pc[x - 1] - 2 * (int)pc[x] + (int)pc[x + 1];
                sumAbs += std::abs(m);
            }
        }
        if (pending)
            flush();
        return std::sqrt(kPi * 0.5) * (double)sumAbs /
               (6.0 * (double)c.pix.size());
    }
#endif

    for (int id : c.pix)
    {
        const int y = id / c.w, x = id % c.w;
        const uchar* a = gray.ptr<uchar>(y - 1);
        const uchar* b = gray.ptr<uchar>(y);
        const uchar* cc = gray.ptr<uchar>(y + 1);
        const int m = (int)a[x - 1] - 2 * (int)a[x] + (int)a[x + 1]
                    - 2 * (int)b[x - 1] + 4 * (int)b[x] - 2 * (int)b[x + 1]
                    + (int)cc[x - 1] - 2 * (int)cc[x] + (int)cc[x + 1];
        sumAbs += std::abs(m);
    }
    return std::sqrt(kPi * 0.5) * (double)sumAbs /
           (6.0 * (double)c.pix.size());
}

/// mode 0：梯度平方阈值不动点。返回 true 且 *tauOut 有效 = 收敛；
/// false = HALCON 3175（均匀区域不足/100 轮不收敛）。
static bool foerstnerNoise(const NoiseContext& c, double seedSigma, double* tauOut)
{
    const int w = c.w;
    const cv::Mat& gray = c.gray;
    const std::vector<int>& pix = c.pix;
    const double s = seedSigma;

    std::vector<int> g2(pix.size());
    for (size_t i = 0; i < pix.size(); ++i)
    {
        const int id = pix[i], y = id / w, x = id % w;
        const uchar* row = gray.ptr<uchar>(y);
        const int gx = (int)row[x + 1] - (int)row[x - 1];
        const int gy = (int)gray.ptr<uchar>(y + 1)[x] - (int)gray.ptr<uchar>(y - 1)[x];
        g2[i] = gx * gx + gy * gy;
    }

    double tau = 4.0 * s * s;
    double prevDelta = 0.0;
    int iter = 0;
    bool fallback = false, have = false;
    double resultTau = 0.0;
    for (;;)
    {
        const int t = (int)(tau + 0.5);
        double sum = 0.0;
        size_t cnt = 0;
        for (size_t i = 0; i < g2.size(); ++i)
            if (g2[i] <= t)
            {
                sum += g2[i];
                ++cnt;
            }
        if (cnt < 50)
        {
            if (iter > 0)
                break;                      // mode 0 失败 -> 调用方用 mode 1
            tau = (s + s) * 8.0 * s;        // = 16 s^2
            iter = 1;
            fallback = true;
            if (std::fabs(1.05) <= 0.05)    // 与反编译同构（恒假）
                break;
            continue;
        }
        const double newTau = (sum / (double)cnt) * 2.39221119;
        const double delta = newTau - tau;
        if (iter > 0 && !fallback && prevDelta * delta < 0.0 &&
            std::fabs(delta) >= std::fabs(prevDelta))
        {
            resultTau = 0.5 * (tau + newTau);   // 振荡：取中点
            have = true;
            break;
        }
        ++iter;
        fallback = false;
        prevDelta = delta;
        tau = newTau;
        if (std::fabs(delta) <= 0.05)
        {
            resultTau = tau;
            have = true;
            break;
        }
        if (iter >= 100)
            break;                          // 100 轮不收敛 -> 失败（HALCON 3175）
    }
    *tauOut = resultTau;
    return have;
}

// 内部组合：create_shape_model 的 auto MinContrast 语义 —— Foerstner 优先，
// 失败或 σ0==0 时退回 Immerkær；公共前置失败返回 ok=false（调用方记 σ=-1）。
struct HalconNoiseEstimate
{
    bool ok = false;         // 公共前置失败（直方图/面积不足）
    double sigma = 0.0;      // 调用方最终使用的 σ（σ0==0 时取 σ1）
    double foerstner = 0.0;  // mode 0 主输出
    double immerkaer = 0.0;  // 第二输出 / mode 1
};

static HalconNoiseEstimate estimateNoiseHalcon(const cv::Mat& gray)
{
    HalconNoiseEstimate r;
    const NoiseContext c = buildNoiseContext(gray);
    if (!c.ok)
        return r;
    r.immerkaer = immerkaerNoise(c);
    r.ok = true;

    double tau = 0.0;
    if (foerstnerNoise(c, r.immerkaer, &tau))
    {
        r.foerstner = 0.5 * std::sqrt(tau);
        r.sigma = (r.foerstner != 0.0) ? r.foerstner : r.immerkaer;
    }
    else
    {
        r.foerstner = 0.0;
        r.sigma = r.immerkaer;
    }
    return r;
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

/// Sobel 梯度（与 HALCON `IPB3I2SobelXYOffs(..., 2, ...)` 一致：整数和
/// >>2，即按 1/4 归一化）。Contrast/MinContrast 因此直接是 HALCON 的
/// 灰度刻度。金字塔层本身已经平滑过，这里不再额外做 5 抽头平滑 —— 与
/// HALCON 的 IPU2SobelXYNMS 在金字塔层上直接求导一致，也省掉一次全图
/// 5×5 卷积。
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
    // HALCON 的 IPB3I2SobelXYOffs(..., 2, ...) 在整数域先 >>2 再参与
    // 幅值/方向/阈值：与未归一化 Sobel 差 4 倍。这里同样先做整数移位，
    // 保证 Contrast/MinContrast 直接就是 HALCON 的灰度刻度。
    auto pixel = [&](int cm, int c0, int cp) {
        gxr[c0] = (float)(((p0[cp] + 2 * p1[cp] + p2[cp]) -
                           (p0[cm] + 2 * p1[cm] + p2[cm])) >> 2);
        gyr[c0] = (float)(((p2[cm] + 2 * p2[c0] + p2[cp]) -
                           (p0[cm] + 2 * p0[c0] + p0[cp])) >> 2);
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
            gxr[c] = (float)(((d + 2 * h + k) - (a + 2 * e + i)) >> 2);
            gyr[c] = (float)(((i + 2 * j + k) - (a + 2 * b + d)) >> 2);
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

        // 与标量路径一致：先整数 >>2（HALCON 的 1/4 归一化）再转 float。
        const __m256 gxLo = _mm256_cvtepi32_ps(_mm256_srai_epi32(
            _mm256_cvtepi16_epi32(_mm256_castsi256_si128(gx16)), 2));
        const __m256 gxHi = _mm256_cvtepi32_ps(_mm256_srai_epi32(
            _mm256_cvtepi16_epi32(_mm256_extracti128_si256(gx16, 1)), 2));
        const __m256 gyLo = _mm256_cvtepi32_ps(_mm256_srai_epi32(
            _mm256_cvtepi16_epi32(_mm256_castsi256_si128(gy16)), 2));
        const __m256 gyHi = _mm256_cvtepi32_ps(_mm256_srai_epi32(
            _mm256_cvtepi16_epi32(_mm256_extracti128_si256(gy16, 1)), 2));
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
        gxr[c] = (float)(((d + 2 * h + k) - (a + 2 * e + i)) >> 2);
        gyr[c] = (float)(((i + 2 * j + k) - (a + 2 * b + d)) >> 2);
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
    constexpr bool sbmNT = true;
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
    constexpr bool sbmNT = true;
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
    int minSize = 0;   ///< 该层最小 8 连通段面积（HALCON min_size >> level）；0 = 关闭
};

// ------------------------------------------------- HALCON auto Contrast 复刻
// 2026-11-06 反编译闭环，bigModel1 上逐项验证：
//   · 扫描用梯度 = 原始 3×3 Sobel >>2，幅值 floor(sqrt(gx²+gy²))；
//     内部像素与 HALCON 内存 dump 逐像素一致（边界除外）。
//   · 候选生成用梯度 = IPGauss（Q16 核 [15808,33920,15808]）后再 Sobel；
//     数值来自 HALCON 内存 dump 的最小二乘标定 + 逐像素验证。
//   · IPThinning / F / 高阈值扫描规则均与 HALCON 一致：
//     F 序列 0.00733/0.00452/0.00342 与内部轨迹完全相同，高阈值=63。
// 自 2026-11-07 起为唯一实现（旧的 0.35×P90/Otsu 分支已删除）。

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
    static const int32_t k0 = 15808, k1 = 33920;
    const int rows = gray.rows, cols = gray.cols;
    // 横向和 <= (2*k0+k1)*255 = 2^16*255 < 2^31，int32 足够；纵向仍用 int64。
    std::vector<int32_t> h((size_t)rows * cols);
    for (int r = 0; r < rows; ++r)
    {
        const uchar* p = gray.ptr<uchar>(r);
        int32_t* q = h.data() + (size_t)r * cols;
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
        const int32_t* pu = h.data() + (size_t)ru * cols;
        const int32_t* pm = h.data() + (size_t)r * cols;
        const int32_t* pd = h.data() + (size_t)rd * cols;
        int* q = sm.ptr<int>(r);
        for (int c = 0; c < cols; ++c)
            q[c] = (int)(((int64_t)k0 * pu[c] + (int64_t)k1 * pm[c] +
                          (int64_t)k0 * pd[c] + ((int64_t)1 << 31)) >> 32);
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
    // thr 只作候选门限；未过阈值的邻居幅值必然 <= v，直接比较原值与
    // tv() 阈值化结果逐像素等价（见 PLAN_AC_PRIMITIVES §4.1）。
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
            const int v = m[c];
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
                n1 = m[c - 1];
                n2 = m[c + 1];
            }
            else if (dir == 2)
            {
                n1 = mu[c];
                n2 = md[c];
            }
            else if (dir == 1)
            {
                n1 = mu[c - 1];
                n2 = md[c + 1];
            }
            else
            {
                n1 = mu[c + 1];
                n2 = md[c - 1];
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
    // 输入严格为 0/1，3×3 max 即布尔 OR；图外取 0 与原“越界跳过”等价。
    cv::dilate(in, out,
               cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3)),
               cv::Point(-1, -1), 1, cv::BORDER_CONSTANT, cv::Scalar(0));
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
    double tNms = 0.0, tThin = 0.0, tFrag = 0.0;

    // F 曲线的每个阈值求值是纯函数：并行只负责求值，截断/push/lastEven
    // 仍在串行阶段按原顺序执行（PLAN_AC_PRIMITIVES §4.6）。
    std::vector<int> sampleIs;
    for (int i = 0; i * scale <= maxS && i <= 255; i += 2)
        sampleIs.push_back(i);
    struct FRes
    {
        int i = 0, t = 0, area = -1, thinArea = 0;
        double f = 0.0;
    };
    std::vector<FRes> fres(sampleIs.size());
    const bool acSerial =
        sbmDebug() || std::getenv("SBM_DUMP_ACF") != nullptr;
    if (acSerial)
    {
        for (size_t k = 0; k < sampleIs.size(); ++k)
        {
            const int i = sampleIs[k];
            const int t = i * scale;
            cv::Mat mask, thin;
            const double q0 = nowMs();
            acNms(gRowS, gColS, magS, t, mask);
            clipDomain(mask);
            fres[k].i = i;
            fres[k].t = t;
            fres[k].area = acCount(mask);
            tNms += nowMs() - q0;
            if (fres[k].area <= 0)
                continue;
            const double q1 = nowMs();
            acThinMask(mask, thin);
            fres[k].thinArea = acCount(thin);
            tThin += nowMs() - q1;
            const double q2 = nowMs();
            fres[k].f = acFragmentation(thin);
            tFrag += nowMs() - q2;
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
        }
    }
    else
    {
#ifdef _OPENMP
        // 每个阈值都要分配掩膜/细化图，内存带宽先饱和；线程数上限 8，
        // 避免在 HT 机器上因 16 线程过订阅反而变慢。
        const int kAcThreads = std::min(8, omp_get_max_threads());
#pragma omp parallel for schedule(dynamic, 4) num_threads(kAcThreads)
#endif
        for (int k = 0; k < (int)sampleIs.size(); ++k)
        {
            const int i = sampleIs[k];
            const int t = i * scale;
            cv::Mat mask, thin;
            acNms(gRowS, gColS, magS, t, mask);
            clipDomain(mask);
            fres[(size_t)k].i = i;
            fres[(size_t)k].t = t;
            fres[(size_t)k].area = acCount(mask);
            if (fres[(size_t)k].area <= 0)
                continue;
            acThinMask(mask, thin);
            fres[(size_t)k].thinArea = acCount(thin);
            fres[(size_t)k].f = acFragmentation(thin);
        }
    }
    for (const FRes& q : fres)
    {
        if (q.area <= 0)
            break;  // HALCON 在第一个空区域处结束 F 曲线
        lastEven = q.i;
        if (q.f > 0)
        {
            cts.push_back(q.i);
            cfs.push_back(q.f);
            cas.push_back(q.thinArea);
            cns.push_back(q.area);
        }
    }
    if (cts.empty())
        return r;
    if (sbmDebug())
        std::fprintf(stderr,
                     "[dbg] acTime Fcurve nms=%.1f thin=%.1f frag=%.1f ms\n",
                     tNms, tThin, tFrag);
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
    bool candFromFallback = false;
    if (cands.empty())
    {
        // 两次候选生成都为空时，sub_1823EDC80 走 HRLU2Grey 兜底
        // （LABEL_195..197）：取区域**梯度幅值**的均值/标准差（≈ 20.599/
        // 40.626 for U.png），candidate = (int)(1.6·σ + 1.0)（截断，不是
        // 四舍五入）。之后直接跳到函数尾（LABEL_198），**不跑稳定性扫描
        // 与低阈值细化**，high 由后续高阈值扫描给出。
        double sum = 0.0, sum2 = 0.0;
        long long cnt = 0;
        for (int rr = 0; rr < mag.rows; ++rr)
        {
            const int* p = mag.ptr<int>(rr);
            const uchar* dm = hasDomain ? domain.ptr<uchar>(rr) : nullptr;
            for (int cc = 0; cc < mag.cols; ++cc)
            {
                if (dm && !dm[cc])
                    continue;
                const double v = (double)p[cc];
                sum += v;
                sum2 += v * v;
                ++cnt;
            }
        }
        double dev = 0.0;
        if (cnt > 0)
        {
            const double mean = sum / (double)cnt;
            const double var = std::max(0.0, sum2 / (double)cnt - mean * mean);
            dev = std::sqrt(var);
        }
        const int thr = (int)(1.6 * dev + 1.0);
        cands.push_back(std::max(1, thr));
        candFromFallback = true;
        if (sbmDebug())
        {
            std::fprintf(stderr, "[dbg] acC fallback gradDev=%.6f thr=%d", dev, thr);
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
    const double ph0 = nowMs();
    if (!candFromHistogram && !candFromFallback)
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

    const double tStab = nowMs() - ph0;
    const double ph1 = nowMs();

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
    double tHyst = 0.0, tFragH = 0.0;
    auto hystAt = [&](int t, int& a, double& f) {
        cv::Mat reg;
        const double q0 = nowMs();
        acHysteresis(lowReg, mag, t, reg);
        tHyst += nowMs() - q0;
        a = acCount(reg);
        const double q1 = nowMs();
        f = acFragmentation(reg);
        tFragH += nowMs() - q1;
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

    const double tHigh = nowMs() - ph1;
    const double ph2 = nowMs();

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
    // 兜底候选（HALCON LABEL_198）跳过低阈值细化。
    if (!candFromFallback)
    {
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

    }   // end !candFromFallback low refinement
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
        std::fprintf(stderr,
                     "[dbg] acTime stab=%.1f high=%.1f (hyst=%.1f frag=%.1f) "
                     "refine=%.1f ms\n",
                     tStab, tHigh, tHyst, tFragH, nowMs() - ph2);
    }
    return r;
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
    hv::edgeMaskQuantized(gx, gy, mag, low, high, minMag, mask);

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
 * HALCON 模型侧 IPGradientSubpixel（`sub_1823D9000`，RVA 0x23D9000）：
 * 在 3×3 幅值平面 M（uint16，= floor(sqrt(gx²+gy²))）上求沿梯度方向的
 * 亚像素位移。设（行/列和）：
 *   T/B/L/R/Mrow = 上/下/左/右/中行三像素和，C = 中列和，
 *   Drow = B+T−2·Mrow，Ddiag = (AL+BR)−(AR+BL)，Dcol = L+R−2·C，
 * 则
 *   den = gr·(2·gr·Drow + 3·gr?…) —— 精确式为
 *   den = uy·(2·uy·Drow + 3·ux·Ddiag) + 2·ux²·Dcol
 *   t   = [uy·(B−T) + ux·(R−L)] / den
 * 全部 double 运算；den=0 返回 false。
 *
 * 注意：本函数返回的是 HALCON 的 t 本身；调用点按 `p − u·t` 使用
 * （HALCON 内存记录 = 像素 − 梯度·t）。旧的拟合实现交叉项系数不对
 * （e=sijf/36 vs HALCON 的 3·gc·Ddiag），已在 2026-11-11 修正。
 */
inline bool gradientSubpixelRaw(const cv::Mat& gx, const cv::Mat& gy, int r, int c,
                                double uy, double ux, double* tOut)
{
    auto M = [&](int rr, int cc) {
        const double x = gx.at<float>(rr, cc);
        const double y = gy.at<float>(rr, cc);
        return std::floor(std::sqrt(x * x + y * y));
    };
    const double AL = M(r - 1, c - 1), AT = M(r - 1, c), AR = M(r - 1, c + 1);
    const double L = M(r, c - 1), C = M(r, c), R = M(r, c + 1);
    const double BL = M(r + 1, c - 1), BT = M(r + 1, c), BR = M(r + 1, c + 1);
    const double T = AL + AT + AR;
    const double B = BL + BT + BR;
    const double Mrow = L + C + R;
    const double Drow = B + T - 2.0 * Mrow;
    const double Ddiag = (AL + BR) - (AR + BL);
    const double Lsum = AL + L + BL;
    const double Rsum = AR + R + BR;
    const double Csum = AT + C + BT;
    const double Dcol = Lsum + Rsum - 2.0 * Csum;
    const double den = uy * (2.0 * uy * Drow + 3.0 * ux * Ddiag) + 2.0 * ux * ux * Dcol;
    if (den == 0.0)
        return false;
    *tOut = (uy * (B - T) + ux * (Rsum - Lsum)) / den;
    return true;
}

/**
 * 细化入口：regionMorphology 里逐像素复刻的 IPThinning（HALCON skeleton
 * 内部算法）。复刻版在 HALCON 建模的 117 组真实 NMS 输入上与 skeleton
 * 输出逐像素一致。
 */
void thinMaskDispatch(const cv::Mat& src, cv::Mat& dst)
{
    // HALCON 的 IPThinning：regionMorphology.cpp 的复刻版本（与 auto
    // Contrast 的 acThinMask 用同一实现）。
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

/// HALCON sub_1823F3820（RVA 0x23F3820）：对 L0 细化区域做 8 连通分段，
/// 按段面积升序累计，取累计面积首次 >= 3% 总面积的段；把 min_size 定为
/// 该段前一段面积 + 1（下限 4）。若 3% 落在最小段（j==0），min_size=4。
/// 3% 是函数内常量 0x3F9EB851EB851EB8（0.03），不是 auto levels 的 0.1。
int autoMinSizeFromThin(const cv::Mat& thin)
{
    if (thin.empty())
        return 4;
    cv::Mat labels, stats, centroids;
    const int n = cv::connectedComponentsWithStats(thin, labels, stats, centroids, 8, CV_32S);
    std::vector<int> areas;
    areas.reserve(std::max(0, n - 1));
    long long total = 0;
    for (int i = 1; i < n; ++i)
    {
        const int a = stats.at<int>(i, cv::CC_STAT_AREA);
        areas.push_back(a);
        total += a;
    }
    if (areas.empty())
        return 4;
    std::sort(areas.begin(), areas.end());
    // HALCON sub_1823F3A25（IPMatchShape.c:44987）的逐行复刻：
    //   HQSort(area, 8) 升序后，从 j=1 起用**不含 j 的累计和** cum 与
    //   0.03·total 比较（严格 >）；中断处取 v13=area[j-1]，再回退到第一个
    //   不等于 v13 的面积 k；结果 max(4, k+1)，若回退到 j-1==0 且
    //   area[0]==v13 则 4。
    const size_t nSeg = areas.size();
    const double target = 0.03 * (double)total;
    long long cum = areas[0];
    size_t j = 1;
    while (j < nSeg)
    {
        if (target < (double)cum)
            break;
        cum += areas[j];
        ++j;
    }
    const long long v13 = areas[j - 1];
    size_t v11 = j - 1;
    long long k = v13;
    if (j - 1 > 0)
    {
        v11 = j - 2;
        k = areas[v11];
        if (k == v13 && v11 > 0)
        {
            v11 = j - 3;
            k = areas[v11];
            while (k == v13)
            {
                if (v11 <= 0)
                    break;
                --v11;
                k = areas[v11];
            }
        }
    }
    if (v11 != 0 || areas[0] != v13)
        return std::max(4, (int)k + 1);
    return 4;
}

/// HALCON min_size 过滤：只保留面积 >= minSize 的 8 连通段。
void filterSmallSegments(cv::Mat& mask, int minSize)
{
    if (minSize <= 0 || mask.empty())
        return;
    cv::Mat labels, stats, centroids;
    const int n = cv::connectedComponentsWithStats(mask, labels, stats, centroids, 8, CV_32S);
    if (n <= 1)
    {
        if (n == 1)
            mask.setTo(0);
        return;
    }
    std::vector<uchar> keep((size_t)n, 0);
    for (int i = 1; i < n; ++i)
        if (stats.at<int>(i, cv::CC_STAT_AREA) >= minSize)
            keep[(size_t)i] = 1;
    for (int r = 0; r < mask.rows; ++r)
    {
        uchar* pm = mask.ptr<uchar>(r);
        const int* pl = labels.ptr<int>(r);
        for (int c = 0; c < mask.cols; ++c)
            if (pm[c] && !keep[(size_t)pl[c]])
                pm[c] = 0;
    }
}

/// stage-2 全分辨率轮廓点表（HALCON `level+0x48`，IPMatchShape.c
/// 31795-31840 的 a16 分支）：**细化前**的边缘区域先做 high→low 滞后 +
/// min_size 过滤（8 连通段内需有 norm>=high 的像素且面积 >= min_size），
/// 再逐像素用 sub_1823D9000 求亚像素 t，只保留 |gr·t|≤0.8 且 |gc·t|≤0.8
/// 的点；记录 x = row−refRow−gr·t、y = col−refCol−gc·t，存成 +0.5 的模型系。
static void emitContourPoints(const cv::Mat& edge, const cv::Mat& mag,
                              const cv::Mat& gx, const cv::Mat& gy,
                              double lowEff, double highEff, int minSize,
                              double refRow, double refCol,
                              std::vector<ModelPoint>& out)
{
    cv::Mat contourEdge;
    thinHysteresis(edge, mag, lowEff, highEff, contourEdge);
    filterSmallSegments(contourEdge, minSize);

    out.clear();
    out.reserve((size_t)cv::countNonZero(contourEdge));
    const int rowsE = contourEdge.rows, colsE = contourEdge.cols;
    for (int r = 1; r < rowsE - 1; ++r)
    {
        const uchar* pe = contourEdge.ptr<uchar>(r);
        for (int c = 1; c < colsE - 1; ++c)
        {
            if (!pe[c])
                continue;
            const double x = gx.at<float>(r, c), y = gy.at<float>(r, c);
            const double n = std::sqrt(x * x + y * y);
            if (!(n > 0))
                continue;
            const double uy = y / n, ux = x / n;
            double tH = 0.0;
            if (!gradientSubpixelRaw(gx, gy, r, c, uy, ux, &tH))
                continue;
            if (std::fabs(uy * tH) > 0.8 || std::fabs(ux * tH) > 0.8)
                continue;
            ModelPoint q;
            q.row = (float)((r - refRow) - uy * tH + 0.5);
            q.col = (float)((c - refCol) - ux * tH + 0.5);
            q.dRow = (float)uy;
            q.dCol = (float)ux;
            q.mag = (float)n;
            out.push_back(q);
        }
    }
}

/// 评分点表（HALCON sub_1823D7100 的 a15 分支，IPMatchShape.c
/// 32251-32274 + 写表处 +0.5）：
///   (gr,gc,t) = sub_1823D9000(梯度平面, 像素)   ← IPGradientSubpixel
///   XLD 记 x=row-ref-gr*t（仅 |t|<=1.5），写 out40 时再 +0.5
///   → pos = (row+0.5-gr*t) - ref
/// 2026-11-15 与 HALCON out40 dump 逐位对拍：L0 355/452、L2 70/103 点一致。
static bool scorePointAt(const cv::Mat& gx, const cv::Mat& gy, int rows, int cols,
                         double refRow, double refCol, int r, int col, ModelPoint* p)
{
    // 丢弃最外一圈：梯度/亚像素拟合在边界不稳定。
    if (r < 1 || col < 1 || r >= rows - 1 || col >= cols - 1)
        return false;
    const float x = gx.at<float>(r, col), y = gy.at<float>(r, col);
    const float n = std::sqrt(x * x + y * y);
    if (n <= 0)
        return false;
    double uy = y / n, ux = x / n;
    double t = 0.0;
    const bool ok = gradientSubpixelRaw(gx, gy, r, col, uy, ux, &t);
    const bool refine = ok && std::fabs(t) <= 1.5;
    p->row = (float)(r + 0.5 - (refine ? uy * t : 0.0));
    p->col = (float)(col + 0.5 - (refine ? ux * t : 0.0));
    p->dRow = (float)uy;
    p->dCol = (float)ux;
    p->mag = n;
    return true;
}

void extractEdgesHalcon(const cv::Mat& img8u, const EdgeParams& ep, int stride,
                        std::vector<ModelPoint>& out, int* thinAreaOut = nullptr,
                        const cv::Mat& domain = cv::Mat(),
                        cv::Mat* thinOut = nullptr,
                        std::vector<ModelPoint>* contourOut = nullptr,
                        double refRow = 0.0, double refCol = 0.0,
                        const cv::Mat& sobelDomain = cv::Mat(),
                        bool clampContrast = false)
{
    out.clear();
    cv::Mat gx, gy, mag;
    gradients(img8u, gx, gy, mag);
    // HALCON 建模侧先 HRLClipp(region,1,1,W-2,H-2)（IPMatchShape.c 行 16941）
    // 再交给 Sobel/NMS；梯度 tmp 图初值为 0，图像最外一圈梯度保持 0。
    if (mag.rows > 2 && mag.cols > 2)
    {
        for (cv::Mat* pl : {&gx, &gy, &mag})
        {
            pl->row(0).setTo(0.f);
            pl->row(pl->rows - 1).setTo(0.f);
            pl->col(0).setTo(0.f);
            pl->col(pl->cols - 1).setTo(0.f);
        }
    }
    // HALCON 的 Sobel 域语义：norm 图只在 Sobel region 内计算
    // （IPB3SobelXYNormSqrt 的输出域），域外保持 0；NMS 的邻域比较因此
    // 把域外当 0（边界像素不会被域外真实梯度压制）。探针验证：0.85 自检
    // Dst3 call2 的 thin 输入 1119 像素按此逐像素全等（不置零只剩 834）。
    // 自检的 Sobel region = erode(V,3)∩dilate(R_t,2r+1)，比阈值域
    // erode(V,3)∩R_t 大一圈，由 sobelDomain 单独给出。注意：该置零只在调用方
    // 显式传入 sobelDomain 时启用（自检实验路径）；建模路径的 domain 语义
    // 另有 HRLClipp 等细节，未在本轮改动（221 会受 ±2 个案例影响，待专项验证）。
    if (!sobelDomain.empty() && sobelDomain.size() == mag.size())
    {
        cv::Mat outside;
        cv::compare(sobelDomain, 0, outside, cv::CMP_EQ);  // 0/255 掩膜
        gx.setTo(0.f, outside);
        gy.setTo(0.f, outside);
        mag.setTo(0.f, outside);
    }

    cv::Mat edge, thin;
    // HALCON 的 image domain 在阈值/NMS 之后、IPThinning 之前裁剪；
    // alpha 域（PNG 透明区）不参与细化，否则边界渗色会改变轮廓拓扑。
    auto clipDomain = [&](cv::Mat& m) {
        if (!domain.empty() && domain.size() == m.size())
            cv::bitwise_and(m, domain, m);
    };
    // HALCON 顺序：先在 low 上 NMS+细化，再在细化轮廓内做 high→low 滞后。
    // HALCON sub_1823D7100 入口对阈值做钳位（IPMatchShape.c:31547-31558）：
    //   v25 = a8 ? a8 : 1;  v26 = a9 ? a9 : 1;  if (v25 >= v26) v26 = v25;
    // 即低阈值 0 实际按 1 使用。探针（wire, NumLevels=1, MinContrast=0）
    // 实测提取端：NMS 阈值 1 → 阈值区域 1647px → NMS 输出 675 → 细化 654；
    // 若不钳位（按 0），平坦像素（norm=0）也通过 NMS，得到 16985→1513，
    // XLD 链和点表与 HALCON 完全不同。该钳位只属于提取函数本身；auto 参数
    // 估计链（IPThresholdToRL 0x23E6500 等）仍按 0 语义（调用方不传该开关）。
    double lowEff = ep.low, highEff = ep.high;
    if (clampContrast)
    {
        lowEff = ep.low != 0.0 ? ep.low : 1.0;
        highEff = ep.high != 0.0 ? ep.high : 1.0;
        if (lowEff >= highEff)
            highEff = lowEff;
    }
    hv::edgeMaskQuantized(gx, gy, mag, lowEff, lowEff,
                      std::max(lowEff, ep.minContrast), edge);
    clipDomain(edge);
    // HALCON `level+0x48` 全分辨率轮廓点表（stage-2 用；`IPMatchShape.c`
    // 31795-31840 的 a16 分支）：**细化前**的边缘区域逐像素，用
    // sub_1823D9000 求亚像素 t，只保留 |gr·t|≤0.8 且 |gc·t|≤0.8 的点；
    // 记录 x = row−refRow−gr·t，y = col−refCol−gc·t（存成 +0.5 的模型系）。
    // 与评分点表（细化后的 XLD 轮廓点）是两张不同的表。
    if (contourOut)
        emitContourPoints(edge, mag, gx, gy, lowEff, highEff, ep.minSize,
                          refRow, refCol, *contourOut);
    thinMaskDispatch(edge, thin);
    {
        // HALCON 31855-31917：细化区域按 high/min_size 做 8 连通段过滤。
        cv::Mat grown;
        thinHysteresis(thin, mag, lowEff, highEff, grown);
        if (ep.minContrast > lowEff)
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
    if (sbmDebug())
        std::fprintf(stderr, "[dbg] extract: %dx%d edge=%d thin=%d stride=%d\n",
                     img8u.cols, img8u.rows, cv::countNonZero(edge),
                     cv::countNonZero(thin), stride);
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
    // auto min_size 的输入是“未做 min_size 过滤”的细化区域（HALCON v227），
    // 必须在过滤前导出。
    if (thinOut)
        *thinOut = thin.clone();
    filterSmallSegments(thin, ep.minSize);

    stride = std::max(1, stride);
    const int rows = thin.rows, cols = thin.cols;
    // 模型点来自公开的 gen_contours_skeleton_xld 链；填孔/冗余点删除等
    // 预处理在 hv::genContoursSkeletonXld 内部完成（与 HALCON 一致）。
    // 计算一个像素的模型点（HALCON sub_1823D7100 的 a15 评分点表语义，
    // IPMatchShape.c:32251-32274 + 写表处 +0.5）：
    //   v67=(int)xld_x, v68=(int)xld_y（XLD 链像素坐标，x=row/y=col）
    //   (gr,gc,t) = sub_1823D9000(梯度平面, 线性下标)   ← IPGradientSubpixel
    //   XLD 记 x=row-ref-gr*t（仅 |t|<=1.5），写 out40 时再 +0.5
    //   → 相对参考点：pos = (row+0.5-gr*t) - ref
    // 2026-11-15 与 HALCON out40 dump 逐点对拍：亚像素式/方向与
    // sub_1823D9000 输出逐位相同（max|Δt|=0），L0 355/452、L2 70/103 点
    // 逐位一致（旧二次拟合公式只有 168/17）。
    auto emitPixel = [&](int r, int col) {
        ModelPoint p;
        if (scorePointAt(gx, gy, rows, cols, refRow, refCol, r, col, &p))
            out.push_back(p);
    };
    hv::Region thinRegion = hv::Region::fromMask(thin);
    const std::vector<hv::XldCont> chains =
        hv::genContoursSkeletonXld(thinRegion, 1, "filter");
    for (const hv::XldCont& ch : chains)
    {
        const int L = (int)ch.size();
        if (L <= 0)
            continue;
        for (int i = 0; i < L; i += stride)
            emitPixel((int)(ch.y((size_t)i) + 0.5f), (int)(ch.x((size_t)i) + 0.5f));
        if (L % stride != 0)
        {
            const size_t last = (size_t)L - 1;
            emitPixel((int)(ch.y(last) + 0.5f), (int)(ch.x(last) + 0.5f));
        }
    }
    // HALCON sub_1823ED540 / sub_1823ED642：点表填好后先建下标数组 0..n-1，
    // 再用 LCG 做 5n 次交换（种子 0，state = 1664525*state + 1013904223，
    // 下标 = int(state*n / 4294967295)），**最后按下标写槽位**：
    // sub_1823D7100 的写表循环是 `*(float*)(16*perm[k] + base) = point[k]`
    // （IPMatchShape.c:32148-32156），即 out[perm[k]] = emitted[k]。
    // 直接交换点数组得到的是 out[j] = emitted[perm[j]]（逆置换），顺序与
    // HALCON 不同；U.png L2 dump 验证：按槽位语义后 34/40 点同槽，
    // 反置换则 3/40。
    {
        const int n = (int)out.size();
        if (n > 0)
        {
            std::vector<int> perm((size_t)n);
            for (int i = 0; i < n; ++i)
                perm[(size_t)i] = i;
            uint32_t state = 0;
            for (int i = 0; i < 5 * n; ++i)
            {
                const uint32_t v7 = 1664525u * state + 1013904223u;
                state = 1664525u * v7 + 1013904223u;
                const int a = (int)((double)v7 * (double)n / 4294967295.0);
                const int b = (int)((double)state * (double)n / 4294967295.0);
                std::swap(perm[(size_t)a], perm[(size_t)b]);
            }
            std::vector<ModelPoint> shuffled((size_t)n);
            for (int k = 0; k < n; ++k)
                shuffled[(size_t)perm[(size_t)k]] = out[(size_t)k];
            out.swap(shuffled);
        }
    }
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
    // HALCON IPCheckShapeModelParams：最远点移动 2px 的精确圆心角
    //   angleStep = acos(1 - 2/R²)。
    // R² 为 0 时 HALCON 回退 1.0 rad（不是 5°）。
    // 注意：模型头/返回数组**不设** π/16 上限（探针实测小模板 L0=0.4 rad，
    // 大模板粗层 > π/16）；π/16 只限制自检视图偏移的逐层放大。
    if (!(maxRadius > 0))
        return 1.0;
    const double R2 = maxRadius * maxRadius;
    double c = 1.0 - 2.0 / R2;
    c = std::max(-1.0, std::min(1.0, c));
    return std::acos(c);
}

/// HALCON 自动尺度步长：最远点移动 2px 对应的缩放量。
/// 反编译 IPFinishShapeModelSub.analysis.md §3.4：scaleStep = 2 / sqrt(R²)。
double autoScaleStep(double radius)
{
    // HALCON：scaleStep = 2/sqrt(R²)，R²<=0 时回退 0.02；无反编译依据的钳制不保留。
    if (!(radius > 0))
        return 0.02;
    return 2.0 / radius;
}

/// aniso 的行/列自动步长：sqrt(2) / 该方向最大偏移。
double autoAnisoStep(double radius)
{
    // HALCON：anisoStep = sqrt(2)/sqrt(R²)，R²<=0 时回退 0.02。
    if (!(radius > 0))
        return 0.02;
    return 1.4142135623730951 / radius;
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
    // HALCON 的离散个数是 round(range/step)+1，但 ratio 恰好落在 .5 附近时
    // 用**向上**的一半（probe 实测：cap_s090 的 L3 step=0.16、range=0.4，
    // ratio=2.4999999999999996，HALCON 取 n=4（格点 0.8/0.9333/1.0667/1.2）；
    // brake bike 的 L2 同样 ratio≈2.5 → n=4，HALCON 记录里的 scale=0.433333
    // 只有该网格才有）。加 1e-7 的容差复现该“半值向上”，不影响精确整数的
    // ratio（如 cap L0 ratio=20 → n=21）。
    n = (int)std::floor(range / step + 0.5 + 1e-7) + 1;
    if (n < 2)
        n = 2;
    stepEff = range / (n - 1);
}

/// HALCON 第 0 层角度离散 + 网格对齐（IPMatchShape.c:28946-29075）。
///
/// 与尺度离散不同，角度多两步：
///   1. 网格对齐：`off = fmod(start, step)`（负起点用 `fmod+step`），把
///      start/end 一起下移到步长整数倍；
///   2. 对齐后给非整圈补一个采样点；若 extent 因此越过 float(2π)，
///      则提升为整圈：n 退回、step = 2π/n、用**原始**起点按新步长重新
///      对齐、extent 固定 2π。
/// 这正是 create_shape_model(-3.14, 6.28) 得到 start=-π、step=2π/70 的原因。
void halconAngleLevel0(double start, double extent, double step0, double& outStart,
                       double& outExtent, int& outN, double& outStep)
{
    constexpr double kEps = 1.1920928955078125e-7;
    outStart = start;
    outExtent = std::fabs(extent);
    outN = 1;
    outStep = 0.0;
    if (step0 <= kEps || outExtent <= kEps)
        return;

    double s = start;
    double e = start + extent;
    double ext = std::fabs(e - s);
    int n;
    double step;
    if (ext < kTwoPiFloat)
    {
        n = (int)(ext / step0 + 1.5 + kEps); // 含两端
        if (n < 2)
            n = 2;
        step = ext / (double)(n - 1);
    }
    else
    {
        n = (int)(ext / step0 + 0.5 + kEps); // 整圈首尾不重复
        if (n < 2)
            n = 2;
        step = ext / (double)n;
    }

    // 网格对齐（仅第 0 层；上层的步长从名义 step0 继续翻倍，不再对齐）。
    const double origStart = s;
    const double off = (s >= 0.0) ? ((s <= 0.0) ? 0.0 : std::fmod(s, step))
                                  : (std::fmod(s, step) + step);
    if (std::fabs(off - step) >= kEps && std::fabs(off) >= kEps)
    {
        e -= off;
        s -= off;
        ext = e - s;
        if (ext < kTwoPiFloat)
        {
            ++n; // 补一个采样点（范围向上扩一步）
            e += step;
            ext = e - s;
            if (ext >= kTwoPiFloat)
            {
                // 补点后越过整圈：退回 n，按整圈重算步长并对齐原始起点。
                --n;
                step = (2.0 * kPi) / (double)n;
                const double off2 =
                    (origStart >= 0.0)
                        ? ((origStart <= 0.0) ? 0.0 : std::fmod(origStart, step))
                        : (std::fmod(origStart, step) + step);
                if (std::fabs(off2 - step) >= kEps && std::fabs(off2) >= kEps)
                    s = origStart - off2;
                e = s + 2.0 * kPi;
                ext = 2.0 * kPi;
            }
        }
    }
    outStart = s;
    outExtent = ext;
    outN = n;
    outStep = step;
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

/// 复刻 IPEstimateShapeModelLevels（0x23F3C80）的图像版：
///   1. s = min(scaleMin, anisoMin)（anisoMin==0 时只用 scaleMin）；
///      s>1 时 Contrast 除以 s 且 s=1；0.6<s<0.7 线性映射到 [0.6,1]；
///      0.7<=s<=1 直接按 1；s<=0.6 保持。
///   2. 以缩放后的模板建金字塔；逐层在 Contrast low/high 上做
///      NMS→细化→滞后→min_size 过滤，得到该层区域。
///   3. Rgeo = sqrt(pi*Ra*Rb)（L0 区域的等效椭圆）；把第 L 层区域按 2^L
///      放大回 L0，做 chamfer 距离图，在 L0 区域像素上采样，若
///      mean(dt)/Rgeo > 0.1 则第 L 层及更粗层不可用。
/// HALCON 粗层 → L0 的像素中心映射：粗层 (r,c) → L0 (r*f+f/2, c*f+f/2)
/// 的单像素（sub_1823F3C80 里 32 位移位按 mod 32 截断，等价 +f/2）。
/// distanceTransform 的输入语义：前景（粗层区域）置 0，背景置 255。
/// 在 L0 画布之外的点不计数。返回实际落入画布的前景数。
static int upsampleLevelMaskCenters(const cv::Mat& maskL, int level, int W0, int H0,
                                    cv::Mat& src)
{
    src.create(H0, W0, CV_8U);
    src.setTo(255);
    const int f = 1 << level;
    const int off = f >> 1;
    int cnt = 0;
    for (int r = 0; r < maskL.rows; ++r)
    {
        const uchar* pm = maskL.ptr<uchar>(r);
        for (int c = 0; c < maskL.cols; ++c)
            if (pm[c])
            {
                const int rr = r * f + off, cc = c * f + off;
                if (rr >= 0 && rr < H0 && cc >= 0 && cc < W0)
                {
                    src.at<uchar>(rr, cc) = 0;
                    ++cnt;
                }
            }
    }
    return cnt;
}

/// L0 上“背景到最近前景”的 L2 距离：OpenCV 3×3 chamfer（DIST_L2,3 的权重
/// 0.955/1.3696 是近似）。HALCON 的 chamfer 权重尚未逐位校准，这里保持
/// 现有数值行为；校准需要单独的探针。
static void buildLevelDistanceMap(const cv::Mat& src, cv::Mat& dt)
{
    cv::distanceTransform(src, dt, cv::DIST_L2, 3);
}

/// L0 区域点上的距离均值（cv::Point 的 x=col、y=row）。
static double meanDistanceAt(const cv::Mat& dt, const std::vector<cv::Point>& pts)
{
    double sum = 0.0;
    for (const cv::Point& q : pts)
        sum += dt.at<float>(q);
    return sum / (double)pts.size();
}

static int estimateHalconLevelsImage(const cv::Mat& grayRoi, double contrastLow,
                                     double contrastHigh, int minSize, double sRow,
                                     double sCol)
{
    if (!(sRow > 0.0))
        sRow = 1.0;
    if (!(sCol > 0.0))
        sCol = 1.0;
    // 对比度/min_size 的调整用 min(sRow,sCol) 的“等效尺度”；图像本身的
    // 缩放用原始 sRow/sCol（HALCON 的 HomMat2D 在 v18 归一化之前构建）。
    const double sMin = std::min(sRow, sCol);
    double sAdj = sMin;
    double low = contrastLow, high = contrastHigh;
    if (sMin > 1.0)
    {
        low = std::max(1, (int)std::lround(low / sMin));
        high = std::max(1, (int)std::lround(high / sMin));
        sAdj = 1.0;
    }
    else if (sMin < 0.7)
    {
        if (sMin > 0.6)
            sAdj = (sMin - 0.6) / 0.1 * 0.4 + 0.6;
    }
    else
        sAdj = 1.0;

    cv::Mat img = grayRoi;
    if (std::fabs(sRow - 1.0) > 1e-9 || std::fabs(sCol - 1.0) > 1e-9)
    {
        const int w = std::max(1, (int)std::lround(grayRoi.cols * sCol));
        const int h = std::max(1, (int)std::lround(grayRoi.rows * sRow));
        cv::resize(grayRoi, img, cv::Size(w, h), 0, 0, cv::INTER_LINEAR);
    }
    const int N = std::max(1, (int)std::floor(std::log((double)std::min(img.cols, img.rows)) /
                                            std::log(2.0)) - 1);
    std::vector<cv::Mat> pyr = buildPyramid(img, N);
    const int minSizeL = (int)(sAdj * (double)std::max(0, minSize));
    if (sbmDebug())
        std::fprintf(stderr,
                     "[dbg] auto levels est: %dx%d s=(%.4f,%.4f) adj=%.4f contrast=%.1f,%.1f minSize=%d N=%d\n",
                     img.cols, img.rows, sRow, sCol, sAdj, low, high, minSizeL, N);
    std::vector<cv::Mat> masks(N);
    int usable = N;
    EdgeParams ep;
    ep.low = low;
    ep.high = high;
    ep.minContrast = 0;     // IPEstimateShapeModelLevels 不消费 MinContrast
    for (int l = 0; l < N; ++l)
    {
        // IPThresholdToRL 每层把 min_size 右移一位（v26 >>= 1）。
        ep.minSize = minSizeL >> l;
        std::vector<ModelPoint> tmp;
        // IPThresholdToRL 先 HRLClipp(region,1,1,H-2,W-2)，最外一圈不参与
        // 阈值/细化（HALCON IPMatchShape.c:36981）。
        cv::Mat dom(pyr[l].size(), CV_8U, cv::Scalar(255));
        if (pyr[l].rows > 2 && pyr[l].cols > 2)
        {
            dom.row(0).setTo(0);
            dom.row(pyr[l].rows - 1).setTo(0);
            dom.col(0).setTo(0);
            dom.col(pyr[l].cols - 1).setTo(0);
        }
        extractEdgesHalcon(pyr[l], ep, 1, tmp, nullptr, dom, &masks[l]);
        if (sbmDebug())
            std::fprintf(stderr, "[dbg] auto level L=%d area=%d\n", l,
                         cv::countNonZero(masks[l]));
        if (cv::countNonZero(masks[l]) < 4)
        {
            usable = l;
            masks.resize(std::max(0, l));
            break;
        }
    }
    if (usable <= 1)
        return std::max(1, usable);

    // L0 区域像素与等效椭圆轴（HALCON HRLEllipseAxis 公式）。
    std::vector<cv::Point> p0;
    double mr = 0, mc = 0;
    for (int r = 0; r < masks[0].rows; ++r)
    {
        const uchar* pm = masks[0].ptr<uchar>(r);
        for (int c = 0; c < masks[0].cols; ++c)
            if (pm[c])
            {
                p0.push_back(cv::Point(c, r));
                mr += r;
                mc += c;
            }
    }
    if ((int)p0.size() < 4)
        return std::max(1, usable);
    const double inv = 1.0 / (double)p0.size();
    mr *= inv;
    mc *= inv;
    double m20 = 0, m02 = 0, m11 = 0;
    for (const cv::Point& q : p0)
    {
        const double dr = q.y - mr, dc = q.x - mc;
        m20 += dr * dr;
        m02 += dc * dc;
        m11 += dr * dc;
    }
    m20 *= inv;
    m02 *= inv;
    m11 *= inv;
    const double disc =
        std::sqrt(std::max(0.0, 4.0 * m11 * m11 + (m20 - m02) * (m20 - m02)));
    const double Ra = std::sqrt(std::max(0.0, 2.0 * (m20 + m02 + disc)));
    const double Rb = std::sqrt(std::max(0.0, 2.0 * (m20 + m02 - disc)));
    const double Rgeo = std::sqrt(kPi * Ra * Rb);
    if (!(Rgeo > 1e-9))
        return usable;

    const int W0 = masks[0].cols, H0 = masks[0].rows;
    for (int L = 1; L < usable; ++L)
    {
        cv::Mat src;
        const int cnt = upsampleLevelMaskCenters(masks[L], L, W0, H0, src);
        if (cnt < 4)
            return L;
        cv::Mat dt;
        buildLevelDistanceMap(src, dt);
        const double meanDt = meanDistanceAt(dt, p0);
        if (sbmDebug())
            std::fprintf(stderr,
                         "[dbg] auto level L=%d mask=%d Rgeo=%.3f meanDt=%.4f crit=%.4f\n",
                         L, cnt, Rgeo, meanDt, meanDt / Rgeo);
        if (meanDt / Rgeo > 0.1)
            return L;
    }
    return usable;
}

/// 每层区域半径（HALCON IPCheckShapeModelParams，IPMatchShape.c:36317-36343）：
/// R_l = 该层建模细化区域像素到取整层中心的最大距离；行/列方向各自取最大
/// 偏移供 aniso 行/列 auto 步长使用。auto 步长逐层独立，不是从第 0 层按
/// 2× 递推：探针 dump 的 angleStepOut/scaleStepOut 每层分别等于
/// acos(1-2/R_l²)、2/R_l（aniso 为 √2/行|列半径）。第 0 层与既有
/// maxRadius/regionRowR/regionColR 严格同源。
static void computeLevelRadii(const std::vector<cv::Mat>& levelThin,
                              double originRow, double originCol, int nLevels,
                              double maxRadius, double regionRowR, double regionColR,
                              std::vector<double>& radiusL,
                              std::vector<double>& rowRadiusL,
                              std::vector<double>& colRadiusL)
{
    radiusL.assign((size_t)nLevels, 0.0);
    rowRadiusL.assign((size_t)nLevels, 0.0);
    colRadiusL.assign((size_t)nLevels, 0.0);
    for (int l = 0; l < nLevels; ++l)
    {
        if (l >= (int)levelThin.size() || levelThin[l].empty())
            continue;
        const double lvlScale = 1.0 / (double)(1 << l);
        const double orgR = (originRow + 0.5) * lvlScale - 0.5;
        const double orgC = (originCol + 0.5) * lvlScale - 0.5;
        const double cy = (double)(int)(orgR >= 0.0 ? orgR + 0.5 : orgR - 0.5);
        const double cx = (double)(int)(orgC >= 0.0 ? orgC + 0.5 : orgC - 0.5);
        double maxR2 = 0.0, maxDr2 = 0.0, maxDc2 = 0.0;
        const cv::Mat& th = levelThin[l];
        for (int r = 0; r < th.rows; ++r)
        {
            const uchar* pr = th.ptr<uchar>(r);
            const double dr = (double)r - cy;
            const double dr2 = dr * dr;
            for (int c = 0; c < th.cols; ++c)
                if (pr[c])
                {
                    const double dc = (double)c - cx;
                    maxR2 = std::max(maxR2, dr2 + dc * dc);
                    maxDr2 = std::max(maxDr2, dr2);
                    maxDc2 = std::max(maxDc2, dc * dc);
                }
        }
        radiusL[l] = std::sqrt(maxR2);
        rowRadiusL[l] = std::sqrt(maxDr2);
        colRadiusL[l] = std::sqrt(maxDc2);
    }
    if (nLevels > 0)
    {
        radiusL[0] = maxRadius;
        rowRadiusL[0] = regionRowR;
        colRadiusL[0] = regionColR;
    }
}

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
    // HALCON 的 get_shape_model_origin 约定：(width-1)/2。
    model.originCol = roi.x + (roi.width - 1) * 0.5;
    model.originRow = roi.y + (roi.height - 1) * 0.5;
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
    // HALCON 的模型点提取直接用**原始图**的 Sobel：IPGauss 只用于 auto
    // Contrast 的阈值估计（sub_1823EDC80），不进模型点。实测 HALCON 的模型
    // 在 Contrast high 恰为“原始 |grad| 最大值/4 +1”处失效，即模型梯度
    // 没有任何预平滑。
    constexpr bool halconModel = true;
    std::vector<cv::Mat> pyr = buildPyramid(gray, levels);
    // Optimization='auto'：HALCON 先按 stride=1 提取最细层轮廓，再按细化
    // 轮廓区域的面积决定点缩减档位（IPCheckShapeModelParams，
    // IPMatchShape.c:36829-36848）：
    //   area <= 1400 → none(1)，<= 2100 → low(2)，
    //   <= 2800 → medium(3)，else → high(4)。
    // 这里 L0 先按 stride 1 提取，拿到面积后若需要缩减则重提 L0，
    // 高层沿用同一 stride（与 IPFinishShapeModel 的逐层点缩减一致）。
    const bool autoOptimization =
        (params.optimization.empty() || params.optimization == "auto");
    int cell = autoOptimization ? 1 : optimizationCell(params.optimization);
    // HALCON 的 MinContrast 与 Contrast 是两个独立参数：
    //   MinContrast('auto') = round(2.5 × 噪声 σ)（IPCheckShapeModelParams，
    //   IPMatchShape.c:35902），其中 σ 由 IPEstimateNoise 得到：
    //   首选 mode 0（'foerstner'），失败才用 mode 1（'immerkaer'）；
    //   σ0==0 时取第二输出（区域上的 Immerkær）。两者都失败 σ=-1。
    //   噪声在模板 bbox（create_shape_model 内部裁剪后的图）上估计，
    //   不是整幅原始图，也不受 alpha 域限制。
    //   当 Contrast 是显式值（或 MinContrast='auto'）时再钳到 contrastLow：
    //   minContrast = min(minContrast, contrastLow)。
    // （旧实现把 MinContrast 绑定成 contrastLow/4，手动调高 Contrast 会把
    // 搜索侧 MinContrast 一起抬高，已删除。）
    // contrastAuto=true 且阈值全为 0 才是 HALCON 的 Contrast='auto'；
    // 显式传 0（contrastAuto=false）是字面零阈值（实测 HALCON：lo=hi=0，
    // 所有梯度像素参与，auto Optimization 随后降采样）。
    const bool contrastGiven = !params.contrastAuto || params.contrastLow > 0 ||
                               params.contrastHigh > 0;
    // minContrast < 0 = auto；>= 0 = 字面值（0 就是 0，与 HALCON 的数值参数一致）。
    const bool minContrastAuto = (params.minContrast < 0);
    double autoMinContrastValue = 0.0;
    if (minContrastAuto)
    {
        const HalconNoiseEstimate ne = estimateNoiseHalcon(gray(roi));
        const double noise = ne.ok ? ne.sigma : -1.0;  // 失败时 HALCON 记 -1
        autoMinContrastValue = std::round(2.5 * std::max(noise, 1.0));
    }

    // 把 ROI mask 放回整幅模板坐标，再逐层缩放，用于过滤每层的边缘点。
    cv::Mat maskFull0 = cv::Mat::zeros(gray.size(), CV_8U);
    roiMask.toMat().copyTo(maskFull0(roi));
    TemplateMask maskFull = TemplateMask::fromMat(maskFull0);
    std::vector<TemplateMask> levelMasks(levels);
    for (int l = 0; l < levels; ++l)
        levelMasks[l] = downsampleMaskCoverage(maskFull, pyr[l].cols, pyr[l].rows);
    const bool maskIsFull = roiMask.full();

    std::vector<ModelLevel> modelLevels(levels);
    // 每层边缘提取参数（自检要用同一套 Contrast/min_size 对变换图重提取）。
    std::vector<EdgeParams> levelEps(levels);
    // 每层建模侧的细化区域（sub_1823E6500 的 v217，即自检变换的输入 region）。
    std::vector<cv::Mat> levelThin(levels);
    double maxRadius = 0;
    // 第 0 层区域像素到取整原点的行/列向最大偏移（auto ScaleStep/AnisoStep 同源）。
    double regionRowR = 0, regionColR = 0;

    // HALCON auto Contrast（sub_1823EDC80 逐行复刻）：只算一次，阈值直接
    // 使用（梯度已按 HALCON 的 1/4 归一化）。
    bool haReady = false;
    EdgeParams haParams;

    // HALCON Contrast 元组第三项 min_size：显式值直接用；Contrast='auto' 时
    // 由 IPCheckShapeModelParams 在 L0 细化区域上按 3% 面积分位估计
    // （sub_1823F3820）。Contrast 显式且未给第三项时保持 0（不过滤）。
    int minSizeBase = 0;
    bool minSizeReady = false;

    for (int l = 0; l < levels; ++l)
    {
        cv::Mat levelImg = pyr[l];

        EdgeParams ep;
        if (contrastGiven)
        {
            // HALCON 的 Contrast 只有 1 个数值时，上下阈值都等于该值
            // （实测 create_shape_model(...,30,...) -> lo=hi=30；
            //   双值元组 [low,high] 才分别使用）。旧实现把单值拆成
            //   high=v、low=v/2，会让点数明显多于 HALCON。
            ep.high = params.contrastHigh > 0 ? params.contrastHigh : params.contrastLow;
            ep.low = params.contrastLow > 0 ? params.contrastLow : ep.high;
        }
        else
        {
            if (!haReady)
            {
                // HALCON 的候选函数收到的是已解析的 MinContrast（auto 时即
                // 2.5·噪声），探针实测 U.png：minContrast=129。
                // 字面 0 就传 0：低阈值细化可以扫到 t=0（dump 实测
                // create_shape_model(...,MinContrast=0) 的 wire 得 lo=0；
                // 此前这里把下限夹到 1，wire 得 lo=1，并连带把 min_size
                // 估成 5、auto Optimization 选成 stride 1，与 HALCON 的
                // 4 / stride 2 / 436 点不符）。
                const double mcHint = minContrastAuto ? autoMinContrastValue
                                                      : std::max(0.0, params.minContrast);
                const double tac0 = nowMs();
                const HalconAutoContrast ac =
                    acEstimate(gray, (int)mcHint, maskFull0);
                if (sbmDebug())
                    std::fprintf(stderr, "[dbg] acEstimate total %.1f ms\n",
                                 nowMs() - tac0);
                if (!ac.ok)
                    throw std::runtime_error(
                        "shapeMatch: auto Contrast failed (template has no gradient)");
                haParams.low = ac.low;
                haParams.high = ac.high;
                haReady = true;
            }
            ep = haParams;
        }
        // HALCON（IPFinishShapeModelSub.clean.c: EstimateMinContrast /
        // IPMatchShape.c:35972 之后）：
        //   if (contrastGiven || minContrastAuto)
        //       minContrast = min(minContrast, contrastLow);
        // 即 Contrast 显式给出时，字面 MinContrast 也要钳到 contrastLow；
        // 只有 Contrast='auto' 且 MinContrast 字面值时不钳。
        // （旧实现只在 auto 分支钳位，与注释和反编译都不一致；
        //   auto 时 autoMinContrastValue 恒 >= 3，原 ep.low*0.25 兜底不可达。）
        ep.minContrast = minContrastAuto ? autoMinContrastValue : params.minContrast;
        if (contrastGiven || minContrastAuto)
            ep.minContrast = std::min(ep.minContrast, ep.low);

        std::vector<ModelPoint> pts;
        // 非全幅 ROI 时把 alpha/ROI 域传到细化前裁剪（HALCON 的
        // image domain 语义）。全幅 mask 不传，保持原来的快速路径。
        const cv::Mat levelDomain = maskIsFull ? cv::Mat() : levelMasks[l].toMat();
        if (!minSizeReady)
        {
            if (params.minSize >= 0)
                minSizeBase = params.minSize;
            else if (!contrastGiven)
            {
                // 先取未过滤的 L0 细化区域（HALCON v227），再估计 min_size。
                EdgeParams ep0 = ep;
                ep0.minSize = 0;
                std::vector<ModelPoint> tmpPts;
                cv::Mat thinL0;
                extractEdgesHalcon(levelImg, ep0, 1, tmpPts, nullptr, levelDomain,
                                   &thinL0);
                minSizeBase = autoMinSizeFromThin(thinL0);
            }
            else
                minSizeBase = 0;   // 显式 Contrast 且未给 min_size：HALCON 不过滤
            minSizeReady = true;
            model.minSizeUsed = minSizeBase;
        }
        ep.minSize = minSizeBase > 0 ? (minSizeBase >> l) : 0;
        levelEps[l] = ep;
        int thinArea = 0;
        cv::Mat thinL0; // 仅第 0 层用于 auto 步长的区域半径（HALCON 的 RL）
        // HALCON 的参考点 = ROI 中心（level 0 坐标）；该层轮廓点表的参考
        // v37 = (ref+0.5)/2^l − 0.5（sub_1823D7100 的 a5/a6 语义）。
        std::vector<ModelPoint> contourPts;
        const double refScale = 1.0 / (double)(1 << l);
        const double refRowL = (model.originRow + 0.5) * refScale - 0.5;
        const double refColL = (model.originCol + 0.5) * refScale - 0.5;
        // 第一遍：**不钳位**阈值——对应 HALCON 的参数估计链
        // （IPThresholdToRL 0x23E6500 / auto min_size / auto 步长 /
        // 0.85 自检的视图区域），wire L0 的细化区域 = 1513px。
        {
            std::vector<ModelPoint> scratchPts;
            extractEdgesHalcon(levelImg, ep, cell, scratchPts, &thinArea, levelDomain,
                               &levelThin[l], nullptr, refRowL, refColL);
            if (l == 0)
                thinL0 = levelThin[0];
        }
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
                cell = autoStride;
        }
        // 第二遍：按 sub_1823D7100 的阈值钳位（0→1、high>=low）提取
        // 模型评分点与 stage-2 轮廓点表。wire L0 实测：NMS 675px →
        // 细化 654px → XLD 链；不钳位会把 1.6 万平坦像素带进点表。
        pts.clear();
        contourPts.clear();
        extractEdgesHalcon(levelImg, ep, cell, pts, nullptr, levelDomain, nullptr,
                           &contourPts, refRowL, refColL, cv::Mat(), /*clampContrast=*/true);
        if (l == 0)
        {
            model.contrastLowUsed = ep.low;
            model.contrastHighUsed = ep.high;
            model.minContrastUsed = ep.minContrast;
        }

        // HALCON 没有“弱纹理只留强边”这一步：auto Contrast 已经决定阈值，
        // 模型点直接使用阈值以上的细化轮廓。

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
            // HALCON 的层坐标原点：(centerRow+0.5)/2^l - 0.5
            const double orgR = (model.originRow + 0.5) * scale - 0.5;
            const double orgC = (model.originCol + 0.5) * scale - 0.5;
            q.row = (float)(p.row - orgR);
            q.col = (float)(p.col - orgC);
            q.dRow = p.dRow;
            q.dCol = p.dCol;
            q.mag = p.mag;
            kept.push_back(q);
        }

        if (sbmDebug())
            std::fprintf(stderr, "[dbg] L%d raw=%zu kept=%zu maskArea=%d\n", l, pts.size(),
                         kept.size(), levelMasks[l].area);
        if (l == 0 && !thinL0.empty())
        {
            // HALCON 的 auto angleStep 用第 0 层**区域**（阈值+NMS+IPThinning
            // 后的 RL）像素到模型原点的最大平方距离，不是最终模型点：
            // 模型点经 +0.5/亚像素拟合会略微越界（sq200: 27.87 vs 27.58），
            // razors_model2 的 R²=481 → step=0.091223778，与
            // get_shape_model_params 逐位一致。
            // 中心按反编译的取整语义（IPMatchShape.c:36247-36259）：
            // cx=(center+0.5)/2^l-0.5 后四舍五入到整数（负数远离零）。
            const double cyD = model.originRow;
            const double cxD = model.originCol;
            const double cy = (double)(int)(cyD >= 0.0 ? cyD + 0.5 : cyD - 0.5);
            const double cx = (double)(int)(cxD >= 0.0 ? cxD + 0.5 : cxD - 0.5);
            double maxR2 = 0.0, maxDr2 = 0.0, maxDc2 = 0.0;
            for (int r = 0; r < thinL0.rows; ++r)
            {
                const uchar* pr = thinL0.ptr<uchar>(r);
                const double dr = (double)r - cy;
                const double dr2 = dr * dr;
                for (int c = 0; c < thinL0.cols; ++c)
                    if (pr[c])
                    {
                        const double dc = (double)c - cx;
                        maxR2 = std::max(maxR2, dr2 + dc * dc);
                        maxDr2 = std::max(maxDr2, dr2);
                        maxDc2 = std::max(maxDc2, dc * dc);
                    }
            }
            maxRadius = std::sqrt(maxR2);
            regionRowR = std::sqrt(maxDr2);
            regionColR = std::sqrt(maxDc2);
        }
        modelLevels[l].level = l;
        modelLevels[l].points.swap(kept);
        modelLevels[l].contourPoints.swap(contourPts);
    }

    // HALCON auto NumLevels：IPEstimateShapeModelLevels（0x23F3C80）的距离
    // 变换判据；无回退开关（非 HALCON 的 floor(log2)-2 路径已删除）。
    {
        double sRow = 1.0, sCol = 1.0;
        if (scaleKind == kScaleUniform)
            sRow = sCol = params.scaleMin;
        else if (scaleKind == kScaleAniso)
        {
            sRow = params.scaleRowMin;
            sCol = params.scaleColMin != 0.0 ? params.scaleColMin
                                             : params.scaleRowMin;
        }
        const int est = estimateHalconLevelsImage(
            gray(roi), model.contrastLowUsed, model.contrastHighUsed, minSizeBase,
            sRow, sCol);
        if (sbmDebug())
            std::fprintf(stderr, "[dbg] auto levels: %d -> %d\n",
                         (int)modelLevels.size(), est);
        if (est >= 1 && est < (int)modelLevels.size())
            modelLevels.resize(est);
        levels = (int)modelLevels.size();
    }

    // 高层点数太少时直接砍掉。HALCON IPFinishShapeModelSub 的截断阈值是
    // 4（无预生成时看该层点数 <4）；本实现历史上用 8，属于已知的
    // 非 HALCON 经验项（顶层 7 点时分数面太糙，实测 9 张测试图 5 张漏检）。
    // 该规则早于本轮 scaled/min_size 改造，保留以避免无关回归。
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

    const int nLevels = (int)model.levels.size();

    // --- 每层区域半径（HALCON IPCheckShapeModelParams）
    std::vector<double> radiusL, rowRadiusL, colRadiusL;
    computeLevelRadii(levelThin, model.originRow, model.originCol, nLevels,
                      maxRadius, regionRowR, regionColR, radiusL, rowRadiusL,
                      colRadiusL);

    // --- 尺度/角度：先算各层 auto 原始步长；HALCON 的 0.85 自检可能把整轴
    //     减半，减半后再做"1.0 落在网格上"与第 0 层角度网格对齐/整圈提升。
    const bool scaleAuto = (scaleKind == kScaleUniform) && params.scaleStep <= 0;
    const bool anisoRowAuto = (scaleKind == kScaleAniso) && params.scaleRowStep <= 0;
    const bool anisoColAuto = (scaleKind == kScaleAniso) && params.scaleColStep <= 0;
    const bool angleAuto = params.angleStep <= 0;

    std::vector<double> angleAutoL(nLevels, 1.0), scaleAutoL(nLevels, 0.02),
        anisoAutoL(nLevels, 0.02);
    for (int l = 0; l < nLevels; ++l)
    {
        angleAutoL[l] = autoAngleStep(radiusL[l]);
        if (scaleKind == kScaleUniform)
            scaleAutoL[l] = autoScaleStep(radiusL[l]);
        else if (scaleKind == kScaleAniso)
        {
            scaleAutoL[l] = autoAnisoStep(rowRadiusL[l]);
            anisoAutoL[l] = autoAnisoStep(colRadiusL[l]);
        }
    }

    if (sbmDebug())
        for (int l = 0; l < nLevels; ++l)
            std::fprintf(stderr,
                         "[dbg] auto lvl %d R=%.6f rowR=%.6f colR=%.6f "
                         "ang=%.9f scl=%.9f ani=%.9f\n",
                         l, radiusL[l], rowRadiusL[l], colRadiusL[l], angleAutoL[l],
                         scaleAutoL[l], anisoAutoL[l]);

    double scaleStep0 = 0.0, anisoStep0 = 0.0;
    if (scaleKind == kScaleUniform)
        scaleStep0 = scaleAuto ? scaleAutoL[0] : params.scaleStep;
    else if (scaleKind == kScaleAniso)
    {
        scaleStep0 = anisoRowAuto ? scaleAutoL[0] : params.scaleRowStep;
        anisoStep0 = anisoColAuto ? anisoAutoL[0] : params.scaleColStep;
    }
    // HALCON 返回的 auto 角度步长数组本身没有 π/16 上限（小模板的 L0 可达
    // 0.4 rad，探针实测），π/16 只约束自检**视图偏移**的逐层放大。
    double step0 = angleAuto ? angleAutoL[0] : params.angleStep;

    // --- HALCON sub_1823E7D60 的 auto AngleStep 0.85 自检 ------------------
    // 语义（反编译 37607-39414 + 探针 oracle）：
    //  · 每层用 v365[0]=step0/2、v365[L]=min(π/16, 2·v365[L-1]) 的 ±偏移；
    //  · 模板层图按 R(±δ)（绕取整原点）做仿射变换（IPImageTransform，双线性）；
    //  · 视图 region = 该层建模细化区域（sub_1823E6500 的 v217）：区域画成
    //    0/255 位图 → 同一仿射变换 → 阈值 128 回 RL（HRLRegionTransform）；
    //  · 对变换图在视图 region 内重走 Sobel→阈值/NMS→细化→滞后，得到视图
    //    边缘像素；在同像素比较变换图与原图的单位梯度，取带符号 cos 均值
    //    （分母=像素数，MinContrast 以下贡献 0；0 像素视图 = NaN，不触发）；
    //  · 任一层任一方向 <0.85 → 整个 auto 角度步长数组**所有层** ×0.5。
    // oracle（25 模板 + U/1113，共 27 个普通模型）：仅 brake/wire/U/1113
    // 减半，其余 23 个不减半；本实现逐项一致，减半后的 step0 与 HALCON 的
    // angleStepOut[0] 逐位相同（U 0.036353625、1113 0.033870749 等）。
    // 区域位图变换的行向 +0.25px 相位对应 RL 位图裁剪/端点语义（见 GAP 第四十七轮）。
    // 注意：scale/aniso 两轴的同一自检尚未闭环（GAP 第四十七轮/探针复核），
    // 未启用——两轴保持未减半，模型网格与 HALCON 的差异见文档。
    if (angleAuto && !model.levels.empty())
    {
        const int nl = (int)model.levels.size();
        const double mcInt = (double)(int)model.minContrastUsed;
        const float mc2 = (mcInt > 0) ? (float)(mcInt * mcInt) : 0.f;
        // 变换图 + 视图 region 重提取 → 与原图同像素单位梯度的带符号 cos 均值。
        auto scorePose = [&](int l, const cv::Mat& M, const cv::Mat& gxo,
                             const cv::Mat& gyo) -> float {
            cv::Mat warped;
            cv::warpAffine(pyr[l], warped, M, pyr[l].size(), cv::INTER_LINEAR,
                           cv::BORDER_REPLICATE);
            cv::Mat dom;
            levelThin[l].convertTo(dom, CV_8U, 255.0);
            cv::Mat Mm = M.clone();
            Mm.at<double>(1, 2) += 0.25;  // RL 位图的行向相位（oracle 标定）
            cv::Mat wf, wdom;
            cv::warpAffine(dom, wf, Mm, dom.size(), cv::INTER_LINEAR,
                           cv::BORDER_CONSTANT, cv::Scalar(0));
            cv::compare(wf, 127.0, wdom, cv::CMP_GT);
            EdgeParams ep2 = levelEps[l];
            ep2.minSize = 0;
            ep2.minContrast = 0;
            std::vector<ModelPoint> tmp;
            cv::Mat thin;
            extractEdgesHalcon(warped, ep2, 1, tmp, nullptr, wdom, &thin);
            filterSmallSegments(thin, levelEps[l].minSize);
            cv::Mat gxw, gyw;
            sobelBoth(warped, gxw, gyw, true);
            double sum = 0.0;
            int cnt = 0;
            for (int r = 0; r < thin.rows; ++r)
            {
                const uchar* pt = thin.ptr<uchar>(r);
                const float* ax = gxw.ptr<float>(r);
                const float* ay = gyw.ptr<float>(r);
                const float* bx = gxo.ptr<float>(r);
                const float* by = gyo.ptr<float>(r);
                for (int c = 0; c < thin.cols; ++c)
                {
                    if (!pt[c])
                        continue;
                    ++cnt;
                    const float m2w = ax[c] * ax[c] + ay[c] * ay[c];
                    const float m2o = bx[c] * bx[c] + by[c] * by[c];
                    if (m2w > mc2 && m2o > mc2)
                        sum += ((double)ax[c] * bx[c] + (double)ay[c] * by[c]) /
                               std::sqrt((double)m2w * m2o);
                }
            }
            if (sbmDebug())
                std::fprintf(stderr, "[dbg] selfcheck view L%d n=%d score=%.5f\n", l, cnt,
                             cnt ? (float)(sum / cnt) : 0.f);
            return cnt ? (float)(sum / cnt) : std::numeric_limits<float>::quiet_NaN();
        };
        double offA = angleAutoL[0] * 0.5;
        bool badA = false;
        for (int l = 0; l < nl; ++l)
        {
            const double lvlScale = 1.0 / (double)(1 << l);
            const double orgR = (model.originRow + 0.5) * lvlScale - 0.5;
            const double orgC = (model.originCol + 0.5) * lvlScale - 0.5;
            const int r0 = (int)(orgR >= 0.0 ? orgR + 0.5 : orgR - 0.5);
            const int c0 = (int)(orgC >= 0.0 ? orgC + 0.5 : orgC - 0.5);
            if (l >= (int)levelThin.size() || levelThin[l].empty())
            {
                offA = std::min(kPi / 16.0, 2.0 * offA);
                continue;
            }
            cv::Mat gxo, gyo;
            sobelBoth(pyr[l], gxo, gyo, true);
            const cv::Mat mL = cv::getRotationMatrix2D(cv::Point2f((float)c0, (float)r0),
                                                       -offA * 180.0 / kPi, 1.0);
            const cv::Mat mR = cv::getRotationMatrix2D(cv::Point2f((float)c0, (float)r0),
                                                       +offA * 180.0 / kPi, 1.0);
            const float aL = scorePose(l, mL, gxo, gyo);
            const float aR = scorePose(l, mR, gxo, gyo);
            if (aL < 0.85f || aR < 0.85f)
                badA = true;
            if (sbmDebug())
                std::fprintf(stderr, "[dbg] selfcheck L%d ang=%.4f/%.4f\n", l, aL, aR);
            offA = std::min(kPi / 16.0, 2.0 * offA);
        }
        if (badA)
            for (double& s : angleAutoL)
                s *= 0.5;
        step0 = angleAutoL[0];
        if (sbmDebug())
            std::fprintf(stderr, "[dbg] selfcheck halve angle=%d step0=%.9f\n",
                         (int)badA, step0);
    }

    // --- scale/aniso 轴的 auto 步长 0.85 自检（sub_1823E7D60 语义）---------
    // 视图 = 该层图像按 scale/aniso 偏移绕取整层中心做 IPBImageTransform
    // （抗混叠核：n=trunc(1/s+0.995)，n>1 为 n×n 子样本逐点取整平均）。
    // 区域：V = 变换后的图像矩形；R_t = HRLRegionTransform(该层 pyramid
    // region=图像域，PNG alpha 即 domain)；阈值域 = erode(V,3)∩R_t；
    // Sobel 域 = erode(V,3)∩dilate(R_t,2r+1)，norm 只在 Sobel 域内有效。
    // 记录 = 阈值(a9)/NMS/细化/段滞后(a10)/段面积≥a11（a11=level-0
    // min_size）；分数 = Σ(u·g)/|g| ÷ 记录数，中心平面按图像内缩 1 判有效。
    // 任一层任一方向 <0.85 → 该轴 auto 步长数组所有层 ×0.5。
    // 25 模板 scaled/aniso 决策审计均 25/25（见 GAP 第五十二/五十三轮）。
    if ((scaleAuto || anisoRowAuto || anisoColAuto) && !model.levels.empty())
    {
        const int nl = (int)model.levels.size();
        const double mcInt = (double)(int)model.minContrastUsed;
        const float mc2 = (mcInt > 0) ? (float)(mcInt * mcInt) : 0.f;
        // 精确简单路径变换：返回变换图与“已写出”掩膜（1=有效源采样）。
        // HALCON IPBImageTransform 的抗混叠路径（反汇编 sub_1815286C0 +
        // 探针 dst 逐像素验证）：逆矩阵列范数 n=max(1,trunc(norm+0.995))，
        // 上限 10；n=1 走简单双线性；n>1 时在目标像素内取 (i+0.5)/n-0.5 的
        // n×n 个子样本，每个子样本按简单路径双线性求值并 (int)(v+0.5) 取整，
        // 最后 (Σ+N/2)/N 整数平均。pcb L0 scale- 视图与 HALCON dst 98% 像素
        // 完全一致、最大差 1（纯双线性最大差 6）。
        auto exactWarp = [](const cv::Mat& src, const cv::Mat& M, cv::Size dsize,
                            cv::Mat& mask) -> cv::Mat {
            cv::Mat out(dsize, CV_8U, cv::Scalar(0));
            mask = cv::Mat(dsize, CV_8U, cv::Scalar(0));
            cv::Mat Mi;
            cv::invertAffineTransform(M, Mi);
            const double a00 = Mi.at<double>(0, 0), a01 = Mi.at<double>(0, 1),
                         a02 = Mi.at<double>(0, 2);
            const double a10 = Mi.at<double>(1, 0), a11 = Mi.at<double>(1, 1),
                         a12 = Mi.at<double>(1, 2);
            // 像素中心约定：源坐标 = A_inv·(dst + 0.5) + t_inv − 0.5
            const double cx = 0.5 * (a00 + a01) - 0.5;
            const double cy = 0.5 * (a10 + a11) - 0.5;
            const int W = src.cols, H = src.rows;
            const double nColD = std::sqrt(a00 * a00 + a10 * a10);
            const double nRowD = std::sqrt(a01 * a01 + a11 * a11);
            int nCol = (int)(nColD + 0.995);
            int nRow = (int)(nRowD + 0.995);
            nCol = std::max(1, std::min(10, nCol));
            nRow = std::max(1, std::min(10, nRow));
            // 单个子样本：scalar worker（sub_18151F420）的双线性语义。
            auto tapValue = [&](double sx, double sy) -> int {
                const int xi = (int)sx, yi = (int)sy;  // trunc toward zero
                double fx = sx - (double)xi, fy = sy - (double)yi;
                if (sx < 0.0) fx = sx + 1.0 - (double)xi;
                if (sy < 0.0) fy = sy + 1.0 - (double)yi;
                int x0 = (sx >= 0.5) ? xi : 0;
                if (sx >= (double)W) x0 = W - 1;
                int x1 = (sx >= 0.0) ? xi + 1 : 0;
                if (sx >= (double)(W - 1)) x1 = W - 1;
                int y0 = (sy >= 0.5) ? yi : 0;
                if (sy >= (double)H) y0 = H - 1;
                int y1 = (sy >= 0.0) ? yi + 1 : 0;
                if (sy >= (double)(H - 1)) y1 = H - 1;
                x0 = std::max(0, std::min(W - 1, x0));
                x1 = std::max(0, std::min(W - 1, x1));
                y0 = std::max(0, std::min(H - 1, y0));
                y1 = std::max(0, std::min(H - 1, y1));
                const double p00 = src.at<uchar>(y0, x0);
                const double p01 = src.at<uchar>(y0, x1);
                const double p10 = src.at<uchar>(y1, x0);
                const double p11 = src.at<uchar>(y1, x1);
                const double v0 = p00 + (p01 - p00) * fx;
                const double v1 = p10 + (p11 - p10) * fx;
                return (int)(v0 + (v1 - v0) * fy + 0.5);
            };
            for (int y = 0; y < dsize.height; ++y)
            {
                uchar* po = out.ptr<uchar>(y);
                uchar* pm = mask.ptr<uchar>(y);
                for (int x = 0; x < dsize.width; ++x)
                {
                    const double sx = a00 * x + a01 * y + a02 + cx;
                    const double sy = a10 * x + a11 * y + a12 + cy;
                    // V/R_t 规则（探针 R_t dump 验证）：目标像素中心逆映射后
                    // 落在源矩形外扩半像素内即属于变换写出的区域（面积覆盖，
                    // pcb 旋转视图 35803 像素仅差 1 个边界点）。
                    if (sx < -0.5 || sy < -0.5 || sx > W - 0.5 || sy > H - 0.5)
                        continue;
                    if (nCol == 1 && nRow == 1)
                    {
                        po[x] = (uchar)tapValue(sx, sy);
                    }
                    else
                    {
                        int sum = 0;
                        for (int j = 0; j < nRow; ++j)
                        {
                            const double dy = (j + 0.5) / nRow - 0.5;
                            for (int i = 0; i < nCol; ++i)
                            {
                                const double dx = (i + 0.5) / nCol - 0.5;
                                sum += tapValue(sx + a00 * dx + a01 * dy,
                                                sy + a10 * dx + a11 * dy);
                            }
                        }
                        const int N = nCol * nRow;
                        po[x] = (uchar)((sum + N / 2) / N);
                    }
                    pm[x] = 1;
                }
            }
            return out;
        };
        auto scorePose = [&](int l, const cv::Mat& M, const cv::Mat& gxo,
                             const cv::Mat& gyo) -> float {
            const int rows = pyr[l].rows, cols = pyr[l].cols;
            int pad = (int)std::ceil(std::fabs(M.at<double>(0, 0) - 1.0) * (rows + cols)) + 4;
            pad = std::max(pad, 24);
            cv::Mat Mp = M.clone();
            Mp.at<double>(0, 2) += pad;
            Mp.at<double>(1, 2) += pad;
            const cv::Size dsize(cols + 2 * pad, rows + 2 * pad);
            cv::Mat wfull;
            cv::Mat warped = exactWarp(pyr[l], Mp, dsize, wfull);
            cv::Mat V3;
            cv::erode(wfull, V3,
                      cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3)));
            // R_t = HRLRegionTransform(该层 pyramid region)：域像素的仿射变换，
            // 目标像素中心逆映射后落在域像素外扩半像素内（面积覆盖）。
            // 域为全幅时 R_t=V（与第四十九轮一致）。
            cv::Mat Rt(dsize, CV_8U, cv::Scalar(0));
            if (maskIsFull)
                Rt = wfull.clone();
            else
            {
                const cv::Mat Dl = levelMasks[l].toMat();
                cv::Mat Mi;
                cv::invertAffineTransform(Mp, Mi);
                const double a00 = Mi.at<double>(0, 0), a01 = Mi.at<double>(0, 1),
                             a02 = Mi.at<double>(0, 2);
                const double a10 = Mi.at<double>(1, 0), a11 = Mi.at<double>(1, 1),
                             a12 = Mi.at<double>(1, 2);
                const double cx = 0.5 * (a00 + a01) - 0.5;
                const double cy = 0.5 * (a10 + a11) - 0.5;
                const int srcH = pyr[l].rows, srcW = pyr[l].cols;
                for (int yy = 0; yy < dsize.height; ++yy)
                {
                    uchar* pr = Rt.ptr<uchar>(yy);
                    for (int xx = 0; xx < dsize.width; ++xx)
                    {
                        const double sx = a00 * xx + a01 * yy + a02 + cx;
                        const double sy = a10 * xx + a11 * yy + a12 + cy;
                        if (sx < -0.5 || sy < -0.5 || sx > srcW - 0.5 ||
                            sy > srcH - 0.5)
                            continue;
                        const int r0 = (int)std::floor(sy), c0 = (int)std::floor(sx);
                        bool in = false;
                        // 非矩形域的边界栅格化：HRLRegionTransform 探针（cap alpha
                        // 圆盘 236054 px）标定；切比雪夫半径 √0.5 时只剩 2 个边界点
                        // （0.5 会少 346 个）。全幅域走上面的 R_t=V 分支，不受影响。
                        for (int rr = r0; rr <= r0 + 1 && !in; ++rr)
                            for (int cc = c0; cc <= c0 + 1 && !in; ++cc)
                                if (std::fabs((double)rr - sy) <= 0.70710678 + 1e-9 &&
                                    std::fabs((double)cc - sx) <= 0.70710678 + 1e-9 &&
                                    rr >= 0 && rr < srcH && cc >= 0 && cc < srcW &&
                                    Dl.at<uchar>(rr, cc))
                                    in = true;
                        if (in)
                            pr[xx] = 1;
                    }
                }
            }
            cv::Mat Tr;
            cv::bitwise_and(V3, Rt, Tr);
            // Sobel 域 = erode(V,3) ∩ dilate(R_t, 2r+1)，r=ceil(d+1)+1，
            // d=R_l·max(scaleOff,anisoOff)（纯尺度视图的角度项为 0）。
            const double offM = std::max(std::fabs(M.at<double>(0, 0) - 1.0),
                                         std::fabs(M.at<double>(1, 1) - 1.0));
            const double dOff = radiusL[l] * offM;
            const int rDil = (int)std::ceil(dOff + 1.0) + 1;
            cv::Mat Sr = V3.clone();  // 必须深拷贝：Sr 与 V3 共用缓冲会就地改写 V3
            if (rDil > 0)
            {
                cv::Mat Rd;
                cv::dilate(Rt, Rd,
                           cv::getStructuringElement(cv::MORPH_RECT,
                                                     cv::Size(2 * rDil + 1, 2 * rDil + 1)));
                cv::bitwise_and(V3, Rd, Sr);
            }
            EdgeParams ep2 = levelEps[l];
            ep2.minSize = 0;
            ep2.minContrast = 0;
            std::vector<ModelPoint> tmp;
            cv::Mat thin;
            extractEdgesHalcon(warped, ep2, 1, tmp, nullptr, Tr, &thin, nullptr,
                               0.0, 0.0, Sr);
            // HALCON 运行时 a11 是 **level-0** min_size（所有层同值；
            // 只有建模侧的细化过滤才按层右移）。cap 的 a11=4 即其模型
            // min_size，pcb=18、model2=4、wafer_mirror=130。
            filterSmallSegments(thin, model.minSizeUsed);
            cv::Mat gxw, gyw;
            sobelBoth(warped, gxw, gyw, true);
            double sum = 0.0;
            int cnt = 0;
            for (int r = 0; r < thin.rows; ++r)
            {
                const uchar* pt = thin.ptr<uchar>(r);
                const float* ax = gxw.ptr<float>(r);
                const float* ay = gyw.ptr<float>(r);
                const int qr = r - pad;
                const bool rowIn = (qr >= 1 && qr <= rows - 2);
                const float* bx =
                    (qr >= 0 && qr < rows) ? gxo.ptr<float>(qr) : nullptr;
                const float* by =
                    (qr >= 0 && qr < rows) ? gyo.ptr<float>(qr) : nullptr;
                for (int c = 0; c < thin.cols; ++c)
                {
                    if (!pt[c])
                        continue;
                    ++cnt;
                    const int qc = c - pad;
                    if (!rowIn || qc < 1 || qc > cols - 2)
                        continue;
                    // 中心平面有效域 = erode(V_center,3)（图像内缩 1）。cap 的
                    // 实验：再加 alpha 域会把 L4 scale+ 从 0.864 拉到 0.757，
                    // 与 HALCON 数组 0.865407 不符——评分平面不按图像域裁剪。
                    const float m2w = ax[c] * ax[c] + ay[c] * ay[c];
                    const float m2o = bx[qc] * bx[qc] + by[qc] * by[qc];
                    if (m2o > mc2 && m2w > 0.f)
                        sum += ((double)ax[c] * bx[qc] + (double)ay[c] * by[qc]) /
                               std::sqrt((double)m2w * m2o);
                }
            }
            if (sbmDebug())
                std::fprintf(stderr, "[dbg] selfcheck view L%d n=%d score=%.5f\n", l, cnt,
                             cnt ? (float)(sum / cnt) : 0.f);
            return cnt ? (float)(sum / cnt) : std::numeric_limits<float>::quiet_NaN();
        };
        auto viewMat = [&](int kind, int l, double off) -> cv::Mat {
            const double lvlScale = 1.0 / (double)(1 << l);
            const double orgR = (model.originRow + 0.5) * lvlScale - 0.5;
            const double orgC = (model.originCol + 0.5) * lvlScale - 0.5;
            const double r0 = (double)(int)(orgR >= 0.0 ? orgR + 0.5 : orgR - 0.5);
            const double c0 = (double)(int)(orgC >= 0.0 ? orgC + 0.5 : orgC - 0.5);
            if (kind == 0)
                return cv::getRotationMatrix2D(cv::Point2f((float)c0, (float)r0),
                                               -off * 180.0 / kPi, 1.0);
            const double s = 1.0 + off;
            cv::Mat M = cv::Mat::eye(2, 3, CV_64F);
            if (kind != 3)
            {
                M.at<double>(1, 1) = s;
                M.at<double>(1, 2) = (1.0 - s) * r0;
            }
            if (kind != 2)
            {
                M.at<double>(0, 0) = s;
                M.at<double>(0, 2) = (1.0 - s) * c0;
            }
            return M;
        };
        bool badScale = false, badAniso = false;
        // 行轴：均匀缩放用 scaleAutoL；aniso 模型的“行”自动步长同样存在
        // scaleAutoL（create 侧 kScaleAniso 分支把行步长写进 scaleAutoL），
        // 不能因为 scaleAuto==false 就取 0（否则行视图退化成恒等、分数恒 1）。
        double offScale = (scaleAuto || anisoRowAuto) ? scaleAutoL[0] * 0.5 : 0.0;
        double offAniso = anisoColAuto ? anisoAutoL[0] * 0.5 : 0.0;
        for (int l = 0; l < nl; ++l)
        {
            if (l >= (int)levelThin.size() || levelThin[l].empty())
            {
                offScale *= 2.0;
                offAniso *= 2.0;
                continue;
            }
            cv::Mat gxo, gyo;
            sobelBoth(pyr[l], gxo, gyo, true);
            if (scaleAuto)
            {
                const float sL = scorePose(l, viewMat(1, l, -offScale), gxo, gyo);
                const float sR = scorePose(l, viewMat(1, l, +offScale), gxo, gyo);
                if (sL < 0.85f || sR < 0.85f)
                    badScale = true;
                if (sbmDebug())
                    std::fprintf(stderr, "[dbg] selfcheck scl L%d = %.4f/%.4f\n", l, sL,
                                 sR);
            }
            else if (anisoRowAuto)
            {
                const float sL = scorePose(l, viewMat(2, l, -offScale), gxo, gyo);
                const float sR = scorePose(l, viewMat(2, l, +offScale), gxo, gyo);
                if (sL < 0.85f || sR < 0.85f)
                    badScale = true;
                if (sbmDebug())
                    std::fprintf(stderr, "[dbg] selfcheck row L%d = %.4f/%.4f\n", l, sL,
                                 sR);
            }
            if (anisoColAuto)
            {
                const float cL = scorePose(l, viewMat(3, l, -offAniso), gxo, gyo);
                const float cR = scorePose(l, viewMat(3, l, +offAniso), gxo, gyo);
                if (cL < 0.85f || cR < 0.85f)
                    badAniso = true;
                if (sbmDebug())
                    std::fprintf(stderr, "[dbg] selfcheck col L%d = %.4f/%.4f\n", l, cL,
                                 cR);
            }
            offScale *= 2.0;
            offAniso *= 2.0;
        }
        if (badScale)
            for (double& s : scaleAutoL)
                s *= 0.5;
        if (badAniso)
            for (double& s : anisoAutoL)
                s *= 0.5;
        if (scaleKind == kScaleUniform && scaleAuto)
            scaleStep0 = scaleAutoL[0];
        else if (scaleKind == kScaleAniso)
        {
            if (anisoRowAuto)
                scaleStep0 = scaleAutoL[0];
            if (anisoColAuto)
                anisoStep0 = anisoAutoL[0];
        }
        if (sbmDebug())
            std::fprintf(stderr,
                         "[dbg] selfcheck halve ang=0 scl=%d ani=%d step0=%.9f "
                         "scale0=%.9f aniso0=%.9f\n",
                         (int)badScale, (int)badAniso, step0, scaleStep0, anisoStep0);
    }

    // --- 自检后的最终步长再做范围对齐 / 第 0 层角度网格对齐与整圈提升。
    if (scaleKind == kScaleUniform)
        alignScaleRangeToOne(scaleLo, scaleHi, scaleStep0);
    else if (scaleKind == kScaleAniso)
    {
        alignScaleRangeToOne(scaleLo, scaleHi, scaleStep0);
        alignScaleRangeToOne(anisoLo, anisoHi, anisoStep0);
    }
    model.scaleMin = scaleLo;
    model.scaleMax = scaleHi;
    model.scaleStep = scaleStep0;
    model.anisoMin = anisoLo;
    model.anisoMax = anisoHi;
    model.anisoStep = anisoStep0;
    model.angleStep = step0;

    // 第 0 层按 IPMatchShape.c:28946-29075 做网格对齐（fmod 起点）与近整圈
    // 提升：对齐后补一个采样点，若 extent 越过 float(2π) 就转成整圈
    // （n 退回、step=2π/n、用原始起点重新对齐）。
    int nAng0 = 1;
    double angStep0 = 0.0;
    halconAngleLevel0(params.angleStart, params.angleExtent, step0, model.angleStart,
                      model.angleExtent, nAng0, angStep0);

    // --- 逐层离散化：auto 轴用该层区域半径算出的步长（HALCON 数组逐层独立，
    //     可能已被 0.85 自检整轴减半）；固定步长保持历史的从 L0 按 2× 递推。
    double prevAngleStep = step0;
    for (int l = 0; l < nLevels; ++l)
    {
        ModelLevel& lv = model.levels[l];
        const double lvlFactor = std::pow(2.0, (double)l);

        double sBase = 0.0, asBase = 0.0;
        if (scaleKind == kScaleUniform)
            sBase = scaleAuto ? scaleAutoL[l] : scaleStep0 * lvlFactor;
        else if (scaleKind == kScaleAniso)
        {
            sBase = anisoRowAuto ? scaleAutoL[l] : scaleStep0 * lvlFactor;
            asBase = anisoColAuto ? anisoAutoL[l] : anisoStep0 * lvlFactor;
        }
        discretizeRange(scaleLo, scaleHi, sBase, lv.numScale, lv.scaleStep);
        if (scaleKind == kScaleAniso)
            discretizeRange(anisoLo, anisoHi, asBase, lv.numAniso, lv.anisoStep);
        else
        {
            lv.numAniso = 1;
            lv.anisoStep = 0.0;
        }

        // 角度离散：第 0 层用对齐/提升后的 n/step；上层仍按 2× 递推并截断
        // π/16（HALCON 的 angleStepOut 逐层是 acos(1-2/R_l²)，但本实现 find
        // 侧的粗层细化尚不能承受该更粗网格——selftest circle 会偏 46°；保持
        // 第四十七轮已验证的网格，待 find 侧闭环后再切）。
        int nA = 1;
        double angEff = 0.0;
        if (l == 0)
        {
            nA = nAng0;
            angEff = angStep0;
        }
        else if (model.angleExtent > 1e-12)
        {
            const double stepL =
                std::min(kPi / 16.0, 2.0 * prevAngleStep);
            prevAngleStep = stepL;
            const double kEps = 1.1920928955078125e-7;
            if (model.angleExtent < kTwoPiFloat)
            {
                nA = (int)(model.angleExtent / stepL + 1.5 + kEps);
                if (nA < 2)
                    nA = 2;
                angEff = model.angleExtent / (nA - 1);
            }
            else
            {
                nA = (int)(model.angleExtent / stepL + 0.5 + kEps);
                if (nA < 2)
                    nA = 2;
                angEff = model.angleExtent / nA;
            }
        }
        lv.numAngle = nA;
        lv.angleStep = (model.angleExtent > 1e-12) ? angEff : 0.0;
        if (sbmDebug())
            std::fprintf(stderr, "[dbg] level L%d nA=%d aStep=%.6f nS=%d sStep=%.6f\n",
                         l, lv.numAngle, lv.angleStep, lv.numScale, lv.scaleStep);
    }

    // 最粗层退化：半步已经大于整个范围时，该维只留 1 个采样。
    {
        const int last = nLevels - 1;
        const double halfSpan = 0.5 * std::pow(2.0, (double)last);
        if (model.angleExtent > 1e-12 &&
            halfSpan * model.levels[0].angleStep > std::fabs(model.angleExtent))
            model.levels[last].numAngle = 1;
        if (scaleKind == kScaleUniform &&
            halfSpan * model.levels[0].scaleStep > std::fabs(scaleHi - scaleLo))
            model.levels[last].numScale = 1;
        if (scaleKind == kScaleAniso &&
            halfSpan * model.levels[0].anisoStep > std::fabs(anisoHi - anisoLo))
            model.levels[last].numAniso = 1;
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

    // 与 HALCON 一致，最多看 3 层；金字塔为 HALCON 的 2x2 均值（buildPyramid）。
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
/// 候选坐标都是图内整数，cell 取 4/5 像素，网格直接按候选包围盒扁平化
/// （13MP 图也只要 ~0.5MB），比逐条 unordered_set 插入快一个数量级。
inline int countCells(const std::vector<Pose>& v, double cell)
{
    if (v.empty())
        return 0;
    int64_t rMin = INT64_MAX, rMax = INT64_MIN, cMin = INT64_MAX, cMax = INT64_MIN;
    for (const Pose& p : v)
    {
        const int64_t r = (int64_t)std::floor(p.row / cell);
        const int64_t c = (int64_t)std::floor(p.col / cell);
        rMin = std::min(rMin, r);
        rMax = std::max(rMax, r);
        cMin = std::min(cMin, c);
        cMax = std::max(cMax, c);
    }
    const size_t gw = (size_t)(cMax - cMin + 1);
    const size_t gh = (size_t)(rMax - rMin + 1);
    if (gw * gh > (size_t)64 << 20)  // 防病态输入，退回哈希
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
    std::vector<uint8_t> seen(gw * gh, 0);
    int n = 0;
    for (const Pose& p : v)
    {
        const int64_t r = (int64_t)std::floor(p.row / cell);
        const int64_t c = (int64_t)std::floor(p.col / cell);
        uint8_t& f = seen[(size_t)(r - rMin) * gw + (size_t)(c - cMin)];
        if (!f)
        {
            f = 1;
            ++n;
        }
    }
    return n;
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

    const int n = (int)sortedByScore.size();
    // 扁平网格 + 计数排序：bin 的编号顺序 = 该位置首个（最高分）候选出现的
    // 顺序，和旧实现完全一致；只是把 unordered_map + 每 bin 一个 vector
    // 换成两个数组（7.9 万候选时省 ~19ms）。
    int64_t rMin = INT64_MAX, rMax = INT64_MIN, cMin = INT64_MAX, cMax = INT64_MIN;
    for (int i = 0; i < n; ++i)
    {
        const int64_t r = (int64_t)std::floor(sortedByScore[i].row / cell);
        const int64_t c = (int64_t)std::floor(sortedByScore[i].col / cell);
        rMin = std::min(rMin, r);
        rMax = std::max(rMax, r);
        cMin = std::min(cMin, c);
        cMax = std::max(cMax, c);
    }
    const size_t gw = (size_t)(cMax - cMin + 1);
    const size_t gh = (size_t)(rMax - rMin + 1);
    if (gw * gh > (size_t)64 << 20)  // 病态输入退回哈希实现
    {
        std::unordered_map<uint64_t, int> idOf;
        std::vector<std::vector<int>> bins;
        bins.reserve(sortedByScore.size() / 2 + 1);
        for (int i = 0; i < n; ++i)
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

    std::vector<int32_t> idOf(gw * gh, -1);
    std::vector<int32_t> binOf((size_t)n);
    std::vector<int32_t> binSize;
    binSize.reserve((size_t)n / 2 + 1);
    for (int i = 0; i < n; ++i)
    {
        const int64_t r = (int64_t)std::floor(sortedByScore[i].row / cell);
        const int64_t c = (int64_t)std::floor(sortedByScore[i].col / cell);
        int32_t& id = idOf[(size_t)(r - rMin) * gw + (size_t)(c - cMin)];
        if (id < 0)
        {
            id = (int32_t)binSize.size();
            binSize.push_back(0);
        }
        binOf[(size_t)i] = id;
        ++binSize[(size_t)id];
    }
    // 稳定计数排序：每个 bin 内保持分数降序（即输入顺序）。
    std::vector<int32_t> start(binSize.size() + 1, 0);
    for (size_t b = 0; b < binSize.size(); ++b)
        start[b + 1] = start[b] + binSize[b];
    std::vector<int32_t> cursor(start.begin(), start.end() - 1);
    std::vector<int32_t> order((size_t)n);
    for (int i = 0; i < n; ++i)
        order[(size_t)cursor[(size_t)binOf[(size_t)i]]++] = (int32_t)i;

    int32_t maxLen = 0;
    for (int32_t s : binSize)
        maxLen = std::max(maxLen, s);
    std::vector<Pose> keep;
    keep.reserve((size_t)cap);
    for (int32_t k = 0; (int)keep.size() < cap && k < maxLen; ++k)
    {
        for (size_t b = 0; b < binSize.size(); ++b)
        {
            if (k >= binSize[b])
                continue;
            keep.push_back(sortedByScore[(size_t)order[(size_t)start[b] + (size_t)k]]);
            if ((int)keep.size() >= cap)
                break;
        }
    }
    return keep;
}

/// HALCON 逐层候选配额（反编译 sub_1823906A0 / sub_1823A1580）：
/// 候选块按分数降序维护；每次插入后若块大小 > NumMatches，取第
/// NumMatches 名的分数 × (level > 1 ? 0.8 : 0.9) 作 cutoff，只保留
/// 分数 ≥ cutoff 的记录。rings 实测 L2 22/218、L1 18/139 全部精确复现
/// （HALCON_CANDIDATES_NMS.md §9.3）。
void applyHalconLevelQuota(std::vector<Pose>& cands, int level, int numMatches)
{
    if (numMatches <= 0 || (int)cands.size() <= numMatches)
        return;
    const double fac = (level > 1) ? 0.8 : 0.9;
    std::vector<Pose> block;
    block.reserve((size_t)numMatches * 2);
    // HALCON 的 copy 入口对“完全相同位姿”的记录直接跳过（5 个位姿字段
    // 差 < 2^-23）。细化网格上不同粗候选常常收敛到同一格点，若不去重，
    // 同一位置的重复记录会把第 NumMatches 名分数顶高，把弱簇误剪。
    std::set<std::tuple<int, int, int, long long, long long>> seen;
    for (const Pose& p : cands)
    {
        const auto key = std::make_tuple(p.j, p.js, p.jc, std::llround(p.row),
                                         std::llround(p.col));
        if (!seen.insert(key).second)
            continue;
        const auto it = std::upper_bound(
            block.begin(), block.end(), p,
            [](const Pose& a, const Pose& b) { return a.score > b.score; });
        block.insert(it, p);
        if ((int)block.size() > numMatches)
        {
            const double cut = block[(size_t)numMatches - 1].score * fac;
            size_t k = (size_t)numMatches;
            while (k < block.size() && block[k].score >= cut)
                ++k;
            block.resize(k);
        }
    }
    cands.swap(block);
}

/// HALCON 最终层合并（HALCON_CANDIDATES_NMS.md §9.4）：同层记录链入空间
/// 哈希，同一个桶（及其 3×3 邻域）只保留分数最高的记录。桶单元取模型在
/// top-1 层的包裹盒：实测 model1 为 14.5（HALCON 17）、model2 为 26
/// （HALCON 27），rings n=10/100 的 4/21 条结果均能复现。
bool halconMergeCell(const ShapeModel& model, int level, double& cellH, double& cellW)
{
    if (level < 0 || level >= (int)model.levels.size())
        return false;
    const std::vector<ModelPoint>& pts = model.levels[level].points;
    if (pts.empty())
        return false;
    float rMin = pts[0].row, rMax = pts[0].row;
    float cMin = pts[0].col, cMax = pts[0].col;
    for (const ModelPoint& p : pts)
    {
        rMin = std::min(rMin, p.row);
        rMax = std::max(rMax, p.row);
        cMin = std::min(cMin, p.col);
        cMax = std::max(cMax, p.col);
    }
    cellH = std::max(1.0, (double)(rMax - rMin));
    cellW = std::max(1.0, (double)(cMax - cMin));
    return true;
}

void halconFinalBucketMerge(std::vector<Pose>& poses, double cellH, double cellW)
{
    if (poses.size() < 2 || cellH <= 0 || cellW <= 0)
        return;
    std::stable_sort(poses.begin(), poses.end(),
                     [](const Pose& a, const Pose& b) { return a.score > b.score; });
    std::vector<Pose> keep;
    keep.reserve(poses.size());
    for (const Pose& p : poses)
    {
        const int bi = (int)(p.row / cellH);
        const int bj = (int)(p.col / cellW);
        bool skip = false;
        for (const Pose& q : keep)
        {
            const int qi = (int)(q.row / cellH);
            const int qj = (int)(q.col / cellW);
            // 桶索引 3×3 只是哈希搜索范围；真正判同还要位置落在同一
            // 单元尺寸内。没有这个距离判据时，间距 48px 的剃刀（单元
            // 18.7×36.4）和间距 42px 的环件会被相邻桶误合并
            // （test/1109：HALCON 24 条，我们只剩 14 条）。
            if (std::abs(bi - qi) <= 1 && std::abs(bj - qj) <= 1 &&
                std::fabs(p.row - q.row) <= cellH &&
                std::fabs(p.col - q.col) <= cellW)
            {
                skip = true;
                break;
            }
        }
        if (!skip)
            keep.push_back(p);
    }
    poses.swap(keep);
}

/// 预旋转视图中的一个模型点：整数偏移 + 旋转后的单位方向。
/// 与 HALCON 的 16B 视图记录一致（{int 偏移, float 法向}），不做插值。
struct KPoint
{
    int iR, iC;
    float dR, dC;
};

struct View
{
    std::vector<KPoint> pts;  ///< 尾部补零到 8 的倍数
    int n = 0;                ///< 真实点数（算分时除以它）
    // 实际整数偏移的包围盒（旋转/缩放后）。评分核只按这些偏移取梯度，
    // 因此有效位置范围必须用它（不能用未旋转的模型点包围盒）。
    int minR = 0, maxR = 0, minC = 0, maxC = 0;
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

        // HALCON 的视图记录是 16B 的“整数偏移 + 方向”，没有双线性权重。
        // 偏移取整照 ScoreCore 的 cvtss2si(x - 0.5)，两轴 floor。这一取整
        // 必须和“模型点用像素中心坐标（IPMatchShape.c:32150
        // `p.x = contour_col + 0.5f`）、参考点用 RL 区域重心（左上角坐标）”
        // 配套：单改取整或单加 +0.5 都会让 selftest/合成真值失败，
        // 两者一起切才自洽（2026-11-09，221 matched 349→368、precision +5.6pp）。
        // 按整数偏移取单像素，不做插值。
        KPoint kp;
        // HALCON 的视图偏移取整是 cvtps(x-0.5)，两轴 floor。
        kp.iR = (int)std::floor(offR);
        kp.iC = (int)std::floor(offC);
        kp.dR = dR;
        kp.dC = dC;
        v.minR = std::min(v.minR, kp.iR);
        v.maxR = std::max(v.maxR, kp.iR);
        v.minC = std::min(v.minC, kp.iC);
        v.maxC = std::max(v.maxC, kp.iC);
        v.pts.push_back(kp);
    }
    if (v.n == 0)
        v.minR = v.maxR = v.minC = v.maxC = 0;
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

    // 迭代上限：15 是原来的固定值；收敛通常更早。
    constexpr int icpIterCap = 15;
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

// ---------------------------------------------------------------- 第二级亚像素
// HALCON find_shape_model 在 SubPixel='least_squares' 下的**第二阶段**
// （RVA 0x23C2820 内的边缘搜索 + 刚体最小二乘；2026-11 指令级反汇编 +
// 运行时探针逐点验证，见 HALCON_GAP_AND_SPEEDUP.md 第 35 轮）：
//   1) 模型点按位姿变换后，沿 4 分量化法向做 ±1 局部极大（fast）；
//      失败时在两方向 3 点窗（slow A）和另外 4 个方向（slow B）里找候选，
//      取 (edge-model)·n 最小者；
//   2) Sobel 二阶差分求亚像素修正，|Δrow|,|Δcol| <= 0.8；
//   3) |r| <= 2.965204430954 * median(|r|) 稳健剔除后解 3 元正规方程
//      （含二阶项），再按解出的角度增量旋转平移更新位姿。
// 探针实测：用同一输入点集时逐点边缘与 HALCON 位精确一致；用本实现自己的
// 模型点时，razors 15 个候选的位姿增量角度 RMS 0.0015°。
namespace {

struct S2Img
{
    const uchar* data = nullptr;
    int rows = 0, cols = 0, step = 0;
};

inline int s2At(const S2Img& im, int r, int c)
{
    r = r < 0 ? 0 : (r >= im.rows ? im.rows - 1 : r);
    c = c < 0 ? 0 : (c >= im.cols ? im.cols - 1 : c);
    return im.data[(size_t)r * im.step + c];
}

/// HALCON 内部梯度平面：Sobel >> 2（与建模侧/评分侧同一公式）。
inline int s2GradRow(const S2Img& im, int r, int c)
{
    const int rm = r > 0 ? r - 1 : 0, rp = r + 1 < im.rows ? r + 1 : im.rows - 1;
    const int cm = c > 0 ? c - 1 : 0, cp = c + 1 < im.cols ? c + 1 : im.cols - 1;
    return ((s2At(im, rp, cm) + 2 * s2At(im, rp, c) + s2At(im, rp, cp)) -
            (s2At(im, rm, cm) + 2 * s2At(im, rm, c) + s2At(im, rm, cp))) >> 2;
}

inline int s2GradCol(const S2Img& im, int r, int c)
{
    const int rm = r > 0 ? r - 1 : 0, rp = r + 1 < im.rows ? r + 1 : im.rows - 1;
    const int cm = c > 0 ? c - 1 : 0, cp = c + 1 < im.cols ? c + 1 : im.cols - 1;
    return ((s2At(im, rm, cp) + 2 * s2At(im, r, cp) + s2At(im, rp, cp)) -
            (s2At(im, rm, cm) + 2 * s2At(im, r, cm) + s2At(im, rp, cm))) >> 2;
}

/// 幅值平面 = floor(sqrt(gx^2+gy^2))（HALCON uint16 平面，实测 floor）。
inline int s2Mag(const S2Img& im, int r, int c)
{
    const int gx = s2GradRow(im, r, c), gy = s2GradCol(im, r, c);
    return (int)std::floor(std::sqrt((double)gx * gx + (double)gy * gy));
}

/// 法向 4 分量化（与 SSE 单精度的比较链一致），表 = RVA 0x3C5CB60：
/// 每类 6 个 (row,col) 方向，前两个是 ±法向（fast 用）。
inline int s2Classify(float nx, float ny)
{
    const float a = nx, b = ny;
    const float ab = std::fabs(a), bb = std::fabs(b);
    const float m = ab > bb ? ab : bb;
    const float s1 = (b + a) * 0.70710677f;
    const float s2 = (b - a) * 0.70710677f;
    const float as1 = std::fabs(s1), as2 = std::fabs(s2);
    int cls = (as1 > m) ? 1 : ((bb < ab) ? 2 : 0);
    const float mm = m > as1 ? m : as1;
    if (as2 > mm)
        cls = 3;
    return cls;
}

const int kS2Dir[4][12] = {
    {0, 1, 0, -1, 1, 1, -1, 1, 1, -1, -1, -1},   // class 0
    {1, 1, -1, -1, 1, 0, 0, 1, 0, -1, -1, 0},    // class 1
    {1, 0, -1, 0, 1, -1, 1, 1, -1, -1, -1, 1},   // class 2
    {1, -1, -1, 1, 0, -1, 1, 0, -1, 0, 0, 1},    // class 3
};

/// 在 (ri,ci) 处按 Sobel 二阶差分求亚像素修正；不满足 |Δ|<=0.8 或除零返回 false。
inline bool s2Correction(const S2Img& im, int ri, int ci, float& dr, float& dc)
{
    float gx = (float)s2GradRow(im, ri, ci);   // dI/drow
    float gy = (float)s2GradCol(im, ri, ci);   // dI/dcol
    const double nrm = std::sqrt((double)gx * gx + (double)gy * gy);
    if (!(nrm > 0.0))
        return false;
    const float s = (float)(1.0 / nrm);
    gx *= s;
    gy *= s;

    const int AL = s2Mag(im, ri - 1, ci - 1), AT = s2Mag(im, ri - 1, ci),
              AR = s2Mag(im, ri - 1, ci + 1);
    const int L = s2Mag(im, ri, ci - 1), C = s2Mag(im, ri, ci),
              R = s2Mag(im, ri, ci + 1);
    const int BL = s2Mag(im, ri + 1, ci - 1), BT = s2Mag(im, ri + 1, ci),
              BR = s2Mag(im, ri + 1, ci + 1);
    const int T = AL + AT + AR;
    const int B = BL + BT + BR;
    const int Ls = AL + L + BL;
    const int Rs = AR + R + BR;
    const int Cs = AT + C + BT;
    const int Mrow = L + C + R;
    const int Ddiag = (AL + BR) - (AR + BL);
    const int Drow = T + B - 2 * Mrow;
    const int Dcol = Ls + Rs - 2 * Cs;

    const float num = (float)(B - T) * gx + (float)(Rs - Ls) * gy;
    const float den = gx * (2.0f * gx * (float)Drow + 3.0f * gy * (float)Ddiag) +
                      (2.0f * gy * gy) * (float)Dcol;
    if (den == 0.0f)
        return false;
    const float t = num / den;
    dr = gx * t;
    dc = gy * t;
    if (std::fabs(dr) > 0.8f || std::fabs(dc) > 0.8f)
        return false;
    return true;
}

/// 单点边缘搜索（fast + slow A/B）。成功时返回图像坐标 (er,ec)。
inline bool s2FindEdge(const S2Img& im, float row, float col, float nx, float ny,
                       float thr, float& er, float& ec)
{
    const int ri = (int)std::nearbyintf(row);   // cvtss2si：就近偶数舍入
    const int ci = (int)std::nearbyintf(col);
    if (ri < 2 || ri >= im.rows - 2 || ci < 2 || ci >= im.cols - 2)
        return false;
    const int cls = s2Classify(nx, ny);
    const int* dir = kS2Dir[cls];
    const int v0r = dir[0], v0c = dir[1];
    const int v1r = dir[2], v1c = dir[3];

    const int m0 = s2Mag(im, ri, ci);
    if ((float)m0 >= thr && m0 >= s2Mag(im, ri + v0r, ci + v0c) &&
        m0 >= s2Mag(im, ri + v1r, ci + v1c))
    {
        float dr, dc;
        if (s2Correction(im, ri, ci, dr, dc))
        {
            er = (float)ri - dr;
            ec = (float)ci - dc;
            return true;
        }
        return false;   // fast 局部极大通过但修正失败：HALCON 直接跳过该点
    }

    // slow：先在 ±法向（k=0,1），再在另外 4 个方向（k=2..5）搜 3 点窗，
    // 取 (edge-model)·n 最小者。
    bool have = false;
    float bestScore = 0.f, bestEr = 0.f, bestEc = 0.f;
    for (int pass = 0; pass < 2; ++pass)
    {
        const int k0 = pass == 0 ? 0 : 2;
        const int k1 = pass == 0 ? 2 : 6;
        for (int k = k0; k < k1; ++k)
        {
            const int vr = dir[2 * k], vc = dir[2 * k + 1];
            const int rk = ri + vr, ck = ci + vc;
            const int mP = s2Mag(im, rk, ck);
            if (!((float)mP >= thr && mP >= s2Mag(im, rk + v0r, ck + v0c) &&
                  mP >= s2Mag(im, rk - v0r, ck - v0c)))
                continue;
            float dr, dc;
            if (!s2Correction(im, rk, ck, dr, dc))
                continue;
            const float ce = (float)rk - dr;
            const float cc = (float)ck - dc;
            const float score = (ce - row) * nx + (cc - col) * ny;
            if (!have || score < bestScore)
            {
                have = true;
                bestScore = score;
                bestEr = ce;
                bestEc = cc;
            }
        }
        if (have)
            break;
    }
    if (!have)
        return false;
    er = bestEr;
    ec = bestEc;
    return true;
}

/// 对单个候选位姿执行 HALCON 第二级：边缘搜索 + 稳健 LSQ + 位姿更新。
/// mode 与 sub_1823C2820 的分支一一对应：
///   2 = (row,col)，3 = (row,col,angle)，4 = (row,col,angle,uniform scale)，
///   5 = (row,col,angle,scaleRow,scaleCol)。各向同性模型按角度/尺度范围选
///   2/3/4；各向异性模型（aniso 范围非退化）走 5。
/// 3 元的解与更新见 GAP 第三十五轮；4/5 元见第三十七轮（探针逐值验证：
/// M 矩阵、rhs、解与位姿增量均与 HALCON 一致）。
inline void stage2Refine(const cv::Mat& gray8, const std::vector<ModelPoint>& pts,
                         Pose& p, float thr, int mode, double angleStep,
                         double scaleStep, double anisoStep)
{
    if (gray8.empty() || gray8.type() != CV_8U || pts.size() < 6)
        return;
    if (mode < 2 || mode > 5)
        return;
    const double sr = p.scaleR, sc = p.scaleC;
    if (!(sr > 0.0) || !(sc > 0.0))
        return;
    S2Img im;
    im.data = gray8.ptr<uchar>(0);
    im.rows = gray8.rows;
    im.cols = gray8.cols;
    im.step = (int)gray8.step;

    const double ca = std::cos(p.angle), sa = std::sin(p.angle);
    const int n = (int)pts.size();
    std::vector<float> pr(n), pc(n), pnx(n), pny(n), rr(n);
    std::vector<signed char> found(n, 0);
    std::vector<float> er(n), ec(n);
    int cnt = 0;
    for (int i = 0; i < n; ++i)
    {
        const ModelPoint& mp = pts[i];
        const double x = sr * mp.row, y = sc * mp.col;
        const float row = (float)(p.row - 0.5 + ca * x - sa * y);
        const float col = (float)(p.col - 0.5 + sa * x + ca * y);
        float nx, ny;
        if (mode >= 4)
        {
            // 法向 = normalize(R(θ)·diag(1/sr,1/sc)·n_model)
            // （建模侧 contourPoints 是单位法向，缩放后需重新归一化）
            const double ux = mp.dRow / sr, uy = mp.dCol / sc;
            const double tx = ca * ux - sa * uy, ty = sa * ux + ca * uy;
            const double tl = std::sqrt(tx * tx + ty * ty);
            if (!(tl > 0.0))
                continue;
            nx = (float)(tx / tl);
            ny = (float)(ty / tl);
        }
        else
        {
            nx = (float)(ca * mp.dRow - sa * mp.dCol);
            ny = (float)(sa * mp.dRow + ca * mp.dCol);
        }
        pr[i] = row;
        pc[i] = col;
        pnx[i] = nx;
        pny[i] = ny;
        float e_r, e_c;
        if (s2FindEdge(im, row, col, nx, ny, thr, e_r, e_c))
        {
            er[i] = e_r;
            ec[i] = e_c;
            rr[i] = (e_r - row) * nx + (e_c - col) * ny;
            found[i] = 1;
            ++cnt;
        }
    }
    if (cnt < 6)
        return;

    // 稳健剔除：|r| <= 2.965204430954 * median(|r|)（HSUBCSelect 取第 n/2 个）。
    // 注意：4/5 元分支的剔除残差仍用“图像法向”这一路，5 元的模型系残差
    // 只用于正规方程（探针验证：用错残差时 keep 集与 M 都不一致）。
    std::vector<float> ab;
    ab.reserve(cnt);
    for (int i = 0; i < n; ++i)
        if (found[i])
            ab.push_back(std::fabs(rr[i]));
    std::nth_element(ab.begin(), ab.begin() + ab.size() / 2, ab.end());
    const double cutoff = (double)ab[ab.size() / 2] * 2.965204430954;

    double A[5][5] = {{0}};
    double b[5] = {0};
    int used = 0;
    for (int i = 0; i < n; ++i)
    {
        if (!found[i] || (double)std::fabs(rr[i]) > cutoff)
            continue;
        const double nx = pnx[i], ny = pny[i];
        // 位姿相对坐标（HALCON 的 out16/out17 已减去位姿平移）
        const double Arow = (double)er[i] - p.row;
        const double Acol = (double)ec[i] - p.col;
        if (mode == 2)
        {
            const double J[2] = {nx, ny};
            for (int r = 0; r < 2; ++r)
            {
                b[r] -= rr[i] * J[r];
                for (int c = r; c < 2; ++c)
                    A[r][c] += J[r] * J[c];
            }
        }
        else if (mode == 3)
        {
            const double res = rr[i];
            const double jt = -Acol * nx + Arow * ny;
            const double J[3] = {nx, ny, jt};
            for (int r = 0; r < 3; ++r)
            {
                b[r] -= res * J[r];
                for (int c = r; c < 3; ++c)
                    A[r][c] += J[r] * J[c];
            }
            // 二阶项：r * (ny*(-Acol) - nx*Arow)
            A[2][2] += res * (-Acol * ny - Arow * nx);
        }
        else if (mode == 4)
        {
            // 未知量顺序 [row, col, scale, angle]（HALCON 的 M 行序）
            const double J[4] = {nx, ny, nx * Arow + ny * Acol,
                                 Arow * ny - Acol * nx};
            for (int r = 0; r < 4; ++r)
            {
                b[r] -= rr[i] * J[r];
                for (int c = r; c < 4; ++c)
                    A[r][c] += J[r] * J[c];
            }
        }
        else // mode == 5：模型系逆变换参数化，直接解位姿增量
        {
            const ModelPoint& mp = pts[i];
            const double ux = mp.row, uy = mp.col;   // 已含 +0.5
            const double mnx = mp.dRow, mny = mp.dCol;
            const double Dx = (double)er[i] - p.row + 0.5;
            const double Dy = (double)ec[i] - p.col + 0.5;
            const double qx = (ca * Dx + sa * Dy) / sr;
            const double qy = (-sa * Dx + ca * Dy) / sc;
            const double res = mnx * (qx - ux) + mny * (qy - uy);
            const double J[5] = {
                -mnx * ca / sr + mny * sa / sc,
                -mnx * sa / sr - mny * ca / sc,
                mnx * (ca * Dy - sa * Dx) / sr + mny * (-ca * Dx - sa * Dy) / sc,
                -mnx * (ca * Dx + sa * Dy) / (sr * sr),
                -mny * (ca * Dy - sa * Dx) / (sc * sc)};
            for (int r = 0; r < 5; ++r)
            {
                b[r] -= res * J[r];
                for (int c = r; c < 5; ++c)
                    A[r][c] += J[r] * J[c];
            }
        }
        ++used;
    }
    if (used < 6)
        return;
    for (int r = 0; r < mode; ++r)
        for (int c = 0; c < r; ++c)
            A[r][c] = A[c][r];
    double x[5] = {0};
    if (!solveSmall(mode, A, b, x))
        return;

    const double limAngle = 3.0 * angleStep;
    const double limScale = 3.0 * scaleStep;
    const double limAniso = 3.0 * anisoStep;
    if (mode == 2)
    {
        const double dRow = -x[0], dCol = -x[1];
        if (std::fabs(dRow) <= 3.0 && std::fabs(dCol) <= 3.0)
        {
            p.row += dRow;
            p.col += dCol;
        }
    }
    else if (mode == 3)
    {
        // 位姿更新：(cos,sin) 用解出的角度增量 h=-δ，平移先解在模型系再旋转。
        const double delta = x[2];
        const double h = -delta;
        const double ch = std::cos(h), sh = std::sin(h);
        const double dRow = -(ch * x[0] - sh * x[1]);
        const double dCol = -(sh * x[0] + ch * x[1]);
        if (std::fabs(dRow) <= 3.0 && std::fabs(dCol) <= 3.0 &&
            std::fabs(delta) <= limAngle)
        {
            p.row += dRow;
            p.col += dCol;
            p.angle += -delta;
        }
    }
    else if (mode == 4)
    {
        // 解 [row,col,scale,angle] 是 (1+a, b) 形式的相似变换参数：
        // φ = -atan2(b,1+a)，S = |(1+a,b)|，尺度增量 k = 1/S-1；
        // 平移先按 φ 旋转再除以 S（探针逐值一致）。
        const double phi = -std::atan2(x[3], 1.0 + x[2]);
        const double S = std::sqrt((1.0 + x[2]) * (1.0 + x[2]) + x[3] * x[3]);
        if (!(S > 0.0))
            return;
        const double k = 1.0 / S - 1.0;
        const double C = -1.0 - k;
        const double cph = std::cos(phi), sph = std::sin(phi);
        const double dRow = (x[0] * cph - x[1] * sph) * C;
        const double dCol = (x[1] * cph + x[0] * sph) * C;
        if (std::fabs(dRow) <= 3.0 && std::fabs(dCol) <= 3.0 &&
            std::fabs(phi) <= limAngle && std::fabs(k) <= limScale)
        {
            p.row += dRow;
            p.col += dCol;
            p.angle += phi;
            p.scaleR += k;
            p.scaleC += k;
        }
    }
    else // mode == 5：解就是位姿增量 [row,col,angle,scaleRow,scaleCol]
    {
        if (std::fabs(x[0]) <= 3.0 && std::fabs(x[1]) <= 3.0 &&
            std::fabs(x[2]) <= limAngle && std::fabs(x[3]) <= limScale &&
            std::fabs(x[4]) <= limAniso)
        {
            p.row += x[0];
            p.col += x[1];
            p.angle += x[2];
            p.scaleR += x[3];
            p.scaleC += x[4];
        }
    }
}

} // namespace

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
        // HALCON 粗层/细化打分：整数偏移单像素取值，无插值。
        const float vx = gx[base];
        const float vy = gy[base];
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

// FMA：MSVC 在 /arch:AVX2 下提供 _mm256_fmadd_ps；GCC/Clang 需要 __FMA__。
#if defined(__FMA__) || (defined(_MSC_VER) && defined(__AVX2__))
#define SBM_HAS_FMA 1
#endif

// 打分内核里的两个收缩式。p 是当前模型点（KPoint），宏紧跟内核定义，不外泄。
// 2026-11-15 A/B 记录：HALCON 的 AVX2 细化核指令统计只有 vmulps/vaddps，
// 但在本机上把 FMA 换成 mul+add（SBM_NO_FMA 实验）对 pcb/1105 的分数与
// 选择没有任何影响（差 ≤1e-10），说明 HALCON 的分数差不是 FMA 舍入造成的；
// 实验已移除，保持编译期 FMA。
#ifdef SBM_HAS_FMA
#define SBM_M2(dst, x, y)                                                                  \
    const __m256 dst = _mm256_fmadd_ps((y), (y), _mm256_mul_ps((x), (x)))
#define SBM_DOT(dst, x, y)                                                                 \
    dst = _mm256_fmadd_ps(_mm256_set1_ps(p.dC), (x), _mm256_mul_ps(_mm256_set1_ps(p.dR), (y)))
#else
#define SBM_M2(dst, x, y)                                                                  \
    const __m256 dst = _mm256_add_ps(_mm256_mul_ps((x), (x)), _mm256_mul_ps((y), (y)))
#define SBM_DOT(dst, x, y)                                                                 \
    dst = _mm256_add_ps(_mm256_mul_ps(_mm256_set1_ps(p.dR), (y)),                          \
                        _mm256_mul_ps(_mm256_set1_ps(p.dC), (x)))
#endif

/**
 * AVX2：一次给同一行的 8 个候选列打分。
 * 每个模型点用两次 8 宽 load（整数偏移单像素，与 HALCON 内核一致）。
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
    // 早停阈值照 HALCON（Greediness.analysis.md，已确证）：
    //   g' = min(g, 0.99999988),  e = (1 - g'·s)/(1 - g')
    //   thr(k) = min(k·s, k·e + (s-1)·n)          // 每 8 个模型点检查一次
    // target < 0 表示“批量打分、不早停”（细化/3×3 复用内核），直接跳过检查。
    constexpr bool kLinearGreedy = false;
    const bool noPrune = (target < 0.f);
    const float gs = std::max(0.f, std::min(greediness, 0.99999988f));
    const float eLine = (1.f - gs * target) / (1.f - gs);
    const __m256 vmin2 = _mm256_set1_ps(minContrast2);
    const __m256 vsign = _mm256_set1_ps(-0.0f);
    __m256 sum = _mm256_setzero_ps();

#define SBM_ACC(KP)                                                                          \
    do {                                                                                     \
        const KPoint& p = (KP);                                                              \
        const int base = (rowP + p.iR) * stride + (c0P + p.iC);                              \
        const __m256 vx = _mm256_loadu_ps(gx + base);                                        \
        const __m256 vy = _mm256_loadu_ps(gy + base);                                        \
        SBM_M2(m2, vx, vy);                                                                  \
        const __m256 mask = _mm256_cmp_ps(m2, vmin2, _CMP_GT_OQ);                            \
        /* mask 通过时必有 m2 > minContrast2 >= 1e-6，max(m2,eps) 永远不生效：省 1 op/lane */ \
        const __m256 inv = _mm256_rsqrt_ps(m2);                                              \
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
            // HALCON 的早停是**组级**的：某个 lane 在中途检查时低于阈值
            // 并不会被单独淘汰，只要同组还有 lane 存活，它就继续累加、
            // 最终仍可能达到阈值（Greediness.analysis.md §4.4）。
            const __m256 alive = _mm256_cmp_ps(cur, _mm256_set1_ps(thr), _CMP_GE_OQ);
            if (_mm256_movemask_ps(alive) == 0)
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
    // HALCON 的结果 NMS 用的是 HRLSmallestRectangle（最小外接旋转矩形）
    // 的记录：中心 + phi + 半长/半宽；找不到时退回 AABB。
    bool hasMR = false;
    double mrRow = 0, mrCol = 0, mrPhi = 0, mrHalfL = 0, mrHalfW = 0;
    double mrCorner[4][2] = {};  // (row,col) 模型帧四角（cv::RotatedRect::points）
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
    if (pts.size() >= 3)
    {
        std::vector<cv::Point2f> pf;
        pf.reserve(pts.size());
        for (const ModelPoint& p : pts)
            pf.emplace_back((float)p.col, (float)p.row);  // cv 的 (x,y) = (col,row)
        const cv::RotatedRect rr = cv::minAreaRect(pf);
        cv::Point2f cp4[4];
        rr.points(cp4);  // (x=col, y=row)
        for (int i = 0; i < 4; ++i)
        {
            r.mrCorner[i][0] = cp4[i].y;
            r.mrCorner[i][1] = cp4[i].x;
        }
        r.hasMR = true;
    }
    return r;
}

void rectCorners(const ModelRect& m, double row, double col, double ang, double scaleR,
                 double scaleC, PtD out[4])
{
    const double ca = std::cos(ang), sa = std::sin(ang);
    if (m.hasMR)
    {
        // 最小外接矩形：模型帧四角直接取自 cv::RotatedRect::points，
        // 再按 (scaleR, scaleC) 缩放、按候选角旋转。
        for (int i = 0; i < 4; ++i)
        {
            const double sr0 = scaleR * m.mrCorner[i][0];
            const double sc0 = scaleC * m.mrCorner[i][1];
            out[i].y = row + (-sa * sc0 + ca * sr0);
            out[i].x = col + (ca * sc0 + sa * sr0);
        }
        return;
    }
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

/// 跨 find 复用的视角缓存。键 = (层, 角度, 行尺度, 列尺度)：同一个模型
/// 被反复 find、且角度/尺度请求范围不变时，视角只建一次。
/// 上限按条目数硬截断（超过后新视角不再缓存，避免无界增长）；find 内部
/// 仍持有 shared_ptr，所以截断不会产生悬垂指针。
struct ViewCache
{
    struct Key
    {
        int level;
        double angle, sr, sc;
        bool operator<(const Key& o) const
        {
            if (level != o.level)
                return level < o.level;
            if (angle != o.angle)
                return angle < o.angle;
            if (sr != o.sr)
                return sr < o.sr;
            return sc < o.sc;
        }
    };
    std::mutex mu;
    size_t limit = 20000;
    std::map<Key, std::shared_ptr<const View>> map;
};

/// 只为“首次给模型挂上缓存”用（之后都走 vcache->mu）。
std::mutex modelViewCacheMu;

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

/// 搜索侧金字塔、每层 padded 梯度与有效位置范围。
/// padding 固定 16：有效位置已按“模型完整在图像内”收紧（border_shape_models
/// =false），评分核只会读到图像外 <=3px（细化窗口/8 lane 余量）。
struct SearchPyramid
{
    std::vector<cv::Mat> pyr, gx, gy;
    std::vector<int> pad, stride, rows, cols;
    std::vector<int> rLo, rHi, cLo, cHi;
    double tPyrMs = 0.0;
    double tGradMs = 0.0;
};

static SearchPyramid buildSearchPyramid(const cv::Mat& gray, const ShapeModel& model,
                                        int lowest0, int useLevels,
                                        const std::vector<AxisGrid>& sg,
                                        const std::vector<AxisGrid>& cg, bool useAniso,
                                        const std::vector<double>& lvlMaxRad,
                                        const std::vector<double>& bboxRMn,
                                        const std::vector<double>& bboxRMx,
                                        const std::vector<double>& bboxCMn,
                                        const std::vector<double>& bboxCMx)
{
    SearchPyramid sp;
    std::vector<cv::Mat>& pyr = sp.pyr;
    std::vector<cv::Mat>& gxP = sp.gx;
    std::vector<cv::Mat>& gyP = sp.gy;
    std::vector<int>& padP = sp.pad;
    std::vector<int>& strideP = sp.stride;
    std::vector<int>& rowsP = sp.rows;
    std::vector<int>& colsP = sp.cols;
    std::vector<int>& rLo = sp.rLo;
    std::vector<int>& rHi = sp.rHi;
    std::vector<int>& cLo = sp.cLo;
    std::vector<int>& cHi = sp.cHi;
    gxP.resize(useLevels);
    gyP.resize(useLevels);
    padP.resize(useLevels);
    strideP.resize(useLevels);
    rowsP.resize(useLevels);
    colsP.resize(useLevels);
    rLo.resize(useLevels);
    rHi.resize(useLevels);
    cLo.resize(useLevels);
    cHi.resize(useLevels);

    // ---------------- 搜索图金字塔 + 每层梯度（padding 按最大放大尺度扩边）
    sp.pyr = buildPyramid(gray, useLevels);
    sp.tPyrMs = nowMs();


    // 同一线程连续查找同一尺寸图像时复用梯度平面，省掉 50–70MB 的
    // VirtualAlloc/首次触页。
    static thread_local std::vector<cv::Mat> tlsGx, tlsGy;
    constexpr bool useGradCache = true;
    if (useGradCache)
    {
        tlsGx.resize(useLevels);
        tlsGy.resize(useLevels);
    }

    for (int l = lowest0; l < useLevels; ++l)
    {
        // 有效位置已按“模型必须完整在图像内”收紧（顶层逐视角、细化按
        // 模型点包围盒），评分核只会读到图像外 ≤3px（细化窗口/8 lane 的
        // 余量）。旧的 pad = 模型半径×最大尺度+16 会在 L0 分配几十 MB 的
        // 填充平面并逐行复制边缘，是小平移案例（pcb_focus）的主要耗时。
        const int pad = 16;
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
        // HALCON 默认 border_shape_models=false：模型必须完整落在图像内，
        // 只有显式打开该参数才搜索部分出界的位姿（文档：points outside
        // the image are regarded as occluded，且运行时增加）。用模型点包围盒
        // 限制原点范围：模型明显大于图像时直接没有有效位置（case0 的
        // 94ms 全耗在扫一个不可能有结果的 140 视角）。
        {
            float rMn = 0, rMx = 0, cMn = 0, cMx = 0;
            const auto& pts = model.levels[l].points;
            if (!pts.empty())
            {
                rMn = rMx = pts[0].row;
                cMn = cMx = pts[0].col;
                for (const ModelPoint& p : pts)
                {
                    rMn = std::min(rMn, p.row);
                    rMx = std::max(rMx, p.row);
                    cMn = std::min(cMn, p.col);
                    cMx = std::max(cMx, p.col);
                }
            }
            // 尺度搜索时模型实际尺寸 = 点坐标 × scale；有效范围要按
            // 请求的最小尺度取并集（HALCON 每个尺度视图各自判断，
            // 用最小尺度得到的是超集，不会丢小尺度靠近边界的匹配）。
            const double sRmin = (sg[l].n > 0) ? sg[l].value(sg[l].lo) : 1.0;
            const double sCmin =
                (useAniso && cg[l].n > 0) ? cg[l].value(cg[l].lo) : sRmin;
            rLo[l] = std::max(0, (int)std::ceil(-(double)rMn * sRmin));
            rHi[l] = std::min(rowsP[l] - 1,
                              (int)std::floor((double)(rowsP[l] - 1) - (double)rMx * sRmin));
            cLo[l] = std::max(0, (int)std::ceil(-(double)cMn * sCmin));
            cHi[l] = std::min(colsP[l] - 1,
                              (int)std::floor((double)(colsP[l] - 1) - (double)cMx * sCmin));
        }
        if (sbmDebug())
            std::fprintf(stderr,
                         "[dbg] L%d rad=%.2f pad=%d size=%dx%d pts=%zu bboxR=[%.1f,%.1f] bboxC=[%.1f,%.1f]\n",
                         l, lvlMaxRad[l], pad, colsP[l], rowsP[l],
                         model.levels[l].points.size(), bboxRMn[l], bboxRMx[l],
                         bboxCMn[l], bboxCMx[l]);
    }
    sp.tGradMs = nowMs();
    return sp;
}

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

    // 探针：视角构建耗时（SBM_DEBUG 时打印，默认零开销的原子累加）。
    std::atomic<long long> viewNs{0};
    std::atomic<int> viewCnt{0};
    std::atomic<long long> viewMissNs{0};
    std::atomic<int> viewMissCnt{0};
    auto viewClock = []() {
        return (long long)std::chrono::duration_cast<std::chrono::nanoseconds>(
                   std::chrono::steady_clock::now().time_since_epoch())
            .count();
    };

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
    // HALCON 金字塔层尺寸 = floor(w/2^l)：搜索图比模板小时高层可能退化为
    // 0 像素，这里按 8x8 下限截断层数（顶层坐标映射仍是 1/2^l）。
    while (useLevels > 1 &&
           (((gray.cols >> (useLevels - 1)) < 8) || ((gray.rows >> (useLevels - 1)) < 8)))
        --useLevels;

    // HALCON 的 lowest pyramid level 是 1-based，model.lowestLevel 默认 1。
    // 这里换算成 0-based；显式 lowestLevel 参数可覆盖模型里估计出的值。
    int lowestLevel = (lowestLevelParam > 0) ? lowestLevelParam : model.lowestLevel;
    int lowest0 = std::max(0, lowestLevel - 1);
    const int top = useLevels - 1;
    if (lowest0 > top)
        lowest0 = top;

    // ---------------- 每层网格：HALCON 的模型网格 + IPComputeLevelRanges
    // 连续范围只用于求索引区间；实际视角值恒为 model.Min + idx*level.step。
    if (angleExtent < 0)
        angleExtent = -angleExtent;
    const bool fullCircleModel = model.angleExtent >= kTwoPiFloat - 1e-12;
    const double twoPi = 2.0 * kPi;
    std::vector<AxisGrid> ag(useLevels), sg(useLevels), cg(useLevels);
    std::vector<std::vector<int>> angleQuery(useLevels);
    std::vector<double> lvlMaxRad(useLevels, 0.0);
    // 每层模型点包围盒（层坐标），用于按候选尺度收紧有效位置范围。
    std::vector<double> bboxRMn(useLevels, 0.0), bboxRMx(useLevels, 0.0);
    std::vector<double> bboxCMn(useLevels, 0.0), bboxCMx(useLevels, 0.0);

    auto clampIdx = [](int v, int n) { return std::max(0, std::min(n - 1, v)); };

    for (int l = 0; l < useLevels; ++l)
    {
        const ModelLevel& lv = model.levels[l];
        for (const ModelPoint& p : lv.points)
            lvlMaxRad[l] = std::max(lvlMaxRad[l],
                                    std::sqrt((double)p.row * p.row + (double)p.col * p.col));
        if (!lv.points.empty())
        {
            bboxRMn[l] = bboxRMx[l] = lv.points[0].row;
            bboxCMn[l] = bboxCMx[l] = lv.points[0].col;
            for (const ModelPoint& p : lv.points)
            {
                bboxRMn[l] = std::min(bboxRMn[l], (double)p.row);
                bboxRMx[l] = std::max(bboxRMx[l], (double)p.row);
                bboxCMn[l] = std::min(bboxCMn[l], (double)p.col);
                bboxCMx[l] = std::max(bboxCMx[l], (double)p.col);
            }
        }

        AxisGrid& A = ag[l];
        A.n = std::max(1, lv.numAngle);
        A.start = model.angleStart;
        A.step = lv.angleStep;
        A.lo = 0;
        A.hi = A.n - 1;

        AxisGrid& S = sg[l];
        S.n = std::max(1, lv.numScale);
        S.start = model.scaleMin;
        S.step = lv.scaleStep;
        S.lo = (S.n > 1 && S.step > 0)
                   ? clampIdx((int)std::floor((effScaleLo - S.start) / S.step + 0.5), S.n)
                   : 0;
        S.hi = (S.n > 1 && S.step > 0)
                   ? clampIdx((int)std::floor((effScaleHi - S.start) / S.step + 0.5), S.n)
                   : 0;
        if (S.hi < S.lo)
            std::swap(S.lo, S.hi);

        AxisGrid& C = cg[l];
        if (useAniso)
        {
            C.n = std::max(1, lv.numAniso);
            C.start = model.anisoMin;
            C.step = lv.anisoStep;
            C.lo = (C.n > 1 && C.step > 0)
                       ? clampIdx((int)std::floor((effAnisoLo - C.start) / C.step + 0.5), C.n)
                       : 0;
            C.hi = (C.n > 1 && C.step > 0)
                       ? clampIdx((int)std::floor((effAnisoHi - C.start) / C.step + 0.5), C.n)
                       : 0;
            if (C.hi < C.lo)
                std::swap(C.lo, C.hi);
        }
        else
        {
            C.n = 1;
            C.start = 0.0;
            C.step = 0.0;
            C.lo = C.hi = 0;
        }

        // 查询角度范围 -> 该层索引列表（全圆模型可跨 0/2π，最多两段）。
        std::vector<int>& aq = angleQuery[l];
        if (A.n <= 1 || A.step <= 1e-12)
        {
            // 单视图网格（最粗层退化或零步长）：HALCON 的索引区间 clamp 到
            // 0..0。只要请求角度区间与模型角度范围（按 2π 平移）有交集，
            // 就应包含 idx 0。旧实现只在“请求 extent=0”或“模型 extent=0
            // 且起点相同”时加入，窄角度请求（如 0..5°、最粗层因
            // 0.5·2^(L-1)·step0 > extent 退化为 1 个视图）会得到空列表，
            // 粗搜一个候选都不产生（1113 的 7 模板 + NumLevels=3 即此）。
            bool hit = angleExtent <= 1e-12;
            const double modelEnd = A.start + std::fabs(model.angleExtent);
            for (int k = -1; k <= 1 && !hit; ++k)
            {
                const double lo = angleStart + k * twoPi;
                const double hi = angleStart + angleExtent + k * twoPi;
                if (lo <= modelEnd + 1e-12 && hi >= A.start - 1e-12)
                    hit = true;
            }
            if (hit)
                aq.push_back(0);
        }
        else if (fullCircleModel && angleExtent >= kTwoPiFloat - 1e-12)
        {
            aq.resize(A.n);
            for (int j = 0; j < A.n; ++j)
                aq[j] = j;
        }
        else if (fullCircleModel)
        {
            auto wrapIdx = [&](double a) {
                double d = std::fmod(a - A.start, twoPi);
                if (d < 0)
                    d += twoPi;
                return clampIdx((int)std::floor(d / A.step + 0.5), A.n);
            };
            const int j0 = wrapIdx(angleStart);
            const int span = std::max(0, (int)std::floor(angleExtent / A.step + 0.5));
            if (span >= A.n)
            {
                aq.resize(A.n);
                for (int j = 0; j < A.n; ++j)
                    aq[j] = j;
            }
            else
            {
                for (int k = 0; k <= span; ++k)
                    aq.push_back((j0 + k) % A.n);
            }
        }
        else
        {
            // 非全圆：把查询区间按 2π 周期平移后与模型角度范围求交。
            const double modelEnd = A.start + (A.n - 1) * A.step;
            const double qs = angleStart, qe = angleStart + angleExtent;
            std::vector<int> tmp;
            for (int k = -1; k <= 1; ++k)
            {
                const double lo = std::max(qs + k * twoPi, A.start);
                const double hi = std::min(qe + k * twoPi, modelEnd);
                if (lo > hi + 1e-12)
                    continue;
                const int a = clampIdx((int)std::floor((lo - A.start) / A.step + 0.5), A.n);
                const int b = clampIdx((int)std::floor((hi - A.start) / A.step + 0.5), A.n);
                for (int j = std::min(a, b); j <= std::max(a, b); ++j)
                    tmp.push_back(j);
            }
            std::sort(tmp.begin(), tmp.end());
            tmp.erase(std::unique(tmp.begin(), tmp.end()), tmp.end());
            aq.swap(tmp);
        }
    }

    double maxAbsScale =
        std::max(1.0, std::max(std::fabs(effScaleLo), std::fabs(effScaleHi)));
    if (useAniso)
        maxAbsScale =
            std::max(maxAbsScale, std::max(std::fabs(effAnisoLo), std::fabs(effAnisoHi)));

    if (sbmDebug())
        std::fprintf(stderr,
                     "[dbg] useLevels=%d img=%dx%d topAngles=%zu topStep=%.6f levels=%d "
                     "scale=[%.4f,%.4f] aniso=[%.4f,%.4f]%s\n",
                     useLevels, gray.cols, gray.rows, angleQuery[top].size(), ag[top].step,
                     (int)model.levels.size(), effScaleLo, effScaleHi, effAnisoLo, effAnisoHi,
                     useAniso ? " aniso" : "");

    // ---------------- 搜索图金字塔 + 每层梯度（padding 按最大放大尺度扩边）
    SearchPyramid SP = buildSearchPyramid(gray, model, lowest0, useLevels, sg, cg,
                                           useAniso, lvlMaxRad, bboxRMn, bboxRMx,
                                           bboxCMn, bboxCMx);
    std::vector<cv::Mat>& pyr = SP.pyr;
    std::vector<cv::Mat>& gxP = SP.gx;
    std::vector<cv::Mat>& gyP = SP.gy;
    std::vector<int>& padP = SP.pad;
    std::vector<int>& strideP = SP.stride;
    std::vector<int>& rowsP = SP.rows;
    std::vector<int>& colsP = SP.cols;
    std::vector<int>& rLo = SP.rLo;
    std::vector<int>& rHi = SP.rHi;
    std::vector<int>& cLo = SP.cLo;
    std::vector<int>& cHi = SP.cHi;
    const double tPyr = SP.tPyrMs;
    const double tGrad = SP.tGradMs;

    // ---------------- 视角缓存：按需生成 (angle, scaleRow, scaleCol)
    // 视角既在当前 find 内共享（viewReady 无锁读），也跨 find 复用
    // （model.viewCache，键是精确的 (层, 角度, 行尺度, 列尺度)）。
    std::vector<int> nScaleL(useLevels), nColL(useLevels);
    std::vector<std::vector<std::shared_ptr<const View>>> views(useLevels);
    // 建视图标记用原子量：细化内层每次 viewAt 都读它，用 mutex 会把
    // OpenMP 并行候选串行化（无上限候选时每例 1.6M 次读取）。读路径
    // 无锁（acquire/release 配对保证 shared_ptr 内容可见），只有首次构建加锁。
    std::vector<std::unique_ptr<std::atomic<uint8_t>[]>> viewReady(useLevels);
    for (int l = 0; l < useLevels; ++l)
    {
        nScaleL[l] = std::max(1, sg[l].n);
        nColL[l] = useAniso ? std::max(1, cg[l].n) : 1;
        const size_t count = (size_t)std::max(1, ag[l].n) * nScaleL[l] * nColL[l];
        views[l].resize(count);
        viewReady[l].reset(new std::atomic<uint8_t>[count]);
        for (size_t i = 0; i < count; ++i)
            viewReady[l][i].store(0, std::memory_order_relaxed);
    }

    // 取缓存（miss 时构建并插入）。构建在锁外做，只把 map 操作放锁内。
    // SBM_NO_VIEW_CACHE=1 时退化为“只在本次 find 内复用”（A/B 用）。
    const bool cacheAcrossFinds = std::getenv("SBM_NO_VIEW_CACHE") == nullptr;
    std::shared_ptr<ViewCache> vcache;
    if (cacheAcrossFinds)
    {
        vcache = model.viewCache;
        if (!vcache)
        {
            std::lock_guard<std::mutex> lk(modelViewCacheMu);
            vcache = model.viewCache;
            if (!vcache)
            {
                vcache = std::make_shared<ViewCache>();
                model.viewCache = vcache;
            }
        }
    }
    else
        vcache = std::make_shared<ViewCache>();
    auto cachedView = [&](int l, double ang, double sr, double sc)
        -> std::shared_ptr<const View> {
        const ViewCache::Key key{l, ang, sr, sc};
        {
            std::lock_guard<std::mutex> lk(vcache->mu);
            const auto it = vcache->map.find(key);
            if (it != vcache->map.end())
                return it->second;
        }
        const long long vt0 = viewClock();
        std::shared_ptr<const View> v =
            std::make_shared<const View>(makeView(model.levels[l].points, ang, sr, sc));
        viewMissNs.fetch_add(viewClock() - vt0, std::memory_order_relaxed);
        viewMissCnt.fetch_add(1, std::memory_order_relaxed);
        std::lock_guard<std::mutex> lk(vcache->mu);
        if (vcache->map.size() < vcache->limit)
        {
            const auto ins = vcache->map.emplace(key, v);
            return ins.first->second;
        }
        return v;
    };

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
            if (k.j < 0 || k.j >= ag[l].n || k.js < 0 || k.js >= nScaleL[l] ||
                k.jc < 0 || k.jc >= nColL[l])
                continue;
            const size_t idx = viewIndex(l, k.j, k.js, k.jc);
            if (viewReady[l][idx].load(std::memory_order_relaxed))
                continue;
            need.push_back(idx);
        }
        if (need.empty())
            return;
#pragma omp parallel for schedule(static)
        for (int k = 0; k < (int)need.size(); ++k)
        {
            const size_t idx = need[k];
            if (viewReady[l][idx].load(std::memory_order_relaxed))
                continue;
            const int jc = (int)(idx % nColL[l]);
            const size_t t = idx / nColL[l];
            const int js = (int)(t % nScaleL[l]);
            const int j = (int)(t / nScaleL[l]);
            const long long vt0 = viewClock();
            views[l][idx] = cachedView(l, ag[l].value(j), scaleAt(l, js),
                                       colAt(l, js, jc));
            viewNs.fetch_add(viewClock() - vt0, std::memory_order_relaxed);
            viewCnt.fetch_add(1, std::memory_order_relaxed);
            viewReady[l][idx].store(1, std::memory_order_release);
        }
    };

    // 按需取视角：HALCON BCC40 的 view 扩张会走到 ±1 种子窗口之外，种子批次
    // 之外的视角在候选循环里现场构造（同上，加锁保证只建一次）。
    std::mutex viewBuildMu;
    auto viewAt = [&](int l, int j, int js, int jc) -> const View* {
        if (j < 0 || j >= ag[l].n || js < 0 || js >= nScaleL[l] || jc < 0 ||
            jc >= nColL[l])
            return nullptr;
        const size_t idx = viewIndex(l, j, js, jc);
        // 读路径无锁：已构建直接返回（acquire 保证 shared_ptr 内容可见）。
        if (viewReady[l][idx].load(std::memory_order_acquire))
            return views[l][idx].get();
        std::lock_guard<std::mutex> lk(viewBuildMu);
        if (!viewReady[l][idx].load(std::memory_order_relaxed))
        {
            const long long vt0 = viewClock();
            views[l][idx] = cachedView(l, ag[l].value(j), scaleAt(l, js),
                                       colAt(l, js, jc));
            viewNs.fetch_add(viewClock() - vt0, std::memory_order_relaxed);
            viewCnt.fetch_add(1, std::memory_order_relaxed);
            viewReady[l][idx].store(1, std::memory_order_release);
        }
        return views[l][idx].get();
    };

    const int mode = (model.metric == "ignore_local_polarity")
                         ? kLocal
                         : (model.metric == "ignore_global_polarity" ? kGlobal : kSigned);

    float minContrast2 = (float)(model.minContrastUsed * model.minContrastUsed);
    if (minContrast2 <= 0)
        minContrast2 = 1e-6f;

    // ---------------- 顶层：角度 × 行尺度 × 列尺度 全区域扫描
    const std::vector<int>& topAngles = angleQuery[top];
    // 逐层分数阈值：HALCON 的 s_l = MinScore·(0.9+0.1·Greediness)^l
    // （l = 0-based 金字塔层号；candidate_nms_probe 实测：
    //  0.3·0.99³=0.2910897、·0.99²=0.29403、·0.99=0.297、·0.99⁰=0.3）。
    // 顶层 append 的 s 由每模型 NumLevels-1 计算（作业记录 +112）。
    // coarseOnly 是平面可变形匹配的自定义顶层候选接口（非 find_shape_model），
    // 保持旧的保守阈值，避免改变其候选集。
    const double levelThreshBase = 0.9 + 0.1 * greediness;
    double coarseThresh =
        minScore * std::pow(levelThreshBase, (double)((int)model.levels.size() - 1));
    if (coarseOnly)
    {
        const double base = 0.9 + 0.1 * minScore;
        const int usedLevels = top - lowest0 + 1;
        coarseThresh = minScore * std::pow(base, (double)std::max(0, usedLevels - 1));
        coarseThresh = std::max(0.30, std::min(minScore, coarseThresh));
    }
    // HALCON 在每一层都逐行扫描；这里默认也逐行（平面可变形匹配的
    // coarseOnly 接口仍可用 topRowStepOverride 抽稀）。
    int topRowStep = 1;
    if (topRowStepOverride > 0)
        topRowStep = std::max(1, std::min(8, topRowStepOverride));

    std::vector<Pose> coarse;
    {
        const int rows = rowsP[top], cols = colsP[top];
        cv::Mat1f scoreMap(rows, cols, -1.f);

        // 顶层视角抽稀（只影响粗搜候选的生成；细化层仍用完整网格）。
        // coarseOnly 是平面可变形匹配专用的顶层候选接口：尺度按 2 抽稀，
        // 尺度误差由 part 级 DLT 吸收（车门 20/20 不变、耗时约 −20%）。
        const int scaleStride = coarseOnly ? 2 : 1;
        // 一次性生成顶层所有 (angle, scale, aniso) 组合的视图
        std::vector<ViewKey> keys;
        keys.reserve(topAngles.size() * (sg[top].hi - sg[top].lo + 1) *
                     (cg[top].hi - cg[top].lo + 1));
        for (int j : topAngles)
        {
            for (int js = sg[top].lo; js <= sg[top].hi; js += scaleStride)
                for (int jc = cg[top].lo; jc <= cg[top].hi; jc += scaleStride)
                    keys.push_back(ViewKey{j, js, jc});
        }
        ensureViews(top, keys);

        // 每个视角按自己的实际整数偏移包围盒算有效位置（偏移是旋转后的，
        // 不能用未旋转的模型点包围盒），这样小尺度/其它角度的实例可以像
        // HALCON 一样靠近图像边界，模型放不下的位置也不会浪费时间去扫。
        for (int j : topAngles)
        {
            for (int js = sg[top].lo; js <= sg[top].hi; js += scaleStride)
            {
                for (int jc = cg[top].lo; jc <= cg[top].hi; jc += scaleStride)
                {
                    const size_t vidx = viewIndex(top, j, js, jc);
                    const View& view = *views[top][vidx];
                    if (view.n == 0)
                        continue;
                    const int vRlo = std::max(0, -view.minR);
                    const int vRhi = std::min(rows - 1, rows - 1 - view.maxR);
                    const int vClo = std::max(0, -view.minC);
                    const int vChi = std::min(cols - 1, cols - 1 - view.maxC);
                    if (vRlo > vRhi || vClo > vChi)
                        continue;
#pragma omp parallel for schedule(static)
                    for (int r = vRlo; r <= vRhi; r += topRowStep)
                    {
                        float* rowp = scoreMap.ptr<float>(r);
                        const int rowP = r + padP[top];
                        int c0 = vClo;
                        for (; c0 + 7 <= vChi; c0 += 8)
                        {
                            float s8[8];
                            scoreRow8(view, gxP[top].ptr<float>(0),
                                      gyP[top].ptr<float>(0), strideP[top], rowP,
                                      c0 + padP[top], minContrast2, mode,
                                      (float)coarseThresh, (float)greediness, s8);
                            for (int q = 0; q < 8; ++q)
                                rowp[c0 + q] = s8[q];
                        }
                        for (; c0 <= vChi; ++c0)
                        {
                            const float ss =
                                scoreViewScalar(view, gxP[top].ptr<float>(0),
                                                gyP[top].ptr<float>(0), strideP[top],
                                                rowP, c0 + padP[top], minContrast2, mode);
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
                    for (int r = vRlo; r <= vRhi; r += topRowStep)
                    {
#ifdef _OPENMP
                        std::vector<Pose>& out = tls[omp_get_thread_num()];
#else
                        std::vector<Pose>& out = tls[0];
#endif
                        const float* pm = scoreMap.ptr<float>(r);
                        const float* pu = (r - topRowStep >= vRlo)
                                              ? scoreMap.ptr<float>(r - topRowStep)
                                              : nullptr;
                        const float* pd = (r + topRowStep <= vRhi)
                                              ? scoreMap.ptr<float>(r + topRowStep)
                                              : nullptr;
                        for (int c = vClo; c <= vChi; ++c)
                        {
                            const float s = pm[c];
                            if (s < (float)coarseThresh)
                                continue;
                            // 同一 scoreMap 跨视角复用，视角外的旧分数必须
                            // 当作 -1，否则边界会读到上一个视角的残值。
                            const float ml = (c > vClo) ? pm[c - 1] : -1.f;
                            const float mr = (c < vChi) ? pm[c + 1] : -1.f;
                            const float ul = (pu && c > vClo) ? pu[c - 1] : -1.f;
                            const float um = pu ? pu[c] : -1.f;
                            const float ur = (pu && c < vChi) ? pu[c + 1] : -1.f;
                            const float dl = (pd && c > vClo) ? pd[c - 1] : -1.f;
                            const float dm = pd ? pd[c] : -1.f;
                            const float dr = (pd && c < vChi) ? pd[c + 1] : -1.f;
                            if (s >= ml && s >= mr && s >= ul && s >= um &&
                                s >= ur && s >= dl && s >= dm && s >= dr)
                            {
                                Pose pose;
                                pose.row = (double)r;
                                pose.col = (double)c;
                                pose.angle = ag[top].value(j);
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
        // 经验配额（HALCON 没有这个全局上限；A/B 见 HALCON_CANDIDATES_NMS.md）：
        // 小模型 800，大模型 128，避免宽角度/大图时候选爆炸。
        const int floorCand = (ptsL0 <= 600) ? 800 : 128;
        const int candCap =
            ((numMatches > 0) ? std::max(floorCand, numMatches * 8) : 4000) * candBoost;
        // 顶层候选都在整数像素/离散网格上，位置容差 1.5px ⇔ |Δrow|,|Δcol| ≤ 1，
        // 角度/尺度容差 1.5×step ⇔ 网格索引差 ≤ 1（整圈角度另做环形折算）。
        // 因此内层判定可以全部用整数比较，和原来的 double 版本严格等价，
        // 但快了数倍；网格也从 unordered_map 换成扁平数组 + 链表。
        std::vector<Pose> keep;
        keep.reserve(coarse.size());
        if (!coarse.empty())
        {
            int rMin = (int)coarse[0].row, rMax = rMin;
            int cMin = (int)coarse[0].col, cMax = cMin;
            for (const Pose& p : coarse)
            {
                const int r = (int)p.row, c = (int)p.col;
                rMin = std::min(rMin, r);
                rMax = std::max(rMax, r);
                cMin = std::min(cMin, c);
                cMax = std::max(cMax, c);
            }
            // 单元边长 2^shift 像素（≥2px > 1.5px 容差，3×3 邻域足够）。
            int shift = 1;
            while ((((size_t)(rMax - rMin) >> shift) + 4) *
                       (((size_t)(cMax - cMin) >> shift) + 4) >
                   (8u << 20))
                ++shift;
            const int grMin = (rMin >> shift) - 1;
            const int grMax = (rMax >> shift) + 1;
            const int gcMin = (cMin >> shift) - 1;
            const int gcMax = (cMax >> shift) + 1;
            const int gw = gcMax - gcMin + 1;
            const size_t nCells = (size_t)gw * (size_t)(grMax - grMin + 1);
            // 单元内再按“精确整数像素”分桶（单元边长 side 时单元内有
            // side² 个位置）。位置 ±1 的判定因此由桶地址保证，链上只剩
            // 同一像素上的候选（角度间隔 ≥2 才能共存），长度有界。
            const int side = 1 << shift;
            const int nPos = side * side;
            std::vector<int32_t> cellHead(nCells, -1);  // 单元 → 池内块偏移
            std::vector<int32_t> pool;                 // 每个占用单元 nPos 个桶头
            // 紧凑节点：位置由桶隐含，内层只读 16B。
            struct NmsNode
            {
                int32_t next, j, js, jc;
            };
            std::vector<NmsNode> nodes;
            nodes.reserve(coarse.size());
            const int angN = ag[top].n;
            const bool angCheck = (angN > 1 && ag[top].step > 1e-12);
            // 研究开关 SBM_TOP_NO_ANGDEDUP=1：HALCON 顶层把“同位置、相邻角度”
            // 的极大都保留（probe：bigModel1 append 8764 → 细化 6589），
            // 这里改成只在同一角度索引时去重，用于 A/B 顶层去重口径。
            static const bool noAngDedup = std::getenv("SBM_TOP_NO_ANGDEDUP") != nullptr;
            const bool sCheck = (sg[top].n > 1 && sg[top].step > 1e-12);
            const bool cCheck =
                (useAniso && cg[top].n > 1 && cg[top].step > 1e-12);
            const int posMask = side - 1;
            for (const Pose& p : coarse)
            {
                const int pr = (int)p.row, pc = (int)p.col;
                const int gr = pr >> shift, gc = pc >> shift;
                bool ok = true;
                for (int gg = gr - 1; gg <= gr + 1 && ok; ++gg)
                {
                    if (gg < grMin || gg > grMax)
                        continue;
                    const int rrLo = std::max(pr - 1, gg << shift);
                    const int rrHi = std::min(pr + 1, (gg << shift) + posMask);
                    if (rrLo > rrHi)
                        continue;
                    for (int cc = gc - 1; cc <= gc + 1 && ok; ++cc)
                    {
                        if (cc < gcMin || cc > gcMax)
                            continue;
                        const int32_t off =
                            cellHead[(size_t)(gg - grMin) * gw + (cc - gcMin)];
                        if (off < 0)
                            continue;
                        const int ccLo = std::max(pc - 1, cc << shift);
                        const int ccHi = std::min(pc + 1, (cc << shift) + posMask);
                        for (int rr = rrLo; rr <= rrHi && ok; ++rr)
                        {
                            for (int qc = ccLo; qc <= ccHi && ok; ++qc)
                            {
                                const int code = ((rr & posMask) * side) + (qc & posMask);
                                for (int32_t idx = pool[(size_t)off + (size_t)code];
                                     idx >= 0; idx = nodes[(size_t)idx].next)
                                {
                                    const NmsNode& q = nodes[(size_t)idx];
                                    if (angCheck)
                                    {
                                        int dj = p.j - q.j;
                                        if (dj < 0)
                                            dj = -dj;
                                        if (fullCircleModel)
                                            dj = std::min(dj, angN - dj);
                                        if (noAngDedup ? (dj != 0) : (dj > 1))
                                            continue;
                                    }
                                    if (sCheck && std::abs(p.js - q.js) > 1)
                                        continue;
                                    if (cCheck && std::abs(p.jc - q.jc) > 1)
                                        continue;
                                    // 各向同性时 scaleC 复用了 scaleR，而旧实现的
                                    // aniso 容差在 !useAniso 时是 0——等价于要求尺度
                                    // 索引完全相等（不是 ±1）。
                                    if (!useAniso && p.js != q.js &&
                                        std::abs(p.js - q.js) * sg[top].step > 1e-9)
                                        continue;
                                    ok = false;
                                    break;
                                }
                            }
                        }
                    }
                }
                if (ok)
                {
                    const size_t cell = (size_t)(gr - grMin) * gw + (gc - gcMin);
                    int32_t off = cellHead[cell];
                    if (off < 0)
                    {
                        off = (int32_t)pool.size();
                        pool.resize(pool.size() + (size_t)nPos, -1);
                        cellHead[cell] = off;
                    }
                    const int code = ((pr & posMask) * side) + (pc & posMask);
                    NmsNode nd;
                    nd.next = pool[(size_t)off + (size_t)code];
                    nd.j = p.j;
                    nd.js = p.js;
                    nd.jc = p.jc;
                    pool[(size_t)off + (size_t)code] = (int32_t)nodes.size();
                    nodes.push_back(nd);
                    keep.push_back(p);
                }
            }
        }
        const int posN = countCells(keep, 5.0);
        constexpr int posMult = 12;
        // HALCON 没有顶层全局上限（probe 实测 bigModel1 顶层 append 8764、
        // 细化到 L3 6589 次；brake bike 97172/60196）。自第五十八轮起默认
        // 不截断，只保留下面的 1.5px/±1 档 NMS 去重；`SBM_TOP_CAP=1`
        // 可恢复旧的“小模型 800 / 大模型 128 × NumMatches·8”经验上限（A/B 用）。
        static const bool capOn = std::getenv("SBM_TOP_CAP") != nullptr;
        const bool noTopCap = !capOn;
        const int effCap =
            noTopCap ? (int)keep.size()
                     : std::min(candCap, std::max(64, posN * posMult) *
                                             std::max(1, std::min(3, scaleCombosTop)));
        if (sbmDebug())
            std::fprintf(stderr,
                         "[dbg] cand cap raw=%zu keep=%zu posN=%d floor=%d candCap=%d effCap=%d\n",
                         coarse.size(), keep.size(), posN, floorCand, candCap, effCap);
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
    // 细化目标分数按目标层取 s_l = MinScore·(0.9+0.1·Greediness)^l
    // （BCC40 只在 best > s_l 时把候选写入列表；实测见 HALCON_CANDIDATES_NMS.md）。
    for (int l = top - 1; l >= lowest0; --l)
    {
        // HALCON 的候选表按 (level, score 降序) 维护，细化按该顺序处理；
        // 配额合并顺序依赖它（见下面 halcon quota 分支）。
        if (sbmHalconQuota())
            std::sort(coarse.begin(), coarse.end());
        const float refineTarget =
            (float)(minScore * std::pow(levelThreshBase, (double)l));
        const int rows = rowsP[l], cols = colsP[l];
        std::vector<Pose> next(coarse.size());

        {
            std::vector<ViewKey> need;
            need.reserve(coarse.size() * 27);
            for (const Pose& c : coarse)
            {
                const int js0 = sg[l].indexOf(c.scaleR);
                const int jc0 = useAniso ? cg[l].indexOf(c.scaleC) : 0;
                const int j0 = ag[l].indexOf(c.angle);
                for (int da = -1; da <= 1; ++da)
                {
                    int j = j0 + da;
                    if (fullCircleModel)
                        j = (j + ag[l].n) % ag[l].n;
                    else if (j < 0 || j >= ag[l].n)
                        continue;
                    for (int ds = (sg[l].n > 1 ? -1 : 0); ds <= (sg[l].n > 1 ? 1 : 0); ++ds)
                    {
                        const int js = js0 + ds;
                        if (js < 0 || js >= sg[l].n)
                            continue;
                        for (int dc = (useAniso && cg[l].n > 1 ? -1 : 0);
                             dc <= (useAniso && cg[l].n > 1 ? 1 : 0); ++dc)
                        {
                            const int jc = useAniso ? jc0 + dc : 0;
                            if (useAniso && (jc < 0 || jc >= cg[l].n))
                                continue;
                            need.push_back(ViewKey{j, js, jc});
                        }
                    }
                }
            }
            ensureViews(l, need);
        }

        // 诊断计数器（仅 SBM_DEBUG 输出用）：每层细化实际打分的三元组总数。
        std::atomic<long long> tupEvals{0}, maxTup{0}, candCount{(long long)coarse.size()};
#pragma omp parallel for schedule(dynamic, 4)
        for (int ci = 0; ci < (int)coarse.size(); ++ci)
        {
            const Pose& c = coarse[ci];
            const int rr0 = (int)std::lround(c.row * 2.0);
            const int cc0 = (int)std::lround(c.col * 2.0);
            const int js0 = sg[l].indexOf(c.scaleR);
            const int jc0 = useAniso ? cg[l].indexOf(c.scaleC) : 0;
            const int j0 = ag[l].indexOf(c.angle);
            // HALCON BCC40：先给 (角度,尺度,各向异性) 的 ±1 种子三元组打分，
            // 再以当前最优为中心对 26 邻域做 best-first 扩张——每轮把最优
            // 元组还没打分的邻居补进来，直到"最优元组的 26 邻域全部已打分"
            // 为止（IPMatchShape.c:19080-19330 的 LABEL_70/LABEL_95 往返）。
            // 因此最终角度/尺度可以在网格上漂移出 ±1 种子窗口（wire L1 实测
            // 父角 0.124010 的索引中心 6，子元组落到索引 3）。
            struct TupScore
            {
                int j, js, jc;
                int row, col;
                float score;
            };
            std::vector<TupScore> scored;
            scored.reserve(64);

            auto evalTuple = [&](int j, int js, int jc, TupScore& out) {
                out.j = j;
                out.js = js;
                out.jc = jc;
                out.row = out.col = 0;
                out.score = -1.f;
                const View* v = viewAt(l, j, js, jc);
                if (!v || v->n == 0)
                    return;
                // 该视角实际整数偏移要求原点落在的范围：所有模型点
                // 必须落在图像内，否则评分核会读到图像外。
                const int rLoC = -v->minR;
                const int rHiC = rowsP[l] - 1 - v->maxR;
                const int cLoC = -v->minC;
                const int cHiC = colsP[l] - 1 - v->maxC;
                if (rLoC > rHiC || cLoC > cHiC)
                    return;
                // 研究开关 SBM_REFINE_WIN=5：只用 HALCON 内核的 5×5 窗口
                // （探针 dump 的窗口 RL 恒为 [2p-2,2p+2]²，area=25），
                // 默认仍是第五十七轮的 行 ±2 / 列 [-4,+6]。
                static const int winCols = []() {
                    const char* e = std::getenv("SBM_REFINE_WIN");
                    return e ? atoi(e) : 0;
                }();
                // 默认 ±4：探针实测内核在 L0 会取到窗口中心 −4 列处的位置
                // （wire 01 的 0.752721 实例，kernel 输出决定），±2 会把它
                // 丢掉、旧的非对称 [-4,+6] 会让同列区间右偏。`SBM_REFINE_WIN=n`
                // 为对称 ±n（A/B 用）；`=46` 复现旧的 [-4,+6]。
                const int cLo = (winCols == 46) ? -4 : (winCols > 0 ? -winCols : -4);
                const int cHi = (winCols == 46) ? 6 : (winCols > 0 ? winCols : 4);
                for (int dr = -2; dr <= 2; ++dr)
                {
                    const int rr = rr0 + dr;
                    if (rr < rLoC || rr > rHiC)
                        continue;
                    // 位置窗口：反编译 BCC40 里的 ROI 是 [2r-2, 2r+2]×[2c-2, 2c+2]，
                    // 但打分核实际返回的位置可以超出 ROI：探针钩住层内 LSQ
                    // （sub_1823D92C0）的输入位姿，L0 的 11 次实际核输出列偏移
                    // 为 [-4, +1]；L3→L2 的 131 条细化记录（核输出）列偏移
                    // [-4, +6]、行偏移 [-2, +2]。因此按核的真实输出范围取
                    // 行 ±2、列 [-4, +6]（两个 8-lane 组），否则弱实例会落到
                    // 错误位置（wire 00 的 0.7538 实例核位置在 (358,890)，
                    // 父候选 (179,447) 的 2 倍是 894，列偏移 -4）。
                    float s8[8];
                    // 细化阶段也启用早停，但 greediness 固定为 0：
                    // g>0 的 HALCON 启发式阈值会剪掉"粗层分数低、细层才
                    // 反超"的真候选（实测 0.85 缩放的十字在 L1 就丢了）。
                    // g=0 时阈值退化为保守下界，只剪掉确定到不了 minScore 的。
                    // 全局极性模式下部分和可能变号，fabs 后的前缀
                    // 不再是严格下界，保持完整打分。
                    const int nCols = cHi - cLo + 1;
                    const int nFirst = std::min(8, nCols);
                    scoreRow8(*v, gxP[l].ptr<float>(0), gyP[l].ptr<float>(0),
                              strideP[l], rr + padP[l], cc0 + cLo + padP[l],
                              minContrast2, mode, refineTarget, 0.f, s8);
                    for (int dcpos = 0; dcpos < nFirst; ++dcpos)
                    {
                        const int cc = cc0 + cLo + dcpos;
                        if (cc < cLoC || cc > cHiC)
                            continue;
                        const float s = s8[dcpos];
                        if (s > out.score)
                        {
                            out.row = rr;
                            out.col = cc;
                            out.score = s;
                        }
                    }
                    if (nCols > 8)
                    {
                        float s8b[8];
                        scoreRow8(*v, gxP[l].ptr<float>(0), gyP[l].ptr<float>(0),
                                  strideP[l], rr + padP[l], cc0 + cLo + 8 + padP[l],
                                  minContrast2, mode, refineTarget, 0.f, s8b);
                        for (int dcpos = 0; dcpos < nCols - 8; ++dcpos)
                        {
                            const int cc = cc0 + cLo + 8 + dcpos;
                            if (cc < cLoC || cc > cHiC)
                                continue;
                            const float s = s8b[dcpos];
                            if (s > out.score)
                            {
                                out.row = rr;
                                out.col = cc;
                                out.score = s;
                            }
                        }
                    }
                }
            };
            auto findScored = [&](int j, int js, int jc) -> TupScore* {
                for (TupScore& t : scored)
                    if (t.j == j && t.js == js && t.jc == jc)
                        return &t;
                return nullptr;
            };
            auto addNeighbor = [&](int j, int js, int jc) {
                if (fullCircleModel)
                    j = (j + ag[l].n) % ag[l].n;
                else if (j < 0 || j >= ag[l].n)
                    return;
                if (js < 0 || js >= sg[l].n)
                    return;
                if (!useAniso)
                    jc = 0;
                else if (jc < 0 || jc >= cg[l].n)
                    return;
                if (findScored(j, js, jc))
                    return;
                TupScore t;
                evalTuple(j, js, jc, t);
                scored.push_back(t);
            };
            // 种子：±1 三元组，顺序与 HALCON 一致（aniso 外 → scale → angle 内）
            for (int dc = (useAniso && cg[l].n > 1 ? -1 : 0);
                 dc <= (useAniso && cg[l].n > 1 ? 1 : 0); ++dc)
                for (int ds = (sg[l].n > 1 ? -1 : 0); ds <= (sg[l].n > 1 ? 1 : 0);
                     ++ds)
                    for (int da = -1; da <= 1; ++da)
                        addNeighbor(j0 + da, js0 + ds, jc0 + dc);

            // best-first 扩张的最优选择：与反编译 `if (v202 >= v98)`
            // （IPMatchShape.c:19178）一致——平手时后打分者胜（>=），但
            // **无效视角（本实现的 score=-1 哨兵）不参与比较**：HALCON 的
            // 内核只对有效视角返回分数，无效项不会进入记录表，更不会反复
            // “夺冠”把 26 邻域扩张拖到网格边界（旧实现的 bug：bike 例平均
            // 打分 69.6 个三元组 vs HALCON 10.2，refine 时间 3 倍）。
            // 环境变量 SBM_BF_STRICT 仅供 A/B：0=旧行为，1=严格 >，2=默认。
            static const int bfMode = []() {
                const char* e = std::getenv("SBM_BF_STRICT");
                return e ? atoi(e) : 2;
            }();
            if (!scored.empty())
            {
                for (;;)
                {
                    int bi = -1;
                    for (int k = 0; k < (int)scored.size(); ++k)
                    {
                        if (bi < 0)
                        {
                            if (bfMode == 2 && scored[(size_t)k].score < 0.f)
                                continue;
                            bi = k;
                            continue;
                        }
                        const bool better =
                            (bfMode == 1)
                                ? (scored[(size_t)k].score > scored[(size_t)bi].score)
                                : (scored[(size_t)k].score >= scored[(size_t)bi].score);
                        if (better)
                            bi = k;
                    }
                    if (bi < 0)
                        break;
                    const TupScore cur = scored[(size_t)bi];
                    const size_t before = scored.size();
                    for (int dc = (useAniso ? -1 : 0); dc <= (useAniso ? 1 : 0); ++dc)
                        for (int ds = -1; ds <= 1; ++ds)
                            for (int da = -1; da <= 1; ++da)
                            {
                                if (da == 0 && ds == 0 && dc == 0)
                                    continue;
                                addNeighbor(cur.j + da, cur.js + ds,
                                            cur.jc + dc);
                            }
                    if (scored.size() == before)
                        break;
                }
            }
            Pose best;
            best.score = -1;
            for (const TupScore& t : scored)
            {
                if (t.score < 0.f || t.score < best.score)
                    continue;
                best.row = t.row;
                best.col = t.col;
                best.angle = ag[l].value(t.j);
                best.score = t.score;
                best.j = t.j;
                best.js = t.js;
                best.jc = t.jc;
                best.scaleR = scaleAt(l, t.js);
                best.scaleC = colAt(l, t.js, t.jc);
            }
            // HALCON：细化结果只有 best > s_l 才写入候选表；否则该候选不再向下细化。
            if (best.score <= (double)refineTarget)
                best.score = -1;
            next[ci] = best;
            if (sbmDebug())
            {
                const long long nEval = (long long)scored.size();
                tupEvals.fetch_add(nEval, std::memory_order_relaxed);
                long long prev = maxTup.load(std::memory_order_relaxed);
                while (nEval > prev &&
                       !maxTup.compare_exchange_weak(prev, nEval,
                                                     std::memory_order_relaxed))
                {
                }
            }
        }

        if (sbmHalconQuota())
        {
            // HALCON 语义：中间层按 NumMatches 做分数带配额（0.8/0.9），
            // 最终层的空间桶合并在最后统一做（HALCON_CANDIDATES_NMS.md §9）。
            // 合并顺序必须保持“粗候选处理顺序”（ci 顺序），不能按细化后的
            // 分数排序：HALCON 的增量配额有滞后性，先入的低分记录会在
            // 后续高分记录抬高 cutoff 后仍被保留（rings 的 B 簇正是这样
            // 活下来的）；按分数单调序会退化成严格 top-band。
            std::vector<Pose> cands;
            cands.reserve(next.size());
            for (const Pose& p : next)
                if (p.score >= 0)
                    cands.push_back(p);
            if (l > lowest0)
                applyHalconLevelQuota(cands, l, numMatches);
            coarse.swap(cands);
            // 研究探针：SBM_DUMP_CANDS=<前缀> 时导出每层配额后的候选表
            // （row col angle_deg score），用于与 HALCON links.csv 对比。
            if (const char* dumpCands = std::getenv("SBM_DUMP_CANDS"))
            {
                char path[512];
                std::snprintf(path, sizeof(path), "%s_L%d.txt", dumpCands, l);
                if (FILE* fp = std::fopen(path, "w"))
                {
                    for (const Pose& q : coarse)
                        std::fprintf(fp, "%.3f %.3f %.6f %.6f %.6f %.6f\n", q.row,
                                     q.col, q.angle * (180.0 / kPi), q.score, q.scaleR,
                                     q.scaleC);
                    std::fclose(fp);
                }
            }
            if (sbmDebug())
                std::fprintf(stderr,
                             "[dbg] refine L%d (halcon quota) -> %zu top s=%.4f "
                             "tupleEvals=%lld avg=%.1f maxTup=%lld\n",
                             l, coarse.size(),
                             coarse.empty() ? -1.0 : coarse[0].score,
                             (long long)tupEvals.load(),
                             candCount > 0 ? (double)tupEvals.load() / (double)candCount
                                           : 0.0,
                             (long long)maxTup.load());
            if (coarse.empty())
                return {};
            continue;
        }
        std::sort(next.begin(), next.end());
        // 大模板的细化候选预算。固定 16 对 550px 瓶盖是速度关键；但整圈
        // 搜索时同一位置常有多个角度假设（case2 稠密模型在 0°/270° 都有
        // 粗层峰），只留 16 个会把其它角度路径全丢掉——这正是 HALCON
        // auto Optimization=none 时 case2 360° 先出 90° 镜像峰的原因。
        // 因此只对“稠密模型 + 整圈搜索”放宽到 64；0°/窄角度和 550px
        // 瓶盖的实测耗时/精度不变。
        const int floorRefine = (ptsL0 <= 600) ? 600
                              : (angleExtent > 3.141592653589793 ? 64 : 16);
        const int scaleCombosL =
            (sg[l].hi - sg[l].lo + 1) * (useAniso ? (cg[l].hi - cg[l].lo + 1) : 1);
        const int refineCap =
            ((numMatches > 0) ? std::max(floorRefine, numMatches * 4) : 3000) *
            std::max(1, std::min(4, scaleCombosL));
        const double angTol = 1.5 * ag[l].step + 1e-12;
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
                double ad = std::fabs(p.angle - q.angle);
                if (fullCircleModel)
                    ad = std::min(ad, twoPi - ad);
                if (std::fabs(p.row - q.row) <= 2 && std::fabs(p.col - q.col) <= 2 &&
                    ad <= angTol &&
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
            const bool hasA =
                (ag[lowest0].n > 1) &&
                (fullCircleModel || (c.j > 0 && c.j < ag[lowest0].n - 1));
            const bool hasS =
                (sg[lowest0].n > 1 && c.js > 0 && c.js < sg[lowest0].n - 1);
            const bool hasC =
                (useAniso && cg[lowest0].n > 1 && c.jc > 0 && c.jc < cg[lowest0].n - 1);
            for (int da = hasA ? -1 : 0; da <= (hasA ? 1 : 0); ++da)
                for (int ds = hasS ? -1 : 0; ds <= (hasS ? 1 : 0); ++ds)
                    for (int dc = hasC ? -1 : 0; dc <= (hasC ? 1 : 0); ++dc)
                    {
                        int j = c.j + da;
                        if (fullCircleModel)
                            j = (j + ag[lowest0].n) % ag[lowest0].n;
                        else
                            j = std::max(0, std::min(ag[lowest0].n - 1, j));
                        const int js = std::max(0, std::min(sg[lowest0].n - 1, c.js + ds));
                        const int jc = useAniso
                                           ? std::max(0, std::min(cg[lowest0].n - 1, c.jc + dc))
                                           : 0;
                        need.push_back(ViewKey{j, js, jc});
                    }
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
            *views[lowest0].at(viewIndex(lowest0, c.j, c.js, useAniso ? c.jc : 0));
        // 该候选视图的实际偏移要求原点落在的范围（LSQ ±1 采样也必须在图像内）。
        const int rLoF = -v0.minR;
        const int rHiF = rowsP[lowest0] - 1 - v0.maxR;
        const int cLoF = -v0.minC;
        const int cHiF = colsP[lowest0] - 1 - v0.maxC;
        const float sum = scoreViewScalar(v0, gxP[lowest0].ptr<float>(0),
                                          gyP[lowest0].ptr<float>(0), strideP[lowest0],
                                          rr + padP[lowest0], cc + padP[lowest0],
                                          minContrast2, mode);
        c.score = finalizeScore(sum, v0.n, mode);
        if (c.score < minScore)
            continue;

        Pose out = c;
        const bool hasA = (ag[lowest0].n > 1) &&
                          (fullCircleModel || (c.j > 0 && c.j < ag[lowest0].n - 1));
        const bool hasS = (sg[lowest0].n > 1 && c.js > 0 && c.js < sg[lowest0].n - 1);
        const bool hasC =
            (useAniso && cg[lowest0].n > 1 && c.jc > 0 && c.jc < cg[lowest0].n - 1);

        // HALCON 的 IPFitShapeModelLeastSquares 支持 2 元（仅 row/col）：
        // 角度范围为 0、无尺度搜索的模型（如 pcb_focus）也做位置 LSQ。
        if (doSubpixel && n0 >= 6)
        {
            const int nA = hasA ? 3 : 1;
            const int nS = hasS ? 3 : 1;
            const int nC = hasC ? 3 : 1;
            // 位置采样间距固定 1px（HALCON 在候选位姿 ±1 像素采样）。
            constexpr int lsqStep = 1;
            const int dims = 2 + (hasA ? 1 : 0) + (hasS ? 1 : 0) + (hasC ? 1 : 0);
            const int total = 9 * nA * nS * nC;
            std::vector<double> samples((size_t)total, (double)c.score);

            // 3×3 位置 × 3 个角度 × 3 个行尺度 × 3 个列尺度
            // 样本索引：dim0=dx 最快，其后 dy / angle / scaleRow / scaleCol
            for (int ia = 0; ia < nA; ++ia)
                for (int isr = 0; isr < nS; ++isr)
                    for (int isc = 0; isc < nC; ++isc)
                    {
                        int j = c.j + (hasA ? ia - 1 : 0);
                        if (fullCircleModel)
                            j = (j + ag[lowest0].n) % ag[lowest0].n;
                        else
                            j = std::max(0, std::min(ag[lowest0].n - 1, j));
                        const int js =
                            std::max(0, std::min(sg[lowest0].n - 1, c.js + (hasS ? isr - 1 : 0)));
                        const int jc = useAniso
                                           ? std::max(0, std::min(cg[lowest0].n - 1,
                                                                  c.jc + (hasC ? isc - 1 : 0)))
                                           : 0;
                        const View& vv =
                            *views[lowest0].at(viewIndex(lowest0, j, js, jc));
                        if (vv.n == 0)
                            continue;
                        for (int iy = 0; iy < 3; ++iy)
                        {
                            const int r2 = rr + (iy - 1) * lsqStep;
                            if (r2 < rLoF || r2 > rHiF)
                                continue;
                            float s8[8];
                            scoreRow8(vv, gxP[lowest0].ptr<float>(0),
                                      gyP[lowest0].ptr<float>(0), strideP[lowest0],
                                      r2 + padP[lowest0], cc - lsqStep + padP[lowest0],
                                      minContrast2, mode, -1.f, 1.f, s8);
                            for (int ix = 0; ix < 3; ++ix)
                            {
                                const int c2 = cc + (ix - 1) * lsqStep;
                                if (c2 < cLoF || c2 > cHiF)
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
            double na = c.angle + da * ag[lowest0].step;
            if (fullCircleModel)
            {
                na = ag[lowest0].start +
                     std::fmod(na - ag[lowest0].start + 4.0 * twoPi, twoPi);
                if (na >= ag[lowest0].start + twoPi)
                    na -= twoPi;
            }
            double nsr =
                c.scaleR + dsr * (sg[lowest0].n > 1 ? sg[lowest0].step : 0.0);
            double nsc = useAniso
                             ? c.scaleC + dsc * (cg[lowest0].n > 1 ? cg[lowest0].step : 0.0)
                             : nsr;
            nsr = std::max(model.scaleMin, std::min(model.scaleMax, nsr));
            if (useAniso)
                nsc = std::max(model.anisoMin, std::min(model.anisoMax, nsc));
            else
                nsc = nsr;

            if (nr >= rLoF && nr <= rHiF && nc >= cLoF && nc <= cHiF)
            {
                // HALCON 的 IPFitShapeModelLeastSquares 只把 (row,col,angle,
                // scale,aniso) 更新为连续位姿，**不修改记录 +56 的 score**
                // （反编译 13373 的调用只传位姿字段；cap_s090 的 golden score
                // 0.921259339 与 L0 离散候选分数完全相等，探针已验证）。
                // 因此输出用 LSQ 位姿 + 该层离散分数，不做连续重打分。
                out.row = nr;
                out.col = nc;
                out.angle = na;
                out.scaleR = nsr;
                out.scaleC = nsc;
                out.score = c.score;
                out.lsqTrust = (ok || lsqMoved);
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

    const double tSub = nowMs();
    const double levelFactor = (double)(1 << lowest0);

    // 最终位姿目前是最低层坐标，转回原图（level 0）坐标。
    if (lowest0 > 0)
    {
        for (Pose& p : finalPoses)
        {
            p.row *= levelFactor;
            p.col *= levelFactor;
        }
    }

    // ---------------- HALCON 第二级亚像素（least_squares）
    // 第一阶段（分数面二次 LSQ）之后，对每个候选在全分辨率图像上做
    // “边缘搜索 + 稳健 LSQ”。未知量个数由模型的范围决定（sub_1823C2820）：
    // 角度/尺度各向同性 → 2/3/4 元；aniso 范围非退化 → 5 元。
    // 固定角度的 3 元尺度/固定列的 aniso 等分支尚未复刻，遇到时保持第一阶段。
    if (doSubpixel && subSpec.leastSquares && !model.levels.empty())
    {
        const double kVarEps = 1.1920928955078125e-7;   // 2^-23（HALCON 判据）
        const bool angleVar = std::fabs(model.angleExtent) > kVarEps;
        const bool scaleVar = std::fabs(model.scaleMax - model.scaleMin) > kVarEps;
        const bool anisoVar = std::fabs(model.anisoMax - model.anisoMin) > kVarEps;
        int s2Mode = 0;
        if (!model.anisoEnabled)
            s2Mode = scaleVar ? (angleVar ? 4 : 0) : (angleVar ? 3 : 2);
        else if (angleVar && scaleVar && anisoVar)
            s2Mode = 5;
        // HALCON 的第二级用 `level+0x48` 的全分辨率轮廓点表（细化前边缘
        // 区域，razors 121 点），不是评分点表；旧模型文件没有该表时退回
        // 评分点（精度差 ~0.03px，见 GAP 第三十六轮）。
        const std::vector<ModelPoint>& s2Pts =
            model.levels[0].contourPoints.size() >= 6 ? model.levels[0].contourPoints
                                                      : model.levels[0].points;
        if (s2Mode > 0 && s2Pts.size() >= 6)
        {
            const float s2Thr = (float)(int)std::lround(model.minContrastUsed);
            const double s2AngStep = model.levels[0].angleStep;
            const double s2SclStep = model.levels[0].scaleStep;
            const double s2AniStep = model.levels[0].anisoStep;
            // HALCON sub_1823C2820 的入口早停（反编译 23302-23305）：候选
            // 位姿落在模型角度/尺度/aniso 范围的边界上时不做第二级
            // （否则 LSQ 会把它推到范围外）。比较是逐 double 相等。
            const double kTwoPiEps = 6.283185187970297;
            const bool fullCircleS2 = model.angleExtent >= kTwoPiEps;
            const bool anisoRangeUsed =
                model.anisoEnabled && anisoVar &&
                !(model.anisoMin == 0.0 || model.anisoMax == 0.0) &&
                !(!scaleVar && !anisoVar);
#pragma omp parallel for schedule(dynamic, 4)
            for (int i = 0; i < (int)finalPoses.size(); ++i)
            {
                const Pose& q = finalPoses[i];
                const bool atAngle =
                    angleVar && !fullCircleS2 &&
                    (q.angle == model.angleStart ||
                     q.angle == model.angleStart + model.angleExtent);
                const bool atScale =
                    scaleVar && (q.scaleR == model.scaleMin || q.scaleR == model.scaleMax);
                const bool atAniso =
                    anisoRangeUsed &&
                    (q.scaleC == model.anisoMin || q.scaleC == model.anisoMax);
                if (atAngle || atScale || atAniso)
                    continue;
                stage2Refine(pyr[0], s2Pts, finalPoses[i], s2Thr, s2Mode, s2AngStep,
                             s2SclStep, s2AniStep);
            }
        }
    }

    // NumMatches=0 时 HALCON 关闭整个候选管理（`if (a13 > 0)` 守卫），
    // 直接返回全部过阈值候选：Src10 实测 HALCON n=0 → 161 条，恰好等于
    // 我们不做最终桶合并的条数；n=200 时两边都是 154 条。因此桶合并也
    // 必须挂在 NumMatches>0 下。
    if (sbmHalconQuota() && numMatches > 0)
    {
        // HALCON 最终层合并：空间桶（含 3×3 邻域）只保留最高分记录，
        // 再由 NumMatches 分数带兜底（HALCON_CANDIDATES_NMS.md §9.4）。
        double cellH = 0, cellW = 0;
        // 最终层桶合并**默认关闭**（第五十九轮）：反编译里没有“同桶位姿合并”
        // 的证据，桶只用于配额删除时的链维护；实测按模型包围盒做距离合并会
        // 把大模板（brake bike 的 222px 单元）的多个真实实例合并成 1 个。
        // 现在只做 L0 的分数带配额（HALCON 在 L0 的 copy 入口同样做 0.9 带
        // 裁剪），重叠由结果级 NMS 处理。`SBM_FINAL_MERGE=1` 可恢复旧行为。
        static const bool finalMerge = std::getenv("SBM_FINAL_MERGE") != nullptr;
        if (finalMerge && halconMergeCell(model, top - 1, cellH, cellW))
        {
            halconFinalBucketMerge(finalPoses, cellH, cellW);
            applyHalconLevelQuota(finalPoses, 0, numMatches);
            if (sbmDebug())
                std::fprintf(stderr, "[dbg] halcon merge cell=%.2fx%.2f -> %zu\n",
                             cellH, cellW, finalPoses.size());
        }
        else
        {
            applyHalconLevelQuota(finalPoses, 0, numMatches);
            if (sbmDebug())
                std::fprintf(stderr, "[dbg] final quota -> %zu\n", finalPoses.size());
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
                     "nms2=%.1f total=%.1f view=%.1f nview=%d cache=%zu build=%.1f mcnt=%d\n",
                     tPyr - tStart, tGrad - tPyr, tTop - tGrad, tNms - tTop, tRef - tNms,
                     tSub - tRef, tEnd - tSub, tEnd - tStart, viewNs.load() / 1e6,
                     viewCnt.load(), (size_t)vcache->map.size(),
                     viewMissNs.load() / 1e6, viewMissCnt.load());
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
const char kMagicV5[8] = {'H', 'S', 'M', 'O', 'D', 'E', 'L', '5'};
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
    f.write(kMagicV5, 8);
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
        wr(f, (int)lv.contourPoints.size());
        for (const ModelPoint& p : lv.contourPoints)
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
    const bool v5 = std::memcmp(magic, kMagicV5, 8) == 0;
    const bool v4 = v5 || std::memcmp(magic, kMagicV4, 8) == 0;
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
        if (v5)
        {
            int nc = 0;
            rd(f, nc);
            if (nc < 0 || nc > 10000000)
                throw std::runtime_error("shapeMatch: bad model file " + path);
            m.levels[i].contourPoints.resize(nc);
            for (int j = 0; j < nc; ++j)
            {
                ModelPoint& p = m.levels[i].contourPoints[j];
                rd(f, p.row); rd(f, p.col); rd(f, p.dRow); rd(f, p.dCol); rd(f, p.mag);
            }
        }
    }
    return m;
}

namespace {

/// mode 2/3 的均匀区选择：Deriche2 边缘幅值（IPEdges filter=deriche2，
/// 量化到 byte）→ 在区域 R 上取 Percent 分位值 q → 阈值 q（least_squares）
/// 或 round(3q)（mean）→ 选区（R ∩ {amp<=thr}）。与 CIPNoise.c 的
/// IPEdges + HRLBHisto + HPercentRange + IPBRLThresh 对应。
struct HomogeneousSelection
{
    cv::Mat mask;
    std::vector<int> pix;
    bool ok = false;
};

HomogeneousSelection selectHomogeneous(const NoiseContext& c, double percent,
                                       bool triple)
{
    HomogeneousSelection s;
    s.mask = cv::Mat::zeros(c.h, c.w, CV_8U);
    std::vector<int> gm((size_t)c.w * c.h);
    std::vector<int> hist(256, 0);
    // CIPNoise.c sub_181119480：选区幅值来自
    // IPEdges(filter=deriche2, alpha=0.5) → IPFBVDEAmpPhi（CD 导数幅值），
    // 不是 Sobel。1D 核/归一化/2D 组合与 edges_image('deriche2') 实测
    // 逐值一致（见 smooth_image.h 的 deriche2Amplitude 证据）。
    //
    // 【第四十轮修正】幅值图仍按整幅图计算（IPEdges 的 amp 是整幅图），
    // 但 m1b/sub_181119480 的**直方图与分位只统计区域 R**（见下），
    // 阈值化的输出也只在 R 内（IPBRLThresh 的 region 参数就是 R）。
    // 此前把直方图/N 用整个 domain 是真实图 least/mean 残差的根源。
    // byte 图走内部 IPFBVDEAmpPhi：其幅值修正表是 IPCDCorrection 的
    // flag≠0 表（与公开 edges_image / edges_sub_pix 的 sec 表不同，
    // 45°=4/3）。cdByteTable=true 选择该路径。
    //
    // 【oracle 2026-12-06 第七轮】CIPNoise.c sub_181119480 的原始调用是
    //   IPEdges(ctx, img, region, filter=2, type=1, alpha=0.5, 0, -1, -1,
    //           a10=1, a11=0, ampImage, dirImage, 0)
    // 其中 ampImage 由 HTmpImage(..., *a2=1 /*byte*/, ...) 建为 **byte 图**，
    // 故 type=1 = byte amp 平面、type=2 = float amp 平面。用 probe_amp_file
    // （<image> <out> <outT> <a10> <type>）实测：
    //   type=1 a10=1 → 与 cdByteTable（91 项 CD 表）四舍五入后 94.95%
    //                  （blister 262144 px，差值仅 −3..+3），P20 分位 q 完全
    //                  相同（q=10，hist 4281 vs 4263）；64×64 上 96.73%，
    //                  即 docstring 里的 3962/4096。
    //   type=2 a10=0 → 与 3143 项 sec 表**逐值一致**（262143/262144）。
    //   两者互差 +3.07%（a10=0 更高），即 a10 是「CD 表 / sec 表」的选择位，
    //   type 是「byte / float 平面」的选择位。
    // 结论：噪声选区用的就是 cdByteTable 路径，当前默认值是对的。
    // 早期「HALCON 内部 amp 高 ~3%」的结论是拿 type=2/a10=0（float 链路）
    // 当 oracle 造成的测量错误，已被本节推翻。HV_NOISE_AMP_SEC=1 仅作为
    // 反向诊断保留（改走 sec 表会让真实图 σ 略降但破坏 noise golden）。
    //
    // 【2026-12-06 第四十一轮】试过「按 region run 独立递推」的 region 版
    // 幅值（`hv::deriche2AmplitudeRegion`），但实测与 HALCON 的 region 版
    // byte amp 只有 65% 逐值（大量 ±1..4 + run 端点 ±200），σ 反而变差
    // （blister least_squares rel 0.098% → 9.8%）⇒ 说明 HALCON 对 region
    // 的递推边界处理不是「每个 run 独立 reflect-101」（见 §G.55）。
    // 默认仍用全域幅值（rel 0.098%/0.31%）；region 版保留为诊断开关。
    const bool ampSecTable = std::getenv("HV_NOISE_AMP_SEC") != nullptr;
    cv::Mat amp;
    if (std::getenv("HV_AMP_WORKER"))
    {
        cv::Mat mask(c.h, c.w, CV_8U, cv::Scalar(0));
        for (const NoiseContext::Span& sp : c.spans)
            for (int x = sp.x0; x <= sp.x1; ++x)
                mask.at<uchar>(sp.row, x) = 255;
        amp = hv::deriche2AmplitudeRegionWorker(c.gray, 0.5, mask);
    }
    else if (std::getenv("HV_DUMP_DREG"))
    {
        cv::Mat mask(c.h, c.w, CV_8U, cv::Scalar(0));
        for (const NoiseContext::Span& sp : c.spans)
            for (int x = sp.x0; x <= sp.x1; ++x)
                mask.at<uchar>(sp.row, x) = 255;
        auto dumpPlane = [](const char* fn, const cv::Mat& m) {
            FILE* f = std::fopen(fn, "w");
            if (!f)
                return;
            std::fprintf(f, "%d %d\n", m.cols, m.rows);
            for (int y = 0; y < m.rows; ++y)
            {
                for (int x = 0; x < m.cols; ++x)
                    std::fprintf(f, "%.12g ", m.at<double>(y, x));
                std::fprintf(f, "\n");
            }
            std::fclose(f);
        };
        dumpPlane("build/dregX.txt",
                  hv::deriche2DerivRawRegion(c.gray, 0.5, 1, mask));
        dumpPlane("build/dregY.txt",
                  hv::deriche2DerivRawRegion(c.gray, 0.5, 0, mask));
    }
    else if (std::getenv("HV_NOISE_AMP_MASKED"))
    {
        cv::Mat masked = c.gray.clone();
        std::vector<uchar> keep((size_t)c.w * c.h, 0);
        for (const NoiseContext::Span& sp : c.spans)
            for (int x = sp.x0; x <= sp.x1; ++x)
                keep[(size_t)sp.row * c.w + x] = 1;
        for (int y = 0; y < c.h; ++y)
            for (int x = 0; x < c.w; ++x)
                if (!keep[(size_t)y * c.w + x])
                    masked.at<uchar>(y, x) = 0;
        amp = hv::deriche2Amplitude(masked, 0.5, true, false,
                                    /*cdByteTable=*/!ampSecTable);
    }
    else if (std::getenv("HV_NOISE_AMP_REGION2"))
    {
        cv::Mat rmask = cv::Mat::zeros(c.h, c.w, CV_8U);
        for (const NoiseContext::Span& sp : c.spans)
            rmask.row(sp.row).colRange(sp.x0, sp.x1 + 1).setTo(255);
        // 诊断：先把区域膨胀 M 像素再递推（HALCON 可能在 run 端点外多取
        // 若干实际样本做 prologue；M=0 即逐 run 独立）。
        // 支持 "Mx,My" 非对称膨胀（列/行方向）。
        int M = 0, My = -1;
        if (const char* e = std::getenv("HV_NOISE_AMP_DILATE"))
        {
            M = std::atoi(e);
            const char* comma = std::strchr(e, ',');
            My = (comma && comma[1]) ? std::atoi(comma + 1) : M;
        }
        if (My < 0)
            My = M;
        if (M > 0 || My > 0)
            cv::dilate(rmask, rmask,
                       cv::getStructuringElement(cv::MORPH_RECT,
                                                 cv::Size(2 * M + 1, 2 * My + 1)));
        // 第四十二轮：HV_AMPREG_MODE=1 用「截断上下文重启」模型（§G.56），
        // 否则用旧的逐 run 独立版。
        if (std::getenv("HV_AMPREG_MODE"))
            amp = hv::deriche2AmplitudeRegionCtx(c.gray, 0.5, rmask,
                                                 /*cdByteTable=*/!ampSecTable);
        else
            amp = hv::deriche2AmplitudeRegion(c.gray, 0.5, rmask,
                                              /*cdByteTable=*/!ampSecTable);
    }
    else
    {
        amp = hv::deriche2Amplitude(c.gray, 0.5, true, false,
                                    /*cdByteTable=*/!ampSecTable);
    }
    for (int y = 0; y < c.h; ++y)
        for (int x = 0; x < c.w; ++x)
        {
            int m = (int)std::floor(amp.at<double>(y, x) + 0.5);
            if (m > 255)
                m = 255;
            gm[(size_t)y * c.w + x] = m;
        }
    if (std::getenv("HV_NOISE_DUMP_AMP"))
    {
        FILE* fa = std::fopen("build/our_amp_byte.txt", "w");
        if (fa)
        {
            for (int y = 0; y < c.h; ++y)
            {
                for (int x = 0; x < c.w; ++x)
                    std::fprintf(fa, "%d ",
                                 (int)gm[(size_t)y * c.w + x]);
                std::fprintf(fa, "\n");
            }
            std::fclose(fa);
        }
        FILE* ff = std::fopen("build/our_amp_float.txt", "w");
        if (ff)
        {
            for (int y = 0; y < c.h; ++y)
            {
                for (int x = 0; x < c.w; ++x)
                    std::fprintf(ff, "%.6f ", amp.at<double>(y, x));
                std::fprintf(ff, "\n");
            }
            std::fclose(ff);
        }
    }
    // 【2026-12-06 第四十轮】m1b（sub_181119E20）与 sub_181119480 的
    // 直方图/阈值都在**区域 R** 上做（probe_noise_chain 实测：算子传给 m1b
    // 的 region 与 buildNoiseContext 的 R 逐像素一致），因此：
    //   N = |R|、K=(int)(Percent*N/100+0.5)、q = 累计 **严格大于** K 的首箱；
    //   选区 = {p ∈ R : amp(p) <= q}（mean 为 <= round(3q)）。
    // 此前用整个 domain 的直方图/N 是真实图上 least/mean 残差的根源。
    for (int p : c.pix)
        ++hist[(size_t)gm[(size_t)p]];
    // 诊断（旧轮次保留）：HV_NOISE_PCT_N=1 时改用 inner domain 当 N。
    const int64_t nPercent =
        std::getenv("HV_NOISE_PCT_N")
            ? (int64_t)std::max(0, c.w - 2) * (int64_t)std::max(0, c.h - 2)
            : (int64_t)c.pix.size();
    const int kCount =
        (int)std::floor((double)nPercent * percent / 100.0 + 0.5);
    long long cum = 0;
    int q = 255;
    for (int v = 0; v < 256; ++v)
    {
        cum += hist[(size_t)v];
        if (cum > kCount)
        {
            q = v;
            break;
        }
    }
    int thr = triple ? (int)std::floor((double)q * 3.0 + 0.5) : q;
    if (std::getenv("HV_NOISE_DUMP_SEL"))
    {
        std::fprintf(stderr,
                     "[noise.sel] N=%lld K=%d q=%d thr=%d triple=%d\n",
                     (long long)nPercent, kCount, q, thr, (int)triple);
        long long zeros = hist[0];
        long long areaT = 0;
        for (int v = 0; v <= thr; ++v)
            areaT += hist[(size_t)v];
        std::fprintf(stderr,
                     "[noise.sel] Rzeros=%lld area(<=thr)=%lld "
                     "area(1..thr)=%lld\n",
                     zeros, areaT, areaT - zeros);
        for (int t = std::max(0, thr - 6); t <= std::min(255, thr + 6);
             ++t)
        {
            long long ca = 0;
            for (int v = 0; v <= t; ++v)
                ca += hist[(size_t)v];
            std::fprintf(stderr, "[noise.sel] thr=%d area=%lld excl0=%lld\n",
                         t, ca, ca - zeros);
        }
    }
    if (thr > 255)
        thr = 255;
    // 诊断（默认 0）：真实图上我们的 byte amp 与 HALCON 内部 amp 可能有
    // ±1 的整度差，导致 q 差 1 个 bin、thr=3q 差 3，从而选区明显不同。
    // 用 HV_NOISE_THR_SHIFT 扫描可量化该敏感度（见 todo §G.31）。
    if (const char* sh = std::getenv("HV_NOISE_THR_SHIFT"))
        thr += std::atoi(sh);
    // 比较方式：默认 `<=`（HALCON 的真实规则，见下），严格 `<` 只作诊断。
    // 【负结果，勿再改默认值】第二十三轮曾试过改成严格 `<`：
    //   - 真实图 blister 上 least_squares 的 σ 相对差从 +7.41% 降到 +1.95%，
    //     五个 Percent 档位全部"改善"；
    //   - 但 `vision_tests` 的 6 个逐位 golden 立刻变红：
    //     estimate_noise.golden.least_squares.10 46.227811 vs want 46.889384、
    //     .25 47.198052 vs 47.685543、.50 49.924498 vs 50.282904、
    //     noise2.UNI.least_squares.10 65.383319 vs 66.183679、
    //     noise2.LOW.least_squares.10/.25 4.305338 vs 4.218714。
    //   ⇒ `<=` 才是 HALCON 的规则（那些 golden 用 `<=` 时逐位一致）；
    //     真实图上的"改善"只是恰好补偿了我们 byte amp 的偏差，不是正确性。
    // HV_NOISE_STRICT=1/0 可强制切换，仅作诊断用。
    bool strictLess = false;
    if (const char* e = std::getenv("HV_NOISE_STRICT"))
        strictLess = (std::atoi(e) != 0);
    long long nSelected = 0;
    for (int p : c.pix)
    {
        if (strictLess ? (gm[(size_t)p] < thr) : (gm[(size_t)p] <= thr))
        {
            s.mask.at<uchar>(p / c.w, p % c.w) = 1;
            ++nSelected;
            s.pix.push_back(p);
        }
    }
    s.ok = nSelected >= 50;
    if (std::getenv("SBM_NOISE_TRACE"))
        std::fprintf(stderr,
                     "[noise.trace] percent=%.1f triple=%d N=%lld q=%d thr=%d "
                     "sel=%lld\n",
                     percent, (int)triple, (long long)c.pix.size(), q, thr,
                     nSelected);
    return s;
}

/// least_squares：按内部 `sub_18111A220` 的逐像素公式精确复刻。
/// 每像素 3×3（a..i）：
///   p = ((g+h+i)-(a+b+c))/6，q = ((c+f+i)-(a+d+g))/6，
///   m = Σ/9，pred(dy,dx) = m + p·dy − q·dx（a..i 的符号见下），
///   res = v − pred，RSS = Σres² − (Σres)²/9（常数 0x1836F0AC0=6、
///   0x1836F0AC8=9），累加 `0.125·RSS`（0x1836F0AD0=0.125），
///   finalization `sigma = sqrt(Σ0.125·RSS/N)`（0x18111A65B）。
/// 选区 = m1b（sub_181119E20）在 `amp<=round(low)` 上得到、并按
/// mean 一样裁剪到 1..w−2/1..h−2。用 HALCON 内部 worker（probe_ls：
/// m1b + sub_18111A1D0，选区裁剪 1px）对结构图复现
/// 46.889384/47.685543/50.282904，与 golden 逐位一致。
double leastSquaresSigma(const NoiseContext& c, const HomogeneousSelection& s)
{
    double total = 0.0;
    int cnt = 0;
    for (int p : s.pix)
    {
        const int y = p / c.w, x = p % c.w;
        const double a = c.gray.at<uchar>(y - 1, x - 1);
        const double b = c.gray.at<uchar>(y - 1, x);
        const double cc = c.gray.at<uchar>(y - 1, x + 1);
        const double d = c.gray.at<uchar>(y, x - 1);
        const double e = c.gray.at<uchar>(y, x);
        const double f = c.gray.at<uchar>(y, x + 1);
        const double g = c.gray.at<uchar>(y + 1, x - 1);
        const double h = c.gray.at<uchar>(y + 1, x);
        const double i = c.gray.at<uchar>(y + 1, x + 1);
        const double pp = ((g + h + i) - (a + b + cc)) / 6.0;
        const double qq = ((cc + f + i) - (a + d + g)) / 6.0;
        const double m = (a + b + cc + d + e + f + g + h + i) / 9.0;
        // 与 sub_18111A220 逐指令一致（注意 f 项也是 m−q）。
        const double pred[9] = {m - pp - qq, m - pp,      m - pp + qq,
                                m - qq,      m,          m - qq,
                                m + pp - qq, m + pp,     m + pp + qq};
        const double vals[9] = {a, b, cc, d, e, f, g, h, i};
        double rss = 0.0, sr = 0.0;
        for (int k = 0; k < 9; ++k)
        {
            const double r = vals[k] - pred[k];
            rss += r * r;
            sr += r;
        }
        rss -= sr * sr / 9.0;
        total += 0.125 * rss;
        ++cnt;
    }
    return cnt > 0 ? std::sqrt(total / (double)cnt) : 0.0;
}

/// mean：选区腐蚀到面积 >= 50，均值滤波后取差值标准差。
double meanSigma(const NoiseContext& c, const HomogeneousSelection& s)
{
    // 选区在进入腐蚀前被裁剪到 1..w-2/1..h-2（probe_full_chain 实测：
    // 裁剪 1px 后 thr=24/39/63 的 sigma 与 golden P10/25/50 逐位一致：
    // 35.793792 / 36.969760 / 49.135831；不裁剪则 P25/P50 偏 0.3%/2.8%）。
    // 直方图/阈值仍用整个 domain（见 selectHomogeneous）。
    cv::Mat sel = s.mask.clone();
    if (c.h > 2 && c.w > 2)
    {
        sel.row(0).setTo(0);
        sel.row(c.h - 1).setTo(0);
        sel.col(0).setTo(0);
        sel.col(c.w - 1).setTo(0);
    }
    cv::Mat er;
    int S = 17;
    // 诊断（默认关）：真实图上 σ 偏高时用于定位是哪一步引入的。
    // HV_NOISE_S 覆盖起始结构元尺寸；HV_NOISE_MS_ADD 给均值窗口尺寸加偏移。
    if (const char* e = std::getenv("HV_NOISE_S"))
        S = std::atoi(e);
    for (; S >= 3; S -= 2)
    {
        cv::erode(sel, er,
                  cv::getStructuringElement(cv::MORPH_RECT, cv::Size(S, S)),
                  cv::Point(-1, -1), 1, cv::BORDER_CONSTANT, cv::Scalar(0));
        if (std::getenv("SBM_NOISE_TRACE"))
            std::fprintf(stderr, "[noise.trace] erode S=%d area=%d\n", S,
                         cv::countNonZero(er));
        if (cv::countNonZero(er) >= 50)
            break;
    }
    if (S < 3)
    {
        er = sel;
        S = 3;
    }
    // CIPNoise.c sub_181119840：ms=2*(S-2)+5；IPBMean 输出 byte（四舍五入），
    // IPBSub 计算 (x-mean+128) 的 byte 差，HRLBGrey 在腐蚀区域上取总体标准差。
    const int ms = 2 * (S - 2) + 5 +
                   (std::getenv("HV_NOISE_MS_ADD")
                        ? std::atoi(std::getenv("HV_NOISE_MS_ADD"))
                        : 0);
    cv::Mat gray64, mean;
    c.gray.convertTo(gray64, CV_64F);
    // IPBMean（sub_18179BB80 → IPBGMean）的边界是 reflect-101
    // （probe_ibmean2 的斜坡实测：i<0→-i、i>=n→2n-2-i；与 IPBMean
    // 输出逐值一致 106/106、944/947）。
    //
    // 诊断（2026-12-06 第七轮）：IPBMean 带 region 参数时，窗口均值可能是
    // 「窗口 ∩ region 的像素和 / 像素数」而不是「整窗和 / ms²」。两者在
    // 矩形满域选区上等价（镜像边界复制的是域内像素），所以 golden 无法
    // 区分；在真实图的不规则腐蚀选区上差异很大，正是本轮 σ 偏高 10% 的
    // 候选原因。HV_NOISE_MASKMEAN=1 切换到掩膜归一化。
    if (std::getenv("HV_NOISE_MASKMEAN"))
    {
        cv::Mat erd;
        er.convertTo(erd, CV_64F);
        cv::Mat gsum, msum, isum, imask;
        cv::multiply(gray64, erd, gsum);
        cv::integral(gsum, isum, CV_64F);
        cv::integral(erd, imask, CV_64F);
        auto rectSum = [](const cv::Mat& ii, int y0, int y1, int x0, int x1) {
            // ii 是 (h+1)x(w+1) 积分图，坐标已含 +1 偏移。
            return ii.at<double>(y1 + 1, x1 + 1) - ii.at<double>(y0, x1 + 1) -
                   ii.at<double>(y1 + 1, x0) + ii.at<double>(y0, x0);
        };
        const int hw = ms / 2;
        mean.create(c.h, c.w, CV_64F);
        for (int y = 0; y < c.h; ++y)
            for (int x = 0; x < c.w; ++x)
            {
                const int y0 = std::max(0, y - hw), y1 = std::min(c.h - 1, y + hw);
                const int x0 = std::max(0, x - hw), x1 = std::min(c.w - 1, x + hw);
                const double cnt = rectSum(imask, y0, y1, x0, x1);
                mean.at<double>(y, x) =
                    cnt > 0.5 ? rectSum(isum, y0, y1, x0, x1) / cnt
                              : gray64.at<double>(y, x);
            }
    }
    else
        cv::blur(gray64, mean, cv::Size(ms, ms), cv::Point(-1, -1),
                 cv::BORDER_REFLECT_101);
    double sum = 0.0, sum2 = 0.0;
    int cnt = 0;
    for (int y = 0; y < c.h; ++y)
        for (int x = 0; x < c.w; ++x)
            if (er.at<uchar>(y, x))
            {
                int mb = (int)std::floor(mean.at<double>(y, x) + 0.5);
                mb = std::max(0, std::min(255, mb));
                int d = (int)std::floor((double)c.gray.at<uchar>(y, x) - mb +
                                        128.5);
                d = std::max(0, std::min(255, d));
                sum += d;
                sum2 += (double)d * d;
                ++cnt;
            }
    if (cnt < 50)
        return 0.0;
    const double mu = sum / cnt;
    const double sg = std::sqrt(std::max(0.0, sum2 / cnt - mu * mu));
    if (std::getenv("SBM_NOISE_TRACE"))
        std::fprintf(stderr,
                     "[noise.trace] meanSigma S=%d er=%d ms=%d cnt=%d "
                     "sigma=%.6f\n",
                     S, cv::countNonZero(er), ms, cnt, sg);
    return sg;
}

} // namespace

/// 公开 API：estimate_noise(Image : : Method, Percent : Sigma)。
/// image 的整个矩形都视为 domain（HALCON 用图像 domain；需要模板 mask 时
/// 调用方应先裁出 ROI）。Percent 对 'foerstner'/'immerkaer' 不参与计算，
/// 但仍按 HALCON 包装的 1 < Percent <= 50 校验。
NoiseEstimate EstimateNoise(const cv::Mat& image, NoiseMethod method, double percent)
{
    NoiseEstimate out;
    out.method = method;
    out.percent = percent;

    // HALCON 算子包装：Percent 非法 -> 1302。
    if (!(percent > 1.0 && percent <= 50.0))
    {
        out.status = NoiseStatus::InvalidPercent;
        return out;
    }

    // 【2026-12-06 第四十轮】estimate_noise 的**所有 Method** 都先用
    // 「直方图选带 -> 阈值化 -> 3x3 腐蚀」选区 R（buildNoiseContext）：
    // mode 0/1 直接在 R 上统计；mode 2/3 再在 R 内选同质像素
    //（m1b / sub_181119480 的幅值直方图与阈值都以 R 为域）。
    // 证据：probe_noise_chain 实测算子传给 m1b 的 region == 本函数 R
    //（blister 4598 runs / 240390 px，逐像素一致），m1b 输出 region
    //（9353 runs / 49641 px）原样进入统计函数；详见 COMPARE_REPORT §4.25。
    const NoiseContext c = buildNoiseContext(image);
    if (!c.ok)
    {
        out.status = NoiseStatus::EstimateFailed;   // HALCON 3175
        return out;
    }
    if (method == NoiseMethod::LeastSquares || method == NoiseMethod::Mean)
    {
        const HomogeneousSelection s =
            selectHomogeneous(c, percent, method == NoiseMethod::Mean);
        if (!s.ok)
        {
            out.status = NoiseStatus::EstimateFailed;
            return out;
        }
        const double sigma = (method == NoiseMethod::LeastSquares)
                                 ? leastSquaresSigma(c, s)
                                 : meanSigma(c, s);
        if (!(sigma > 0.0))
        {
            out.status = NoiseStatus::EstimateFailed;
            return out;
        }
        out.sigma = sigma;
        out.status = NoiseStatus::Ok;
        return out;
    }
    if (method == NoiseMethod::Immerkaer)
    {
        out.sigma = immerkaerNoise(c);
        out.status = (out.sigma > 0.0) ? NoiseStatus::Ok
                                       : NoiseStatus::EstimateFailed;
        return out;
    }

    double tau = 0.0;
    if (!foerstnerNoise(c, immerkaerNoise(c), &tau) || !(tau > 0.0))
    {
        out.status = NoiseStatus::EstimateFailed;   // HALCON 3175
        return out;
    }
    out.sigma = 0.5 * std::sqrt(tau);
    out.status = NoiseStatus::Ok;
    return out;
}

NoiseEstimate EstimateNoise(const cv::Mat& image, const std::string& method, double percent)
{
    if (method == "foerstner")
        return EstimateNoise(image, NoiseMethod::Foerstner, percent);
    if (method == "immerkaer")
        return EstimateNoise(image, NoiseMethod::Immerkaer, percent);
    if (method == "least_squares")
        return EstimateNoise(image, NoiseMethod::LeastSquares, percent);
    if (method == "mean")
        return EstimateNoise(image, NoiseMethod::Mean, percent);

    NoiseEstimate out;
    out.status = NoiseStatus::InvalidMethod;        // HALCON 1301
    out.percent = percent;
    return out;
}

} // namespace shapeMatch
} // namespace match
