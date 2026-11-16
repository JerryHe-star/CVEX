// HALCON 20.11 create_ncc_model / find_ncc_model 的复现实现。
//
// 反编译依据（rea/_work/halcon_decomp/.../NCC.analysis.md）：
//   · 训练侧预生成每个离散角度的旋转模板（IPBImageTransform 只出现在创建侧）；
//   · 每层一张角度表，步长逐层翻倍、上限 π/16；
//   · 查找侧整数/浮点相关 + 局部窗口归一化，粗层全角度、细层只细化候选；
//   · 子像素 3×3×3 分数曲面（位置 ±1、角度 ±1 个该层步长）。
//
// 本实现：
//   · 训练期把模板量化为 int16（2 B/像素），查找时用 AVX2 的 16-bit lane
//     `_mm256_madd_epi16` 做整数点积（HALCON 的 pattern 记录同样是 int16 系数）；
//   · 粗层在模板面积/工作量较小时也走整数全图相关（8 个输出位置并行），
//     大模板才退回 OpenCV 浮点 matchTemplate 作为回退；
//   · 非顶层 pattern 在生成后立刻释放 float 模板，只保留 int16 系数；
//     每角度约 2 B/像素，与 HALCON 的 int16 pattern 记录一致；
//   · 局部和用自研的 band-parallel 积分图（OpenCV 的 integral 是串行的）；
//   · 顶层把“相关 + 分数缩放 + 阈值 + 3×3 局部极大”融合成一遍滚动行扫描；
//   · 细化用逐行能量上界做点积早停（Cauchy-Schwarz，严格剪枝），
//     位置窗口的 ΣI/ΣI² 只算一次、3 个角度共用；
//   · 不做 HALCON 的每视角训练期自标定；精度与速度对照见 README。

#define _CRT_SECURE_NO_WARNINGS

#include "nccMatch.h"

#include <opencv2/imgproc.hpp>
#include <opencv2/imgcodecs.hpp>

#if defined(__AVX2__) || defined(_M_AVX2)
#include <immintrin.h>
#define SBM_NCC_AVX2 1
#endif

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
#include <new>
#include <set>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace match {
namespace nccMatch {
namespace {

const double kPi = 3.14159265358979323846;

/// 顶层 int16 全图相关的最大乘加量（像素×模板像素×角度数）。
/// 超过该值说明粗层模板/搜索图较大，OpenCV 的 matchTemplate 更快，
/// 退回浮点路径；小模板/小图则走 int16 路径，省掉 float 相关图和转换。
const double kTopI16WorkLimit = 20.0e6;

bool nccDebug()
{
    static const bool v = std::getenv("SBM_NCC_DEBUG") != nullptr;
    return v;
}

/// 仅用于 A/B 对照：强制顶层走 OpenCV 浮点 matchTemplate。
bool nccForceFloatTop()
{
    static const bool v = std::getenv("SBM_NCC_TOP_FLOAT") != nullptr;
    return v;
}

double nowMs()
{
    using namespace std::chrono;
    return duration<double, std::milli>(steady_clock::now().time_since_epoch()).count();
}

#ifdef SBM_NCC_AVX2
/// 8 个 int32 lane 的水平求和（每个 lane 已含 2 个 int16 乘积）。
inline int64_t hsum256_epi32(__m256i v)
{
    __m128i lo = _mm256_castsi256_si128(v);
    __m128i hi = _mm256_extracti128_si256(v, 1);
    __m128i s = _mm_add_epi32(lo, hi);
    s = _mm_hadd_epi32(s, s);
    s = _mm_hadd_epi32(s, s);
    return (int64_t)_mm_cvtsi128_si32(s);
}
#endif

/// 并行积分图：sum = ΣI（CV_32S，图像过大时退回 CV_64F），sqsum = ΣI²（CV_64F）。
///
/// 做法：按行分 band，各 band 内独立做行前缀 + 行间累加；band 之间用
/// “上一 band 末行 + 偏移”补齐。band 内和 band 偏移都可 OpenMP 并行，
/// 而 cv::integral 是纯串行的（本机 532×1445 上 2.7ms）。
void integralU8(const cv::Mat& src, cv::Mat& sum, cv::Mat& sqsum)
{
    CV_Assert(src.type() == CV_8U);
    const int rows = src.rows, cols = src.cols;

    // int32 能放下整幅图的和才用 CV_32S（否则退回 double）。
    const bool sum32 = (double)rows * (double)cols * 255.0 < 2.0e9;
    sum.create(rows + 1, cols + 1, sum32 ? CV_32S : CV_64F);
    sqsum.create(rows + 1, cols + 1, CV_64F);

    {
        int* s0 = sum32 ? sum.ptr<int>(0) : nullptr;
        double* d0 = sum32 ? nullptr : sum.ptr<double>(0);
        double* q0 = sqsum.ptr<double>(0);
        for (int c = 0; c <= cols; ++c)
        {
            if (sum32)
                s0[c] = 0;
            else
                d0[c] = 0;
            q0[c] = 0;
        }
    }

    int T = 1;
#ifdef _OPENMP
    if (!omp_in_parallel())
        T = std::min(omp_get_max_threads(), std::max(1, rows / 16));
#endif
    int band = (rows + T - 1) / T;
    if (band < 1)
        band = 1;
    T = (rows + band - 1) / band;

#ifdef _OPENMP
#pragma omp parallel for schedule(static) if (T > 1)
#endif
    for (int t = 0; t < T; ++t)
    {
        const int r0 = t * band;
        const int r1 = std::min(rows, r0 + band);
        for (int r = r0; r < r1; ++r)
        {
            const uchar* ps = src.ptr<uchar>(r);
            const int* prevS = (r == r0 || !sum32) ? nullptr : sum.ptr<int>(r);
            const double* prevD = (r == r0 || sum32) ? nullptr : sum.ptr<double>(r);
            int* cs = sum32 ? sum.ptr<int>(r + 1) : nullptr;
            double* ds = sum32 ? nullptr : sum.ptr<double>(r + 1);
            const double* prevQ = (r == r0) ? nullptr : sqsum.ptr<double>(r);
            double* qs = sqsum.ptr<double>(r + 1);

            int run = 0;
            double runQ = 0.0;
            if (sum32)
            {
                cs[0] = 0;
                if (r == r0)
                    for (int c = 0; c < cols; ++c)
                    {
                        const int v = ps[c];
                        run += v;
                        runQ += (double)v * v;
                        cs[c + 1] = run;
                        qs[c + 1] = runQ;
                    }
                else
                    for (int c = 0; c < cols; ++c)
                    {
                        const int v = ps[c];
                        run += v;
                        runQ += (double)v * v;
                        cs[c + 1] = run + prevS[c + 1];
                        qs[c + 1] = runQ + prevQ[c + 1];
                    }
            }
            else
            {
                ds[0] = 0;
                if (r == r0)
                    for (int c = 0; c < cols; ++c)
                    {
                        const int v = ps[c];
                        run += v;
                        runQ += (double)v * v;
                        ds[c + 1] = (double)run;
                        qs[c + 1] = runQ;
                    }
                else
                    for (int c = 0; c < cols; ++c)
                    {
                        const int v = ps[c];
                        run += v;
                        runQ += (double)v * v;
                        ds[c + 1] = (double)run + prevD[c + 1];
                        qs[c + 1] = runQ + prevQ[c + 1];
                    }
            }
            qs[0] = 0;
        }
    }

    // 每个 band 的偏移 = 前面所有 band 的末行之和；先串行求出偏移，再并行加。
    if (T > 1)
    {
    std::vector<std::vector<int>> offS(sum32 ? T : 0);
    std::vector<std::vector<double>> offD(sum32 ? 0 : T);
    std::vector<std::vector<double>> offQ(T);
    std::vector<int> curS(sum32 ? cols : 0, 0);
    std::vector<double> curD(sum32 ? 0 : cols, 0.0);
    std::vector<double> curQ(cols, 0.0);
    for (int t = 1; t < T; ++t)
    {
        const int r0 = t * band;
        if (sum32)
        {
            const int* ps = sum.ptr<int>(r0);
            offS[t].resize(cols);
            for (int c = 1; c <= cols; ++c)
                curS[c - 1] += ps[c], offS[t][c - 1] = curS[c - 1];
        }
        else
        {
            const double* pd = sum.ptr<double>(r0);
            offD[t].resize(cols);
            for (int c = 1; c <= cols; ++c)
                curD[c - 1] += pd[c], offD[t][c - 1] = curD[c - 1];
        }
        const double* pq = sqsum.ptr<double>(r0);
        offQ[t].resize(cols);
        for (int c = 1; c <= cols; ++c)
            curQ[c - 1] += pq[c], offQ[t][c - 1] = curQ[c - 1];
    }

#ifdef _OPENMP
#pragma omp parallel for schedule(static) if (T > 1)
#endif
    for (int t = 1; t < T; ++t)
    {
        const int r0 = t * band;
        const int r1 = std::min(rows, r0 + band);
        const int* os = sum32 ? offS[t].data() : nullptr;
        const double* od = sum32 ? nullptr : offD[t].data();
        const double* oq = offQ[t].data();
        for (int r = r0 + 1; r <= r1; ++r)
        {
            if (sum32)
            {
                int* cs = sum.ptr<int>(r);
                for (int c = 1; c <= cols; ++c)
                    cs[c] += os[c - 1];
            }
            else
            {
                double* ds = sum.ptr<double>(r);
                for (int c = 1; c <= cols; ++c)
                    ds[c] += od[c - 1];
            }
            double* qs = sqsum.ptr<double>(r);
            for (int c = 1; c <= cols; ++c)
                qs[c] += oq[c - 1];
        }
    }
    }

    if (std::getenv("SBM_NCC_VERIFY_INTEGRAL"))
    {
        cv::Mat s2, q2;
        cv::integral(src, s2, q2, CV_64F);
        double maxS = 0.0, maxQ = 0.0;
        for (int r = 0; r <= rows; ++r)
            for (int c = 0; c <= cols; ++c)
            {
                const double a = sum32 ? (double)sum.ptr<int>(r)[c] : sum.ptr<double>(r)[c];
                maxS = std::max(maxS, std::fabs(a - s2.at<double>(r, c)));
                maxQ = std::max(maxQ, std::fabs(sqsum.ptr<double>(r)[c] - q2.at<double>(r, c)));
            }
        std::fprintf(stderr, "[ncc] integral verify %dx%d bands=%d maxSumErr=%.0f maxSqErr=%.0f\n",
                     cols, rows, T, maxS, maxQ);
    }
}

/// 积分图上的矩形和（支持 CV_32S / CV_64F 两种 sum）。
inline double rectSumD(const cv::Mat& s, int r, int c, int h, int w)
{
    if (s.type() == CV_32S)
        return (double)((int64_t)s.at<int>(r + h, c + w) - s.at<int>(r, c + w) -
                        s.at<int>(r + h, c) + s.at<int>(r, c));
    return s.at<double>(r + h, c + w) - s.at<double>(r, c + w) - s.at<double>(r + h, c) +
           s.at<double>(r, c);
}

cv::Mat toGrayNcc(const cv::Mat& src)
{
    if (src.empty())
        throw std::invalid_argument("nccMatch: empty image");
    cv::Mat img;
    if (src.channels() == 1)
        img = src;
    else if (src.channels() == 3)
        cv::cvtColor(src, img, cv::COLOR_BGR2GRAY);
    else if (src.channels() == 4)
        cv::cvtColor(src, img, cv::COLOR_BGRA2GRAY);
    else
        throw std::invalid_argument("nccMatch: unsupported channel count");
    if (img.depth() != CV_8U)
    {
        cv::Mat tmp;
        img.convertTo(tmp, CV_8U);
        img = tmp;
    }
    return img;
}

/// HALCON IPCreatePyramid 的 2x2 均值下采样（与 shapeMatch 的
/// reduceHalfHalcon 相同，CIPPyramid.c；已用 dump_pyramid 逐像素验证）：
///   out(r,c) = (I(2r,2c) + I(2r,2c+1) + I(2r+1,2c) + I(2r+1,2c+1) + 2) >> 2
/// 尺寸 floor(w/2) x floor(h/2)。NCC 的 create_ncc_model 用的是同一个
/// IPCreatePyramid（CIPMatchNCC.c:6873/8228），不是 OpenCV 的 Gaussian pyrDown。
static cv::Mat reduceHalfNcc(const cv::Mat& src)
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

std::vector<cv::Mat> buildPyramidNcc(const cv::Mat& gray, int levels)
{
    std::vector<cv::Mat> pyr(levels);
    pyr[0] = gray;
    for (int l = 1; l < levels; ++l)
        pyr[l] = reduceHalfNcc(pyr[l - 1]);
    return pyr;
}

double autoAngleStepNcc(double maxRadius)
{
    if (maxRadius <= 1.0)
        return kPi / 16.0;
    double s = 2.0 / maxRadius;
    // HALCON 的自动步长上限是 π/16（反编译 0.19634954）；下限 π/720
    // 是工程保护，避免超大模板自动生成不可行数量的角度。
    s = std::min(s, kPi / 16.0);
    s = std::max(s, kPi / 720.0);
    return s;
}

/// 与 HALCON create_ncc_model 的角度归一化一致（CIPMatchNCC.c:6193-6195）：
/// 循环加减 2π，把角度留在 [-2π, 2π]。
double normalizeAngle2Pi(double a)
{
    const double twoPi = 2.0 * kPi;
    // 正常输入走与 HALCON 相同的区间判断；超大角度用 fmod 防止长循环。
    if (a > twoPi || a < -twoPi)
        a = std::fmod(a, twoPi);
    return a;
}

/// 把整圈模型的输出角度折回模型自己的 [start, start+2π) 区间。
/// 部分角度模型原样返回（pattern 角度本来就在模型区间内）。
double normalizeResultAngle(double a, double modelStart, double modelExtent)
{
    const double twoPi = 2.0 * kPi;
    if (modelExtent < twoPi - 1e-9)
        return a;
    double d = std::fmod(a - modelStart, twoPi);
    if (d < 0.0)
        d += twoPi;
    return modelStart + d;
}

/// HALCON 的逐层角度表：step 每层翻倍，上限 π/16；非整圈含两端，整圈不重复端点。
struct AngleGrid
{
    int n = 1;
    double start = 0.0;
    double step = 0.0;
    double angle(int i) const { return start + step * i; }
};

AngleGrid makeAngleGrid(double start, double extent, double baseStep, int level)
{
    AngleGrid g;
    g.start = start;
    if (extent <= 1e-12)
        return g;
    double step = std::min(kPi / 16.0, baseStep * (double)(1 << level));
    const double full = 2.0 * kPi;
    if (extent >= full - 1e-9)
    {
        g.n = std::max(2, (int)std::lround(extent / step));
        g.step = extent / g.n;
        // 和 HALCON 一样让 0° 落在角度网格上：整圈时把起始角向下取整到
        // 步长的整数倍（区间仍覆盖整圈）。否则 0° 只能落在两个 pattern 之间，
        // 细线/长条模板在 360° 搜索时会因为没有精确 0° pattern 而丢匹配。
        g.start = std::floor((-kPi) / g.step + 1e-12) * g.step;
    }
    else
    {
        g.n = std::max(2, (int)std::lround(extent / step) + 1);
        g.step = extent / (g.n - 1);
        const double end = start + extent;
        if (start <= 0.0 && end >= 0.0)
        {
            // 部分区间跨 0°：同样把起点拉到步长整数倍，并多保留一个角，
            // 避免区间末端被截掉；查找侧仍按请求范围过滤。
            g.start = std::floor(start / g.step + 1e-12) * g.step;
            g.n += 1;
        }
    }
    return g;
}

/// 把 float 模板量化到 int8，并计算逐行累计能量（早停上界用）。
/// 全 mask：h×w 稠密 templI8；部分 mask：只把 mask runs 内的系数紧凑
/// 放进 coeff（+coeffRowOffset），模型大小按 mask 像素数而不是外接矩形。
void quantizePattern(NccPattern& p)
{
    const int h = p.templ.rows, w = p.templ.cols;
    if (p.mask.empty())
        p.mask = TemplateMask::fullMask(w, h);
    const TemplateMask& m = p.mask;
    p.width = w;
    p.height = h;

    double maxAbs = 0.0;
    for (int r = 0; r < h; ++r)
    {
        const float* pf = p.templ.ptr<float>(r);
        for (int i = m.rowOffset[r]; i < m.rowOffset[r + 1]; ++i)
        {
            const MaskRun& run = m.runs[(size_t)i];
            const int end = std::min(w, run.start + run.length);
            for (int c = std::max(0, run.start); c < end; ++c)
                maxAbs = std::max(maxAbs, (double)std::fabs(pf[c]));
        }
    }

    const bool full = m.full();
    if (full)
    {
        p.templI8.create(h, w, CV_8S);
        p.templI8.setTo(0);
        p.coeff.clear();
        p.coeffRowOffset.clear();
    }
    else
    {
        p.templI8.release();
        p.coeff.clear();
        p.coeff.reserve((size_t)std::max(0, m.area));
        p.coeffRowOffset.assign((size_t)h + 1, 0);
    }

    p.rowEnergy.assign(h + 1, 0.0);
    p.rowSum.assign(h + 1, 0.0);

    // HALCON 对 byte 模板每角度存 1 B/像素（实测 Dst6 模型 ~696MB）；
    // 这里量化到 int8（K=127/maxAbs），AVX2 用 vpmovsxbw 展开成 int16 再 madd。
    const double K = maxAbs < 1e-15 ? 1.0 : 127.0 / maxAbs;
    double energy = 0.0;
    double coeffSum = 0.0;
    for (int r = 0; r < h; ++r)
    {
        const float* pf = p.templ.ptr<float>(r);
        signed char* pq = full ? p.templI8.ptr<signed char>(r) : nullptr;
        if (!full)
            p.coeffRowOffset[(size_t)r] = (int)p.coeff.size();
        double rowE = 0.0;
        for (int i = m.rowOffset[r]; i < m.rowOffset[r + 1]; ++i)
        {
            const MaskRun& run = m.runs[(size_t)i];
            const int end = std::min(w, run.start + run.length);
            for (int c = std::max(0, run.start); c < end; ++c)
            {
                int q = (int)std::lround((double)pf[c] * K);
                q = std::max(-127, std::min(127, q));
                if (full)
                    pq[c] = (signed char)q;
                else
                    p.coeff.push_back((signed char)q);
                const double f = (double)q / K;
                rowE += f * f;
                coeffSum += f;
            }
        }
        energy += rowE;
        p.rowEnergy[r + 1] = energy;
        p.rowSum[r + 1] = coeffSum;
    }
    if (!full)
        p.coeffRowOffset[(size_t)h] = (int)p.coeff.size();
    p.qScale = K;
    p.energyTotal = energy;
    // 统计量必须来自**量化后**的系数：低方差窗口（大片白背景）下，
    // float 模板的 sumT 与 int16 系数的 Σq/K 差一个量化残差，乘上 255
    // 后再除以很小的图像标准差，会把纯噪声窗口推成 1.0。用同一组 q
    // 计算 sumT/normT，常量窗口的分子才会精确抵消。
    p.sumT = coeffSum;
    p.normT = std::sqrt(energy);
}

/// 诊断开关：用 HALCON IPBImageTransform 的精确插值/坐标约定生成旋转模板
/// （SBM_NCC_HALCON_WARP=1）。默认关闭，A/B 通过后再定默认。
static bool nccHalconWarp()
{
    static const bool v = std::getenv("SBM_NCC_HALCON_WARP") != nullptr;
    return v;
}

/// 诊断开关：在 HALCON warp 基础上用“居中大画布”（P=ceil(hypot(W,H))+4），
/// 让旋转后的模板角部不被裁掉（SBM_NCC_PAD_CANVAS=1）。默认关闭。
static bool nccPadCanvas()
{
    static const bool v = std::getenv("SBM_NCC_PAD_CANVAS") != nullptr;
    return v;
}

/// HALCON IPBImageTransform（纯旋转，n=1 简单路径）的逐像素复刻：
/// 6-double 仿射矩阵按 (row,col) 顺序解释；目标像素中心逆映射后
/// sx=col∈[-0.5,W-0.5]、sy=row∈[-0.5,H-0.5] 才写出；双线性 +
/// (int)(v+0.5)。2026-11-15 与 HALCON create_ncc_model 的 pattern dump
/// 逐像素比对：平均差 0.0075、最大 1、非零像素数全等。
static void warpPatternHalcon(const cv::Mat& src, double angle, cv::Mat& dst,
                              cv::Mat* validOut = nullptr, int canvasW = 0,
                              int canvasH = 0)
{
    const int H = src.rows, W = src.cols;
    const int CW = canvasW > 0 ? canvasW : W;
    const int CH = canvasH > 0 ? canvasH : H;
    dst = cv::Mat(CH, CW, CV_8U, cv::Scalar(0));
    cv::Mat valid;
    if (validOut)
        valid = cv::Mat(CH, CW, CV_8U, cv::Scalar(0));
    const double c = std::cos(angle), s = std::sin(angle);
    const double cx = (W - 1) * 0.5, cy = (H - 1) * 0.5;
    // 与 cv::getRotationMatrix2D(center, +angle) 同一个视觉旋转
    // （OpenCV 的 M=[[c,s,tx],[-s,c,ty]] 作用在 (x=col,y=row)），
    // 换成 HALCON 的 (row,col) 顺序：row'= c*row - s*col + ty，
    // col'= s*row + c*col + tx。A/B：与旧 cv2 warp 相关 0.994；
    // 与 HALCON create_ncc_model 的 pattern dump 逐像素差 ≤1。
    const double offR = (CW > 0 || CH > 0) ? ((CH - 1) * 0.5 - cy) : 0.0;
    const double offC = (CW > 0 || CH > 0) ? ((CW - 1) * 0.5 - cx) : 0.0;
    const double tx = (1.0 - c) * cx - s * cy + offC;
    const double ty = s * cx + (1.0 - c) * cy + offR;
    cv::Mat M = (cv::Mat_<double>(2, 3) << c, -s, ty, s, c, tx);
    cv::Mat Mi;
    cv::invertAffineTransform(M, Mi);
    const double a00 = Mi.at<double>(0, 0), a01 = Mi.at<double>(0, 1),
                 a02 = Mi.at<double>(0, 2);
    const double a10 = Mi.at<double>(1, 0), a11 = Mi.at<double>(1, 1),
                 a12 = Mi.at<double>(1, 2);
    const double ox = 0.5 * (a00 + a01) - 0.5;
    const double oy = 0.5 * (a10 + a11) - 0.5;
    auto clampd = [](int v, int lo, int hi) { return std::max(lo, std::min(hi, v)); };
    for (int r = 0; r < CH; ++r)
    {
        uchar* po = dst.ptr<uchar>(r);
        for (int col = 0; col < CW; ++col)
        {
            const double sr = a00 * r + a01 * col + a02 + ox;
            const double sc = a10 * r + a11 * col + a12 + oy;
            if (sr < -0.5 || sc < -0.5 || sr > H - 0.5 || sc > W - 0.5)
                continue;
            const int yi = (int)sr, xi = (int)sc;
            double fy = sr - (double)yi, fx = sc - (double)xi;
            if (sr < 0.0) fy = sr + 1.0 - (double)yi;
            if (sc < 0.0) fx = sc + 1.0 - (double)xi;
            int y0 = (sr >= 0.5) ? yi : 0;
            if (sr >= (double)H) y0 = H - 1;
            int y1 = (sr >= 0.0) ? yi + 1 : 0;
            if (sr >= (double)(H - 1)) y1 = H - 1;
            int x0 = (sc >= 0.5) ? xi : 0;
            if (sc >= (double)W) x0 = W - 1;
            int x1 = (sc >= 0.0) ? xi + 1 : 0;
            if (sc >= (double)(W - 1)) x1 = W - 1;
            x0 = clampd(x0, 0, W - 1); x1 = clampd(x1, 0, W - 1);
            y0 = clampd(y0, 0, H - 1); y1 = clampd(y1, 0, H - 1);
            const double p00 = src.at<uchar>(y0, x0), p01 = src.at<uchar>(y0, x1);
            const double p10 = src.at<uchar>(y1, x0), p11 = src.at<uchar>(y1, x1);
            const double v0 = p00 + (p01 - p00) * fx;
            const double v1 = p10 + (p11 - p10) * fx;
            po[col] = (uchar)(int)(v0 + (v1 - v0) * fy + 0.5);
            if (validOut)
                valid.ptr<uchar>(r)[col] = 1;
        }
    }
    if (validOut)
        *validOut = valid;
}

/// 参考点的行列（pattern 画布坐标）：默认画布中心，HALCON 大画布用 (20,20) 偏移。
inline double patRefRow(const NccPattern& p)
{
    return p.refRow >= 0.0 ? p.refRow : (p.height - 1) * 0.5;
}
inline double patRefCol(const NccPattern& p)
{
    return p.refCol >= 0.0 ? p.refCol : (p.width - 1) * 0.5;
}

/// 预生成一个旋转模板；mean-removed，norm 用于 NCC 分母。
/// mask 非全 1 时：旋转 mask，均值/方差/归一化/系数都只按 mask 内像素算。
NccPattern makePattern(const cv::Mat& templ8u, const TemplateMask& mask0, double angle,
                       bool keepFloat, double halfStep = 0.0)
{
    const double cx = (templ8u.cols - 1) * 0.5;
    const double cy = (templ8u.rows - 1) * 0.5;
    const double deg = angle * 180.0 / kPi;
    cv::Mat rot, validMask;
    double refR = -1.0, refC = -1.0;
    if (nccHalconWarp())
    {
        // 实验路径：HALCON 精确插值/有效域。可选居中大画布，避免旋转角部
        // 被 W×H 画布裁掉（HALCON 用“相邻角 MIN +3”的更大画布）。
        if (nccPadCanvas() && mask0.full())
        {
            const int P = (int)std::ceil(
                              std::sqrt((double)templ8u.cols * templ8u.cols +
                                        (double)templ8u.rows * templ8u.rows)) + 4;
            warpPatternHalcon(templ8u, angle, rot, &validMask, P, P);
            refR = refC = (P - 1) * 0.5;
        }
        else
            warpPatternHalcon(templ8u, angle, rot, &validMask);
    }
    else
    {
        cv::Mat M = cv::getRotationMatrix2D(cv::Point2f((float)cx, (float)cy), deg, 1.0);
        cv::warpAffine(templ8u, rot, M, templ8u.size(), cv::INTER_LINEAR,
                       cv::BORDER_REPLICATE, cv::Scalar(0));
    }
    (void)halfStep;

    NccPattern p;
    p.angle = angle;
    // 全 1 mask 仍按矩形窗参与。旋转域 mask / 加画布的实验见 GAP 第六十五轮：
    // case2 360° 会锁到 -89.5° 的错误峰、齿轮主匹配偏移，暂不启用。
    p.mask = mask0.full() ? TemplateMask::fullMask(templ8u.cols, templ8u.rows)
                          : mask0.rotated(angle);
    // HALCON 精确 warp 模式下，pattern 的有效域就是变换写出的像素区域
    // （旋转矩形），用它做严格 masked NCC，与 HALCON 的 pattern region 一致。
    if (nccHalconWarp() && mask0.full() && !validMask.empty())
        p.mask = TemplateMask::fromMat(validMask, rot.cols, rot.rows);

    cv::Mat f;
    rot.convertTo(f, CV_32F);
    cv::Mat maskMat = p.mask.toMat();
    f.setTo(0, maskMat == 0);

    const double area = (double)p.mask.area;
    const double mean = (double)cv::sum(f)[0] / area;
    f -= (float)mean;
    f.setTo(0, maskMat == 0);

    double norm = std::sqrt((double)f.dot(f));
    if (norm > 1e-12)
        f *= (float)(1.0 / norm);
    else
        norm = 1.0;
    p.templ = f;
    p.sumTF = (double)cv::sum(f)[0];
    p.sumT = p.sumTF;
    p.normT = 1.0;  // 量化前先给默认值；quantizePattern 会改成量化后的统计量
    quantizePattern(p);
    p.refRow = refR;
    p.refCol = refC;
    // 只有顶层还需要 float 模板给 OpenCV matchTemplate 回退；其余层在
    // makePattern 返回前就释放，避免“所有层所有角度的 float 同时驻留”
    // 把建模峰值内存抬高到 int16 模型的数倍。
    if (!keepFloat)
        p.templ.release();
    return p;
}

inline double finalizeNcc(double s, bool globalPolarity)
{
    if (!std::isfinite(s))
        return 0.0;
    if (globalPolarity)
        s = std::fabs(s);
    else
        s = std::max(0.0, s);
    return std::min(1.0, s);
}

// ---------------------------------------------------------------- 候选
struct Cand
{
    double row = 0, col = 0, score = 0;
    int ai = 0;
    double angle = 0;
    bool operator<(const Cand& o) const
    {
        if (score != o.score)
            return score > o.score;
        if (row != o.row)
            return row < o.row;
        if (col != o.col)
            return col < o.col;
        return ai < o.ai;
    }
};

/// 顶层每个位置只算一次的局部均值 / 1/标准差；所有角度 pattern 共用。
/// 这样分数图不再对每个 pattern 重复 sqrt/除法。
struct NormMap
{
    cv::Mat1f mean;
    cv::Mat1f invStd;
};

NormMap buildNormMap(const cv::Mat& sum, const cv::Mat& sqsum, int rows, int cols, int h,
                     int w)
{
    NormMap nm;
    nm.mean.create(rows, cols);
    nm.invStd.create(rows, cols);
    const double n = (double)h * (double)w;
    const double invN = 1.0 / n;
#pragma omp parallel for schedule(static)
    for (int r = 0; r < rows; ++r)
    {
        float* pm = nm.mean.ptr<float>(r);
        float* pi = nm.invStd.ptr<float>(r);
        for (int c = 0; c < cols; ++c)
        {
            const double sumI = rectSumD(sum, r, c, h, w);
            const double sumI2 = rectSumD(sqsum, r, c, h, w);
            const double var = sumI2 - sumI * sumI * invN;
            pm[c] = (float)(sumI * invN);
            pi[c] = (var > 1e-12) ? (float)(1.0 / std::sqrt(var)) : 0.f;
        }
    }
    return nm;
}

/// 顶层：直接用相关图 corr + NormMap 生成分数，并在滚动三行里做 3×3 局部极大。
/// 不再物化整幅分数图（省一次写 + 一次读），AVX2 融合缩放与极性。
void extractCandsTop(const cv::Mat& corr, const NormMap& nm, const NccPattern& pat,
                     bool globalPolarity, float thresh, int ai, double angle,
                     std::vector<float>& b0, std::vector<float>& b1,
                     std::vector<float>& b2, std::vector<Cand>& out)
{
    const int rows = corr.rows, cols = corr.cols;
    if (rows < 1 || cols < 1)
        return;
    const bool small = rows < 3 || cols < 3;
    const int h = pat.height, w = pat.width;
    std::vector<float>* bufs[3] = {&b0, &b1, &b2};

    for (int r = 0; r < rows; ++r)
    {
        std::vector<float>& cur = *bufs[r % 3];
        cur.resize(cols);
        const float* pc = corr.ptr<float>(r);
        const float* pm = nm.mean.ptr<float>(r);
        const float* pi = nm.invStd.ptr<float>(r);
        float* po = cur.data();
        const float sumT = (float)pat.sumTF;
        int c = 0;
#ifdef SBM_NCC_AVX2
        const __m256 vSumT = _mm256_set1_ps(sumT);
        const __m256 vZero = _mm256_setzero_ps();
        const __m256 vOne = _mm256_set1_ps(1.0f);
        const __m256 vSign = _mm256_set1_ps(-0.0f);
        for (; c + 8 <= cols; c += 8)
        {
            __m256 cc = _mm256_loadu_ps(pc + c);
            __m256 mm = _mm256_loadu_ps(pm + c);
            __m256 ii = _mm256_loadu_ps(pi + c);
            __m256 s = _mm256_mul_ps(_mm256_sub_ps(cc, _mm256_mul_ps(mm, vSumT)), ii);
            if (globalPolarity)
                s = _mm256_andnot_ps(vSign, s);
            s = _mm256_min_ps(vOne, _mm256_max_ps(vZero, s));
            _mm256_storeu_ps(po + c, s);
        }
#endif
        for (; c < cols; ++c)
        {
            float s = (pc[c] - pm[c] * sumT) * pi[c];
            if (globalPolarity)
                s = std::fabs(s);
            po[c] = std::min(1.0f, std::max(0.0f, s));
        }
        if (small)
        {
            // 搜索图只比模板大 0–1 像素时没有 3×3 邻域可做局部极大，
            // 直接取所有过阈值位置（例如模板图像自身作为搜索图）。
            for (int cc = 0; cc < cols; ++cc)
            {
                const float s = po[cc];
                if (s < thresh)
                    continue;
                Cand q;
                q.row = r + patRefRow(pat);
                q.col = cc + patRefCol(pat);
                q.score = s;
                q.ai = ai;
                q.angle = angle;
                out.push_back(q);
            }
            continue;
        }
        if (r < 2)
            continue;

        const std::vector<float>& mid = *bufs[(r - 1) % 3];
        const std::vector<float>& up = *bufs[(r - 2) % 3];
        const float* pmd = mid.data();
        const float* pup = up.data();
        const int rr = r - 1;
        for (int cc = 1; cc < cols - 1; ++cc)
        {
            const float s = pmd[cc];
            if (s < thresh)
                continue;
            if (s >= pmd[cc - 1] && s >= pmd[cc + 1] && s >= pup[cc - 1] && s >= pup[cc] &&
                s >= pup[cc + 1] && s >= po[cc - 1] && s >= po[cc] && s >= po[cc + 1])
            {
                Cand q;
                q.row = rr + patRefRow(pat);
                q.col = cc + patRefCol(pat);
                q.score = s;
                q.ai = ai;
                q.angle = angle;
                out.push_back(q);
            }
        }
    }
}

/// 单个整数位置的 int16 点积（顶层全图扫描用）。
/// 每行先在 int32 累加、再降到 int64，避免大模板溢出。
inline int64_t dotI8At(const cv::Mat& img, const cv::Mat& t8, int topRow, int topCol)
{
    const int h = t8.rows, w = t8.cols;
    int64_t dot = 0;
    for (int r = 0; r < h; ++r)
    {
        const uchar* pi = img.ptr<uchar>(topRow + r) + topCol;
        const signed char* pt = t8.ptr<signed char>(r);
        int c = 0;
#ifdef SBM_NCC_AVX2
        __m256i acc = _mm256_setzero_si256();
        for (; c + 16 <= w; c += 16)
        {
            const __m128i bytes = _mm_loadu_si128((const __m128i*)(pi + c));
            const __m256i iv = _mm256_cvtepu8_epi16(bytes);
            const __m128i tbytes = _mm_loadu_si128((const __m128i*)(pt + c));
            const __m256i tv = _mm256_cvtepi8_epi16(tbytes);
            acc = _mm256_add_epi32(acc, _mm256_madd_epi16(iv, tv));
        }
        dot += hsum256_epi32(acc);
#endif
        for (; c < w; ++c)
            dot += (int64_t)pi[c] * (int64_t)pt[c];
    }
    return dot;
}

/// 顶层：int16 相关 + 局部均值/方差 + 阈值 + 3×3 局部极大，一遍滚动行扫描。
/// 与 extractCandsTop 的区别只是相关图由 OpenCV 浮点 matchTemplate 换成
/// 整数点积（HALCON 的粗层也是整数路径）；分数公式与浮点路径一致。
void extractCandsTopI8(const cv::Mat& img, const NormMap& nm, const NccPattern& pat,
                        bool globalPolarity, float thresh, int ai, double angle,
                        std::vector<float>& b0, std::vector<float>& b1, std::vector<float>& b2,
                        std::vector<Cand>& out)
{
    const int h = pat.height, w = pat.width;
    const int rows = img.rows - h + 1, cols = img.cols - w + 1;
    if (rows < 1 || cols < 1)
        return;
    const bool small = rows < 3 || cols < 3;
    if (pat.normT <= 1e-12)
        return;
    const double invQ = 1.0 / pat.qScale;
    const float invNorm = (float)(1.0 / pat.normT);
    const float sumT = (float)pat.sumT;
    std::vector<float>* bufs[3] = {&b0, &b1, &b2};

    for (int r = 0; r < rows; ++r)
    {
        std::vector<float>& cur = *bufs[r % 3];
        cur.resize(cols);
        const float* pm = nm.mean.ptr<float>(r);
        const float* pi = nm.invStd.ptr<float>(r);
        float* po = cur.data();
        int c = 0;
#ifdef SBM_NCC_AVX2
        // 8 个输出位置并行：每个输出累加 h*w 个 int16 系数乘积。
        // 模板面积 <= 240 时 Σ|I*T| < 2^31，可以安全用 int32 累加；
        // 更大的粗层模板退回逐位置 int64 路径。
        if (h * w <= 240)
        {
            const __m256 vInvQ = _mm256_set1_ps((float)invQ);
            const __m256 vInvNorm = _mm256_set1_ps(invNorm);
            const __m256 vSumT = _mm256_set1_ps(sumT);
            const __m256 vZero = _mm256_setzero_ps();
            const __m256 vOne = _mm256_set1_ps(1.0f);
            const __m256 vSign = _mm256_set1_ps(-0.0f);
            for (; c + 8 <= cols; c += 8)
            {
                __m256i acc = _mm256_setzero_si256();
                for (int tr = 0; tr < h; ++tr)
                {
                    const uchar* row = img.ptr<uchar>(r + tr);
                    const signed char* trow = pat.templI8.ptr<signed char>(tr);
                    for (int tc = 0; tc < w; ++tc)
                    {
                        const __m128i bytes =
                            _mm_loadl_epi64((const __m128i*)(row + c + tc));
                        const __m256i iv = _mm256_cvtepu8_epi32(bytes);
                        const __m256i tv = _mm256_set1_epi32((int)trow[tc]);
                        acc = _mm256_add_epi32(acc, _mm256_mullo_epi32(iv, tv));
                    }
                }
                __m256 s = _mm256_sub_ps(_mm256_mul_ps(_mm256_cvtepi32_ps(acc), vInvQ),
                                         _mm256_mul_ps(_mm256_loadu_ps(pm + c), vSumT));
                s = _mm256_mul_ps(s, _mm256_loadu_ps(pi + c));
                s = _mm256_mul_ps(s, vInvNorm);
                if (globalPolarity)
                    s = _mm256_andnot_ps(vSign, s);
                s = _mm256_min_ps(vOne, _mm256_max_ps(vZero, s));
                _mm256_storeu_ps(po + c, s);
            }
        }
#endif
        for (; c < cols; ++c)
        {
            const double dot = (double)dotI8At(img, pat.templI8, r, c);
            float s = (float)((dot * invQ - (double)pm[c] * sumT) *
                              (double)pi[c] * invNorm);
            if (globalPolarity)
                s = std::fabs(s);
            po[c] = std::min(1.0f, std::max(0.0f, s));
        }
        if (small)
        {
            // 搜索图只比模板大 0–1 像素时没有 3×3 邻域可做局部极大，
            // 直接取所有过阈值位置（例如模板图像自身作为搜索图）。
            for (int cc = 0; cc < cols; ++cc)
            {
                const float s = po[cc];
                if (s < thresh)
                    continue;
                Cand q;
                q.row = r + patRefRow(pat);
                q.col = cc + patRefCol(pat);
                q.score = s;
                q.ai = ai;
                q.angle = angle;
                out.push_back(q);
            }
            continue;
        }
        if (r < 2)
            continue;

        const std::vector<float>& mid = *bufs[(r - 1) % 3];
        const std::vector<float>& up = *bufs[(r - 2) % 3];
        const float* pmd = mid.data();
        const float* pup = up.data();
        const int rr = r - 1;
        for (int cc = 1; cc < cols - 1; ++cc)
        {
            const float s = pmd[cc];
            if (s < thresh)
                continue;
            if (s >= pmd[cc - 1] && s >= pmd[cc + 1] && s >= pup[cc - 1] && s >= pup[cc] &&
                s >= pup[cc + 1] && s >= po[cc - 1] && s >= po[cc] && s >= po[cc + 1])
            {
                Cand q;
                q.row = rr + patRefRow(pat);
                q.col = cc + patRefCol(pat);
                q.score = s;
                q.ai = ai;
                q.angle = angle;
                out.push_back(q);
            }
        }
    }
}

/// mask 内 int16 点积（顶层全图扫描用）。
inline int64_t dotI8MaskAt(const cv::Mat& img, const NccPattern& pat, int topRow, int topCol)
{
    const int h = pat.height, w = pat.width;
    const bool compact = pat.templI8.empty();
    int64_t dot = 0;
    for (int r = 0; r < h; ++r)
    {
        const uchar* row = img.ptr<uchar>(topRow + r) + topCol;
        const signed char* trow = compact
                                ? pat.coeff.data() + pat.coeffRowOffset[(size_t)r]
                                : pat.templI8.ptr<signed char>(r);
        for (int i = pat.mask.rowOffset[r]; i < pat.mask.rowOffset[r + 1]; ++i)
        {
            const MaskRun& run = pat.mask.runs[(size_t)i];
            const int c0 = std::max(0, run.start);
            const int end = std::min(w, run.start + run.length);
            const signed char* tc = compact ? trow : (trow + c0);
            int c = c0;
#ifdef SBM_NCC_AVX2
            __m256i acc = _mm256_setzero_si256();
            for (; c + 16 <= end; c += 16)
            {
                const __m128i bytes = _mm_loadu_si128((const __m128i*)(row + c));
                const __m256i iv = _mm256_cvtepu8_epi16(bytes);
                const __m128i tbytes =
                    _mm_loadu_si128((const __m128i*)(tc + (c - c0)));
                const __m256i tv = _mm256_cvtepi8_epi16(tbytes);
                acc = _mm256_add_epi32(acc, _mm256_madd_epi16(iv, tv));
            }
            dot += hsum256_epi32(acc);
#endif
            for (; c < end; ++c)
                dot += (int64_t)row[c] * (int64_t)tc[c - c0];
            if (compact)
                trow += end - c0;
        }
    }
    return dot;
}

/// 顶层：严格按 mask runs 做相关/归一化/阈值/3×3 局部极大。
/// topSum/topSq 是顶层图像的积分图，用于各 run 的 O(1) 求和。
void extractCandsTopMaskI8(const cv::Mat& img, const cv::Mat& topSum,
                            const cv::Mat& topSq, const NccPattern& pat,
                            bool globalPolarity, float thresh, int ai, double angle,
                            std::vector<float>& b0, std::vector<float>& b1,
                            std::vector<float>& b2, std::vector<Cand>& out)
{
    const int h = pat.height, w = pat.width;
    const int rows = img.rows - h + 1, cols = img.cols - w + 1;
    if (rows < 1 || cols < 1 || pat.mask.empty())
        return;
    const bool small = rows < 3 || cols < 3;
    if (pat.normT <= 1e-12)
        return;
    const double area = (double)pat.mask.area;
    const double invQ = 1.0 / pat.qScale;
    const float invNorm = (float)(1.0 / pat.normT);
    const float sumT = (float)pat.sumT;
    std::vector<float>* bufs[3] = {&b0, &b1, &b2};

    for (int r = 0; r < rows; ++r)
    {
        std::vector<float>& cur = *bufs[r % 3];
        cur.resize(cols);
        for (int c = 0; c < cols; ++c)
        {
            double sI = 0.0, sI2 = 0.0;
            for (int rr = 0; rr < h; ++rr)
                for (int i = pat.mask.rowOffset[rr]; i < pat.mask.rowOffset[rr + 1]; ++i)
                {
                    const MaskRun& run = pat.mask.runs[(size_t)i];
                    const int len = std::min(w, run.start + run.length) -
                                    std::max(0, run.start);
                    if (len <= 0)
                        continue;
                    const int c0 = c + std::max(0, run.start);
                    sI += rectSumD(topSum, r + rr, c0, 1, len);
                    sI2 += rectSumD(topSq, r + rr, c0, 1, len);
                }
            const double var = sI2 - sI * sI / area;
            if (var <= 1e-12)
            {
                cur[c] = 0.f;
                continue;
            }
            const double dot = (double)dotI8MaskAt(img, pat, r, c);
            const double mean = sI / area;
            float s = (float)((dot * invQ - mean * sumT) / std::sqrt(var) * invNorm);
            if (globalPolarity)
                s = std::fabs(s);
            cur[c] = std::min(1.0f, std::max(0.0f, s));
        }
        if (small)
        {
            for (int cc = 0; cc < cols; ++cc)
            {
                const float s = cur[cc];
                if (s < thresh)
                    continue;
                Cand q;
                q.row = r + patRefRow(pat);
                q.col = cc + patRefCol(pat);
                q.score = s;
                q.ai = ai;
                q.angle = angle;
                out.push_back(q);
            }
            continue;
        }
        if (r < 2)
            continue;
        const std::vector<float>& mid = *bufs[(r - 1) % 3];
        const std::vector<float>& up = *bufs[(r - 2) % 3];
        const float* pmd = mid.data();
        const float* pup = up.data();
        const int rr = r - 1;
        for (int cc = 1; cc < cols - 1; ++cc)
        {
            const float s = pmd[cc];
            if (s < thresh)
                continue;
            if (s >= pmd[cc - 1] && s >= pmd[cc + 1] && s >= pup[cc - 1] && s >= pup[cc] &&
                s >= pup[cc + 1] && s >= cur[cc - 1] && s >= cur[cc] && s >= cur[cc + 1])
            {
                Cand q;
                q.row = rr + patRefRow(pat);
                q.col = cc + patRefCol(pat);
                q.score = s;
                q.ai = ai;
                q.angle = angle;
                out.push_back(q);
            }
        }
    }
}

/// 已知 patch 的 ΣI / ΣI² 时，只做 int16 点积（细化阶段用）。
/// pruneBelow > 0 时用逐行剩余能量上界做严格早停（Cauchy-Schwarz）。
double nccDotGivenSums(const cv::Mat& im, const NccPattern& pat, int topRow, int topCol,
                       double sum, double var, bool globalPolarity, double pruneBelow)
{
    const int h = pat.height, w = pat.width;
    const double n = (double)h * (double)w;
    if (var <= 1e-12 || pat.normT <= 1e-12)
        return 0.0;
    const double den = std::sqrt(var) * pat.normT;
    const double mean = sum / n;
    const double meanSumT = mean * pat.sumT;
    // 手工构造的 NccPattern 可能没有能量表；这种情况下退化为不早停。
    const bool doPrune = pruneBelow > 1e-9 && (int)pat.rowEnergy.size() >= h + 1 &&
                         (int)pat.rowSum.size() >= h + 1;
    const double thrNum = pruneBelow * den;

    int64_t dot = 0;
    for (int r = 0; r < h; ++r)
    {
        const uchar* pi = im.ptr<uchar>(topRow + r) + topCol;
        const signed char* pt = pat.templI8.ptr<signed char>(r);
        int64_t rowDot = 0;
        int c = 0;
#ifdef SBM_NCC_AVX2
        __m256i acc = _mm256_setzero_si256();
        int chunk = 0;
        for (; c + 16 <= w; c += 16)
        {
            const __m128i bytes = _mm_loadu_si128((const __m128i*)(pi + c));
            const __m256i iv = _mm256_cvtepu8_epi16(bytes);
            const __m128i tbytes = _mm_loadu_si128((const __m128i*)(pt + c));
            const __m256i tv = _mm256_cvtepi8_epi16(tbytes);
            acc = _mm256_add_epi32(acc, _mm256_madd_epi16(iv, tv));
            if (++chunk == 16)
            {
                rowDot += hsum256_epi32(acc);
                acc = _mm256_setzero_si256();
                chunk = 0;
            }
        }
        rowDot += hsum256_epi32(acc);
#endif
        for (; c < w; ++c)
            rowDot += (int64_t)pi[c] * (int64_t)pt[c];
        dot += rowDot;

        if (doPrune && ((r & 3) == 3 || r == h - 1))
        {
            double rem = pat.energyTotal - pat.rowEnergy[r + 1];
            if (rem < 0.0)
                rem = 0.0;
            // 前缀和必须一起中心化：Σ_prefix f_i(I_i-mean)
            //   = dot/K - mean·Σ_prefix f_i，否则 mean·前缀和会把上界带偏。
            const double partial = (double)dot / pat.qScale - mean * pat.rowSum[r + 1];
            const double bound = std::sqrt(rem + 1e-9) * den;
            const double num = globalPolarity ? std::fabs(partial) : partial;
            if (num + bound < thrNum - 1e-9)
                return 0.0;  // 剩余项不可能把分数推过 pruneBelow
        }
    }
    return finalizeNcc(((double)dot / pat.qScale - meanSumT) / den, globalPolarity);
}

/// 只算 patch 的 ΣI / ΣI²；细化时 3 个角度共用同一组位置，先算一次再
/// 分别做点积，可以把这一遍扫描从 27 次降到 9 次。
bool nccSumsAt(const cv::Mat& im, int h, int w, int topRow, int topCol,
               double& sum, double& var)
{
    if (topRow < 0 || topCol < 0 || topRow + h > im.rows || topCol + w > im.cols)
        return false;
    int64_t rawSum = 0, rawSq = 0;
    for (int r = 0; r < h; ++r)
    {
        const uchar* pi = im.ptr<uchar>(topRow + r) + topCol;
        int c = 0;
#ifdef SBM_NCC_AVX2
        const __m256i one = _mm256_set1_epi16(1);
        __m256i accS = _mm256_setzero_si256();
        __m256i accQ = _mm256_setzero_si256();
        int chunk = 0;
        for (; c + 16 <= w; c += 16)
        {
            const __m128i bytes = _mm_loadu_si128((const __m128i*)(pi + c));
            const __m256i iv = _mm256_cvtepu8_epi16(bytes);
            accS = _mm256_add_epi32(accS, _mm256_madd_epi16(iv, one));
            accQ = _mm256_add_epi32(accQ, _mm256_madd_epi16(iv, iv));
            if (++chunk == 16)
            {
                rawSum += hsum256_epi32(accS);
                rawSq += hsum256_epi32(accQ);
                accS = _mm256_setzero_si256();
                accQ = _mm256_setzero_si256();
                chunk = 0;
            }
        }
        rawSum += hsum256_epi32(accS);
        rawSq += hsum256_epi32(accQ);
#endif
        for (; c < w; ++c)
        {
            const int v = pi[c];
            rawSum += v;
            rawSq += (int64_t)v * v;
        }
    }
    const double n = (double)h * (double)w;
    sum = (double)rawSum;
    var = (double)rawSq - sum * sum / n;
    return var > 1e-12;
}

/// mask 版的局部 ΣI / ΣI²：只累加 mask 的 RLE runs。
bool nccSumsAtMask(const cv::Mat& im, const NccPattern& pat, int topRow, int topCol,
                   double& sum, double& var)
{
    const int h = pat.height, w = pat.width;
    if (pat.mask.empty() || pat.mask.full())
        return nccSumsAt(im, h, w, topRow, topCol, sum, var);
    if (topRow < 0 || topCol < 0 || topRow + h > im.rows || topCol + w > im.cols)
        return false;

    int64_t rawSum = 0, rawSq = 0;
    for (int r = 0; r < h; ++r)
    {
        const uchar* row = im.ptr<uchar>(topRow + r) + topCol;
        for (int i = pat.mask.rowOffset[r]; i < pat.mask.rowOffset[r + 1]; ++i)
        {
            const MaskRun& run = pat.mask.runs[(size_t)i];
            const int end = std::min(w, run.start + run.length);
            int c = std::max(0, run.start);
#ifdef SBM_NCC_AVX2
            const __m256i one = _mm256_set1_epi16(1);
            __m256i accS = _mm256_setzero_si256();
            __m256i accQ = _mm256_setzero_si256();
            int chunk = 0;
            for (; c + 16 <= end; c += 16)
            {
                const __m128i bytes = _mm_loadu_si128((const __m128i*)(row + c));
                const __m256i iv = _mm256_cvtepu8_epi16(bytes);
                accS = _mm256_add_epi32(accS, _mm256_madd_epi16(iv, one));
                accQ = _mm256_add_epi32(accQ, _mm256_madd_epi16(iv, iv));
                if (++chunk == 16)
                {
                    rawSum += hsum256_epi32(accS);
                    rawSq += hsum256_epi32(accQ);
                    accS = _mm256_setzero_si256();
                    accQ = _mm256_setzero_si256();
                    chunk = 0;
                }
            }
            rawSum += hsum256_epi32(accS);
            rawSq += hsum256_epi32(accQ);
#endif
            for (; c < end; ++c)
            {
                const int v = row[c];
                rawSum += v;
                rawSq += (int64_t)v * v;
            }
        }
    }
    const double area = (double)pat.mask.area;
    sum = (double)rawSum;
    var = (double)rawSq - sum * sum / area;
    return var > 1e-12;
}

/// mask 版的点积：只扫 mask runs；早停上界也按 mask 系数的逐行能量。
double nccDotGivenSumsMask(const cv::Mat& im, const NccPattern& pat, int topRow, int topCol,
                           double sum, double var, bool globalPolarity, double pruneBelow)
{
    const int h = pat.height, w = pat.width;
    const double area = (double)pat.mask.area;
    if (var <= 1e-12 || pat.normT <= 1e-12 || area <= 0)
        return 0.0;
    const double den = std::sqrt(var) * pat.normT;
    const double mean = sum / area;
    const double meanSumT = mean * pat.sumT;
    const bool doPrune = pruneBelow > 1e-9 && (int)pat.rowEnergy.size() >= h + 1 &&
                         (int)pat.rowSum.size() >= h + 1;
    const double thrNum = pruneBelow * den;

    const bool compact = pat.templI8.empty();
    int64_t dot = 0;
    for (int r = 0; r < h; ++r)
    {
        const uchar* row = im.ptr<uchar>(topRow + r) + topCol;
        const signed char* trow = compact
                                ? pat.coeff.data() + pat.coeffRowOffset[(size_t)r]
                                : pat.templI8.ptr<signed char>(r);
        int64_t rowDot = 0;
        for (int i = pat.mask.rowOffset[r]; i < pat.mask.rowOffset[r + 1]; ++i)
        {
            const MaskRun& run = pat.mask.runs[(size_t)i];
            const int c0 = std::max(0, run.start);
            const int end = std::min(w, run.start + run.length);
            const signed char* tc = compact ? trow : (trow + c0);
            int c = c0;
#ifdef SBM_NCC_AVX2
            __m256i acc = _mm256_setzero_si256();
            int chunk = 0;
            for (; c + 16 <= end; c += 16)
            {
                const __m128i bytes = _mm_loadu_si128((const __m128i*)(row + c));
                const __m256i iv = _mm256_cvtepu8_epi16(bytes);
                const __m128i tbytes =
                    _mm_loadu_si128((const __m128i*)(tc + (c - c0)));
                const __m256i tv = _mm256_cvtepi8_epi16(tbytes);
                acc = _mm256_add_epi32(acc, _mm256_madd_epi16(iv, tv));
                if (++chunk == 16)
                {
                    rowDot += hsum256_epi32(acc);
                    acc = _mm256_setzero_si256();
                    chunk = 0;
                }
            }
            rowDot += hsum256_epi32(acc);
#endif
            for (; c < end; ++c)
                rowDot += (int64_t)row[c] * (int64_t)tc[c - c0];
            if (compact)
                trow += end - c0;
        }
        dot += rowDot;
        if (doPrune && ((r & 3) == 3 || r == h - 1))
        {
            double rem = pat.energyTotal - pat.rowEnergy[r + 1];
            if (rem < 0.0)
                rem = 0.0;
            const double partial = (double)dot / pat.qScale - mean * pat.rowSum[r + 1];
            const double bound = std::sqrt(rem + 1e-9) * den;
            const double num = globalPolarity ? std::fabs(partial) : partial;
            if (num + bound < thrNum - 1e-9)
                return 0.0;
        }
    }
    return finalizeNcc(((double)dot / pat.qScale - meanSumT) / den, globalPolarity);
}

/// 整数位置的 NCC（细层 / 子像素邻域用）：
///   1. 第一遍 AVX2 同时算 patch 的 ΣI / ΣI²；
///   2. 第二遍 AVX2 madd 点积（int16 系数展开成 int16），并用逐行能量上界严格早停。
/// 局部和不再依赖整幅积分图 —— 积分图要为每层写 12B/px（case2 L0 约 9MB），
/// 而一次 find 只在几十个 patch 上用到它，内联扫描更便宜。
double nccAtIntI8(const std::vector<cv::Mat>& img, int level, const NccPattern& pat,
                   int topRow, int topCol, bool globalPolarity, double pruneBelow = -1.0)
{
    const cv::Mat& im = img[level];
    const int h = pat.height, w = pat.width;
    const bool fullMask = pat.mask.empty() || pat.mask.full();
    if (topRow < 0 || topCol < 0 || topRow + h > im.rows || topCol + w > im.cols ||
        pat.normT <= 1e-12 || (fullMask ? pat.templI8.empty() : pat.coeff.empty()))
        return 0.0;

    if (!fullMask)
    {
        double sum = 0.0, var = 0.0;
        if (!nccSumsAtMask(im, pat, topRow, topCol, sum, var))
            return 0.0;
        return nccDotGivenSumsMask(im, pat, topRow, topCol, sum, var, globalPolarity,
                                   pruneBelow);
    }

    const double n = (double)h * (double)w;
    const bool doPrune = pruneBelow > 1e-9;

    int64_t rawSum = 0, rawSq = 0, dot = 0;

    if (!doPrune)
    {
        // 不需要早停（子像素 / 首个窗口）：ΣI、ΣI²、点积一遍扫描完成。
        for (int r = 0; r < h; ++r)
        {
            const uchar* pi = im.ptr<uchar>(topRow + r) + topCol;
            const signed char* pt = pat.templI8.ptr<signed char>(r);
            int c = 0;
#ifdef SBM_NCC_AVX2
            const __m256i one = _mm256_set1_epi16(1);
            __m256i accS = _mm256_setzero_si256();
            __m256i accQ = _mm256_setzero_si256();
            __m256i accD = _mm256_setzero_si256();
            int chunk = 0;
            for (; c + 16 <= w; c += 16)
            {
                const __m128i bytes = _mm_loadu_si128((const __m128i*)(pi + c));
                const __m256i iv = _mm256_cvtepu8_epi16(bytes);
                const __m128i tbytes = _mm_loadu_si128((const __m128i*)(pt + c));
            const __m256i tv = _mm256_cvtepi8_epi16(tbytes);
                accS = _mm256_add_epi32(accS, _mm256_madd_epi16(iv, one));
                accQ = _mm256_add_epi32(accQ, _mm256_madd_epi16(iv, iv));
                accD = _mm256_add_epi32(accD, _mm256_madd_epi16(iv, tv));
                if (++chunk == 16)
                {
                    rawSum += hsum256_epi32(accS);
                    rawSq += hsum256_epi32(accQ);
                    dot += hsum256_epi32(accD);
                    accS = _mm256_setzero_si256();
                    accQ = _mm256_setzero_si256();
                    accD = _mm256_setzero_si256();
                    chunk = 0;
                }
            }
            rawSum += hsum256_epi32(accS);
            rawSq += hsum256_epi32(accQ);
            dot += hsum256_epi32(accD);
#endif
            for (; c < w; ++c)
            {
                const int v = pi[c];
                rawSum += v;
                rawSq += (int64_t)v * v;
                dot += (int64_t)v * (int64_t)pt[c];
            }
        }
    }
    else
    {
        // 早停需要先知道分母：先单独扫描 ΣI / ΣI²，再带剪枝做点积。
        double sum = 0.0, var = 0.0;
        if (!nccSumsAt(im, h, w, topRow, topCol, sum, var))
            return 0.0;
        return nccDotGivenSums(im, pat, topRow, topCol, sum, var, globalPolarity, pruneBelow);
    }

    // 无早停：dot 已在上面与 ΣI/ΣI² 一起算完。
    const double sum = (double)rawSum;
    const double var = (double)rawSq - sum * sum / n;
    if (var <= 1e-12)
        return 0.0;
    const double den = std::sqrt(var) * pat.normT;
    const double mean = sum / n;
    const double meanSumT = mean * pat.sumT;
    const double corr = (double)dot / pat.qScale;
    return finalizeNcc((corr - meanSumT) / den, globalPolarity);
}

// ---------------------------------------------------------------- 3×3×3 二次曲面
struct QuadraticDesign
{
    double P[10][27];
    QuadraticDesign()
    {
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
        double G[10][10] = {{0}};
        for (int i = 0; i < 10; ++i)
            for (int j = 0; j < 10; ++j)
                for (int k = 0; k < 27; ++k)
                    G[i][j] += A[k][i] * A[k][j];
        double inv[10][10] = {{0}};
        double aug[10][20] = {{0}};
        for (int i = 0; i < 10; ++i)
        {
            for (int j = 0; j < 10; ++j)
                aug[i][j] = G[i][j];
            aug[i][10 + i] = 1.0;
        }
        for (int c = 0; c < 10; ++c)
        {
            int piv = c;
            for (int r = c + 1; r < 10; ++r)
                if (std::fabs(aug[r][c]) > std::fabs(aug[piv][c]))
                    piv = r;
            if (std::fabs(aug[piv][c]) < 1e-14)
                continue;
            if (piv != c)
                for (int j = 0; j < 20; ++j)
                    std::swap(aug[piv][j], aug[c][j]);
            const double d = aug[c][c];
            for (int j = 0; j < 20; ++j)
                aug[c][j] /= d;
            for (int r = 0; r < 10; ++r)
            {
                if (r == c)
                    continue;
                const double f = aug[r][c];
                if (f == 0)
                    continue;
                for (int j = 0; j < 20; ++j)
                    aug[r][j] -= f * aug[c][j];
            }
        }
        for (int i = 0; i < 10; ++i)
            for (int j = 0; j < 10; ++j)
                inv[i][j] = aug[i][10 + j];
        for (int i = 0; i < 10; ++i)
            for (int k = 0; k < 27; ++k)
            {
                double v = 0;
                for (int j = 0; j < 10; ++j)
                    v += inv[i][j] * A[k][j];
                P[i][k] = v;
            }
    }
};

const QuadraticDesign& quadDesignNcc()
{
    static const QuadraticDesign d;
    return d;
}

double parabPeakNcc(double a, double b, double c)
{
    const double den = a - 2.0 * b + c;
    if (den >= -1e-12)
        return 0.0;
    const double t = 0.5 * (a - c) / den;
    return std::fabs(t) <= 0.5 ? t : 0.0;
}

void fitQuadraticNcc(const double s[27], double& dx, double& dy, double& dt)
{
    const QuadraticDesign& D = quadDesignNcc();
    double c[10] = {0};
    for (int i = 0; i < 10; ++i)
        for (int k = 0; k < 27; ++k)
            c[i] += D.P[i][k] * s[k];

    const double h00 = 2 * c[4], h11 = 2 * c[5], h22 = 2 * c[6];
    const double h01 = c[7], h02 = c[8], h12 = c[9];
    const double det = h00 * (h11 * h22 - h12 * h12) - h01 * (h01 * h22 - h12 * h02) +
                       h02 * (h01 * h12 - h11 * h02);
    if (h00 < 0 && (h00 * h11 - h01 * h01) > 0 && det < 0 && std::fabs(det) > 1e-12)
    {
        const double g0 = -c[1], g1 = -c[2], g2 = -c[3];
        dx = (g0 * (h11 * h22 - h12 * h12) - h01 * (g1 * h22 - h12 * g2) +
              h02 * (g1 * h12 - h11 * g2)) / det;
        dy = (h00 * (g1 * h22 - h12 * g2) - g0 * (h01 * h22 - h12 * h02) +
              h02 * (h01 * g2 - g1 * h02)) / det;
        dt = (h00 * (h11 * g2 - g1 * h12) - h01 * (h01 * g2 - g1 * h02) +
              g0 * (h01 * h12 - h11 * h02)) / det;
        if (std::fabs(dx) <= 0.501 && std::fabs(dy) <= 0.501 && std::fabs(dt) <= 0.501)
            return;
    }
    const double center = s[13];
    dx = parabPeakNcc(s[12], center, s[14]);
    dy = parabPeakNcc(s[10], center, s[16]);
    dt = parabPeakNcc(s[4], center, s[22]);
}

// ---------------------------------------------------------------- 结果 NMS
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
/// NMS footprint：HALCON 用模型区域的最小外接旋转矩形
/// （smallest_rectangle2）计算重叠；这里优先用 maskObb，退化时用 bbox。
/// 全 1 mask 时 minAreaRect 可能比模板小 1px，调用方会直接传 nullptr。
double overlapRatioNccFootprint(const cv::RotatedRect* obb, const cv::Rect& bbox, int templW,
                                int templH, const NccMatch& a, const NccMatch& b)
{
    double offR = 0.0, offC = 0.0, footW = 0.0, footH = 0.0, baseDeg = 0.0;
    if (obb && obb->size.width > 0 && obb->size.height > 0)
    {
        offR = obb->center.y - (templH - 1) * 0.5;
        offC = obb->center.x - (templW - 1) * 0.5;
        footW = obb->size.width;
        footH = obb->size.height;
        baseDeg = obb->angle;
    }
    else if (bbox.width > 0 && bbox.height > 0)
    {
        offR = bbox.y + (bbox.height - 1) * 0.5 - (templH - 1) * 0.5;
        offC = bbox.x + (bbox.width - 1) * 0.5 - (templW - 1) * 0.5;
        footW = bbox.width;
        footH = bbox.height;
    }
    else
        return 0.0;

    auto corners = [&](const NccMatch& m, PtD out[4]) {
        cv::RotatedRect rr(cv::Point2f((float)(m.col + offC), (float)(m.row + offR)),
                           cv::Size2f((float)footW, (float)footH),
                           (float)(baseDeg + m.angle * 180.0 / kPi));
        cv::Point2f pts[4];
        rr.points(pts);
        for (int i = 0; i < 4; ++i)
        {
            out[i].x = pts[i].x;
            out[i].y = pts[i].y;
        }
    };
    PtD ca[4], cb[4];
    corners(a, ca);
    corners(b, cb);
    std::vector<PtD> sa(ca, ca + 4), sb(cb, cb + 4), inter;
    clipConvex(sa, sb, inter);
    const double area = polyArea(inter);
    const double minA = std::min(polyArea(sa), polyArea(sb));
    return minA > 1e-12 ? area / minA : 0.0;
}

/// 位置 + 角度去重：同一目标在相邻角度/位置上会重复出候选。
std::vector<Cand> dedupCands(std::vector<Cand> v, double cell, double angTol)
{
    std::sort(v.begin(), v.end());
    std::vector<Cand> keep;
    keep.reserve(v.size());
    for (const Cand& p : v)
    {
        bool dup = false;
        for (const Cand& q : keep)
        {
            if (std::fabs(p.row - q.row) <= cell && std::fabs(p.col - q.col) <= cell &&
                std::fabs(p.angle - q.angle) <= angTol)
            {
                dup = true;
                break;
            }
        }
        if (!dup)
            keep.push_back(p);
    }
    return keep;
}

} // namespace

NccModel CreateNccModel(const cv::Mat& templ, const NccCreateParams& params)
{
    cv::Mat gray = toGrayNcc(templ);
    cv::Rect roi = params.roi;
    if (roi.width <= 0 || roi.height <= 0)
        roi = cv::Rect(0, 0, gray.cols, gray.rows);
    roi &= cv::Rect(0, 0, gray.cols, gray.rows);
    if (roi.width < 8 || roi.height < 8)
        throw std::invalid_argument("nccMatch: template ROI too small");

    // 模板 mask：空 = ROI 内全 1；支持整幅 templ 尺寸或 ROI 尺寸。
    TemplateMask baseMask;
    if (params.mask.empty())
    {
        baseMask = TemplateMask::fullMask(roi.width, roi.height);
    }
    else
    {
        cv::Mat maskRoi;
        if (params.mask.size() == templ.size())
            maskRoi = params.mask(roi);
        else if (params.mask.size() == roi.size())
            maskRoi = params.mask;
        else
            cv::resize(params.mask, maskRoi, roi.size(), 0, 0, cv::INTER_NEAREST);
        baseMask = TemplateMask::fromMat(maskRoi, roi.width, roi.height);
    }

    NccModel model;
    model.templateWidth = roi.width;
    model.templateHeight = roi.height;
    model.mask = baseMask;
    model.maskFull = baseMask.full();
    model.originCol = roi.x + (roi.width - 1) * 0.5;
    model.originRow = roi.y + (roi.height - 1) * 0.5;
    {
        const cv::Mat maskMat = baseMask.toMat();
        std::vector<cv::Point> pts;
        cv::findNonZero(maskMat, pts);
        model.maskObb = cv::minAreaRect(pts);
        model.maskBbox = cv::boundingRect(pts);
    }
    model.metric = params.metric;
    if (model.metric != "use_polarity" && model.metric != "ignore_global_polarity")
        throw std::invalid_argument("nccMatch: unsupported metric");

    if (params.angleStep < 0.0)
        throw std::invalid_argument("nccMatch: angleStep must be >= 0");
    if (params.angleStep > kPi / 2.0 + 1e-12)
        throw std::invalid_argument("nccMatch: angleStep must be <= pi/2");
    // HALCON：AngleStart 循环归一到 [-2π,2π]，AngleExtent 夹到 [0,2π]
    // （CIPMatchNCC.c:6193-6206）。负 extent 在本实现里仍按“反向区间”处理，
    // 这是比 HALCON 宽松的兼容写法。
    double angleStart = normalizeAngle2Pi(params.angleStart);
    double angleExtent = params.angleExtent;
    if (angleExtent < 0)
    {
        angleStart += angleExtent;
        angleExtent = -angleExtent;
    }
    if (angleExtent > 2.0 * kPi)
        angleExtent = 2.0 * kPi;
    angleStart = normalizeAngle2Pi(angleStart);
    model.angleStart = angleStart;
    model.angleExtent = angleExtent;

    const cv::Mat templRoi = gray(roi);
    // 自动层数按短边计算：HALCON 20.11 对 400×220 给 5 层、对 446×848
    // 给 6 层，都是 floor(log2(短边))-2；按长边会多一层，顶层模板只剩
    // 6 px 高，细线/低对比模板的粗层几乎不可辨认。
    const int minExtent = std::min(roi.width, roi.height);
    int maxLevels = (int)std::floor(std::log((double)minExtent) / std::log(2.0));
    int autoLevels = (maxLevels <= 3) ? 1 : (maxLevels - 2);
    if (autoLevels < 1)
        autoLevels = 1;
    int levels = params.numLevels > 0 ? std::min(params.numLevels, autoLevels) : autoLevels;
    levels = std::max(1, std::min(levels, 10));

    // HALCON create_ncc_model 的 auto 角度步长用“列半宽 w/2、行半高 (h-1)/2”
    // 的半径：R=hypot(w/2,(h-1)/2)，step=2/R（同层翻倍，上限 π/16）。
    // 实测 create 的 angle_step 反推 R：case2 103.945、nut 60.81、gear 83.45、
    // Dst5 112.43，与该式逐位吻合（Dst6 差 0.05%）。
    const double maxRadius = std::hypot(roi.width * 0.5, (roi.height - 1) * 0.5);
    const double baseStep =
        params.angleStep > 0 ? params.angleStep : autoAngleStepNcc(maxRadius);
    model.angleStep = baseStep;

    std::vector<cv::Mat> pyr = buildPyramidNcc(templRoi, levels);

    // 与 HALCON 一致：模型内存 ≈ 角度数 × 模板点数。pattern 系数是 int16
    // （2 B/像素，HALCON 记录同为 int16），顶层额外保留一份 float 供
    // OpenCV 回退。这里只做估算和可选上限，真正是否放得下交给分配器。
    const AngleGrid topGrid = makeAngleGrid(angleStart, angleExtent, baseStep, levels - 1);
    const size_t topFloatBytes =
        (size_t)topGrid.n * (size_t)pyr[levels - 1].total() * sizeof(float);
    const bool keepTopFloat = baseMask.full() &&
                              topFloatBytes <= (size_t)512 * 1024 * 1024;
    const double basePixels = (double)std::max(1, (int)templRoi.total());

    size_t estBytes = 0;
    for (int l = 0; l < levels; ++l)
    {
        const AngleGrid g = makeAngleGrid(angleStart, angleExtent, baseStep, l);
        const size_t rows = (size_t)pyr[l].rows, cols = (size_t)pyr[l].cols;
        const bool keepFloat = (l == levels - 1) && keepTopFloat;
        // 部分 mask 只存 mask 内像素；用 baseMask.area 按层面积比例估算。
        const size_t maskPixels = (size_t)std::llround(
            (double)baseMask.area * (double)pyr[l].total() / basePixels);
        // int16 系数 + 顶层 float + rowEnergy/rowSum + 每 pattern 的 RLE mask。
        const size_t perPattern = maskPixels * (keepFloat ? 5 : 1) +
                                  2 * (rows + 1) * sizeof(double) +
                                  (rows + 1) * (sizeof(int) + sizeof(MaskRun));
        estBytes += (size_t)g.n * perPattern;
    }
    if (nccDebug())
        std::fprintf(stderr, "[ncc] model estimate=%.1fMB levels=%d topFloat=%s\n",
                     estBytes / 1048576.0, levels, keepTopFloat ? "yes" : "no");

    // 可选诊断上限：默认不设，避免像旧版那样把 HALCON 能建的模型提前拒绝。
    if (const char* maxMb = std::getenv("SBM_NCC_MODEL_MAX_MB"))
    {
        const double limit = std::atof(maxMb);
        if (limit > 0.0 && (double)estBytes > limit * 1048576.0)
        {
            char msg[256];
            std::snprintf(msg, sizeof(msg),
                          "nccMatch: model needs about %.0f MB (limit %.0f MB via "
                          "SBM_NCC_MODEL_MAX_MB); reduce angle range/size",
                          estBytes / 1048576.0, limit);
            throw std::runtime_error(msg);
        }
    }

    try
    {
        model.levels.resize(levels);
        for (int l = 0; l < levels; ++l)
        {
            NccLevel& lv = model.levels[l];
            lv.level = l;
            lv.templ = pyr[l];
            lv.mask = baseMask.resized(pyr[l].cols, pyr[l].rows);
            AngleGrid g = makeAngleGrid(angleStart, angleExtent, baseStep, l);
            lv.numAngle = g.n;
            lv.angleStep = g.step;
            lv.patterns.resize(g.n);
            const bool keepFloat = (l == levels - 1) && keepTopFloat && lv.mask.full();
            // 训练期 pattern 互相独立；用 OpenCV 线程池并行（warpAffine 内部也是
            // parallel_for_，嵌套时会自动串行化，不会 oversubscribe）。
            // 非顶层在 makePattern 内就释放 float，峰值只比最终 int16 模型多
            // 几个线程的临时 float 图，而不是所有角度同时驻留。
            cv::parallel_for_(cv::Range(0, g.n), [&](const cv::Range& range) {
                for (int i = range.start; i < range.end; ++i)
                    lv.patterns[i] = makePattern(pyr[l], lv.mask, g.angle(i), keepFloat,
                                                 lv.angleStep);
            });
        }
    }
    catch (const std::bad_alloc&)
    {
        char msg[256];
        std::snprintf(msg, sizeof(msg),
                      "nccMatch: not enough memory for model (about %.0f MB); "
                      "reduce angle range/size",
                      estBytes / 1048576.0);
        throw std::runtime_error(msg);
    }
    catch (const cv::Exception& e)
    {
        if (e.code == cv::Error::StsNoMem)
        {
            char msg[256];
            std::snprintf(msg, sizeof(msg),
                          "nccMatch: not enough memory for model (about %.0f MB); "
                          "reduce angle range/size",
                          estBytes / 1048576.0);
            throw std::runtime_error(msg);
        }
        throw;
    }
    return model;
}

static std::vector<NccMatch> findNccImpl(const cv::Mat& image, const NccModel& model,
                                         double angleStart, double angleExtent, double minScore,
                                         int numMatches, double maxOverlap,
                                         const std::string& subPixel, int numLevels,
                                         const NccSearchCache* cache)
{
    if (model.levels.empty())
        throw std::invalid_argument("nccMatch: empty model");
    if (image.empty())
        throw std::invalid_argument("nccMatch: empty search image");

    int useLevels = (numLevels > 0) ? numLevels : (int)model.levels.size();
    useLevels = std::max(1, std::min(useLevels, (int)model.levels.size()));

    if (angleExtent < 0)
    {
        angleStart += angleExtent;
        angleExtent = -angleExtent;
    }
    const double twoPi = 2.0 * kPi;
    if (angleExtent > twoPi)
        angleExtent = twoPi;

    // HALCON 的角度范围语义（CIPMatchNCC.c:10885-10965 与 sub_18236B9A0）：
    //   · 部分角度模型：把请求角度夹到 [modelStart, modelEnd]；
    //   · 整圈模型：请求角度按 2π 环绕映射到 pattern 索引（跨 ±180° 不能丢）。
    const double reqStart = normalizeAngle2Pi(angleStart);
    const double reqExtent = angleExtent;
    const bool reqFull = reqExtent >= twoPi - 1e-9;
    const double mStart = normalizeAngle2Pi(model.angleStart);
    double mExtent = model.angleExtent;
    if (mExtent > twoPi)
        mExtent = twoPi;
    const bool modelFull = mExtent >= twoPi - 1e-9;
    const double mEnd = mStart + mExtent;

    double effStart = mStart;
    double effEnd = mEnd;
    if (!reqFull)
    {
        if (modelFull)
        {
            // 整圈模型总是有交集；环绕由下面的逐 pattern 判定处理。
            effStart = reqStart;
            effEnd = reqStart + reqExtent;
        }
        else
        {
            effStart = std::max(reqStart, mStart);
            effEnd = std::min(reqStart + reqExtent, mEnd);
            if (effStart > effEnd + 1e-9)
                return {};
        }
    }

    const bool globalPolarity = (model.metric == "ignore_global_polarity");
    const bool doSub = !(subPixel == "none" || subPixel == "false" || subPixel.empty());

    const double t0 = nowMs();
    cv::Mat gray;
    std::vector<cv::Mat> localPyr;
    cv::Mat localTopF;
    const std::vector<cv::Mat>* pyrP = nullptr;
    double tGray = t0, tPyr = t0;

    if (cache)
    {
        if (cache->pyr.size() < (size_t)useLevels || cache->sourceSize != image.size())
            throw std::invalid_argument(
                "nccMatch: NccSearchCache not prepared for this image size / level count");
        pyrP = &cache->pyr;
    }
    else
    {
        gray = toGrayNcc(image);
        tGray = nowMs();
        localPyr = buildPyramidNcc(gray, useLevels);
        tPyr = nowMs();
        pyrP = &localPyr;
    }
    const std::vector<cv::Mat>& pyr = *pyrP;
    const int top = useLevels - 1;

    // 顶层需要全图的局部均值/方差；只对最小的顶层建一张积分图。
    cv::Mat topSum, topSq;
    integralU8(pyr[top], topSum, topSq);
    const double tPrep = nowMs();
    if (nccDebug())
        std::fprintf(stderr, "[ncc] prep %.2f = gray %.2f + pyr/conv %.2f + topInt %.2f\n",
                     tPrep - t0, tGray - t0, tPyr - tGray, tPrep - tPyr);

    // 每层参与搜索的 pattern 索引。HALCON 用 round((angle-modelStart)/step)
    // 取最近 pattern；这里逐 pattern 判定，整圈模型按 2π 环绕，天然覆盖
    // 跨 ±180° 的请求（例如请求 170°..190°，目标在 185°）。
    std::vector<std::vector<int>> useIdx(useLevels);
    for (int l = 0; l < useLevels; ++l)
    {
        const NccLevel& lv = model.levels[l];
        const double step = lv.angleStep;
        const double half = (step > 1e-12) ? 0.5 * step : 1e-12;
        for (int i = 0; i < lv.numAngle; ++i)
        {
            const double a = lv.patterns[i].angle;
            bool in = false;
            if (reqFull)
                in = true;
            else if (modelFull)
            {
                double d = std::fmod(a - reqStart, twoPi);
                if (d < 0.0)
                    d += twoPi;
                // d 在请求区间内，或落在区间起点前半步内（取最近 pattern）；
                // 区间本身接近整圈时直接视为全覆盖。
                in = (reqExtent + 2.0 * half >= twoPi - 1e-9) ||
                     (d <= reqExtent + half + 1e-9) || (d >= twoPi - half - 1e-9);
            }
            else
                in = (a >= effStart - half - 1e-9 && a <= effEnd + half + 1e-9);
            if (in)
                useIdx[l].push_back(i);
        }
        // 单角度请求不在 pattern 网格上时，补最近的 pattern。
        if (useIdx[l].empty() && lv.numAngle > 0)
        {
            int best = 0;
            double bd = 1e300;
            for (int i = 0; i < lv.numAngle; ++i)
            {
                double d = lv.patterns[i].angle - reqStart;
                if (modelFull)
                    d = std::remainder(d, twoPi);
                d = std::fabs(d);
                if (d < bd)
                {
                    bd = d;
                    best = i;
                }
            }
            useIdx[l].push_back(best);
        }
    }

    if (useIdx[useLevels - 1].empty())
        return {};

    // ---------------- 顶层：全图分数图 + 局部极大
    const NccLevel& topLevel = model.levels[top];
    const NccPattern& topPat0 = topLevel.patterns[useIdx[top].front()];
    const int topH = topPat0.height, topW = topPat0.width;
    if (topH > pyr[top].rows || topW > pyr[top].cols)
        return {};

    // 粗层相关的三条路径（按每个 pattern 自己的 mask 选择）：
    //   · 非全 1 mask：严格按 mask runs 做相关/归一化（HALCON 的粗层路径）；
    //   · 全 1 mask + 小图/小模板：int16 点积；
    //   · 全 1 mask + 大图/大模板：OpenCV matchTemplate 浮点回退。
    // 注意：同一层不同角度的 pattern mask 可以不同（旋转后的模型域），
    // 不能用一个全局开关决定路径。
    const bool topFloatOk = !topPat0.templ.empty();
    // int16 顶层内核用 int32 累加，模板面积 <= 240 时裕量足够；
    // 更大的粗层模板走 OpenCV 浮点路径（除非模型里没有 float 模板）。
    const bool topAreaSmall = (topH * topW <= 240);
    const double topWork = (double)(pyr[top].rows - topH + 1) *
                           (double)(pyr[top].cols - topW + 1) *
                           (double)topH * (double)topW * (double)useIdx[top].size();
    bool useI16Top = (!topFloatOk || (topAreaSmall && topWork <= kTopI16WorkLimit));
    if (nccForceFloatTop() && topFloatOk)
        useI16Top = false;
    if (!useI16Top && cache && useLevels == cache->levels && cache->topF.empty())
        useI16Top = true;

    const cv::Mat* topFP = nullptr;
    if (!useI16Top)
    {
        if (cache && useLevels == cache->levels)
            topFP = &cache->topF;
        else
        {
            // 用了比 prepare 更少的层或没有 cache：按需转换一次顶层浮点图。
            pyr[top].convertTo(localTopF, CV_32F);
            topFP = &localTopF;
        }
    }

    // 粗层阈值：HALCON 把 MinScore 原样传给搜索核（运行时探针 a11[0]=MinScore），
    // 而核心对粗层按 0.9^层差放宽（HMatchInfoListNCC 的 0.9 常量在裁剪里，
    // 阈值放宽由核心完成）。这里保留 minScore·0.9^top，不再加 0.25 下限。
    const double coarseThresh =
        std::max(0.0, minScore * std::pow(0.9, (double)top));
    std::vector<Cand> coarse;

    {
        // 全 1 mask 的 pattern 共用一张局部均值/1/σ；mask 路径自带逐 run 求和。
        NormMap topNorm;
        topNorm = buildNormMap(topSum, topSq, pyr[top].rows - topH + 1,
                               pyr[top].cols - topW + 1, topH, topW);

        std::vector<std::vector<Cand>> tls;
#ifdef _OPENMP
        tls.resize(omp_get_max_threads());
#else
        tls.resize(1);
#endif
#pragma omp parallel
        {
#ifdef _OPENMP
            std::vector<Cand>& out = tls[omp_get_thread_num()];
#else
            std::vector<Cand>& out = tls[0];
#endif
            // 每个线程复用三行分数缓冲，避免每个 pattern 分配整幅分数图。
            std::vector<float> b0, b1, b2;
#pragma omp for schedule(dynamic, 1)
            for (int k = 0; k < (int)useIdx[top].size(); ++k)
            {
                const int ai = useIdx[top][k];
                const NccPattern& pat = topLevel.patterns[ai];
                if (!pat.mask.full())
                {
                    extractCandsTopMaskI8(pyr[top], topSum, topSq, pat, globalPolarity,
                                           (float)coarseThresh, ai, pat.angle, b0, b1, b2,
                                           out);
                }
                else if (useI16Top || pat.templ.empty())
                {
                    extractCandsTopI8(pyr[top], topNorm, pat, globalPolarity,
                                       (float)coarseThresh, ai, pat.angle, b0, b1, b2, out);
                }
                else
                {
                    cv::Mat corr;
                    cv::matchTemplate(*topFP, pat.templ, corr, cv::TM_CCORR);
                    extractCandsTop(corr, topNorm, pat, globalPolarity, (float)coarseThresh, ai,
                                    pat.angle, b0, b1, b2, out);
                }
            }
        }
        for (size_t t = 0; t < tls.size(); ++t)
            coarse.insert(coarse.end(), tls[t].begin(), tls[t].end());
    }

    if (coarse.empty())
        return {};
    {
        // 顶层候选不在这里按 NumMatches 截断。运行时探针（钩候选表插入）
        // 显示 HALCON 的名单容量约束发生在“细化后的目标层”：顶层 L3 的
        // 候选先全部细化到 L2，再按 L2 分数插入容量为 NumMatches 的名单；
        // 之后每层重复。若在顶层就截断，会漏掉“顶层分数不高、细化后才
        // 成为最优”的候选（螺母 360° 的 1.0 位姿就是这样丢的）。
        std::sort(coarse.begin(), coarse.end());
        // HALCON 的候选表插入会合并“位姿与分数完全一致”的重复项
        // （HMatchInfoListNCC.c 的插入函数用 1.19e-6 容差比较 row/col/angle/
        // score）；同一个候选被不同线程/路径重复插入会白占名单名额。
        {
            std::set<std::array<long long, 4>> seen;
            std::vector<Cand> uniq;
            uniq.reserve(coarse.size());
            for (const Cand& c : coarse)
            {
                const std::array<long long, 4> key = {
                    std::llround(c.row * 1e6), std::llround(c.col * 1e6),
                    std::llround(c.angle * 1e6), std::llround(c.score * 1e6)};
                if (seen.insert(key).second)
                    uniq.push_back(c);
            }
            coarse.swap(uniq);
        }
    }

    const double tTop = nowMs();
    if (nccDebug())
        std::fprintf(stderr,
                     "[ncc] top candidates=%zu top score=%.4f top=%.2fms "
                     "(gray=%.2f prep=%.2f)\n",
                     coarse.size(), coarse[0].score, tTop - t0, tGray - t0, tPrep - tGray);

    // ---------------- 逐层细化：位置 5×5 + 角度 ±1 个该层步长
    for (int l = top - 1; l >= 0; --l)
    {
        const NccLevel& lv = model.levels[l];
        const int h = lv.templ.rows, w = lv.templ.cols;
        const int idxStep = 1;  // 层内 pattern 相邻
        std::vector<Cand> next(coarse.size());
        for (Cand& q : next)
            q.score = -1.0;

        // O(1) 判断某角度 pattern 是否落在请求区间内，替代候选循环里的线性查找。
        std::vector<unsigned char> allowed(lv.numAngle, 0);
        for (int u : useIdx[l])
            if (u >= 0 && u < lv.numAngle)
                allowed[u] = 1;

        // 每个候选独立：并行细化，写自己的 next[ci]。
        // 预计算位置和/方差的快路径要求“所有角度的 pattern mask 都是全 1”；
        // 每个角度旋转后的模型域一般不是矩形（mask 非全 1），只能用 mask 路径。
        bool levelMaskFull = lv.mask.empty() || lv.mask.full();
        if (levelMaskFull)
            for (int u : useIdx[l])
                if (u >= 0 && u < lv.numAngle && !lv.patterns[u].mask.full())
                {
                    levelMaskFull = false;
                    break;
                }
        const int maxTopRow = pyr[l].rows - h;
        const int maxTopCol = pyr[l].cols - w;
        if (maxTopRow < 0 || maxTopCol < 0)
            return {};
        auto clipRow = [maxTopRow](int v) { return std::max(0, std::min(maxTopRow, v)); };
        auto clipCol = [maxTopCol](int v) { return std::max(0, std::min(maxTopCol, v)); };
#pragma omp parallel for schedule(dynamic, 1)
        for (int ci = 0; ci < (int)coarse.size(); ++ci)
        {
            const Cand& c = coarse[ci];
            const double cr = c.row * 2.0;
            const double cc = c.col * 2.0;
            int ai0 = 0;
            if (lv.numAngle > 1 && lv.angleStep > 1e-12)
                ai0 = (int)std::lround((c.angle - lv.patterns.front().angle) / lv.angleStep);
            ai0 = std::max(0, std::min(lv.numAngle - 1, ai0));

            Cand best;
            best.score = -1.0;
            // HALCON 的细化 worker（sub_182342720）在候选周围取 ±2 像素
            // （5×5）再乘 ±1 角度。粗层中心取整 + 半像素偏移后，误差可达
            // 1.5 个细层像素，3×3 会够不到真正的峰；每层都用 5×5。
            const int RR = 2;
            // 全 1 mask：位置窗口只和图像有关，与角度无关，先算一次 ΣI/ΣI²，
            // 再让 3 个角度共用。非全 1 mask 的每个角度 mask 不同，只能逐角度算。
            double posSum[5][5] = {}, posVar[5][5] = {};
            bool posOk[5][5] = {};
            int posRow[5][5] = {}, posCol[5][5] = {};
            if (levelMaskFull)
            {
                for (int dr = -RR; dr <= RR; ++dr)
                    for (int dc = -RR; dc <= RR; ++dc)
                    {
                        posRow[dr + RR][dc + RR] =
                            clipRow((int)std::lround(cr + dr - (h - 1) * 0.5));
                        posCol[dr + RR][dc + RR] =
                            clipCol((int)std::lround(cc + dc - (w - 1) * 0.5));
                        posOk[dr + RR][dc + RR] =
                            nccSumsAt(pyr[l], h, w, posRow[dr + RR][dc + RR],
                                      posCol[dr + RR][dc + RR], posSum[dr + RR][dc + RR],
                                      posVar[dr + RR][dc + RR]);
                    }
            }

            for (int da = -1; da <= 1; ++da)
            {
                int ai = ai0 + da * idxStep;
                // 整圈模型的 pattern 表首尾相接：索引 -1 → numAngle-1、
                // numAngle → 0（HALCON sub_18236B9A0 的环绕规则）。
                if (modelFull && lv.numAngle > 1)
                    ai = (ai % lv.numAngle + lv.numAngle) % lv.numAngle;
                if (ai < 0 || ai >= lv.numAngle || !allowed[ai])
                    continue;
                const NccPattern& pat = lv.patterns[ai];
                for (int dr = -RR; dr <= RR; ++dr)
                    for (int dc = -RR; dc <= RR; ++dc)
                    {
                        int topRow = 0, topCol = 0;
                        double s = 0.0;
                        if (levelMaskFull)
                        {
                            if (!posOk[dr + RR][dc + RR])
                                continue;
                            topRow = posRow[dr + RR][dc + RR];
                            topCol = posCol[dr + RR][dc + RR];
                            // 已找到 best 时，剩余项不可能超过 best 的窗口直接剪掉。
                            s = nccDotGivenSums(pyr[l], pat, topRow, topCol,
                                                posSum[dr + RR][dc + RR],
                                                posVar[dr + RR][dc + RR], globalPolarity,
                                                best.score);
                        }
                        else
                        {
                            // pattern 的画布/参考点可能不是模板中心
                            // （HALCON 大画布 pattern），top-left 要减 pattern 的 ref。
                            const double rref = patRefRow(pat), cref = patRefCol(pat);
                            const int maxR = pyr[l].rows - pat.height;
                            const int maxC = pyr[l].cols - pat.width;
                            if (maxR < 0 || maxC < 0)
                                continue;
                            topRow = std::max(0, std::min(maxR,
                                (int)std::lround(cr + dr - rref)));
                            topCol = std::max(0, std::min(maxC,
                                (int)std::lround(cc + dc - cref)));
                            s = nccAtIntI8(pyr, l, pat, topRow, topCol, globalPolarity,
                                            best.score);
                        }
                        if (s > best.score)
                        {
                            // 记录实际参与打分的 patch 中心：取整后可能是
                            // 半像素位置，不能沿用请求的 (row,col)。
                            const double rref = patRefRow(pat), cref = patRefCol(pat);
                            best.row = topRow + rref;
                            best.col = topCol + cref;
                            best.score = s;
                            best.ai = ai;
                            best.angle = pat.angle;
                        }
                    }
            }
            next[ci] = best;
        }
        next.erase(std::remove_if(next.begin(), next.end(),
                                  [](const Cand& q) { return q.score < 0; }),
                   next.end());

        next = dedupCands(std::move(next), 2.0, 1.5 * lv.angleStep + 1e-9);
        std::sort(next.begin(), next.end());
        // 目标层名单容量 = NumMatches（HALCON 探针在每层插入处都看到
        // a11=NumMatches）。超出容量时 HALCON 不是硬截断，而是保留前 N 个，
        // 并把后面低于 0.9×（第 1 层）/0.8×（更深层）第 N 名分数的条目删掉；
        // 分数接近的条目可以超过 N 条（HMatchInfoListNCC.c 的裁剪循环）。
        if (numMatches > 0 && (int)next.size() > numMatches &&
            numMatches >= 1 && next[(size_t)numMatches - 1].score > 0.0)
        {
            const double trimFactor = (l == 0) ? 0.9 : 0.8;
            const double cut = next[(size_t)numMatches - 1].score * trimFactor;
            size_t keep = (size_t)numMatches;
            while (keep < next.size() && next[keep].score >= cut)
                ++keep;
            next.resize(keep);
        }
        coarse = std::move(next);
        if (coarse.empty())
            return {};
        if (nccDebug())
            std::fprintf(stderr, "[ncc] L%d -> %zu top s=%.4f\n", l, coarse.size(),
                         coarse[0].score);
    }

    const double tRefine = nowMs();
    if (nccDebug())
        std::fprintf(stderr, "[ncc] refine=%.2fms\n", tRefine - tTop);

    // ---------------- 子像素：3×3×3 分数曲面
    std::vector<NccMatch> matches(coarse.size());
#pragma omp parallel for schedule(dynamic, 1)
    for (int ci = 0; ci < (int)coarse.size(); ++ci)
    {
        const Cand& c = coarse[ci];
        NccMatch m;
        m.row = c.row;
        m.col = c.col;
        m.angle = c.angle;
        m.score = c.score;

        const NccLevel& lv = model.levels[0];
        const int h = lv.templ.rows, w = lv.templ.cols;
        // HALCON 文档：参考点离最低层图像边界不足 2px 时不做子像素，
        // 只返回像素精度 + 建模角度分辨率；否则越界样本返回 0 会把
        // 二次曲面拟合拉偏。
        const double border = 2.0;
        const bool subBorderOk =
            c.row >= border && c.col >= border &&
            c.row <= (double)pyr[0].rows - 1.0 - border &&
            c.col <= (double)pyr[0].cols - 1.0 - border;
        if (doSub && lv.numAngle > 0 && subBorderOk)
        {
            double s27[27];
            const int ai0 = c.ai;
            for (int i = 0; i < 27; ++i)
                s27[i] = c.score;
            for (int dt = -1; dt <= 1; ++dt)
            {
                int ai = ai0 + dt;
                // 整圈模型的首尾 pattern 在角度上是相邻的：索引回绕。
                if (modelFull && lv.numAngle > 1)
                    ai = (ai % lv.numAngle + lv.numAngle) % lv.numAngle;
                if (ai < 0 || ai >= lv.numAngle)
                    continue;
                const NccPattern& pat = lv.patterns[ai];
                for (int dy = -1; dy <= 1; ++dy)
                    for (int dx = -1; dx <= 1; ++dx)
                    {
                        const double row = c.row + dy;
                        const double col = c.col + dx;
                        const int topRow = (int)std::lround(row - patRefRow(pat));
                        const int topCol = (int)std::lround(col - patRefCol(pat));
                        s27[(dt + 1) * 9 + (dy + 1) * 3 + (dx + 1)] =
                            nccAtIntI8(pyr, 0, pat, topRow, topCol, globalPolarity);
                    }
            }
            double dx = 0, dy = 0, dt = 0;
            fitQuadraticNcc(s27, dx, dy, dt);
            m.row = c.row + dy;
            m.col = c.col + dx;
            m.angle = c.angle + dt * lv.angleStep;
        }
        // 整圈模型折回 [modelStart, modelStart+2π)；部分模型保持原角度。
        m.angle = normalizeResultAngle(m.angle, mStart, mExtent);
        matches[ci] = m;
    }

    const double tSub = nowMs();
    if (nccDebug())
        std::fprintf(stderr, "[ncc] subpixel=%.2fms\n", tSub - tRefine);

    // ---------------- 结果 NMS + 排序/截断
    std::sort(matches.begin(), matches.end(),
              [](const NccMatch& a, const NccMatch& b) {
                  if (a.score != b.score)
                      return a.score > b.score;
                  if (a.row != b.row)
                      return a.row < b.row;
                  return a.col < b.col;
              });
    std::vector<NccMatch> out;
    const int w0 = model.templateWidth, h0 = model.templateHeight;
    // 全 1 mask 的 footprint 就是模板矩形；稀疏 mask 用最小外接旋转矩形。
    const cv::RotatedRect* footObb = model.maskFull ? nullptr : &model.maskObb;
    for (const NccMatch& m : matches)
    {
        if (m.score < minScore)
            continue;
        if (numMatches > 0 && (int)out.size() >= numMatches)
            break;
        bool skip = false;
        if (maxOverlap < 1.0)
        {
            for (const NccMatch& q : out)
                if (overlapRatioNccFootprint(footObb, model.maskBbox, w0, h0, m, q) >
                    maxOverlap)
                {
                    skip = true;
                    break;
                }
        }
        if (!skip)
            out.push_back(m);
    }

    if (nccDebug())
        std::fprintf(stderr, "[ncc] final=%zu total=%.2fms\n", out.size(), nowMs() - t0);
    return out;
}

std::vector<NccMatch> FindNccModel(const cv::Mat& image, const NccModel& model,
                                   double angleStart, double angleExtent, double minScore,
                                   int numMatches, double maxOverlap, const std::string& subPixel,
                                   int numLevels)
{
    return findNccImpl(image, model, angleStart, angleExtent, minScore, numMatches, maxOverlap,
                       subPixel, numLevels, nullptr);
}

std::vector<NccMatch> FindNccModel(const cv::Mat& image, const NccModel& model,
                                   double angleStart, double angleExtent, double minScore,
                                   int numMatches, double maxOverlap, const std::string& subPixel,
                                   int numLevels, const NccSearchCache& cache)
{
    return findNccImpl(image, model, angleStart, angleExtent, minScore, numMatches, maxOverlap,
                       subPixel, numLevels, &cache);
}

void NccSearchCache::prepare(const cv::Mat& image, int numLevels)
{
    if (image.empty())
        throw std::invalid_argument("nccMatch: empty image for search cache");
    cv::Mat gray = toGrayNcc(image);
    const int maxExtent = std::max(gray.cols, gray.rows);
    const int maxLevels = std::max(1, (int)std::floor(std::log((double)maxExtent) / std::log(2.0)));
    int autoLevels = (maxLevels <= 3) ? 1 : (maxLevels - 2);
    int lv = numLevels > 0 ? numLevels : autoLevels;
    // 只按“金字塔不会退化到 1px”封顶，不按 autoLevels 封顶：
    // 搜索图可能比模板小，Find 会用 h > pyr 检查返回空，而不是在这里抛错。
    lv = std::max(1, std::min(lv, std::min(maxLevels, 10)));

    sourceSize = image.size();
    levels = lv;
    pyr = buildPyramidNcc(gray, lv);
    pyr[lv - 1].convertTo(topF, CV_32F);
}

void NccSearchCache::clear()
{
    sourceSize = cv::Size();
    levels = 0;
    pyr.clear();
    topF.release();
}

// ---------------------------------------------------------------- 序列化
namespace {
const char kNccMagicV5[8] = {'H', 'N', 'C', 'C', 'M', '0', '0', '5'};
const char kNccMagicV6[8] = {'H', 'N', 'C', 'C', 'M', '0', '0', '6'};
template <typename T>
void wr(std::ofstream& f, const T& v)
{
    f.write((const char*)&v, sizeof(T));
}
template <typename T>
void rd(std::ifstream& f, T& v)
{
    f.read((char*)&v, sizeof(T));
}
void wrMat(std::ofstream& f, const cv::Mat& m)
{
    if (m.empty())
    {
        // 非顶层 pattern 不保留 float 模板；用 -1 类型明确表示空矩阵。
        wr(f, 0);
        wr(f, 0);
        wr(f, -1);
        return;
    }
    wr(f, m.rows);
    wr(f, m.cols);
    wr(f, m.type());
    f.write((const char*)m.data, (std::streamsize)m.total() * m.elemSize());
}
cv::Mat rdMat(std::ifstream& f)
{
    int rows = 0, cols = 0, type = 0;
    rd(f, rows);
    rd(f, cols);
    rd(f, type);
    if (rows <= 0 || cols <= 0 || type < 0)
        return cv::Mat();
    cv::Mat m(rows, cols, type);
    if (!m.empty())
        f.read((char*)m.data, (std::streamsize)m.total() * m.elemSize());
    return m;
}

/// 从已有的 int16 系数重建早停用的逐行能量（加载模型时走这里）。
void rebuildPatternEnergy(NccPattern& p)
{
    if (p.width <= 0 || p.height <= 0)
    {
        if (!p.templI8.empty())
        {
            p.width = p.templI8.cols;
            p.height = p.templI8.rows;
        }
        else
        {
            p.width = p.mask.width;
            p.height = p.mask.height;
        }
    }
    const int h = p.height, w = p.width;
    if (p.mask.empty())
        p.mask = TemplateMask::fullMask(w, h);
    const bool compact = p.templI8.empty();
    p.rowEnergy.assign(h + 1, 0.0);
    p.rowSum.assign(h + 1, 0.0);
    double energy = 0.0;
    double coeffSum = 0.0;
    for (int r = 0; r < h; ++r)
    {
        const signed char* trow = compact
                                ? p.coeff.data() + p.coeffRowOffset[(size_t)r]
                                : p.templI8.ptr<signed char>(r);
        double rowE = 0.0;
        for (int i = p.mask.rowOffset[r]; i < p.mask.rowOffset[r + 1]; ++i)
        {
            const MaskRun& run = p.mask.runs[(size_t)i];
            const int c0 = std::max(0, run.start);
            const int end = std::min(w, run.start + run.length);
            const signed char* tc = compact ? trow : (trow + c0);
            for (int c = c0; c < end; ++c)
            {
                const double f = (double)tc[c - c0] / p.qScale;
                rowE += f * f;
                coeffSum += f;
            }
            if (compact)
                trow += end - c0;
        }
        energy += rowE;
        p.rowEnergy[r + 1] = energy;
        p.rowSum[r + 1] = coeffSum;
    }
    p.energyTotal = energy;
    p.sumT = coeffSum;
    p.normT = std::sqrt(energy);
    // 浮点回退模板是归一化后的 CV_32F，它的 ΣT 与 int16 系数的 Σq/K
    // 不相等；顶层 float 路径必须用自己的 sumTF，否则低方差窗口又会
    // 出现量化残差被放大的假 1.0。
    p.sumTF = p.templ.empty() ? p.sumT : (double)cv::sum(p.templ)[0];
}
} // namespace

void NccModel::save(const std::string& path) const
{
    std::ofstream f(path.c_str(), std::ios::binary);
    if (!f)
        throw std::runtime_error("nccMatch: cannot write " + path);
    f.write(kNccMagicV5, 8);
    auto wd = [&](double v) { wr(f, v); };
    wd(originRow);
    wd(originCol);
    wd(angleStart);
    wd(angleExtent);
    wd(angleStep);
    wr(f, templateWidth);
    wr(f, templateHeight);
    mask.write(f);
    int ml = (int)metric.size();
    wr(f, ml);
    f.write(metric.data(), ml);
    wr(f, (int)levels.size());
    for (const NccLevel& lv : levels)
    {
        wr(f, lv.level);
        wr(f, lv.numAngle);
        wr(f, lv.angleStep);
        lv.mask.write(f);
        wrMat(f, lv.templ);
        wr(f, (int)lv.patterns.size());
        for (const NccPattern& p : lv.patterns)
        {
            wr(f, p.angle);
            wr(f, p.sumT);
            wr(f, p.normT);
            wr(f, p.qScale);
            wr(f, p.width);
            wr(f, p.height);
            p.mask.write(f);
            wrMat(f, p.templ);
            wrMat(f, p.templI8);
            wr(f, (int)p.coeff.size());
            if (!p.coeff.empty())
                f.write((const char*)p.coeff.data(),
                        (std::streamsize)p.coeff.size());
            wr(f, (int)p.coeffRowOffset.size());
            for (int v : p.coeffRowOffset)
                wr(f, v);
        }
    }
}

NccModel NccModel::load(const std::string& path)
{
    std::ifstream f(path.c_str(), std::ios::binary);
    if (!f)
        throw std::runtime_error("nccMatch: cannot read " + path);
    char magic[8];
    f.read(magic, 8);
    const bool v5 = (std::memcmp(magic, kNccMagicV5, 8) == 0);
    const bool v6 = (std::memcmp(magic, kNccMagicV6, 8) == 0);
    if (!v5 && !v6)
        throw std::runtime_error(
            "nccMatch: unsupported model file (expected V5/V6 format) " + path);
    NccModel m;
    auto rdv = [&](double& v) { rd(f, v); };
    rdv(m.originRow);
    rdv(m.originCol);
    rdv(m.angleStart);
    rdv(m.angleExtent);
    rdv(m.angleStep);
    rd(f, m.templateWidth);
    rd(f, m.templateHeight);
    m.mask = TemplateMask::read(f);
    int ml = 0;
    rd(f, ml);
    m.metric.resize(ml);
    if (ml > 0)
        f.read(&m.metric[0], ml);
    int nl = 0;
    rd(f, nl);
    m.levels.resize(nl);
    for (int i = 0; i < nl; ++i)
    {
        NccLevel& lv = m.levels[i];
        rd(f, lv.level);
        rd(f, lv.numAngle);
        rd(f, lv.angleStep);
        lv.mask = TemplateMask::read(f);
        lv.templ = rdMat(f);
        int np = 0;
        rd(f, np);
        lv.patterns.resize(np);
        for (int j = 0; j < np; ++j)
        {
            NccPattern& p = lv.patterns[j];
            rd(f, p.angle);
            rd(f, p.sumT);
            rd(f, p.normT);
            rd(f, p.qScale);
            rd(f, p.width);
            rd(f, p.height);
            p.mask = TemplateMask::read(f);
            p.templ = rdMat(f);
            p.templI8 = rdMat(f);
            int nc = 0;
            rd(f, nc);
            if (nc < 0 || nc > 1000000000)
                throw std::runtime_error("nccMatch: bad coefficient count");
            if (v6)
            {
                // V6 是 int16 系数：按 127/32767 转回 int8（float 系数不变）。
                const double kQ8 = 127.0 / 32767.0;
                if (!p.templI8.empty())
                {
                    cv::Mat m8;
                    p.templI8.convertTo(m8, CV_8S, kQ8);
                    p.templI8 = m8;
                    p.qScale *= kQ8;
                }
                std::vector<short> tmp16((size_t)nc);
                if (nc > 0)
                    f.read((char*)tmp16.data(),
                           (std::streamsize)((size_t)nc * sizeof(short)));
                p.coeff.resize((size_t)nc);
                for (int k = 0; k < nc; ++k)
                    p.coeff[(size_t)k] =
                        (signed char)std::lround((double)tmp16[(size_t)k] * kQ8);
            }
            else
            {
                p.coeff.resize((size_t)nc);
                if (nc > 0)
                    f.read((char*)p.coeff.data(), (std::streamsize)nc);
            }
            int no = 0;
            rd(f, no);
            if (no < 0 || no > 1000000000)
                throw std::runtime_error("nccMatch: bad coefficient row count");
            p.coeffRowOffset.resize((size_t)no);
            for (int& v : p.coeffRowOffset)
                rd(f, v);
            if (p.mask.empty() && !p.templI8.empty())
                p.mask = TemplateMask::fullMask(p.templI8.cols, p.templI8.rows);
            if (p.templI8.empty() &&
                (p.mask.empty() || (int)p.coeff.size() != p.mask.area ||
                 (int)p.coeffRowOffset.size() != p.height + 1))
                throw std::runtime_error("nccMatch: bad compact pattern data");
            rebuildPatternEnergy(p);
        }
    }
    // V5 文件也应保证每层/每 pattern 都有 mask。
    if (m.mask.empty() && m.templateWidth > 0 && m.templateHeight > 0)
        m.mask = TemplateMask::fullMask(m.templateWidth, m.templateHeight);
    m.maskFull = m.mask.empty() || m.mask.full();
    if (!m.mask.empty())
    {
        const cv::Mat maskMat = m.mask.toMat();
        std::vector<cv::Point> pts;
        cv::findNonZero(maskMat, pts);
        m.maskObb = cv::minAreaRect(pts);
        m.maskBbox = cv::boundingRect(pts);
    }
    for (NccLevel& lv : m.levels)
    {
        if (lv.mask.empty())
        {
            const int w = lv.templ.empty() ? m.templateWidth : lv.templ.cols;
            const int h = lv.templ.empty() ? m.templateHeight : lv.templ.rows;
            lv.mask = TemplateMask::fullMask(w, h);
        }
        for (NccPattern& p : lv.patterns)
            if (p.mask.empty() && !p.templI8.empty())
                p.mask = TemplateMask::fullMask(p.templI8.cols, p.templI8.rows);
    }

    // 与新建模型保持一致：非顶层只保留 int16 系数。
    for (size_t l = 0; l + 1 < m.levels.size(); ++l)
        for (NccPattern& p : m.levels[l].patterns)
            p.templ.release();
    return m;
}

} // namespace nccMatch
} // namespace match
