// HALCON 20.11 local_max_sub_pix / local_min_sub_pix 复刻。
//
// 两条 Filter 的内部实现都是“全像素扫描 + 亚像素定位 + 位置去重”，已按
// HALCON 20.11 的 CIPCriticalPoints.c 逐条复刻（见 doc/todo.md §G.52）：
//
//   Filter="gauss"：5 个平面 = derivate_gauss 的 (y, x, yy, xy, xx) 分量；
//                   位置去重比较用原图灰度。
//   Filter="facet"：先做高斯平滑（内部 = derivate_gauss 的 "none" 分量，即
//                   Phi 差分核 + 外侧 tap 吸收余尾；Sigma=0 不平滑），
//                   再由 3×3 facet 最小二乘得 5 个平面
//                   (Ir, Ic, 2Irr?, Irc, Icc)——注意实现里的 Irr/Icc 就是二阶
//                   导数（见 edges_sub_pix.cpp 的逐位序列），
//                   位置去重比较用平滑图灰度。
//
// 公共扫描核心（sub_1828A2500 / sub_1828A4D80 的语义）：
//   1. 预筛 max(|p2-p3|,|p2+p3|) >= Threshold、max(|p4-p3|,|p4+p3|) >= Threshold；
//   2. 稳定二次根 r=0.5*(p4-p2)/p3、z=sqrt(1+r*r)-|r|（带符号）得两个特征值
//      A=p2-z*p3、B=p4+z*p3；|A|,|B| > Threshold 严格成立，再按符号分
//      min(1)/max(2)/saddle(3)，只收 Filter 对应的 class；
//   3. 亚像素：Hessian 逆偏移 row=(p1*p3-p4*p0)/det、col=(p0*p3-p2*p1)/det；
//      |offset|>0.6 时改用原图 3 点抛物线（中心差分，边界 reflect-101），
//      要求 |d2x|,|d2y|>FLT_EPSILON 且新偏移 |·|<=0.6，否则丢弃；
//   4. 去重：按扫描序，在已记录点 label 图的 2x2 邻域
//      (row-1..row)x(col-1..col) 里找同 class 且距离 <=0.5 的点，
//      按图像灰度决胜；输的一方保留、旧条目作废，且 row-1 行输掉后
//      仍要继续扫描 row 行。
//
// 验证（§G.52）：用 HALCON 自己的中间平面做模型，两张真实图与全部合成平台
// 阶梯 case 的点集都与 HALCON **逐点一致**（位置 bit-exact）；本实现与
// HALCON 的残差只来自上游 derivate_gauss / facet 平面的 float 差异。

#include "local_extrema.h"

#include "deriv_core.h"

#include <opencv2/core.hpp>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cfloat>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace hv {

namespace {

struct CritEntry
{
    int cls = 0;
    float row = 0;
    float col = 0;
};

inline int mirror101(int i, int n)
{
    if (n <= 1)
        return 0;
    if (i < 0)
        i = -i;
    else if (i >= n)
        i = 2 * n - 2 - i;
    return std::min(i, n - 1);
}

/// 公共亚像素临界点扫描（gauss / facet 共用）。
///   p0/p1 = 行/列一阶导，p2/p4 = 行/列二阶导，p3 = 混合二阶导；
///   img   = 去重决胜用的图像（gauss 用原图、facet 用平滑图）。
std::vector<SubPixPoint> criticalPointsScan(const float* p0all, const float* p1all,
                                            const float* p2all, const float* p3all,
                                            const float* p4all, const float* img,
                                            int W, int H, double threshold, int mode,
                                            const char* tag)
{
    std::vector<CritEntry> entries;
    entries.reserve(1024);
    std::vector<std::int32_t> label((size_t)W * H, -1);

    const float eps = FLT_EPSILON; // 1.1920929e-07f
    const float kLim = 0.6f;
    const float kQuarter = 0.25f;

    const auto t0 = std::chrono::steady_clock::now();
    for (int r = 0; r < H; ++r)
    {
        const size_t rowBase = (size_t)r * W;
        for (int c = 0; c < W; ++c)
        {
            const size_t idx = rowBase + (size_t)c;
            const float a0 = p0all[idx];
            const float a1 = p1all[idx];
            const float a2 = p2all[idx];
            const float a3 = p3all[idx];
            const float a4 = p4all[idx];

            const float pre1 = std::max(std::fabs(a2 - a3), std::fabs(a2 + a3));
            if ((double)pre1 < threshold)
                continue;
            const float pre2 = std::max(std::fabs(a4 - a3), std::fabs(a4 + a3));
            if ((double)pre2 < threshold)
                continue;

            float A, B;
            if (a3 == 0.0f)
            {
                A = a2;
                B = a4;
            }
            else
            {
                const float rr = 0.5f * (a4 - a2) / a3;
                const float q = std::sqrt(1.0f + rr * rr) - std::fabs(rr);
                const float z = (rr >= 0.0f) ? q : -q;
                A = a2 - z * a3;
                B = a4 + z * a3;
            }
            float dominant = A, other = B;
            if (std::fabs(A) <= std::fabs(B))
            {
                dominant = B;
                other = A;
            }
            if ((double)std::fabs(dominant) <= threshold)
                continue;
            if ((double)std::fabs(other) <= threshold)
                continue;
            int cls;
            if (dominant > 0.0f && other > 0.0f)
                cls = 1;
            else if (dominant < 0.0f && other < 0.0f)
                cls = 2;
            else
                cls = 3;
            if (mode != -1 && cls != mode)
                continue;

            const float det = a2 * a4 - a3 * a3;
            float roff = 0.0f, coff = 0.0f;
            if (det != 0.0f)
            {
                roff = (a1 * a3 - a4 * a0) / det;
                coff = (a0 * a3 - a2 * a1) / det;
                if (std::fabs(roff) > kLim || std::fabs(coff) > kLim)
                {
                    const int c1 = mirror101(c + 1, W), c0 = mirror101(c - 1, W);
                    const int r1 = mirror101(r + 1, H), r0 = mirror101(r - 1, H);
                    const float I0 = img[idx];
                    const float dx = 0.5f * (img[rowBase + (size_t)c1] - img[rowBase + (size_t)c0]);
                    const float d2x = 0.5f * ((img[rowBase + (size_t)c1] - 2.0f * I0) + img[rowBase + (size_t)c0]);
                    const float dy = 0.5f * (img[(size_t)r1 * W + c] - img[(size_t)r0 * W + c]);
                    const float d2y = 0.5f * ((img[(size_t)r1 * W + c] - 2.0f * I0) + img[(size_t)r0 * W + c]);
                    if (!(std::fabs(d2y) > eps) || !(std::fabs(d2x) > eps))
                        continue;
                    coff = (-0.5f * dx) / d2x;
                    roff = (-0.5f * dy) / d2y;
                    if (!(std::fabs(roff) <= kLim) || !(std::fabs(coff) <= kLim))
                        continue;
                }
            }

            const float rowF = (float)r;
            const float colF = (float)c;
            const float prow = roff + rowF;
            const float pcol = coff + colF;
            const float curI = img[idx];

            bool merged = false;
            // HALCON 在 row-1 行“输掉”比较后仍会继续扫描 row 行。
            for (int rr = r - 1; rr <= r; ++rr)
            {
                if (rr < 0)
                    continue;
                bool rowMerged = false;
                for (int cc = c - 1; cc <= c; ++cc)
                {
                    if (cc < 0)
                        continue;
                    const std::int32_t slot = label[(size_t)rr * W + cc];
                    if (slot < 0)
                        continue;
                    CritEntry& e = entries[(size_t)slot];
                    if (e.cls != cls)
                        continue;
                    const float dr = (e.row - rowF) - roff;
                    const float dc = (e.col - colF) - coff;
                    const float dist2 = dr * dr + dc * dc;
                    if (!(dist2 <= kQuarter))
                        continue;
                    const float nbrI = img[(size_t)rr * W + cc];
                    const bool keepOld = (cls == 2) ? (nbrI >= curI)
                                       : (cls == 1) ? (curI >= nbrI)
                                                    : true;
                    if (keepOld)
                        rowMerged = true;
                    else
                        e.cls = 0; // 作废旧条目；本候选稍后仍会被记录
                    if (rowMerged)
                        break;
                }
                if (rowMerged)
                    merged = true;
            }
            if (merged)
                continue;
            CritEntry ne;
            ne.cls = cls;
            ne.row = prow;
            ne.col = pcol;
            entries.push_back(ne);
            label[idx] = (std::int32_t)entries.size() - 1;
        }
    }
    const auto t1 = std::chrono::steady_clock::now();

    std::vector<SubPixPoint> pts;
    pts.reserve(entries.size());
    for (const CritEntry& e : entries)
        if (e.cls != 0)
            pts.push_back({(double)e.row, (double)e.col});
    if (std::getenv("HV_LE_STATS"))
    {
        const double ms =
            std::chrono::duration<double, std::milli>(t1 - t0).count();
        std::fprintf(stderr,
                     "[le.stats] %s maxima=%d %dx%d entries=%zu out=%zu scan=%.2f ms\n",
                     tag, mode == 2 ? 1 : 0, W, H, entries.size(), pts.size(), ms);
    }
    return pts;
}

std::vector<SubPixPoint> localExtremaGauss(const cv::Mat& in, double sigma,
                                           double threshold, bool maxima)
{
    DerivOptions opt;
    opt.sigmaCol = sigma;
    opt.sigmaRow = sigma;
    cv::Mat ix, iy, ixx, ixy, iyy;
    std::string err;
    if (!derivateGauss(in, "x", opt, ix, err) ||
        !derivateGauss(in, "y", opt, iy, err) ||
        !derivateGauss(in, "xx", opt, ixx, err) ||
        !derivateGauss(in, "xy", opt, ixy, err) ||
        !derivateGauss(in, "yy", opt, iyy, err))
        throw std::runtime_error("local_extrema: derivateGauss failed: " + err);

    cv::Mat fimg;
    in.convertTo(fimg, CV_32F);
    // 内部平面顺序：p0=Iy, p1=Ix, p2=Iyy, p3=Ixy, p4=Ixx
    return criticalPointsScan(iy.ptr<float>(0), ix.ptr<float>(0),
                              iyy.ptr<float>(0), ixy.ptr<float>(0),
                              ixx.ptr<float>(0), fimg.ptr<float>(0), in.cols,
                              in.rows, threshold, maxima ? 2 : 1, "gauss");
}

/// facet 路径：先在平滑图上算 5 个 facet 平面，再走同一个扫描核心。
std::vector<SubPixPoint> localExtremaFacet(const cv::Mat& in, double sigma,
                                           double threshold, bool maxima)
{
    DerivOptions opt;
    opt.sigmaCol = sigma;
    opt.sigmaRow = sigma;
    cv::Mat smooth;
    const auto tf0 = std::chrono::steady_clock::now();
    if (sigma > 0.0)
    {
        std::string err;
        if (!derivateGauss(in, "none", opt, smooth, err))
            throw std::runtime_error("local_extrema: derivateGauss failed: " + err);
    }
    else
        in.convertTo(smooth, CV_32F);
    const auto tf1 = std::chrono::steady_clock::now();

    const int W = in.cols, H = in.rows;
    const size_t np = (size_t)W * (size_t)H;
    // 不零初始化（默认初始化即可）：5 个平面一共 ~6 MB，memset 在 0.5 ms 量级。
    std::unique_ptr<float[]> fp0(new float[np]);
    std::unique_ptr<float[]> fp1(new float[np]);
    std::unique_ptr<float[]> fp2(new float[np]);
    std::unique_ptr<float[]> fp3(new float[np]);
    std::unique_ptr<float[]> fp4(new float[np]);
    const float* sm = smooth.ptr<float>(0);
    const float k6 = 1.0f / 6.0f;
    const float k3 = 1.0f / 3.0f;
    const float k4 = 0.2499999850988388f; // nextafter(0.25f,0)
    // 边界行/列索引外提（原来每像素 4 次 mirror101 带分支）。
    std::vector<int> rmi((size_t)H), rpi((size_t)H), cmi((size_t)W), cpi((size_t)W);
    for (int r = 0; r < H; ++r)
    {
        rmi[(size_t)r] = mirror101(r - 1, H);
        rpi[(size_t)r] = mirror101(r + 1, H);
    }
    for (int c = 0; c < W; ++c)
    {
        cmi[(size_t)c] = mirror101(c - 1, W);
        cpi[(size_t)c] = mirror101(c + 1, W);
    }
    // 与 HALCON sub_181067680 的 float32 序列逐位一致（边界 reflect-101；
    // p4 的求和次序必须是 (L-2C)+R，见 §G.52 的平面探针）。
    // 每个像素独立计算，可安全并行（float32 运算次序与线程数无关）。
#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
    for (int r = 0; r < H; ++r)
    {
        const int rm = rmi[(size_t)r], rp = rpi[(size_t)r];
        const float* rowm = sm + (size_t)rm * W;
        const float* row0 = sm + (size_t)r * W;
        const float* rowp = sm + (size_t)rp * W;
        for (int c = 0; c < W; ++c)
        {
            const int cm = cmi[(size_t)c], cp = cpi[(size_t)c];
            const float a00 = rowm[cm];
            const float a01 = rowm[c];
            const float a02 = rowm[cp];
            const float a10 = row0[cm];
            const float a11 = row0[c];
            const float a12 = row0[cp];
            const float a20 = rowp[cm];
            const float a21 = rowp[c];
            const float a22 = rowp[cp];

            const float colL = (a00 + a10) + a20;
            const float colC = (a01 + a11) + a21;
            const float colR = (a02 + a12) + a22;
            const float q0 = (a00 - 2.0f * a10) + a20;
            const float q1 = (a01 - 2.0f * a11) + a21;
            const float q2 = (a02 - 2.0f * a12) + a22;
            const size_t idx = (size_t)r * W + c;
            fp0[idx] = (((a20 - a00) + (a21 - a01)) + (a22 - a02)) * k6;
            fp1[idx] = (colR - colL) * k6;
            fp2[idx] = ((q0 + q1) + q2) * k3;
            fp3[idx] = ((a00 - a20) - (a02 - a22)) * k4;
            fp4[idx] = ((colL - 2.0f * colC) + colR) * k3;
        }
    }
    const auto tf2 = std::chrono::steady_clock::now();
    auto pts = criticalPointsScan(fp0.get(), fp1.get(), fp2.get(), fp3.get(),
                                  fp4.get(), sm, W, H, threshold, maxima ? 2 : 1,
                                  "facet");
    if (std::getenv("HV_LE_STATS"))
    {
        const auto tf3 = std::chrono::steady_clock::now();
        const auto ms = [](auto a, auto b) {
            return std::chrono::duration<double, std::milli>(b - a).count();
        };
        std::fprintf(stderr, "[le.facet] smooth=%.2f planes=%.2f total=%.2f ms\n",
                     ms(tf0, tf1), ms(tf1, tf2), ms(tf0, tf3));
    }
    return pts;
}

std::vector<SubPixPoint> localExtrema(const Image& src, const std::string& filter,
                                      double sigma, double threshold, bool maxima)
{
    if (filter != "facet" && filter != "gauss")
        throw std::invalid_argument(
            "local_max/min_sub_pix: Filter must be \"facet\" or \"gauss\"");
    if (sigma < 0.0)
        throw std::invalid_argument("local_max/min_sub_pix: Sigma must be >= 0");
    if (!(threshold >= 0.0))
        throw std::invalid_argument("local_max/min_sub_pix: Threshold must be >= 0");
    if (filter == "gauss" && !(sigma > 0.0))
        throw std::invalid_argument(
            "local_max/min_sub_pix: Sigma must be > 0 for Filter=\"gauss\"");
    if (src.empty())
        return {};

    if (filter == "gauss")
        return localExtremaGauss(src.plane0(), sigma, threshold, maxima);
    return localExtremaFacet(src.plane0(), sigma, threshold, maxima);
}

} // namespace

std::vector<SubPixPoint> localMaxSubPix(const Image& src, const std::string& filter,
                                        double sigma, double threshold)
{
    return localExtrema(src, filter, sigma, threshold, true);
}

std::vector<SubPixPoint> localMinSubPix(const Image& src, const std::string& filter,
                                        double sigma, double threshold)
{
    return localExtrema(src, filter, sigma, threshold, false);
}

} // namespace hv
