#include "edges_sub_pix.h"

#include "contour_skeleton.h"
#include "deriv_core.h"
#include "facet_chain.h"
#include "regionMorphology.h"
#include "smooth_image.h"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>
#include <string>
#include <vector>

namespace hv {

namespace {

double sampleBilinear(const cv::Mat& m, double r, double c)
{
    const int rows = m.rows, cols = m.cols;
    r = std::min(std::max(r, 0.0), rows - 1.0);
    c = std::min(std::max(c, 0.0), cols - 1.0);
    int r0 = (int)std::floor(r), c0 = (int)std::floor(c);
    if (r0 >= rows - 1)
        r0 = rows - 2;
    if (c0 >= cols - 1)
        c0 = cols - 2;
    const double fr = r - r0, fc = c - c0;
    const double a = m.at<double>(r0, c0), b = m.at<double>(r0, c0 + 1);
    const double d = m.at<double>(r0 + 1, c0), e = m.at<double>(r0 + 1, c0 + 1);
    return (a * (1 - fc) + b * fc) * (1 - fr) + (d * (1 - fc) + e * fc) * fr;
}

// ---------------------------------------------------------------- shen
// Shen-Castan（ShS/ShE）滤波与幅值的逐位复刻（2026-12-01 解码）。
//
// 递推（IPFFVShSFilter/IPFFVShEFilter；xdest_fsize(3, mode, alpha, 0.01)
// 给出 prologue 截断 n=floor(ln(10000)/alpha)=floor(9.21034/alpha)）：
//   平滑轴：f[i]=E·f[i-1]+x[i]、b[i]=E·b[i+1]+x[i]，
//           y[i]=s0·(f[i]+b[i]−x[i])，s0=(1−E)²/(1+E)；
//   导数轴：c[i]=E·c[i-1]+x[i−1]、a[i]=E·a[i+1]+x[i+1]，y[i]=a[i]−c[i]；
//   prologue 只初始化端点状态（f[0]/b[n−1]/c[0]/a[n−1]），用镜像
//   （reflect-101）样本的**截断权重**求和。
// 验证（in64，α=0.5/1.0）：与 IPEdges(filter=3, a11=1) 的 float32
// gx/gy 逐像素差 ≤1.2e-5（max），mean ~1e-6 —— float32 级一致。
//
// 幅值（IPShEAmpPhi worker sub_18187E5C0，见 doc/todo.md §G.14）：
//   x0=gy、x1=gx；|x0|<0.5 → amp=|x1|；
//   r=x1/x0，deg = r>=0 ? A(r) : 180−A(−r)，
//   A(r) 用三张 atan 表（比例 64/8/1，阈值 2.15/7.12/95.5）；
//   deg==180 → amp=|x0|；否则 comp=(46≤deg≤134)?x1:x0，
//   amp=|comp·T[deg]|；shen 的 T[d]=1/max(|cos|,|sin|)，
//   mshen 用从 halcon.dll dump 的 kShMshenTable。
inline int shMirror(int i, int n)
{
    if (n <= 1)
        return 0;
    const int p = 2 * n - 2;
    i %= p;
    if (i < 0)
        i += p;
    return (i < n) ? i : (p - i);
}

int shPrologue(double alpha)
{
    const int n = (int)std::floor(9.210340371976184 / alpha);
    return std::max(1, n);
}

void shsSmoothAxis(const cv::Mat& src, cv::Mat& dst, double alpha, int axis)
{
    const int rows = src.rows, cols = src.cols;
    const int n = (axis == 0) ? rows : cols;
    const int m = (axis == 0) ? cols : rows;
    dst.create(rows, cols, CV_64F);
    const double E = std::exp(-alpha);
    const double s0 = (1.0 - E) * (1.0 - E) / (1.0 + E);
    const int np = shPrologue(alpha);
    auto computeLine = [&](const double* x, double* outp) {
        static thread_local std::vector<double> f, b;
        if ((int)f.size() != n)
        {
            f.resize((size_t)n);
            b.resize((size_t)n);
        }
        double fb = 0.0, bb = 0.0;
        double ek = E;
        for (int k = 1; k <= np; ++k, ek *= E)
        {
            fb += ek * x[(size_t)shMirror(-k, n)];
            bb += ek * x[(size_t)shMirror(n - 1 + k, n)];
        }
        f[0] = x[0] + fb;
        for (int i = 1; i < n; ++i)
            f[(size_t)i] = E * f[(size_t)i - 1] + x[(size_t)i];
        b[(size_t)(n - 1)] = x[(size_t)(n - 1)] + bb;
        for (int i = n - 2; i >= 0; --i)
            b[(size_t)i] = E * b[(size_t)i + 1] + x[(size_t)i];
        for (int i = 0; i < n; ++i)
        {
            const double v = s0 * (f[(size_t)i] + b[(size_t)i] - x[(size_t)i]);
            // HALCON 的输出平面是 float32（IPEdges 的 a11=1 路径）。
            outp[(size_t)i] = (double)(float)v;
        }
    };
    if (axis == 1)
    {
#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
        for (int j = 0; j < m; ++j)
            computeLine(src.ptr<double>(j), dst.ptr<double>(j));
        return;
    }
    constexpr int kG = 8;
    const int nb = (cols + kG - 1) / kG;
#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
    for (int bb2 = 0; bb2 < nb; ++bb2)
    {
        const int c0 = bb2 * kG;
        const int g = std::min(kG, cols - c0);
        static thread_local std::vector<double> xs, os;
        xs.resize((size_t)g * n);
        os.resize((size_t)g * n);
        for (int i = 0; i < n; ++i)
        {
            const double* row = src.ptr<double>(i) + c0;
            for (int l = 0; l < g; ++l)
                xs[(size_t)l * n + i] = row[l];
        }
        for (int l = 0; l < g; ++l)
            computeLine(&xs[(size_t)l * n], &os[(size_t)l * n]);
        for (int i = 0; i < n; ++i)
        {
            double* row = dst.ptr<double>(i) + c0;
            for (int l = 0; l < g; ++l)
                row[l] = os[(size_t)l * n + i];
        }
    }
}

void shsDerivAxis(const cv::Mat& src, cv::Mat& dst, double alpha, int axis)
{
    const int rows = src.rows, cols = src.cols;
    const int n = (axis == 0) ? rows : cols;
    const int m = (axis == 0) ? cols : rows;
    dst.create(rows, cols, CV_64F);
    const double E = std::exp(-alpha);
    const int np = shPrologue(alpha);
    auto computeLine = [&](const double* x, double* outp) {
        static thread_local std::vector<double> c, a;
        if ((int)c.size() != n)
        {
            c.resize((size_t)n);
            a.resize((size_t)n);
        }
        double cb = 0.0, ab = 0.0;
        double ek = 1.0;
        for (int k = 1; k <= np; ++k, ek *= E)
        {
            cb += ek * x[(size_t)shMirror(-k, n)];
            ab += ek * x[(size_t)shMirror(n - 1 + k, n)];
        }
        c[0] = cb;
        for (int i = 1; i < n; ++i)
            c[(size_t)i] = E * c[(size_t)i - 1] + x[(size_t)i - 1];
        a[(size_t)(n - 1)] = ab;
        for (int i = n - 2; i >= 0; --i)
            a[(size_t)i] = E * a[(size_t)i + 1] + x[(size_t)i + 1];
        for (int i = 0; i < n; ++i)
            outp[(size_t)i] = (double)(float)(a[(size_t)i] - c[(size_t)i]);
    };
    if (axis == 1)
    {
#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
        for (int j = 0; j < m; ++j)
            computeLine(src.ptr<double>(j), dst.ptr<double>(j));
        return;
    }
    constexpr int kG = 8;
    const int nb = (cols + kG - 1) / kG;
#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
    for (int blk = 0; blk < nb; ++blk)
    {
        const int c0 = blk * kG;
        const int g = std::min(kG, cols - c0);
        static thread_local std::vector<double> xs, os;
        xs.resize((size_t)g * n);
        os.resize((size_t)g * n);
        for (int i = 0; i < n; ++i)
        {
            const double* row = src.ptr<double>(i) + c0;
            for (int l = 0; l < g; ++l)
                xs[(size_t)l * n + i] = row[l];
        }
        for (int l = 0; l < g; ++l)
            computeLine(&xs[(size_t)l * n], &os[(size_t)l * n]);
        for (int i = 0; i < n; ++i)
        {
            double* row = dst.ptr<double>(i) + c0;
            for (int l = 0; l < g; ++l)
                row[l] = os[(size_t)l * n + i];
        }
    }
}

// IPShEAmpPhi 的整度 atan 表（qword_183CAD538/540/548，dump 见
// sh_atan_tables.inc）。注意 1x 表在 i=36..38 存 89（round(atan(i)) 为
// 88），必须用 dump 的表才能逐值一致（probe_sh_tables）。
#include "sh_atan_tables.inc"

int shAtanDeg(double r)
{
    if (r <= 2.15)
        return kShAtan64[(int)(r * 64.0)];
    if (r <= 7.12)
        return kShAtan8[(int)(r * 8.0)];
    if (r <= 95.5)
        return kShAtan1[(int)r];
    return 90;
}

#include "shen_mshen_table.inc"

// first=true 表示该像素是 worker 一次 run 的起点（转置平面里每列 run 的
// 末行，即图像 row=h-1）：起点用「|x0|<0.5 → |x1|」单门限，主循环用
// 双门限（|x1|<0.5 → |x0|；再 |x0|<0.5 → |x1|）。证据：hook
// sub_18187F8E0 + 受控平面实验（probe_she_probe），见 doc/todo.md §G.17。
double shsAmplitude(double gx, double gy, bool mshen, bool first)
{
    const double kDeg = 3.14159265358979323846 / 180.0;
    const double x0 = gy, x1 = gx;
    if (first)
    {
        if (std::fabs(x0) < 0.5)
            return std::fabs(x1);
    }
    else
    {
        if (std::fabs(x1) < 0.5)
            return std::fabs(x0);
        if (std::fabs(x0) < 0.5)
            return std::fabs(x1);
    }
    const double r = x1 / x0;
    const int deg = (r >= 0.0) ? shAtanDeg(r) : (180 - shAtanDeg(-r));
    if (deg == 180)
        return std::fabs(x0);
    const double comp = (deg >= 46 && deg <= 134) ? x1 : x0;
    double T;
    if (mshen)
        T = kShMshenTable[deg];
    else if (deg <= 45)
        T = 1.0 / std::cos((double)deg * kDeg);
    else if (deg <= 134)
        T = 1.0 / std::sin((double)deg * kDeg);
    else
        T = 1.0 / std::fabs(std::cos((double)deg * kDeg));
    return std::fabs(comp * T);
}

} // namespace

std::vector<XldCont> edgesSubPix(const Image& src, const std::string& filter,
                                 double alpha, double low, double high)
{
    // HV_FACET_SRC 诊断用：facet 输入图缓存。
    cv::Mat gFacetSrcBuf;
    if (src.empty())
        return {};

    std::string f = filter;
    // HALCON：首字符 'm' 是“修正版”标志（mshen/mshen_junctions），
    // 对应 CIPEdgeSub 的 v9=1（同一标志也用于 lanser1/2）。
    const bool mFlag = (!f.empty() && f[0] == 'm');
    if (mFlag)
        f = f.substr(1);
    static const std::string kJunc = "_junctions";
    if (f.size() > kJunc.size() &&
        f.compare(f.size() - kJunc.size(), kJunc.size(), kJunc) == 0)
        f.resize(f.size() - kJunc.size());
    const bool isShen = (f == "shen");
    const bool isDer1 = (f == "deriche1" || f == "lanser1");
    const bool isFast = (f == "sobel_fast");
    const bool isCanny = (f == "canny");
    if (!isShen && !isFast && f != "sobel" && f != "canny" && f != "deriche1" &&
        f != "deriche2" && f != "lanser1" && f != "lanser2")
        throw std::invalid_argument("edges_sub_pix: unsupported Filter");

    // HALCON 的 Filter 是“边缘提取前的平滑/导数滤波器”。当前：
    //   sobel       : facet 路径（amp=|gx|+|gy|，Sobel÷4），噪声图逐点
    //                 ≤6e-6；BLOB 20 链/68 点逐点一致；
    //   deriche1/2、lanser1/2：amp = AmpPhi 幅值（smooth_image.cpp），
    //                 facet 链；噪声图 4/4 例结构一致，点差
    //                 sobel/deriche2/lanser2 ≤6e-6、deriche1/lanser1
    //                 ≤3.9e-5（BLOB 另走闭合环路径，3.3e-3/7.8e-3）；
    //   shen        : ShS/ShE 递推（float 幅值，不量化）+ IPShCorrection
    //                 修正 + dump 的 atan 表 + facet 选点（STEP 4.3e-7、
    //                 BLOB 2e-6，随机图 ≤1e-5；facet 五平面已按
    //                 sub_181067680 的精确 float32 序列计算）；
    //   mshen       : 同 shen，但幅值修正表换成 dump 出的 kShMshenTable
    //                 （随机图 ≤2.5e-5，链数/点数 4/4 一致）；
    //   canny       : 2·hypot(derivate_gauss x/y, sigma=Alpha) + facet 链
    //                 （随机图 4/4 结构一致、点差 ≤5.7e-5，STEP 0）；
    //                 derivate_gauss 内部已含高斯平滑，且 facet 的 3×3
    //                 平面+Newton 步完成定位，故无需额外 smoothImage/
    //                 NMS（HALCON 同样直接送入 IPEdgesFacet）；
    //   sobel_fast  : NMS+细化路径（BLOB 13 点逐点逐序 ≤2e-6）。
    const double a = std::max(alpha, 0.01);
    const auto preT0 = std::chrono::steady_clock::now();
    bool reverseOrder = false;
    const cv::Mat& srcPlane = src.plane0();
    const int rows = srcPlane.rows, cols = srcPlane.cols;
    if (isDer1)
        // 闭合环输出方向：deriche1/lanser1 的 BLOB 环按反向输出。
        reverseOrder = true;

    // 只有 sobel/sobel_fast/shen/mshen 需要灰度图与 Sobel 初值；
    // deriche1/deriche2/lanser1/lanser2/canny 各自在下文直接从 src 计算
    // 幅值，先前的 smoothImage+Sobel+magnitude 是死代码（已删除）。
    const bool needSobel = (f == "sobel" || isFast);
    cv::Mat gray, gx, gy, mag;
    if (needSobel || isShen)
        srcPlane.convertTo(gray, CV_64F);
    if (isShen)
    {
        // Shen-Castan：先沿一个轴平滑（ShS），再沿另一轴求导（ShE），
        // 二者都是带截断 prologue 的 1D 递推（见文件头 shsSmoothAxis /
        // shsDerivAxis 的证据注释）。
        cv::Mat smx, smy;
        shsSmoothAxis(gray, smx, a, 1); // S_x
        shsSmoothAxis(gray, smy, a, 0); // S_y
        shsDerivAxis(smy, gx, a, 1);    // D_x S_y
        shsDerivAxis(smx, gy, a, 0);    // D_y S_x
    }
    else if (needSobel)
    {
        cv::Mat kx =
            (cv::Mat_<double>(3, 3) << -1, 0, 1, -2, 0, 2, -1, 0, 1);
        cv::Mat ky =
            (cv::Mat_<double>(3, 3) << -1, -2, -1, 0, 0, 0, 1, 2, 1);
        cv::filter2D(gray, gx, CV_64F, kx, cv::Point(-1, -1), 0,
                     cv::BORDER_REFLECT_101);
        cv::filter2D(gray, gy, CV_64F, ky, cv::Point(-1, -1), 0,
                     cv::BORDER_REFLECT_101);
    }
    // HALCON 的 sobel 幅值来自 IPEdges/edges_image('sobel_fast')：Sobel
    // 核归一化到 ÷4，再取 sqrt(gx²+gy²)；Low/High 也按该尺度解释。
    // canny 的幅值在下方由 derivate_gauss 计算，不使用这里的 gx/gy。
    if (isFast)
    {
        gx *= 0.25;
        gy *= 0.25;
    }
    if (isShen)
    {
        // Shen/mshen 的幅值由 IPShEAmpPhi（worker sub_18187E5C0）合成：
        // φ=atan2(x1,x0)（x0=gy, x1=gx）折到 [0,π)，deg=round 到整度
        // （三张 atan 表，比例 64/8/1），幅值 = |comp|·T[deg]，其中
        // comp 在 deg∈[46,134] 取 x1、否则取 x0，T 为 IPShCorrection
        // （RVA 0x1878840）生成的 181 项表（shen 为 1/max(|cos|,|sin|)，
        // mshen 为 dump 出的 kShMshenTable）。证据见 shsAmplitude 与
        // shen_mshen_table.inc 头注释。
        mag.create(gx.size(), CV_64F);
#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
        for (int r = 0; r < gx.rows; ++r)
            for (int c = 0; c < gx.cols; ++c)
                mag.at<double>(r, c) = (double)(float)shsAmplitude(
                    gx.at<double>(r, c), gy.at<double>(r, c), mFlag,
                    r == gray.rows - 1);
    }
    else if (isFast)
        cv::magnitude(gx, gy, mag);
    if (isDer1)
    {
        const auto d1T0 = std::chrono::steady_clock::now();
        // HALCON 的 deriche1/lanser1 内部幅值（IPEdges filter=1 的
        // AmpPhi）：一阶递推平滑+导数核，见 smooth_image.cpp 的
        // deriche1Amplitude。幅值随后按 uint2 量化（edges_image 的 Amp
        // 输出为 uint2；IPEdgesSubPix 先 IPConvBToF 成 float 再送入 facet）。
        hv::deriche1Gradients(src.plane0(), a, gx, gy);
        // 复用上面的梯度：deriche1Amplitude 内部会再算一次 TF 递推。
        mag = hv::deriche1AmplitudeFromGradients(gx, gy, f == "lanser1");
#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
        for (int r = 0; r < mag.rows; ++r)
            for (int c = 0; c < mag.cols; ++c)
                mag.at<double>(r, c) = std::floor(mag.at<double>(r, c) + 0.5);
        if (std::getenv("HV_EDGES_PROF"))
            std::fprintf(stderr, "[edges.prof] d1filter(%s)=%.1fms\n",
                         f.c_str(),
                         std::chrono::duration<double, std::milli>(
                             std::chrono::steady_clock::now() - d1T0)
                             .count());
    }
    if (isShen)
    {
        // HV_SHEN_SEC：诊断开关，把 shen 幅值换成 HALCON 的整度 sec 合成
        // （hi/cos(deg)，deg=round(atan(int(lo/hi·64)/64))），用于与
        // ip_f3_* 的内部 amp 对照。
        if (std::getenv("HV_SHEN_SEC"))
        {
            const double kRad = 3.14159265358979323846 / 180.0;
            for (int r = 0; r < mag.rows; ++r)
                for (int c = 0; c < mag.cols; ++c)
                {
                    const double ax = std::fabs(gx.at<double>(r, c));
                    const double ay = std::fabs(gy.at<double>(r, c));
                    const double hi = std::max(ax, ay);
                    const double lo = std::min(ax, ay);
                    if (!(hi > 0.0))
                    {
                        mag.at<double>(r, c) = 0.0;
                        continue;
                    }
                    const int idx = (int)(lo / hi * 64.0);
                    const int deg = (int)std::floor(
                        std::atan((double)idx / 64.0) / kRad + 0.5);
                    mag.at<double>(r, c) =
                        hi / std::cos((double)deg * kRad);
                }
        }
        // 内部 IPEdges(filter=3, a11=1) 的 amp 是 float32（探针
        // ip_f3_blob12_amp.txt 的值为 0.0075/4.2098…，非整数），facet
        // 直接使用未量化的幅值——若按 uint2 取整会引入 ~0.01–0.03 px
        // 的位置偏差（edges_image('shen') 的公开 Amp 才输出 uint2）。
        if (std::getenv("HV_SHEN_Q"))
            for (int r = 0; r < mag.rows; ++r)
                for (int c = 0; c < mag.cols; ++c)
                    mag.at<double>(r, c) =
                        std::floor(mag.at<double>(r, c) + 0.5);
    }

    const double highEff = std::max(low, high);

    // shen 的 facet 模型（与 plain sobel 相同）：对幅值图取 3×3 的
    // Ir/Ic/2Irr/Irc/2Icc 五个平面（sub_181067680），沿 |λ| 较大的
    // Hessian 特征向量 (a,b) 做一次 Newton 步，H<0 时 t=−L/H，
    // 点 = (row+t·a, col+t·b)，要求 |t·a|,|t·b|<=0.5。
    // 探针 probe_hook_worker/probe_hook_planes 在 plain sobel 上逐值
    // 验证过该式；shen 的幅值图用 uint2 量化后的值。
    auto shenFacetShift = [&](int r, int c, double& dc, double& dr) -> bool {
        auto A = [&](int rr, int cc) -> double {
            if (rows > 1)
            {
                if (rr < 0)
                    rr = -rr;
                if (rr >= rows)
                    rr = 2 * rows - 2 - rr;
            }
            if (cols > 1)
            {
                if (cc < 0)
                    cc = -cc;
                if (cc >= cols)
                    cc = 2 * cols - 2 - cc;
            }
            rr = std::min(std::max(rr, 0), rows - 1);
            cc = std::min(std::max(cc, 0), cols - 1);
            return mag.at<double>(rr, cc);
        };
        const double al = A(r - 1, c - 1), ac = A(r - 1, c),
                     ar = A(r - 1, c + 1);
        const double ml = A(r, c - 1), mc = A(r, c), mr = A(r, c + 1);
        const double bl = A(r + 1, c - 1), bc = A(r + 1, c),
                     br = A(r + 1, c + 1);
        const double Ir = ((bl + bc + br) - (al + ac + ar)) / 6.0;
        const double Ic = ((ar + br + mr) - (al + bl + ml)) / 6.0;
        const double p2 =
            ((al + ac + ar) + (bl + bc + br) - 2.0 * (ml + mc + mr)) / 3.0;
        const double p3 = ((al - ar) - (bl - br)) / 4.0;
        const double p4 =
            ((al + ar + bl + br) + (ml + mr) - 2.0 * (ac + mc + bc)) / 3.0;
        const double trh = 0.5 * (p2 + p4);
        const double dh = 0.25 * (p2 - p4) * (p2 - p4) + p3 * p3;
        const double sh = std::sqrt(std::max(0.0, dh));
        const double l1 = trh + sh, l2 = trh - sh;
        const double lam = (std::fabs(l1) >= std::fabs(l2)) ? l1 : l2;
        double a = p3, b = lam - p2;
        if (std::fabs(a) + std::fabs(b) < 1e-12)
        {
            a = lam - p4;
            b = p3;
        }
        const double nn = std::hypot(a, b);
        if (!(nn > 0.0))
            return false;
        a /= nn;
        b /= nn;
        const double L = a * Ir + b * Ic;
        const double H = a * a * p2 + 2.0 * a * b * p3 + b * b * p4;
        if (!(H < 0.0))
            return false;
        const double t = -L / H;
        if (!std::isfinite(t))
            return false;
        dc = t * b;
        dr = t * a;
        // shen 当前的“逐像素 mask”近似用 0.5（改 0.6 会把 2 像素宽边带
        // 的另一列也选入，链被拆成多段；shen 的 facet 链语义仍未复刻）。
        if (std::fabs(dc) > 0.5 || std::fabs(dr) > 0.5)
            return false;
        return true;
    };

    // ---------------------------------------------------------------- facet
    // HALCON 的 IPEdgesSubPix + IPEdgesFacet（sobel/deriche2/lanser2，以及
    // deriche1/lanser1 的非闭合环情形）：
    //   1) amp：sobel=|gx|+|gy|（Sobel÷4）；deriche1/2、lanser1/2 用
    //      AmpPhi 幅值（见 smooth_image.cpp）；均由调用方传入；
    //   2) 阈值 amp >= Low 得 region；
    //   3) 对 region 像素用内部 `sub_181067680` 的 5 个 3×3 facet 平面：
    //        Ir=((g+h+i)-(a+b+c))/6, Ic=((c+f+i)-(a+d+g))/6,
    //        A=2Irr=((a+b+c)+(g+h+i)-2(d+e+f))/3,
    //        C=Irc=((a-c)-(g-i))/4,
    //        B=2Icc=((a+c+g+i)+(d+f)-2(b+e+h))/3;
    //   4) 亚像素位置：取 |λ| 较大的 Hessian 特征向量 (a,b)，
    //      L=a·Ir+b·Ic，H=a²A+2abC+b²B，H<0 时 t=−L/H，
    //      点 = (r+t·a, c+t·b)；|t·a|,|t·b|≤0.6（0.6 由 case0 的
    //      HALCON 输入平面反推，见下）。
    //   5) 方向 (o2,o3) 按 sub_180EA8F40 的闭式：
    //      t=0.5*(B-A)/C, r=sign(t)(sqrt(1+t²)−|t|)，
    //      mask=|A−Cr|>|B+Cr|，(o2,o3)=mask?(1,−r):(r,1)。
    //   6) 链化：buildFacetChains（HQSort 选种 + 行走 + 端点连接 + 切分，
    //      见 facet_chain.h）。
    // 证据：probe_conn/probe_splice2/probe_owner/trace2、probe_facet_in2、
    // probe_chain_case0/probe_chain_bp2_d1；BLOB 与 16×16 噪声图逐点
    // ≤6e-6（tests/data/facet_walk_blob_golden.txt、edges_rand2_golden.txt）。
    auto runFacet = [&](const cv::Mat& amp, bool reversePoints,
                        bool mergeAttach = false,
                        const cv::Mat* facetSrc = nullptr)
        -> std::vector<XldCont> {
        const bool prof = std::getenv("HV_EDGES_PROF") != nullptr;
        const bool dbgChain = std::getenv("HV_FACET_DEBUG") != nullptr;
        const auto profT0 = std::chrono::steady_clock::now();
        cv::Mat sel = cv::Mat::zeros(rows, cols, CV_8U);
#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
        for (int r = 0; r < rows; ++r)
            for (int c = 0; c < cols; ++c)
                if (amp.at<double>(r, c) >= low)
                    sel.at<uchar>(r, c) = 1;
        cv::Mat dil;
        cv::dilate(sel, dil,
                   cv::getStructuringElement(cv::MORPH_RECT, cv::Size(5, 5)),
                   cv::Point(-1, -1), 1, cv::BORDER_CONSTANT, cv::Scalar(0));
        auto AF = [&](int r, int c) -> float {
            // 边界按 reflect-101 取样（probe：STEP 阶跃图 row0/row11 的点
            // 与内部点的法向一致，说明内部 3×3 读取等价于镜像扩展）。
            if (rows > 1)
            {
                if (r < 0)
                    r = -r;
                if (r >= rows)
                    r = 2 * rows - 2 - r;
            }
            if (cols > 1)
            {
                if (c < 0)
                    c = -c;
                if (c >= cols)
                    c = 2 * cols - 2 - c;
            }
            r = std::min(std::max(r, 0), rows - 1);
            c = std::min(std::max(c, 0), cols - 1);
            // amp 已按 float32 取整；转回 float 即 HALCON 的输入平面值。
            return (float)(facetSrc ? facetSrc->at<double>(r, c)
                                    : amp.at<double>(r, c));
        };
        const size_t np = (size_t)rows * cols;
        // 诊断开关：shen/deriche1 走 uint2 amp 路径时，HALCON 的有效点规则
        // 可能与 float amp 路径（sobel/deriche2）不同——密集图上点数只有
        // HALCON 的 54%（COMPARE_REPORT.md）。HV_SHEN_RELAX=1 时跳过 H<0
        // 与 |t|<=0.6 的筛选，用于定位有效掩膜差异。
        const bool relaxShen = isShen && std::getenv("HV_SHEN_RELAX") != nullptr;
        // 诊断：facet 亚像素偏移阈值（§G.59 实验用；默认 0.6）。
        double facetTMax = 0.6;
        if (const char* e9 = std::getenv("HV_FACET_TMAX"))
            facetTMax = std::atof(e9);
        // HALCON facet worker 的 5 个平面（float32，行优先索引）：
        //   amp = |gx|+|gy|；dir = 半角公式给出的法向分量；row/col = 亚像素坐标。
        // 方向按 sub_180EA8F40（非 AVX 路径）的闭式复刻：
        //   t=0.5*(p4-p2)/p3, r=sign(t)(sqrt(1+t²)-|t|),
        //   A=p2-p3r, B=p4+p3r, mask=|A|>|B|,
        //   (dirU,dirV) = mask ? (1,-r) : (r,1)。
        // 该式与 HALCON 输出的 (o2,o3) 夹角在全部 55 个有效像素上
        // ≤1 ULP（probe_facet_in2 的输入平面 + work_01 输出平面核对）。
        std::vector<float> fAmp(np, 0.0f), fDirU(np, 0.0f), fDirV(np, 0.0f),
            fRow(np, 0.0f), fCol(np, 0.0f);
        std::vector<float> fIr2(np, 0.0f), fIc2(np, 0.0f);
        std::vector<unsigned char> fValid(np, 0);
#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
        for (int r = 0; r < rows; ++r)
            for (int c = 0; c < cols; ++c)
            {
                // 内部区域 = amp>=Low（阈值区域本身；5×5 膨胀只用于
                // float 转换的 domain，不参与点计算——STEP 全行/列都有点）。
                if (!sel.at<uchar>(r, c))
                    continue;
                // 5 个 facet 平面的 HALCON 精确 float32 序列（sub_181067680；
                // 由 probe_facet_lab 的哨兵掩膜实验逐位反推出，136/136
                // 平面值与 HALCON 一致；p3 的系数是 nextafter(0.25f,0)）：
                //   Ir = ((b0-t0)+(b1-t1)+(b2-t2)) * 1/6f（先竖向差再横向和）
                //   Ic = (((r0+r1)+r2) - ((l0+l1)+l2)) * 1/6f（列和）
                //   p2 = ((d0+d1)+d2) * 1/3f，d=top-2*mid+bottom（先竖向二阶差）
                //   p3 = ((a00-a20)-(a02-a22)) * k4f
                //   p4 = ((L-C)+(R-C)) * 1/3f（列和，L/C/R 为左/中/右列）
                const float a00 = AF(r - 1, c - 1), a01 = AF(r - 1, c),
                            a02 = AF(r - 1, c + 1);
                const float a10 = AF(r, c - 1), a11 = AF(r, c),
                            a12 = AF(r, c + 1);
                const float a20 = AF(r + 1, c - 1), a21 = AF(r + 1, c),
                            a22 = AF(r + 1, c + 1);
                const float k6 = 1.0f / 6.0f;
                const float k3 = 1.0f / 3.0f;
                const float k4 = 0.2499999850988388f; // nextafter(0.25f,0)
                const float fIr =
                    (((a20 - a00) + (a21 - a01)) + (a22 - a02)) * k6;
                const float colL = (a00 + a10) + a20;
                const float colC = (a01 + a11) + a21;
                const float colR = (a02 + a12) + a22;
                const float fIc = (colR - colL) * k6;
                const float q0 = (a00 - 2.0f * a10) + a20;
                const float q1 = (a01 - 2.0f * a11) + a21;
                const float q2 = (a02 - 2.0f * a12) + a22;
                const float fP2 = ((q0 + q1) + q2) * k3;
                const float fP3 = ((a00 - a20) - (a02 - a22)) * k4;
                const float fP4 = ((colL - colC) + (colR - colC)) * k3;
                const double Ir = fIr, Ic = fIc, p2 = fP2, p3 = fP3, p4 = fP4;
                // HALCON 的方向（sub_180EA8F40，float32 闭式）：
                // t=0.5*(p4-p2)/p3, r=sign(t)(sqrt(1+t²)-|t|),
                // nrm=1/sqrt(r²+1)（一次 Newton 精化），
                // A=p2-p3*r, B=p4+p3*r, mask=|A|>|B|,
                // (a,b)=mask?(nrm,-r·nrm):(r·nrm,nrm)。
                float fR = 0.0f, fNrm = 1.0f;
                if (fP3 != 0.0f)
                {
                    const float ft = 0.5f * (fP4 - fP2) / fP3;
                    const float fs = std::sqrt(1.0f + ft * ft);
                    fR = fs - std::fabs(ft);
                    if (ft < 0.0f)
                        fR = -fR;
                    const float s2 = fR * fR + 1.0f;
                    const float inv = 1.0f / std::sqrt(s2);
                    fNrm = (inv * -0.5f) * (s2 * inv * inv - 3.0f);
                }
                const float fA = fP2 - fP3 * fR;
                const float fB = fP4 + fP3 * fR;
                const bool fmask = std::fabs(fA) > std::fabs(fB);
                const float fnr = fR * fNrm;
                const float foU = fmask ? fNrm : fnr;  // 行分量（v40）
                const float foV = fmask ? -fnr : fNrm; // 列分量（v41）
                // 位置：同一 float32 方向做 Newton 步（worker v89..v99）：
                // H=(p2*a+2*p3*b)*a+p4*b*b, L=Ir*a+Ic*b, t=L/H，
                // row=r-t*a, col=c-t*b。近垂直/水平边时 r 在 float32 下
                // 溢为 0，位置精确落在整行/列（这决定了 shen (3,8) 的 3.0）。
                const double oU = (double)foU, oV = (double)foV;
                const double L = oU * Ir + oV * Ic;
                const double H = (oU * p2 + 2.0 * oV * p3) * oU + oV * oV * p4;
                double t = 0.0;
                if (!(H < 0.0))
                {
                    if (!relaxShen)
                        continue;
                }
                else
                {
                    t = -L / H;
                    if (!std::isfinite(t))
                        continue;
                }
                // sub_180EA75C0（facet worker）：亚像素偏移超过阈值的点
                // 不写入 row/col（且 amp 平面在该像素被清零）。阈值由
                // case0（16×16 噪声阶跃）的 HALCON 输入平面反推：
                // 接受的最大 |t·a|/|t·b| = 0.5894，拒绝的最小 = 0.6149
                // → **0.6**（旧值 0.5 会漏掉整列 col7，导致链/种子不同；
                // probe_chain_case0 的 a4 幅值平面在 10 个像素上被清零，
                // 与 |t|>0.6 完全一致）。
                const double dx = t * oV, dy = t * oU;
                if (!relaxShen &&
                    (std::fabs(dx) > facetTMax ||
                     std::fabs(dy) > facetTMax))
                    continue;
                const size_t pi = (size_t)r * cols + c;
                fAmp[pi] = (float)amp.at<double>(r, c);
                fIr2[pi] = fIr;
                fIc2[pi] = fIc;
                fDirU[pi] = foU;
                fDirV[pi] = foV;
                fRow[pi] = (float)((double)r + dy);
                fCol[pi] = (float)((double)c + dx);
                fValid[pi] = 1;
            }
        if (std::getenv("HV_FACET_AMP_DUMP"))
        {
            const std::string pre = "build/facetamp_" + f;
            auto dumpD = [](const std::string& fn, const cv::Mat& m) {
                FILE* fd2 = std::fopen(fn.c_str(), "w");
                if (!fd2)
                    return;
                for (int yy = 0; yy < m.rows; ++yy)
                {
                    for (int xx = 0; xx < m.cols; ++xx)
                        std::fprintf(fd2, "%.9g ",
                                     m.at<double>(yy, xx));
                    std::fprintf(fd2, "\n");
                }
                std::fclose(fd2);
            };
            auto dumpF = [](const std::string& fn,
                            const std::vector<float>& v, int w2,
                            int h2) {
                FILE* fd2 = std::fopen(fn.c_str(), "w");
                if (!fd2)
                    return;
                for (int yy = 0; yy < h2; ++yy)
                {
                    for (int xx = 0; xx < w2; ++xx)
                        std::fprintf(fd2, "%.9g ",
                                     (double)v[(size_t)yy * w2 + xx]);
                    std::fprintf(fd2, "\n");
                }
                std::fclose(fd2);
            };
            dumpD(pre + "_amp.txt", amp);
            dumpF(pre + "_ir.txt", fIr2, cols, rows);
            dumpF(pre + "_ic.txt", fIc2, cols, rows);
        }
        // 链化：sub_180EC7660 的行走 + 端点连接 + 记录切分（facet_chain.h）。
        // 验收：tests/data/facet_walk_blob_golden.txt（HALCON 平面 →
        // 与 edges_sub_pix('sobel') 的 20 条链逐点一致）。
        const auto profT1 = std::chrono::steady_clock::now();
        FacetChainPlanes planes;
        planes.amp = fAmp.data();
        planes.dirU = fDirU.data();
        planes.dirV = fDirV.data();
        planes.row = fRow.data();
        planes.col = fCol.data();
        planes.valid = fValid.data();
        planes.ir = fIr2.data();
        planes.ic = fIc2.data();
        if (std::getenv("HV_FACET_PLANES"))
        {
            static int planeDumpId = 0;
            ++planeDumpId;
            const char* names[6] = {"amp", "dirU", "dirV", "row", "col",
                                    "valid"};
            const std::vector<float>* pl[6] = {
                &fAmp, &fDirU, &fDirV, &fRow, &fCol, nullptr};
            for (int k = 0; k < 6; ++k)
            {
                char fn[80];
                std::snprintf(fn, sizeof(fn), "ourplane_%02d_%dx%d_%s.txt",
                              planeDumpId, rows, cols, names[k]);
                FILE* fd = std::fopen(fn, "w");
                if (!fd)
                    continue;
                for (int i = 0; i < rows * cols; ++i)
                {
                    if (k == 5)
                        std::fprintf(fd, "%.9g ",
                                     (double)fValid[(size_t)i]);
                    else
                        std::fprintf(fd, "%.9g ",
                                     (double)(*pl[k])[(size_t)i]);
                }
                std::fprintf(fd, "\n");
                std::fclose(fd);
            }
        }
        std::chrono::steady_clock::time_point profAfterChain{};
        const FacetChainResult res =
            buildFacetChains(cols, rows, (float)low, (float)highEff, planes);
        if (prof)
        {
            const auto profT2 = std::chrono::steady_clock::now();
            profAfterChain = profT2;
            const double msPlanes =
                std::chrono::duration<double, std::milli>(profT1 - profT0)
                    .count();
            const double msChains =
                std::chrono::duration<double, std::milli>(profT2 - profT1)
                    .count();
            std::fprintf(stderr,
                         "[edges.prof] facet=%.1fms chain=%.1fms valid=%zu "
                         "chains=%zu records=%zu\n",
                         msPlanes, msChains,
                         std::count(fValid.begin(), fValid.end(), (unsigned char)1),
                         res.raw.size(), res.records.size());
        }
        if (std::getenv("HV_FACET_RAW"))
        {
            std::fprintf(stderr, "[facet.raw] %zu chains, %zu records\n",
                         res.raw.size(), res.records.size());
            for (size_t ci = 0; ci < res.raw.size(); ++ci)
            {
                std::fprintf(stderr, "  raw%zu n=%zu:", ci,
                             res.raw[ci].size());
                for (const auto& p : res.raw[ci])
                    std::fprintf(stderr, " (%.4f,%.4f)", p.second, p.first);
                std::fprintf(stderr, "\n");
            }
            for (const auto& r : res.records)
                std::fprintf(stderr,
                             "  rec main=%d attach=%d idx=%d row=%.4f "
                             "col=%.4f\n",
                             r.mainChain, r.attachChain, r.index,
                             (double)r.row, (double)r.col);
        }

        if (std::getenv("HV_FACET_DUMP_SEEDS"))
        {
            const std::string dst = "build/facet_seeds_" + f + ".txt";
            std::remove(dst.c_str());
            std::rename("build/facet_seeds.txt", dst.c_str());
        }
        if (std::getenv("SBM_DUMP_RAW"))
        {
            FILE* fr = std::fopen(
                ("build/sbm_raw_" + f + ".txt").c_str(), "w");
            if (fr)
            {
                for (const auto& ch : res.raw)
                {
                    for (const auto& q : ch)
                        std::fprintf(fr, "%.6f %.6f\n", q.first, q.second);
                    std::fprintf(fr, "-1 -1\n");
                }
                std::fclose(fr);
            }
        }
        std::vector<XldCont> out;
        const std::vector<std::vector<std::pair<double, double>>>& chains =
            mergeAttach ? res.merged : res.sliced;
        out.reserve(chains.size());
        for (const std::vector<std::pair<double, double>>& ch : chains)
        {
            if (ch.size() < 2)
                continue;
            if (dbgChain)
            {
                std::fprintf(stderr, "[facet] chain n=%zu:", ch.size());
                for (const auto& p : ch)
                    std::fprintf(stderr, " (%.6f,%.6f)", p.first, p.second);
                std::fprintf(stderr, "\n");
            }
            XldCont e;
            e.reserve(ch.size());
            if (reversePoints)
            {
                for (auto it = ch.rbegin(); it != ch.rend(); ++it)
                    e.push_back((float)it->first, (float)it->second);
            }
            else
            {
                for (const auto& p : ch)
                    e.push_back((float)p.first, (float)p.second);
            }
            out.push_back(std::move(e));
        }
        if (prof)
        {
            const auto profT3 = std::chrono::steady_clock::now();
            std::fprintf(stderr,
                         "[edges.prof] xld=%.1fms chains=%zu xldOnly=%.1fms\n",
                         std::chrono::duration<double, std::milli>(profT3 -
                                                                   profT1)
                             .count(),
                         out.size(),
                         std::chrono::duration<double, std::milli>(
                             profT3 - profAfterChain)
                             .count());
        }
        return out;
    };

    if (f == "sobel" || f == "deriche2" || f == "lanser2")
    {
        const auto ampT0 = std::chrono::steady_clock::now();
        cv::Mat amp(rows, cols, CV_64F);
        if (f == "deriche2" || f == "lanser2")
        {
            // IPEdges(filter=deriche2/lanser2) 的 amp 即 AmpPhi 的幅值
            // （内部 byte 路径，IPFFVDEAmpPhi 标量 worker；见
            // smooth_image.cpp 的 deriche2Amplitude 与
            // tests/data/deriche2_byte_amp_golden.txt）。两滤波共用同一
            // 递推系数，lanser 标志只切换幅值合成表。
            amp = hv::deriche2Amplitude(src.plane0(), a, true,
                                        f == "lanser2");
        }
        else
        {
            // |gx*0.25| 与 (gx*0.25) 的取绝对值逐位相同（0.25 是 2 的幂），
            // 因此省掉两张全尺寸缩放中间图。
#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
            for (int r = 0; r < rows; ++r)
                for (int c = 0; c < cols; ++c)
                    amp.at<double>(r, c) =
                        std::fabs(gx.at<double>(r, c) * 0.25) +
                        std::fabs(gy.at<double>(r, c) * 0.25);
        }
        if (std::getenv("HV_EDGES_PROF"))
        {
            const auto ampT1 = std::chrono::steady_clock::now();
            std::fprintf(stderr,
                         "[edges.prof] pre(%s)=%.1fms amp=%.1fms\n", f.c_str(),
                         std::chrono::duration<double, std::milli>(ampT0 -
                                                                   preT0)
                             .count(),
                         std::chrono::duration<double, std::milli>(ampT1 -
                                                                   ampT0)
                             .count());
        }
        // 诊断：HV_FORCE_MERGE=1 / HV_FORCE_SLICE=1 强制切换记录切分模式。
        const bool forceMerge = std::getenv("HV_FORCE_MERGE") != nullptr;
        const bool forceSlice = std::getenv("HV_FORCE_SLICE") != nullptr;
        const bool useGrayFacet =
            std::getenv("HV_FACET_SRC") != nullptr &&
            f != "sobel" && f != "shen";
        if (useGrayFacet)
            src.plane0().convertTo(gFacetSrcBuf, CV_64F);
        return runFacet(amp, false, forceMerge && !forceSlice,
                         useGrayFacet ? &gFacetSrcBuf : nullptr);
    }
    if (f == "canny")
    {
        // canny：HALCON 的 edges_sub_pix 对 canny 也走 IPEdgesFacet
        // （filter 码 4；probe_chain_case5_canny：7660 命中、1 链/16 点）。
        // 幅值 = 2·hypot(derivate_gauss('x'),('y'); sigma=Alpha)。
        // 证据（2026-12-01，16×16 噪声图 ×4）：sigma=Alpha、×2 时 4/4 例
        // 链数/点数一致且点差 **≤5.7e-5**；×1 时幅值不足（无种子）、
        // ×4 或 sigma 偏大时弱边误种子。derivate_gauss 的单位阶跃峰值
        // 为 Δ/2，×2 后与 HALCON canny 的 amp（峰值=Δ）一致。
        // 注意：facet 管线本身在 3×3 平面 + Newton 步中完成亚像素定位，
        // 不再需要额外的 NMS；HALCON 的 edges_sub_pix('canny') 同样直接
        // 把该幅值送入 IPEdgesFacet（probe_chain_case5_canny 命中 7660）。
        DerivOptions opt;
        opt.sigmaCol = opt.sigmaRow = a;
        cv::Mat dx, dy;
        std::string err;
        if (!derivateGauss(src.plane0(), "x", opt, dx, err) ||
            !derivateGauss(src.plane0(), "y", opt, dy, err))
            throw std::runtime_error("edges_sub_pix: derivate_gauss failed: " +
                                     err);
        cv::Mat amp(rows, cols, CV_64F);
        for (int r = 0; r < rows; ++r)
            for (int c = 0; c < cols; ++c)
                amp.at<double>(r, c) =
                    2.0 * std::hypot((double)dx.at<float>(r, c),
                                     (double)dy.at<float>(r, c));
        return runFacet(amp, false);
    }
    if (isShen)
    {
        if (std::getenv("HV_EDGES_PROF"))
            std::fprintf(stderr, "[edges.prof] pre(%s)=%.1fms\n", f.c_str(),
                         std::chrono::duration<double, std::milli>(
                             std::chrono::steady_clock::now() - preT0)
                             .count());
        return runFacet(mag, false, !std::getenv("HV_FORCE_SLICE"));
    }

    cv::Mat mask = cv::Mat::zeros(rows, cols, CV_8U);
    // fast 路径的整数平面，亚像素阶段（HALCON sub_180EB85A0 尾部）直接
    // 读取同一组 int16 gx/gy 与 uint16 amp。
    cv::Mat gxi, gyi, ampI;
    if (isFast)
    {
        // HALCON fast 路径：IPEdgesSobelFastAmp（整数幅值）→
        // IPB3SobelXYNMS（8 扇区，|gx|/|gy|/|gx±gy|·724/1024 取最大，
        // left<=center>=right）→ IPThinning。Low/High 在链上重阈值。
        // IPB3I2SobelXYOffs（反编译 IPFIRFilter.c:37411 调用点）：byte 图
        // 先在整数域做 3×3 Sobel 再 ÷4，输出 int16 gx/gy，图像 1 像素边框
        // 恒为 0（探针 probe_fast_intern 的 gx/gy/amp dump 证实）。
        gxi.create(rows, cols, CV_32S);
        gyi.create(rows, cols, CV_32S);
        ampI.create(rows, cols, CV_32S);
        for (int r = 0; r < rows; ++r)
            for (int c = 0; c < cols; ++c)
            {
                int ggx = 0, ggy = 0;
                if (r > 0 && c > 0 && r < rows - 1 && c < cols - 1)
                {
                    ggx = (int)std::floor(gx.at<double>(r, c));
                    ggy = (int)std::floor(gy.at<double>(r, c));
                }
                gxi.at<int>(r, c) = ggx;
                gyi.at<int>(r, c) = ggy;
                ampI.at<int>(r, c) =
                    (int)std::floor(std::sqrt((double)(ggx * ggx + ggy * ggy)));
            }
        cv::Mat nms = cv::Mat::zeros(rows, cols, CV_8U);
        auto ampAt = [&](int r, int c) -> int {
            if (r < 0 || c < 0 || r >= rows || c >= cols)
                return 0;
            return ampI.at<int>(r, c);
        };
        // IPB3SobelXYNMS（IPSobel.c:40994，RVA 0x18f7860）逐像素：
        // 方向判据在 1024 尺度下比较 |gx|、|gy|（轴 0/2）与
        // |724(gx±gy)|（对角 1/3）；对角邻域是固定的主对角 (∓1,∓1)
        // 与副对角 (∓1,±1)，与梯度符号无关。保留条件 a >= 两个邻域。
        // 注意用户 Low 只决定进入 NMS 的区域（IPU2RLThresh），
        // 不参与逐像素判据。
        static const int kOff[4][4] = {{0, -1, 0, 1},
                                       {-1, -1, 1, 1},
                                       {-1, 0, 1, 0},
                                       {-1, 1, 1, -1}};
        const int loI = (int)std::floor(std::max(low, 0.0));
        for (int r = 0; r < rows; ++r)
            for (int c = 0; c < cols; ++c)
            {
                const int a = ampAt(r, c);
                if (a < loI || a < 1)
                    continue;
                const int gxv = gxi.at<int>(r, c), gyv = gyi.at<int>(r, c);
                int best = std::max(std::abs(gxv), std::abs(gyv)) << 10;
                int dir = (std::abs(gyv) > std::abs(gxv)) ? 2 : 0;
                const int d1 = std::abs(724 * (gxv + gyv));
                if (d1 > best)
                {
                    dir = 1;
                    best = d1;
                }
                if (std::abs(724 * (gxv - gyv)) > best)
                    dir = 3;
                if (ampAt(r + kOff[dir][0], c + kOff[dir][1]) <= a &&
                    a >= ampAt(r + kOff[dir][2], c + kOff[dir][3]))
                    nms.at<uchar>(r, c) = 1;
            }
        match::regionMorph::Region nreg;
        for (int r = 0; r < rows; ++r)
        {
            int c = 0;
            while (c < cols)
            {
                while (c < cols && !nms.at<uchar>(r, c))
                    ++c;
                if (c >= cols)
                    break;
                const int cb = c;
                while (c < cols && nms.at<uchar>(r, c))
                    ++c;
                nreg.runs.emplace_back(r, cb, c - 1);
            }
        }
        nreg.normalize();
        const match::regionMorph::Region th =
            match::regionMorph::Thinning(nreg);
        for (const auto& run : th.runs)
            for (int c = run.y; c <= run.z; ++c)
                if (run.x >= 0 && run.x < rows && c >= 0 && c < cols)
                    mask.at<uchar>(run.x, c) = 1;

        // HRLSeg + 重阈值（CIPEdgeSub.c:23016-23055）：把细化后的区域按
        // 8 邻域分成段，段内只要有一个像素 amp >= max(Low,High) 就整段
        // 保留（HRLAppend 追加的是整段，不是阈值子集）。Low == High 时
        // 不做该过滤（HALCON 直接 HRLCopy）。
        const int hiI = std::max(loI, (int)std::floor(std::max(high, 0.0)));
        if (hiI > loI)
        {
            cv::Mat seen = cv::Mat::zeros(rows, cols, CV_8U);
            std::vector<cv::Point> q, comp;
            for (int r = 0; r < rows; ++r)
                for (int c = 0; c < cols; ++c)
                {
                    if (!mask.at<uchar>(r, c) || seen.at<uchar>(r, c))
                        continue;
                    q.clear();
                    comp.clear();
                    q.emplace_back(c, r);
                    seen.at<uchar>(r, c) = 1;
                    bool strong = false;
                    for (size_t qi = 0; qi < q.size(); ++qi)
                    {
                        const int rr = q[qi].y, cc = q[qi].x;
                        comp.emplace_back(cc, rr);
                        if (ampI.at<int>(rr, cc) >= hiI)
                            strong = true;
                        for (int dr = -1; dr <= 1; ++dr)
                            for (int dc = -1; dc <= 1; ++dc)
                            {
                                const int nr = rr + dr, nc = cc + dc;
                                if (nr < 0 || nc < 0 || nr >= rows ||
                                    nc >= cols || seen.at<uchar>(nr, nc) ||
                                    !mask.at<uchar>(nr, nc))
                                    continue;
                                seen.at<uchar>(nr, nc) = 1;
                                q.emplace_back(nc, nr);
                            }
                    }
                    if (!strong)
                        for (const cv::Point& p : comp)
                            mask.at<uchar>(p.y, p.x) = 0;
                }
        }
    }
    else
    {
        // 沿梯度方向的非极大抑制。前向用严格 >，后向用 >=，使 2 像素平台
        // 只保留一个像素（HALCON 的阶跃响应）。
        cv::Mat keep = cv::Mat::zeros(rows, cols, CV_8U);
#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
        for (int r = 0; r < rows; ++r)
            for (int c = 0; c < cols; ++c)
            {
                const double x = gx.at<double>(r, c), y = gy.at<double>(r, c);
                const double n = std::sqrt(x * x + y * y);
                if (!(n > 0))
                    continue;
                const double ux = x / n, uy = y / n;
                const double m0 = mag.at<double>(r, c);
                if (m0 < low)
                    continue;
                const double mf = sampleBilinear(mag, r + uy, c + ux);
                const double mb = sampleBilinear(mag, r - uy, c - ux);
                if (m0 > mf && m0 >= mb)
                    keep.at<uchar>(r, c) = 1;
            }

        // 滞后：high 种子 + 8 邻域按 low 生长。
        std::vector<cv::Point> stack;
        for (int r = 0; r < rows; ++r)
            for (int c = 0; c < cols; ++c)
                if (keep.at<uchar>(r, c) && mag.at<double>(r, c) >= highEff)
                {
                    mask.at<uchar>(r, c) = 1;
                    stack.emplace_back(c, r);
                }
        for (size_t i = 0; i < stack.size(); ++i)
        {
            const int r = stack[i].y, c = stack[i].x;
            for (int dr = -1; dr <= 1; ++dr)
                for (int dc = -1; dc <= 1; ++dc)
                {
                    const int rr = r + dr, cc = c + dc;
                    if (rr < 0 || cc < 0 || rr >= rows || cc >= cols)
                        continue;
                    if (!mask.at<uchar>(rr, cc) && keep.at<uchar>(rr, cc) &&
                        mag.at<double>(rr, cc) >= low)
                    {
                        mask.at<uchar>(rr, cc) = 1;
                        stack.emplace_back(cc, rr);
                    }
                }
        }
    }

    if (isShen && std::getenv("HV_SHEN_DEBUG"))
    {
        std::fprintf(stderr, "[shen] mask rows:\n");
        for (int r = 0; r < rows; ++r)
        {
            std::fprintf(stderr, "  r%2d:", r);
            for (int c = 0; c < cols; ++c)
                std::fprintf(stderr, " %c", mask.at<uchar>(r, c) ? '#' : '.');
            std::fprintf(stderr, "\n");
        }
    }

    if (std::getenv("HV_MASK_DUMP"))
    {
        char fn[64];
        std::snprintf(fn, sizeof(fn), "edgemask_%s.txt", f.c_str());
        FILE* fd = std::fopen(fn, "w");
        if (fd)
        {
            for (int r = 0; r < rows; ++r)
            {
                for (int c = 0; c < cols; ++c)
                    std::fprintf(fd, "%d", mask.at<uchar>(r, c) ? 1 : 0);
                std::fprintf(fd, "\n");
            }
            std::fclose(fd);
        }
    }

    // deriche1/lanser1：HALCON 的 uint2 区域路径把 NMS 掩膜（BLOB 上是
    // 一个 20 像素的 4 连通环）直接按环序输出为链：
    //   · deriche1 保留全部 20 像素（gold 21 点）；
    //   · lanser1 跳过 4 个“内角”像素（其两个 4 邻域互为对角），
    //     得 16 像素（gold 17 点）。
    // 一般图像（如 STEP 的开放链）不满足“单一 4 连通闭合环”，走下方
    // 的通用骨架链路径。
    if (isDer1)
    {
        std::vector<std::pair<int, int>> px; // (row, col)
        for (int r = 0; r < rows; ++r)
            for (int c = 0; c < cols; ++c)
                if (mask.at<uchar>(r, c))
                    px.push_back({r, c});
        cv::Mat pid(rows, cols, CV_32S, cv::Scalar(-1));
        for (size_t i = 0; i < px.size(); ++i)
            pid.at<int>(px[i].first, px[i].second) = (int)i;
        bool ring = px.size() >= 8 &&
                    !(std::getenv("HV_DER1_NORING") &&
                      std::getenv("HV_DER1_NORING")[0] == '1');
        for (size_t i = 0; ring && i < px.size(); ++i)
        {
            const int r = px[i].first, c = px[i].second;
            int deg = 0;
            if (r > 0 && pid.at<int>(r - 1, c) >= 0)
                ++deg;
            if (r + 1 < rows && pid.at<int>(r + 1, c) >= 0)
                ++deg;
            if (c > 0 && pid.at<int>(r, c - 1) >= 0)
                ++deg;
            if (c + 1 < cols && pid.at<int>(r, c + 1) >= 0)
                ++deg;
            if (deg != 2)
                ring = false;
        }
        std::vector<int> order;
        if (ring)
        {
            // 从最小 (row,col) 出发沿 4 邻域走一圈。
            size_t start = 0;
            for (size_t i = 1; i < px.size(); ++i)
                if (px[i] < px[start])
                    start = i;
            int prev = -1, cur = (int)start;
            while (true)
            {
                order.push_back(cur);
                const int r = px[(size_t)cur].first,
                          c = px[(size_t)cur].second;
                int nxt = -1;
                const int dr[4] = {-1, 1, 0, 0}, dc[4] = {0, 0, -1, 1};
                for (int k = 0; k < 4; ++k)
                {
                    const int rr = r + dr[k], cc = c + dc[k];
                    if (rr < 0 || cc < 0 || rr >= rows || cc >= cols)
                        continue;
                    const int id = pid.at<int>(rr, cc);
                    if (id < 0 || id == prev || id == cur)
                        continue;
                    if (std::find(order.begin(), order.end(), id) !=
                            order.end() && id != (int)start)
                        continue;
                    nxt = id;
                    break;
                }
                if (nxt < 0 || nxt == (int)start)
                    break;
                prev = cur;
                cur = nxt;
            }
            if (order.size() != px.size())
                ring = false;
        }
        if (ring)
        {
            std::vector<std::pair<double, double>> pts; // (col, row)
            const bool lanser = (f == "lanser1");
            double cr = 0.0, cc0 = 0.0;
            for (const auto& p : px)
            {
                cr += p.first;
                cc0 += p.second;
            }
            cr /= (double)px.size();
            cc0 /= (double)px.size();
            for (size_t k = 0; k < order.size(); ++k)
            {
                const int r = px[(size_t)order[k]].first,
                          c = px[(size_t)order[k]].second;
                if (lanser)
                {
                    // 4 个“内角”像素（其两个 4 邻域互为对角，且比两个
                    // 邻域更靠近环的质心）在 lanser1 的链中被跳过。
                    int nr[2], nc[2], n = 0;
                    const int dr[4] = {-1, 1, 0, 0}, dc[4] = {0, 0, -1, 1};
                    for (int d = 0; d < 4; ++d)
                    {
                        const int rr = r + dr[d], cc = c + dc[d];
                        if (rr < 0 || cc < 0 || rr >= rows || cc >= cols)
                            continue;
                        if (pid.at<int>(rr, cc) >= 0 && n < 2)
                        {
                            nr[n] = rr;
                            nc[n] = cc;
                            ++n;
                        }
                    }
                    if (n == 2 && std::abs(nr[0] - nr[1]) == 1 &&
                        std::abs(nc[0] - nc[1]) == 1)
                    {
                        const double dp = std::hypot(r - cr, c - cc0);
                        const double d0 = std::hypot(nr[0] - cr, nc[0] - cc0);
                        const double d1 = std::hypot(nr[1] - cr, nc[1] - cc0);
                        if (dp < d0 && dp < d1)
                            continue;
                    }
                }
                double dcc = 0.0, drr = 0.0;
                if (!shenFacetShift(r, c, dcc, drr))
                {
                    dcc = 0.0;
                    drr = 0.0;
                }
                pts.emplace_back((double)c + dcc, (double)r + drr);
            }
            if (pts.size() >= 3)
            {
                pts.push_back(pts.front()); // 闭合
                if (reverseOrder)
                    std::reverse(pts.begin(), pts.end());
                XldCont e;
                e.reserve(pts.size());
                for (const auto& p : pts)
                    e.push_back((float)p.first, (float)p.second);
                std::vector<XldCont> out;
                out.push_back(std::move(e));
                return out;
            }
        }
        // 非闭合环（开放边，如 STEP/噪声图）：HALCON 对 deriche1/lanser1
        // 同样走 IPEdgesFacet（probe_chain_bp2_d1 在 BLOB 上命中 7660），
        // 因此改用 facet 链；幅值为 deriche1Amplitude（HV_DER1_U2=1
        // 用 uint2 量化幅值做对照）。
        if (std::getenv("HV_EDGES_PROF"))
            std::fprintf(stderr, "[edges.prof] pre(%s)=%.1fms\n", f.c_str(),
                         std::chrono::duration<double, std::milli>(
                             std::chrono::steady_clock::now() - preT0)
                             .count());
        // 复用上面的 gx/gy：deriche1Amplitude(src) 会再跑一次平滑/求导
        // （大图 9344×7000 上约 1.2s），结果逐位相同。
        return runFacet(std::getenv("HV_DER1_U2")
                            ? mag
                            : hv::deriche1AmplitudeFromGradients(
                                  gx, gy, f == "lanser1"),
                        true, /*mergeAttach=*/true);
    }

    // 链化：复用骨架链走法（1 像素宽边缘 → 8 邻域链）。
    const Region reg = Region::fromMask(mask);
    const std::vector<XldCont> chains = genContoursSkeletonXld(reg, 1, "filter");

    std::vector<XldCont> out;
    for (const XldCont& ch : chains)
    {
        if (ch.size() < 2)
            continue;
        std::vector<std::pair<double, double>> pts;   // (col, row)
        std::vector<std::pair<double, double>> grads; // (gx, gy)
        std::vector<std::pair<int, int>> pix;         // (col, row) 掩膜像素
        pts.reserve(ch.size());
        grads.reserve(ch.size());
        pix.reserve(ch.size());
        for (size_t i = 0; i < ch.size(); ++i)
        {
            const int c = std::min(std::max((int)(ch.x(i) + 0.5f), 0), cols - 1);
            const int r = std::min(std::max((int)(ch.y(i) + 0.5f), 0), rows - 1);
            const double x = gx.at<double>(r, c), y = gy.at<double>(r, c);
            if (isFast)
            {
                // HALCON fast 亚像素（sub_180EB85A0 尾部，RVA 0xeb9800
                // uint2 分支）：以整数像素 (r,c) 为中心，用 amp 的 3×3
                // 和计算一/二阶差分，沿 gx/gy 单位方向做一次 Newton 步：
                //   Drow=(BL+B+BR)-(AL+AC+AR)，Dcol=(AR+BR+R)-(AL+BL+M)
                //   cross=(AL-AR)-(BL-BR)
                //   Srow=(top+bottom)-2*(M+C+R)
                //   Scol=(left+right)-2*(AC+C+B)
                //   num=uy*Drow+ux*Dcol
                //   den=2*uy²*Srow+3*uy*ux*cross+2*ux²*Scol
                //   p=(r - t*uy, c - t*ux)，t=num/den，|t|<=1.5 否则保留。
                // 常量：1.0（归一化）、3.0（交叉项）、1.5（步长上限）。
                auto A = [&](int rr, int cc) -> double {
                    if (rr < 0 || cc < 0 || rr >= rows || cc >= cols)
                        return 0.0;
                    return (double)ampI.at<int>(rr, cc);
                };
                const int gxv = gxi.at<int>(r, c), gyv = gyi.at<int>(r, c);
                const double gn =
                    std::sqrt((double)(gxv * gxv + gyv * gyv));
                const double G = (gn > 0.0) ? 1.0 / gn : 1.0;
                const double ux = gxv * G, uy = gyv * G;
                const double AL = A(r - 1, c - 1), AC = A(r - 1, c),
                             AR = A(r - 1, c + 1);
                const double ML = A(r, c - 1), C = A(r, c),
                             MR = A(r, c + 1);
                const double BL = A(r + 1, c - 1), BC = A(r + 1, c),
                             BR = A(r + 1, c + 1);
                const double Drow = (BL + BC + BR) - (AL + AC + AR);
                const double Dcol = (AR + BR + MR) - (AL + BL + ML);
                const double crs = (AL - AR) - (BL - BR);
                const double Srow =
                    (AL + AC + AR + BL + BC + BR) - 2.0 * (ML + C + MR);
                const double Scol =
                    (AL + BL + ML) + (AR + BR + MR) - 2.0 * (AC + C + BC);
                const double num = uy * Drow + ux * Dcol;
                const double den = 2.0 * uy * uy * Srow +
                                   3.0 * uy * ux * crs +
                                   2.0 * ux * ux * Scol;
                double rr = (double)r, cc = (double)c;
                if (den != 0.0)
                {
                    const double t = num / den;
                    if (std::fabs(t) <= 1.5)
                    {
                        rr = (double)r - t * uy;
                        cc = (double)c - t * ux;
                    }
                }
                pts.emplace_back(cc, rr);
                grads.emplace_back(x, y);
                pix.emplace_back(c, r);
                continue;
            }
            if (isShen || isDer1)
            {
                double dcc = 0.0, drr = 0.0;
                if (shenFacetShift(r, c, dcc, drr))
                {
                    pts.emplace_back((double)c + dcc, (double)r + drr);
                    grads.emplace_back(x, y);
                    pix.emplace_back(c, r);
                    continue;
                }
            }
            const double n = std::sqrt(x * x + y * y);
            if (n > 0)
            {
                const double ux = x / n, uy = y / n;
                const double m0 = mag.at<double>(r, c);
                const double mf = sampleBilinear(mag, r + uy, c + ux);
                const double mb = sampleBilinear(mag, r - uy, c - ux);
                const double den = mb - 2 * m0 + mf;
                double t = 0.0;
                if (std::fabs(den) > 1e-12)
                    t = 0.5 * (mb - mf) / den;
                t = std::min(0.5, std::max(-0.5, t));
                pts.emplace_back(c + t * ux, r + t * uy);
            }
            else
                pts.emplace_back(ch.x(i), ch.y(i));
            grads.emplace_back(x, y);
            pix.emplace_back(c, r);
        }
        // shen：High 按**链**过滤（HRLSeg + HRLAppend 的段级语义：
        // 段内最大幅值 >= max(Low,High) 才保留整段）。随机图上的弱
        // 水平边（幅值 ~30 < High=40）因此被丢弃，只留强竖直边。
        if (isShen && highEff > low)
        {
            double mx = 0.0;
            for (const auto& p : pix)
                mx = std::max(mx, mag.at<double>(p.second, p.first));
            if (mx < highEff)
                continue;
        }

        // HALCON 的边缘链方向：facet 路径（shen 等）梯度（高灰度）在
        // 行进方向右侧；fast 路径的轮廓直接来自 HRLSeg/HXLDGenCont
        // 的区域遍历，方向 = 骨架链的固有方向，与梯度无关。
        // 证据（2026-11-29，check_fast_dir + edges_rand_golden）：18 条
        // sobel_fast 开链在“不反转”时 18/18 与 HALCON 同向；按梯度
        // 反转会使其中 5 条反向。
        double cross = 0.0;
        for (size_t i = 1; i < pts.size(); ++i)
        {
            const double dc = pts[i].first - pts[i - 1].first;
            const double dr = pts[i].second - pts[i - 1].second;
            cross += dc * grads[i].second - dr * grads[i].first; // d × g
        }
        const bool revFast = isFast ? false : (cross < 0.0);
        if (revFast)
        {
            std::reverse(pts.begin(), pts.end());
            std::reverse(pix.begin(), pix.end());
        }
        const bool closedChain =
            pix.size() > 2 && pix.front() == pix.back();

        // HALCON 的亚像素轮廓在 8 邻域对角步进处插入一个中间点，
        // 但只对**闭合**区域边界（12 像素的闭合环 → 21 点：12 顶点 +
        // 8 对角中点 + 重复首点）。开链（如随机图上的直线段）每个
        // 骨架像素只产生一个点（edges_rand golden 的 16 点/16 像素）。
        // deriche1/lanser1：HALCON 的 IPThinning 保留 4 连通 L 角，gold 的
        // 角点就是**角像素**的 facet 位置（如 BLOB 的 (4,3)→(4.1457,3.3136)），
        // 不是两个邻点的中点。这里在对角步进处取幅值较大的 L 角像素的
        // facet 位置（探针 gold: 20 像素的 4 连通环）。
        std::vector<std::pair<double, double>> dense;
        if (!isFast && closedChain)
        {
            dense.reserve(pts.size() * 2);
            for (size_t i = 0; i < pts.size(); ++i)
            {
                dense.push_back(pts[i]);
                if (i + 1 < pts.size() &&
                    std::abs(pix[i + 1].first - pix[i].first) == 1 &&
                    std::abs(pix[i + 1].second - pix[i].second) == 1)
                {
                    bool inserted = false;
                    // 回退路径（掩膜不是单一 4 连通环时）：deriche1 在
                    // 对角步进处插入 L 角像素的 facet 位置。闭合环的正常
                    // 路径已在上面按环序输出并提前返回。
                    if (f == "deriche1")
                    {
                        const int r1 = pix[i].second, c1 = pix[i].first;
                        const int r2 = pix[i + 1].second,
                                  c2 = pix[i + 1].first;
                        const int caR = (mag.at<double>(r1, c2) >=
                                         mag.at<double>(r2, c1))
                                            ? r1
                                            : r2;
                        const int caC = (caR == r1) ? c2 : c1;
                        double dcc = 0.0, drr = 0.0;
                        if (shenFacetShift(caR, caC, dcc, drr))
                        {
                            dense.push_back({(double)caC + dcc,
                                             (double)caR + drr});
                            inserted = true;
                        }
                    }
                    // 角点无效 / 非 deriche1 时退回中点（lanser1 的 HALCON
                    // 链路径（16 像素）与我们的骨架走线（13 像素）不同，
                    // 插入中点可保持轮廓连续；见 §G.7 的剩余项）。
                    if (!inserted)
                        dense.push_back(
                            {0.5 * (pts[i].first + pts[i + 1].first),
                             0.5 * (pts[i].second + pts[i + 1].second)});
                }
            }
        }
        else
            dense = pts;

        if (reverseOrder)
            std::reverse(dense.begin(), dense.end());

        XldCont e;
        e.reserve(dense.size());
        for (const auto& p : dense)
            e.push_back((float)p.first, (float)p.second);
        out.push_back(std::move(e));
    }

    if (isShen && out.size() > 1 && !std::getenv("HV_SHEN_KEEPSHORT"))
    {
        // facet 掩膜里孤立的 1–2 点碎片（例如 BLOB 四个角上各有一个
        // 2 点对角支链）HALCON 不单独输出（sub_180EC7660 的链化要求
        // 至少有 3 个脊点）。丢弃这些短链。
        // HV_SHEN_KEEPSHORT=1 用于诊断：密集边缘图（如 512² 真实图）
        // 上 HALCON 会输出大量 1–2 点链，本规则可能是点数偏少的原因之一。
        out.erase(std::remove_if(out.begin(), out.end(),
                                 [](const XldCont& c) { return c.size() < 3; }),
                  out.end());
    }

    if (std::getenv("HV_EDGES_DEBUG"))
    {
        std::fprintf(stderr, "[edges] filter=%s contours=%zu\n", f.c_str(),
                     out.size());
        for (size_t k = 0; k < out.size(); ++k)
        {
            std::fprintf(stderr, "  c%zu n=%zu:", k, out[k].size());
            for (size_t i = 0; i < out[k].size(); ++i)
                std::fprintf(stderr, " (%.3f,%.3f)", out[k].y(i),
                             out[k].x(i));
            std::fprintf(stderr, "\n");
        }
    }
    return out;
}

cv::Mat shenAmplitudeMap(const Image& src, double alpha, bool mshen)
{
    if (src.empty())
        return cv::Mat();
    const double a = std::max(alpha, 0.01);
    cv::Mat gray;
    src.plane0().convertTo(gray, CV_64F);
    cv::Mat smx, smy, gx, gy;
    shsSmoothAxis(gray, smx, a, 1); // S_x
    shsSmoothAxis(gray, smy, a, 0); // S_y
    shsDerivAxis(smy, gx, a, 1);    // D_x S_y
    shsDerivAxis(smx, gy, a, 0);    // D_y S_x
    cv::Mat mag(gx.size(), CV_64F);
    // 逐像素幅值原来是串行的：262144 次 shsAmplitude（表查值 + 插值）在大图上
    // 是可见的固定开销。它是纯逐像素运算、与顺序无关，因此直接并行 +
    // 把行指针/末行标志提出内层循环（结果逐位不变）。
    const int rows = gx.rows, cols = gx.cols;
    const int lastRow = rows - 1;
#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
    for (int r = 0; r < rows; ++r)
    {
        const double* px = gx.ptr<double>(r);
        const double* py = gy.ptr<double>(r);
        double* pm = mag.ptr<double>(r);
        const bool last = (r == lastRow);
        for (int c = 0; c < cols; ++c)
            pm[c] = (double)(float)shsAmplitude(px[c], py[c], mshen, last);
    }
    return mag;
}

} // namespace hv
