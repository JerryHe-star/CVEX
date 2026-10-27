// photometric_stereo 的 C++ 复刻实现。
// 算法（光照矩阵/SVD 伪逆/cos75 阈值/五种高度积分）全部按 HALCON 20.11 反编译实现；
// OpenCV 仅用于图像 I/O、DCT/DFT 和基础矩阵运算。
#include "ps_core.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <map>
#include <tuple>
#include <string>
#include <unordered_map>
#include <vector>

#ifdef _OPENMP
#include <omp.h>
#endif
#if defined(_MSC_VER)
#include <intrin.h>
#endif
#ifdef PS_USE_FFTW
#include <fftw3.h>
#include <thread>
#endif

namespace
{

constexpr float kCos75 = 0.25881904f;   // cos(75°)
constexpr float kEpsNorm = 1e-7f;
constexpr double kSvdCutoff = 1e-7;

inline double nowMs()
{
    return std::chrono::duration<double, std::milli>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

#ifdef PS_USE_FFTW
bool g_fftwThreadsInit = false;
int g_fftwThreads = 1;

void ensureFftwThreads()
{
    if (!g_fftwThreadsInit)
    {
        fftwf_init_threads();
        g_fftwThreadsInit = true;
    }
    fftwf_plan_with_nthreads(g_fftwThreads);
}

struct R2RPlan
{
    fftwf_plan plan = nullptr;
    float* in = nullptr;
    float* out = nullptr;
};

// r2r DCT 计划缓存：HALCON 的 optimize_* 也是类似思路（按尺寸做一次计划并复用）
R2RPlan& getR2RPlan(int h, int w, fftwf_r2r_kind kind, unsigned flags)
{
    static std::map<std::tuple<int, int, int, unsigned>, R2RPlan> cache;
    const auto key = std::make_tuple(h, w, (int)kind, flags);
    auto it = cache.find(key);
    if (it != cache.end())
        return it->second;
    ensureFftwThreads();
    R2RPlan rp;
    rp.in = (float*)fftwf_malloc((size_t)h * w * sizeof(float));
    rp.out = (float*)fftwf_malloc((size_t)h * w * sizeof(float));
    const bool dbg = std::getenv("PS_TIMING") != nullptr;
    const double t0 = dbg ? nowMs() : 0.0;
    rp.plan = fftwf_plan_r2r_2d(h, w, rp.in, rp.out, kind, kind, flags);
    if (dbg)
        std::fprintf(stderr, "[ps] r2r plan %dx%d kind=%d flags=%u: %.1fms\n", h, w,
                     (int)kind, flags, nowMs() - t0);
    it = cache.emplace(key, rp).first;
    return it->second;
}

std::string g_fftwPlanMode = "estimate";

unsigned r2rPlanFlags()
{
    if (g_fftwPlanMode == "measure")
        return FFTW_MEASURE;
    if (g_fftwPlanMode == "patient")
        return FFTW_PATIENT;
    return FFTW_ESTIMATE;
}
#endif

cv::Mat buildLightMatrix(const std::vector<double>& slants, const std::vector<double>& tilts)
{
    const int n = (int)slants.size();
    cv::Mat L(n, 3, CV_64F);
    const double deg2rad = CV_PI / 180.0;
    for (int i = 0; i < n; ++i)
    {
        const double s = slants[i] * deg2rad;
        const double t = tilts[i] * deg2rad;
        L.at<double>(i, 0) = std::sin(s) * std::cos(t);
        L.at<double>(i, 1) = std::sin(s) * std::sin(t);
        L.at<double>(i, 2) = std::cos(s);
    }
    return L;
}

// 用 L 的指定行子集算伪逆 M = V * diag(scale/w) * U^T，返回 CV_32F (3 x k)
bool pinvRows(const cv::Mat& L, const std::vector<int>& rows, double scale,
              cv::Mat& M32, std::string& err)
{
    const int k = (int)rows.size();
    cv::Mat A(k, 3, CV_64F);
    for (int r = 0; r < k; ++r)
        for (int c = 0; c < 3; ++c)
            A.at<double>(r, c) = L.at<double>(rows[r], c);

    cv::Mat w, u, vt;
    cv::SVD::compute(A, w, u, vt);
    if (w.at<double>(2) < kSvdCutoff * w.at<double>(0))
    {
        err = "ill-conditioned light directions (SVD cutoff)";
        return false;
    }
    cv::Mat V = vt.t();                 // 3x3
    cv::Mat Vs = V.clone();
    for (int c = 0; c < 3; ++c)
        Vs.col(c) *= scale / w.at<double>(c);
    cv::Mat M = Vs * u.t();             // 3xk
    M.convertTo(M32, CV_32F);
    return true;
}

std::vector<int> bitsOf(uint64_t key, int n)
{
    std::vector<int> bits;
    bits.reserve(n);
    for (int i = 0; i < n; ++i)
        if ((key >> i) & 1ULL)
            bits.push_back(i);
    return bits;
}

// 生成 domain mask；像素中心按 HALCON 约定 (r+0.5, c+0.5)
bool makeMasks(int n, int h, int w, const std::string& spec,
               std::vector<cv::Mat>& masks, std::string& err)
{
    if (spec.empty())
        return true;
    char mode[16] = {0};
    double row = 0, col = 0, radius = 0;
    if (std::sscanf(spec.c_str(), "%15[^,],%lf,%lf,%lf", mode, &row, &col, &radius) != 4)
    {
        err = "bad --domain (want same|distinct,row,col,radius)";
        return false;
    }
    const bool distinct = (std::string(mode) == "distinct");
    masks.resize(n);
    for (int i = 0; i < n; ++i)
    {
        const double rr = row + (distinct ? i * 12.0 : 0.0);
        const double cc = col + (distinct ? i * 7.0 : 0.0);
        const double rad = radius - (distinct ? i * 6.0 : 0.0);
        if (rad <= 0)
        {
            err = "empty domain radius";
            return false;
        }
        cv::Mat m(h, w, CV_8U);
        const double r2 = rad * rad;
        for (int y = 0; y < h; ++y)
        {
            uchar* p = m.ptr<uchar>(y);
            const double dy = y + 0.5 - rr;
            for (int x = 0; x < w; ++x)
            {
                const double dx = x + 0.5 - cc;
                p[x] = (dy * dy + dx * dx <= r2) ? 1 : 0;
            }
        }
        masks[i] = m;
    }
    return true;
}

struct GradientBuffers
{
    cv::Mat albedo;   // 可为空
    cv::Mat rowU, colU; // 未归一化 (Row=+x1/x2, Col=-x0/x2)
    cv::Mat rowN, colN; // 归一化
};

inline void convertPixel(float x0, float x1, float x2, bool needU, bool needN,
                         bool wantAlbedo, float& albOut, float& rowU, float& colU,
                         float& rowN, float& colN)
{
    const float norm = std::sqrt(x0 * x0 + x1 * x1 + x2 * x2);
    albOut = (norm < kEpsNorm) ? 0.0f : norm;
    bool ok = false;
    if (norm >= kEpsNorm)
        ok = (std::fabs(x2 / norm) > kCos75);

    float ru = 0.0f, cu = 0.0f, rn = 0.0f, cn = 0.0f;
    if (ok)
    {
        if (needU)
        {
            ru = x1 / x2;
            cu = -x0 / x2;
        }
        if (needN)
        {
            rn = x1 / norm;
            cn = -x0 / norm;
        }
    }
    rowU = ru; colU = cu; rowN = rn; colN = cn;
}

// 全图快速路径：按行累加，OpenMP 并行
void gradientFull(const std::vector<cv::Mat>& imgs, const cv::Mat& M, int n,
                  bool needU, bool needN, bool wantAlbedo, GradientBuffers& gb)
{
    const int h = imgs[0].rows, w = imgs[0].cols;
    const bool needAlb = wantAlbedo || needN; // normalized 需要 norm，但 albedo 输出按需求
    (void)needAlb;
    gb.albedo = wantAlbedo ? cv::Mat(h, w, CV_32F) : cv::Mat();
    if (needU)
    {
        gb.rowU = cv::Mat(h, w, CV_32F);
        gb.colU = cv::Mat(h, w, CV_32F);
    }
    if (needN)
    {
        gb.rowN = cv::Mat(h, w, CV_32F);
        gb.colN = cv::Mat(h, w, CV_32F);
    }

#pragma omp parallel
    {
        std::vector<float> x0(w), x1(w), x2(w);
#pragma omp for
        for (int r = 0; r < h; ++r)
        {
            std::fill(x0.begin(), x0.end(), 0.0f);
            std::fill(x1.begin(), x1.end(), 0.0f);
            std::fill(x2.begin(), x2.end(), 0.0f);
            for (int i = 0; i < n; ++i)
            {
                const float* p = imgs[i].ptr<float>(r);
                const float m0 = M.at<float>(0, i);
                const float m1 = M.at<float>(1, i);
                const float m2 = M.at<float>(2, i);
                for (int c = 0; c < w; ++c)
                {
                    const float v = p[c];
                    x0[c] += m0 * v;
                    x1[c] += m1 * v;
                    x2[c] += m2 * v;
                }
            }
            float* pa = wantAlbedo ? gb.albedo.ptr<float>(r) : nullptr;
            float* pru = needU ? gb.rowU.ptr<float>(r) : nullptr;
            float* pcu = needU ? gb.colU.ptr<float>(r) : nullptr;
            float* prn = needN ? gb.rowN.ptr<float>(r) : nullptr;
            float* pcn = needN ? gb.colN.ptr<float>(r) : nullptr;
            for (int c = 0; c < w; ++c)
            {
                float a, ru, cu, rn, cn;
                convertPixel(x0[c], x1[c], x2[c], needU, needN, wantAlbedo,
                             a, ru, cu, rn, cn);
                if (pa) pa[c] = a;
                if (pru) pru[c] = ru;
                if (pcu) pcu[c] = cu;
                if (prn) prn[c] = rn;
                if (pcn) pcn[c] = cn;
            }
        }
    }
}

// domain 路径：按像素有效图像子集做 LS（与 HALCON 逐像素 SVD 数学等价）
bool gradientDomain(const std::vector<cv::Mat>& imgs, const cv::Mat& L,
                    const std::vector<cv::Mat>& masks, double scale, int n,
                    bool needU, bool needN, bool wantAlbedo, GradientBuffers& gb,
                    std::string& err)
{
    if (n > 20)
    {
        err = "domain mode supports at most 20 images";
        return false;
    }
    const int h = imgs[0].rows, w = imgs[0].cols;
    const size_t npix = (size_t)h * w;

    std::vector<uint64_t> keys(npix);
#pragma omp parallel for
    for (int r = 0; r < h; ++r)
    {
        for (int c = 0; c < w; ++c)
        {
            uint64_t key = 0;
            for (int i = 0; i < n; ++i)
                if (masks[i].ptr<uchar>(r)[c])
                    key |= (1ULL << i);
            keys[(size_t)r * w + c] = key;
        }
    }
    std::vector<uint64_t> uniq = keys;
    std::sort(uniq.begin(), uniq.end());
    uniq.erase(std::unique(uniq.begin(), uniq.end()), uniq.end());

    struct KeyInfo
    {
        cv::Mat M;
        std::vector<int> bits;
    };
    std::unordered_map<uint64_t, KeyInfo> info;
    info.reserve(uniq.size() * 2);
    for (uint64_t key : uniq)
    {
        KeyInfo ki;
        ki.bits = bitsOf(key, n);
        if (ki.bits.size() >= 3)
        {
            std::string subErr;
            if (!pinvRows(L, ki.bits, scale, ki.M, subErr))
            {
                // 病态子集：HALCON 是跳过该像素，而不是整体报错
                ki.M.release();
            }
        }
        info.emplace(key, std::move(ki));
    }

    gb.albedo = wantAlbedo ? cv::Mat(h, w, CV_32F) : cv::Mat();
    if (needU)
    {
        gb.rowU = cv::Mat(h, w, CV_32F);
        gb.colU = cv::Mat(h, w, CV_32F);
    }
    if (needN)
    {
        gb.rowN = cv::Mat(h, w, CV_32F);
        gb.colN = cv::Mat(h, w, CV_32F);
    }

#pragma omp parallel for
    for (int r = 0; r < h; ++r)
    {
        float* pa = wantAlbedo ? gb.albedo.ptr<float>(r) : nullptr;
        float* pru = needU ? gb.rowU.ptr<float>(r) : nullptr;
        float* pcu = needU ? gb.colU.ptr<float>(r) : nullptr;
        float* prn = needN ? gb.rowN.ptr<float>(r) : nullptr;
        float* pcn = needN ? gb.colN.ptr<float>(r) : nullptr;
        for (int c = 0; c < w; ++c)
        {
            const auto it = info.find(keys[(size_t)r * w + c]);
            float x0 = 0, x1 = 0, x2 = 0;
            if (it != info.end() && !it->second.M.empty())
            {
                const KeyInfo& ki = it->second;
                const int k = (int)ki.bits.size();
                for (int j = 0; j < k; ++j)
                {
                    const int i = ki.bits[j];
                    const float v = imgs[i].ptr<float>(r)[c];
                    x0 += ki.M.at<float>(0, j) * v;
                    x1 += ki.M.at<float>(1, j) * v;
                    x2 += ki.M.at<float>(2, j) * v;
                }
            }
            float a, ru, cu, rn, cn;
            convertPixel(x0, x1, x2, needU, needN, wantAlbedo, a, ru, cu, rn, cn);
            if (pa) pa[c] = a;
            if (pru) pru[c] = ru;
            if (pcu) pcu[c] = cu;
            if (prn) prn[c] = rn;
            if (pcn) pcn[c] = cn;
        }
    }
    return true;
}

// ---------------- height reconstruction ----------------

cv::Mat poissonHeight(const cv::Mat& gradCol, const cv::Mat& gradRow)
{
    const bool dbg = std::getenv("PS_TIMING") != nullptr;
    const double td0 = dbg ? nowMs() : 0.0;
    const int h = gradCol.rows, w = gradCol.cols;
    cv::Mat ga = gradCol.clone();
    cv::Mat gb = gradRow.clone();
    ga.col(w - 1).setTo(0.0f);
    gb.row(h - 1).setTo(0.0f);

    cv::Mat div(h, w, CV_32F);
#pragma omp parallel for
    for (int r = 0; r < h; ++r)
    {
        const float* pa = ga.ptr<float>(r);
        const float* pb = gb.ptr<float>(r);
        const float* pbPrev = (r > 0) ? gb.ptr<float>(r - 1) : nullptr;
        float* pd = div.ptr<float>(r);
        for (int c = 0; c < w; ++c)
        {
            float v = pa[c] - ((c > 0) ? pa[c - 1] : 0.0f);
            v += pb[c] - ((r > 0) ? pbPrev[c] : 0.0f);
            pd[c] = v;
        }
    }

    const double td1 = dbg ? nowMs() : 0.0;
    cv::Mat C;
    cv::dct(div, C);
    const double td2 = dbg ? nowMs() : 0.0;
    std::vector<float> er(h), ec(w);
    for (int k = 0; k < h; ++k)
        er[k] = (float)(2.0 * std::cos(CV_PI * k / h) - 2.0);
    for (int k = 0; k < w; ++k)
        ec[k] = (float)(2.0 * std::cos(CV_PI * k / w) - 2.0);

#pragma omp parallel for
    for (int r = 0; r < h; ++r)
    {
        float* p = C.ptr<float>(r);
        for (int c = 0; c < w; ++c)
        {
            if (r == 0 && c == 0)
            {
                p[c] = 0.0f;
                continue;
            }
            p[c] /= (er[r] + ec[c]);
        }
    }
    const double td3 = dbg ? nowMs() : 0.0;
    cv::Mat z;
    cv::idct(C, z);
    if (dbg)
        std::fprintf(stderr,
                     "[ps] poisson: prep+div=%.2fms dct=%.2fms recip=%.2fms idct=%.2fms\n",
                     td1 - td0, td2 - td1, td3 - td2, nowMs() - td3);
    return z;
}

void fftReal(const cv::Mat& real, cv::Mat& spec)
{
    cv::Mat planes[2] = {real, cv::Mat::zeros(real.size(), CV_32F)};
    cv::Mat c;
    cv::merge(planes, 2, c);
    cv::dft(c, spec);
}

// HALCON 的整数频率 Frankot–Chellappa。
// packedReal=true 时用“两个实信号打包进一个复 FFT”的 rft 路径。
cv::Mat fftIntegrate(const cv::Mat& gradCol, const cv::Mat& gradRow,
                     bool packedReal, double scale)
{
    const int h = gradCol.rows, w = gradCol.cols;
    cv::Mat A, B, P;
    if (!packedReal)
    {
        fftReal(gradCol, A);
        fftReal(gradRow, B);
    }
    else
    {
        cv::Mat planes[2] = {gradCol, gradRow};
        cv::Mat c;
        cv::merge(planes, 2, c);
        cv::dft(c, P);
    }

    cv::Mat Z(h, w, CV_32FC2);
#pragma omp parallel for
    for (int r = 0; r < h; ++r)
    {
        cv::Vec2f* pz = Z.ptr<cv::Vec2f>(r);
        const int u = (r <= (h - 1) / 2) ? r : r - h;
        for (int c = 0; c < w; ++c)
        {
            const int v = (c <= (w - 1) / 2) ? c : c - w;
            const float den = (float)(u * u + v * v);
            if (den == 0.0f)
            {
                pz[c] = cv::Vec2f(0.0f, 0.0f);
                continue;
            }
            float ar, ai, br, bi;
            if (!packedReal)
            {
                const cv::Vec2f a = A.ptr<cv::Vec2f>(r)[c];
                const cv::Vec2f b = B.ptr<cv::Vec2f>(r)[c];
                ar = a[0]; ai = a[1];
                br = b[0]; bi = b[1];
            }
            else
            {
                const int r2 = (h - r) % h;
                const int c2 = (w - c) % w;
                const cv::Vec2f hk = P.ptr<cv::Vec2f>(r)[c];
                const cv::Vec2f hk2 = P.ptr<cv::Vec2f>(r2)[c2];
                // Ga = (Hk + conj(Hk2))/2, Gb = (Hk - conj(Hk2))/(2i)
                ar = 0.5f * (hk[0] + hk2[0]);
                ai = 0.5f * (hk[1] - hk2[1]);
                br = 0.5f * (hk[1] + hk2[1]);
                bi = -0.5f * (hk[0] - hk2[0]);
            }
            // Z = -(i v Ga + i u Gb) / den
            pz[c] = cv::Vec2f((v * ai + u * bi) / den,
                              -(v * ar + u * br) / den);
        }
    }
    Z.at<cv::Vec2f>(0, 0) = cv::Vec2f(0.0f, 0.0f);

    cv::Mat zc;
    cv::dft(Z, zc, cv::DFT_INVERSE | cv::DFT_SCALE);
    cv::Mat z;
    cv::extractChannel(zc, z, 0);
    z *= (float)scale;
    return z;
}

#ifdef PS_USE_FFTW
// FFTW 版 Poisson：与 HALCON 完全相同的 r2r DCT-II/III（REDFT10/REDFT01）+ 1/(4WH)
cv::Mat poissonHeightFFTW(const cv::Mat& gradCol, const cv::Mat& gradRow)
{
    const bool dbg = std::getenv("PS_TIMING") != nullptr;
    const double td0 = dbg ? nowMs() : 0.0;
    const int h = gradCol.rows, w = gradCol.cols;
    const size_t n = (size_t)h * w;
    float* div = (float*)fftwf_malloc(n * sizeof(float));
    float* spec = (float*)fftwf_malloc(n * sizeof(float));
    float* z = (float*)fftwf_malloc(n * sizeof(float));
    if (!div || !spec || !z)
    {
        if (div) fftwf_free(div);
        if (spec) fftwf_free(spec);
        if (z) fftwf_free(z);
        return cv::Mat();
    }

    // 散度：末列 gradCol=0、末行 gradRow=0（与 HALCON 一致）
    for (int r = 0; r < h; ++r)
    {
        const float* ca = gradCol.ptr<float>(r);
        const float* rr = gradRow.ptr<float>(r);
        const float* rrPrev = (r > 0) ? gradRow.ptr<float>(r - 1) : nullptr;
        float* pd = div + (size_t)r * w;
        for (int c = 0; c < w; ++c)
        {
            const float a = (c == w - 1) ? 0.0f : ca[c];
            const float aPrev = (c > 0) ? ca[c - 1] : 0.0f;
            const float b = (r == h - 1) ? 0.0f : rr[c];
            const float bPrev = (r > 0) ? rrPrev[c] : 0.0f;
            pd[c] = (a - aPrev) + (b - bPrev);
        }
    }
    const double tdDiv = dbg ? nowMs() : 0.0;

    const unsigned flags = r2rPlanFlags();
    const double tp0 = dbg ? nowMs() : 0.0;
    R2RPlan& pf = getR2RPlan(h, w, FFTW_REDFT10, flags);
    const double tp1 = dbg ? nowMs() : 0.0;
    fftwf_execute_r2r(pf.plan, div, spec);
    const double td1 = dbg ? nowMs() : 0.0;
    if (dbg)
        std::fprintf(stderr, "[ps]   dct-plan=%.2fms dct-exec=%.2fms\n", tp1 - tp0, td1 - tp1);

    std::vector<float> er(h), ec(w);
    for (int k = 0; k < h; ++k)
        er[k] = (float)(2.0 * std::cos(CV_PI * k / h) - 2.0);
    for (int k = 0; k < w; ++k)
        ec[k] = (float)(2.0 * std::cos(CV_PI * k / w) - 2.0);
    spec[0] = 0.0f;
    for (int r = 0; r < h; ++r)
    {
        float* p = spec + (size_t)r * w;
        for (int c = 0; c < w; ++c)
            if (r || c)
                p[c] /= (er[r] + ec[c]);
    }
    const double td2 = dbg ? nowMs() : 0.0;

    const double tq0 = dbg ? nowMs() : 0.0;
    R2RPlan& pi = getR2RPlan(h, w, FFTW_REDFT01, flags);
    const double tq1 = dbg ? nowMs() : 0.0;
    fftwf_execute_r2r(pi.plan, spec, z);
    if (dbg)
        std::fprintf(stderr, "[ps]   idct-plan=%.2fms idct-exec=%.2fms\n", tq1 - tq0, nowMs() - tq1);

    const float norm = 1.0f / (4.0f * (float)h * (float)w);
    cv::Mat out(h, w, CV_32F);
    for (int r = 0; r < h; ++r)
    {
        const float* pz = z + (size_t)r * w;
        float* po = out.ptr<float>(r);
        for (int c = 0; c < w; ++c)
            po[c] = pz[c] * norm;
    }
    if (dbg)
        std::fprintf(stderr, "[ps] poisson(fftw): div=%.2fms dct=%.2fms recip=%.2fms idct=%.2fms\n",
                     tdDiv - td0, td1 - tdDiv, td2 - td1, nowMs() - td2);
    fftwf_free(div);
    fftwf_free(spec);
    fftwf_free(z);
    return out;
}

static void fftwForwardComplex(const cv::Mat& re, const cv::Mat& im,
                               std::vector<float>& out)
{
    const int h = re.rows, w = re.cols;
    const size_t n = (size_t)h * w;
    std::vector<float> in(2 * n);
    for (int r = 0; r < h; ++r)
    {
        const float* pr = re.ptr<float>(r);
        const float* pi = im.empty() ? nullptr : im.ptr<float>(r);
        for (int c = 0; c < w; ++c)
        {
            const size_t k = ((size_t)r * w + c) * 2;
            in[k] = pr[c];
            in[k + 1] = pi ? pi[c] : 0.0f;
        }
    }
    out.assign(2 * n, 0.0f);
    ensureFftwThreads();
    fftwf_plan p = fftwf_plan_dft_2d(
        h, w, reinterpret_cast<fftwf_complex*>(in.data()),
        reinterpret_cast<fftwf_complex*>(out.data()), FFTW_FORWARD,
        FFTW_ESTIMATE | FFTW_UNALIGNED);
    fftwf_execute(p);
    fftwf_destroy_plan(p);
}

cv::Mat fftIntegrateFFTW(const cv::Mat& gradCol, const cv::Mat& gradRow,
                         bool packedReal, double scale)
{
    const int h = gradCol.rows, w = gradCol.cols;
    const size_t n = (size_t)h * w;
    std::vector<float> A, B, P;
    if (!packedReal)
    {
        fftwForwardComplex(gradCol, cv::Mat(), A);
        fftwForwardComplex(gradRow, cv::Mat(), B);
    }
    else
    {
        fftwForwardComplex(gradCol, gradRow, P);
    }

    std::vector<float> Z(2 * n);
    for (int r = 0; r < h; ++r)
    {
        const int u = (r <= (h - 1) / 2) ? r : r - h;
        for (int c = 0; c < w; ++c)
        {
            const int v = (c <= (w - 1) / 2) ? c : c - w;
            const float den = (float)(u * u + v * v);
            const size_t idx = ((size_t)r * w + c) * 2;
            if (den == 0.0f)
            {
                Z[idx] = Z[idx + 1] = 0.0f;
                continue;
            }
            float ar, ai, br, bi;
            if (!packedReal)
            {
                ar = A[idx]; ai = A[idx + 1];
                br = B[idx]; bi = B[idx + 1];
            }
            else
            {
                const int r2 = (h - r) % h;
                const int c2 = (w - c) % w;
                const size_t idx2 = ((size_t)r2 * w + c2) * 2;
                const float hk_r = P[idx], hk_i = P[idx + 1];
                const float h2_r = P[idx2], h2_i = P[idx2 + 1];
                ar = 0.5f * (hk_r + h2_r);
                ai = 0.5f * (hk_i - h2_i);
                br = 0.5f * (hk_i + h2_i);
                bi = -0.5f * (hk_r - h2_r);
            }
            Z[idx] = (v * ai + u * bi) / den;
            Z[idx + 1] = -(v * ar + u * br) / den;
        }
    }
    Z[0] = Z[1] = 0.0f;

    std::vector<float> out(2 * n);
    ensureFftwThreads();
    fftwf_plan p = fftwf_plan_dft_2d(
        h, w, reinterpret_cast<fftwf_complex*>(Z.data()),
        reinterpret_cast<fftwf_complex*>(out.data()), FFTW_BACKWARD,
        FFTW_ESTIMATE | FFTW_UNALIGNED);
    fftwf_execute(p);
    fftwf_destroy_plan(p);

    const float norm = (float)(scale / (double)n);
    cv::Mat z(h, w, CV_32F);
    for (int r = 0; r < h; ++r)
    {
        const float* pz = out.data() + (size_t)r * w * 2;
        float* po = z.ptr<float>(r);
        for (int c = 0; c < w; ++c)
            po[c] = pz[2 * c] * norm;
    }
    return z;
}
#endif // PS_USE_FFTW

cv::Mat mirrorExtend(const cv::Mat& a)
{
    cv::Mat lr, top, bottom;
    cv::flip(a, lr, 1);
    cv::hconcat(a, lr, top);
    cv::flip(top, bottom, 0);
    cv::Mat out;
    cv::vconcat(top, bottom, out);
    return out;
}

cv::Mat buildHeight(const cv::Mat& gradCol, const cv::Mat& gradRow,
                    const std::string& method)
{
    const int h = gradCol.rows, w = gradCol.cols;
    const double scale = (w + h) / (4.0 * CV_PI);
#ifdef PS_USE_FFTW
    if (method == "poisson")
        return poissonHeightFFTW(gradCol, gradRow);
    if (method == "fft_cyclic")
        return fftIntegrateFFTW(gradCol, gradRow, false, scale);
    if (method == "rft_cyclic")
        return fftIntegrateFFTW(gradCol, gradRow, true, scale);
    if (method == "fft_mirrored" || method == "rft_mirrored")
    {
        cv::Mat ec = mirrorExtend(gradCol);
        cv::Mat er = mirrorExtend(gradRow);
        cv::Mat z = fftIntegrateFFTW(ec, er, method == "rft_mirrored", scale);
        return z(cv::Rect(0, 0, w, h)).clone();
    }
#else
    if (method == "poisson")
        return poissonHeight(gradCol, gradRow);
    if (method == "fft_cyclic")
        return fftIntegrate(gradCol, gradRow, false, scale);
    if (method == "rft_cyclic")
        return fftIntegrate(gradCol, gradRow, true, scale);
    if (method == "fft_mirrored" || method == "rft_mirrored")
    {
        cv::Mat ec = mirrorExtend(gradCol);
        cv::Mat er = mirrorExtend(gradRow);
        cv::Mat z = fftIntegrate(ec, er, method == "rft_mirrored", scale);
        return z(cv::Rect(0, 0, w, h)).clone();
    }
#endif
    return cv::Mat();
}

} // namespace

bool runPhotometricStereo(const std::vector<cv::Mat>& imagesRaw, const PsOptions& opt,
                          PsOutputs& out, std::string& err)
{
    out = PsOutputs();
    const int n = (int)imagesRaw.size();
    if (n < 3)
    {
        err = "need at least 3 images";
        return false;
    }
    if ((int)opt.slants.size() != n || (int)opt.tilts.size() != n)
    {
        err = "slants/tilts count must match images";
        return false;
    }
    const int h = imagesRaw[0].rows, w = imagesRaw[0].cols;
    for (const auto& im : imagesRaw)
    {
        if (im.rows != h || im.cols != w || im.type() != CV_32FC1)
        {
            err = "images must be CV_32FC1 and same size";
            return false;
        }
    }

#ifdef PS_USE_FFTW
    g_fftwThreads = opt.threads > 0 ? opt.threads : (int)std::thread::hardware_concurrency();
    if (g_fftwThreads < 1)
        g_fftwThreads = 1;
    g_fftwPlanMode = opt.fftwPlan;
#endif
    const double scale = opt.grayScale;
    cv::Mat L = buildLightMatrix(opt.slants, opt.tilts);
    cv::Mat Mfull;
    std::vector<int> allRows(n);
    for (int i = 0; i < n; ++i)
        allRows[i] = i;
    if (!pinvRows(L, allRows, scale, Mfull, err))
        return false;

    const bool needU = opt.wantHeight || (opt.wantGradient && !opt.normalized);
    const bool needN = opt.wantGradient && opt.normalized;

    GradientBuffers gb;
    const double t0 = nowMs();
    if (opt.domainSpec.empty())
    {
        gradientFull(imagesRaw, Mfull, n, needU, needN, opt.wantAlbedo, gb);
    }
    else
    {
        std::vector<cv::Mat> masks;
        if (!makeMasks(n, h, w, opt.domainSpec, masks, err))
            return false;
        if (!gradientDomain(imagesRaw, L, masks, scale, n, needU, needN,
                            opt.wantAlbedo, gb, err))
            return false;
    }
    out.tGradientMs = nowMs() - t0;

    const double t1 = nowMs();
    if (opt.wantHeight)
    {
        out.height = buildHeight(gb.colU, gb.rowU, opt.method);
        if (out.height.empty())
        {
            err = "unknown reconstruction method: " + opt.method;
            return false;
        }
    }
    out.tHeightMs = nowMs() - t1;

    if (opt.wantAlbedo)
        out.albedo = gb.albedo;
    if (opt.wantGradient)
    {
        if (opt.normalized)
        {
            out.gradRow = gb.rowN;
            out.gradCol = gb.colN;
        }
        else
        {
            out.gradRow = gb.rowU;
            out.gradCol = gb.colU;
            // HALCON 的 poisson 会就地清零普通梯度输出的最后一行/列。
            if (opt.wantHeight && opt.method == "poisson")
            {
                out.gradRow.row(h - 1).setTo(0.0f);
                out.gradCol.col(w - 1).setTo(0.0f);
            }
        }
    }
    return true;
}

bool writePsr1(const cv::Mat& img, const std::string& path)
{
    if (img.empty() || img.type() != CV_32FC1)
        return false;
    FILE* f = std::fopen(path.c_str(), "wb");
    if (!f)
        return false;
    const char magic[4] = {'P', 'S', 'R', '1'};
    int32_t hdr[3] = {(int32_t)img.cols, (int32_t)img.rows, 1};
    std::fwrite(magic, 1, 4, f);
    std::fwrite(hdr, sizeof(hdr), 1, f);
    // cv::Mat 可能不连续；逐行写
    for (int r = 0; r < img.rows; ++r)
        std::fwrite(img.ptr<float>(r), sizeof(float), img.cols, f);
    std::fclose(f);
    return true;
}

bool writePreview(const cv::Mat& img, const std::string& path)
{
    if (img.empty())
        return false;
    cv::Mat flat = img.reshape(1, 1).clone();
    std::vector<float> v(flat.begin<float>(), flat.end<float>());
    std::sort(v.begin(), v.end());
    const size_t lo = (size_t)(0.01 * (v.size() - 1));
    const size_t hi = (size_t)(0.99 * (v.size() - 1));
    float a = v[lo], b = v[hi];
    if (b - a < 1e-12f)
        b = a + 1.0f;
    cv::Mat vis;
    img.convertTo(vis, CV_8U, 255.0 / (b - a), -a * 255.0 / (b - a));
    return cv::imwrite(path, vis);
}
