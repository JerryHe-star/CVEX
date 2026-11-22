#include "edge_mask_quantized.h"

#include <immintrin.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>

namespace hv {

namespace {
const float kDiagScale = 0.70710678118654752f;  // 724/1024
}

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
            // HALCON 的 NMS 比较 uint16 截断幅值（`v34 = *(unsigned __int16*)`）
            const __m256 m = _mm256_floor_ps(_mm256_loadu_ps(pm + c));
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

            __m256 m0 = _mm256_floor_ps(_mm256_loadu_ps(pm + c - 1));
            m0 = _mm256_blendv_ps(m0, _mm256_floor_ps(_mm256_loadu_ps(pu + c)), c1);
            m0 = _mm256_blendv_ps(m0, _mm256_floor_ps(_mm256_loadu_ps(pu + c - 1)), c2);
            m0 = _mm256_blendv_ps(m0, _mm256_floor_ps(_mm256_loadu_ps(pu + c + 1)), c3);
            __m256 m1 = _mm256_floor_ps(_mm256_loadu_ps(pm + c + 1));
            m1 = _mm256_blendv_ps(m1, _mm256_floor_ps(_mm256_loadu_ps(pd + c)), c1);
            m1 = _mm256_blendv_ps(m1, _mm256_floor_ps(_mm256_loadu_ps(pd + c + 1)), c2);
            m1 = _mm256_blendv_ps(m1, _mm256_floor_ps(_mm256_loadu_ps(pd + c - 1)), c3);

            const __m256 ok = _mm256_and_ps(
                _mm256_and_ps(_mm256_cmp_ps(m, m0, _CMP_GE_OQ), _mm256_cmp_ps(m, m1, _CMP_GE_OQ)),
                _mm256_cmp_ps(m, vlow, _CMP_GE_OQ));
            const uint32_t bits = (uint32_t)_mm256_movemask_ps(ok);
            std::memcpy(pk + c, &kExpandBits[bits], 8);
        }
        for (; c < cols - 1; ++c)
        {
            const float m = std::floor(pm[c]);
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
                m0 = std::floor(pm[c - 1]);
                m1 = std::floor(pm[c + 1]);
            }
            else if (ay >= ad && ay >= as)
            {
                m0 = std::floor(pu[c]);
                m1 = std::floor(pd[c]);
            }
            else if (ad >= as)
            {
                // 梯度方向 (row+, col+) / (row-, col-)
                m0 = std::floor(pu[c - 1]);
                m1 = std::floor(pd[c + 1]);
            }
            else
            {
                // 梯度方向 (row+, col-) / (row-, col+)
                m0 = std::floor(pu[c + 1]);
                m1 = std::floor(pd[c - 1]);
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

} // namespace hv
