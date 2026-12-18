#include "gray_skeleton.h"

#include <algorithm>
#include <stdexcept>
#include <vector>

namespace hv {

namespace {

constexpr int kConnTable[8] = {0, -2, -2, -1, 0, 1, 1, 1};

inline int mirrorIndex(int v, int n) noexcept
{
    if (v < 0)
        v = -v;
    if (v >= n)
        v = 2 * n - 2 - v;
    if (v < 0)
        v = 0;
    if (v >= n)
        v = n - 1;
    return v;
}

template <typename T>
void graySkeletonImpl(const T* src, T* dst, int width, int height)
{
    // 列镜像索引只算一次（每像素 4 次 mirrorIndex 是主要标量开销）。
    std::vector<int> cm1(static_cast<size_t>(width));
    std::vector<int> cp1(static_cast<size_t>(width));
    std::vector<int> cm2(static_cast<size_t>(width));
    std::vector<int> cp2(static_cast<size_t>(width));
    for (int c = 0; c < width; ++c)
    {
        cm1[size_t(c)] = mirrorIndex(c - 1, width);
        cp1[size_t(c)] = mirrorIndex(c + 1, width);
        cm2[size_t(c)] = mirrorIndex(c - 2, width);
        cp2[size_t(c)] = mirrorIndex(c + 2, width);
    }
    for (int r = 0; r < height; ++r)
    {
        const int rm1 = mirrorIndex(r - 1, height);
        const int rp1 = mirrorIndex(r + 1, height);
        const int rm2 = mirrorIndex(r - 2, height);
        const int rp2 = mirrorIndex(r + 2, height);
        const T* rowU = src + (size_t)rm1 * width;
        const T* rowD = src + (size_t)rp1 * width;
        const T* rowU2 = src + (size_t)rm2 * width;
        const T* rowD2 = src + (size_t)rp2 * width;
        const T* row = src + (size_t)r * width;
        T* out = dst + (size_t)r * width;
        for (int c = 0; c < width; ++c)
        {
            const int cL = cm1[size_t(c)];
            const int cR = cp1[size_t(c)];
            const T v = row[c];

            const bool u = rowU[c] >= v;
            const bool ur = rowU[cR] >= v;
            const bool rgt = row[cR] >= v;
            const bool dr = rowD[cR] >= v;
            const bool d = rowD[c] >= v;
            const bool dl = rowD[cL] >= v;
            const bool l = row[cL] >= v;
            const bool ul = rowU[cL] >= v;

            // 四个半平面：方向邻域 + 两个对角 + 距离 2 的方向像素。
            const bool upHalf = u && ur && ul && rowU2[c] >= v;
            const bool dnHalf = d && dr && dl && rowD2[c] >= v;
            const bool lfHalf = l && dl && ul && row[cm2[size_t(c)]] >= v;
            const bool rtHalf = rgt && dr && ur && row[cp2[size_t(c)]] >= v;
            if (!(upHalf || dnHalf || lfHalf || rtHalf))
            {
                out[c] = v;
                continue;
            }
            // 单坡结构：一侧更低、另一侧整半平面更高；否则是屋脊/鞍部。
            const bool slope = (!l && rtHalf) || (!rgt && lfHalf) ||
                               (!u && dnHalf) || (!d && upHalf);
            if (!slope)
            {
                out[c] = v;
                continue;
            }
            const int b0 = u ? 1 : 0, b1 = ur ? 1 : 0, b2 = rgt ? 1 : 0;
            const int b3 = dr ? 1 : 0, b4 = d ? 1 : 0, b5 = dl ? 1 : 0;
            const int b6 = l ? 1 : 0, b7 = ul ? 1 : 0;
            const int sum = kConnTable[4 * b2 + 2 * b3 + b4] +
                            kConnTable[4 * b4 + 2 * b5 + b6] +
                            kConnTable[4 * b0 + 2 * b1 + b2] +
                            kConnTable[4 * b6 + 2 * b7 + b0];
            if (sum < 0)
            {
                out[c] = v;
                continue;
            }
            T m = v;
            bool has = false;
            if (r > 0)
            {
                m = rowU[c];
                has = true;
            }
            if (r + 1 < height && (!has || rowD[c] < m))
            {
                m = rowD[c];
                has = true;
            }
            if (c > 0 && (!has || row[cL] < m))
            {
                m = row[cL];
                has = true;
            }
            if (c + 1 < width && (!has || row[cR] < m))
                m = row[cR];
            out[c] = (has && m < v) ? m : v;
        }
    }
}

} // namespace

Image graySkeleton(const Image& image)
{
    if (image.empty())
        return Image();
    if (image.type() != PixelType::Byte && image.type() != PixelType::UInt2)
        throw std::invalid_argument(
            "gray_skeleton: image type must be byte or uint2");

    const int w = image.width();
    const int h = image.height();
    Image out = Image::create(image.type(), w, h, false);
    if (image.type() == PixelType::Byte)
        graySkeletonImpl<unsigned char>(image.rowPtr<unsigned char>(0),
                                        out.rowPtr<unsigned char>(0), w, h);
    else
        graySkeletonImpl<unsigned short>(
            reinterpret_cast<const unsigned short*>(image.rowPtr(0)),
            reinterpret_cast<unsigned short*>(out.rowPtr(0)), w, h);
    return out;
}

} // namespace hv
