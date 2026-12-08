#include "binary_threshold.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <vector>

namespace hv {

namespace {

int mirrorIndex(int i, int n)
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

int otsuThreshold(const std::vector<int64_t>& hist)
{
    double total = 0.0;
    double sum = 0.0;
    for (int i = 0; i < 256; ++i)
    {
        total += double(hist[i]);
        sum += double(hist[i]) * i;
    }
    if (total <= 0.0)
        return 0;
    double w0 = 0.0;
    double sum0 = 0.0;
    double best = -1.0;
    int bestT = 0;
    for (int t = 0; t < 256; ++t)
    {
        w0 += double(hist[t]);
        sum0 += double(hist[t]) * t;
        const double w1 = total - w0;
        if (w0 <= 0.0 || w1 <= 0.0)
            continue;
        const double mu0 = sum0 / w0;
        const double mu1 = (sum - sum0) / w1;
        const double sb = w0 * w1 * (mu0 - mu1) * (mu0 - mu1);
        if (sb > best)
        {
            best = sb;
            bestT = t;
        }
    }
    return bestT;
}

std::vector<int> minimaOfHistogram(const std::vector<int32_t>& h)
{
    std::vector<int> out;
    int v4 = 0;
    int v7 = 1;
    int v8 = 0;
    for (int i = 0; i < 255; ++i)
    {
        const int a = h[i];
        const int b = h[i + 1];
        const int cls = (a < b) ? 1 : (a == b ? 3 : 2);
        if (cls == 1)
        {
            v7 = 1;
            break;
        }
        if (cls == 2)
        {
            v7 = 2;
            break;
        }
    }
    for (int j = 0; j < 255; ++j)
    {
        const int d = h[j] - h[j + 1];
        if (v7 == 1)
        {
            const int cls = (d < 0) ? 1 : (d <= 0 ? 3 : 2);
            if (cls == 1)
            {
                v8 = 0;
                v4 = j;
            }
            else if (cls == 3)
            {
                if (!v8)
                    v4 = j;
                v8 = 1;
            }
            else
            {
                v7 = 2;
                v8 = 0;
                v4 = j;
            }
        }
        else
        {
            const int cls = (d < 0) ? 1 : (d <= 0 ? 3 : 2);
            if (cls == 1)
            {
                const int s = j + v4 + ((j + v4) < -1 ? 1 : 0) + 1;
                v8 = 0;
                v4 = j;
                out.push_back(s >> 1);
                v7 = 1;
            }
            else if (cls == 3)
            {
                if (!v8)
                    v4 = j;
                v8 = 1;
            }
            else
            {
                v8 = 0;
                v4 = j;
            }
        }
    }
    return out;
}

std::vector<int32_t> gaussSmoothAbsHisto(const std::vector<int64_t>& hist,
                                         double sigma)
{
    std::vector<int32_t> out(256, 0);
    if (sigma < 1.1920929e-7)
    {
        for (int i = 0; i < 256; ++i)
            out[i] = int32_t(hist[i]);
        return out;
    }
    const int r = int(4.0 * sigma + 0.5);
    struct Tap
    {
        int k;
        int w;
    };
    std::vector<Tap> taps;
    int64_t wsum = 0;
    for (int k = -r; k <= r; ++k)
    {
        const int w = int(std::floor(std::exp(-double(k) * k /
                                             (2.0 * sigma * sigma)) *
                                         1000.0 +
                                     0.5));
        if (w != 0)
        {
            taps.push_back({k, w});
            wsum += w;
        }
    }
    const float inv = 1.0f / float(wsum);
    for (int j = 0; j < 256; ++j)
    {
        float acc = 0.0f;
        for (const Tap& t : taps)
        {
            const int idx = mirrorIndex(j + t.k, 256);
            acc = std::fma(float(t.w), float(hist[idx]), acc);
        }
        out[j] = int32_t(acc * inv);
    }
    return out;
}

Region thresholdRegion(const Image& image, int used, bool light)
{
    const int W = image.width();
    const int H = image.height();
    const uint8_t* in = image.plane0().ptr<uint8_t>(0);
    Region region;
    for (int y = 0; y < H; ++y)
    {
        const uint8_t* row = in + size_t(y) * W;
        int x = 0;
        while (x < W)
        {
            const bool sel = light ? (row[x] > used) : (row[x] <= used);
            if (!sel)
            {
                ++x;
                continue;
            }
            const int start = x;
            while (x + 1 < W &&
                   (light ? (row[x + 1] > used) : (row[x + 1] <= used)))
                ++x;
            region.addRun(y, start, x);
            ++x;
        }
    }
    region.normalize();
    return region;
}

} // namespace

BinaryThresholdResult binaryThreshold(const Image& image,
                                      const std::string& method,
                                      const std::string& lightDark)
{
    if (image.empty())
        throw std::invalid_argument("binary_threshold: empty image");
    if (image.type() != PixelType::Byte)
        throw std::invalid_argument("binary_threshold: only byte images are supported");
    if (lightDark != "light" && lightDark != "dark")
        throw std::invalid_argument("binary_threshold: LightDark must be 'light' or 'dark'");

    std::vector<int64_t> hist(256, 0);
    const uint8_t* in = image.plane0().ptr<uint8_t>(0);
    for (size_t i = 0; i < image.pixelCount(); ++i)
        ++hist[in[i]];

    int used = 0;
    if (method == "max_separability")
    {
        used = otsuThreshold(hist);
    }
    else if (method == "smooth_histo")
    {
        std::vector<int> mins;
        double sigma = 1.0;
        while (true)
        {
            const std::vector<int32_t> smoothed = gaussSmoothAbsHisto(hist, sigma);
            mins = minimaOfHistogram(smoothed);
            sigma *= 1.3;
            if (mins.size() <= 1)
                break;
            if (sigma >= 100.0)
                break;
        }
        used = mins.empty() ? 127 : mins.front();
    }
    else
    {
        throw std::invalid_argument(
            "binary_threshold: unknown method '" + method + "'");
    }

    BinaryThresholdResult result;
    result.usedThreshold = used;
    result.region = thresholdRegion(image, used, lightDark == "light");
    return result;
}

} // namespace hv
