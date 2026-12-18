#include "threshold_ops2.h"

#include "region_morph_ops.h"
#include "region_ops.h"
#include "threshold.h"

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <deque>
#include <stdexcept>
#include <vector>

namespace hv {

namespace {

cv::Mat grayMask(const Image& img)
{
    cv::Mat m(img.height(), img.width(), CV_32F);
    for (int r = 0; r < img.height(); ++r)
    {
        float* d = m.ptr<float>(r);
        switch (img.type())
        {
        case PixelType::Byte:
        {
            const unsigned char* s = img.rowPtr<unsigned char>(r);
            for (int c = 0; c < img.width(); ++c)
                d[c] = s[c];
            break;
        }
        case PixelType::UInt2:
        {
            const uint16_t* s = img.rowPtr<uint16_t>(r);
            for (int c = 0; c < img.width(); ++c)
                d[c] = s[c];
            break;
        }
        case PixelType::Int2:
        {
            const int16_t* s = img.rowPtr<int16_t>(r);
            for (int c = 0; c < img.width(); ++c)
                d[c] = s[c];
            break;
        }
        case PixelType::Float:
            std::copy(img.rowPtr<float>(r), img.rowPtr<float>(r) + img.width(),
                      d);
            break;
        default:
            throw std::invalid_argument("unsupported image type");
        }
    }
    return m;
}

} // namespace

Region fastThreshold(const Image& image, double minGray, double maxGray,
                     int minSize)
{
    if (image.empty())
        throw std::invalid_argument("fast_threshold: empty image");
    if (minSize < 1)
        throw std::invalid_argument("fast_threshold: MinSize must be >= 1");
    // HALCON 快路径等价于：阈值区域中“接触采样行”的 8 连通分量的并集。
    const Region sel = threshold(image, minGray, maxGray);
    if (sel.empty() || minSize == 1)
        return sel;
    const std::vector<Region> comps = connection(sel, 8);
    std::vector<Region> keep;
    keep.reserve(comps.size());
    for (const Region& c : comps)
    {
        bool touch = false;
        for (const Run& run : c.runs())
            if (run.row % minSize == 0)
            {
                touch = true;
                break;
            }
        if (touch)
            keep.push_back(c);
    }
    if (keep.empty())
        return Region();
    return union1(keep);
}

Region hysteresisThreshold(const Image& image, double low, double high,
                           int maxLength)
{
    if (image.empty())
        throw std::invalid_argument("hysteresis_threshold: empty image");
    if (maxLength < 1)
        throw std::invalid_argument(
            "hysteresis_threshold: MaxLength must be >= 1");
    const Region strong = threshold(image, high, 1e30);
    if (strong.empty())
        return Region();
    const Region weak = threshold(image, low, 1e30);
    const Region se = Region::rectangle(0, 0, 2, 2); // 3x3, 8 邻域
    Region cur = strong;
    for (int i = 0; i < maxLength; ++i)
    {
        Region grown = dilation1(cur, se, 1);
        grown = intersection(grown, weak);
        std::vector<Region> parts{cur, grown};
        const Region next = union1(parts);
        if (next.area() == cur.area())
            break;
        cur = next;
    }
    return cur;
}

std::vector<Region> autoThreshold(const Image& image, double sigma)
{
    if (image.empty())
        throw std::invalid_argument("auto_threshold: empty image");
    if (sigma < 0.0)
        throw std::invalid_argument("auto_threshold: Sigma must be >= 0");
    cv::Mat g;
    if (image.type() != PixelType::Byte)
        g = grayMask(image);
    std::vector<double> hist(256, 0.0);
    if (image.type() == PixelType::Byte)
    {
        for (int r = 0; r < image.height(); ++r)
        {
            const unsigned char* p = image.rowPtr<unsigned char>(r);
            for (int c = 0; c < image.width(); ++c)
                hist[p[c]] += 1.0;
        }
    }
    else
    {
        for (int r = 0; r < g.rows; ++r)
            for (int c = 0; c < g.cols; ++c)
            {
                int v = (int)std::floor(g.at<float>(r, c) + 0.5);
                v = std::max(0, std::min(255, v));
                hist[(size_t)v] += 1.0;
            }
    }
    if (sigma > 0.0)
    {
        const int rad = std::max(1, (int)std::ceil(3.0 * sigma));
        std::vector<double> k((size_t)(2 * rad + 1));
        double sum = 0.0;
        for (int i = -rad; i <= rad; ++i)
        {
            k[(size_t)(i + rad)] = std::exp(-0.5 * i * i / (sigma * sigma));
            sum += k[(size_t)(i + rad)];
        }
        for (double& x : k)
            x /= sum;
        std::vector<double> s(256, 0.0);
        for (int i = 0; i < 256; ++i)
        {
            double acc = 0.0;
            for (int j = -rad; j <= rad; ++j)
            {
                const int idx = std::max(0, std::min(255, i + j));
                acc += k[(size_t)(j + rad)] * hist[(size_t)idx];
            }
            s[(size_t)i] = acc;
        }
        hist.swap(s);
    }

    std::vector<int> peaks;
    for (int i = 0; i < 256; ++i)
    {
        if (hist[(size_t)i] <= 0.0)
            continue;
        const double prev = i > 0 ? hist[(size_t)i - 1] : -1.0;
        const double next = i < 255 ? hist[(size_t)i + 1] : -1.0;
        if (hist[(size_t)i] >= prev && hist[(size_t)i] > next)
            peaks.push_back(i);
    }
    if (peaks.empty())
        return {};

    std::vector<int> cuts;
    for (size_t k = 1; k < peaks.size(); ++k)
    {
        int best = peaks[k - 1];
        double bestV = hist[(size_t)best];
        for (int i = peaks[k - 1]; i <= peaks[k]; ++i)
            if (hist[(size_t)i] < bestV)
            {
                bestV = hist[(size_t)i];
                best = i;
            }
        if (!cuts.empty() && best <= cuts.back())
            best = cuts.back() + 1;
        if (best < peaks[k])
            cuts.push_back(best);
    }

    std::vector<Region> out;
    int lo = 0;
    for (size_t k = 0; k <= cuts.size(); ++k)
    {
        const int hi = k < cuts.size() ? cuts[k] : 255;
        if (image.type() == PixelType::Byte)
        {
            cv::Mat mask;
            cv::inRange(image.plane0(), cv::Scalar(lo), cv::Scalar(hi),
                        mask);
            Region r = Region::fromMask(mask);
            if (!r.empty())
                out.push_back(std::move(r));
        }
        else
        {
            cv::Mat mask(g.rows, g.cols, CV_8U, cv::Scalar(0));
            bool any = false;
            for (int r = 0; r < g.rows; ++r)
                for (int c = 0; c < g.cols; ++c)
                {
                    int v = (int)std::floor(g.at<float>(r, c) + 0.5);
                    v = std::max(0, std::min(255, v));
                    if (v >= lo && v <= hi)
                    {
                        mask.at<unsigned char>(r, c) = 1;
                        any = true;
                    }
                }
            if (any)
                out.push_back(Region::fromMask(mask));
        }
        lo = hi + 1;
    }
    return out;
}

} // namespace hv
