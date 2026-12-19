#include "domain_ops.h"

#include "region_ops.h"

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <stdexcept>

namespace hv {

ImageTuple reduceDomain(const ImageTuple& src, const Region& region)
{
    if (src.empty())
        throw std::invalid_argument("reduce_domain: empty image tuple");
    const int W = src.width();
    const int H = src.height();
    Region dom = intersection(src.effectiveDomain(), region);
    dom.clip(W, H);
    ImageTuple out;
    out.setDomain(dom);
    for (const std::shared_ptr<Image>& ch : src.channels())
        out.addChannel(ch->clone());
    return out;
}

ImageTuple cropDomain(const ImageTuple& src)
{
    if (src.empty())
        throw std::invalid_argument("crop_domain: empty image tuple");
    const Region dom = src.effectiveDomain();
    if (dom.empty())
        throw std::invalid_argument("crop_domain: empty domain");
    const BBox b = dom.bbox();
    const int W = int(b.width());
    const int H = int(b.height());
    ImageTuple out;
    for (const std::shared_ptr<Image>& ch : src.channels())
    {
        const Image& img = *ch;
        if (b.row1 < 0 || b.col1 < 0 || b.row2 >= img.height() ||
            b.col2 >= img.width())
            throw std::out_of_range("crop_domain: domain bbox outside image");
        Image cropped = Image::create(img.type(), W, H, false);
        const int bpp = img.bytesPerPixel();
        const size_t bytes = size_t(W) * bpp;
        for (int y = 0; y < H; ++y)
            std::memcpy(cropped.rowPtr(y),
                        img.rowPtr(b.row1 + y) + size_t(b.col1) * bpp, bytes);
        // HALCON crop_domain 保留 domain 形状：bbox 内、domain 外的像素置 0。
        const Region moved = dom.translated(-b.row1, -b.col1);
        const std::vector<Run>& runs = moved.runs();
        size_t ri = 0;
        for (int y = 0; y < H; ++y)
        {
            uint8_t* row = cropped.rowPtr(y);
            // 先清零整行，再写回 domain 内的段（避免逐像素 contains）。
            std::memset(row, 0, bytes);
            while (ri < runs.size() && runs[ri].row < y)
                ++ri;
            size_t k = ri;
            while (k < runs.size() && runs[k].row == y)
            {
                const Run& r = runs[k];
                const int cb = std::max(0, r.cb);
                const int ce = std::min(W - 1, r.ce);
                if (cb <= ce)
                    std::memcpy(row + size_t(cb) * bpp,
                                img.rowPtr(b.row1 + y) +
                                    size_t(b.col1 + cb) * bpp,
                                size_t(ce - cb + 1) * bpp);
                ++k;
            }
        }
        out.addChannel(cropped);
    }
    out.setDomain(dom.translated(-b.row1, -b.col1));
    return out;
}

Image reduceDomain(const Image& src, const Region& region, Region* outDomain)
{
    ImageTuple t = ImageTuple::fromImage(src, true);
    ImageTuple r = reduceDomain(t, region);
    if (outDomain)
        *outDomain = r.domain();
    return r.channel(0).clone();
}

Image cropDomain(const Image& src, Region* outDomain)
{
    ImageTuple t = ImageTuple::fromImage(src, true);
    ImageTuple r = cropDomain(t);
    if (outDomain)
        *outDomain = r.domain();
    return r.channel(0).clone();
}

namespace {

template <typename T>
Image expandDomainGrayTyped(const Image& src, const Region& domain, int range,
                            Region* outDomain)
{
    const int W = src.width(), H = src.height();
    cv::Mat mask(H, W, CV_8U, cv::Scalar(0));
    for (const Run& run : domain.runs())
    {
        if (run.row < 0 || run.row >= H)
            continue;
        const int cb = std::max(0, run.cb);
        const int ce = std::min(W - 1, run.ce);
        for (int c = cb; c <= ce; ++c)
            mask.at<unsigned char>(run.row, c) = 1;
    }
    Image out = src.clone();
    T* data = out.plane0().ptr<T>(0);
    auto at = [&](int r, int c) -> T& { return data[size_t(r) * W + size_t(c)]; };
    for (int step = 0; step < range; ++step)
    {
        const cv::Mat old = mask.clone();
        for (int r = 0; r < H; ++r)
            for (int c = 0; c < W; ++c)
            {
                if (mask.at<unsigned char>(r, c))
                    continue;
                if (r > 0 && old.at<unsigned char>(r - 1, c))
                {
                    at(r, c) = at(r - 1, c);
                    mask.at<unsigned char>(r, c) = 1;
                }
                else if (r + 1 < H && old.at<unsigned char>(r + 1, c))
                {
                    at(r, c) = at(r + 1, c);
                    mask.at<unsigned char>(r, c) = 1;
                }
            }
        const cv::Mat old2 = mask.clone();
        for (int r = 0; r < H; ++r)
            for (int c = 0; c < W; ++c)
            {
                if (mask.at<unsigned char>(r, c))
                    continue;
                if (c > 0 && old2.at<unsigned char>(r, c - 1))
                {
                    at(r, c) = at(r, c - 1);
                    mask.at<unsigned char>(r, c) = 1;
                }
                else if (c + 1 < W && old2.at<unsigned char>(r, c + 1))
                {
                    at(r, c) = at(r, c + 1);
                    mask.at<unsigned char>(r, c) = 1;
                }
            }
    }
    for (int r = 0; r < H; ++r)
        for (int c = 0; c < W; ++c)
            if (!mask.at<unsigned char>(r, c))
                at(r, c) = T(0);
    if (outDomain)
        *outDomain = Region::fromMask(mask);
    return out;
}

} // namespace

Image expandDomainGray(const Image& src, const Region& domain, int expansionRange,
                       Region* outDomain)
{
    if (src.empty())
        throw std::invalid_argument("expand_domain_gray: empty image");
    if (expansionRange < 1)
        throw std::invalid_argument(
            "expand_domain_gray: ExpansionRange must be >= 1");
    const Region dom = intersection(domain, Region::rectangle(
                                               0, 0, src.height() - 1,
                                               src.width() - 1));
    switch (src.type())
    {
    case PixelType::Byte:
        return expandDomainGrayTyped<unsigned char>(src, dom, expansionRange,
                                                    outDomain);
    case PixelType::Int1:
        return expandDomainGrayTyped<signed char>(src, dom, expansionRange,
                                                  outDomain);
    case PixelType::Int2:
        return expandDomainGrayTyped<int16_t>(src, dom, expansionRange,
                                              outDomain);
    case PixelType::UInt2:
        return expandDomainGrayTyped<uint16_t>(src, dom, expansionRange,
                                               outDomain);
    case PixelType::Int4:
        return expandDomainGrayTyped<int32_t>(src, dom, expansionRange,
                                              outDomain);
    case PixelType::Float:
        return expandDomainGrayTyped<float>(src, dom, expansionRange,
                                            outDomain);
    default:
        throw std::invalid_argument(
            "expand_domain_gray: unsupported image type");
    }
}

} // namespace hv
