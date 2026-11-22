#include "dyn_threshold.h"

#include <opencv2/core.hpp>

#include <stdexcept>

namespace hv {

namespace {

bool isImageType(PixelType t)
{
    return t == PixelType::Byte || t == PixelType::Int1 ||
           t == PixelType::Int2 || t == PixelType::UInt2 ||
           t == PixelType::Int4 || t == PixelType::Float;
}

} // namespace

Region dynThreshold(const Image& image, const Image& meanImage, double offset,
                    const std::string& lightDark)
{
    int mode = 0;   // 1 light, 2 dark, 3 equal, 4 not_equal
    if (lightDark == "light")
        mode = 1;
    else if (lightDark == "dark")
        mode = 2;
    else if (lightDark == "equal")
        mode = 3;
    else if (lightDark == "not_equal")
        mode = 4;
    else
        throw std::invalid_argument(
            "dyn_threshold: unknown LightDark '" + lightDark + "' (HALCON 1302)");

    if (image.empty() || meanImage.empty() ||
        image.width() != meanImage.width() ||
        image.height() != meanImage.height())
        throw std::invalid_argument(
            "dyn_threshold: Image and ImageMean must have the same size");

    if (!isImageType(image.type()) || !isImageType(meanImage.type()))
        throw std::invalid_argument(
            "dyn_threshold: complex/vector-field images are not supported");

    // 统一成 double 再比较（整数图像可精确表示；real 图像也走同一条路）。
    cv::Mat a, b;
    image.plane0().convertTo(a, CV_64F);
    meanImage.plane0().convertTo(b, CV_64F);

    cv::Mat diff = a - b;
    cv::Mat mask;
    switch (mode)
    {
    case 1:
        // 探针：Offset=0 时 diff==0 的像素同时属于 'light' 与 'dark'，
        // 所以 HALCON 的整数路径是 >= / <=，不是严格的 > / <。
        cv::compare(diff, offset, mask, cv::CMP_GE);
        break;
    case 2:
        cv::compare(diff, -offset, mask, cv::CMP_LE);
        break;
    case 3:
        cv::compare(cv::abs(diff), offset, mask, cv::CMP_LE);
        break;
    default:
        cv::compare(cv::abs(diff), offset, mask, cv::CMP_GT);
        break;
    }

    // cv::compare 输出 0/255，fromMask 把非零当前景。
    return Region::fromMask(mask.ptr<uint8_t>(), image.width(), image.height(),
                            mask.step);
}

} // namespace hv
