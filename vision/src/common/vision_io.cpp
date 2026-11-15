#include "vision_io.h"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

namespace vision {

bool loadGray(const std::string& path, cv::Mat& out, std::string& err)
{
    cv::Mat img = cv::imread(path, cv::IMREAD_UNCHANGED);
    if (img.empty())
    {
        err = "cannot read image: " + path;
        return false;
    }
    if (img.channels() > 1)
    {
        // 与 photometric_stereo 一致：多通道取第 0 通道。
        cv::Mat ch;
        cv::extractChannel(img, ch, 0);
        img = ch;
    }
    if (img.depth() != CV_8U && img.depth() != CV_16U && img.depth() != CV_32F)
    {
        err = "unsupported image depth (need 8U/16U/32F): " + path;
        return false;
    }
    out = img;
    return true;
}

bool writePsr1(const cv::Mat& img, const std::string& path)
{
    if (img.empty())
        return false;
    cv::Mat f;
    img.convertTo(f, CV_32F);
    if (!f.isContinuous())
        f = f.clone();

    FILE* fp = std::fopen(path.c_str(), "wb");
    if (!fp)
        return false;
    const char magic[4] = {'P', 'S', 'R', '1'};
    std::int32_t hdr[3] = {(std::int32_t)f.cols, (std::int32_t)f.rows,
                           (std::int32_t)f.channels()};
    std::fwrite(magic, 1, 4, fp);
    std::fwrite(hdr, sizeof(hdr), 1, fp);
    for (int r = 0; r < f.rows; ++r)
        std::fwrite(f.ptr<float>(r), sizeof(float),
                    (size_t)f.cols * f.channels(), fp);
    const bool ok = std::ferror(fp) == 0;
    std::fclose(fp);
    return ok;
}

bool writePreviewPng(const cv::Mat& img, const std::string& path)
{
    if (img.empty())
        return false;
    cv::Mat gray;
    if (img.channels() > 1)
        cv::extractChannel(img, gray, 0);
    else
        gray = img;

    if (gray.depth() == CV_8U)
        return cv::imwrite(path, gray);

    // 1%–99% 分位拉伸：避免少量异常值把对比度压扁。
    double lo = 0, hi = 0;
    {
        cv::Mat cont = gray.isContinuous() ? gray : gray.clone();
        cv::Mat flat = cont.reshape(1, 1);
        std::vector<float> vals(flat.begin<float>(), flat.end<float>());
        std::sort(vals.begin(), vals.end());
        if (vals.empty())
            return false;
        const size_t n = vals.size();
        lo = vals[n / 100];
        hi = vals[(n * 99) / 100];
    }
    cv::Mat out;
    if (hi > lo)
        gray.convertTo(out, CV_8U, 255.0 / (hi - lo), -lo * 255.0 / (hi - lo));
    else
        gray.convertTo(out, CV_8U); // 常数图：0 → 0，非零 → 截断
    return cv::imwrite(path, out);
}

bool writeMaskPng(const cv::Mat& mask, const std::string& path)
{
    if (mask.empty())
        return false;
    cv::Mat out;
    cv::compare(mask, 0, out, cv::CMP_NE);
    out.convertTo(out, CV_8U, 255.0);
    return cv::imwrite(path, out);
}

double nowMs()
{
    return std::chrono::duration<double, std::milli>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

} // namespace vision
