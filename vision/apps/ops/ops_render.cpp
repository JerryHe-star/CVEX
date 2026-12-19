#include "ops_render.h"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <sstream>

namespace vops {

namespace {

struct Rgb
{
    uint8_t r, g, b;
};

const Rgb kPalette[] = {
    {230, 80, 60},   {60, 150, 230}, {70, 200, 110}, {230, 180, 60},
    {180, 90, 230},  {60, 210, 210}, {230, 120, 180}, {150, 200, 70},
    {100, 120, 240}, {240, 140, 90}};

Rgb paletteColor(size_t i)
{
    return kPalette[i % (sizeof(kPalette) / sizeof(kPalette[0]))];
}

void drawRegions(cv::Mat& rgb, cv::Mat& mask,
                 const std::vector<hv::Region>& regions, bool opaque)
{
    for (size_t i = 0; i < regions.size(); ++i)
    {
        const Rgb c = paletteColor(i);
        const cv::Scalar color(c.b, c.g, c.r);
        if (regions[i].isComplement())
        {
            // Region 补集在 HALCON 中是一个标志（runs 仍是正向像素）；
            // 显示时在图像范围内取反，避免把补集画成原区域。
            const cv::Mat inside = regions[i].toMask(rgb.cols, rgb.rows, 255);
            cv::Mat outside;
            cv::bitwise_not(inside, outside);
            rgb.setTo(color, outside);
            if (!opaque)
                mask.setTo(255, outside);
            continue;
        }
        for (const hv::Run& run : regions[i].runs())
        {
            cv::rectangle(rgb, cv::Point(run.cb, run.row),
                          cv::Point(run.ce, run.row), color, cv::FILLED);
            if (!opaque)
                cv::rectangle(mask, cv::Point(run.cb, run.row),
                              cv::Point(run.ce, run.row), cv::Scalar(255),
                              cv::FILLED);
        }
    }
}

void drawContours(cv::Mat& rgb, const std::vector<hv::XldCont>& contours)
{
    const cv::Scalar green(80, 255, 80);
    const cv::Scalar point(60, 220, 255);
    for (const hv::XldCont& c : contours)
    {
        if (c.size() == 1)
        {
            const int x = (int)std::lround(c.x(0) * 16.0f);
            const int y = (int)std::lround(c.y(0) * 16.0f);
            cv::circle(rgb, cv::Point(x, y), 4 * 16, point, -1, cv::LINE_AA, 4);
            continue;
        }
        std::vector<cv::Point> pts;
        pts.reserve(c.size() + 1);
        for (size_t i = 0; i < c.size(); ++i)
            pts.push_back(cv::Point((int)std::lround(c.x(i) * 16.0f),
                                    (int)std::lround(c.y(i) * 16.0f)));
        if (c.closed() && !pts.empty())
            pts.push_back(pts.front());
        const cv::Point* p = pts.data();
        const int n = (int)pts.size();
        cv::polylines(rgb, &p, &n, 1, false, green, 1, cv::LINE_AA, 4);
    }
}

} // namespace

cv::Mat toGray8(const cv::Mat& src)
{
    if (src.empty())
        return cv::Mat();
    if (src.type() == CV_8UC1)
        return src.clone();

    cv::Mat f;
    src.convertTo(f, CV_32F);
    f = f.reshape(1);
    cv::patchNaNs(f, 0.0f);

    const size_t total = f.total();
    const size_t stride = std::max<size_t>(1, total / 200000);
    std::vector<float> samples;
    samples.reserve(total / stride + 1);
    for (size_t i = 0; i < total; i += stride)
        samples.push_back(f.at<float>((int)i));
    if (samples.empty())
        return cv::Mat(src.rows, src.cols, CV_8U, cv::Scalar(0));

    const size_t loIdx = (size_t)(samples.size() * 0.005);
    const size_t hiIdx =
        std::min(samples.size() - 1, (size_t)(samples.size() * 0.995));
    std::nth_element(samples.begin(), samples.begin() + loIdx, samples.end());
    const float lo = samples[loIdx];
    std::nth_element(samples.begin(), samples.begin() + hiIdx, samples.end());
    const float hi = samples[hiIdx];

    const float scale = (hi > lo) ? (255.0f / (hi - lo)) : 0.0f;
    cv::Mat out8;
    if (scale == 0.0f)
    {
        const int v = (int)std::lround(std::min(255.0f, std::max(0.0f, lo)));
        out8 = cv::Mat(src.rows, src.cols, CV_8U, cv::Scalar(v));
    }
    else
    {
        f = (f - lo) * scale;
        f = cv::max(f, 0.0f);
        f = cv::min(f, 255.0f);
        f.convertTo(out8, CV_8U);
    }
    return out8.reshape(1, src.rows);
}

cv::Mat toBgr(const cv::Mat& src)
{
    const cv::Mat g = toGray8(src);
    cv::Mat bgr;
    if (g.empty())
        return bgr;
    cv::cvtColor(g, bgr, cv::COLOR_GRAY2BGR);
    return bgr;
}

cv::Mat drawOverlay(const cv::Mat& baseBgr,
                    const std::vector<hv::Region>& regions,
                    const std::vector<hv::XldCont>& contours)
{
    cv::Mat out = baseBgr.clone();
    if (out.empty())
        return out;
    if (!regions.empty())
    {
        cv::Mat overlay = cv::Mat::zeros(out.size(), CV_8UC3);
        cv::Mat mask = cv::Mat::zeros(out.size(), CV_8U);
        drawRegions(overlay, mask, regions, false);
        cv::Mat blended;
        cv::addWeighted(out, 0.55, overlay, 0.45, 0.0, blended);
        blended.copyTo(out, mask);
    }
    if (!contours.empty())
        drawContours(out, contours);
    return out;
}

cv::Mat regionLabelImage(const std::vector<hv::Region>& regions, int width,
                         int height)
{
    cv::Mat out = cv::Mat::zeros(height, width, CV_8UC3);
    cv::Mat dummy;
    drawRegions(out, dummy, regions, true);
    return out;
}

std::string contoursCsv(const std::vector<hv::XldCont>& contours)
{
    std::ostringstream os;
    os << "chain,point,row,col\n";
    os.setf(std::ios::fixed);
    os.precision(6);
    for (size_t i = 0; i < contours.size(); ++i)
        for (size_t k = 0; k < contours[i].size(); ++k)
            os << i << "," << k << "," << contours[i].y(k) << ","
               << contours[i].x(k) << "\n";
    return os.str();
}

std::string resultText(const std::string& opId,
                       const std::map<std::string, std::string>& params,
                       const OpOutput& out, int width, int height)
{
    std::ostringstream os;
    os << "op = " << opId << "\n";
    os << "image = " << width << " x " << height << "\n";
    if (!params.empty())
    {
        os << "params =";
        for (const auto& kv : params)
            os << " " << kv.first << "=" << kv.second;
        os << "\n";
    }
    os << "ok = " << (out.ok ? "true" : "false") << "\n";
    if (!out.ok)
        os << "error = " << out.error << "\n";
    if (out.ok)
    {
        os << "elapsed_ms = " << out.ms << "\n";
        os << out.text;
        if (!out.text.empty() && out.text.back() != '\n')
            os << "\n";
    }
    return os.str();
}

} // namespace vops
