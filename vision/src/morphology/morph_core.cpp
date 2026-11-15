#include "morph_core.h"

#include <opencv2/core.hpp>

#include <algorithm>
#include <cctype>
#include <cstdint>
#include <stdexcept>

namespace halcon_morph {

bool parseOp(const std::string& raw, Op& op)
{
    std::string name;
    name.reserve(raw.size());
    for (char c : raw)
        name.push_back((char)std::tolower((unsigned char)c));
    // 同时接受 HALCON 风格的空格/下划线写法。
    std::replace(name.begin(), name.end(), '-', '_');

    if (name == "erosion_circle") { op = Op::ErosionCircle; return true; }
    if (name == "dilation_circle") { op = Op::DilationCircle; return true; }
    if (name == "opening_circle") { op = Op::OpeningCircle; return true; }
    if (name == "closing_circle") { op = Op::ClosingCircle; return true; }
    if (name == "erosion_rectangle1") { op = Op::ErosionRectangle1; return true; }
    if (name == "dilation_rectangle1") { op = Op::DilationRectangle1; return true; }
    if (name == "opening_rectangle1") { op = Op::OpeningRectangle1; return true; }
    if (name == "closing_rectangle1") { op = Op::ClosingRectangle1; return true; }
    if (name == "thinning" || name == "skeleton") { op = Op::Thinning; return true; }
    return false;
}

const char* opName(Op op)
{
    switch (op)
    {
    case Op::ErosionCircle: return "erosion_circle";
    case Op::DilationCircle: return "dilation_circle";
    case Op::OpeningCircle: return "opening_circle";
    case Op::ClosingCircle: return "closing_circle";
    case Op::ErosionRectangle1: return "erosion_rectangle1";
    case Op::DilationRectangle1: return "dilation_rectangle1";
    case Op::OpeningRectangle1: return "opening_rectangle1";
    case Op::ClosingRectangle1: return "closing_rectangle1";
    case Op::Thinning: return "thinning";
    }
    return "unknown";
}

bool isCircleOp(Op op)
{
    return op == Op::ErosionCircle || op == Op::DilationCircle ||
           op == Op::OpeningCircle || op == Op::ClosingCircle;
}

bool isRectangleOp(Op op)
{
    return op == Op::ErosionRectangle1 || op == Op::DilationRectangle1 ||
           op == Op::OpeningRectangle1 || op == Op::ClosingRectangle1;
}

Region thresholdRegion(const cv::Mat& gray, double low, double high, bool invert)
{
    Region out;
    if (gray.empty())
        return out;
    if (gray.channels() != 1)
        throw std::invalid_argument("thresholdRegion: need a single-channel image");

    const int H = gray.rows, W = gray.cols;
    auto inside = [&](double g) {
        const bool in = (g >= low && g <= high);
        return invert ? !in : in;
    };

    for (int r = 0; r < H; ++r)
    {
        int c = 0;
        if (gray.depth() == CV_8U)
        {
            const uint8_t* p = gray.ptr<uint8_t>(r);
            while (c < W)
            {
                while (c < W && !inside((double)p[c])) ++c;
                if (c >= W) break;
                const int cb = c;
                while (c < W && inside((double)p[c])) ++c;
                out.runs.push_back(match::regionMorph::Run{r, cb, c - 1});
            }
        }
        else if (gray.depth() == CV_16U)
        {
            const uint16_t* p = gray.ptr<uint16_t>(r);
            while (c < W)
            {
                while (c < W && !inside((double)p[c])) ++c;
                if (c >= W) break;
                const int cb = c;
                while (c < W && inside((double)p[c])) ++c;
                out.runs.push_back(match::regionMorph::Run{r, cb, c - 1});
            }
        }
        else if (gray.depth() == CV_32F)
        {
            const float* p = gray.ptr<float>(r);
            while (c < W)
            {
                while (c < W && !inside((double)p[c])) ++c;
                if (c >= W) break;
                const int cb = c;
                while (c < W && inside((double)p[c])) ++c;
                out.runs.push_back(match::regionMorph::Run{r, cb, c - 1});
            }
        }
        else
        {
            throw std::invalid_argument(
                "thresholdRegion: need CV_8U / CV_16U / CV_32F");
        }
    }
    return out;
}

Region maskRegion(const cv::Mat& mask)
{
    if (mask.empty())
        return Region();
    cv::Mat gray;
    if (mask.channels() > 1)
        cv::extractChannel(mask, gray, 0);
    else
        gray = mask;

    cv::Mat bin;
    cv::compare(gray, 0, bin, cv::CMP_NE);
    return match::regionMorph::FromMask(bin.ptr<uint8_t>(), bin.cols, bin.rows);
}

Region applyOp(const Region& in, Op op, const Params& p)
{
    using namespace match::regionMorph;
    switch (op)
    {
    case Op::ErosionCircle:
        return ErosionCircle(in, p.radius, p.regionOpt);
    case Op::DilationCircle:
        return DilationCircle(in, p.radius, p.regionOpt);
    case Op::OpeningCircle:
        return OpeningCircle(in, p.radius, p.regionOpt);
    case Op::ClosingCircle:
        return ClosingCircle(in, p.radius, p.regionOpt);
    case Op::ErosionRectangle1:
        return ErosionRectangle1(in, p.width, p.height, p.regionOpt);
    case Op::DilationRectangle1:
        return DilationRectangle1(in, p.width, p.height, p.regionOpt);
    case Op::OpeningRectangle1:
        return OpeningRectangle1(in, p.width, p.height, p.regionOpt);
    case Op::ClosingRectangle1:
        return ClosingRectangle1(in, p.width, p.height, p.regionOpt);
    case Op::Thinning:
        return Thinning(in);
    }
    return Region();
}

RegionStats computeStats(const Region& r)
{
    RegionStats s;
    s.area = r.area();
    s.runs = r.runs.size();
    if (r.runs.empty())
        return s;
    s.row1 = s.row2 = r.runs.front().x;
    s.col1 = s.col2 = r.runs.front().y;
    for (const auto& run : r.runs)
    {
        s.row1 = std::min(s.row1, run.x);
        s.row2 = std::max(s.row2, run.x);
        s.col1 = std::min(s.col1, run.y);
        s.col2 = std::max(s.col2, run.z);
    }
    return s;
}

} // namespace halcon_morph
