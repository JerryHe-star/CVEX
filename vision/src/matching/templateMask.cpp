#include "templateMask.h"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cstdint>
#include <stdexcept>

namespace match {

namespace {

void writeInt(std::ofstream& f, int v)
{
    f.write(reinterpret_cast<const char*>(&v), sizeof(v));
}

int readInt(std::ifstream& f)
{
    int v = 0;
    f.read(reinterpret_cast<char*>(&v), sizeof(v));
    return v;
}

} // namespace

TemplateMask TemplateMask::fromMat(const cv::Mat& mask, int targetWidth, int targetHeight)
{
    if (mask.empty())
        throw std::invalid_argument("TemplateMask: empty mask");

    cv::Mat gray;
    if (mask.channels() == 1)
        gray = mask;
    else
        cv::cvtColor(mask, gray, cv::COLOR_BGR2GRAY);
    if (gray.depth() != CV_8U)
    {
        cv::Mat tmp;
        gray.convertTo(tmp, CV_8U);
        gray = tmp;
    }

    int w = targetWidth > 0 ? targetWidth : gray.cols;
    int h = targetHeight > 0 ? targetHeight : gray.rows;
    if (w <= 0 || h <= 0)
        throw std::invalid_argument("TemplateMask: invalid size");
    if (gray.cols != w || gray.rows != h)
        cv::resize(gray, gray, cv::Size(w, h), 0, 0, cv::INTER_NEAREST);

    TemplateMask m;
    m.width = w;
    m.height = h;
    m.rowOffset.reserve((size_t)h + 1);
    m.rowOffset.push_back(0);
    for (int r = 0; r < h; ++r)
    {
        const uchar* row = gray.ptr<uchar>(r);
        int c = 0;
        while (c < w)
        {
            while (c < w && row[c] == 0)
                ++c;
            if (c >= w)
                break;
            const int start = c;
            while (c < w && row[c] != 0)
                ++c;
            m.runs.push_back({start, c - start});
            m.area += c - start;
        }
        m.rowOffset.push_back((int)m.runs.size());
    }
    if (m.area <= 0)
        throw std::invalid_argument("TemplateMask: mask has no foreground");
    return m;
}

TemplateMask TemplateMask::fullMask(int width, int height)
{
    if (width <= 0 || height <= 0)
        throw std::invalid_argument("TemplateMask: invalid size");
    TemplateMask m;
    m.width = width;
    m.height = height;
    m.rowOffset.reserve((size_t)height + 1);
    m.rowOffset.push_back(0);
    m.runs.reserve((size_t)height);
    for (int r = 0; r < height; ++r)
    {
        m.runs.push_back({0, width});
        m.rowOffset.push_back((int)m.runs.size());
    }
    m.area = width * height;
    return m;
}

cv::Mat TemplateMask::toMat() const
{
    cv::Mat m = cv::Mat::zeros(height, width, CV_8U);
    if (m.empty())
        return m;
    for (int r = 0; r < height; ++r)
    {
        uchar* row = m.ptr<uchar>(r);
        for (int i = rowOffset[r]; i < rowOffset[r + 1]; ++i)
        {
            const MaskRun& run = runs[(size_t)i];
            if (run.start < 0 || run.length <= 0)
                continue;
            const int end = std::min(width, run.start + run.length);
            for (int c = std::max(0, run.start); c < end; ++c)
                row[c] = 255;
        }
    }
    return m;
}

TemplateMask TemplateMask::resized(int newWidth, int newHeight) const
{
    if (newWidth <= 0 || newHeight <= 0)
        throw std::invalid_argument("TemplateMask: invalid resize size");
    if (newWidth == width && newHeight == height)
        return *this;
    cv::Mat src = toMat();
    cv::Mat dst;
    cv::resize(src, dst, cv::Size(newWidth, newHeight), 0, 0, cv::INTER_NEAREST);
    return fromMat(dst, newWidth, newHeight);
}

TemplateMask TemplateMask::rotated(double angleRad) const
{
    if (empty())
        return *this;
    const cv::Point2f center((width - 1) * 0.5f, (height - 1) * 0.5f);
    const double deg = angleRad * 180.0 / 3.14159265358979323846;
    cv::Mat src = toMat();
    cv::Mat dst;
    const cv::Mat M = cv::getRotationMatrix2D(center, deg, 1.0);
    cv::warpAffine(src, dst, M, cv::Size(width, height), cv::INTER_NEAREST,
                   cv::BORDER_CONSTANT, cv::Scalar(0));
    if (cv::countNonZero(dst) == 0)
        throw std::runtime_error("TemplateMask: rotation removed all mask pixels");
    return fromMat(dst, width, height);
}

bool TemplateMask::contains(int row, int col) const
{
    if (row < 0 || row >= height || col < 0 || col >= width)
        return false;
    const int begin = rowOffset[row];
    const int end = rowOffset[row + 1];
    // runs 行内按 start 升序；数量通常很小，线性扫描即可。
    for (int i = begin; i < end; ++i)
    {
        const MaskRun& r = runs[(size_t)i];
        if (col < r.start)
            return false;
        if (col < r.start + r.length)
            return true;
    }
    return false;
}

double TemplateMask::overlapRatio(const TemplateMask& other) const
{
    if (empty() || other.empty())
        return 0.0;
    // 尺寸不同时按本 mask 的尺寸缩放，便于比较不同层的 footprint。
    TemplateMask b = (other.width == width && other.height == height)
                         ? other
                         : other.resized(width, height);
    const int64_t minArea = std::min<int64_t>(area, b.area);
    if (minArea <= 0)
        return 0.0;

    int64_t inter = 0;
    for (int r = 0; r < height; ++r)
    {
        int i = rowOffset[r], j = b.rowOffset[r];
        const int iEnd = rowOffset[r + 1], jEnd = b.rowOffset[r + 1];
        while (i < iEnd && j < jEnd)
        {
            const MaskRun& a = runs[(size_t)i];
            const MaskRun& c = b.runs[(size_t)j];
            const int a0 = a.start, a1 = a.start + a.length;
            const int c0 = c.start, c1 = c.start + c.length;
            const int lo = std::max(a0, c0);
            const int hi = std::min(a1, c1);
            if (hi > lo)
                inter += hi - lo;
            if (a1 < c1)
                ++i;
            else
                ++j;
        }
    }
    return (double)inter / (double)minArea;
}

void TemplateMask::write(std::ofstream& f) const
{
    if (width <= 0 || height <= 0 || rowOffset.empty())
    {
        // 空 mask 也写成合法结构：height=0 时 rowOffset 必须有一个 0。
        writeInt(f, 0);
        writeInt(f, 0);
        writeInt(f, 0);
        writeInt(f, 1);
        writeInt(f, 0);
        writeInt(f, 0);
        return;
    }
    writeInt(f, width);
    writeInt(f, height);
    writeInt(f, area);
    writeInt(f, (int)rowOffset.size());
    for (int v : rowOffset)
        writeInt(f, v);
    writeInt(f, (int)runs.size());
    for (const MaskRun& r : runs)
    {
        writeInt(f, r.start);
        writeInt(f, r.length);
    }
}

TemplateMask TemplateMask::read(std::ifstream& f)
{
    TemplateMask m;
    m.width = readInt(f);
    m.height = readInt(f);
    m.area = readInt(f);
    const int nRowOff = readInt(f);
    if (nRowOff < 0 || nRowOff > 100000000)
        throw std::runtime_error("TemplateMask: bad rowOffset count");
    m.rowOffset.resize((size_t)nRowOff);
    for (int& v : m.rowOffset)
        v = readInt(f);
    const int nRuns = readInt(f);
    if (nRuns < 0 || nRuns > 100000000)
        throw std::runtime_error("TemplateMask: bad run count");
    m.runs.resize((size_t)nRuns);
    for (MaskRun& r : m.runs)
    {
        r.start = readInt(f);
        r.length = readInt(f);
    }
    // 以 runs 为准重算 area，避免文件损坏时使用错误值。
    m.area = 0;
    for (const MaskRun& r : m.runs)
        if (r.length > 0)
            m.area += r.length;
    if (m.width < 0 || m.height < 0 ||
        (int)m.rowOffset.size() != m.height + 1)
        throw std::runtime_error("TemplateMask: bad mask header");
    return m;
}

} // namespace match
