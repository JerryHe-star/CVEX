#include "hv_types.h"
#include "buffer_pool.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <stdexcept>
#include <utility>

#if defined(_M_X64) || defined(__SSE2__)
#include <emmintrin.h>
#include <intrin.h>
#endif

namespace hv {
namespace {

// 一行里“0->1”跳变的个数（即游程起点数）。4MP 随机掩膜有百万级游程，
// 标量逐字节扫描的分支预测成本很高；这里用 SSE2 每 16 字节算出前景
// 位图，再用 starts = fg & ~((fg<<1)|prev) 一次得到 16 个跳变位并计数。
size_t countRunStarts(const uint8_t* p, int width)
{
    size_t count = 0;
    int c = 0;
    int prevFg = 0;
#if defined(_M_X64) || defined(__SSE2__)
    const __m128i zero = _mm_setzero_si128();
    for (; c + 16 <= width; c += 16)
    {
        const __m128i v = _mm_loadu_si128((const __m128i*)(p + c));
        const unsigned fg =
            unsigned(~_mm_movemask_epi8(_mm_cmpeq_epi8(v, zero))) & 0xFFFFu;
        const unsigned starts =
            fg & ~(((fg << 1) | unsigned(prevFg)) & 0xFFFFu) & 0xFFFFu;
        prevFg = int((fg >> 15) & 1u);
        unsigned x = starts;
        x = x - ((x >> 1) & 0x5555u);
        x = (x & 0x3333u) + ((x >> 2) & 0x3333u);
        x = (x + (x >> 4)) & 0x0F0Fu;
        count += size_t((x + (x >> 8)) & 0x1Fu);
    }
#endif
    for (; c < width; ++c)
    {
        const int fg = p[c] != 0;
        if (fg && !prevFg)
            ++count;
        prevFg = fg;
    }
    return count;
}

int32_t checkedCoord(int v, const char* what)
{
    if (v < kMinCoord || v > kMaxCoord)
        throw std::out_of_range(std::string("hv: ") + what +
                                " out of HALCON XL coordinate range");
    return static_cast<int32_t>(v);
}

void checkDim(int w, int h, const char* what)
{
    if (w <= 0 || h <= 0)
        throw std::invalid_argument(std::string("hv: ") + what +
                                    " needs positive width/height");
    if (w > kMaxDim || h > kMaxDim)
        throw std::out_of_range(std::string("hv: ") + what +
                                " exceeds HALCON XL MAX_FORMAT");
}

void checkMaskDim(int w, int h, const char* what)
{
    if (w < 0 || h < 0)
        throw std::invalid_argument(std::string("hv: ") + what +
                                    " has negative size");
    if (w > kMaxDim || h > kMaxDim)
        throw std::out_of_range(std::string("hv: ") + what +
                                " exceeds HALCON XL MAX_FORMAT");
}

} // namespace

// ================================================================ Run

Run::Run(int r, int b, int e)
    : row(checkedCoord(r, "row")),
      cb(checkedCoord(b, "cb")),
      ce(checkedCoord(e, "ce"))
{
    if (ce < cb)
        throw std::invalid_argument("hv: Run requires ce >= cb");
}

// ================================================================ Region

Region::Region(std::vector<Run> runs, bool assumeNormalized)
    : runs_(std::move(runs))
{
    for (const Run& r : runs_)
        if (r.ce < r.cb)
            throw std::invalid_argument("hv: Region contains an empty run");
    normalized_ = assumeNormalized;
    if (!normalized_)
        normalize();
    else
        invalidateCaches();
}

Region Region::rectangle(int row1, int col1, int row2, int col2)
{
    if (row2 < row1)
        std::swap(row1, row2);
    if (col2 < col1)
        std::swap(col1, col2);
    const int32_t r1 = checkedCoord(row1, "row1");
    const int32_t c1 = checkedCoord(col1, "col1");
    const int32_t r2 = checkedCoord(row2, "row2");
    const int32_t c2 = checkedCoord(col2, "col2");
    Region out;
    if (r1 > r2 || c1 > c2)
        return out;
    out.runs_.reserve(size_t(int64_t(r2) - int64_t(r1) + 1));
    for (int64_t r = r1; r <= r2; ++r)
        out.addRun(int(r), c1, c2);
    out.convexPrimitive_ = true; // gen_rectangle1 的凸标志
    return out;
}

Region Region::fromMask(const cv::Mat& mask)
{
    if (mask.empty())
        return Region();
    if (mask.type() != CV_8U)
        throw std::invalid_argument("hv: Region::fromMask needs CV_8U mask");
    checkMaskDim(mask.cols, mask.rows, "fromMask");
    if (mask.isContinuous())
        return fromMask(mask.data, mask.cols, mask.rows, size_t(mask.cols));
    cv::Mat cont = mask.clone();
    return fromMask(cont.data, cont.cols, cont.rows, size_t(cont.cols));
}

Region Region::fromMask(const uint8_t* data, int width, int height,
                        size_t stride)
{
    if (!data || width <= 0 || height <= 0)
        return Region();
    checkMaskDim(width, height, "fromMask");
    if (stride == 0)
        stride = size_t(width);

    // 两遍扫描：第一遍只数 0->1 跳变以精确 reserve，避免大掩膜在
    // vector 增长上反复搬运（4MP 随机掩膜可到百万级游程）。
    size_t total = 0;
    for (int r = 0; r < height; ++r)
        total += countRunStarts(data + size_t(r) * stride, width);

    Region out;
    out.runs_.resize(total);
    Run* dst = out.runs_.data();
    size_t n = 0;
#if defined(_M_X64) || defined(__SSE2__)
    const __m128i zero = _mm_setzero_si128();
#endif
    for (int r = 0; r < height; ++r)
    {
        const uint8_t* p = data + size_t(r) * stride;
        int openCb = -1;
        int c = 0;
#if defined(_M_X64) || defined(__SSE2__)
        // 填充遍也用 16 字节位图：比逐字节找 0->1/1->0 少一半分支。
        for (; c + 16 <= width; c += 16)
        {
            const __m128i v = _mm_loadu_si128((const __m128i*)(p + c));
            const unsigned fg =
                unsigned(~_mm_movemask_epi8(_mm_cmpeq_epi8(v, zero))) & 0xFFFFu;
            if (openCb >= 0 && !(fg & 1u))
            {
                dst[n].row = r;
                dst[n].cb = openCb;
                dst[n].ce = c - 1;
                ++n;
                openCb = -1;
            }
            if (!fg)
                continue;
            unsigned x = fg;
            while (x)
            {
                unsigned long bit = 0;
                _BitScanForward(&bit, x);
                const unsigned start = bit;
                const unsigned tail = ~x >> start;
                unsigned len = 16u - start;
                if (tail)
                {
                    unsigned long b2 = 0;
                    _BitScanForward(&b2, tail);
                    len = unsigned(b2);
                }
                const int absStart = c + int(start);
                const int absEnd = absStart + int(len) - 1;
                if (openCb < 0)
                    openCb = absStart;
                if (!(absEnd == c + 15 && c + 16 < width))
                {
                    dst[n].row = r;
                    dst[n].cb = openCb;
                    dst[n].ce = absEnd;
                    ++n;
                    openCb = -1;
                }
                x &= ~((1u << (start + len)) - 1u);
            }
        }
#endif
        for (; c < width; ++c)
        {
            if (p[c])
            {
                if (openCb < 0)
                    openCb = c;
            }
            else if (openCb >= 0)
            {
                dst[n].row = r;
                dst[n].cb = openCb;
                dst[n].ce = c - 1;
                ++n;
                openCb = -1;
            }
        }
        if (openCb >= 0)
        {
            dst[n].row = r;
            dst[n].cb = openCb;
            dst[n].ce = width - 1;
            ++n;
        }
    }
    out.runs_.resize(n);
    out.normalized_ = true;
    out.invalidateCaches();
    return out;
}

Region& Region::addRun(int row, int cb, int ce)
{
    const Run r(row, cb, ce);
    if (runs_.empty() || !normalized_)
    {
        runs_.push_back(r);
        invalidateCaches();
        return *this;
    }

    Run& last = runs_.back();
    const int lastCb = int(last.cb);
    const int lastCe = int(last.ce);
    if (r.row == last.row && int(r.cb) <= lastCe + 1 && int(r.ce) >= lastCb - 1)
    {
        if (r.cb < last.cb)
            last.cb = r.cb;
        if (r.ce > last.ce)
            last.ce = r.ce;
        invalidateCaches();
        return *this;
    }

    if (r.row < last.row || (r.row == last.row && r.cb < last.cb))
        normalized_ = false;
    runs_.push_back(r);
    invalidateCaches();
    return *this;
}

Region& Region::addRuns(const Run* runs, size_t count)
{
    if (!runs && count)
        throw std::invalid_argument("hv: addRuns got null pointer");
    reserve(runs_.size() + count);
    for (size_t i = 0; i < count; ++i)
        addRun(runs[i].row, runs[i].cb, runs[i].ce);
    return *this;
}

Region& Region::addRuns(std::initializer_list<Run> runs)
{
    return addRuns(runs.begin(), runs.size());
}

void Region::reserve(size_t n) { runs_.reserve(n); }

void Region::clear()
{
    runs_.clear();
    normalized_ = true;
    invalidateCaches();
}

void Region::normalize()
{
    if (runs_.empty())
    {
        normalized_ = true;
        invalidateCaches();
        return;
    }

    std::sort(runs_.begin(), runs_.end(), [](const Run& a, const Run& b) {
        if (a.row != b.row)
            return a.row < b.row;
        if (a.cb != b.cb)
            return a.cb < b.cb;
        return a.ce < b.ce;
    });

    std::vector<Run> out;
    out.reserve(runs_.size());
    for (const Run& r : runs_)
    {
        if (r.ce < r.cb)
            continue;
        if (!out.empty() && out.back().row == r.row &&
            int(r.cb) <= int(out.back().ce) + 1)
        {
            if (r.cb < out.back().cb)
                out.back().cb = r.cb;
            if (r.ce > out.back().ce)
                out.back().ce = r.ce;
        }
        else
        {
            out.push_back(r);
        }
    }
    runs_.swap(out);
    normalized_ = true;
    invalidateCaches();
}

void Region::invalidateCaches() const noexcept
{
    bboxValid_ = false;
    areaCache_ = -1;
    rectCache_ = -1;
}

void Region::ensureNormalized() const
{
    if (!normalized_)
        const_cast<Region*>(this)->normalize();
}

void Region::ensureBBox() const
{
    if (bboxValid_)
        return;
    ensureNormalized();
    if (runs_.empty())
    {
        bbox_ = BBox{};
    }
    else
    {
        int32_t c1 = kMaxCoord;
        int32_t c2 = kMinCoord;
        for (const Run& r : runs_)
        {
            c1 = std::min(c1, r.cb);
            c2 = std::max(c2, r.ce);
        }
        bbox_.row1 = runs_.front().row;
        bbox_.row2 = runs_.back().row;
        bbox_.col1 = c1;
        bbox_.col2 = c2;
    }
    bboxValid_ = true;
}

size_t Region::runCount() const
{
    ensureNormalized();
    return runs_.size();
}

const std::vector<Run>& Region::runs() const
{
    ensureNormalized();
    return runs_;
}

const Run* Region::data() const
{
    ensureNormalized();
    return runs_.empty() ? nullptr : runs_.data();
}

BBox Region::bbox() const
{
    ensureBBox();
    return bbox_;
}

cv::Rect Region::bboxRect() const
{
    const BBox b = bbox();
    if (b.empty())
        return cv::Rect();
    if (b.width() > INT32_MAX || b.height() > INT32_MAX)
        throw std::overflow_error(
            "hv: bbox width/height exceeds cv::Rect int range");
    return cv::Rect(int(b.col1), int(b.row1), int(b.width()), int(b.height()));
}

int64_t Region::area() const
{
    ensureBBox();
    if (areaCache_ >= 0)
        return complement_ ? -areaCache_ : areaCache_;
    int64_t a = 0;
    if (isRectangle())
    {
        a = bbox_.area();
    }
    else
    {
        for (const Run& r : runs_)
            a += r.length();
    }
    areaCache_ = a;
    return complement_ ? -a : a;
}

bool Region::isRectangle() const
{
    ensureBBox();
    if (rectCache_ >= 0)
        return rectCache_ == 1;
    if (runs_.empty() || bbox_.empty())
    {
        rectCache_ = 0;
        return false;
    }
    const int64_t h = bbox_.height();
    if (int64_t(runs_.size()) != h)
    {
        rectCache_ = 0;
        return false;
    }
    for (size_t i = 0; i < runs_.size(); ++i)
    {
        const Run& r = runs_[i];
        if (int64_t(r.row) != int64_t(bbox_.row1) + int64_t(i) ||
            r.cb != bbox_.col1 || r.ce != bbox_.col2)
        {
            rectCache_ = 0;
            return false;
        }
    }
    rectCache_ = 1;
    return true;
}

bool Region::contains(int row, int col) const
{
    ensureNormalized();
    if (runs_.empty())
        return false;
    auto it = std::lower_bound(runs_.begin(), runs_.end(), row,
                               [](const Run& r, int v) {
                                   return int(r.row) < v;
                               });
    for (; it != runs_.end() && int(it->row) == row; ++it)
        if (int(it->cb) <= col && col <= int(it->ce))
            return true;
    return false;
}

Region Region::clipped(int width, int height) const
{
    checkMaskDim(width, height, "Region::clipped");
    Region out;
    if (width == 0 || height == 0 || runs_.empty())
        return out;
    ensureNormalized();
    out.reserve(runs_.size());
    for (const Run& r : runs_)
    {
        if (r.row < 0 || int(r.row) >= height)
            continue;
        const int cb = std::max(0, int(r.cb));
        const int ce = std::min(width - 1, int(r.ce));
        if (cb <= ce)
            out.addRun(r.row, cb, ce);
    }
    return out;
}

void Region::clip(int width, int height)
{
    *this = clipped(width, height);
}

Region Region::translated(int dr, int dc) const
{
    auto shifted = [](int32_t v, int delta, const char* what) -> int {
        const int64_t s = int64_t(v) + int64_t(delta);
        if (s < kMinCoord || s > kMaxCoord)
            throw std::out_of_range(std::string("hv: translated ") + what +
                                    " out of HALCON XL coordinate range");
        return int(s);
    };
    Region out;
    out.reserve(runs_.size());
    for (const Run& r : runs_)
        out.addRun(shifted(r.row, dr, "row"), shifted(r.cb, dc, "cb"),
                   shifted(r.ce, dc, "ce"));
    return out;
}

void Region::translate(int dr, int dc)
{
    *this = translated(dr, dc);
}

cv::Mat Region::toMask(int width, int height, uint8_t value) const
{
    checkMaskDim(width, height, "Region::toMask");
    cv::Mat mask(height, width, CV_8U, cv::Scalar(0));
    if (mask.empty() || runs_.empty())
        return mask;
    ensureNormalized();
    for (const Run& r : runs_)
    {
        if (r.row < 0 || int(r.row) >= height)
            continue;
        const int cb = std::max(0, int(r.cb));
        const int ce = std::min(width - 1, int(r.ce));
        if (cb > ce)
            continue;
        std::memset(mask.ptr<uint8_t>(int(r.row)) + cb, value,
                    size_t(int64_t(ce) - int64_t(cb) + 1));
    }
    return mask;
}

bool Region::operator==(const Region& o) const
{
    ensureNormalized();
    o.ensureNormalized();
    return complement_ == o.complement_ && runs_ == o.runs_;
}

// ================================================================ Image

const char* pixelTypeName(PixelType type) noexcept
{
    switch (type)
    {
    case PixelType::Byte: return "byte";
    case PixelType::Int4: return "int4";
    case PixelType::Float: return "float";
    case PixelType::Direction: return "direction";
    case PixelType::Cyclic: return "cyclic";
    case PixelType::Int1: return "int1";
    case PixelType::Complex: return "complex";
    case PixelType::Int2: return "int2";
    case PixelType::UInt2: return "uint2";
    case PixelType::VectorField: return "vector_field";
    case PixelType::Int8: return "int8";
    }
    return "?";
}

int pixelTypeBytes(PixelType type) noexcept
{
    switch (type)
    {
    case PixelType::Byte:
    case PixelType::Int1:
    case PixelType::Direction:
    case PixelType::Cyclic:
        return 1;
    case PixelType::Int2:
    case PixelType::UInt2:
        return 2;
    case PixelType::Int4:
    case PixelType::Float:
        return 4;
    case PixelType::Complex:
    case PixelType::VectorField:
    case PixelType::Int8:
        return 8;
    }
    return 0;
}

int pixelTypeCvType(PixelType type) noexcept
{
    switch (type)
    {
    case PixelType::Byte:
    case PixelType::Direction:
    case PixelType::Cyclic:
        return CV_8U;
    case PixelType::Int1:
        return CV_8S;
    case PixelType::Int2:
        return CV_16S;
    case PixelType::UInt2:
        return CV_16U;
    case PixelType::Int4:
        return CV_32S;
    case PixelType::Float:
        return CV_32F;
    case PixelType::Complex:
        return CV_32FC2;
    case PixelType::VectorField:
    case PixelType::Int8:
        return -1;
    }
    return -1;
}

Image Image::create(PixelType type, int width, int height, bool zeroInit)
{
    checkDim(width, height, "Image::create");
    ensureImageBufferPool();
    Image img;
    img.type_ = type;
    switch (type)
    {
    case PixelType::VectorField:
        img.plane0_ = zeroInit ? cv::Mat::zeros(height, width, CV_32F)
                               : cv::Mat(height, width, CV_32F);
        img.plane1_ = zeroInit ? cv::Mat::zeros(height, width, CV_32F)
                               : cv::Mat(height, width, CV_32F);
        break;
    case PixelType::Int8:
        throw std::invalid_argument(
            "hv: PixelType::Int8 is not supported by cv::Mat");
    default:
    {
        const int cvType = pixelTypeCvType(type);
        if (cvType < 0)
            throw std::invalid_argument("hv: unsupported PixelType");
        img.plane0_ = zeroInit ? cv::Mat::zeros(height, width, cvType)
                               : cv::Mat(height, width, cvType);
        break;
    }
    }
    return img;
}

Image Image::fromMat(const cv::Mat& mat)
{
    if (mat.empty())
        return Image();
    if (mat.dims != 2)
        throw std::invalid_argument("hv: Image needs a 2-D cv::Mat");
    checkDim(mat.cols, mat.rows, "Image::fromMat");
    cv::Mat m = mat.isContinuous() ? mat : mat.clone();

    PixelType type;
    if (m.channels() == 1)
    {
        switch (m.depth())
        {
        case CV_8U: type = PixelType::Byte; break;
        case CV_8S: type = PixelType::Int1; break;
        case CV_16S: type = PixelType::Int2; break;
        case CV_16U: type = PixelType::UInt2; break;
        case CV_32S: type = PixelType::Int4; break;
        case CV_32F: type = PixelType::Float; break;
        default:
            throw std::invalid_argument(
                "hv: unsupported cv::Mat depth (no int64/float64 mapping)");
        }
    }
    else if (m.channels() == 2 && m.depth() == CV_32F)
    {
        type = PixelType::Complex;
    }
    else
    {
        throw std::invalid_argument(
            "hv: multi-channel/other Mat not supported; use ImageTuple");
    }

    Image img;
    img.type_ = type;
    img.plane0_ = std::move(m);
    return img;
}

Image Image::fromMat(const cv::Mat& mat, PixelType type)
{
    if (mat.empty())
        return Image();
    if (type == PixelType::VectorField)
        throw std::invalid_argument(
            "hv: use Image::fromPlanes for vector_field");
    if (type == PixelType::Int8)
        throw std::invalid_argument("hv: PixelType::Int8 is not supported");
    if (mat.dims != 2)
        throw std::invalid_argument("hv: Image needs a 2-D cv::Mat");
    checkDim(mat.cols, mat.rows, "Image::fromMat");

    const int want = pixelTypeCvType(type);
    if (want < 0)
        throw std::invalid_argument("hv: unsupported PixelType");

    cv::Mat m;
    if (mat.type() == want)
        m = mat.isContinuous() ? mat : mat.clone();
    else if (mat.channels() == 1)
        mat.convertTo(m, want); // 简单数值类型转换，饱和
    else
        throw std::invalid_argument(
            "hv: cannot convert this Mat to the requested PixelType");

    Image img;
    img.type_ = type;
    img.plane0_ = std::move(m);
    return img;
}

Image Image::wrap(cv::Mat mat, PixelType type)
{
    if (mat.empty())
        return Image();
    if (!mat.isContinuous())
        throw std::invalid_argument("hv: Image::wrap needs a continuous Mat");
    checkDim(mat.cols, mat.rows, "Image::wrap");
    if (type == PixelType::VectorField)
        throw std::invalid_argument("hv: use Image::fromPlanes for vector_field");
    if (type == PixelType::Int8)
        throw std::invalid_argument("hv: PixelType::Int8 is not supported");
    if (mat.type() != pixelTypeCvType(type))
        throw std::invalid_argument("hv: Mat type does not match PixelType");

    Image img;
    img.type_ = type;
    img.plane0_ = std::move(mat);
    return img;
}

Image Image::fromPlanes(const cv::Mat& plane0, const cv::Mat& plane1)
{
    if (plane0.empty() || plane1.empty())
        throw std::invalid_argument("hv: fromPlanes got empty plane");
    if (plane0.type() != CV_32F || plane1.type() != CV_32F)
        throw std::invalid_argument("hv: fromPlanes needs CV_32F planes");
    if (plane0.size() != plane1.size())
        throw std::invalid_argument("hv: fromPlanes size mismatch");
    checkDim(plane0.cols, plane0.rows, "Image::fromPlanes");

    Image img;
    img.type_ = PixelType::VectorField;
    img.plane0_ = plane0.isContinuous() ? plane0 : plane0.clone();
    img.plane1_ = plane1.isContinuous() ? plane1 : plane1.clone();
    return img;
}

Image Image::clone() const
{
    Image img;
    img.type_ = type_;
    img.timestamp_ = timestamp_;
    if (!plane0_.empty())
        img.plane0_ = plane0_.clone();
    if (!plane1_.empty())
        img.plane1_ = plane1_.clone();
    return img;
}

Image Image::convert(PixelType dst) const
{
    if (dst == type_)
        return *this;
    if (type_ == PixelType::Complex || type_ == PixelType::VectorField ||
        type_ == PixelType::Int8 || dst == PixelType::Complex ||
        dst == PixelType::VectorField || dst == PixelType::Int8)
        throw std::invalid_argument(
            "hv: convert supports only simple scalar PixelTypes");
    if (plane0_.empty())
        return Image();
    if (plane0_.channels() != 1)
        throw std::invalid_argument("hv: convert needs a single-channel image");

    const int want = pixelTypeCvType(dst);
    if (want < 0)
        throw std::invalid_argument("hv: unsupported destination PixelType");

    cv::Mat out;
    plane0_.convertTo(out, want);
    Image img;
    img.type_ = dst;
    img.plane0_ = std::move(out);
    img.timestamp_ = timestamp_;
    return img;
}

void Image::fill(double value)
{
    if (!plane0_.empty())
        plane0_.setTo(value);
    if (!plane1_.empty())
        plane1_.setTo(value);
}

void Image::setZero() { fill(0.0); }

// ================================================================ XldCont

XldCont::XldCont(std::vector<float> x, std::vector<float> y, bool closed)
    : x_(std::move(x)), y_(std::move(y)), closed_(closed)
{
    if (x_.size() != y_.size())
        throw std::invalid_argument("hv: XldCont x/y size mismatch");
}

XldCont::XldCont(const std::vector<cv::Point2f>& points, bool closed)
    : closed_(closed)
{
    x_.reserve(points.size());
    y_.reserve(points.size());
    for (const cv::Point2f& p : points)
    {
        x_.push_back(p.x);
        y_.push_back(p.y);
    }
}

XldCont XldCont::fromArrays(const float* x, const float* y, size_t n,
                            bool closed)
{
    if (n && (!x || !y))
        throw std::invalid_argument("hv: XldCont::fromArrays got null pointer");
    XldCont c;
    c.closed_ = closed;
    if (n)
    {
        c.x_.assign(x, x + n);
        c.y_.assign(y, y + n);
    }
    return c;
}

XldCont XldCont::fromMat(const cv::Mat& points, bool closed)
{
    if (points.empty())
        return XldCont();
    if (points.dims != 2)
        throw std::invalid_argument("hv: XldCont::fromMat needs a 2-D Mat");

    cv::Mat m = points;
    if (m.depth() == CV_64F)
        m.convertTo(m, CV_32F);
    if (m.depth() != CV_32F)
        throw std::invalid_argument("hv: XldCont::fromMat needs CV_32F/CV_64F");

    XldCont c;
    c.closed_ = closed;
    if (m.channels() == 1 && m.cols == 2)
    {
        c.x_.resize(size_t(m.rows));
        c.y_.resize(size_t(m.rows));
        for (int i = 0; i < m.rows; ++i)
        {
            c.x_[size_t(i)] = m.at<float>(i, 0);
            c.y_[size_t(i)] = m.at<float>(i, 1);
        }
    }
    else if (m.channels() == 2 && m.cols == 1)
    {
        c.x_.resize(size_t(m.rows));
        c.y_.resize(size_t(m.rows));
        for (int i = 0; i < m.rows; ++i)
        {
            const cv::Vec2f p = m.at<cv::Vec2f>(i, 0);
            c.x_[size_t(i)] = p[0];
            c.y_[size_t(i)] = p[1];
        }
    }
    else
    {
        throw std::invalid_argument(
            "hv: XldCont::fromMat expects Nx2 CV_32F or Nx1 CV_32FC2");
    }
    return c;
}

void XldCont::reserve(size_t n)
{
    x_.reserve(n);
    y_.reserve(n);
    for (PointAttrib& a : pointAttrib_)
        a.values.reserve(n);
}

void XldCont::clear()
{
    x_.clear();
    y_.clear();
    pointAttrib_.clear();
    globalAttrib_.clear();
    closed_ = false;
    state_ = 0;
}

void XldCont::push_back(float x, float y)
{
    x_.push_back(x);
    y_.push_back(y);
    for (PointAttrib& a : pointAttrib_)
        a.values.push_back(0.0f);
}

void XldCont::append(const XldCont& other)
{
    if (other.empty())
        return;
    const size_t oldN = size();
    x_.insert(x_.end(), other.x_.begin(), other.x_.end());
    y_.insert(y_.end(), other.y_.begin(), other.y_.end());

    for (PointAttrib& a : pointAttrib_)
    {
        const std::vector<float>* ov = other.pointAttrib(a.name);
        if (ov && ov->size() == other.size())
            a.values.insert(a.values.end(), ov->begin(), ov->end());
        else
            a.values.insert(a.values.end(), other.size(), 0.0f);
    }
    for (const PointAttrib& oa : other.pointAttrib_)
    {
        if (pointAttrib(oa.name))
            continue;
        PointAttrib a;
        a.name = oa.name;
        a.values.assign(oldN, 0.0f);
        a.values.insert(a.values.end(), oa.values.begin(), oa.values.end());
        pointAttrib_.push_back(std::move(a));
    }
    for (const GlobalAttrib& ga : other.globalAttrib_)
        if (!globalAttrib(ga.name))
            globalAttrib_.push_back(ga);
}

double XldCont::length() const
{
    if (x_.size() < 2)
        return 0.0;
    double len = 0.0;
    for (size_t i = 1; i < x_.size(); ++i)
        len += std::hypot(double(x_[i]) - x_[i - 1],
                          double(y_[i]) - y_[i - 1]);
    if (closed_)
        len += std::hypot(double(x_.front()) - x_.back(),
                          double(y_.front()) - y_.back());
    return len;
}

double XldCont::area() const
{
    if (x_.size() < 3)
        return 0.0;
    double s = 0.0;
    for (size_t i = 0; i < x_.size(); ++i)
    {
        const size_t j = (i + 1) % x_.size();
        s += double(x_[i]) * double(y_[j]) - double(x_[j]) * double(y_[i]);
    }
    return std::abs(s) * 0.5;
}

cv::Rect2f XldCont::bounds() const
{
    if (empty())
        return cv::Rect2f();
    float x0 = x_.front(), x1 = x_.front();
    float y0 = y_.front(), y1 = y_.front();
    for (size_t i = 1; i < x_.size(); ++i)
    {
        x0 = std::min(x0, x_[i]);
        x1 = std::max(x1, x_[i]);
        y0 = std::min(y0, y_[i]);
        y1 = std::max(y1, y_[i]);
    }
    return cv::Rect2f(x0, y0, x1 - x0, y1 - y0);
}

std::vector<cv::Point2f> XldCont::toPoints() const
{
    std::vector<cv::Point2f> pts;
    pts.reserve(x_.size());
    for (size_t i = 0; i < x_.size(); ++i)
        pts.emplace_back(x_[i], y_[i]);
    return pts;
}

void XldCont::transform(const cv::Matx23f& m)
{
    for (size_t i = 0; i < x_.size(); ++i)
    {
        const float x = x_[i];
        const float y = y_[i];
        x_[i] = m(0, 0) * x + m(0, 1) * y + m(0, 2);
        y_[i] = m(1, 0) * x + m(1, 1) * y + m(1, 2);
    }
}

void XldCont::translate(float dx, float dy)
{
    for (float& v : x_)
        v += dx;
    for (float& v : y_)
        v += dy;
}

void XldCont::scale(float sx, float sy)
{
    for (float& v : x_)
        v *= sx;
    for (float& v : y_)
        v *= sy;
}

cv::Mat XldCont::toMat() const
{
    cv::Mat m(int(x_.size()), 2, CV_32F);
    for (size_t i = 0; i < x_.size(); ++i)
    {
        m.at<float>(int(i), 0) = x_[i];
        m.at<float>(int(i), 1) = y_[i];
    }
    return m;
}

cv::Mat XldCont::toMatC2() const
{
    cv::Mat m(int(x_.size()), 1, CV_32FC2);
    for (size_t i = 0; i < x_.size(); ++i)
        m.at<cv::Vec2f>(int(i), 0) = cv::Vec2f(x_[i], y_[i]);
    return m;
}

void XldCont::setPointAttrib(std::string name, std::vector<float> values)
{
    if (values.size() != size())
        throw std::invalid_argument(
            "hv: point attribute length must equal point count");
    for (PointAttrib& a : pointAttrib_)
    {
        if (a.name == name)
        {
            a.values = std::move(values);
            return;
        }
    }
    pointAttrib_.push_back(PointAttrib{std::move(name), std::move(values)});
}

const std::vector<float>* XldCont::pointAttrib(const std::string& name) const
{
    for (const PointAttrib& a : pointAttrib_)
        if (a.name == name)
            return &a.values;
    return nullptr;
}

std::vector<float>* XldCont::pointAttrib(const std::string& name)
{
    for (PointAttrib& a : pointAttrib_)
        if (a.name == name)
            return &a.values;
    return nullptr;
}

bool XldCont::removePointAttrib(const std::string& name)
{
    for (auto it = pointAttrib_.begin(); it != pointAttrib_.end(); ++it)
    {
        if (it->name == name)
        {
            pointAttrib_.erase(it);
            return true;
        }
    }
    return false;
}

void XldCont::setGlobalAttrib(std::string name, std::vector<double> values)
{
    for (GlobalAttrib& a : globalAttrib_)
    {
        if (a.name == name)
        {
            a.values = std::move(values);
            return;
        }
    }
    globalAttrib_.push_back(GlobalAttrib{std::move(name), std::move(values)});
}

const std::vector<double>* XldCont::globalAttrib(const std::string& name) const
{
    for (const GlobalAttrib& a : globalAttrib_)
        if (a.name == name)
            return &a.values;
    return nullptr;
}

std::vector<double>* XldCont::globalAttrib(const std::string& name)
{
    for (GlobalAttrib& a : globalAttrib_)
        if (a.name == name)
            return &a.values;
    return nullptr;
}

bool XldCont::removeGlobalAttrib(const std::string& name)
{
    for (auto it = globalAttrib_.begin(); it != globalAttrib_.end(); ++it)
    {
        if (it->name == name)
        {
            globalAttrib_.erase(it);
            return true;
        }
    }
    return false;
}

bool XldCont::operator==(const XldCont& o) const
{
    if (x_ != o.x_ || y_ != o.y_ || closed_ != o.closed_ ||
        state_ != o.state_)
        return false;
    if (pointAttrib_.size() != o.pointAttrib_.size() ||
        globalAttrib_.size() != o.globalAttrib_.size())
        return false;
    for (size_t i = 0; i < pointAttrib_.size(); ++i)
        if (pointAttrib_[i].name != o.pointAttrib_[i].name ||
            pointAttrib_[i].values != o.pointAttrib_[i].values)
            return false;
    for (size_t i = 0; i < globalAttrib_.size(); ++i)
        if (globalAttrib_[i].name != o.globalAttrib_[i].name ||
            globalAttrib_[i].values != o.globalAttrib_[i].values)
            return false;
    return true;
}

// ================================================================ ImageTuple

ImageTuple::ImageTuple(std::shared_ptr<Region> domain)
    : domain_(std::move(domain))
{
}

ImageTuple ImageTuple::fromImage(Image image, bool fullDomain)
{
    ImageTuple t;
    const int w = image.width();
    const int h = image.height();
    t.channels_.push_back(std::make_shared<Image>(std::move(image)));
    if (fullDomain && w > 0 && h > 0)
        t.domain_ = std::make_shared<Region>(
            Region::rectangle(0, 0, h - 1, w - 1));
    return t;
}

void ImageTuple::addChannel(Image image)
{
    addChannel(std::make_shared<Image>(std::move(image)));
}

void ImageTuple::addChannel(std::shared_ptr<Image> image)
{
    if (!image)
        throw std::invalid_argument("hv: null channel");
    if (!channels_.empty())
    {
        const auto& first = *channels_.front();
        if (image->width() != first.width() ||
            image->height() != first.height())
            throw std::invalid_argument(
                "hv: all channels must have the same size");
    }
    channels_.push_back(std::move(image));
}

Image& ImageTuple::channel(int i)
{
    if (i < 0 || size_t(i) >= channels_.size())
        throw std::out_of_range("hv: channel index out of range");
    return *channels_[size_t(i)];
}

const Image& ImageTuple::channel(int i) const
{
    if (i < 0 || size_t(i) >= channels_.size())
        throw std::out_of_range("hv: channel index out of range");
    return *channels_[size_t(i)];
}

const Region& ImageTuple::domain() const
{
    if (!domain_)
        throw std::logic_error("hv: ImageTuple has no domain");
    return *domain_;
}

void ImageTuple::setDomain(Region region)
{
    domain_ = std::make_shared<Region>(std::move(region));
}

Region ImageTuple::effectiveDomain() const
{
    if (domain_)
        return *domain_;
    if (empty() || width() <= 0 || height() <= 0)
        return Region();
    return Region::rectangle(0, 0, height() - 1, width() - 1);
}

int ImageTuple::width() const noexcept
{
    return channels_.empty() ? 0 : channels_.front()->width();
}

int ImageTuple::height() const noexcept
{
    return channels_.empty() ? 0 : channels_.front()->height();
}

void ImageTuple::clear()
{
    channels_.clear();
    domain_.reset();
}

} // namespace hv
