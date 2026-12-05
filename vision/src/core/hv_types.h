// hv::Region / Image / XldCont / ImageTuple
//
// 视觉库的基础数据结构，设计目标：
//   · Region：HALCON XL 兼容的 12 B packed 游程 + bbox/矩形缓存 + 封装不变量；
//   · Image：cv::Mat 作为单通道 continuous 像素平面，外层保留 PixelType；
//   · XldCont：SoA 的 x[]/y[] float 数组 + 逐点/全局属性表；
//   · ImageTuple：domain + 多通道共享（对应 HALCON HObject 元组）。
//
// 坐标约定：
//   · Region 坐标是 int32，范围 [-2^30, 2^30-1]，与 HALCON XL 的
//     MAX_FORMAT=1,073,741,824 对齐；越界抛 std::out_of_range。
//   · 游程 {row, cb, ce} 为闭区间；Region 对外保证按 (row, cb) 升序、
//     同行相邻/重叠段已合并（const 方法可能惰性 normalize，非线程安全）。
//
// 错误处理：参数非法抛 std::invalid_argument / std::out_of_range；
// 不使用 HALCON 的 2/5xxx 返回码。
#pragma once

#include <opencv2/core.hpp>

#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <memory>
#include <string>
#include <vector>

namespace hv {

constexpr int kMaxDim = 1073741824;     // 2^30，HALCON XL MAX_FORMAT
constexpr int32_t kMinCoord = -kMaxDim; // int32 坐标下限
constexpr int32_t kMaxCoord = kMaxDim - 1; // int32 坐标上限

// ================================================================ Region

/// 12 B 游程：row 行，[cb, ce] 闭区间列（HALCON XL 的 int32 三元组）。
struct Run
{
    int32_t row = 0;
    int32_t cb = 0;
    int32_t ce = -1;

    Run() = default;
    Run(int r, int b, int e); // 越界/空段抛异常

    int64_t length() const noexcept
    {
        return int64_t(ce) - int64_t(cb) + 1;
    }
    bool empty() const noexcept { return ce < cb; }
    bool operator==(const Run& o) const noexcept
    {
        return row == o.row && cb == o.cb && ce == o.ce;
    }
    bool operator!=(const Run& o) const noexcept { return !(*this == o); }
};

static_assert(sizeof(Run) == 12,
              "Run must stay 12 bytes (HALCON XL int32 triple)");

struct BBox
{
    int32_t row1 = 0;
    int32_t col1 = 0;
    int32_t row2 = -1;
    int32_t col2 = -1;

    bool empty() const noexcept { return row1 > row2 || col1 > col2; }
    int64_t height() const noexcept
    {
        return empty() ? 0 : int64_t(row2) - int64_t(row1) + 1;
    }
    int64_t width() const noexcept
    {
        return empty() ? 0 : int64_t(col2) - int64_t(col1) + 1;
    }
    int64_t area() const noexcept { return height() * width(); }
};

/// 游程编码 region。对外只读 runs()，通过 addRun/fromMask/rectangle 构造。
class Region
{
public:
    Region() = default;
    /// 从游程构造；assumeNormalized=true 表示调用方保证已排序且合并。
    explicit Region(std::vector<Run> runs, bool assumeNormalized = false);

    static Region rectangle(int row1, int col1, int row2, int col2);

    /// mask 非 0 为前景；CV_8U 单通道。
    static Region fromMask(const cv::Mat& mask);
    static Region fromMask(const uint8_t* data, int width, int height,
                           size_t stride = 0);

    // ---- 构造/修改（保持 O(1) 追加；乱序时惰性 normalize）
    Region& addRun(int row, int cb, int ce);
    Region& addRuns(const Run* runs, size_t count);
    Region& addRuns(std::initializer_list<Run> runs);
    void reserve(size_t n);
    void clear();
    void normalize();
    bool isNormalized() const noexcept { return normalized_; }

    // ---- 查询（const 方法可能惰性 normalize）
    bool empty() const noexcept
    {
        return runs_.empty() && !complement_;
    }
    size_t runCount() const;                 // 归一化后的游程数
    const std::vector<Run>& runs() const;    // 保证已归一化
    const Run* data() const;                 // 同上
    BBox bbox() const;
    /// 坐标跨度超过 cv::Rect 的 int 范围时抛 std::overflow_error。
    cv::Rect bboxRect() const;
    int64_t width() const { return bbox().width(); }
    int64_t height() const { return bbox().height(); }
    int64_t area() const;
    bool isRectangle() const;
    bool contains(int row, int col) const;

    /// HALCON RL 头部的“补集”标志（offset +0 = 1）。置位时 runs_ 表示
    /// 被排除的像素；只有 complement/intersection/difference/
    /// symm_difference/union1/union2 会解释它。area() 按 HALCON 返回负值。
    bool isComplement() const noexcept { return complement_; }
    void setComplement(bool v) noexcept { complement_ = v; }

    /// HALCON 的“凸原始 region”标志：gen_circle/gen_ellipse/
    /// gen_rectangle1/gen_rectangle2 创建的 region 带此标志，HRLConvex
    /// 对它们直接返回输入（不再做凸包栅格化）。addRun/fromMask 不设置。
    bool convexPrimitive() const noexcept { return convexPrimitive_; }
    void setConvexPrimitive(bool v) noexcept { convexPrimitive_ = v; }

    // ---- 变换
    Region clipped(int width, int height) const; // 裁剪到 [0,w-1]×[0,h-1]
    void clip(int width, int height);
    Region translated(int dr, int dc) const;
    void translate(int dr, int dc);

    // ---- 与 OpenCV 互转
    cv::Mat toMask(int width, int height, uint8_t value = 255) const;

    bool operator==(const Region& o) const;
    bool operator!=(const Region& o) const { return !(*this == o); }

private:
    mutable std::vector<Run> runs_; // mutable：const 方法可惰性 normalize
    mutable bool normalized_ = true;
    mutable bool bboxValid_ = false;
    mutable BBox bbox_;
    mutable int64_t areaCache_ = -1;
    mutable int8_t rectCache_ = -1; // -1 unknown, 0 no, 1 yes
    bool convexPrimitive_ = false;
    bool complement_ = false;

    void invalidateCaches() const noexcept;
    void ensureNormalized() const;
    void ensureBBox() const;
};

// ================================================================ Image

/// HALCON 图像类型码（与 HImageName2Type 一致）。
enum class PixelType : int32_t
{
    Byte = 1,
    Int4 = 2,
    Float = 4,
    Direction = 8,
    Cyclic = 16,
    Int1 = 32,
    Complex = 128,
    Int2 = 512,
    UInt2 = 1024,
    VectorField = 2048,
    Int8 = 4096,
};

const char* pixelTypeName(PixelType type) noexcept;
int pixelTypeBytes(PixelType type) noexcept; // 字节/像素；未知返回 0
int pixelTypeCvType(PixelType type) noexcept; // plane0 的 CV type；-1 表示特殊/不支持

/// 单通道图像（Complex 用 CV_32FC2，VectorField 用两个 CV_32F 平面）。
/// 注：Image::create 首次调用会安装 hv 的输出缓冲池（见 buffer_pool.h；
/// 环境变量 HV_NO_BUFFER_POOL=1 可关闭）。
/// 不变量：plane0 非空时 isContinuous()；plane1 仅 VectorField 使用。
class Image
{
public:
    Image() = default;

    static Image create(PixelType type, int width, int height,
                        bool zeroInit = true);

    /// 从 cv::Mat 推断类型：CV_8U→Byte、CV_8S→Int1、CV_16S→Int2、
    /// CV_16U→UInt2、CV_32S→Int4、CV_32F→Float、CV_32FC2→Complex。
    /// 非连续 Mat 会被 clone（保证线性索引）。
    static Image fromMat(const cv::Mat& mat);

    /// 指定类型；若 Mat 的存储类型不匹配，简单数值类型会做 convertTo。
    static Image fromMat(const cv::Mat& mat, PixelType type);

    /// 直接接管/共享 Mat（要求 continuous；不 clone）。Complex 要求 CV_32FC2。
    static Image wrap(cv::Mat mat, PixelType type);

    /// VectorField：两个同尺寸 CV_32F 平面（row/col 分量）。
    static Image fromPlanes(const cv::Mat& plane0, const cv::Mat& plane1);

    bool empty() const noexcept { return plane0_.empty(); }
    PixelType type() const noexcept { return type_; }
    int width() const noexcept { return plane0_.cols; }
    int height() const noexcept { return plane0_.rows; }
    int channels() const noexcept { return plane0_.channels(); }
    int bytesPerPixel() const noexcept { return pixelTypeBytes(type_); }
    size_t pixelCount() const noexcept
    {
        return size_t(width()) * size_t(height());
    }

    bool isComplex() const noexcept { return type_ == PixelType::Complex; }
    bool isVectorField() const noexcept { return type_ == PixelType::VectorField; }

    cv::Mat& plane0() noexcept { return plane0_; }
    const cv::Mat& plane0() const noexcept { return plane0_; }
    cv::Mat& plane1() noexcept { return plane1_; }
    const cv::Mat& plane1() const noexcept { return plane1_; }
    cv::Mat& data() noexcept { return plane0_; }
    const cv::Mat& data() const noexcept { return plane0_; }

    uint8_t* rowPtr(int r) { return plane0_.ptr<uint8_t>(r); }
    const uint8_t* rowPtr(int r) const { return plane0_.ptr<uint8_t>(r); }
    template <typename T>
    T* rowPtr(int r) { return plane0_.ptr<T>(r); }
    template <typename T>
    const T* rowPtr(int r) const { return plane0_.ptr<T>(r); }

    Image clone() const;
    /// 简单数值类型之间转换（Byte/Int1/Int2/UInt2/Int4/Float/Direction/Cyclic）。
    /// Complex/VectorField/Int8 抛 std::invalid_argument。
    Image convert(PixelType dst) const;

    void fill(double value);
    void setZero();

    int64_t timestamp() const noexcept { return timestamp_; }
    void setTimestamp(int64_t t) noexcept { timestamp_ = t; }

private:
    PixelType type_ = PixelType::Byte;
    cv::Mat plane0_;
    cv::Mat plane1_; // 仅 VectorField
    int64_t timestamp_ = 0;
};

// ================================================================ XldCont

/// XLD 轮廓：x/y 分开存 float（SoA），支持逐点属性与全局属性。
class XldCont
{
public:
    struct PointAttrib
    {
        std::string name;
        std::vector<float> values; // size == pointCount()
    };
    struct GlobalAttrib
    {
        std::string name;
        std::vector<double> values;
    };

    XldCont() = default;
    XldCont(std::vector<float> x, std::vector<float> y, bool closed = false);
    explicit XldCont(const std::vector<cv::Point2f>& points, bool closed = false);
    static XldCont fromArrays(const float* x, const float* y, size_t n,
                              bool closed = false);

    /// 支持 Nx2 CV_32F/CV_64F，或 Nx1 CV_32FC2/CV_64FC2。
    static XldCont fromMat(const cv::Mat& points, bool closed = false);

    bool empty() const noexcept { return x_.empty(); }
    size_t size() const noexcept { return x_.size(); }
    void reserve(size_t n);
    void clear();

    void push_back(float x, float y);
    void push_back(const cv::Point2f& p) { push_back(p.x, p.y); }
    void append(const XldCont& other);

    float x(size_t i) const { return x_[i]; }
    float y(size_t i) const { return y_[i]; }
    cv::Point2f point(size_t i) const { return {x_[i], y_[i]}; }
    float* xData() noexcept { return x_.data(); }
    float* yData() noexcept { return y_.data(); }
    const float* xData() const noexcept { return x_.data(); }
    const float* yData() const noexcept { return y_.data(); }

    bool closed() const noexcept { return closed_; }
    void setClosed(bool c) noexcept { closed_ = c; }
    int state() const noexcept { return state_; } // HALCON XLD +24 兼容
    void setState(int s) noexcept { state_ = s; }

    double length() const;          // 闭合时含末点→首点
    double area() const;            // 按闭合多边形 shoelace；n<3 返回 0
    cv::Rect2f bounds() const;
    std::vector<cv::Point2f> toPoints() const;

    /// 2×3 仿射：[a b tx; c d ty]。
    void transform(const cv::Matx23f& m);
    void translate(float dx, float dy);
    void scale(float sx, float sy);

    cv::Mat toMat() const;          // Nx2 CV_32F（拷贝）
    cv::Mat toMatC2() const;        // Nx1 CV_32FC2（拷贝）

    // ---- 属性表
    void setPointAttrib(std::string name, std::vector<float> values);
    const std::vector<float>* pointAttrib(const std::string& name) const;
    std::vector<float>* pointAttrib(const std::string& name);
    const std::vector<PointAttrib>& pointAttribs() const noexcept
    {
        return pointAttrib_;
    }
    bool removePointAttrib(const std::string& name);

    void setGlobalAttrib(std::string name, std::vector<double> values);
    const std::vector<double>* globalAttrib(const std::string& name) const;
    std::vector<double>* globalAttrib(const std::string& name);
    const std::vector<GlobalAttrib>& globalAttribs() const noexcept
    {
        return globalAttrib_;
    }
    bool removeGlobalAttrib(const std::string& name);

    bool operator==(const XldCont& o) const;
    bool operator!=(const XldCont& o) const { return !(*this == o); }

private:
    std::vector<float> x_, y_;
    bool closed_ = false;
    int state_ = 0;
    std::vector<PointAttrib> pointAttrib_;
    std::vector<GlobalAttrib> globalAttrib_;
};

// ================================================================ ImageTuple

/// 多通道图像 + 共享 domain（对应 HALCON HObject 元组）。
class ImageTuple
{
public:
    ImageTuple() = default;
    explicit ImageTuple(std::shared_ptr<Region> domain);

    static ImageTuple fromImage(Image image, bool fullDomain = true);

    void addChannel(Image image);
    void addChannel(std::shared_ptr<Image> image);

    int channelCount() const noexcept { return int(channels_.size()); }
    bool empty() const noexcept { return channels_.empty(); }
    Image& channel(int i);
    const Image& channel(int i) const;
    const std::vector<std::shared_ptr<Image>>& channels() const noexcept
    {
        return channels_;
    }

    bool hasDomain() const noexcept { return domain_ != nullptr; }
    const Region& domain() const;       // 无 domain 时抛 std::logic_error
    std::shared_ptr<Region> domainPtr() const noexcept { return domain_; }
    void setDomain(Region region);
    void clearDomain() noexcept { domain_.reset(); }
    /// 无 domain 时返回整幅图矩形；空 tuple 返回空 Region。
    Region effectiveDomain() const;

    int width() const noexcept;
    int height() const noexcept;
    void clear();

private:
    std::shared_ptr<Region> domain_;
    std::vector<std::shared_ptr<Image>> channels_;
};

} // namespace hv
