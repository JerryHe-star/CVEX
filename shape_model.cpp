// Halcon 风格 shape model 算子的实现（模型注册表、训练、查找、NMS、精修调度）。

#include "shape_model_internal.h"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <algorithm>
#include <limits>
#include <map>
#include <mutex>
#include <set>

namespace match {




namespace detail {

// ---------------------------------------------------------------- 常量与开关

/// ICP 精修的接受条件（不满足则保留整像素结果）。
/// 这些常量同时也被 FindShapeModel 使用，所以放在 detail 而不是匿名命名空间。
const double kIcpMinFitness = 0.30;      ///< 内点比例下限
const double kIcpMaxShiftPx = 32.0;      ///< 参考点位移上限（像素）
const double kIcpMaxAngleRad = deg2rad(45.0);

namespace {

/// Contrast/MinContrast -> 本库阈值 的换算增益。
/// 本库比较的是平方后的 Sobel 幅值 dx^2+dy^2，Halcon 比的是 0~255 灰度域的边缘幅值；
/// 实测（7x7 高斯 + 3x3 Sobel）对 127 灰阶跳变给出 sqrt(mag) = 508，增益约 3.6。
/// 需要重新标定时只改这一处。
const double kSobelGain = 3.6;

/// Optimization -> 每层最大特征数。库的硬上限是 8191（line2Dup.cpp:1163-1167）。
const int kFeaturesAuto = 128;
const int kFeaturesNone = 256;          // "none" 表示不抽稀；本库做不到字面意义，用 256 近似
const int kFeaturesLow = 128;
const int kFeaturesMedium = 64;
const int kFeaturesHigh = 32;
const int kFeaturesMin = 8;
const int kFeaturesMax = 8191;

/// 单个模型最多烘焙多少个角度模板
const size_t kMaxTemplates = 4096;
/// CreateShapeModel 允许的最大金字塔层数
const int kMaxLevels = 5;
/// 自动层数：模板很大时才多给一层（T 每层翻倍，层数越多 padding 代价越大）
const int kAutoLevelsSmall = 2;
const int kAutoLevelsLarge = 3;
const int kAutoLevelsLargePx = 512;
/// 自动层数时要求最粗一层的模板短边不小于这个值（见 autoLevels 的说明）
const int kMinCoarsestSizePx = 20;

std::mutex g_mutex;
std::map<ShapeModelID, std::shared_ptr<Model>> g_models;
ShapeModelID g_next_id = 1;
std::set<std::string> g_warned;

} // namespace

// ---------------------------------------------------------------- 注册表

void warnOnce(const std::string& key, const std::string& message)
{
    {
        std::lock_guard<std::mutex> lock(g_mutex);
        if (!g_warned.insert(key).second)
            return;
    }
    std::cerr << "[shape_model] " << message << std::endl;
}

std::shared_ptr<Model> findModel(ShapeModelID id)
{
    std::lock_guard<std::mutex> lock(g_mutex);
    std::map<ShapeModelID, std::shared_ptr<Model>>::const_iterator it = g_models.find(id);
    if (it == g_models.end())
        throw std::invalid_argument("shape_model: invalid model handle " + std::to_string(id));
    return it->second;
}

ShapeModelID registerModel(const std::shared_ptr<Model>& model)
{
    std::lock_guard<std::mutex> lock(g_mutex);
    const ShapeModelID id = g_next_id++;
    model->id = id;
    g_models[id] = model;
    return id;
}

bool unregisterModel(ShapeModelID id)
{
    std::lock_guard<std::mutex> lock(g_mutex);
    return g_models.erase(id) > 0;
}

namespace {

// ---------------------------------------------------------------- 小工具

std::string toLowerTrimmed(std::string s)
{
    // 去首尾空白 + 转小写，用于宽松匹配 Halcon 的字符串参数
    size_t b = s.find_first_not_of(" \t\r\n");
    size_t e = s.find_last_not_of(" \t\r\n");
    s = (b == std::string::npos) ? std::string() : s.substr(b, e - b + 1);
    std::transform(s.begin(), s.end(), s.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return s;
}

/// 把图像规整成本库支持的类型（CV_8UC1 或 CV_8UC3）
cv::Mat toSupportedImage(const cv::Mat& image, const char* what)
{
    if (image.empty())
        throw std::invalid_argument(std::string("shape_model: ") + what + " is empty");

    cv::Mat img = image;
    if (img.depth() != CV_8U)
    {
        cv::Mat tmp;
        img.convertTo(tmp, CV_8U);
        img = tmp;
    }

    if (img.channels() == 1 || img.channels() == 3)
        return img;

    cv::Mat out;
    if (img.channels() == 4)
    {
        cv::cvtColor(img, out, cv::COLOR_BGRA2BGR);
        return out;
    }
    throw std::invalid_argument(std::string("shape_model: ") + what +
                                " must have 1, 3 or 4 channels");
}

void toGray(const cv::Mat& img, cv::Mat& gray)
{
    if (img.channels() == 1)
        gray = img;
    else
        cv::cvtColor(img, gray, cv::COLOR_BGR2GRAY);
}

/// 估计模板强边缘到旋转中心的最大距离（像素），用于自动角度步长。
/// 取不到时退化为半对角长。
double estimateRadiusPx(const cv::Mat& templ, const cv::Mat& mask, double weak_threshold)
{
    cv::Mat gray;
    toGray(templ, gray);

    cv::Mat blur, dx, dy;
    cv::GaussianBlur(gray, blur, cv::Size(7, 7), 0);
    cv::Sobel(blur, dx, CV_32F, 1, 0, 3);
    cv::Sobel(blur, dy, CV_32F, 0, 1, 3);

    const float threshold_sq = static_cast<float>(weak_threshold * weak_threshold);
    const double cx = gray.cols / 2.0;
    const double cy = gray.rows / 2.0;
    double max_r = 0.0;

    for (int r = 0; r < gray.rows; ++r)
    {
        const float* dx_r = dx.ptr<float>(r);
        const float* dy_r = dy.ptr<float>(r);
        const uchar* mask_r = mask.empty() ? NULL : mask.ptr<uchar>(r);
        for (int c = 0; c < gray.cols; ++c)
        {
            if (mask_r && !mask_r[c])
                continue;
            const float mag = dx_r[c] * dx_r[c] + dy_r[c] * dy_r[c];
            if (mag <= threshold_sq)
                continue;
            const double ddx = c - cx;
            const double ddy = r - cy;
            max_r = std::max(max_r, std::sqrt(ddx * ddx + ddy * ddy));
        }
    }

    if (max_r < 1.0)
        max_r = 0.5 * std::sqrt(static_cast<double>(gray.cols) * gray.cols +
                                static_cast<double>(gray.rows) * gray.rows);
    return max_r;
}

/// 自动角度步长（弧度）：保证最外边缘点旋转位移约 1 像素
double autoAngleStepRad(double radius_px)
{
    const double step = 1.0 / std::max(radius_px, 1.0);
    const double lo = deg2rad(0.25);
    const double hi = deg2rad(5.0);
    return std::min(std::max(step, lo), hi);
}

int resolveNumFeatures(const std::string& optimization)
{
    const std::string opt = toLowerTrimmed(optimization);
    int n = kFeaturesAuto;
    if (opt.empty() || opt == "auto")
        n = kFeaturesAuto;
    else if (opt == "none")
        n = kFeaturesNone;
    else if (opt == "point_reduction_low")
        n = kFeaturesLow;
    else if (opt == "point_reduction_medium")
        n = kFeaturesMedium;
    else if (opt == "point_reduction_high")
        n = kFeaturesHigh;
    else
    {
        warnOnce("optimization:" + opt,
                 "unknown Optimization \"" + optimization + "\", falling back to \"auto\"");
        n = kFeaturesAuto;
    }
    return std::min(std::max(n, kFeaturesMin), kFeaturesMax);
}

void resolveThresholds(double contrast, double min_contrast, float& strong, float& weak)
{
    strong = (contrast <= 0.0)
                 ? 60.0f
                 : static_cast<float>(std::min(std::max(kSobelGain * contrast, 1.0), 10000.0));
    weak = (min_contrast <= 0.0)
               ? 30.0f
               : static_cast<float>(std::min(std::max(kSobelGain * min_contrast, 1.0), 10000.0));

    if (weak > strong)
    {
        warnOnce("contrast:clamped",
                 "MinContrast > Contrast, weak threshold clamped to the strong one");
        weak = strong;
    }
}

/// 检查 Metric 取值；返回 true 表示调用方要求严格极性（本库做不到）
bool checkMetric(const std::string& metric)
{
    const std::string m = toLowerTrimmed(metric);
    if (m.empty() || m == "ignore_local_polarity" || m == "ignore_global_polarity")
        return false;
    if (m == "use_polarity")
    {
        warnOnce("metric:use_polarity",
                 "Metric=\"use_polarity\" is not supported: this implementation quantizes gradient "
                 "orientation modulo 180 degrees (polarity insensitive), i.e. it behaves like "
                 "\"ignore_local_polarity\". Matching will be more permissive, not stricter.");
        return true;
    }
    warnOnce("metric:other:" + m,
             "unknown Metric \"" + metric + "\", treated as \"ignore_local_polarity\"");
    return false;
}

/// 生成角度网格（度）。返回相对模板图像的旋转量列表。
std::vector<float> makeAngleGridDeg(double start_rad, double extent_rad, double step_rad,
                                    double radius_px, double& step_deg_out)
{
    double step_deg = (step_rad > 0.0) ? rad2deg(step_rad) : rad2deg(autoAngleStepRad(radius_px));
    const double start_deg = rad2deg(start_rad);
    double extent_deg = rad2deg(extent_rad);

    if (extent_deg > 360.0)
    {
        warnOnce("extent:clamped", "AngleExtent > 2*pi, clamped to a full turn");
        extent_deg = 360.0;
    }
    if (extent_deg < -360.0)
    {
        warnOnce("extent:clamped", "AngleExtent < -2*pi, clamped to a full turn");
        extent_deg = -360.0;
    }

    std::vector<float> angles;
    if (std::fabs(extent_deg) >= 360.0 - 1e-6)
    {
        // 全周：半开区间，避免首尾角度重复训练（仓库自带的 test_info.yaml 就有这个重复）
        size_t n = static_cast<size_t>(std::max(1.0, std::floor(360.0 / step_deg + 0.5)));
        if (n > kMaxTemplates)
        {
            warnOnce("angle:too_many",
                     "AngleStep too small for a full turn, clamped to " +
                         std::to_string(kMaxTemplates) + " templates");
            n = kMaxTemplates;
            step_deg = 360.0 / static_cast<double>(n);
        }
        angles.reserve(n);
        for (size_t i = 0; i < n; ++i)
            angles.push_back(static_cast<float>(start_deg + i * step_deg));
    }
    else
    {
        // 含端点：[start, start+extent]
        size_t segments = static_cast<size_t>(std::floor(std::fabs(extent_deg) / step_deg + 1e-9));
        if (segments + 1 > kMaxTemplates)
        {
            warnOnce("angle:too_many",
                     "AngleStep too small for AngleExtent, clamped to " +
                         std::to_string(kMaxTemplates) + " templates");
            segments = kMaxTemplates - 1;
            step_deg = std::fabs(extent_deg) / static_cast<double>(segments);
        }
        const double sign = (extent_deg >= 0.0) ? 1.0 : -1.0;
        angles.reserve(segments + 1);
        for (size_t i = 0; i <= segments; ++i)
            angles.push_back(static_cast<float>(start_deg + sign * i * step_deg));
    }

    step_deg_out = step_deg;
    return angles;
}

std::vector<int> makeT(int levels)
{
    std::vector<int> T(levels);
    for (int l = 0; l < levels; ++l)
        T[l] = 4 << l;
    return T;
}

int autoLevels(int width, int height)
{
    const int m = std::min(width, height);
    int levels = (m >= kAutoLevelsLargePx) ? kAutoLevelsLarge : kAutoLevelsSmall;
    // 逐层往下减，直到最粗一层的模板仍有足够尺寸。
    // 实测（合成方块/直线模板，自动 Contrast）：最粗层短边 >= 20px 时 2 层可用，
    // 小于它就只能用 1 层 —— 否则那一层选不出特征点（5x5 NMS + 强阈值之后不足 5 个），
    // addTemplate 返回 -1，建模直接失败。
    while (levels > 1 && (m >> (levels - 1)) < kMinCoarsestSizePx)
        --levels;
    return levels;
}

/// 归一化到 (-180, 180]
double normalize180(double deg)
{
    while (deg > 180.0) deg -= 360.0;
    while (deg <= -180.0) deg += 360.0;
    return deg;
}

/// angle_deg 是否落在 [start_deg, start_deg + extent_deg]（含半个步长的容差）
bool angleInRange(double angle_deg, double start_deg, double extent_deg, double tol_deg)
{
    if (std::fabs(extent_deg) >= 360.0 - 1e-6)
        return true;

    const double rel = normalize180(angle_deg - normalize180(start_deg));
    if (extent_deg >= 0.0)
        return rel >= -tol_deg && rel <= extent_deg + tol_deg;
    return rel <= tol_deg && rel >= extent_deg - tol_deg;
}

// ---------------------------------------------------------------- padding

/// 单层约束：线性内存要求 (size>>l) 能被 T[l] 整除，
/// 响应图要求每层面积能被 mipp::N<uint8_t>() 整除（SIMD 分支的 CV_Assert）。
bool dimsOk(int width, int height, const std::vector<int>& T, int used_levels)
{
    const int lanes = static_cast<int>(mipp::N<uint8_t>());
    for (int l = 0; l < used_levels; ++l)
    {
        const int wl = width >> l;
        const int hl = height >> l;
        if (wl % T[l] != 0 || hl % T[l] != 0)
            return false;
        if ((static_cast<long long>(wl) * hl) % lanes != 0)
            return false;
    }
    return true;
}

/// 在 [lo, lo+8*maxT] 内找最小的满足所有层约束的尺寸（该窗口内必有解）
int findMinDim(int lo, int other, bool is_width, const std::vector<int>& T, int used_levels)
{
    const int align = 8 * T[used_levels - 1];
    for (int d = 0; d < align; ++d)
    {
        const int cand = lo + d;
        if (is_width ? dimsOk(cand, other, T, used_levels)
                     : dimsOk(other, cand, T, used_levels))
            return cand;
    }
    return ((lo + align - 1) / align) * align;
}

struct Canvas
{
    cv::Mat image;
    int pad_left = 0;
    int pad_top = 0;
};

/// 把搜索图补齐到满足本库所有硬约束的尺寸。
///
/// 约束来源：
///   1. linearize 断言每层 rows%T==0 && cols%T==0                 (line2Dup.cpp:724)
///   2. accessLinearMemory 的 lm_index < size.width/T             (line2Dup.cpp:768-779)
///      —— 尺寸不能被 T 整除就会越界读，Release 下断言是关掉的
///   3. computeResponseMaps 的 SIMD 分支断言 (rows*cols) % mipp::N<uint8_t>() == 0
///   4. 细化阶段 max_x = size.width - tp.width - 8*T 不能小于 border = 8*T
///      （否则所有候选都被夹到同一位置，几何细化失效）
Canvas prepareCanvas(const cv::Mat& image, const std::vector<int>& T, int used_levels,
                     const std::vector<int>& maxTemplW, const std::vector<int>& maxTemplH)
{
    int needW = image.cols;
    int needH = image.rows;
    for (int l = 0; l <= used_levels - 2; ++l)
    {
        needW = std::max(needW, (maxTemplW[l] + 16 * T[l]) << l);
        needH = std::max(needH, (maxTemplH[l] + 16 * T[l]) << l);
    }

    const int width = findMinDim(needW, needH, true, T, used_levels);
    const int height = findMinDim(needH, width, false, T, used_levels);

    Canvas canvas;
    canvas.pad_left = (width - image.cols) / 2;
    canvas.pad_top = (height - image.rows) / 2;
    const int pad_right = width - image.cols - canvas.pad_left;
    const int pad_bottom = height - image.rows - canvas.pad_top;

    if (canvas.pad_left == 0 && pad_right == 0 && canvas.pad_top == 0 && pad_bottom == 0)
    {
        canvas.image = image.isContinuous() ? image : image.clone();
        return canvas;
    }

    // 用 BORDER_REPLICATE 而不是补 0：补 0 会在粘贴缝造出训练侧不存在的人工强边
    cv::copyMakeBorder(image, canvas.image, canvas.pad_top, pad_bottom,
                       canvas.pad_left, pad_right, cv::BORDER_REPLICATE);
    return canvas;
}

// ---------------------------------------------------------------- 重叠率

namespace {

double cross2d(const cv::Point2f& o, const cv::Point2f& a, const cv::Point2f& b)
{
    return static_cast<double>(a.x - o.x) * (b.y - o.y) -
           static_cast<double>(a.y - o.y) * (b.x - o.x);
}

/// 把多边形规整成一致的绕向（按有符号面积判断），裁剪算法依赖它
void normalizeWinding(std::vector<cv::Point2f>& poly)
{
    double area = 0.0;
    for (size_t i = 0; i < poly.size(); ++i)
    {
        const cv::Point2f& p = poly[i];
        const cv::Point2f& q = poly[(i + 1) % poly.size()];
        area += static_cast<double>(p.x) * q.y - static_cast<double>(q.x) * p.y;
    }
    if (area < 0.0)
        std::reverse(poly.begin(), poly.end());
}

double polygonArea(const std::vector<cv::Point2f>& poly)
{
    double area = 0.0;
    for (size_t i = 0; i < poly.size(); ++i)
    {
        const cv::Point2f& p = poly[i];
        const cv::Point2f& q = poly[(i + 1) % poly.size()];
        area += static_cast<double>(p.x) * q.y - static_cast<double>(q.x) * p.y;
    }
    return std::fabs(area) * 0.5;
}

/// Sutherland–Hodgman：用凸多边形 clip 裁剪凸多边形 subject（两个旋转矩形都是凸的）
std::vector<cv::Point2f> clipConvexPolygon(const std::vector<cv::Point2f>& subject,
                                           const std::vector<cv::Point2f>& clip)
{
    std::vector<cv::Point2f> out = subject;
    for (size_t i = 0; i < clip.size() && !out.empty(); ++i)
    {
        const cv::Point2f a = clip[i];
        const cv::Point2f b = clip[(i + 1) % clip.size()];
        const std::vector<cv::Point2f> in = out;
        out.clear();
        for (size_t j = 0; j < in.size(); ++j)
        {
            const cv::Point2f p = in[j];
            const cv::Point2f q = in[(j + 1) % in.size()];
            const double sp = cross2d(a, b, p);
            const double sq = cross2d(a, b, q);
            if (sp >= 0.0)
                out.push_back(p);
            if ((sp > 0.0 && sq < 0.0) || (sp < 0.0 && sq > 0.0))
            {
                const double t = sp / (sp - sq);
                out.push_back(cv::Point2f(static_cast<float>(p.x + t * (q.x - p.x)),
                                          static_cast<float>(p.y + t * (q.y - p.y))));
            }
        }
    }
    return out;
}

} // namespace

double rotatedOverlap(const cv::RotatedRect& a, const cv::RotatedRect& b)
{
    const double areaA = static_cast<double>(a.size.width) * a.size.height;
    const double areaB = static_cast<double>(b.size.width) * b.size.height;
    const double denom = std::min(areaA, areaB);
    if (denom <= 0.0)
        return 0.0;

    // 用 Sutherland–Hodgman 自己求交，而不是 cv::rotatedRectangleIntersection：
    // 后者对**完全重合**的两个矩形会返回"无交点"（角点落在对方边界上时，
    // 点在多边形内的判定不成立），而"两个模型报在同一位置"正是多模型查找
    // 最需要抑制的情况 —— 用它会漏掉这类重复。
    std::vector<cv::Point2f> pa(4), pb(4);
    a.points(pa.data());
    b.points(pb.data());
    normalizeWinding(pa);
    normalizeWinding(pb);

    const std::vector<cv::Point2f> inter = clipConvexPolygon(pa, pb);
    if (inter.size() < 3)
        return 0.0;
    return polygonArea(inter) / denom;
}

} // namespace
} // namespace detail

using detail::Model;
using detail::IcpScene;
using detail::IcpRefineResult;
using detail::kIcpMinFitness;
using detail::kIcpMaxShiftPx;
using detail::kIcpMaxAngleRad;

// ---------------------------------------------------------------- CreateShapeModel

void CreateShapeModel(const cv::Mat& Template,
                      int NumLevels,
                      double AngleStart,
                      double AngleExtent,
                      double AngleStep,
                      const std::string& Optimization,
                      const std::string& Metric,
                      double Contrast,
                      double MinContrast,
                      ShapeModelID* ModelID,
                      const cv::Mat& TemplateMask)
{
    using namespace detail;

    if (ModelID == NULL)
        throw std::invalid_argument("CreateShapeModel: ModelID must not be null");
    *ModelID = kInvalidModelID;

    const cv::Mat templ = toSupportedImage(Template, "Template");

    cv::Mat mask;
    if (!TemplateMask.empty())
    {
        if (TemplateMask.size() != templ.size())
            throw std::invalid_argument("CreateShapeModel: TemplateMask size must match Template");
        mask = toSupportedImage(TemplateMask, "TemplateMask");
        if (mask.channels() != 1)
            cv::cvtColor(mask, mask, cv::COLOR_BGR2GRAY);
    }

    if (NumLevels < 0)
        throw std::invalid_argument("CreateShapeModel: NumLevels must be >= 0");
    if (NumLevels > kMaxLevels)
    {
        warnOnce("levels:clamped", "NumLevels > 5 is not useful here, clamped to 5");
        NumLevels = kMaxLevels;
    }

    const bool strictPolarityRequested = checkMetric(Metric);
    (void)strictPolarityRequested;   // 只是打印警告，行为上按 ignore_local_polarity 走

    float strong = 60.0f;
    float weak = 30.0f;
    resolveThresholds(Contrast, MinContrast, strong, weak);
    const int num_features = resolveNumFeatures(Optimization);

    const int levels = (NumLevels > 0) ? NumLevels : autoLevels(templ.cols, templ.rows);
    const std::vector<int> T = makeT(levels);

    const double radius_px = estimateRadiusPx(templ, mask, weak);
    double step_deg = 1.0;
    const std::vector<float> angles_deg =
        makeAngleGridDeg(AngleStart, AngleExtent, AngleStep, radius_px, step_deg);

    std::shared_ptr<Model> model(new Model);
    model->T = T;
    model->pyramid_levels = levels;
    model->weak = weak;
    model->strong = strong;
    model->num_features = num_features;
    model->angle_step_deg = step_deg;
    // 角度表在下面按实际加入的模板逐个填（第 0 项是未旋转的基础模板）

    // 特征只在**未旋转**的模板图上提取一次，其余角度靠旋转特征得到
    // （addTemplate_rotate 是纯坐标/方向运算，不重采样）。
    //
    // 不要改成"把模板图 warpAffine 到画布上再提特征"：插值会把梯度抹平一点，
    // 而粗层经过 pyrDown + 7x7 高斯之后梯度会掉到 weak 阈值以下，
    // hysteresisGradient 的方向位图被清空 —— 实测 54x54 的模板用那种做法
    // 在粗层只有 <=4 个候选点，建模直接失败（降 Contrast 也救不回来）。
    model->train_width = templ.cols;
    model->train_height = templ.rows;

    model->detector = std::make_shared<match::shape::Detector>(num_features, T, weak, strong);

    const int first_id = model->detector->addTemplate(templ, model->class_id, mask, num_features);
    if (first_id < 0)
        throw std::runtime_error(
            "CreateShapeModel: the template yields too few features (<=4 at some level). "
            "Template is " + std::to_string(templ.cols) + "x" + std::to_string(templ.rows) +
            ", using " + std::to_string(levels) + " pyramid level(s). "
            "Try a larger template, a lower Contrast, or pass NumLevels=1.");

    // 基础模板 = 相对模板图像旋转 0 度，先记进角度表；
    // 其余角度由它旋转特征得到（每个模板的绝对角度就是它在表里的值）
    model->angles_deg.clear();
    model->angles_deg.push_back(0.0f);

    const cv::Point2f center(templ.cols / 2.0f, templ.rows / 2.0f);
    for (size_t i = 0; i < angles_deg.size(); ++i)
    {
        if (std::fabs(angles_deg[i]) < 1e-6)
            continue;   // 0 度就是基础模板本身，不用再转一份
        model->detector->addTemplate_rotate(model->class_id, first_id, angles_deg[i], center);
        model->angles_deg.push_back(angles_deg[i]);
    }

    *ModelID = registerModel(model);
}

// ---------------------------------------------------------------- Find 实现

namespace detail {

namespace {

/// MinScore 归一化：Halcon 是 0~1；沿用本仓库 0~100 习惯的调用方给个警告
double normalizeMinScore(double min_score)
{
    if (min_score > 1.0 && min_score <= 100.0)
    {
        warnOnce("minscore:percent",
                 "MinScore > 1 is interpreted as a percentage (0~100); pass 0~1 to be explicit.");
        min_score /= 100.0;
    }
    if (min_score < 0.0 || min_score > 1.0)
    {
        warnOnce("minscore:clamped", "MinScore out of [0,1], clamped");
        min_score = std::min(std::max(min_score, 0.0), 1.0);
    }
    return min_score;
}

bool resolveSubPixel(const std::string& sub_pixel)
{
    const std::string sp = toLowerTrimmed(sub_pixel);
    if (sp.empty() || sp == "none")
        return false;
    if (sp == "least_squares" || sp == "interpolation")
        return true;
    if (sp.compare(0, 15, "max_deformation") == 0)
    {
        warnOnce("subpixel:deformation",
                 "SubPixel=\"max_deformation\" is not supported, falling back to "
                 "least_squares refinement");
        return true;
    }
    warnOnce("subpixel:unknown",
             "unknown SubPixel \"" + sub_pixel + "\", treated as \"least_squares\"");
    return true;
}

void checkGreediness(double greediness)
{
    if (greediness < 0.0 || greediness > 1.0)
        warnOnce("greediness:range", "Greediness out of [0,1], ignored anyway");
    else if (greediness > 0.0)
        warnOnce("greediness:ignored",
                 "Greediness has no effect here: this implementation has no early termination, "
                 "the parameter only trades speed for recall in Halcon.");
}

struct Candidate
{
    double col = 0, row = 0;      ///< 原图坐标
    double angle_deg = 0;
    double score = 0;
    size_t model_index = 0;       ///< 在 models 里的下标
    size_t template_id = 0;
    int group = 0;                ///< 响应图分组（同一组的模型共用一份 canvas / scene）
    cv::Size box;                 ///< level-0 模板 bbox，用于重叠抑制
};

/// 收集一个模型的匹配结果并换算到原图坐标（含角度范围过滤）
void collectModelMatches(const std::shared_ptr<Model>& model, size_t model_index, int group,
                         const Canvas& canvas, const std::vector<match::shape::Match>& raw,
                         double start_deg, double extent_deg,
                         std::vector<Candidate>& candidates)
{
    const double tol_deg = 0.5 * model->angle_step_deg + 1e-9;

    std::vector<size_t> in_range;
    in_range.reserve(raw.size());
    for (size_t i = 0; i < raw.size(); ++i)
    {
        const double angle_deg = model->angles_deg[raw[i].template_id];
        if (angleInRange(angle_deg, start_deg, extent_deg, tol_deg))
            in_range.push_back(i);
    }

    const bool filter_ok = !in_range.empty();
    if (!filter_ok && !raw.empty())
    {
        warnOnce("find:angle_empty",
                 "a requested angle range does not intersect a model's angle table; "
                 "the angle filter is disabled for it in this call");
    }

    if (filter_ok)
    {
        for (size_t k = 0; k < in_range.size(); ++k)
        {
            const match::shape::Match& m = raw[in_range[k]];
            const std::vector<match::shape::Template>& tp =
                model->detector->getTemplates(model->class_id, m.template_id);
            Candidate c;
            c.col = static_cast<double>(m.x) - canvas.pad_left - tp[0].tl_x +
                    model->train_width / 2.0;
            c.row = static_cast<double>(m.y) - canvas.pad_top - tp[0].tl_y +
                    model->train_height / 2.0;
            c.angle_deg = model->angles_deg[m.template_id];
            c.score = m.similarity / 100.0;
            c.model_index = model_index;
            c.template_id = static_cast<size_t>(m.template_id);
            c.group = group;
            c.box = cv::Size(tp[0].width, tp[0].height);
            candidates.push_back(c);
        }
        return;
    }

    // 请求的角度范围与模型的角度表没有交集：退回全范围（已警告）
    for (size_t i = 0; i < raw.size(); ++i)
    {
        const match::shape::Match& m = raw[i];
        const std::vector<match::shape::Template>& tp =
            model->detector->getTemplates(model->class_id, m.template_id);
        Candidate c;
        c.col = static_cast<double>(m.x) - canvas.pad_left - tp[0].tl_x +
                model->train_width / 2.0;
        c.row = static_cast<double>(m.y) - canvas.pad_top - tp[0].tl_y +
                model->train_height / 2.0;
        c.angle_deg = model->angles_deg[m.template_id];
        c.score = m.similarity / 100.0;
        c.model_index = model_index;
        c.template_id = static_cast<size_t>(m.template_id);
        c.group = group;
        c.box = cv::Size(tp[0].width, tp[0].height);
        candidates.push_back(c);
    }
}

} // namespace

void findImpl(const cv::Mat& image,
              const std::vector<std::shared_ptr<Model>>& models,
              double angle_start_rad, double angle_extent_rad,
              double min_score_raw, int num_matches, double max_overlap,
              const std::string& sub_pixel, int num_levels, double greediness,
              std::vector<FoundInstance>& out)
{
    out.clear();
    if (models.empty())
        return;

    const double min_score = normalizeMinScore(min_score_raw);
    const bool do_subpixel = resolveSubPixel(sub_pixel);
    checkGreediness(greediness);
    const double start_deg = rad2deg(angle_start_rad);
    const double extent_deg = rad2deg(angle_extent_rad);

    // 按金字塔层数分组：只有层数相同（即 T 相同）的模型才能共用一份响应图。
    // 这决定了 find_shape_models 相对多次 find_shape_model 省下的开销 ——
    // 建响应图通常比模板匹配本身贵一个数量级。
    std::vector<int> group_of(models.size(), 0);
    std::vector<int> group_levels;
    std::vector<std::vector<size_t>> groups;
    for (size_t i = 0; i < models.size(); ++i)
    {
        const int lv = models[i]->pyramid_levels;
        size_t g = 0;
        for (; g < group_levels.size(); ++g)
            if (group_levels[g] == lv)
                break;
        if (g == group_levels.size())
        {
            group_levels.push_back(lv);
            groups.push_back(std::vector<size_t>());
        }
        groups[g].push_back(i);
        group_of[i] = static_cast<int>(g);
    }

    std::vector<Candidate> candidates;
    std::vector<Canvas> canvases(groups.size());

    for (size_t g = 0; g < groups.size(); ++g)
    {
        const int pyramid_levels = group_levels[g];
        int used_levels = (num_levels > 0) ? std::min(num_levels, pyramid_levels) : pyramid_levels;
        used_levels = std::max(used_levels, 1);

        // padding 取组内所有模型、所有模板在各层的最大值（一份 canvas 服务整组）
        std::vector<int> maxTemplW(used_levels, 0);
        std::vector<int> maxTemplH(used_levels, 0);
        for (size_t k = 0; k < groups[g].size(); ++k)
        {
            const std::shared_ptr<Model>& m = models[groups[g][k]];
            const int n = m->detector->numTemplates(m->class_id);
            for (int t = 0; t < n; ++t)
            {
                const std::vector<match::shape::Template>& tp =
                    m->detector->getTemplates(m->class_id, t);
                for (int l = 0; l < used_levels && l < static_cast<int>(tp.size()); ++l)
                {
                    maxTemplW[l] = std::max(maxTemplW[l], tp[l].width);
                    maxTemplH[l] = std::max(maxTemplH[l], tp[l].height);
                }
            }
        }

        canvases[g] = prepareCanvas(image, models[groups[g][0]]->T, used_levels,
                                    maxTemplW, maxTemplH);

        // 整组共用一份响应图
        const match::shape::Detector::Memories memories =
            models[groups[g][0]]->detector->buildMemories(canvases[g].image, cv::Mat(),
                                                          used_levels);

        for (size_t k = 0; k < groups[g].size(); ++k)
        {
            const std::shared_ptr<Model>& m = models[groups[g][k]];
            const std::vector<match::shape::Match> raw =
                m->detector->matchMemories(memories, static_cast<float>(min_score * 100.0),
                                           std::vector<std::string>(1, m->class_id));
            if (raw.empty())
                continue;
            collectModelMatches(m, groups[g][k], static_cast<int>(g), canvases[g], raw,
                                start_deg, extent_deg, candidates);
        }
    }

    if (candidates.empty())
        return;

    if (num_matches == 0 && candidates.size() > 20000)
        warnOnce("find:many",
                 "NumMatches=0 with more than 20000 candidates: overlap suppression is O(n*k)");

    // 跨模型统一按分数降序（确定性的全序，避免同样的输入给出不同结果）
    std::stable_sort(candidates.begin(), candidates.end(),
                     [](const Candidate& a, const Candidate& b) {
                         if (a.score != b.score)
                             return a.score > b.score;
                         if (a.model_index != b.model_index)
                             return a.model_index < b.model_index;
                         if (a.template_id != b.template_id)
                             return a.template_id < b.template_id;
                         if (a.col != b.col)
                             return a.col < b.col;
                         return a.row < b.row;
                     });

    // 贪心 NMS + top-k。重叠判定用旋转框，且**跨模型**生效 ——
    // 这正是 Halcon find_shape_models 的语义：两个不同模型不能在同一位置各报一个结果。
    std::vector<Candidate> kept;
    for (size_t i = 0; i < candidates.size(); ++i)
    {
        if (num_matches > 0 && static_cast<int>(kept.size()) >= num_matches)
            break;

        const Candidate& c = candidates[i];
        bool ok = true;
        if (max_overlap < 1.0)
        {
            const cv::RotatedRect rc(
                cv::Point2f(static_cast<float>(c.col), static_cast<float>(c.row)),
                cv::Size2f(static_cast<float>(c.box.width), static_cast<float>(c.box.height)),
                static_cast<float>(-c.angle_deg));
            for (size_t k = 0; k < kept.size() && ok; ++k)
            {
                const cv::RotatedRect rk(
                    cv::Point2f(static_cast<float>(kept[k].col), static_cast<float>(kept[k].row)),
                    cv::Size2f(static_cast<float>(kept[k].box.width),
                               static_cast<float>(kept[k].box.height)),
                    static_cast<float>(-kept[k].angle_deg));
                if (rotatedOverlap(rc, rk) > max_overlap)
                    ok = false;
            }
        }
        if (ok)
            kept.push_back(c);
    }

    if (kept.empty())
        return;

    // 亚像素精修：每个分组的 scene 只建一次，逐个候选求解（放在 NMS 之后，只对保留项做）
    if (do_subpixel)
    {
        std::vector<std::shared_ptr<IcpScene>> scenes(groups.size());
        for (size_t i = 0; i < kept.size(); ++i)
        {
            Candidate& c = kept[i];
            const std::shared_ptr<Model>& model = models[c.model_index];
            const Canvas& canvas = canvases[c.group];
            const std::vector<match::shape::Template>& tp =
                model->detector->getTemplates(model->class_id,
                                              static_cast<int>(c.template_id));

            // 当前整像素位姿下，模板特征在 canvas 坐标系中的位置
            const int raw_x = static_cast<int>(c.col + canvas.pad_left + tp[0].tl_x -
                                               model->train_width / 2.0 + 0.5);
            const int raw_y = static_cast<int>(c.row + canvas.pad_top + tp[0].tl_y -
                                               model->train_height / 2.0 + 0.5);
            std::vector<cv::Point2f> model_points(tp[0].features.size());
            for (size_t f = 0; f < tp[0].features.size(); ++f)
            {
                model_points[f] = cv::Point2f(static_cast<float>(tp[0].features[f].x + raw_x),
                                              static_cast<float>(tp[0].features[f].y + raw_y));
            }

            if (!scenes[c.group])
                scenes[c.group] = std::make_shared<IcpScene>(canvas.image);

            const double pivot_x = c.col + canvas.pad_left;
            const double pivot_y = c.row + canvas.pad_top;
            const IcpRefineResult r = scenes[c.group]->refine(model_points, pivot_x, pivot_y);
            if (!r.ok || r.fitness < kIcpMinFitness)
                continue;

            const double shift = std::sqrt((r.pivot_x - pivot_x) * (r.pivot_x - pivot_x) +
                                           (r.pivot_y - pivot_y) * (r.pivot_y - pivot_y));
            if (shift > kIcpMaxShiftPx || std::fabs(r.dangle_rad) > kIcpMaxAngleRad)
            {
                warnOnce("icp:rejected",
                         "ICP refinement moved the pose too far, keeping the pixel-accurate pose");
                continue;
            }

            c.col = r.pivot_x - canvas.pad_left;
            c.row = r.pivot_y - canvas.pad_top;
            c.angle_deg += rad2deg(r.dangle_rad);
        }
    }

    out.reserve(kept.size());
    for (size_t i = 0; i < kept.size(); ++i)
    {
        FoundInstance fi;
        fi.col = kept[i].col;
        fi.row = kept[i].row;
        fi.angle_deg = normalize180(kept[i].angle_deg);
        fi.score = kept[i].score;
        fi.model_index = kept[i].model_index;
        fi.template_id = kept[i].template_id;
        out.push_back(fi);
    }
}

} // namespace detail

void FindShapeModel(const cv::Mat& Image,
                    ShapeModelID ModelID,
                    double AngleStart,
                    double AngleExtent,
                    double MinScore,
                    int NumMatches,
                    double MaxOverlap,
                    const std::string& SubPixel,
                    int NumLevels,
                    double Greediness,
                    std::vector<double>* Row,
                    std::vector<double>* Column,
                    std::vector<double>* Angle,
                    std::vector<double>* Score)
{
    using namespace detail;

    if (Row == NULL || Column == NULL || Angle == NULL || Score == NULL)
        throw std::invalid_argument("FindShapeModel: output pointers must not be null");
    Row->clear();
    Column->clear();
    Angle->clear();
    Score->clear();

    if (NumMatches < 0)
        throw std::invalid_argument("FindShapeModel: NumMatches must be >= 0");

    const std::shared_ptr<Model> model = findModel(ModelID);
    const cv::Mat image = toSupportedImage(Image, "Image");

    std::vector<FoundInstance> found;
    findImpl(image, std::vector<std::shared_ptr<Model>>(1, model),
             AngleStart, AngleExtent, MinScore, NumMatches, MaxOverlap,
             SubPixel, NumLevels, Greediness, found);

    Row->reserve(found.size());
    Column->reserve(found.size());
    Angle->reserve(found.size());
    Score->reserve(found.size());
    for (size_t i = 0; i < found.size(); ++i)
    {
        Row->push_back(found[i].row);
        Column->push_back(found[i].col);
        Angle->push_back(deg2rad(found[i].angle_deg));
        Score->push_back(found[i].score);
    }
}

void FindShapeModels(const cv::Mat& Image,
                     const std::vector<ShapeModelID>& ModelIDs,
                     double AngleStart,
                     double AngleExtent,
                     double MinScore,
                     int NumMatches,
                     double MaxOverlap,
                     const std::string& SubPixel,
                     int NumLevels,
                     double Greediness,
                     std::vector<double>* Row,
                     std::vector<double>* Column,
                     std::vector<double>* Angle,
                     std::vector<double>* Score,
                     std::vector<int>* Model)
{
    using namespace detail;

    if (Row == NULL || Column == NULL || Angle == NULL || Score == NULL || Model == NULL)
        throw std::invalid_argument("FindShapeModels: output pointers must not be null");
    Row->clear();
    Column->clear();
    Angle->clear();
    Score->clear();
    Model->clear();

    if (ModelIDs.empty())
        throw std::invalid_argument("FindShapeModels: ModelIDs must not be empty");
    if (NumMatches < 0)
        throw std::invalid_argument("FindShapeModels: NumMatches must be >= 0");

    const cv::Mat image = toSupportedImage(Image, "Image");

    // 句柄 → 模型；一次调用里重复传同一个模型是允许的（各自独立上报）。
    // 注意：这里必须写全 detail::Model，因为形参 Model 遮蔽了同名类型
    std::vector<std::shared_ptr<detail::Model>> models;
    models.reserve(ModelIDs.size());
    for (size_t i = 0; i < ModelIDs.size(); ++i)
        models.push_back(findModel(ModelIDs[i]));

    std::vector<FoundInstance> found;
    findImpl(image, models, AngleStart, AngleExtent, MinScore, NumMatches, MaxOverlap,
             SubPixel, NumLevels, Greediness, found);

    Row->reserve(found.size());
    Column->reserve(found.size());
    Angle->reserve(found.size());
    Score->reserve(found.size());
    Model->reserve(found.size());
    for (size_t i = 0; i < found.size(); ++i)
    {
        Row->push_back(found[i].row);
        Column->push_back(found[i].col);
        Angle->push_back(deg2rad(found[i].angle_deg));
        Score->push_back(found[i].score);
        Model->push_back(static_cast<int>(found[i].model_index));
    }
}

// ---------------------------------------------------------------- GetShapeModelContours

void GetShapeModelContours(ShapeModelID ModelID, int Level, std::vector<cv::Point2f>* Contours)
{
    using namespace detail;

    if (Contours == NULL)
        throw std::invalid_argument("GetShapeModelContours: Contours must not be null");
    Contours->clear();

    const std::shared_ptr<Model> model = findModel(ModelID);
    if (Level < 1 || Level > model->pyramid_levels)
        throw std::invalid_argument(
            "GetShapeModelContours: Level must be in [1, model NumLevels] (" +
            std::to_string(model->pyramid_levels) + ")");

    const int l = Level - 1;
    const std::vector<match::shape::Template>& tp =
        model->detector->getTemplates(model->class_id, 0);
    if (l >= static_cast<int>(tp.size()))
        throw std::invalid_argument("GetShapeModelContours: Level out of range");

    const match::shape::Template& templ = tp[l];

    // 参考点（模型原点）= 训练图像中心；坐标相对原点，与 Halcon 一致，
    // 因此可以直接用 vector_angle_to_rigid(0,0,0 → Row,Column,Angle) 那套方式变换到实例上
    const double cx = (model->train_width >> l) / 2.0;
    const double cy = (model->train_height >> l) / 2.0;

    // 模板 0 对应 angles_deg[0] 的旋转；把它转回参考姿态（Halcon 的模型轮廓是参考姿态）
    const double a = deg2rad(model->angles_deg.empty() ? 0.0 : model->angles_deg[0]);
    const double ca = std::cos(a);
    const double sa = std::sin(a);

    Contours->reserve(templ.features.size());
    for (size_t f = 0; f < templ.features.size(); ++f)
    {
        const double px = templ.features[f].x + templ.tl_x - cx;
        const double py = templ.features[f].y + templ.tl_y - cy;
        // 图像绕中心旋转 +a ≡ 点的坐标绕中心旋转 -a；这里做逆变换
        const double x = ca * px - sa * py;
        const double y = sa * px + ca * py;
        Contours->push_back(cv::Point2f(static_cast<float>(x), static_cast<float>(y)));
    }
}

// ---------------------------------------------------------------- GetShapeModelParams

void GetShapeModelParams(ShapeModelID ModelID, int* NumLevels, double* AngleStart,
                         double* AngleExtent, double* AngleStep, int* NumFeatures,
                         int* TrainWidth, int* TrainHeight)
{
    const std::shared_ptr<Model> model = detail::findModel(ModelID);

    if (NumLevels != NULL)
        *NumLevels = model->pyramid_levels;
    if (AngleStep != NULL)
        *AngleStep = deg2rad(model->angle_step_deg);
    if (NumFeatures != NULL)
        *NumFeatures = model->num_features;
    if (TrainWidth != NULL)
        *TrainWidth = model->train_width;
    if (TrainHeight != NULL)
        *TrainHeight = model->train_height;

    if ((AngleStart != NULL || AngleExtent != NULL) && !model->angles_deg.empty())
    {
        float lo = model->angles_deg[0], hi = model->angles_deg[0];
        for (size_t i = 1; i < model->angles_deg.size(); ++i)
        {
            lo = std::min(lo, model->angles_deg[i]);
            hi = std::max(hi, model->angles_deg[i]);
        }
        if (AngleStart != NULL)
            *AngleStart = deg2rad(lo);
        if (AngleExtent != NULL)
            *AngleExtent = deg2rad(hi - lo);
    }
}

// ---------------------------------------------------------------- ClearShapeModel

void ClearShapeModel(ShapeModelID ModelID)
{
    detail::unregisterModel(ModelID);
}

} // namespace match
