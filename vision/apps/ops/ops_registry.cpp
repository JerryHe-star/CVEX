#include "ops_registry.h"

#include "deriv_core.h"
#include "dff_core.h"
#include "ps_core.h"
#include "edges_sub_pix.h"
#include "fill_up.h"
#include "fit_xld.h"
#include "gauss_filter.h"
#include "gray_morphology.h"
#include "gray_skeleton.h"
#include "image_filters2.h"
#include "smoothing_ops.h"
#include "image_stat_filters.h"
#include "image_interpolation.h"
#include "fit_surface.h"
#include "contour_intersections.h"
#include "xld_more_features.h"
#include "xld_moments_any.h"
#include "gray_region_features.h"
#include "cooc.h"
#include "simple_filter_ops.h"
#include "region_contour_distance.h"
#include "segmentation_ops.h"
#include "var_threshold.h"
#include "image_arithmetic.h"
#include "image_bitwise.h"
#include "image_enhancement.h"
#include "fixed_edge_filters.h"
#include "image_ops.h"
#include "region_morph_ops.h"
#include "threshold_ops2.h"
#include "intensity.h"
#include "lines_gauss.h"
#include "local_extrema.h"
#include "mean_image.h"
#include "metrology.h"
#include "region_features.h"
#include "region_creation.h"
#include "xld_access.h"
#include "xld_creation.h"
#include "xld_shape_features.h"
#include "hom_mat2d.h"
#include "hom_mat3d_project.h"
#include "convol_image.h"
#include "gray_range.h"
#include "midrange_image.h"
#include "trimmed_mean.h"
#include "eliminate_min_max.h"
#include "median_separate.h"
#include "rank_image.h"
#include "dual_rank.h"
#include "monotony.h"
#include "image_paint.h"
#include "info_smooth.h"
#include "frequency_filters.h"
#include "vector_transforms.h"
#include "projective_transforms.h"
#include "geometry.h"
#include "region_ops.h"
#include "region_primitives.h"
#include "region_polygon.h"
#include "region_chain.h"
#include "polar_contour.h"
#include "region_distance.h"
#include "region_neighbors.h"
#include "region_spatial.h"
#include "region_sector.h"
#include "region_transforms_ops.h"
#include "region_more_ops.h"
#include "select_shape.h"
#include "shape_trans.h"
#include "skeleton.h"
#include "skeleton_ops.h"
#include "smooth_image.h"
#include "sobel_amp.h"
#include "threshold.h"
#include "threshold_sub_pix.h"
#include "xld_features.h"
#include "xld_transform_ops.h"
#include "zoom_image.h"
#include "image_rotate.h"
#include "affine_image.h"
#include "projective_image.h"
#include "polar_image.h"

#include "binary_threshold.h"
#include "histo_2dim.h"
#include "gray_se_io.h"
#include "binomial_filter.h"
#include "contour.h"
#include "contour_skeleton.h"
#include "boundary.h"
#include "distance_transform.h"
#include "domain_ops.h"
#include "dyn_threshold.h"
#include "expand_region.h"
#include "interjacent.h"
#include "partition.h"
#include "rank_region.h"
#include "region_bridge.h"
#include "select_contours_xld.h"
#include "select_shape_proto.h"
#include "select_shape_std.h"
#include "shapeMatch.h"
#include "nccMatch.h"
#include "planarDeformMatch.h"
#include "sort_region.h"
#include "vision_io.h"

#include <opencv2/core.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <sstream>
#include <stdexcept>

namespace vops {

namespace {

using Clock = std::chrono::steady_clock;

bool truthy(const std::string& s)
{
    std::string t;
    for (char c : s)
        t.push_back((char)std::tolower((unsigned char)c));
    return t == "1" || t == "true" || t == "yes" || t == "on";
}

std::string lower(std::string s)
{
    for (char& c : s)
        c = (char)std::tolower((unsigned char)c);
    return s;
}

std::string fmt(double v, int prec = 6)
{
    std::ostringstream os;
    os.precision(prec);
    os << v;
    return os.str();
}

std::string imageStatsText(const cv::Mat& m, const char* name)
{
    double lo = 0.0, hi = 0.0;
    cv::minMaxLoc(m, &lo, &hi);
    cv::Scalar mean = cv::mean(m);
    std::ostringstream os;
    os << name << " min = " << fmt(lo) << "\n"
       << name << " max = " << fmt(hi) << "\n"
       << name << " mean = " << fmt(mean[0]) << "\n";
    return os.str();
}

// (comment)
hv::Region fullRegion(const hv::Image& image)
{
    return hv::Region::rectangle(0, 0, image.height() - 1, image.width() - 1);
}

// 灰度形态学包装用的平坦圆盘 SE：整幅矩形 domain，圆内 255、圆外 0。
// 与 HALCON 探针使用的 SE 图（build/flatse5.png 等）一致；不能直接用
// hv::genFlatDiscSe——它的 domain 只有圆内像素，会把圆外 0 值偏移丢掉。
hv::GraySe opsFlatDiscSe(int width, int height)
{
    if (width <= 0 || height <= 0)
        throw std::invalid_argument("width/height must be > 0");
    hv::GraySe se;
    se.values = hv::Image::create(hv::PixelType::Byte, width, height, true);
    se.domain = hv::Region::rectangle(0, 0, height - 1, width - 1);
    se.anchorRow = height / 2;
    se.anchorCol = width / 2;
    const double cx = (width - 1) / 2.0;
    const double cy = (height - 1) / 2.0;
    const double a = width / 2.0;
    const double b = height / 2.0;
    uint8_t* p = se.values.plane0().ptr<uint8_t>(0);
    for (int y = 0; y < height; ++y)
        for (int x = 0; x < width; ++x)
        {
            const double q = ((x - cx) / a) * ((x - cx) / a) +
                             ((y - cy) / b) * ((y - cy) / b);
            if (q <= 1.0)
                p[size_t(y) * size_t(width) + size_t(x)] = 255;
        }
    return se;
}

std::string regionStatsText(const std::vector<hv::Region>& regions,
                            const hv::Image& image)
{
    std::ostringstream os;
    os << "region count = " << regions.size() << "\n";
    int64_t total = 0;
    int64_t maxArea = 0;
    for (const hv::Region& r : regions)
    {
        const int64_t a = r.area();
        total += a;
        maxArea = std::max(maxArea, a);
    }
    os << "region area total = " << total << "\n";
    os << "region area max = " << maxArea << "\n";
    if (regions.size() <= 64)
    {
        for (size_t i = 0; i < regions.size(); ++i)
        {
            const hv::BBox b = regions[i].bbox();
            os << "region[" << i << "] area=" << regions[i].area()
               << " bbox=(" << b.row1 << "," << b.col1 << ")-(" << b.row2
               << "," << b.col2 << ")\n";
        }
    }
    (void)image;
    return os.str();
}

std::string contourStatsText(const std::vector<hv::XldCont>& conts,
                             bool includeSizes)
{
    std::ostringstream os;
    size_t pts = 0;
    for (const hv::XldCont& c : conts)
        pts += c.size();
    os << "contour count = " << conts.size() << "\n";
    os << "contour point total = " << pts << "\n";
    if (includeSizes && conts.size() <= 256)
    {
        os << "contour lengths =";
        for (const hv::XldCont& c : conts)
            os << " " << c.size();
        os << "\n";
    }
    return os.str();
}

ParamSpec mk(const std::string& name, const std::string& label,
             const std::string& kind, const std::string& def,
             const std::string& choices = {}, const std::string& help = {})
{
    ParamSpec p;
    p.name = name;
    p.label = label;
    p.kind = kind;
    p.def = def;
    p.choices = choices;
    p.help = help;
    return p;
}

// (comment)
std::vector<double> parseList(const std::map<std::string, std::string>& p,
                              const std::string& name,
                              const std::string& def)
{
    std::string csv = parseString(p, name, def);
    std::vector<double> out;
    size_t start = 0;
    while (start <= csv.size())
    {
        const size_t comma = csv.find(',', start);
        std::string item = csv.substr(
            start, comma == std::string::npos ? std::string::npos : comma - start);
        while (!item.empty() && (item.front() == ' ' || item.front() == '\t'))
            item.erase(item.begin());
        while (!item.empty() && (item.back() == ' ' || item.back() == '\t'))
            item.pop_back();
        if (!item.empty())
        {
            try
            {
                size_t pos = 0;
                const double v = std::stod(item, &pos);
                if (pos != item.size())
                    throw std::invalid_argument("trailing");
                out.push_back(v);
            }
            catch (const std::exception&)
            {
                throw std::invalid_argument("parameter must be a comma-separated list");
            }
        }
        if (comma == std::string::npos)
            break;
        start = comma + 1;
    }
    return out;
}

// (comment)
void fillMetrologyParams(hv::MetrologyObjectParams& gp,
                         const std::map<std::string, std::string>& p)
{
    gp.measureLength1 = parseDouble(p, "measure_length1", 20.0);
    gp.measureLength2 = parseDouble(p, "measure_length2", 5.0);
    gp.measureSigma = parseDouble(p, "measure_sigma", 1.0);
    gp.measureThreshold = parseDouble(p, "measure_threshold", 30.0);
    gp.numMeasures = parseInt(p, "num_measures", 0);
    gp.measureDistance = parseDouble(p, "measure_distance", 10.0);
    gp.minScore = parseDouble(p, "min_score", 0.7);
    gp.numInstances = std::max(1, parseInt(p, "num_instances", 1));
    gp.distanceThreshold = parseDouble(p, "distance_threshold", 3.5);
    gp.maxNumIterations = parseInt(p, "max_num_iterations", -1);
    gp.randSeed = (unsigned)std::max(0, parseInt(p, "rand_seed", 42));
    gp.startPhi = parseDouble(p, "start_phi", 0.0);
    gp.endPhi = parseDouble(p, "end_phi", 6.283185307179586);
    gp.hasStartPhi = std::fabs(gp.startPhi) > 1e-12;
    gp.hasEndPhi = std::fabs(gp.endPhi - 6.283185307179586) > 1e-12;
    gp.pointOrderPositive = lower(parseString(p, "point_order", "positive")) !=
                            "negative";

    const std::string sel = lower(parseString(p, "measure_select", "all"));
    if (sel == "first")
        gp.select = hv::MetrologySelect::First;
    else if (sel == "last")
        gp.select = hv::MetrologySelect::Last;
    else if (sel == "all")
        gp.select = hv::MetrologySelect::All;
    else
        throw std::invalid_argument("invalid argument");

    const std::string tr =
        lower(parseString(p, "measure_transition", "all"));
    if (tr == "positive")
        gp.transition = hv::MetrologyTransition::Positive;
    else if (tr == "negative")
        gp.transition = hv::MetrologyTransition::Negative;
    else if (tr == "uniform")
        gp.transition = hv::MetrologyTransition::Uniform;
    else if (tr == "all")
        gp.transition = hv::MetrologyTransition::All;
    else
        throw std::invalid_argument(
            "metrology");

    const std::string it =
        lower(parseString(p, "measure_interpolation", "bilinear"));
    if (it == "nearest_neighbor" || it == "nearest")
        gp.interpolation = hv::MetrologyInterpolation::NearestNeighbor;
    else if (it == "bicubic")
        gp.interpolation = hv::MetrologyInterpolation::Bicubic;
    else if (it == "bilinear")
        gp.interpolation = hv::MetrologyInterpolation::Bilinear;
    else
        throw std::invalid_argument(
            "metrology");
}

// (comment)
std::vector<int> parseIndexSpec(const std::string& spec)
{
    std::string s;
    for (char c : spec)
        if (c != ' ' && c != '\t')
            s.push_back(c);
    if (s.empty() || lower(s) == "all")
        return {-1};
    std::vector<int> out;
    size_t start = 0;
    while (start <= s.size())
    {
        const size_t comma = s.find(',', start);
        const std::string item =
            s.substr(start, comma == std::string::npos ? std::string::npos
                                                       : comma - start);
        if (!item.empty())
        {
            size_t pos = 0;
            const int v = std::stoi(item, &pos);
            if (pos != item.size() || v < 0)
                throw std::invalid_argument("invalid argument");
            out.push_back(v);
        }
        if (comma == std::string::npos)
            break;
        start = comma + 1;
    }
    if (out.empty())
        throw std::invalid_argument("invalid argument");
    return out;
}

hv::MetrologyModel* metrologyModel(const std::map<std::string, std::string>& p)
{
    hv::MetrologyModelStore& store = hv::MetrologyModelStore::instance();
    int handle = parseInt(p, "handle", 0);
    if (handle == 0)
        handle = store.current();
    if (handle == 0)
        throw std::invalid_argument(
            "metrology");
    hv::MetrologyModel* m = store.get(handle);
    if (!m)
        throw std::invalid_argument("invalid metrology handle");
    return m;
}

int measureHandle(const std::map<std::string, std::string>& p)
{
    hv::MeasureStore& store = hv::MeasureStore::instance();
    int handle = parseInt(p, "handle", 0);
    if (handle == 0)
        handle = store.current();
    if (handle == 0 || store.get(handle) == nullptr)
        throw std::invalid_argument("invalid measure handle");
    return handle;
}

hv::MetrologyInterpolation parseInterpolation(const std::string& name)
{
    const std::string s = lower(name);
    if (s == "nearest_neighbor" || s == "nearest")
        return hv::MetrologyInterpolation::NearestNeighbor;
    if (s == "bicubic")
        return hv::MetrologyInterpolation::Bicubic;
    if (s == "bilinear")
        return hv::MetrologyInterpolation::Bilinear;
    throw std::invalid_argument("invalid interpolation: " + name);
}

hv::MetrologyTransition parseMeasureTransition(const std::string& name)
{
    const std::string s = lower(name);
    if (s == "positive")
        return hv::MetrologyTransition::Positive;
    if (s == "negative")
        return hv::MetrologyTransition::Negative;
    if (s == "all")
        return hv::MetrologyTransition::All;
    throw std::invalid_argument("invalid transition: " + name);
}

hv::PixelType parsePixelType(const std::string& name)
{
    const std::string s = lower(name);
    if (s == "byte")
        return hv::PixelType::Byte;
    if (s == "int1")
        return hv::PixelType::Int1;
    if (s == "int2")
        return hv::PixelType::Int2;
    if (s == "uint2")
        return hv::PixelType::UInt2;
    if (s == "int4")
        return hv::PixelType::Int4;
    if (s == "real" || s == "float")
        return hv::PixelType::Float;
    throw std::invalid_argument("invalid image type: " + name);
}

hv::Region makeStructElement(const std::string& type, int width, int height,
                             int radius)
{
    width = std::max(1, width);
    height = std::max(1, height);
    if (type == "square" || type == "rectangle")
        return hv::Region::rectangle(0, 0, height - 1, width - 1);
    if (type == "cross")
    {
        std::vector<unsigned char> m((size_t)width * height, 0);
        const int cr = height / 2, cc = width / 2;
        for (int c = 0; c < width; ++c)
            m[(size_t)cr * width + c] = 1;
        for (int r = 0; r < height; ++r)
            m[(size_t)r * width + cc] = 1;
        return hv::Region::fromMask(m.data(), width, height);
    }
    if (type == "circle")
    {
        radius = std::max(1, radius);
        const int n = 2 * radius + 1;
        std::vector<unsigned char> m((size_t)n * n, 0);
        for (int r = 0; r < n; ++r)
            for (int c = 0; c < n; ++c)
                if ((r - radius) * (r - radius) +
                        (c - radius) * (c - radius) <=
                    radius * radius)
                    m[(size_t)r * n + c] = 1;
        return hv::Region::fromMask(m.data(), n, n);
    }
    throw std::invalid_argument("invalid struct element: " + type);
}

void parseFuzzyFunction(const std::map<std::string, std::string>& p,
                        std::vector<double>& x, std::vector<double>& y)
{
    const std::vector<double> v = parseList(p, "function", "0,0,1,1");
    if (v.size() < 4 || (v.size() % 2) != 0)
        throw std::invalid_argument(
            "fuzzy function needs x,y pairs (at least 2 points)");
    x.clear();
    y.clear();
    for (size_t i = 0; i + 1 < v.size(); i += 2)
    {
        x.push_back(v[i]);
        y.push_back(v[i + 1]);
    }
}

/// 1D 测量的边缘点用一个小菱形显示（避免把不同边缘连成长线）。
void addMeasureMarker(OpOutput& out, double row, double col)
{
    std::vector<float> xs{float(col - 2.0), float(col), float(col + 2.0),
                          float(col), float(col - 2.0)};
    std::vector<float> ys{float(row), float(row - 2.0), float(row),
                          float(row + 2.0), float(row)};
    hv::XldCont c(xs, ys, true);
    out.contours.push_back(std::move(c));
}

std::vector<OpSpec> buildOps()
{
    std::vector<OpSpec> ops;

    {
        OpSpec o;
        o.id = "gauss_filter";
        o.category = "滤波器";
        o.title = "gauss_filter 高斯滤波";
        o.params = {mk("size", "Size", "enum", "3", "3,5,7,9,11")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "convol_image";
        o.category = "滤镜";
        o.title = "convol_image 任意掩膜相关";
        o.params = {
            mk("filter_mask", "FilterMask", "string", "sobel", {},
               "内置名 sobel/laplace4/lowpas_3_3，或 [h,w,inv,m...] 逗号元组/文件路径"),
            mk("margin", "Margin", "string", "mirrored", {},
               "mirrored/continued/cyclic 或数值常量")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "trimmed_mean";
        o.category = "滤镜";
        o.title = "trimmed_mean 截尾均值滤波";
        o.input = InputKind::ImageAndRegion;
        o.params = {
            mk("number", "Number", "int", "5", {},
               "参与平均的中间灰度个数；掩膜取当前 Region"),
            mk("margin", "Margin", "string", "mirrored")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "info_smooth";
        o.category = "滤镜";
        o.title = "info_smooth 平滑滤波信息";
        o.params = {
            mk("filter", "Filter", "enum", "deriche2",
               "deriche1,deriche2,gauss,shen"),
            mk("alpha", "Alpha", "double", "0.5")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "gen_lowpass";
        o.category = "滤镜";
        o.title = "gen_lowpass 理想低通滤波器";
        o.input = InputKind::Image;
        o.params = {
            mk("frequency", "Frequency", "double", "0.1"),
            mk("norm", "Norm", "enum", "none", "none,n"),
            mk("mode", "Mode", "enum", "dc_center", "dc_center,dc_edge"),
            mk("width", "Width", "int", "512"),
            mk("height", "Height", "int", "512")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "gen_highpass";
        o.category = "滤镜";
        o.title = "gen_highpass 理想高通滤波器";
        o.input = InputKind::Image;
        o.params = {
            mk("frequency", "Frequency", "double", "0.1"),
            mk("norm", "Norm", "enum", "none", "none,n"),
            mk("mode", "Mode", "enum", "dc_center", "dc_center,dc_edge"),
            mk("width", "Width", "int", "512"),
            mk("height", "Height", "int", "512")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "histo_to_thresh";
        o.category = "分割";
        o.title = "histo_to_thresh 直方图阈值";
        o.params = {
            mk("histogram", "Histogram", "string", "", {},
               "256 个逗号分隔直方图值；空 = 由当前 byte 图像计算"),
            mk("sigma", "Sigma", "double", "2.0")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "bin_threshold";
        o.category = "分割";
        o.title = "bin_threshold 自动阈值分割";
        o.input = InputKind::Image;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "histo_2dim";
        o.category = "图像";
        o.title = "histo_2dim 二维直方图";
        o.input = InputKind::ImageAndRegion;
        o.params = {
            mk("second_file", "SecondImageFile", "string", "", {},
               "ImageRow 图像路径；空 = 当前图像")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "read_gray_se";
        o.category = "滤镜";
        o.title = "read_gray_se 读取灰度结构元";
        o.input = InputKind::Image;
        o.params = {
            mk("file_name", "FileName", "string", "", {},
               "gse 文件路径（可省 .gse）；空=内置3×3零 SE")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "char_threshold";
        o.category = "分割";
        o.title = "char_threshold 字符阈值分割";
        o.input = InputKind::ImageAndRegion;
        o.params = {
            mk("sigma", "Sigma", "double", "2.0", {},
               "直方图高斯平滑 sigma；当前 Region 作为 HistoRegion"),
            mk("percent", "Percent", "double", "95.0")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "rank_image";
        o.category = "滤镜";
        o.title = "rank_image 秩滤波";
        o.input = InputKind::ImageAndRegion;
        o.params = {
            mk("rank", "Rank", "int", "5", {}, "秩（1-based）；当前 Region 作掩膜"),
            mk("margin", "Margin", "string", "mirrored")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "dual_rank";
        o.category = "滤镜";
        o.title = "dual_rank 双秩滤波";
        o.input = InputKind::Image;
        o.params = {
            mk("mask_type", "MaskType", "enum", "square", "square"),
            mk("radius", "Radius", "int", "1"),
            mk("mode_percent", "ModePercent", "int", "10"),
            mk("margin", "Margin", "string", "mirrored")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "monotony";
        o.category = "滤镜";
        o.title = "monotony 单调性算子";
        o.input = InputKind::Image;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "median_separate";
        o.category = "滤镜";
        o.title = "median_separate 可分离中值滤波";
        o.params = {
            mk("mask_width", "MaskWidth", "int", "25"),
            mk("mask_height", "MaskHeight", "int", "25"),
            mk("margin", "Margin", "string", "mirrored")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "eliminate_min_max";
        o.category = "滤镜";
        o.title = "eliminate_min_max 去除局部极值";
        o.params = {
            mk("mask_width", "MaskWidth", "int", "3"),
            mk("mask_height", "MaskHeight", "int", "3"),
            mk("gap", "Gap", "double", "1.0"),
            mk("mode", "Mode", "int", "3")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "gray_tophat";
        o.category = "滤镜";
        o.title = "gray_tophat 灰度顶帽";
        o.params = {
            mk("second_file", "SecondImageFile", "string", "", {},
               "SE 图像路径；空 = 3x3 全 0 byte 平 SE")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "gray_bothat";
        o.category = "滤镜";
        o.title = "gray_bothat 灰度底帽";
        o.params = {
            mk("second_file", "SecondImageFile", "string", "", {},
               "SE 图像路径；空 = 3x3 全 0 byte 平 SE")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "midrange_image";
        o.category = "滤镜";
        o.title = "midrange_image 掩膜中值范围";
        o.input = InputKind::ImageAndRegion;
        o.params = {
            mk("margin", "Margin", "string", "mirrored", {},
               "mirrored/continued/cyclic 或数值常量；掩膜取当前 Region")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "gray_range_rect";
        o.category = "滤镜";
        o.title = "gray_range_rect 矩形掩膜灰度极差";
        o.params = {
            mk("mask_height", "MaskHeight", "int", "5"),
            mk("mask_width", "MaskWidth", "int", "5")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "smooth_image";
        o.category = "滤波器";
        o.title = "smooth_image 递归平滑";
        o.params = {
            mk("filter", "Filter", "enum", "gauss", "gauss,deriche1,deriche2"),
            mk("alpha", "Alpha", "double", "1.0")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "sobel_amp";
        o.category = "滤波器";
        o.title = "sobel_amp";
        o.params = {
            mk("filter", "FilterType", "enum", "sum_abs",
               "sum_abs,sum_sqrt,x,y,thin_sum_abs,thin_max_abs"),
            mk("size", "Size", "enum", "3", "3,5,7,9,11,13")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "derivate_gauss";
        o.category = "滤波器";
        o.title = "derivate_gauss 高斯导数";
        o.params = {
            mk("component", "Component", "enum", "x",
               "x,y,xx,xy,yy,none,gradient,laplace"),
            mk("sigma", "Sigma", "double", "1.0")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "edges_sub_pix";
        o.category = "边缘";
        o.title = "edges_sub_pix";
        o.params = {
            mk("filter", "Filter", "enum", "sobel",
               "sobel,sobel_fast,shen,mshen,canny,deriche1,deriche2,lanser1,"
               "lanser2"),
            mk("alpha", "Alpha", "double", "1.0"),
            mk("low", "Low", "double", "20"),
            mk("high", "High", "double", "40")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "lines_gauss";
        o.category = "线段";
        o.title = "lines_gauss";
        o.params = {
            mk("sigma", "Sigma", "double", "1.5"),
            mk("low", "Low", "double", "3"),
            mk("high", "High", "double", "8"),
            mk("light_dark", "LightDark", "enum", "light", "light,dark"),
            mk("extract_width", "ExtractWidth", "bool", "true"),
            mk("line_model", "LineModel", "enum", "bar-shaped",
               "bar-shaped,parabolic,gaussian"),
            mk("complete_junctions", "CompleteJunctions", "bool", "true")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "threshold_sub_pix";
        o.category = "亚像素";
        o.title = "threshold_sub_pix";
        o.params = {mk("threshold", "Threshold", "double", "128")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "local_max_sub_pix";
        o.category = "亚像素";
        o.title = "local_max_sub_pix";
        o.params = {
            mk("filter", "Filter", "enum", "facet", "facet,gauss"),
            mk("sigma", "Sigma", "double", "1.0"),
            mk("threshold", "Threshold", "double", "5")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "local_min_sub_pix";
        o.category = "亚像素";
        o.title = "local_min_sub_pix";
        o.params = {
            mk("filter", "Filter", "enum", "facet", "facet,gauss"),
            mk("sigma", "Sigma", "double", "1.0"),
            mk("threshold", "Threshold", "double", "5")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "threshold";
        o.category = "区域";
        o.title = "threshold";
        o.params = {
            mk("min_gray", "MinGray", "double", "0"),
            mk("max_gray", "MaxGray", "double", "128")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "connection";
        o.category = "区域";
        o.title = "connection";
        o.input = InputKind::ImageAndRegion;
        o.params = {
            mk("connectivity", "Connectivity", "enum", "8", "4,8"),
            mk("max_connection", "MaxConnection", "int", "0")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "select_shape";
        o.category = "区域";
        o.title = "select_shape";
        o.input = InputKind::ImageAndRegion;
        o.params = {
            mk("feature", "Feature", "enum", "area",
               "area,row,column,width,height,row1,column1,row2,column2,"
               "circularity,compactness,contlength"),
            mk("min", "Min", "double", "100"),
            mk("max", "Max", "double", "1e12"),
            mk("operation", "Operation", "enum", "and", "and,or")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "shape_trans";
        o.category = "区域";
        o.title = "shape_trans 形状变换";
        o.input = InputKind::ImageAndRegion;
        o.params = {
            mk("type", "Type", "enum", "rectangle1",
               "rectangle1,convex,outer_circle,inner_circle,ellipse,"
               "inner_rectangle1,rectangle2")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "fill_up";
        o.category = "区域";
        o.title = "fill_up";
        o.input = InputKind::Region;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "boundary";
        o.category = "区域";
        o.title = "boundary 区域边界";
        o.input = InputKind::ImageAndRegion;
        o.params = {mk("type", "Type", "enum", "inner",
                       "inner,outer,inner_filled")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "skeleton";
        o.category = "区域";
        o.title = "skeleton 区域细化";
        o.input = InputKind::Region;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "gray_skeleton";
        o.category = "滤波器";
        o.title = "gray_skeleton 灰度细化";
        o.input = InputKind::Image;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "median_image";
        o.category = "滤波器";
        o.title = "median_image 中值滤波";
        o.input = InputKind::Image;
        o.params = {
            mk("mask_type", "MaskType", "enum", "circle", "circle,square"),
            mk("radius", "Radius", "int", "1"),
            mk("margin", "Margin", "enum", "mirrored",
               "mirrored,cyclic,continued")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "laplace";
        o.category = "滤波器";
        o.title = "laplace 拉普拉斯";
        o.input = InputKind::Image;
        o.params = {
            mk("result_type", "ResultType", "enum", "absolute",
               "absolute,signed"),
            mk("mask_size", "MaskSize", "int", "3"),
            mk("filter_mask", "FilterMask", "enum", "n_4", "n_4,n_8")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "diff_of_gauss";
        o.category = "滤波器";
        o.title = "diff_of_gauss 高斯差分";
        o.input = InputKind::Image;
        o.params = {
            mk("sigma", "Sigma", "double", "3.0"),
            mk("sig_factor", "SigFactor", "double", "1.6")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "edges_image";
        o.category = "滤波器";
        o.title = "edges_image 边缘幅值/方向";
        o.input = InputKind::Image;
        o.params = {
            mk("filter", "Filter", "enum", "canny",
               "canny,deriche1,deriche2,lanser1,lanser2,shen,mshen,"
               "sobel,sobel_fast"),
            mk("alpha", "Alpha", "double", "1.0"),
            mk("nms", "NMS", "enum", "nms", "none,nms,inms,hvnms"),
            mk("low", "Low", "int", "20"),
            mk("high", "High", "int", "40")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "points_foerstner";
        o.category = "滤波器";
        o.title = "points_foerstner Foerstner 点";
        o.input = InputKind::Image;
        o.params = {
            mk("sigma_grad", "SigmaGrad", "double", "1.0"),
            mk("sigma_int", "SigmaInt", "double", "2.0"),
            mk("sigma_points", "SigmaPoints", "double", "3.0"),
            mk("thresh_inhom", "ThreshInhom", "double", "200"),
            mk("thresh_shape", "ThreshShape", "double", "0.3"),
            mk("smoothing", "Smoothing", "enum", "gauss", "gauss,mean"),
            mk("eliminate_doublets", "EliminateDoublets", "bool", "false")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "junctions_skeleton";
        o.category = "区域";
        o.title = "junctions_skeleton 端点/分叉点";
        o.input = InputKind::Region;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "split_skeleton_lines";
        o.category = "区域";
        o.title = "split_skeleton_lines 骨架分段";
        o.input = InputKind::Region;
        o.params = {mk("max_distance", "MaxDistance", "int", "3",
                       {}, "点到弦的最大 L1 距离")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "split_skeleton_region";
        o.category = "区域";
        o.title = "split_skeleton_region 骨架分段区域";
        o.input = InputKind::Region;
        o.params = {mk("max_distance", "MaxDistance", "int", "3",
                       {}, "点到弦的最大 L1 距离")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "distance_transform";
        o.category = "区域";
        o.title = "distance_transform";
        o.input = InputKind::ImageAndRegion;
        o.params = {
            mk("metric", "Metric", "enum", "city-block",
               "city-block,chessboard,octagonal"),
            mk("foreground", "Foreground", "bool", "false")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "estimate_noise";
        o.category = "特征";
        o.title = "estimate_noise";
        o.params = {
            mk("method", "Method", "enum", "foerstner",
               "foerstner,immerkaer,least_squares,mean"),
            mk("percent", "Percent", "double", "20")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "intensity";
        o.category = "特征";
        o.title = "intensity";
        o.input = InputKind::ImageAndRegion;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "region_features";
        o.category = "特征";
        o.title = "region_features 区域特征";
        o.input = InputKind::Region;
        o.params = {mk("features", "Features", "string",
                       "area,row,column,width,height,circularity,contlength")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "min_max_gray";
        o.category = "特征";
        o.title = "min_max_gray 灰度极值";
        o.input = InputKind::ImageAndRegion;
        o.params = {mk("percent", "Percent", "double", "0")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "gray_histo";
        o.category = "特征";
        o.title = "gray_histo 灰度直方图";
        o.input = InputKind::ImageAndRegion;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "fit_line_contour_xld";
        o.category = "特征";
        o.title = "fit_line_contour_xld 直线拟合";
        o.input = InputKind::Contour;
        o.params = {
            mk("algorithm", "Algorithm", "enum", "tukey",
               "regression,huber,tukey"),
            mk("max_num_points", "MaxNumPoints", "int", "-1"),
            mk("clipping_end_points", "ClippingEndPoints", "int", "0"),
            mk("iterations", "Iterations", "int", "5"),
            mk("clipping_factor", "ClippingFactor", "double", "2.0")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "fit_circle_contour_xld";
        o.category = "特征";
        o.title = "fit_circle_contour_xld 圆拟合";
        o.input = InputKind::Contour;
        o.params = {
            mk("algorithm", "Algorithm", "enum", "algebraic",
               "algebraic,ahuber,atukey,geometric,geohuber,geotukey"),
            mk("max_num_points", "MaxNumPoints", "int", "-1"),
            mk("max_closure_dist", "MaxClosureDist", "double", "0.0"),
            mk("clipping_end_points", "ClippingEndPoints", "int", "0"),
            mk("iterations", "Iterations", "int", "3"),
            mk("clipping_factor", "ClippingFactor", "double", "2.0")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "fit_ellipse_contour_xld";
        o.category = "特征";
        o.title = "fit_ellipse_contour_xld 椭圆拟合";
        o.input = InputKind::Contour;
        o.params = {
            mk("algorithm", "Algorithm", "enum", "fitzgibbon",
               "fitzgibbon,fhuber,ftukey,geometric,geohuber,geotukey,voss,"
               "focpoints"),
            mk("max_num_points", "MaxNumPoints", "int", "-1"),
            mk("max_closure_dist", "MaxClosureDist", "double", "0.0"),
            mk("clipping_end_points", "ClippingEndPoints", "int", "0"),
            mk("voss_tab_size", "VossTabSize", "int", "200"),
            mk("iterations", "Iterations", "int", "3"),
            mk("clipping_factor", "ClippingFactor", "double", "2.0")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "fit_rectangle2_contour_xld";
        o.category = "特征";
        o.title = "fit_rectangle2_contour_xld 矩形拟合";
        o.input = InputKind::Contour;
        o.params = {
            mk("algorithm", "Algorithm", "enum", "tukey",
               "regression,huber,tukey"),
            mk("max_num_points", "MaxNumPoints", "int", "-1"),
            mk("max_closure_dist", "MaxClosureDist", "double", "0.0"),
            mk("clipping_end_points", "ClippingEndPoints", "int", "0"),
            mk("iterations", "Iterations", "int", "5"),
            mk("clipping_factor", "ClippingFactor", "double", "2.0")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "area_center_xld";
        o.category = "特征";
        o.title = "area_center_xld 轮廓面积/质心";
        o.input = InputKind::Contour;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "length_xld";
        o.category = "特征";
        o.title = "length_xld 轮廓长度";
        o.input = InputKind::Contour;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "orientation_xld";
        o.category = "特征";
        o.title = "orientation_xld 轮廓方向";
        o.input = InputKind::Contour;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "smallest_rectangle2_xld";
        o.category = "特征";
        o.title = "smallest_rectangle2_xld 最小外接矩形";
        o.input = InputKind::Contour;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "select_shape_xld";
        o.category = "特征";
        o.title = "select_shape_xld 轮廓筛选";
        o.input = InputKind::Contour;
        o.params = {
            mk("features", "Features", "string", "area"),
            mk("operation", "Operation", "enum", "and", "and,or"),
            mk("min", "Min", "double", "150"),
            mk("max", "Max", "double", "99999")};
        ops.push_back(o);
    }

    // ---------------------------------------------------------------- 图像
    {
        OpSpec o;
        o.id = "convert_image_type";
        o.category = "图像";
        o.title = "convert_image_type 图像类型转换";
        o.input = InputKind::Image;
        o.params = {mk("type", "Type", "enum", "byte",
                       "byte,int1,int2,uint2,int4,real")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "crop_rectangle1";
        o.category = "图像";
        o.title = "crop_rectangle1 矩形裁剪";
        o.input = InputKind::Image;
        o.params = {
            mk("row1", "Row1", "int", "0"),
            mk("col1", "Col1", "int", "0"),
            mk("row2", "Row2", "int", "255"),
            mk("col2", "Col2", "int", "255")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "zoom_image_factor";
        o.category = "图像";
        o.title = "zoom_image_factor 缩放";
        o.params = {
            mk("scale_w", "ScaleWidth", "double", "0.5"),
            mk("scale_h", "ScaleHeight", "double", "0.5"),
            mk("interpolation", "Interpolation", "enum", "nearest_neighbor",
               "nearest_neighbor,bilinear,constant")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "crop_domain";
        o.category = "图像";
        o.title = "crop_domain";
        o.input = InputKind::ImageAndRegion;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "expand_domain_gray";
        o.category = "图像";
        o.title = "expand_domain_gray 灰度扩张 domain";
        o.input = InputKind::ImageAndRegion;
        o.params = {mk("expansion_range", "ExpansionRange", "int", "2")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "paint_gray";
        o.category = "图像";
        o.title = "paint_gray 灰度绘制";
        o.input = InputKind::ImageAndRegion;
        o.params = {
            mk("second_file", "SecondImageFile", "string", "", {},
               "ImageSource 路径；空 = 当前图像（当前 Region 为源 domain）")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "overpaint_gray";
        o.category = "图像";
        o.title = "overpaint_gray 灰度绘制";
        o.input = InputKind::ImageAndRegion;
        o.params = {
            mk("second_file", "SecondImageFile", "string", "", {},
               "ImageSource 路径；空 = 当前图像（当前 Region 为源 domain）")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "reduce_domain";
        o.category = "图像";
        o.title = "reduce_domain 缩小 domain";
        o.input = InputKind::ImageAndRegion;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "mean_image";
        o.category = "滤波器";
        o.title = "mean_image";
        o.params = {
            mk("mask_width", "MaskWidth", "int", "5"),
            mk("mask_height", "MaskHeight", "int", "5")};
        ops.push_back(o);
    }

    // ---------------------------------------------------------------- 区域生成
    {
        OpSpec o;
        o.id = "gen_rectangle1";
        o.category = "区域生成";
        o.title = "gen_rectangle1";
        o.params = {
            mk("row1", "Row1", "int", "10"), mk("col1", "Column1", "int", "20"),
            mk("row2", "Row2", "int", "40"), mk("col2", "Column2", "int", "60")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "gen_rectangle2";
        o.category = "区域生成";
        o.title = "gen_rectangle2 旋转矩形";
        o.params = {
            mk("row", "Row", "double", "100"), mk("col", "Column", "double", "100"),
            mk("phi", "Phi", "double", "0.35"),
            mk("len1", "Length1", "double", "30"),
            mk("len2", "Length2", "double", "12")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "gen_circle";
        o.category = "区域生成";
        o.title = "gen_circle";
        o.params = {
            mk("row", "Row", "double", "50"), mk("col", "Column", "double", "60"),
            mk("radius", "Radius", "double", "15")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "gen_circle_sector";
        o.category = "区域生成";
        o.title = "gen_circle_sector 生成圆扇形区域";
        o.params = {
            mk("row", "Row", "double", "100"),
            mk("col", "Col", "double", "100"),
            mk("radius", "Radius", "double", "50"),
            mk("start_angle", "StartAngle", "double", "0"),
            mk("end_angle", "EndAngle", "double", "6.283185307179586")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "select_region_spatial";
        o.category = "区域";
        o.title = "select_region_spatial 按方位筛选区域";
        o.input = InputKind::Regions;
        o.params = {
            mk("direction", "Direction", "enum", "left",
               "left,right,above,below")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "spatial_relation";
        o.category = "区域";
        o.title = "spatial_relation 区域相对方位";
        o.input = InputKind::Regions;
        o.params = {
            mk("percent", "Percent", "int", "50", {},
               "比较区域面积越过起始区域边界的百分比；当前 Ops 层为 Regions1 为空全排列模式")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "find_neighbors";
        o.category = "区域";
        o.title = "find_neighbors 查找相邻区域";
        o.input = InputKind::Regions;
        o.params = {
            mk("max_distance", "MaxDistance", "int", "1", {},
               "棋盘距离阈值；当前 Ops 层按 Regions1 为空，比较当前区域数组所有 i<j 对")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "gen_region_hline";
        o.category = "区域生成";
        o.title = "gen_region_hline 生成Hesse直线区域";
        o.params = {
            mk("orientation", "Orientation", "string", "0", {},
               "法向角（弧度），逗号分隔数组"),
            mk("distance", "Distance", "string", "200", {},
               "到原点距离，逗号分隔数组；长度需与 Orientation 一致")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "gen_region_points";
        o.category = "区域生成";
        o.title = "gen_region_points 点集";
        o.params = {
            mk("rows", "Rows", "string", "10,20,30,40"),
            mk("cols", "Columns", "string", "15,15,45,45")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "gen_region_polygon";
        o.category = "区域生成";
        o.title = "gen_region_polygon";
        o.params = {
            mk("rows", "Rows", "string", "10,20,20,30,30,40,40,10"),
            mk("cols", "Columns", "string", "15,15,45,45,70,70,95,95")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "gen_region_polygon_filled";
        o.category = "区域生成";
        o.title = "gen_region_polygon_filled";
        o.params = {
            mk("rows", "Rows", "string", "10,20,20,30,30,40,40,10"),
            mk("cols", "Columns", "string", "15,15,45,45,70,70,95,95")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "region_to_bin";
        o.category = "区域生成";
        o.title = "region_to_bin 区域转二值图";
        o.input = InputKind::Region;
        o.params = {
            mk("foreground_gray", "ForegroundGray", "int", "255"),
            mk("background_gray", "BackgroundGray", "int", "0"),
            mk("width", "Width", "int", "512"),
            mk("height", "Height", "int", "512")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "erosion1";
        o.category = "区域";
        o.title = "erosion1 任意结构元腐蚀";
        o.input = InputKind::Region;
        o.params = {
            mk("struct_element", "StructElement", "enum", "square",
               "square,rectangle,cross,circle"),
            mk("width", "Width", "int", "3"),
            mk("height", "Height", "int", "3"),
            mk("radius", "Radius", "int", "1"),
            mk("iterations", "Iterations", "int", "1")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "dilation1";
        o.category = "区域";
        o.title = "dilation1 任意结构元膨胀";
        o.input = InputKind::Region;
        o.params = {
            mk("struct_element", "StructElement", "enum", "square",
               "square,rectangle,cross,circle"),
            mk("width", "Width", "int", "3"),
            mk("height", "Height", "int", "3"),
            mk("radius", "Radius", "int", "1"),
            mk("iterations", "Iterations", "int", "1")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "erosion2";
        o.category = "区域";
        o.title = "erosion2 任意参考点腐蚀";
        o.input = InputKind::Region;
        o.params = {
            mk("struct_element", "StructElement", "enum", "square",
               "square,rectangle,cross,circle"),
            mk("width", "Width", "int", "3"),
            mk("height", "Height", "int", "3"),
            mk("radius", "Radius", "int", "1"),
            mk("row", "Row", "int", "0"),
            mk("col", "Col", "int", "0"),
            mk("iterations", "Iterations", "int", "1")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "dilation2";
        o.category = "区域";
        o.title = "dilation2 任意参考点膨胀";
        o.input = InputKind::Region;
        o.params = {
            mk("struct_element", "StructElement", "enum", "square",
               "square,rectangle,cross,circle"),
            mk("width", "Width", "int", "3"),
            mk("height", "Height", "int", "3"),
            mk("radius", "Radius", "int", "1"),
            mk("row", "Row", "int", "0"),
            mk("col", "Col", "int", "0"),
            mk("iterations", "Iterations", "int", "1")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "minkowski_add1";
        o.category = "区域";
        o.title = "minkowski_add1 Minkowski加法";
        o.input = InputKind::Region;
        o.params = {
            mk("struct_element", "StructElement", "enum", "square",
               "square,rectangle,cross,circle"),
            mk("width", "Width", "int", "3"),
            mk("height", "Height", "int", "3"),
            mk("radius", "Radius", "int", "1"),
            mk("iterations", "Iterations", "int", "1")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "minkowski_sub1";
        o.category = "区域";
        o.title = "minkowski_sub1 Minkowski减法";
        o.input = InputKind::Region;
        o.params = {
            mk("struct_element", "StructElement", "enum", "square",
               "square,rectangle,cross,circle"),
            mk("width", "Width", "int", "3"),
            mk("height", "Height", "int", "3"),
            mk("radius", "Radius", "int", "1"),
            mk("iterations", "Iterations", "int", "1")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "minkowski_add2";
        o.category = "区域";
        o.title = "minkowski_add2 指定参考点Minkowski加法";
        o.input = InputKind::Region;
        o.params = {
            mk("struct_element", "StructElement", "enum", "square",
               "square,rectangle,cross,circle"),
            mk("width", "Width", "int", "3"),
            mk("height", "Height", "int", "3"),
            mk("radius", "Radius", "int", "1"),
            mk("row", "Row", "int", "0"),
            mk("col", "Col", "int", "0"),
            mk("iterations", "Iterations", "int", "1")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "minkowski_sub2";
        o.category = "区域";
        o.title = "minkowski_sub2 指定参考点Minkowski减法";
        o.input = InputKind::Region;
        o.params = {
            mk("struct_element", "StructElement", "enum", "square",
               "square,rectangle,cross,circle"),
            mk("width", "Width", "int", "3"),
            mk("height", "Height", "int", "3"),
            mk("radius", "Radius", "int", "1"),
            mk("row", "Row", "int", "0"),
            mk("col", "Col", "int", "0"),
            mk("iterations", "Iterations", "int", "1")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "opening";
        o.category = "区域";
        o.title = "opening 任意结构元开运算";
        o.input = InputKind::Region;
        o.params = {
            mk("struct_element", "StructElement", "enum", "square",
               "square,rectangle,cross,circle"),
            mk("width", "Width", "int", "3"),
            mk("height", "Height", "int", "3"),
            mk("radius", "Radius", "int", "1")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "top_hat";
        o.category = "区域";
        o.title = "top_hat 区域顶帽";
        o.input = InputKind::Region;
        o.params = {
            mk("struct_element", "StructElement", "enum", "square",
               "square,rectangle,cross,circle"),
            mk("width", "Width", "int", "3"),
            mk("height", "Height", "int", "3"),
            mk("radius", "Radius", "int", "1")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "bottom_hat";
        o.category = "区域";
        o.title = "bottom_hat 区域底帽";
        o.input = InputKind::Region;
        o.params = {
            mk("struct_element", "StructElement", "enum", "square",
               "square,rectangle,cross,circle"),
            mk("width", "Width", "int", "3"),
            mk("height", "Height", "int", "3"),
            mk("radius", "Radius", "int", "1")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "closing";
        o.category = "区域";
        o.title = "closing 任意结构元闭运算";
        o.input = InputKind::Region;
        o.params = {
            mk("struct_element", "StructElement", "enum", "square",
               "square,rectangle,cross,circle"),
            mk("width", "Width", "int", "3"),
            mk("height", "Height", "int", "3"),
            mk("radius", "Radius", "int", "1")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "hit_or_miss";
        o.category = "区域";
        o.title = "hit_or_miss 击中击不中";
        o.input = InputKind::Region;
        o.params = {
            mk("se1_width", "SE1Width", "int", "1"),
            mk("se1_height", "SE1Height", "int", "1"),
            mk("se2_width", "SE2Width", "int", "3"),
            mk("se2_height", "SE2Height", "int", "3"),
            mk("row", "Row", "int", "1"),
            mk("column", "Column", "int", "1")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "fast_threshold";
        o.category = "区域";
        o.title = "fast_threshold 快速阈值";
        o.input = InputKind::Image;
        o.params = {
            mk("min_gray", "MinGray", "double", "128"),
            mk("max_gray", "MaxGray", "double", "255"),
            mk("min_size", "MinSize", "int", "20")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "hysteresis_threshold";
        o.category = "区域";
        o.title = "hysteresis_threshold 滞后阈值";
        o.input = InputKind::Image;
        o.params = {
            mk("low", "Low", "double", "30"),
            mk("high", "High", "double", "60"),
            mk("max_length", "MaxLength", "int", "10")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "auto_threshold";
        o.category = "区域";
        o.title = "auto_threshold 自动阈值";
        o.input = InputKind::Image;
        o.params = {mk("sigma", "Sigma", "double", "2.0")};
        ops.push_back(o);
    }

    // (comment)
    {
        OpSpec o;
        o.id = "dilation_circle";
        o.category = "区域";
        o.title = "dilation_circle";
        o.input = InputKind::ImageAndRegion;
        o.params = {mk("radius", "Radius", "double", "3.5")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "opening_circle";
        o.category = "区域";
        o.title = "opening_circle 圆开运算";
        o.input = InputKind::ImageAndRegion;
        o.params = {mk("radius", "Radius", "double", "3.5")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "closing_circle";
        o.category = "区域";
        o.title = "closing_circle 圆闭运算";
        o.input = InputKind::ImageAndRegion;
        o.params = {mk("radius", "Radius", "double", "3.5")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "gray_opening";
        o.category = "区域";
        o.title = "gray_opening";
        o.params = {
            mk("width", "Width", "int", "5"), mk("height", "Height", "int", "5")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "gray_closing";
        o.category = "区域";
        o.title = "gray_closing";
        o.params = {
            mk("width", "Width", "int", "5"), mk("height", "Height", "int", "5")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "gray_opening_rect";
        o.category = "区域";
        o.title = "gray_opening_rect";
        o.params = {
            mk("mask_height", "MaskHeight", "int", "5"),
            mk("mask_width", "MaskWidth", "int", "7")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "gray_erosion_rect";
        o.category = "区域";
        o.title = "gray_erosion_rect 矩形灰度腐蚀";
        o.params = {
            mk("mask_height", "MaskHeight", "int", "5"),
            mk("mask_width", "MaskWidth", "int", "7")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "dyn_threshold";
        o.category = "区域";
        o.title = "dyn_threshold";
        o.params = {
            mk("offset", "Offset", "double", "10"),
            mk("light_dark", "LightDark", "enum", "light",
               "light,dark,equal,not_equal"),
            mk("mean_width", "MeanWidth", "int", "5"),
            mk("mean_height", "MeanHeight", "int", "5")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "binary_threshold";
        o.category = "区域";
        o.title = "binary_threshold";
        o.params = {
            mk("method", "Method", "enum", "max_separability",
               "max_separability,smooth_histo"),
            mk("light_dark", "LightDark", "enum", "light", "light,dark")};
        ops.push_back(o);
    }

    // ---------------------------------------------------------------- 特征（几何）
    {
        OpSpec o;
        o.id = "smallest_rectangle1";
        o.category = "特征";
        o.title = "smallest_rectangle1";
        o.input = InputKind::Region;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "smallest_rectangle2";
        o.category = "特征";
        o.title = "smallest_rectangle2";
        o.input = InputKind::Region;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "smallest_circle";
        o.category = "特征";
        o.title = "smallest_circle";
        o.input = InputKind::Region;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "area_center";
        o.category = "特征";
        o.title = "area_center";
        o.input = InputKind::Region;
        ops.push_back(o);
    }

    // ---------------------------------------------------------------- 2D Metrology
    auto metrologyMeasureParams = []() {
        // GUI 参数面板高度有限：只暴露最常用的 4 个测量参数；
        // sigma/threshold/select/transition/... 仍可通过 CLI script 的
        // key=value 传入（fillMetrologyParams 会解析），默认值见实现。
        return std::vector<ParamSpec>{
            mk("handle", "MetrologyHandle", "int", "0",
               {}, "0 = current model"),
            mk("measure_length1", "MeasureLength1", "double", "20.0"),
            mk("measure_length2", "MeasureLength2", "double", "5.0"),
            mk("num_measures", "NumMeasures", "int", "0",
               {}, "0 = auto by measure_distance")};
    };

    {
        OpSpec o;
        o.id = "create_metrology_model";
        o.category = "度量";
        o.title = "create_metrology_model 创建度量模型";
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "set_metrology_model_image_size";
        o.category = "度量";
        o.title = "set_metrology_model_image_size";
        o.params = {
            mk("handle", "MetrologyHandle", "int", "0"),
            mk("width", "Width", "int", "0", {}, "0 = input width"),
            mk("height", "Height", "int", "0", {}, "0 = input height")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "add_metrology_object_circle_measure";
        o.category = "度量";
        o.title = "add_metrology_object_circle_measure 加圆";
        o.params = {mk("row", "Row", "double", "48"),
                    mk("col", "Column", "double", "48"),
                    mk("radius", "Radius", "double", "28")};
        std::vector<ParamSpec> p = metrologyMeasureParams();
        o.params.insert(o.params.end(), p.begin(), p.end());
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "add_metrology_object_ellipse_measure";
        o.category = "度量";
        o.title = "add_metrology_object_ellipse_measure";
        o.params = {mk("row", "Row", "double", "48"),
                    mk("col", "Column", "double", "48"),
                    mk("phi", "Phi", "double", "0.3"),
                    mk("radius1", "Radius1", "double", "30"),
                    mk("radius2", "Radius2", "double", "24")};
        std::vector<ParamSpec> p = metrologyMeasureParams();
        o.params.insert(o.params.end(), p.begin(), p.end());
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "add_metrology_object_line_measure";
        o.category = "度量";
        o.title = "add_metrology_object_line_measure";
        o.params = {mk("row_begin", "RowBegin", "double", "20"),
                    mk("col_begin", "ColumnBegin", "double", "20"),
                    mk("row_end", "RowEnd", "double", "70"),
                    mk("col_end", "ColumnEnd", "double", "70")};
        std::vector<ParamSpec> p = metrologyMeasureParams();
        o.params.insert(o.params.end(), p.begin(), p.end());
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "add_metrology_object_rectangle2_measure";
        o.category = "度量";
        o.title = "add_metrology_object_rectangle2_measure";
        o.params = {mk("row", "Row", "double", "48"),
                    mk("col", "Column", "double", "48"),
                    mk("phi", "Phi", "double", "0.3"),
                    mk("length1", "Length1", "double", "32"),
                    mk("length2", "Length2", "double", "26")};
        std::vector<ParamSpec> p = metrologyMeasureParams();
        o.params.insert(o.params.end(), p.begin(), p.end());
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "add_metrology_object_generic";
        o.category = "度量";
        o.title = "add_metrology_object_generic";
        o.params = {
            mk("shape", "Shape", "enum", "circle",
               "circle,ellipse,line,rectangle2"),
            mk("shape_param", "ShapeParam", "string", "48,48,28",
               {}, "circle row,col,r; ellipse row,col,phi,r1,r2; "
                   "line r0,c0,r1,c1; rectangle2 row,col,phi,l1,l2")};
        std::vector<ParamSpec> p = metrologyMeasureParams();
        o.params.insert(o.params.end(), p.begin(), p.end());
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "apply_metrology_model";
        o.category = "度量";
        o.title = "apply_metrology_model";
        o.params = {mk("handle", "MetrologyHandle", "int", "0")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "get_metrology_object_result";
        o.category = "度量";
        o.title = "get_metrology_object_result";
        o.params = {
            mk("handle", "MetrologyHandle", "int", "0"),
            mk("index", "Index", "string", "all", {}, "all or object index"),
            mk("instance", "Instance", "string", "all", {}, "all or instance index"),            mk("result_type", "ResultType", "enum", "all_param",
               "all_param,score,used_edges"),
            mk("parameter", "Parameter", "enum", "row",
               "row,column,amplitude", "metrology")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "get_metrology_object_result_contour";
        o.category = "度量";
        o.title = "get_metrology_object_result_contour";
        o.params = {mk("handle", "MetrologyHandle", "int", "0"),
                    mk("index", "Index", "string", "all"),
                    mk("instance", "Instance", "string", "all"),
                    mk("resolution", "Resolution", "double", "1.5")};
        ops.push_back(o);
    }

    // ---------------------------------------------------------------- 1D Measuring
    {
        OpSpec o;
        o.id = "gen_measure_rectangle2";
        o.category = "度量";
        o.title = "gen_measure_rectangle2 生成测量对象";
        o.params = {
            mk("row", "Row", "double", "50"),
            mk("col", "Column", "double", "100"),
            mk("phi", "Phi", "double", "0"),
            mk("length1", "Length1", "double", "30", {},
               "half length along Phi (profile direction)"),
            mk("length2", "Length2", "double", "5", {},
               "half width perpendicular to Phi"),
            mk("width", "Width", "int", "0", {}, "0 = input width"),
            mk("height", "Height", "int", "0", {}, "0 = input height"),
            mk("interpolation", "Interpolation", "enum", "bilinear",
               "nearest_neighbor,bilinear,bicubic")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "measure_pos";
        o.category = "度量";
        o.title = "measure_pos 1D 边缘";
        o.params = {
            mk("handle", "MeasureHandle", "int", "0", {},
               "0 = current measure handle"),
            mk("sigma", "Sigma", "double", "1.0"),
            mk("threshold", "Threshold", "double", "30"),
            mk("transition", "Transition", "enum", "all",
               "all,positive,negative"),
            mk("select", "Select", "enum", "all", "all,first,last")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "measure_pairs";
        o.category = "度量";
        o.title = "measure_pairs 1D 边缘对";
        o.params = {
            mk("handle", "MeasureHandle", "int", "0", {},
               "0 = current measure handle"),
            mk("sigma", "Sigma", "double", "1.0"),
            mk("threshold", "Threshold", "double", "30"),
            mk("transition", "Transition", "enum", "all",
               "all,positive,negative,all_strongest,positive_strongest,"
               "negative_strongest"),
            mk("select", "Select", "enum", "all", "all,first,last")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "set_fuzzy_measure";
        o.category = "度量";
        o.title = "set_fuzzy_measure 设置模糊函数";
        o.params = {
            mk("handle", "MeasureHandle", "int", "0", {},
               "0 = current measure handle"),
            mk("set_type", "SetType", "enum", "contrast",
               "contrast,gray,position,position_center,position_end,"
               "position_first_edge,position_last_edge,position_pair_center,"
               "position_pair_end,position_first_pair,position_last_pair,size"),
            mk("function", "Function", "string", "0,0,10,1,20,1,40,0", {},
               "fuzzy function as x,y,x,y,...")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "set_fuzzy_measure_norm_pair";
        o.category = "度量";
        o.title = "set_fuzzy_measure_norm_pair 归一化 pair 模糊函数";
        o.params = {
            mk("handle", "MeasureHandle", "int", "0", {},
               "0 = current measure handle"),
            mk("pair_size", "PairSize", "double", "20"),
            mk("set_type", "SetType", "enum", "size",
               "position,position_center,position_end,position_first_edge,"
               "position_last_edge,position_pair_center,position_pair_end,"
               "position_first_pair,position_last_pair,size,size_diff,"
               "size_abs_diff"),
            mk("function", "Function", "string", "0,0,1,1,1.3,0", {},
               "x is relative to pair_size; x,y,x,y,...")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "reset_fuzzy_measure";
        o.category = "度量";
        o.title = "reset_fuzzy_measure 删除模糊函数";
        o.params = {
            mk("handle", "MeasureHandle", "int", "0", {},
               "0 = current measure handle"),
            mk("set_type", "SetType", "string", "contrast")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "fuzzy_measure_pos";
        o.category = "度量";
        o.title = "fuzzy_measure_pos 模糊 1D 边缘";
        o.params = {
            mk("handle", "MeasureHandle", "int", "0", {},
               "0 = current measure handle"),
            mk("sigma", "Sigma", "double", "1.0"),
            mk("amp_thresh", "AmpThresh", "double", "30"),
            mk("fuzzy_thresh", "FuzzyThresh", "double", "0.5"),
            mk("transition", "Transition", "enum", "all",
               "all,positive,negative")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "fuzzy_measure_pairs";
        o.category = "度量";
        o.title = "fuzzy_measure_pairs 模糊 1D 边缘对";
        o.params = {
            mk("handle", "MeasureHandle", "int", "0", {},
               "0 = current measure handle"),
            mk("sigma", "Sigma", "double", "1.0"),
            mk("amp_thresh", "AmpThresh", "double", "30"),
            mk("fuzzy_thresh", "FuzzyThresh", "double", "0.5"),
            mk("transition", "Transition", "enum", "all",
               "all,positive,negative")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "fuzzy_measure_pairing";
        o.category = "度量";
        o.title = "fuzzy_measure_pairing 模糊配对（允许交叉）";
        o.params = {
            mk("handle", "MeasureHandle", "int", "0", {},
               "0 = current measure handle"),
            mk("sigma", "Sigma", "double", "1.0"),
            mk("amp_thresh", "AmpThresh", "double", "30"),
            mk("fuzzy_thresh", "FuzzyThresh", "double", "0.5"),
            mk("transition", "Transition", "enum", "all",
               "all,positive,negative"),
            mk("pairing", "Pairing", "enum", "no_restriction",
               "no_restriction"),
            mk("num_pairs", "NumPairs", "int", "0", {}, "0 = all")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "close_measure";
        o.category = "度量";
        o.title = "close_measure 释放测量对象";
        o.params = {mk("handle", "MeasureHandle", "int", "0", {},
                       "0 = current measure handle")};
        ops.push_back(o);
    }

    // ---- 库内已实现、此前未注册的算子（2026-12-18 接入） ----
    {
        OpSpec o;
        o.id = "binomial_filter";
        o.category = "滤波器";
        o.title = "binomial_filter 二项式滤波";
        o.params = {
            mk("mask_width", "MaskWidth", "int", "5"),
            mk("mask_height", "MaskHeight", "int", "5")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "gray_dilation_rect";
        o.category = "区域";
        o.title = "gray_dilation_rect 矩形灰度膨胀";
        o.params = {
            mk("mask_height", "MaskHeight", "int", "5"),
            mk("mask_width", "MaskWidth", "int", "7")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "gray_closing_rect";
        o.category = "区域";
        o.title = "gray_closing_rect 矩形灰度闭";
        o.params = {
            mk("mask_height", "MaskHeight", "int", "5"),
            mk("mask_width", "MaskWidth", "int", "7")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "gray_erosion_shape";
        o.category = "滤镜";
        o.title = "gray_erosion_shape 灰度形状形态学";
        o.input = InputKind::Image;
        o.params = {
            mk("mask_height", "MaskHeight", "int", "11"),
            mk("mask_width", "MaskWidth", "int", "11"),
            mk("mask_shape", "MaskShape", "enum", "octagon",
               "octagon,rectangle,rhombus")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "gray_dilation_shape";
        o.category = "滤镜";
        o.title = "gray_dilation_shape 灰度形状形态学";
        o.input = InputKind::Image;
        o.params = {
            mk("mask_height", "MaskHeight", "int", "11"),
            mk("mask_width", "MaskWidth", "int", "11"),
            mk("mask_shape", "MaskShape", "enum", "octagon",
               "octagon,rectangle,rhombus")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "gray_opening_shape";
        o.category = "滤镜";
        o.title = "gray_opening_shape 灰度形状形态学";
        o.input = InputKind::Image;
        o.params = {
            mk("mask_height", "MaskHeight", "int", "11"),
            mk("mask_width", "MaskWidth", "int", "11"),
            mk("mask_shape", "MaskShape", "enum", "octagon",
               "octagon,rectangle,rhombus")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "gray_closing_shape";
        o.category = "滤镜";
        o.title = "gray_closing_shape 灰度形状形态学";
        o.input = InputKind::Image;
        o.params = {
            mk("mask_height", "MaskHeight", "int", "11"),
            mk("mask_width", "MaskWidth", "int", "11"),
            mk("mask_shape", "MaskShape", "enum", "octagon",
               "octagon,rectangle,rhombus")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "gray_erosion";
        o.category = "区域";
        o.title = "gray_erosion 灰度腐蚀";
        o.params = {
            mk("width", "Width", "int", "5"),
            mk("height", "Height", "int", "5", {},
               "平坦圆盘 SE 的宽高（整幅 SE domain，圆内 255、圆外 0）")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "gray_dilation";
        o.category = "区域";
        o.title = "gray_dilation 灰度膨胀";
        o.params = {
            mk("width", "Width", "int", "5"),
            mk("height", "Height", "int", "5", {},
               "平坦圆盘 SE 的宽高（整幅 SE domain，圆内 255、圆外 0）")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "erosion_circle";
        o.category = "区域";
        o.title = "erosion_circle 圆腐蚀";
        o.input = InputKind::ImageAndRegion;
        o.params = {mk("radius", "Radius", "double", "3.5")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "erosion_rectangle1";
        o.category = "区域";
        o.title = "erosion_rectangle1 矩形腐蚀";
        o.input = InputKind::ImageAndRegion;
        o.params = {
            mk("width", "Width", "int", "5"),
            mk("height", "Height", "int", "5")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "dilation_rectangle1";
        o.category = "区域";
        o.title = "dilation_rectangle1 矩形膨胀";
        o.input = InputKind::ImageAndRegion;
        o.params = {
            mk("width", "Width", "int", "5"),
            mk("height", "Height", "int", "5")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "opening_rectangle1";
        o.category = "区域";
        o.title = "opening_rectangle1 矩形开运算";
        o.input = InputKind::ImageAndRegion;
        o.params = {
            mk("width", "Width", "int", "5"),
            mk("height", "Height", "int", "5")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "closing_rectangle1";
        o.category = "区域";
        o.title = "closing_rectangle1 矩形闭运算";
        o.input = InputKind::ImageAndRegion;
        o.params = {
            mk("width", "Width", "int", "5"),
            mk("height", "Height", "int", "5")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "clip_region";
        o.category = "区域";
        o.title = "clip_region 矩形裁剪";
        o.input = InputKind::Region;
        o.params = {
            mk("row1", "Row1", "int", "0"), mk("col1", "Column1", "int", "0"),
            mk("row2", "Row2", "int", "100"),
            mk("col2", "Column2", "int", "100")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "distance_rr_min_dil";
        o.category = "区域";
        o.title = "distance_rr_min_dil 区域最大度量距离";
        o.input = InputKind::Region;
        o.params = {
            mk("second_file", "SecondMaskFile", "string", "", {},
               "第二区域 mask 图路径；空 = 整幅当前图")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "distance_rr_min";
        o.category = "区域";
        o.title = "distance_rr_min 区域轮廓最小距离";
        o.input = InputKind::Region;
        o.params = {
            mk("second_file", "SecondMaskFile", "string", "", {},
               "第二区域 mask 图路径；空 = 整幅当前图")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "get_region_chain";
        o.category = "区域";
        o.title = "get_region_chain 区域边界链码";
        o.input = InputKind::Region;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "get_region_polygon";
        o.category = "区域";
        o.title = "get_region_polygon 区域边界多边形近似";
        o.input = InputKind::Region;
        o.params = {
            mk("tolerance", "Tolerance", "double", "5")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "clip_region_rel";
        o.category = "区域";
        o.title = "clip_region_rel 相对边距裁剪";
        o.input = InputKind::Region;
        o.params = {
            mk("top", "Top", "int", "0"), mk("bottom", "Bottom", "int", "0"),
            mk("left", "Left", "int", "0"), mk("right", "Right", "int", "0")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "fill_up_shape";
        o.category = "区域";
        o.title = "fill_up_shape 按形状填孔";
        o.input = InputKind::Region;
        o.params = {
            mk("feature", "Feature", "enum", "area",
               "area,compactness,convexity,anisometry,phi,ra,rb,inner_radius,"
               "outer_radius"),
            mk("min", "Min", "double", "0"),
            mk("max", "Max", "double", "1e12")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "partition_rectangle";
        o.category = "区域";
        o.title = "partition_rectangle 矩形分区";
        o.input = InputKind::Region;
        o.params = {
            mk("width", "Width", "double", "20"),
            mk("height", "Height", "double", "20")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "rank_region";
        o.category = "区域";
        o.title = "rank_region 邻域秩";
        o.input = InputKind::Region;
        o.params = {
            mk("width", "Width", "int", "3"),
            mk("height", "Height", "int", "3"),
            mk("number", "Number", "int", "1")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "elliptic_axis";
        o.category = "特征";
        o.title = "elliptic_axis 等效椭圆轴";
        o.input = InputKind::Region;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "inner_circle";
        o.category = "特征";
        o.title = "inner_circle 最大内切圆";
        o.input = InputKind::Region;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "inner_rectangle1";
        o.category = "特征";
        o.title = "inner_rectangle1 最大内接矩形";
        o.input = InputKind::Region;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "select_shape_std";
        o.category = "区域";
        o.title = "select_shape_std 标准形状筛选";
        o.input = InputKind::ImageAndRegion;
        o.params = {
            mk("shape", "Shape", "enum", "max_area",
               "max_area,rectangle1", "rectangle2 尚未复刻"),
            mk("percent", "Percent", "double", "50")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "gen_ellipse";
        o.category = "区域生成";
        o.title = "gen_ellipse 椭圆区域";
        o.params = {
            mk("row", "Row", "double", "48"),
            mk("col", "Column", "double", "48"),
            mk("phi", "Phi", "double", "0.3"),
            mk("radius1", "Radius1", "double", "24"),
            mk("radius2", "Radius2", "double", "12")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "gen_region_line";
        o.category = "区域生成";
        o.title = "gen_region_line 线段区域";
        o.params = {
            mk("row1", "Row1", "double", "10"),
            mk("col1", "Column1", "double", "10"),
            mk("row2", "Row2", "double", "80"),
            mk("col2", "Column2", "double", "80")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "get_region_contour";
        o.category = "特征";
        o.title = "get_region_contour 区域轮廓点";
        o.input = InputKind::Region;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "gen_contour_region_xld";
        o.category = "特征";
        o.title = "gen_contour_region_xld 区域转 XLD";
        o.input = InputKind::Region;
        o.params = {
            mk("mode", "Mode", "enum", "center",
               "center,border,border_holes")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "gen_contours_skeleton_xld";
        o.category = "特征";
        o.title = "gen_contours_skeleton_xld 骨架转 XLD";
        o.input = InputKind::Region;
        o.params = {
            mk("length", "Length", "int", "3"),
            mk("mode", "Mode", "enum", "filter", "filter")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "select_contours_xld";
        o.category = "特征";
        o.title = "select_contours_xld 轮廓筛选";
        o.input = InputKind::Contour;
        o.params = {
            mk("feature", "Feature", "enum", "contour_length",
               "contour_length,direction,curvature,closed,open"),
            mk("min1", "Min1", "double", "0"),
            mk("max1", "Max1", "double", "1e9"),
            mk("min2", "Min2", "double", "0"),
            mk("max2", "Max2", "double", "1e9")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "smooth_contours_xld";
        o.category = "特征";
        o.title = "smooth_contours_xld 平滑轮廓";
        o.input = InputKind::Contour;
        o.params = {mk("num_regr_points", "NumRegrPoints", "int", "5")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "gen_polygons_xld";
        o.category = "特征";
        o.title = "gen_polygons_xld 多边形近似";
        o.input = InputKind::Contour;
        o.params = {
            mk("type", "Type", "enum", "ramer", "ramer"),
            mk("alpha", "Alpha", "double", "3.0")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "union1";
        o.category = "区域";
        o.title = "union1 区域并集";
        o.input = InputKind::Regions;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "sort_region";
        o.category = "区域";
        o.title = "sort_region 区域排序";
        o.input = InputKind::Regions;
        o.params = {
            mk("sort_mode", "SortMode", "enum", "first_point",
               "first_point,last_point,upper_left,upper_right,lower_left,"
               "lower_right,character"),
            mk("order", "Order", "enum", "true", "true,false"),
            mk("row_or_column", "RowOrColumn", "enum", "row", "row,column")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "expand_region";
        o.category = "区域";
        o.title = "expand_region 区域扩张";
        o.input = InputKind::Regions;
        o.params = {
            mk("iterations", "Iterations", "string", "1", {},
               "整数或 maximal；ForbiddenArea 暂固定为空"),
            mk("mode", "Mode", "enum", "image", "image,region")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "interjacent";
        o.category = "区域";
        o.title = "interjacent 中间区域";
        o.input = InputKind::Regions;
        o.params = {mk("mode", "Mode", "enum", "border",
                       "border,mixed,medial_axis")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "create_shape_model";
        o.category = "匹配";
        o.title = "create_shape_model 创建形状模型";
        o.params = {
            mk("template_file", "TemplateFile", "string", "", {},
               "空 = 当前输入图；可填模板图路径"),
            mk("num_levels", "NumLevels", "int", "0"),
            mk("angle_start", "AngleStart", "double", "0", {}, "弧度"),
            mk("angle_extent", "AngleExtent", "double", "0", {}, "弧度"),
            mk("optimization", "Optimization", "enum", "auto",
               "auto,none,point_reduction_low,point_reduction_medium,"
               "point_reduction_high"),
            mk("metric", "Metric", "enum", "use_polarity",
               "use_polarity,ignore_global_polarity"),
            mk("auto_contrast", "ContrastAuto", "bool", "true")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "create_scaled_shape_model";
        o.category = "匹配";
        o.title = "create_scaled_shape_model 创建尺度形状模型";
        o.params = {
            mk("template_file", "TemplateFile", "string", "", {},
               "空 = 当前输入图；可填模板图路径"),
            mk("num_levels", "NumLevels", "int", "0"),
            mk("angle_start", "AngleStart", "double", "0", {}, "弧度"),
            mk("angle_extent", "AngleExtent", "double", "0", {}, "弧度"),
            mk("scale_min", "ScaleMin", "double", "0.9"),
            mk("scale_max", "ScaleMax", "double", "1.1"),
            mk("metric", "Metric", "enum", "use_polarity",
               "use_polarity,ignore_global_polarity")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "create_aniso_shape_model";
        o.category = "匹配";
        o.title = "create_aniso_shape_model 创建各向异性形状模型";
        o.params = {
            mk("template_file", "TemplateFile", "string", "", {},
               "空 = 当前输入图；可填模板图路径"),
            mk("angle_start", "AngleStart", "double", "0", {}, "弧度"),
            mk("angle_extent", "AngleExtent", "double", "0", {}, "弧度"),
            mk("scale_row_min", "ScaleRowMin", "double", "0.9"),
            mk("scale_row_max", "ScaleRowMax", "double", "1.1"),
            mk("scale_col_min", "ScaleColMin", "double", "0.9"),
            mk("scale_col_max", "ScaleColMax", "double", "1.1")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "adapt_shape_model_high_noise";
        o.category = "匹配";
        o.title = "adapt_shape_model_high_noise 高噪声模型自适应";
        o.params = {
            mk("handle", "ModelHandle", "int", "0", {},
               "0 = 最近创建的形状模型"),
            mk("gen_param", "GenParam", "enum", "all",
               "all,lowest_level")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "find_shape_model";
        o.category = "匹配";
        o.title = "find_shape_model 形状匹配";
        o.params = {
            mk("handle", "ModelHandle", "int", "0", {},
               "0 = 当前基本形状模型"),
            mk("angle_start", "AngleStart", "double", "0", {}, "弧度"),
            mk("angle_extent", "AngleExtent", "double", "0", {}, "弧度"),
            mk("min_score", "MinScore", "double", "0.5"),
            mk("num_matches", "NumMatches", "int", "1"),
            mk("max_overlap", "MaxOverlap", "double", "0.5"),
            mk("sub_pixel", "SubPixel", "string", "least_squares")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "find_scaled_shape_model";
        o.category = "匹配";
        o.title = "find_scaled_shape_model 尺度形状匹配";
        o.params = {
            mk("handle", "ModelHandle", "int", "0", {},
               "0 = 当前尺度形状模型"),
            mk("angle_start", "AngleStart", "double", "0", {}, "弧度"),
            mk("angle_extent", "AngleExtent", "double", "0", {}, "弧度"),
            mk("scale_min", "ScaleMin", "double", "0.9"),
            mk("scale_max", "ScaleMax", "double", "1.1"),
            mk("min_score", "MinScore", "double", "0.5"),
            mk("num_matches", "NumMatches", "int", "1")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "find_aniso_shape_model";
        o.category = "匹配";
        o.title = "find_aniso_shape_model 各向异性形状匹配";
        o.params = {
            mk("handle", "ModelHandle", "int", "0", {},
               "0 = 当前各向异性形状模型"),
            mk("angle_start", "AngleStart", "double", "0", {}, "弧度"),
            mk("angle_extent", "AngleExtent", "double", "0", {}, "弧度"),
            mk("scale_row_min", "ScaleRowMin", "double", "0.9"),
            mk("scale_row_max", "ScaleRowMax", "double", "1.1"),
            mk("scale_col_min", "ScaleColMin", "double", "0.9"),
            mk("scale_col_max", "ScaleColMax", "double", "1.1")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "create_ncc_model";
        o.category = "匹配";
        o.title = "create_ncc_model 创建 NCC 模型";
        o.params = {
            mk("template_file", "TemplateFile", "string", "", {},
               "空 = 当前输入图；可填模板图路径"),
            mk("num_levels", "NumLevels", "int", "0"),
            mk("angle_start", "AngleStart", "double", "0", {}, "弧度"),
            mk("angle_extent", "AngleExtent", "double", "0", {}, "弧度"),
            mk("angle_step", "AngleStep", "double", "0", {}, "弧度"),
            mk("metric", "Metric", "enum", "use_polarity",
               "use_polarity,ignore_global_polarity")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "find_ncc_model";
        o.category = "匹配";
        o.title = "find_ncc_model NCC 匹配";
        o.params = {
            mk("handle", "ModelHandle", "int", "0", {},
               "0 = 当前 NCC 模型"),
            mk("angle_start", "AngleStart", "double", "0", {}, "弧度"),
            mk("angle_extent", "AngleExtent", "double", "0", {}, "弧度"),
            mk("min_score", "MinScore", "double", "0.5"),
            mk("num_matches", "NumMatches", "int", "1"),
            mk("max_overlap", "MaxOverlap", "double", "0.5"),
            mk("sub_pixel", "SubPixel", "string", "interpolation")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "create_planar_uncalib_deformable_model";
        o.category = "匹配";
        o.title = "create_planar_uncalib_deformable_model 创建未标定平面可变形模型";
        o.params = {
            mk("template_file", "TemplateFile", "string", "", {},
               "空 = 当前输入图；可填模板图路径"),
            mk("angle_start", "AngleStart", "double", "-0.4", {}, "弧度"),
            mk("angle_extent", "AngleExtent", "double", "0.8", {}, "弧度"),
            mk("scale_r_min", "ScaleRMin", "double", "0.9"),
            mk("scale_r_max", "ScaleRMax", "double", "1.1"),
            mk("scale_c_min", "ScaleCMin", "double", "0.9"),
            mk("scale_c_max", "ScaleCMax", "double", "1.1")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "create_planar_calib_deformable_model";
        o.category = "匹配";
        o.title = "create_planar_calib_deformable_model 创建已标定平面可变形模型";
        o.params = {
            mk("template_file", "TemplateFile", "string", "", {},
               "空 = 当前输入图；可填模板图路径"),
            mk("angle_start", "AngleStart", "double", "-0.4", {}, "弧度"),
            mk("angle_extent", "AngleExtent", "double", "0.8", {}, "弧度"),
            mk("cam", "CamParam", "string", "", {},
               "f,k,sx,sy,cx,cy,w,h；空 = 按模板尺寸生成"),
            mk("pose", "ReferencePose", "string", "0,0,0.5,0,0,0", {},
               "x,y,z,rx,ry,rz"),
            mk("scale_r_min", "ScaleRMin", "double", "0.9"),
            mk("scale_r_max", "ScaleRMax", "double", "1.1")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "find_planar_uncalib_deformable_model";
        o.category = "匹配";
        o.title = "find_planar_uncalib_deformable_model 未标定平面可变形匹配";
        o.params = {
            mk("handle", "ModelHandle", "int", "0", {},
               "0 = 当前平面可变形模型"),
            mk("angle_start", "AngleStart", "double", "-0.4", {}, "弧度"),
            mk("angle_extent", "AngleExtent", "double", "0.8", {}, "弧度"),
            mk("scale_r_min", "ScaleRMin", "double", "0.9"),
            mk("scale_r_max", "ScaleRMax", "double", "1.1"),
            mk("min_score", "MinScore", "double", "0.5"),
            mk("num_matches", "NumMatches", "int", "1")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "find_planar_calib_deformable_model";
        o.category = "匹配";
        o.title = "find_planar_calib_deformable_model 已标定平面可变形匹配";
        o.params = {
            mk("handle", "ModelHandle", "int", "0", {},
               "0 = 当前平面可变形模型"),
            mk("angle_start", "AngleStart", "double", "-0.4", {}, "弧度"),
            mk("angle_extent", "AngleExtent", "double", "0.8", {}, "弧度"),
            mk("scale_r_min", "ScaleRMin", "double", "0.9"),
            mk("scale_r_max", "ScaleRMax", "double", "1.1"),
            mk("min_score", "MinScore", "double", "0.5"),
            mk("num_matches", "NumMatches", "int", "1")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "union2";
        o.category = "区域";
        o.title = "union2 两组区域并集";
        o.input = InputKind::Regions;
        o.params = {
            mk("second_file", "SecondMaskFile", "string", "", {},
               "第二操作数 mask 图；空 = 输入图像全图 domain")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "intersection";
        o.category = "区域";
        o.title = "intersection 区域交集";
        o.input = InputKind::Regions;
        o.params = {
            mk("second_file", "SecondMaskFile", "string", "", {},
               "第二操作数 mask 图；空 = 输入图像全图 domain")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "difference";
        o.category = "区域";
        o.title = "difference 区域差集";
        o.input = InputKind::Regions;
        o.params = {
            mk("second_file", "SecondMaskFile", "string", "", {},
               "第二操作数 mask 图；空 = 输入图像全图 domain")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "symm_difference";
        o.category = "区域";
        o.title = "symm_difference 区域对称差";
        o.input = InputKind::Regions;
        o.params = {
            mk("second_file", "SecondMaskFile", "string", "", {},
               "第二操作数 mask 图；空 = 输入图像全图 domain")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "complement";
        o.category = "区域";
        o.title = "complement 区域补集";
        o.input = InputKind::Region;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "select_shape_proto";
        o.category = "区域";
        o.title = "select_shape_proto 相对 Pattern 筛选";
        o.input = InputKind::Regions;
        o.params = {
            mk("pattern_file", "PatternMaskFile", "string", "", {},
               "Pattern mask 图；空 = 输入图像全图 domain"),
            mk("feature", "Feature", "enum", "covers",
               "covers,fits,overlaps_abs,overlaps_rel,distance_center,"
               "distance_contour,distance_dilate"),
            mk("min", "Min", "double", "0"),
            mk("max", "Max", "double", "1e12")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "depth_from_focus";
        o.category = "3D";
        o.title = "depth_from_focus 聚焦深度";
        o.params = {
            mk("images", "Images", "string", "", {},
               "逗号分隔图像路径；空 = 当前输入图"),
            mk("filter", "Filter", "enum", "highpass",
               "highpass,bandpass,highpass_compass"),
            mk("mask_width", "MaskWidth", "int", "0"),
            mk("mask_height", "MaskHeight", "int", "0"),
            mk("interpolation", "Interpolation", "bool", "false"),
            mk("selection", "Selection", "enum", "next_maximum",
               "next_maximum,local")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "select_grayvalues_from_channels";
        o.category = "3D";
        o.title = "select_grayvalues_from_channels 按索引选通道";
        o.params = {
            mk("images", "Images", "string", "", {},
               "逗号分隔通道图路径；空 = 当前输入图"),
            mk("index_file", "IndexFile", "string", "", {},
               "索引图路径；空 = 当前输入图")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "photometric_stereo";
        o.category = "3D";
        o.title = "photometric_stereo 光度立体";
        o.params = {
            mk("images", "Images", "string", "", {},
               "逗号分隔图像路径；空 = 当前输入图复制 3 份"),
            mk("slants", "Slants", "string", "45,45,45", {},
               "逗号分隔，单位度"),
            mk("tilts", "Tilts", "string", "0,120,240", {},
               "逗号分隔，单位度"),
            mk("result_types", "ResultTypes", "string", "all", {},
               "all/height_field/gradient/normalized_gradient/albedo 逗号分隔"),
            mk("method", "Method", "enum", "poisson",
               "poisson,fft_cyclic,rft_cyclic,fft_mirrored,rft_mirrored"),
            mk("domain", "Domain", "string", "", {},
               "空或 HALCON Domain 字符串，如 same,row,col,radius")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "derivate_vector_field";
        o.category = "滤波器";
        o.title = "derivate_vector_field 向量场导数";
        o.params = {
            mk("row_file", "RowFile", "string", "", {},
               "Row 分量图路径；空 = 当前输入图"),
            mk("col_file", "ColFile", "string", "", {},
               "Col 分量图路径；空 = 当前输入图"),
            mk("component", "Component", "enum", "curl",
               "curl,divergence,mean_curvature,gauss_curvature"),
            mk("sigma", "Sigma", "double", "1.0")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "bit_and";
        o.category = "位运算";
        o.title = "bit_and 逐位与";
        o.params = {mk("second_file", "SecondImageFile", "string", "", {},
                       "第二幅图；空 = 当前输入图")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "bit_or";
        o.category = "位运算";
        o.title = "bit_or 逐位或";
        o.params = {mk("second_file", "SecondImageFile", "string", "", {},
                       "第二幅图；空 = 当前输入图")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "bit_xor";
        o.category = "位运算";
        o.title = "bit_xor 逐位异或";
        o.params = {mk("second_file", "SecondImageFile", "string", "", {},
                       "第二幅图；空 = 当前输入图")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "bit_not";
        o.category = "位运算";
        o.title = "bit_not 逐位取反";
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "bit_lshift";
        o.category = "位运算";
        o.title = "bit_lshift 左移";
        o.params = {mk("shift", "Shift", "int", "1")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "bit_rshift";
        o.category = "位运算";
        o.title = "bit_rshift 右移";
        o.params = {mk("shift", "Shift", "int", "1")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "bit_mask";
        o.category = "位运算";
        o.title = "bit_mask 逐位与固定掩码";
        o.params = {mk("mask", "BitMask", "int", "15")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "bit_slice";
        o.category = "位运算";
        o.title = "bit_slice 提取位层";
        o.params = {mk("bit", "Bit", "int", "1")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "abs_image";
        o.category = "算术";
        o.title = "abs_image 像素绝对值";
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "invert_image";
        o.category = "算术";
        o.title = "invert_image 像素反转";
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "sqrt_image";
        o.category = "算术";
        o.title = "sqrt_image 平方根";
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "min_image";
        o.category = "算术";
        o.title = "min_image 逐像素最小值";
        o.params = {mk("second_file", "SecondImageFile", "string", "", {},
                       "第二幅图；空 = 当前输入图")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "max_image";
        o.category = "算术";
        o.title = "max_image 逐像素最大值";
        o.params = {mk("second_file", "SecondImageFile", "string", "", {},
                       "第二幅图；空 = 当前输入图")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "exp_image";
        o.category = "算术";
        o.title = "exp_image 指数";
        o.params = {mk("base", "Base", "string", "e", {},
                       "e 或数字（>0 且 !=1）")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "log_image";
        o.category = "算术";
        o.title = "log_image 对数";
        o.params = {mk("base", "Base", "string", "e", {},
                       "e 或数字（>0 且 !=1）")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "pow_image";
        o.category = "算术";
        o.title = "pow_image 幂";
        o.params = {mk("exponent", "Exponent", "double", "2.0")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "sin_image";
        o.category = "算术";
        o.title = "sin_image 正弦";
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "cos_image";
        o.category = "算术";
        o.title = "cos_image 余弦";
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "tan_image";
        o.category = "算术";
        o.title = "tan_image 正切";
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "asin_image";
        o.category = "算术";
        o.title = "asin_image 反正弦";
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "acos_image";
        o.category = "算术";
        o.title = "acos_image 反余弦";
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "atan_image";
        o.category = "算术";
        o.title = "atan_image 反正切";
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "atan2_image";
        o.category = "算术";
        o.title = "atan2_image 四象限反正切";
        o.params = {mk("second_file", "SecondImageFile", "string", "", {},
                       "ImageX 路径；空 = 当前输入图（当前图为 ImageY）")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "add_image";
        o.category = "算术";
        o.title = "add_image 图像相加";
        o.params = {
            mk("second_file", "SecondImageFile", "string", "", {},
               "第二幅图；空 = 当前输入图"),
            mk("mult", "Mult", "double", "1.0"),
            mk("add", "Add", "double", "0.0")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "sub_image";
        o.category = "算术";
        o.title = "sub_image 图像相减";
        o.params = {
            mk("second_file", "SecondImageFile", "string", "", {},
               "减数图；空 = 当前输入图（当前图为被减数）"),
            mk("mult", "Mult", "double", "1.0"),
            mk("add", "Add", "double", "0.0")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "mult_image";
        o.category = "算术";
        o.title = "mult_image 图像相乘";
        o.params = {
            mk("second_file", "SecondImageFile", "string", "", {},
               "第二幅图；空 = 当前输入图"),
            mk("mult", "Mult", "double", "1.0"),
            mk("add", "Add", "double", "0.0")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "div_image";
        o.category = "算术";
        o.title = "div_image 图像相除";
        o.params = {
            mk("second_file", "SecondImageFile", "string", "", {},
               "除数图；空 = 当前输入图（当前图为被除数）"),
            mk("mult", "Mult", "double", "1.0"),
            mk("add", "Add", "double", "0.0")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "abs_diff_image";
        o.category = "算术";
        o.title = "abs_diff_image 绝对差";
        o.params = {
            mk("second_file", "SecondImageFile", "string", "", {},
               "第二幅图；空 = 当前输入图"),
            mk("mult", "Mult", "double", "1.0")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "scale_image";
        o.category = "算术";
        o.title = "scale_image 线性缩放";
        o.params = {
            mk("mult", "Mult", "double", "1.0"),
            mk("add", "Add", "double", "0.0")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "gamma_image";
        o.category = "算术";
        o.title = "gamma_image 广义 gamma 编解码";
        o.params = {
            mk("gamma", "Gamma", "double", "0.416666666667"),
            mk("offset", "Offset", "double", "0.055"),
            mk("threshold", "Threshold", "double", "0.0031308"),
            mk("max_gray", "MaxGray", "double", "255.0"),
            mk("encode", "Encode", "enum", "true", "true,false")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "scale_image_max";
        o.category = "滤波器";
        o.title = "scale_image_max 动态范围拉伸到 byte";
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "equ_histo_image";
        o.category = "滤波器";
        o.title = "equ_histo_image 直方图均衡";
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "emphasize";
        o.category = "滤波器";
        o.title = "emphasize 高频增强";
        o.params = {
            mk("mask_width", "MaskWidth", "int", "7"),
            mk("mask_height", "MaskHeight", "int", "7"),
            mk("factor", "Factor", "double", "1.0")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "illuminate";
        o.category = "滤波器";
        o.title = "illuminate 光照校正";
        o.params = {
            mk("mask_width", "MaskWidth", "int", "101"),
            mk("mask_height", "MaskHeight", "int", "101"),
            mk("factor", "Factor", "double", "0.7")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "mirror_image";
        o.category = "图像";
        o.title = "mirror_image 镜像";
        o.params = {mk("mode", "Mode", "enum", "row", "row,column,diagonal")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "prewitt_amp";
        o.category = "边缘";
        o.title = "prewitt_amp Prewitt 边缘幅度";
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "kirsch_amp";
        o.category = "边缘";
        o.title = "kirsch_amp Kirsch 边缘幅度";
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "roberts";
        o.category = "边缘";
        o.title = "roberts Roberts 梯度";
        o.params = {mk("filter_type", "FilterType", "enum", "roberts_max",
                       "roberts_max,gradient_max,gradient_sum")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "copy_image";
        o.category = "图像";
        o.title = "copy_image 复制图像";
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "get_image_size";
        o.category = "图像";
        o.title = "get_image_size 图像尺寸";
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "get_image_type";
        o.category = "图像";
        o.title = "get_image_type 图像类型";
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "gen_image_const";
        o.category = "图像";
        o.title = "gen_image_const 生成零图像";
        o.params = {
            mk("type", "Type", "enum", "byte", "byte,int1,int2,uint2,int4,real"),
            mk("width", "Width", "int", "512"),
            mk("height", "Height", "int", "512")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "gen_image_proto";
        o.category = "图像";
        o.title = "gen_image_proto 生成常量图";
        o.params = {mk("grayval", "Grayval", "double", "0.0")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "gen_image_gray_ramp";
        o.category = "图像";
        o.title = "gen_image_gray_ramp 生成灰度斜坡";
        o.params = {
            mk("alpha", "Alpha", "double", "1.0"),
            mk("beta", "Beta", "double", "1.0"),
            mk("mean", "Mean", "double", "128.0"),
            mk("row", "Row", "int", "256"),
            mk("column", "Column", "int", "256"),
            mk("width", "Width", "int", "512"),
            mk("height", "Height", "int", "512")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "change_format";
        o.category = "图像";
        o.title = "change_format 改变图像尺寸";
        o.params = {
            mk("width", "Width", "int", "512"),
            mk("height", "Height", "int", "512")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "crop_part";
        o.category = "图像";
        o.title = "crop_part 矩形裁剪（可越界）";
        o.params = {
            mk("row", "Row", "int", "0"),
            mk("column", "Column", "int", "0"),
            mk("width", "Width", "int", "128"),
            mk("height", "Height", "int", "128")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "get_grayval";
        o.category = "图像";
        o.title = "get_grayval 读取像素值";
        o.params = {
            mk("rows", "Rows", "string", "0", {}, "逗号分隔的行坐标"),
            mk("cols", "Cols", "string", "0", {}, "逗号分隔的列坐标")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "set_grayval";
        o.category = "图像";
        o.title = "set_grayval 写入像素值";
        o.params = {
            mk("rows", "Rows", "string", "0", {}, "逗号分隔的行坐标"),
            mk("cols", "Cols", "string", "0", {}, "逗号分隔的列坐标"),
            mk("grayvals", "Grayvals", "string", "0", {}, "逗号分隔的灰度值")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "region_to_label";
        o.category = "图像";
        o.title = "region_to_label 区域转标签图";
        o.input = InputKind::Regions;
        o.params = {
            mk("type", "Type", "enum", "int2", "byte,int2,int4"),
            mk("width", "Width", "int", "512"),
            mk("height", "Height", "int", "512")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "gen_empty_region";
        o.category = "区域生成";
        o.title = "gen_empty_region 空区域";
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "gen_checker_region";
        o.category = "区域生成";
        o.title = "gen_checker_region 棋盘区域";
        o.params = {
            mk("width_region", "WidthRegion", "int", "511"),
            mk("height_region", "HeightRegion", "int", "511"),
            mk("width_pattern", "WidthPattern", "int", "64"),
            mk("height_pattern", "HeightPattern", "int", "64")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "gen_grid_region";
        o.category = "区域生成";
        o.title = "gen_grid_region 网格区域";
        o.params = {
            mk("row_steps", "RowSteps", "int", "10"),
            mk("column_steps", "ColumnSteps", "int", "10"),
            mk("type", "Type", "enum", "lines", "lines,points"),
            mk("width", "Width", "int", "512"),
            mk("height", "Height", "int", "512")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "gen_region_runs";
        o.category = "区域生成";
        o.title = "gen_region_runs 由 runs 生成区域";
        o.params = {
            mk("rows", "Row", "string", "0", {}, "逗号分隔的行号"),
            mk("cols_begin", "ColumnBegin", "string", "0", {}, "逗号分隔的列起"),
            mk("cols_end", "ColumnEnd", "string", "0", {}, "逗号分隔的列止")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "label_to_region";
        o.category = "区域生成";
        o.title = "label_to_region 标签图转区域";
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "get_region_points";
        o.category = "区域";
        o.title = "get_region_points 读取区域像素";
        o.input = InputKind::Region;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "get_region_runs";
        o.category = "区域";
        o.title = "get_region_runs 读取区域 runs";
        o.input = InputKind::Region;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "get_region_convex";
        o.category = "区域";
        o.title = "get_region_convex 区域凸包顶点";
        o.input = InputKind::Region;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "gen_region_contour_xld";
        o.category = "区域生成";
        o.title = "gen_region_contour_xld XLD 轮廓转区域";
        o.input = InputKind::Contour;
        o.params = {mk("mode", "Mode", "enum", "filled", "filled,margin")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "gen_region_polygon_xld";
        o.category = "区域生成";
        o.title = "gen_region_polygon_xld XLD 多边形转区域";
        o.input = InputKind::Contour;
        o.params = {mk("mode", "Mode", "enum", "filled", "filled,margin")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "get_contour_xld";
        o.category = "特征";
        o.title = "get_contour_xld 读取轮廓点";
        o.input = InputKind::Contour;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "get_polygon_xld";
        o.category = "特征";
        o.title = "get_polygon_xld 读取多边形点/长度/方向";
        o.input = InputKind::Contour;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "get_lines_xld";
        o.category = "特征";
        o.title = "get_lines_xld 读取多边形线段";
        o.input = InputKind::Contour;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "contour_point_num_xld";
        o.category = "特征";
        o.title = "contour_point_num_xld 轮廓点数";
        o.input = InputKind::Contour;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "test_closed_xld";
        o.category = "特征";
        o.title = "test_closed_xld 轮廓闭合测试";
        o.input = InputKind::Contour;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "smallest_rectangle1_xld";
        o.category = "特征";
        o.title = "smallest_rectangle1_xld 轴对齐包围盒";
        o.input = InputKind::Contour;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "area_center_points_xld";
        o.category = "特征";
        o.title = "area_center_points_xld 点云面积/质心";
        o.input = InputKind::Contour;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "circularity_xld";
        o.category = "特征";
        o.title = "circularity_xld 圆形度";
        o.input = InputKind::Contour;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "compactness_xld";
        o.category = "特征";
        o.title = "compactness_xld 紧致度";
        o.input = InputKind::Contour;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "gen_circle_contour_xld";
        o.category = "特征";
        o.title = "gen_circle_contour_xld 圆/圆弧轮廓";
        o.params = {
            mk("row", "Row", "double", "100.0"),
            mk("column", "Column", "double", "100.0"),
            mk("radius", "Radius", "double", "50.0"),
            mk("start_phi", "StartPhi", "double", "0.0", {}, "弧度"),
            mk("end_phi", "EndPhi", "double", "6.283185307179586", {},
               "弧度"),
            mk("point_order", "PointOrder", "enum", "positive",
               "positive,negative"),
            mk("resolution", "Resolution", "double", "1.0")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "gen_contour_polygon_xld";
        o.category = "特征";
        o.title = "gen_contour_polygon_xld 折线轮廓";
        o.params = {
            mk("rows", "Row", "string", "0,1,2", {}, "逗号分隔的行坐标"),
            mk("cols", "Col", "string", "0,1,0", {}, "逗号分隔的列坐标")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "gen_cross_contour_xld";
        o.category = "特征";
        o.title = "gen_cross_contour_xld 十字轮廓";
        o.params = {
            mk("row", "Row", "double", "100.0"),
            mk("column", "Col", "double", "100.0"),
            mk("size", "Size", "double", "20.0"),
            mk("angle", "Angle", "double", "0.0")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "gen_rectangle2_contour_xld";
        o.category = "特征";
        o.title = "gen_rectangle2_contour_xld 旋转矩形轮廓";
        o.params = {
            mk("row", "Row", "double", "100.0"),
            mk("column", "Column", "double", "100.0"),
            mk("phi", "Phi", "double", "0.0"),
            mk("length1", "Length1", "double", "30.0"),
            mk("length2", "Length2", "double", "20.0")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "query_contour_attribs_xld";
        o.category = "特征";
        o.title = "query_contour_attribs_xld 查询点属性";
        o.input = InputKind::Contour;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "query_contour_global_attribs_xld";
        o.category = "特征";
        o.title = "query_contour_global_attribs_xld 查询全局属性";
        o.input = InputKind::Contour;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "get_contour_attrib_xld";
        o.category = "特征";
        o.title = "get_contour_attrib_xld 读取点属性";
        o.input = InputKind::Contour;
        o.params = {mk("name", "Name", "string", "angle")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "get_contour_global_attrib_xld";
        o.category = "特征";
        o.title = "get_contour_global_attrib_xld 读取全局属性";
        o.input = InputKind::Contour;
        o.params = {mk("name", "Name", "string", "regr_norm_row")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "elliptic_axis_points_xld";
        o.category = "特征";
        o.title = "elliptic_axis_points_xld 点云椭圆轴";
        o.input = InputKind::Contour;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "orientation_points_xld";
        o.category = "特征";
        o.title = "orientation_points_xld 点云方向";
        o.input = InputKind::Contour;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "eccentricity_points_xld";
        o.category = "特征";
        o.title = "eccentricity_points_xld 点云各向异性";
        o.input = InputKind::Contour;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "elliptic_axis_xld";
        o.category = "特征";
        o.title = "elliptic_axis_xld 轮廓椭圆轴";
        o.input = InputKind::Contour;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "eccentricity_xld";
        o.category = "特征";
        o.title = "eccentricity_xld 轮廓偏心率特征";
        o.input = InputKind::Contour;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "height_width_ratio_xld";
        o.category = "特征";
        o.title = "height_width_ratio_xld 包围盒高宽比";
        o.input = InputKind::Contour;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "convexity_xld";
        o.category = "特征";
        o.title = "convexity_xld 凸度";
        o.input = InputKind::Contour;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "smallest_circle_xld";
        o.category = "特征";
        o.title = "smallest_circle_xld 最小外接圆";
        o.input = InputKind::Contour;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "diameter_xld";
        o.category = "特征";
        o.title = "diameter_xld 最大点距";
        o.input = InputKind::Contour;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "test_self_intersection_xld";
        o.category = "特征";
        o.title = "test_self_intersection_xld 自交检测";
        o.input = InputKind::Contour;
        o.params = {mk("close_xld", "CloseXLD", "enum", "true",
                       "true,false")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "get_shape_model_origin";
        o.category = "匹配";
        o.title = "get_shape_model_origin 形状模型原点";
        o.params = {mk("handle", "ModelHandle", "int", "0", {},
                       "0 = 最近创建的形状模型")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "set_shape_model_origin";
        o.category = "匹配";
        o.title = "set_shape_model_origin 设置形状模型原点";
        o.params = {
            mk("handle", "ModelHandle", "int", "0", {},
               "0 = 最近创建的形状模型"),
            mk("row", "Row", "double", "0"),
            mk("column", "Column", "double", "0")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "get_shape_model_params";
        o.category = "匹配";
        o.title = "get_shape_model_params 形状模型参数";
        o.params = {mk("handle", "ModelHandle", "int", "0", {},
                       "0 = 最近创建的形状模型")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "clear_shape_model";
        o.category = "匹配";
        o.title = "clear_shape_model 释放形状模型";
        o.params = {mk("handle", "ModelHandle", "int", "0", {},
                       "0 = 最近创建的形状模型")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "get_ncc_model_origin";
        o.category = "匹配";
        o.title = "get_ncc_model_origin NCC 模型原点";
        o.params = {mk("handle", "ModelHandle", "int", "0", {},
                       "0 = 最近创建的 NCC 模型")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "set_ncc_model_origin";
        o.category = "匹配";
        o.title = "set_ncc_model_origin 设置 NCC 模型原点";
        o.params = {
            mk("handle", "ModelHandle", "int", "0", {},
               "0 = 最近创建的 NCC 模型"),
            mk("row", "Row", "double", "0"),
            mk("column", "Column", "double", "0")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "get_ncc_model_params";
        o.category = "匹配";
        o.title = "get_ncc_model_params NCC 模型参数";
        o.params = {mk("handle", "ModelHandle", "int", "0", {},
                       "0 = 最近创建的 NCC 模型")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "clear_ncc_model";
        o.category = "匹配";
        o.title = "clear_ncc_model 释放 NCC 模型";
        o.params = {mk("handle", "ModelHandle", "int", "0", {},
                       "0 = 最近创建的 NCC 模型")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "get_deformable_model_origin";
        o.category = "匹配";
        o.title = "get_deformable_model_origin 可变形模型原点";
        o.params = {mk("handle", "ModelHandle", "int", "0", {},
                       "0 = 最近创建的可变形模型")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "set_deformable_model_origin";
        o.category = "匹配";
        o.title = "set_deformable_model_origin 设置可变形模型原点";
        o.params = {
            mk("handle", "ModelHandle", "int", "0", {},
               "0 = 最近创建的可变形模型"),
            mk("row", "Row", "double", "0"),
            mk("column", "Column", "double", "0")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "clear_deformable_model";
        o.category = "匹配";
        o.title = "clear_deformable_model 释放可变形模型";
        o.params = {mk("handle", "ModelHandle", "int", "0", {},
                       "0 = 最近创建的可变形模型")};
        ops.push_back(o);
    }

    {
        OpSpec o;
        o.id = "paint_region";
        o.category = "图像";
        o.title = "paint_region 区域绘制到图像";
        o.input = InputKind::ImageAndRegion;
        o.params = {
            mk("grayval", "Grayval", "double", "0"),
            mk("type", "Type", "enum", "fill", "fill,margin")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "overpaint_region";
        o.category = "图像";
        o.title = "overpaint_region 覆盖绘制区域";
        o.input = InputKind::ImageAndRegion;
        o.params = {
            mk("grayval", "Grayval", "double", "0"),
            mk("type", "Type", "enum", "fill", "fill,margin")};
        ops.push_back(o);
    }

    {
        OpSpec o;
        o.id = "area_holes";
        o.category = "特征";
        o.title = "area_holes 区域孔洞面积";
        o.input = InputKind::Regions;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "circularity";
        o.category = "特征";
        o.title = "circularity 圆形度";
        o.input = InputKind::Regions;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "compactness";
        o.category = "特征";
        o.title = "compactness 紧致度";
        o.input = InputKind::Regions;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "connect_and_holes";
        o.category = "特征";
        o.title = "connect_and_holes 连通分量/孔洞数";
        o.input = InputKind::Regions;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "contlength";
        o.category = "特征";
        o.title = "contlength 轮廓长度";
        o.input = InputKind::Regions;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "convexity";
        o.category = "特征";
        o.title = "convexity 凸度";
        o.input = InputKind::Regions;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "eccentricity";
        o.category = "特征";
        o.title = "eccentricity 偏心率特征";
        o.input = InputKind::Regions;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "euler_number";
        o.category = "特征";
        o.title = "euler_number 欧拉数";
        o.input = InputKind::Regions;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "height_width_ratio";
        o.category = "特征";
        o.title = "height_width_ratio 高宽比";
        o.input = InputKind::Regions;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "moments_region_2nd";
        o.category = "特征";
        o.title = "moments_region_2nd 二阶矩";
        o.input = InputKind::Regions;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "moments_region_2nd_invar";
        o.category = "特征";
        o.title = "moments_region_2nd_invar 二阶不变矩";
        o.input = InputKind::Regions;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "moments_region_2nd_rel_invar";
        o.category = "特征";
        o.title = "moments_region_2nd_rel_invar 二阶相对不变矩";
        o.input = InputKind::Regions;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "moments_region_3rd";
        o.category = "特征";
        o.title = "moments_region_3rd 三阶矩";
        o.input = InputKind::Regions;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "moments_region_3rd_invar";
        o.category = "特征";
        o.title = "moments_region_3rd_invar 三阶不变矩";
        o.input = InputKind::Regions;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "moments_region_central";
        o.category = "特征";
        o.title = "moments_region_central 中心矩";
        o.input = InputKind::Regions;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "moments_region_central_invar";
        o.category = "特征";
        o.title = "moments_region_central_invar 中心不变矩";
        o.input = InputKind::Regions;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "orientation_region";
        o.category = "特征";
        o.title = "orientation_region 区域方向";
        o.input = InputKind::Regions;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "rectangularity";
        o.category = "特征";
        o.title = "rectangularity 矩形度";
        o.input = InputKind::Regions;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "roundness";
        o.category = "特征";
        o.title = "roundness 圆度特征";
        o.input = InputKind::Regions;
        ops.push_back(o);
    }

    {
        OpSpec o;
        o.id = "hom_mat2d_identity";
        o.category = "变换";
        o.title = "hom_mat2d_identity 2D 变换单位矩阵";
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "hom_mat3d_project";
        o.category = "变换";
        o.title = "hom_mat3d_project 3D仿射投影到2D射影矩阵";
        o.params = {
            mk("hom_mat3d", "HomMat3D", "string", "1,0,0,0,0,1,0,0,0,0,1,0",
               {}, "12 元组 3x4 3D 仿射矩阵"),
            mk("principal_point_row", "PrincipalPointRow", "double", "0"),
            mk("principal_point_col", "PrincipalPointCol", "double", "0"),
            mk("focus", "Focus", "double", "1")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "hom_mat2d_translate";
        o.category = "变换";
        o.title = "hom_mat2d_translate 2D 平移";
        o.params = {
            mk("matrix", "Matrix", "string", "1,0,0,0,1,0", {}, "6 元组 [a,b,Tx,c,d,Ty]"),
            mk("tx", "Tx", "double", "0"),
            mk("ty", "Ty", "double", "0")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "hom_mat2d_translate_local";
        o.category = "变换";
        o.title = "hom_mat2d_translate_local 局部平移";
        o.params = {
            mk("matrix", "Matrix", "string", "1,0,0,0,1,0", {}, "6 元组 [a,b,Tx,c,d,Ty]"),
            mk("tx", "Tx", "double", "0"),
            mk("ty", "Ty", "double", "0")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "hom_mat2d_rotate";
        o.category = "变换";
        o.title = "hom_mat2d_rotate 2D 旋转";
        o.params = {
            mk("matrix", "Matrix", "string", "1,0,0,0,1,0", {}, "6 元组 [a,b,Tx,c,d,Ty]"),
            mk("phi", "Phi", "double", "0"),
            mk("px", "Px", "double", "0"),
            mk("py", "Py", "double", "0")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "hom_mat2d_rotate_local";
        o.category = "变换";
        o.title = "hom_mat2d_rotate_local 局部旋转";
        o.params = {
            mk("matrix", "Matrix", "string", "1,0,0,0,1,0", {}, "6 元组 [a,b,Tx,c,d,Ty]"),
            mk("phi", "Phi", "double", "0")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "hom_mat2d_scale";
        o.category = "变换";
        o.title = "hom_mat2d_scale 2D 缩放";
        o.params = {
            mk("matrix", "Matrix", "string", "1,0,0,0,1,0", {}, "6 元组 [a,b,Tx,c,d,Ty]"),
            mk("sx", "Sx", "double", "1"),
            mk("sy", "Sy", "double", "1"),
            mk("px", "Px", "double", "0"),
            mk("py", "Py", "double", "0")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "hom_mat2d_scale_local";
        o.category = "变换";
        o.title = "hom_mat2d_scale_local 局部缩放";
        o.params = {
            mk("matrix", "Matrix", "string", "1,0,0,0,1,0", {}, "6 元组 [a,b,Tx,c,d,Ty]"),
            mk("sx", "Sx", "double", "1"),
            mk("sy", "Sy", "double", "1")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "hom_mat2d_slant";
        o.category = "变换";
        o.title = "hom_mat2d_slant 2D 斜切";
        o.params = {
            mk("matrix", "Matrix", "string", "1,0,0,0,1,0", {}, "6 元组 [a,b,Tx,c,d,Ty]"),
            mk("theta", "Theta", "double", "0"),
            mk("axis", "Axis", "enum", "x", "x,y"),
            mk("px", "Px", "double", "0"),
            mk("py", "Py", "double", "0")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "hom_mat2d_slant_local";
        o.category = "变换";
        o.title = "hom_mat2d_slant_local 局部斜切";
        o.params = {
            mk("matrix", "Matrix", "string", "1,0,0,0,1,0", {}, "6 元组 [a,b,Tx,c,d,Ty]"),
            mk("theta", "Theta", "double", "0"),
            mk("axis", "Axis", "enum", "x", "x,y")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "hom_mat2d_reflect";
        o.category = "变换";
        o.title = "hom_mat2d_reflect 2D 反射(轴过两点)";
        o.params = {
            mk("matrix", "Matrix", "string", "1,0,0,0,1,0", {}, "6 元组 [a,b,Tx,c,d,Ty]"),
            mk("px", "Px", "double", "0"),
            mk("py", "Py", "double", "0"),
            mk("qx", "Qx", "double", "0"),
            mk("qy", "Qy", "double", "1")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "hom_mat2d_reflect_local";
        o.category = "变换";
        o.title = "hom_mat2d_reflect_local 局部反射";
        o.params = {
            mk("matrix", "Matrix", "string", "1,0,0,0,1,0", {}, "6 元组 [a,b,Tx,c,d,Ty]"),
            mk("px", "Px", "double", "0"),
            mk("py", "Py", "double", "1")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "hom_mat2d_compose";
        o.category = "变换";
        o.title = "hom_mat2d_compose 矩阵复合";
        o.params = {
            mk("left", "Left", "string", "1,0,0,0,1,0"),
            mk("right", "Right", "string", "1,0,0,0,1,0")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "hom_mat2d_invert";
        o.category = "变换";
        o.title = "hom_mat2d_invert 矩阵求逆";
        o.params = {
            mk("matrix", "Matrix", "string", "1,0,0,0,1,0", {}, "6 元组 [a,b,Tx,c,d,Ty]")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "hom_mat2d_transpose";
        o.category = "变换";
        o.title = "hom_mat2d_transpose 矩阵转置";
        o.params = {
            mk("matrix", "Matrix", "string", "1,0,0,0,1,0", {}, "6 元组 [a,b,Tx,c,d,Ty]")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "hom_mat2d_determinant";
        o.category = "变换";
        o.title = "hom_mat2d_determinant 矩阵行列式";
        o.params = {
            mk("matrix", "Matrix", "string", "1,0,0,0,1,0", {}, "6 元组 [a,b,Tx,c,d,Ty]")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "hom_mat2d_to_affine_par";
        o.category = "变换";
        o.title = "hom_mat2d_to_affine_par 分解仿射参数";
        o.params = {
            mk("matrix", "Matrix", "string", "1,0,0,0,1,0", {}, "6 元组 [a,b,Tx,c,d,Ty]")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "affine_trans_point_2d";
        o.category = "变换";
        o.title = "affine_trans_point_2d 点仿射变换";
        o.params = {
            mk("matrix", "Matrix", "string", "1,0,0,0,1,0", {}, "6 元组 [a,b,Tx,c,d,Ty]"),
            mk("px", "Px", "double", "0"),
            mk("py", "Py", "double", "0")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "affine_trans_pixel";
        o.category = "变换";
        o.title = "affine_trans_pixel 像素仿射变换";
        o.params = {
            mk("matrix", "Matrix", "string", "1,0,0,0,1,0", {}, "6 元组 [a,b,Tx,c,d,Ty]"),
            mk("row", "Row", "double", "0"),
            mk("column", "Column", "double", "0")};
        ops.push_back(o);
    }

    {
        OpSpec o;
        o.id = "angle_lx";
        o.category = "几何";
        o.title = "angle_lx 直线与水平轴夹角";
        o.params = {
            mk("row1", "Row1", "double", "0"),
            mk("col1", "Col1", "double", "0"),
            mk("row2", "Row2", "double", "10"),
            mk("col2", "Col2", "double", "0")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "angle_ll";
        o.category = "几何";
        o.title = "angle_ll 两直线夹角";
        o.params = {
            mk("a1r", "RowA1", "double", "0"),
            mk("a1c", "ColA1", "double", "0"),
            mk("a2r", "RowA2", "double", "10"),
            mk("a2c", "ColA2", "double", "0"),
            mk("b1r", "RowB1", "double", "0"),
            mk("b1c", "ColB1", "double", "0"),
            mk("b2r", "RowB2", "double", "0"),
            mk("b2c", "ColB2", "double", "10")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "line_orientation";
        o.category = "几何";
        o.title = "line_orientation 直线方向";
        o.params = {
            mk("row1", "Row1", "double", "0"),
            mk("col1", "Col1", "double", "0"),
            mk("row2", "Row2", "double", "10"),
            mk("col2", "Col2", "double", "0")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "line_position";
        o.category = "几何";
        o.title = "line_position 直线中心/长度/方向";
        o.params = {
            mk("row1", "Row1", "double", "0"),
            mk("col1", "Col1", "double", "0"),
            mk("row2", "Row2", "double", "10"),
            mk("col2", "Col2", "double", "0")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "distance_pp";
        o.category = "几何";
        o.title = "distance_pp 点距";
        o.params = {
            mk("row1", "Row1", "double", "0"),
            mk("col1", "Col1", "double", "0"),
            mk("row2", "Row2", "double", "10"),
            mk("col2", "Col2", "double", "0")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "distance_pl";
        o.category = "几何";
        o.title = "distance_pl 点到直线距离";
        o.params = {
            mk("row", "Row", "double", "0"),
            mk("col", "Col", "double", "4"),
            mk("row1", "Row1", "double", "0"),
            mk("col1", "Col1", "double", "0"),
            mk("row2", "Row2", "double", "10"),
            mk("col2", "Col2", "double", "0")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "distance_ps";
        o.category = "几何";
        o.title = "distance_ps 点到线段距离";
        o.params = {
            mk("row", "Row", "double", "0"),
            mk("col", "Col", "double", "4"),
            mk("row1", "Row1", "double", "0"),
            mk("col1", "Col1", "double", "0"),
            mk("row2", "Row2", "double", "10"),
            mk("col2", "Col2", "double", "0")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "distance_ss";
        o.category = "几何";
        o.title = "distance_ss 两线段距离范围";
        o.params = {
            mk("a1r", "RowA1", "double", "0"),
            mk("a1c", "ColA1", "double", "0"),
            mk("a2r", "RowA2", "double", "10"),
            mk("a2c", "ColA2", "double", "0"),
            mk("b1r", "RowB1", "double", "0"),
            mk("b1c", "ColB1", "double", "5"),
            mk("b2r", "RowB2", "double", "10"),
            mk("b2c", "ColB2", "double", "5")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "distance_sl";
        o.category = "几何";
        o.title = "distance_sl 线段到直线距离范围";
        o.params = {
            mk("a1r", "RowA1", "double", "0"),
            mk("a1c", "ColA1", "double", "0"),
            mk("a2r", "RowA2", "double", "10"),
            mk("a2c", "ColA2", "double", "0"),
            mk("b1r", "RowB1", "double", "0"),
            mk("b1c", "ColB1", "double", "5"),
            mk("b2r", "RowB2", "double", "10"),
            mk("b2c", "ColB2", "double", "5")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "projection_pl";
        o.category = "几何";
        o.title = "projection_pl 点到直线投影";
        o.params = {
            mk("row", "Row", "double", "0"),
            mk("col", "Col", "double", "4"),
            mk("row1", "Row1", "double", "0"),
            mk("col1", "Col1", "double", "0"),
            mk("row2", "Row2", "double", "10"),
            mk("col2", "Col2", "double", "0")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "intersection_lines";
        o.category = "几何";
        o.title = "intersection_lines 两直线交点";
        o.params = {
            mk("a1r", "Row1", "double", "0"),
            mk("a1c", "Col1", "double", "0"),
            mk("a2r", "Row2", "double", "10"),
            mk("a2c", "Col2", "double", "10"),
            mk("b1r", "Row3", "double", "0"),
            mk("b1c", "Col3", "double", "10"),
            mk("b2r", "Row4", "double", "10"),
            mk("b2c", "Col4", "double", "0")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "intersection_segments";
        o.category = "几何";
        o.title = "intersection_segments 两线段交点";
        o.params = {
            mk("a1r", "Row1", "double", "0"),
            mk("a1c", "Col1", "double", "0"),
            mk("a2r", "Row2", "double", "10"),
            mk("a2c", "Col2", "double", "10"),
            mk("b1r", "Row3", "double", "0"),
            mk("b1c", "Col3", "double", "10"),
            mk("b2r", "Row4", "double", "10"),
            mk("b2c", "Col4", "double", "0")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "intersection_segment_line";
        o.category = "几何";
        o.title = "intersection_segment_line 线段与直线交点";
        o.params = {
            mk("a1r", "Row1", "double", "0"),
            mk("a1c", "Col1", "double", "0"),
            mk("a2r", "Row2", "double", "10"),
            mk("a2c", "Col2", "double", "0"),
            mk("b1r", "Row3", "double", "5"),
            mk("b1c", "Col3", "double", "-5"),
            mk("b2r", "Row4", "double", "5"),
            mk("b2c", "Col4", "double", "5")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "get_points_ellipse";
        o.category = "几何";
        o.title = "get_points_ellipse 椭圆参数点";
        o.params = {
            mk("angles", "Angles", "string", "0", {}, "逗号分隔的角度"),
            mk("row", "Row", "double", "0"),
            mk("col", "Col", "double", "0"),
            mk("phi", "Phi", "double", "0"),
            mk("radius1", "Radius1", "double", "5"),
            mk("radius2", "Radius2", "double", "3")};
        ops.push_back(o);
    }

    {
        OpSpec o;
        o.id = "gray_histo_abs";
        o.category = "特征";
        o.title = "gray_histo_abs 绝对灰度直方图";
        o.input = InputKind::Regions;
        o.params = {
            mk("quantization", "Quantization", "double", "1.0")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "gray_histo_range";
        o.category = "特征";
        o.title = "gray_histo_range 范围灰度直方图";
        o.input = InputKind::Regions;
        o.params = {
            mk("min", "Min", "double", "0"),
            mk("max", "Max", "double", "255"),
            mk("num_bins", "NumBins", "int", "256")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "gray_projections";
        o.category = "特征";
        o.title = "gray_projections 灰度投影";
        o.input = InputKind::ImageAndRegion;
        o.params = {
            mk("mode", "Mode", "enum", "simple", "simple,rectangle")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "area_center_gray";
        o.category = "特征";
        o.title = "area_center_gray 灰度面积/重心";
        o.input = InputKind::Regions;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "elliptic_axis_gray";
        o.category = "特征";
        o.title = "elliptic_axis_gray 灰度椭圆轴";
        o.input = InputKind::Regions;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "entropy_gray";
        o.category = "特征";
        o.title = "entropy_gray 灰度熵/各向异性";
        o.input = InputKind::Regions;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "moments_gray_plane";
        o.category = "特征";
        o.title = "moments_gray_plane 灰度平面矩";
        o.input = InputKind::Regions;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "plane_deviation";
        o.category = "特征";
        o.title = "plane_deviation 平面偏差";
        o.input = InputKind::Regions;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "gen_image_surface_first_order";
        o.category = "图像";
        o.title = "gen_image_surface_first_order 生成一阶灰度曲面";
        o.input = InputKind::Image;
        o.params = {
            mk("type", "Type", "enum", "byte", "byte,uint2,real"),
            mk("alpha", "Alpha", "double", "1.0"),
            mk("beta", "Beta", "double", "1.0"),
            mk("gamma", "Gamma", "double", "0"),
            mk("row", "Row", "double", "0"),
            mk("column", "Column", "double", "0"),
            mk("width", "Width", "int", "64"),
            mk("height", "Height", "int", "64")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "gen_image_surface_second_order";
        o.category = "图像";
        o.title = "gen_image_surface_second_order 生成二阶灰度曲面";
        o.input = InputKind::Image;
        o.params = {
            mk("type", "Type", "enum", "byte", "byte,uint2,real"),
            mk("alpha", "Alpha", "double", "1.0"),
            mk("beta", "Beta", "double", "1.0"),
            mk("gamma", "Gamma", "double", "1.0"),
            mk("delta", "Delta", "double", "0"),
            mk("epsilon", "Epsilon", "double", "0"),
            mk("zeta", "Zeta", "double", "0"),
            mk("row", "Row", "double", "0"),
            mk("column", "Column", "double", "0"),
            mk("width", "Width", "int", "64"),
            mk("height", "Height", "int", "64")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "region_to_mean";
        o.category = "图像";
        o.title = "region_to_mean 区域均值填充图";
        o.input = InputKind::Regions;
        ops.push_back(o);
    }

    {
        OpSpec o;
        o.id = "median_rect";
        o.category = "滤波器";
        o.title = "median_rect 矩形中值滤波";
        o.input = InputKind::Image;
        o.params = {
            mk("mask_width", "MaskWidth", "int", "15"),
            mk("mask_height", "MaskHeight", "int", "15")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "rank_rect";
        o.category = "滤波器";
        o.title = "rank_rect 矩形秩滤波";
        o.input = InputKind::Image;
        o.params = {
            mk("mask_width", "MaskWidth", "int", "15"),
            mk("mask_height", "MaskHeight", "int", "15"),
            mk("rank", "Rank", "int", "5")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "sigma_image";
        o.category = "滤波器";
        o.title = "sigma_image Sigma 平滑";
        o.input = InputKind::Image;
        o.params = {
            mk("mask_height", "MaskHeight", "int", "5"),
            mk("mask_width", "MaskWidth", "int", "5"),
            mk("sigma", "Sigma", "double", "3.0")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "mean_sp";
        o.category = "滤波器";
        o.title = "mean_sp 阈值均值平滑";
        o.input = InputKind::Image;
        o.params = {
            mk("mask_width", "MaskWidth", "int", "3"),
            mk("mask_height", "MaskHeight", "int", "3"),
            mk("min_thresh", "MinThresh", "double", "1"),
            mk("max_thresh", "MaxThresh", "double", "255")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "eliminate_sp";
        o.category = "滤波器";
        o.title = "eliminate_sp 椒盐噪声替换";
        o.input = InputKind::Image;
        o.params = {
            mk("mask_width", "MaskWidth", "int", "3"),
            mk("mask_height", "MaskHeight", "int", "3"),
            mk("min_thresh", "MinThresh", "double", "1"),
            mk("max_thresh", "MaxThresh", "double", "255")};
        ops.push_back(o);
    }

    {
        OpSpec o;
        o.id = "distance_pr";
        o.category = "几何";
        o.title = "distance_pr 点到区域距离";
        o.input = InputKind::Region;
        o.params = {
            mk("row", "Row", "double", "0"),
            mk("column", "Column", "double", "0")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "distance_lr";
        o.category = "几何";
        o.title = "distance_lr 直线到区域距离";
        o.input = InputKind::Region;
        o.params = {
            mk("row1", "Row1", "double", "0"),
            mk("column1", "Col1", "double", "0"),
            mk("row2", "Row2", "double", "10"),
            mk("column2", "Col2", "double", "0")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "distance_sr";
        o.category = "几何";
        o.title = "distance_sr 线段到区域距离";
        o.input = InputKind::Region;
        o.params = {
            mk("row1", "Row1", "double", "0"),
            mk("column1", "Col1", "double", "0"),
            mk("row2", "Row2", "double", "10"),
            mk("column2", "Col2", "double", "0")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "distance_pc";
        o.category = "几何";
        o.title = "distance_pc 点到轮廓距离";
        o.input = InputKind::Contour;
        o.params = {
            mk("row", "Row", "string", "0"),
            mk("column", "Column", "string", "0")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "distance_lc";
        o.category = "几何";
        o.title = "distance_lc 直线到轮廓距离";
        o.input = InputKind::Contour;
        o.params = {
            mk("row1", "Row1", "double", "0"),
            mk("column1", "Col1", "double", "0"),
            mk("row2", "Row2", "double", "10"),
            mk("column2", "Col2", "double", "0")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "distance_sc";
        o.category = "几何";
        o.title = "distance_sc 线段到轮廓距离";
        o.input = InputKind::Contour;
        o.params = {
            mk("row1", "Row1", "double", "0"),
            mk("column1", "Col1", "double", "0"),
            mk("row2", "Row2", "double", "10"),
            mk("column2", "Col2", "double", "0")};
        ops.push_back(o);
    }

    {
        OpSpec o;
        o.id = "moments_xld";
        o.category = "特征";
        o.title = "moments_xld 面积二阶矩";
        o.input = InputKind::Contour;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "moments_points_xld";
        o.category = "特征";
        o.title = "moments_points_xld 点云二阶矩";
        o.input = InputKind::Contour;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "test_xld_point";
        o.category = "特征";
        o.title = "test_xld_point 点是否在轮廓内";
        o.input = InputKind::Contour;
        o.params = {
            mk("row", "Row", "string", "0"),
            mk("column", "Column", "string", "0")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "select_xld_point";
        o.category = "特征";
        o.title = "select_xld_point 选择包含点的轮廓";
        o.input = InputKind::Contour;
        o.params = {
            mk("row", "Row", "double", "0"),
            mk("column", "Column", "double", "0")};
        ops.push_back(o);
    }

    {
        OpSpec o;
        o.id = "get_region_index";
        o.category = "区域";
        o.title = "get_region_index 查询包含像素的区域下标";
        o.input = InputKind::Regions;
        o.params = {
            mk("row", "Row", "int", "100"),
            mk("column", "Column", "int", "100")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "select_region_point";
        o.category = "区域";
        o.title = "select_region_point 选择包含像素的区域";
        o.input = InputKind::Regions;
        o.params = {
            mk("row", "Row", "int", "100"),
            mk("column", "Column", "int", "100")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "runlength_distribution";
        o.category = "特征";
        o.title = "runlength_distribution 游程长度分布";
        o.input = InputKind::Regions;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "runlength_features";
        o.category = "特征";
        o.title = "runlength_features 游程编码特征";
        o.input = InputKind::Regions;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "diameter_region";
        o.category = "特征";
        o.title = "diameter_region 区域直径";
        o.input = InputKind::Regions;
        ops.push_back(o);
    }

    {
        OpSpec o;
        o.id = "local_max";
        o.category = "分割";
        o.title = "local_max 局部极大值";
        o.input = InputKind::Image;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "local_threshold";
        o.category = "分割";
        o.title = "local_threshold 自适应局部阈值";
        o.params = {
            mk("method", "Method", "enum", "adapted_std_deviation",
               "adapted_std_deviation"),
            mk("light_dark", "LightDark", "enum", "dark", "dark,light"),
            mk("mask_size", "MaskSize", "int", "15"),
            mk("scale", "Scale", "double", "0.2"),
            mk("range", "Range", "double", "128")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "dual_threshold";
        o.category = "分割";
        o.title = "dual_threshold 双阈值连通区域";
        o.params = {
            mk("min_size", "MinSize", "int", "20"),
            mk("min_gray", "MinGray", "double", "5"),
            mk("threshold", "Threshold", "double", "2")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "check_difference";
        o.category = "分割";
        o.title = "check_difference 检查图像差异";
        o.params = {
            mk("second_file", "SecondImageFile", "string", "", {},
               "第二幅图；空 = 当前输入图"),
            mk("mode", "Mode", "enum", "diff_outside",
               "diff_inside,diff_outside"),
            mk("diff_lower_bound", "DiffLowerBound", "int", "-5"),
            mk("diff_upper_bound", "DiffUpperBound", "int", "5"),
            mk("gray_offset", "GrayOffset", "int", "0"),
            mk("add_row", "AddRow", "int", "0"),
            mk("add_col", "AddCol", "int", "0")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "local_min";
        o.category = "分割";
        o.title = "local_min 局部极小值";
        o.input = InputKind::Image;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "plateaus";
        o.category = "分割";
        o.title = "plateaus 平台";
        o.input = InputKind::Image;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "plateaus_center";
        o.category = "分割";
        o.title = "plateaus_center 平台重心";
        o.input = InputKind::Image;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "lowlands";
        o.category = "分割";
        o.title = "lowlands 低地";
        o.input = InputKind::Image;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "lowlands_center";
        o.category = "分割";
        o.title = "lowlands_center 低地重心";
        o.input = InputKind::Image;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "zero_crossing";
        o.category = "分割";
        o.title = "zero_crossing 零交叉点";
        o.input = InputKind::Image;
        ops.push_back(o);
    }

    {
        OpSpec o;
        o.id = "affine_trans_contour_xld";
        o.category = "变换";
        o.title = "affine_trans_contour_xld 仿射变换轮廓";
        o.input = InputKind::Contour;
        o.params = {
            mk("matrix", "Matrix", "string", "1,0,0,0,1,0")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "affine_trans_polygon_xld";
        o.category = "变换";
        o.title = "affine_trans_polygon_xld 仿射变换多边形";
        o.input = InputKind::Contour;
        o.params = {
            mk("matrix", "Matrix", "string", "1,0,0,0,1,0")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "projective_trans_contour_xld";
        o.category = "变换";
        o.title = "projective_trans_contour_xld 投影变换轮廓";
        o.input = InputKind::Contour;
        o.params = {
            mk("matrix", "Matrix", "string", "1,0,0,0,1,0,0,0,1")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "close_contours_xld";
        o.category = "变换";
        o.title = "close_contours_xld 闭合轮廓";
        o.input = InputKind::Contour;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "clip_end_points_contours_xld";
        o.category = "变换";
        o.title = "clip_end_points_contours_xld 裁剪轮廓端点";
        o.input = InputKind::Contour;
        o.params = {
            mk("mode", "Mode", "enum", "length", "length,num_points"),
            mk("length", "Length", "double", "0")};
        ops.push_back(o);
    }

    {
        OpSpec o;
        o.id = "find_shape_models";
        o.category = "匹配";
        o.title = "find_shape_models 多模型形状匹配";
        o.input = InputKind::Image;
        o.params = {
            mk("handles", "ModelIDs", "string", "0", {}, "可填逗号分隔的模型句柄；0 = 当前模型"),
            mk("angle_start", "AngleStart", "double", "0"),
            mk("angle_extent", "AngleExtent", "double", "0"),
            mk("min_score", "MinScore", "double", "0.5"),
            mk("num_matches", "NumMatches", "int", "1"),
            mk("max_overlap", "MaxOverlap", "double", "0.5"),
            mk("sub_pixel", "SubPixel", "string", "least_squares"),
            mk("num_levels", "NumLevels", "int", "0"),
            mk("greediness", "Greediness", "double", "0.9")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "find_scaled_shape_models";
        o.category = "匹配";
        o.title = "find_scaled_shape_models 多模型尺度形状匹配";
        o.input = InputKind::Image;
        o.params = {
            mk("handles", "ModelIDs", "string", "0", {}, "可填逗号分隔的模型句柄；0 = 当前模型"),
            mk("angle_start", "AngleStart", "double", "0"),
            mk("angle_extent", "AngleExtent", "double", "0"),
            mk("min_score", "MinScore", "double", "0.5"),
            mk("num_matches", "NumMatches", "int", "1"),
            mk("max_overlap", "MaxOverlap", "double", "0.5"),
            mk("sub_pixel", "SubPixel", "string", "least_squares"),
            mk("num_levels", "NumLevels", "int", "0"),
            mk("greediness", "Greediness", "double", "0.9"),
            mk("scale_min", "ScaleMin", "double", "0.9"),
            mk("scale_max", "ScaleMax", "double", "1.1")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "find_aniso_shape_models";
        o.category = "匹配";
        o.title = "find_aniso_shape_models 多模型各向异性形状匹配";
        o.input = InputKind::Image;
        o.params = {
            mk("handles", "ModelIDs", "string", "0", {}, "可填逗号分隔的模型句柄；0 = 当前模型"),
            mk("angle_start", "AngleStart", "double", "0"),
            mk("angle_extent", "AngleExtent", "double", "0"),
            mk("min_score", "MinScore", "double", "0.5"),
            mk("num_matches", "NumMatches", "int", "1"),
            mk("max_overlap", "MaxOverlap", "double", "0.5"),
            mk("sub_pixel", "SubPixel", "string", "least_squares"),
            mk("num_levels", "NumLevels", "int", "0"),
            mk("greediness", "Greediness", "double", "0.9"),
            mk("scale_row_min", "ScaleRowMin", "double", "0.9"),
            mk("scale_row_max", "ScaleRowMax", "double", "1.1"),
            mk("scale_col_min", "ScaleColMin", "double", "0.9"),
            mk("scale_col_max", "ScaleColMax", "double", "1.1")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "find_ncc_models";
        o.category = "匹配";
        o.title = "find_ncc_models 多模型 NCC 匹配";
        o.input = InputKind::Image;
        o.params = {
            mk("handles", "ModelIDs", "string", "0", {}, "可填逗号分隔的 NCC 模型句柄；0 = 当前模型"),
            mk("angle_start", "AngleStart", "double", "0"),
            mk("angle_extent", "AngleExtent", "double", "0"),
            mk("min_score", "MinScore", "double", "0.5"),
            mk("num_matches", "NumMatches", "int", "1"),
            mk("max_overlap", "MaxOverlap", "double", "0.5"),
            mk("sub_pixel", "SubPixel", "string", "interpolation"),
            mk("num_levels", "NumLevels", "int", "0")};
        ops.push_back(o);
    }

    {
        OpSpec o;
        o.id = "highpass_image";
        o.category = "滤波器";
        o.title = "highpass_image 高通滤波";
        o.input = InputKind::Image;
        o.params = {
            mk("width", "Width", "int", "9"),
            mk("height", "Height", "int", "9")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "deviation_image";
        o.category = "纹理";
        o.title = "deviation_image 局部标准差";
        o.input = InputKind::Image;
        o.params = {
            mk("width", "Width", "int", "11"),
            mk("height", "Height", "int", "11")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "entropy_image";
        o.category = "纹理";
        o.title = "entropy_image 局部熵";
        o.input = InputKind::Image;
        o.params = {
            mk("width", "Width", "int", "9"),
            mk("height", "Height", "int", "9")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "lut_trans";
        o.category = "滤波器";
        o.title = "lut_trans 灰度查表变换";
        o.input = InputKind::Image;
        o.params = {
            mk("lut", "Lut", "string", "identity")};
        ops.push_back(o);
    }

    {
        OpSpec o;
        o.id = "intersection_line_circle";
        o.category = "几何";
        o.title = "intersection_line_circle 直线与圆交点";
        o.input = InputKind::Image;
        o.params = {
            mk("line_row1", "LineRow1", "double", "0"),
            mk("line_col1", "LineColumn1", "double", "-20"),
            mk("line_row2", "LineRow2", "double", "0"),
            mk("line_col2", "LineColumn2", "double", "20"),
            mk("circle_row", "CircleRow", "double", "0"),
            mk("circle_col", "CircleCol", "double", "0"),
            mk("circle_radius", "CircleRadius", "double", "10"),
            mk("circle_start_phi", "CircleStartPhi", "double", "0"),
            mk("circle_end_phi", "CircleEndPhi", "double", "6.283185307179586"),
            mk("circle_point_order", "CirclePointOrder", "enum", "positive", "positive,negative")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "intersection_segment_circle";
        o.category = "几何";
        o.title = "intersection_segment_circle 线段与圆交点";
        o.input = InputKind::Image;
        o.params = {
            mk("segment_row1", "SegmentRow1", "double", "0"),
            mk("segment_col1", "SegmentColumn1", "double", "-20"),
            mk("segment_row2", "SegmentRow2", "double", "0"),
            mk("segment_col2", "SegmentColumn2", "double", "20"),
            mk("circle_row", "CircleRow", "double", "0"),
            mk("circle_col", "CircleCol", "double", "0"),
            mk("circle_radius", "CircleRadius", "double", "10"),
            mk("circle_start_phi", "CircleStartPhi", "double", "0"),
            mk("circle_end_phi", "CircleEndPhi", "double", "6.283185307179586"),
            mk("circle_point_order", "CirclePointOrder", "enum", "positive", "positive,negative")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "intersection_circles";
        o.category = "几何";
        o.title = "intersection_circles 两个圆的交点";
        o.input = InputKind::Image;
        o.params = {
            mk("circle1_row", "Circle1Row", "double", "0"),
            mk("circle1_col", "Circle1Column", "double", "0"),
            mk("circle1_radius", "Circle1Radius", "double", "10"),
            mk("circle1_start_phi", "Circle1StartPhi", "double", "0"),
            mk("circle1_end_phi", "Circle1EndPhi", "double", "6.283185307179586"),
            mk("circle1_point_order", "Circle1PointOrder", "enum", "positive", "positive,negative"),
            mk("circle2_row", "Circle2Row", "double", "0"),
            mk("circle2_col", "Circle2Column", "double", "12"),
            mk("circle2_radius", "Circle2Radius", "double", "10"),
            mk("circle2_start_phi", "Circle2StartPhi", "double", "0"),
            mk("circle2_end_phi", "Circle2EndPhi", "double", "6.283185307179586"),
            mk("circle2_point_order", "Circle2PointOrder", "enum", "positive", "positive,negative")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "area_intersection_rectangle2";
        o.category = "几何";
        o.title = "area_intersection_rectangle2 旋转矩形交集面积";
        o.input = InputKind::Image;
        o.params = {
            mk("rect1_row", "Rect1Row", "double", "0"),
            mk("rect1_col", "Rect1Column", "double", "0"),
            mk("rect1_phi", "Rect1Phi", "double", "0"),
            mk("rect1_length1", "Rect1Length1", "double", "10"),
            mk("rect1_length2", "Rect1Length2", "double", "5"),
            mk("rect2_row", "Rect2Row", "double", "0"),
            mk("rect2_col", "Rect2Column", "double", "0"),
            mk("rect2_phi", "Rect2Phi", "double", "0"),
            mk("rect2_length1", "Rect2Length1", "double", "10"),
            mk("rect2_length2", "Rect2Length2", "double", "5")};
        ops.push_back(o);
    }

    {
        OpSpec o;
        o.id = "get_grayval_interpolated";
        o.category = "图像";
        o.title = "get_grayval_interpolated 亚像素灰度值";
        o.input = InputKind::Image;
        o.params = {
            mk("rows", "Row", "string", "0"),
            mk("columns", "Column", "string", "0"),
            mk("interpolation", "Interpolation", "enum", "bilinear", "bilinear,bicubic,bicubic_clipped")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "get_grayval_contour_xld";
        o.category = "图像";
        o.title = "get_grayval_contour_xld 轮廓亚像素灰度值";
        o.input = InputKind::Contour;
        o.params = {
            mk("interpolation", "Interpolation", "enum", "bilinear", "bilinear,bicubic,bicubic_clipped")};
        ops.push_back(o);
    }

    {
        OpSpec o;
        o.id = "var_threshold";
        o.category = "分割";
        o.title = "var_threshold 局部均值/标准差阈值";
        o.input = InputKind::Image;
        o.params = {
            mk("mask_width", "MaskWidth", "int", "15"),
            mk("mask_height", "MaskHeight", "int", "15"),
            mk("std_dev_scale", "StdDevScale", "double", "0.2"),
            mk("abs_threshold", "AbsThreshold", "double", "2"),
            mk("light_dark", "LightDark", "enum", "dark", "dark,equal,light,not_equal")};
        ops.push_back(o);
    }

    {
        OpSpec o;
        o.id = "prewitt_dir";
        o.category = "边缘";
        o.title = "prewitt_dir Prewitt 边缘幅度与方向";
        o.input = InputKind::Image;
        ops.push_back(o);
    }

    {
        OpSpec o;
        o.id = "fit_surface_first_order";
        o.category = "特征";
        o.title = "fit_surface_first_order 一阶曲面拟合";
        o.input = InputKind::Regions;
        o.params = {
            mk("algorithm", "Algorithm", "enum", "regression", "regression,huber,tukey"),
            mk("iterations", "Iterations", "int", "5"),
            mk("clipping_factor", "ClippingFactor", "double", "2")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "fit_surface_second_order";
        o.category = "特征";
        o.title = "fit_surface_second_order 二阶曲面拟合";
        o.input = InputKind::Regions;
        o.params = {
            mk("algorithm", "Algorithm", "enum", "regression", "regression,huber,tukey"),
            mk("iterations", "Iterations", "int", "5"),
            mk("clipping_factor", "ClippingFactor", "double", "2")};
        ops.push_back(o);
    }

    {
        OpSpec o;
        o.id = "intersection_line_contour_xld";
        o.category = "几何";
        o.title = "intersection_line_contour_xld 直线与轮廓交点";
        o.input = InputKind::Contour;
        o.params = {
            mk("line_row1", "LineRow1", "double", "47.5"),
            mk("line_col1", "LineColumn1", "double", "0"),
            mk("line_row2", "LineRow2", "double", "47.5"),
            mk("line_col2", "LineColumn2", "double", "95")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "intersection_segment_contour_xld";
        o.category = "几何";
        o.title = "intersection_segment_contour_xld 线段与轮廓交点";
        o.input = InputKind::Contour;
        o.params = {
            mk("segment_row1", "SegmentRow1", "double", "47.5"),
            mk("segment_col1", "SegmentColumn1", "double", "20"),
            mk("segment_row2", "SegmentRow2", "double", "47.5"),
            mk("segment_col2", "SegmentColumn2", "double", "75")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "intersection_circle_contour_xld";
        o.category = "几何";
        o.title = "intersection_circle_contour_xld 圆与轮廓交点";
        o.input = InputKind::Contour;
        o.params = {
            mk("circle_row", "CircleRow", "double", "47.5"),
            mk("circle_col", "CircleColumn", "double", "47.5"),
            mk("circle_radius", "CircleRadius", "double", "30"),
            mk("circle_start_phi", "CircleStartPhi", "double", "0"),
            mk("circle_end_phi", "CircleEndPhi", "double", "6.283185307179586"),
            mk("circle_point_order", "CirclePointOrder", "enum", "positive", "positive,negative")};
        ops.push_back(o);
    }

    {
        OpSpec o;
        o.id = "gray_features";
        o.category = "特征";
        o.title = "gray_features 区域灰度特征";
        o.input = InputKind::Regions;
        o.params = {
            mk("features", "Features", "string", "mean")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "select_gray";
        o.category = "特征";
        o.title = "select_gray 按灰度特征筛选区域";
        o.input = InputKind::Regions;
        o.params = {
            mk("features", "Features", "string", "mean"),
            mk("operation", "Operation", "enum", "and", "and,or"),
            mk("min", "Min", "string", "128"),
            mk("max", "Max", "string", "255")};
        ops.push_back(o);
    }

    {
        OpSpec o;
        o.id = "gen_cooc_matrix";
        o.category = "纹理";
        o.title = "gen_cooc_matrix 生成灰度共生矩阵";
        o.input = InputKind::Regions;
        o.params = {
            mk("ld_gray", "LdGray", "int", "6"),
            mk("direction", "Direction", "enum", "0", "0,45,90,135")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "cooc_feature_image";
        o.category = "纹理";
        o.title = "cooc_feature_image 图像的灰度共生特征";
        o.input = InputKind::Regions;
        o.params = {
            mk("ld_gray", "LdGray", "int", "6"),
            mk("direction", "Direction", "enum", "0", "0,45,90,135,mean")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "cooc_feature_matrix";
        o.category = "纹理";
        o.title = "cooc_feature_matrix 共生矩阵特征";
        o.input = InputKind::Image;
        ops.push_back(o);
    }

    {
        OpSpec o;
        o.id = "get_contour_angle_xld";
        o.category = "几何";
        o.title = "get_contour_angle_xld 轮廓切向角";
        o.input = InputKind::Contour;
        o.params = {
            mk("angle_mode", "AngleMode", "enum", "abs", "abs,rel"),
            mk("calc_mode", "CalcMode", "enum", "range", "range,mean,regress"),
            mk("lookaround", "Lookaround", "int", "3")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "get_regress_params_xld";
        o.category = "特征";
        o.title = "get_regress_params_xld 轮廓回归线参数";
        o.input = InputKind::Contour;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "dist_rectangle2_contour_points_xld";
        o.category = "几何";
        o.title = "dist_rectangle2_contour_points_xld 轮廓点到旋转矩形距离";
        o.input = InputKind::Contour;
        o.params = {
            mk("clipping_end_points", "ClippingEndPoints", "int", "0"),
            mk("row", "Row", "double", "0"),
            mk("column", "Column", "double", "0"),
            mk("phi", "Phi", "double", "0"),
            mk("length1", "Length1", "double", "10"),
            mk("length2", "Length2", "double", "10")};
        ops.push_back(o);
    }

    {
        OpSpec o;
        o.id = "moments_any_xld";
        o.category = "特征";
        o.title = "moments_any_xld 轮廓任意阶面积矩";
        o.input = InputKind::Contour;
        o.params = {
            mk("mode", "Mode", "enum", "unnormalized", "unnormalized,unnormalized_central,normalized,central"),
            mk("p", "P", "string", "0"),
            mk("q", "Q", "string", "0")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "moments_any_points_xld";
        o.category = "特征";
        o.title = "moments_any_points_xld 点云任意阶矩";
        o.input = InputKind::Contour;
        o.params = {
            mk("mode", "Mode", "enum", "unnormalized", "unnormalized,unnormalized_central,normalized,central"),
            mk("p", "P", "string", "0"),
            mk("q", "Q", "string", "0")};
        ops.push_back(o);
    }

    {
        OpSpec o;
        o.id = "vector_angle_to_rigid";
        o.category = "变换";
        o.title = "vector_angle_to_rigid 点+角度生成刚体变换";
        o.params = {
            mk("row1", "Row1", "double", "0"),
            mk("column1", "Column1", "double", "0"),
            mk("angle1", "Angle1", "double", "0"),
            mk("row2", "Row2", "double", "0"),
            mk("column2", "Column2", "double", "0"),
            mk("angle2", "Angle2", "double", "0")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "vector_to_rigid";
        o.category = "变换";
        o.title = "vector_to_rigid 点对应拟合刚体变换";
        o.params = {
            mk("px", "Px", "string", "0,1,0"),
            mk("py", "Py", "string", "0,0,1"),
            mk("qx", "Qx", "string", "0,1,0"),
            mk("qy", "Qy", "string", "0,0,1")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "vector_to_similarity";
        o.category = "变换";
        o.title = "vector_to_similarity 点对应拟合相似变换";
        o.params = {
            mk("px", "Px", "string", "0,1,0"),
            mk("py", "Py", "string", "0,0,1"),
            mk("qx", "Qx", "string", "0,1,0"),
            mk("qy", "Qy", "string", "0,0,1")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "vector_to_hom_mat2d";
        o.category = "变换";
        o.title = "vector_to_hom_mat2d 点对应拟合仿射变换";
        o.params = {
            mk("px", "Px", "string", "0,1,0"),
            mk("py", "Py", "string", "0,0,1"),
            mk("qx", "Qx", "string", "0,1,0"),
            mk("qy", "Qy", "string", "0,0,1")};
        ops.push_back(o);
    }

    {
        OpSpec o;
        o.id = "vector_to_proj_hom_mat2d";
        o.category = "变换";
        o.title = "vector_to_proj_hom_mat2d 点对应拟合投影变换";
        o.params = {
            mk("px", "Px", "string", "0,0,10,10"),
            mk("py", "Py", "string", "0,10,0,10"),
            mk("qx", "Qx", "string", "0,0,10,10"),
            mk("qy", "Qy", "string", "0,10,0,10"),
            mk("method", "Method", "enum", "normalized_dlt", "normalized_dlt,dlt")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "projective_trans_point_2d";
        o.category = "变换";
        o.title = "projective_trans_point_2d 投影变换齐次点";
        o.params = {
            mk("matrix", "Matrix", "string", "1,0,0,0,1,0,0,0,1"),
            mk("px", "Px", "string", "0"),
            mk("py", "Py", "string", "0"),
            mk("pw", "Pw", "string", "1")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "projective_trans_pixel";
        o.category = "变换";
        o.title = "projective_trans_pixel 投影变换像素坐标";
        o.params = {
            mk("matrix", "Matrix", "string", "1,0,0,0,1,0,0,0,1"),
            mk("row", "Row", "string", "0"),
            mk("col", "Col", "string", "0")};
        ops.push_back(o);
    }

    {
        OpSpec o;
        o.id = "fill_interlace";
        o.category = "滤波器";
        o.title = "fill_interlace 隔行插值/删除";
        o.params = {
            mk("mode", "Mode", "enum", "odd", "odd,even,rmeven,rmodd,switch")};
        ops.push_back(o);
    }

    {
        OpSpec o;
        o.id = "bandpass_image";
        o.category = "滤波器";
        o.title = "bandpass_image 线带通滤波";
        o.params = {
            mk("filter_type", "FilterType", "enum", "lines", "lines")};
        ops.push_back(o);
    }

    {
        OpSpec o;
        o.id = "zoom_image_size";
        o.category = "图像";
        o.title = "zoom_image_size 缩放到指定尺寸";
        o.params = {
            mk("width", "Width", "int", "512"),
            mk("height", "Height", "int", "512"),
            mk("interpolation", "Interpolation", "enum", "constant", "nearest_neighbor,bilinear,constant")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "rotate_image";
        o.category = "图像";
        o.title = "rotate_image 旋转图像";
        o.params = {
            mk("phi", "Phi", "double", "90"),
            mk("interpolation", "Interpolation", "enum", "constant", "nearest_neighbor,bilinear,constant")};
        ops.push_back(o);
    }

    {
        OpSpec o;
        o.id = "affine_trans_image";
        o.category = "变换";
        o.title = "affine_trans_image 仿射变换图像";
        o.params = {
            mk("matrix", "Matrix", "string", "1,0,0,0,1,0"),
            mk("interpolation", "Interpolation", "enum", "constant", "nearest_neighbor,bilinear,constant"),
            mk("adapt_image_size", "AdaptImageSize", "bool", "false")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "affine_trans_image_size";
        o.category = "变换";
        o.title = "affine_trans_image_size 指定尺寸仿射变换图像";
        o.params = {
            mk("matrix", "Matrix", "string", "1,0,0,0,1,0"),
            mk("interpolation", "Interpolation", "enum", "constant", "nearest_neighbor,bilinear,constant"),
            mk("width", "Width", "int", "512"),
            mk("height", "Height", "int", "512")};
        ops.push_back(o);
    }

    {
        OpSpec o;
        o.id = "rectangularity_xld";
        o.category = "特征";
        o.title = "rectangularity_xld 轮廓矩形度";
        o.input = InputKind::Contour;
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "dist_ellipse_contour_points_xld";
        o.category = "几何";
        o.title = "dist_ellipse_contour_points_xld 轮廓点到椭圆距离";
        o.input = InputKind::Contour;
        o.params = {
            mk("mode", "DistanceMode", "enum", "unsigned", "unsigned,signed"),
            mk("clipping_end_points", "ClippingEndPoints", "int", "0"),
            mk("row", "Row", "double", "0"),
            mk("column", "Column", "double", "0"),
            mk("phi", "Phi", "double", "0"),
            mk("radius1", "Radius1", "double", "10"),
            mk("radius2", "Radius2", "double", "5")};
        ops.push_back(o);
    }

    {
        OpSpec o;
        o.id = "dist_ellipse_contour_xld";
        o.category = "几何";
        o.title = "dist_ellipse_contour_xld 轮廓到椭圆距离统计";
        o.input = InputKind::Contour;
        o.params = {
            mk("mode", "Mode", "enum", "geometric", "geometric,algebraic,focpoints,bisec"),
            mk("max_num_points", "MaxNumPoints", "int", "-1"),
            mk("clipping_end_points", "ClippingEndPoints", "int", "0"),
            mk("row", "Row", "double", "0"),
            mk("column", "Column", "double", "0"),
            mk("phi", "Phi", "double", "0"),
            mk("radius1", "Radius1", "double", "10"),
            mk("radius2", "Radius2", "double", "5")};
        ops.push_back(o);
    }





    {
        OpSpec o;
        o.id = "sort_contours_xld";
        o.category = "变换";
        o.title = "sort_contours_xld 轮廓排序";
        o.input = InputKind::Contour;
        o.params = {
            mk("sort_mode", "SortMode", "enum", "upper_left",
               "upper_left,upper_right,lower_left,lower_right,character"),
            mk("order", "Order", "bool", "true"),
            mk("row_or_col", "RowOrCol", "enum", "row", "row,column")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "clip_contours_xld";
        o.category = "变换";
        o.title = "clip_contours_xld 裁剪轮廓点";
        o.input = InputKind::Contour;
        o.params = {
            mk("row1", "Row1", "int", "0"),
            mk("column1", "Column1", "int", "0"),
            mk("row2", "Row2", "int", "512"),
            mk("column2", "Column2", "int", "512")};
        ops.push_back(o);
    }

    {
        OpSpec o;
        o.id = "projective_trans_image";
        o.category = "变换";
        o.title = "projective_trans_image 投影变换图像";
        o.input = InputKind::Image;
        o.params = {
            mk("matrix", "Matrix", "string", "1,0,0,0,1,0,0,0,1"),
            mk("interpolation", "Interpolation", "enum", "bilinear",
               "nearest_neighbor,bilinear"),
            mk("adapt_image_size", "AdaptImageSize", "bool", "false"),
            mk("transform_domain", "TransformDomain", "bool", "false")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "projective_trans_image_size";
        o.category = "变换";
        o.title = "projective_trans_image_size 投影变换图像到指定尺寸";
        o.input = InputKind::Image;
        o.params = {
            mk("matrix", "Matrix", "string", "1,0,0,0,1,0,0,0,1"),
            mk("interpolation", "Interpolation", "enum", "bilinear",
               "nearest_neighbor,bilinear"),
            mk("width", "Width", "int", "512"),
            mk("height", "Height", "int", "512"),
            mk("transform_domain", "TransformDomain", "bool", "false")};
        ops.push_back(o);
    }

    {
        OpSpec o;
        o.id = "polar_trans_image_ext";
        o.category = "变换";
        o.title = "polar_trans_image_ext 极坐标展开图像";
        o.input = InputKind::Image;
        o.params = {
            mk("row", "Row", "double", "256"),
            mk("column", "Column", "double", "256"),
            mk("angle_start", "AngleStart", "double", "0"),
            mk("angle_end", "AngleEnd", "double", "6.283185307179586"),
            mk("radius_start", "RadiusStart", "double", "0"),
            mk("radius_end", "RadiusEnd", "double", "100"),
            mk("width", "Width", "int", "512"),
            mk("height", "Height", "int", "512"),
            mk("interpolation", "Interpolation", "enum", "nearest_neighbor",
               "nearest_neighbor,bilinear")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "polar_trans_image_inv";
        o.category = "变换";
        o.title = "polar_trans_image_inv 极坐标还原图像";
        o.input = InputKind::Image;
        o.params = {
            mk("row", "Row", "double", "256"),
            mk("column", "Column", "double", "256"),
            mk("angle_start", "AngleStart", "double", "0"),
            mk("angle_end", "AngleEnd", "double", "6.283185307179586"),
            mk("radius_start", "RadiusStart", "double", "0"),
            mk("radius_end", "RadiusEnd", "double", "100"),
            mk("width", "Width", "int", "512"),
            mk("height", "Height", "int", "512"),
            mk("interpolation", "Interpolation", "enum", "nearest_neighbor",
               "nearest_neighbor,bilinear")};
        ops.push_back(o);
    }

    {
        OpSpec o;
        o.id = "crop_contours_xld";
        o.category = "变换";
        o.title = "crop_contours_xld 精确裁剪轮廓";
        o.input = InputKind::Contour;
        o.params = {
            mk("row1", "Row1", "double", "0"),
            mk("col1", "Col1", "double", "0"),
            mk("row2", "Row2", "double", "512"),
            mk("col2", "Col2", "double", "512"),
            mk("close_contours", "CloseContours", "bool", "true")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "polar_trans_contour_xld";
        o.category = "XLD";
        o.title = "polar_trans_contour_xld 极坐标轮廓变换";
        o.input = InputKind::Contour;
        o.params = {
            mk("row", "Row", "double", "0"),
            mk("column", "Column", "double", "0"),
            mk("angle_start", "AngleStart", "double", "0"),
            mk("angle_end", "AngleEnd", "double", "6.283185307179586"),
            mk("radius_start", "RadiusStart", "double", "0"),
            mk("radius_end", "RadiusEnd", "double", "100"),
            mk("width", "Width", "int", "512"),
            mk("height", "Height", "int", "512")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "polar_trans_contour_xld_inv";
        o.category = "XLD";
        o.title = "polar_trans_contour_xld_inv 极坐标轮廓逆变换";
        o.input = InputKind::Contour;
        o.params = {
            mk("row", "Row", "double", "0"),
            mk("column", "Column", "double", "0"),
            mk("angle_start", "AngleStart", "double", "0"),
            mk("angle_end", "AngleEnd", "double", "6.283185307179586"),
            mk("radius_start", "RadiusStart", "double", "0"),
            mk("radius_end", "RadiusEnd", "double", "100"),
            mk("width_in", "WidthIn", "int", "512"),
            mk("height_in", "HeightIn", "int", "512"),
            mk("width", "Width", "int", "512"),
            mk("height", "Height", "int", "512")};
        ops.push_back(o);
    }

    {
        OpSpec o;
        o.id = "mirror_region";
        o.category = "区域";
        o.title = "mirror_region 镜像区域";
        o.input = InputKind::Regions;
        o.params = {
            mk("mode", "Mode", "enum", "row", "row,column,diagonal"),
            mk("width_height", "WidthHeight", "int", "512")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "move_region";
        o.category = "区域";
        o.title = "move_region 平移区域";
        o.input = InputKind::Regions;
        o.params = {
            mk("row", "Row", "int", "30"),
            mk("column", "Column", "int", "30")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "transpose_region";
        o.category = "区域";
        o.title = "transpose_region 绕点反射区域";
        o.input = InputKind::Regions;
        o.params = {
            mk("row", "Row", "int", "0"),
            mk("column", "Column", "int", "0")};
        ops.push_back(o);
    }

    {
        OpSpec o;
        o.id = "zoom_region";
        o.category = "区域";
        o.title = "zoom_region 缩放区域";
        o.input = InputKind::Regions;
        o.params = {
            mk("scale_width", "ScaleWidth", "double", "2"),
            mk("scale_height", "ScaleHeight", "double", "2")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "remove_noise_region";
        o.category = "区域";
        o.title = "remove_noise_region 去除区域噪声";
        o.input = InputKind::Regions;
        o.params = {
            mk("type", "Type", "enum", "n_4", "n_4,n_8,n_48")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "test_region_point";
        o.category = "区域";
        o.title = "test_region_point 区域点测试";
        o.input = InputKind::Regions;
        o.params = {
            mk("row", "Row", "string", "100"),
            mk("column", "Column", "string", "100")};
        ops.push_back(o);
    }

    {
        OpSpec o;
        o.id = "eliminate_runs";
        o.category = "区域";
        o.title = "eliminate_runs 按游程长度过滤";
        o.input = InputKind::Regions;
        o.params = {
            mk("elim_shorter", "ElimShorter", "int", "3"),
            mk("elim_longer", "ElimLonger", "int", "1000")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "affine_trans_region";
        o.category = "区域";
        o.title = "affine_trans_region 仿射变换区域";
        o.input = InputKind::Regions;
        o.params = {
            mk("matrix", "HomMat2D", "string", "1,0,0,0,1,0"),
            mk("interpolate", "Interpolate", "enum", "nearest_neighbor",
               "nearest_neighbor,constant")};
        ops.push_back(o);
    }

    {
        OpSpec o;
        o.id = "test_equal_region";
        o.category = "区域";
        o.title = "test_equal_region 区域相等测试";
        o.input = InputKind::Regions;
        o.params = {
            mk("second_file", "SecondFile", "string", "", {}, "第二操作数 mask 图；空 = 输入图像全图 domain")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "test_subset_region";
        o.category = "区域";
        o.title = "test_subset_region 区域子集测试";
        o.input = InputKind::Regions;
        o.params = {
            mk("second_file", "SecondFile", "string", "", {}, "第二操作数 mask 图；空 = 输入图像全图 domain")};
        ops.push_back(o);
    }

    {
        OpSpec o;
        o.id = "hamming_distance";
        o.category = "区域";
        o.title = "hamming_distance 区域汉明距离";
        o.input = InputKind::Regions;
        o.params = {
            mk("second_file", "SecondFile", "string", "", {},
               "第二操作数 mask 图；空 = 输入图像全图 domain")};
        ops.push_back(o);
    }
    {
        OpSpec o;
        o.id = "hamming_distance_norm";
        o.category = "区域";
        o.title = "hamming_distance_norm 中心归一化汉明距离";
        o.input = InputKind::Regions;
        o.params = {
            mk("second_file", "SecondFile", "string", "", {},
               "第二操作数 mask 图；空 = 输入图像全图 domain"),
            mk("norm", "Norm", "enum", "center", "center")};
        ops.push_back(o);
    }

    // 标题补全（历史文件的中文字符串在修复时被简化，这里按 id 统一）。
    {
        static const std::map<std::string, std::string> titles = {
            {"sobel_amp", "sobel_amp 边缘幅值"},
            {"edges_sub_pix", "edges_sub_pix 亚像素边缘"},
            {"lines_gauss", "lines_gauss 线提取"},
            {"threshold", "threshold 灰度阈值"},
            {"connection", "connection 连通分量"},
            {"select_shape", "select_shape 形状筛选"},
            {"distance_transform", "distance_transform 距离变换"},
            {"estimate_noise", "estimate_noise 噪声估计"},
            {"intensity", "intensity 灰度统计"},
            {"crop_domain", "crop_domain 裁剪到 domain"},
            {"mean_image", "mean_image 均值滤波"},
            {"gen_rectangle1", "gen_rectangle1 轴对齐矩形"},
            {"gen_circle", "gen_circle 圆"},
            {"gen_region_polygon", "gen_region_polygon 多边形轮廓"},
            {"gen_region_polygon_filled", "gen_region_polygon_filled 多边形填充"},
            {"dilation_circle", "dilation_circle 圆膨胀"},
            {"gray_opening", "gray_opening 灰度开运算"},
            {"gray_closing", "gray_closing 灰度闭运算"},
            {"gray_opening_rect", "gray_opening_rect 矩形灰度开"},
            {"dyn_threshold", "dyn_threshold 局部动态阈值"},
            {"binary_threshold", "binary_threshold 自动阈值"},
            {"smallest_rectangle1", "smallest_rectangle1 最小外接矩形"},
            {"smallest_rectangle2", "smallest_rectangle2 最小外接旋转矩形"},
            {"smallest_circle", "smallest_circle 最小外接圆"},
            {"area_center", "area_center 面积与质心"},
            {"set_metrology_model_image_size",
             "set_metrology_model_image_size 设置图像尺寸"},
            {"add_metrology_object_circle_measure",
             "add_metrology_object_circle_measure 加圆"},
            {"add_metrology_object_ellipse_measure",
             "add_metrology_object_ellipse_measure 加椭圆"},
            {"add_metrology_object_line_measure",
             "add_metrology_object_line_measure 加直线"},
            {"add_metrology_object_rectangle2_measure",
             "add_metrology_object_rectangle2_measure 加矩形"},
            {"add_metrology_object_generic",
             "add_metrology_object_generic 通用加对象"},
            {"apply_metrology_model", "apply_metrology_model 执行测量"},
            {"get_metrology_object_result", "get_metrology_object_result 取结果"},
            {"get_metrology_object_result_contour",
             "get_metrology_object_result_contour 结果轮廓"},
        };
        for (OpSpec& o : ops)
        {
            const auto it = titles.find(o.id);
            if (it != titles.end())
                o.title = it->second;
        }
    }

    return ops;
}

} // namespace

const std::vector<OpSpec>& allOps()
{
    static const std::vector<OpSpec> ops = buildOps();
    return ops;
}

const OpSpec* findOp(const std::string& id)
{
    // (comment)
    const std::string key =
        (id == "gray_derosion_rect") ? "gray_erosion_rect" : id;
    for (const OpSpec& o : allOps())
        if (o.id == key)
            return &o;
    return nullptr;
}

std::map<std::string, std::string> defaultParams(const OpSpec& spec)
{
    std::map<std::string, std::string> p;
    for (const ParamSpec& s : spec.params)
        p[s.name] = s.def;
    return p;
}

int parseInt(const std::map<std::string, std::string>& p,
             const std::string& name, int def)
{
    auto it = p.find(name);
    if (it == p.end() || it->second.empty())
        return def;
    try
    {
        size_t pos = 0;
        const int v = std::stoi(it->second, &pos);
        if (pos != it->second.size())
            throw std::invalid_argument("trailing");
        return v;
    }
    catch (const std::exception&)
    {
        throw std::invalid_argument("parameter must be an integer");
    }
}

double parseDouble(const std::map<std::string, std::string>& p,
                   const std::string& name, double def)
{
    auto it = p.find(name);
    if (it == p.end() || it->second.empty())
        return def;
    try
    {
        size_t pos = 0;
        const double v = std::stod(it->second, &pos);
        if (pos != it->second.size())
            throw std::invalid_argument("trailing");
        return v;
    }
    catch (const std::exception&)
    {
        throw std::invalid_argument("parameter must be a double");
    }
}

bool parseBool(const std::map<std::string, std::string>& p,
               const std::string& name, bool def)
{
    auto it = p.find(name);
    if (it == p.end() || it->second.empty())
        return def;
    return truthy(it->second);
}

std::string parseString(const std::map<std::string, std::string>& p,
                        const std::string& name, const std::string& def)
{
    auto it = p.find(name);
    if (it == p.end() || it->second.empty())
        return def;
    return it->second;
}

namespace {

// 匹配算子的进程内模型 store（与 metrology handle 类似；vision_ops/vision_gui
// 同一进程内 create 后可 find/adapt）。句柄 0 表示“当前”对应类型的模型。
std::map<int, match::shapeMatch::ShapeModel> g_shapeModels;
int g_nextShapeHandle = 1;
int g_shapeCurrent = 0;       // 最近创建的形状模型（任意变体）
int g_shapeBaseCurrent = 0;   // create_shape_model
int g_shapeScaledCurrent = 0; // create_scaled_shape_model
int g_shapeAnisoCurrent = 0;  // create_aniso_shape_model

std::map<int, match::nccMatch::NccModel> g_nccModels;
int g_nextNccHandle = 1;
int g_nccCurrent = 0;

// HALCON get/set_*_model_origin 的原点坐标是相对“建模板图像的 domain 质心”的偏移。
// 本库无 domain 元数据，模板按完整矩形图像处理，因此这里记录建模型时模板图中心。
struct ModelDomainCenter
{
    double row;
    double col;
};
std::map<int, ModelDomainCenter> g_shapeDomains;
std::map<int, ModelDomainCenter> g_nccDomains;

cv::Mat templateImageFromParams(const std::map<std::string, std::string>& p,
                                const hv::Image& image)
{
    const std::string path = parseString(p, "template_file", "");
    if (path.empty())
        return image.plane0();
    cv::Mat t;
    std::string err;
    if (!vision::loadGray(path, t, err))
        throw std::runtime_error("template_file: " + err);
    return t;
}

hv::Region regionFileOrFullFromParams(
    const std::map<std::string, std::string>& p, const std::string& name,
    const hv::Image& image)
{
    const std::string path = parseString(p, name, "");
    if (path.empty())
    {
        if (image.empty())
            throw std::invalid_argument(
                name + ": empty and no input image for full-domain fallback");
        return fullRegion(image);
    }
    cv::Mat m;
    std::string err;
    if (!vision::loadGray(path, m, err))
        throw std::runtime_error(name + ": " + err);
    return hv::Region::fromMask(m);
}

std::vector<std::string> splitCsvStrings(const std::string& s)
{
    std::vector<std::string> out;
    size_t start = 0;
    while (start <= s.size())
    {
        const size_t comma = s.find(',', start);
        std::string item =
            s.substr(start, comma == std::string::npos ? std::string::npos
                                                       : comma - start);
        while (!item.empty() &&
               (item.front() == ' ' || item.front() == '\t'))
            item.erase(item.begin());
        while (!item.empty() &&
               (item.back() == ' ' || item.back() == '\t'))
            item.pop_back();
        if (!item.empty())
            out.push_back(item);
        if (comma == std::string::npos)
            break;
        start = comma + 1;
    }
    return out;
}

std::vector<cv::Mat> loadGrayList(const std::map<std::string, std::string>& p,
                                  const std::string& name,
                                  const hv::Image& image, bool require8U)
{
    std::vector<cv::Mat> out;
    const std::string spec = parseString(p, name, "");
    if (spec.empty())
    {
        if (image.empty())
            throw std::invalid_argument(name + ": empty and no input image");
        cv::Mat m = image.plane0();
        if (!m.isContinuous())
            m = m.clone();
        out.push_back(m);
    }
    else
    {
        for (const std::string& path : splitCsvStrings(spec))
        {
            cv::Mat m;
            std::string err;
            if (!vision::loadGray(path, m, err))
                throw std::runtime_error(name + ": " + err);
            out.push_back(std::move(m));
        }
    }
    if (out.empty())
        throw std::invalid_argument(name + ": empty image list");
    for (cv::Mat& m : out)
    {
        if (m.channels() != 1)
            throw std::invalid_argument(name + ": images must be single-channel");
        if (require8U && m.depth() != CV_8U)
            throw std::invalid_argument(name + ": images must be 8-bit");
        if (m.size() != out[0].size())
            throw std::invalid_argument(name + ": images must have the same size");
        if (!m.isContinuous())
            m = m.clone();
    }
    return out;
}

double depthScaleOf(const cv::Mat& m)
{
    if (m.depth() == CV_8U)
        return 1.0 / 255.0;
    if (m.depth() == CV_16U)
        return 1.0 / 65535.0;
    if (m.depth() == CV_32F)
        return 1.0;
    throw std::invalid_argument(
        "images: unsupported depth (need 8U, 16U or 32F)");
}

std::vector<cv::Mat> loadPsImages(const std::map<std::string, std::string>& p,
                                  const hv::Image& image, double& scale)
{
    std::vector<cv::Mat> raw;
    const std::string spec = parseString(p, "images", "");
    if (spec.empty())
    {
        if (image.empty())
            throw std::invalid_argument("images: empty and no input image");
        cv::Mat cur = image.plane0();
        if (!cur.isContinuous())
            cur = cur.clone();
        // 单图输入时的自检/演示默认：重复 3 次；真实使用请给 images 列表。
        raw.push_back(cur);
        raw.push_back(cur.clone());
        raw.push_back(cur.clone());
    }
    else
    {
        for (const std::string& path : splitCsvStrings(spec))
        {
            cv::Mat m;
            std::string err;
            if (!vision::loadGray(path, m, err))
                throw std::runtime_error("images: " + err);
            raw.push_back(std::move(m));
        }
    }
    if (raw.empty())
        throw std::invalid_argument("images: empty image list");
    const int depth = raw[0].depth();
    scale = depthScaleOf(raw[0]);
    const cv::Size sz = raw[0].size();
    std::vector<cv::Mat> out;
    out.reserve(raw.size());
    for (const cv::Mat& m : raw)
    {
        if (m.size() != sz)
            throw std::invalid_argument("images: images must have the same size");
        if (m.depth() != depth)
            throw std::invalid_argument("images: images must have the same depth");
        cv::Mat f;
        m.convertTo(f, CV_32F);
        out.push_back(std::move(f));
    }
    return out;
}

match::shapeMatch::CreateParams
shapeCreateParamsFrom(const std::map<std::string, std::string>& p, int variant)
{
    match::shapeMatch::CreateParams cp;
    cp.numLevels = parseInt(p, "num_levels", 0);
    cp.angleStart = parseDouble(p, "angle_start", 0.0);
    cp.angleExtent = parseDouble(p, "angle_extent", 0.0);
    cp.angleStep = parseDouble(p, "angle_step", 0.0);
    cp.optimization = lower(parseString(p, "optimization", "auto"));
    cp.metric = lower(parseString(p, "metric", "use_polarity"));
    cp.contrastAuto = parseBool(p, "auto_contrast", true);
    cp.contrastLow = parseDouble(p, "contrast_low", 30.0);
    cp.contrastHigh = parseDouble(p, "contrast_high", cp.contrastLow);
    cp.minSize = parseInt(p, "min_size", -1);
    cp.minContrast = parseDouble(p, "min_contrast", -1.0);
    if (variant == 2)
    {
        cp.scaleMin = parseDouble(p, "scale_min", 0.9);
        cp.scaleMax = parseDouble(p, "scale_max", 1.1);
        cp.scaleStep = parseDouble(p, "scale_step", 0.0);
    }
    else if (variant == 3)
    {
        cp.scaleRowMin = parseDouble(p, "scale_row_min", 0.9);
        cp.scaleRowMax = parseDouble(p, "scale_row_max", 1.1);
        cp.scaleRowStep = parseDouble(p, "scale_row_step", 0.0);
        cp.scaleColMin = parseDouble(p, "scale_col_min", 0.9);
        cp.scaleColMax = parseDouble(p, "scale_col_max", 1.1);
        cp.scaleColStep = parseDouble(p, "scale_col_step", 0.0);
    }
    return cp;
}

match::nccMatch::NccCreateParams
nccCreateParamsFrom(const std::map<std::string, std::string>& p)
{
    match::nccMatch::NccCreateParams cp;
    cp.numLevels = parseInt(p, "num_levels", 0);
    cp.angleStart = parseDouble(p, "angle_start", 0.0);
    cp.angleExtent = parseDouble(p, "angle_extent", 0.0);
    cp.angleStep = parseDouble(p, "angle_step", 0.0);
    cp.metric = lower(parseString(p, "metric", "use_polarity"));
    return cp;
}

int shapeHandleFrom(const std::map<std::string, std::string>& p, int kind)
{
    int handle = parseInt(p, "handle", 0);
    if (handle == 0)
    {
        if (kind == 1)
            handle = g_shapeBaseCurrent;
        else if (kind == 2)
            handle = g_shapeScaledCurrent;
        else if (kind == 3)
            handle = g_shapeAnisoCurrent;
        else
            handle = g_shapeCurrent;
    }
    if (handle == 0 || g_shapeModels.find(handle) == g_shapeModels.end())
        throw std::runtime_error(
            "shape model handle not found (create a model first)");
    return handle;
}

int nccHandleFrom(const std::map<std::string, std::string>& p)
{
    int handle = parseInt(p, "handle", 0);
    if (handle == 0)
        handle = g_nccCurrent;
    if (handle == 0 || g_nccModels.find(handle) == g_nccModels.end())
        throw std::runtime_error(
            "NCC model handle not found (create a model first)");
    return handle;
}

struct ShapeFindParams
{
    double angleStart = 0.0;
    double angleExtent = 0.0;
    double minScore = 0.5;
    int numMatches = 1;
    double maxOverlap = 0.5;
    std::string subPixel = "least_squares";
    int numLevels = 0;
    double greediness = 0.9;
    int lowestLevel = 0;
};

ShapeFindParams shapeFindParamsFrom(const std::map<std::string, std::string>& p)
{
    ShapeFindParams f;
    f.angleStart = parseDouble(p, "angle_start", 0.0);
    f.angleExtent = parseDouble(p, "angle_extent", 0.0);
    f.minScore = parseDouble(p, "min_score", 0.5);
    f.numMatches = parseInt(p, "num_matches", 1);
    f.maxOverlap = parseDouble(p, "max_overlap", 0.5);
    f.subPixel = parseString(p, "sub_pixel", "least_squares");
    f.numLevels = parseInt(p, "num_levels", 0);
    f.greediness = parseDouble(p, "greediness", 0.9);
    f.lowestLevel = parseInt(p, "lowest_level", 0);
    return f;
}

void appendShapeMatches(OpOutput& out,
                        const std::vector<match::shapeMatch::Match>& matches,
                        int handle)
{
    std::ostringstream os;
    os << "handle = " << handle << "\nmatches = " << matches.size() << "\n";
    for (size_t i = 0; i < matches.size(); ++i)
    {
        const match::shapeMatch::Match& m = matches[i];
        os << "match[" << i << "].row = " << fmt(m.row, 10) << "\n";
        os << "match[" << i << "].column = " << fmt(m.col, 10) << "\n";
        os << "match[" << i << "].angle = " << fmt(m.angle, 10) << "\n";
        os << "match[" << i << "].score = " << fmt(m.score, 10) << "\n";
        os << "match[" << i << "].scale = " << fmt(m.scale, 10) << "\n";
        os << "match[" << i << "].scale_row = " << fmt(m.scaleRow, 10) << "\n";
        os << "match[" << i << "].scale_col = " << fmt(m.scaleCol, 10) << "\n";
        addMeasureMarker(out, m.row, m.col);
    }
    out.text = os.str();
}

void appendNccMatches(OpOutput& out,
                      const std::vector<match::nccMatch::NccMatch>& matches,
                      int handle)
{
    std::ostringstream os;
    os << "handle = " << handle << "\nmatches = " << matches.size() << "\n";
    for (size_t i = 0; i < matches.size(); ++i)
    {
        const match::nccMatch::NccMatch& m = matches[i];
        os << "match[" << i << "].row = " << fmt(m.row, 10) << "\n";
        os << "match[" << i << "].column = " << fmt(m.col, 10) << "\n";
        os << "match[" << i << "].angle = " << fmt(m.angle, 10) << "\n";
        os << "match[" << i << "].score = " << fmt(m.score, 10) << "\n";
        addMeasureMarker(out, m.row, m.col);
    }
    out.text = os.str();
}

// ---- 平面可变形匹配（planar deformable）模型 store 与参数解析 ----
std::vector<int> parseHandleIds(const std::string& s)
{
    std::vector<int> out;
    size_t start = 0;
    while (start <= s.size())
    {
        size_t end = s.find(',', start);
        std::string t = s.substr(start, end == std::string::npos
                                             ? std::string::npos
                                             : end - start);
        size_t a = 0, b = t.size();
        while (a < b && std::isspace((unsigned char)t[a]))
            ++a;
        while (b > a && std::isspace((unsigned char)t[b - 1]))
            --b;
        if (b > a)
            out.push_back(std::stoi(t.substr(a, b - a)));
        if (end == std::string::npos)
            break;
        start = end + 1;
    }
    return out;
}

struct PluralShapeMatch
{
    int modelIndex = 0;
    int handle = 0;
    match::shapeMatch::Match match;
};

std::vector<std::pair<int, int>> matchingHandlesFrom(
    const std::map<std::string, std::string>& params, int kind)
{
    const std::vector<int> raw =
        parseHandleIds(parseString(params, "handles", "0"));
    std::vector<std::pair<int, int>> out;
    for (size_t i = 0; i < raw.size(); ++i)
    {
        int handle = raw[i];
        if (handle == 0)
        {
            if (kind == 0)
                handle = g_nccCurrent;
            else if (kind == 1)
                handle = g_shapeBaseCurrent;
            else if (kind == 2)
                handle = g_shapeScaledCurrent;
            else
                handle = g_shapeAnisoCurrent;
        }
        if (handle == 0)
            continue;
        const bool exists = (kind == 0) ? (g_nccModels.count(handle) != 0)
                                        : (g_shapeModels.count(handle) != 0);
        if (!exists)
            throw std::runtime_error(
                kind == 0 ? "NCC model handle not found in handles"
                          : "shape model handle not found in handles");
        out.emplace_back(int(i), handle);
    }
    return out;
}

bool runOpAuxPluralMatching(
    const std::string& op, const hv::Image& image,
    const std::map<std::string, std::string>& params, OpOutput& out)
{
    const bool isShape = op == "find_shape_models" ||
                         op == "find_scaled_shape_models" ||
                         op == "find_aniso_shape_models";
    const bool isNcc = op == "find_ncc_models";
    if (!isShape && !isNcc)
        return false;
    const int kind = op == "find_shape_models"
                         ? 1
                         : op == "find_scaled_shape_models"
                               ? 2
                               : op == "find_aniso_shape_models" ? 3 : 0;
    const std::vector<std::pair<int, int>> handles =
        matchingHandlesFrom(params, isNcc ? 0 : kind);
    const ShapeFindParams f = shapeFindParamsFrom(params);
    std::ostringstream os;
    os << "models = " << handles.size() << "\n";
    if (handles.empty() || (isShape && f.numMatches <= 0) ||
        (isNcc && parseInt(params, "num_matches", 1) <= 0))
    {
        os << "matches = 0\n";
        out.text = os.str();
        return true;
    }

    if (isNcc)
    {
        const double angleStart = parseDouble(params, "angle_start", 0.0);
        const double angleExtent = parseDouble(params, "angle_extent", 0.0);
        const double minScore = parseDouble(params, "min_score", 0.5);
        const int numMatches = parseInt(params, "num_matches", 1);
        const double maxOverlap = parseDouble(params, "max_overlap", 0.5);
        const std::string subPixel =
            parseString(params, "sub_pixel", "interpolation");
        const int numLevels = parseInt(params, "num_levels", 0);
        struct TaggedNcc
        {
            int modelIndex = 0;
            int handle = 0;
            match::nccMatch::NccMatch match;
        };
        std::vector<TaggedNcc> nccAll;
        for (const auto& ih : handles)
        {
            const match::nccMatch::NccModel& model = g_nccModels.at(ih.second);
            const std::vector<match::nccMatch::NccMatch> ms =
                match::nccMatch::FindNccModel(
                    image.plane0(), model, angleStart, angleExtent, minScore,
                    numMatches, maxOverlap, subPixel, numLevels);
            for (const auto& m : ms)
            {
                TaggedNcc t;
                t.modelIndex = ih.first;
                t.handle = ih.second;
                t.match = m;
                nccAll.push_back(t);
            }
        }
        std::stable_sort(nccAll.begin(), nccAll.end(),
                         [](const TaggedNcc& a, const TaggedNcc& b) {
                             if (a.match.score != b.match.score)
                                 return a.match.score > b.match.score;
                             return a.handle > b.handle;
                         });
        if (int(nccAll.size()) > numMatches)
            nccAll.resize(size_t(numMatches));
        os << "matches = " << nccAll.size() << "\n";
        for (size_t i = 0; i < nccAll.size(); ++i)
        {
            const TaggedNcc& t = nccAll[i];
            os << "match[" << i << "].model_index = " << t.modelIndex << "\n";
            os << "match[" << i << "].handle = " << t.handle << "\n";
            os << "match[" << i << "].row = " << fmt(t.match.row, 10) << "\n";
            os << "match[" << i << "].column = " << fmt(t.match.col, 10)
               << "\n";
            os << "match[" << i << "].angle = " << fmt(t.match.angle, 10)
               << "\n";
            os << "match[" << i << "].score = " << fmt(t.match.score, 10)
               << "\n";
            addMeasureMarker(out, t.match.row, t.match.col);
        }
        out.text = os.str();
        return true;
    }

    std::vector<PluralShapeMatch> all;
    for (const auto& ih : handles)
    {
        const match::shapeMatch::ShapeModel& model = g_shapeModels.at(ih.second);
        std::vector<match::shapeMatch::Match> ms;
        if (op == "find_shape_models")
            ms = match::shapeMatch::FindShapeModel(
                image.plane0(), model, f.angleStart, f.angleExtent, f.minScore,
                f.numMatches, f.maxOverlap, f.subPixel, f.numLevels,
                f.greediness, f.lowestLevel);
        else if (op == "find_scaled_shape_models")
            ms = match::shapeMatch::FindScaledShapeModel(
                image.plane0(), model, f.angleStart, f.angleExtent,
                parseDouble(params, "scale_min", 0.9),
                parseDouble(params, "scale_max", 1.1), f.minScore,
                f.numMatches, f.maxOverlap, f.subPixel, f.numLevels,
                f.greediness, f.lowestLevel);
        else
            ms = match::shapeMatch::FindAnisoShapeModel(
                image.plane0(), model, f.angleStart, f.angleExtent,
                parseDouble(params, "scale_row_min", 0.9),
                parseDouble(params, "scale_row_max", 1.1),
                parseDouble(params, "scale_col_min", 0.9),
                parseDouble(params, "scale_col_max", 1.1), f.minScore,
                f.numMatches, f.maxOverlap, f.subPixel, f.numLevels,
                f.greediness, f.lowestLevel);
        for (const auto& m : ms)
        {
            PluralShapeMatch t;
            t.modelIndex = ih.first;
            t.handle = ih.second;
            t.match = m;
            all.push_back(t);
        }
    }
    std::stable_sort(all.begin(), all.end(),
                     [](const PluralShapeMatch& a, const PluralShapeMatch& b) {
                         if (a.match.score != b.match.score)
                             return a.match.score > b.match.score;
                         return a.handle > b.handle;
                     });
    if (int(all.size()) > f.numMatches)
        all.resize(size_t(f.numMatches));
    os << "matches = " << all.size() << "\n";
    for (size_t i = 0; i < all.size(); ++i)
    {
        const PluralShapeMatch& t = all[i];
        const match::shapeMatch::Match& m = t.match;
        os << "match[" << i << "].model_index = " << t.modelIndex << "\n";
        os << "match[" << i << "].handle = " << t.handle << "\n";
        os << "match[" << i << "].row = " << fmt(m.row, 10) << "\n";
        os << "match[" << i << "].column = " << fmt(m.col, 10) << "\n";
        os << "match[" << i << "].angle = " << fmt(m.angle, 10) << "\n";
        os << "match[" << i << "].score = " << fmt(m.score, 10) << "\n";
        os << "match[" << i << "].scale = " << fmt(m.scale, 10) << "\n";
        os << "match[" << i << "].scale_row = " << fmt(m.scaleRow, 10)
           << "\n";
        os << "match[" << i << "].scale_col = " << fmt(m.scaleCol, 10)
           << "\n";
        addMeasureMarker(out, m.row, m.col);
    }
    out.text = os.str();
    return true;
}

std::map<int, match::planarDeform::Model> g_planarModels;
int g_nextPlanarHandle = 1;
int g_planarCurrent = 0;
int g_planarUncalibCurrent = 0;
int g_planarCalibCurrent = 0;
std::map<int, ModelDomainCenter> g_planarDomains;

match::planarDeform::CreateParams
planarCreateParamsFrom(const std::map<std::string, std::string>& p)
{
    match::planarDeform::CreateParams cp;
    cp.numLevels = parseInt(p, "num_levels", 0);
    cp.angleStart = parseDouble(p, "angle_start", -0.4);
    cp.angleExtent = parseDouble(p, "angle_extent", 0.8);
    cp.angleStep = parseDouble(p, "angle_step", 0.0);
    cp.scaleRMin = parseDouble(p, "scale_r_min", 0.9);
    cp.scaleRMax = parseDouble(p, "scale_r_max", 1.1);
    cp.scaleRStep = parseDouble(p, "scale_r_step", 0.0);
    cp.scaleCMin = parseDouble(p, "scale_c_min", 0.9);
    cp.scaleCMax = parseDouble(p, "scale_c_max", 1.1);
    cp.scaleCStep = parseDouble(p, "scale_c_step", 0.0);
    cp.optimization = lower(parseString(p, "optimization", "auto"));
    cp.metric = lower(parseString(p, "metric", "use_polarity"));
    cp.contrastLow = parseDouble(p, "contrast_low", 0.0);
    cp.contrastHigh = parseDouble(p, "contrast_high", 0.0);
    cp.minContrast = parseDouble(p, "min_contrast", 0.0);
    cp.partSize = lower(parseString(p, "part_size", "big"));
    cp.minSize = parseInt(p, "min_size", -1);
    return cp;
}

match::planarDeform::FindParams
planarFindParamsFrom(const std::map<std::string, std::string>& p)
{
    match::planarDeform::FindParams fp;
    fp.angleStart = parseDouble(p, "angle_start", -0.4);
    fp.angleExtent = parseDouble(p, "angle_extent", 0.8);
    fp.scaleRMin = parseDouble(p, "scale_r_min", 0.9);
    fp.scaleRMax = parseDouble(p, "scale_r_max", 1.1);
    fp.scaleCMin = parseDouble(p, "scale_c_min", 0.9);
    fp.scaleCMax = parseDouble(p, "scale_c_max", 1.1);
    fp.minScore = parseDouble(p, "min_score", 0.5);
    fp.numMatches = parseInt(p, "num_matches", 1);
    fp.maxOverlap = parseDouble(p, "max_overlap", 0.5);
    fp.numLevels = parseInt(p, "num_levels", 0);
    fp.greediness = parseDouble(p, "greediness", 0.9);
    fp.subpixel = parseString(p, "sub_pixel", "least_squares_very_high");
    fp.angleChangeRestriction =
        parseDouble(p, "angle_change_restriction", -1.0);
    fp.anisoScaleChangeRestriction =
        parseDouble(p, "aniso_scale_change_restriction", -1.0);
    return fp;
}

match::planarDeform::Camera
planarCameraFrom(const std::map<std::string, std::string>& p,
                 const cv::Mat& templ)
{
    const std::string s = parseString(p, "cam", "");
    if (s.empty())
    {
        // 测试工具默认：按模板尺寸生成一个可用的简单相机内参。
        match::planarDeform::Camera c;
        c.focus = 1.0;
        c.kappa = 0.0;
        c.sx = 1.0;
        c.sy = 1.0;
        c.cx = templ.cols / 2.0;
        c.cy = templ.rows / 2.0;
        c.width = templ.cols;
        c.height = templ.rows;
        return c;
    }
    const std::vector<double> v = parseList(p, "cam", s);
    if (v.size() < 8)
        throw std::invalid_argument(
            "cam must be f,k,sx,sy,cx,cy,w,h (8 values)");
    return match::planarDeform::Camera::FromHalconTuple(v);
}

match::planarDeform::Pose
planarPoseFrom(const std::map<std::string, std::string>& p)
{
    const std::vector<double> v = parseList(p, "pose", "0,0,0.5,0,0,0");
    if (v.size() < 6)
        throw std::invalid_argument("pose must be x,y,z,rx,ry,rz (6 values)");
    return match::planarDeform::Pose::FromHalconTuple(v);
}

int planarHandleFrom(const std::map<std::string, std::string>& p,
                     bool calibrated)
{
    int handle = parseInt(p, "handle", 0);
    if (handle == 0)
        handle = calibrated ? g_planarCalibCurrent : g_planarUncalibCurrent;
    if (handle == 0 || g_planarModels.find(handle) == g_planarModels.end())
        throw std::runtime_error(
            "planar deformable model handle not found (create a model first)");
    return handle;
}

// 不区分 uncalib/calib 的 deformable 模型句柄解析（get/set_deformable_model_origin 通用）。
int planarAnyHandleFrom(const std::map<std::string, std::string>& p)
{
    int handle = parseInt(p, "handle", 0);
    if (handle == 0)
        handle = g_planarCurrent;
    if (handle == 0 || g_planarModels.find(handle) == g_planarModels.end())
        throw std::runtime_error(
            "planar deformable model handle not found (create a model first)");
    return handle;
}

void appendPlanarMatches(OpOutput& out,
                         const std::vector<match::planarDeform::Match>& matches,
                         int handle, bool calibrated)
{
    std::ostringstream os;
    os << "handle = " << handle << "\nmatches = " << matches.size() << "\n";
    for (size_t i = 0; i < matches.size(); ++i)
    {
        const match::planarDeform::Match& m = matches[i];
        os << "match[" << i << "].score = " << fmt(m.score, 10) << "\n";
        const double hw = m.homMat2D(2, 2) != 0.0 ? m.homMat2D(2, 2) : 1.0;
        const double originCol = m.homMat2D(0, 2) / hw;
        const double originRow = m.homMat2D(1, 2) / hw;
        os << "match[" << i << "].origin_row = " << fmt(originRow, 10)
           << "\n";
        os << "match[" << i << "].origin_column = " << fmt(originCol, 10)
           << "\n";
        os << "match[" << i << "].base_angle = " << fmt(m.base.angle, 10)
           << "\n";
        os << "match[" << i << "].base_scale_row = "
           << fmt(m.base.scaleRow, 10) << "\n";
        os << "match[" << i << "].base_scale_col = "
           << fmt(m.base.scaleCol, 10) << "\n";
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 3; ++c)
                os << "match[" << i << "].h" << r << c << " = "
                   << fmt(m.homMat2D(r, c), 12) << "\n";
        if (calibrated)
        {
            os << "match[" << i << "].pose_x = " << fmt(m.pose.x, 10) << "\n";
            os << "match[" << i << "].pose_y = " << fmt(m.pose.y, 10) << "\n";
            os << "match[" << i << "].pose_z = " << fmt(m.pose.z, 10) << "\n";
            os << "match[" << i << "].pose_rx = " << fmt(m.pose.rx, 10)
               << "\n";
            os << "match[" << i << "].pose_ry = " << fmt(m.pose.ry, 10)
               << "\n";
            os << "match[" << i << "].pose_rz = " << fmt(m.pose.rz, 10)
               << "\n";
        }
        addMeasureMarker(out, originRow, originCol);
    }
    out.text = os.str();
}

} // namespace

const std::vector<std::string>& categories()
{
    static const std::vector<std::string> cats = {
        "图像", "滤波器", "边缘", "线段", "亚像素", "区域", "区域生成", "特征",
        "度量", "匹配", "3D", "位运算", "算术", "变换", "几何", "分割",
        "纹理"};
    return cats;
}

static bool runOpAuxFilters(
    const std::string& id, const std::string& op, const hv::Image& image,
    const std::map<std::string, std::string>& params, OpOutput& out)
{
    auto pushImage = [&](const hv::Image& res) {
        out.images.push_back(res.plane0().clone());
        out.imageNames.push_back(id);
        out.text = imageStatsText(out.images.back(), "out");
    };
    if (op == "scale_image_max")
    {
        pushImage(hv::scaleImageMax(image));
        return true;
    }
    if (op == "equ_histo_image")
    {
        pushImage(hv::equHistoImage(image));
        return true;
    }
    if (op == "emphasize")
    {
        const int mw = parseInt(params, "mask_width", 7);
        const int mh = parseInt(params, "mask_height", 7);
        const double factor = parseDouble(params, "factor", 1.0);
        pushImage(hv::emphasizeImage(image, mw, mh, factor));
        return true;
    }
    if (op == "illuminate")
    {
        const int mw = parseInt(params, "mask_width", 101);
        const int mh = parseInt(params, "mask_height", 101);
        const double factor = parseDouble(params, "factor", 0.7);
        pushImage(hv::illuminateImage(image, mw, mh, factor));
        return true;
    }
    if (op == "mirror_image")
    {
        const std::string mode = parseString(params, "mode", "row");
        pushImage(hv::mirrorImage(image, mode));
        return true;
    }
    if (op == "prewitt_amp")
    {
        pushImage(hv::prewittAmp(image));
        return true;
    }
    if (op == "fill_interlace")
    {
        pushImage(hv::fillInterlace(image, parseString(params, "mode", "odd")));
        return true;
    }
    if (op == "bandpass_image")
    {
        pushImage(hv::bandpassImage(
            image, parseString(params, "filter_type", "lines")));
        return true;
    }
    if (op == "prewitt_dir")
    {
        hv::PrewittDirResult r = hv::prewittDir(image);
        out.images.push_back(r.amplitude.plane0().clone());
        out.imageNames.push_back("prewitt_amp");
        out.images.push_back(r.direction.plane0().clone());
        out.imageNames.push_back("prewitt_dir");
        out.text = imageStatsText(out.images.front(), "amp");
        return true;
    }
    if (op == "kirsch_amp")
    {
        pushImage(hv::kirschAmp(image));
        return true;
    }
    if (op == "roberts")
    {
        const std::string ft =
            parseString(params, "filter_type", "roberts_max");
        pushImage(hv::roberts(image, ft));
        return true;
    }
    return false;
}

static bool parseOpPixelType(const std::string& s, hv::PixelType& t)
{
    const std::string v = lower(s);
    if (v == "byte") { t = hv::PixelType::Byte; return true; }
    if (v == "int1") { t = hv::PixelType::Int1; return true; }
    if (v == "int2") { t = hv::PixelType::Int2; return true; }
    if (v == "uint2") { t = hv::PixelType::UInt2; return true; }
    if (v == "int4") { t = hv::PixelType::Int4; return true; }
    if (v == "real" || v == "float") { t = hv::PixelType::Float; return true; }
    return false;
}

static std::vector<int> parseCsvInts(const std::string& s, const char* what)
{
    std::vector<int> out;
    for (const std::string& item : splitCsvStrings(s))
    {
        try
        {
            size_t pos = 0;
            const int v = std::stoi(item, &pos);
            if (pos != item.size())
                throw std::invalid_argument("trailing");
            out.push_back(v);
        }
        catch (const std::exception&)
        {
            throw std::invalid_argument(std::string(what) +
                                        ": expected comma-separated integers");
        }
    }
    return out;
}

static std::vector<double> parseCsvDoubles(const std::string& s,
                                           const char* what)
{
    std::vector<double> out;
    for (const std::string& item : splitCsvStrings(s))
    {
        try
        {
            size_t pos = 0;
            const double v = std::stod(item, &pos);
            if (pos != item.size())
                throw std::invalid_argument("trailing");
            out.push_back(v);
        }
        catch (const std::exception&)
        {
            throw std::invalid_argument(std::string(what) +
                                        ": expected comma-separated numbers");
        }
    }
    return out;
}

static bool runOpAuxImage(
    const std::string& id, const std::string& op, const hv::Image& image,
    const std::map<std::string, std::string>& params,
    const std::vector<hv::Region>& regions, OpOutput& out)
{
    auto pushImage = [&](const hv::Image& res) {
        out.images.push_back(res.plane0().clone());
        out.imageNames.push_back(id);
        out.text = imageStatsText(out.images.back(), "out");
    };
    if (op == "copy_image")
    {
        pushImage(hv::copyImage(image));
        return true;
    }
    if (op == "get_image_size")
    {
        std::ostringstream os;
        os << "width = " << image.width() << "\nheight = " << image.height()
           << "\n";
        out.text = os.str();
        return true;
    }
    if (op == "get_image_type")
    {
        out.text = "type = " + hv::imageTypeString(image) + "\n";
        return true;
    }
    if (op == "gen_image_const")
    {
        hv::PixelType type;
        if (!parseOpPixelType(parseString(params, "type", "byte"), type))
            throw std::invalid_argument("gen_image_const: invalid Type");
        pushImage(hv::genImageConst(type, parseInt(params, "width", 512),
                                    parseInt(params, "height", 512)));
        return true;
    }
    if (op == "gen_image_proto")
    {
        pushImage(hv::genImageProto(image,
                                    parseDouble(params, "grayval", 0.0)));
        return true;
    }
    if (op == "gen_image_gray_ramp")
    {
        pushImage(hv::genImageGrayRamp(
            parseDouble(params, "alpha", 1.0),
            parseDouble(params, "beta", 1.0),
            parseDouble(params, "mean", 128.0),
            parseInt(params, "row", 256), parseInt(params, "column", 256),
            parseInt(params, "width", 512), parseInt(params, "height", 512)));
        return true;
    }
    if (op == "change_format")
    {
        pushImage(hv::changeFormat(image, parseInt(params, "width", 512),
                                   parseInt(params, "height", 512)));
        return true;
    }
    if (op == "crop_part")
    {
        pushImage(hv::cropPart(
            image, parseInt(params, "row", 0), parseInt(params, "column", 0),
            parseInt(params, "width", 128), parseInt(params, "height", 128)));
        return true;
    }
    if (op == "get_grayval")
    {
        const std::vector<int> rows =
            parseCsvInts(parseString(params, "rows", "0"), "rows");
        const std::vector<int> cols =
            parseCsvInts(parseString(params, "cols", "0"), "cols");
        const std::vector<double> vals = hv::getGrayval(image, rows, cols);
        std::ostringstream os;
        os << "grayval (" << vals.size() << "):";
        for (size_t i = 0; i < vals.size(); ++i)
            os << " " << fmt(vals[i], 10);
        os << "\n";
        out.text = os.str();
        return true;
    }
    if (op == "set_grayval")
    {
        const std::vector<int> rows =
            parseCsvInts(parseString(params, "rows", "0"), "rows");
        const std::vector<int> cols =
            parseCsvInts(parseString(params, "cols", "0"), "cols");
        const std::vector<double> vals =
            parseCsvDoubles(parseString(params, "grayvals", "0"), "grayvals");
        pushImage(hv::setGrayval(image, rows, cols, vals));
        return true;
    }
    if (op == "region_to_label")
    {
        hv::PixelType type;
        if (!parseOpPixelType(parseString(params, "type", "int2"), type))
            throw std::invalid_argument("region_to_label: invalid Type");
        if (regions.empty())
            throw std::invalid_argument("region_to_label: no input region");
        pushImage(hv::regionToLabel(regions, type,
                                    parseInt(params, "width", 512),
                                    parseInt(params, "height", 512)));
        return true;
    }
    return false;
}

static std::string formatIntList(const std::vector<int>& values, size_t cap)
{
    std::ostringstream os;
    const size_t n = std::min(values.size(), cap);
    for (size_t i = 0; i < n; ++i)
    {
        if (i)
            os << ", ";
        os << values[i];
    }
    if (values.size() > cap)
        os << ", ... (" << (values.size() - cap) << " more)";
    return os.str();
}

static bool runOpAuxRegionCreate(
    const std::string& id, const std::string& op, const hv::Image& image,
    const std::map<std::string, std::string>& params, const hv::Region& region,
    OpOutput& out)
{
    if (op == "gen_empty_region")
    {
        out.regions.push_back(hv::genEmptyRegion());
        out.text = regionStatsText(out.regions, image);
        return true;
    }
    if (op == "gen_checker_region")
    {
        out.regions.push_back(hv::genCheckerRegion(
            parseInt(params, "width_region", 511),
            parseInt(params, "height_region", 511),
            parseInt(params, "width_pattern", 64),
            parseInt(params, "height_pattern", 64)));
        out.text = regionStatsText(out.regions, image);
        return true;
    }
    if (op == "gen_grid_region")
    {
        out.regions.push_back(hv::genGridRegion(
            parseInt(params, "row_steps", 10),
            parseInt(params, "column_steps", 10),
            parseString(params, "type", "lines"),
            parseInt(params, "width", 512),
            parseInt(params, "height", 512)));
        out.text = regionStatsText(out.regions, image);
        return true;
    }
    if (op == "gen_region_runs")
    {
        const std::vector<int> rows =
            parseCsvInts(parseString(params, "rows", "0"), "rows");
        const std::vector<int> cbs =
            parseCsvInts(parseString(params, "cols_begin", "0"), "cols_begin");
        const std::vector<int> ces =
            parseCsvInts(parseString(params, "cols_end", "0"), "cols_end");
        out.regions.push_back(hv::genRegionRuns(rows, cbs, ces));
        out.text = regionStatsText(out.regions, image);
        return true;
    }
    if (op == "label_to_region")
    {
        out.regions = hv::labelToRegion(image);
        out.text = regionStatsText(out.regions, image);
        return true;
    }
    if (op == "get_region_points")
    {
        std::vector<int> rows;
        std::vector<int> cols;
        hv::getRegionPoints(region, rows, cols);
        std::ostringstream os;
        os << "point count = " << rows.size() << "\n";
        os << "row = [" << formatIntList(rows, 256) << "]\n";
        os << "column = [" << formatIntList(cols, 256) << "]\n";
        out.text = os.str();
        return true;
    }
    if (op == "get_region_convex")
    {
        const std::vector<std::pair<int32_t, int32_t>> verts =
            hv::regionConvexHullVertices(region);
        std::vector<int> rows, cols;
        rows.reserve(verts.size() + 1);
        cols.reserve(verts.size() + 1);
        for (const auto& p : verts)
        {
            rows.push_back(p.first);
            cols.push_back(p.second);
        }
        if (!verts.empty())
        {
            rows.push_back(verts.front().first);
            cols.push_back(verts.front().second);
        }
        std::ostringstream os;
        os << "point count = " << rows.size() << "\n";
        os << "row = [" << formatIntList(rows, 256) << "]\n";
        os << "column = [" << formatIntList(cols, 256) << "]\n";
        out.text = os.str();
        return true;
    }
    if (op == "get_region_runs")
    {
        const std::vector<hv::Run>& runs = region.runs();
        std::vector<int> rows, cbs, ces;
        rows.reserve(runs.size());
        cbs.reserve(runs.size());
        ces.reserve(runs.size());
        for (const hv::Run& r : runs)
        {
            rows.push_back(r.row);
            cbs.push_back(r.cb);
            ces.push_back(r.ce);
        }
        std::ostringstream os;
        os << "run count = " << runs.size() << "\n";
        os << "row = [" << formatIntList(rows, 256) << "]\n";
        os << "column_begin = [" << formatIntList(cbs, 256) << "]\n";
        os << "column_end = [" << formatIntList(ces, 256) << "]\n";
        out.text = os.str();
        return true;
    }
    return false;
}

static std::string formatDoubleList(const std::vector<double>& values,
                                    size_t cap = 256)
{
    std::ostringstream os;
    const size_t n = std::min(values.size(), cap);
    for (size_t i = 0; i < n; ++i)
    {
        if (i)
            os << ", ";
        os << fmt(values[i], 12);
    }
    if (values.size() > cap)
        os << ", ... (" << (values.size() - cap) << " more)";
    return os.str();
}

static bool runOpAuxXldMomentsAny(
    const std::string& op, const std::map<std::string, std::string>& params,
    const std::vector<hv::XldCont>& contours, OpOutput& out)
{
    if (op != "moments_any_xld" && op != "moments_any_points_xld")
        return false;
    const std::string mode = parseString(params, "mode", "unnormalized");
    const std::vector<std::string> stP =
        splitCsvStrings(parseString(params, "p", "0"));
    const std::vector<std::string> stQ =
        splitCsvStrings(parseString(params, "q", "0"));
    if (stP.empty() || stP.size() != stQ.size())
        throw std::invalid_argument(
            "moments_any: P/Q must be non-empty and equal length");
    std::vector<int> P, Q;
    for (size_t i = 0; i < stP.size(); ++i)
    {
        P.push_back(std::stoi(stP[i]));
        Q.push_back(std::stoi(stQ[i]));
    }
    std::vector<hv::XldMomentFrame> frames;
    if (op == "moments_any_xld")
    {
        const std::vector<hv::AreaCenterXldResult> ac =
            hv::areaCenterXld(contours);
        for (const hv::AreaCenterXldResult& a : ac)
            frames.push_back({a.area, a.row, a.column, a.pointOrder});
    }
    else
    {
        const std::vector<hv::AreaCenterPointsXldResult> ac =
            hv::areaCenterPointsXld(contours);
        for (const hv::AreaCenterPointsXldResult& a : ac)
            frames.push_back({a.area, a.row, a.column, "positive"});
    }
    const std::vector<double> values =
        op == "moments_any_xld"
            ? hv::momentsAnyXld(contours, mode, frames, P, Q)
            : hv::momentsAnyPointsXld(contours, mode, frames, P, Q);
    std::ostringstream os;
    size_t k = 0;
    for (size_t i = 0; i < contours.size(); ++i)
    {
        for (size_t j = 0; j < P.size(); ++j)
        {
            os << "contour[" << i << "].M[" << P[j] << "][" << Q[j]
               << "] = " << fmt(values[k++], 12) << "\n";
        }
    }
    out.text = os.str();
    return true;
}

static bool runOpAuxXldMoreFeatures(
    const std::string& op, const std::map<std::string, std::string>& params,
    const std::vector<hv::XldCont>& contours, OpOutput& out)
{
    if (op != "get_contour_angle_xld" && op != "get_regress_params_xld" &&
        op != "dist_rectangle2_contour_points_xld" &&
        op != "dist_ellipse_contour_points_xld" &&
        op != "dist_ellipse_contour_xld" &&
        op != "rectangularity_xld")
        return false;
    std::ostringstream os;
    if (op == "rectangularity_xld")
    {
        const std::vector<double> v = hv::rectangularityXld(contours);
        for (size_t i = 0; i < v.size(); ++i)
            os << "contour[" << i << "].rectangularity = " << fmt(v[i], 12)
               << "\n";
    }
    else if (op == "dist_ellipse_contour_points_xld")
    {
        for (size_t i = 0; i < contours.size(); ++i)
        {
            const std::vector<double> d = hv::distEllipseContourPointsXld(
                contours[i], parseString(params, "mode", "unsigned"),
                parseInt(params, "clipping_end_points", 0),
                parseDouble(params, "row", 0.0),
                parseDouble(params, "column", 0.0),
                parseDouble(params, "phi", 0.0),
                parseDouble(params, "radius1", 10.0),
                parseDouble(params, "radius2", 5.0));
            os << "contour[" << i << "] = [" << formatDoubleList(d) << "]\n";
        }
    }
    else if (op == "dist_ellipse_contour_xld")
    {
        const std::vector<hv::EllipseContourDistance> ds =
            hv::distEllipseContourXld(
                contours, parseString(params, "mode", "geometric"),
                parseInt(params, "max_num_points", -1),
                parseInt(params, "clipping_end_points", 0),
                parseDouble(params, "row", 0.0),
                parseDouble(params, "column", 0.0),
                parseDouble(params, "phi", 0.0),
                parseDouble(params, "radius1", 10.0),
                parseDouble(params, "radius2", 5.0));
        for (size_t i = 0; i < ds.size(); ++i)
        {
            os << "contour[" << i << "].min_dist = " << fmt(ds[i].minDist, 12)
               << "\n";
            os << "contour[" << i << "].max_dist = " << fmt(ds[i].maxDist, 12)
               << "\n";
            os << "contour[" << i << "].avg_dist = " << fmt(ds[i].avgDist, 12)
               << "\n";
            os << "contour[" << i
               << "].sigma_dist = " << fmt(ds[i].sigmaDist, 12) << "\n";
        }
    }
    else if (op == "get_contour_angle_xld")
    {
        for (size_t i = 0; i < contours.size(); ++i)
        {
            const std::vector<double> a = hv::getContourAngleXld(
                contours[i], parseString(params, "angle_mode", "abs"),
                parseString(params, "calc_mode", "range"),
                parseInt(params, "lookaround", 3));
            os << "contour[" << i << "] = [" << formatDoubleList(a)
               << "]\n";
        }
    }
    else if (op == "get_regress_params_xld")
    {
        const std::vector<hv::XldRegressParams> rs =
            hv::getRegressParamsXld(contours);
        for (size_t i = 0; i < rs.size(); ++i)
        {
            os << "contour[" << i << "].length = " << rs[i].length << "\n";
            os << "contour[" << i << "].nx = " << fmt(rs[i].nx, 12) << "\n";
            os << "contour[" << i << "].ny = " << fmt(rs[i].ny, 12) << "\n";
            os << "contour[" << i << "].dist = " << fmt(rs[i].dist, 12)
               << "\n";
            os << "contour[" << i << "].fpx = " << fmt(rs[i].fpx, 12)
               << "\n";
            os << "contour[" << i << "].fpy = " << fmt(rs[i].fpy, 12)
               << "\n";
            os << "contour[" << i << "].lpx = " << fmt(rs[i].lpx, 12)
               << "\n";
            os << "contour[" << i << "].lpy = " << fmt(rs[i].lpy, 12)
               << "\n";
            os << "contour[" << i << "].mean = " << fmt(rs[i].mean, 12)
               << "\n";
            os << "contour[" << i
               << "].deviation = " << fmt(rs[i].deviation, 12) << "\n";
        }
    }
    else
    {
        for (size_t i = 0; i < contours.size(); ++i)
        {
            const std::vector<double> d =
                hv::distRectangle2ContourPointsXld(
                    contours[i], parseInt(params, "clipping_end_points", 0),
                    parseDouble(params, "row", 0.0),
                    parseDouble(params, "column", 0.0),
                    parseDouble(params, "phi", 0.0),
                    parseDouble(params, "length1", 10.0),
                    parseDouble(params, "length2", 10.0));
            os << "contour[" << i << "] = [" << formatDoubleList(d) << "]\n";
        }
    }
    out.text = os.str();
    return true;
}

static bool runOpAuxContourIntersections(
    const std::string& op, const std::map<std::string, std::string>& params,
    const std::vector<hv::XldCont>& contours, OpOutput& out)
{
    if (op != "intersection_line_contour_xld" &&
        op != "intersection_segment_contour_xld" &&
        op != "intersection_circle_contour_xld")
        return false;
    hv::GeometryIntersectionResult r;
    if (op == "intersection_line_contour_xld")
        r = hv::intersectionLineContourXld(
            contours, parseDouble(params, "line_row1", 47.5),
            parseDouble(params, "line_col1", 0.0),
            parseDouble(params, "line_row2", 47.5),
            parseDouble(params, "line_col2", 95.0));
    else if (op == "intersection_segment_contour_xld")
        r = hv::intersectionSegmentContourXld(
            contours, parseDouble(params, "segment_row1", 47.5),
            parseDouble(params, "segment_col1", 20.0),
            parseDouble(params, "segment_row2", 47.5),
            parseDouble(params, "segment_col2", 75.0));
    else
        r = hv::intersectionCircleContourXld(
            contours, parseDouble(params, "circle_row", 47.5),
            parseDouble(params, "circle_col", 47.5),
            parseDouble(params, "circle_radius", 30.0),
            parseDouble(params, "circle_start_phi", 0.0),
            parseDouble(params, "circle_end_phi", 6.283185307179586),
            parseString(params, "circle_point_order", "positive"));
    std::ostringstream os;
    os << "row = [" << formatDoubleList(r.rows) << "]\n";
    os << "column = [" << formatDoubleList(r.columns) << "]\n";
    if (op != "intersection_circle_contour_xld")
        os << "is_overlapping = " << (r.isOverlapping ? 1 : 0) << "\n";
    out.text = os.str();
    return true;
}

static bool runOpAuxCooc(
    const std::string& op, const std::map<std::string, std::string>& params,
    const hv::Image& image, const std::vector<hv::Region>& regions,
    OpOutput& out)
{
    if (op != "gen_cooc_matrix" && op != "cooc_feature_image" &&
        op != "cooc_feature_matrix")
        return false;
    const int ldGray = parseInt(params, "ld_gray", 6);
    const std::string direction = parseString(params, "direction", "0");
    if (op == "gen_cooc_matrix")
    {
        const std::vector<hv::Image> mats =
            hv::genCoocMatrix(regions, image, ldGray, direction);
        for (size_t i = 0; i < mats.size(); ++i)
        {
            out.images.push_back(mats[i].plane0().clone());
            if (mats.size() == 1)
                out.imageNames.push_back("cooc_matrix");
            else
                out.imageNames.push_back("cooc_matrix[" +
                                         std::to_string(i) + "]");
        }
        if (!out.images.empty())
            out.text = imageStatsText(out.images.front(), "matrix");
        return true;
    }
    std::ostringstream os;
    if (op == "cooc_feature_image")
    {
        const std::vector<hv::CoocFeatures> fs =
            hv::coocFeatureImage(regions, image, ldGray, direction);
        os << "regions = " << fs.size() << "\n";
        for (size_t i = 0; i < fs.size(); ++i)
        {
            os << "region[" << i << "].energy = " << fmt(fs[i].energy, 12)
               << "\n";
            os << "region[" << i
               << "].correlation = " << fmt(fs[i].correlation, 12) << "\n";
            os << "region[" << i
               << "].homogeneity = " << fmt(fs[i].homogeneity, 12) << "\n";
            os << "region[" << i << "].contrast = " << fmt(fs[i].contrast, 12)
               << "\n";
        }
    }
    else
    {
        const hv::CoocFeatures f = hv::coocFeatureMatrix(image);
        os << "energy = " << fmt(f.energy, 12) << "\n";
        os << "correlation = " << fmt(f.correlation, 12) << "\n";
        os << "homogeneity = " << fmt(f.homogeneity, 12) << "\n";
        os << "contrast = " << fmt(f.contrast, 12) << "\n";
    }
    out.text = os.str();
    return true;
}

static bool runOpAuxGrayRegionFeatures(
    const std::string& op, const std::map<std::string, std::string>& params,
    const hv::Image& image, const std::vector<hv::Region>& regions,
    OpOutput& out)
{
    if (op != "gray_features" && op != "select_gray")
        return false;
    const std::vector<std::string> features =
        splitCsvStrings(parseString(params, "features", "mean"));
    if (features.empty())
        throw std::invalid_argument("gray_features: empty Features");
    if (op == "gray_features")
    {
        const std::vector<double> vals =
            hv::grayFeatures(image, regions, features);
        std::ostringstream os;
        os << "regions = " << regions.size() << "\n";
        os << "features = " << features.size() << "\n";
        os << "values = [" << formatDoubleList(vals) << "]\n";
        out.text = os.str();
    }
    else
    {
        const std::vector<std::string> mins =
            splitCsvStrings(parseString(params, "min", "128"));
        const std::vector<std::string> maxs =
            splitCsvStrings(parseString(params, "max", "255"));
        out.regions = hv::selectGray(
            image, regions, features, parseString(params, "operation", "and"),
            mins, maxs);
        out.text = regionStatsText(out.regions, image);
    }
    return true;
}

static bool runOpAuxFitSurface(
    const std::string& op, const std::map<std::string, std::string>& params,
    const hv::Image& image, const std::vector<hv::Region>& regions,
    OpOutput& out)
{
    if (op != "fit_surface_first_order" && op != "fit_surface_second_order")
        return false;
    const std::string algorithm = parseString(params, "algorithm", "regression");
    const int iterations = parseInt(params, "iterations", 5);
    const double clippingFactor =
        parseDouble(params, "clipping_factor", 2.0);
    std::ostringstream os;
    os << "regions = " << regions.size() << "\n";
    for (size_t i = 0; i < regions.size(); ++i)
    {
        if (op == "fit_surface_first_order")
        {
            const hv::FitSurfaceFirstResult r = hv::fitSurfaceFirstOrder(
                image, regions[i], algorithm, iterations, clippingFactor);
            os << "region[" << i << "].alpha = " << fmt(r.alpha, 12) << "\n";
            os << "region[" << i << "].beta = " << fmt(r.beta, 12) << "\n";
            os << "region[" << i << "].gamma = " << fmt(r.gamma, 12)
               << "\n";
        }
        else
        {
            const hv::FitSurfaceSecondResult r = hv::fitSurfaceSecondOrder(
                image, regions[i], algorithm, iterations, clippingFactor);
            os << "region[" << i << "].alpha = " << fmt(r.alpha, 12) << "\n";
            os << "region[" << i << "].beta = " << fmt(r.beta, 12) << "\n";
            os << "region[" << i << "].gamma = " << fmt(r.gamma, 12)
               << "\n";
            os << "region[" << i << "].delta = " << fmt(r.delta, 12)
               << "\n";
            os << "region[" << i << "].epsilon = " << fmt(r.epsilon, 12)
               << "\n";
            os << "region[" << i << "].zeta = " << fmt(r.zeta, 12) << "\n";
        }
    }
    out.text = os.str();
    return true;
}

static bool runOpAuxXldTransform(
    const std::string& op, const std::map<std::string, std::string>& params,
    const std::vector<hv::XldCont>& contours, OpOutput& out)
{
    if (op != "affine_trans_contour_xld" &&
        op != "affine_trans_polygon_xld" &&
        op != "projective_trans_contour_xld" && op != "close_contours_xld" &&
        op != "clip_end_points_contours_xld" &&
        op != "sort_contours_xld" && op != "clip_contours_xld" &&
        op != "crop_contours_xld" && op != "polar_trans_contour_xld" &&
        op != "polar_trans_contour_xld_inv")
        return false;
    if (op == "affine_trans_contour_xld" ||
        op == "affine_trans_polygon_xld")
    {
        const std::vector<double> m = parseCsvDoubles(
            parseString(params, "matrix", "1,0,0,0,1,0"), "matrix");
        out.contours = op == "affine_trans_contour_xld"
                           ? hv::affineTransContourXld(contours, m)
                           : hv::affineTransPolygonXld(contours, m);
    }
    else if (op == "projective_trans_contour_xld")
    {
        const std::vector<double> m = parseCsvDoubles(
            parseString(params, "matrix", "1,0,0,0,1,0,0,0,1"), "matrix");
        out.contours = hv::projectiveTransContourXld(contours, m);
    }
    else if (op == "polar_trans_contour_xld")
    {
        out.contours = hv::polarTransContourXld(
            contours, parseDouble(params, "row", 0.0),
            parseDouble(params, "column", 0.0),
            parseDouble(params, "angle_start", 0.0),
            parseDouble(params, "angle_end", 6.283185307179586),
            parseDouble(params, "radius_start", 0.0),
            parseDouble(params, "radius_end", 100.0),
            parseInt(params, "width", 512),
            parseInt(params, "height", 512));
    }
    else if (op == "polar_trans_contour_xld_inv")
    {
        out.contours = hv::polarTransContourXldInv(
            contours, parseDouble(params, "row", 0.0),
            parseDouble(params, "column", 0.0),
            parseDouble(params, "angle_start", 0.0),
            parseDouble(params, "angle_end", 6.283185307179586),
            parseDouble(params, "radius_start", 0.0),
            parseDouble(params, "radius_end", 100.0),
            parseInt(params, "width_in", 512),
            parseInt(params, "height_in", 512),
            parseInt(params, "width", 512),
            parseInt(params, "height", 512));
    }
    else if (op == "close_contours_xld")
        out.contours = hv::closeContoursXld(contours);
    else if (op == "sort_contours_xld")
        out.contours = hv::sortContoursXld(
            contours, parseString(params, "sort_mode", "upper_left"),
            parseBool(params, "order", true),
            parseString(params, "row_or_col", "row"));
    else if (op == "clip_contours_xld")
        out.contours = hv::clipContoursXld(
            contours, parseInt(params, "row1", 0),
            parseInt(params, "column1", 0),
            parseInt(params, "row2", 512),
            parseInt(params, "column2", 512));
    else if (op == "crop_contours_xld")
        out.contours = hv::cropContoursXld(
            contours, parseDouble(params, "row1", 0.0),
            parseDouble(params, "col1", 0.0),
            parseDouble(params, "row2", 512.0),
            parseDouble(params, "col2", 512.0),
            parseBool(params, "close_contours", true));
    else
        out.contours = hv::clipEndPointsContoursXld(
            contours, lower(parseString(params, "mode", "length")),
            parseDouble(params, "length", 0.0));
    out.text = contourStatsText(out.contours, true);
    return true;
}

std::vector<int> lutFromSpec(const std::string& spec)
{
    if (lower(spec) == "identity")
    {
        std::vector<int> v(256);
        for (int i = 0; i < 256; ++i)
            v[size_t(i)] = i;
        return v;
    }
    std::vector<int> out;
    size_t start = 0;
    while (start <= spec.size())
    {
        const size_t end = spec.find(',', start);
        std::string item = spec.substr(
            start, end == std::string::npos ? std::string::npos : end - start);
        size_t a = 0, b = item.size();
        while (a < b && std::isspace((unsigned char)item[a]))
            ++a;
        while (b > a && std::isspace((unsigned char)item[b - 1]))
            --b;
        if (b > a)
            out.push_back(std::stoi(item.substr(a, b - a)));
        if (end == std::string::npos)
            break;
        start = end + 1;
    }
    return out;
}

static bool runOpAuxEnhancementFilters(
    const std::string& op, const std::map<std::string, std::string>& params,
    const hv::Image& image, OpOutput& out)
{
    if (op != "highpass_image" && op != "deviation_image" &&
        op != "entropy_image" && op != "lut_trans")
        return false;
    const int width = parseInt(params, "width", 9);
    const int height = parseInt(params, "height", 9);
    hv::Image result;
    if (op == "highpass_image")
        result = hv::highpassImage(image, width, height);
    else if (op == "deviation_image")
        result = hv::deviationImage(image, width, height);
    else if (op == "entropy_image")
        result = hv::entropyImage(image, width, height);
    else
        result = hv::lutTrans(image, lutFromSpec(parseString(params, "lut", "identity")));
    out.images.push_back(result.plane0().clone());
    out.imageNames.push_back(op);
    out.text = imageStatsText(out.images.back(), "out");
    return true;
}

std::vector<double> parseDoubleCsvLocal(const std::string& s)
{
    std::vector<double> out;
    size_t start = 0;
    while (start <= s.size())
    {
        const size_t end = s.find(',', start);
        std::string item = s.substr(
            start, end == std::string::npos ? std::string::npos : end - start);
        size_t a = 0, b = item.size();
        while (a < b && std::isspace((unsigned char)item[a]))
            ++a;
        while (b > a && std::isspace((unsigned char)item[b - 1]))
            --b;
        if (b > a)
            out.push_back(std::stod(item.substr(a, b - a)));
        if (end == std::string::npos)
            break;
        start = end + 1;
    }
    return out;
}

static bool runOpAuxGrayvalAccess(
    const std::string& op, const std::map<std::string, std::string>& params,
    const hv::Image& image, const std::vector<hv::XldCont>& contours,
    OpOutput& out)
{
    if (op != "get_grayval_interpolated" && op != "get_grayval_contour_xld")
        return false;
    const std::string interpolation =
        parseString(params, "interpolation", "bilinear");
    std::vector<double> vals;
    if (op == "get_grayval_interpolated")
    {
        const std::vector<double> rows =
            parseDoubleCsvLocal(parseString(params, "rows", "0"));
        const std::vector<double> cols =
            parseDoubleCsvLocal(parseString(params, "columns", "0"));
        vals = hv::grayvalInterpolatedList(image, rows, cols, interpolation);
    }
    else
        vals = hv::grayvalContourXld(image, contours, interpolation);
    std::ostringstream os;
    os << "n = " << vals.size() << "\n";
    os << "grayval = [" << formatDoubleList(vals) << "]\n";
    out.text = os.str();
    return true;
}

static bool runOpAuxVarThreshold(
    const std::string& op, const std::map<std::string, std::string>& params,
    const hv::Image& image, OpOutput& out)
{
    if (op != "var_threshold")
        return false;
    out.regions = {hv::varThreshold(
        image, parseInt(params, "mask_width", 15),
        parseInt(params, "mask_height", 15),
        parseDouble(params, "std_dev_scale", 0.2),
        parseDouble(params, "abs_threshold", 2.0),
        parseString(params, "light_dark", "dark"))};
    out.text = regionStatsText(out.regions, image);
    return true;
}

static bool runOpAuxSegmentation(
    const std::string& op, const hv::Image& image, OpOutput& out,
    const std::map<std::string, std::string>& params)
{
    if (op == "local_threshold")
        out.regions = {hv::localThreshold(
            image, parseString(params, "method", "adapted_std_deviation"),
            parseString(params, "light_dark", "dark"),
            parseInt(params, "mask_size", 15),
            parseDouble(params, "scale", 0.2),
            parseDouble(params, "range", 128.0))};
    else if (op == "dual_threshold")
        out.regions = hv::dualThreshold(
            image, parseInt(params, "min_size", 20),
            parseDouble(params, "min_gray", 5.0),
            parseDouble(params, "threshold", 2.0));
    else if (op == "check_difference")
    {
        const std::string secondPath =
            parseString(params, "second_file", "");
        hv::Image pattern = image;
        if (!secondPath.empty())
        {
            cv::Mat m;
            std::string err;
            if (!vision::loadGray(secondPath, m, err))
                throw std::runtime_error("second_file: " + err);
            pattern = hv::Image::fromMat(m);
        }
        out.regions = {hv::checkDifference(
            image, pattern, parseString(params, "mode", "diff_outside"),
            parseInt(params, "diff_lower_bound", -5),
            parseInt(params, "diff_upper_bound", 5),
            parseInt(params, "gray_offset", 0),
            parseInt(params, "add_row", 0),
            parseInt(params, "add_col", 0))};
    }
    else if (op == "local_max")
        out.regions = {hv::localMaxRegion(image)};
    else if (op == "local_min")
        out.regions = {hv::localMinRegion(image)};
    else if (op == "zero_crossing")
        out.regions = {hv::zeroCrossingRegion(image)};
    else if (op == "plateaus")
        out.regions = hv::plateausRegions(image);
    else if (op == "plateaus_center")
        out.regions = hv::plateausCenterRegions(image);
    else if (op == "lowlands")
        out.regions = hv::lowlandsRegions(image);
    else if (op == "lowlands_center")
        out.regions = hv::lowlandsCenterRegions(image);
    else
        return false;
    out.text = regionStatsText(out.regions, image);
    return true;
}

static bool runOpAuxRegionMisc(
    const std::string& op, const std::map<std::string, std::string>& params,
    const std::vector<hv::Region>& regions, const hv::Image& image,
    OpOutput& out)
{
    if (op != "get_region_index" && op != "select_region_point" &&
        op != "runlength_distribution" && op != "runlength_features" &&
        op != "diameter_region" && op != "mirror_region" &&
        op != "move_region" && op != "transpose_region" &&
        op != "zoom_region" && op != "remove_noise_region" &&
        op != "test_region_point" && op != "eliminate_runs" &&
        op != "affine_trans_region" && op != "test_equal_region" &&
        op != "test_subset_region" && op != "hamming_distance" &&
        op != "hamming_distance_norm" && op != "gen_region_hline" &&
        op != "find_neighbors" && op != "spatial_relation" &&
        op != "select_region_spatial" && op != "gen_circle_sector")
        return false;
    std::ostringstream os;
    if (op == "gen_circle_sector")
    {
        out.regions.push_back(hv::genCircleSector(
            parseDouble(params, "row", 100), parseDouble(params, "col", 100),
            parseDouble(params, "radius", 50),
            parseDouble(params, "start_angle", 0),
            parseDouble(params, "end_angle", 6.283185307179586),
            image.width(), image.height()));
        out.text = regionStatsText(out.regions, image);
    }
    else if (op == "select_region_spatial")
    {
        const std::vector<std::pair<int, int>> pairs =
            hv::selectRegionSpatial(
                {}, regions, parseString(params, "direction", "left"));
        os << "pair_count = " << pairs.size() << "\n";
        for (const auto& pr : pairs)
            os << "(" << pr.first << ", " << pr.second << ")\n";
        out.text = os.str();
    }
    else if (op == "spatial_relation")
    {
        const int percent = parseInt(params, "percent", 50);
        const std::vector<hv::SpatialRelationEntry> entries =
            hv::spatialRelation({}, regions, percent);
        os << "pair_count = " << entries.size() << "\n";
        for (const hv::SpatialRelationEntry& e : entries)
            os << "(" << e.index1 << ", " << e.index2 << ") rel1='"
               << e.relation1 << "' rel2='" << e.relation2 << "'\n";
        out.text = os.str();
    }
    else if (op == "find_neighbors")
    {
        const int maxDist = parseInt(params, "max_distance", 1);
        const std::vector<std::pair<int, int>> pairs =
            hv::findNeighbors({}, regions, maxDist);
        os << "pair_count = " << pairs.size() << "\n";
        for (const auto& pr : pairs)
            os << "(" << pr.first << ", " << pr.second << ")\n";
        out.text = os.str();
    }
    else if (op == "gen_region_hline")
    {
        const std::vector<double> ori = parseCsvDoubles(
            parseString(params, "orientation", "0"), "orientation");
        const std::vector<double> dist = parseCsvDoubles(
            parseString(params, "distance", "200"), "distance");
        if (ori.size() != dist.size())
            throw std::invalid_argument(
                "gen_region_hline: Orientation/Distance length mismatch");
        out.regions.reserve(ori.size());
        for (size_t i = 0; i < ori.size(); ++i)
            out.regions.push_back(hv::genRegionHline(
                ori[i], dist[i], image.width(), image.height()));
        os << regionStatsText(out.regions, image)
           << "line_count = " << out.regions.size() << "\n";
    }
    else if (op == "hamming_distance" || op == "hamming_distance_norm")
    {
        const hv::Region second =
            regionFileOrFullFromParams(params, "second_file", image);
        hv::HammingDistanceResult r;
        if (regions.size() == 1)
        {
            if (op == "hamming_distance")
                r = hv::hammingDistance(regions[0], second);
            else
                r = hv::hammingDistanceNorm(
                    regions[0], second, parseString(params, "norm", "center"));
        }
        os << "distance = " << r.distance << "\n"
           << "similarity = " << fmt(r.similarity) << "\n";
    }
    else if (op == "test_equal_region" || op == "test_subset_region")
    {
        const hv::Region second =
            regionFileOrFullFromParams(params, "second_file", image);
        bool result = false;
        if (regions.size() == 1)
        {
            if (op == "test_equal_region")
                result = hv::testEqualRegion(regions[0], second);
            else
                result = hv::testSubsetRegion(regions[0], second);
        }
        os << (op == "test_equal_region" ? "is_equal = " : "is_subset = ")
           << (result ? 1 : 0) << "\n";
    }
    else if (op == "eliminate_runs")
    {
        out.regions = hv::eliminateRuns(
            regions, parseInt(params, "elim_shorter", 3),
            parseInt(params, "elim_longer", 1000));
        os << regionStatsText(out.regions, image);
    }
    else if (op == "affine_trans_region")
    {
        const std::vector<double> m = parseCsvDoubles(
            parseString(params, "matrix", "1,0,0,0,1,0"), "matrix");
        out.regions = hv::affineTransRegions(
            regions, m, parseString(params, "interpolate",
                                    "nearest_neighbor"));
        os << regionStatsText(out.regions, image);
    }
    else if (op == "zoom_region")
    {
        out.regions = hv::zoomRegions(
            regions, parseDouble(params, "scale_width", 2.0),
            parseDouble(params, "scale_height", 2.0));
        os << regionStatsText(out.regions, image);
    }
    else if (op == "remove_noise_region")
    {
        out.regions = hv::removeNoiseRegions(
            regions, parseString(params, "type", "n_4"));
        os << regionStatsText(out.regions, image);
    }
    else if (op == "test_region_point")
    {
        const std::vector<double> rows = parseCsvDoubles(
            parseString(params, "row", "100"), "row");
        const std::vector<double> cols = parseCsvDoubles(
            parseString(params, "column", "100"), "column");
        const bool inside = hv::testRegionPoint(regions, rows, cols);
        os << "is_inside = " << (inside ? 1 : 0) << "\n";
    }
    else if (op == "mirror_region")
    {
        out.regions = hv::mirrorRegions(
            regions, parseString(params, "mode", "row"),
            parseInt(params, "width_height", 512));
        os << regionStatsText(out.regions, image);
    }
    else if (op == "move_region")
    {
        out.regions = hv::moveRegions(
            regions, parseInt(params, "row", 30),
            parseInt(params, "column", 30), image.width(), image.height());
        os << regionStatsText(out.regions, image);
    }
    else if (op == "transpose_region")
    {
        out.regions = hv::transposeRegions(
            regions, parseInt(params, "row", 0),
            parseInt(params, "column", 0));
        os << regionStatsText(out.regions, image);
    }
    else if (op == "get_region_index")
    {
        const std::vector<int> idx = hv::getRegionIndex(
            regions, parseInt(params, "row", 100),
            parseInt(params, "column", 100));
        os << "index = [" << formatIntList(idx, idx.size()) << "]\n";
    }
    else if (op == "select_region_point")
    {
        out.regions = hv::selectRegionPoint(
            regions, parseInt(params, "row", 100),
            parseInt(params, "column", 100));
        os << "selected = " << out.regions.size() << "\n";
        os << regionStatsText(out.regions, image);
    }
    else if (op == "runlength_distribution")
    {
        for (size_t i = 0; i < regions.size(); ++i)
        {
            const hv::RunlengthDistributionResult r =
                hv::runlengthDistribution(regions[i]);
            os << "region[" << i << "] foreground = ["
               << formatIntList(r.foreground, r.foreground.size()) << "]\n";
            os << "region[" << i << "] background = ["
               << formatIntList(r.background, r.background.size()) << "]\n";
        }
    }
    else if (op == "runlength_features")
    {
        for (size_t i = 0; i < regions.size(); ++i)
        {
            const hv::RunlengthFeaturesResult r =
                hv::runlengthFeatures(regions[i]);
            os << "region[" << i << "] num_runs = " << r.numRuns << "\n";
            os << "region[" << i << "] k_factor = " << fmt(r.kFactor, 12)
               << "\n";
            os << "region[" << i << "] l_factor = " << fmt(r.lFactor, 12)
               << "\n";
            os << "region[" << i << "] mean_length = "
               << fmt(r.meanLength, 12) << "\n";
            os << "region[" << i << "] bytes = " << r.bytes << "\n";
        }
    }
    else
    {
        for (size_t i = 0; i < regions.size(); ++i)
        {
            const hv::DiameterRegionResult r = hv::diameterRegion(regions[i]);
            os << "region[" << i << "] row1 = " << r.row1 << "\n";
            os << "region[" << i << "] column1 = " << r.column1 << "\n";
            os << "region[" << i << "] row2 = " << r.row2 << "\n";
            os << "region[" << i << "] column2 = " << r.column2 << "\n";
            os << "region[" << i << "] diameter = " << fmt(r.diameter, 12)
               << "\n";
        }
    }
    out.text = os.str();
    return true;
}

static bool runOpAuxXldPointMoments(
    const std::string& op, const std::map<std::string, std::string>& params,
    const std::vector<hv::XldCont>& contours, OpOutput& out)
{
    if (op != "moments_xld" && op != "moments_points_xld" &&
        op != "test_xld_point" && op != "select_xld_point")
        return false;
    std::ostringstream os;
    if (op == "moments_xld" || op == "moments_points_xld")
    {
        const std::vector<hv::MomentsXldResult> r =
            op == "moments_xld" ? hv::momentsXld(contours)
                                : hv::momentsPointsXld(contours);
        os << "contour count = " << r.size() << "\n";
        for (size_t i = 0; i < r.size(); ++i)
        {
            os << "contour[" << i << "] m11 = " << fmt(r[i].m11, 12) << "\n";
            os << "contour[" << i << "] m20 = " << fmt(r[i].m20, 12) << "\n";
            os << "contour[" << i << "] m02 = " << fmt(r[i].m02, 12) << "\n";
        }
    }
    else if (op == "test_xld_point")
    {
        const std::vector<double> rows =
            parseCsvDoubles(parseString(params, "row", "0"), "row");
        const std::vector<double> cols =
            parseCsvDoubles(parseString(params, "column", "0"), "column");
        const std::vector<int> flags = hv::testXldPoint(contours, rows, cols);
        os << "contours = " << contours.size() << " points = " << rows.size()
           << "\n";
        os << "is_inside = [";
        for (size_t i = 0; i < flags.size(); ++i)
        {
            if (i)
                os << ", ";
            os << flags[i];
        }
        os << "]\n";
    }
    else
    {
        out.contours = hv::selectXldPoint(
            contours, parseDouble(params, "row", 0.0),
            parseDouble(params, "column", 0.0));
        os << "selected = " << out.contours.size() << "\n";
        os << contourStatsText(out.contours, true);
    }
    out.text = os.str();
    return true;
}

static bool runOpAuxRegionContourDistance(
    const std::string& op, const std::map<std::string, std::string>& params,
    const hv::Region& region, const std::vector<hv::XldCont>& contours,
    OpOutput& out)
{
    std::ostringstream os;
    auto rangeText = [&](const char* prefix, const hv::DistanceRange& r) {
        os << prefix << ".min = " << fmt(r.min, 12) << "\n";
        os << prefix << ".max = " << fmt(r.max, 12) << "\n";
    };
    if (op == "distance_pr" || op == "distance_lr" || op == "distance_sr")
    {
        hv::DistanceRange r;
        if (op == "distance_pr")
            r = hv::regionDistancePoint(region,
                                        parseDouble(params, "row", 0.0),
                                        parseDouble(params, "column", 0.0));
        else if (op == "distance_lr")
            r = hv::regionDistanceLine(
                region, parseDouble(params, "row1", 0.0),
                parseDouble(params, "column1", 0.0),
                parseDouble(params, "row2", 10.0),
                parseDouble(params, "column2", 0.0));
        else
            r = hv::regionDistanceSegment(
                region, parseDouble(params, "row1", 0.0),
                parseDouble(params, "column1", 0.0),
                parseDouble(params, "row2", 10.0),
                parseDouble(params, "column2", 0.0));
        rangeText("distance", r);
    }
    else if (op == "distance_pc" || op == "distance_lc" ||
             op == "distance_sc")
    {
        if (contours.empty())
            throw std::invalid_argument(std::string(op) +
                                        ": contour input required");
        const std::vector<double> rows =
            op == "distance_pc"
                ? parseCsvDoubles(parseString(params, "row", "0"), "row")
                : std::vector<double>();
        const std::vector<double> cols =
            op == "distance_pc"
                ? parseCsvDoubles(parseString(params, "column", "0"), "column")
                : std::vector<double>();
        for (size_t i = 0; i < contours.size(); ++i)
        {
            const std::string pre = "contour[" + std::to_string(i) + "] ";
            if (op == "distance_pc")
            {
                const std::vector<hv::DistanceRange> r =
                    hv::contourDistancePoints(contours[i], rows, cols);
                os << pre << "distance_min = [";
                for (size_t k = 0; k < r.size(); ++k)
                {
                    if (k)
                        os << ", ";
                    os << fmt(r[k].min, 12);
                }
                os << "]\n";
                os << pre << "distance_max = [";
                for (size_t k = 0; k < r.size(); ++k)
                {
                    if (k)
                        os << ", ";
                    os << fmt(r[k].max, 12);
                }
                os << "]\n";
            }
            else if (op == "distance_lc")
            {
                const hv::DistanceRange r = hv::contourDistanceLine(
                    contours[i], parseDouble(params, "row1", 0.0),
                    parseDouble(params, "column1", 0.0),
                    parseDouble(params, "row2", 10.0),
                    parseDouble(params, "column2", 0.0));
                os << pre << "distance_min = " << fmt(r.min, 12) << "\n";
                os << pre << "distance_max = " << fmt(r.max, 12) << "\n";
            }
            else
            {
                const hv::DistanceRange r = hv::contourDistanceSegment(
                    contours[i], parseDouble(params, "row1", 0.0),
                    parseDouble(params, "column1", 0.0),
                    parseDouble(params, "row2", 10.0),
                    parseDouble(params, "column2", 0.0));
                os << pre << "distance_min = " << fmt(r.min, 12) << "\n";
                os << pre << "distance_max = " << fmt(r.max, 12) << "\n";
            }
        }
    }
    else
        return false;
    out.text = os.str();
    return true;
}

static bool runOpAuxSmoothing(
    const std::string& op, const hv::Image& image,
    const std::map<std::string, std::string>& params, OpOutput& out)
{
    if (op != "median_rect" && op != "rank_rect" && op != "sigma_image" &&
        op != "mean_sp" && op != "eliminate_sp")
        return false;
    hv::Image res;
    if (op == "median_rect")
        res = hv::medianRect(image, parseInt(params, "mask_width", 15),
                             parseInt(params, "mask_height", 15));
    else if (op == "rank_rect")
        res = hv::rankRect(image, parseInt(params, "mask_width", 15),
                           parseInt(params, "mask_height", 15),
                           parseInt(params, "rank", 5));
    else if (op == "sigma_image")
        res = hv::sigmaImage(image, parseInt(params, "mask_height", 5),
                             parseInt(params, "mask_width", 5),
                             parseDouble(params, "sigma", 3.0));
    else if (op == "mean_sp")
        res = hv::meanSp(image, parseInt(params, "mask_width", 3),
                         parseInt(params, "mask_height", 3),
                         parseDouble(params, "min_thresh", 1.0),
                         parseDouble(params, "max_thresh", 255.0));
    else
        res = hv::eliminateSp(image, parseInt(params, "mask_width", 3),
                              parseInt(params, "mask_height", 3),
                              parseDouble(params, "min_thresh", 1.0),
                              parseDouble(params, "max_thresh", 255.0));
    out.images.push_back(res.plane0().clone());
    out.imageNames.push_back(op);
    out.text = imageStatsText(out.images.back(), op.c_str());
    return true;
}

static bool runOpAuxImageFeatures(
    const std::string& op, const hv::Image& image,
    const std::map<std::string, std::string>& params, const hv::Region& region,
    const std::vector<hv::Region>& regions, OpOutput& out)
{
    std::vector<hv::Region> regs = regions;
    if (regs.empty() && !region.empty())
        regs.push_back(region);
    std::ostringstream os;
    auto regionLabel = [](size_t i) {
        return "region[" + std::to_string(i) + "]";
    };
    if (op == "gray_histo_abs")
    {
        const double q = parseDouble(params, "quantization", 1.0);
        for (size_t i = 0; i < regs.size(); ++i)
        {
            const std::vector<double> hq =
                hv::grayHistoAbs(image, regs[i], q);
            os << regionLabel(i) << " bins = " << hq.size() << "\n";
            os << regionLabel(i) << " absolute = [";
            for (size_t k = 0; k < hq.size(); ++k)
            {
                if (k)
                    os << ", ";
                os << (long long)hq[k];
            }
            os << "]\n";
        }
    }
    else if (op == "gray_histo_range")
    {
        const double lo = parseDouble(params, "min", 0.0);
        const double hi = parseDouble(params, "max", 255.0);
        const int nb = parseInt(params, "num_bins", 256);
        for (size_t i = 0; i < regs.size(); ++i)
        {
            const hv::GrayHistoRangeResult r =
                hv::grayHistoRange(image, regs[i], lo, hi, nb);
            os << regionLabel(i) << " bins = " << r.histo.size()
               << " bin_size = " << fmt(r.binSize, 12) << "\n";
            os << regionLabel(i) << " histo = [";
            for (size_t k = 0; k < r.histo.size(); ++k)
            {
                if (k)
                    os << ", ";
                os << (long long)r.histo[k];
            }
            os << "]\n";
        }
    }
    else if (op == "gray_projections")
    {
        const std::string mode = lower(parseString(params, "mode", "simple"));
        for (size_t i = 0; i < regs.size(); ++i)
        {
            const hv::GrayProjectionsResult r =
                hv::grayProjections(image, regs[i], mode);
            os << regionLabel(i) << " horizontal = ["
               << formatDoubleList(r.horizontal, r.horizontal.size()) << "]\n";
            os << regionLabel(i) << " vertical = ["
               << formatDoubleList(r.vertical, r.vertical.size()) << "]\n";
        }
    }
    else if (op == "area_center_gray" || op == "elliptic_axis_gray" ||
             op == "entropy_gray" || op == "moments_gray_plane" ||
             op == "plane_deviation")
    {
        for (size_t i = 0; i < regs.size(); ++i)
        {
            if (op == "area_center_gray")
            {
                const hv::AreaCenterGrayResult r =
                    hv::areaCenterGray(image, regs[i]);
                os << regionLabel(i) << " area = " << fmt(r.area, 12)
                   << "\n";
                os << regionLabel(i) << " row = " << fmt(r.row, 12) << "\n";
                os << regionLabel(i) << " column = " << fmt(r.column, 12)
                   << "\n";
            }
            else if (op == "elliptic_axis_gray")
            {
                const hv::EllipticAxisGrayResult r =
                    hv::ellipticAxisGray(image, regs[i]);
                os << regionLabel(i) << " ra = " << fmt(r.ra, 12) << "\n";
                os << regionLabel(i) << " rb = " << fmt(r.rb, 12) << "\n";
                os << regionLabel(i) << " phi = " << fmt(r.phi, 12) << "\n";
            }
            else if (op == "entropy_gray")
            {
                const hv::EntropyGrayResult r =
                    hv::entropyGray(image, regs[i]);
                os << regionLabel(i) << " entropy = "
                   << fmt(r.entropy, 12) << "\n";
                os << regionLabel(i) << " anisotropy = "
                   << fmt(r.anisotropy, 12) << "\n";
            }
            else if (op == "moments_gray_plane")
            {
                const hv::MomentsGrayPlaneResult r =
                    hv::momentsGrayPlane(image, regs[i]);
                os << regionLabel(i) << " m_row = " << fmt(r.mRow, 12)
                   << "\n";
                os << regionLabel(i) << " m_col = " << fmt(r.mCol, 12)
                   << "\n";
                os << regionLabel(i) << " alpha = " << fmt(r.alpha, 12)
                   << "\n";
                os << regionLabel(i) << " beta = " << fmt(r.beta, 12)
                   << "\n";
                os << regionLabel(i) << " mean = " << fmt(r.mean, 12)
                   << "\n";
            }
            else
            {
                os << regionLabel(i) << " deviation = "
                   << fmt(hv::planeDeviation(image, regs[i]), 12) << "\n";
            }
        }
    }
    else if (op == "gen_image_surface_first_order")
    {
        const hv::PixelType type =
            parsePixelType(parseString(params, "type", "byte"));
        hv::Image res = hv::genImageSurfaceFirstOrder(
            type, parseDouble(params, "alpha", 1.0),
            parseDouble(params, "beta", 1.0),
            parseDouble(params, "gamma", 0.0),
            parseDouble(params, "row", 0.0),
            parseDouble(params, "column", 0.0),
            parseInt(params, "width", 64), parseInt(params, "height", 64));
        out.images.push_back(res.plane0().clone());
        out.imageNames.push_back(op);
        os << imageStatsText(out.images.back(), op.c_str());
    }
    else if (op == "gen_image_surface_second_order")
    {
        const hv::PixelType type =
            parsePixelType(parseString(params, "type", "byte"));
        hv::Image res = hv::genImageSurfaceSecondOrder(
            type, parseDouble(params, "alpha", 1.0),
            parseDouble(params, "beta", 1.0),
            parseDouble(params, "gamma", 1.0),
            parseDouble(params, "delta", 0.0),
            parseDouble(params, "epsilon", 0.0),
            parseDouble(params, "zeta", 0.0),
            parseDouble(params, "row", 0.0),
            parseDouble(params, "column", 0.0),
            parseInt(params, "width", 64), parseInt(params, "height", 64));
        out.images.push_back(res.plane0().clone());
        out.imageNames.push_back(op);
        os << imageStatsText(out.images.back(), op.c_str());
    }
    else if (op == "region_to_mean")
    {
        hv::Image res = hv::regionToMean(regs, image);
        out.images.push_back(res.plane0().clone());
        out.imageNames.push_back(op);
        os << "region count = " << regs.size() << "\n";
        os << imageStatsText(out.images.back(), op.c_str());
    }
    else
        return false;
    out.text = os.str();
    return true;
}

static bool runOpAuxGeometry(
    const std::string& op, const std::map<std::string, std::string>& p,
    OpOutput& out)
{
    std::ostringstream os;
    if (op == "angle_lx" || op == "angle_ll" || op == "line_orientation")
    {
        double angle = 0.0;
        if (op == "angle_lx")
            angle = hv::angleLx(parseDouble(p, "row1", 0),
                                parseDouble(p, "col1", 0),
                                parseDouble(p, "row2", 10),
                                parseDouble(p, "col2", 0));
        else if (op == "line_orientation")
            angle = hv::lineOrientation(parseDouble(p, "row1", 0),
                                        parseDouble(p, "col1", 0),
                                        parseDouble(p, "row2", 10),
                                        parseDouble(p, "col2", 0));
        else
            angle = hv::angleLl(
                parseDouble(p, "a1r", 0), parseDouble(p, "a1c", 0),
                parseDouble(p, "a2r", 10), parseDouble(p, "a2c", 0),
                parseDouble(p, "b1r", 0), parseDouble(p, "b1c", 0),
                parseDouble(p, "b2r", 0), parseDouble(p, "b2c", 10));
        os << (op == "line_orientation" ? "phi" : "angle") << " = "
           << fmt(angle, 12) << "\n";
    }
    else if (op == "line_position")
    {
        const hv::LinePositionResult r = hv::linePosition(
            parseDouble(p, "row1", 0), parseDouble(p, "col1", 0),
            parseDouble(p, "row2", 10), parseDouble(p, "col2", 0));
        os << "row_center = " << fmt(r.rowCenter, 12) << "\n";
        os << "col_center = " << fmt(r.colCenter, 12) << "\n";
        os << "length = " << fmt(r.length, 12) << "\n";
        os << "phi = " << fmt(r.phi, 12) << "\n";
    }
    else if (op == "distance_pp" || op == "distance_pl")
    {
        const double d =
            op == "distance_pp"
                ? hv::distancePp(parseDouble(p, "row1", 0),
                                 parseDouble(p, "col1", 0),
                                 parseDouble(p, "row2", 10),
                                 parseDouble(p, "col2", 0))
                : hv::distancePl(parseDouble(p, "row", 0),
                                 parseDouble(p, "col", 0),
                                 parseDouble(p, "row1", 0),
                                 parseDouble(p, "col1", 0),
                                 parseDouble(p, "row2", 10),
                                 parseDouble(p, "col2", 0));
        os << "distance = " << fmt(d, 12) << "\n";
    }
    else if (op == "distance_ps")
    {
        const std::vector<double> d = hv::distancePs(
            parseDouble(p, "row", 0), parseDouble(p, "col", 0),
            parseDouble(p, "row1", 0), parseDouble(p, "col1", 0),
            parseDouble(p, "row2", 10), parseDouble(p, "col2", 0));
        os << "distance_min = " << fmt(d[0], 12) << "\n";
        os << "distance_max = " << fmt(d[1], 12) << "\n";
    }
    else if (op == "distance_ss" || op == "distance_sl")
    {
        std::vector<double> d;
        if (op == "distance_ss")
            d = hv::distanceSs(
                parseDouble(p, "a1r", 0), parseDouble(p, "a1c", 0),
                parseDouble(p, "a2r", 10), parseDouble(p, "a2c", 0),
                parseDouble(p, "b1r", 0), parseDouble(p, "b1c", 5),
                parseDouble(p, "b2r", 10), parseDouble(p, "b2c", 5));
        else
            d = hv::distanceSl(
                parseDouble(p, "a1r", 0), parseDouble(p, "a1c", 0),
                parseDouble(p, "a2r", 10), parseDouble(p, "a2c", 0),
                parseDouble(p, "b1r", 0), parseDouble(p, "b1c", 5),
                parseDouble(p, "b2r", 10), parseDouble(p, "b2c", 5));
        os << "distance_min = " << fmt(d[0], 12) << "\n";
        os << "distance_max = " << fmt(d[1], 12) << "\n";
    }
    else if (op == "projection_pl")
    {
        const std::vector<double> q = hv::projectionPl(
            parseDouble(p, "row", 0), parseDouble(p, "col", 0),
            parseDouble(p, "row1", 0), parseDouble(p, "col1", 0),
            parseDouble(p, "row2", 10), parseDouble(p, "col2", 0));
        os << "row_proj = " << fmt(q[0], 12) << "\n";
        os << "col_proj = " << fmt(q[1], 12) << "\n";
    }
    else if (op == "intersection_lines" || op == "intersection_segments" ||
             op == "intersection_segment_line")
    {
        hv::GeometryIntersectionResult r;
        if (op == "intersection_lines")
            r = hv::intersectionLines(
                parseDouble(p, "a1r", 0), parseDouble(p, "a1c", 0),
                parseDouble(p, "a2r", 10), parseDouble(p, "a2c", 10),
                parseDouble(p, "b1r", 0), parseDouble(p, "b1c", 10),
                parseDouble(p, "b2r", 10), parseDouble(p, "b2c", 0));
        else if (op == "intersection_segments")
            r = hv::intersectionSegments(
                parseDouble(p, "a1r", 0), parseDouble(p, "a1c", 0),
                parseDouble(p, "a2r", 10), parseDouble(p, "a2c", 10),
                parseDouble(p, "b1r", 0), parseDouble(p, "b1c", 10),
                parseDouble(p, "b2r", 10), parseDouble(p, "b2c", 0));
        else
            r = hv::intersectionSegmentLine(
                parseDouble(p, "a1r", 0), parseDouble(p, "a1c", 0),
                parseDouble(p, "a2r", 10), parseDouble(p, "a2c", 0),
                parseDouble(p, "b1r", 5), parseDouble(p, "b1c", -5),
                parseDouble(p, "b2r", 5), parseDouble(p, "b2c", 5));
        os << "row = [" << formatDoubleList(r.rows) << "]\n";
        os << "column = [" << formatDoubleList(r.columns) << "]\n";
        os << "is_overlapping = " << (r.isOverlapping ? 1 : 0) << "\n";
    }
    else if (op == "intersection_line_circle" ||
             op == "intersection_segment_circle" ||
             op == "intersection_circles")
    {
        hv::GeometryIntersectionResult r;
        if (op == "intersection_circles")
            r = hv::intersectionCircles(
                parseDouble(p, "circle1_row", 0),
                parseDouble(p, "circle1_col", 0),
                parseDouble(p, "circle1_radius", 10),
                parseDouble(p, "circle1_start_phi", 0),
                parseDouble(p, "circle1_end_phi", 6.283185307179586),
                parseString(p, "circle1_point_order", "positive"),
                parseDouble(p, "circle2_row", 0),
                parseDouble(p, "circle2_col", 12),
                parseDouble(p, "circle2_radius", 10),
                parseDouble(p, "circle2_start_phi", 0),
                parseDouble(p, "circle2_end_phi", 6.283185307179586),
                parseString(p, "circle2_point_order", "positive"));
        else if (op == "intersection_segment_circle")
            r = hv::intersectionSegmentCircle(
                parseDouble(p, "segment_row1", 0),
                parseDouble(p, "segment_col1", -20),
                parseDouble(p, "segment_row2", 0),
                parseDouble(p, "segment_col2", 20),
                parseDouble(p, "circle_row", 0),
                parseDouble(p, "circle_col", 0),
                parseDouble(p, "circle_radius", 10),
                parseDouble(p, "circle_start_phi", 0),
                parseDouble(p, "circle_end_phi", 6.283185307179586),
                parseString(p, "circle_point_order", "positive"));
        else
            r = hv::intersectionLineCircle(
                parseDouble(p, "line_row1", 0),
                parseDouble(p, "line_col1", -20),
                parseDouble(p, "line_row2", 0),
                parseDouble(p, "line_col2", 20),
                parseDouble(p, "circle_row", 0),
                parseDouble(p, "circle_col", 0),
                parseDouble(p, "circle_radius", 10),
                parseDouble(p, "circle_start_phi", 0),
                parseDouble(p, "circle_end_phi", 6.283185307179586),
                parseString(p, "circle_point_order", "positive"));
        os << "row = [" << formatDoubleList(r.rows) << "]\n";
        os << "column = [" << formatDoubleList(r.columns) << "]\n";
        if (op == "intersection_circles")
            os << "is_overlapping = " << (r.isOverlapping ? 1 : 0) << "\n";
    }
    else if (op == "area_intersection_rectangle2")
    {
        os << "area_intersection = "
           << fmt(hv::areaIntersectionRectangle2(
                      parseDouble(p, "rect1_row", 0),
                      parseDouble(p, "rect1_col", 0),
                      parseDouble(p, "rect1_phi", 0),
                      parseDouble(p, "rect1_length1", 10),
                      parseDouble(p, "rect1_length2", 5),
                      parseDouble(p, "rect2_row", 0),
                      parseDouble(p, "rect2_col", 0),
                      parseDouble(p, "rect2_phi", 0),
                      parseDouble(p, "rect2_length1", 10),
                      parseDouble(p, "rect2_length2", 5)),
                  12)
           << "\n";
    }
    else if (op == "get_points_ellipse")
    {
        const std::vector<double> angles = parseCsvDoubles(
            parseString(p, "angles", "0"), "angles");
        std::vector<double> rows, cols;
        for (double a : angles)
        {
            const std::vector<double> pt = hv::getPointsEllipse(
                a, parseDouble(p, "row", 0), parseDouble(p, "col", 0),
                parseDouble(p, "phi", 0), parseDouble(p, "radius1", 5),
                parseDouble(p, "radius2", 3));
            rows.push_back(pt[0]);
            cols.push_back(pt[1]);
        }
        os << "row = [" << formatDoubleList(rows) << "]\n";
        os << "column = [" << formatDoubleList(cols) << "]\n";
    }
    else
        return false;
    out.text = os.str();
    return true;
}

static std::vector<double> matrixParam(
    const std::map<std::string, std::string>& params, const std::string& name)
{
    return parseCsvDoubles(
        parseString(params, name, "1,0,0,0,1,0"), name.c_str());
}

static void appendMatrix(std::ostringstream& os, const std::vector<double>& m)
{
    os << "[";
    for (size_t i = 0; i < m.size(); ++i)
    {
        if (i)
            os << ", ";
        os << fmt(m[i], 12);
    }
    os << "]";
}

static std::vector<double> parseCsvDoubles(const std::string& s)
{
    std::vector<double> out;
    for (const std::string& t : splitCsvStrings(s))
        out.push_back(std::stod(t));
    return out;
}

static bool runOpAuxVectorTransforms(
    const std::string& op, const std::map<std::string, std::string>& params,
    OpOutput& out)
{
    if (op != "vector_angle_to_rigid" && op != "vector_to_rigid" &&
        op != "vector_to_similarity" && op != "vector_to_hom_mat2d")
        return false;
    std::vector<double> m;
    if (op == "vector_angle_to_rigid")
    {
        m = hv::vectorAngleToRigid(
            parseDouble(params, "row1", 0.0),
            parseDouble(params, "column1", 0.0),
            parseDouble(params, "angle1", 0.0),
            parseDouble(params, "row2", 0.0),
            parseDouble(params, "column2", 0.0),
            parseDouble(params, "angle2", 0.0));
    }
    else
    {
        const std::vector<double> px =
            parseCsvDoubles(parseString(params, "px", "0,1,0"));
        const std::vector<double> py =
            parseCsvDoubles(parseString(params, "py", "0,0,1"));
        const std::vector<double> qx =
            parseCsvDoubles(parseString(params, "qx", "0,1,0"));
        const std::vector<double> qy =
            parseCsvDoubles(parseString(params, "qy", "0,0,1"));
        if (op == "vector_to_rigid")
            m = hv::vectorToRigid(px, py, qx, qy);
        else if (op == "vector_to_similarity")
            m = hv::vectorToSimilarity(px, py, qx, qy);
        else
            m = hv::vectorToHomMat2d(px, py, qx, qy);
    }
    std::ostringstream os;
    os << "hom_mat2d = ";
    appendMatrix(os, m);
    os << "\n";
    out.text = os.str();
    return true;
}

static bool runOpAuxProjectiveTransforms(
    const std::string& op, const std::map<std::string, std::string>& params,
    OpOutput& out)
{
    if (op != "vector_to_proj_hom_mat2d" &&
        op != "projective_trans_point_2d" &&
        op != "projective_trans_pixel")
        return false;
    std::ostringstream os;
    if (op == "vector_to_proj_hom_mat2d")
    {
        const std::vector<double> px =
            parseCsvDoubles(parseString(params, "px", "0,0,10,10"));
        const std::vector<double> py =
            parseCsvDoubles(parseString(params, "py", "0,10,0,10"));
        const std::vector<double> qx =
            parseCsvDoubles(parseString(params, "qx", "0,0,10,10"));
        const std::vector<double> qy =
            parseCsvDoubles(parseString(params, "qy", "0,10,0,10"));
        const std::vector<double> m = hv::vectorToProjHomMat2d(
            px, py, qx, qy, parseString(params, "method", "normalized_dlt"));
        os << "hom_mat2d = ";
        appendMatrix(os, m);
        os << "\n";
    }
    else if (op == "projective_trans_point_2d")
    {
        const std::vector<double> m = parseCsvDoubles(
            parseString(params, "matrix", "1,0,0,0,1,0,0,0,1"));
        const std::vector<double> px =
            parseCsvDoubles(parseString(params, "px", "0"));
        const std::vector<double> py =
            parseCsvDoubles(parseString(params, "py", "0"));
        const std::vector<double> pw =
            parseCsvDoubles(parseString(params, "pw", "1"));
        const hv::ProjectiveTransPoint2dResult r =
            hv::projectiveTransPoint2d(m, px, py, pw);
        os << "qx = [" << formatDoubleList(r.qx) << "]\n";
        os << "qy = [" << formatDoubleList(r.qy) << "]\n";
        os << "qw = [" << formatDoubleList(r.qw) << "]\n";
    }
    else
    {
        const std::vector<double> m = parseCsvDoubles(
            parseString(params, "matrix", "1,0,0,0,1,0,0,0,1"));
        const std::vector<double> rows =
            parseCsvDoubles(parseString(params, "row", "0"));
        const std::vector<double> cols =
            parseCsvDoubles(parseString(params, "col", "0"));
        const hv::ProjectiveTransPixelResult r =
            hv::projectiveTransPixel(m, rows, cols);
        os << "row_trans = [" << formatDoubleList(r.rowTrans) << "]\n";
        os << "col_trans = [" << formatDoubleList(r.colTrans) << "]\n";
    }
    out.text = os.str();
    return true;
}

static bool runOpAuxHomMat2d(
    const std::string& op, const std::map<std::string, std::string>& params,
    OpOutput& out)
{
    std::ostringstream os;
    if (op == "hom_mat2d_identity")
    {
        os << "hom_mat2d = ";
        appendMatrix(os, hv::homMat2dIdentity());
    }
    else if (op == "hom_mat2d_translate" ||
             op == "hom_mat2d_translate_local")
    {
        os << "hom_mat2d = ";
        appendMatrix(os, hv::homMat2dTranslate(
                            matrixParam(params, "matrix"),
                            parseDouble(params, "tx", 0.0),
                            parseDouble(params, "ty", 0.0),
                            op == "hom_mat2d_translate_local"));
    }
    else if (op == "hom_mat2d_rotate" || op == "hom_mat2d_rotate_local")
    {
        const bool local = op == "hom_mat2d_rotate_local";
        os << "hom_mat2d = ";
        appendMatrix(os, hv::homMat2dRotate(
                            matrixParam(params, "matrix"),
                            parseDouble(params, "phi", 0.0),
                            parseDouble(params, "px", 0.0),
                            parseDouble(params, "py", 0.0), local));
    }
    else if (op == "hom_mat2d_scale" || op == "hom_mat2d_scale_local")
    {
        const bool local = op == "hom_mat2d_scale_local";
        os << "hom_mat2d = ";
        appendMatrix(os, hv::homMat2dScale(
                            matrixParam(params, "matrix"),
                            parseDouble(params, "sx", 1.0),
                            parseDouble(params, "sy", 1.0),
                            parseDouble(params, "px", 0.0),
                            parseDouble(params, "py", 0.0), local));
    }
    else if (op == "hom_mat2d_slant" || op == "hom_mat2d_slant_local")
    {
        const bool local = op == "hom_mat2d_slant_local";
        os << "hom_mat2d = ";
        appendMatrix(os, hv::homMat2dSlant(
                            matrixParam(params, "matrix"),
                            parseDouble(params, "theta", 0.0),
                            parseString(params, "axis", "x"),
                            parseDouble(params, "px", 0.0),
                            parseDouble(params, "py", 0.0), local));
    }
    else if (op == "hom_mat2d_reflect" ||
             op == "hom_mat2d_reflect_local")
    {
        const bool local = op == "hom_mat2d_reflect_local";
        os << "hom_mat2d = ";
        appendMatrix(os, hv::homMat2dReflect(
                            matrixParam(params, "matrix"),
                            parseDouble(params, "px", 0.0),
                            parseDouble(params, "py", local ? 1.0 : 0.0),
                            parseDouble(params, "qx", 0.0),
                            parseDouble(params, "qy", 1.0), local));
    }
    else if (op == "hom_mat2d_compose")
    {
        os << "hom_mat2d = ";
        appendMatrix(os, hv::homMat2dCompose(
                            matrixParam(params, "left"),
                            matrixParam(params, "right")));
    }
    else if (op == "hom_mat2d_invert")
    {
        os << "hom_mat2d = ";
        appendMatrix(os, hv::homMat2dInvert(matrixParam(params, "matrix")));
    }
    else if (op == "hom_mat2d_transpose")
    {
        os << "hom_mat2d = ";
        appendMatrix(os, hv::homMat2dTranspose(matrixParam(params, "matrix")));
    }
    else if (op == "hom_mat2d_determinant")
    {
        os << "determinant = "
           << fmt(hv::homMat2dDeterminant(matrixParam(params, "matrix")), 12)
           << "\n";
    }
    else if (op == "hom_mat2d_to_affine_par")
    {
        const std::vector<double> v =
            hv::homMat2dToAffinePar(matrixParam(params, "matrix"));
        os << "sx = " << fmt(v[0], 12) << "\nsy = " << fmt(v[1], 12)
           << "\nphi = " << fmt(v[2], 12) << "\ntheta = " << fmt(v[3], 12)
           << "\ntx = " << fmt(v[4], 12) << "\nty = " << fmt(v[5], 12)
           << "\n";
    }
    else if (op == "affine_trans_point_2d")
    {
        const std::vector<double> q = hv::affineTransPoint2d(
            matrixParam(params, "matrix"), parseDouble(params, "px", 0.0),
            parseDouble(params, "py", 0.0));
        os << "row = " << fmt(q[0], 12) << "\ncolumn = " << fmt(q[1], 12)
           << "\n";
    }
    else if (op == "affine_trans_pixel")
    {
        const std::vector<double> q = hv::affineTransPixel(
            matrixParam(params, "matrix"), parseDouble(params, "row", 0.0),
            parseDouble(params, "column", 0.0));
        os << "row_trans = " << fmt(q[0], 12) << "\ncolumn_trans = "
           << fmt(q[1], 12) << "\n";
    }
    else if (op == "hom_mat3d_project")
    {
        const std::vector<double> h = parseCsvDoubles(
            parseString(params, "hom_mat3d",
                        "1,0,0,0,0,1,0,0,0,0,1,0"),
            "hom_mat3d");
        const std::vector<double> p = hv::homMat3dProject(
            h, parseDouble(params, "principal_point_row", 0.0),
            parseDouble(params, "principal_point_col", 0.0),
            parseDouble(params, "focus", 1.0));
        os << "hom_mat2d = [";
        for (size_t i = 0; i < p.size(); ++i)
        {
            if (i)
                os << ", ";
            os << fmt(p[i], 12);
        }
        os << "]\n";
    }
    else
        return false;
    out.text = os.str();
    return true;
}

static bool runOpAuxRegionFeatureOps(
    const std::string& op, const std::vector<hv::Region>& regions,
    OpOutput& out)
{
    if (!hv::isRegionFeatureOperator(op))
        return false;
    std::ostringstream os;
    os << "region count = " << regions.size() << "\n";
    for (size_t i = 0; i < regions.size(); ++i)
    {
        const std::vector<double> v =
            hv::regionFeatureOperator(regions[i], op);
        os << "region[" << i << "] = [";
        for (size_t k = 0; k < v.size(); ++k)
        {
            if (k)
                os << ", ";
            os << fmt(v[k], 10);
        }
        os << "]\n";
    }
    out.text = os.str();
    return true;
}

static bool runOpAuxImagePaint(const std::string& op, const hv::Image& image,
                               const std::map<std::string, std::string>& params,
                               const hv::Region& region, OpOutput& out)
{
    if (op != "paint_region" && op != "overpaint_region")
        return false;
    if (region.empty())
        throw std::invalid_argument(op + ": 需要区域输入");
    const std::string type = lower(parseString(params, "type", "fill"));
    if (type != "fill" && type != "margin")
        throw std::invalid_argument(op + ": Type must be fill/margin");
    const double grayval = parseDouble(params, "grayval", 0.0);
    hv::Image painted = hv::paintRegion(image, region, grayval, type);
    out.images.push_back(painted.plane0().clone());
    out.imageNames.push_back(op);
    std::ostringstream os;
    os << "type = " << type << "\ngrayval = " << fmt(grayval, 10) << "\n";
    os << imageStatsText(out.images.back(), "out");
    out.text = os.str();
    return true;
}

static bool runOpAuxMatchManage(
    const std::string& op, const std::map<std::string, std::string>& params,
    OpOutput& out)
{
    std::ostringstream os;
    if (op == "clear_shape_model")
    {
        const int handle = shapeHandleFrom(params, 0);
        g_shapeModels.erase(handle);
        g_shapeDomains.erase(handle);
        if (g_shapeCurrent == handle)
            g_shapeCurrent = 0;
        if (g_shapeBaseCurrent == handle)
            g_shapeBaseCurrent = 0;
        if (g_shapeScaledCurrent == handle)
            g_shapeScaledCurrent = 0;
        if (g_shapeAnisoCurrent == handle)
            g_shapeAnisoCurrent = 0;
        os << "handle = " << handle << "\ncleared = 1\n";
    }
    else if (op == "clear_ncc_model")
    {
        const int handle = nccHandleFrom(params);
        g_nccModels.erase(handle);
        g_nccDomains.erase(handle);
        if (g_nccCurrent == handle)
            g_nccCurrent = 0;
        os << "handle = " << handle << "\ncleared = 1\n";
    }
    else if (op == "clear_deformable_model")
    {
        const int handle = planarAnyHandleFrom(params);
        g_planarModels.erase(handle);
        g_planarDomains.erase(handle);
        if (g_planarCurrent == handle)
            g_planarCurrent = 0;
        if (g_planarUncalibCurrent == handle)
            g_planarUncalibCurrent = 0;
        if (g_planarCalibCurrent == handle)
            g_planarCalibCurrent = 0;
        os << "handle = " << handle << "\ncleared = 1\n";
    }
    else if (op == "get_shape_model_origin" ||
             op == "set_shape_model_origin")
    {
        const int handle = shapeHandleFrom(params, 0);
        match::shapeMatch::ShapeModel& model = g_shapeModels.at(handle);
        const ModelDomainCenter center =
            g_shapeDomains.count(handle) ? g_shapeDomains.at(handle)
                                         : ModelDomainCenter{model.originRow,
                                                             model.originCol};
        if (op == "set_shape_model_origin")
        {
            const double row = parseDouble(params, "row", 0.0);
            const double column = parseDouble(params, "column", 0.0);
            model.originRow = center.row + row;
            model.originCol = center.col + column;
        }
        os << "handle = " << handle << "\n";
        os << "row = " << fmt(model.originRow - center.row, 10) << "\n";
        os << "column = " << fmt(model.originCol - center.col, 10) << "\n";
    }
    else if (op == "get_ncc_model_origin" || op == "set_ncc_model_origin")
    {
        const int handle = nccHandleFrom(params);
        match::nccMatch::NccModel& model = g_nccModels.at(handle);
        const ModelDomainCenter center =
            g_nccDomains.count(handle) ? g_nccDomains.at(handle)
                                       : ModelDomainCenter{model.originRow,
                                                           model.originCol};
        if (op == "set_ncc_model_origin")
        {
            const double row = parseDouble(params, "row", 0.0);
            const double column = parseDouble(params, "column", 0.0);
            model.originRow = center.row + row;
            model.originCol = center.col + column;
        }
        os << "handle = " << handle << "\n";
        os << "row = " << fmt(model.originRow - center.row, 10) << "\n";
        os << "column = " << fmt(model.originCol - center.col, 10) << "\n";
    }
    else if (op == "get_deformable_model_origin" ||
             op == "set_deformable_model_origin")
    {
        const int handle = planarAnyHandleFrom(params);
        match::planarDeform::Model& model = g_planarModels.at(handle);
        const ModelDomainCenter center =
            g_planarDomains.count(handle)
                ? g_planarDomains.at(handle)
                : ModelDomainCenter{model.originRow, model.originCol};
        if (op == "set_deformable_model_origin")
        {
            const double row = parseDouble(params, "row", 0.0);
            const double column = parseDouble(params, "column", 0.0);
            model.originRow = center.row + row;
            model.originCol = center.col + column;
        }
        os << "handle = " << handle << "\n";
        os << "row = " << fmt(model.originRow - center.row, 10) << "\n";
        os << "column = " << fmt(model.originCol - center.col, 10) << "\n";
    }
    else if (op == "get_shape_model_params")
    {
        const int handle = shapeHandleFrom(params, 0);
        const match::shapeMatch::ShapeModel& model = g_shapeModels.at(handle);
        os << "handle = " << handle << "\n";
        os << "num_levels = " << model.levels.size() << "\n";
        os << "angle_start = " << fmt(model.angleStart, 10) << "\n";
        os << "angle_extent = " << fmt(model.angleExtent, 10) << "\n";
        os << "angle_step = " << fmt(model.angleStep, 10) << "\n";
        os << "scale_min = " << fmt(model.scaleMin, 10) << "\n";
        os << "scale_max = " << fmt(model.scaleMax, 10) << "\n";
        os << "scale_step = " << fmt(model.scaleStep, 10) << "\n";
        if (model.anisoEnabled)
        {
            os << "aniso_scale_min = " << fmt(model.anisoMin, 10) << "\n";
            os << "aniso_scale_max = " << fmt(model.anisoMax, 10) << "\n";
            os << "aniso_scale_step = " << fmt(model.anisoStep, 10) << "\n";
        }
        os << "metric = " << model.metric << "\n";
        os << "min_contrast = " << fmt(model.minContrastUsed, 10) << "\n";
    }
    else if (op == "get_ncc_model_params")
    {
        const int handle = nccHandleFrom(params);
        const match::nccMatch::NccModel& model = g_nccModels.at(handle);
        os << "handle = " << handle << "\n";
        os << "num_levels = " << model.levels.size() << "\n";
        os << "angle_start = " << fmt(model.angleStart, 10) << "\n";
        os << "angle_extent = " << fmt(model.angleExtent, 10) << "\n";
        os << "angle_step = " << fmt(model.angleStep, 10) << "\n";
        os << "metric = " << model.metric << "\n";
    }
    else
        return false;
    out.text = os.str();
    return true;
}

static bool runOpXldShapeFeatures(
    const std::string& op, const std::map<std::string, std::string>& params,
    const std::vector<hv::XldCont>& contours, OpOutput& out)
{
    if (op == "gen_region_contour_xld" || op == "gen_region_polygon_xld")
    {
        if (contours.empty())
            throw std::invalid_argument(op + ": 需要轮廓输入");
        const std::string mode = parseString(params, "mode", "filled");
        const hv::Region r =
            op == "gen_region_contour_xld"
                ? hv::genRegionContourXld(contours[0], mode)
                : hv::genRegionPolygonXld(contours[0], mode);
        out.regions.push_back(r);
        std::ostringstream os;
        os << "mode = " << mode << "\n";
        out.text = os.str() + regionStatsText(out.regions, hv::Image());
        return true;
    }
    std::ostringstream os;
    os << "contour count = " << contours.size() << "\n";
    if (op == "elliptic_axis_points_xld" || op == "elliptic_axis_xld")
    {
        const auto v = (op == "elliptic_axis_points_xld")
                           ? hv::ellipticAxisPointsXld(contours)
                           : hv::ellipticAxisXld(contours);
        for (size_t i = 0; i < v.size(); ++i)
            os << "contour[" << i << "] = {ra = " << fmt(v[i].ra, 10)
               << ", rb = " << fmt(v[i].rb, 10)
               << ", phi = " << fmt(v[i].phi, 10) << "}\n";
    }
    else if (op == "orientation_points_xld")
    {
        const auto v = hv::orientationPointsXld(contours);
        for (size_t i = 0; i < v.size(); ++i)
            os << "contour[" << i << "] phi = " << fmt(v[i], 10) << "\n";
    }
    else if (op == "eccentricity_points_xld")
    {
        const auto v = hv::eccentricityPointsXld(contours);
        for (size_t i = 0; i < v.size(); ++i)
            os << "contour[" << i << "] anisometry = " << fmt(v[i], 10)
               << "\n";
    }
    else if (op == "eccentricity_xld")
    {
        const auto v = hv::eccentricityXld(contours);
        for (size_t i = 0; i < v.size(); ++i)
            os << "contour[" << i << "] = {anisometry = "
               << fmt(v[i].anisometry, 10) << ", bulkiness = "
               << fmt(v[i].bulkiness, 10) << ", structure_factor = "
               << fmt(v[i].structureFactor, 10) << "}\n";
    }
    else if (op == "height_width_ratio_xld")
    {
        const auto v = hv::heightWidthRatioXld(contours);
        for (size_t i = 0; i < v.size(); ++i)
            os << "contour[" << i << "] = {height = " << fmt(v[i].height, 10)
               << ", width = " << fmt(v[i].width, 10)
               << ", ratio = " << fmt(v[i].ratio, 10) << "}\n";
    }
    else if (op == "convexity_xld")
    {
        const auto v = hv::convexityXld(contours);
        for (size_t i = 0; i < v.size(); ++i)
            os << "contour[" << i << "] convexity = " << fmt(v[i], 10) << "\n";
    }
    else if (op == "smallest_circle_xld")
    {
        const auto v = hv::smallestCircleXld(contours);
        for (size_t i = 0; i < v.size(); ++i)
            os << "contour[" << i << "] = {row = " << fmt(v[i].row, 10)
               << ", column = " << fmt(v[i].column, 10)
               << ", radius = " << fmt(v[i].radius, 10) << "}\n";
    }
    else if (op == "diameter_xld")
    {
        const auto v = hv::diameterXld(contours);
        for (size_t i = 0; i < v.size(); ++i)
            os << "contour[" << i << "] = {row1 = " << fmt(v[i].row1, 10)
               << ", column1 = " << fmt(v[i].column1, 10)
               << ", row2 = " << fmt(v[i].row2, 10)
               << ", column2 = " << fmt(v[i].column2, 10)
               << ", diameter = " << fmt(v[i].diameter, 10) << "}\n";
    }
    else if (op == "test_self_intersection_xld")
    {
        const bool closeXld =
            lower(parseString(params, "close_xld", "true")) != "false" &&
            parseString(params, "close_xld", "true") != "0";
        const auto v = hv::testSelfIntersectionXld(contours, closeXld);
        for (size_t i = 0; i < v.size(); ++i)
            os << "contour[" << i << "] does_intersect = " << v[i] << "\n";
    }
    else
        return false;
    out.text = os.str();
    return true;
}

static bool runOpExtended(const std::string& id, const std::string& op,
                          const hv::Image& image,
                          const std::map<std::string, std::string>& params,
                          const hv::Region& region,
                          const std::vector<hv::Region>& regions,
                          const std::vector<hv::XldCont>& contours,
                          OpOutput& out)
{
    if (op == "union1")
    {
        out.regions.push_back(hv::union1(regions));
        std::ostringstream os;
        os << regionStatsText(out.regions, image)
           << "input_regions = " << regions.size() << "\n";
        out.text = os.str();
    }
    else if (op == "sort_region")
    {
        const std::string mode =
            lower(parseString(params, "sort_mode", "first_point"));
        const std::string order =
            lower(parseString(params, "order", "true"));
        const std::string rowCol =
            lower(parseString(params, "row_or_column", "row"));
        out.regions = hv::sortRegion(regions, mode, order, rowCol);
        std::ostringstream os;
        os << regionStatsText(out.regions, image)
           << "sort_mode = " << mode << "\norder = " << order
           << "\nrow_or_column = " << rowCol << "\n";
        out.text = os.str();
    }
    else if (op == "expand_region")
    {
        const std::string iterations =
            parseString(params, "iterations", "1");
        const std::string mode =
            lower(parseString(params, "mode", "image"));
        out.regions =
            hv::expandRegion(regions, hv::Region(), iterations, mode);
        std::ostringstream os;
        os << regionStatsText(out.regions, image)
           << "iterations = " << iterations << "\nmode = " << mode << "\n"
           << "forbidden_area = empty\n";
        out.text = os.str();
    }
    else if (op == "interjacent")
    {
        const std::string mode =
            lower(parseString(params, "mode", "border"));
        out.regions.push_back(hv::interjacent(regions, mode));
        std::ostringstream os;
        os << regionStatsText(out.regions, image)
           << "input_regions = " << regions.size() << "\nmode = " << mode
           << "\n";
        out.text = os.str();
    }
    else if (op == "create_shape_model" ||
             op == "create_scaled_shape_model" ||
             op == "create_aniso_shape_model")
    {
        const cv::Mat templ = templateImageFromParams(params, image);
        const int variant = (op == "create_shape_model")
                                ? 1
                                : (op == "create_scaled_shape_model" ? 2 : 3);
        const match::shapeMatch::CreateParams cp =
            shapeCreateParamsFrom(params, variant);
        match::shapeMatch::ShapeModel model;
        if (variant == 1)
            model = match::shapeMatch::CreateShapeModel(templ, cp);
        else if (variant == 2)
            model = match::shapeMatch::CreateScaledShapeModel(templ, cp);
        else
            model = match::shapeMatch::CreateAnisoShapeModel(templ, cp);
        const int handle = g_nextShapeHandle++;
        g_shapeModels.emplace(handle, std::move(model));
        g_shapeCurrent = handle;
        if (variant == 1)
            g_shapeBaseCurrent = handle;
        else if (variant == 2)
            g_shapeScaledCurrent = handle;
        else
            g_shapeAnisoCurrent = handle;
        g_shapeDomains[handle] = {(templ.rows > 0 ? (templ.rows - 1) * 0.5 : 0.0),
                                  (templ.cols > 0 ? (templ.cols - 1) * 0.5 : 0.0)};
        const match::shapeMatch::ShapeModel& stored =
            g_shapeModels.at(handle);
        std::ostringstream os;
        os << "handle = " << handle << "\n";
        os << "levels = " << stored.levels.size() << "\n";
        os << "template = " << stored.templateWidth << " x "
           << stored.templateHeight << "\n";
        os << "origin = (" << fmt(stored.originRow, 10) << ", "
           << fmt(stored.originCol, 10) << ")\n";
        os << "angle_start = " << fmt(stored.angleStart, 10) << "\n";
        os << "angle_extent = " << fmt(stored.angleExtent, 10) << "\n";
        os << "angle_step = " << fmt(stored.angleStep, 10) << "\n";
        os << "lowest_level = " << stored.lowestLevel << "\n";
        out.text = os.str();
    }
    else if (op == "adapt_shape_model_high_noise")
    {
        const int handle = shapeHandleFrom(params, 0);
        match::shapeMatch::ShapeModel& model = g_shapeModels.at(handle);
        const std::string gp = parseString(params, "gen_param", "all");
        const match::shapeMatch::AdaptHighNoiseResult r =
            match::shapeMatch::AdaptShapeModelHighNoise(
                image.plane0(), model, cv::Rect(), gp);
        std::ostringstream os;
        os << "handle = " << handle << "\n";
        os << "lowest_level = " << r.lowestLevel << "\n";
        os << "noise_sigma = " << fmt(r.noiseSigma, 10) << "\n";
        os << "length_ratio0 = " << fmt(r.lengthRatio0, 10) << "\n";
        os << "length_ratio1 = " << fmt(r.lengthRatio1, 10) << "\n";
        out.text = os.str();
    }
    else if (runOpAuxPluralMatching(op, image, params, out))
    {
    }
    else if (op == "find_shape_model")
    {
        const int handle = shapeHandleFrom(params, 1);
        const match::shapeMatch::ShapeModel& model =
            g_shapeModels.at(handle);
        const ShapeFindParams f = shapeFindParamsFrom(params);
        const std::vector<match::shapeMatch::Match> matches =
            match::shapeMatch::FindShapeModel(
                image.plane0(), model, f.angleStart, f.angleExtent,
                f.minScore, f.numMatches, f.maxOverlap, f.subPixel,
                f.numLevels, f.greediness, f.lowestLevel);
        appendShapeMatches(out, matches, handle);
    }
    else if (op == "find_scaled_shape_model")
    {
        const int handle = shapeHandleFrom(params, 2);
        const match::shapeMatch::ShapeModel& model =
            g_shapeModels.at(handle);
        const ShapeFindParams f = shapeFindParamsFrom(params);
        const double scaleMin = parseDouble(params, "scale_min", 0.9);
        const double scaleMax = parseDouble(params, "scale_max", 1.1);
        const std::vector<match::shapeMatch::Match> matches =
            match::shapeMatch::FindScaledShapeModel(
                image.plane0(), model, f.angleStart, f.angleExtent,
                scaleMin, scaleMax, f.minScore, f.numMatches, f.maxOverlap,
                f.subPixel, f.numLevels, f.greediness, f.lowestLevel);
        appendShapeMatches(out, matches, handle);
    }
    else if (op == "find_aniso_shape_model")
    {
        const int handle = shapeHandleFrom(params, 3);
        const match::shapeMatch::ShapeModel& model =
            g_shapeModels.at(handle);
        const ShapeFindParams f = shapeFindParamsFrom(params);
        const double rmin = parseDouble(params, "scale_row_min", 0.9);
        const double rmax = parseDouble(params, "scale_row_max", 1.1);
        const double cmin = parseDouble(params, "scale_col_min", 0.9);
        const double cmax = parseDouble(params, "scale_col_max", 1.1);
        const std::vector<match::shapeMatch::Match> matches =
            match::shapeMatch::FindAnisoShapeModel(
                image.plane0(), model, f.angleStart, f.angleExtent, rmin,
                rmax, cmin, cmax, f.minScore, f.numMatches, f.maxOverlap,
                f.subPixel, f.numLevels, f.greediness, f.lowestLevel);
        appendShapeMatches(out, matches, handle);
    }
    else if (op == "create_ncc_model")
    {
        const cv::Mat templ = templateImageFromParams(params, image);
        const match::nccMatch::NccCreateParams cp =
            nccCreateParamsFrom(params);
        match::nccMatch::NccModel model =
            match::nccMatch::CreateNccModel(templ, cp);
        const int handle = g_nextNccHandle++;
        g_nccModels.emplace(handle, std::move(model));
        g_nccCurrent = handle;
        g_nccDomains[handle] = {(templ.rows > 0 ? (templ.rows - 1) * 0.5 : 0.0),
                                (templ.cols > 0 ? (templ.cols - 1) * 0.5 : 0.0)};
        const match::nccMatch::NccModel& stored = g_nccModels.at(handle);
        std::ostringstream os;
        os << "handle = " << handle << "\n";
        os << "levels = " << stored.levels.size() << "\n";
        os << "template = " << stored.templateWidth << " x "
           << stored.templateHeight << "\n";
        os << "origin = (" << fmt(stored.originRow, 10) << ", "
           << fmt(stored.originCol, 10) << ")\n";
        os << "angle_start = " << fmt(stored.angleStart, 10) << "\n";
        os << "angle_extent = " << fmt(stored.angleExtent, 10) << "\n";
        os << "angle_step = " << fmt(stored.angleStep, 10) << "\n";
        out.text = os.str();
    }
    else if (op == "find_ncc_model")
    {
        const int handle = nccHandleFrom(params);
        const match::nccMatch::NccModel& model = g_nccModels.at(handle);
        const double angleStart = parseDouble(params, "angle_start", 0.0);
        const double angleExtent = parseDouble(params, "angle_extent", 0.0);
        const double minScore = parseDouble(params, "min_score", 0.5);
        const int numMatches = parseInt(params, "num_matches", 1);
        const double maxOverlap = parseDouble(params, "max_overlap", 0.5);
        const std::string subPixel =
            parseString(params, "sub_pixel", "interpolation");
        const int numLevels = parseInt(params, "num_levels", 0);
        const std::vector<match::nccMatch::NccMatch> matches =
            match::nccMatch::FindNccModel(
                image.plane0(), model, angleStart, angleExtent, minScore,
                numMatches, maxOverlap, subPixel, numLevels);
        appendNccMatches(out, matches, handle);
    }
    else if (op == "create_planar_uncalib_deformable_model" ||
             op == "create_planar_calib_deformable_model")
    {
        const cv::Mat templ = templateImageFromParams(params, image);
        match::planarDeform::CreateParams cp =
            planarCreateParamsFrom(params);
        const bool calibrated =
            (op == "create_planar_calib_deformable_model");
        match::planarDeform::Model model;
        if (calibrated)
        {
            cp.calibrated = true;
            cp.cam = planarCameraFrom(params, templ);
            cp.referencePose = planarPoseFrom(params);
            model = match::planarDeform::CreatePlanarCalibModel(templ, cp);
        }
        else
        {
            model = match::planarDeform::CreatePlanarUncalibModel(templ, cp);
        }
        const int handle = g_nextPlanarHandle++;
        g_planarModels.emplace(handle, std::move(model));
        g_planarCurrent = handle;
        if (calibrated)
            g_planarCalibCurrent = handle;
        else
            g_planarUncalibCurrent = handle;
        g_planarDomains[handle] = {(templ.rows > 0 ? (templ.rows - 1) * 0.5 : 0.0),
                                   (templ.cols > 0 ? (templ.cols - 1) * 0.5 : 0.0)};
        const match::planarDeform::Model& stored =
            g_planarModels.at(handle);
        std::ostringstream os;
        os << "handle = " << handle << "\n";
        os << "calibrated = " << (stored.calibrated ? 1 : 0) << "\n";
        os << "levels = " << stored.shape.levels.size() << "\n";
        os << "origin = (" << fmt(stored.originRow, 10) << ", "
           << fmt(stored.originCol, 10) << ")\n";
        os << "valid = " << (stored.valid ? 1 : 0) << "\n";
        out.text = os.str();
    }
    else if (op == "find_planar_uncalib_deformable_model" ||
             op == "find_planar_calib_deformable_model")
    {
        const bool calibrated =
            (op == "find_planar_calib_deformable_model");
        const int handle = planarHandleFrom(params, calibrated);
        const match::planarDeform::Model& model =
            g_planarModels.at(handle);
        if (model.calibrated != calibrated)
            throw std::invalid_argument(
                calibrated
                    ? "find_planar_calib_deformable_model: model is not calibrated"
                    : "find_planar_uncalib_deformable_model: model is calibrated");
        const match::planarDeform::FindParams fp =
            planarFindParamsFrom(params);
        const std::vector<match::planarDeform::Match> matches =
            calibrated ? match::planarDeform::FindPlanarCalib(
                             model, image.plane0(), fp)
                       : match::planarDeform::FindPlanarUncalib(
                             model, image.plane0(), fp);
        appendPlanarMatches(out, matches, handle, calibrated);
    }
    else if (op == "union2" || op == "intersection" ||
             op == "difference" || op == "symm_difference")
    {
        const std::string secondFile =
            parseString(params, "second_file", "");
        const hv::Region second =
            regionFileOrFullFromParams(params, "second_file", image);
        const std::vector<hv::Region> secondRegions{second};
        if (op == "union2")
            out.regions = hv::union2(regions, secondRegions);
        else if (op == "intersection")
            out.regions = hv::intersection(regions, secondRegions);
        else if (op == "difference")
            out.regions = hv::difference(regions, secondRegions);
        else
            out.regions = hv::symmDifference(regions, secondRegions);
        std::ostringstream os;
        os << regionStatsText(out.regions, image)
           << "input_regions = " << regions.size() << "\n";
        os << "second_source = "
           << (secondFile.empty() ? "full_image" : secondFile) << "\n";
        out.text = os.str();
    }
    else if (op == "complement")
    {
        out.regions.push_back(hv::complementRegion(region));
        std::ostringstream os;
        os << regionStatsText(out.regions, image)
           << "complement = 1\n";
        out.text = os.str();
    }
    else if (op == "select_shape_proto")
    {
        const std::string patternFile =
            parseString(params, "pattern_file", "");
        const hv::Region pattern =
            regionFileOrFullFromParams(params, "pattern_file", image);
        const std::string feature =
            lower(parseString(params, "feature", "covers"));
        const double lo = parseDouble(params, "min", 0.0);
        const double hi = parseDouble(params, "max", 1e12);
        out.regions =
            hv::selectShapeProto(regions, {pattern}, feature, lo, hi);
        std::ostringstream os;
        os << regionStatsText(out.regions, image)
           << "input_regions = " << regions.size() << "\n"
           << "feature = " << feature << "\nmin = " << fmt(lo)
           << "\nmax = " << fmt(hi) << "\n";
        os << "pattern_source = "
           << (patternFile.empty() ? "full_image" : patternFile) << "\n";
        out.text = os.str();
    }
    else if (op == "depth_from_focus")
    {
        const std::vector<cv::Mat> layers =
            loadGrayList(params, "images", image, true);
        dff::Options opt;
        const std::string filter =
            lower(parseString(params, "filter", "highpass"));
        if (filter == "highpass")
            opt.filter = dff::Filter::Highpass;
        else if (filter == "bandpass")
            opt.filter = dff::Filter::Bandpass;
        else if (filter == "highpass_compass")
            opt.filter = dff::Filter::HighpassCompass;
        else
            throw std::invalid_argument("depth_from_focus: unknown filter");
        opt.maskWidth = parseInt(params, "mask_width", 0);
        opt.maskHeight = parseInt(params, "mask_height", 0);
        opt.interpolation = parseBool(params, "interpolation", false);
        opt.interpMode = parseInt(params, "interp_mode", 1);
        const std::string selection =
            lower(parseString(params, "selection", "next_maximum"));
        if (selection == "next_maximum")
            opt.selection = dff::Selection::NextMaximum;
        else if (selection == "local")
            opt.selection = dff::Selection::Local;
        else
            throw std::invalid_argument(
                "depth_from_focus: unknown selection");
        opt.threads = parseInt(params, "threads", 0);
        const dff::Result r = dff::depthFromFocus(layers, opt);
        std::ostringstream os;
        os << "images = " << layers.size() << "\n";
        if (!r.depth.empty())
        {
            out.images.push_back(r.depth.clone());
            out.imageNames.push_back("depth");
            os << imageStatsText(r.depth, "depth");
        }
        if (!r.confidence.empty())
        {
            out.images.push_back(r.confidence.clone());
            out.imageNames.push_back("confidence");
            os << imageStatsText(r.confidence, "confidence");
        }
        out.text = os.str();
    }
    else if (op == "select_grayvalues_from_channels")
    {
        std::vector<cv::Mat> channels =
            loadGrayList(params, "images", image, true);
        const cv::Mat index =
            loadGrayList(params, "index_file", image, true)[0];
        if (index.size() != channels[0].size())
            throw std::invalid_argument(
                "select_grayvalues_from_channels: index/channel size mismatch");
        const cv::Mat outImg = dff::selectGrayvaluesFromChannels(
            channels, index, parseInt(params, "threads", 0));
        out.images.push_back(outImg.clone());
        out.imageNames.push_back(id);
        out.text = imageStatsText(out.images.back(), "out");
    }
    else if (op == "photometric_stereo")
    {
        double scale = 1.0;
        const std::vector<cv::Mat> images =
            loadPsImages(params, image, scale);
        PsOptions opt;
        opt.slants = parseList(params, "slants", "45,45,45");
        opt.tilts = parseList(params, "tilts", "0,120,240");
        if (opt.slants.size() != images.size() ||
            opt.tilts.size() != images.size())
            throw std::invalid_argument(
                "photometric_stereo: slants/tilts count must match images");
        opt.method = lower(parseString(params, "method", "poisson"));
        opt.domainSpec = parseString(params, "domain", "");
        opt.grayScale = scale;
        opt.fftwPlan = lower(parseString(params, "fftw_plan", "estimate"));
        opt.threads = parseInt(params, "threads", 0);
        std::vector<std::string> resultTypes =
            splitCsvStrings(lower(parseString(params, "result_types", "all")));
        if (resultTypes.empty())
            throw std::invalid_argument(
                "photometric_stereo: empty result_types");
        opt.resultTypes = resultTypes;
        for (const std::string& rt : resultTypes)
        {
            if (rt == "all")
            {
                opt.wantHeight = true;
                opt.wantGradient = true;
                opt.wantAlbedo = true;
            }
            else if (rt == "height_field")
                opt.wantHeight = true;
            else if (rt == "albedo")
                opt.wantAlbedo = true;
            else if (rt == "gradient")
                opt.wantGradient = true;
            else if (rt == "normalized_gradient" ||
                     rt == "normalized_surface_normal")
            {
                opt.wantGradient = true;
                opt.normalized = true;
            }
            else
                throw std::invalid_argument(
                    "photometric_stereo: unknown result type " + rt);
        }
        if (!opt.wantHeight && !opt.wantGradient && !opt.wantAlbedo)
            throw std::invalid_argument(
                "photometric_stereo: no result requested");
        PsOutputs ps;
        std::string err;
        if (!runPhotometricStereo(images, opt, ps, err))
            throw std::runtime_error("photometric_stereo: " + err);
        std::ostringstream os;
        os << "images = " << images.size() << "\n";
        const auto addImage = [&](const cv::Mat& m, const char* name) {
            if (m.empty())
                return;
            out.images.push_back(m.clone());
            out.imageNames.push_back(name);
            os << imageStatsText(m, name);
        };
        if (opt.wantHeight)
            addImage(ps.height, "height");
        if (opt.wantGradient)
        {
            addImage(ps.gradRow, "grad_row");
            addImage(ps.gradCol, "grad_col");
        }
        if (opt.wantAlbedo)
            addImage(ps.albedo, "albedo");
        out.text = os.str();
    }
    else if (op == "derivate_vector_field")
    {
        const std::string rowFile = parseString(params, "row_file", "");
        const std::string colFile = parseString(params, "col_file", "");
        cv::Mat row = image.plane0();
        cv::Mat col = image.plane0();
        if (!rowFile.empty())
        {
            std::string err;
            if (!vision::loadGray(rowFile, row, err))
                throw std::runtime_error("row_file: " + err);
        }
        if (!colFile.empty())
        {
            std::string err;
            if (!vision::loadGray(colFile, col, err))
                throw std::runtime_error("col_file: " + err);
        }
        DerivOptions opt;
        opt.sigmaCol = parseDouble(params, "sigma", 1.0);
        opt.sigmaRow = parseDouble(params, "sigma_row", opt.sigmaCol);
        opt.sigmaCol = parseDouble(params, "sigma_col", opt.sigmaCol);
        opt.threads = parseInt(params, "threads", 0);
        const std::string component =
            lower(parseString(params, "component", "curl"));
        cv::Mat dst;
        std::string err;
        if (!derivateVectorField(row, col, component, opt, dst, err))
            throw std::runtime_error("derivate_vector_field: " + err);
        out.images.push_back(dst.clone());
        out.imageNames.push_back(id);
        out.text = imageStatsText(out.images.back(), "out");
    }
    else if (op == "bit_and" || op == "bit_or" || op == "bit_xor")
    {
        const std::string secondPath =
            parseString(params, "second_file", "");
        hv::Image second = image;
        if (!secondPath.empty())
        {
            cv::Mat m;
            std::string err;
            if (!vision::loadGray(secondPath, m, err))
                throw std::runtime_error("second_file: " + err);
            second = hv::Image::fromMat(m);
        }
        hv::Image res;
        if (op == "bit_and")
            res = hv::bitAnd(image, second);
        else if (op == "bit_or")
            res = hv::bitOr(image, second);
        else
            res = hv::bitXor(image, second);
        out.images.push_back(res.plane0().clone());
        out.imageNames.push_back(id);
        out.text = imageStatsText(out.images.back(), "out");
    }
    else if (op == "bit_not")
    {
        const hv::Image res = hv::bitNot(image);
        out.images.push_back(res.plane0().clone());
        out.imageNames.push_back(id);
        out.text = imageStatsText(out.images.back(), "out");
    }
    else if (op == "bit_lshift" || op == "bit_rshift")
    {
        const int shift = parseInt(params, "shift", 1);
        const hv::Image res = (op == "bit_lshift") ? hv::bitLShift(image, shift)
                                                   : hv::bitRShift(image, shift);
        out.images.push_back(res.plane0().clone());
        out.imageNames.push_back(id);
        out.text = imageStatsText(out.images.back(), "out");
    }
    else if (op == "bit_mask")
    {
        const int mask = parseInt(params, "mask", 15);
        const hv::Image res = hv::bitMask(image, mask);
        out.images.push_back(res.plane0().clone());
        out.imageNames.push_back(id);
        out.text = imageStatsText(out.images.back(), "out");
    }
    else if (op == "bit_slice")
    {
        const int bit = parseInt(params, "bit", 1);
        const hv::Image res = hv::bitSlice(image, bit);
        out.images.push_back(res.plane0().clone());
        out.imageNames.push_back(id);
        out.text = imageStatsText(out.images.back(), "out");
    }
    else if (op == "abs_image" || op == "invert_image" || op == "sqrt_image")
    {
        hv::Image res;
        if (op == "abs_image")
            res = hv::absImage(image);
        else if (op == "invert_image")
            res = hv::invertImage(image);
        else
            res = hv::sqrtImage(image);
        out.images.push_back(res.plane0().clone());
        out.imageNames.push_back(id);
        out.text = imageStatsText(out.images.back(), "out");
    }
    else if (op == "min_image" || op == "max_image" || op == "atan2_image")
    {
        const std::string secondPath =
            parseString(params, "second_file", "");
        hv::Image second = image;
        if (!secondPath.empty())
        {
            cv::Mat m;
            std::string err;
            if (!vision::loadGray(secondPath, m, err))
                throw std::runtime_error("second_file: " + err);
            second = hv::Image::fromMat(m);
        }
        hv::Image res;
        if (op == "min_image")
            res = hv::minImage(image, second);
        else if (op == "max_image")
            res = hv::maxImage(image, second);
        else
            res = hv::atan2Image(image, second);
        out.images.push_back(res.plane0().clone());
        out.imageNames.push_back(id);
        out.text = imageStatsText(out.images.back(), "out");
    }
    else if (op == "exp_image" || op == "log_image")
    {
        const std::string base = parseString(params, "base", "e");
        const hv::Image res = (op == "exp_image") ? hv::expImage(image, base)
                                                  : hv::logImage(image, base);
        out.images.push_back(res.plane0().clone());
        out.imageNames.push_back(id);
        out.text = imageStatsText(out.images.back(), "out");
    }
    else if (op == "pow_image")
    {
        const double exponent = parseDouble(params, "exponent", 2.0);
        const hv::Image res = hv::powImage(image, exponent);
        out.images.push_back(res.plane0().clone());
        out.imageNames.push_back(id);
        out.text = imageStatsText(out.images.back(), "out");
    }
    else if (op == "sin_image" || op == "cos_image" || op == "tan_image" ||
             op == "asin_image" || op == "acos_image" || op == "atan_image")
    {
        hv::Image res;
        if (op == "sin_image")
            res = hv::sinImage(image);
        else if (op == "cos_image")
            res = hv::cosImage(image);
        else if (op == "tan_image")
            res = hv::tanImage(image);
        else if (op == "asin_image")
            res = hv::asinImage(image);
        else if (op == "acos_image")
            res = hv::acosImage(image);
        else
            res = hv::atanImage(image);
        out.images.push_back(res.plane0().clone());
        out.imageNames.push_back(id);
        out.text = imageStatsText(out.images.back(), "out");
    }
    else if (op == "add_image" || op == "sub_image" ||
             op == "mult_image" || op == "div_image" ||
             op == "abs_diff_image")
    {
        const std::string secondPath =
            parseString(params, "second_file", "");
        hv::Image second = image;
        if (!secondPath.empty())
        {
            cv::Mat m;
            std::string err;
            if (!vision::loadGray(secondPath, m, err))
                throw std::runtime_error("second_file: " + err);
            second = hv::Image::fromMat(m);
        }
        const double mult = parseDouble(params, "mult", 1.0);
        const double add = parseDouble(params, "add", 0.0);
        hv::Image res;
        if (op == "add_image")
            res = hv::addImage(image, second, mult, add);
        else if (op == "sub_image")
            res = hv::subImage(image, second, mult, add);
        else if (op == "mult_image")
            res = hv::multImage(image, second, mult, add);
        else if (op == "div_image")
            res = hv::divImage(image, second, mult, add);
        else
            res = hv::absDiffImage(image, second, mult);
        out.images.push_back(res.plane0().clone());
        out.imageNames.push_back(id);
        out.text = imageStatsText(out.images.back(), "out");
    }
    else if (op == "scale_image")
    {
        const double mult = parseDouble(params, "mult", 1.0);
        const double add = parseDouble(params, "add", 0.0);
        const hv::Image res = hv::scaleImage(image, mult, add);
        out.images.push_back(res.plane0().clone());
        out.imageNames.push_back(id);
        out.text = imageStatsText(out.images.back(), "out");
    }
    else if (op == "gamma_image")
    {
        const double gamma = parseDouble(params, "gamma", 0.416666666667);
        const double offset = parseDouble(params, "offset", 0.055);
        const double threshold = parseDouble(params, "threshold", 0.0031308);
        const double maxGray = parseDouble(params, "max_gray", 255.0);
        const bool encode = parseBool(params, "encode", true);
        const hv::Image res =
            hv::gammaImage(image, gamma, offset, threshold, maxGray, encode);
        out.images.push_back(res.plane0().clone());
        out.imageNames.push_back(id);
        out.text = imageStatsText(out.images.back(), "out");
    }
    else if (runOpAuxCooc(op, params, image, regions, out))
    {
    }
    else if (runOpAuxGrayRegionFeatures(op, params, image, regions, out))
    {
    }
    else if (runOpAuxXldMomentsAny(op, params, contours, out))
    {
    }
    else if (runOpAuxXldMoreFeatures(op, params, contours, out))
    {
    }
    else if (runOpAuxContourIntersections(op, params, contours, out))
    {
    }
    else if (runOpAuxFitSurface(op, params, image, regions, out))
    {
    }
    else if (runOpAuxXldTransform(op, params, contours, out))
    {
    }
    else if (runOpAuxVarThreshold(op, params, image, out))
    {
    }
    else if (runOpAuxSegmentation(op, image, out, params))
    {
    }
    else if (runOpAuxRegionMisc(op, params, regions, image, out))
    {
    }
    else if (runOpAuxXldPointMoments(op, params, contours, out))
    {
    }
    else if (runOpAuxRegionContourDistance(op, params, region, contours, out))
    {
    }
    else if (runOpAuxSmoothing(op, image, params, out))
    {
    }
    else if (runOpAuxImageFeatures(op, image, params, region, regions, out))
    {
    }
    else if (runOpAuxGeometry(op, params, out))
    {
    }
    else if (runOpAuxProjectiveTransforms(op, params, out))
    {
    }
    else if (runOpAuxVectorTransforms(op, params, out))
    {
    }
    else if (runOpAuxHomMat2d(op, params, out))
    {
    }
    else if (runOpAuxRegionFeatureOps(op, regions, out))
    {
    }
    else if (runOpAuxImagePaint(op, image, params, region, out))
    {
    }
    else if (runOpAuxMatchManage(op, params, out))
    {
    }
    else if (runOpAuxGrayvalAccess(op, params, image, contours, out))
    {
    }
    else if (runOpAuxEnhancementFilters(op, params, image, out))
    {
    }
    else if (runOpAuxFilters(id, op, image, params, out))
    {
    }
    else if (runOpAuxImage(id, op, image, params, regions, out))
    {
    }
    else if (runOpAuxRegionCreate(id, op, image, params, region, out))
    {
    }
    else
        return false;
    return true;
}

static bool runOpXldAccess(const std::string& op,
                           const std::map<std::string, std::string>& params,
                           const std::vector<hv::XldCont>& contours,
                           OpOutput& out)
{
    if (op == "gen_circle_contour_xld")
    {
        out.contours.push_back(hv::genCircleContourXld(
            parseDouble(params, "row", 100.0),
            parseDouble(params, "column", 100.0),
            parseDouble(params, "radius", 50.0),
            parseDouble(params, "start_phi", 0.0),
            parseDouble(params, "end_phi", 6.283185307179586),
            parseString(params, "point_order", "positive"),
            parseDouble(params, "resolution", 1.0)));
        out.text = contourStatsText(out.contours, true);
        return true;
    }
    if (op == "gen_contour_polygon_xld")
    {
        const std::vector<double> rows = parseCsvDoubles(
            parseString(params, "rows", "0,1,2"), "rows");
        const std::vector<double> cols = parseCsvDoubles(
            parseString(params, "cols", "0,1,0"), "cols");
        out.contours.push_back(hv::genContourPolygonXld(rows, cols));
        out.text = contourStatsText(out.contours, true);
        return true;
    }
    if (op == "gen_cross_contour_xld")
    {
        out.contours.push_back(hv::genCrossContourXld(
            parseDouble(params, "row", 100.0),
            parseDouble(params, "column", 100.0),
            parseDouble(params, "size", 20.0),
            parseDouble(params, "angle", 0.0)));
        out.text = contourStatsText(out.contours, true);
        return true;
    }
    if (op == "gen_rectangle2_contour_xld")
    {
        out.contours.push_back(hv::genRectangle2ContourXld(
            parseDouble(params, "row", 100.0),
            parseDouble(params, "column", 100.0),
            parseDouble(params, "phi", 0.0),
            parseDouble(params, "length1", 30.0),
            parseDouble(params, "length2", 20.0)));
        out.text = contourStatsText(out.contours, true);
        return true;
    }
    if (op != "get_contour_xld" && op != "contour_point_num_xld" &&
        op != "test_closed_xld" && op != "smallest_rectangle1_xld" &&
        op != "area_center_points_xld" && op != "circularity_xld" &&
        op != "compactness_xld" && op != "query_contour_attribs_xld" &&
        op != "query_contour_global_attribs_xld" &&
        op != "get_contour_attrib_xld" &&
        op != "get_contour_global_attrib_xld" &&
        op != "get_polygon_xld" && op != "get_lines_xld")
        return false;
    std::ostringstream os;
    os << "contour count = " << contours.size() << "\n";
    if (op == "get_polygon_xld" || op == "get_lines_xld")
    {
        for (size_t i = 0; i < contours.size(); ++i)
        {
            if (op == "get_polygon_xld")
            {
                const hv::XldPolygonInfo d = hv::getPolygonXld(contours[i]);
                os << "contour[" << i << "] point count = "
                   << d.row.size() << "\nrow = [";
                for (size_t k = 0; k < d.row.size(); ++k)
                {
                    if (k) os << ", ";
                    os << fmt(d.row[k], 9);
                }
                os << "]\ncolumn = [";
                for (size_t k = 0; k < d.col.size(); ++k)
                {
                    if (k) os << ", ";
                    os << fmt(d.col[k], 9);
                }
                os << "]\nlength = [";
                for (size_t k = 0; k < d.length.size(); ++k)
                {
                    if (k) os << ", ";
                    os << fmt(d.length[k], 9);
                }
                os << "]\nphi = [";
                for (size_t k = 0; k < d.phi.size(); ++k)
                {
                    if (k) os << ", ";
                    os << fmt(d.phi[k], 9);
                }
                os << "]\n";
            }
            else
            {
                const hv::XldLinesInfo d = hv::getLinesXld(contours[i]);
                os << "contour[" << i << "] line count = "
                   << d.beginRow.size() << "\n";
                for (size_t k = 0; k < d.beginRow.size(); ++k)
                    os << "line[" << k << "] = ("
                       << fmt(d.beginRow[k], 9) << ", "
                       << fmt(d.beginCol[k], 9) << ") - ("
                       << fmt(d.endRow[k], 9) << ", "
                       << fmt(d.endCol[k], 9) << ") length = "
                       << fmt(d.length[k], 9) << " phi = "
                       << fmt(d.phi[k], 9) << "\n";
            }
        }
    }
    else if (op == "get_contour_xld")
    {
        const auto pts = hv::getContourXldPoints(contours);
        for (size_t i = 0; i < pts.size(); ++i)
        {
            os << "contour[" << i << "] point count = " << pts[i].rows.size()
               << "\n";
            const size_t cap = 256;
            os << "row = [";
            for (size_t k = 0; k < std::min(pts[i].rows.size(), cap); ++k)
            {
                if (k)
                    os << ", ";
                os << fmt(pts[i].rows[k], 9);
            }
            if (pts[i].rows.size() > cap)
                os << ", ... (" << (pts[i].rows.size() - cap) << " more)";
            os << "]\ncolumn = [";
            for (size_t k = 0; k < std::min(pts[i].columns.size(), cap); ++k)
            {
                if (k)
                    os << ", ";
                os << fmt(pts[i].columns[k], 9);
            }
            if (pts[i].columns.size() > cap)
                os << ", ... (" << (pts[i].columns.size() - cap) << " more)";
            os << "]\n";
        }
    }
    else if (op == "contour_point_num_xld")
    {
        const auto v = hv::contourPointNumXld(contours);
        for (size_t i = 0; i < v.size(); ++i)
            os << "length[" << i << "] = " << v[i] << "\n";
    }
    else if (op == "test_closed_xld")
    {
        const auto v = hv::testClosedXld(contours);
        for (size_t i = 0; i < v.size(); ++i)
            os << "is_closed[" << i << "] = " << v[i] << "\n";
    }
    else if (op == "smallest_rectangle1_xld")
    {
        const auto v = hv::smallestRectangle1Xld(contours);
        for (size_t i = 0; i < v.size(); ++i)
            os << "rect[" << i << "] = (" << fmt(v[i].row1) << ", "
               << fmt(v[i].column1) << ") - (" << fmt(v[i].row2) << ", "
               << fmt(v[i].column2) << ")\n";
    }
    else if (op == "area_center_points_xld")
    {
        const auto v = hv::areaCenterPointsXld(contours);
        for (size_t i = 0; i < v.size(); ++i)
            os << "area[" << i << "] = " << fmt(v[i].area) << ", row = "
               << fmt(v[i].row) << ", column = " << fmt(v[i].column) << "\n";
    }
    else if (op == "circularity_xld" || op == "compactness_xld")
    {
        const auto v = (op == "circularity_xld") ? hv::circularityXld(contours)
                                                 : hv::compactnessXld(contours);
        for (size_t i = 0; i < v.size(); ++i)
            os << op << "[" << i << "] = " << fmt(v[i], 9) << "\n";
    }
    else if (op == "query_contour_attribs_xld" ||
             op == "query_contour_global_attribs_xld")
    {
        const bool global = op == "query_contour_global_attribs_xld";
        for (size_t i = 0; i < contours.size(); ++i)
        {
            const auto names = global
                                   ? hv::queryContourGlobalAttribsXld(contours[i])
                                   : hv::queryContourAttribsXld(contours[i]);
            os << "contour[" << i << "] "
               << (global ? "global_attribs" : "attribs") << " = [";
            for (size_t k = 0; k < names.size(); ++k)
            {
                if (k)
                    os << ", ";
                os << names[k];
            }
            os << "]\n";
        }
    }
    else if (op == "get_contour_attrib_xld")
    {
        const std::string name = parseString(params, "name", "angle");
        for (size_t i = 0; i < contours.size(); ++i)
        {
            const std::vector<float> v =
                hv::getContourAttribXld(contours[i], name);
            os << "contour[" << i << "] attrib " << name << " count = "
               << v.size() << " values = [";
            const size_t cap = 256;
            for (size_t k = 0; k < std::min(v.size(), cap); ++k)
            {
                if (k)
                    os << ", ";
                os << fmt(v[k], 9);
            }
            if (v.size() > cap)
                os << ", ... (" << (v.size() - cap) << " more)";
            os << "]\n";
        }
    }
    else if (op == "get_contour_global_attrib_xld")
    {
        const std::string name =
            parseString(params, "name", "regr_norm_row");
        for (size_t i = 0; i < contours.size(); ++i)
        {
            const std::vector<double> v =
                hv::getContourGlobalAttribXld(contours[i], name);
            os << "contour[" << i << "] global " << name << " = [";
            for (size_t k = 0; k < v.size(); ++k)
            {
                if (k)
                    os << ", ";
                os << fmt(v[k], 9);
            }
            os << "]\n";
        }
    }
    out.text = os.str();
    return true;
}

OpOutput runOp(const std::string& id, const hv::Image& image,
               const hv::Region& currentRegion, bool hasRegion,
               const std::map<std::string, std::string>& params,
               const std::vector<hv::XldCont>& currentContours,
               const std::vector<hv::Region>& currentRegions)
{
    OpOutput out;
    // (comment)
    const std::string op = (id == "gray_derosion_rect") ? "gray_erosion_rect" : id;
    const OpSpec* spec = findOp(op);
    if (!spec)
    {
        out.error = "metrology" + id;
        return out;
    }
    if (image.empty() && spec->input != InputKind::Region &&
        spec->input != InputKind::Contour &&
        spec->input != InputKind::Regions)
    {
        out.error = "图像为空";
        return out;
    }

    try
    {
        const auto t0 = Clock::now();

        // (comment)
        hv::Region region;
        bool haveRegion = hasRegion;
        std::vector<hv::Region> regions;
        if (spec->input == InputKind::ImageAndRegion)
        {
            region = hasRegion ? currentRegion : fullRegion(image);
            haveRegion = true;
        }
        else if (spec->input == InputKind::Region)
        {
            if (!hasRegion)
                throw std::invalid_argument("invalid argument");
            region = currentRegion;
        }
        else if (spec->input == InputKind::Regions)
        {
            regions = currentRegions;
            if (regions.empty() && hasRegion)
                regions.push_back(currentRegion);
            if (regions.empty())
                throw std::invalid_argument("invalid argument");
        }

        if (op == "gauss_filter")
        {
            const int size = parseInt(params, "size", 3);
            out.images.push_back(hv::gaussFilter(image, size).plane0().clone());
            out.imageNames.push_back("gauss_filter");
            out.text = imageStatsText(out.images.back(), "out");
        }
        else if (op == "convol_image")
        {
            out.images.push_back(
                hv::convolImage(image,
                                parseString(params, "filter_mask", "sobel"),
                                parseString(params, "margin", "mirrored"))
                    .plane0()
                    .clone());
            out.imageNames.push_back("convol_image");
            out.text = imageStatsText(out.images.back(), "out");
        }
        else if (op == "gray_range_rect")
        {
            out.images.push_back(
                hv::grayRangeRect(image, parseInt(params, "mask_height", 5),
                                  parseInt(params, "mask_width", 5))
                    .plane0()
                    .clone());
            out.imageNames.push_back("gray_range_rect");
            out.text = imageStatsText(out.images.back(), "out");
        }
        else if (op == "eliminate_min_max")
        {
            out.images.push_back(
                hv::eliminateMinMax(image, parseInt(params, "mask_width", 3),
                                    parseInt(params, "mask_height", 3),
                                    parseDouble(params, "gap", 1.0),
                                    parseInt(params, "mode", 3))
                    .plane0()
                    .clone());
            out.imageNames.push_back("eliminate_min_max");
            out.text = imageStatsText(out.images.back(), "out");
        }
        else if (op == "median_separate")
        {
            out.images.push_back(
                hv::medianSeparate(image, parseInt(params, "mask_width", 25),
                                   parseInt(params, "mask_height", 25),
                                   parseString(params, "margin", "mirrored"))
                    .plane0()
                    .clone());
            out.imageNames.push_back("median_separate");
            out.text = imageStatsText(out.images.back(), "out");
        }
        else if (op == "smooth_image")
        {
            const std::string filter = parseString(params, "filter", "gauss");
            const double alpha = parseDouble(params, "alpha", 1.0);
            out.images.push_back(
                hv::smoothImage(image, filter, alpha).plane0().clone());
            out.imageNames.push_back("smooth_image");
            out.text = imageStatsText(out.images.back(), "out");
        }
        else if (op == "sobel_amp")
        {
            const std::string f = parseString(params, "filter", "sum_abs");
            const int size = parseInt(params, "size", 3);
            out.images.push_back(hv::sobelAmp(image, f, size).plane0().clone());
            out.imageNames.push_back("sobel_amp");
            out.text = imageStatsText(out.images.back(), "out");
        }
        else if (op == "derivate_gauss")
        {
            const std::string comp = parseString(params, "component", "x");
            const double sigma = parseDouble(params, "sigma", 1.0);
            DerivOptions opt;
            opt.sigmaCol = sigma;
            opt.sigmaRow = sigma;
            cv::Mat dst;
            std::string err;
            if (!derivateGauss(image.plane0(), comp, opt, dst, err))
                throw std::runtime_error("derivate_gauss: " + err);
            out.images.push_back(dst);
            out.imageNames.push_back("derivate_gauss");
            out.text = imageStatsText(dst, "out");
        }
        else if (op == "edges_sub_pix")
        {
            const std::string f = parseString(params, "filter", "sobel");
            const double alpha = parseDouble(params, "alpha", 1.0);
            const double low = parseDouble(params, "low", 20.0);
            const double high = parseDouble(params, "high", 40.0);
            out.contours = hv::edgesSubPix(image, f, alpha, low, high);
            out.text = contourStatsText(out.contours, true);
        }
        else if (op == "lines_gauss")
        {
            const double sigma = parseDouble(params, "sigma", 1.5);
            const double low = parseDouble(params, "low", 3.0);
            const double high = parseDouble(params, "high", 8.0);
            const std::string ld = parseString(params, "light_dark", "light");
            const std::string ew = parseBool(params, "extract_width", true)
                                       ? "true"
                                       : "false";
            const std::string lm =
                parseString(params, "line_model", "bar-shaped");
            const std::string cj = parseBool(params, "complete_junctions", true)
                                       ? "true"
                                       : "false";
            out.contours =
                hv::linesGauss(image, sigma, low, high, ld, ew, lm, cj);
            out.text = contourStatsText(out.contours, true);
            // (comment)
            if (!out.contours.empty())
            {
                const hv::XldCont& c = out.contours.front();
                const std::vector<float>* wl =
                    c.pointAttrib("width_left");
                std::ostringstream os;
                os << "first contour attrs:";
                for (const char* an :
                     {"angle", "response", "width_left", "width_right",
                      "asymmetry", "contrast"})
                {
                    if (const std::vector<float>* a = c.pointAttrib(an))
                        if (!a->empty())
                            os << " " << an << "=" << fmt((*a)[0], 5);
                }
                os << "\n";
                out.text += os.str();
            }
        }
        else if (op == "threshold_sub_pix")
        {
            const double t = parseDouble(params, "threshold", 128.0);
            out.contours = hv::thresholdSubPix(image, t);
            out.text = contourStatsText(out.contours, true);
        }
        else if (op == "local_max_sub_pix" || op == "local_min_sub_pix")
        {
            const std::string f = parseString(params, "filter", "facet");
            const double sigma = parseDouble(params, "sigma", 1.0);
            const double t = parseDouble(params, "threshold", 5.0);
            const std::vector<hv::SubPixPoint> pts =
                (op == "local_max_sub_pix")
                    ? hv::localMaxSubPix(image, f, sigma, t)
                    : hv::localMinSubPix(image, f, sigma, t);
            for (const hv::SubPixPoint& p : pts)
            {
                hv::XldCont c;
                c.push_back((float)p.col, (float)p.row);
                c.setGlobalAttrib("row", {p.row});
                c.setGlobalAttrib("col", {p.col});
                out.contours.push_back(std::move(c));
            }
            std::ostringstream os;
            os << "point count = " << pts.size() << "\n";
            for (size_t i = 0; i < pts.size() && i < 200; ++i)
                os << "point[" << i << "] = (" << fmt(pts[i].row, 6) << ", "
                   << fmt(pts[i].col, 6) << ")\n";
            out.text = os.str();
        }
        else if (op == "threshold")
        {
            const double lo = parseDouble(params, "min_gray", 0.0);
            const double hi = parseDouble(params, "max_gray", 128.0);
            out.regions.push_back(hv::threshold(image, lo, hi));
            out.text = regionStatsText(out.regions, image);
        }
        else if (op == "connection")
        {
            const int conn = parseInt(params, "connectivity", 8);
            const int mc = parseInt(params, "max_connection", 0);
            const std::vector<hv::Region> pieces =
                hv::connection(region, conn, mc);
            out.regions = pieces;
            std::ostringstream os;
            os << regionStatsText(out.regions, image);
            os << "connectivity = " << conn << "\n";
            out.text = os.str();
        }
        else if (op == "select_shape")
        {
            const std::string feature = parseString(params, "feature", "area");
            const std::string op = parseString(params, "operation", "and");
            const double lo = parseDouble(params, "min", 100.0);
            const double hi = parseDouble(params, "max", 1e12);
            out.regions = hv::selectShape({region}, {feature}, op, {lo}, {hi});
            std::ostringstream os;
            os << regionStatsText(out.regions, image);
            os << "feature = " << feature << "\n";
            os << "range = [" << fmt(lo) << ", " << fmt(hi) << "]\n";
            out.text = os.str();
        }
        else if (op == "shape_trans")
        {
            const std::string type = parseString(params, "type", "rectangle1");
            out.regions.push_back(
                hv::shapeTrans(region, type, image.width(), image.height()));
            std::ostringstream os;
            os << regionStatsText(out.regions, image);
            os << "type = " << type << "\n";
            out.text = os.str();
        }
        else if (op == "fill_up")
        {
            out.regions.push_back(hv::fillUp(region));
            out.text = regionStatsText(out.regions, image);
        }
        else if (op == "boundary")
        {
            const std::string type = parseString(params, "type", "inner");
            out.regions.push_back(hv::boundary(region, type, image.width(),
                                               image.height()));
            std::ostringstream os;
            os << regionStatsText(out.regions, image);
            os << "type = " << type << "\n";
            out.text = os.str();
        }
        else if (op == "skeleton")
        {
            out.regions.push_back(hv::skeleton(region));
            out.text = regionStatsText(out.regions, image);
        }
        else if (op == "gray_skeleton")
        {
            hv::Image g = hv::graySkeleton(image);
            out.images.push_back(g.plane0().clone());
            out.imageNames.push_back("gray_skeleton");
            out.text = imageStatsText(out.images.back(), "out");
        }
        else if (op == "median_image")
        {
            hv::Image r = hv::medianImage(
                image, parseString(params, "mask_type", "circle"),
                parseInt(params, "radius", 1),
                parseString(params, "margin", "mirrored"));
            out.images.push_back(r.plane0().clone());
            out.imageNames.push_back("median_image");
            out.text = imageStatsText(out.images.back(), "out");
        }
        else if (op == "laplace")
        {
            hv::Image r = hv::laplace(
                image, parseString(params, "result_type", "absolute"),
                parseInt(params, "mask_size", 3),
                parseString(params, "filter_mask", "n_4"));
            out.images.push_back(r.plane0().clone());
            out.imageNames.push_back("laplace");
            out.text = imageStatsText(out.images.back(), "out");
        }
        else if (op == "diff_of_gauss")
        {
            hv::Image r = hv::diffOfGauss(
                image, parseDouble(params, "sigma", 3.0),
                parseDouble(params, "sig_factor", 1.6));
            out.images.push_back(r.plane0().clone());
            out.imageNames.push_back("diff_of_gauss");
            out.text = imageStatsText(out.images.back(), "out");
        }
        else if (op == "edges_image")
        {
            hv::EdgesImageResult r = hv::edgesImage(
                image, parseString(params, "filter", "canny"),
                parseDouble(params, "alpha", 1.0),
                parseString(params, "nms", "nms"),
                parseInt(params, "low", 20), parseInt(params, "high", 40));
            out.images.push_back(r.amplitude.plane0().clone());
            out.imageNames.push_back("edges_image_amp");
            if (!r.direction.empty())
            {
                out.images.push_back(r.direction.plane0().clone());
                out.imageNames.push_back("edges_image_dir");
            }
            out.text = imageStatsText(out.images.front(), "amp");
        }
        else if (op == "points_foerstner")
        {
            const hv::FoerstnerResult r = hv::pointsFoerstner(
                image, parseDouble(params, "sigma_grad", 1.0),
                parseDouble(params, "sigma_int", 2.0),
                parseDouble(params, "sigma_points", 3.0),
                parseDouble(params, "thresh_inhom", 200.0),
                parseDouble(params, "thresh_shape", 0.3),
                parseString(params, "smoothing", "gauss"),
                parseString(params, "eliminate_doublets", "false") == "true");
            std::ostringstream os;
            os << "junction count = " << r.junctionRows.size() << "\n";
            os << "area count = " << r.areaRows.size() << "\n";
            cv::Mat mask(image.height(), image.width(), CV_8U, cv::Scalar(0));
            for (size_t i = 0; i < r.junctionRows.size(); ++i)
            {
                const int rr = (int)std::lround(r.junctionRows[i]);
                const int cc = (int)std::lround(r.junctionColumns[i]);
                if (rr >= 0 && cc >= 0 && rr < mask.rows && cc < mask.cols)
                    mask.at<unsigned char>(rr, cc) = 1;
                os << "junction[" << i << "] = (" << fmt(r.junctionRows[i])
                   << ", " << fmt(r.junctionColumns[i]) << ")\n";
            }
            if (cv::countNonZero(mask) > 0)
                out.regions.push_back(hv::Region::fromMask(mask));
            out.text = os.str();
        }
        else if (op == "junctions_skeleton")
        {
            const hv::SkeletonJunctions j = hv::junctionsSkeleton(region);
            out.regions.push_back(j.endPoints);
            out.regions.push_back(j.junctionPoints);
            std::ostringstream os;
            os << "end point count = " << j.endPoints.area() << "\n";
            os << "junction point count = " << j.junctionPoints.area() << "\n";
            os << "end points:\n" << regionStatsText({j.endPoints}, image);
            os << "junction points:\n"
               << regionStatsText({j.junctionPoints}, image);
            out.text = os.str();
        }
        else if (op == "split_skeleton_lines")
        {
            const int md = parseInt(params, "max_distance", 3);
            const std::vector<hv::SkeletonLine> lines =
                hv::splitSkeletonLines(region, md);
            std::ostringstream os;
            os << "line count = " << lines.size() << "\n";
            os << "max_distance = " << md << "\n";
            for (size_t i = 0; i < lines.size(); ++i)
            {
                os << "line[" << i << "] begin=(" << lines[i].beginRow << ","
                   << lines[i].beginCol << ") end=(" << lines[i].endRow << ","
                   << lines[i].endCol << ")\n";
                std::vector<float> xs{float(lines[i].beginCol),
                                      float(lines[i].endCol)};
                std::vector<float> ys{float(lines[i].beginRow),
                                      float(lines[i].endRow)};
                hv::XldCont c(xs, ys, false);
                out.contours.push_back(std::move(c));
            }
            out.text = os.str();
        }
        else if (op == "split_skeleton_region")
        {
            const int md = parseInt(params, "max_distance", 3);
            out.regions = hv::splitSkeletonRegion(region, md);
            std::ostringstream os;
            os << "line count = " << out.regions.size() << "\n";
            os << "max_distance = " << md << "\n";
            os << regionStatsText(out.regions, image);
            out.text = os.str();
        }
        else if (op == "distance_transform")
        {
            const std::string metric =
                parseString(params, "metric", "city-block");
            const bool fg = parseBool(params, "foreground", false);
            hv::Image d = hv::distanceTransform(region, metric, fg,
                                                image.width(), image.height());
            out.images.push_back(d.plane0().clone());
            out.imageNames.push_back("distance_transform");
            out.text = imageStatsText(out.images.back(), "distance");
        }
        else if (op == "estimate_noise")
        {
            if (image.type() != hv::PixelType::Byte)
                throw std::invalid_argument("invalid argument");
            const std::string method =
                parseString(params, "method", "foerstner");
            const double percent = parseDouble(params, "percent", 20.0);
            const match::shapeMatch::NoiseEstimate ne =
                match::shapeMatch::EstimateNoise(image.plane0(), method,
                                                 percent);
            std::ostringstream os;
            os << "status = " << (ne.ok() ? "ok" : "failed") << "\n";
            os << "method = " << method << "\n";
            os << "percent = " << percent << "\n";
            if (ne.ok())
                os << "sigma = " << fmt(ne.sigma, 10) << "\n";
            out.text = os.str();
            if (!ne.ok())
                throw std::runtime_error(
                    "estimate_noise failed (status=" +
                    std::to_string((int)ne.status) + ")");
        }
        else if (op == "min_max_gray")
        {
            const double pct = parseDouble(params, "percent", 0.0);
            const hv::MinMaxGrayResult r =
                hv::minMaxGray(image, region, pct);
            std::ostringstream os;
            os << "min = " << fmt(r.min, 10) << "\n";
            os << "max = " << fmt(r.max, 10) << "\n";
            os << "range = " << fmt(r.range, 10) << "\n";
            out.text = os.str();
        }
        else if (op == "gray_histo")
        {
            const hv::GrayHistoResult r = hv::grayHisto(image, region);
            std::ostringstream os;
            os << "bins = " << r.absolute.size() << "\n";
            os << "absolute =";
            for (double v : r.absolute)
                os << " " << (long long)v;
            os << "\n";
            os << "relative =";
            for (double v : r.relative)
                os << " " << fmt(v, 8);
            os << "\n";
            out.text = os.str();
        }
        else if (op == "intensity")
        {
            const hv::IntensityResult r = hv::intensity(region, image);
            std::ostringstream os;
            os << "region area = " << region.area() << "\n";
            for (size_t i = 0; i < r.mean.size(); ++i)
            {
                os << "mean[" << i << "] = " << fmt(r.mean[i], 10) << "\n";
                os << "deviation[" << i
                   << "] = " << fmt(r.deviation[i], 10) << "\n";
            }
            out.text = os.str();
        }
        else if (op == "region_features")
        {
            std::vector<std::string> features;
            std::string csv = parseString(params, "features", "area");
            size_t start = 0;
            while (start <= csv.size())
            {
                const size_t comma = csv.find(',', start);
                std::string item = csv.substr(
                    start, comma == std::string::npos ? std::string::npos
                                                      : comma - start);
                while (!item.empty() &&
                       (item.front() == ' ' || item.front() == '\t'))
                    item.erase(item.begin());
                while (!item.empty() &&
                       (item.back() == ' ' || item.back() == '\t'))
                    item.pop_back();
                if (!item.empty())
                    features.push_back(item);
                if (comma == std::string::npos)
                    break;
                start = comma + 1;
            }
            const std::vector<double> vals =
                hv::regionFeatures(region, features);
            std::ostringstream os;
            os << "region area = " << region.area() << "\n";
            for (size_t i = 0; i < features.size(); ++i)
                os << features[i] << " = " << fmt(vals[i], 10) << "\n";
            out.text = os.str();
        }
        else if (op == "fit_line_contour_xld")
        {
            if (currentContours.empty())
                throw std::invalid_argument(
                    "fit_line_contour_xld: 需要轮廓输入（--contours 或先运行"
                    " edges_sub_pix）");
            const std::string algo = parseString(params, "algorithm", "tukey");
            const int maxNum = parseInt(params, "max_num_points", -1);
            const int clipEnd = parseInt(params, "clipping_end_points", 0);
            const int iters = parseInt(params, "iterations", 5);
            const double cf = parseDouble(params, "clipping_factor", 2.0);
            std::vector<hv::XldCont> valid;
            int skipped = 0;
            for (const hv::XldCont& c : currentContours)
                if (c.size() >= 2)
                    valid.push_back(c);
                else
                    ++skipped;
            if (valid.empty())
                throw std::invalid_argument(
                    "fit_line_contour_xld: 没有有效轮廓（至少 2 点）");
            const std::vector<hv::LineFitResult> fits = hv::fitLineContourXld(
                valid, algo, maxNum, clipEnd, iters, cf);
            std::ostringstream os;
            os << "contour count = " << valid.size() << "\n";
            os << "skipped = " << skipped << "\n";
            for (size_t i = 0; i < fits.size(); ++i)
            {
                const hv::LineFitResult& f = fits[i];
                os << "fit[" << i << "].row_begin = " << fmt(f.rowBegin, 10)
                   << "\n";
                os << "fit[" << i << "].col_begin = " << fmt(f.colBegin, 10)
                   << "\n";
                os << "fit[" << i << "].row_end = " << fmt(f.rowEnd, 10)
                   << "\n";
                os << "fit[" << i << "].col_end = " << fmt(f.colEnd, 10)
                   << "\n";
                os << "fit[" << i << "].nr = " << fmt(f.nr, 10) << "\n";
                os << "fit[" << i << "].nc = " << fmt(f.nc, 10) << "\n";
                os << "fit[" << i << "].dist = " << fmt(f.dist, 10) << "\n";
                std::vector<float> xs{float(f.colBegin), float(f.colEnd)};
                std::vector<float> ys{float(f.rowBegin), float(f.rowEnd)};
                hv::XldCont c(xs, ys, false);
                out.contours.push_back(std::move(c));
            }
            out.text = os.str();
        }
        else if (op == "fit_circle_contour_xld")
        {
            if (currentContours.empty())
                throw std::invalid_argument(
                    "fit_circle_contour_xld: 需要轮廓输入");
            const std::string algo =
                parseString(params, "algorithm", "algebraic");
            const int maxNum = parseInt(params, "max_num_points", -1);
            const double close = parseDouble(params, "max_closure_dist", 0.0);
            const int clipEnd = parseInt(params, "clipping_end_points", 0);
            const int iters = parseInt(params, "iterations", 3);
            const double cf = parseDouble(params, "clipping_factor", 2.0);
            std::vector<hv::XldCont> valid;
            int skipped = 0;
            for (const hv::XldCont& c : currentContours)
                if (c.size() >= 3)
                    valid.push_back(c);
                else
                    ++skipped;
            if (valid.empty())
                throw std::invalid_argument(
                    "fit_circle_contour_xld: 没有有效轮廓（至少 3 点）");
            const std::vector<hv::CircleFitResult> fits =
                hv::fitCircleContourXld(valid, algo, maxNum, close,
                                        clipEnd, iters, cf);
            std::ostringstream os;
            os << "contour count = " << valid.size() << "\n";
            os << "skipped = " << skipped << "\n";
            for (size_t i = 0; i < fits.size(); ++i)
            {
                const hv::CircleFitResult& f = fits[i];
                os << "fit[" << i << "].row = " << fmt(f.row, 10) << "\n";
                os << "fit[" << i << "].column = " << fmt(f.column, 10)
                   << "\n";
                os << "fit[" << i << "].radius = " << fmt(f.radius, 10)
                   << "\n";
                os << "fit[" << i << "].start_phi = " << fmt(f.startPhi, 10)
                   << "\n";
                os << "fit[" << i << "].end_phi = " << fmt(f.endPhi, 10)
                   << "\n";
                os << "fit[" << i << "].point_order = " << f.pointOrder
                   << "\n";
                std::vector<float> xs, ys;
                const int n = 72;
                const bool neg = f.pointOrder == "negative";
                for (int k = 0; k <= n; ++k)
                {
                    double t = f.startPhi + (f.endPhi - f.startPhi) * k / n;
                    if (neg)
                        t = f.startPhi - (f.endPhi - f.startPhi) * k / n;
                    xs.push_back(float(f.column + f.radius * std::cos(t)));
                    ys.push_back(float(f.row - f.radius * std::sin(t)));
                }
                hv::XldCont c(xs, ys, false);
                out.contours.push_back(std::move(c));
            }
            out.text = os.str();
        }
        else if (op == "fit_ellipse_contour_xld")
        {
            if (currentContours.empty())
                throw std::invalid_argument(
                    "fit_ellipse_contour_xld: 需要轮廓输入");
            const std::string algo =
                parseString(params, "algorithm", "fitzgibbon");
            const int maxNum = parseInt(params, "max_num_points", -1);
            const double close = parseDouble(params, "max_closure_dist", 0.0);
            const int clipEnd = parseInt(params, "clipping_end_points", 0);
            const int voss = parseInt(params, "voss_tab_size", 200);
            const int iters = parseInt(params, "iterations", 3);
            const double cf = parseDouble(params, "clipping_factor", 2.0);
            std::vector<hv::XldCont> valid;
            int skipped = 0;
            for (const hv::XldCont& c : currentContours)
                if (c.size() >= 5)
                    valid.push_back(c);
                else
                    ++skipped;
            if (valid.empty())
                throw std::invalid_argument(
                    "fit_ellipse_contour_xld: 没有有效轮廓（至少 5 点）");
            const std::vector<hv::EllipseFitResult> fits =
                hv::fitEllipseContourXld(valid, algo, maxNum, close,
                                         clipEnd, voss, iters, cf);
            std::ostringstream os;
            os << "contour count = " << valid.size() << "\n";
            os << "skipped = " << skipped << "\n";
            for (size_t i = 0; i < fits.size(); ++i)
            {
                const hv::EllipseFitResult& f = fits[i];
                os << "fit[" << i << "].row = " << fmt(f.row, 10) << "\n";
                os << "fit[" << i << "].column = " << fmt(f.column, 10)
                   << "\n";
                os << "fit[" << i << "].phi = " << fmt(f.phi, 10) << "\n";
                os << "fit[" << i << "].radius1 = " << fmt(f.radius1, 10)
                   << "\n";
                os << "fit[" << i << "].radius2 = " << fmt(f.radius2, 10)
                   << "\n";
                os << "fit[" << i << "].start_phi = " << fmt(f.startPhi, 10)
                   << "\n";
                os << "fit[" << i << "].end_phi = " << fmt(f.endPhi, 10)
                   << "\n";
                os << "fit[" << i << "].point_order = " << f.pointOrder
                   << "\n";
                std::vector<float> xs, ys;
                const int n = 72;
                const bool neg = f.pointOrder == "negative";
                const double cph = std::cos(f.phi), sph = std::sin(f.phi);
                for (int k = 0; k <= n; ++k)
                {
                    double t = f.startPhi + (f.endPhi - f.startPhi) * k / n;
                    if (neg)
                        t = f.startPhi - (f.endPhi - f.startPhi) * k / n;
                    const double u = f.radius1 * std::cos(t);
                    const double v = f.radius2 * std::sin(t);
                    xs.push_back(float(f.column + u * cph - v * sph));
                    ys.push_back(float(f.row - (u * sph + v * cph)));
                }
                hv::XldCont c(xs, ys, false);
                out.contours.push_back(std::move(c));
            }
            out.text = os.str();
        }
        else if (op == "fit_rectangle2_contour_xld")
        {
            if (currentContours.empty())
                throw std::invalid_argument(
                    "fit_rectangle2_contour_xld: 需要轮廓输入");
            const std::string algo = parseString(params, "algorithm", "tukey");
            const int maxNum = parseInt(params, "max_num_points", -1);
            const double close = parseDouble(params, "max_closure_dist", 0.0);
            const int clipEnd = parseInt(params, "clipping_end_points", 0);
            const int iters = parseInt(params, "iterations", 5);
            const double cf = parseDouble(params, "clipping_factor", 2.0);
            std::vector<hv::XldCont> valid;
            int skipped = 0;
            for (const hv::XldCont& c : currentContours)
                if (c.size() >= 4)
                    valid.push_back(c);
                else
                    ++skipped;
            if (valid.empty())
                throw std::invalid_argument(
                    "fit_rectangle2_contour_xld: 没有有效轮廓（至少 4 点）");
            const std::vector<hv::Rectangle2FitResult> fits =
                hv::fitRectangle2ContourXld(valid, algo, maxNum,
                                            close, clipEnd, iters, cf);
            std::ostringstream os;
            os << "contour count = " << valid.size() << "\n";
            os << "skipped = " << skipped << "\n";
            for (size_t i = 0; i < fits.size(); ++i)
            {
                const hv::Rectangle2FitResult& f = fits[i];
                os << "fit[" << i << "].row = " << fmt(f.row, 10) << "\n";
                os << "fit[" << i << "].column = " << fmt(f.column, 10)
                   << "\n";
                os << "fit[" << i << "].phi = " << fmt(f.phi, 10) << "\n";
                os << "fit[" << i << "].length1 = " << fmt(f.length1, 10)
                   << "\n";
                os << "fit[" << i << "].length2 = " << fmt(f.length2, 10)
                   << "\n";
                os << "fit[" << i << "].point_order = " << f.pointOrder
                   << "\n";
                const double cph = std::cos(f.phi), sph = std::sin(f.phi);
                std::vector<float> xs, ys;
                const double us[4] = {f.length1, -f.length1, -f.length1,
                                      f.length1};
                const double vs[4] = {f.length2, f.length2, -f.length2,
                                      -f.length2};
                for (int k = 0; k <= 4; ++k)
                {
                    const double u = us[k % 4], v = vs[k % 4];
                    xs.push_back(float(f.column + u * cph - v * sph));
                    ys.push_back(float(f.row - (u * sph + v * cph)));
                }
                hv::XldCont c(xs, ys, true);
                out.contours.push_back(std::move(c));
            }
            out.text = os.str();
        }
        else if (op == "area_center_xld")
        {
            if (currentContours.empty())
                throw std::invalid_argument("area_center_xld: 需要轮廓输入");
            const std::vector<hv::AreaCenterXldResult> r =
                hv::areaCenterXld(currentContours);
            std::ostringstream os;
            os << "contour count = " << r.size() << "\n";
            for (size_t i = 0; i < r.size(); ++i)
            {
                os << "contour[" << i << "].area = " << fmt(r[i].area, 10)
                   << "\n";
                os << "contour[" << i << "].row = " << fmt(r[i].row, 10)
                   << "\n";
                os << "contour[" << i << "].column = " << fmt(r[i].column, 10)
                   << "\n";
                os << "contour[" << i << "].point_order = " << r[i].pointOrder
                   << "\n";
            }
            out.text = os.str();
        }
        else if (op == "length_xld")
        {
            if (currentContours.empty())
                throw std::invalid_argument("length_xld: 需要轮廓输入");
            const std::vector<double> r = hv::lengthXld(currentContours);
            std::ostringstream os;
            os << "contour count = " << r.size() << "\n";
            for (size_t i = 0; i < r.size(); ++i)
                os << "contour[" << i << "].length = " << fmt(r[i], 10)
                   << "\n";
            out.text = os.str();
        }
        else if (op == "orientation_xld")
        {
            if (currentContours.empty())
                throw std::invalid_argument("orientation_xld: 需要轮廓输入");
            const std::vector<double> r = hv::orientationXld(currentContours);
            std::ostringstream os;
            os << "contour count = " << r.size() << "\n";
            for (size_t i = 0; i < r.size(); ++i)
                os << "contour[" << i << "].phi = " << fmt(r[i], 10) << "\n";
            out.text = os.str();
        }
        else if (op == "smallest_rectangle2_xld")
        {
            if (currentContours.empty())
                throw std::invalid_argument(
                    "smallest_rectangle2_xld: 需要轮廓输入");
            const std::vector<hv::SmallestRectangle2XldResult> r =
                hv::smallestRectangle2Xld(currentContours);
            std::ostringstream os;
            os << "contour count = " << r.size() << "\n";
            for (size_t i = 0; i < r.size(); ++i)
            {
                os << "contour[" << i << "].row = " << fmt(r[i].row, 10)
                   << "\n";
                os << "contour[" << i << "].column = "
                   << fmt(r[i].column, 10) << "\n";
                os << "contour[" << i << "].phi = " << fmt(r[i].phi, 10)
                   << "\n";
                os << "contour[" << i << "].length1 = "
                   << fmt(r[i].length1, 10) << "\n";
                os << "contour[" << i << "].length2 = "
                   << fmt(r[i].length2, 10) << "\n";
            }
            out.text = os.str();
        }
        else if (op == "select_shape_xld")
        {
            if (currentContours.empty())
                throw std::invalid_argument("select_shape_xld: 需要轮廓输入");
            const std::string features =
                parseString(params, "features", "area");
            const std::string oper = parseString(params, "operation", "and");
            const double lo = parseDouble(params, "min", 150.0);
            const double hi = parseDouble(params, "max", 99999.0);
            out.contours = hv::selectShapeXld(currentContours, features, oper,
                                              lo, hi);
            std::ostringstream os;
            os << "contour count = " << currentContours.size() << "\n";
            os << "selected = " << out.contours.size() << "\n";
            os << "features = " << features << "\n";
            os << "range = [" << fmt(lo) << ", " << fmt(hi) << "]\n";
            out.text = os.str();
        }
        else if (runOpXldAccess(op, params, currentContours, out))
        {
        }
        else if (runOpXldShapeFeatures(op, params, currentContours, out))
        {
        }
        else if (op == "convert_image_type")
        {
            const hv::PixelType ty =
                parsePixelType(parseString(params, "type", "byte"));
            hv::Image c = hv::convertImageType(image, ty);
            out.images.push_back(c.plane0().clone());
            out.imageNames.push_back("convert_image_type");
            std::ostringstream os;
            os << "type = " << parseString(params, "type", "byte") << "\n";
            os << imageStatsText(out.images.back(), "out");
            out.text = os.str();
        }
        else if (op == "crop_rectangle1")
        {
            const int r1 = parseInt(params, "row1", 0);
            const int c1 = parseInt(params, "col1", 0);
            const int r2 = parseInt(params, "row2", 255);
            const int c2 = parseInt(params, "col2", 255);
            hv::Image c = hv::cropRectangle1(image, r1, c1, r2, c2);
            out.images.push_back(c.plane0().clone());
            out.imageNames.push_back("crop_rectangle1");
            std::ostringstream os;
            os << "size = " << c.width() << " x " << c.height() << "\n";
            os << "rectangle = (" << r1 << "," << c1 << ")-(" << r2 << ","
               << c2 << ")\n";
            os << imageStatsText(out.images.back(), "out");
            out.text = os.str();
        }
        else if (op == "zoom_image_factor")
        {
            const double sw = parseDouble(params, "scale_w", 0.5);
            const double sh = parseDouble(params, "scale_h", 0.5);
            const std::string interp =
                parseString(params, "interpolation", "nearest_neighbor");
            hv::Image z = hv::zoomImageFactor(image, sw, sh, interp);
            out.images.push_back(z.plane0().clone());
            out.imageNames.push_back("zoom_image_factor");
            std::ostringstream os;
            os << imageStatsText(out.images.back(), "out");
            os << "size = " << z.width() << " x " << z.height() << "\n";
            os << "scale = " << fmt(sw) << ", " << fmt(sh) << "\n";
            os << "interpolation = " << interp << "\n";
            out.text = os.str();
        }
        else if (op == "zoom_image_size")
        {
            const int width = parseInt(params, "width", 512);
            const int height = parseInt(params, "height", 512);
            const std::string interp =
                parseString(params, "interpolation", "constant");
            hv::Image z = hv::zoomImageSize(image, width, height, interp);
            out.images.push_back(z.plane0().clone());
            out.imageNames.push_back("zoom_image_size");
            std::ostringstream os;
            os << imageStatsText(out.images.back(), "out");
            os << "size = " << z.width() << " x " << z.height() << "\n";
            os << "interpolation = " << interp << "\n";
            out.text = os.str();
        }
        else if (op == "affine_trans_image")
        {
            const std::vector<double> m = matrixParam(params, "matrix");
            const std::string interp =
                parseString(params, "interpolation", "constant");
            const bool adapt = parseBool(params, "adapt_image_size", false);
            hv::Image z = hv::affineTransImage(image, m, interp, adapt);
            out.images.push_back(z.plane0().clone());
            out.imageNames.push_back("affine_trans_image");
            std::ostringstream os;
            os << imageStatsText(out.images.back(), "out");
            os << "size = " << z.width() << " x " << z.height() << "\n";
            os << "adapt_image_size = " << (adapt ? 1 : 0) << "\n";
            out.text = os.str();
        }
        else if (op == "affine_trans_image_size")
        {
            const std::vector<double> m = matrixParam(params, "matrix");
            const std::string interp =
                parseString(params, "interpolation", "constant");
            hv::Image z = hv::affineTransImageSize(
                image, m, interp, parseInt(params, "width", 512),
                parseInt(params, "height", 512));
            out.images.push_back(z.plane0().clone());
            out.imageNames.push_back("affine_trans_image_size");
            std::ostringstream os;
            os << imageStatsText(out.images.back(), "out");
            os << "size = " << z.width() << " x " << z.height() << "\n";
            out.text = os.str();
        }
        else if (op == "polar_trans_image_ext")
        {
            const std::string interp =
                parseString(params, "interpolation", "nearest_neighbor");
            hv::Image z = hv::polarTransImageExt(
                image, parseDouble(params, "row", 256.0),
                parseDouble(params, "column", 256.0),
                parseDouble(params, "angle_start", 0.0),
                parseDouble(params, "angle_end", 6.283185307179586),
                parseDouble(params, "radius_start", 0.0),
                parseDouble(params, "radius_end", 100.0),
                parseInt(params, "width", 512),
                parseInt(params, "height", 512), interp);
            out.images.push_back(z.plane0().clone());
            out.imageNames.push_back("polar_trans_image_ext");
            std::ostringstream os;
            os << imageStatsText(out.images.back(), "out");
            os << "size = " << z.width() << " x " << z.height() << "\n";
            out.text = os.str();
        }
        else if (op == "polar_trans_image_inv")
        {
            const std::string interp =
                parseString(params, "interpolation", "nearest_neighbor");
            hv::Image z = hv::polarTransImageInv(
                image, parseDouble(params, "row", 256.0),
                parseDouble(params, "column", 256.0),
                parseDouble(params, "angle_start", 0.0),
                parseDouble(params, "angle_end", 6.283185307179586),
                parseDouble(params, "radius_start", 0.0),
                parseDouble(params, "radius_end", 100.0),
                parseInt(params, "width", 512),
                parseInt(params, "height", 512), interp);
            out.images.push_back(z.plane0().clone());
            out.imageNames.push_back("polar_trans_image_inv");
            std::ostringstream os;
            os << imageStatsText(out.images.back(), "out");
            os << "size = " << z.width() << " x " << z.height() << "\n";
            out.text = os.str();
        }
        else if (op == "projective_trans_image")
        {
            const std::vector<double> m = parseCsvDoubles(
                parseString(params, "matrix", "1,0,0,0,1,0,0,0,1"),
                "matrix");
            const std::string interp =
                parseString(params, "interpolation", "bilinear");
            const bool adapt =
                parseBool(params, "adapt_image_size", false);
            const bool transformDomain =
                parseBool(params, "transform_domain", false);
            hv::Image z = hv::projectiveTransImage(
                image, m, interp, adapt, transformDomain);
            out.images.push_back(z.plane0().clone());
            out.imageNames.push_back("projective_trans_image");
            std::ostringstream os;
            os << imageStatsText(out.images.back(), "out");
            os << "size = " << z.width() << " x " << z.height() << "\n";
            os << "adapt_image_size = " << (adapt ? 1 : 0) << "\n";
            out.text = os.str();
        }
        else if (op == "projective_trans_image_size")
        {
            const std::vector<double> m = parseCsvDoubles(
                parseString(params, "matrix", "1,0,0,0,1,0,0,0,1"),
                "matrix");
            const std::string interp =
                parseString(params, "interpolation", "bilinear");
            const bool transformDomain =
                parseBool(params, "transform_domain", false);
            hv::Image z = hv::projectiveTransImageSize(
                image, m, interp, parseInt(params, "width", 512),
                parseInt(params, "height", 512), transformDomain);
            out.images.push_back(z.plane0().clone());
            out.imageNames.push_back("projective_trans_image_size");
            std::ostringstream os;
            os << imageStatsText(out.images.back(), "out");
            os << "size = " << z.width() << " x " << z.height() << "\n";
            out.text = os.str();
        }
        else if (op == "rotate_image")
        {
            const double phi = parseDouble(params, "phi", 90.0);
            const std::string interp =
                parseString(params, "interpolation", "constant");
            hv::Image z = hv::rotateImage(image, phi, interp);
            out.images.push_back(z.plane0().clone());
            out.imageNames.push_back("rotate_image");
            std::ostringstream os;
            os << imageStatsText(out.images.back(), "out");
            os << "size = " << z.width() << " x " << z.height() << "\n";
            os << "phi = " << fmt(phi) << "\n";
            os << "interpolation = " << interp << "\n";
            out.text = os.str();
        }
        else if (op == "gray_tophat" || op == "gray_bothat")
        {
            const std::string secondPath =
                parseString(params, "second_file", "");
            hv::Image seImg;
            if (secondPath.empty())
                seImg = hv::Image::create(hv::PixelType::Byte, 3, 3, true);
            else
            {
                cv::Mat m;
                std::string err;
                if (!vision::loadGray(secondPath, m, err))
                    throw std::runtime_error("second_file: " + err);
                seImg = hv::Image::fromMat(m);
            }
            if (image.type() == hv::PixelType::Float)
                seImg = seImg.convert(hv::PixelType::Float);
            else if (image.type() == hv::PixelType::Byte)
                seImg = seImg.convert(hv::PixelType::Byte);
            else
                throw std::invalid_argument(
                    "gray_tophat/bothat: image must be byte/real");
            hv::GraySe se;
            se.values = seImg;
            se.domain = hv::Region::rectangle(
                0, 0, seImg.height() - 1, seImg.width() - 1);
            se.anchorRow = seImg.height() / 2;
            se.anchorCol = seImg.width() / 2;
            if (op == "gray_tophat")
                out.images.push_back(hv::grayTophat(image, se).plane0().clone());
            else
                out.images.push_back(hv::grayBothat(image, se).plane0().clone());
            out.imageNames.push_back(op);
            out.text = imageStatsText(out.images.back(), "out");
        }
        else if (op == "midrange_image")
        {
            out.images.push_back(
                hv::midrangeImage(image, region,
                                  parseString(params, "margin", "mirrored"))
                    .plane0()
                    .clone());
            out.imageNames.push_back("midrange_image");
            out.text = imageStatsText(out.images.back(), "out");
        }
        else if (op == "trimmed_mean")
        {
            out.images.push_back(
                hv::trimmedMean(image, region, parseInt(params, "number", 5),
                                parseString(params, "margin", "mirrored"))
                    .plane0()
                    .clone());
            out.imageNames.push_back("trimmed_mean");
            out.text = imageStatsText(out.images.back(), "out");
        }
        else if (op == "rank_image" || op == "dual_rank" ||
                 op == "monotony")
        {
            hv::Image result;
            if (op == "monotony")
                result = hv::monotony(image);
            else if (op == "dual_rank")
                result = hv::dualRank(
                    image, parseString(params, "mask_type", "square"),
                    parseInt(params, "radius", 1),
                    parseInt(params, "mode_percent", 10),
                    parseString(params, "margin", "mirrored"));
            else
                result = hv::rankImage(
                    image, region, parseInt(params, "rank", 5),
                    parseString(params, "margin", "mirrored"));
            out.images.push_back(result.plane0().clone());
            out.imageNames.push_back(id);
            out.text = imageStatsText(out.images.back(), "out");
        }
        else if (op == "char_threshold" || op == "bin_threshold" ||
                 op == "histo_2dim" || op == "read_gray_se")
        {
            if (op == "read_gray_se")
            {
                const std::string fn = parseString(params, "file_name", "");
                hv::GraySe se;
                if (fn.empty())
                {
                    se.values = hv::Image::create(hv::PixelType::Byte, 3, 3,
                                                  true);
                    se.domain = hv::Region::rectangle(0, 0, 2, 2);
                    se.anchorRow = 1;
                    se.anchorCol = 1;
                }
                else
                    se = hv::readGraySe(fn);
                out.images.push_back(se.values.plane0().clone());
                out.imageNames.push_back("read_gray_se");
                out.regions.push_back(se.domain);
                std::ostringstream os;
                os << imageStatsText(out.images.back(), "out");
                os << "size = " << se.values.width() << " x "
                   << se.values.height() << "\n";
                os << "domain area = " << se.domain.area() << "\n";
                out.text = os.str();
            }
            else if (op == "histo_2dim")
            {
                const std::string sp = parseString(params, "second_file", "");
                hv::Image rowImg = image;
                if (!sp.empty())
                {
                    cv::Mat m;
                    std::string err;
                    if (!vision::loadGray(sp, m, err))
                        throw std::runtime_error("second_file: " + err);
                    rowImg = hv::Image::fromMat(m);
                }
                out.images.push_back(
                    hv::histo2dim(image, rowImg, region).plane0().clone());
                out.imageNames.push_back("histo_2dim");
                out.text = imageStatsText(out.images.back(), "out");
            }
            else if (op == "bin_threshold")
            {
                out.regions.push_back(hv::binThreshold(image));
                out.text = regionStatsText(out.regions, image);
            }
            else
            {
                const hv::CharThresholdResult r = hv::charThreshold(
                    image, region, parseDouble(params, "sigma", 2.0),
                    parseDouble(params, "percent", 95.0));
                out.regions.push_back(r.region);
                std::ostringstream os;
                os << regionStatsText(out.regions, image)
                   << "threshold = " << r.threshold << "\n";
                out.text = os.str();
            }
        }
        else if (op == "histo_to_thresh" || op == "info_smooth" ||
                 op == "gen_lowpass" || op == "gen_highpass")
        {
            if (op == "gen_lowpass" || op == "gen_highpass")
            {
                const double freq = parseDouble(params, "frequency", 0.1);
                const std::string norm =
                    parseString(params, "norm", "none");
                const std::string mode =
                    parseString(params, "mode", "dc_center");
                const int gw = parseInt(params, "width", 512);
                const int gh = parseInt(params, "height", 512);
                hv::Image g = op == "gen_lowpass"
                                  ? hv::genLowpass(freq, norm, mode, gw, gh)
                                  : hv::genHighpass(freq, norm, mode, gw, gh);
                out.images.push_back(g.plane0().clone());
                out.imageNames.push_back(id);
                out.text = imageStatsText(out.images.back(), "out");
            }
            else if (op == "info_smooth")
            {
            const hv::InfoSmoothResult r = hv::infoSmooth(
                parseString(params, "filter", "deriche2"),
                parseDouble(params, "alpha", 0.5));
            std::ostringstream os;
            os << "size = " << r.size << "\ncoeffs = [";
            for (size_t i = 0; i < r.coeffs.size(); ++i)
            {
                if (i) os << ", ";
                os << r.coeffs[i];
            }
            os << "]\n";
            out.text = os.str();
                    }
            else
            {
            const std::string hs = parseString(params, "histogram", "");
            std::vector<double> hist;
            if (hs.empty())
            {
                if (image.type() != hv::PixelType::Byte)
                    throw std::invalid_argument(
                        "histo_to_thresh: empty histogram requires byte image");
                hist.assign(256, 0.0);
                const uint8_t* p0 = image.plane0().ptr<uint8_t>(0);
                for (size_t i = 0; i < image.pixelCount(); ++i)
                    hist[size_t(p0[i])] += 1.0;
            }
            else
                hist = parseCsvDoubles(hs, "histogram");
            const hv::HistoToThreshResult r = hv::histoToThresh(
                hist, parseDouble(params, "sigma", 2.0));
            std::ostringstream os;
            os << "min_threshold = [";
            for (size_t i = 0; i < r.minThresholds.size(); ++i)
            {
                if (i) os << ", ";
                os << r.minThresholds[i];
            }
            os << "]\nmax_threshold = [";
            for (size_t i = 0; i < r.maxThresholds.size(); ++i)
            {
                if (i) os << ", ";
                os << r.maxThresholds[i];
            }
            os << "]\n";
            out.text = os.str();
                    }
        }
        else if (op == "crop_domain" || op == "reduce_domain" ||
                 op == "expand_domain_gray" || op == "paint_gray" ||
                 op == "overpaint_gray")
        {
            if (op == "paint_gray" || op == "overpaint_gray")
            {
                const std::string sp = parseString(params, "second_file", "");
                hv::Image src = image;
                if (!sp.empty())
                {
                    cv::Mat m;
                    std::string err;
                    if (!vision::loadGray(sp, m, err))
                        throw std::runtime_error("second_file: " + err);
                    src = hv::Image::fromMat(m);
                }
                out.images.push_back(
                    hv::paintGray(src, image, region).plane0().clone());
                out.imageNames.push_back(id);
                out.text = imageStatsText(out.images.back(), "out");
            }
            else if (op == "expand_domain_gray")
            {
                hv::Region outDom;
                hv::Image expanded = hv::expandDomainGray(
                    image, region, parseInt(params, "expansion_range", 2),
                    &outDom);
                out.images.push_back(expanded.plane0().clone());
                out.imageNames.push_back("expand_domain_gray");
                out.regions.push_back(outDom);
                std::ostringstream os;
                os << imageStatsText(out.images.back(), "out");
                os << "size = " << expanded.width() << " x "
                   << expanded.height() << "\n";
                os << "domain area = " << outDom.area() << "\n";
                out.text = os.str();
            }
            else
            {
                hv::Region dom = region.clipped(image.width(), image.height());
                hv::ImageTuple t = hv::ImageTuple::fromImage(image, true);
                t.setDomain(dom);
                if (op == "crop_domain")
                {
                    hv::ImageTuple c = hv::cropDomain(t);
                    out.images.push_back(c.channel(0).plane0().clone());
                    out.imageNames.push_back("crop_domain");
                    out.regions.push_back(c.domain());
                    std::ostringstream os;
                    os << imageStatsText(out.images.back(), "out");
                    os << "size = " << c.width() << " x " << c.height()
                       << "\n";
                    os << "domain area = " << c.domain().area() << "\n";
                    out.text = os.str();
                }
                else
                {
                    hv::ImageTuple r = hv::reduceDomain(t, dom);
                    out.images.push_back(r.channel(0).plane0().clone());
                    out.imageNames.push_back("reduce_domain");
                    out.regions.push_back(r.domain());
                    std::ostringstream os;
                    os << imageStatsText(out.images.back(), "out");
                    os << "size = " << r.width() << " x " << r.height()
                       << "\n";
                    os << "domain area = " << r.domain().area() << "\n";
                    out.text = os.str();
                }
            }
        }
        else if (op == "mean_image")
        {
            const int mw = parseInt(params, "mask_width", 5);
            const int mh = parseInt(params, "mask_height", 5);
            hv::Image m = hv::meanImage(image, mw, mh);
            out.images.push_back(m.plane0().clone());
            out.imageNames.push_back("mean_image");
            out.text = imageStatsText(out.images.back(), "out");
        }
        else if (op == "gen_rectangle1")
        {
            out.regions.push_back(hv::genRectangle1(
                parseInt(params, "row1", 10), parseInt(params, "col1", 20),
                parseInt(params, "row2", 40), parseInt(params, "col2", 60)));
            out.text = regionStatsText(out.regions, image);
        }
        else if (op == "gen_rectangle2")
        {
            out.regions.push_back(hv::genRectangle2(
                parseDouble(params, "row", 100.0),
                parseDouble(params, "col", 100.0),
                parseDouble(params, "phi", 0.35),
                parseDouble(params, "len1", 30.0),
                parseDouble(params, "len2", 12.0)));
            out.text = regionStatsText(out.regions, image);
        }
        else if (op == "gen_circle")
        {
            out.regions.push_back(hv::genCircle(
                parseDouble(params, "row", 50.0),
                parseDouble(params, "col", 60.0),
                parseDouble(params, "radius", 15.0)));
            out.text = regionStatsText(out.regions, image);
        }
        else if (op == "gen_region_points" || op == "gen_region_polygon" ||
                 op == "gen_region_polygon_filled")
        {
            const std::vector<double> rows =
                parseList(params, "rows", "10,20,30,40");
            const std::vector<double> cols =
                parseList(params, "cols", "15,15,45,45");
            if (rows.size() != cols.size())
                throw std::invalid_argument("invalid argument");
            if (op == "gen_region_points")
                out.regions.push_back(hv::genRegionPoints(rows, cols));
            else if (op == "gen_region_polygon")
                out.regions.push_back(hv::genRegionPolygon(rows, cols));
            else
                out.regions.push_back(hv::genRegionPolygonFilled(rows, cols));
            out.text = regionStatsText(out.regions, image);
        }
        else if (op == "region_to_bin")
        {
            const int fg = parseInt(params, "foreground_gray", 255);
            const int bg = parseInt(params, "background_gray", 0);
            const int w = parseInt(params, "width", 512);
            const int h = parseInt(params, "height", 512);
            hv::Image bin = hv::regionToBin(region, fg, bg, w, h);
            out.images.push_back(bin.plane0().clone());
            out.imageNames.push_back("region_to_bin");
            std::ostringstream os;
            os << "size = " << w << " x " << h << "\n";
            os << "foreground_gray = " << fg << "\n";
            os << "background_gray = " << bg << "\n";
            os << imageStatsText(out.images.back(), "out");
            out.text = os.str();
        }
        else if (op == "erosion1" || op == "dilation1" || op == "erosion2" ||
                 op == "dilation2" || op == "minkowski_add1" ||
                 op == "minkowski_sub1" || op == "minkowski_add2" ||
                 op == "minkowski_sub2" || op == "opening" ||
                 op == "closing" || op == "top_hat" || op == "bottom_hat")
        {
            const std::string seType =
                parseString(params, "struct_element", "square");
            const int seW = parseInt(params, "width", 3);
            const int seH = parseInt(params, "height", 3);
            const int seR = parseInt(params, "radius", 1);
            const hv::Region se = makeStructElement(seType, seW, seH, seR);
            if (op == "erosion1")
                out.regions.push_back(hv::erosion1(
                    region, se, parseInt(params, "iterations", 1)));
            else if (op == "dilation1")
                out.regions.push_back(hv::dilation1(
                    region, se, parseInt(params, "iterations", 1)));
            else if (op == "erosion2")
                out.regions.push_back(hv::erosion2(
                    region, se, parseInt(params, "row", 0),
                    parseInt(params, "col", 0),
                    parseInt(params, "iterations", 1)));
            else if (op == "dilation2")
                out.regions.push_back(hv::dilation2(
                    region, se, parseInt(params, "row", 0),
                    parseInt(params, "col", 0),
                    parseInt(params, "iterations", 1)));
            else if (op == "minkowski_add1")
                out.regions.push_back(hv::minkowskiAdd1(
                    region, se, parseInt(params, "iterations", 1)));
            else if (op == "minkowski_sub1")
                out.regions.push_back(hv::minkowskiSub1(
                    region, se, parseInt(params, "iterations", 1)));
            else if (op == "minkowski_add2")
                out.regions.push_back(hv::minkowskiAdd2(
                    region, se, parseInt(params, "row", 0),
                    parseInt(params, "col", 0),
                    parseInt(params, "iterations", 1)));
            else if (op == "minkowski_sub2")
                out.regions.push_back(hv::minkowskiSub2(
                    region, se, parseInt(params, "row", 0),
                    parseInt(params, "col", 0),
                    parseInt(params, "iterations", 1)));
            else if (op == "opening")
                out.regions.push_back(hv::opening(region, se));
            else if (op == "closing")
                out.regions.push_back(hv::closing(region, se));
            else if (op == "top_hat")
                out.regions.push_back(hv::topHat(region, se));
            else
                out.regions.push_back(hv::bottomHat(region, se));
            out.text = regionStatsText(out.regions, image);
        }
        else if (op == "hit_or_miss")
        {
            const hv::Region se1 = makeStructElement(
                "rectangle", parseInt(params, "se1_width", 1),
                parseInt(params, "se1_height", 1), 1);
            const hv::Region se2 = makeStructElement(
                "rectangle", parseInt(params, "se2_width", 3),
                parseInt(params, "se2_height", 3), 1);
            out.regions.push_back(hv::hitOrMiss(
                region, se1, se2, parseInt(params, "row", 1),
                parseInt(params, "column", 1)));
            out.text = regionStatsText(out.regions, image);
        }
        else if (op == "fast_threshold")
        {
            out.regions.push_back(hv::fastThreshold(
                image, parseDouble(params, "min_gray", 128.0),
                parseDouble(params, "max_gray", 255.0),
                parseInt(params, "min_size", 20)));
            out.text = regionStatsText(out.regions, image);
        }
        else if (op == "hysteresis_threshold")
        {
            out.regions.push_back(hv::hysteresisThreshold(
                image, parseDouble(params, "low", 30.0),
                parseDouble(params, "high", 60.0),
                parseInt(params, "max_length", 10)));
            out.text = regionStatsText(out.regions, image);
        }
        else if (op == "auto_threshold")
        {
            out.regions = hv::autoThreshold(
                image, parseDouble(params, "sigma", 2.0));
            out.text = regionStatsText(out.regions, image);
        }
        else if (op == "dilation_circle" || op == "opening_circle" ||
                 op == "closing_circle")
        {
            const double radius = parseDouble(params, "radius", 3.5);
            match::regionMorph::Options opt;
            const match::regionMorph::Region in = hv::toRegionMorph(region);
            match::regionMorph::Region res;
            if (op == "dilation_circle")
                res = match::regionMorph::DilationCircle(in, radius, opt);
            else if (op == "opening_circle")
                res = match::regionMorph::OpeningCircle(in, radius, opt);
            else
                res = match::regionMorph::ClosingCircle(in, radius, opt);
            out.regions.push_back(hv::fromRegionMorph(res));
            std::ostringstream os;
            os << regionStatsText(out.regions, image);
            os << "radius = " << fmt(radius) << "\n";
            out.text = os.str();
        }
        else if (op == "gray_opening" || op == "gray_closing" ||
                 op == "gray_erosion" || op == "gray_dilation")
        {
            const int w = parseInt(params, "width", 5);
            const int h = parseInt(params, "height", 5);
            const hv::GraySe se = opsFlatDiscSe(w, h);
            hv::Image g;
            if (op == "gray_opening")
                g = hv::grayOpening(image, se);
            else if (op == "gray_closing")
                g = hv::grayClosing(image, se);
            else if (op == "gray_erosion")
                g = hv::grayErosion(image, se);
            else
                g = hv::grayDilation(image, se);
            out.images.push_back(g.plane0().clone());
            out.imageNames.push_back(id);
            out.text = imageStatsText(out.images.back(), "out");
        }
        else if (op == "gray_opening_rect" || op == "gray_erosion_rect" ||
                 op == "gray_dilation_rect" || op == "gray_closing_rect" ||
                 op == "gray_opening_shape" || op == "gray_erosion_shape" ||
                 op == "gray_dilation_shape" || op == "gray_closing_shape")
        {
            const int mh = parseInt(params, "mask_height", 5);
            const int mw = parseInt(params, "mask_width", 7);
            hv::Image g;
            if (op == "gray_erosion_shape" || op == "gray_dilation_shape" ||
                op == "gray_opening_shape" || op == "gray_closing_shape")
            {
                const std::string shape =
                    parseString(params, "mask_shape", "octagon");
                if (op == "gray_opening_shape")
                    g = hv::grayOpeningShape(image, mh, mw, shape);
                else if (op == "gray_erosion_shape")
                    g = hv::grayErosionShape(image, mh, mw, shape);
                else if (op == "gray_dilation_shape")
                    g = hv::grayDilationShape(image, mh, mw, shape);
                else
                    g = hv::grayClosingShape(image, mh, mw, shape);
            }
            else if (op == "gray_opening_rect")
                g = hv::grayOpeningRect(image, mh, mw);
            else if (op == "gray_erosion_rect")
                g = hv::grayErosionRect(image, mh, mw);
            else if (op == "gray_dilation_rect")
                g = hv::grayDilationRect(image, mh, mw);
            else
                g = hv::grayClosingRect(image, mh, mw);
            out.images.push_back(g.plane0().clone());
            out.imageNames.push_back(id);
            out.text = imageStatsText(out.images.back(), "out");
        }
        else if (op == "dyn_threshold")
        {
            const double offset = parseDouble(params, "offset", 10.0);
            const std::string ld =
                parseString(params, "light_dark", "light");
            const int mw = parseInt(params, "mean_width", 5);
            const int mh = parseInt(params, "mean_height", 5);
            const hv::Image mean = hv::meanImage(image, mw, mh);
            out.regions.push_back(hv::dynThreshold(image, mean, offset, ld));
            std::ostringstream os;
            os << regionStatsText(out.regions, image);
            os << "offset = " << fmt(offset) << "\n";
            os << "light_dark = " << ld << "\n";
            out.text = os.str();
        }
        else if (op == "binary_threshold")
        {
            const std::string method =
                parseString(params, "method", "max_separability");
            const std::string ld = parseString(params, "light_dark", "light");
            const hv::BinaryThresholdResult bt =
                hv::binaryThreshold(image, method, ld);
            out.regions.push_back(bt.region);
            std::ostringstream os;
            os << regionStatsText(out.regions, image);
            os << "method = " << method << "\n";
            os << "light_dark = " << ld << "\n";
            os << "used_threshold = " << bt.usedThreshold << "\n";
            out.text = os.str();
        }
        else if (op == "smallest_rectangle1")
        {
            const hv::Rect1Params p = hv::smallestRectangle1(region);
            std::ostringstream os;
            os << "row1 = " << p.row1 << "\n"
               << "column1 = " << p.col1 << "\n"
               << "row2 = " << p.row2 << "\n"
               << "column2 = " << p.col2 << "\n";
            out.text = os.str();
        }
        else if (op == "smallest_rectangle2")
        {
            const hv::Rect2Params p = hv::smallestRectangle(region);
            std::ostringstream os;
            os << "row = " << fmt(p.row, 10) << "\n"
               << "column = " << fmt(p.col, 10) << "\n"
               << "phi = " << fmt(p.phi, 10) << "\n"
               << "length1 = " << fmt(p.len1, 10) << "\n"
               << "length2 = " << fmt(p.len2, 10) << "\n";
            out.text = os.str();
        }
        else if (op == "smallest_circle")
        {
            const hv::CircleParams p = hv::smallestCircle(region);
            std::ostringstream os;
            os << "row = " << fmt(p.row, 10) << "\n"
               << "column = " << fmt(p.col, 10) << "\n"
               << "radius = " << fmt(p.radius, 10) << "\n";
            out.text = os.str();
        }
        else if (op == "area_center")
        {
            const hv::AreaInfo a = hv::areaCenter(region);
            std::ostringstream os;
            os << "area = " << a.area << "\n"
               << "row = " << fmt(a.row, 10) << "\n"
               << "column = " << fmt(a.col, 10) << "\n";
            out.text = os.str();
        }
        else if (op == "create_metrology_model")
        {
            hv::MetrologyModelStore& store = hv::MetrologyModelStore::instance();
            const int handle = store.create();
            std::ostringstream os;
            os << "handle = " << handle << "\n";
            os << "image_size = " << store.get(handle)->imageWidth() << " x "
               << store.get(handle)->imageHeight() << "\n";
            out.text = os.str();
        }
        else if (op == "set_metrology_model_image_size")
        {
            hv::MetrologyModel* m = metrologyModel(params);
            const int w = parseInt(params, "width", 0) > 0
                              ? parseInt(params, "width", 0)
                              : image.width();
            const int h = parseInt(params, "height", 0) > 0
                              ? parseInt(params, "height", 0)
                              : image.height();
            m->setImageSize(w, h);
            std::ostringstream os;
            os << "image_size = " << m->imageWidth() << " x "
               << m->imageHeight() << "\n";
            out.text = os.str();
        }
        else if (op == "add_metrology_object_circle_measure" ||
                 op == "add_metrology_object_ellipse_measure" ||
                 op == "add_metrology_object_line_measure" ||
                 op == "add_metrology_object_rectangle2_measure" ||
                 op == "add_metrology_object_generic")
        {
            hv::MetrologyModel* m = metrologyModel(params);
            hv::MetrologyShape shape = hv::MetrologyShape::Circle;
            std::vector<double> sp;
            if (op == "add_metrology_object_circle_measure")
            {
                shape = hv::MetrologyShape::Circle;
                sp = {parseDouble(params, "row", 48.0),
                      parseDouble(params, "col", 48.0),
                      parseDouble(params, "radius", 20.0)};
            }
            else if (op == "add_metrology_object_ellipse_measure")
            {
                shape = hv::MetrologyShape::Ellipse;
                sp = {parseDouble(params, "row", 48.0),
                      parseDouble(params, "col", 48.0),
                      parseDouble(params, "phi", 0.3),
                      parseDouble(params, "radius1", 24.0),
                      parseDouble(params, "radius2", 14.0)};
            }
            else if (op == "add_metrology_object_line_measure")
            {
                shape = hv::MetrologyShape::Line;
                sp = {parseDouble(params, "row_begin", 20.0),
                      parseDouble(params, "col_begin", 20.0),
                      parseDouble(params, "row_end", 70.0),
                      parseDouble(params, "col_end", 70.0)};
            }
            else if (op == "add_metrology_object_rectangle2_measure")
            {
                shape = hv::MetrologyShape::Rectangle2;
                sp = {parseDouble(params, "row", 48.0),
                      parseDouble(params, "col", 48.0),
                      parseDouble(params, "phi", 0.3),
                      parseDouble(params, "length1", 28.0),
                      parseDouble(params, "length2", 18.0)};
            }
            else
            {
                shape = hv::parseMetrologyShape(
                    parseString(params, "shape", "circle"));
                sp = parseList(params, "shape_param", "48,48,28");
            }

            hv::MetrologyObjectParams gp;
            fillMetrologyParams(gp, params);
            const int index =
                m->addObject(shape, sp, gp.measureLength1, gp.measureLength2,
                             gp.measureSigma, gp.measureThreshold, gp);
            const hv::MetrologyObject& obj = m->object(index);
            std::ostringstream os;
            os << "handle = " << (parseInt(params, "handle", 0) > 0
                                      ? parseInt(params, "handle", 0)
                                      : hv::MetrologyModelStore::instance().current())
               << "\n";
            os << "index = " << index << "\n";
            os << "shape = " << hv::metrologyShapeName(shape) << "\n";
            os << "object_count = " << m->objectCount() << "\n";
            os << "measure_regions = " << obj.measureRegionCount() << "\n";
            out.text = os.str();
        }
        else if (op == "apply_metrology_model")
        {
            hv::MetrologyModel* m = metrologyModel(params);
            m->apply(image);
            std::ostringstream os;
            os << "objects = " << m->objectCount() << "\n";
            for (int i = 0; i < m->objectCount(); ++i)
            {
                const hv::MetrologyObject& obj = m->object(i);
                os << "object[" << i << "] shape = "
                   << hv::metrologyShapeName(obj.shape())
                   << " measures = " << obj.measureRegionCount()
                   << " results = " << obj.results().size() << "\n";
                for (size_t k = 0; k < obj.results().size(); ++k)
                {
                    const hv::MetrologyResult& r = obj.results()[k];
                    os << "  result[" << k << "] score = " << fmt(r.score, 6)
                       << " used_edges = " << r.usedEdges.size() << " params =";
                    for (int q = 0; q < r.paramCount; ++q)
                        os << " " << fmt(r.params[q], 10);
                    os << "\n";
                }
            }
            out.text = os.str();
        }
        else if (op == "get_metrology_object_result")
        {
            hv::MetrologyModel* m = metrologyModel(params);
            const std::vector<int> indices =
                parseIndexSpec(parseString(params, "index", "all"));
            const std::vector<int> instances =
                parseIndexSpec(parseString(params, "instance", "all"));
            const std::string type =
                lower(parseString(params, "result_type", "all_param"));
            const std::string field =
                lower(parseString(params, "parameter", "row"));
            std::ostringstream os;

            std::vector<int> ids = indices;
            if (ids.size() == 1 && ids[0] == -1)
            {
                ids.clear();
                for (int i = 0; i < m->objectCount(); ++i)
                    ids.push_back(i);
            }
            os << "queried_objects = " << ids.size() << "\n";
            for (const int i : ids)
            {
                if (i < 0 || i >= m->objectCount())
                    throw std::invalid_argument("metrology index out of range: " +
                                                std::to_string(i));
                const hv::MetrologyObject& obj = m->object(i);
                std::vector<int> ins = instances;
                if (ins.size() == 1 && ins[0] == -1)
                {
                    ins.clear();
                    for (size_t k = 0; k < obj.results().size(); ++k)
                        ins.push_back(int(k));
                }
                for (const int k : ins)
                {
                    if (k < 0 || k >= int(obj.results().size()))
                        throw std::invalid_argument(
                            "metrology instance out of range: " +
                            std::to_string(k));
                    const hv::MetrologyResult& r = obj.results()[size_t(k)];
                    if (type == "score")
                        os << "result[" << i << "][" << k
                           << "].score = " << fmt(r.score, 10) << "\n";
                    else if (type == "used_edges")
                    {
                        for (size_t q = 0; q < r.usedEdges.size(); ++q)
                        {
                            const hv::MetrologyEdge& e = r.usedEdges[q];
                            double v = e.row;
                            if (field == "column")
                                v = e.column;
                            else if (field == "amplitude")
                                v = e.amplitude;
                            os << "result[" << i << "][" << k << "]." << field
                               << "[" << q << "] = " << fmt(v, 10) << "\n";
                        }
                    }
                    else if (type == "all_param")
                    {
                        const std::vector<std::string> names =
                            hv::metrologyResultNames(obj.shape());
                        for (int q = 0; q < r.paramCount && q < int(names.size());
                             ++q)
                            os << "result[" << i << "][" << k << "]."
                               << names[size_t(q)] << " = "
                               << fmt(r.params[size_t(q)], 12) << "\n";
                        os << "result[" << i << "][" << k
                           << "].score = " << fmt(r.score, 10) << "\n";
                    }
                    else
                        throw std::invalid_argument(
                            "metrology");
                }
            }
            out.text = os.str();
        }
        else if (op == "get_metrology_object_result_contour")
        {
            hv::MetrologyModel* m = metrologyModel(params);
            const std::vector<int> indices =
                parseIndexSpec(parseString(params, "index", "all"));
            const std::vector<int> instances =
                parseIndexSpec(parseString(params, "instance", "all"));
            const double resolution = parseDouble(params, "resolution", 1.5);
            std::ostringstream os;
            std::vector<int> ids = indices;
            if (ids.size() == 1 && ids[0] == -1)
            {
                ids.clear();
                for (int i = 0; i < m->objectCount(); ++i)
                    ids.push_back(i);
            }
            os << "contour_objects = " << ids.size() << "\n";
            for (const int i : ids)
            {
                if (i < 0 || i >= m->objectCount())
                    throw std::invalid_argument("metrology index out of range: " +
                                                std::to_string(i));
                const hv::MetrologyObject& obj = m->object(i);
                std::vector<int> ins = instances;
                if (ins.size() == 1 && ins[0] == -1)
                {
                    ins.clear();
                    for (size_t k = 0; k < obj.results().size(); ++k)
                        ins.push_back(int(k));
                }
                for (const int k : ins)
                {
                    if (k < 0 || k >= int(obj.results().size()))
                        throw std::invalid_argument(
                            "metrology instance out of range: " +
                            std::to_string(k));
                    const std::vector<hv::XldCont> cs =
                        obj.resultContours(k, resolution);
                    for (const hv::XldCont& c : cs)
                        out.contours.push_back(c);
                    os << "contour[" << i << "][" << k
                       << "] points = " << (cs.empty() ? 0 : cs[0].size())
                       << "\n";
                }
            }
            out.text = os.str();
        }
        else if (op == "gen_measure_rectangle2")
        {
            const double row = parseDouble(params, "row", 50.0);
            const double col = parseDouble(params, "col", 100.0);
            const double phi = parseDouble(params, "phi", 0.0);
            const double len1 = parseDouble(params, "length1", 30.0);
            const double len2 = parseDouble(params, "length2", 5.0);
            int width = parseInt(params, "width", 0);
            int height = parseInt(params, "height", 0);
            if (width <= 0)
                width = image.width();
            if (height <= 0)
                height = image.height();
            const hv::MetrologyInterpolation interp =
                parseInterpolation(parseString(params, "interpolation",
                                               "bilinear"));
            const int h =
                hv::genMeasureRectangle2(row, col, phi, len1, len2, width,
                                         height, interp);
            std::ostringstream os;
            os << "handle = " << h << "\n";
            os << "row = " << fmt(row, 10) << "\n";
            os << "column = " << fmt(col, 10) << "\n";
            os << "phi = " << fmt(phi, 10) << "\n";
            os << "length1 = " << fmt(len1, 10) << "\n";
            os << "length2 = " << fmt(len2, 10) << "\n";
            os << "width = " << width << "\n";
            os << "height = " << height << "\n";
            out.text = os.str();

            // 仅用于显示：测量矩形四角。
            const double ur = -std::sin(phi), uc = std::cos(phi);
            const double vr = std::cos(phi), vc = std::sin(phi);
            std::vector<float> xs, ys;
            const int signs[5][2] = {{1, 1}, {1, -1}, {-1, -1}, {-1, 1}, {1, 1}};
            for (const auto& sg : signs)
            {
                const double rr = row + sg[0] * len1 * ur + sg[1] * len2 * vr;
                const double cc = col + sg[0] * len1 * uc + sg[1] * len2 * vc;
                xs.push_back(float(cc));
                ys.push_back(float(rr));
            }
            hv::XldCont c(xs, ys, true);
            out.contours.push_back(std::move(c));
        }
        else if (op == "measure_pos")
        {
            const int handle = measureHandle(params);
            const double sigma = parseDouble(params, "sigma", 1.0);
            const double threshold = parseDouble(params, "threshold", 30.0);
            const std::string tr = lower(parseString(params, "transition", "all"));
            hv::MetrologyTransition transition = hv::MetrologyTransition::All;
            if (tr == "positive")
                transition = hv::MetrologyTransition::Positive;
            else if (tr == "negative")
                transition = hv::MetrologyTransition::Negative;
            else if (tr != "all")
                throw std::invalid_argument("invalid transition: " + tr);
            const std::string sel = lower(parseString(params, "select", "all"));
            hv::MetrologySelect select = hv::MetrologySelect::All;
            if (sel == "first")
                select = hv::MetrologySelect::First;
            else if (sel == "last")
                select = hv::MetrologySelect::Last;
            else if (sel != "all")
                throw std::invalid_argument("invalid select: " + sel);

            const hv::MeasurePosResult r =
                hv::measurePos(image, handle, sigma, threshold, transition,
                               select);
            std::ostringstream os;
            os << "edges = " << r.edges.size() << "\n";
            os << "distances = " << r.distance.size() << "\n";
            for (size_t i = 0; i < r.edges.size(); ++i)
            {
                os << "edge[" << i << "].row = " << fmt(r.edges[i].row, 10)
                   << "\n";
                os << "edge[" << i << "].column = "
                   << fmt(r.edges[i].column, 10) << "\n";
                os << "edge[" << i << "].amplitude = "
                   << fmt(r.edges[i].amplitude, 10) << "\n";
            }
            for (size_t i = 0; i < r.distance.size(); ++i)
                os << "distance[" << i << "] = " << fmt(r.distance[i], 10)
                   << "\n";
            out.text = os.str();
            for (const hv::MetrologyEdge& e : r.edges)
                addMeasureMarker(out, e.row, e.column);
        }
        else if (op == "measure_pairs")
        {
            const int handle = measureHandle(params);
            const double sigma = parseDouble(params, "sigma", 1.0);
            const double threshold = parseDouble(params, "threshold", 30.0);
            const std::string tr = lower(parseString(params, "transition", "all"));
            const std::string sel = lower(parseString(params, "select", "all"));
            hv::MetrologySelect select = hv::MetrologySelect::All;
            if (sel == "first")
                select = hv::MetrologySelect::First;
            else if (sel == "last")
                select = hv::MetrologySelect::Last;
            else if (sel != "all")
                throw std::invalid_argument("invalid select: " + sel);

            const hv::MeasurePairsResult r =
                hv::measurePairs(image, handle, sigma, threshold, tr, select);
            std::ostringstream os;
            os << "pairs = " << r.first.size() << "\n";
            os << "intra_distances = " << r.intraDistance.size() << "\n";
            os << "inter_distances = " << r.interDistance.size() << "\n";
            for (size_t i = 0; i < r.first.size(); ++i)
            {
                os << "pair[" << i << "].row_first = "
                   << fmt(r.first[i].row, 10) << "\n";
                os << "pair[" << i << "].column_first = "
                   << fmt(r.first[i].column, 10) << "\n";
                os << "pair[" << i << "].amplitude_first = "
                   << fmt(r.first[i].amplitude, 10) << "\n";
                os << "pair[" << i << "].row_second = "
                   << fmt(r.second[i].row, 10) << "\n";
                os << "pair[" << i << "].column_second = "
                   << fmt(r.second[i].column, 10) << "\n";
                os << "pair[" << i << "].amplitude_second = "
                   << fmt(r.second[i].amplitude, 10) << "\n";
                os << "pair[" << i << "].intra_distance = "
                   << fmt(r.intraDistance[i], 10) << "\n";
                if (i < r.interDistance.size())
                    os << "pair[" << i << "].inter_distance = "
                       << fmt(r.interDistance[i], 10) << "\n";
            }
            out.text = os.str();
            for (size_t i = 0; i < r.first.size(); ++i)
            {
                std::vector<float> xs{float(r.first[i].column),
                                      float(r.second[i].column)};
                std::vector<float> ys{float(r.first[i].row),
                                      float(r.second[i].row)};
                hv::XldCont c(xs, ys, false);
                out.contours.push_back(std::move(c));
            }
        }
        else if (op == "close_measure")
        {
            const int handle = measureHandle(params);
            if (!hv::closeMeasure(handle))
                throw std::invalid_argument("close_measure: invalid handle");
            std::ostringstream os;
            os << "handle = " << handle << "\n";
            os << "closed = 1\n";
            out.text = os.str();
        }
        else if (op == "set_fuzzy_measure" ||
                 op == "set_fuzzy_measure_norm_pair")
        {
            const int handle = measureHandle(params);
            const std::string type =
                lower(parseString(params, "set_type", "contrast"));
            std::vector<double> x, y;
            parseFuzzyFunction(params, x, y);
            const bool norm = (op == "set_fuzzy_measure_norm_pair");
            double pairSize = 0.0;
            if (norm)
            {
                pairSize = parseDouble(params, "pair_size", 20.0);
                hv::setFuzzyMeasureNormPair(handle, pairSize, type, x, y);
            }
            else
                hv::setFuzzyMeasure(handle, type, x, y);
            std::ostringstream os;
            os << "handle = " << handle << "\n";
            os << "set_type = " << type << "\n";
            os << "points = " << x.size() << "\n";
            os << "normalized = " << (norm ? 1 : 0) << "\n";
            if (norm)
                os << "pair_size = " << fmt(pairSize, 10) << "\n";
            out.text = os.str();
        }
        else if (op == "reset_fuzzy_measure")
        {
            const int handle = measureHandle(params);
            const std::string type =
                lower(parseString(params, "set_type", "contrast"));
            const bool removed = hv::resetFuzzyMeasure(handle, type);
            std::ostringstream os;
            os << "handle = " << handle << "\n";
            os << "reset = " << type << "\n";
            os << "removed = " << (removed ? 1 : 0) << "\n";
            out.text = os.str();
        }
        else if (op == "fuzzy_measure_pos")
        {
            const int handle = measureHandle(params);
            const double sigma = parseDouble(params, "sigma", 1.0);
            const double amp = parseDouble(params, "amp_thresh", 30.0);
            const double fz = parseDouble(params, "fuzzy_thresh", 0.5);
            const hv::MetrologyTransition tr =
                parseMeasureTransition(parseString(params, "transition", "all"));
            const hv::FuzzyMeasurePosResult r =
                hv::fuzzyMeasurePos(image, handle, sigma, amp, fz, tr);
            std::ostringstream os;
            os << "edges = " << r.edges.size() << "\n";
            os << "fuzzy_scores = " << r.fuzzyScore.size() << "\n";
            os << "distances = " << r.distance.size() << "\n";
            for (size_t i = 0; i < r.edges.size(); ++i)
            {
                os << "edge[" << i << "].row = " << fmt(r.edges[i].row, 10)
                   << "\n";
                os << "edge[" << i << "].column = "
                   << fmt(r.edges[i].column, 10) << "\n";
                os << "edge[" << i << "].amplitude = "
                   << fmt(r.edges[i].amplitude, 10) << "\n";
                os << "edge[" << i << "].fuzzy_score = "
                   << fmt(r.fuzzyScore[i], 10) << "\n";
            }
            for (size_t i = 0; i < r.distance.size(); ++i)
                os << "distance[" << i << "] = " << fmt(r.distance[i], 10)
                   << "\n";
            out.text = os.str();
            for (const hv::MetrologyEdge& e : r.edges)
                addMeasureMarker(out, e.row, e.column);
        }
        else if (op == "fuzzy_measure_pairs")
        {
            const int handle = measureHandle(params);
            const double sigma = parseDouble(params, "sigma", 1.0);
            const double amp = parseDouble(params, "amp_thresh", 30.0);
            const double fz = parseDouble(params, "fuzzy_thresh", 0.5);
            const std::string tr =
                lower(parseString(params, "transition", "all"));
            const hv::FuzzyMeasurePairsResult r =
                hv::fuzzyMeasurePairs(image, handle, sigma, amp, fz, tr);
            std::ostringstream os;
            os << "pairs = " << r.first.size() << "\n";
            os << "centers = " << r.centerRow.size() << "\n";
            os << "fuzzy_scores = " << r.fuzzyScore.size() << "\n";
            os << "intra_distances = " << r.intraDistance.size() << "\n";
            os << "inter_distances = " << r.interDistance.size() << "\n";
            for (size_t i = 0; i < r.first.size(); ++i)
            {
                os << "pair[" << i << "].row_first = "
                   << fmt(r.first[i].row, 10) << "\n";
                os << "pair[" << i << "].column_first = "
                   << fmt(r.first[i].column, 10) << "\n";
                os << "pair[" << i << "].amplitude_first = "
                   << fmt(r.first[i].amplitude, 10) << "\n";
                os << "pair[" << i << "].row_second = "
                   << fmt(r.second[i].row, 10) << "\n";
                os << "pair[" << i << "].column_second = "
                   << fmt(r.second[i].column, 10) << "\n";
                os << "pair[" << i << "].amplitude_second = "
                   << fmt(r.second[i].amplitude, 10) << "\n";
                os << "pair[" << i << "].row_center = "
                   << fmt(r.centerRow[i], 10) << "\n";
                os << "pair[" << i << "].column_center = "
                   << fmt(r.centerColumn[i], 10) << "\n";
                os << "pair[" << i << "].fuzzy_score = "
                   << fmt(r.fuzzyScore[i], 10) << "\n";
                os << "pair[" << i << "].intra_distance = "
                   << fmt(r.intraDistance[i], 10) << "\n";
                if (i < r.interDistance.size())
                    os << "pair[" << i << "].inter_distance = "
                       << fmt(r.interDistance[i], 10) << "\n";
            }
            out.text = os.str();
            for (size_t i = 0; i < r.first.size(); ++i)
            {
                std::vector<float> xs{float(r.first[i].column),
                                      float(r.second[i].column)};
                std::vector<float> ys{float(r.first[i].row),
                                      float(r.second[i].row)};
                hv::XldCont c(xs, ys, false);
                out.contours.push_back(std::move(c));
            }
        }
        else if (op == "fuzzy_measure_pairing")
        {
            const int handle = measureHandle(params);
            const double sigma = parseDouble(params, "sigma", 1.0);
            const double amp = parseDouble(params, "amp_thresh", 30.0);
            const double fz = parseDouble(params, "fuzzy_thresh", 0.5);
            const std::string tr =
                lower(parseString(params, "transition", "all"));
            const std::string pairing =
                lower(parseString(params, "pairing", "no_restriction"));
            const int numPairs = parseInt(params, "num_pairs", 0);
            const hv::FuzzyMeasurePairingResult r = hv::fuzzyMeasurePairing(
                image, handle, sigma, amp, fz, tr, pairing, numPairs);
            std::ostringstream os;
            os << "pairs = " << r.first.size() << "\n";
            os << "centers = " << r.centerRow.size() << "\n";
            os << "fuzzy_scores = " << r.fuzzyScore.size() << "\n";
            os << "intra_distances = " << r.intraDistance.size() << "\n";
            for (size_t i = 0; i < r.first.size(); ++i)
            {
                os << "pair[" << i << "].row_first = "
                   << fmt(r.first[i].row, 10) << "\n";
                os << "pair[" << i << "].column_first = "
                   << fmt(r.first[i].column, 10) << "\n";
                os << "pair[" << i << "].amplitude_first = "
                   << fmt(r.first[i].amplitude, 10) << "\n";
                os << "pair[" << i << "].row_second = "
                   << fmt(r.second[i].row, 10) << "\n";
                os << "pair[" << i << "].column_second = "
                   << fmt(r.second[i].column, 10) << "\n";
                os << "pair[" << i << "].amplitude_second = "
                   << fmt(r.second[i].amplitude, 10) << "\n";
                os << "pair[" << i << "].row_pair_center = "
                   << fmt(r.centerRow[i], 10) << "\n";
                os << "pair[" << i << "].column_pair_center = "
                   << fmt(r.centerColumn[i], 10) << "\n";
                os << "pair[" << i << "].fuzzy_score = "
                   << fmt(r.fuzzyScore[i], 10) << "\n";
                os << "pair[" << i << "].intra_distance = "
                   << fmt(r.intraDistance[i], 10) << "\n";
            }
            out.text = os.str();
            for (size_t i = 0; i < r.first.size(); ++i)
            {
                std::vector<float> xs{float(r.first[i].column),
                                      float(r.second[i].column)};
                std::vector<float> ys{float(r.first[i].row),
                                      float(r.second[i].row)};
                hv::XldCont c(xs, ys, false);
                out.contours.push_back(std::move(c));
            }
        }
        else if (op == "binomial_filter")
        {
            const int mw = parseInt(params, "mask_width", 5);
            const int mh = parseInt(params, "mask_height", 5);
            out.images.push_back(
                hv::binomialFilter(image, mw, mh).plane0().clone());
            out.imageNames.push_back(id);
            out.text = imageStatsText(out.images.back(), "out");
        }
        else if (op == "erosion_circle" || op == "erosion_rectangle1" ||
                 op == "dilation_rectangle1" || op == "opening_rectangle1" ||
                 op == "closing_rectangle1")
        {
            match::regionMorph::Options opt;
            const match::regionMorph::Region in = hv::toRegionMorph(region);
            match::regionMorph::Region res;
            std::ostringstream os;
            const double radius = parseDouble(params, "radius", 3.5);
            const int mw = parseInt(params, "width", 5);
            const int mh = parseInt(params, "height", 5);
            if (op == "erosion_circle")
                res = match::regionMorph::ErosionCircle(in, radius, opt);
            else if (op == "erosion_rectangle1")
                res = match::regionMorph::ErosionRectangle1(in, mw, mh, opt);
            else if (op == "dilation_rectangle1")
                res = match::regionMorph::DilationRectangle1(in, mw, mh, opt);
            else if (op == "opening_rectangle1")
                res = match::regionMorph::OpeningRectangle1(in, mw, mh, opt);
            else
                res = match::regionMorph::ClosingRectangle1(in, mw, mh, opt);
            out.regions.push_back(hv::fromRegionMorph(res));
            os << regionStatsText(out.regions, image);
            if (op == "erosion_circle")
                os << "radius = " << fmt(radius) << "\n";
            else
                os << "width = " << mw << "\nheight = " << mh << "\n";
            out.text = os.str();
        }
        else if (op == "distance_rr_min")
        {
            const hv::Region second =
                regionFileOrFullFromParams(params, "second_file", image);
            const hv::RegionDistanceResult r =
                hv::distanceRrMin(region, second);
            std::ostringstream os;
            os << "min_distance = " << r.distance << "\n"
               << "row1 = " << r.row1 << "\ncol1 = " << r.col1 << "\n"
               << "row2 = " << r.row2 << "\ncol2 = " << r.col2 << "\n";
            out.text = os.str();
        }
        else if (op == "distance_rr_min_dil")
        {
            const hv::Region second =
                regionFileOrFullFromParams(params, "second_file", image);
            out.text = "min_distance = " +
                       std::to_string(hv::distanceRrMinDil(region, second)) +
                       "\n";
        }
        else if (op == "get_region_chain")
        {
            const hv::RegionChain ch = hv::getRegionChain(region);
            std::ostringstream os;
            os << "row = " << ch.row << "\ncolumn = " << ch.col
               << "\nchain = \"";
            for (int code : ch.chain)
                os << code;
            os << "\"\nchain_length = " << ch.chain.size() << "\n";
            out.text = os.str();
        }
        else if (op == "get_region_polygon")
        {
            const double tol = parseDouble(params, "tolerance", 5.0);
            const std::vector<cv::Point2i> poly =
                hv::getRegionPolygon(region, tol);
            std::ostringstream os;
            os << "point_count = " << poly.size() << "\nrow = [";
            for (size_t i = 0; i < poly.size(); ++i)
            {
                if (i) os << ", ";
                os << poly[i].y;
            }
            os << "]\ncolumn = [";
            for (size_t i = 0; i < poly.size(); ++i)
            {
                if (i) os << ", ";
                os << poly[i].x;
            }
            os << "]\n";
            out.text = os.str();
        }
        else if (op == "clip_region")
        {
            const int r1 = parseInt(params, "row1", 0);
            const int c1 = parseInt(params, "col1", 0);
            const int r2 = parseInt(params, "row2", 100);
            const int c2 = parseInt(params, "col2", 100);
            out.regions.push_back(hv::clipRegion(region, r1, c1, r2, c2));
            std::ostringstream os;
            os << regionStatsText(out.regions, image)
               << "row1 = " << r1 << "\ncol1 = " << c1 << "\nrow2 = " << r2
               << "\ncol2 = " << c2 << "\n";
            out.text = os.str();
        }
        else if (op == "clip_region_rel")
        {
            const int top = parseInt(params, "top", 0);
            const int bottom = parseInt(params, "bottom", 0);
            const int left = parseInt(params, "left", 0);
            const int right = parseInt(params, "right", 0);
            out.regions.push_back(
                hv::clipRegionRel(region, top, bottom, left, right));
            std::ostringstream os;
            os << regionStatsText(out.regions, image)
               << "top = " << top << "\nbottom = " << bottom
               << "\nleft = " << left << "\nright = " << right << "\n";
            out.text = os.str();
        }
        else if (op == "fill_up_shape")
        {
            const std::string feature =
                parseString(params, "feature", "area");
            const double lo = parseDouble(params, "min", 0.0);
            const double hi = parseDouble(params, "max", 1e12);
            out.regions.push_back(hv::fillUpShape(region, feature, lo, hi));
            std::ostringstream os;
            os << regionStatsText(out.regions, image)
               << "feature = " << feature << "\nmin = " << fmt(lo)
               << "\nmax = " << fmt(hi) << "\n";
            out.text = os.str();
        }
        else if (op == "partition_rectangle")
        {
            const double w = parseDouble(params, "width", 20.0);
            const double h = parseDouble(params, "height", 20.0);
            out.regions = hv::partitionRectangle(region, w, h);
            std::ostringstream os;
            os << regionStatsText(out.regions, image) << "width = " << fmt(w)
               << "\nheight = " << fmt(h) << "\n";
            out.text = os.str();
        }
        else if (op == "rank_region")
        {
            const int w = parseInt(params, "width", 3);
            const int h = parseInt(params, "height", 3);
            const int number = parseInt(params, "number", 1);
            out.regions.push_back(hv::rankRegion(region, w, h, number));
            std::ostringstream os;
            os << regionStatsText(out.regions, image) << "width = " << w
               << "\nheight = " << h << "\nnumber = " << number << "\n";
            out.text = os.str();
        }
        else if (op == "elliptic_axis")
        {
            const hv::EllipseParams e = hv::ellipseAxis(region);
            std::ostringstream os;
            os << "ra = " << fmt(e.ra, 12) << "\nrb = " << fmt(e.rb, 12)
               << "\nphi = " << fmt(e.phi, 12) << "\n";
            out.text = os.str();
        }
        else if (op == "inner_circle")
        {
            const hv::CircleParams c = hv::innerCircle(region);
            std::ostringstream os;
            os << "row = " << fmt(c.row, 12) << "\ncolumn = " << fmt(c.col, 12)
               << "\nradius = " << fmt(c.radius, 12) << "\n";
            out.text = os.str();
        }
        else if (op == "inner_rectangle1")
        {
            const cv::Rect r = hv::innerRectangle1(region);
            const int row1 = r.y;
            const int col1 = r.x;
            const int row2 = r.height > 0 ? r.y + r.height - 1 : -1;
            const int col2 = r.width > 0 ? r.x + r.width - 1 : -1;
            std::ostringstream os;
            os << "row1 = " << row1 << "\ncolumn1 = " << col1
               << "\nrow2 = " << row2 << "\ncolumn2 = " << col2 << "\n";
            out.text = os.str();
        }
        else if (op == "select_shape_std")
        {
            const std::string shape =
                parseString(params, "shape", "max_area");
            const double percent = parseDouble(params, "percent", 50.0);
            out.regions = hv::selectShapeStd({region}, shape, percent);
            std::ostringstream os;
            os << regionStatsText(out.regions, image) << "shape = " << shape
               << "\npercent = " << fmt(percent) << "\n";
            out.text = os.str();
        }
        else if (op == "gen_ellipse")
        {
            const double row = parseDouble(params, "row", 48.0);
            const double col = parseDouble(params, "col", 48.0);
            const double phi = parseDouble(params, "phi", 0.3);
            const double r1 = parseDouble(params, "radius1", 24.0);
            const double r2 = parseDouble(params, "radius2", 12.0);
            out.regions.push_back(hv::genEllipse(row, col, phi, r1, r2));
            std::ostringstream os;
            os << regionStatsText(out.regions, image)
               << "row = " << fmt(row) << "\ncol = " << fmt(col)
               << "\nphi = " << fmt(phi) << "\nradius1 = " << fmt(r1)
               << "\nradius2 = " << fmt(r2) << "\n";
            out.text = os.str();
        }
        else if (op == "gen_region_line")
        {
            const double r1 = parseDouble(params, "row1", 10.0);
            const double c1 = parseDouble(params, "col1", 10.0);
            const double r2 = parseDouble(params, "row2", 80.0);
            const double c2 = parseDouble(params, "col2", 80.0);
            out.regions.push_back(hv::genRegionLine(r1, c1, r2, c2));
            std::ostringstream os;
            os << regionStatsText(out.regions, image)
               << "row1 = " << fmt(r1) << "\ncol1 = " << fmt(c1)
               << "\nrow2 = " << fmt(r2) << "\ncol2 = " << fmt(c2) << "\n";
            out.text = os.str();
        }
        else if (op == "get_region_contour")
        {
            const std::vector<cv::Point2i> pts = hv::regionContour(region);
            hv::XldCont c;
            c.reserve(pts.size());
            for (const cv::Point2i& p : pts)
                c.push_back(float(p.x), float(p.y));
            out.contours.push_back(std::move(c));
            out.text = contourStatsText(out.contours, true);
        }
        else if (op == "gen_contour_region_xld")
        {
            const std::string mode = parseString(params, "mode", "center");
            out.contours = hv::genContourRegionXld(region, mode);
            out.text = contourStatsText(out.contours, true);
        }
        else if (op == "gen_contours_skeleton_xld")
        {
            const int length = parseInt(params, "length", 3);
            const std::string mode = parseString(params, "mode", "filter");
            out.contours = hv::genContoursSkeletonXld(region, length, mode);
            out.text = contourStatsText(out.contours, true);
        }
        else if (op == "select_contours_xld")
        {
            const std::string feature =
                parseString(params, "feature", "contour_length");
            const double min1 = parseDouble(params, "min1", 0.0);
            const double max1 = parseDouble(params, "max1", 1e9);
            const double min2 = parseDouble(params, "min2", 0.0);
            const double max2 = parseDouble(params, "max2", 1e9);
            out.contours = hv::selectContoursXld(currentContours, feature, min1,
                                                 max1, min2, max2);
            out.text = contourStatsText(out.contours, true);
        }
        else if (op == "smooth_contours_xld")
        {
            const int n = parseInt(params, "num_regr_points", 5);
            out.contours = hv::smoothContoursXld(currentContours, n);
            out.text = contourStatsText(out.contours, true);
        }
        else if (op == "gen_polygons_xld")
        {
            const std::string type = parseString(params, "type", "ramer");
            if (type != "ramer")
                throw std::invalid_argument(
                    "gen_polygons_xld: only Type='ramer' is supported");
            const double alpha = parseDouble(params, "alpha", 3.0);
            out.contours = hv::genPolygonsXld(currentContours, alpha);
            out.text = contourStatsText(out.contours, true);
        }
        else if (runOpExtended(id, op, image, params, region, regions,
                           currentContours, out))
        {
        }
        else
        {
            throw std::invalid_argument("invalid argument");
        }

        const auto t1 = Clock::now();
        out.ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
        out.ok = true;
    }
    catch (const std::exception& e)
    {
        out.ok = false;
        out.error = e.what();
    }

    out.regionCount = out.regions.size();
    out.contourCount = out.contours.size();
    size_t pts = 0;
    for (const hv::XldCont& c : out.contours)
        pts += c.size();
    out.pointCount = pts;
    return out;
}

} // namespace vops

