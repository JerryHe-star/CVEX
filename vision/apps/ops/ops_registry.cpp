#include "ops_registry.h"

#include "deriv_core.h"
#include "edges_sub_pix.h"
#include "fill_up.h"
#include "gauss_filter.h"
#include "gray_morphology.h"
#include "intensity.h"
#include "lines_gauss.h"
#include "local_extrema.h"
#include "mean_image.h"
#include "metrology.h"
#include "region_features.h"
#include "region_ops.h"
#include "region_primitives.h"
#include "select_shape.h"
#include "shape_trans.h"
#include "smooth_image.h"
#include "sobel_amp.h"
#include "threshold.h"
#include "threshold_sub_pix.h"
#include "zoom_image.h"

#include "binary_threshold.h"
#include "boundary.h"
#include "distance_transform.h"
#include "domain_ops.h"
#include "dyn_threshold.h"
#include "region_bridge.h"
#include "shapeMatch.h"

#include <opencv2/core.hpp>

#include <algorithm>
#include <chrono>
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

    // ---------------------------------------------------------------- 图像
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

const std::vector<std::string>& categories()
{
    static const std::vector<std::string> cats = {
        "图像", "滤波器", "边缘", "线段", "亚像素", "区域", "区域生成", "特征",
        "度量"};
    return cats;
}

OpOutput runOp(const std::string& id, const hv::Image& image,
               const hv::Region& currentRegion, bool hasRegion,
               const std::map<std::string, std::string>& params)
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
    if (image.empty() && spec->input != InputKind::Region)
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

        if (op == "gauss_filter")
        {
            const int size = parseInt(params, "size", 3);
            out.images.push_back(hv::gaussFilter(image, size).plane0().clone());
            out.imageNames.push_back("gauss_filter");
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
        else if (op == "crop_domain" || op == "reduce_domain")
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
                os << "size = " << c.width() << " x " << c.height() << "\n";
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
                os << "size = " << r.width() << " x " << r.height() << "\n";
                os << "domain area = " << r.domain().area() << "\n";
                out.text = os.str();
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
        else if (op == "gray_opening" || op == "gray_closing")
        {
            const int w = parseInt(params, "width", 5);
            const int h = parseInt(params, "height", 5);
            const hv::GraySe se = hv::genFlatDiscSe(w, h, 255);
            hv::Image g = (op == "gray_opening") ? hv::grayOpening(image, se)
                                                 : hv::grayClosing(image, se);
            out.images.push_back(g.plane0().clone());
            out.imageNames.push_back(id);
            out.text = imageStatsText(out.images.back(), "out");
        }
        else if (op == "gray_opening_rect" || op == "gray_erosion_rect")
        {
            const int mh = parseInt(params, "mask_height", 5);
            const int mw = parseInt(params, "mask_width", 7);
            hv::Image g = (op == "gray_opening_rect")
                              ? hv::grayOpeningRect(image, mh, mw)
                              : hv::grayErosionRect(image, mh, mw);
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

