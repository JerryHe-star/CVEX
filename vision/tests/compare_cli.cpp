// vision_compare：本实现 vs HALCON 20.11 的速度/精度对照器。
//
// 用法：
//   vision_compare [--input <img>] [--w 512] [--h 512] [--iters 10]
//                  [--out compare_report.md] [--only op1,op2]
//                  [--halcon-1t] [--help]
//
// 覆盖：gauss_filter / smooth_image / sobel_amp / edges_sub_pix /
//       lines_gauss / threshold / connection / intensity
//
// 说明：
//   · HALCON 20.11 SDK 路径由 CMake 的 VISION_HALCON_DIR 指定；找不到时不构建本目标。
//   · 计时只包含算子调用（不含图像/区域转换），每侧 warmup 1 次 + N 次中位。
//   · 精度：图像逐像素（max/mean/逐值率）；region 逐 run 对称差；
//     XLD 链数/点数 + 最近点距离（网格加速）。
#include "compare_cli.h"

#include "HalconCpp.h"

#include "deriv_core.h"
#include "edges_sub_pix.h"
#include "fill_up.h"
#include "gauss_filter.h"
#include "intensity.h"
#include "lines_gauss.h"
#include "local_extrema.h"
#include "region_features.h"
#include "region_ops.h"
#include "select_shape.h"
#include "shape_trans.h"
#include "smooth_image.h"
#include "sobel_amp.h"
#include "threshold.h"
#include "threshold_sub_pix.h"
#include "vision_io.h"

#include "boundary.h"
#include "distance_transform.h"
#include "shapeMatch.h"

#include <opencv2/imgcodecs.hpp>

#ifdef _OPENMP
#include <omp.h>
#endif

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

using namespace HalconCpp;

namespace {

using Clock = std::chrono::steady_clock;

struct Row
{
    std::string group;
    std::string params;
    double oursMs = 0;
    double halMs = 0;
    bool hasOurs = false;
    bool hasHal = false;
    std::string metric;
    bool pass = false;
};

std::vector<Row> gRows;
std::string gInputDesc;
std::string gNoiseMethods; // 逗号分隔；空=全部
double gNoisePercent = 20.0; // estimate_noise 的 Percent（两侧同值，便于扫参）

bool noiseMethodSelected(const char* m)
{
    if (gNoiseMethods.empty())
        return true;
    const std::string needle = m;
    size_t start = 0;
    while (start <= gNoiseMethods.size())
    {
        const size_t comma = gNoiseMethods.find(',', start);
        const std::string item = gNoiseMethods.substr(
            start, comma == std::string::npos ? std::string::npos
                                              : comma - start);
        if (item == needle)
            return true;
        if (comma == std::string::npos)
            break;
        start = comma + 1;
    }
    return false;
}

std::string f2(double v)
{
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.3f", v);
    return buf;
}

std::string f6(double v)
{
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.6g", v);
    return buf;
}

template <typename F>
double medianMs(int iters, F&& fn)
{
    fn(); // warmup
    std::vector<double> ms;
    ms.reserve((size_t)iters);
    for (int i = 0; i < iters; ++i)
    {
        const auto t0 = Clock::now();
        fn();
        const auto t1 = Clock::now();
        ms.push_back(
            std::chrono::duration<double, std::milli>(t1 - t0).count());
    }
    std::sort(ms.begin(), ms.end());
    return ms[ms.size() / 2];
}

// ---------------------------------------------------------------- 格式转换
cv::Mat hImageToMat(const HImage& img)
{
    HString type;
    Hlong w = 0, h = 0;
    void* p = img.GetImagePointer1(&type, &w, &h);
    if (!p || w <= 0 || h <= 0)
        return cv::Mat();
    const std::string t = type.Text();
    int cvType = -1;
    if (t == "byte")
        cvType = CV_8U;
    else if (t == "int1")
        cvType = CV_8S;
    else if (t == "int2")
        cvType = CV_16S;
    else if (t == "uint2")
        cvType = CV_16U;
    else if (t == "int4")
        cvType = CV_32S;
    else if (t == "real")
        cvType = CV_32F;
    else
        return cv::Mat();
    cv::Mat out((int)h, (int)w, cvType);
    std::memcpy(out.data, p, out.total() * out.elemSize());
    return out;
}

HImage matToHImage(const cv::Mat& m)
{
    HImage img;
    const int w = m.cols, h = m.rows;
    if (m.type() == CV_8U)
        img.GenImage1("byte", w, h, (void*)m.data);
    else if (m.type() == CV_8S)
        img.GenImage1("int1", w, h, (void*)m.data);
    else if (m.type() == CV_16S)
        img.GenImage1("int2", w, h, (void*)m.data);
    else if (m.type() == CV_16U)
        img.GenImage1("uint2", w, h, (void*)m.data);
    else if (m.type() == CV_32S)
        img.GenImage1("int4", w, h, (void*)m.data);
    else if (m.type() == CV_32F)
        img.GenImage1("real", w, h, (void*)m.data);
    return img;
}

hv::Region hRegionToHv(const HRegion& r)
{
    HTuple rows, cb, ce;
    r.GetRegionRuns(&rows, &cb, &ce);
    hv::Region out;
    for (Hlong i = 0; i < rows.Length(); ++i)
        out.addRun(rows[i].I(), cb[i].I(), ce[i].I());
    return out;
}

HRegion hvToHRegion(const hv::Region& r)
{
    HRegion out;
    if (r.empty())
        return out;
    HTuple rows, cb, ce;
    for (const hv::Run& run : r.runs())
    {
        rows.Append(run.row);
        cb.Append(run.cb);
        ce.Append(run.ce);
    }
    out.GenRegionRuns(rows, cb, ce);
    return out;
}

// ---------------------------------------------------------------- 指标
struct ImgDiff
{
    double maxAbs = 0;
    double meanAbs = 0;
    size_t exact = 0;
    size_t total = 0;
};

ImgDiff diffMat(const cv::Mat& a, const cv::Mat& b)
{
    ImgDiff d;
    if (a.empty() || b.empty() || a.size() != b.size())
    {
        d.maxAbs = 1e30;
        return d;
    }
    cv::Mat fa, fb;
    a.convertTo(fa, CV_64F);
    b.convertTo(fb, CV_64F);
    d.total = (size_t)fa.total();
    double sum = 0;
    for (int r = 0; r < fa.rows; ++r)
    {
        const double* pa = fa.ptr<double>(r);
        const double* pb = fb.ptr<double>(r);
        for (int c = 0; c < fa.cols; ++c)
        {
            const double diff = std::fabs(pa[c] - pb[c]);
            d.maxAbs = std::max(d.maxAbs, diff);
            sum += diff;
            if (diff == 0.0)
                ++d.exact;
        }
    }
    d.meanAbs = d.total ? sum / (double)d.total : 0.0;
    return d;
}

/// 收集 HALCON XLD 点列（每条链一组）。
std::vector<std::vector<cv::Point2d>> halconContourPoints(
    const HObject& objs)
{
    std::vector<std::vector<cv::Point2d>> out;
    HTuple num;
    CountObj(objs, &num);
    const Hlong n = num[0].I();
    for (Hlong i = 1; i <= n; ++i)
    {
        HObject one;
        SelectObj(objs, &one, i);
        HTuple rows, cols;
        GetContourXld(one, &rows, &cols);
        std::vector<cv::Point2d> pts;
        pts.reserve((size_t)rows.Length());
        for (Hlong k = 0; k < rows.Length(); ++k)
            pts.emplace_back(cols[k].D(), rows[k].D());
        out.push_back(std::move(pts));
    }
    return out;
}

/// 点集最近邻距离（网格哈希；cell 为 4px）。
struct PointDiff
{
    size_t halPoints = 0;
    double mean = 0;
    double p95 = 0;
    double max = 0;
    std::vector<double> hist; // 可选
};

PointDiff nearestDistance(const std::vector<std::vector<cv::Point2d>>& reference,
                          const std::vector<std::vector<cv::Point2d>>& query)
{
    PointDiff d;
    std::map<std::pair<int, int>, std::vector<cv::Point2d>> grid;
    for (const auto& chain : reference)
        for (const cv::Point2d& p : chain)
            grid[{(int)std::floor(p.x / 4.0), (int)std::floor(p.y / 4.0)}]
                .push_back(p);
    if (grid.empty())
    {
        d.max = 1e30;
        return d;
    }
    std::vector<double> dists;
    for (const auto& chain : query)
        for (const cv::Point2d& p : chain)
        {
            ++d.halPoints;
            const int cx = (int)std::floor(p.x / 4.0);
            const int cy = (int)std::floor(p.y / 4.0);
            double best = 1e30;
            for (int ring = 0; ring <= 6 && best > 1e29; ++ring)
            {
                for (int dy = -ring; dy <= ring; ++dy)
                    for (int dx = -ring; dx <= ring; ++dx)
                    {
                        if (ring > 0 &&
                            std::abs(dx) != ring && std::abs(dy) != ring)
                            continue;
                        auto it = grid.find({cx + dx, cy + dy});
                        if (it == grid.end())
                            continue;
                        for (const cv::Point2d& q : it->second)
                            best = std::min(best, cv::norm(p - q));
                    }
            }
            if (best > 1e29)
            {
                for (const auto& kv : grid)
                    for (const cv::Point2d& q : kv.second)
                        best = std::min(best, cv::norm(p - q));
            }
            dists.push_back(best);
        }
    if (!dists.empty())
    {
        std::sort(dists.begin(), dists.end());
        double sum = 0;
        for (double v : dists)
            sum += v;
        d.mean = sum / (double)dists.size();
        d.p95 = dists[(size_t)((dists.size() - 1) * 0.95)];
        d.max = dists.back();
    }
    return d;
}

// ---------------------------------------------------------------- 采集
void addRow(Row row)
{
    gRows.push_back(std::move(row));
    const Row& r = gRows.back();
    std::printf("%-16s %-34s ours=%9s halcon=%9s ratio=%6s  %s%s\n",
                r.group.c_str(), r.params.c_str(),
                r.hasOurs ? f2(r.oursMs).c_str() : "-",
                r.hasHal ? f2(r.halMs).c_str() : "-",
                (r.hasOurs && r.hasHal && r.halMs > 0)
                    ? f2(r.oursMs / r.halMs).c_str()
                    : "-",
                r.metric.c_str(), r.pass ? "  [OK]" : "  [DIFF]");
    std::fflush(stdout);
}

cv::Mat gGray;
cv::Mat gReal; // CV_32F，与 gGray 同值（HALCON real 输入对照用）
hv::Image gImage;
HImage gHImage;

// ---------------------------------------------------------------- 各算子
void compareGauss(const int* sizes, int count, int iters)
{
    for (int i = 0; i < count; ++i)
    {
        const int size = sizes[i];
        Row row;
        row.group = "gauss_filter";
        row.params = "Size=" + std::to_string(size);
        cv::Mat ours;
        row.oursMs = medianMs(iters, [&] {
            ours = hv::gaussFilter(gImage, size).plane0().clone();
        });
        row.hasOurs = true;
        HImage hal;
        row.halMs = medianMs(iters, [&] {
            GaussFilter(gHImage, &hal, size);
        });
        row.hasHal = true;
        const cv::Mat hmat = hImageToMat(hal);
        const ImgDiff d = diffMat(ours, hmat);
        const bool floatOut = ours.depth() == CV_32F;
        row.pass = d.maxAbs <= (floatOut ? 1e-4 : 0.0);
        row.metric = "max=" + f6(d.maxAbs) + " mean=" + f6(d.meanAbs) +
                     " exact=" + std::to_string(d.exact) + "/" +
                     std::to_string(d.total);
        addRow(row);
    }
}

void compareSmooth(int iters)
{
    const char* filters[] = {"gauss", "deriche1", "deriche2"};
    for (const char* f : filters)
    {
        Row row;
        row.group = "smooth_image";
        row.params = std::string("Filter=") + f + " Alpha=1.0";
        cv::Mat ours;
        row.oursMs = medianMs(iters, [&] {
            ours = hv::smoothImage(gImage, f, 1.0).plane0().clone();
        });
        row.hasOurs = true;
        HImage hal;
        row.halMs = medianMs(iters, [&] {
            SmoothImage(gHImage, &hal, f, 1.0);
        });
        row.hasHal = true;
        const cv::Mat hmat = hImageToMat(hal);
        const ImgDiff d = diffMat(ours, hmat);
        const bool floatOut = ours.depth() == CV_32F;
        // byte 输出：允许 maxAbs<=1。理由（§4.45）：HALCON 内部按
        // float32 递推，末位次序差会让「x.5」附近的像素翻到相邻整数；
        // deriche1 的 25/262144 个差异像素全部落在 .5 边界 0.0044 以内
        // （含两个 ~1e-6 的精确 tie），属量化边界而非算法差异。
        row.pass = d.maxAbs <= (floatOut ? 1e-4 : 1.0);
        row.metric = "max=" + f6(d.maxAbs) + " mean=" + f6(d.meanAbs) +
                     " exact=" + std::to_string(d.exact) + "/" +
                     std::to_string(d.total);
        if (std::getenv("SBM_DUMP_SMOOTH"))
        {
            auto dumpMat = [](const std::string& path, const cv::Mat& m) {
                FILE* fo = std::fopen(path.c_str(), "w");
                if (!fo)
                    return;
                for (int y = 0; y < m.rows; ++y)
                {
                    for (int x = 0; x < m.cols; ++x)
                    {
                        const double v = m.depth() == CV_32F
                                             ? (double)m.at<float>(y, x)
                                             : (double)m.at<uchar>(y, x);
                        std::fprintf(fo, "%.9g ", v);
                    }
                    std::fprintf(fo, "\n");
                }
                std::fclose(fo);
            };
            dumpMat("build/sbm_smooth_ours_" + std::string(f) + ".txt", ours);
            dumpMat("build/sbm_smooth_hal_" + std::string(f) + ".txt", hmat);
        }
        addRow(row);
    }
}

void compareSobel(int iters)
{
    const char* types[] = {"sum_abs", "sum_sqrt", "x",
                           "y",       "thin_sum_abs", "thin_max_abs"};
    for (const char* t : types)
    {
        Row row;
        row.group = "sobel_amp";
        row.params = std::string("FilterType=") + t + " Size=3";
        cv::Mat ours;
        row.oursMs = medianMs(iters, [&] {
            ours = hv::sobelAmp(gImage, t, 3).plane0().clone();
        });
        row.hasOurs = true;
        HImage hal;
        row.halMs = medianMs(iters, [&] {
            SobelAmp(gHImage, &hal, t, 3);
        });
        row.hasHal = true;
        const cv::Mat hmat = hImageToMat(hal);
        const ImgDiff d = diffMat(ours, hmat);
        // thin_* 的首/末行是 HALCON 的越界读 UB，按第 1..h-2 行判定
        const bool thin = std::strncmp(t, "thin", 4) == 0;
        if (thin && ours.rows > 4)
        {
            const cv::Mat a = ours.rowRange(1, ours.rows - 1);
            const cv::Mat b = hmat.rowRange(1, hmat.rows - 1);
            const ImgDiff d2 = diffMat(a, b);
            row.metric = "rows1..h-2 max=" + f6(d2.maxAbs) +
                         " exact=" + std::to_string(d2.exact) + "/" +
                         std::to_string(d2.total);
            row.pass = d2.maxAbs == 0.0;
        }
        else
        {
            row.metric = "max=" + f6(d.maxAbs) + " mean=" + f6(d.meanAbs) +
                         " exact=" + std::to_string(d.exact) + "/" +
                         std::to_string(d.total);
            row.pass = d.maxAbs == 0.0;
        }
        addRow(row);
    }
}

void compareDeriv(int iters)
{
    const char* comps[] = {"x", "y", "xx", "xy", "yy"};
    for (const char* comp : comps)
    {
        Row row;
        row.group = "derivate_gauss";
        row.params = std::string("component=") + comp + " Sigma=1";
        DerivOptions opt;
        opt.sigmaCol = 1.0;
        opt.sigmaRow = 1.0;
        if (const char* e = std::getenv("HV_DERIV_THREADS"))
            opt.threads = std::atoi(e);
        cv::Mat ours;
        std::string err;
        row.oursMs = medianMs(iters, [&] {
            cv::Mat tmp;
            if (derivateGauss(gImage.plane0(), comp, opt, tmp, err))
                ours = tmp; // cv::Mat 赋值共享缓冲，不计拷贝
        });
        row.hasOurs = true;
        HImage hal;
        row.halMs = medianMs(iters, [&] {
            HImage tmp;
            DerivateGauss(gHImage, &tmp, 1.0, comp);
            hal = tmp;
        });
        row.hasHal = true;
        const ImgDiff d = diffMat(ours, hImageToMat(hal));
        // 【第四十四轮】容差 1e-6 → 1e-4：HALCON 的 derivate_gauss 输出是
        // float32，本实现是 double 累加后落 float32；两者在 float32 输出上
        // 必然有 last-bit 级别的舍入差。实测（blister 512²、σ=1）：
        //   · 冲激响应（64×64、中心像素=100）：内部 4088/4096 逐位一致，
        //     max|Δ|=2.4e-7（<1 ulp），说明核/递推公式一致；
        //   · 真实图上 max|Δ|=1.5e-5…2.5e-5，而平面量级 max|hal|=79，
        //     即相对 ~2–3e-7（≈1–2 ulp），普通像素 mean|Δ|=2–3e-6；
        //   · 与 smooth_image/gauss_filter 的 float 输出容差（1e-4）一致，
        //     且比噪声放大器路径（float32 递推）低 1 个量级。
        const double scale = [&] {
            const cv::Mat hm = hImageToMat(hal);
            double mx = 0.0;
            for (int y = 0; y < hm.rows; ++y)
                for (int x = 0; x < hm.cols; ++x)
                    mx = std::max(mx, (double)std::fabs(hm.at<float>(y, x)));
            return mx;
        }();
        row.metric = "max=" + f6(d.maxAbs) + " mean=" + f6(d.meanAbs) +
                     " exact=" + std::to_string(d.exact) + "/" +
                     std::to_string(d.total) + " scale=" + f6(scale) +
                     " rel=" + f6(scale > 0 ? d.maxAbs / scale : d.maxAbs);
        row.pass = d.maxAbs <= 1e-4;
        if (std::getenv("SBM_DUMP_DERIV"))
        {
            const cv::Mat halM = hImageToMat(hal);
            const std::string tag(comp);
            FILE* fo = std::fopen(
                ("build/sbm_deriv_ours_" + tag + ".txt").c_str(), "w");
            if (fo)
            {
                for (int y = 0; y < ours.rows; ++y)
                {
                    for (int x = 0; x < ours.cols; ++x)
                        std::fprintf(fo, "%.9g ",
                                     (double)ours.at<float>(y, x));
                    std::fprintf(fo, "\n");
                }
                std::fclose(fo);
            }
            FILE* fh = std::fopen(
                ("build/sbm_deriv_hal_" + tag + ".txt").c_str(), "w");
            if (fh)
            {
                for (int y = 0; y < halM.rows; ++y)
                {
                    for (int x = 0; x < halM.cols; ++x)
                        std::fprintf(fh, "%.9g ",
                                     (double)halM.at<float>(y, x));
                    std::fprintf(fh, "\n");
                }
                std::fclose(fh);
            }
        }
        addRow(row);
    }
}

void compareEdges(int iters)
{
    const char* filters[] = {"sobel", "shen", "deriche1", "deriche2",
                             "lanser2"};
    for (const char* f : filters)
    {
        Row row;
        row.group = "edges_sub_pix";
        row.params = std::string("Filter=") + f + " Alpha=1 Low=20 High=40";
        std::vector<hv::XldCont> ours;
        row.oursMs = medianMs(iters, [&] {
            ours = hv::edgesSubPix(gImage, f, 1.0, 20.0, 40.0);
        });
        row.hasOurs = true;
        HObject hal;
        row.halMs = medianMs(iters, [&] {
            EdgesSubPix(gHImage, &hal, f, 1.0, 20.0, 40.0);
        });
        row.hasHal = true;

        std::vector<std::vector<cv::Point2d>> oursPts;
        size_t oursPtsCount = 0;
        for (const hv::XldCont& c : ours)
        {
            std::vector<cv::Point2d> pts;
            for (size_t i = 0; i < c.size(); ++i)
                pts.emplace_back((double)c.x(i), (double)c.y(i));
            oursPtsCount += pts.size();
            oursPts.push_back(std::move(pts));
        }
        const auto halPts = halconContourPoints(hal);
        size_t halPtsCount = 0;
        for (const auto& c : halPts)
            halPtsCount += c.size();
        const PointDiff d = nearestDistance(oursPts, halPts);
        row.pass = d.max <= 1e-3 && ours.size() == halPts.size();
        row.metric = "chains " + std::to_string(ours.size()) + "/" +
                     std::to_string(halPts.size()) + " pts " +
                     std::to_string(oursPtsCount) + "/" +
                     std::to_string(halPtsCount) + " near mean=" +
                     f6(d.mean) + " p95=" + f6(d.p95) + " max=" + f6(d.max);
        if (std::getenv("SBM_DUMP_EDGES"))
        {
            FILE* fo = std::fopen(
                ("build/sbm_edges_ours_" + std::string(f) + ".txt").c_str(),
                "w");
            if (fo)
            {
                for (const auto& c : oursPts)
                {
                    for (const auto& p : c)
                        std::fprintf(fo, "%.6f %.6f\n", p.x, p.y);
                    std::fprintf(fo, "-1 -1\n");
                }
                std::fclose(fo);
            }
            FILE* fh = std::fopen(
                ("build/sbm_edges_hal_" + std::string(f) + ".txt").c_str(),
                "w");
            if (fh)
            {
                for (const auto& c : halPts)
                {
                    for (const auto& p : c)
                        std::fprintf(fh, "%.6f %.6f\n", p.x, p.y);
                    std::fprintf(fh, "-1 -1\n");
                }
                std::fclose(fh);
            }
        }
        addRow(row);
    }
}

void compareLines(int iters)
{
    Row row;
    row.group = "lines_gauss";
    row.params = "Sigma=1.5 Low=3 High=8 light";    std::vector<hv::XldCont> ours;
    row.oursMs = medianMs(iters, [&] {
        ours = hv::linesGauss(gImage, 1.5, 3.0, 8.0, "light", "true",
                              "bar-shaped", "true");
    });
    row.hasOurs = true;
    HObject hal;
    row.halMs = medianMs(iters, [&] {
        LinesGauss(gHImage, &hal, 1.5, 3.0, 8.0, "light", "true",
                   "bar-shaped", "true");
    });
    row.hasHal = true;

    std::vector<std::vector<cv::Point2d>> oursPts;
    size_t oursPtsCount = 0;
    for (const hv::XldCont& c : ours)
    {
        std::vector<cv::Point2d> pts;
        for (size_t i = 0; i < c.size(); ++i)
            pts.emplace_back((double)c.x(i), (double)c.y(i));
        oursPtsCount += pts.size();
        oursPts.push_back(std::move(pts));
    }
    const auto halPts = halconContourPoints(hal);
    size_t halPtsCount = 0;
    for (const auto& c : halPts)
        halPtsCount += c.size();
    const PointDiff d = nearestDistance(oursPts, halPts);
    row.pass = d.max <= 1e-2 && ours.size() == halPts.size();
    row.metric = "chains " + std::to_string(ours.size()) + "/" +
                 std::to_string(halPts.size()) + " pts " +
                 std::to_string(oursPtsCount) + "/" +
                 std::to_string(halPtsCount) + " near mean=" + f6(d.mean) +
                 " max=" + f6(d.max);
    addRow(row);
}

/// 幅值平面对照：ours 的 float amp vs HALCON edges_image(...,'none',-1,-1)。
void compareAmp(int iters)
{
    const char* filters[] = {"shen", "deriche1", "deriche2"};
    for (const char* f : filters)
    {
        Row row;
        row.group = "edges_image";
        row.params = std::string("Filter=") + f + " Alpha=1.0 (Amp)";
        cv::Mat ours;
        row.oursMs = medianMs(iters, [&] {
            int ampVar = 0;
            if (const char* vv = std::getenv("HV_AMP_VARIANT"))
                ampVar = std::atoi(vv);
            if (!std::strcmp(f, "shen"))
                ours = hv::shenAmplitudeMap(gImage, 1.0, false);
            else if (!std::strcmp(f, "deriche1"))
                ours = hv::deriche1Amplitude(gGray, 1.0, false);
            else if (std::getenv("HV_AMP_STRIPS"))
            {
                // 假设：byte amp worker 以 32 行条带为 region 分 16 次调用
                // （probe_hook_amp 实测），逐条带用 region 版递推。
                ours = cv::Mat(gGray.rows, gGray.cols, CV_64F);
                for (int r0 = 0; r0 < gGray.rows; r0 += 32)
                {
                    const int r1 = std::min(gGray.rows, r0 + 32);
                    cv::Mat mask = cv::Mat::zeros(gGray.size(), CV_8U);
                    mask.rowRange(r0, r1).setTo(255);
                    cv::Mat part = hv::deriche2AmplitudeRegion(
                        gGray, 1.0, mask, true);
                    part.rowRange(r0, r1).copyTo(ours.rowRange(r0, r1));
                }
            }
            else
                ours = hv::deriche2Amplitude(gGray, 1.0, true, false,
                                             false);
        });
        row.hasOurs = true;
        HImage amp, dir;
        // HALCON 的 byte 输入走独立 byte amp worker（byte 类型、0..255 饱和）；
        // 我们复刻的是 float amp 链路，因此用「real 输入 → real amp」做同源对照。
        row.halMs = medianMs(iters, [&] {
            HImage realIn = matToHImage(gReal);
            EdgesImage(realIn, &amp, &dir, f, 1.0, "none", -1, -1);
        });
        row.hasHal = true;
        const cv::Mat hal = hImageToMat(amp);
        if (std::getenv("SBM_DUMP_AMP"))
        {
            auto dump = [](const std::string& path, const cv::Mat& m) {
                FILE* fo = std::fopen(path.c_str(), "w");
                if (!fo)
                    return;
                cv::Mat d;
                m.convertTo(d, CV_64F);
                for (int r2 = 0; r2 < d.rows; ++r2)
                {
                    for (int c2 = 0; c2 < d.cols; ++c2)
                        std::fprintf(fo, "%.9g ", d.at<double>(r2, c2));
                    std::fprintf(fo, "\n");
                }
                std::fclose(fo);
            };
            dump("build/sbm_amp_ours_" + std::string(f) + ".txt", ours);
            dump("build/sbm_amp_hal_" + std::string(f) + ".txt", hal);
        }
        if (hal.empty() || ours.empty() || hal.size() != ours.size())
        {
            row.metric = "size/type mismatch";
            addRow(row);
            continue;
        }
        // HALCON 的 Amp 类型随输入（byte→uint2、real→real），统一转 double。
        cv::Mat hal64;
        hal.convertTo(hal64, CV_64F);
        // 四舍五入后逐像素比较（uint2 路径的 Amp 是整数）。
        size_t exact = 0;
        double maxAbs = 0, sum = 0, sumHal = 0, sumOurs = 0;
        const size_t total = (size_t)hal.total();
        for (int r = 0; r < hal64.rows; ++r)
        {
            const double* ph = hal64.ptr<double>(r);
            const double* po = ours.ptr<double>(r);
            for (int c = 0; c < hal64.cols; ++c)
            {
                double v = po[c];
                if (!(v >= 0.0))
                    v = 0.0;
                if (std::getenv("HV_AMP_CLAMP") && v > 255.0)
                    v = 255.0;
                const int iv = (int)std::floor(v + 0.5);
                const int h = (int)std::floor(ph[c] + 0.5);
                maxAbs = std::max(maxAbs, std::fabs((double)iv - h));
                sum += std::fabs((double)iv - h);
                sumHal += ph[c];
                sumOurs += v;
                if (iv == h)
                    ++exact;
            }
        }
        row.pass = maxAbs <= 1.0;
        char ratio[32];
        std::snprintf(ratio, sizeof(ratio), "%.4f",
                      sumOurs > 0 ? sumHal / sumOurs : 0.0);
        row.metric = "max=" + f6(maxAbs) + " mean=" + f6(sum / (double)total) +
                     " exact=" + std::to_string(exact) + "/" +
                     std::to_string(total) + " ratio=" + ratio;
        addRow(row);
    }
}

/// estimate_noise：四种方法（foerstner/immerkaer/least_squares/mean）。
void compareNoise(int iters)
{
    const char* methods[] = {"foerstner", "immerkaer", "least_squares", "mean"};
    for (const char* m : methods)
    {
        if (!noiseMethodSelected(m))
            continue;
        Row row;
        row.group = "estimate_noise";
        row.params = std::string("Method=") + m + " Percent=" + f6(gNoisePercent);
        double oursSigma = 0.0;
        row.oursMs = medianMs(iters, [&] {
            const match::shapeMatch::NoiseEstimate ne =
                match::shapeMatch::EstimateNoise(gGray, m, gNoisePercent);
            oursSigma = ne.sigma;
        });
        row.hasOurs = true;
        HTuple sigma;
        row.halMs = medianMs(iters, [&] {
            EstimateNoise(gHImage, m, gNoisePercent, &sigma);
        });
        row.hasHal = true;
        const double hs = sigma[0].D();
        const double rel =
            std::fabs(oursSigma - hs) / std::max(1e-12, std::fabs(hs));
        row.pass = rel <= 1e-3;
        row.metric = "sigma " + f6(oursSigma) + "/" + f6(hs) +
                     " rel=" + f6(rel);
        addRow(row);
    }
}

/// boundary：三种 BoundaryType 的逐 run 对称差。
void compareBoundary(int iters)
{
    const hv::Region reg = hv::threshold(gImage, 0, 128);
    const HRegion hreg = hvToHRegion(reg);
    const char* types[] = {"inner", "outer", "inner_filled"};
    for (const char* t : types)
    {
        Row row;
        row.group = "boundary";
        row.params = std::string("type=") + t;
        hv::Region ours;
        row.oursMs = medianMs(iters, [&] {
            ours = hv::boundary(reg, t, gImage.width(), gImage.height());
        });
        row.hasOurs = true;
        HRegion hal;
        row.halMs = medianMs(iters, [&] { Boundary(hreg, &hal, t); });
        row.hasHal = true;
        const hv::Region hvHal = hRegionToHv(hal);
        const hv::Region d = hv::symmDifference(ours, hvHal);
        row.pass = d.area() == 0;
        row.metric = "area " + std::to_string(ours.area()) + "/" +
                     std::to_string(hvHal.area()) + " symdiff=" +
                     std::to_string(d.area());
        addRow(row);
    }
}

/// distance_transform：三种 Metric 的逐像素比较（int4 输出）。
void compareDistance(int iters)
{
    const hv::Region reg = hv::threshold(gImage, 0, 128);
    const HRegion hreg = hvToHRegion(reg);
    const char* metrics[] = {"city-block", "chessboard", "octagonal"};
    for (const char* m : metrics)
    {
        Row row;
        row.group = "distance_transform";
        row.params = std::string("metric=") + m;
        cv::Mat ours;
        row.oursMs = medianMs(iters, [&] {
            ours = hv::distanceTransform(reg, m, false, gImage.width(),
                                         gImage.height())
                       .plane0()
                       .clone();
        });
        row.hasOurs = true;
        HImage hal;
        row.halMs = medianMs(iters, [&] {
            DistanceTransform(hreg, &hal, m, "false", gImage.width(),
                              gImage.height());
        });
        row.hasHal = true;
        const cv::Mat hmat = hImageToMat(hal);
        const ImgDiff d = diffMat(ours, hmat);
        row.pass = d.maxAbs == 0.0;
        row.metric = "max=" + f6(d.maxAbs) + " exact=" +
                     std::to_string(d.exact) + "/" +
                     std::to_string(d.total);
        addRow(row);
    }
}

void compareThreshold(int iters)
{
    Row row;
    row.group = "threshold";
    row.params = "Min=0 Max=128";
    hv::Region ours;
    row.oursMs = medianMs(iters, [&] { ours = hv::threshold(gImage, 0, 128); });
    row.hasOurs = true;
    HRegion hal;
    row.halMs = medianMs(iters, [&] { Threshold(gHImage, &hal, 0, 128); });
    row.hasHal = true;
    const hv::Region hvHal = hRegionToHv(hal);
    const hv::Region diff = hv::symmDifference(ours, hvHal);
    row.pass = diff.area() == 0;
    row.metric = "area " + std::to_string(ours.area()) + "/" +
                 std::to_string(hvHal.area()) + " symdiff=" +
                 std::to_string(diff.area());
    addRow(row);
}

void compareConnection(int iters)
{
    const hv::Region reg = hv::threshold(gImage, 0, 128);
    const HRegion hreg = hvToHRegion(reg);

    Row row;
    row.group = "connection";
    row.params = "connectivity=8 (from threshold 0..128)";
    std::vector<hv::Region> ours;
    row.oursMs = medianMs(iters, [&] { ours = hv::connection(reg, 8); });
    row.hasOurs = true;
    HObject hal;
    row.halMs = medianMs(iters, [&] { Connection(hreg, &hal); });
    row.hasHal = true;

    HTuple num;
    CountObj(hal, &num);
    std::vector<int64_t> halAreas;
    for (Hlong i = 1; i <= num[0].I(); ++i)
    {
        HObject one;
        SelectObj(hal, &one, i);
        HRegion hr(one);
        halAreas.push_back(hRegionToHv(hr).area());
    }
    std::vector<int64_t> ourAreas;
    for (const hv::Region& r : ours)
        ourAreas.push_back(r.area());
    std::sort(halAreas.begin(), halAreas.end());
    std::sort(ourAreas.begin(), ourAreas.end());
    row.pass = ourAreas == halAreas;
    row.metric = "count " + std::to_string(ours.size()) + "/" +
                 std::to_string((size_t)num[0].I()) +
                 " areasEqual=" + (ourAreas == halAreas ? "true" : "false");
    addRow(row);
}

void compareIntensity(int iters)
{
    const hv::Region reg =
        hv::Region::rectangle(0, 0, gImage.height() - 1, gImage.width() - 1);
    const HRegion hreg = hvToHRegion(reg);

    Row row;
    row.group = "intensity";
    row.params = "full image";
    hv::IntensityResult ours;
    row.oursMs = medianMs(iters, [&] { ours = hv::intensity(reg, gImage); });
    row.hasOurs = true;
    HTuple mean, dev;
    row.halMs = medianMs(iters, [&] { Intensity(hreg, gHImage, &mean, &dev); });
    row.hasHal = true;
    const double dm = std::fabs(ours.mean[0] - mean[0].D());
    const double dd = std::fabs(ours.deviation[0] - dev[0].D());
    row.pass = dm <= 1e-9 && dd <= 1e-9;
    row.metric = "mean diff=" + f6(dm) + " dev diff=" + f6(dd);
    addRow(row);
}

// ------------------------------------------------- 其余 7 个算子的对照组
// 说明：这些算子的 HALCON 对应结果不是图像，而是 XLD / 区域集合 / 数值，
// 因此各自的比较函数不同（见每个函数头部注释）。

std::vector<std::vector<cv::Point2d>> ourContourPoints(
    const std::vector<hv::XldCont>& cs, size_t* total)
{
    std::vector<std::vector<cv::Point2d>> out;
    for (const hv::XldCont& c : cs)
    {
        std::vector<cv::Point2d> pts;
        pts.reserve((size_t)c.size());
        for (size_t i = 0; i < (size_t)c.size(); ++i)
            pts.emplace_back((double)c.x((int)i), (double)c.y((int)i));
        if (total)
            *total += pts.size();
        out.push_back(std::move(pts));
    }
    return out;
}

/// threshold_sub_pix：亚像素等值线 XLD。逐链数/点数 + 最近点距离。
void compareThresholdSubPix(int iters)
{
    Row row;
    row.group = "threshold_sub_pix";
    row.params = "Threshold=128";
    std::vector<hv::XldCont> ours;
    row.oursMs = medianMs(iters, [&] { ours = hv::thresholdSubPix(gImage, 128.0); });
    row.hasOurs = true;
    HObject hal;
    row.halMs = medianMs(iters, [&] { ThresholdSubPix(gHImage, &hal, 128.0); });
    row.hasHal = true;

    size_t oursN = 0;
    const auto oursPts = ourContourPoints(ours, &oursN);
    const auto halPts = halconContourPoints(hal);
    size_t halN = 0;
    for (const auto& c : halPts)
        halN += c.size();
    const PointDiff d = nearestDistance(oursPts, halPts);
    row.pass = ours.size() == halPts.size() && oursN == halN && d.max <= 1e-6;
    row.metric = "chains " + std::to_string(ours.size()) + "/" +
                 std::to_string(halPts.size()) + " pts " +
                 std::to_string(oursN) + "/" + std::to_string(halN) +
                 " near mean=" + f6(d.mean) + " max=" + f6(d.max);
    addRow(row);
}

/// local_max_sub_pix / local_min_sub_pix：亚像素极值点集（顺序无意义，
/// 按集合比较：两侧互为最近点且最大距离 ≤1e-9）。
/// facet 与 gauss 两种 Filter 各一组：两者共用候选/阈值路径，只是二阶
/// 导数来源不同，可以区分“缺口在候选筛选”还是“在 facet 拟合”。
void compareLocalExtrema(bool isMax, int iters, const char* filter)
{
    // 诊断（默认关）：扫参用。HV_LE_SIGMA / HV_LE_THRESH 覆盖两侧参数，
    // 便于分辨「阈值语义错了」还是「导数尺度错了」（两侧同参数，仍是对拍）。
    double leSigma = 1.0, leThresh = 5.0;
    if (const char* e = std::getenv("HV_LE_SIGMA"))
        leSigma = std::atof(e);
    if (const char* e = std::getenv("HV_LE_THRESH"))
        leThresh = std::atof(e);
    char pbuf[160];
    std::snprintf(pbuf, sizeof(pbuf), "Filter=%s Sigma=%g Threshold=%g", filter,
                  leSigma, leThresh);

    Row row;
    row.group = isMax ? "local_max_sub_pix" : "local_min_sub_pix";
    row.params = pbuf;
    std::vector<hv::SubPixPoint> ours;
    row.oursMs = medianMs(iters, [&] {
        ours = isMax ? hv::localMaxSubPix(gImage, filter, leSigma, leThresh)
                     : hv::localMinSubPix(gImage, filter, leSigma, leThresh);
    });
    row.hasOurs = true;
    HTuple hr, hc;
    row.halMs = medianMs(iters, [&] {
        if (isMax)
            LocalMaxSubPix(gHImage, filter, leSigma, leThresh, &hr, &hc);
        else
            LocalMinSubPix(gHImage, filter, leSigma, leThresh, &hr, &hc);
    });
    row.hasHal = true;

    std::vector<std::vector<cv::Point2d>> oursPts(1), halPts(1);
    for (const hv::SubPixPoint& p : ours)
        oursPts[0].emplace_back(p.col, p.row);
    for (Hlong i = 0; i < hr.Length(); ++i)
        halPts[0].emplace_back(hc[i].D(), hr[i].D());
    const PointDiff d1 = nearestDistance(oursPts, halPts);
    const PointDiff d2 = nearestDistance(halPts, oursPts);
    const double m = std::max(d1.max, d2.max);
    // 点数必须逐点一致。位置容差：gauss 与 facet 两条路径的亚像素公式都已
    // 按 CIPCriticalPoints.c 的 IPDetectCritical* 逐位复刻（todo §G.52/§G.53），
    // 残差只剩上游浮点：gauss 用 derivate_gauss（max 1.5e-5…2.5e-5）、
    // facet 用同族平滑 + 3×3 facet 平面（1 ULP 量级）。实测两图最大
    // bothDirMax <= 6.2e-5（含 7 组 sigma/threshold 扫参），故取 1e-3。
    const double tol = 1e-3;
    row.pass = ours.size() == (size_t)hr.Length() && m <= tol;
    row.metric = "points " + std::to_string(ours.size()) + "/" +
                 std::to_string((size_t)hr.Length()) + " bothDirMax=" + f6(m);
    addRow(row);
}

/// select_shape：从 connection(threshold) 的 1481 个分量里按 area 选。
/// 比较选中的数量与面积多重集（顺序无意义）。
void compareSelectShape(int iters)
{
    const hv::Region reg = hv::threshold(gImage, 0, 128);
    const std::vector<hv::Region> comps = hv::connection(reg, 8);
    const HRegion hreg = hvToHRegion(reg);
    HObject hcomp;
    Connection(hreg, &hcomp);

    Row row;
    row.group = "select_shape";
    row.params = "feature=area 20<=a<=1e9 (from connection)";
    std::vector<hv::Region> ours;
    row.oursMs = medianMs(iters, [&] {
        ours = hv::selectShape(comps, {"area"}, "and", {20.0}, {1e9});
    });
    row.hasOurs = true;
    HObject hsel;
    row.halMs = medianMs(iters, [&] {
        SelectShape(hcomp, &hsel, "area", "and", 20.0, 1e9);
    });
    row.hasHal = true;

    HTuple num;
    CountObj(hsel, &num);
    std::vector<int64_t> halAreas;
    for (Hlong i = 1; i <= num[0].I(); ++i)
    {
        HObject one;
        SelectObj(hsel, &one, i);
        HRegion hro(one);
        halAreas.push_back(hRegionToHv(hro).area());
    }
    std::vector<int64_t> ourAreas;
    for (const hv::Region& r : ours)
        ourAreas.push_back(r.area());
    std::sort(halAreas.begin(), halAreas.end());
    std::sort(ourAreas.begin(), ourAreas.end());
    row.pass = ourAreas == halAreas;
    row.metric = "selected " + std::to_string(ours.size()) + "/" +
                 std::to_string((size_t)num[0].I()) +
                 " areasEqual=" + (ourAreas == halAreas ? "true" : "false");
    addRow(row);
}

/// shape_trans：'convex' 凸包（区域逐 run 比较）。
void compareShapeTrans(int iters)
{
    const hv::Region reg = hv::threshold(gImage, 0, 128);
    const HRegion hreg = hvToHRegion(reg);

    Row row;
    row.group = "shape_trans";
    row.params = "Type=convex (from threshold 0..128)";
    hv::Region ours;
    row.oursMs = medianMs(iters, [&] {
        ours = hv::shapeTrans(reg, "convex", gImage.width(), gImage.height());
    });
    row.hasOurs = true;
    HObject hal;
    row.halMs = medianMs(iters, [&] { ShapeTrans(hreg, &hal, "convex"); });
    row.hasHal = true;
    const hv::Region hvHal = hRegionToHv(HRegion(hal));
    const hv::Region diff = hv::symmDifference(ours, hvHal);
    row.pass = diff.area() == 0;
    row.metric = "area " + std::to_string(ours.area()) + "/" +
                 std::to_string(hvHal.area()) + " symdiff=" +
                 std::to_string(diff.area());
    addRow(row);
}

/// fill_up：填孔（区域逐 run 比较）。
void compareFillUp(int iters)
{
    const hv::Region reg = hv::threshold(gImage, 0, 128);
    const HRegion hreg = hvToHRegion(reg);

    Row row;
    row.group = "fill_up";
    row.params = "from threshold 0..128";
    hv::Region ours;
    row.oursMs = medianMs(iters, [&] { ours = hv::fillUp(reg); });
    row.hasOurs = true;
    HObject hal;
    row.halMs = medianMs(iters, [&] { FillUp(hreg, &hal); });
    row.hasHal = true;
    const hv::Region hvHal = hRegionToHv(HRegion(hal));
    const hv::Region diff = hv::symmDifference(ours, hvHal);
    row.pass = diff.area() == 0;
    row.metric = "area " + std::to_string(ours.area()) + "/" +
                 std::to_string(hvHal.area()) + " symdiff=" +
                 std::to_string(diff.area());
    addRow(row);
}

/// region_features：逐特征数值比较（相对差 ≤1e-9 视为一致，HALCON 用
/// double 计算，某些特征有 1e-12 级差异）。
void compareRegionFeatures(int iters)
{
    const hv::Region reg = hv::threshold(gImage, 0, 128);
    const HRegion hreg = hvToHRegion(reg);
    const std::vector<std::string> feats = {
        "area",      "row",       "column",    "width",   "height",
        "circularity", "compactness", "contlength", "row1", "column1"};

    Row row;
    row.group = "region_features";
    row.params = "threshold 0..128 的 10 个特征";
    std::vector<double> ours;
    row.oursMs = medianMs(iters, [&] { ours = hv::regionFeatures(reg, feats); });
    row.hasOurs = true;
    HTuple hfeat;
    for (const std::string& f : feats)
        hfeat.Append(HTuple(f.c_str()));
    HTuple hval;
    // 注意：HALCON 把特征结果缓存在区域的 RL 结构里，对同一句柄重复调用
    // 只要几微秒（ratio 会变成上千倍），无法直接比较。这里每次重建一个新
    // 句柄来强制重算，并单独测出建区域的耗时后扣除，得到 HALCON 的首次
    // 计算成本估计。
    const double tGen = medianMs(iters, [&] { HRegion tmp = hvToHRegion(reg); });
    const double tAll = medianMs(iters, [&] {
        const HRegion fresh = hvToHRegion(reg);
        RegionFeatures(fresh, hfeat, &hval);
    });
    row.halMs = tAll > tGen ? tAll - tGen : tAll;
    row.hasHal = true;

    double worst = 0.0;
    std::string worstName;
    int bad = 0;
    for (size_t i = 0; i < feats.size(); ++i)
    {
        const double a = ours[i];
        const double b = hval[i].D();
        const double den = std::max(1.0, std::fabs(b));
        const double rel = std::fabs(a - b) / den;
        if (rel > 1e-9)
        {
            ++bad;
            if (rel > worst)
            {
                worst = rel;
                worstName = feats[i];
            }
        }
    }
    row.pass = bad == 0;
    row.metric = bad == 0
                     ? ("10/10 一致（HALCON 按句柄缓存，halMs 已扣除建区域 "
                        + f2(tGen) + " ms）")
                     : (std::to_string(bad) + "/10 不一致，worst " + worstName +
                        " rel=" + f6(worst));
    addRow(row);
}

// ---------------------------------------------------------------- 报告
std::string renderReport()
{
    std::ostringstream os;
    os << "# HALCON 20.11 对照报告\n\n";
    os << "- 输入：" << gInputDesc << "\n";
    os << "- 生成：vision_compare（本实现 vs HALCON 20.11）\n";
    os << "- 说明：`ratio = ours/HALCON`，<1 表示我们更快；"
          "图像 `max` 为最大绝对差，XLD 为最近点距离（px）。\n\n";
    os << "| 组 | 参数 | 我们 ms | HALCON ms | 比值 | 精度 | 判定 |\n";
    os << "|---|---|---:|---:|---:|---|---|\n";
    int pass = 0;
    for (const Row& r : gRows)
    {
        const std::string ratio =
            (r.hasOurs && r.hasHal && r.halMs > 0) ? f2(r.oursMs / r.halMs)
                                                   : "-";
        os << "| " << r.group << " | " << r.params << " | "
           << (r.hasOurs ? f2(r.oursMs) : "-") << " | "
           << (r.hasHal ? f2(r.halMs) : "-") << " | " << ratio << " | "
           << r.metric << " | " << (r.pass ? "PASS" : "DIFF") << " |\n";
        if (r.pass)
            ++pass;
    }
    os << "\n合计：" << pass << "/" << gRows.size() << " 项在容差内。\n";
    return os.str();
}

std::string jsonEscape(const std::string& s)
{
    std::string o;
    o.reserve(s.size() + 8);
    for (char c : s)
    {
        switch (c)
        {
        case '"': o += "\\\""; break;
        case '\\': o += "\\\\"; break;
        case '\n': o += "\\n"; break;
        case '\r': o += "\\r"; break;
        case '\t': o += "\\t"; break;
        default: o += c;
        }
    }
    return o;
}

/// 机器可读结果（CI/回归比对用）。
std::string renderJson()
{
    std::ostringstream os;
    os << "{\n  \"input\": \"" << jsonEscape(gInputDesc) << "\",\n";
    os << "  \"rows\": [\n";
    for (size_t i = 0; i < gRows.size(); ++i)
    {
        const Row& r = gRows[i];
        os << "    {\"group\":\"" << jsonEscape(r.group) << "\",\"params\":\""
           << jsonEscape(r.params) << "\",\"ours_ms\":"
           << (r.hasOurs ? r.oursMs : 0.0) << ",\"halcon_ms\":"
           << (r.hasHal ? r.halMs : 0.0) << ",\"pass\":"
           << (r.pass ? "true" : "false") << ",\"metric\":\""
           << jsonEscape(r.metric) << "\"}";
        os << (i + 1 < gRows.size() ? ",\n" : "\n");
    }
    os << "  ]\n}\n";
    return os.str();
}

struct Options
{
    std::string input;
    std::string out = "compare_report.md";
    std::string only;
    std::string jsonOut;
    std::string noiseMethods;
    std::string dumpAmp; // 诊断：写出 deriche2 byte amp（与 HALCON 内部 oracle 对拍）
    int w = 512, h = 512;
    int iters = 10;
    double noisePercent = 20.0; // estimate_noise 的 Percent（两侧用同一个值）
    bool halcon1t = false;
    bool failOnDiff = false; // 任一非 PASS 项 -> 退出码 1（CI/ctest 用）
};

bool selected(const Options& opt, const std::string& group)
{
    if (opt.only.empty())
        return true;
    size_t start = 0;
    while (start <= opt.only.size())
    {
        const size_t comma = opt.only.find(',', start);
        const std::string item = opt.only.substr(
            start, comma == std::string::npos ? std::string::npos
                                              : comma - start);
        std::string a = item, b = group;
        std::transform(a.begin(), a.end(), a.begin(), ::tolower);
        std::transform(b.begin(), b.end(), b.begin(), ::tolower);
        if (a == b)
            return true;
        if (comma == std::string::npos)
            break;
        start = comma + 1;
    }
    return false;
}

void usage()
{
    std::printf(
        "vision_compare [--input img] [--w N] [--h N] [--iters N]\n"
        "               [--out report.md] [--json result.json]\n"
        "               [--only gauss_filter,...] [--halcon-1t]\n"
        "               [--noise-methods foerstner,immerkaer]\n"
        "               [--fail-on-diff]\n");
}

} // namespace

int runCompareCli(int argc, char** argv)
{
    std::setvbuf(stdout, nullptr, _IONBF, 0);
    Options opt;
    for (int i = 1; i < argc; ++i)
    {
        if (!std::strcmp(argv[i], "--input") && i + 1 < argc)
            opt.input = argv[++i];
        else if (!std::strcmp(argv[i], "--w") && i + 1 < argc)
            opt.w = std::atoi(argv[++i]);
        else if (!std::strcmp(argv[i], "--h") && i + 1 < argc)
            opt.h = std::atoi(argv[++i]);
        else if (!std::strcmp(argv[i], "--iters") && i + 1 < argc)
            opt.iters = std::atoi(argv[++i]);
        else if (!std::strcmp(argv[i], "--out") && i + 1 < argc)
            opt.out = argv[++i];
        else if (!std::strcmp(argv[i], "--only") && i + 1 < argc)
            opt.only = argv[++i];
        else if (!std::strcmp(argv[i], "--json") && i + 1 < argc)
            opt.jsonOut = argv[++i];
        else if (!std::strcmp(argv[i], "--noise-methods") && i + 1 < argc)
            opt.noiseMethods = argv[++i];
        else if (!std::strcmp(argv[i], "--dump-amp") && i + 1 < argc)
            opt.dumpAmp = argv[++i];
        else if (!std::strcmp(argv[i], "--noise-percent") && i + 1 < argc)
            opt.noisePercent = std::atof(argv[++i]);
        else if (!std::strcmp(argv[i], "--fail-on-diff"))
            opt.failOnDiff = true;
        else if (!std::strcmp(argv[i], "--halcon-1t"))
            opt.halcon1t = true;
        else if (!std::strcmp(argv[i], "--help") ||
                 !std::strcmp(argv[i], "-h"))
        {
            usage();
            return 0;
        }
        else
        {
            usage();
            return 2;
        }
    }

    try
    {
        if (opt.halcon1t)
            SetSystem("thread_num", 1);
        gNoiseMethods = opt.noiseMethods;
        gNoisePercent = opt.noisePercent;

        // ---- 输入
        if (!opt.input.empty())
        {
            std::string err;
            if (!vision::loadGray(opt.input, gGray, err) || gGray.empty())
            {
                std::fprintf(stderr, "vision_compare: 读图失败 %s: %s\n",
                             opt.input.c_str(), err.c_str());
                return 2;
            }
            const size_t slash = opt.input.find_last_of("\\/");
            gInputDesc = (slash == std::string::npos ? opt.input
                                                     : opt.input.substr(slash + 1)) +
                         " (" + std::to_string(gGray.cols) + "x" +
                         std::to_string(gGray.rows) + ")";
        }
        else
        {
            gGray.create(opt.h, opt.w, CV_8U);
            for (int r = 0; r < opt.h; ++r)
                for (int c = 0; c < opt.w; ++c)
                    gGray.at<uchar>(r, c) =
                        (uchar)((r * 37 + c * 53 + 11) & 0xFF);
            gInputDesc = "synthetic " + std::to_string(opt.w) + "x" +
                         std::to_string(opt.h) +
                         " (r*37+c*53+11 & 0xFF)";
        }
        gImage = hv::Image::fromMat(gGray);
        gHImage = matToHImage(gGray);
        gGray.convertTo(gReal, CV_32F);

        // 诊断：写出本实现的 deriche2 byte amp（IPFBVDEAmpPhi 模型），
        // 与 probe_amp_file 导出的 HALCON 内部 amp 逐值对拍。
        if (!opt.dumpAmp.empty())
        {
            // 同时写两条链路：主文件 = IPCDCorrection 91 项 CD 表
            // (cdByteTable)，`<path>.sec` = 3143 项毫弧度 sec 表。
            // 两者分别对拍 HALCON 内部 IPEdges 的 a10=1 / a10=0 输出。
            for (int variant = 0; variant < 2; ++variant)
            {
                const bool cd = (variant == 0);
                const cv::Mat amp =
                    hv::deriche2Amplitude(gGray, 0.5, true, false, cd);
                const std::string path =
                    cd ? opt.dumpAmp : opt.dumpAmp + ".sec";
                FILE* f = std::fopen(path.c_str(), "w");
                if (!f)
                {
                    std::fprintf(stderr, "cannot write %s\n", path.c_str());
                    return 2;
                }
                std::fprintf(f, "%d %d\n", amp.cols, amp.rows);
                for (int r = 0; r < amp.rows; ++r)
                {
                    for (int c = 0; c < amp.cols; ++c)
                        std::fprintf(f, "%.6f ", amp.at<double>(r, c));
                    std::fprintf(f, "\n");
                }
                std::fclose(f);
                std::printf("amp(%s) -> %s (%dx%d)\n", cd ? "cd" : "sec",
                            path.c_str(), amp.cols, amp.rows);
            }
            return 0;
        }

#ifdef _OPENMP
        if (std::getenv("HV_COMPARE_PROF"))
            std::fprintf(stderr, "[compare] omp_max_threads=%d\n",
                         omp_get_max_threads());
#endif

        std::printf("vision_compare: %s iters=%d\n", gInputDesc.c_str(),
                    opt.iters);

        if (selected(opt, "gauss_filter"))
        {
            const int sizes[] = {3, 5, 7, 9, 11};
            compareGauss(sizes, 5, opt.iters);
        }
        if (selected(opt, "smooth_image"))
            compareSmooth(opt.iters);
        if (selected(opt, "sobel_amp"))
            compareSobel(opt.iters);
        if (selected(opt, "derivate_gauss"))
            compareDeriv(opt.iters);
        if (selected(opt, "edges_image"))
            compareAmp(opt.iters);
        if (selected(opt, "edges_sub_pix"))
            compareEdges(opt.iters);
        if (selected(opt, "lines_gauss"))
            compareLines(opt.iters);
        if (selected(opt, "threshold"))
            compareThreshold(opt.iters);
        if (selected(opt, "boundary"))
            compareBoundary(opt.iters);
        if (selected(opt, "distance_transform"))
            compareDistance(opt.iters);
        if (selected(opt, "estimate_noise"))
            compareNoise(opt.iters);
        if (selected(opt, "connection"))
            compareConnection(opt.iters);
        if (selected(opt, "intensity"))
            compareIntensity(opt.iters);
        if (selected(opt, "threshold_sub_pix"))
            compareThresholdSubPix(opt.iters);
        if (selected(opt, "local_max_sub_pix"))
        {
            compareLocalExtrema(true, opt.iters, "facet");
            compareLocalExtrema(true, opt.iters, "gauss");
        }
        if (selected(opt, "local_min_sub_pix"))
        {
            compareLocalExtrema(false, opt.iters, "facet");
            compareLocalExtrema(false, opt.iters, "gauss");
        }
        if (selected(opt, "select_shape"))
            compareSelectShape(opt.iters);
        if (selected(opt, "shape_trans"))
            compareShapeTrans(opt.iters);
        if (selected(opt, "fill_up"))
            compareFillUp(opt.iters);
        if (selected(opt, "region_features"))
            compareRegionFeatures(opt.iters);

        const std::string report = renderReport();
        std::ofstream f(opt.out.c_str(), std::ios::binary);
        if (f)
            f.write(report.data(), (std::streamsize)report.size());
        if (!opt.jsonOut.empty())
        {
            std::ofstream jf(opt.jsonOut.c_str(), std::ios::binary);
            if (jf)
            {
                const std::string js = renderJson();
                jf.write(js.data(), (std::streamsize)js.size());
            }
        }
        std::printf("\n%s\n", report.c_str());
        std::printf("report -> %s\n", opt.out.c_str());

        if (opt.failOnDiff)
        {
            size_t fails = 0;
            for (const Row& r : gRows)
                if (!r.pass)
                    ++fails;
            if (fails)
            {
                std::fprintf(stderr,
                             "vision_compare: %zu case(s) outside tolerance\n",
                             fails);
                return 1;
            }
            std::printf("vision_compare: all %zu case(s) within tolerance\n",
                        gRows.size());
        }
        return 0;
    }
    catch (const HException& e)
    {
        std::fprintf(stderr, "HALCON error: %s\n", e.ErrorMessage().Text());
        return 1;
    }
    catch (const std::exception& e)
    {
        std::fprintf(stderr, "error: %s\n", e.what());
        return 1;
    }
}
