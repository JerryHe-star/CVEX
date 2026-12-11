// vision_tests bench：sobel_amp / intensity 的吞吐基准。
//
// 与 HALCON 20.11 的对比使用相同输入（buf[r*W+c] = (r*37 + c*53 + 11) & 0xFF）
// 与相同迭代方式（HALCON 侧见 _work/rt_probe/gauss_probe/probe_bench_sobel.cpp）。
//
// 用法：
//   vision_tests bench [--w 512] [--h 512] [--iters 30]
//                      [--op all|sobel|intensity|file|alloc|copy|copy2|par]
//                      [--input path]
//
// 输出：每个算子的中位耗时（ms/次）与等效吞吐（MPix/s）。
// `--input` 指定真实图片（BGR→gray）；`--op file` 在真实图上测
// sobel_amp 的 6 种 FilterType 以及 10×10=100 个小矩形的 intensity 总耗时。
// `alloc/copy/copy2/par` 是诊断用基准（分配成本、新/复用缓冲的拷贝、
// 并行求和），用于解释与 HALCON 的差距来源。
#include "bench_cli.h"

#include "edges_sub_pix.h"
#include "intensity.h"
#include "metrology.h"
#include "sobel_amp.h"
#include "vision_io.h"
#include "hv_types.h"

#ifdef _WIN32
#define NOMINMAX
#include <windows.h>
#endif

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

namespace {

using Clock = std::chrono::steady_clock;

double medianMs(std::vector<double> v)
{
    if (v.empty())
        return 0.0;
    std::sort(v.begin(), v.end());
    const size_t n = v.size();
    return (n % 2) ? v[n / 2] : 0.5 * (v[n / 2 - 1] + v[n / 2]);
}

template <typename F>
void runCase(const char* name, int w, int h, int iters, F&& fn)
{
    volatile long sink = 0;
    fn(sink); // warmup
    std::vector<double> ms;
    ms.reserve((size_t)iters);
    for (int i = 0; i < iters; ++i)
    {
        const auto t0 = Clock::now();
        fn(sink);
        const auto t1 = Clock::now();
        ms.push_back(
            std::chrono::duration<double, std::milli>(t1 - t0).count());
    }
    const double med = medianMs(ms);
    const double mps = (double)w * h / (med * 1000.0);
    std::printf("%-24s %8.3f ms  %8.2f MPix/s\n", name, med, mps);
}

/// 只报中位耗时（1D 测量用：MPix/s 没有意义）。
template <typename F>
double medianMsOp(int iters, F&& fn)
{
    volatile long sink = 0;
    for (int i = 0; i < 3; ++i)
        fn(sink); // warmup
    std::vector<double> ms;
    ms.reserve((size_t)iters);
    for (int i = 0; i < iters; ++i)
    {
        const auto t0 = Clock::now();
        fn(sink);
        const auto t1 = Clock::now();
        ms.push_back(
            std::chrono::duration<double, std::milli>(t1 - t0).count());
    }
    return medianMs(ms);
}

} // namespace

int runBenchCli(int argc, char** argv)
{
    int w = 512, h = 512, iters = 30;
    std::string op = "all";
    std::string inputPath;
    int measuresOverride = 0;
    double roiRow = 0.0, roiCol = 0.0;
    double roiPhi = 1.5707963267948966;
    double roiL1 = 0.0, roiL2 = 5.0;
    for (int i = 1; i < argc; ++i)
    {
        if (!std::strcmp(argv[i], "--w") && i + 1 < argc)
            w = std::atoi(argv[++i]);
        else if (!std::strcmp(argv[i], "--h") && i + 1 < argc)
            h = std::atoi(argv[++i]);
        else if (!std::strcmp(argv[i], "--iters") && i + 1 < argc)
            iters = std::atoi(argv[++i]);
        else if (!std::strcmp(argv[i], "--op") && i + 1 < argc)
            op = argv[++i];
        else if (!std::strcmp(argv[i], "--measures") && i + 1 < argc)
            measuresOverride = std::atoi(argv[++i]);
        else if (!std::strcmp(argv[i], "--input") && i + 1 < argc)
            inputPath = argv[++i];
        else if (!std::strcmp(argv[i], "--row") && i + 1 < argc)
            roiRow = std::atof(argv[++i]);
        else if (!std::strcmp(argv[i], "--col") && i + 1 < argc)
            roiCol = std::atof(argv[++i]);
        else if (!std::strcmp(argv[i], "--phi") && i + 1 < argc)
            roiPhi = std::atof(argv[++i]);
        else if (!std::strcmp(argv[i], "--l1") && i + 1 < argc)
            roiL1 = std::atof(argv[++i]);
        else if (!std::strcmp(argv[i], "--l2") && i + 1 < argc)
            roiL2 = std::atof(argv[++i]);
        else
        {
            std::printf("usage: vision_tests bench [--w N] [--h N] "
                        "[--iters N] [--op all|sobel|intensity|edges|file|"
                        "metrology|measure] [--measures N] "
                        "[--row R] [--col C] [--phi P] [--l1 L1] [--l2 L2] "
                        "[--input path]\n");
            return 2;
        }
    }
    if (w <= 0 || h <= 0 || iters <= 0)
    {
        std::printf("bench: invalid size/iters\n");
        return 2;
    }

    if (const char* th = std::getenv("BENCH_THREADS"))
        cv::setNumThreads(std::atoi(th));
    std::printf("threads=%d\n", cv::getNumThreads());
    cv::Mat img;
    if (!inputPath.empty())
    {
        cv::Mat color = cv::imread(inputPath, cv::IMREAD_COLOR);
        if (color.empty())
        {
            std::printf("bench: cannot read %s\n", inputPath.c_str());
            return 2;
        }
        cv::cvtColor(color, img, cv::COLOR_BGR2GRAY);
        h = img.rows;
        w = img.cols;
        std::printf("input %s: %dx%d (gray)\n", inputPath.c_str(), w, h);
    }
    else
    {
        img.create(h, w, CV_8U);
        for (int r = 0; r < h; ++r)
            for (int c = 0; c < w; ++c)
                img.at<uchar>(r, c) = (uchar)((r * 37 + c * 53 + 11) & 0xFF);
    }
    const hv::Image image = hv::Image::fromMat(img);

    std::printf("bench %dx%d iters=%d\n", w, h, iters);
    if (op == "file")
    {
        // 真实图的 sobel_amp（6 种 FilterType）与 10×10=100 个小矩形的
        // intensity 总耗时。
        const char* filters[] = {"x", "y", "sum_abs", "sum_sqrt",
                                 "thin_sum_abs", "thin_max_abs"};
        for (const char* f : filters)
        {
            char name[64];
            std::snprintf(name, sizeof(name), "sobel_amp %s 3", f);
            runCase(name, w, h, iters, [&](volatile long& sink) {
                hv::Image out = hv::sobelAmp(image, f, 3);
                sink += out.plane0().at<uint8_t>(0, 0);
            });
        }
        std::vector<hv::Region> cells;
        cells.reserve(100);
        for (int gy = 0; gy < 10; ++gy)
            for (int gx = 0; gx < 10; ++gx)
            {
                const int r0 = (int)((long long)gy * h / 10);
                const int r1 = (int)((long long)(gy + 1) * h / 10) - 1;
                const int c0 = (int)((long long)gx * w / 10);
                const int c1 = (int)((long long)(gx + 1) * w / 10) - 1;
                cells.push_back(hv::Region::rectangle(r0, c0, r1, c1));
            }
        runCase("intensity 100 rects", w, h, iters,
                [&](volatile long& sink) {
                    std::vector<hv::IntensityResult> res =
                        hv::intensity(cells, image);
                    double acc = 0.0;
                    for (const hv::IntensityResult& r : res)
                        acc += r.mean[0];
                    sink += (long)acc;
                });
        runCase("intensity 100 rects loop", w, h, iters,
                [&](volatile long& sink) {
                    double acc = 0.0;
                    for (const hv::Region& reg : cells)
                    {
                        hv::IntensityResult r = hv::intensity(reg, image);
                        acc += r.mean[0];
                    }
                    sink += (long)acc;
                });
        return 0;
    }
    if (op == "all" || op == "sobel")
    {
        const char* filters[] = {"x", "y", "sum_abs", "sum_sqrt",
                                 "thin_sum_abs", "thin_max_abs"};
        for (const char* f : filters)
        {
            char name[64];
            std::snprintf(name, sizeof(name), "sobel_amp %s 3", f);
            runCase(name, w, h, iters, [&](volatile long& sink) {
                hv::Image out = hv::sobelAmp(image, f, 3);
                sink += out.plane0().at<uint8_t>(0, 0);
            });
        }
    }
    if (op == "copy2")
    {
        cv::Mat persistent(h, w, CV_8U);
        runCase("copy persistent", w, h, iters, [&](volatile long& sink) {
            cv::parallel_for_(cv::Range(0, h), [&](const cv::Range& range) {
                for (int r = range.start; r < range.end; ++r)
                    std::memcpy(persistent.ptr<uint8_t>(r), img.ptr<uint8_t>(r),
                                (size_t)w);
            });
            sink += persistent.at<uint8_t>(0, 0);
        });
        return 0;
    }
    if (op == "copy")
    {
        runCase("parallel copy", w, h, iters, [&](volatile long& sink) {
            hv::Image out = hv::Image::create(hv::PixelType::Byte, w, h, false);
            cv::parallel_for_(cv::Range(0, h), [&](const cv::Range& range) {
                for (int r = range.start; r < range.end; ++r)
                    std::memcpy(out.plane0().ptr<uint8_t>(r),
                                img.ptr<uint8_t>(r), (size_t)w);
            });
            sink += out.plane0().at<uint8_t>(0, 0);
        });
        return 0;
    }
    if (op == "par")
    {
        std::vector<int> a((size_t)w * h, 1);
        runCase("parallel sum", w, h, iters, [&](volatile long& sink) {
            long long total = 0;
            cv::parallel_for_(cv::Range(0, h), [&](const cv::Range& range) {
                long long local = 0;
                for (int r = range.start; r < range.end; ++r)
                    for (int c = 0; c < w; ++c) local += a[(size_t)r * w + c];
                total += local;
            });
            sink += (long)total;
        });
        return 0;
    }
    if (op == "alloc")
    {
        runCase("alloc byte", w, h, iters, [&](volatile long& sink) {
            hv::Image out = hv::Image::create(hv::PixelType::Byte, w, h, false);
            sink += out.plane0().at<uint8_t>(0, 0);
        });
        return 0;
    }
    if (op == "all" || op == "intensity")
    {
        const hv::Region full = hv::Region::rectangle(0, 0, h - 1, w - 1);
        runCase("intensity full", w, h, iters, [&](volatile long& sink) {
            hv::IntensityResult r = hv::intensity(full, image);
            sink += (long)r.mean[0];
        });
        const hv::Region quarter =
            hv::Region::rectangle(0, 0, h / 2 - 1, w / 2 - 1);
        runCase("intensity quarter", w / 2, h / 2, iters,
                [&](volatile long& sink) {
                    hv::IntensityResult r = hv::intensity(quarter, image);
                    sink += (long)r.mean[0];
                });
    }
    if (op == "edges")
    {
        // edges_sub_pix：与 HALCON 对比见
        // _work/rt_probe/gauss_probe/probe_bench_edges.cpp（同一合成图、
        // 同一参数、同样取中位耗时）。Alpha=1、Low=20、High=40。
        const char* filters[] = {"sobel", "shen", "deriche2", "deriche1",
                                 "lanser2"};
        for (const char* f : filters)
        {
            char name[64];
            std::snprintf(name, sizeof(name), "edges_sub_pix %s", f);
            size_t lastObj = 0, lastPts = 0;
            runCase(name, w, h, iters, [&](volatile long& sink) {
                const std::vector<hv::XldCont> e =
                    hv::edgesSubPix(image, f, 1.0, 20.0, 40.0);
                size_t n = 0;
                for (const hv::XldCont& c : e)
                    n += c.size();
                lastObj = e.size();
                lastPts = n;
                sink += (long)(e.size() * 100000 + n);
            });
            std::printf("    %-20s objs=%zu pts=%zu\n", f, lastObj, lastPts);
        }
        return 0;
    }
    if (op == "metrology")
    {
#ifdef _WIN32
        // 与 HALCON speed probe 相同：固定到 CPU 0，减少迁移噪声。
        SetThreadAffinityMask(GetCurrentThread(), 1);
#endif
        struct MCase
        {
            const char* name;
            const char* file;
            hv::MetrologyShape shape;
            std::vector<double> params;
            int numMeasures;
            double l1, l2;
        };
        const std::vector<MCase> cases = {
            {"circle", "circle.png", hv::MetrologyShape::Circle,
             {64.3, 63.6, 20.4}, 12, 10, 3},
            {"rect", "rect.png", hv::MetrologyShape::Rectangle2,
             {64.1, 63.9, 0.3, 30.2, 17.6}, 16, 8, 3},
            {"ellipse", "ellipse.png", hv::MetrologyShape::Ellipse,
             {63.8, 64.2, 0.4, 28.3, 13.7}, 16, 5, 3},
            {"line", "line.png", hv::MetrologyShape::Line,
             {57.1, 30.0, 71.3, 100.0}, 12, 10, 3},
        };
        for (const MCase& c : cases)
        {
            cv::Mat gray;
            std::string err;
            const std::string path =
                std::string(VISION_SOURCE_DIR) + "/tests/data/metrology/" +
                c.file;
            if (!vision::loadGray(path, gray, err) || gray.empty())
            {
                std::printf("bench: cannot read %s: %s\n", path.c_str(),
                            err.c_str());
                return 2;
            }
            hv::Image mimg = hv::Image::fromMat(gray);
            hv::MetrologyObjectParams gp;
            gp.numMeasures =
                measuresOverride > 0 ? measuresOverride : c.numMeasures;
            char name[96];

            std::snprintf(name, sizeof(name), "metrology create+add %s", c.name);
            runCase(name, mimg.width(), mimg.height(), iters,
                    [&](volatile long& sink) {
                        hv::MetrologyModel m;
                        m.setImageSize(mimg.width(), mimg.height());
                        m.addObject(c.shape, c.params, c.l1, c.l2, 1.0, 30.0,
                                    gp);
                        sink += m.objectCount();
                    });

            hv::MetrologyModel model;
            model.setImageSize(mimg.width(), mimg.height());
            model.addObject(c.shape, c.params, c.l1, c.l2, 1.0, 30.0, gp);
            model.apply(mimg); // warmup
            std::snprintf(name, sizeof(name), "metrology apply %s", c.name);
            runCase(name, mimg.width(), mimg.height(), iters,
                    [&](volatile long& sink) {
                        model.apply(mimg);
                        sink += (long)model.object(0).results().size();
                    });

            std::snprintf(name, sizeof(name), "metrology result %s", c.name);
            runCase(name, mimg.width(), mimg.height(), iters,
                    [&](volatile long& sink) {
                        const std::vector<double> r =
                            model.object(0).resultParams(0);
                        sink += (long)r.size();
                    });

            std::snprintf(name, sizeof(name), "metrology contour %s", c.name);
            runCase(name, mimg.width(), mimg.height(), iters,
                    [&](volatile long& sink) {
                        const std::vector<hv::XldCont> cs =
                            model.object(0).resultContours(0, 1.5);
                        sink += (long)cs.size() + (long)cs[0].size();
                    });
        }
        return 0;
    }
    if (op == "measure")
    {
#ifdef _WIN32
        // 与 HALCON speed probe 相同：固定到 CPU 0。
        SetThreadAffinityMask(GetCurrentThread(), 1);
        SetPriorityClass(GetCurrentProcess(), HIGH_PRIORITY_CLASS);
#endif
        if (inputPath.empty())
        {
            // 合成横条纹（与 HALCON 探针共用同一几何，内容只影响边缘数量）。
            img.create(h, w, CV_8UC1);
            for (int r = 0; r < h; ++r)
                for (int c = 0; c < w; ++c)
                {
                    const int band = (r / 40) % 2;
                    img.at<uint8_t>(r, c) = uint8_t(band ? 40 : 200);
                }
        }
        hv::Image mimg = hv::Image::fromMat(img);
        const int iw = mimg.width(), ih = mimg.height();
        const double row = roiRow > 0.0 ? roiRow : 0.5 * double(ih);
        const double col = roiCol > 0.0 ? roiCol : 0.5 * double(iw);
        const double l1 =
            roiL1 > 0.0 ? roiL1 : std::max(1.0, 0.5 * double(ih) - 20.0);
        const double l2 = roiL2;
        std::printf("measure roi: row=%.3f col=%.3f phi=%.4f l1=%.3f l2=%.3f "
                    "image=%dx%d threads=%d\n",
                    row, col, roiPhi, l1, l2, iw, ih, cv::getNumThreads());

        hv::MeasureStore::instance().clear();
        const double genMs = medianMsOp(iters, [&](volatile long& sink) {
            const int hd = hv::genMeasureRectangle2(
                row, col, roiPhi, l1, l2, iw, ih,
                hv::MetrologyInterpolation::Bilinear);
            sink += hd;
            hv::closeMeasure(hd);
        });
        std::printf("%-24s %8.4f ms\n", "gen_measure_rectangle2", genMs);

        const int handle = hv::genMeasureRectangle2(
            row, col, roiPhi, l1, l2, iw, ih,
            hv::MetrologyInterpolation::Bilinear);

        // 先把 CPU 频率拉到稳定状态（小图只有几十微秒，冷启动会明显偏高）。
        {
            volatile long warm = 0;
            const auto t0 = Clock::now();
            while (std::chrono::duration<double, std::milli>(Clock::now() - t0)
                       .count() < 120.0)
            {
                const hv::MeasurePosResult r = hv::measurePos(
                    mimg, handle, 1.5, 30, hv::MetrologyTransition::All,
                    hv::MetrologySelect::All);
                warm += (long)r.edges.size();
            }
        }

        {
            const hv::MeasurePosResult once = hv::measurePos(
                mimg, handle, 1.5, 30, hv::MetrologyTransition::All,
                hv::MetrologySelect::All);
            const double ms = medianMsOp(iters, [&](volatile long& sink) {
                const hv::MeasurePosResult r = hv::measurePos(
                    mimg, handle, 1.5, 30, hv::MetrologyTransition::All,
                    hv::MetrologySelect::All);
                sink += (long)r.edges.size();
            });
            std::printf("%-24s %8.4f ms  edges=%zu\n", "measure_pos", ms,
                        once.edges.size());
        }
        {
            // 单发：每次新建 handle 再测一次（模拟每张图重新 gen 的用法）。
            const double ms = medianMsOp(std::min(iters, 100),
                                         [&](volatile long& sink) {
                const int h = hv::genMeasureRectangle2(
                    row, col, roiPhi, l1, l2, iw, ih,
                    hv::MetrologyInterpolation::Bilinear);
                const hv::MeasurePosResult r = hv::measurePos(
                    mimg, h, 1.5, 30, hv::MetrologyTransition::All,
                    hv::MetrologySelect::All);
                sink += (long)r.edges.size() + h;
                hv::closeMeasure(h);
            });
            std::printf("%-24s %8.4f ms  (new handle each call)\n",
                        "gen+measure_pos_single", ms);
        }
        {
            const hv::MeasurePairsResult once = hv::measurePairs(
                mimg, handle, 1.5, 30, "negative", hv::MetrologySelect::All);
            const double ms = medianMsOp(iters, [&](volatile long& sink) {
                const hv::MeasurePairsResult r = hv::measurePairs(
                    mimg, handle, 1.5, 30, "negative",
                    hv::MetrologySelect::All);
                sink += (long)r.first.size();
            });
            std::printf("%-24s %8.4f ms  pairs=%zu\n", "measure_pairs", ms,
                        once.first.size());
        }

        hv::setFuzzyMeasure(handle, "contrast", {0, 25, 50, 100, 255},
                            {0, 0.25, 0.5, 1, 1});
        hv::setFuzzyMeasure(handle, "position", {-90, 90}, {0, 1});
        {
            const double ms = medianMsOp(iters, [&](volatile long& sink) {
                hv::setFuzzyMeasure(handle, "position", {-90, 90}, {0, 1});
                sink += 1;
            });
            std::printf("%-24s %8.4f ms\n", "set_fuzzy_measure", ms);
        }
        {
            // 无模糊集合：只测 fuzzy 路径本身的开销。
            hv::MeasureObject* mo = hv::MeasureStore::instance().get(handle);
            mo->fuzzySets.clear();
            const double ms = medianMsOp(iters, [&](volatile long& sink) {
                const hv::FuzzyMeasurePosResult r = hv::fuzzyMeasurePos(
                    mimg, handle, 1.5, 30, 0.0, hv::MetrologyTransition::All);
                sink += (long)r.edges.size();
            });
            std::printf("%-24s %8.4f ms  (no sets)\n",
                        "fuzzy_measure_pos_base", ms);
            hv::setFuzzyMeasure(handle, "contrast", {0, 25, 50, 100, 255},
                                {0, 0.25, 0.5, 1, 1});
            hv::setFuzzyMeasure(handle, "position", {-90, 90}, {0, 1});
        }
        {
            const hv::FuzzyMeasurePosResult once = hv::fuzzyMeasurePos(
                mimg, handle, 1.5, 30, 0.5, hv::MetrologyTransition::All);
            const double ms = medianMsOp(iters, [&](volatile long& sink) {
                const hv::FuzzyMeasurePosResult r = hv::fuzzyMeasurePos(
                    mimg, handle, 1.5, 30, 0.5, hv::MetrologyTransition::All);
                sink += (long)r.edges.size();
            });
            std::printf("%-24s %8.4f ms  edges=%zu\n", "fuzzy_measure_pos", ms,
                        once.edges.size());
        }
        hv::resetFuzzyMeasure(handle, "contrast");
        hv::resetFuzzyMeasure(handle, "position");
        hv::setFuzzyMeasure(handle, "size", {0, 10, 20, 40}, {0, 0.5, 1, 0});
        {
            const hv::FuzzyMeasurePairsResult once = hv::fuzzyMeasurePairs(
                mimg, handle, 1.5, 30, 0.5, "negative");
            const double ms = medianMsOp(iters, [&](volatile long& sink) {
                const hv::FuzzyMeasurePairsResult r = hv::fuzzyMeasurePairs(
                    mimg, handle, 1.5, 30, 0.5, "negative");
                sink += (long)r.first.size();
            });
            std::printf("%-24s %8.4f ms  pairs=%zu\n", "fuzzy_measure_pairs",
                        ms, once.first.size());
        }
        {
            const hv::FuzzyMeasurePairingResult once = hv::fuzzyMeasurePairing(
                mimg, handle, 1.5, 30, 0.5, "negative", "no_restriction", 0);
            const double ms = medianMsOp(iters, [&](volatile long& sink) {
                const hv::FuzzyMeasurePairingResult r = hv::fuzzyMeasurePairing(
                    mimg, handle, 1.5, 30, 0.5, "negative", "no_restriction", 0);
                sink += (long)r.first.size();
            });
            std::printf("%-24s %8.4f ms  pairs=%zu\n",
                        "fuzzy_measure_pairing", ms, once.first.size());
        }
        hv::closeMeasure(handle);
        hv::MeasureStore::instance().clear();
        return 0;
    }
    return 0;
}
