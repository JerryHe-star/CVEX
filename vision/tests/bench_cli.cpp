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
#include "sobel_amp.h"
#include "hv_types.h"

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

} // namespace

int runBenchCli(int argc, char** argv)
{
    int w = 512, h = 512, iters = 30;
    std::string op = "all";
    std::string inputPath;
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
        else if (!std::strcmp(argv[i], "--input") && i + 1 < argc)
            inputPath = argv[++i];
        else
        {
            std::printf("usage: vision_tests bench [--w N] [--h N] "
                        "[--iters N] [--op all|sobel|intensity|edges|file] "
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
    return 0;
}
