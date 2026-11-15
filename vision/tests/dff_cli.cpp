// depth_from_focus 的测试入口（由 vision_tests 分发）。
#ifdef _MSC_VER
#define _CRT_SECURE_NO_WARNINGS
#endif
#include "test_cli.h"

#include "dff_core.h"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

namespace {

// HALCON's Filter tuple can be written ['highpass', 15, 15]; on the command
// line that becomes "highpass,15,15" or "highpass 15 15".
bool isIntegerArg(const char* s)
{
    if (!s || !*s)
        return false;
    if (*s == '+' || *s == '-')
        ++s;
    if (!*s)
        return false;
    for (; *s; ++s)
        if (*s < '0' || *s > '9')
            return false;
    return true;
}

void usage()
{
    std::printf(
        "dff_tools --images F... [--filter FILTER [W H]]\n"
        "          (FILTER: highpass|bandpass|highpass_compass; the optional W H\n"
        "           mean mask matches HALCON's ['highpass',15,15]; can also be\n"
        "           written highpass,15,15 or given with --mask W H)\n"
        "          [--interp] [--selection local|next_maximum]\n"
        "          [--threads N] [--repeat N]\n"
        "          --depth-out D.bin --conf-out C.bin\n"
        "          [--depth-png D.png] [--conf-png C.png]\n"
        "          [--select-out S.bin] [--select-png S.png]\n"
        "          [--index-file RAW.bin]   (select only; W*H bytes)\n");
}

bool writePsr1(const cv::Mat& m, const std::string& path)
{
    FILE* f = std::fopen(path.c_str(), "wb");
    if (!f)
        return false;
    const char magic[4] = {'P', 'S', 'R', '1'};
    std::int32_t hdr[3] = {m.cols, m.rows, 1};
    std::fwrite(magic, 1, 4, f);
    std::fwrite(hdr, sizeof(hdr), 1, f);
    if (m.type() == CV_8U)
    {
        for (int y = 0; y < m.rows; ++y)
        {
            const uint8_t* p = m.ptr<uint8_t>(y);
            for (int x = 0; x < m.cols; ++x)
            {
                const float v = static_cast<float>(p[x]);
                std::fwrite(&v, sizeof(v), 1, f);
            }
        }
    }
    else
    {
        for (int y = 0; y < m.rows; ++y)
            std::fwrite(m.ptr<float>(y), sizeof(float), m.cols, f);
    }
    std::fclose(f);
    return true;
}

bool writeDepthPng(const cv::Mat& depth, const std::string& path)
{
    if (depth.type() == CV_8U)
        return cv::imwrite(path, depth);
    // Interpolation output is float; normalize for an 8-bit preview only.
    double mn = 0, mx = 0;
    cv::minMaxLoc(depth, &mn, &mx);
    cv::Mat u8;
    if (mx > mn)
        depth.convertTo(u8, CV_8U, 255.0 / (mx - mn), -mn * 255.0 / (mx - mn));
    else
        depth.convertTo(u8, CV_8U);
    return cv::imwrite(path, u8);
}

}  // namespace

int runDffCli(int argc, char** argv)
{
    std::vector<std::string> images;
    std::string filter = "highpass", selection = "next_maximum";
    std::string depthOut, confOut, depthPng, confPng;
    std::string indexFile, selectOut, selectPng;
    int maskW = 0, maskH = 0, threads = 0, repeat = 1, interpMode = 1;
    bool interp = false;

    for (int i = 1; i < argc; ++i)
    {
        const std::string k = argv[i];
        if (k == "--images")
        {
            images.clear();
            while (i + 1 < argc && std::strncmp(argv[i + 1], "--", 2) != 0)
                images.push_back(argv[++i]);
        }
        else if (k == "--filter" && i + 1 < argc)
        {
            filter = argv[++i];
            bool tuple = false;
            const size_t comma = filter.find(',');
            if (comma != std::string::npos)
            {
                const std::string rest = filter.substr(comma + 1);
                filter = filter.substr(0, comma);
                int vals[2] = {0, 0};
                int n = 0;
                size_t p = 0;
                while (n < 2 && p < rest.size())
                {
                    size_t q = rest.find(',', p);
                    if (q == std::string::npos)
                        q = rest.size();
                    vals[n++] = std::atoi(rest.substr(p, q - p).c_str());
                    p = q + 1;
                }
                if (n >= 1)
                {
                    maskW = vals[0];
                    maskH = (n >= 2) ? vals[1] : vals[0];
                    tuple = true;
                }
            }
            if (!tuple && i + 1 < argc && isIntegerArg(argv[i + 1]))
            {
                maskW = std::atoi(argv[++i]);
                maskH = maskW;
                if (i + 1 < argc && isIntegerArg(argv[i + 1]))
                    maskH = std::atoi(argv[++i]);
            }
        }
        else if (k == "--selection" && i + 1 < argc) selection = argv[++i];
        else if (k == "--mask" && i + 2 < argc)
        {
            maskW = std::atoi(argv[++i]);
            maskH = std::atoi(argv[++i]);
        }
        else if (k == "--threads" && i + 1 < argc) threads = std::atoi(argv[++i]);
        else if (k == "--repeat" && i + 1 < argc) repeat = std::max(1, std::atoi(argv[++i]));
        else if (k == "--depth-out" && i + 1 < argc) depthOut = argv[++i];
        else if (k == "--conf-out" && i + 1 < argc) confOut = argv[++i];
        else if (k == "--depth-png" && i + 1 < argc) depthPng = argv[++i];
        else if (k == "--conf-png" && i + 1 < argc) confPng = argv[++i];
        else if (k == "--index-file" && i + 1 < argc) indexFile = argv[++i];
        else if (k == "--select-out" && i + 1 < argc) selectOut = argv[++i];
        else if (k == "--select-png" && i + 1 < argc) selectPng = argv[++i];
        else if (k == "--interp") interp = true;
        else if (k == "--interp-mode" && i + 1 < argc) interpMode = std::atoi(argv[++i]);
        else
        {
            std::fprintf(stderr, "unknown option: %s\n", k.c_str());
            usage();
            return 2;
        }
    }

    const bool selectOnly = !indexFile.empty();
    if (images.empty() ||
        (!selectOnly && (depthOut.empty() || confOut.empty())) ||
        (selectOnly && selectOut.empty() && selectPng.empty()))
    {
        usage();
        return 2;
    }

    try
    {
        std::vector<cv::Mat> layers;
        layers.reserve(images.size());
        for (const auto& path : images)
        {
            cv::Mat m = cv::imread(path, cv::IMREAD_GRAYSCALE);
            if (m.empty())
            {
                std::fprintf(stderr, "cannot read %s\n", path.c_str());
                return 3;
            }
            if (m.type() != CV_8U)
            {
                std::fprintf(stderr,
                             "%s: depth_from_focus requires byte images\n",
                             path.c_str());
                return 3;
            }
            layers.push_back(m);
        }

        if (selectOnly)
        {
            const int H = layers[0].rows;
            const int W = layers[0].cols;
            cv::Mat index(H, W, CV_8U);
            FILE* f = std::fopen(indexFile.c_str(), "rb");
            if (!f)
            {
                std::fprintf(stderr, "cannot read %s\n", indexFile.c_str());
                return 3;
            }
            const size_t want = static_cast<size_t>(W) * H;
            const size_t got = std::fread(index.data, 1, want, f);
            std::fclose(f);
            if (got != want)
            {
                std::fprintf(stderr, "%s: expected %zu raw index bytes (W*H)\n",
                             indexFile.c_str(), want);
                return 3;
            }
            const auto t0 = std::chrono::steady_clock::now();
            cv::Mat sel;
            for (int rep = 0; rep < repeat; ++rep)
                sel = dff::selectGrayvaluesFromChannels(layers, index, threads);
            const double ms = std::chrono::duration<double, std::milli>(
                                  std::chrono::steady_clock::now() - t0)
                                  .count() / repeat;
            if (!selectOut.empty() && !writePsr1(sel, selectOut))
                return 3;
            if (!selectPng.empty() && !cv::imwrite(selectPng, sel))
                return 3;
            std::printf("INFO layers=%zu size=%dx%d select index=%s\n",
                        layers.size(), W, H, indexFile.c_str());
            std::printf("TIME select=%.3fms\n", ms);
            std::printf("RESULT ok\n");
            return 0;
        }

        dff::Options opt;
        if (filter == "highpass")
            opt.filter = dff::Filter::Highpass;
        else if (filter == "bandpass")
            opt.filter = dff::Filter::Bandpass;
        else if (filter == "highpass_compass")
            opt.filter = dff::Filter::HighpassCompass;
        else
        {
            std::fprintf(stderr, "unknown filter: %s\n", filter.c_str());
            return 2;
        }
        if (selection == "local")
            opt.selection = dff::Selection::Local;
        else if (selection == "next_maximum")
            opt.selection = dff::Selection::NextMaximum;
        else
        {
            std::fprintf(stderr, "unknown selection: %s\n", selection.c_str());
            return 2;
        }
        opt.maskWidth = maskW;
        opt.maskHeight = maskH;
        opt.interpolation = interp;
        opt.interpMode = interpMode;
        opt.threads = threads;

        const auto t0 = std::chrono::steady_clock::now();
        dff::Result result;
        for (int rep = 0; rep < repeat; ++rep)
            result = dff::depthFromFocus(layers, opt);
        const double ms = std::chrono::duration<double, std::milli>(
                              std::chrono::steady_clock::now() - t0)
                              .count() /
                          repeat;

        if (!writePsr1(result.depth, depthOut) || !writePsr1(result.confidence, confOut))
        {
            std::fprintf(stderr, "cannot write output\n");
            return 3;
        }
        if (!depthPng.empty() && !writeDepthPng(result.depth, depthPng))
            return 3;
        if (!confPng.empty() && !cv::imwrite(confPng, result.confidence))
            return 3;
        if (!selectOut.empty() || !selectPng.empty())
        {
            if (opt.interpolation)
            {
                std::fprintf(stderr,
                             "--select-out/--select-png need integer depth "
                             "(not --interp)\n");
                return 2;
            }
            cv::Mat sel = dff::selectGrayvaluesFromChannels(
                layers, result.depth, threads);
            if (!selectOut.empty() && !writePsr1(sel, selectOut))
                return 3;
            if (!selectPng.empty() && !cv::imwrite(selectPng, sel))
                return 3;
        }

        double dmn = 0, dmx = 0, cmn = 0, cmx = 0;
        cv::minMaxLoc(result.depth, &dmn, &dmx);
        cv::minMaxLoc(result.confidence, &cmn, &cmx);
        std::printf("INFO layers=%zu size=%dx%d filter=%s selection=%s mask=%dx%d interp=%d\n",
                    layers.size(), layers[0].cols, layers[0].rows, filter.c_str(),
                    selection.c_str(), opt.maskWidth, opt.maskHeight,
                    opt.interpolation ? 1 : 0);
        std::printf("TIME total=%.3fms depth=[%g,%g] conf=[%g,%g]\n", ms, dmn, dmx,
                    cmn, cmx);
        std::printf("RESULT ok\n");
        return 0;
    }
    catch (const cv::Exception& e)
    {
        std::fprintf(stderr, "OpenCV error: %s\n", e.what());
        return 3;
    }
    catch (const std::exception& e)
    {
        std::fprintf(stderr, "error: %s\n", e.what());
        return 3;
    }
}
