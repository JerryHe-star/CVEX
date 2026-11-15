// photometric_stereo C++ 复刻实现的测试入口（由 vision_tests 分发）。
#include "test_cli.h"

#include "ps_core.h"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#ifdef _WIN32
#include <direct.h>
#endif

namespace
{

void usage()
{
    std::printf(
        "photometric_stereo --images <p1> <p2> ... --slants <s1> ... --tilts <t1> ...\n"
        "  [--result all|height_field|gradient|normalized_gradient|albedo]\n"
        "  [--method poisson|fft_cyclic|rft_cyclic|fft_mirrored|rft_mirrored]\n"
        "  [--domain same,row,col,radius | distinct,row,col,radius]\n"
        "  [--threads N] [--repeat N] [--preview]\n"
        "  [--out DIR] [--prefix NAME]\n");
}

std::vector<std::string> collectValues(int& i, int argc, char** argv)
{
    std::vector<std::string> vals;
    while (i + 1 < argc)
    {
        const char* s = argv[i + 1];
        if (s[0] == '-' && s[1] == '-')
            break;
        vals.emplace_back(s);
        ++i;
    }
    return vals;
}

std::string lower(std::string s)
{
    for (char& c : s)
        c = (char)std::tolower((unsigned char)c);
    return s;
}

bool loadImage(const std::string& path, cv::Mat& raw, double& scale, std::string& err)
{
    cv::Mat img = cv::imread(path, cv::IMREAD_UNCHANGED);
    if (img.empty())
    {
        err = "cannot read image: " + path;
        return false;
    }
    if (img.channels() > 1)
    {
        cv::Mat ch;
        cv::extractChannel(img, ch, 0);
        img = ch;
    }
    if (img.depth() == CV_8U)
        scale = 1.0 / 255.0;
    else if (img.depth() == CV_16U)
        scale = 1.0 / 65535.0;
    else if (img.depth() == CV_32F)
        scale = 1.0;
    else
    {
        err = "unsupported image depth: " + path;
        return false;
    }
    img.convertTo(raw, CV_32F);
    return true;
}

void printStats(const char* name, const cv::Mat& m)
{
    if (m.empty())
        return;
    double mn = 0, mx = 0, sum = 0;
    cv::minMaxLoc(m, &mn, &mx);
    sum = cv::sum(m)[0];
    std::printf("STATS %s min=%.9g max=%.9g mean=%.9g size=%dx%d\n", name, mn, mx,
                sum / ((double)m.rows * m.cols), m.cols, m.rows);
}

} // namespace

int runPhotometricStereoCli(int argc, char** argv)
{
    std::vector<std::string> imagePaths, resultTypes;
    std::vector<double> slants, tilts;
    std::string method = "poisson";
    std::string domain, outDir, prefix = "ps";
    int threads = 0, repeat = 1;
    std::string fftwPlan = "estimate";
    bool preview = false;

    for (int i = 1; i < argc; ++i)
    {
        const std::string k = argv[i];
        if (k == "--images") imagePaths = collectValues(i, argc, argv);
        else if (k == "--slants")
        {
            auto v = collectValues(i, argc, argv);
            slants.clear();
            for (auto& s : v) slants.push_back(atof(s.c_str()));
        }
        else if (k == "--tilts")
        {
            auto v = collectValues(i, argc, argv);
            tilts.clear();
            for (auto& s : v) tilts.push_back(atof(s.c_str()));
        }
        else if (k == "--result") resultTypes = collectValues(i, argc, argv);
        else if (k == "--method" && i + 1 < argc) method = argv[++i];
        else if (k == "--domain" && i + 1 < argc) domain = argv[++i];
        else if (k == "--threads" && i + 1 < argc) threads = atoi(argv[++i]);
        else if (k == "--fftw-plan" && i + 1 < argc) fftwPlan = argv[++i];
        else if (k == "--repeat" && i + 1 < argc) repeat = std::max(1, atoi(argv[++i]));
        else if (k == "--out" && i + 1 < argc) outDir = argv[++i];
        else if (k == "--prefix" && i + 1 < argc) prefix = argv[++i];
        else if (k == "--preview") preview = true;
        else if (k == "--build-info")
        {
            std::printf("%s\n", cv::getBuildInformation().c_str());
            return 0;
        }
        else
        {
            std::fprintf(stderr, "unknown option: %s\n", k.c_str());
            usage();
            return 2;
        }
    }

    if (imagePaths.size() < 3 || imagePaths.size() != slants.size() ||
        imagePaths.size() != tilts.size())
    {
        std::fprintf(stderr, "need >=3 images and matching slants/tilts counts\n");
        usage();
        return 2;
    }
    if (threads > 0)
        cv::setNumThreads(threads);

    std::vector<cv::Mat> images;
    double scale = 1.0 / 255.0;
    for (size_t i = 0; i < imagePaths.size(); ++i)
    {
        cv::Mat raw;
        double s = 1.0;
        std::string err;
        if (!loadImage(imagePaths[i], raw, s, err))
        {
            std::fprintf(stderr, "%s\n", err.c_str());
            return 3;
        }
        if (i == 0)
            scale = s;
        else if (std::fabs(s - scale) > 1e-12)
        {
            std::fprintf(stderr, "input images have different depths\n");
            return 3;
        }
        if (!images.empty() && (raw.size() != images[0].size()))
        {
            std::fprintf(stderr, "input images have different sizes\n");
            return 3;
        }
        images.push_back(raw);
    }

    PsOptions opt;
    opt.slants = slants;
    opt.tilts = tilts;
    opt.method = method;
    opt.domainSpec = domain;
    opt.resultTypes = resultTypes.empty() ? std::vector<std::string>{"all"} : resultTypes;
    opt.grayScale = scale;
    opt.threads = threads;
    opt.fftwPlan = fftwPlan;
    for (auto t : opt.resultTypes)
    {
        t = lower(t);
        if (t == "all")
        {
            opt.wantHeight = opt.wantGradient = opt.wantAlbedo = true;
        }
        else if (t == "height_field") opt.wantHeight = true;
        else if (t == "albedo") opt.wantAlbedo = true;
        else if (t == "gradient") opt.wantGradient = true;
        else if (t == "normalized_gradient" || t == "normalized_surface_normal")
        {
            opt.wantGradient = true;
            opt.normalized = true;
        }
        else
        {
            std::fprintf(stderr, "unknown result type: %s\n", t.c_str());
            return 2;
        }
    }
    if (!opt.wantHeight && !opt.wantGradient && !opt.wantAlbedo)
    {
        std::fprintf(stderr, "no result requested\n");
        return 2;
    }

    PsOutputs out;
    std::string err;
    double total = 0.0;
    for (int rep = 0; rep < repeat; ++rep)
    {
        const auto t0 = std::chrono::steady_clock::now();
        if (!runPhotometricStereo(images, opt, out, err))
        {
            std::fprintf(stderr, "error: %s\n", err.c_str());
            return 3;
        }
        total = std::chrono::duration<double, std::milli>(
                    std::chrono::steady_clock::now() - t0)
                    .count();
        if (repeat > 1)
            std::printf("TIME total[%d]=%.3fms\n", rep, total);
    }

    std::printf("INFO images=%zu size=%dx%d method=%s\n", images.size(), images[0].cols,
                images[0].rows, method.c_str());
    std::printf("TIME gradient=%.3fms height=%.3fms total=%.3fms\n", out.tGradientMs,
                out.tHeightMs, total);
    printStats("height", out.height);
    printStats("grad_row", out.gradRow);
    printStats("grad_col", out.gradCol);
    printStats("albedo", out.albedo);

    if (!outDir.empty())
    {
#ifdef _WIN32
        _mkdir(outDir.c_str());
#endif
        auto path = [&](const char* suffix) { return outDir + "/" + prefix + suffix; };
        if (!out.height.empty()) writePsr1(out.height, path("_height.bin"));
        if (!out.gradRow.empty()) writePsr1(out.gradRow, path("_grad0.bin")); // HALCON Row
        if (!out.gradCol.empty()) writePsr1(out.gradCol, path("_grad1.bin")); // HALCON Col
        if (!out.albedo.empty()) writePsr1(out.albedo, path("_albedo.bin"));
        if (preview)
        {
            if (!out.height.empty()) writePreview(out.height, path("_height.png"));
            if (!out.gradRow.empty()) writePreview(out.gradRow, path("_grad_row.png"));
            if (!out.gradCol.empty()) writePreview(out.gradCol, path("_grad_col.png"));
            if (!out.albedo.empty()) writePreview(out.albedo, path("_albedo.png"));
        }
    }
    std::printf("RESULT ok\n");
    return 0;
}
