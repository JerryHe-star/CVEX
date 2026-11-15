// morphology 的测试入口（由 vision_tests 分发）。
//
// 不依赖 HALCON：从磁盘读一张图（或二值掩膜），按 HALCON 的 threshold
// 语义构造 region，执行 8 个形态学算子之一或 thinning，输出掩膜 PNG /
// PSR1 浮点位图 / 游程文本，并打印面积、游程数、包围盒。
//
// 用法：
//   vision_tests morph --image in.png --threshold 100 255 --op closing_circle --radius 3.5 \
//                      --out-mask out.png [--out-raw out.psr1] [--out-runs out.txt]
//   vision_tests morph --mask mask.png --op dilation_rectangle1 --width 5 --height 5 ...
//   vision_tests morph --selftest
#include "test_cli.h"

#include "morph_core.h"
#include "vision_io.h"

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <string>
#include <vector>

namespace {

using halcon_morph::Op;
using halcon_morph::Params;
using halcon_morph::Region;
using halcon_morph::RegionStats;
using match::regionMorph::Options;
using match::regionMorph::Run;

void usage()
{
    std::printf(
        "morph_tools --image FILE --threshold LOW HIGH [--invert]\n"
        "            --op OP [--radius R | --width W --height H]\n"
        "            [--clip | --clip-size W H]\n"
        "            [--out-mask FILE.png] [--out-raw FILE.psr1]\n"
        "            [--out-runs FILE.txt] [--repeat N]\n"
        "morph_tools --mask FILE --op OP ...\n"
        "morph_tools --selftest | --list-ops\n"
        "\n"
        "OP: erosion_circle dilation_circle opening_circle closing_circle\n"
        "    erosion_rectangle1 dilation_rectangle1 opening_rectangle1\n"
        "    closing_rectangle1 thinning\n"
        "\n"
        "threshold 与 HALCON 一致：LOW <= gray <= HIGH（含两端）。\n"
        "不指定 --clip 时保留 HALCON 默认 clip_region=false，region 可以\n"
        "超出图像边界；输出画布会扩展到 region 的完整包围盒。\n");
}

bool parseInt(const char* s, int& out)
{
    if (!s || !*s)
        return false;
    char* end = nullptr;
    const long v = std::strtol(s, &end, 10);
    if (!end || *end != '\0')
        return false;
    out = (int)v;
    return true;
}

bool parseDouble(const char* s, double& out)
{
    if (!s || !*s)
        return false;
    char* end = nullptr;
    const double v = std::strtod(s, &end);
    if (!end || *end != '\0')
        return false;
    out = v;
    return true;
}

int g_failures = 0;

void check(bool cond, const char* name, const char* detail = "")
{
    if (cond)
    {
        std::printf("SELFTEST PASS %s\n", name);
    }
    else
    {
        std::printf("SELFTEST FAIL %s %s\n", name, detail);
        ++g_failures;
    }
}

void checkStats(const Region& r, double area, int row1, int col1, int row2,
                int col2, const char* name)
{
    const RegionStats s = halcon_morph::computeStats(r);
    char detail[256];
    std::snprintf(detail, sizeof(detail),
                  "(got area=%g bbox=(%d,%d)-(%d,%d), want area=%g "
                  "bbox=(%d,%d)-(%d,%d))",
                  s.area, s.row1, s.col1, s.row2, s.col2, area, row1, col1,
                  row2, col2);
    const bool ok = std::fabs(s.area - area) < 1e-9 && s.row1 == row1 &&
                    s.col1 == col1 && s.row2 == row2 && s.col2 == col2;
    check(ok, name, detail);
}

// 不需要输入图片的几何自检：用可手算的结构元验证 8 个算子的边界语义。
bool selftest()
{
    using namespace match::regionMorph;

    std::printf("SELFTEST start\n");
    g_failures = 0;

    // 9x9 方块的区域坐标 (2,2)-(10,10)。
    const Region sq = MakeRectangle(2, 2, 10, 10);
    checkStats(sq, 81, 2, 2, 10, 10, "make_rectangle");

    // 3x3 矩形膨胀：四边各扩 1 像素。
    checkStats(DilationRectangle1(sq, 3, 3), 121, 1, 1, 11, 11,
               "dilation_rectangle1_3x3");
    // 3x3 矩形腐蚀：四边各收 1 像素。
    checkStats(ErosionRectangle1(sq, 3, 3), 49, 3, 3, 9, 9,
               "erosion_rectangle1_3x3");

    // 5x5 开/闭运算对方块是恒等（结构元能完整放入）。
    checkStats(OpeningRectangle1(sq, 5, 5), 81, 2, 2, 10, 10,
               "opening_rectangle1_5x5");
    checkStats(ClosingRectangle1(sq, 5, 5), 81, 2, 2, 10, 10,
               "closing_rectangle1_5x5");

    // 圆结构元：k=floor(2R)。
    //   R=1.5 -> k=3，HALCON 特例 5 像素十字；
    //   R=2.0 -> k=4，12 像素（2x2 角被切掉）；
    //   R=1.0 -> k=2，2x2 方块 4 像素。
    const Region dot = MakeRectangle(20, 20, 20, 20);
    checkStats(DilationCircle(dot, 1.5), 5, 19, 19, 21, 21,
               "dilation_circle_r1.5_cross");
    checkStats(DilationCircle(dot, 2.0), 12, 18, 18, 21, 21,
               "dilation_circle_r2.0_k4");
    checkStats(DilationCircle(dot, 1.0), 4, 19, 19, 20, 20,
               "dilation_circle_r1.0_k2");

    // clip_region：同一个膨胀，未裁剪时 bbox 到 -2..4，
    // 裁剪到 12x12 后只剩 0..4（面积 5x5）。
    const Region corner = MakeRectangle(0, 0, 2, 2);
    Options noClip;
    Options clip;
    clip.clip = true;
    clip.imageWidth = 12;
    clip.imageHeight = 12;
    checkStats(DilationRectangle1(corner, 5, 5, noClip), 49, -2, -2, 4, 4,
               "dilation_rectangle1_no_clip");
    checkStats(DilationRectangle1(corner, 5, 5, clip), 25, 0, 0, 4, 4,
               "dilation_rectangle1_clip_12x12");

    // thinning：5 像素高的横条细化成单像素线。
    // HALCON IPThinning 的端点清理会把两端各收缩 (h-1)/2 像素：
    // 5x15 -> 1x11（cols 7..17），与 skeleton oracle 的实测行为一致。
    const Region bar = MakeRectangle(5, 5, 9, 19); // 5 行 x 15 列
    const Region thin = Thinning(bar);
    const RegionStats ts = halcon_morph::computeStats(thin);
    check(ts.row2 - ts.row1 + 1 == 1, "thinning_height_1");
    check(ts.col1 == 7 && ts.col2 == 17, "thinning_width_11");
    check(std::fabs(ts.area - 11.0) < 1e-9, "thinning_area_11");

    // 空 region 的传播。
    check(ErosionRectangle1(Region(), 3, 3).empty(), "empty_erosion");

    // 掩膜往返：FromMask/ToMask 面积与包围盒不变。
    std::vector<uint8_t> mask(32 * 32, 0);
    for (int r = 8; r < 20; ++r)
        for (int c = 5; c < 27; ++c)
            mask[(size_t)r * 32 + c] = 1;
    const Region fromMask = FromMask(mask.data(), 32, 32);
    checkStats(fromMask, 12.0 * 22.0, 8, 5, 19, 26, "from_mask_area");
    std::vector<uint8_t> back(32 * 32, 0);
    ToMask(fromMask, 32, 32, back.data());
    check(back == mask, "to_mask_roundtrip");

    if (g_failures == 0)
        std::printf("SELFTEST PASS all\n");
    else
        std::printf("SELFTEST FAIL total=%d\n", g_failures);
    return g_failures == 0;
}

} // namespace

int runMorphCli(int argc, char** argv)
{
    std::string imagePath, maskPath;
    std::string opText;
    std::string outMask, outRaw, outRuns;
    double low = 0.0, high = 0.0, radius = 1.0;
    int width = 0, height = 0;
    int clipW = 0, clipH = 0;
    int repeat = 1;
    bool invert = false;
    bool hasThreshold = false;
    bool clip = false;
    bool testMode = false;

    try
    {
        for (int i = 1; i < argc; ++i)
        {
            const std::string k = argv[i];
            if (k == "--image" && i + 1 < argc) imagePath = argv[++i];
            else if (k == "--mask" && i + 1 < argc) maskPath = argv[++i];
            else if (k == "--op" && i + 1 < argc) opText = argv[++i];
            else if (k == "--threshold" && i + 2 < argc)
            {
                if (!parseDouble(argv[i + 1], low) ||
                    !parseDouble(argv[i + 2], high))
                {
                    std::fprintf(stderr, "bad --threshold values\n");
                    return 2;
                }
                i += 2;
                hasThreshold = true;
            }
            else if (k == "--radius" && i + 1 < argc)
            {
                if (!parseDouble(argv[++i], radius))
                {
                    std::fprintf(stderr, "bad --radius\n");
                    return 2;
                }
            }
            else if (k == "--width" && i + 1 < argc)
            {
                if (!parseInt(argv[++i], width))
                {
                    std::fprintf(stderr, "bad --width\n");
                    return 2;
                }
            }
            else if (k == "--height" && i + 1 < argc)
            {
                if (!parseInt(argv[++i], height))
                {
                    std::fprintf(stderr, "bad --height\n");
                    return 2;
                }
            }
            else if (k == "--clip") clip = true;
            else if (k == "--clip-size" && i + 2 < argc)
            {
                if (!parseInt(argv[i + 1], clipW) || !parseInt(argv[i + 2], clipH))
                {
                    std::fprintf(stderr, "bad --clip-size\n");
                    return 2;
                }
                i += 2;
                clip = true;
            }
            else if (k == "--invert") invert = true;
            else if (k == "--out-mask" && i + 1 < argc) outMask = argv[++i];
            else if (k == "--out-raw" && i + 1 < argc) outRaw = argv[++i];
            else if (k == "--out-runs" && i + 1 < argc) outRuns = argv[++i];
            else if (k == "--repeat" && i + 1 < argc)
            {
                if (!parseInt(argv[++i], repeat) || repeat < 1)
                {
                    std::fprintf(stderr, "bad --repeat\n");
                    return 2;
                }
            }
            else if (k == "--selftest") testMode = true;
            else if (k == "--list-ops")
            {
                std::printf(
                    "erosion_circle dilation_circle opening_circle "
                    "closing_circle\n"
                    "erosion_rectangle1 dilation_rectangle1 "
                    "opening_rectangle1 closing_rectangle1\nthinning\n");
                return 0;
            }
            else
            {
                std::fprintf(stderr, "unknown option: %s\n", k.c_str());
                usage();
                return 2;
            }
        }

        if (testMode)
            return selftest() ? 0 : 1;
    }
    catch (const std::exception& e)
    {
        std::fprintf(stderr, "error: %s\n", e.what());
        return 3;
    }

    if (opText.empty() || (imagePath.empty() && maskPath.empty()))
    {
        usage();
        return 2;
    }
    if (!imagePath.empty() && !hasThreshold)
    {
        std::fprintf(stderr, "need --threshold LOW HIGH (or use --mask)\n");
        return 2;
    }
    if (!imagePath.empty() && !maskPath.empty())
    {
        std::fprintf(stderr, "use either --image or --mask, not both\n");
        return 2;
    }

    Op op{};
    if (!halcon_morph::parseOp(opText, op))
    {
        std::fprintf(stderr, "unknown op: %s\n", opText.c_str());
        usage();
        return 2;
    }
    if (halcon_morph::isCircleOp(op) && radius < 0.5)
    {
        std::fprintf(stderr, "circle radius must be >= 0.5\n");
        return 2;
    }
    if (halcon_morph::isRectangleOp(op) && (width <= 0 || height <= 0))
    {
        std::fprintf(stderr, "rectangle1 needs positive --width/--height\n");
        return 2;
    }

    try
    {
        cv::Mat gray;
        std::string err;
        if (!imagePath.empty())
        {
            if (!vision::loadGray(imagePath, gray, err))
            {
                std::fprintf(stderr, "%s\n", err.c_str());
                return 3;
            }
        }
        else
        {
            cv::Mat m = cv::imread(maskPath, cv::IMREAD_GRAYSCALE);
            if (m.empty())
            {
                std::fprintf(stderr, "cannot read mask: %s\n", maskPath.c_str());
                return 3;
            }
            gray = m;
        }

        Params p;
        p.radius = radius;
        p.width = width;
        p.height = height;
        if (clip)
        {
            p.regionOpt.clip = true;
            p.regionOpt.imageWidth = clipW > 0 ? clipW : gray.cols;
            p.regionOpt.imageHeight = clipH > 0 ? clipH : gray.rows;
        }

        Region in = !maskPath.empty()
                        ? halcon_morph::maskRegion(gray)
                        : halcon_morph::thresholdRegion(
                              gray, low, high, invert);

        const RegionStats inStats = halcon_morph::computeStats(in);

        const double t0 = vision::nowMs();
        Region out;
        for (int rep = 0; rep < repeat; ++rep)
            out = halcon_morph::applyOp(in, op, p);
        const double ms = (vision::nowMs() - t0) / repeat;

        const RegionStats st = halcon_morph::computeStats(out);

        std::printf("INFO image=%dx%d op=%s", gray.cols, gray.rows,
                    halcon_morph::opName(op));
        if (halcon_morph::isCircleOp(op))
            std::printf(" radius=%g", radius);
        if (halcon_morph::isRectangleOp(op))
            std::printf(" width=%d height=%d", width, height);
        std::printf(" clip=%d\n", clip ? 1 : 0);
        std::printf("STATS in_area=%g in_runs=%zu area=%g runs=%zu "
                    "bbox=(%d,%d)-(%d,%d)\n",
                    inStats.area, inStats.runs, st.area, st.runs, st.row1,
                    st.col1, st.row2, st.col2);
        std::printf("TIME op=%.3fms\n", ms);

        if (!outMask.empty() || !outRaw.empty())
        {
            // 画布 = 图像范围 ∪ region 包围盒；region 可以超出图像，
            // 扩展画布保证不丢失像素，并用 origin 报告偏移。
            int offR = 0, offC = 0;
            int canvasH = gray.rows, canvasW = gray.cols;
            if (!st.empty())
            {
                offR = std::min(0, st.row1);
                offC = std::min(0, st.col1);
                canvasH = std::max(gray.rows - 1, st.row2) - offR + 1;
                canvasW = std::max(gray.cols - 1, st.col2) - offC + 1;
            }
            if ((long long)canvasH * canvasW > 200000000LL)
            {
                std::fprintf(stderr, "output canvas too large: %dx%d\n",
                             canvasW, canvasH);
                return 3;
            }
            cv::Mat mask(canvasH, canvasW, CV_8U, cv::Scalar(0));
            for (const Run& run : out.runs)
            {
                const int r = run.x - offR;
                if (r < 0 || r >= canvasH)
                    continue;
                const int c0 = std::max(0, run.y - offC);
                const int c1 = std::min(canvasW - 1, run.z - offC);
                for (int c = c0; c <= c1; ++c)
                    mask.ptr<uint8_t>(r)[c] = 1;
            }
            std::printf("CANVAS origin=(%d,%d) size=%dx%d\n", -offR, -offC,
                        canvasW, canvasH);
            if (!outMask.empty() && !vision::writeMaskPng(mask, outMask))
            {
                std::fprintf(stderr, "cannot write %s\n", outMask.c_str());
                return 3;
            }
            if (!outRaw.empty() && !vision::writePsr1(mask, outRaw))
            {
                std::fprintf(stderr, "cannot write %s\n", outRaw.c_str());
                return 3;
            }
        }

        if (!outRuns.empty())
        {
            FILE* f = std::fopen(outRuns.c_str(), "wb");
            if (!f)
            {
                std::fprintf(stderr, "cannot write %s\n", outRuns.c_str());
                return 3;
            }
            for (const Run& run : out.runs)
                std::fprintf(f, "%d %d %d\n", run.x, run.y, run.z);
            std::fclose(f);
        }

        std::printf("RESULT ok\n");
        return 0;
    }
    catch (const std::exception& e)
    {
        std::fprintf(stderr, "error: %s\n", e.what());
        return 3;
    }
}
