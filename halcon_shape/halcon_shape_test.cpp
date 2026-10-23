// halcon_shape 的测试/对照工具。
//
//   halcon_shape_test <模板图> <搜索图> [选项]     —— 与 reference/tools/halcon_ref 同参数
//   halcon_shape_test --selftest                   —— 合成图自检（不需要外部图片）
//
// 选项与 halcon_ref 一致，方便两边逐项对照：
//   --angle-start <deg>  --angle-extent <deg>  --min-score <f>  --num-matches <n>
//   --num-levels <n|auto>  --subpixel <none|least_squares>  --optimization <mode>
//   --contrast <auto|low,high>  --min-contrast <n>  --metric <mode>

#include "halcon_shape.h"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

namespace {

const double kPi = 3.14159265358979323846;
double deg2rad(double d) { return d * kPi / 180.0; }
double rad2deg(double r) { return r * 180.0 / kPi; }

double nowMs()
{
    using namespace std::chrono;
    return duration<double, std::milli>(steady_clock::now().time_since_epoch()).count();
}

int g_fail = 0;
void check(bool cond, const char* what)
{
    std::printf("  [%s] %s\n", cond ? " OK " : "FAIL", what);
    if (!cond)
        ++g_fail;
}

cv::Mat makeTemplateShape(int size, const char* kind)
{
    cv::Mat img = cv::Mat::zeros(size, size, CV_8U);
    if (std::strcmp(kind, "circle") == 0)
        cv::circle(img, cv::Point(size / 2, size / 2), size / 3, 255, -1, cv::LINE_8);
    else if (std::strcmp(kind, "rect") == 0)
        cv::rectangle(img, cv::Point(size / 4, size / 3), cv::Point(size - size / 4, size - size / 3),
                      255, -1);
    else
    {
        // 十字
        cv::rectangle(img, cv::Point(size / 2 - size / 12, size / 5),
                      cv::Point(size / 2 + size / 12, size - size / 5), 255, -1);
        cv::rectangle(img, cv::Point(size / 5, size / 2 - size / 12),
                      cv::Point(size - size / 5, size / 2 + size / 12), 255, -1);
    }
    return img;
}

/// 把模板放到画布上的指定位置（整数平移，无插值）
void place(cv::Mat& canvas, const cv::Mat& templ, int row, int col)
{
    templ.copyTo(canvas(cv::Rect(col, row, templ.cols, templ.rows)));
}

// ---------------------------------------------------------------- 合成自检

void selfTest()
{
    std::printf("== 合成图自检 ==\n");

    struct Case
    {
        const char* kind;
        int size;
        double angleDeg;
        int dr, dc;
    } cases[] = {
        {"circle", 256, 0, 200, 240},   {"rect", 256, 0, 150, 180},
        {"rect", 256, 20, 120, 160},    {"rect", 256, -17, 210, 130},
        {"cross", 256, 33, 160, 200},   {"rect", 128, 8, 90, 110},
    };

    for (const Case& tc : cases)
    {
        cv::Mat templ = makeTemplateShape(tc.size, tc.kind);

        cv::Mat canvas = cv::Mat::zeros(512, 512, CV_8U);
        cv::Mat rot;
        const cv::Point2f c((templ.cols - 1) * 0.5f, (templ.rows - 1) * 0.5f);
        if (std::fabs(tc.angleDeg) > 1e-9)
        {
            cv::Mat M = cv::getRotationMatrix2D(c, tc.angleDeg, 1.0);
            cv::warpAffine(templ, rot, M, templ.size(), cv::INTER_LINEAR, cv::BORDER_CONSTANT,
                           cv::Scalar(0));
        }
        else
            rot = templ;
        place(canvas, rot, tc.dr, tc.dc);

        match::halcon::CreateParams cp;
        cp.angleStart = deg2rad(-180);
        cp.angleExtent = deg2rad(360);
        cp.optimization = "none";

        double t0 = nowMs();
        match::halcon::ShapeModel model = match::halcon::CreateShapeModel(templ, cp);
        double tLearn = nowMs() - t0;

        double expectedRow = tc.dr + c.y;
        double expectedCol = tc.dc + c.x;

        t0 = nowMs();
        std::vector<match::halcon::Match> res = match::halcon::FindShapeModel(
            canvas, model, deg2rad(tc.angleDeg - 5), deg2rad(10), 0.5, 1, 0.5, "least_squares", 0,
            0.9);
        double tFind = nowMs() - t0;

        char label[256];
        std::snprintf(label, sizeof(label), "%s %d  rot=%+.0f  expect (%.1f, %.1f)  学习 %.1fms 查找 %.1fms",
                      tc.kind, tc.size, tc.angleDeg, expectedRow, expectedCol, tLearn, tFind);
        std::printf("%s\n", label);

        if (res.empty())
        {
            check(false, "找不到匹配");
            continue;
        }
        const match::halcon::Match& m = res[0];
        std::printf("      得到 (%.3f, %.3f) angle=%.3f° score=%.4f\n", m.row, m.col,
                    rad2deg(m.angle), m.score);
        check(std::fabs(m.row - expectedRow) < 1.0, "行误差 < 1px");
        check(std::fabs(m.col - expectedCol) < 1.0, "列误差 < 1px");
        check(std::fabs(rad2deg(m.angle) - tc.angleDeg) < 0.5, "角度误差 < 0.5°");
        check(m.score > 0.85, "分数 > 0.85");
    }

    // --- 反相 / 极性
    {
        std::printf("== 极性 ==\n");
        cv::Mat templ = makeTemplateShape(256, "circle");
        cv::Mat canvas = cv::Mat::zeros(512, 512, CV_8U);
        cv::Mat inv;
        cv::bitwise_not(templ, inv);
        place(canvas, inv, 180, 180);

        match::halcon::CreateParams cp;
        cp.angleStart = deg2rad(-180);
        cp.angleExtent = deg2rad(360);
        match::halcon::ShapeModel mUse = match::halcon::CreateShapeModel(templ, cp);
        cp.metric = "ignore_global_polarity";
        match::halcon::ShapeModel mGlob = match::halcon::CreateShapeModel(templ, cp);

        std::vector<match::halcon::Match> r1 =
            match::halcon::FindShapeModel(canvas, mUse, 0, 0, 0.5, 1, 0.5, "none", 0, 0.9);
        std::vector<match::halcon::Match> r2 =
            match::halcon::FindShapeModel(canvas, mGlob, 0, 0, 0.5, 1, 0.5, "none", 0, 0.9);
        check(r1.empty() || r1[0].score < 0.5, "use_polarity 在反相图上找不到高分");
        check(!r2.empty() && r2[0].score > 0.9, "ignore_global_polarity 在反相图上仍能匹配");
        if (!r2.empty())
            std::printf("      score=%.4f\n", r2[0].score);
    }

    // --- 序列化往返
    {
        std::printf("== 序列化 ==\n");
        cv::Mat templ = makeTemplateShape(256, "rect");
        match::halcon::CreateParams cp;
        cp.angleStart = deg2rad(-180);
        cp.angleExtent = deg2rad(360);
        match::halcon::ShapeModel m = match::halcon::CreateShapeModel(templ, cp);

        const std::string path = "halcon_shape_roundtrip.tmp";
        m.save(path);
        match::halcon::ShapeModel m2 = match::halcon::ShapeModel::load(path);
        std::remove(path.c_str());

        check(m2.levels.size() == m.levels.size(), "层数一致");
        check(m2.levels[0].points.size() == m.levels[0].points.size(), "第 0 层点数一致");
        check(std::fabs(m2.maxRadius - m.maxRadius) < 1e-9, "maxRadius 一致");

        cv::Mat canvas = cv::Mat::zeros(512, 512, CV_8U);
        place(canvas, templ, 180, 180);
        std::vector<match::halcon::Match> r =
            match::halcon::FindShapeModel(canvas, m2, 0, 0, 0.5, 1, 0.5, "none", 0, 0.9);
        check(!r.empty() && std::fabs(r[0].row - 307.5) < 1.0 && std::fabs(r[0].col - 307.5) < 1.0,
              "载入的模型能正常匹配");
    }

    // --- 分数尺度不变性（对比度减半）
    {
        std::printf("== 对比度不变性 ==\n");
        cv::Mat templ = makeTemplateShape(256, "rect");
        cv::Mat half = templ / 2;
        cv::Mat canvas = cv::Mat::zeros(512, 512, CV_8U);
        place(canvas, half, 160, 160);

        match::halcon::CreateParams cp;
        cp.angleStart = deg2rad(-180);
        cp.angleExtent = deg2rad(360);
        match::halcon::ShapeModel m = match::halcon::CreateShapeModel(templ, cp);
        std::vector<match::halcon::Match> r =
            match::halcon::FindShapeModel(canvas, m, 0, 0, 0.5, 1, 0.5, "none", 0, 0.9);
        check(!r.empty() && r[0].score > 0.9, "对比度减半后分数仍 > 0.9");
        if (!r.empty())
            std::printf("      score=%.4f\n", r[0].score);
    }

    std::printf("== 自检结果：%s（%d 项失败）==\n", g_fail ? "FAIL" : "PASS", g_fail);
}

void usage()
{
    std::printf(
        "halcon_shape_test <template> <search> [options]\n"
        "  --angle-start <deg>   --angle-extent <deg>   --min-score <f>\n"
        "  --num-matches <n>     --num-levels <n|auto>  --subpixel <mode>\n"
        "  --optimization <mode> --contrast <auto|l,h>  --min-contrast <n>\n"
        "  --metric <mode>       --dump-level0 <file>   --repeat <n>\n"
        "  --angle-step <deg|auto>  --max-overlap <f>\n"
        "  --selftest\n");
}

} // namespace

int main(int argc, char** argv)
{
    if (argc >= 2 && std::strcmp(argv[1], "--selftest") == 0)
    {
        selfTest();
        return g_fail ? 1 : 0;
    }
    if (argc < 3)
    {
        usage();
        return 1;
    }

    double angleStart = -30, angleExtent = 60;
    double minScore = 0.5;
    int numMatches = 5;
    int numLevels = 0;
    std::string subPixel = "least_squares";
    std::string optimization = "auto";
    std::string metric = "use_polarity";
    double cLow = 0, cHigh = 0, minContrast = 0;
    std::string dumpLevel0;
    int repeat = 1;
    double angleStep = 0;   // 0 = auto（2/R_max）
    double maxOverlap = 0.5;

    for (int i = 3; i < argc; ++i)
    {
        std::string k = argv[i];
        auto next = [&]() -> std::string {
            if (i + 1 >= argc)
            {
                usage();
                std::exit(2);
            }
            return argv[++i];
        };
        if (k == "--angle-start") angleStart = atof(next().c_str());
        else if (k == "--angle-extent") angleExtent = atof(next().c_str());
        else if (k == "--min-score") minScore = atof(next().c_str());
        else if (k == "--num-matches") numMatches = atoi(next().c_str());
        else if (k == "--num-levels") { std::string v = next(); numLevels = (v == "auto") ? 0 : atoi(v.c_str()); }
        else if (k == "--subpixel") subPixel = next();
        else if (k == "--optimization") optimization = next();
        else if (k == "--metric") metric = next();
        else if (k == "--min-contrast") minContrast = atof(next().c_str());
        else if (k == "--dump-level0") dumpLevel0 = next();
        else if (k == "--repeat") repeat = std::max(1, atoi(next().c_str()));
        else if (k == "--angle-step")
        {
            std::string v = next();
            angleStep = (v == "auto") ? 0.0 : atof(v.c_str());
        }
        else if (k == "--max-overlap") maxOverlap = atof(next().c_str());
        else if (k == "--contrast")
        {
            std::string v = next();
            if (v != "auto")
            {
                size_t comma = v.find(',');
                if (comma == std::string::npos)
                {
                    cHigh = atof(v.c_str());
                    cLow = cHigh * 0.5;
                }
                else
                {
                    cLow = atof(v.substr(0, comma).c_str());
                    cHigh = atof(v.substr(comma + 1).c_str());
                }
            }
        }
        else { std::fprintf(stderr, "unknown option %s\n", k.c_str()); return 2; }
    }

    cv::Mat templ = cv::imread(argv[1], cv::IMREAD_COLOR);
    cv::Mat search = cv::imread(argv[2], cv::IMREAD_COLOR);
    if (templ.empty() || search.empty())
    {
        std::fprintf(stderr, "cannot read images\n");
        return 2;
    }

    try
    {
        match::halcon::CreateParams cp;
        cp.angleStart = deg2rad(angleStart);
        cp.angleExtent = deg2rad(angleExtent);
        cp.angleStep = deg2rad(angleStep);
        cp.optimization = optimization;
        cp.metric = metric;
        cp.contrastLow = cLow;
        cp.contrastHigh = cHigh;
        cp.minContrast = minContrast;

        double t0 = nowMs();
        match::halcon::ShapeModel model = match::halcon::CreateShapeModel(templ, cp);
        double tLearn = nowMs() - t0;

        std::printf("MODEL levels=%d angle_start=%.9f angle_extent=%.9f angle_step=%.9f\n",
                    (int)model.levels.size(), model.angleStart, model.angleExtent,
                    model.angleStep);
        std::printf("MODEL origin row=%.9f col=%.9f  template=%s\n", model.originRow,
                    model.originCol, argv[1]);
        std::printf("MODEL min_contrast=%.3f metric=%s\n", model.minContrastUsed,
                    model.metric.c_str());
        std::printf("MODEL points: ");
        for (size_t i = 0; i < model.levels.size(); ++i)
            std::printf("L%zu=%zu ", i, model.levels[i].points.size());
        std::printf(" learn=%.1fms\n", tLearn);

        if (!dumpLevel0.empty())
            match::halcon::DumpModelPoints(model, 0, dumpLevel0);

        std::vector<match::halcon::Match> res;
        double tFind = 0;
        for (int rep = 0; rep < repeat; ++rep)
        {
            t0 = nowMs();
            res = match::halcon::FindShapeModel(search, model, deg2rad(angleStart),
                                                deg2rad(angleExtent), minScore, numMatches,
                                                maxOverlap, subPixel, numLevels, 0.9);
            tFind = nowMs() - t0;
            if (repeat > 1)
                std::printf("TIME find[%d]=%.1fms\n", rep, tFind);
        }

        std::printf("RESULT count=%d\n", (int)res.size());
        for (const match::halcon::Match& m : res)
            std::printf("MATCH %.9f %.9f %.9f %.9f\n", m.row, m.col, rad2deg(m.angle), m.score);
        std::printf("TIME learn=%.1fms find=%.1fms\n", tLearn, tFind);
    }
    catch (const std::exception& e)
    {
        std::fprintf(stderr, "ERROR: %s\n", e.what());
        return 3;
    }
    return 0;
}
