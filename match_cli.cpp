// 命令行匹配工具：拿一对图片跑 match 命名空间下的两套算法，打印耗时与结果。
//
//   match_cli <模板图> <搜索图> [选项]
//     --algo ncc|shape|shapeMatch|all   默认 both（ncc+shape；all 再加 shapeMatch）
//     --tol <度>              ± 角度容差，默认 30
//     --score <0~1>           MinScore，默认 0.5
//     --maxpos <n>            最多输出几个，默认 5
//     --levels <n>            金字塔层数，0 = 自动（默认）
//     --nosubpixel            关掉亚像素精修（默认开）
//
// 用来快速验证一对新图能不能匹配、耗时多少，不依赖界面。

#include "shape_model.h"
#include "matching/shapeMatch.h"
#include "ncc/ncc_model.h"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

namespace {

double g_tolDeg = 30.0;
double g_minScore = 0.5;
int g_maxPos = 5;
int g_levels = 0;
bool g_subPixel = true;
double g_angleStartDeg = 0.0;   // 形状侧的训练起始角；界面用的是 -180
double g_contrast = 0.0;        // 形状侧的 Contrast（0 = 自动）
int g_reduceArea = 256;         // NCC 的 MinReduceArea，界面默认 256
double g_minContrast = 0.0;     // 形状侧的 MinContrast（0 = 自动，映射到 weak_threshold）
bool g_gray = false;            // 按灰度读图（界面就是这样读的）

double nowMs(const std::chrono::steady_clock::time_point& t0)
{
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
}

void printResults(const std::vector<double>& row, const std::vector<double>& col,
                  const std::vector<double>& ang, const std::vector<double>& score)
{
    if (row.empty())
    {
        std::printf("   没有结果（MinScore=%.2f ±%.0f 度）\n", g_minScore, g_tolDeg);
        return;
    }
    for (size_t i = 0; i < row.size(); ++i)
        std::printf("    #%zu  Row=%9.2f  Column=%9.2f  Angle=%8.3f deg  Score=%.4f\n", i, row[i],
                    col[i], match::rad2deg(ang[i]), score[i]);
}

void runNcc(const cv::Mat& templ, const cv::Mat& scene)
{
    std::printf("[NCC]\n");
    match::NccModelID id = match::kInvalidNccModelID;
    try
    {
        std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
        match::CreateNccModel(templ, g_levels, match::deg2rad(-180.0), match::deg2rad(360.0),
                              0.0, "use_polarity", &id, g_reduceArea);
        const double learn = nowMs(t0);

        int levels = 0;
        match::GetNccModelParams(id, &levels, NULL, NULL, NULL, NULL);

        std::vector<double> row, col, ang, score;
        t0 = std::chrono::steady_clock::now();
        match::FindNccModel(scene, id, match::deg2rad(-g_tolDeg), match::deg2rad(2 * g_tolDeg),
                            g_minScore, g_maxPos, 0.5, g_subPixel ? "least_squares" : "none",
                            g_levels, 0.0, &row, &col, &ang, &score);
        std::printf("  建模 %.0fms（%d 层）  查找 %.0fms（%zu 个结果）\n", learn, levels, nowMs(t0),
                    row.size());
        printResults(row, col, ang, score);
        match::ClearNccModel(id);
    }
    catch (const std::exception& e)
    {
        std::printf("  失败：%s\n", e.what());
        match::ClearNccModel(id);
    }
}

void runShape(const cv::Mat& templ, const cv::Mat& scene)
{
    std::printf("[Shape / Linemod]\n");
    match::ShapeModelID id = match::kInvalidModelID;
    try
    {
        std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
        match::CreateShapeModel(templ, g_levels, match::deg2rad(g_angleStartDeg), 2 * CV_PI, match::deg2rad(1.0), "auto",
                                "use_polarity", g_contrast, g_minContrast, &id);
        const double learn = nowMs(t0);

        int levels = 0, numFeatures = 0, tw = 0, th = 0;
        double aStart = 0, aExtent = 0, aStep = 0;
        match::GetShapeModelParams(id, &levels, &aStart, &aExtent, &aStep, &numFeatures, &tw, &th);
        const int iTemplates =
            (aStep > 1e-9) ? (int)(match::rad2deg(aExtent) / match::rad2deg(aStep) + 1.5) : 0;
        std::printf("  %d 层金字塔, 角度表 %.0f~%.0f 度（步长 %.2f 度, 约 %d 个模板）, "
                    "每层特征数上限 %d, 训练图 %dx%d\n",
                    levels, match::rad2deg(aStart), match::rad2deg(aStart + aExtent),
                    match::rad2deg(aStep), iTemplates, numFeatures, tw, th);

        std::vector<double> row, col, ang, score;
        t0 = std::chrono::steady_clock::now();
        match::FindShapeModel(scene, id, match::deg2rad(-g_tolDeg), match::deg2rad(2 * g_tolDeg),
                              g_minScore, g_maxPos, 0.5, g_subPixel ? "least_squares" : "none",
                              0, 0.0, &row, &col, &ang, &score);
        std::printf("  建模 %.0fms  查找 %.0fms（%zu 个结果）\n", learn, nowMs(t0), row.size());
        printResults(row, col, ang, score);
        match::ClearShapeModel(id);
    }
    catch (const std::exception& e)
    {
        std::printf("  失败：%s\n", e.what());
        match::ClearShapeModel(id);
    }
}

void runShapeMatch(const cv::Mat& templ, const cv::Mat& scene)
{
    std::printf("[Shape / HALCON 复现]\n");
    try
    {
        match::shapeMatch::CreateParams cp;
        cp.numLevels = g_levels;
        cp.angleStart = match::deg2rad(g_angleStartDeg);
        cp.angleExtent = 2 * CV_PI;
        cp.optimization = "auto";
        cp.metric = "use_polarity";
        cp.contrastLow = 0.0;
        cp.contrastHigh = g_contrast;
        cp.minContrast = g_minContrast;

        std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
        const match::shapeMatch::ShapeModel model = match::shapeMatch::CreateShapeModel(templ, cp);
        const double learn = nowMs(t0);

        std::printf("  %d 层金字塔, 角度步长 %.3f 度, 特征点 ",
                    (int)model.levels.size(), match::rad2deg(model.angleStep));
        for (size_t i = 0; i < model.levels.size(); ++i)
            std::printf("L%zu=%zu ", i, model.levels[i].points.size());
        std::printf("\n");

        t0 = std::chrono::steady_clock::now();
        const std::vector<match::shapeMatch::Match> res = match::shapeMatch::FindShapeModel(
            scene, model, match::deg2rad(-g_tolDeg), match::deg2rad(2 * g_tolDeg), g_minScore,
            g_maxPos, 0.5, g_subPixel ? "least_squares" : "none", 0, 0.9);
        std::printf("  建模 %.0fms  查找 %.0fms（%zu 个结果）\n", learn, nowMs(t0), res.size());
        if (res.empty())
        {
            std::printf("   没有结果（MinScore=%.2f ±%.0f 度）\n", g_minScore, g_tolDeg);
            return;
        }
        for (size_t i = 0; i < res.size(); ++i)
            std::printf("    #%zu  Row=%9.2f  Column=%9.2f  Angle=%8.3f deg  Score=%.4f\n", i + 1,
                        res[i].row, res[i].col, match::rad2deg(res[i].angle), res[i].score);
    }
    catch (const std::exception& e)
    {
        std::printf("  失败：%s\n", e.what());
    }
}

} // namespace

int main(int argc, char** argv)
{
    if (argc < 3)
    {
        std::printf("用法：match_cli <模板图> <搜索图> [--algo ncc|shape|shapeMatch|both|all] [--tol 度] "
                    "[--score 0~1] [--maxpos n] [--levels n] [--nosubpixel]\n");
        return 1;
    }

    const std::string templPath = argv[1];
    const std::string scenePath = argv[2];
    std::string algo = "both";
    for (int i = 3; i < argc; ++i)
    {
        const std::string a = argv[i];
        if (a == "--algo" && i + 1 < argc)
            algo = argv[++i];
        else if (a == "--tol" && i + 1 < argc)
            g_tolDeg = std::atof(argv[++i]);
        else if (a == "--score" && i + 1 < argc)
            g_minScore = std::atof(argv[++i]);
        else if (a == "--maxpos" && i + 1 < argc)
            g_maxPos = std::atoi(argv[++i]);
        else if (a == "--levels" && i + 1 < argc)
            g_levels = std::atoi(argv[++i]);
        else if (a == "--nosubpixel")
            g_subPixel = false;
        else if (a == "--anglestart" && i + 1 < argc)
            g_angleStartDeg = std::atof(argv[++i]);
        else if (a == "--gray")
            g_gray = true;
        else if (a == "--contrast" && i + 1 < argc)
            g_contrast = std::atof(argv[++i]);
        else if (a == "--reduce" && i + 1 < argc)
            g_reduceArea = std::atoi(argv[++i]);
        else if (a == "--mincontrast" && i + 1 < argc)
            g_minContrast = std::atof(argv[++i]);
    }

    const int readFlag = g_gray ? cv::IMREAD_GRAYSCALE : cv::IMREAD_COLOR;
    const cv::Mat templ = cv::imread(templPath, readFlag);
    const cv::Mat scene = cv::imread(scenePath, readFlag);
    if (templ.empty() || scene.empty())
    {
        std::printf("读图失败：%s%s\n", templ.empty() ? templPath.c_str() : scenePath.c_str(), "");
        return 1;
    }

    std::printf("模板 %s (%dx%d, %d 通道)\n搜索图 %s (%dx%d, %d 通道)\n参数：±%.0f 度, MinScore=%.2f, "
                "MaxPos=%d, Levels=%d, SubPixel=%s\n\n",
                templPath.c_str(), templ.cols, templ.rows, templ.channels(), scenePath.c_str(),
                scene.cols, scene.rows, scene.channels(), g_tolDeg, g_minScore, g_maxPos, g_levels,
                g_subPixel ? "on" : "off");

    if (algo == "ncc" || algo == "both" || algo == "all")
        runNcc(templ, scene);
    if (algo == "shape" || algo == "both" || algo == "all")
        runShape(templ, scene);
    if (algo == "shapeMatch" || algo == "all")
        runShapeMatch(templ, scene);
    return 0;
}
