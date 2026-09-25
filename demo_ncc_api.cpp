// NCC 接口（ncc/ncc_model.h）的用法示例 + 自检。
//
// 特意用与 shape 侧同一份数据（test/case1）：同一个工件、同一个位姿，
// 两套算法应当给出相近的 Row/Column/Angle —— 这既是 NCC 接口的验证，
// 也是两套接口坐标与角度约定一致性的交叉验证。
//
// 跑法：demo_ncc_api [--view]

#include "ncc/ncc_model.h"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>

#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <string>
#include <vector>

#ifndef SBM_TEST_PREFIX
#define SBM_TEST_PREFIX "./test/"
#endif

namespace {

int g_pass = 0;
int g_fail = 0;

void check(bool ok, const std::string& name, const std::string& detail = "")
{
    if (ok)
    {
        ++g_pass;
        std::printf("[PASS] %s %s\n", name.c_str(), detail.c_str());
    }
    else
    {
        ++g_fail;
        std::printf("[FAIL] %s %s\n", name.c_str(), detail.c_str());
    }
}

std::string fmt(const char* format, ...)
{
    char buf[512];
    va_list args;
    va_start(args, format);
    std::vsnprintf(buf, sizeof(buf), format, args);
    va_end(args);
    return std::string(buf);
}

double angleDiffDeg(double a, double b)
{
    double d = std::fmod(a - b, 360.0);
    if (d > 180.0) d -= 360.0;
    if (d <= -180.0) d += 360.0;
    return d;
}

std::string prefix() { return std::string(SBM_TEST_PREFIX); }

cv::Mat readImage(const std::string& relative)
{
    const cv::Mat img = cv::imread(prefix() + relative);
    if (img.empty())
        std::printf("[WARN] cannot read %s\n", (prefix() + relative).c_str());
    return img;
}

/// 与 shape 侧 demo 相同的模板：train.png 的 ROI(130,110,270,270)
cv::Mat case1Template()
{
    cv::Mat train = readImage("case1/train.png");
    if (train.empty())
        return cv::Mat();
    return train(cv::Rect(130, 110, 270, 270)).clone();
}

// 参考真值（与 shape 侧一致，来自独立测量）：模板中心在 test.png 的
// (column, row) ≈ (265, 243)，物体相对模板图像旋转约 340.5°（即 -19.5°）
const double kExpectedColumn = 265.0;
const double kExpectedRow = 243.0;
const double kExpectedAngleDeg = -19.5;

} // namespace

int main(int argc, char** argv)
{
    bool view = false;
    bool sweep = false;
    int levels = 0;          // 0 = 自动
    double minScore = 0.5;
    for (int i = 1; i < argc; ++i)
    {
        const std::string a = argv[i];
        if (a == "--view")
            view = true;
        else if (a == "--sweep")
            sweep = true;
        else if (a == "--levels" && i + 1 < argc)
            levels = std::atoi(argv[++i]);
        else if (a == "--minscore" && i + 1 < argc)
            minScore = std::atof(argv[++i]);
    }

    std::printf("NCC demo, test data: %s (levels=%d minScore=%.2f)\n\n", prefix().c_str(), levels,
                minScore);

    const cv::Mat templ = case1Template();
    const cv::Mat scene = readImage("case1/test.png");
    if (templ.empty() || scene.empty())
    {
        std::printf("[FAIL] cannot load test data\n");
        return 1;
    }

    // ---------------------------------------------------------------- 角度扫描诊断
    // --sweep：把角度范围切成 2 度的小窗逐个搜索，打印每个窗内的最好成绩。
    // 用来观察"分数随角度怎么分布"，判断搜索是漏了高分区还是评分本身如此
    if (sweep)
    {
        match::NccModelID sid = match::kInvalidNccModelID;
        match::CreateNccModel(templ, levels, match::deg2rad(-180.0), match::deg2rad(360.0), 0.0,
                              "use_polarity", &sid);
        std::printf("       angle sweep (2 deg windows, top result each):\n");
        for (int a = -180; a < 180; a += 2)
        {
            std::vector<double> r, c, g, s;
            match::FindNccModel(scene, sid, match::deg2rad(a), match::deg2rad(2.0), 0.9, 1, 1.0,
                                "none", 0, 0.0, &r, &c, &g, &s);
            if (!s.empty())
                std::printf("         [%4d,%4d) score=%.4f col=%.1f row=%.1f\n", a, a + 2, s[0],
                            c[0], r[0]);
        }
        match::ClearNccModel(sid);
    }

    // ---------------------------------------------------------------- 建模
    match::NccModelID id = match::kInvalidNccModelID;
    const std::chrono::steady_clock::time_point t_learn = std::chrono::steady_clock::now();
    match::CreateNccModel(templ, levels, match::deg2rad(-180.0), match::deg2rad(360.0),
                          /*AngleStep*/0.0, "use_polarity", &id);
    const double learn_ms = std::chrono::duration<double, std::milli>(
                                std::chrono::steady_clock::now() - t_learn).count();
    check(id > 0, "CreateNccModel", fmt("handle=%d, %.0fms", id, learn_ms));

    int modelLevels = 0;
    double a0 = 0, a1 = 0, a2 = 0;
    std::string metric;
    match::GetNccModelParams(id, &modelLevels, &a0, &a1, &a2, &metric);
    std::printf("       levels=%d angleStart=%.1fdeg extent=%.1fdeg step=%.2fdeg metric=%s\n",
                levels, match::rad2deg(a0), match::rad2deg(a1), match::rad2deg(a2),
                metric.c_str());

    // ---------------------------------------------------------------- 查找
    std::vector<double> row, col, ang, score;
    const std::chrono::steady_clock::time_point t_find = std::chrono::steady_clock::now();
    match::FindNccModel(scene, id, match::deg2rad(-180.0), match::deg2rad(360.0),
                        minScore, /*NumMatches*/1, /*MaxOverlap*/0.5,
                        "none", /*NumLevels*/0, /*Greediness*/0.0,
                        &row, &col, &ang, &score);
    const double find_ms = std::chrono::duration<double, std::milli>(
                               std::chrono::steady_clock::now() - t_find).count();

    check(!row.empty(), "FindNccModel found something", fmt("%zu result(s), %.0fms",
                                                            row.size(), find_ms));
    if (row.empty())
    {
        match::ClearNccModel(id);
        std::printf("\n%d passed, %d failed\n", g_pass, g_fail);
        return 1;
    }

    std::printf("       Row=%.2f Column=%.2f Angle=%.3f deg Score=%.4f\n", row[0], col[0],
                match::rad2deg(ang[0]), score[0]);

    // 诊断输出：全范围搜索里分数排前的几个位姿。
    // 这个工件（带缺口的圆筒）转 180 度后灰度上很像，NCC 在粗层可能更喜欢反向位姿，
    // 所以把候选打出来便于判断"没找到正确位姿"和"选错了位姿"这两种情况。
    {
        std::vector<double> dRow, dCol, dAng, dScore;
        match::FindNccModel(scene, id, match::deg2rad(-180.0), match::deg2rad(360.0), 0.5, 8, 1.0,
                            "none", 0, 0.0, &dRow, &dCol, &dAng, &dScore);
        std::printf("       top candidates (full range):\n");
        for (size_t i = 0; i < dRow.size() && i < 8; ++i)
            std::printf("         #%zu score=%.4f angle=%7.2f deg col=%.1f row=%.1f\n", i,
                        dScore[i], match::rad2deg(dAng[i]), dCol[i], dRow[i]);
    }

    check(score[0] >= 0.5, "score", fmt("%.4f", score[0]));

    // 交叉验证：真值位姿处的"NCC 真实取值"是多少？
    // 把场景反向旋转回模板姿态，截出模板对应的区域，用 cv::matchTemplate 单点对拍。
    // 这能区分两种失败：数据本身相关性就不高，还是搜索没找到那个高相关位姿。
    {
        cv::Mat gray;
        if (scene.channels() == 1)
            gray = scene;
        else
            cv::cvtColor(scene, gray, cv::COLOR_BGR2GRAY);

        const cv::Mat rot = cv::getRotationMatrix2D(
            cv::Point2f(static_cast<float>(kExpectedColumn), static_cast<float>(kExpectedRow)),
            -kExpectedAngleDeg, 1.0);   // 反向旋转回模板姿态
        cv::Mat warped;
        cv::warpAffine(gray, warped, rot, gray.size());

        cv::Mat templGray;
        if (templ.channels() == 1)
            templGray = templ;
        else
            cv::cvtColor(templ, templGray, cv::COLOR_BGR2GRAY);

        const int x0 = static_cast<int>(kExpectedColumn) - templGray.cols / 2;
        const int y0 = static_cast<int>(kExpectedRow) - templGray.rows / 2;
        if (x0 >= 0 && y0 >= 0 && x0 + templGray.cols <= warped.cols &&
            y0 + templGray.rows <= warped.rows)
        {
            const cv::Mat region = warped(cv::Rect(x0, y0, templGray.cols, templGray.rows));
            cv::Mat ncc;
            cv::matchTemplate(region, templGray, ncc, cv::TM_CCOEFF_NORMED);
            std::printf("       NCC at the ground-truth pose (independent check): %.4f\n",
                        ncc.at<float>(0, 0));
        }
    }
    // 与 shape 侧同一套真值：允许 ±4px / ±2.5deg（NCC 的角度栅格受顶层模板尺寸限制，
    // 粗一些是正常的；开亚像素后会收紧）
    check(std::fabs(col[0] - kExpectedColumn) <= 4.0, "column vs the same ground truth as shape",
          fmt("got %.2f, expect %.0f", col[0], kExpectedColumn));
    check(std::fabs(row[0] - kExpectedRow) <= 4.0, "row vs the same ground truth as shape",
          fmt("got %.2f, expect %.0f", row[0], kExpectedRow));
    check(std::fabs(angleDiffDeg(match::rad2deg(ang[0]), kExpectedAngleDeg)) <= 2.5,
          "angle vs the same ground truth as shape",
          fmt("got %.2f deg, expect %.2f", match::rad2deg(ang[0]), kExpectedAngleDeg));

    // 亚像素
    std::vector<double> rowSP, colSP, angSP, scoreSP;
    match::FindNccModel(scene, id, match::deg2rad(-180.0), match::deg2rad(360.0), 0.5, 1, 0.5,
                        "least_squares", 0, 0.0, &rowSP, &colSP, &angSP, &scoreSP);
    if (!rowSP.empty())
        std::printf("       subpixel: Row=%.3f Column=%.3f Angle=%.4f deg\n", rowSP[0], colSP[0],
                    match::rad2deg(angSP[0]));
    check(!rowSP.empty() &&
              std::fabs(angleDiffDeg(match::rad2deg(angSP[0]), kExpectedAngleDeg)) <=
                  std::fabs(angleDiffDeg(match::rad2deg(ang[0]), kExpectedAngleDeg)) + 1e-6,
          "subpixel is at least as close to the ground truth as the pixel grid",
          fmt("grid %.2f deg -> subpixel %.2f deg", match::rad2deg(ang[0]),
              rowSP.empty() ? 0.0 : match::rad2deg(angSP[0])));

    // ---------------------------------------------------------------- SIMD 开关
    match::SetNccModelSIMD(true);
    std::vector<double> rowS, colS, angS, scoreS;
    match::FindNccModel(scene, id, match::deg2rad(-180.0), match::deg2rad(360.0), 0.5, 1, 0.5,
                        "none", 0, 0.0, &rowS, &colS, &angS, &scoreS);
    if (!rowS.empty() && !row.empty())
        std::printf("       SIMD:   Row=%.3f Column=%.3f Angle=%.4f deg Score=%.4f\n", rowS[0],
                    colS[0], match::rad2deg(angS[0]), scoreS[0]);
    // SSE2 那条路用整数累加、OpenCV 那条用 float，同一个位姿的分数可能有微小差异；
    // 只要求位姿在亚像素量级上一致，不要求逐位相等
    check(rowS.size() == row.size() && !rowS.empty() &&
              std::fabs(rowS[0] - row[0]) < 0.5 && std::fabs(colS[0] - col[0]) < 0.5 &&
              std::fabs(angleDiffDeg(match::rad2deg(angS[0]), match::rad2deg(ang[0]))) < 0.2,
          "SIMD on/off agrees within a fraction of a pixel",
          fmt("dRow=%.3f dCol=%.3f dAngle=%.3f deg", rowS[0] - row[0], colS[0] - col[0],
              angleDiffDeg(match::rad2deg(angS[0]), match::rad2deg(ang[0]))));
    match::SetNccModelSIMD(false);

    // ---------------------------------------------------------------- 极性
    match::NccModelID idPolar = match::kInvalidNccModelID;
    match::CreateNccModel(templ, 0, match::deg2rad(-180.0), match::deg2rad(360.0), 0.0,
                          "ignore_global_polarity", &idPolar);
    std::vector<double> rowP, colP, angP, scoreP;
    match::FindNccModel(scene, idPolar, match::deg2rad(-180.0), match::deg2rad(360.0), 0.5, 1,
                        0.5, "none", 0, 0.0, &rowP, &colP, &angP, &scoreP);
    check(!rowP.empty(), "Metric=ignore_global_polarity still finds the part",
          fmt("%zu result(s)", rowP.size()));
    match::ClearNccModel(idPolar);

    // ---------------------------------------------------------------- 模型文件
    const std::string model_file = "case1_ncc.ncm";
    match::WriteNccModel(id, model_file);
    match::NccModelID idFromFile = match::kInvalidNccModelID;
    match::ReadNccModel(model_file, &idFromFile);
    std::vector<double> rowF, colF, angF, scoreF;
    match::FindNccModel(scene, idFromFile, match::deg2rad(-180.0), match::deg2rad(360.0), 0.5, 1,
                        0.5, "none", 0, 0.0, &rowF, &colF, &angF, &scoreF);
    check(rowF == row && colF == col && angF == ang && scoreF == score,
          "Write/Read model round-trip is bit-identical");
    match::ClearNccModel(idFromFile);

    // ---------------------------------------------------------------- 扩展接口
    match::NccMatchOptions opt;
    opt.angle_range_deg[0][0] = -25.0;
    opt.angle_range_deg[0][1] = -15.0;
    opt.range_count = 1;
    opt.min_score = 0.5;
    opt.num_matches = 0;
    opt.max_overlap = 1.0;
    opt.sub_pixel = "none";
    std::vector<match::NccMatch> matches;
    cv::Mat topImage;
    std::vector<match::NccCandidate> topCands;
    opt.collect_debug = true;
    match::FindNccModelEx(scene, id, opt, &matches, &topImage, &topCands);
    bool in_range = !matches.empty();
    for (size_t i = 0; i < matches.size(); ++i)
        in_range = in_range && (matches[i].angle_deg >= -25.0 && matches[i].angle_deg <= -15.0);
    check(in_range, "NccMatchOptions angle range filter",
          fmt("%zu result(s) in [-25,-15] deg, %zu top-level candidates collected",
              matches.size(), topCands.size()));
    check(!topImage.empty() && !topCands.empty(), "collect_debug returns the debug data",
          fmt("top image %dx%d", topImage.cols, topImage.rows));

    // 四角点应当能框住目标：矩形的中心与 Row/Column 一致
    if (!matches.empty())
    {
        const double cx = (matches[0].corners[0].x + matches[0].corners[2].x) / 2.0;
        const double cy = (matches[0].corners[0].y + matches[0].corners[2].y) / 2.0;
        check(std::fabs(cx - matches[0].column) <= 1.0 && std::fabs(cy - matches[0].row) <= 1.0,
              "result corners are consistent with Row/Column",
              fmt("center (%.1f,%.1f) vs ref (%.1f,%.1f)", cx, cy, matches[0].column,
                  matches[0].row));
    }

    // ---------------------------------------------------------------- 多模型
    // 同一个模型传两次：与 shape 侧同样的判定方式
    std::vector<double> rowM, colM, angM, scoreM;
    std::vector<int> modelM;
    match::FindNccModels(scene, { id, id }, match::deg2rad(-180.0), match::deg2rad(360.0), 0.5, 4,
                         1.0, "none", 0, 0.0, &rowM, &colM, &angM, &scoreM, &modelM);
    check(rowM.size() >= 2 && modelM.size() == rowM.size(),
          "FindNccModels returns Model indices", fmt("%zu results", rowM.size()));

    // ---------------------------------------------------------------- 异常路径
    bool threw = false;
    try
    {
        std::vector<double> r, c, a, s;
        match::FindNccModel(scene, 999999, 0.0, 1.0, 0.5, 1, 0.5, "none", 0, 0.0, &r, &c, &a, &s);
    }
    catch (const std::invalid_argument&)
    {
        threw = true;
    }
    check(threw, "invalid handle throws std::invalid_argument");

    threw = false;
    try
    {
        std::vector<double> r, c, a, s;
        // 角度范围超出建模范围（模型是 -180..180，这里请求 0..720）
        match::FindNccModel(scene, id, match::deg2rad(0.0), match::deg2rad(720.0), 0.5, 1, 0.5,
                            "none", 0, 0.0, &r, &c, &a, &s);
    }
    catch (const std::invalid_argument&)
    {
        threw = true;
    }
    check(threw, "angle range beyond the model range throws");

    threw = false;
    try
    {
        match::NccModelID bad = match::kInvalidNccModelID;
        match::ReadNccModel("no_such_file.ncm", &bad);
    }
    catch (const std::runtime_error&)
    {
        threw = true;
    }
    check(threw, "missing model file throws std::runtime_error");

    // ---------------------------------------------------------------- 目视
    if (view)
    {
        cv::Mat canvas;
        if (scene.channels() == 1)
            cv::cvtColor(scene, canvas, cv::COLOR_GRAY2BGR);
        else
            canvas = scene.clone();

        std::vector<match::NccMatch> drawn;
        match::FindNccModelEx(scene, id, opt, &drawn, NULL, NULL);
        for (size_t i = 0; i < drawn.size(); ++i)
            for (int k = 0; k < 4; ++k)
                cv::line(canvas, drawn[i].corners[k], drawn[i].corners[(k + 1) % 4],
                         cv::Scalar(0, 0, 255), 2);
        cv::imwrite("demo_ncc_result.png", canvas);
        cv::imshow("ncc", canvas);
        cv::waitKey(0);
    }

    match::ClearNccModel(id);
    match::ClearAllNccModels();
    check(match::GetNccModelCount() == 0, "ClearAllNccModels");

    std::printf("\n%d passed, %d failed\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
