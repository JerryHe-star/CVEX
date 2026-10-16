// Halcon 风格 shape model 接口的用法示例 + 自检矩阵。
//
// 跑法：shape_model_demo [--view]
//   --view 会把结果画出来并 imshow（默认不开窗口，便于无人值守跑自检）

#include "shape_model.h"
#include "shape_model_internal.h"   // 仅 demo 用：统计每个模板的特征数

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <iostream>
#include <string>
#include <random>
#include <thread>
#include <vector>

#ifndef SBM_TEST_PREFIX
#define SBM_TEST_PREFIX "./test/"
#endif

using namespace match;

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

/// 把角度差归一到 (-180, 180]
double angleDiffDeg(double a_deg, double b_deg)
{
    double d = std::fmod(a_deg - b_deg, 360.0);
    if (d > 180.0) d -= 360.0;
    if (d <= -180.0) d += 360.0;
    return d;
}

std::string prefix()
{
    return std::string(SBM_TEST_PREFIX);
}

cv::Mat readImage(const std::string& relative)
{
    const cv::Mat img = cv::imread(prefix() + relative);
    if (img.empty())
        std::printf("[WARN] cannot read %s\n", (prefix() + relative).c_str());
    return img;
}

/// case1 的训练模板：train.png 的 ROI(130,110,270,270)，与仓库自带的 test.cpp 一致
cv::Mat case1Template()
{
    cv::Mat train = readImage("case1/train.png");
    if (train.empty())
        return cv::Mat();
    return train(cv::Rect(130, 110, 270, 270)).clone();
}

/// 图像上"强边缘"的掩码：幅值超过 99 分位的一半
cv::Mat strongEdgeMask(const cv::Mat& image, double& scale)
{
    cv::Mat gray;
    if (image.channels() == 1)
        gray = image;
    else
        cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);

    cv::Mat blur, dx, dy, mag;
    cv::GaussianBlur(gray, blur, cv::Size(7, 7), 0);
    cv::Sobel(blur, dx, CV_32F, 1, 0, 3);
    cv::Sobel(blur, dy, CV_32F, 0, 1, 3);
    cv::magnitude(dx, dy, mag);

    cv::Mat flat = mag.reshape(1, 1).clone();
    cv::sort(flat, flat, cv::SORT_ASCENDING);
    const float top = flat.at<float>(0, static_cast<int>(flat.cols * 0.99));
    scale = top;
    cv::Mat mask;
    cv::compare(mag, top * 0.5, mask, cv::CMP_GT);
    return mask;
}

/// 每个特征点到最近强边缘像素的距离（切比雪夫距离，像素）。
/// 位姿正确时应该在 1px 量级；角度或坐标错几十像素时这个值会直接爆掉 ——
/// 所以它能在不依赖任何硬编码真值的前提下验证 Row/Column/Angle 三者互相自洽。
void edgeDistances(const cv::Mat& edge_mask, const std::vector<cv::Point2f>& points,
                   int max_radius, std::vector<double>& dists, int& hits_at_2px)
{
    dists.clear();
    hits_at_2px = 0;
    dists.reserve(points.size());

    for (size_t i = 0; i < points.size(); ++i)
    {
        const int cx = static_cast<int>(points[i].x + 0.5f);
        const int cy = static_cast<int>(points[i].y + 0.5f);
        int found = max_radius + 1;
        for (int r = 0; r <= max_radius && found > max_radius; ++r)
        {
            bool hit = false;
            for (int dy = -r; dy <= r && !hit; ++dy)
            {
                const int y = cy + dy;
                if (y < 0 || y >= edge_mask.rows)
                    continue;
                const uchar* row = edge_mask.ptr<uchar>(y);
                const int step = (std::abs(dy) == r) ? 1 : 2 * r;
                for (int dx = -r; dx <= r; dx += step)
                {
                    const int x = cx + dx;
                    if (x < 0 || x >= edge_mask.cols)
                        continue;
                    if (row[x])
                    {
                        hit = true;
                        break;
                    }
                }
            }
            if (hit)
                found = r;
        }
        if (found <= 2)
            ++hits_at_2px;
        dists.push_back(static_cast<double>(found));
    }

    std::sort(dists.begin(), dists.end());
}

double percentile(const std::vector<double>& sorted, double q)
{
    if (sorted.empty())
        return 0.0;
    size_t idx = static_cast<size_t>(q * (sorted.size() - 1) + 0.5);
    return sorted[std::min(idx, sorted.size() - 1)];
}

/// 取某个模板 level-0 特征在当前位姿下映射回图像的坐标
std::vector<cv::Point2f> featurePointsAtPose(ShapeModelID id, int template_id,
                                             double col, double row)
{
    const std::shared_ptr<detail::Model> model = detail::findModel(id);
    const std::vector<match::shape::Template>& tp =
        model->detector->getTemplates(model->class_id, template_id);

    const double raw_x = col + tp[0].tl_x - model->train_width / 2.0;
    const double raw_y = row + tp[0].tl_y - model->train_height / 2.0;

    std::vector<cv::Point2f> pts(tp[0].features.size());
    for (size_t i = 0; i < tp[0].features.size(); ++i)
        pts[i] = cv::Point2f(static_cast<float>(tp[0].features[i].x + raw_x),
                             static_cast<float>(tp[0].features[i].y + raw_y));
    return pts;
}

// ---------------------------------------------------------------- 1. 坐标/角度

void testCase1(bool view)
{
    const cv::Mat templ = case1Template();
    const cv::Mat test = readImage("case1/test.png");
    if (templ.empty() || test.empty())
    {
        check(false, "case1:data", "missing test data");
        return;
    }

    ShapeModelID id = kInvalidModelID;
    CreateShapeModel(templ, 0, 0.0, 2 * CV_PI, deg2rad(1.0), "auto", "use_polarity",
                     0.0, 0.0, &id);
    check(id > 0, "case1:CreateShapeModel", fmt("handle=%d", id));

    std::vector<double> row, col, ang, score;
    const std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
    FindShapeModel(test, id, 0.0, 2 * CV_PI, 0.9, 1, 0.5, "none", 0, 0.0,
                   &row, &col, &ang, &score);
    const double ms = std::chrono::duration<double, std::milli>(
                          std::chrono::steady_clock::now() - t0).count();

    check(row.size() == 1, "case1:found one", fmt("size=%zu %.0fms", row.size(), ms));
    if (row.empty())
    {
        ClearShapeModel(id);
        return;
    }

    std::printf("       Row=%.3f Column=%.3f Angle=%.4f rad (%.2f deg) Score=%.4f\n",
                row[0], col[0], ang[0], rad2deg(ang[0]), score[0]);

    // 参考真值：Plan 阶段用 Python+OpenCV 独立测得（模板中心在 test.png 的
    // (col,row) ≈ (265,243)，模板需要旋转 340.5°），允许 ±3px / ±0.6°
    check(score[0] >= 0.90, "case1:score", fmt("%.4f", score[0]));
    check(std::fabs(angleDiffDeg(rad2deg(ang[0]), 340.5)) <= 0.6, "case1:angle",
          fmt("got %.2f deg, expect 340.5 +/- 0.6", rad2deg(ang[0])));
    check(std::fabs(col[0] - 265.0) <= 3.0, "case1:column", fmt("got %.2f, expect 265", col[0]));
    check(std::fabs(row[0] - 243.0) <= 3.0, "case1:row", fmt("got %.2f, expect 243", row[0]));

    // 特征点投回图像后到强边缘的距离。角度或坐标算错都会让这一项崩掉，
    // 因此它可以独立于上面的硬编码真值交叉验证位姿自洽性
    double mag_scale = 0.0;
    const cv::Mat edge_mask = strongEdgeMask(test, mag_scale);
    const std::vector<cv::Point2f> pts = featurePointsAtPose(id, 0, col[0], row[0]);
    std::vector<double> dists;
    int hits2 = 0;
    edgeDistances(edge_mask, pts, 25, dists, hits2);
    const double median_d = percentile(dists, 0.5);
    const double p90_d = percentile(dists, 0.9);
    check(median_d <= 2.0, "case1:median distance to a strong edge",
          fmt("median=%.1fpx p90=%.1fpx hit@2px=%.2f (%zu points)",
              median_d, p90_d, static_cast<double>(hits2) / pts.size(), pts.size()));

    // 目视图：始终落盘一张，人眼扫一眼就能确认框中心和角度贴不贴
    {
        cv::Mat dbg;
        if (test.channels() == 1)
            cv::cvtColor(test, dbg, cv::COLOR_GRAY2BGR);
        else
            dbg = test.clone();

        for (size_t i = 0; i < pts.size(); ++i)
            cv::circle(dbg, cv::Point(static_cast<int>(pts[i].x), static_cast<int>(pts[i].y)),
                       1, cv::Scalar(0, 255, 0), -1);

        const std::shared_ptr<detail::Model> model = detail::findModel(id);
        const std::vector<match::shape::Template>& tp =
            model->detector->getTemplates(model->class_id, 0);
        cv::RotatedRect rr(cv::Point2f(static_cast<float>(col[0]), static_cast<float>(row[0])),
                           cv::Size2f(static_cast<float>(tp[0].width),
                                      static_cast<float>(tp[0].height)),
                           static_cast<float>(-rad2deg(ang[0])));   // RotatedRect 顺时针为正
        cv::Point2f vertices[4];
        rr.points(vertices);
        for (int i = 0; i < 4; ++i)
            cv::line(dbg, vertices[i], vertices[(i + 1) % 4], cv::Scalar(0, 0, 255), 2);
        cv::drawMarker(dbg, cv::Point(static_cast<int>(col[0]), static_cast<int>(row[0])),
                       cv::Scalar(255, 0, 0), cv::MARKER_CROSS, 20, 2);
        cv::imwrite("demo_case1_result.png", dbg);

        if (view)
        {
            cv::imshow("case1", dbg);
            cv::waitKey(0);
        }
    }

    // ---------------------------------------------------------------- 5. round-trip

    WriteShapeModel(id, "case1_model.sbm");
    std::string blob;
    SerializeShapeModel(id, &blob);

    {
        // 文件字节应当与 Serialize 出来的字节完全一致
        FILE* f = std::fopen("case1_model.sbm", "rb");
        std::string from_file;
        if (f)
        {
            char buf[4096];
            size_t n = 0;
            while ((n = std::fread(buf, 1, sizeof(buf), f)) > 0)
                from_file.append(buf, n);
            std::fclose(f);
        }
        check(!from_file.empty() && from_file == blob, "case1:file == serialize",
              fmt("file=%zu blob=%zu bytes", from_file.size(), blob.size()));
    }

    ShapeModelID id_from_file = kInvalidModelID;
    ShapeModelID id_from_blob = kInvalidModelID;
    ReadShapeModel("case1_model.sbm", &id_from_file);
    DeserializeShapeModel(blob, &id_from_blob);

    std::vector<double> row2, col2, ang2, score2;
    FindShapeModel(test, id_from_file, 0.0, 2 * CV_PI, 0.9, 1, 0.5, "none", 0, 0.0,
                   &row2, &col2, &ang2, &score2);
    std::vector<double> row3, col3, ang3, score3;
    FindShapeModel(test, id_from_blob, 0.0, 2 * CV_PI, 0.9, 1, 0.5, "none", 0, 0.0,
                   &row3, &col3, &ang3, &score3);

    const bool same = (row2 == row && col2 == col && ang2 == ang && score2 == score &&
                       row3 == row && col3 == col && ang3 == ang && score3 == score);
    check(same, "case1:round-trip identical",
          fmt("file=%zu blob=%zu matches", row2.size(), row3.size()));

    // ---------------------------------------------------------------- 参数行为

    // NumMatches / MinScore / MaxOverlap
    std::vector<double> rowA, colA, angA, scoreA;
    FindShapeModel(test, id, 0.0, 2 * CV_PI, 0.5, 0, 0.5, "none", 0, 0.0,
                   &rowA, &colA, &angA, &scoreA);
    std::vector<double> rowB, colB, angB, scoreB;
    FindShapeModel(test, id, 0.0, 2 * CV_PI, 0.5, 3, 0.5, "none", 0, 0.0,
                   &rowB, &colB, &angB, &scoreB);
    check(rowB.size() == std::min<size_t>(3, rowA.size()), "NumMatches top-k",
          fmt("all=%zu k3=%zu", rowA.size(), rowB.size()));
    bool topk_prefix = rowB.size() <= rowA.size();
    for (size_t i = 0; topk_prefix && i < rowB.size(); ++i)
        topk_prefix = (rowB[i] == rowA[i] && colB[i] == colA[i]) && (scoreB[i] == scoreA[i]);
    check(topk_prefix, "NumMatches is the prefix of the sorted result");

    std::vector<double> rowC, colC, angC, scoreC;
    FindShapeModel(test, id, 0.0, 2 * CV_PI, 0.99, 0, 0.5, "none", 0, 0.0,
                   &rowC, &colC, &angC, &scoreC);
    check(rowC.size() <= rowA.size(), "MinScore monotonic",
          fmt("0.5 -> %zu, 0.99 -> %zu", rowA.size(), rowC.size()));

    std::vector<double> rowN, colN, angN, scoreN;
    FindShapeModel(test, id, 0.0, 2 * CV_PI, 0.5, 0, 1.0, "none", 0, 0.0,
                   &rowN, &colN, &angN, &scoreN);
    check(rowN.size() >= rowA.size(), "MaxOverlap=1 disables suppression",
          fmt("overlap 0.5 -> %zu, 1.0 -> %zu", rowA.size(), rowN.size()));

    // 角度范围过滤
    std::vector<double> rowD, colD, angD, scoreD;
    FindShapeModel(test, id, deg2rad(330.0), deg2rad(15.0), 0.5, 0, 0.5, "none", 0, 0.0,
                   &rowD, &colD, &angD, &scoreD);
    bool in_range = true;
    for (size_t i = 0; i < angD.size(); ++i)
    {
        const double d = angleDiffDeg(rad2deg(angD[i]), 330.0);
        in_range = in_range && (d >= -0.5 - 1e-6 && d <= 15.0 + 0.5 + 1e-6);
    }
    check(!angD.empty() && in_range, "angle range filter",
          fmt("%zu of %zu matches in [330,345]", angD.size(), rowA.size()));

    // NumLevels：默认 2 层时 NumLevels=2 应当与 0 逐位一致
    std::vector<double> rowL, colL, angL, scoreL;
    FindShapeModel(test, id, 0.0, 2 * CV_PI, 0.5, 0, 0.5, "none", 2, 0.0,
                   &rowL, &colL, &angL, &scoreL);
    check(rowL == rowA && colL == colA && angL == angA && scoreL == scoreA,
          "NumLevels == model levels matches NumLevels=0");

    // 温和忽略：不抛异常
    bool threw = false;
    try
    {
        std::vector<double> r, c, a, s;
        FindShapeModel(test, id, 0.0, 2 * CV_PI, 0.5, 1, 0.5, "max_deformation 3", 0, 0.9,
                       &r, &c, &a, &s);
        FindShapeModel(test, id, 0.0, 2 * CV_PI, 0.5, 1, 0.5, "none", 0, 0.9, &r, &c, &a, &s);
    }
    catch (const std::exception& e)
    {
        threw = true;
        std::printf("       unexpected exception: %s\n", e.what());
    }
    check(!threw, "unsupported params are warnings, not exceptions");

    // 异常路径
    bool threw_invalid = false;
    try
    {
        std::vector<double> r, c, a, s;
        FindShapeModel(test, 999999, 0.0, 2 * CV_PI, 0.5, 1, 0.5, "none", 0, 0.0, &r, &c, &a, &s);
    }
    catch (const std::invalid_argument&)
    {
        threw_invalid = true;
    }
    check(threw_invalid, "invalid handle throws std::invalid_argument");

    bool threw_corrupt = false;
    try
    {
        std::string bad = blob;
        if (bad.size() > 200)
            bad[100] = static_cast<char>(bad[100] ^ 0xFF);   // 改 payload 里一个字节，让 CRC 抓到
        ShapeModelID tmp = kInvalidModelID;
        DeserializeShapeModel(bad, &tmp);
    }
    catch (const std::runtime_error&)
    {
        threw_corrupt = true;
    }
    check(threw_corrupt, "corrupted stream throws std::runtime_error");

    ClearShapeModel(id);
    ClearShapeModel(id_from_file);
    ClearShapeModel(id_from_blob);
    ClearShapeModel(id);   // 重复清理不应崩溃
    check(true, "ClearShapeModel is idempotent");
}

// ---------------------------------------------------------------- 4. padding

void testOddSize()
{
    const cv::Mat templ = case1Template();
    const cv::Mat test = readImage("case1/test.png");
    if (templ.empty() || test.empty())
        return;

    ShapeModelID id = kInvalidModelID;
    CreateShapeModel(templ, 0, 0.0, 2 * CV_PI, deg2rad(1.0), "auto", "use_polarity",
                     0.0, 0.0, &id);

    // 577x433 是奇数且不是 4 的倍数，能逼出 padding/整除相关的越界
    const cv::Mat odd = test(cv::Rect(0, 0, 577, 433)).clone();
    std::vector<double> row, col, ang, score;
    bool threw = false;
    try
    {
        FindShapeModel(odd, id, 0.0, 2 * CV_PI, 0.9, 1, 0.5, "none", 0, 0.0,
                       &row, &col, &ang, &score);
    }
    catch (const std::exception& e)
    {
        threw = true;
        std::printf("       exception: %s\n", e.what());
    }
    check(!threw && !row.empty(), "odd sized image (577x433) works",
          fmt("%zu matches, Row=%.1f Column=%.1f", row.size(),
              row.empty() ? 0.0 : row[0], col.empty() ? 0.0 : col[0]));

    ClearShapeModel(id);
}

// ---------------------------------------------------------------- 7. 亚像素

void testSubPixel()
{
    const cv::Mat templ = case1Template();
    const cv::Mat test = readImage("case1/test.png");
    if (templ.empty() || test.empty())
        return;

    ShapeModelID id = kInvalidModelID;
    CreateShapeModel(templ, 0, 0.0, 2 * CV_PI, deg2rad(1.0), "auto", "use_polarity",
                     0.0, 0.0, &id);

    std::vector<double> row0, col0, ang0, score0;
    FindShapeModel(test, id, 0.0, 2 * CV_PI, 0.9, 1, 0.5, "none", 0, 0.0,
                   &row0, &col0, &ang0, &score0);


    std::vector<double> row1, col1, ang1, score1;
    const std::chrono::steady_clock::time_point t0 = std::chrono::steady_clock::now();
    FindShapeModel(test, id, 0.0, 2 * CV_PI, 0.9, 1, 0.5, "least_squares", 0, 0.0,
                   &row1, &col1, &ang1, &score1);
    const double ms = std::chrono::duration<double, std::milli>(
                          std::chrono::steady_clock::now() - t0).count();

    if (!row0.empty() && !row1.empty())
    {
        std::printf("       none:       Row=%.3f Column=%.3f Angle=%.4f deg\n",
                    row0[0], col0[0], rad2deg(ang0[0]));
        std::printf("       subpixel:   Row=%.3f Column=%.3f Angle=%.4f deg (%.0f ms total)\n",
                    row1[0], col1[0], rad2deg(ang1[0]), ms);
        check(std::fabs(angleDiffDeg(rad2deg(ang1[0]), rad2deg(ang0[0]))) < 2.0,
              "subpixel stays near the pixel-accurate pose");
        check(std::fabs(row1[0] - row0[0]) < 4.0 && std::fabs(col1[0] - col0[0]) < 4.0,
              "subpixel position stays near the pixel-accurate pose");
    }
    else
    {
        check(false, "subpixel: no match");
    }

    ClearShapeModel(id);
}

// ---------------------------------------------------------------- 16. 多角度特征数

void testAngleCoverage()
{
    const cv::Mat templ = case1Template();
    if (templ.empty())
        return;

    ShapeModelID id = kInvalidModelID;
    CreateShapeModel(templ, 0, 0.0, 2 * CV_PI, deg2rad(5.0), "auto", "use_polarity",
                     0.0, 0.0, &id);

    const std::shared_ptr<detail::Model> model = detail::findModel(id);
    const int n = model->detector->numTemplates(model->class_id);
    size_t min_f = static_cast<size_t>(-1), max_f = 0;
    for (int t = 0; t < n; ++t)
    {
        const size_t f = model->detector->getTemplates(model->class_id, t)[0].features.size();
        min_f = std::min(min_f, f);
        max_f = std::max(max_f, f);
    }
    check(n > 0 && min_f * 10 >= max_f * 6, "rotation does not lose features",
          fmt("%d templates, level-0 features %zu..%zu", n, min_f, max_f));

    ClearShapeModel(id);
}

// ---------------------------------------------------------------- 15. 并发

void testConcurrency()
{
    const cv::Mat templ = case1Template();
    const cv::Mat test = readImage("case1/test.png");
    if (templ.empty() || test.empty())
        return;

    ShapeModelID id = kInvalidModelID;
    CreateShapeModel(templ, 0, 0.0, 2 * CV_PI, deg2rad(1.0), "auto", "use_polarity",
                     0.0, 0.0, &id);

    const int kThreads = 4;
    std::vector<std::vector<double>> rows(kThreads), cols(kThreads), angs(kThreads),
        scores(kThreads);

    // 同一模型并发 Find（含亚像素路径）：match() 是 const 的，每次调用自建中间量，
    // IcpScene 也是每次调用局部构造，所以结果应当与单线程完全一致
    std::vector<std::thread> threads;
    for (int i = 0; i < kThreads; ++i)
    {
        threads.push_back(std::thread([&, i]() {
            FindShapeModel(test, id, 0.0, 2 * CV_PI, 0.9, 5, 0.5, "least_squares", 0, 0.0,
                           &rows[i], &cols[i], &angs[i], &scores[i]);
        }));
    }
    for (size_t i = 0; i < threads.size(); ++i)
        threads[i].join();

    bool same = true;
    for (int i = 1; i < kThreads; ++i)
        same = same && rows[i] == rows[0] && cols[i] == cols[0] && angs[i] == angs[0] &&
               scores[i] == scores[0];
    check(same && !rows[0].empty(), "4 threads, same model, identical results",
          fmt("%zu matches each", rows[0].size()));

    ClearShapeModel(id);
}

// ---------------------------------------------------------------- 17. 对比度量纲

void testContrastScale()
{
    const cv::Mat templ = case1Template();
    if (templ.empty())
        return;

    // Contrast 的量纲和 Halcon 不同：这里比较的是平方后的 Sobel 幅值，
    // 传入值会乘 kSobelGain(3.6) 变成 strong_threshold。这张表就是给人看的量纲对照。
    std::printf("       Contrast -> num_features(level0) / strong / weak\n");
    const double contrasts[5] = { 0.0, 10.0, 30.0, 60.0, 120.0 };
    bool defaults_ok = true;
    bool rejected_too_high = false;

    for (int i = 0; i < 5; ++i)
    {
        ShapeModelID id = kInvalidModelID;
        try
        {
            CreateShapeModel(templ, 0, 0.0, 2 * CV_PI, deg2rad(5.0), "auto",
                             "ignore_local_polarity", contrasts[i], 0.0, &id);
        }
        catch (const std::runtime_error& e)
        {
            // 阈值太高导致选不出特征点，属于预期内的失败，且必须走异常而不是
            // 悄悄返回一个空模型
            std::printf("       %6.1f -> rejected: %s\n", contrasts[i], e.what());
            rejected_too_high = true;
            continue;
        }

        const std::shared_ptr<detail::Model> model = detail::findModel(id);
        const size_t features =
            model->detector->getTemplates(model->class_id, 0)[0].features.size();
        std::printf("       %6.1f -> %3zu features, strong=%.1f weak=%.1f\n",
                    contrasts[i], features, model->strong, model->weak);

        if (contrasts[i] == 0.0 &&
            (model->strong != 60.0f || model->weak != 30.0f))
            defaults_ok = false;

        ClearShapeModel(id);
    }

    check(defaults_ok, "Contrast=0 (auto) falls back to the library defaults (60/30)");
    check(rejected_too_high, "an unworkable Contrast fails loudly instead of silently");
}

// ---------------------------------------------------------------- 2. padding 压力

void testPaddingStress()
{
    const cv::Mat templ = case1Template();
    const cv::Mat test = readImage("case1/test.png");
    if (templ.empty() || test.empty())
        return;

    ShapeModelID id = kInvalidModelID;
    CreateShapeModel(templ, 0, 0.0, 2 * CV_PI, deg2rad(5.0), "auto", "use_polarity",
                     0.0, 0.0, &id);

    // 目标中心大约在 (265, 243)：围绕它裁出各种尺寸的窗口，
    // 让 padding 计算覆盖所有可能的余数（模 4/8/16/32/64），并要求每次都还能找到目标。
    // 尺寸一旦不能被 T 整除而 padding 又没补对，这里会读到线性内存外面
    // —— Release 下断言是关掉的，只有 ASan 或结果异常才能发现。
    std::mt19937 rng(20240920u);
    int found = 0, total = 0, no_match = 0;
    for (int i = 0; i < 40; ++i)
    {
        const int w = 320 + static_cast<int>(rng() % 281);   // 320..600
        const int h = 300 + static_cast<int>(rng() % 174);   // 300..473
        int x0 = 265 - w / 2 + static_cast<int>(rng() % 21) - 10;
        int y0 = 243 - h / 2 + static_cast<int>(rng() % 21) - 10;
        x0 = std::min(std::max(x0, 0), test.cols - w);
        y0 = std::min(std::max(y0, 0), test.rows - h);

        const cv::Mat sub = test(cv::Rect(x0, y0, w, h)).clone();
        std::vector<double> row, col, ang, score;
        FindShapeModel(sub, id, 0.0, 2 * CV_PI, 0.9, 1, 0.5, "none", 0, 0.0,
                       &row, &col, &ang, &score);
        ++total;
        if (!row.empty())
            ++found;
        else
            ++no_match;
    }
    check(found == total, "40 random crops all still match",
          fmt("%d/%d found, %d missed", found, total, no_match));

    ClearShapeModel(id);
}

// ---------------------------------------------------------------- get_shape_model_contours

void testContours()
{
    const cv::Mat templ = case1Template();
    const cv::Mat test = readImage("case1/test.png");
    if (templ.empty() || test.empty())
        return;

    ShapeModelID id = kInvalidModelID;
    CreateShapeModel(templ, 0, 0.0, 2 * CV_PI, deg2rad(2.0), "auto", "use_polarity",
                     0.0, 0.0, &id);

    std::vector<cv::Point2f> contours;
    GetShapeModelContours(id, 1, &contours);
    const size_t n_features =
        detail::findModel(id)->detector->getTemplates(detail::findModel(id)->class_id, 0)
            [0].features.size();
    check(contours.size() == n_features, "contours: one point per feature",
          fmt("%zu points", contours.size()));

    // 每一层的特征点集是独立选取的（extractTemplate 逐层选点，且每层特征数减半），
    // 这一点与 Halcon 不同（那边的轮廓是模型区域边界，各层只是重采样）。
    // 所以这里验证：Level 2 返回的是该层自己的特征集，且坐标尺度随层数减半。
    std::vector<cv::Point2f> coarse;
    GetShapeModelContours(id, 2, &coarse);
    const size_t n_level2 =
        detail::findModel(id)->detector->getTemplates(detail::findModel(id)->class_id, 0)
            [1].features.size();
    check(coarse.size() == n_level2 && coarse.size() < contours.size(),
          "contours: level 2 returns that level's own feature set",
          fmt("level1=%zu level2=%zu", contours.size(), coarse.size()));

    const auto extent_x = [](const std::vector<cv::Point2f>& pts) {
        float lo = pts[0].x, hi = pts[0].x;
        for (size_t i = 1; i < pts.size(); ++i)
        {
            lo = std::min(lo, pts[i].x);
            hi = std::max(hi, pts[i].x);
        }
        return static_cast<double>(hi - lo);
    };
    if (!contours.empty() && !coarse.empty())
    {
        const double ratio = extent_x(contours) / std::max(extent_x(coarse), 1e-6);
        check(std::fabs(ratio - 2.0) < 0.4, "contours: coordinates scale with the level",
              fmt("width ratio %.2f (expect ~2)", ratio));
    }

    bool threw = false;
    try
    {
        std::vector<cv::Point2f> tmp;
        GetShapeModelContours(id, 99, &tmp);
    }
    catch (const std::invalid_argument&)
    {
        threw = true;
    }
    check(threw, "contours: out-of-range level throws");

    // 关键语义：轮廓相对模型原点，套上 (Row, Column, Angle) 后应当落在图像的真实边缘上。
    // 如果误把轮廓做成图像坐标（未减中心），这一项会直接崩掉
    std::vector<double> row, col, ang, score;
    FindShapeModel(test, id, 0.0, 2 * CV_PI, 0.9, 1, 0.5, "none", 0, 0.0,
                   &row, &col, &ang, &score);
    if (!row.empty())
    {
        const double a = ang[0];
        const double ca = std::cos(a);
        const double sa = std::sin(a);
        std::vector<cv::Point2f> placed(contours.size());
        for (size_t i = 0; i < contours.size(); ++i)
        {
            // 图像绕原点旋转 +a（视觉逆时针）在 y 向下的图像坐标里是 [[cos, sin], [-sin, cos]]
            placed[i] = cv::Point2f(
                static_cast<float>(col[0] + ca * contours[i].x + sa * contours[i].y),
                static_cast<float>(row[0] - sa * contours[i].x + ca * contours[i].y));
        }

        double mag_scale = 0.0;
        const cv::Mat edge_mask = strongEdgeMask(test, mag_scale);
        std::vector<double> dists;
        int hits2 = 0;
        edgeDistances(edge_mask, placed, 25, dists, hits2);
        check(percentile(dists, 0.5) <= 2.0, "contours: placed on the instance",
              fmt("median=%.1fpx p90=%.1fpx", percentile(dists, 0.5),
                  percentile(dists, 0.9)));
    }

    ClearShapeModel(id);
}

// ---------------------------------------------------------------- find_shape_models

void testFindShapeModels()
{
    const cv::Mat templ = case1Template();
    const cv::Mat test = readImage("case1/test.png");
    if (templ.empty() || test.empty())
        return;

    // 模型 A：整个工件；模型 B：工件内部的一小块（必然与 A 重叠）
    ShapeModelID a = kInvalidModelID;
    CreateShapeModel(templ, 0, 0.0, 2 * CV_PI, deg2rad(2.0), "auto", "use_polarity",
                     0.0, 0.0, &a);
    const cv::Mat inner = templ(cv::Rect(75, 75, 120, 120)).clone();
    ShapeModelID b = kInvalidModelID;
    CreateShapeModel(inner, 0, 0.0, 2 * CV_PI, deg2rad(2.0), "auto", "use_polarity",
                     0.0, 0.0, &b);

    // 分开调用：两个模型会在同一个位置各报一个结果
    std::vector<double> r1, c1, g1, s1, r2, c2, g2, s2;
    FindShapeModel(test, a, 0.0, 2 * CV_PI, 0.5, 1, 0.5, "none", 0, 0.0, &r1, &c1, &g1, &s1);
    FindShapeModel(test, b, 0.0, 2 * CV_PI, 0.5, 1, 0.5, "none", 0, 0.0, &r2, &c2, &g2, &s2);
    check(!r1.empty() && !r2.empty(), "two models each find the instance separately",
          fmt("A score %.3f at (%.0f,%.0f), B score %.3f at (%.0f,%.0f)",
              s1.empty() ? 0.0 : s1[0], c1.empty() ? 0.0 : c1[0], r1.empty() ? 0.0 : r1[0],
              s2.empty() ? 0.0 : s2[0], c2.empty() ? 0.0 : c2[0], r2.empty() ? 0.0 : r2[0]));

    // 跨模型重叠抑制：把同一个模型传两次，两次的结果是完全一样的，
    // 于是"有没有被抑制"可以精确判定，不需要挑阈值窗口。
    std::vector<double> row, col, ang, score;
    std::vector<int> model;
    FindShapeModels(test, { a, a }, 0.0, 2 * CV_PI, 0.5, 2, 1.0, "none", 0, 0.0,
                    &row, &col, &ang, &score, &model);
    const bool same_spot = row.size() == 2 && row[0] == row[1] && col[0] == col[1] &&
                           model[0] == 0 && model[1] == 1;
    check(same_spot, "MaxOverlap=1: both entries report the same spot",
          fmt("%zu results, models %d/%d", row.size(),
              model.empty() ? -1 : model[0], model.size() < 2 ? -1 : model[1]));

    // MaxOverlap=0.5：同一位置的重复结果必须被抑制掉。
    // 这里断言的是"两条结果不会落在同一个点上"，而不是具体条数 ——
    // 图上还能容纳几个互不重叠的位置取决于模板尺寸与图像尺寸
    std::vector<double> row2, col2, ang2, score2;
    std::vector<int> model2;
    FindShapeModels(test, { a, a }, 0.0, 2 * CV_PI, 0.5, 2, 0.5, "none", 0, 0.0,
                    &row2, &col2, &ang2, &score2, &model2);
    const bool duplicated = row2.size() > 1 && row2[0] == row2[1] && col2[0] == col2[1];
    check(!row2.empty() && !duplicated && row2.size() < row.size(),
          "MaxOverlap=0.5: the duplicate at the same spot is suppressed",
          fmt("%zu result(s) vs %zu without suppression, first (%.0f,%.0f)", row2.size(),
              row.size(), row2.empty() ? 0.0 : row2[0], col2.empty() ? 0.0 : col2[0]));

    // 两个不同模型一起查：Model 下标必须落在 [0,2) 且能对上位置
    std::vector<double> rowM, colM, angM, scoreM;
    std::vector<int> modelM;
    FindShapeModels(test, { a, b }, 0.0, 2 * CV_PI, 0.5, 4, 0.5, "none", 0, 0.0,
                    &rowM, &colM, &angM, &scoreM, &modelM);
    bool indices_ok = !rowM.empty();
    for (size_t i = 0; i < modelM.size() && indices_ok; ++i)
        indices_ok = (modelM[i] == 0 || modelM[i] == 1);
    check(indices_ok, "two different models: Model index identifies the source",
          fmt("%zu result(s), models %d/%d/%d/%d", rowM.size(),
              modelM.size() > 0 ? modelM[0] : -1, modelM.size() > 1 ? modelM[1] : -1,
              modelM.size() > 2 ? modelM[2] : -1, modelM.size() > 3 ? modelM[3] : -1));

    // 合并调用应当明显快于两次单独调用（少建一次响应图）。
    // 注意 NumMatches 要给一个小值：NumMatches=0 时 NMS 是 O(n*k)，
    // 上千个候选会淹没掉响应图的差异
    std::chrono::steady_clock::time_point t1 = std::chrono::steady_clock::now();
    FindShapeModel(test, a, 0.0, 2 * CV_PI, 0.5, 1, 0.5, "none", 0, 0.0, &r1, &c1, &g1, &s1);
    FindShapeModel(test, b, 0.0, 2 * CV_PI, 0.5, 1, 0.5, "none", 0, 0.0, &r2, &c2, &g2, &s2);
    const double separate_ms = std::chrono::duration<double, std::milli>(
                                   std::chrono::steady_clock::now() - t1).count();

    std::vector<double> row3, col3, ang3, score3;
    std::vector<int> model3;
    std::chrono::steady_clock::time_point t2 = std::chrono::steady_clock::now();
    FindShapeModels(test, { a, b }, 0.0, 2 * CV_PI, 0.5, 1, 0.5, "none", 0, 0.0,
                    &row3, &col3, &ang3, &score3, &model3);
    const double combined_top1_ms = std::chrono::duration<double, std::milli>(
                                        std::chrono::steady_clock::now() - t2).count();
    // ASan 会把响应图构建放大约 30 倍，两个分支的固定开销都被它主导，
    // 比值失去意义 —— 那种构建下只要求"不比分开调用慢"
#if defined(__SANITIZE_ADDRESS__)
    const double budget = 1.0;
#else
    const double budget = 0.8;
#endif
    check(combined_top1_ms < separate_ms * budget, "combined call shares the response map",
          fmt("%.0fms vs %.0fms for two separate calls (ratio %.2f)",
              combined_top1_ms, separate_ms,
              separate_ms > 0 ? combined_top1_ms / separate_ms : 0.0));

    // NumMatches 是跨模型的 top-N
    check(row3.size() == 1, "NumMatches=1 takes the best across models",
          fmt("%zu result(s), Model=%d", row3.size(), model3.empty() ? -1 : model3[0]));

    // 层数不同的模型要能一起查（内部按层数分组，各建一份响应图）
    ShapeModelID c = kInvalidModelID;
    CreateShapeModel(templ, 3, 0.0, 2 * CV_PI, deg2rad(5.0), "auto", "use_polarity",
                     0.0, 0.0, &c);
    std::vector<double> row4, col4, ang4, score4;
    std::vector<int> model4;
    FindShapeModels(test, { a, c }, 0.0, 2 * CV_PI, 0.5, 0, 0.5, "none", 0, 0.0,
                    &row4, &col4, &ang4, &score4, &model4);
    check(!row4.empty(), "models with different pyramid levels work in one call",
          fmt("%zu result(s)", row4.size()));

    // 异常路径
    bool threw = false;
    try
    {
        std::vector<double> rr, cc, aa, ss;
        std::vector<int> mm;
        FindShapeModels(test, {}, 0.0, 2 * CV_PI, 0.5, 1, 0.5, "none", 0, 0.0,
                        &rr, &cc, &aa, &ss, &mm);
    }
    catch (const std::invalid_argument&)
    {
        threw = true;
    }
    check(threw, "empty ModelIDs throws");

    ClearShapeModel(a);
    ClearShapeModel(b);
    ClearShapeModel(c);
}

// ---------------------------------------------------------------- AngleStart != 0

void testNonZeroAngleStart()
{
    // 界面默认传 AngleStart = -pi，会走封装层里"补一块画布、把模板图旋转过去"的分支
    // （为了不裁掉内容）；demo 其余用例都是 AngleStart = 0，走不到那里
    const cv::Mat templ = case1Template();
    if (templ.empty())
        return;

    ShapeModelID id = kInvalidModelID;
    bool threw = false;
    std::string err;
    try
    {
        CreateShapeModel(templ, /*NumLevels*/0, -CV_PI, 2 * CV_PI, deg2rad(1.0),
                         "auto", "use_polarity", 0.0, 0.0, &id);
    }
    catch (const std::exception& e)
    {
        threw = true;
        err = e.what();
    }
    check(!threw && id > 0, "AngleStart != 0 trains (the GUI default path)",
          threw ? err : fmt("handle=%d", id));
    if (id > 0)
        ClearShapeModel(id);

    // 同一分支下带 TemplateMask 的路径（画布上的掩码只在模板区域非零）
    ShapeModelID id2 = kInvalidModelID;
    threw = false;
    err.clear();
    try
    {
        const cv::Mat mask(templ.size(), CV_8UC1, cv::Scalar(255));
        CreateShapeModel(templ, /*NumLevels*/0, -CV_PI, 2 * CV_PI, deg2rad(1.0),
                         "auto", "use_polarity", 0.0, 0.0, &id2, mask);
    }
    catch (const std::exception& e)
    {
        threw = true;
        err = e.what();
    }
    check(!threw && id2 > 0, "AngleStart != 0 with TemplateMask trains",
          threw ? err : fmt("handle=%d", id2));
    if (id2 > 0)
        ClearShapeModel(id2);
}

// ---------------------------------------------------------------- 小模板

void testSmallTemplate()
{
    // 小模板也必须能建模：自动层数要按模板尺寸退化。
    // 否则最粗一层的模板只剩一半尺寸、选不出特征点，addTemplate 返回 -1，
    // 封装层抛"建模失败"——界面上的表现就是载入小图后一点 Learn 就报错。
    //
    // 用真实的图像内容（把 case1 模板缩下来）而不是合成图形：合成图形的强梯度
    // 集中在少数几条边上，16px 那种尺寸本来就不够，测不出这里要测的东西。
    const cv::Mat big = case1Template();
    if (big.empty())
        return;

    const int sizes[4] = { 24, 32, 40, 64 };
    for (int k = 0; k < 4; ++k)
    {
        const int sz = sizes[k];
        cv::Mat small;
        cv::resize(big, small, cv::Size(sz, sz), 0, 0, cv::INTER_AREA);

        ShapeModelID id = kInvalidModelID;
        bool threw = false;
        std::string err;
        try
        {
            CreateShapeModel(small, /*NumLevels*/0, 0.0, 2 * CV_PI, deg2rad(5.0), "auto",
                             "use_polarity", 0.0, 0.0, &id);
        }
        catch (const std::exception& e)
        {
            threw = true;
            err = e.what();
        }
        check(!threw && id > 0, fmt("small template %dx%d trains with auto levels", sz, sz),
              threw ? err : fmt("handle=%d", id));
        if (id > 0)
            ClearShapeModel(id);
    }

    // 尺寸下限：核心要求每层选得出 >4 个特征点，而小图上 7x7 模糊 + NMS +
    // 方向直方图投票之后几乎什么都不剩（降 Contrast 也救不回来）。
    // 这个下限跟着特征提取的 NMS 窗口走：5x5 时 20px 以下都建不出来，
    // 改成 3x3 之后降到 12px 上下（实测 12/14/16 能建，10 及以下不行）。
    // 所以这里用 10x10：不要求它成功，只要求失败时给出的信息足以定位问题
    // —— 界面就是把这句原文弹给用户的。
    {
        cv::Mat tiny;
        cv::resize(big, tiny, cv::Size(10, 10), 0, 0, cv::INTER_AREA);
        ShapeModelID id = kInvalidModelID;
        bool threw = false;
        std::string err;
        try
        {
            CreateShapeModel(tiny, 0, 0.0, 2 * CV_PI, deg2rad(5.0), "auto", "use_polarity",
                             0.0, 0.0, &id);
        }
        catch (const std::exception& e)
        {
            threw = true;
            err = e.what();
        }
        check(threw && err.find("10x10") != std::string::npos && err.find("level") != std::string::npos,
              "10x10 fails with a message naming the size and levels", err);
        if (id > 0)
            ClearShapeModel(id);
    }
}

// ---------------------------------------------------------------- case0 冒烟

void testCase0()
{
    cv::Mat circle = readImage("case0/templ/circle.png");
    const cv::Mat test = readImage("case0/1.jpg");
    if (circle.empty() || test.empty())
        return;

    cv::Mat small;
    cv::resize(circle, small, cv::Size(200, 200), 0, 0, cv::INTER_AREA);

    ShapeModelID id = kInvalidModelID;
    CreateShapeModel(small, 0, 0.0, 2 * CV_PI, deg2rad(2.0), "auto", "use_polarity",
                     0.0, 0.0, &id);

    std::vector<double> row, col, ang, score;
    FindShapeModel(test, id, 0.0, 2 * CV_PI, 0.5, 5, 0.5, "none", 0, 0.0,
                   &row, &col, &ang, &score);
    check(!row.empty(), "case0 smoke test (circle)",
          fmt("%zu matches in %dx%d, best score %.3f", row.size(), test.cols, test.rows,
              score.empty() ? 0.0 : score[0]));

    ClearShapeModel(id);
}

} // namespace

int main(int argc, char** argv)
{
    bool view = false;
    for (int i = 1; i < argc; ++i)
        if (std::string(argv[i]) == "--view")
            view = true;

    std::printf("shape model demo, test data: %s\n\n", prefix().c_str());

    testCase1(view);
    testOddSize();
    testSubPixel();
    testAngleCoverage();
    testPaddingStress();
    testConcurrency();
    testContrastScale();
    testNonZeroAngleStart();
    testSmallTemplate();
    testContours();
    testFindShapeModels();
    testCase0();

    std::printf("\n%d passed, %d failed\n", g_pass, g_fail);
    return g_fail == 0 ? 0 : 1;
}
