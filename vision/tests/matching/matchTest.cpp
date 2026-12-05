// matching 的测试/对照工具。
//
//   matchTest <模板图> <搜索图> [选项]     —— 与 reference/tools/halcon_ref 同参数
//   matchTest --selftest                   —— 合成图自检（不需要外部图片）
//
// 选项与 halcon_ref 一致，方便两边逐项对照：
//   --angle-start <deg>  --angle-extent <deg>  --min-score <f>  --num-matches <n>
//   --num-levels <n|auto>  --subpixel <none|least_squares>  --optimization <mode>
//   --contrast <auto|v|low,high[,min_size]>  --min-contrast <n|auto>  --metric <mode>
//     auto = HALCON Contrast='auto'；数字 v 是字面值（lo=hi=v，0 就是 0）。
//   --scale-min/max/step <f|auto>                    （各向同性缩放）
//   --aniso-row-min/max/step、--aniso-col-min/max/step （各向异性缩放）

#include "shapeMatch.h"
#include "nccMatch.h"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <tuple>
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

/// auto-Contrast 回归锁：固定合成图 + CreateShapeModel(contrastAuto=true)
/// 的 low/high/min_size/min_contrast。`--ac-emit` 生成 golden。
struct AcRow
{
    std::string name;
    bool ok = false;
    double low = 0, high = 0;
    int minSize = 0;
    double minContrast = 0;
    double ms = 0;
};

std::vector<AcRow> runAcCases()
{
    std::vector<std::pair<std::string, cv::Mat>> imgs;
    imgs.emplace_back("circle64", makeTemplateShape(64, "circle"));
    imgs.emplace_back("rect64", makeTemplateShape(64, "rect"));
    imgs.emplace_back("cross64", makeTemplateShape(64, "cross"));
    imgs.emplace_back("circle256", makeTemplateShape(256, "circle"));
    {
        cv::Mat noise(64, 64, CV_8U);
        unsigned s = 1234567u;
        for (int y = 0; y < 64; ++y)
            for (int x = 0; x < 64; ++x)
            {
                s = s * 1664525u + 1013904223u;
                noise.at<uchar>(y, x) = (uchar)(s >> 24);
            }
        imgs.emplace_back("noise64", noise);
    }
    {
        cv::Mat grad(64, 64, CV_8U);
        for (int y = 0; y < 64; ++y)
            for (int x = 0; x < 64; ++x)
                grad.at<uchar>(y, x) = (uchar)(x * 255 / 63);
        imgs.emplace_back("gradient64", grad);
    }
    {
        cv::Mat noise(256, 256, CV_8U);
        unsigned s = 7654321u;
        for (int y = 0; y < 256; ++y)
            for (int x = 0; x < 256; ++x)
            {
                s = s * 1664525u + 1013904223u;
                noise.at<uchar>(y, x) = (uchar)(s >> 24);
            }
        imgs.emplace_back("noise256", noise);
    }
    imgs.emplace_back("constant32", cv::Mat(32, 32, CV_8U, cv::Scalar(7)));

    std::vector<AcRow> rows;
    for (const auto& im : imgs)
    {
        for (double mc : {-1.0, 10.0})
        {
            if (mc > 0.0 && im.first != "circle64")
                continue;
            match::shapeMatch::CreateParams cp;
            cp.numLevels = 1;
            cp.contrastAuto = true;
            cp.minContrast = mc;
            AcRow row;
            row.name = im.first;
            const double t0 = nowMs();
            try
            {
                const match::shapeMatch::ShapeModel m =
                    match::shapeMatch::CreateShapeModel(im.second, cp);
                row.ok = true;
                row.low = m.contrastLowUsed;
                row.high = m.contrastHighUsed;
                row.minSize = m.minSizeUsed;
                row.minContrast = m.minContrastUsed;
            }
            catch (const std::exception&)
            {
                row.ok = false;
            }
            row.ms = nowMs() - t0;
            rows.push_back(row);
        }
    }
    return rows;
}

int runAcSelfTest(const char* emitPath)
{
    const std::vector<AcRow> rows = runAcCases();
    if (emitPath)
    {
        std::FILE* f = std::fopen(emitPath, "w");
        if (!f)
        {
            std::printf("cannot write %s\n", emitPath);
            return 1;
        }
        size_t idx = 0;
        for (const AcRow& r : rows)
        {
            std::fprintf(f, "AC %s#%zu ok=%d low=%.17g high=%.17g minsize=%d "
                            "mincontrast=%.17g\n",
                         r.name.c_str(), idx++, r.ok ? 1 : 0, r.low, r.high,
                         r.minSize, r.minContrast);
        }
        std::fclose(f);
        std::printf("wrote %zu rows to %s\n", rows.size(), emitPath);
        return 0;
    }

    const std::string path = std::string(VISION_SOURCE_DIR) +
                             "/tests/data/auto_contrast_golden.txt";
    std::ifstream in(path);
    if (!in)
    {
        check(false, ("auto_contrast.golden: cannot open " + path).c_str());
        return 1;
    }
    std::map<std::string, AcRow> gold;
    std::string line;
    while (std::getline(in, line))
    {
        std::istringstream ss(line);
        std::string tag, name;
        AcRow r;
        std::string tok;
        ss >> tag >> name;
        while (ss >> tok)
        {
            const size_t eq = tok.find('=');
            if (eq == std::string::npos)
                continue;
            const std::string k = tok.substr(0, eq);
            const std::string v = tok.substr(eq + 1);
            if (k == "ok") r.ok = std::atoi(v.c_str()) != 0;
            else if (k == "low") r.low = std::atof(v.c_str());
            else if (k == "high") r.high = std::atof(v.c_str());
            else if (k == "minsize") r.minSize = std::atoi(v.c_str());
            else if (k == "mincontrast") r.minContrast = std::atof(v.c_str());
        }
        r.name = name;
        gold[name] = r;
    }

    size_t idx = 0;
    for (const AcRow& r : rows)
    {
        // golden 按出现顺序命名：同一图像可能有两行，用序号区分
        char key[64];
        std::snprintf(key, sizeof(key), "%s#%zu", r.name.c_str(), idx++);
        auto it = gold.find(key);
        if (it == gold.end())
        {
            check(false, ("auto_contrast.missing." + std::string(key)).c_str());
            continue;
        }
        const AcRow& g = it->second;
        bool ok = (r.ok == g.ok);
        if (ok && r.ok)
            ok = (r.minSize == g.minSize) &&
                 std::fabs(r.low - g.low) <= 1e-9 &&
                 std::fabs(r.high - g.high) <= 1e-9 &&
                 std::fabs(r.minContrast - g.minContrast) <= 1e-9;
        std::printf("  AC %-10s ok=%d low=%.6f high=%.6f minsize=%d "
                    "mincontrast=%.6f  %.1fms\n",
                    r.name.c_str(), r.ok ? 1 : 0, r.low, r.high, r.minSize,
                    r.minContrast, r.ms);
        check(ok, ("auto_contrast." + std::string(key)).c_str());
    }
    return g_fail ? 1 : 0;
}

/// 把模板放到画布上的指定位置（整数平移，无插值）
void place(cv::Mat& canvas, const cv::Mat& templ, int row, int col)
{
    templ.copyTo(canvas(cv::Rect(col, row, templ.cols, templ.rows)));
}

/// 与 HALCON 一致：先按 (scaleRow, scaleCol) 缩放，再绕中心旋转。
cv::Mat scaleRotate(const cv::Mat& src, double angleDeg, double scaleRow, double scaleCol)
{
    const double cx = (src.cols - 1) * 0.5, cy = (src.rows - 1) * 0.5;
    const double a = angleDeg * kPi / 180.0;
    const double ca = std::cos(a), sa = std::sin(a);
    // M = T(c) · R · S · T(-c)，矩阵作用在 (x=col, y=row) 上。
    // 与 shapeMatch 的约定一致：row' = -sa·(sc·col) + ca·(sr·row)
    //                              col' =  ca·(sc·col) + sa·(sr·row)
    cv::Matx33d T(1, 0, cx, 0, 1, cy, 0, 0, 1);
    cv::Matx33d Ti(1, 0, -cx, 0, 1, -cy, 0, 0, 1);
    cv::Matx33d R(ca, sa, 0, -sa, ca, 0, 0, 0, 1);
    cv::Matx33d S(scaleCol, 0, 0, 0, scaleRow, 0, 0, 0, 1);
    cv::Matx33d M3 = T * R * S * Ti;
    cv::Mat M(2, 3, CV_64F);
    for (int r = 0; r < 2; ++r)
        for (int c = 0; c < 3; ++c)
            M.at<double>(r, c) = M3(r, c);
    cv::Mat out;
    cv::warpAffine(src, out, M, src.size(), cv::INTER_LINEAR, cv::BORDER_CONSTANT,
                   cv::Scalar(0));
    return out;
}

// ---------------------------------------------------------------- 合成自检

void selfTest()
{
    std::fprintf(stderr, "selftest: start\n");
    std::printf("== 合成图自检 ==\n");

    // --- estimate_noise 公开接口（HALCON estimate_noise 的参数语义）
    {
        std::printf("== estimate_noise ==\n");
        cv::Mat noise(64, 64, CV_32F);
        cv::RNG rng(12345);
        rng.fill(noise, cv::RNG::NORMAL, 0.0, 5.0);
        cv::Mat noisy;
        noise.convertTo(noisy, CV_8U, 1.0, 128.0);

        const match::shapeMatch::NoiseEstimate i0 = match::shapeMatch::EstimateNoise(
            noisy, match::shapeMatch::NoiseMethod::Immerkaer);
        const match::shapeMatch::NoiseEstimate f0 = match::shapeMatch::EstimateNoise(
            noisy, std::string("foerstner"));
        std::printf("      immerkaer sigma=%.4f  foerstner sigma=%.4f\n", i0.sigma,
                    f0.sigma);
        check(i0.status == match::shapeMatch::NoiseStatus::Ok, "immerkaer 状态 Ok");
        check(f0.status == match::shapeMatch::NoiseStatus::Ok, "foerstner 状态 Ok");
        check(i0.sigma > 2.0 && i0.sigma < 12.0, "immerkaer sigma 在 [2,12]（真值 5）");
        check(f0.sigma > 0.0 && f0.sigma < 12.0, "foerstner sigma 在 (0,12]");

        const match::shapeMatch::NoiseEstimate m0 =
            match::shapeMatch::EstimateNoise(noisy, std::string("mean"));
        const match::shapeMatch::NoiseEstimate l0 =
            match::shapeMatch::EstimateNoise(noisy, std::string("least_squares"));
        std::printf("      least_squares sigma=%.4f  mean sigma=%.4f\n", l0.sigma,
                    m0.sigma);
        check(l0.status == match::shapeMatch::NoiseStatus::Ok && l0.sigma > 2.0 &&
                  l0.sigma < 12.0,
              "least_squares 近似实现（真值 5）");
        check(m0.status == match::shapeMatch::NoiseStatus::Ok && m0.sigma > 0.0 &&
                  m0.sigma < 15.0,
              "mean 近似实现");
        check(match::shapeMatch::EstimateNoise(noisy, std::string("bogus")).status ==
                  match::shapeMatch::NoiseStatus::InvalidMethod,
              "非法方法名 -> InvalidMethod");
        check(match::shapeMatch::EstimateNoise(noisy, std::string("foerstner"), 0.5).status ==
                  match::shapeMatch::NoiseStatus::InvalidPercent,
              "Percent<=1 -> InvalidPercent");
        check(match::shapeMatch::EstimateNoise(noisy, std::string("foerstner"), 50.0).status ==
                  match::shapeMatch::NoiseStatus::Ok,
              "Percent=50 合法");
        cv::Mat constant(32, 32, CV_8U, cv::Scalar(7));
        check(match::shapeMatch::EstimateNoise(constant, std::string("foerstner")).status ==
                  match::shapeMatch::NoiseStatus::EstimateFailed,
              "常量图（非空直方图 <3 bin）-> EstimateFailed");
    }

    // --- estimate_noise 的 HALCON golden（64×64 随机图 + 结构带）
    {
        const std::string path = std::string(VISION_SOURCE_DIR) +
                                 "/tests/data/noise_golden.txt";
        std::ifstream in(path);
        if (!in)
        {
            check(false, ("estimate_noise.golden: cannot open " + path).c_str());
        }
        else
        {
            std::vector<int> vals;
            std::vector<std::tuple<std::string, double, double>> expected;
            std::string line;
            while (std::getline(in, line))
            {
                std::istringstream ss(line);
                std::string tag;
                ss >> tag;
                if (tag == "NOISE_INPUT")
                {
                    int v = 0;
                    while (ss >> v)
                        vals.push_back(v);
                }
                else if (tag == "NOISE")
                {
                    std::string m;
                    double p = 0.0, s = 0.0;
                    ss >> m >> p >> s;
                    expected.emplace_back(m, p, s);
                }
            }
            check(vals.size() == 64 * 64, "estimate_noise.golden.input");
            if (vals.size() == 64 * 64)
            {
                cv::Mat img(64, 64, CV_8U);
                for (size_t i = 0; i < vals.size(); ++i)
                    img.at<uchar>((int)(i / 64), (int)(i % 64)) =
                        (uchar)std::max(0, std::min(255, vals[i]));
                for (const auto& e : expected)
                {
                    const std::string& m = std::get<0>(e);
                    const double p = std::get<1>(e);
                    const double want = std::get<2>(e);
                    const match::shapeMatch::NoiseEstimate est =
                        match::shapeMatch::EstimateNoise(img, m, p);
                    const double rel =
                        (want > 1e-9) ? std::fabs(est.sigma - want) / want : 0.0;
                    // foerstner/immerkaer 与 HALCON 逐值一致；mean 的选区
                    // 幅值走 IPFBVDEAmpPhi 的 byte 路径（IPCDCorrection
                    // 91 项整度表，见 smooth_image.h 的 cdByteTable）：
                    // P10/P25 逐值、P50 rel 3e-6；least_squares 的 m1b
                    // 选区同样用它，最差 P25 rel 1.1e-3（内部 amp 尚有
                    // 3% 的 ±1，见 doc/todo.md §G.23）。
                    double tol = 0.25;
                    if (m == "foerstner" || m == "immerkaer")
                        tol = 1e-3;
                    else if (m == "least_squares")
                        // sub_18111A220 逐指令复刻（3×3 平面拟合 +
                        // m1b 选区 + 1px 裁剪）；结构图残差仅来自内部
                        // amp 的 ±1。
                        tol = 0.002;
                    else if (m == "mean")
                        // byte CD 表 + 导数轴递推 + 选区裁剪。
                        tol = 1e-4;
                    std::printf("      %s p=%.0f sigma=%.4f want=%.4f rel=%.3f\n",
                                m.c_str(), p, est.sigma, want, rel);
                    const std::string label =
                        "estimate_noise.golden." + m + "." +
                        std::to_string((int)p);
                    check(est.status == match::shapeMatch::NoiseStatus::Ok &&
                              rel <= tol,
                          (label + " sigma=" + std::to_string(est.sigma) +
                           " want=" + std::to_string(want))
                              .c_str());
                }
            }
        }
    }

    // --- estimate_noise 多图 golden（UNI/GAU/LOW × 四方法 × P10/25/50）
    {
        const std::string path = std::string(VISION_SOURCE_DIR) +
                                 "/tests/data/noise2_golden.txt";
        std::ifstream in(path);
        if (!in)
        {
            check(false, ("estimate_noise.noise2: cannot open " + path).c_str());
        }
        else
        {
            std::map<std::string, cv::Mat> imgs;
            struct E
            {
                std::string img, method;
                double p = 0, want = 0;
            };
            std::vector<E> exp;
            std::string line;
            while (std::getline(in, line))
            {
                std::istringstream ss(line);
                std::string tag;
                ss >> tag;
                if (tag == "IMG")
                {
                    std::string name;
                    int w = 0, h = 0;
                    ss >> name >> w >> h;
                    cv::Mat m(h, w, CV_8U);
                    for (int i = 0; i < w * h; ++i)
                    {
                        int v = 0;
                        ss >> v;
                        m.at<uchar>(i / w, i % w) =
                            (uchar)std::max(0, std::min(255, v));
                    }
                    imgs[name] = m;
                }
                else if (tag == "N2")
                {
                    E e;
                    ss >> e.img >> e.method >> e.p >> e.want;
                    exp.push_back(e);
                }
            }
            for (const E& e : exp)
            {
                auto it = imgs.find(e.img);
                if (it == imgs.end())
                {
                    check(false,
                          ("estimate_noise.noise2." + e.img + ".missing")
                              .c_str());
                    continue;
                }
                const auto est = match::shapeMatch::EstimateNoise(
                    it->second, e.method, e.p);
                const double rel = (e.want > 1e-9)
                                       ? std::fabs(est.sigma - e.want) / e.want
                                       : 0.0;
                // 当前残差（2026-11-22 晚）：
                //   · immerkaer：逐值（GAU 的直方图选带 [14,243] + 3x3
                //     腐蚀，N=3832；UNI/LOW 的带=全图）；
                //   · foerstner：逐值（seed 用同一 auto-contrast 区域的
                //     immerkaer）；
                //   · least_squares：sub_18111A220 逐指令，≤0.5%
                //     （GAU P10 0.47%，其余 ≤0.1%）；
                //   · mean：byte CD 表 + 导数轴递推 + 选区裁剪，
                //     ≤0.4%（多数 0.000）。
                double tol = 0.25;
                if (e.method == "foerstner")
                    tol = 1e-6;
                else if (e.method == "immerkaer")
                    tol = 1e-6;
                else if (e.method == "least_squares")
                    tol = 0.006;
                else if (e.method == "mean")
                    tol = 0.006;
                std::printf("      N2 %s %s p=%.0f sigma=%.4f want=%.4f "
                            "rel=%.3f\n",
                            e.img.c_str(), e.method.c_str(), e.p, est.sigma,
                            e.want, rel);
                const std::string label = "estimate_noise.noise2." + e.img +
                                          "." + e.method + "." +
                                          std::to_string((int)e.p);
                check(est.status == match::shapeMatch::NoiseStatus::Ok &&
                          rel <= tol,
                      (label + " sigma=" + std::to_string(est.sigma) +
                       " want=" + std::to_string(e.want))
                          .c_str());
            }
        }
    }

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

        match::shapeMatch::CreateParams cp;
        cp.angleStart = deg2rad(-180);
        cp.angleExtent = deg2rad(360);
        cp.optimization = "none";

        double t0 = nowMs();
        match::shapeMatch::ShapeModel model = match::shapeMatch::CreateShapeModel(templ, cp);
        double tLearn = nowMs() - t0;

        double expectedRow = tc.dr + c.y;
        double expectedCol = tc.dc + c.x;

        t0 = nowMs();
        std::vector<match::shapeMatch::Match> res = match::shapeMatch::FindShapeModel(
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
        const match::shapeMatch::Match& m = res[0];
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

        match::shapeMatch::CreateParams cp;
        cp.angleStart = deg2rad(-180);
        cp.angleExtent = deg2rad(360);
        match::shapeMatch::ShapeModel mUse = match::shapeMatch::CreateShapeModel(templ, cp);
        cp.metric = "ignore_global_polarity";
        match::shapeMatch::ShapeModel mGlob = match::shapeMatch::CreateShapeModel(templ, cp);

        std::vector<match::shapeMatch::Match> r1 =
            match::shapeMatch::FindShapeModel(canvas, mUse, 0, 0, 0.5, 1, 0.5, "none", 0, 0.9);
        std::vector<match::shapeMatch::Match> r2 =
            match::shapeMatch::FindShapeModel(canvas, mGlob, 0, 0, 0.5, 1, 0.5, "none", 0, 0.9);
        check(r1.empty() || r1[0].score < 0.5, "use_polarity 在反相图上找不到高分");
        check(!r2.empty() && r2[0].score > 0.9, "ignore_global_polarity 在反相图上仍能匹配");
        if (!r2.empty())
            std::printf("      score=%.4f\n", r2[0].score);
    }

    // --- 序列化往返
    {
        std::printf("== 序列化 ==\n");
        cv::Mat templ = makeTemplateShape(256, "rect");
        match::shapeMatch::CreateParams cp;
        cp.angleStart = deg2rad(-180);
        cp.angleExtent = deg2rad(360);
        match::shapeMatch::ShapeModel m = match::shapeMatch::CreateShapeModel(templ, cp);

        const std::string path = "shapeMatch_roundtrip.tmp";
        m.lowestLevel = 2;
        m.save(path);
        match::shapeMatch::ShapeModel m2 = match::shapeMatch::ShapeModel::load(path);
        std::remove(path.c_str());

        check(m2.levels.size() == m.levels.size(), "层数一致");
        check(m2.levels[0].points.size() == m.levels[0].points.size(), "第 0 层点数一致");
        check(std::fabs(m2.maxRadius - m.maxRadius) < 1e-9, "maxRadius 一致");
        check(m2.lowestLevel == 2, "lowestLevel 一致");
        m2.lowestLevel = 1;

        cv::Mat canvas = cv::Mat::zeros(512, 512, CV_8U);
        place(canvas, templ, 180, 180);
        std::vector<match::shapeMatch::Match> r =
            match::shapeMatch::FindShapeModel(canvas, m2, 0, 0, 0.5, 1, 0.5, "none", 0, 0.9);
        check(!r.empty() && std::fabs(r[0].row - 307.5) < 1.0 && std::fabs(r[0].col - 307.5) < 1.0,
              "载入的模型能正常匹配");
    }

    // --- lowest pyramid level：从粗层直接输出，坐标要换回原图
    {
        cv::Mat templ = makeTemplateShape(256, "rect");
        match::shapeMatch::CreateParams cp;
        cp.angleStart = deg2rad(-180);
        cp.angleExtent = deg2rad(360);
        match::shapeMatch::ShapeModel m = match::shapeMatch::CreateShapeModel(templ, cp);
        m.lowestLevel = 2;

        cv::Mat canvas = cv::Mat::zeros(512, 512, CV_8U);
        place(canvas, templ, 180, 180);
        std::vector<match::shapeMatch::Match> r =
            match::shapeMatch::FindShapeModel(canvas, m, 0, 0, 0.5, 1, 0.5, "none", 0, 0.9);
        if (!r.empty())
            std::printf("      lowest2 -> (%.2f, %.2f) score=%.4f\n", r[0].row, r[0].col,
                        r[0].score);
        check(!r.empty() && std::fabs(r[0].row - 307.5) < 2.0 &&
                  std::fabs(r[0].col - 307.5) < 2.0,
              "lowestLevel=2 的坐标换算正确");
    }

    // --- 分数尺度不变性（对比度减半）
    {
        std::printf("== 对比度不变性 ==\n");
        cv::Mat templ = makeTemplateShape(256, "rect");
        cv::Mat half = templ / 2;
        cv::Mat canvas = cv::Mat::zeros(512, 512, CV_8U);
        place(canvas, half, 160, 160);

        match::shapeMatch::CreateParams cp;
        cp.angleStart = deg2rad(-180);
        cp.angleExtent = deg2rad(360);
        match::shapeMatch::ShapeModel m = match::shapeMatch::CreateShapeModel(templ, cp);
        std::vector<match::shapeMatch::Match> r =
            match::shapeMatch::FindShapeModel(canvas, m, 0, 0, 0.5, 1, 0.5, "none", 0, 0.9);
        check(!r.empty() && r[0].score > 0.9, "对比度减半后分数仍 > 0.9");
        if (!r.empty())
            std::printf("      score=%.4f\n", r[0].score);
    }

    // --- 各向同性缩放（scaled shape model）
    {
        std::printf("== 各向同性缩放 ==\n");
        cv::Mat templ = makeTemplateShape(256, "cross");
        const double trueScale = 0.85;
        const double trueAngle = 17.0;
        cv::Mat warped = scaleRotate(templ, trueAngle, trueScale, trueScale);
        cv::Mat canvas = cv::Mat::zeros(512, 512, CV_8U);
        place(canvas, warped, 140, 150);

        match::shapeMatch::CreateParams cp;
        cp.angleStart = deg2rad(-180);
        cp.angleExtent = deg2rad(360);
        cp.scaleMin = 0.8;
        cp.scaleMax = 1.2;
        cp.scaleStep = 0.02;
        cp.optimization = "none";
        match::shapeMatch::ShapeModel m = match::shapeMatch::CreateScaledShapeModel(templ, cp);

        std::vector<match::shapeMatch::Match> r = match::shapeMatch::FindScaledShapeModel(
            canvas, m, deg2rad(7), deg2rad(20), 0.75, 1.25, 0.5, 1, 0.5, "least_squares", 0,
            0.9);
        if (r.empty())
            check(false, "缩放模型找不到匹配");
        else
        {
            const match::shapeMatch::Match& q = r[0];
            std::printf("      得到 (%.3f, %.3f) angle=%.3f° scale=%.4f score=%.4f\n", q.row,
                        q.col, rad2deg(q.angle), q.scale, q.score);
            check(std::fabs(q.row - 267.5) < 1.0, "缩放：行误差 < 1px");
            check(std::fabs(q.col - 277.5) < 1.0, "缩放：列误差 < 1px");
            check(std::fabs(rad2deg(q.angle) - trueAngle) < 0.5, "缩放：角度误差 < 0.5°");
            check(std::fabs(q.scale - trueScale) < 0.02, "缩放：尺度误差 < 0.02");
            check(q.score > 0.8, "缩放：分数 > 0.8");
        }

        // 同一个 scaled 模型用 FindShapeModel 查 [1,1]（等价于 find_shape_model）
        {
            cv::Mat canvas1 = cv::Mat::zeros(512, 512, CV_8U);
            place(canvas1, templ, 180, 180);
            std::vector<match::shapeMatch::Match> r1 = match::shapeMatch::FindShapeModel(
                canvas1, m, 0.0, 0.0, 0.5, 1, 0.5, "least_squares", 0, 0.9);
            if (r1.empty())
                check(false, "scaled 模型用 FindShapeModel 能找到 scale=1");
            else
            {
                std::printf("      [1,1] 查询 → (%.3f, %.3f) scale=%.4f score=%.4f\n", r1[0].row,
                            r1[0].col, r1[0].scale, r1[0].score);
                check(std::fabs(r1[0].row - 307.5) < 1.0 &&
                          std::fabs(r1[0].col - 307.5) < 1.0 &&
                          std::fabs(r1[0].scale - 1.0) < 0.01,
                      "scaled 模型用 FindShapeModel 能找到 scale=1");
            }
        }

        // 序列化要保留尺度范围与逐层网格
        const std::string path = "shapeMatch_scale_roundtrip.tmp";
        m.save(path);
        match::shapeMatch::ShapeModel m2 = match::shapeMatch::ShapeModel::load(path);
        std::remove(path.c_str());
        check(std::fabs(m2.scaleMin - m.scaleMin) < 1e-9 &&
                  std::fabs(m2.scaleStep - m.scaleStep) < 1e-9 &&
                  m2.levels[0].numScale == m.levels[0].numScale,
              "缩放模型序列化");
    }

    // --- 各向异性缩放（aniso shape model）
    {
        std::printf("== 各向异性缩放 ==\n");
        cv::Mat templ = makeTemplateShape(256, "cross");
        const double trueAngle = 25.0, trueR = 1.15, trueC = 0.85;
        cv::Mat warped = scaleRotate(templ, trueAngle, trueR, trueC);
        cv::Mat canvas = cv::Mat::zeros(512, 512, CV_8U);
        place(canvas, warped, 150, 140);

        match::shapeMatch::CreateParams cp;
        cp.angleStart = deg2rad(-180);
        cp.angleExtent = deg2rad(360);
        cp.scaleRowMin = 0.8;
        cp.scaleRowMax = 1.2;
        cp.scaleRowStep = 0.02;
        cp.scaleColMin = 0.8;
        cp.scaleColMax = 1.2;
        cp.scaleColStep = 0.02;
        cp.optimization = "none";
        match::shapeMatch::ShapeModel m = match::shapeMatch::CreateAnisoShapeModel(templ, cp);

        std::vector<match::shapeMatch::Match> r = match::shapeMatch::FindAnisoShapeModel(
            canvas, m, deg2rad(15), deg2rad(20), 1.08, 1.22, 0.78, 0.92, 0.5, 1, 0.5,
            "least_squares", 0, 0.9);
        if (r.empty())
            check(false, "aniso 模型找不到匹配");
        else
        {
            const match::shapeMatch::Match& q = r[0];
            std::printf("      得到 (%.3f, %.3f) angle=%.3f° scale=(%.4f, %.4f) score=%.4f\n",
                        q.row, q.col, rad2deg(q.angle), q.scaleRow, q.scaleCol, q.score);
            check(std::fabs(q.row - 277.5) < 1.0, "aniso：行误差 < 1px");
            check(std::fabs(q.col - 267.5) < 1.0, "aniso：列误差 < 1px");
            check(std::fabs(rad2deg(q.angle) - trueAngle) < 0.5, "aniso：角度误差 < 0.5°");
            check(std::fabs(q.scaleRow - trueR) < 0.03, "aniso：行尺度误差 < 0.03");
            check(std::fabs(q.scaleCol - trueC) < 0.03, "aniso：列尺度误差 < 0.03");
            check(q.score > 0.75, "aniso：分数 > 0.75");
        }
    }

    // --- nccMatch（预旋转模板 + 金字塔）
    {
        std::printf("== nccMatch ==\n");
        cv::Mat templ = makeTemplateShape(128, "cross");
        const double trueAngle = 20.0;
        cv::Mat warped = scaleRotate(templ, trueAngle, 1.0, 1.0);
        cv::Mat canvas = cv::Mat::zeros(384, 384, CV_8U);
        place(canvas, warped, 100, 110);

        match::nccMatch::NccCreateParams np;
        np.numLevels = 0;
        np.angleStart = deg2rad(-180);
        np.angleExtent = deg2rad(360);
        np.angleStep = 0.0;
        np.metric = "use_polarity";
        match::nccMatch::NccModel nm = match::nccMatch::CreateNccModel(templ, np);

        std::vector<match::nccMatch::NccMatch> r = match::nccMatch::FindNccModel(
            canvas, nm, deg2rad(10), deg2rad(20), 0.5, 1, 0.5, "interpolation", 0);
        if (r.empty())
            check(false, "NCC 找不到匹配");
        else
        {
            std::printf("      得到 (%.3f, %.3f) angle=%.3f° score=%.4f\n", r[0].row, r[0].col,
                        rad2deg(r[0].angle), r[0].score);
            check(std::fabs(r[0].row - 163.5) < 1.0, "NCC：行误差 < 1px");
            check(std::fabs(r[0].col - 173.5) < 1.0, "NCC：列误差 < 1px");
            check(std::fabs(rad2deg(r[0].angle) - trueAngle) < 0.5, "NCC：角度误差 < 0.5°");
            check(r[0].score > 0.8, "NCC：分数 > 0.8");
        }

        const std::string path = "nccMatch_roundtrip.tmp";
        nm.save(path);
        match::nccMatch::NccModel nm2 = match::nccMatch::NccModel::load(path);
        std::remove(path.c_str());
        check(nm2.levels.size() == nm.levels.size() &&
                  nm2.levels[0].numAngle == nm.levels[0].numAngle,
              "NCC 模型序列化");

        // 搜索缓存：同一帧上第二次 find 复用金字塔，结果必须与普通路径一致。
        match::nccMatch::NccSearchCache cache;
        cache.prepare(canvas, (int)nm.levels.size());
        std::vector<match::nccMatch::NccMatch> r2 = match::nccMatch::FindNccModel(
            canvas, nm, deg2rad(10), deg2rad(20), 0.5, 1, 0.5, "interpolation", 0, cache);
        bool same = r2.size() == r.size();
        if (same && !r.empty())
            same = std::fabs(r2[0].row - r[0].row) < 1e-6 &&
                   std::fabs(r2[0].col - r[0].col) < 1e-6 &&
                   std::fabs(r2[0].angle - r[0].angle) < 1e-6 &&
                   std::fabs(r2[0].score - r[0].score) < 1e-6;
        check(same, "NCC 搜索缓存结果一致");

        // 低方差白背景回归：模板大部分是白底 + 一条黑线。旧实现用 float 模板的
        // sumT 配 int8 量化后的点积，纯白噪声窗口会因量化残差被推成 1.0；
        // 现在 sumT/normT 都从量化系数计算，背景不应再出现高分。
        cv::Mat lowT = cv::Mat(160, 240, CV_8U, cv::Scalar(255));
        cv::line(lowT, cv::Point(10, 45), cv::Point(230, 45), cv::Scalar(0), 4);
        cv::line(lowT, cv::Point(10, 45), cv::Point(10, 140), cv::Scalar(0), 4);
        cv::line(lowT, cv::Point(230, 45), cv::Point(230, 140), cv::Scalar(0), 4);
        cv::Mat lowS(700, 900, CV_8U, cv::Scalar(255));
        cv::Mat noise(700, 900, CV_8U);
        cv::RNG rng(12345);
        rng.fill(noise, cv::RNG::UNIFORM, 0, 3);
        for (int rr = 0; rr < lowS.rows; ++rr)
        {
            uchar* srow = lowS.ptr<uchar>(rr);
            const uchar* nrow = noise.ptr<uchar>(rr);
            for (int cc = 0; cc < lowS.cols; ++cc)
                srow[cc] = (uchar)(srow[cc] - nrow[cc]);
        }
        lowT.copyTo(lowS(cv::Rect(400, 300, lowT.cols, lowT.rows)));
        match::nccMatch::NccCreateParams npLow;
        npLow.angleStart = 0.0;
        npLow.angleExtent = 0.0;
        match::nccMatch::NccModel nmLow =
            match::nccMatch::CreateNccModel(lowT, npLow);
        std::vector<match::nccMatch::NccMatch> lowRes = match::nccMatch::FindNccModel(
            lowS, nmLow, 0.0, 0.0, 0.8, 5, 1.0, "interpolation", 0);
        bool lowOk = !lowRes.empty() && std::fabs(lowRes[0].row - 379.5) < 1.0 &&
                     std::fabs(lowRes[0].col - 519.5) < 1.0 && lowRes[0].score > 0.9;
        int lowFalse = 0;
        for (const match::nccMatch::NccMatch& m : lowRes)
            if (m.score > 0.8 && (std::fabs(m.row - 379.5) > 2.0 ||
                                  std::fabs(m.col - 519.5) > 2.0))
                ++lowFalse;
        check(lowOk && lowFalse == 0, "NCC 低方差白背景：无背景假匹配");

        // 整圈角度网格必须让 0° 落在 pattern 上；否则细线模板在 360° 下
        // 只能找到最近的非零角度，真实结果会掉出候选。
        match::nccMatch::NccCreateParams np360;
        np360.angleStart = deg2rad(-180);
        np360.angleExtent = deg2rad(360);
        match::nccMatch::NccModel nm360 =
            match::nccMatch::CreateNccModel(lowT, np360);
        std::vector<match::nccMatch::NccMatch> r360 = match::nccMatch::FindNccModel(
            lowS, nm360, deg2rad(-180), deg2rad(360), 0.8, 3, 1.0,
            "interpolation", 0);
        check(!r360.empty() && std::fabs(r360[0].row - 379.5) < 1.0 &&
                  std::fabs(r360[0].col - 519.5) < 1.0 && r360[0].score > 0.9,
              "NCC 360°：细线模板仍能命中真实位置");

        // 整圈模型 + 跨 ±180° 的请求：HALCON 会把请求角度按 2π 环绕映射到
        // pattern（CIPMatchNCC.c 的 sub_18236B9A0）。目标在 185°（等价 -175°），
        // 请求 170°..190°；旧实现把请求裁到模型上界 180°，会漏检。
        cv::Mat wrapT = cv::Mat::zeros(120, 120, CV_8U);
        cv::rectangle(wrapT, cv::Rect(20, 50, 80, 20), cv::Scalar(255), -1);
        cv::rectangle(wrapT, cv::Rect(20, 20, 14, 30), cv::Scalar(255), -1);
        cv::Mat wrapS = cv::Mat::zeros(320, 360, CV_8U);
        cv::Mat wrapRot = scaleRotate(wrapT, 185.0, 1.0, 1.0);
        place(wrapS, wrapRot, 90, 120);
        match::nccMatch::NccCreateParams npWrap;
        npWrap.angleStart = deg2rad(-180);
        npWrap.angleExtent = deg2rad(360);
        match::nccMatch::NccModel nmWrap =
            match::nccMatch::CreateNccModel(wrapT, npWrap);
        std::vector<match::nccMatch::NccMatch> rWrap = match::nccMatch::FindNccModel(
            wrapS, nmWrap, deg2rad(170), deg2rad(20), 0.6, 1, 1.0,
            "interpolation", 0);
        const double wrapRow = 90 + (wrapT.rows - 1) * 0.5;
        const double wrapCol = 120 + (wrapT.cols - 1) * 0.5;
        const double wrapAng = rWrap.empty() ? 1e9 : rad2deg(rWrap[0].angle);
        const double wrapAngDiff =
            std::min(std::fabs(wrapAng + 175.0), std::fabs(wrapAng - 185.0));
        if (!rWrap.empty())
            std::printf("      wrap -> (%.3f, %.3f) angle=%.3f° score=%.4f\n", rWrap[0].row,
                        rWrap[0].col, wrapAng, rWrap[0].score);
        else
            std::printf("      wrap -> no result\n");
        check(!rWrap.empty() && std::fabs(rWrap[0].row - wrapRow) < 1.0 &&
                  std::fabs(rWrap[0].col - wrapCol) < 1.0 && wrapAngDiff < 0.5 &&
                  rWrap[0].score > 0.8,
              "NCC 整圈：跨 ±180° 的请求仍能找到 185° 目标");

        // 常见的 0..360 请求：模型是从 -180° 建的整圈模型，旧实现把请求
        // 裁成 [0,180]，负角度一侧（185° ≡ -175°）会漏检。
        std::vector<match::nccMatch::NccMatch> rFull = match::nccMatch::FindNccModel(
            wrapS, nmWrap, 0.0, deg2rad(360), 0.6, 1, 1.0, "interpolation", 0);
        const double fullAng = rFull.empty() ? 1e9 : rad2deg(rFull[0].angle);
        const double fullAngDiff =
            std::min(std::fabs(fullAng + 175.0), std::fabs(fullAng - 185.0));
        check(!rFull.empty() && std::fabs(rFull[0].row - wrapRow) < 1.0 &&
                  std::fabs(rFull[0].col - wrapCol) < 1.0 && fullAngDiff < 0.5 &&
                  rFull[0].score > 0.8,
              "NCC 整圈：0..360° 请求覆盖整圈 pattern");
    }

    // ---------------- mask / RLE / 序列化 ----------------
    {
        cv::Mat templ = cv::Mat::zeros(64, 64, CV_8U);
        for (int r = 0; r < 64; r += 8)
            for (int c = 0; c < 64; c += 8)
                if (((r / 8) + (c / 8)) % 2 == 0)
                    templ(cv::Rect(c, r, 8, 8)).setTo(200);
        cv::rectangle(templ, cv::Rect(22, 22, 20, 20), cv::Scalar(0), cv::FILLED);
        cv::rectangle(templ, cv::Rect(25, 25, 14, 14), cv::Scalar(255), cv::FILLED);

        cv::Mat mask = cv::Mat::zeros(64, 64, CV_8U);
        cv::rectangle(mask, cv::Rect(22, 22, 20, 20), cv::Scalar(255), cv::FILLED);

        cv::Mat search = cv::Mat::zeros(200, 200, CV_8U);
        cv::rectangle(search, cv::Rect(90, 90, 20, 20), cv::Scalar(0), cv::FILLED);
        cv::rectangle(search, cv::Rect(93, 93, 14, 14), cv::Scalar(255), cv::FILLED);

        match::shapeMatch::CreateParams cp;
        cp.angleStart = 0.0;
        cp.angleExtent = 0.0;
        cp.optimization = "none";
        cp.mask = mask;
        match::shapeMatch::ShapeModel sm = match::shapeMatch::CreateShapeModel(templ, cp);
        std::vector<match::shapeMatch::Match> sr =
            match::shapeMatch::FindShapeModel(search, sm, 0, 0, 0.5, 1, 1.0, "none", 0, 0.9);
        check(!sr.empty() && std::fabs(sr[0].row - 99.5) < 1.0 &&
                  std::fabs(sr[0].col - 99.5) < 1.0,
              "mask：shapeMatch 忽略 mask 外背景");
        const std::string spath = "shapeMatch_mask_roundtrip.tmp";
        sm.save(spath);
        match::shapeMatch::ShapeModel sm2 =
            match::shapeMatch::ShapeModel::load(spath);
        std::remove(spath.c_str());
        check(sm2.mask.area == sm.mask.area && sm2.mask.runs.size() == sm.mask.runs.size(),
              "mask：shapeMatch 模型 RLE 序列化");

        match::nccMatch::NccCreateParams np;
        np.angleStart = 0.0;
        np.angleExtent = 0.0;
        np.mask = mask;
        match::nccMatch::NccModel nm = match::nccMatch::CreateNccModel(templ, np);
        std::vector<match::nccMatch::NccMatch> nr = match::nccMatch::FindNccModel(
            search, nm, 0, 0, 0.5, 1, 1.0, "interpolation", 0);
        check(!nr.empty() && nr[0].score > 0.9 && std::fabs(nr[0].row - 99.5) < 1.0 &&
                  std::fabs(nr[0].col - 99.5) < 1.0,
              "mask：nccMatch 严格 masked NCC");
        const std::string npath = "nccMatch_mask_roundtrip.tmp";
        nm.save(npath);
        match::nccMatch::NccModel nm2 = match::nccMatch::NccModel::load(npath);
        std::remove(npath.c_str());
        check(nm2.mask.area == nm.mask.area && nm2.levels[0].patterns[0].mask.area ==
                                                     nm.levels[0].patterns[0].mask.area,
              "mask：nccMatch 模型 RLE 序列化");

        // 多 run mask：紧凑 coeff 必须按 mask 像素数分配，且 offset 能往返。
        cv::Mat mask2 = cv::Mat::zeros(64, 64, CV_8U);
        cv::rectangle(mask2, cv::Rect(8, 8, 12, 40), cv::Scalar(255), cv::FILLED);
        cv::rectangle(mask2, cv::Rect(40, 8, 12, 40), cv::Scalar(255), cv::FILLED);
        match::nccMatch::NccCreateParams np2;
        np2.angleStart = 0.0;
        np2.angleExtent = 0.0;
        np2.mask = mask2;
        match::nccMatch::NccModel nm3 = match::nccMatch::CreateNccModel(templ, np2);
        const match::nccMatch::NccPattern& p3 = nm3.levels[0].patterns[0];
        check((int)p3.coeff.size() == p3.mask.area && p3.templI8.empty() &&
                  (int)p3.coeffRowOffset.size() == p3.height + 1,
              "mask：nccMatch 紧凑系数按 mask 面积存储");
        const std::string npath2 = "nccMatch_mask2_roundtrip.tmp";
        nm3.save(npath2);
        match::nccMatch::NccModel nm4 = match::nccMatch::NccModel::load(npath2);
        std::remove(npath2.c_str());
        const match::nccMatch::NccPattern& p4 = nm4.levels[0].patterns[0];
        check(p4.coeff == p3.coeff && p4.coeffRowOffset == p3.coeffRowOffset,
              "mask：nccMatch 紧凑系数序列化");
    }

    std::printf("== 自检结果：%s（%d 项失败）==\n", g_fail ? "FAIL" : "PASS", g_fail);
}

void usage()
{
    std::printf(
        "matchTest <template> <search> [options]\n"
        "  --angle-start <deg>   --angle-extent <deg>   --min-score <f>\n"
        "  --num-matches <n>     --num-levels <n|auto>  --subpixel <mode>\n"
        "  --optimization <mode> --contrast <auto|v|l,h[,min_size]>  --min-contrast <n|auto>\n"
        "        (Contrast 数字是 HALCON 字面值：单值 lo=hi=v，0 就是 0)\n"
        "  --min-size <n|auto>   min_size（Contrast 第三项；auto=3% 面积分位）\n"
        "  --metric <mode>       --dump-level0 <file>   --repeat <n>\n"
        "  --mask <file>         二值模板 mask（0=排除，非0=参与）\n"
        "  --angle-step <deg|auto>  --max-overlap <f>\n"
        "  --scale-min <f> --scale-max <f> --scale-step <f|auto>     (scaled)\n"
        "  --aniso-row-min <f> --aniso-row-max <f> --aniso-row-step <f|auto>\n"
        "  --aniso-col-min <f> --aniso-col-max <f> --aniso-col-step <f|auto>\n"
        "  --ncc                     用 nccMatch（create/find_ncc_model）\n"
        "  --ncc-cache               预构建搜索金字塔并复用（同一帧多次 find）\n"
        "  --selftest                合成图自检\n"
        "  --ac-selftest             auto-Contrast golden 自检\n"
        "  --ac-emit <file>          生成 auto-Contrast golden\n");
}

/// HALCON `read_image` 对 8 位灰度图不做任何转换；原来的 IMREAD_COLOR 会先
/// 展开成 BGR，再由 toGray 用同一公式转回，数值完全一样（R=G=B 时
/// (9797+19234+3735)·g+0x4000 >> 15 恒等于 g），但 13MP 图白花 ~35ms。
/// 只在“8 位单通道”时直读，其它格式仍走 IMREAD_COLOR，保持原有语义。
static cv::Mat imreadGrayFast(const char* path)
{
    cv::Mat m = cv::imread(path, cv::IMREAD_UNCHANGED);
    if (!m.empty() && m.channels() == 1 && m.depth() == CV_8U)
        return m;
    return cv::imread(path, cv::IMREAD_COLOR);
}

} // namespace

int main(int argc, char** argv)
{
    if (argc >= 2 && std::strcmp(argv[1], "--selftest") == 0)
    {
        selfTest();
        return g_fail ? 1 : 0;
    }
    if (argc >= 2 && std::strcmp(argv[1], "--ac-selftest") == 0)
        return runAcSelfTest(nullptr);
    if (argc >= 2 && std::strcmp(argv[1], "--ac-emit") == 0)
    {
        if (argc < 3)
        {
            usage();
            return 2;
        }
        return runAcSelfTest(argv[2]);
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
    bool contrastAuto = true;   // 默认 HALCON Contrast='auto'；数字（含 0）为字面值
    int minSize = -1;   // <0 = auto（Contrast 为 auto 时按 HALCON 3% 规则）
    std::string dumpLevel0;
    std::string maskPath;
    int repeat = 1;
    double angleStep = 0;   // 0 = auto（2/R_max）
    double maxOverlap = 0.5;
    double scaleMin = 1.0, scaleMax = 1.0, scaleStep = 0.0;
    double anisoRMin = 0.0, anisoRMax = 0.0, anisoRStep = 0.0;
    double anisoCMin = 0.0, anisoCMax = 0.0, anisoCStep = 0.0;
    bool anisoMode = false;
    bool nccMode = false;
    bool nccCacheMode = false;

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
        else if (k == "--min-contrast")
        {
            std::string v = next();
            minContrast = (v == "auto") ? -1.0 : atof(v.c_str());
        }
        else if (k == "--dump-level0") dumpLevel0 = next();
        else if (k == "--mask") maskPath = next();
        else if (k == "--repeat") repeat = std::max(1, atoi(next().c_str()));
        else if (k == "--angle-step")
        {
            std::string v = next();
            angleStep = (v == "auto") ? 0.0 : atof(v.c_str());
        }
        else if (k == "--max-overlap") maxOverlap = atof(next().c_str());
        else if (k == "--ncc") nccMode = true;
        else if (k == "--ncc-cache") { nccMode = true; nccCacheMode = true; }
        else if (k == "--scale-min") scaleMin = atof(next().c_str());
        else if (k == "--scale-max") scaleMax = atof(next().c_str());
        else if (k == "--scale-step")
        {
            std::string v = next();
            scaleStep = (v == "auto") ? 0.0 : atof(v.c_str());
        }
        else if (k == "--aniso-row-min") { anisoRMin = atof(next().c_str()); anisoMode = true; }
        else if (k == "--aniso-row-max") { anisoRMax = atof(next().c_str()); anisoMode = true; }
        else if (k == "--aniso-row-step")
        {
            std::string v = next();
            anisoRStep = (v == "auto") ? 0.0 : atof(v.c_str());
            anisoMode = true;
        }
        else if (k == "--aniso-col-min") { anisoCMin = atof(next().c_str()); anisoMode = true; }
        else if (k == "--aniso-col-max") { anisoCMax = atof(next().c_str()); anisoMode = true; }
        else if (k == "--aniso-col-step")
        {
            std::string v = next();
            anisoCStep = (v == "auto") ? 0.0 : atof(v.c_str());
            anisoMode = true;
        }
        else if (k == "--contrast")
        {
            std::string v = next();
            contrastAuto = (v == "auto");
            if (!contrastAuto)
            {
                size_t comma = v.find(',');
                if (comma == std::string::npos)
                {
                    // HALCON 的单值 Contrast：上下阈值都等于该值（0 就是 0）。
                    cHigh = atof(v.c_str());
                    cLow = cHigh;
                }
                else
                {
                    cLow = atof(v.substr(0, comma).c_str());
                    cHigh = atof(v.substr(comma + 1).c_str());
                    // HALCON Contrast 元组第三项 = min_size
                    size_t comma2 = v.find(',', comma + 1);
                    if (comma2 != std::string::npos)
                        minSize = atoi(v.substr(comma2 + 1).c_str());
                }
            }
        }
        else if (k == "--min-size")
        {
            std::string v = next();
            minSize = (v == "auto") ? -1 : atoi(v.c_str());
        }
        else { std::fprintf(stderr, "unknown option %s\n", k.c_str()); return 2; }
    }

    cv::Mat templ = imreadGrayFast(argv[1]);
    cv::Mat search = imreadGrayFast(argv[2]);
    if (templ.empty() || search.empty())
    {
        std::fprintf(stderr, "cannot read images\n");
        return 2;
    }
    cv::Mat maskImg;
    if (!maskPath.empty())
    {
        maskImg = cv::imread(maskPath, cv::IMREAD_GRAYSCALE);
        if (maskImg.empty())
        {
            std::fprintf(stderr, "cannot read mask: %s\n", maskPath.c_str());
            return 2;
        }
    }
    else
    {
        // HALCON 的 read_image 把 PNG alpha 通道当作 image domain：
        // alpha>0 才是模板区域（其余像素不参与梯度/细化/噪声估计）。
        // OpenCV 的 IMREAD_COLOR 会丢掉 alpha，这里补一个 alpha mask。
        cv::Mat raw = cv::imread(argv[1], cv::IMREAD_UNCHANGED);
        if (!raw.empty() && raw.channels() == 4)
        {
            cv::Mat alpha;
            cv::extractChannel(raw, alpha, 3);
            double amin = 0, amax = 0;
            cv::minMaxLoc(alpha, &amin, &amax);
            if (amax > 0 && amin == 0)
            {
                cv::Mat m = alpha > 0;
                maskImg = cv::Mat::zeros(raw.size(), CV_8U);
                m.copyTo(maskImg);  // 0/1 -> 0/255? compare 返回 0/255
                std::printf("MASK alpha-domain area=%d/%d\n",
                            cv::countNonZero(maskImg), raw.rows * raw.cols);
            }
        }
    }

    try
    {
        if (nccMode)
        {
            match::nccMatch::NccCreateParams np;
            np.numLevels = numLevels;
            np.angleStart = deg2rad(angleStart);
            np.angleExtent = deg2rad(angleExtent);
            np.angleStep = deg2rad(angleStep);
            np.metric = metric;
            np.mask = maskImg;

            double t0 = nowMs();
            match::nccMatch::NccModel nm = match::nccMatch::CreateNccModel(templ, np);
            double tLearn = nowMs() - t0;

            std::printf("MODEL ncc levels=%d angle_start=%.9f angle_extent=%.9f "
                        "angle_step=%.9f metric=%s  template=%s\n",
                        (int)nm.levels.size(), nm.angleStart, nm.angleExtent, nm.angleStep,
                        nm.metric.c_str(), argv[1]);
            std::printf("MODEL origin row=%.9f col=%.9f\n", nm.originRow, nm.originCol);
            std::printf("MODEL patterns: ");
            for (size_t i = 0; i < nm.levels.size(); ++i)
                std::printf("L%zu=%d ", i, nm.levels[i].numAngle);
            std::printf(" learn=%.1fms\n", tLearn);

            match::nccMatch::NccSearchCache nccCache;
            double tCache = 0;
            if (nccCacheMode)
            {
                t0 = nowMs();
                nccCache.prepare(search, (int)nm.levels.size());
                tCache = nowMs() - t0;
            }

            std::vector<match::nccMatch::NccMatch> res;
            double tFind = 0;
            for (int rep = 0; rep < repeat; ++rep)
            {
                t0 = nowMs();
                if (nccCacheMode)
                    res = match::nccMatch::FindNccModel(search, nm, deg2rad(angleStart),
                                                      deg2rad(angleExtent), minScore, numMatches,
                                                      maxOverlap, subPixel, numLevels, nccCache);
                else
                    res = match::nccMatch::FindNccModel(search, nm, deg2rad(angleStart),
                                                      deg2rad(angleExtent), minScore, numMatches,
                                                      maxOverlap, subPixel, numLevels);
                tFind = nowMs() - t0;
                if (repeat > 1)
                    std::printf("TIME find[%d]=%.1fms\n", rep, tFind);
            }
            std::printf("RESULT count=%d\n", (int)res.size());
            for (const match::nccMatch::NccMatch& m : res)
                std::printf("MATCH %.9f %.9f %.9f %.9f\n", m.row, m.col, rad2deg(m.angle),
                            m.score);
            if (nccCacheMode)
                std::printf("TIME learn=%.1fms cache_prepare=%.1fms find=%.1fms\n", tLearn,
                            tCache, tFind);
            else
                std::printf("TIME learn=%.1fms find=%.1fms\n", tLearn, tFind);
            return 0;
        }

        match::shapeMatch::CreateParams cp;
        cp.angleStart = deg2rad(angleStart);
        cp.angleExtent = deg2rad(angleExtent);
        cp.angleStep = deg2rad(angleStep);
        cp.numLevels = numLevels;  // 与 halcon_ref 一致：创建和查找都用该值
        cp.optimization = optimization;
        cp.metric = metric;
        cp.mask = maskImg;
        cp.contrastLow = cLow;
        cp.contrastHigh = cHigh;
        cp.contrastAuto = contrastAuto;
        cp.minSize = minSize;
        cp.minContrast = minContrast;
        cp.scaleMin = scaleMin;
        cp.scaleMax = scaleMax;
        cp.scaleStep = scaleStep;
        if (anisoMode)
        {
            if (anisoRMax <= 0) anisoRMax = anisoRMin > 0 ? anisoRMin : 1.0;
            if (anisoRMin <= 0) anisoRMin = anisoRMax;
            if (anisoCMax <= 0) anisoCMax = anisoCMin > 0 ? anisoCMin : 1.0;
            if (anisoCMin <= 0) anisoCMin = anisoCMax;
            cp.scaleRowMin = anisoRMin;
            cp.scaleRowMax = anisoRMax;
            cp.scaleRowStep = anisoRStep;
            cp.scaleColMin = anisoCMin;
            cp.scaleColMax = anisoCMax;
            cp.scaleColStep = anisoCStep;
        }
        const bool scaledMode = !anisoMode && (scaleMin != 1.0 || scaleMax != 1.0 ||
                                               scaleStep > 0);

        double t0 = nowMs();
        match::shapeMatch::ShapeModel model =
            anisoMode ? match::shapeMatch::CreateAnisoShapeModel(templ, cp)
                      : (scaledMode ? match::shapeMatch::CreateScaledShapeModel(templ, cp)
                                    : match::shapeMatch::CreateShapeModel(templ, cp));
        double tLearn = nowMs() - t0;

        // 调试：用 HALCON 内存 dump 的真实匹配点集替换模型点（逐层
        // halcon_data_lN.txt：col,row,dCol,dRow；坐标已相对参考点）。
        if (const char* dir = std::getenv("SBM_MODEL_POINTS_DIR"))
        {
            for (size_t l = 0; l < model.levels.size(); ++l)
            {
                char path[1024];
                std::snprintf(path, sizeof(path), "%s/halcon_data_l%zu.txt", dir, l);
                FILE* f = std::fopen(path, "rb");
                if (!f)
                    continue;
                std::vector<match::shapeMatch::ModelPoint> pts;
                double a, b, c, d;
                while (std::fscanf(f, "%lf %lf %lf %lf", &a, &b, &c, &d) == 4)
                {
                    match::shapeMatch::ModelPoint p;
                    p.col = (float)a;
                    p.row = (float)b;
                    p.dCol = (float)c;
                    p.dRow = (float)d;
                    p.mag = 1.f;
                    pts.push_back(p);
                }
                std::fclose(f);
                if (!pts.empty())
                    model.levels[l].points.swap(pts);
            }
            std::printf("MODEL points overridden from %s\n", dir);
        }

        std::printf("MODEL levels=%d angle_start=%.9f angle_extent=%.9f angle_step=%.9f\n",
                    (int)model.levels.size(), model.angleStart, model.angleExtent,
                    model.angleStep);
        std::printf("MODEL origin row=%.9f col=%.9f  template=%s\n", model.originRow,
                    model.originCol, argv[1]);
        std::printf("MODEL contrast=%.3f,%.3f min_size=%d min_contrast=%.3f metric=%s\n",
                    model.contrastLowUsed, model.contrastHighUsed, model.minSizeUsed,
                    model.minContrastUsed, model.metric.c_str());
        std::printf("MODEL scale=%.6f,%.6f,%.6f aniso=%s", model.scaleMin, model.scaleMax,
                    model.scaleStep, model.anisoEnabled ? "on" : "off");
        if (model.anisoEnabled)
            std::printf(" aniso_range=%.6f,%.6f,%.6f", model.anisoMin, model.anisoMax,
                        model.anisoStep);
        std::printf("\n");
        std::printf("MODEL points: ");
        for (size_t i = 0; i < model.levels.size(); ++i)
            std::printf("L%zu=%zu ", i, model.levels[i].points.size());
        std::printf(" learn=%.1fms\n", tLearn);

        if (!dumpLevel0.empty())
            match::shapeMatch::DumpModelPoints(model, 0, dumpLevel0);

        // 调试探针：SBM_DUMP_LEVELS=<前缀> 时 dump 所有层的模型点
        // （与 HALCON 内部 out40 点表对比用）。
        if (const char* lvPrefix = std::getenv("SBM_DUMP_LEVELS"))
        {
            for (size_t li = 0; li < model.levels.size(); ++li)
                match::shapeMatch::DumpModelPoints(
                    model, (int)li, std::string(lvPrefix) + "_L" + std::to_string(li) + ".txt");
        }
        std::vector<match::shapeMatch::Match> res;
        double tFind = 0;
        for (int rep = 0; rep < repeat; ++rep)
        {
            t0 = nowMs();
            if (anisoMode)
                res = match::shapeMatch::FindAnisoShapeModel(
                    search, model, deg2rad(angleStart), deg2rad(angleExtent), anisoRMin,
                    anisoRMax, anisoCMin, anisoCMax, minScore, numMatches, maxOverlap,
                    subPixel, numLevels, 0.9);
            else if (scaledMode)
                res = match::shapeMatch::FindScaledShapeModel(
                    search, model, deg2rad(angleStart), deg2rad(angleExtent), scaleMin,
                    scaleMax, minScore, numMatches, maxOverlap, subPixel, numLevels, 0.9);
            else
                res = match::shapeMatch::FindShapeModel(search, model, deg2rad(angleStart),
                                                    deg2rad(angleExtent), minScore, numMatches,
                                                    maxOverlap, subPixel, numLevels, 0.9);
            tFind = nowMs() - t0;
            if (repeat > 1)
                std::printf("TIME find[%d]=%.1fms\n", rep, tFind);
        }

        std::printf("RESULT count=%d\n", (int)res.size());
        for (const match::shapeMatch::Match& m : res)
        {
            std::printf("MATCH %.9f %.9f %.9f %.9f", m.row, m.col, rad2deg(m.angle), m.score);
            if (model.anisoEnabled)
                std::printf(" %.9f %.9f\n", m.scaleRow, m.scaleCol);
            else if (scaledMode)
                std::printf(" %.9f\n", m.scale);
            else
                std::printf("\n");
        }
        std::printf("TIME learn=%.1fms find=%.1fms\n", tLearn, tFind);
    }
    catch (const std::exception& e)
    {
        std::fprintf(stderr, "ERROR: %s\n", e.what());
        return 3;
    }
    return 0;
}
