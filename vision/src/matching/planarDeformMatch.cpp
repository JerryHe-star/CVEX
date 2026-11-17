// HALCON 20.11 create/find_planar_(un)calib_deformable_model 的复现实现。
// 设计说明见 planarDeformMatch.h 顶部。
//
// 实现要点：
//   1. 建模复用 shapeMatch::CreateAnisoShapeModel（Sobel+NMS+滞后+细化点），
//      之后把模型坐标平移到 ROI 域质心（HALCON 的模型原点定义）。
//   2. 标定版本先按自洽相机模型把模板/搜索图校正到无畸变网格（Sx=Sy），
//      模型位姿 = ROI 质心射线与参考位姿平面的交点。
//   3. 查找由 shapeMatch::FindAnisoShapeModel 给出初始仿射候选，再对每个
//      候选做 8 自由度 homography 迭代：模型点沿法向找图像边缘，点到线
//      最小二乘（Gauss-Newton，左乘增量），收敛后按 HALCON 风格打分。
//   4. 标定输出：H_metric2search = H_ref * H_metric2pix，左乘 K^-1 分解
//      出 [r1 r2 t]，正交化后转成 HALCON Pose（Euler 角度制）。

#define _CRT_SECURE_NO_WARNINGS

#include "planarDeformMatch.h"

#include <opencv2/imgproc.hpp>

#ifdef _OPENMP
#include <omp.h>
#endif

#if defined(__AVX2__) || defined(_M_AVX2)
#include <immintrin.h>
#define PDM_HAS_AVX2 1
#endif

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

namespace match {
namespace planarDeform {
namespace {

#ifdef _OPENMP
// 关闭 OpenMP 的动态线程调整：线程数变化会改变逐点求和的合并顺序，导致
// 同一输入在不同系统负载下产生微小不同的 Hessian/位姿。固定线程数后
// 结果可逐位复现（对照/回归测试需要）。
const bool kOmpDynamicOff = []() {
    omp_set_dynamic(0);
    return true;
}();
#endif

constexpr double kDeg2Rad = kPi / 180.0;
constexpr double kRad2Deg = 180.0 / kPi;

double nowMs()
{
    using namespace std::chrono;
    return duration<double, std::milli>(steady_clock::now().time_since_epoch()).count();
}

bool debugEnabled()
{
    static const bool v = std::getenv("PDM_DEBUG") != nullptr;
    return v;
}

// ------------------------------------------------------------------ 位姿

cv::Matx33d rotX(double a)
{
    const double c = std::cos(a), s = std::sin(a);
    return cv::Matx33d(1, 0, 0, 0, c, -s, 0, s, c);
}
cv::Matx33d rotY(double a)
{
    const double c = std::cos(a), s = std::sin(a);
    return cv::Matx33d(c, 0, s, 0, 1, 0, -s, 0, c);
}
cv::Matx33d rotZ(double a)
{
    const double c = std::cos(a), s = std::sin(a);
    return cv::Matx33d(c, -s, 0, s, c, 0, 0, 0, 1);
}

double wrapDeg(double d)
{
    d = std::fmod(d, 360.0);
    if (d < 0)
        d += 360.0;
    return d;
}

// ------------------------------------------------------------------ 相机

cv::Vec2d pixelToNormalized(const Camera& c, double u, double v)
{
    // 反解 x = X/Z, y = Y/Z。
    // HALCON 前向模型（实测）：s = 1 + kappa*f^2*(x^2+y^2);
    //   u = cx + f/sx * x*s, v = cy + f/sy * y*s
    // 反解时用不动点迭代：a = (u-cx)*sx/f, b = (v-cy)*sy/f，
    //   x = a/m, y = b/m, m = 1 + kappa*f^2*(a^2+b^2)/m^2。
    const double a = (u - c.cx) * c.sx / c.focus;
    const double b = (v - c.cy) * c.sy / c.focus;
    const double kf2 = c.kappa * c.focus * c.focus;
    double m = 1.0;
    for (int it = 0; it < 40; ++it)
    {
        const double m2 = m * m;
        if (std::fabs(m2) < 1e-18)
            break;
        const double mn = 1.0 + kf2 * (a * a + b * b) / m2;
        if (std::fabs(mn - m) < 1e-15)
        {
            m = mn;
            break;
        }
        m = mn;
    }
    return {a / m, b / m};
}

cv::Vec2d projectCameraPoint(const Camera& c, const cv::Vec3d& X)
{
    if (std::fabs(X[2]) < 1e-12)
        return {std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::quiet_NaN()};
    const double x = X[0] / X[2];
    const double y = X[1] / X[2];
    const double s = 1.0 + c.kappa * c.focus * c.focus * (x * x + y * y);
    return {c.cx + c.focus / c.sx * x * s, c.cy + c.focus / c.sy * y * s};
}

cv::Matx33d cameraMatrix(const Camera& c)
{
    return cv::Matx33d(c.focus / c.sx, 0, c.cx,
                       0, c.focus / c.sy, c.cy,
                       0, 0, 1);
}

/// 构造与 HALCON cam_param_rect 同风格的无畸变网格：Sx=Sy=Sy，
/// 网格范围覆盖原图四角去畸变后的位置。
Camera makeRectCamera(const Camera& cam)
{
    Camera r = cam;
    r.kappa = 0.0;
    r.sx = cam.sy;
    r.sy = cam.sy;
    const double f = cam.focus;
    const double S = r.sx;
    const std::array<cv::Vec2d, 4> corners = {
        pixelToNormalized(cam, 0, 0),
        pixelToNormalized(cam, cam.width - 1, 0),
        pixelToNormalized(cam, 0, cam.height - 1),
        pixelToNormalized(cam, cam.width - 1, cam.height - 1)};
    double minU = 1e30, maxU = -1e30, minV = 1e30, maxV = -1e30;
    for (const auto& p : corners)
    {
        const double u = f / S * p[0];
        const double v = f / S * p[1];
        minU = std::min(minU, u);
        maxU = std::max(maxU, u);
        minV = std::min(minV, v);
        maxV = std::max(maxV, v);
    }
    constexpr double margin = 0.0;
    r.cx = -minU + margin;
    r.cy = -minV + margin;
    r.width = (int)std::ceil(maxU - minU + 1.0 + 2 * margin);
    r.height = (int)std::ceil(maxV - minV + 1.0 + 2 * margin);
    if (r.width < 8 || r.height < 8)
        throw std::runtime_error("planarDeform: invalid rectified image size");
    return r;
}

/// 生成 remap 表：校正图像素 -> 原图像素。
void buildRectMaps(const Camera& cam, const Camera& rect, cv::Mat& mapX, cv::Mat& mapY)
{
    mapX.create(rect.height, rect.width, CV_32F);
    mapY.create(rect.height, rect.width, CV_32F);
    const double S = rect.sx;
    const double f = cam.focus;
    for (int v = 0; v < rect.height; ++v)
    {
        float* mx = mapX.ptr<float>(v);
        float* my = mapY.ptr<float>(v);
        for (int u = 0; u < rect.width; ++u)
        {
            const double x = (u - rect.cx) * S / f;
            const double y = (v - rect.cy) * S / f;
            const double s = 1.0 + cam.kappa * f * f * (x * x + y * y);
            mx[u] = (float)(cam.cx + f / cam.sx * x * s);
            my[u] = (float)(cam.cy + f / cam.sy * y * s);
        }
    }
}

cv::Mat rectifyImage(const cv::Mat& img, const Camera& cam, const Camera& rect)
{
    cv::Mat mapX, mapY;
    buildRectMaps(cam, rect, mapX, mapY);
    cv::Mat out;
    cv::remap(img, out, mapX, mapY, cv::INTER_LINEAR, cv::BORDER_REPLICATE);
    return out;
}

// ------------------------------------------------------------------ 小工具

cv::Mat toGray(const cv::Mat& img)
{
    if (img.channels() == 1)
        return img;
    cv::Mat g;
    cv::cvtColor(img, g, cv::COLOR_BGR2GRAY);
    return g;
}

double bilinear(const cv::Mat& f, double x, double y)
{
    const int w = f.cols, h = f.rows;
    if (x < 0 || y < 0 || x > w - 1 || y > h - 1)
        return 0.0;
    int x0 = (int)std::floor(x), y0 = (int)std::floor(y);
    int x1 = std::min(x0 + 1, w - 1), y1 = std::min(y0 + 1, h - 1);
    x0 = std::min(std::max(x0, 0), w - 1);
    y0 = std::min(std::max(y0, 0), h - 1);
    const double fx = x - x0, fy = y - y0;
    const double v00 = f.at<float>(y0, x0), v01 = f.at<float>(y0, x1);
    const double v10 = f.at<float>(y1, x0), v11 = f.at<float>(y1, x1);
    return (1 - fy) * ((1 - fx) * v00 + fx * v01) + fy * ((1 - fx) * v10 + fx * v11);
}

void sampleGrad(const cv::Mat& gx, const cv::Mat& gy, double x, double y, double& dx, double& dy)
{
    dx = bilinear(gx, x, y);
    dy = bilinear(gy, x, y);
}

/// 由初始各向异性匹配构造 homography（列优先坐标：x=col, y=row）。
cv::Matx33d affineHomography(const shapeMatch::Match& m)
{
    const double ca = std::cos(m.angle), sa = std::sin(m.angle);
    const double sr = m.scaleRow, sc = m.scaleCol;
    return cv::Matx33d(ca * sc, sa * sr, m.col,
                       -sa * sc, ca * sr, m.row,
                       0, 0, 1);
}

bool invert3x3(const cv::Matx33d& A, cv::Matx33d& Ai)
{
    const double d = cv::determinant(cv::Mat(A));
    if (std::fabs(d) < 1e-15)
        return false;
    Ai = A.inv();
    return true;
}

/// 把 (x,y) 经 H 投影；返回 w 是否为正。
bool projectH(const cv::Matx33d& H, double x, double y, double& u, double& v, double& w)
{
    w = H(2, 0) * x + H(2, 1) * y + H(2, 2);
    if (!std::isfinite(w) || std::fabs(w) < 1e-12)
        return false;
    u = (H(0, 0) * x + H(0, 1) * y + H(0, 2)) / w;
    v = (H(1, 0) * x + H(1, 1) * y + H(1, 2)) / w;
    return std::isfinite(u) && std::isfinite(v);
}

/// 模型点 (x,y) 处 H 的雅可比 J（2x2，d(u,v)/d(x,y)）。
cv::Matx22d jacobianH(const cv::Matx33d& H, double x, double y)
{
    const double w = H(2, 0) * x + H(2, 1) * y + H(2, 2);
    const double wx = H(2, 0), wy = H(2, 1);
    const double X = H(0, 0) * x + H(0, 1) * y + H(0, 2);
    const double Y = H(1, 0) * x + H(1, 1) * y + H(1, 2);
    const double iw2 = 1.0 / (w * w);
    return cv::Matx22d((H(0, 0) * w - X * wx) * iw2, (H(0, 1) * w - X * wy) * iw2,
                       (H(1, 0) * w - Y * wx) * iw2, (H(1, 1) * w - Y * wy) * iw2);
}

/// 法向变换 A^{-T}（A 为 2x2）。模型梯度方向是边缘法向。
cv::Vec2d normalTransform(const cv::Matx22d& J, const cv::Vec2d& g)
{
    const double det = J(0, 0) * J(1, 1) - J(0, 1) * J(1, 0);
    if (std::fabs(det) < 1e-15)
        return {0, 0};
    // A^{-T} = [[d, -b],[-c, a]] / det  （A = [[a,b],[c,d]]）
    cv::Vec2d n((J(1, 1) * g[0] - J(1, 0) * g[1]) / det,
                (-J(0, 1) * g[0] + J(0, 0) * g[1]) / det);
    const double len = std::sqrt(n[0] * n[0] + n[1] * n[1]);
    if (len > 1e-12)
        n *= 1.0 / len;
    return n;
}

// ------------------------------------------------------------------ 打分

enum class Metric { Signed, Global, Local };

Metric parseMetric(const std::string& m)
{
    if (m == "ignore_global_polarity")
        return Metric::Global;
    if (m == "ignore_local_polarity" || m == "ignore_color_polarity" ||
        m == "ignore_part_polarity")
        return Metric::Local;
    return Metric::Signed;
}

struct ScoreResult
{
    double score = 0;
    int used = 0;
};

ScoreResult scoreHomography(const Model& model, const cv::Mat& gx, const cv::Mat& gy,
                            const cv::Matx33d& H, Metric metric, double minMag,
                            int level = 0)
{
    if (level < 0 || level >= (int)model.shape.levels.size())
        return {};
    const auto& pts = model.shape.levels[level].points;
    if (pts.empty())
        return {};
    const int w = gx.cols, h = gx.rows;
    double sum = 0;
    int used = 0;
    for (const auto& p : pts)
    {
        double u, v, wq;
        if (!projectH(H, p.col, p.row, u, v, wq) || wq <= 0)
            continue;
        if (u < 1 || v < 1 || u > w - 2 || v > h - 2)
            continue;
        double ix, iy;
        sampleGrad(gx, gy, u, v, ix, iy);
        const double mag = std::sqrt(ix * ix + iy * iy);
        if (mag < minMag)
            continue;
        const cv::Matx22d J = jacobianH(H, p.col, p.row);
        const cv::Vec2d n = normalTransform(J, cv::Vec2d(p.dCol, p.dRow));
        const double c = (ix * n[0] + iy * n[1]) / mag;
        if (metric == Metric::Local)
            sum += std::fabs(c);
        else
            sum += c;
        ++used;
    }
    ScoreResult r;
    r.used = used;
    const double n = (double)pts.size();
    if (metric == Metric::Global)
        r.score = std::fabs(sum) / n;
    else if (metric == Metric::Local)
        r.score = sum / n;
    else
        r.score = sum / n; // Signed: 负贡献已计入，再钳制到 0
    if (r.score < 0)
        r.score = 0;
    if (r.score > 1)
        r.score = 1;
    return r;
}

// ------------------------------------------------------------------ 建模

struct TemplatePrep
{
    cv::Mat img;
    cv::Mat mask;
    Camera camRect;
    Pose modelPose;
    cv::Matx33d H_metric2pixOld; // 绝对（未去原点）校正像素
    bool rectified = false;
    double originRow = 0, originCol = 0;
};

cv::Mat makeMask(const cv::Mat& templ, const CreateParams& p)
{
    cv::Mat mask;
    if (!p.mask.empty())
    {
        mask = p.mask;
        if (mask.channels() > 1)
            mask = toGray(mask);
    }
    else if (p.roi.width > 0 && p.roi.height > 0)
    {
        mask = cv::Mat::zeros(templ.size(), CV_8U);
        cv::rectangle(mask, p.roi, cv::Scalar(255), cv::FILLED);
    }
    else
    {
        mask = cv::Mat(templ.size(), CV_8U, cv::Scalar(255));
    }
    if (mask.size() != templ.size())
        cv::resize(mask, mask, templ.size(), 0, 0, cv::INTER_NEAREST);
    return mask;
}

TemplatePrep prepareTemplate(const cv::Mat& templIn, const CreateParams& params,
                             const Camera& camRect, bool calibrated)
{
    TemplatePrep prep;
    cv::Mat gray = toGray(templIn);
    cv::Mat mask = makeMask(gray, params);
    if (!calibrated)
    {
        prep.img = gray;
        prep.mask = mask;
        prep.originRow = 0;
        prep.originCol = 0;
        return prep;
    }

    // 标定：校正到无畸变网格（Sx=Sy）。
    prep.rectified = true;
    prep.camRect = camRect;
    prep.img = rectifyImage(gray, params.cam, camRect);
    cv::Mat mmask;
    cv::Mat mapX, mapY;
    buildRectMaps(params.cam, camRect, mapX, mapY);
    cv::remap(mask, mmask, mapX, mapY, cv::INTER_NEAREST, cv::BORDER_CONSTANT, cv::Scalar(0));
    prep.mask = mmask;
    if (debugEnabled())
    {
        const int fg = cv::countNonZero(mmask);
        std::fprintf(stderr,
                     "[pdm] rect cam f=%.6g k=%.6g sx=%.6g sy=%.6g cx=%.3f cy=%.3f %dx%d, "
                     "mask fg=%d\n",
                     camRect.focus, camRect.kappa, camRect.sx, camRect.sy, camRect.cx,
                     camRect.cy, camRect.width, camRect.height, fg);
    }

    // 模型原点 = 校正后掩膜的质心（HALCON 的域质心）。
    double s = 0, sr = 0, sc = 0;
    for (int y = 0; y < mmask.rows; ++y)
    {
        const uchar* q = mmask.ptr<uchar>(y);
        for (int x = 0; x < mmask.cols; ++x)
            if (q[x])
            {
                s += 1;
                sr += y;
                sc += x;
            }
    }
    if (s < 1)
        throw std::runtime_error("planarDeform: empty calibrated template mask");
    prep.originRow = sr / s;
    prep.originCol = sc / s;

    // 射线与参考位姿平面求交，得到模型位姿。
    const Pose& ref = params.referencePose;
    const cv::Matx33d R = ref.Rotation();
    const cv::Vec3d tref = ref.Translation();
    const cv::Vec3d n(R(0, 2), R(1, 2), R(2, 2)); // 平面法向 = 参考系 z 轴
    const cv::Vec2d xy = pixelToNormalized(camRect, prep.originCol, prep.originRow);
    cv::Vec3d d(xy[0], xy[1], 1.0);
    const double nd = n.dot(d);
    const double nt = n.dot(tref);
    if (std::fabs(nd) < 1e-12)
        throw std::runtime_error("planarDeform: reference plane is parallel to the view ray");
    const double t = nt / nd;
    if (t <= 0)
        throw std::runtime_error("planarDeform: reference plane is behind the camera");
    const cv::Vec3d X0 = d * t;
    prep.modelPose = Pose::FromRotationTranslation(R, X0);

    // H_metric2pix：模型平面 (x,y) -> 绝对校正像素
    cv::Matx33d K = cameraMatrix(camRect);
    cv::Matx33d P(R(0, 0), R(0, 1), X0[0],
                  R(1, 0), R(1, 1), X0[1],
                  R(2, 0), R(2, 1), X0[2]);
    prep.H_metric2pixOld = K * P;
    return prep;
}

Model buildModel(const cv::Mat& templ, const CreateParams& params, bool calibrated)
{
    Model model;
    model.calibrated = calibrated;
    model.referencePose = params.referencePose;
    model.cam = params.cam;
    Camera camRect = calibrated ? makeRectCamera(params.cam) : Camera{};
    TemplatePrep prep = prepareTemplate(templ, params, camRect, calibrated);
    model.camRect = prep.camRect;
    model.templateImage = prep.img;
    model.templateMask = prep.mask;

    // 金字塔层数自动值：mask 在高层可能被降采样成空，shapeMatch 会在
    // TemplateMask::resized 里抛异常。这里按 HALCON 的规则先估算可用层数：
    // 每层掩膜仍需保留足够的像素（>=8），且不超过 log2(最大边)-2。
    int numLevels = params.numLevels;
    {
        int maskLevels = 1;
        for (int l = 1; l <= 12; ++l)
        {
            const int w2 = std::max(1, (prep.img.cols + (1 << l) - 1) >> l);
            const int h2 = std::max(1, (prep.img.rows + (1 << l) - 1) >> l);
            cv::Mat mm;
            cv::resize(prep.mask, mm, cv::Size(w2, h2), 0, 0, cv::INTER_NEAREST);
            if (cv::countNonZero(mm) < 8)
                break;
            maskLevels = l + 1;
        }
        // HALCON 的自动层数由 ROI 结构尺寸决定（实测车门 ROI 122x283 -> 4 层）。
        // 用掩膜包围盒的较短边：floor(log2(minExtent)) - 2。
        int minR = 1 << 30, maxR = -1, minC = 1 << 30, maxC = -1;
        for (int y = 0; y < prep.mask.rows; ++y)
        {
            const uchar* q = prep.mask.ptr<uchar>(y);
            for (int x = 0; x < prep.mask.cols; ++x)
                if (q[x])
                {
                    minR = std::min(minR, y);
                    maxR = std::max(maxR, y);
                    minC = std::min(minC, x);
                    maxC = std::max(maxC, x);
                }
        }
        const double minExtent = (maxR >= minR) ? (double)std::min(maxR - minR + 1, maxC - minC + 1) : 1.0;
        const int maxBySize = std::max(1, (int)std::floor(std::log2(minExtent)) - 2);
        const int safeLevels = std::min(maskLevels, maxBySize);
        if (numLevels <= 0)
            numLevels = safeLevels;
        else
            numLevels = std::min(numLevels, safeLevels);
    }
    shapeMatch::CreateParams cp;
    cp.numLevels = numLevels;
    cp.angleStart = 0.0;
    cp.angleExtent = 2 * kPi; // HALCON 平面模型实际总是全圆离散
    cp.angleStep = params.angleStep;
    cp.scaleRowMin = params.scaleRMin;
    cp.scaleRowMax = params.scaleRMax;
    cp.scaleRowStep = params.scaleRStep;
    cp.scaleColMin = params.scaleCMin;
    cp.scaleColMax = params.scaleCMax;
    cp.scaleColStep = params.scaleCStep;
    cp.optimization = params.optimization;
    cp.metric = params.metric;
    cp.contrastLow = params.contrastLow;
    cp.contrastHigh = params.contrastHigh;
    // planarDeform 的历史约定是 0 = auto；shapeMatch 现在用 <0 = auto，
    // 这里保持前者的外部行为不变。
    cp.minContrast = (params.minContrast <= 0) ? -1.0 : params.minContrast;
    cp.mask = prep.mask;
    model.shape = shapeMatch::CreateAnisoShapeModel(prep.img, cp);

    // 模型原点平移到域质心（HALCON 语义）。
    double s = 0, sr = 0, sc = 0;
    for (int y = 0; y < prep.mask.rows; ++y)
    {
        const uchar* q = prep.mask.ptr<uchar>(y);
        for (int x = 0; x < prep.mask.cols; ++x)
            if (q[x])
            {
                s += 1;
                sr += y;
                sc += x;
            }
    }
    if (s < 1)
        throw std::runtime_error("planarDeform: empty template mask");
    const double cRow = sr / s, cCol = sc / s;
    const double dRow = cRow - model.shape.originRow;
    const double dCol = cCol - model.shape.originCol;
    // 注意：shapeMatch 的每一层点坐标是该层像素单位（原图 / 2^l），
    // 所以原点平移量要按层缩放。
    for (size_t l = 0; l < model.shape.levels.size(); ++l)
    {
        const double sc = 1.0 / (double)(1 << l);
        for (auto& p : model.shape.levels[l].points)
        {
            p.row -= (float)(dRow * sc);
            p.col -= (float)(dCol * sc);
        }
    }
    model.shape.originRow = cRow;
    model.shape.originCol = cCol;
    model.originRow = cRow;
    model.originCol = cCol;

    if (calibrated)
    {
        model.modelPose = prep.modelPose;
        // 绝对像素 -> 以模型原点为原点的像素
        cv::Matx33d T(1, 0, -cCol, 0, 1, -cRow, 0, 0, 1);
        model.H_metric2pix = T * prep.H_metric2pixOld;
        invert3x3(model.H_metric2pix, model.H_pix2metric);
    }
    model.valid = true;
    if (debugEnabled())
    {
        std::fprintf(stderr, "[pdm] model levels=%zu origin=(%.2f,%.2f) "
                             "angleStep=%.5f scaleStep=%.5f anisoStep=%.5f "
                             "contrast=%.2f minContrast=%.2f pts:",
                     model.shape.levels.size(), model.originRow, model.originCol,
                     model.shape.angleStep, model.shape.scaleStep, model.shape.anisoStep,
                     model.shape.contrastLowUsed, model.shape.minContrastUsed);
        for (const auto& lv : model.shape.levels)
            std::fprintf(stderr, " %zu", lv.points.size());
        std::fprintf(stderr, "\n");
    }
    return model;
}

// ------------------------------------------------------------------ 边缘场

struct EdgeField
{
    cv::Mat gx, gy;
    int w = 0, h = 0;

    void build(const cv::Mat& img)
    {
        cv::Mat gray = toGray(img);
        cv::Mat blur;
        cv::GaussianBlur(gray, blur, cv::Size(0, 0), 0.9);
        cv::Sobel(blur, gx, CV_32F, 1, 0, 3);
        cv::Sobel(blur, gy, CV_32F, 0, 1, 3);
        w = gx.cols;
        h = gx.rows;
    }
    void sample(double x, double y, double& ix, double& iy) const
    {
        ix = bilinear(gx, x, y);
        iy = bilinear(gy, x, y);
    }
};

// ------------------------------------------------------------------ 透视细化

struct Corr
{
    double px, py;      // 模型点
    double qx, qy;      // 当前投影
    double nx, ny;      // 图像法向
    double t;           // 沿法向的残差
    double w;           // 权重
    int pi = -1;        // 模型点索引（用于分块）
};

// 8 参数左乘增量：H <- (I + Delta) H。
// 采用列均衡（Jacobi/列范数归一化）+ Tikhonov 阻尼：不同量纲（平移 px、
// 仿射无量纲、透视 1/px）的列先各自归一化到单位对角，再用很小的 λ 抑制
// 真正退化的方向。否则仿射列（~300 px 量级）会把对角均值抬高，透视列被
// 误当成弱方向而过度阻尼。
bool solveDelta(const std::vector<Corr>& cs, cv::Vec<double, 8>& delta,
                cv::Mat* normalOut, double lambda, double colScale[8] = nullptr)
{
    cv::Mat AtA = cv::Mat::zeros(8, 8, CV_64F);
    cv::Mat Atb = cv::Mat::zeros(8, 1, CV_64F);
    for (const auto& c : cs)
    {
        const double nx = c.nx, ny = c.ny, w = c.w;
        const double nq = nx * c.qx + ny * c.qy;
        double a[8] = {nx * c.qx, nx * c.qy, nx,
                       ny * c.qx, ny * c.qy, ny,
                       -nq * c.qx, -nq * c.qy};
        for (int i = 0; i < 8; ++i)
        {
            for (int j = 0; j < 8; ++j)
                AtA.at<double>(i, j) += w * a[i] * a[j];
            Atb.at<double>(i) += w * a[i] * c.t;
        }
    }
    double sc[8];
    for (int i = 0; i < 8; ++i)
    {
        const double d = AtA.at<double>(i, i);
        sc[i] = (d > 1e-12) ? 1.0 / std::sqrt(d) : 1.0;
    }
    cv::Mat As = cv::Mat::zeros(8, 8, CV_64F);
    cv::Mat bs = cv::Mat::zeros(8, 1, CV_64F);
    for (int i = 0; i < 8; ++i)
    {
        for (int j = 0; j < 8; ++j)
            As.at<double>(i, j) = AtA.at<double>(i, j) * sc[i] * sc[j];
        bs.at<double>(i) = Atb.at<double>(i) * sc[i];
        As.at<double>(i, i) += lambda;
    }
    if (normalOut)
        *normalOut = As.clone();
    if (colScale)
        for (int i = 0; i < 8; ++i)
            colScale[i] = sc[i];
    cv::Mat y;
    if (!cv::solve(As, bs, y, cv::DECOMP_SVD))
        return false;
    for (int i = 0; i < 8; ++i)
    {
        delta[i] = y.at<double>(i) * sc[i];
        if (!std::isfinite(delta[i]))
            return false;
    }
    return true;
}

// ---------------------------------------------------------------- 分块约束
//
// 边缘点的法向约束存在孔径问题：一条直线段只能约束法向平移，直接用
// 逐点方程估 8 自由度 homography 时透视分量几乎不可观（实测条件数 1e14），
// 微小的边缘定位噪声会被放大成错误的比例/透视。
//
// HALCON 的 deformable 模型显式把模型拆成若干 "part"，每个 part 的边缘
// 方向分布足够丰富，可以先独立估计该 part 的 2D 位移，再把各 part 的
// 位移作为点约束来解 homography。这样方程的条件数由 part 的分布决定。
struct ModelParts
{
    std::vector<int> pointPart;      // 每个 level-0 点所属 part（-1 = 未分配）
    std::vector<cv::Vec2d> centroid; // part 质心（模型坐标）
    int n = 0;
};

ModelParts buildModelParts(const Model& model)
{
    ModelParts mp;
    const auto& pts = model.shape.levels[0].points;
    mp.pointPart.assign(pts.size(), -1);
    if (pts.empty())
        return mp;
    double minC = 1e30, maxC = -1e30, minR = 1e30, maxR = -1e30;
    for (const auto& p : pts)
    {
        minC = std::min(minC, (double)p.col);
        maxC = std::max(maxC, (double)p.col);
        minR = std::min(minR, (double)p.row);
        maxR = std::max(maxR, (double)p.row);
    }
    const double extent = std::max(maxC - minC, maxR - minR);
    // HALCON 的内部模型是 ~80 个 part、平均 ~10 点（get_deformable_model_params
    // 的 clu_n_0/clu_r_0/clu_c_0 实测）。用更细的空间网格可近似该粒度；
    // PDM_PART_DIV / PDM_PART_MIN 仅用于实验对比。
    double div = 6.0;
    int minPts = 12;
    if (const char* e = std::getenv("PDM_PART_DIV"))
        div = std::atof(e);
    if (const char* e = std::getenv("PDM_PART_MIN"))
        minPts = std::atoi(e);
    const double cell = std::max(12.0, extent / std::max(1.0, div));
    std::map<std::pair<int, int>, std::vector<int>> cells;
    for (size_t i = 0; i < pts.size(); ++i)
    {
        const int ix = (int)std::floor((pts[i].col - minC) / cell);
        const int iy = (int)std::floor((pts[i].row - minR) / cell);
        cells[{ix, iy}].push_back((int)i);
    }
    for (auto& kv : cells)
    {
        if ((int)kv.second.size() < minPts)
            continue;
        cv::Vec2d c(0, 0);
        for (int idx : kv.second)
        {
            c[0] += pts[idx].col;
            c[1] += pts[idx].row;
            mp.pointPart[idx] = mp.n;
        }
        c *= 1.0 / kv.second.size();
        mp.centroid.push_back(c);
        ++mp.n;
    }
    if (std::getenv("PDM_PART_INFO"))
    {
        static bool printed = false;
        if (!printed)
        {
            printed = true;
            int assigned = 0;
            for (int v : mp.pointPart)
                if (v >= 0)
                    ++assigned;
            std::fprintf(stderr,
                         "[pdm] parts=%d assigned=%d/%zu mean=%.1f (div=%.1f min=%d)\n",
                         mp.n, assigned, pts.size(),
                         mp.n ? (double)assigned / mp.n : 0.0, div, minPts);
        }
    }
    return mp;
}

/// 分块版 Gauss-Newton：每个 part 先解 2D 位移，再用 part 的信息矩阵
/// A_i = Σ w·n·nᵀ 把该位移作为（可能欠约束的）点约束参与 8 参数解。
bool solveDeltaParts(const std::vector<Corr>& cs, const ModelParts& parts,
                     cv::Vec<double, 8>& delta, cv::Mat* normalOut, double lambda,
                     double colScale[8] = nullptr)
{
    if (parts.n < 4)
        return solveDelta(cs, delta, normalOut, lambda, colScale);
    struct Acc
    {
        double axx = 0, axy = 0, ayy = 0, bx = 0, by = 0;
        double wsum = 0;
        cv::Vec2d qsum{0, 0};
        int n = 0;
    };
    std::vector<Acc> acc(parts.n);
    for (const auto& c : cs)
    {
        if (c.pi < 0 || c.pi >= (int)parts.pointPart.size())
            continue;
        const int p = parts.pointPart[c.pi];
        if (p < 0)
            continue;
        Acc& a = acc[p];
        const double nx = c.nx, ny = c.ny, w = c.w;
        a.axx += w * nx * nx;
        a.axy += w * nx * ny;
        a.ayy += w * ny * ny;
        a.bx += w * nx * c.t;
        a.by += w * ny * c.t;
        a.wsum += w;
        a.qsum[0] += w * c.qx;
        a.qsum[1] += w * c.qy;
        ++a.n;
    }

    cv::Mat AtA = cv::Mat::zeros(8, 8, CV_64F);
    cv::Mat Atb = cv::Mat::zeros(8, 1, CV_64F);
    for (int p = 0; p < parts.n; ++p)
    {
        Acc& a = acc[p];
        if (a.n < 4 || a.wsum <= 0)
            continue;
        const double tr = a.axx + a.ayy;
        if (tr < 1e-12)
            continue;
        const double eps = 1e-3 * tr;
        cv::Matx22d Ai(a.axx + eps, a.axy, a.axy, a.ayy + eps);
        cv::Matx22d Ainv = Ai.inv();
        const cv::Vec2d d(Ainv(0, 0) * a.bx + Ainv(0, 1) * a.by,
                          Ainv(1, 0) * a.bx + Ainv(1, 1) * a.by);
        const cv::Vec2d u = a.qsum / a.wsum;
        const double Jx[8] = {u[0], u[1], 1, 0, 0, 0, -u[0] * u[0], -u[0] * u[1]};
        const double Jy[8] = {0, 0, 0, u[0], u[1], 1, -u[0] * u[1], -u[1] * u[1]};
        for (int i = 0; i < 8; ++i)
        {
            for (int j = 0; j < 8; ++j)
            {
                AtA.at<double>(i, j) += Jx[i] * a.axx * Jx[j] + Jx[i] * a.axy * Jy[j] +
                                        Jy[i] * a.axy * Jx[j] + Jy[i] * a.ayy * Jy[j];
            }
            Atb.at<double>(i) += Jx[i] * (a.axx * d[0] + a.axy * d[1]) +
                                 Jy[i] * (a.axy * d[0] + a.ayy * d[1]);
        }
    }
    double sc[8];
    for (int i = 0; i < 8; ++i)
    {
        const double d = AtA.at<double>(i, i);
        sc[i] = (d > 1e-12) ? 1.0 / std::sqrt(d) : 1.0;
    }
    cv::Mat As = cv::Mat::zeros(8, 8, CV_64F);
    cv::Mat bs = cv::Mat::zeros(8, 1, CV_64F);
    for (int i = 0; i < 8; ++i)
    {
        for (int j = 0; j < 8; ++j)
            As.at<double>(i, j) = AtA.at<double>(i, j) * sc[i] * sc[j];
        bs.at<double>(i) = Atb.at<double>(i) * sc[i];
        As.at<double>(i, i) += lambda;
    }
    if (normalOut)
        *normalOut = As.clone();
    if (colScale)
        for (int i = 0; i < 8; ++i)
            colScale[i] = sc[i];
    cv::Mat y;
    if (!cv::solve(As, bs, y, cv::DECOMP_SVD))
        return false;
    for (int i = 0; i < 8; ++i)
    {
        delta[i] = y.at<double>(i) * sc[i];
        if (!std::isfinite(delta[i]))
            return false;
    }
    return true;
}

bool stepReasonable(const std::vector<Corr>& cs, const cv::Matx33d& H, const cv::Vec<double, 8>& d,
                    double scale, const cv::Size& sz)
{
    cv::Matx33d D(1 + d[0] * scale, d[1] * scale, d[2] * scale,
                  d[3] * scale, 1 + d[4] * scale, d[5] * scale,
                  d[6] * scale, d[7] * scale, 1);
    cv::Matx33d Hn = D * H;
    int ok = 0, bad = 0;
    for (const auto& c : cs)
    {
        double u, v, w;
        if (!projectH(Hn, c.px, c.py, u, v, w) || w <= 0)
        {
            ++bad;
            continue;
        }
        if (u < -4 * sz.width || v < -4 * sz.height || u > 5 * sz.width || v > 5 * sz.height)
            ++bad;
        else
            ++ok;
    }
    return bad <= std::max(2, (int)cs.size() / 10) && ok > 0;
}

struct RefineResult
{
    bool ok = false;
    double rms = 1e30;
    double sigma = 0;
    cv::Mat AtA;        // 加权法方程（用于协方差）
    int n = 0;
};

/// 在 H 下采集所有模型点的边缘对应（沿法向亚像素峰值）。
/// 代价 = 平均 |t| + 未匹配点惩罚，用于选择最优 H。
/// 点级 OpenMP 并行（每个点独立搜索，结果按线程局部合并，保持确定性）。
double collectCorrespondences(const Model& model, const EdgeField& field,
                              const cv::Matx33d& H, Metric metric, double minMag,
                              double R, std::vector<Corr>& cs)
{
    const auto& pts = model.shape.levels[0].points;
    cs.clear();
    cs.reserve(pts.size());
    const double step = 0.25;
    const int maxS = 128;
    const double cosThresh = (metric == Metric::Signed) ? 0.30 : 0.20;

    auto pointCorr = [&](size_t pi, Corr& out) -> bool {
        const auto& p = pts[pi];
        double u, v, w;
        if (!projectH(H, p.col, p.row, u, v, w) || w <= 0)
            return false;
        if (u < 1 || v < 1 || u > field.w - 2 || v > field.h - 2)
            return false;
        const cv::Matx22d J = jacobianH(H, p.col, p.row);
        const cv::Vec2d n = normalTransform(J, cv::Vec2d(p.dCol, p.dRow));
        if (n[0] == 0 && n[1] == 0)
            return false;
        std::array<double, 128> vals{};
        std::array<double, 128> ts{};
        int ns = 0;
        double bestVal = -1e30;
        int bestIdx = -1;
        for (double t = -R; t <= R + 1e-9 && ns < maxS; t += step)
        {
            const double x = u + t * n[0];
            const double y = v + t * n[1];
            if (x < 1 || y < 1 || x > field.w - 2 || y > field.h - 2)
            {
                ++ns;
                vals[ns - 1] = -1e30;
                ts[ns - 1] = t;
                continue;
            }
            double ix, iy;
            field.sample(x, y, ix, iy);
            const double mag = std::sqrt(ix * ix + iy * iy);
            double s = ix * n[0] + iy * n[1];
            double val = -1e30;
            if (mag >= minMag)
            {
                if (metric == Metric::Signed)
                {
                    if (s >= cosThresh * mag)
                        val = s;
                }
                else
                {
                    if (std::fabs(s) >= cosThresh * mag)
                        val = std::fabs(s);
                }
            }
            vals[ns] = val;
            ts[ns] = t;
            ++ns;
            if (val > bestVal)
            {
                bestVal = val;
                bestIdx = ns - 1;
            }
        }
        if (bestIdx < 0 || bestVal < 0)
            return false;
        double t = ts[bestIdx];
        if (bestIdx > 0 && bestIdx + 1 < ns &&
            vals[bestIdx - 1] > -1e29 && vals[bestIdx + 1] > -1e29)
        {
            const double denom = vals[bestIdx - 1] - 2 * bestVal + vals[bestIdx + 1];
            if (denom < -1e-9)
            {
                double dt = 0.5 * (vals[bestIdx - 1] - vals[bestIdx + 1]) / denom * step;
                dt = std::max(-step, std::min(step, dt));
                t = ts[bestIdx] + dt;
            }
        }
        double ix, iy;
        const double x = u + t * n[0];
        const double y = v + t * n[1];
        if (x < 1 || y < 1 || x > field.w - 2 || y > field.h - 2)
            return false;
        field.sample(x, y, ix, iy);
        const double mag = std::sqrt(ix * ix + iy * iy);
        double s = ix * n[0] + iy * n[1];
        if (metric != Metric::Signed)
            s = std::fabs(s);
        if (mag < minMag || s < cosThresh * mag)
            return false;
        const double c = s / mag;
        double wgt = std::min(mag, 400.0) * c * c;
        wgt = std::sqrt(std::max(wgt, 1e-6));
        // 点到线残差：找到的边界点 q = p + t·n 处的图像边缘法向为
        // m = g/|g|。真正的最小化目标是“投影点到图像边缘局部直线”的
        // 垂直距离，即 (q-p)·m = t·(n·m)，约束方向也用 m（IPAbstand_pl）。
        // 图像法向与模型法向夹角过大（弱边/噪声）时回退到沿 n 的残差。
        double mx = ix / mag, my = iy / mag;
        if (metric == Metric::Signed && s < 0)
        {
            mx = -mx;
            my = -my;
        }
        static const bool p2lOn = std::getenv("PDM_NO_P2L") == nullptr;
        const double nDotM = p2lOn ? (n[0] * mx + n[1] * my) : 0.0;
        if (std::fabs(nDotM) >= cosThresh)
            out = Corr{p.col, p.row, u, v, mx, my, t * nDotM, wgt, (int)pi};
        else
            out = Corr{p.col, p.row, u, v, n[0], n[1], t, wgt, (int)pi};
        return true;
    };

    const int npoints = (int)pts.size();
#ifdef _OPENMP
    int nth = std::max(1, std::min(omp_get_max_threads(), npoints / 64));
#else
    int nth = 1;
#endif
    std::vector<std::vector<Corr>> tls(nth);
    std::vector<double> tSum(nth, 0.0);
    std::vector<int> tMatch(nth, 0);
#ifdef _OPENMP
#pragma omp parallel for schedule(static) num_threads(nth) if (nth > 1)
#endif
    for (int i = 0; i < npoints; ++i)
    {
        Corr c;
        if (!pointCorr((size_t)i, c))
            continue;
#ifdef _OPENMP
        const int tid = omp_get_thread_num();
#else
        const int tid = 0;
#endif
        tls[tid].push_back(c);
        tSum[tid] += std::fabs(c.t);
        ++tMatch[tid];
    }
    double sumAbsT = 0;
    int matched = 0;
    for (int t = 0; t < nth; ++t)
    {
        cs.insert(cs.end(), tls[t].begin(), tls[t].end());
        sumAbsT += tSum[t];
        matched += tMatch[t];
    }
    const double N = (double)pts.size();
    if (matched < 12)
        return 1e30;
    return sumAbsT / matched + 1.0 * (1.0 - (double)matched / N);
}

/// 对给定 homography 做迭代：找图像边缘对应 -> 点到线最小二乘 -> 更新 H。
RefineResult refineHomography(const Model& model, const EdgeField& field,
                              const cv::Mat& img, cv::Matx33d& H,
                              Metric metric, double minMag, int maxIter = 6,
                              const double* radiiOverride = nullptr,
                              int radiiCount = 0)
{
    RefineResult res;
    const auto& pts = model.shape.levels[0].points;
    if (pts.empty())
        return res;
    const ModelParts parts = buildModelParts(model);
    // 法向搜索半径序列；PDM_REFINE_R 可覆盖（实验大搜索窗的迁移能力）。
    static const std::vector<double> defaultRadii = []() {
        std::vector<double> r{4.0, 3.0, 2.2, 1.6, 1.2, 1.0};
        if (const char* e = std::getenv("PDM_REFINE_R"))
        {
            std::vector<double> v;
            std::string s(e);
            size_t pos = 0;
            while (pos < s.size())
            {
                const size_t q = s.find(',', pos);
                const std::string tok = s.substr(pos, q == std::string::npos ? std::string::npos : q - pos);
                if (!tok.empty())
                    v.push_back(std::atof(tok.c_str()));
                if (q == std::string::npos)
                    break;
                pos = q + 1;
            }
            if (!v.empty())
                r.swap(v);
        }
        return r;
    }();
    const std::vector<double> radii =
        (radiiOverride && radiiCount > 0)
            ? std::vector<double>(radiiOverride, radiiOverride + radiiCount)
            : defaultRadii;
    maxIter = std::min(maxIter, (int)radii.size());
    cv::Matx33d bestH = H;
    double bestCost = 1e30, bestRms = 1e30;
    cv::Mat bestAtA;
    int bestN = 0;
    double lambda = 1e-2;
    double prevCost = 1e30;

    std::vector<Corr> cs;
    for (int iter = 0; iter < maxIter; ++iter)
    {
        const double R = radii[std::min<size_t>((size_t)iter, radii.size() - 1)];
        const double cost = collectCorrespondences(model, field, H, metric, minMag, R, cs);
        if (cs.empty())
            break;
        double rms2 = 0;
        for (const auto& c : cs)
            rms2 += c.w * c.t * c.t;
        const double rms = std::sqrt(rms2 / cs.size());
        if (debugEnabled())
            std::fprintf(stderr,
                         "[pdm]  iter%d R=%.1f n=%zu cost=%.3f rms=%.3f H=[%.6f %.6f %.3f; %.6f %.6f %.3f]\n",
                         iter, R, cs.size(), cost, rms, H(0, 0), H(0, 1), H(0, 2),
                         H(1, 0), H(1, 1), H(1, 2));
        if (cost < bestCost)
        {
            bestCost = cost;
            bestH = H;
            bestN = (int)cs.size();
            bestRms = rms;
            cv::Vec<double, 8> dummy;
            solveDeltaParts(cs, parts, dummy, &bestAtA, lambda);
        }
        // 残差已足够小：停止，避免弱约束方向上的无意义漂移。
        if (cost < 0.10 && iter >= 1)
            break;
        if (iter == maxIter - 1)
            break;
        // LM 阻尼调整：上一步使代价上升则加大阻尼。
        if (cost > prevCost * 1.05)
            lambda = std::min(1e2, lambda * 8.0);
        else
            lambda = std::max(1e-5, lambda * 0.5);
        prevCost = cost;
        cv::Vec<double, 8> d;
        if (!solveDeltaParts(cs, parts, d, nullptr, lambda))
            break;
        if (debugEnabled())
            std::fprintf(stderr,
                         "[pdm]   delta=[%.3g %.3g %.3g %.3g %.3g %.3g %.3g %.3g] lam=%.2g\n",
                         d[0], d[1], d[2], d[3], d[4], d[5], d[6], d[7], lambda);
        double stepScale = 1.0;
        bool applied = false;
        for (int tryIdx = 0; tryIdx < 5; ++tryIdx)
        {
            if (stepReasonable(cs, H, d, stepScale, field.gx.size()))
            {
                cv::Matx33d D(1 + d[0] * stepScale, d[1] * stepScale, d[2] * stepScale,
                              d[3] * stepScale, 1 + d[4] * stepScale, d[5] * stepScale,
                              d[6] * stepScale, d[7] * stepScale, 1);
                cv::Matx33d Hn = D * H;
                bool finite = true;
                for (int rI = 0; rI < 3 && finite; ++rI)
                    for (int cI = 0; cI < 3; ++cI)
                        if (!std::isfinite(Hn(rI, cI)))
                        {
                            finite = false;
                            break;
                        }
                if (!finite)
                    break;
                H = Hn;
                applied = true;
                break;
            }
            stepScale *= 0.5;
        }
        if (!applied)
            break;
    }
    // 用最终 H 再采集一次，确认 AtA/点数与最终结果一致（协方差用）
    {
        std::vector<Corr> csF;
        const double cost = collectCorrespondences(model, field, H, metric, minMag, 1.5, csF);
        if (cost < bestCost && !csF.empty())
        {
            bestH = H;
            bestN = (int)csF.size();
            double rms2 = 0;
            for (const auto& c : csF)
                rms2 += c.w * c.t * c.t;
            bestRms = std::sqrt(rms2 / csF.size());
            cv::Vec<double, 8> dummy;
            solveDeltaParts(csF, parts, dummy, &bestAtA, 1e-5);
        }
    }
    H = bestH;
    res.ok = bestN >= 12;
    res.rms = bestRms;
    res.sigma = bestRms;
    res.AtA = bestAtA;
    res.n = bestN;
    return res;
}

// ------------------------------------------------------------------ part 级粗搜索
//
// HALCON 的模型由 ~80 个 part（每个约 10 个边缘点）组成，查找时每个 part
// 先在预测位置附近独立匹配，再由 part 位移估计附加投影变换。逐点法向细化
// 的搜索窗只有 ±4 px（还要逐轮收窄），从基础候选出发无法迁移到强透视解：
// 实测车门硬样本 HALCON 解相对我们的解，part 质心位移中位 5–15 px、
// 最大 28 px。这里显式做 part 级 2D 位移搜索：
//   1) 每个 part 在 ±W 内网格搜索 2D 位移，用 part 内所有点的边缘对齐打分；
//      分数平台（沿轮廓切向）用"最小位移"打破，避免切向自由漂移；
//   2) 以 part 内所有点的（当前投影, 投影+位移）为对应，鲁棒加权 DLT 拟合
//      图像空间 homography 增量 G，H <- G·H；
//   3) 全局分数提高才接受，随后仍交给逐点细化作最终收敛。
// 用 PDM_PC=1 启用，PDM_PC_W / PDM_PC_ITERS / PDM_PC_CELL / PDM_PC_MIN /
// PDM_PC_TH 调整。

struct CoarsePart
{
    std::vector<int> idx;
    cv::Vec2d center{0, 0};
};

std::vector<CoarsePart> buildCoarseParts(const Model& model, int level = 0,
                                         double cellOverride = 0.0,
                                         int minPtsOverride = 0)
{
    double cell = 12.0;
    int minPts = 5;
    if (const char* e = std::getenv("PDM_PC_CELL"))
        cell = std::max(4.0, std::atof(e));
    if (const char* e = std::getenv("PDM_PC_MIN"))
        minPts = std::max(2, std::atoi(e));
    if (cellOverride > 0)
        cell = cellOverride;
    if (minPtsOverride > 0)
        minPts = minPtsOverride;
    if (level < 0 || level >= (int)model.shape.levels.size())
        return {};
    const auto& pts = model.shape.levels[level].points;
    std::map<std::pair<int, int>, std::vector<int>> cells;
    for (size_t i = 0; i < pts.size(); ++i)
    {
        const int ix = (int)std::floor((double)pts[i].col / cell);
        const int iy = (int)std::floor((double)pts[i].row / cell);
        cells[{ix, iy}].push_back((int)i);
    }
    std::vector<CoarsePart> parts;
    for (auto& kv : cells)
    {
        if ((int)kv.second.size() < minPts)
            continue;
        CoarsePart p;
        p.idx = kv.second;
        for (int i : p.idx)
        {
            p.center[0] += pts[i].col;
            p.center[1] += pts[i].row;
        }
        p.center *= 1.0 / (double)p.idx.size();
        parts.push_back(std::move(p));
    }
    return parts;
}

/// 归一化 + Huber 重加权的 DLT（8 参数，h22=1）。
bool fitHomographyDLT(const std::vector<cv::Vec2d>& src,
                      const std::vector<cv::Vec2d>& dst,
                      const std::vector<double>& w0, cv::Matx33d& H)
{
    const size_t n = src.size();
    if (n < 8 || dst.size() != n || w0.size() != n)
        return false;
    std::vector<double> w = w0;
    for (int round = 0; round < 4; ++round)
    {
        double sw = 0;
        cv::Vec2d cs(0, 0), cd(0, 0);
        for (size_t i = 0; i < n; ++i)
        {
            sw += w[i];
            cs += src[i] * w[i];
            cd += dst[i] * w[i];
        }
        if (sw <= 1e-12)
            return false;
        cs *= 1.0 / sw;
        cd *= 1.0 / sw;
        double ss = 0, sd = 0;
        for (size_t i = 0; i < n; ++i)
        {
            const cv::Vec2d a = src[i] - cs, b = dst[i] - cd;
            ss += w[i] * (a[0] * a[0] + a[1] * a[1]);
            sd += w[i] * (b[0] * b[0] + b[1] * b[1]);
        }
        ss = std::sqrt(ss / sw);
        sd = std::sqrt(sd / sw);
        if (ss < 1e-9 || sd < 1e-9)
            return false;
        cv::Mat AtA = cv::Mat::zeros(8, 8, CV_64F);
        cv::Mat Atb = cv::Mat::zeros(8, 1, CV_64F);
        for (size_t i = 0; i < n; ++i)
        {
            const double x = (src[i][0] - cs[0]) / ss, y = (src[i][1] - cs[1]) / ss;
            const double u = (dst[i][0] - cd[0]) / sd, v = (dst[i][1] - cd[1]) / sd;
            const double ww = w[i];
            const double ax[8] = {x, y, 1, 0, 0, 0, -u * x, -u * y};
            const double ay[8] = {0, 0, 0, x, y, 1, -v * x, -v * y};
            for (int a = 0; a < 8; ++a)
            {
                for (int b = 0; b < 8; ++b)
                    AtA.at<double>(a, b) += ww * (ax[a] * ax[b] + ay[a] * ay[b]);
                Atb.at<double>(a) += ww * (ax[a] * u + ay[a] * v);
            }
        }
        // 窄带模板上透视项可能弱约束，加极小阻尼保证 SVD 可解。
        double tr = 0;
        for (int i = 0; i < 8; ++i)
            tr += AtA.at<double>(i, i);
        for (int i = 0; i < 8; ++i)
            AtA.at<double>(i, i) += 1e-9 * tr;
        cv::Mat h;
        if (!cv::solve(AtA, Atb, h, cv::DECOMP_SVD))
            return false;
        cv::Matx33d Hn;
        for (int i = 0; i < 8; ++i)
            Hn(i / 3, i % 3) = h.at<double>(i);
        Hn(2, 2) = 1.0;
        // 反归一化：H = Td^{-1} * Hn * Ts
        cv::Matx33d Ts(1.0 / ss, 0, -cs[0] / ss, 0, 1.0 / ss, -cs[1] / ss, 0, 0, 1);
        cv::Matx33d Tdinv(sd, 0, cd[0], 0, sd, cd[1], 0, 0, 1);
        H = Tdinv * Hn * Ts;
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 3; ++c)
                if (!std::isfinite(H(r, c)))
                    return false;
        // Huber：残差 > 2 px 的对应降权，抑制错锁到邻近边缘的 part。
        for (size_t i = 0; i < n; ++i)
        {
            double u, v, q;
            double r = 1e3;
            if (projectH(H, src[i][0], src[i][1], u, v, q) && std::fabs(q) > 1e-12)
                r = std::sqrt((u - dst[i][0]) * (u - dst[i][0]) +
                              (v - dst[i][1]) * (v - dst[i][1]));
            const double thr = 2.0;
            w[i] = w0[i] * (r <= thr ? 1.0 : thr / r);
        }
    }
    return true;
}

/// 从 H0 出发做 part 级 2D 位移搜索 + homography 增量拟合；
/// 分数有提升时返回 true，并将结果写入 Hout/scoreOut。
bool refinePartsCoarse(const Model& model, const EdgeField& field,
                       const cv::Matx33d& H0, Metric metric, double minMag,
                       cv::Matx33d& Hout, double& scoreOut,
                       int level = 0, double windowOverride = 0.0,
                       double cellOverride = 0.0, int minPtsOverride = 0,
                       int itersOverride = 0, double smoothness = 0.0)
{
    if (level < 0 || level >= (int)model.shape.levels.size())
        return false;
    double W = 20.0;
    int iters = itersOverride > 0 ? itersOverride : 3;
    if (windowOverride > 0)
        W = windowOverride;
    else if (const char* e = std::getenv("PDM_PC_W"))
        W = std::max(2.0, std::atof(e));
    if (const char* e = std::getenv("PDM_PC_ITERS"))
        iters = std::max(1, std::atoi(e));
    const std::vector<CoarsePart> parts =
        buildCoarseParts(model, level, cellOverride, minPtsOverride);
    if (debugEnabled())
    {
        static bool printed = false;
        if (!printed && !parts.empty())
        {
            printed = true;
            int assigned = 0;
            for (const auto& p : parts)
                assigned += (int)p.idx.size();
            std::fprintf(stderr, "[pdm] coarse parts=%zu points=%d/%zu (level %d)\n",
                         parts.size(), assigned, model.shape.levels[level].points.size(), level);
        }
    }
    if (parts.size() < 8)
        return false;
    const auto& pts = model.shape.levels[level].points;
    cv::Matx33d H = H0;
    const ScoreResult sr0 =
        scoreHomography(model, field.gx, field.gy, H, metric, minMag, level);
    double bestScore = sr0.score;
    cv::Matx33d bestH = H;
    for (int iter = 0; iter < iters; ++iter)
    {
        const double Wi = W * std::pow(0.5, (double)iter);
        const double step = std::max(0.5, Wi / 8.0);
        const int nGrid = (int)std::floor(Wi / step + 1e-9);
        const int np = (int)parts.size();
        std::vector<std::vector<cv::Vec2d>> qAll(np), dAll(np);
        std::vector<std::vector<double>> wAll(np);
        std::vector<double> partDx(np, 0), partDy(np, 0), partW(np, 0);
        std::vector<char> partOk(np, 0);
#ifdef _OPENMP
#pragma omp parallel for schedule(dynamic)
#endif
        for (int pi = 0; pi < np; ++pi)
        {
            const CoarsePart& part = parts[pi];
            const int m = (int)part.idx.size();
            std::vector<double> qx(m), qy(m), nx(m), ny(m);
            bool ok = true;
            for (int k = 0; k < m; ++k)
            {
                const auto& p = pts[part.idx[k]];
                double u, v, wq;
                if (!projectH(H, p.col, p.row, u, v, wq) || wq <= 0)
                {
                    ok = false;
                    break;
                }
                const cv::Matx22d J = jacobianH(H, p.col, p.row);
                const cv::Vec2d n = normalTransform(J, cv::Vec2d(p.dCol, p.dRow));
                if (n[0] == 0 && n[1] == 0)
                {
                    ok = false;
                    break;
                }
                qx[k] = u;
                qy[k] = v;
                nx[k] = n[0];
                ny[k] = n[1];
            }
            if (!ok)
                continue;
            auto eval = [&](double dx, double dy) -> double {
                double sum = 0;
                int inside = 0;
                for (int k = 0; k < m; ++k)
                {
                    const double x = qx[k] + dx, y = qy[k] + dy;
                    if (x < 1 || y < 1 || x > field.w - 2 || y > field.h - 2)
                        continue;
                    ++inside;
                    double ix, iy;
                    field.sample(x, y, ix, iy);
                    const double mag = std::sqrt(ix * ix + iy * iy);
                    if (mag < minMag)
                        continue;
                    double s = (ix * nx[k] + iy * ny[k]) / mag;
                    if (metric != Metric::Signed)
                        s = std::fabs(s);
                    if (s > 0)
                        sum += s;
                }
                return inside > 0 ? sum / (double)inside : -1.0;
            };

            const double tieEps = 0.01;
            double bestVal = -1e30, bdx = 0, bdy = 0;
            for (int gy = -nGrid; gy <= nGrid; ++gy)
                for (int gx = -nGrid; gx <= nGrid; ++gx)
                {
                    const double dx = gx * step, dy = gy * step;
                    const double val = eval(dx, dy);
                    const double d2 = dx * dx + dy * dy;
                    if (val > bestVal + tieEps)
                    {
                        bestVal = val;
                        bdx = dx;
                        bdy = dy;
                    }
                    else if (val >= bestVal - tieEps && d2 < bdx * bdx + bdy * bdy)
                    {
                        bdx = dx;
                        bdy = dy;
                        if (val > bestVal)
                            bestVal = val;
                    }
                }
            // 0.25 px 局部细化
            double sx = bdx, sy = bdy, sv = bestVal;
            for (double dy = bdy - step; dy <= bdy + step + 1e-9; dy += 0.25)
                for (double dx = bdx - step; dx <= bdx + step + 1e-9; dx += 0.25)
                {
                    const double val = eval(dx, dy);
                    const double d2 = dx * dx + dy * dy;
                    if (val > sv + 1e-9 ||
                        (std::fabs(val - sv) <= 1e-9 && d2 < sx * sx + sy * sy))
                    {
                        sx = dx;
                        sy = dy;
                        if (val > sv)
                            sv = val;
                    }
                }
            if (sv < 0.15)
                continue;
            partDx[pi] = sx;
            partDy[pi] = sy;
            partW[pi] = std::max(0.05, sv);
            partOk[pi] = 1;
            for (int k = 0; k < m; ++k)
            {
                qAll[pi].emplace_back(qx[k], qy[k]);
                dAll[pi].emplace_back(qx[k] + sx, qy[k] + sy);
                wAll[pi].push_back(partW[pi]);
            }
        }
        // deformation_smoothness：把各 part 的位移按 part 质心距离做高斯平滑，
        // 抑制单个 part 锁到邻近边缘造成的跳变（对应 HALCON 的未公开参数）。
        std::vector<cv::Vec2d> sDisp(np);
        for (int pi = 0; pi < np; ++pi)
            sDisp[pi] = cv::Vec2d(partDx[pi], partDy[pi]);
        if (smoothness > 0)
        {
            const double sigma = std::max(1.0, smoothness);
            const double inv2s2 = 1.0 / (2.0 * sigma * sigma);
            for (int pi = 0; pi < np; ++pi)
            {
                if (!partOk[pi])
                    continue;
                double numx = 0, numy = 0, den = 0;
                for (int pj = 0; pj < np; ++pj)
                {
                    if (!partOk[pj])
                        continue;
                    const cv::Vec2d d = parts[pi].center - parts[pj].center;
                    const double wgt = std::exp(-(d[0] * d[0] + d[1] * d[1]) * inv2s2);
                    numx += wgt * partDx[pj];
                    numy += wgt * partDy[pj];
                    den += wgt;
                }
                if (den > 1e-12)
                    sDisp[pi] = cv::Vec2d(numx / den, numy / den);
            }
        }
        std::vector<cv::Vec2d> src, dst;
        std::vector<double> wgt;
        size_t total = 0;
        for (int pi = 0; pi < np; ++pi)
            total += qAll[pi].size();
        if (total < 24)
            break;
        src.reserve(total);
        dst.reserve(total);
        wgt.reserve(total);
        for (int pi = 0; pi < np; ++pi)
        {
            const int m = (int)qAll[pi].size();
            for (int k = 0; k < m; ++k)
            {
                src.push_back(qAll[pi][k]);
                dst.emplace_back(qAll[pi][k][0] + sDisp[pi][0],
                                 qAll[pi][k][1] + sDisp[pi][1]);
                wgt.push_back(wAll[pi][k]);
            }
        }
        cv::Matx33d G;
        if (!fitHomographyDLT(src, dst, wgt, G))
            break;
        const cv::Matx33d Hn = G * H;
        const ScoreResult sr =
            scoreHomography(model, field.gx, field.gy, Hn, metric, minMag, level);
        if (sr.score > bestScore + 1e-4)
        {
            bestScore = sr.score;
            bestH = Hn;
            H = Hn;
        }
        else
            break;
    }
    Hout = bestH;
    scoreOut = bestScore;
    return bestScore > sr0.score + 1e-4;
}

// ------------------------------------------------------------------ 位姿输出

bool homographyToPose(const Model& model, const cv::Matx33d& Hpix, Pose& pose)
{
    if (!model.calibrated)
        return false;
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c)
            if (!std::isfinite(Hpix(r, c)))
                return false;
    cv::Matx33d Hm = Hpix * model.H_metric2pix; // 米 -> 搜索校正像素
    cv::Matx33d K = cameraMatrix(model.camRect);
    cv::Matx33d A = K.inv() * Hm;
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c)
            if (!std::isfinite(A(r, c)))
                return false;
    cv::Vec3d h1(A(0, 0), A(1, 0), A(2, 0));
    cv::Vec3d h2(A(0, 1), A(1, 1), A(2, 1));
    cv::Vec3d h3(A(0, 2), A(1, 2), A(2, 2));
    const double n1 = cv::norm(h1), n2 = cv::norm(h2);
    if (n1 < 1e-12 || n2 < 1e-12)
        return false;
    double lambda = 2.0 / (n1 + n2);
    if (h3[2] * lambda < 0)
        lambda = -lambda;
    if (!std::isfinite(lambda) || std::fabs(lambda) > 1e9)
        return false;
    cv::Vec3d r1 = h1 * lambda, r2 = h2 * lambda, t = h3 * lambda;
    cv::Vec3d r3 = r1.cross(r2);
    for (double v : {r1[0], r1[1], r1[2], r2[0], r2[1], r2[2], t[0], t[1], t[2]})
        if (!std::isfinite(v))
            return false;
    // 正交化：[r1 r2 r3] -> 最近旋转矩阵
    cv::Mat Re = (cv::Mat_<double>(3, 3) << r1[0], r2[0], r3[0],
                                            r1[1], r2[1], r3[1],
                                            r1[2], r2[2], r3[2]);
    cv::SVD svd;
    try
    {
        svd = cv::SVD(Re, cv::SVD::FULL_UV);
    }
    catch (cv::Exception&)
    {
        return false;
    }
    cv::Mat Rm = svd.u * svd.vt;
    if (cv::determinant(Rm) < 0)
    {
        cv::Mat U = svd.u.clone();
        for (int i = 0; i < 3; ++i)
            U.at<double>(i, 2) = -U.at<double>(i, 2);
        Rm = U * svd.vt;
    }
    cv::Matx33d R;
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            R(i, j) = Rm.at<double>(i, j);
    pose = Pose::FromRotationTranslation(R, t);
    return true;
}

void estimateCovPose(const Model& model, const cv::Matx33d& H, const RefineResult& rr,
                     double cov[6], double* covMat = nullptr)
{
    for (int i = 0; i < 6; ++i)
        cov[i] = 0;
    if (covMat)
        for (int i = 0; i < 36; ++i)
            covMat[i] = 0;
    if (!model.calibrated || rr.n < 12 || rr.AtA.empty() || rr.sigma <= 0)
        return;
    cv::Mat covD;
    try
    {
        covD = rr.sigma * rr.sigma * rr.AtA.inv();
    }
    catch (cv::Exception&)
    {
        return;
    }
    Pose p0;
    if (!homographyToPose(model, H, p0))
        return;
    const double eps = 1e-6;
    cv::Mat Jp = cv::Mat::zeros(6, 8, CV_64F);
    for (int j = 0; j < 8; ++j)
    {
        cv::Vec<double, 8> d(0, 0, 0, 0, 0, 0, 0, 0);
        d[j] = eps;
        cv::Matx33d D(1 + d[0], d[1], d[2], d[3], 1 + d[4], d[5], d[6], d[7], 1);
        Pose p1;
        if (!homographyToPose(model, D * H, p1))
            continue;
        Jp.at<double>(0, j) = (p1.x - p0.x) / eps;
        Jp.at<double>(1, j) = (p1.y - p0.y) / eps;
        Jp.at<double>(2, j) = (p1.z - p0.z) / eps;
        Jp.at<double>(3, j) = (p1.rx - p0.rx) / eps;
        Jp.at<double>(4, j) = (p1.ry - p0.ry) / eps;
        Jp.at<double>(5, j) = (p1.rz - p0.rz) / eps;
    }
    if (covD.rows != 8 || covD.cols != 8)
        return;
    cv::Mat covP = Jp * covD * Jp.t();
    if (covP.rows != 6 || covP.cols != 6)
        return;
    for (int i = 0; i < 6; ++i)
    {
        const double v = covP.at<double>(i, i);
        cov[i] = (std::isfinite(v) && v > 0) ? std::sqrt(v) : 0.0;
    }
    if (covMat)
    {
        for (int i = 0; i < 6; ++i)
            for (int j = 0; j < 6; ++j)
            {
                const double v = covP.at<double>(i, j);
                covMat[i * 6 + j] = std::isfinite(v) ? v : 0.0;
            }
    }
}

// ------------------------------------------------------------------ 结果 NMS

double overlapOf(const std::vector<cv::Point2f>& a, const std::vector<cv::Point2f>& b)
{
    if (a.size() < 3 || b.size() < 3)
        return 0;
    // 用凸包 + 点包含比例衡量重叠。比 rotatedRectangleIntersection 稳定：
    // 退化（共线/零面积）的投影点集不会触发 OpenCV 断言。
    std::vector<cv::Point2f> ha, hb;
    cv::convexHull(a, ha);
    cv::convexHull(b, hb);
    if (ha.size() < 3 || hb.size() < 3)
    {
        const cv::Rect ra = cv::boundingRect(a);
        const cv::Rect rb = cv::boundingRect(b);
        const cv::Rect ri = ra & rb;
        const double amin = std::min((double)ra.area(), (double)rb.area());
        return amin > 1e-9 ? (double)ri.area() / amin : 0;
    }
    int ina = 0, inb = 0;
    for (const auto& p : a)
        if (cv::pointPolygonTest(hb, p, false) >= 0)
            ++ina;
    for (const auto& p : b)
        if (cv::pointPolygonTest(ha, p, false) >= 0)
            ++inb;
    return std::max((double)ina / a.size(), (double)inb / b.size());
}

std::vector<cv::Point2f> projectAll(const Model& model, const cv::Matx33d& H)
{
    std::vector<cv::Point2f> out;
    const auto& pts = model.shape.levels[0].points;
    out.reserve(pts.size());
    for (const auto& p : pts)
    {
        double u, v, w;
        if (projectH(H, p.col, p.row, u, v, w) && w > 0)
            out.emplace_back((float)u, (float)v);
    }
    return out;
}

// ------------------------------------------------------------------ 查找主流程

struct Candidate
{
    double score;
    cv::Matx33d H;    // 内部（shapeMatch）坐标约定
    cv::Matx33d Hout; // HALCON 坐标约定：H * T(0.5,0.5)
    Pose pose;
    double cov[6];
    shapeMatch::Match base;
    RefineResult refine;
};

std::vector<Match> findImpl(const Model& model, const cv::Mat& imageIn,
                            const FindParams& fp, bool calibrated,
                            bool allowFallback = true, double baseFactorOverride = 0.0)
{
    const double tStart = nowMs();
    const bool tdbg = debugEnabled() || std::getenv("PDM_TIMING") != nullptr;
    if (!model.valid)
        throw std::runtime_error("planarDeform: invalid model");
    cv::Mat gray = toGray(imageIn);
    cv::Mat working = calibrated ? rectifyImage(gray, model.cam, model.camRect) : gray;
    const double tRect = nowMs();

    EdgeField field;
    field.build(working);
    const double tField = nowMs();

    const Metric metric = parseMetric(model.shape.metric);
    const double minMag = std::max(2.0, model.shape.minContrastUsed * 0.5);

    // ---- 初始各向异性匹配
    double baseFactor = baseFactorOverride > 0 ? baseFactorOverride : 0.8;
    if (const char* e = std::getenv("PDM_BASE_FACTOR"))
        baseFactor = std::atof(e);
    const double minScore0 = std::max(0.2, fp.minScore * baseFactor);
    // 透视细化可能把弱候选拉到更好的局部最优；多取一些候选再按最终分数挑选。
    int numMatches0 = fp.numMatches > 0 ? std::max(fp.numMatches * 8, 16) : 0;
    std::vector<shapeMatch::Match> base;
    try
    {
        base = shapeMatch::FindAnisoShapeModel(
            working, model.shape, fp.angleStart, fp.angleExtent,
            fp.scaleRMin, fp.scaleRMax, fp.scaleCMin, fp.scaleCMax,
            minScore0, numMatches0, fp.maxOverlap, fp.subpixel,
            fp.numLevels, fp.greediness);
    }
    catch (std::exception& e)
    {
        if (debugEnabled())
            std::fprintf(stderr, "[pdm] base find failed: %s\n", e.what());
        return {};
    }
    const double tBase = nowMs();
    if (debugEnabled())
        std::fprintf(stderr, "[pdm] base candidates=%zu minScore0=%.3f levels=%d\n",
                     base.size(), minScore0, fp.numLevels);

    double refineMs = 0, postMs = 0, pcMs = 0;
    std::vector<Candidate> cands;
    cands.reserve(base.size());
    for (const auto& b : base)
    {
        Candidate c;
        c.base = b;
        c.H = affineHomography(b);
        if (debugEnabled())
            std::fprintf(stderr,
                         "[pdm] base match row=%.3f col=%.3f ang=%.4f sr=%.4f sc=%.4f "
                         "score=%.4f -> H0=[%.5f %.5f %.2f; %.5f %.5f %.2f]\n",
                         b.row, b.col, b.angle, b.scaleRow, b.scaleCol, b.score,
                         c.H(0, 0), c.H(0, 1), c.H(0, 2), c.H(1, 0), c.H(1, 1), c.H(1, 2));
        try
        {
        const double tR0 = nowMs();
        cv::Matx33d bestH = c.H;
        RefineResult bestRR = refineHomography(model, field, working, bestH, metric, minMag);
        ScoreResult bestSR = scoreHomography(model, field.gx, field.gy, bestH, metric, minMag);
        // 透视/尺度种子搜索：HALCON 的附加投影变换允许解超出基础尺度范围
        // （车门硬样本的有效尺度达 1.2–1.7）。基础搜索受限时，在二级金字塔
        // 上用模型轴尺度种子把候选推向这些解，再在 0 层细化。
        static const bool seedSearch = std::getenv("PDM_SEED") != nullptr;
        if (seedSearch && model.shape.levels.size() > 1 && b.score < 0.95)
        {
            // 种子在 0 层直接打分：二级金字塔点太少（车门仅 85 个），
            // 打分区分度不足；0 层 1400+ 点能可靠分辨强各向异性解。
            const double sv[5] = {0.65, 0.80, 1.0, 1.25, 1.50};
            struct Seed
            {
                double score;
                double sx, sy;
            };
            std::vector<Seed> seeds;
            for (double sx : sv)
                for (double sy : sv)
                {
                    if (std::fabs(sx - 1.0) < 1e-9 && std::fabs(sy - 1.0) < 1e-9)
                        continue;
                    cv::Matx33d S(sx, 0, 0, 0, sy, 0, 0, 0, 1);
                    ScoreResult s1 = scoreHomography(model, field.gx, field.gy,
                                                     c.H * S, metric, minMag);
                    seeds.push_back({s1.score, sx, sy});
                }
            std::sort(seeds.begin(), seeds.end(),
                      [](const Seed& x, const Seed& y) { return x.score > y.score; });
            int tried = 0;
            for (const auto& s : seeds)
            {
                if (tried >= 3)
                    break;
                cv::Matx33d S(s.sx, 0, 0, 0, s.sy, 0, 0, 0, 1);
                cv::Matx33d Hs = c.H * S;
                RefineResult rr = refineHomography(model, field, working, Hs, metric, minMag);
                ScoreResult sr = scoreHomography(model, field.gx, field.gy, Hs, metric, minMag);
                if (sr.score > bestSR.score)
                {
                    bestH = Hs;
                    bestRR = rr;
                    bestSR = sr;
                }
                ++tried;
            }
        }
        // 低分候选的大窗口 / part 级增强放在第二阶段（见循环后），
        // 这样只对排序后的少数候选付出额外代价。
        c.H = bestH;
        c.refine = bestRR;
        c.score = bestSR.score;
        refineMs += nowMs() - tR0;
        postMs += 0.0;
        // 限制条件：角度变化与各向异性比例（HALCON 的 GenParam）
        if (fp.angleChangeRestriction >= 0 || fp.anisoScaleChangeRestriction >= 0)
        {
            const double ca = std::cos(b.angle), sa = std::sin(b.angle);
            cv::Matx22d A0(ca * b.scaleCol, sa * b.scaleRow,
                           -sa * b.scaleCol, ca * b.scaleRow);
            cv::Matx22d J = jacobianH(c.H, 0, 0);
            cv::Matx22d M = J * A0.inv();
            // 矩形角点夹角变化：用 M 的列向量夹角衡量
            cv::Vec2d e0(M(0, 0), M(1, 0)), e1(M(0, 1), M(1, 1));
            const double n0 = cv::norm(e0), n1 = cv::norm(e1);
            if (n0 > 1e-12 && n1 > 1e-12)
            {
                const double ang = std::acos(std::min(1.0, std::fabs(e0.dot(e1)) / (n0 * n1)));
                const double change = std::fabs(kPi / 2 - ang);
                if (fp.angleChangeRestriction >= 0 && change > fp.angleChangeRestriction)
                    continue;
                const double ratio = std::min(n0, n1) / std::max(n0, n1);
                if (fp.anisoScaleChangeRestriction >= 0 && ratio < fp.anisoScaleChangeRestriction)
                    continue;
            }
        }
        // shapeMatch 的模型点坐标是像素中心（比 HALCON 的整数像素坐标多
        // 0.5 px），输出统一换成 HALCON 约定：H_out = H_internal · T(0.5,0.5)。
        c.Hout = c.H * cv::Matx33d(1, 0, 0.5, 0, 1, 0.5, 0, 0, 1);
        if (calibrated)
        {
            if (!homographyToPose(model, c.Hout, c.pose))
                continue;
            estimateCovPose(model, c.Hout, c.refine, c.cov);
        }
        else
        {
            c.pose = Pose{};
            for (int i = 0; i < 6; ++i)
                c.cov[i] = 0;
        }
        }
        catch (cv::Exception& e)
        {
            if (debugEnabled())
                std::fprintf(stderr, "[pdm] candidate post-processing failed: %s\n", e.what());
            continue;
        }
        cands.push_back(c);
    }

    // ---- 第二阶段：低分候选的多起点 / part 级增强
    //
    // 普通细化从 ±4 px 起步并逐轮收窄，强透视/强各向异性解（车门硬样本的
    // part 位移达 15–28 px）不在其收敛域内。对排序后分数最低的若干候选：
    //   1) 从基础候选重新做大窗口细化（±12、±20 两套半径序列）；
    //   2) 取其中分数最高者，做 part 级 2D 位移搜索 + 投影增量拟合，
    //      再用 ±12 序列细化；
    //   3) 只有最终分数提高才替换候选。
    // 默认开启；PDM_PC=0 关闭，PDM_PC_TH / PDM_PC_TOP / PDM_PC_W /
    // PDM_PC_ITERS 可调。
    static const bool pcEnabled = []() {
        const char* e = std::getenv("PDM_PC");
        return !(e && std::atoi(e) == 0);
    }();
    const double pcTh = []() {
        const char* e = std::getenv("PDM_PC_TH");
        return e ? std::atof(e) : 0.93;
    }();
    if (pcEnabled &&
        fp.angleChangeRestriction < 0 && fp.anisoScaleChangeRestriction < 0 &&
        !cands.empty())
    {
        std::vector<int> order(cands.size());
        for (size_t i = 0; i < order.size(); ++i)
            order[i] = (int)i;
        std::sort(order.begin(), order.end(),
                  [&](int ia, int ib) { return cands[ia].score > cands[ib].score; });
        const int pcTop = []() {
            const char* e = std::getenv("PDM_PC_TOP");
            return e ? std::max(1, std::atoi(e)) : 4;
        }();
        static const double wide12[] = {12, 8, 5, 3, 2, 1};
        static const double wide20[] = {20, 12, 8, 5, 3, 1};

        auto commit = [&](Candidate& c, const cv::Matx33d& H, const RefineResult& rr,
                          double sc) -> bool {
            const cv::Matx33d Hout = H * cv::Matx33d(1, 0, 0.5, 0, 1, 0.5, 0, 0, 1);
            Pose p{};
            double cov[6] = {0, 0, 0, 0, 0, 0};
            if (calibrated)
            {
                if (!homographyToPose(model, Hout, p))
                    return false;
                estimateCovPose(model, Hout, rr, cov);
            }
            c.H = H;
            c.refine = rr;
            c.score = sc;
            c.Hout = Hout;
            c.pose = p;
            for (int i = 0; i < 6; ++i)
                c.cov[i] = cov[i];
            return true;
        };

        int done = 0;
        for (int oi = 0; oi < (int)order.size() && done < pcTop; ++oi)
        {
            Candidate& c = cands[order[oi]];
            if (c.score >= pcTh)
                break; // 已按分数排序，后面的都更低
            ++done;
            const double tP0 = nowMs();
            const cv::Matx33d H0 = affineHomography(c.base);
            cv::Matx33d bestH = c.H;
            RefineResult bestRR = c.refine;
            double bestSc = c.score;
            // 多起点大窗口细化
            for (const double* sched : {wide12, wide20})
            {
                cv::Matx33d Hw = H0;
                RefineResult rr =
                    refineHomography(model, field, working, Hw, metric, minMag, 6, sched, 6);
                const double sc =
                    scoreHomography(model, field.gx, field.gy, Hw, metric, minMag).score;
                if (sc > bestSc)
                {
                    bestSc = sc;
                    bestH = Hw;
                    bestRR = rr;
                }
            }
            // part 级位移 + 投影增量
            if (bestSc < pcTh)
            {
                cv::Matx33d Hpc;
                double pcSc = 0;
                if (refinePartsCoarse(model, field, bestH, metric, minMag, Hpc, pcSc))
                {
                    RefineResult rr = refineHomography(model, field, working, Hpc, metric,
                                                       minMag, 6, wide12, 6);
                    const double sc =
                        scoreHomography(model, field.gx, field.gy, Hpc, metric, minMag).score;
                    if (debugEnabled())
                        std::fprintf(stderr, "[pdm] part-coarse %.4f -> %.4f\n", bestSc, sc);
                    if (sc > bestSc)
                    {
                        bestSc = sc;
                        bestH = Hpc;
                        bestRR = rr;
                    }
                }
            }
            const double before = c.score;
            if (bestSc > c.score + 1e-4 && commit(c, bestH, bestRR, bestSc) && debugEnabled())
                std::fprintf(stderr, "[pdm] enhance %.4f -> %.4f\n", before, bestSc);
            pcMs += nowMs() - tP0;
        }
    }

    // 过滤 + 排序（分数降序）
    cands.erase(std::remove_if(cands.begin(), cands.end(),
                               [&](const Candidate& c) { return c.score < fp.minScore; }),
                cands.end());
    std::sort(cands.begin(), cands.end(),
              [](const Candidate& a, const Candidate& b) { return a.score > b.score; });

    // 重叠抑制（MaxOverlap）
    std::vector<Candidate> kept;
    for (const auto& c : cands)
    {
        bool dup = false;
        if (fp.maxOverlap < 1.0)
        {
            try
            {
                const auto pa = projectAll(model, c.H);
                for (const auto& k : kept)
                {
                    const auto pb = projectAll(model, k.H);
                    if (overlapOf(pa, pb) > fp.maxOverlap)
                    {
                        dup = true;
                        break;
                    }
                }
            }
            catch (cv::Exception& e)
            {
                if (debugEnabled())
                    std::fprintf(stderr, "[pdm] overlap check failed: %s\n", e.what());
                dup = false;
            }
        }
        if (dup)
            continue;
        kept.push_back(c);
        if (fp.numMatches > 0 && (int)kept.size() >= fp.numMatches)
            break;
    }

    const double totalMs = nowMs() - tStart;
    if (tdbg)
        std::fprintf(stderr,
                     "[pdm] timing total=%.2fms rectify=%.2f field=%.2f base=%.2f "
                     "refine=%.2f partcoarse=%.2f post=%.2f nbase=%zu kept=%zu\n",
                     totalMs, tRect - tStart, tField - tRect, tBase - tField,
                     refineMs, pcMs, postMs, base.size(), kept.size());
    std::vector<Match> out;
    out.reserve(kept.size());
    for (size_t i = 0; i < kept.size(); ++i)
    {
        Match m;
        m.score = kept[i].score;
        m.homMat2D = kept[i].Hout;
        m.pose = kept[i].pose;
        for (int k = 0; k < 6; ++k)
            m.covPose[k] = kept[i].cov[k];
        m.base = kept[i].base;
        m.timeMs = (i == 0) ? totalMs : 0.0;
        out.push_back(m);
        if (debugEnabled())
            std::fprintf(stderr,
                         "[pdm] match %.4f base=%.4f corr=%d rms=%.3f H=[%.6f %.6f %.3f; %.6f %.6f %.3f; %.3g %.3g 1]\n",
                         m.score, kept[i].base.score, kept[i].refine.n,
                         kept[i].refine.rms, m.homMat2D(0, 0), m.homMat2D(0, 1),
                         m.homMat2D(0, 2), m.homMat2D(1, 0), m.homMat2D(1, 1),
                         m.homMat2D(1, 2), m.homMat2D(2, 0), m.homMat2D(2, 1));
    }
    // ---- 兜底：本遍没有任何候选达到 MinScore 时，用更低的基础搜索阈值
    // 再跑一遍。车门硬样本 13/17 的正确候选在基础阶段的分数低于默认
    // 0.8×MinScore，只有降低入口阈值才能进入细化；有匹配的图像不触发。
    if (out.empty() && allowFallback && fp.minScore > 0.3)
    {
        const char* fb = std::getenv("PDM_FALLBACK");
        if (!(fb && std::atoi(fb) == 0))
        {
            const double tF0 = nowMs();
            std::vector<Match> out2 = findImpl(model, imageIn, fp, calibrated, false, 0.5);
            for (auto& m : out2)
                if (m.score >= fp.minScore)
                    out.push_back(std::move(m));
            if (tdbg)
                std::fprintf(stderr, "[pdm] fallback baseFactor=0.5 n=%zu (%.1fms)\n",
                             out.size(), nowMs() - tF0);
        }
    }
    return out;
}

// ------------------------------------------------------------------ HALCON 式查找
//
// 与 findImpl 的区别：顶层候选只取 shapeMatch 最粗层的 score-map 结果
// （对应 HALCON 的 top_level_matches），随后按 HALCON 的结构逐层跟踪：
//   for level = top .. 0:
//     1) 局部搜索：±2 px 平移 + ±1 档角度/尺度（level 网格步长）
//     2) part 级局部搜索 + 鲁棒 DLT 估计附加投影变换
//     3) 用该层分数决定候选是否继续（minScore 的逐层放宽）
//   最后在 0 层做逐点/亚像素细化、NMS、位姿分解。
// 这是对 HALCON “顶层穷举 + 逐层跟踪 + part 局部搜索 + 附加投影”的
// 直接实现；顶层 score-map 引擎复用 shapeMatch。

cv::Matx33d levelToFiner(const cv::Matx33d& H)
{
    cv::Matx33d out;
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c)
            out(r, c) = H(r, c) * ((r < 2) ? 2.0 : 1.0) * ((c < 2) ? 0.5 : 1.0);
    return out;
}

std::vector<std::vector<int>> buildScoreOrder(const Model& model)
{
    std::vector<std::vector<int>> orders(model.shape.levels.size());
    for (size_t l = 0; l < model.shape.levels.size(); ++l)
    {
        const auto& pts = model.shape.levels[l].points;
        orders[l].resize(pts.size());
        for (size_t i = 0; i < pts.size(); ++i)
            orders[l][i] = (int)i;
        std::sort(orders[l].begin(), orders[l].end(),
                  [&](int a, int b) { return pts[a].mag > pts[b].mag; });
    }
    return orders;
}

/// 带提前终止的逐层评分：与 scoreHomography 同式，但可以在确定
/// 追不上 target 时提前返回 -1。点按 mag 降序访问，早停更有效。
double scoreEarly(const Model& model, const EdgeField& field, int level,
                  const cv::Matx33d& H, Metric metric, double minMag,
                  double target, const std::vector<int>& order)
{
    const auto& pts = model.shape.levels[level].points;
    const double N = (double)pts.size();
    if (N <= 0)
        return -1.0;
    double sum = 0;
    int processed = 0;
    for (int idx : order)
    {
        const auto& p = pts[idx];
        double u, v, w;
        const bool ok = projectH(H, p.col, p.row, u, v, w) && w > 0 && u >= 1 && v >= 1 &&
                        u <= field.w - 2 && v <= field.h - 2;
        if (ok)
        {
            double ix, iy;
            field.sample(u, v, ix, iy);
            const double mag = std::sqrt(ix * ix + iy * iy);
            if (mag >= minMag)
            {
                const cv::Matx22d J = jacobianH(H, p.col, p.row);
                const cv::Vec2d n = normalTransform(J, cv::Vec2d(p.dCol, p.dRow));
                const double c = (ix * n[0] + iy * n[1]) / mag;
                if (metric == Metric::Local)
                    sum += std::fabs(c);
                else
                    sum += c;
            }
        }
        ++processed;
        if (target >= 0)
        {
            const double upper =
                (metric == Metric::Global)
                    ? (std::fabs(sum) + (N - processed)) / N
                    : (sum + (N - processed)) / N;
            if (upper < target)
                return -1.0;
        }
    }
    double s = (metric == Metric::Global) ? std::fabs(sum) / N : sum / N;
    return std::max(0.0, std::min(1.0, s));
}

// ---------------------------------------------------------------- 畸变约束
//
// HALCON find 的未公开 GenParam（max_angle_distortion /
// max_aniso_scale_distortion / max_proj_distortion）限制附加投影变换的局部
// 畸变。这里按仿射/投影的几何含义实现：
//   · angle      = |π/2 − 变换后模型 x/y 轴夹角|（在模型包围盒中心和四角取最大）
//   · aniso      = 1 − σmin/σmax（局部雅可比的奇异值）
//   · proj       = 投影四边形相对平行四边形的偏离 / 平均边长
// 三者都无量纲；<0 表示不限制（默认）。

struct LevelBox
{
    double minC = 0, maxC = 0, minR = 0, maxR = 0;
};

std::vector<LevelBox> buildLevelBoxes(const Model& model)
{
    std::vector<LevelBox> out(model.shape.levels.size());
    for (size_t l = 0; l < model.shape.levels.size(); ++l)
    {
        const auto& pts = model.shape.levels[l].points;
        if (pts.empty())
            continue;
        LevelBox b;
        b.minC = b.maxC = pts[0].col;
        b.minR = b.maxR = pts[0].row;
        for (const auto& p : pts)
        {
            b.minC = std::min(b.minC, (double)p.col);
            b.maxC = std::max(b.maxC, (double)p.col);
            b.minR = std::min(b.minR, (double)p.row);
            b.maxR = std::max(b.maxR, (double)p.row);
        }
        out[l] = b;
    }
    return out;
}

bool distortionOk(const cv::Matx33d& H, const FindParams::GenParams& g, const LevelBox& b,
                  double angleChangeRestriction = -1.0,
                  double anisoChangeRestriction = -1.0,
                  const cv::Matx22d* baseA = nullptr)
{
    const bool any = g.maxAngleDistortion >= 0 || g.maxAnisoScaleDistortion >= 0 ||
                     g.maxProjDistortion >= 0 || angleChangeRestriction >= 0 ||
                     anisoChangeRestriction >= 0;
    if (!any)
        return true;
    const double cx = 0.5 * (b.minC + b.maxC), cy = 0.5 * (b.minR + b.maxR);
    const double hw = 0.5 * (b.maxC - b.minC), hh = 0.5 * (b.maxR - b.minR);
    const cv::Vec2d samples[5] = {{0, 0}, {cx, cy}, {cx - hw, cy - hh},
                                  {cx + hw, cy - hh}, {cx - hw, cy + hh}};
    // 角度畸变同时看“投影四边形四角的角度变化”（全局透视）与各采样点
    // 局部雅可比的轴间角（剪切/局部畸变），取较大者。
    if (g.maxAngleDistortion >= 0)
    {
        double uu[4], vv[4], ww[4];
        const double xs[4] = {b.minC, b.maxC, b.maxC, b.minC};
        const double ys[4] = {b.minR, b.minR, b.maxR, b.maxR};
        for (int i = 0; i < 4; ++i)
            if (!projectH(H, xs[i], ys[i], uu[i], vv[i], ww[i]) || ww[i] <= 0)
                return false;
        double maxCorner = 0;
        for (int i = 0; i < 4; ++i)
        {
            const int j = (i + 1) % 4, k = (i + 3) % 4;
            const cv::Vec2d e1(uu[j] - uu[i], vv[j] - vv[i]);
            const cv::Vec2d e2(uu[k] - uu[i], vv[k] - vv[i]);
            const double n1 = cv::norm(e1), n2 = cv::norm(e2);
            if (n1 < 1e-12 || n2 < 1e-12)
                return false;
            const double ang =
                std::acos(std::min(1.0, std::fabs(e1.dot(e2)) / (n1 * n2)));
            maxCorner = std::max(maxCorner, std::fabs(kPi / 2 - ang));
        }
        if (maxCorner > g.maxAngleDistortion)
            return false;
    }
    double maxAngle = 0, maxAniso = 0;
    for (const auto& s : samples)
    {
        const cv::Matx22d J = jacobianH(H, s[0], s[1]);
        const cv::Vec2d a(J(0, 0), J(1, 0)), bb(J(0, 1), J(1, 1));
        const double na = cv::norm(a), nb = cv::norm(bb);
        if (na < 1e-12 || nb < 1e-12)
            return false;
        const double ang = std::acos(std::min(1.0, std::fabs(a.dot(bb)) / (na * nb)));
        maxAngle = std::max(maxAngle, std::fabs(kPi / 2 - ang));
        cv::Mat mJ(2, 2, CV_64F, const_cast<double*>(J.val));
        cv::SVD svd(mJ);
        const double smax = std::max(svd.w.at<double>(0), svd.w.at<double>(1));
        const double smin = std::min(svd.w.at<double>(0), svd.w.at<double>(1));
        if (smax > 1e-12)
            maxAniso = std::max(maxAniso, 1.0 - smin / smax);
    }
    if (g.maxAngleDistortion >= 0 && maxAngle > g.maxAngleDistortion)
        return false;
    if (g.maxAnisoScaleDistortion >= 0 && maxAniso > g.maxAnisoScaleDistortion)
        return false;
    if (g.maxProjDistortion >= 0)
    {
        double u[4], v[4], w[4];
        const double xs[4] = {b.minC, b.maxC, b.maxC, b.minC};
        const double ys[4] = {b.minR, b.minR, b.maxR, b.maxR};
        for (int i = 0; i < 4; ++i)
            if (!projectH(H, xs[i], ys[i], u[i], v[i], w[i]) || w[i] <= 0)
                return false;
        const double dx = (u[0] + u[2]) - (u[1] + u[3]);
        const double dy = (v[0] + v[2]) - (v[1] + v[3]);
        const double l1 = std::hypot(u[1] - u[0], v[1] - v[0]);
        const double l2 = std::hypot(u[2] - u[1], v[2] - v[1]);
        const double meanL = 0.5 * (l1 + l2);
        if (meanL > 1e-9 && std::hypot(dx, dy) / meanL > g.maxProjDistortion)
            return false;
    }
    if (baseA != nullptr && (angleChangeRestriction >= 0 || anisoChangeRestriction >= 0))
    {
        const cv::Matx22d J = jacobianH(H, 0, 0);
        const cv::Matx22d M = J * baseA->inv();
        const cv::Vec2d e0(M(0, 0), M(1, 0)), e1(M(0, 1), M(1, 1));
        const double n0 = cv::norm(e0), n1 = cv::norm(e1);
        if (n0 > 1e-12 && n1 > 1e-12)
        {
            const double ang = std::acos(std::min(1.0, std::fabs(e0.dot(e1)) / (n0 * n1)));
            const double change = std::fabs(kPi / 2 - ang);
            if (angleChangeRestriction >= 0 && change > angleChangeRestriction)
                return false;
            const double ratio = std::min(n0, n1) / std::max(n0, n1);
            if (anisoChangeRestriction >= 0 && ratio < anisoChangeRestriction)
                return false;
        }
    }
    return true;
}

/// 某个 level 上的局部搜索：±2 px 平移、±1 档角度、±1 档各向同性尺度。
bool localSearchAtLevel(const Model& model, const EdgeField& field, int level,
                        const cv::Matx33d& H0, Metric metric, double minMag,
                        double angleStep, double scaleStep, const std::vector<int>& order,
                        cv::Matx33d& Hout, double& scoreOut, bool searchAS = true)
{
    const auto& pts = model.shape.levels[level].points;
    const int N = (int)pts.size();
    if (N == 0)
        return false;
    double best = scoreEarly(model, field, level, H0, metric, minMag, -1.0, order);
    if (best < 0)
        return false;
    cv::Matx33d bestH = H0;

    double px = H0(0, 2), py = H0(1, 2), pw = 1.0;
    if (!projectH(H0, 0, 0, px, py, pw) || std::fabs(pw) < 1e-12)
    {
        px = H0(0, 2);
        py = H0(1, 2);
    }
    const cv::Matx33d Tp(1, 0, px, 0, 1, py, 0, 0, 1);
    const cv::Matx33d Tn(1, 0, -px, 0, 1, -py, 0, 0, 1);

    // 平移不改变 H 的线性部分，因此同一 (da,ds) 下所有平移共享投影位置
    // 与法向；预计算一次紧凑 float 数组，供 AVX2 批量采样。
    std::vector<float> cu, cv_, cnx, cny;
    cu.reserve(N);
    cv_.reserve(N);
    cnx.reserve(N);
    cny.reserve(N);
    auto prepare = [&](const cv::Matx33d& Hb) {
        cu.clear();
        cv_.clear();
        cnx.clear();
        cny.clear();
        for (int idx : order)
        {
            const auto& p = pts[idx];
            double u, v, w;
            if (!projectH(Hb, p.col, p.row, u, v, w) || w <= 0)
                continue;
            const cv::Matx22d J = jacobianH(Hb, p.col, p.row);
            const cv::Vec2d n = normalTransform(J, cv::Vec2d(p.dCol, p.dRow));
            if (n[0] == 0 && n[1] == 0)
                continue;
            cu.push_back((float)u);
            cv_.push_back((float)v);
            cnx.push_back((float)n[0]);
            cny.push_back((float)n[1]);
        }
    };
    static const bool simdOn = []() {
#ifdef PDM_HAS_AVX2
        if (std::getenv("PDM_NO_SIMD"))
            return false;
        return true;
#else
        return false;
#endif
    }();
    auto eval = [&](double dx, double dy, double target) -> double {
        const int nv = (int)cu.size();
        if (nv <= 0)
            return -1.0;
        double sum = 0;
        int processed = 0;
#ifdef PDM_HAS_AVX2
        if (simdOn)
        {
            const __m256 vdx = _mm256_set1_ps((float)dx);
            const __m256 vdy = _mm256_set1_ps((float)dy);
            const float* gxp = field.gx.ptr<float>(0);
            const float* gyp = field.gy.ptr<float>(0);
            const int stride = (int)field.gx.step1();
            const int size = (int)(field.gx.step1() * field.gx.rows);
            const __m256i vstride = _mm256_set1_epi32(stride);
            const __m256i vzero = _mm256_setzero_si256();
            const __m256i vmaxi = _mm256_set1_epi32(size - 1);
            const __m256i vonei = _mm256_set1_epi32(1);
            const __m256 vone = _mm256_set1_ps(1.0f);
            const __m256 vhix = _mm256_set1_ps((float)(field.w - 2));
            const __m256 vhiy = _mm256_set1_ps((float)(field.h - 2));
            const __m256 vminMag = _mm256_set1_ps((float)minMag);
            const __m256 absMask = _mm256_castsi256_ps(_mm256_set1_epi32(0x7fffffff));
            __m256 vacc = _mm256_setzero_ps();
            for (int i = 0; i < nv; i += 8)
            {
                const int cnt = std::min(8, nv - i);
                __m256i lmask;
                if (cnt == 8)
                    lmask = _mm256_set1_epi32(-1);
                else
                {
                    alignas(32) int m[8] = {0, 0, 0, 0, 0, 0, 0, 0};
                    for (int k = 0; k < cnt; ++k)
                        m[k] = -1;
                    lmask = _mm256_loadu_si256((const __m256i*)m);
                }
                const __m256 x = _mm256_add_ps(_mm256_maskload_ps(&cu[i], lmask), vdx);
                const __m256 y = _mm256_add_ps(_mm256_maskload_ps(&cv_[i], lmask), vdy);
                const __m256 fnx = _mm256_maskload_ps(&cnx[i], lmask);
                const __m256 fny = _mm256_maskload_ps(&cny[i], lmask);
                const __m256 x0 = _mm256_floor_ps(x);
                const __m256 y0 = _mm256_floor_ps(y);
                const __m256 fx = _mm256_sub_ps(x, x0);
                const __m256 fy = _mm256_sub_ps(y, y0);
                const __m256i ix = _mm256_cvttps_epi32(x0);
                const __m256i iy = _mm256_cvttps_epi32(y0);
                __m256i idx = _mm256_add_epi32(_mm256_mullo_epi32(iy, vstride), ix);
                __m256i idx01 = _mm256_add_epi32(idx, vonei);
                __m256i idx10 = _mm256_add_epi32(idx, vstride);
                __m256i idx11 = _mm256_add_epi32(idx10, vonei);
                auto clampIdx = [&](__m256i v) {
                    return _mm256_min_epi32(_mm256_max_epi32(v, vzero), vmaxi);
                };
                idx = clampIdx(idx);
                idx01 = clampIdx(idx01);
                idx10 = clampIdx(idx10);
                idx11 = clampIdx(idx11);
                const __m256 gx00 = _mm256_i32gather_ps(gxp, idx, 4);
                const __m256 gx01 = _mm256_i32gather_ps(gxp, idx01, 4);
                const __m256 gx10 = _mm256_i32gather_ps(gxp, idx10, 4);
                const __m256 gx11 = _mm256_i32gather_ps(gxp, idx11, 4);
                const __m256 gy00 = _mm256_i32gather_ps(gyp, idx, 4);
                const __m256 gy01 = _mm256_i32gather_ps(gyp, idx01, 4);
                const __m256 gy10 = _mm256_i32gather_ps(gyp, idx10, 4);
                const __m256 gy11 = _mm256_i32gather_ps(gyp, idx11, 4);
                const __m256 omfx = _mm256_sub_ps(vone, fx);
                const __m256 omfy = _mm256_sub_ps(vone, fy);
                const __m256 w00 = _mm256_mul_ps(omfx, omfy);
                const __m256 w01 = _mm256_mul_ps(fx, omfy);
                const __m256 w10 = _mm256_mul_ps(omfx, fy);
                const __m256 w11 = _mm256_mul_ps(fx, fy);
                const __m256 gx = _mm256_add_ps(
                    _mm256_add_ps(_mm256_mul_ps(w00, gx00), _mm256_mul_ps(w01, gx01)),
                    _mm256_add_ps(_mm256_mul_ps(w10, gx10), _mm256_mul_ps(w11, gx11)));
                const __m256 gy = _mm256_add_ps(
                    _mm256_add_ps(_mm256_mul_ps(w00, gy00), _mm256_mul_ps(w01, gy01)),
                    _mm256_add_ps(_mm256_mul_ps(w10, gy10), _mm256_mul_ps(w11, gy11)));
                const __m256 mag2 = _mm256_add_ps(_mm256_mul_ps(gx, gx), _mm256_mul_ps(gy, gy));
                const __m256 mag = _mm256_sqrt_ps(mag2);
                __m256 c = _mm256_div_ps(
                    _mm256_add_ps(_mm256_mul_ps(gx, fnx), _mm256_mul_ps(gy, fny)), mag);
                if (metric != Metric::Signed)
                    c = _mm256_and_ps(c, absMask);
                const __m256 inb = _mm256_and_ps(
                    _mm256_and_ps(_mm256_cmp_ps(x, vone, _CMP_GE_OQ),
                                  _mm256_cmp_ps(y, vone, _CMP_GE_OQ)),
                    _mm256_and_ps(_mm256_cmp_ps(x, vhix, _CMP_LE_OQ),
                                  _mm256_cmp_ps(y, vhiy, _CMP_LE_OQ)));
                const __m256 magok = _mm256_cmp_ps(mag, vminMag, _CMP_GE_OQ);
                const __m256 vmask =
                    _mm256_and_ps(inb, _mm256_and_ps(magok, _mm256_castsi256_ps(lmask)));
                c = _mm256_and_ps(c, vmask);
                vacc = _mm256_add_ps(vacc, c);
                processed += cnt;
                // 水平求和（8 lane）用于提前终止
                __m128 lo = _mm256_castps256_ps128(vacc);
                __m128 hi = _mm256_extractf128_ps(vacc, 1);
                __m128 s4 = _mm_add_ps(lo, hi);
                s4 = _mm_hadd_ps(s4, s4);
                s4 = _mm_hadd_ps(s4, s4);
                const double ssum = (double)_mm_cvtss_f32(s4);
                if (target >= 0)
                {
                    const double upper =
                        (metric == Metric::Global)
                            ? (std::fabs(ssum) + (double)(N - processed)) / N
                            : (ssum + (double)(N - processed)) / N;
                    if (upper < target)
                        return -1.0;
                }
            }
            __m128 lo = _mm256_castps256_ps128(vacc);
            __m128 hi = _mm256_extractf128_ps(vacc, 1);
            __m128 s4 = _mm_add_ps(lo, hi);
            s4 = _mm_hadd_ps(s4, s4);
            s4 = _mm_hadd_ps(s4, s4);
            const double total = (double)_mm_cvtss_f32(s4);
            const double s = (metric == Metric::Global) ? std::fabs(total) / N : total / N;
            return std::max(0.0, std::min(1.0, s));
        }
#endif
        // 标量回退（非 AVX2 构建）
        for (int i = 0; i < nv; ++i)
        {
            const double x = (double)cu[i] + dx, y = (double)cv_[i] + dy;
            if (x >= 1 && y >= 1 && x <= field.w - 2 && y <= field.h - 2)
            {
                double ix, iy;
                field.sample(x, y, ix, iy);
                const double mag = std::sqrt(ix * ix + iy * iy);
                if (mag >= minMag)
                {
                    const double c =
                        (ix * (double)cnx[i] + iy * (double)cny[i]) / mag;
                    if (metric == Metric::Local)
                        sum += std::fabs(c);
                    else
                        sum += c;
                }
            }
            ++processed;
            if (target >= 0)
            {
                const double upper =
                    (metric == Metric::Global)
                        ? (std::fabs(sum) + (N - processed)) / N
                        : (sum + (N - processed)) / N;
                if (upper < target)
                    return -1.0;
            }
        }
        double s = (metric == Metric::Global) ? std::fabs(sum) / N : sum / N;
        return std::max(0.0, std::min(1.0, s));
    };

    const int daLo = searchAS ? -1 : 0, daHi = searchAS ? 1 : 0;
    const int dsLo = searchAS ? -1 : 0, dsHi = searchAS ? 1 : 0;
    for (int da = daLo; da <= daHi; ++da)
    {
        for (int ds = dsLo; ds <= dsHi; ++ds)
        {
            cv::Matx33d Hb;
            if (da == 0 && ds == 0)
            {
                Hb = H0;
            }
            else
            {
                const double sc = 1.0 + ds * scaleStep;
                if (sc <= 0.05)
                    continue;
                const double ang = da * angleStep;
                const double ca = std::cos(ang), sa = std::sin(ang);
                const cv::Matx33d R(ca, sa, 0, -sa, ca, 0, 0, 0, 1);
                const cv::Matx33d S(sc, 0, 0, 0, sc, 0, 0, 0, 1);
                Hb = Tp * R * S * Tn * H0;
            }
            prepare(Hb);
            for (int dy = -2; dy <= 2; ++dy)
                for (int dx = -2; dx <= 2; ++dx)
                {
                    if (dx == 0 && dy == 0)
                        continue;
                    const double s = eval(dx, dy, best);
                    if (s > best)
                    {
                        best = s;
                        bestH = cv::Matx33d(1, 0, dx, 0, 1, dy, 0, 0, 1) * Hb;
                    }
                }
        }
    }
    Hout = bestH;
    scoreOut = best;
    return true;
}

std::vector<Match> findHalconImpl(const Model& model, const cv::Mat& imageIn,
                                  const FindParams& fp, bool calibrated,
                                  double partWindowBase = 8.0)
{
    const double tStart = nowMs();
    const bool tdbg = debugEnabled() || std::getenv("PDM_TIMING") != nullptr;
    if (!model.valid)
        throw std::runtime_error("planarDeform: invalid model");
    cv::Mat gray = toGray(imageIn);
    cv::Mat working = calibrated ? rectifyImage(gray, model.cam, model.camRect) : gray;
    // expand_border*：把搜索域向四周扩展（复制边界像素），允许模型部分
    // 移出图像时仍能匹配。输出坐标统一减去扩展量。
    // 扩展量向上取整到 2^top 的倍数，保证每一层金字塔的平移都是整数像素，
    // 层与层之间的 H 换算才严格成立。
    const FindParams::GenParams& gp = fp.gen;
    int useLevels = fp.numLevels > 0 ? fp.numLevels : (int)model.shape.levels.size();
    useLevels = std::max(1, std::min(useLevels, (int)model.shape.levels.size()));
    const int top = useLevels - 1;
    auto alignPad = [top](int v) {
        const int a = 1 << std::max(0, top);
        v = std::max(0, v);
        return ((v + a - 1) / a) * a;
    };
    const int padL = alignPad(gp.expandBorderLeft);
    const int padT = alignPad(gp.expandBorderTop);
    const int padR = alignPad(gp.expandBorderRight);
    const int padB = alignPad(gp.expandBorderBottom);
    const bool padded = (padL | padT | padR | padB) != 0;
    if (padded)
    {
        cv::Mat pd;
        cv::copyMakeBorder(working, pd, padT, padB, padL, padR, cv::BORDER_REPLICATE);
        working = pd;
    }
    // reduce_domain：结果过滤用（模型原点必须落在域内）。标定版按同一
    // 校正网格对 mask 做最近邻重采样。
    cv::Mat searchMaskWork;
    if (!fp.searchMask.empty())
    {
        searchMaskWork = fp.searchMask;
        if (searchMaskWork.channels() > 1)
            cv::cvtColor(searchMaskWork, searchMaskWork, cv::COLOR_BGR2GRAY);
        if (calibrated)
        {
            cv::Mat mapX, mapY, mm;
            buildRectMaps(model.cam, model.camRect, mapX, mapY);
            cv::remap(searchMaskWork, mm, mapX, mapY, cv::INTER_NEAREST,
                      cv::BORDER_CONSTANT, cv::Scalar(0));
            searchMaskWork = mm;
        }
        if (searchMaskWork.type() != CV_8U)
            searchMaskWork.convertTo(searchMaskWork, CV_8U);
    }
    const double tRect = nowMs();

    std::vector<cv::Mat> pyr(useLevels);
    pyr[0] = working;
    for (int l = 1; l < useLevels; ++l)
        cv::pyrDown(pyr[l - 1], pyr[l]);
    std::vector<EdgeField> fields(useLevels);
    for (int l = 0; l < useLevels; ++l)
        fields[l].build(pyr[l]);
    const double tField = nowMs();

    const Metric metric = parseMetric(model.shape.metric);
    const double minMag0 = std::max(2.0, model.shape.minContrastUsed * 0.5);
    const std::vector<std::vector<int>> orders = buildScoreOrder(model);
    const std::vector<LevelBox> boxes = buildLevelBoxes(model);

    int topMatches = 20;
    if (const char* e = std::getenv("PDM_HALCON_TOP"))
        topMatches = std::max(1, std::atoi(e));
    if (gp.topLevelMatches > 0)
        topMatches = std::max(1, gp.topLevelMatches);

    std::vector<shapeMatch::Match> coarse;
    try
    {
        double coarseFactor = 1.0;
        if (const char* e = std::getenv("PDM_HALCON_COARSE_FACTOR"))
            coarseFactor = std::max(0.2, std::atof(e));
        const double coarseMin = std::max(0.2, fp.minScore * coarseFactor);
        coarse = shapeMatch::FindAnisoShapeModelCoarse(
            working, model.shape, fp.angleStart, fp.angleExtent, fp.scaleRMin, fp.scaleRMax,
            fp.scaleCMin, fp.scaleCMax, coarseMin, fp.greediness, useLevels, topMatches,
            gp.angleStep, gp.scaleRStep, gp.scaleCStep);
    }
    catch (std::exception& e)
    {
        if (debugEnabled())
            std::fprintf(stderr, "[pdm] coarse find failed: %s\n", e.what());
        return {};
    }
    const double tCoarse = nowMs();

    struct Track
    {
        cv::Matx33d H;
        double score = -1;
        RefineResult refine;
        shapeMatch::Match base;
    };

    // 每层阈值：minScore · (0.9 + 0.1·minScore)^剩余层数
    auto levelThresh = [&](int level) {
        const double base = 0.9 + 0.1 * fp.minScore;
        return std::max(0.30, std::min(fp.minScore, fp.minScore * std::pow(base, (double)level)));
    };

    int maxTrackIter = 1;
    if (const char* e = std::getenv("PDM_HALCON_ITER"))
        maxTrackIter = std::max(1, std::atoi(e));
    if (gp.maxTrackIter > 0)
        maxTrackIter = std::max(1, gp.maxTrackIter);
    double pcWBase = partWindowBase;
    if (const char* e = std::getenv("PDM_HALCON_PC_W"))
        pcWBase = std::max(2.0, std::atof(e));
    int perLevelCap = 24;
    if (const char* e = std::getenv("PDM_HALCON_CAP"))
        perLevelCap = std::max(4, std::atoi(e));
    static const bool trackRefine = std::getenv("PDM_HALCON_NOOPT") == nullptr;
    static const bool asEnabled = std::getenv("PDM_HALCON_AS") != nullptr;
    static const bool asTopOnly = std::getenv("PDM_HALCON_AS_TOP") != nullptr;
    const bool localSearchOn = gp.localSearch != 0;
    // least_squares 迭代数（对应 subpixel 字符串；HALCON 的
    // least_squares_N 可到 100，这里按法向半径序列截断）。
    int subpixelIters = 6;
    {
        const std::string& sp = fp.subpixel;
        if (sp == "none" || sp == "false")
            subpixelIters = 0;
        else if (sp == "interpolation" || sp == "true")
            subpixelIters = 1;
        else if (sp == "least_squares")
            subpixelIters = 3;
        else if (sp == "least_squares_high")
            subpixelIters = 4;
        else if (sp == "least_squares_very_high")
            subpixelIters = 6;
        else if (sp.rfind("least_squares_", 0) == 0)
            subpixelIters = std::max(1, std::min(8, std::atoi(sp.c_str() + 14)));
        if (gp.subpixelLevels > 0)
            subpixelIters = std::max(1, std::min(8, gp.subpixelLevels));
    }

    // HALCON 式候选表：逐层处理——每层先并行细化所有候选，再按分数
    // 过滤、按位置 NMS、限量，只有存活者进入下一层。
    std::vector<Track> cur;
    cur.reserve(coarse.size());
    for (const auto& c : coarse)
    {
        Track t;
        t.base = c;
        t.H = affineHomography(c);
        t.score = c.score;
        cur.push_back(t);
    }
    const bool trace = std::getenv("PDM_HALCON_TRACE") != nullptr;
    if (trace)
    {
        std::fprintf(stderr, "[pdm] coarse candidates (top level, origin = H(0,0)):\n");
        for (size_t i = 0; i < cur.size(); ++i)
        {
            double u = 0, v = 0, w = 0;
            projectH(cur[i].H, 0, 0, u, v, w);
            std::fprintf(stderr, "[pdm]   #%zu s=%.4f origin=(%.2f,%.2f) ang=%.4f sr=%.4f sc=%.4f\n",
                         i, cur[i].score, u, v, cur[i].base.angle, cur[i].base.scaleRow,
                         cur[i].base.scaleCol);
        }
    }

    double lvlMs[8] = {0, 0, 0, 0, 0, 0, 0, 0};
    for (int level = top; level >= 0; --level)
    {
        const auto& pts = model.shape.levels[level].points;
        if (pts.empty())
        {
            cur.clear();
            break;
        }
        const double minMag = std::max(1.0, minMag0 * std::pow(0.5, (double)level));
        const double angStep =
            model.shape.levels[level].angleStep > 0
                ? model.shape.levels[level].angleStep
                : (model.shape.angleStep > 0
                       ? model.shape.angleStep * (double)(1 << level)
                       : 0.05 * (double)(1 << level));
        const double scaleStep =
            model.shape.levels[level].scaleStep > 0
                ? model.shape.levels[level].scaleStep
                : std::max(0.01, 0.02 * (double)(1 << level));
        const double cell = std::max(5.0, 12.0 / std::pow(1.5, (double)level));
        const double W = std::max(2.0, pcWBase / (double)(1 << level));
        const bool searchAS = asEnabled && (!asTopOnly || level == top);
        const bool rigidLevel = gp.rigidUntilLevel >= 0 && level >= gp.rigidUntilLevel;
        const double smoothSigma =
            gp.deformationSmoothness > 0
                ? std::max(1.0, gp.deformationSmoothness / (double)(1 << level))
                : 0.0;

        const double tL = nowMs();
        const int nc = (int)cur.size();
        std::vector<Track> next(nc);
#ifdef _OPENMP
        const int nth = std::max(1, std::min(omp_get_max_threads(), nc));
#else
        const int nth = 1;
#endif
#pragma omp parallel for schedule(dynamic) num_threads(nth)
        for (int ci = 0; ci < nc; ++ci)
        {
            Track t = cur[ci];
            if (level < top)
                t.H = levelToFiner(t.H);
            cv::Matx33d H = t.H;
            cv::Matx33d bestH = H;
            double bestScore = -1;
            double prev = -1;
            static const bool noParts = std::getenv("PDM_HALCON_NOPARTS") != nullptr;
            const double cellUse = noParts ? 1e6 : cell;
            for (int it = 0; it < maxTrackIter; ++it)
            {
                if (!trackRefine)
                {
                    bestScore = scoreEarly(model, fields[level], level, H, metric, minMag, -1.0,
                                           orders[level]);
                    bestH = H;
                    break;
                }
                cv::Matx33d Hl;
                double sl = -1;
                if (!localSearchAtLevel(model, fields[level], level, H, metric, minMag,
                                        angStep, scaleStep, orders[level], Hl, sl, searchAS))
                {
                    Hl = H;
                    sl = scoreEarly(model, fields[level], level, H, metric, minMag, -1.0,
                                    orders[level]);
                }
                cv::Matx33d Hp;
                double sp = -1;
                if (!noParts && !rigidLevel && localSearchOn &&
                    refinePartsCoarse(model, fields[level], Hl, metric, minMag, Hp, sp, level,
                                      W, cellUse, 4, 1, smoothSigma) &&
                    sp > sl)
                {
                    Hl = Hp;
                    sl = sp;
                }
                if (sl > bestScore)
                {
                    bestScore = sl;
                    bestH = Hl;
                }
                H = Hl;
                if (gp.stopThreshold >= 0 && sl >= gp.stopThreshold)
                    break;
                if (sl <= prev + 1e-4)
                    break;
                prev = sl;
            }
            t.H = bestH;
            t.score = bestScore > 0
                          ? bestScore
                          : scoreEarly(model, fields[level], level, H, metric, minMag, -1.0,
                                       orders[level]);
            next[ci] = t;
        }
        lvlMs[level] += nowMs() - tL;

        // 按该层阈值过滤（top_min_score 可抬高顶层门槛）并应用畸变约束
        double thr = levelThresh(level);
        if (level == top && gp.topMinScore >= 0)
            thr = std::max(thr, gp.topMinScore);
        std::vector<Track> alive;
        alive.reserve(next.size());
        for (const Track& t : next)
            if (t.score >= thr && distortionOk(t.H, gp, boxes[level]))
                alive.push_back(t);

        // 按分数排序 + 位置/角度/尺度 NMS + 限量（HALCON 候选表语义）
        auto candKey = [](const cv::Matx33d& H, double& u, double& v, double& ang, double& sc) {
            double w;
            if (!projectH(H, 0, 0, u, v, w) || w <= 0)
                return false;
            u /= w;
            v /= w;
            const cv::Matx22d J = jacobianH(H, 0, 0);
            sc = std::sqrt(std::fabs(J(0, 0) * J(1, 1) - J(0, 1) * J(1, 0)));
            ang = std::atan2(-J(1, 0), J(0, 0));
            return true;
        };
        static const bool nmsEnabled = std::getenv("PDM_HALCON_NMS") == nullptr;
        int nmsK = 4; // 每个位置邻域最多保留几个候选（不同角度/尺度）
        if (const char* e = std::getenv("PDM_HALCON_NMS_K"))
            nmsK = std::max(1, std::atoi(e));
        std::sort(alive.begin(), alive.end(),
                  [](const Track& a, const Track& b) { return a.score > b.score; });
        std::vector<Track> kept;
        kept.reserve(std::min((size_t)perLevelCap, alive.size()));
        for (const Track& t : alive)
        {
            bool dup = false;
            if (nmsEnabled)
            {
                double u1, v1, a1, s1;
                if (!candKey(t.H, u1, v1, a1, s1))
                    continue;
                int near = 0;
                for (const Track& k : kept)
                {
                    double u2, v2, a2, s2;
                    if (!candKey(k.H, u2, v2, a2, s2))
                        continue;
                    if (std::hypot(u1 - u2, v1 - v2) <= 1.5)
                        ++near;
                }
                // 同一位置邻域只保留分数最高的 nmsK 个；不同角度/尺度的
                // 候选可以走向不同的局部最优，不能一律去重。
                dup = near >= nmsK;
            }
            if (!dup)
                kept.push_back(t);
            if ((int)kept.size() >= perLevelCap)
                break;
        }
        cur.swap(kept);
        if (trace)
        {
            std::fprintf(stderr, "[pdm] level %d survivors:", level);
            for (const Track& t : cur)
            {
                double u = 0, v = 0, w = 0;
                projectH(t.H, 0, 0, u, v, w);
                std::fprintf(stderr, " [%.1f,%.1f|%.3f]", u, v, t.score);
            }
            std::fprintf(stderr, "\n");
        }
        if (debugEnabled())
            std::fprintf(stderr, "[pdm] level %d cand=%d alive=%zu kept=%zu (%.1fms, %d threads)\n",
                         level, nc, alive.size(), cur.size(), nowMs() - tL, nth);
        if (cur.empty())
            break;
    }

    // 0 层：逐点/亚像素细化。各候选相互独立，按候选并行（内层
    // collectCorrespondences 在并行区域内自动退回单线程）。
    std::vector<Track> tracks;
    tracks.reserve(cur.size());
    {
        const int ncur = (int)cur.size();
        std::vector<Track> fin(ncur);
        std::vector<char> ok(ncur, 0);
#ifdef _OPENMP
        const int nthF = std::getenv("PDM_NO_PARALLEL_FINAL")
                             ? 1
                             : std::max(1, std::min(omp_get_max_threads(), ncur));
#else
        const int nthF = 1;
#endif
#pragma omp parallel for schedule(dynamic) num_threads(nthF)
        for (int ci = 0; ci < ncur; ++ci)
        {
            Track t = cur[ci];
            cv::Matx33d Hf = t.H;
            // HALCON 语义：分数在亚像素最小二乘之前确定（subpixel 只改位姿，
            // 不影响 score）。这里记录细化前的分数用于过滤/输出。
            // PDM_SCORE_AFTER_SUBPIXEL=1 可切回“细化后重算分数”做 A/B。
            static const bool scoreAfter =
                std::getenv("PDM_SCORE_AFTER_SUBPIXEL") != nullptr;
            double fs =
                scoreHomography(model, fields[0].gx, fields[0].gy, Hf, metric, minMag0).score;
            RefineResult rr = t.refine;
            if (subpixelIters > 0)
            {
                rr = refineHomography(model, fields[0], pyr[0], Hf, metric, minMag0,
                                      subpixelIters);
                if (scoreAfter)
                    fs = scoreHomography(model, fields[0].gx, fields[0].gy, Hf, metric,
                                         minMag0)
                             .score;
            }
            if (fs < fp.minScore || !distortionOk(Hf, gp, boxes[0]))
            {
                if (trace || debugEnabled())
                {
                    double u = 0, v = 0, w = 0;
                    projectH(Hf, 0, 0, u, v, w);
                    std::fprintf(stderr,
                                 "[pdm] final drop score %.4f (top %.4f) at (%.2f,%.2f)\n", fs,
                                 t.base.score, u, v);
                }
                continue;
            }
            t.H = Hf;
            t.score = fs;
            t.refine = rr;
            fin[ci] = t;
            ok[ci] = 1;
            if (trace || debugEnabled())
            {
                double u = 0, v = 0, w = 0;
                projectH(Hf, 0, 0, u, v, w);
                std::fprintf(stderr,
                             "[pdm] track kept top=%.4f -> final=%.4f at (%.2f,%.2f)\n",
                             t.base.score, fs, u, v);
            }
        }
        for (int ci = 0; ci < ncur; ++ci)
            if (ok[ci])
                tracks.push_back(fin[ci]);
    }
    const double tTrack = nowMs();

    // 过滤 + 排序 + NMS + 位姿输出（与 findImpl 一致）
    const double minMag = std::max(2.0, model.shape.minContrastUsed * 0.5);
    std::vector<Match> out;
    std::sort(tracks.begin(), tracks.end(),
              [](const Track& a, const Track& b) { return a.score > b.score; });
    std::vector<Track> kept;
    for (const auto& t : tracks)
    {
        if (t.score < fp.minScore)
            continue;
        // angle_change_restriction / aniso_scale_change_restriction：
        // 相对基础各向异性匹配的仿射，限制附加投影带来的角度/比例变化。
        if (fp.angleChangeRestriction >= 0 || fp.anisoScaleChangeRestriction >= 0)
        {
            const double ca = std::cos(t.base.angle), sa = std::sin(t.base.angle);
            cv::Matx22d A0(ca * t.base.scaleCol, sa * t.base.scaleRow,
                           -sa * t.base.scaleCol, ca * t.base.scaleRow);
            if (!distortionOk(t.H, gp, boxes[0], fp.angleChangeRestriction,
                              fp.anisoScaleChangeRestriction, &A0))
                continue;
        }
        // reduce_domain 语义的结果过滤：模型原点必须落在搜索掩膜内。
        if (!searchMaskWork.empty())
        {
            double u = 0, v = 0, w = 0;
            if (!projectH(t.H, 0, 0, u, v, w) || w <= 0)
                continue;
            const double ux = u / w - padL, vy = v / w - padT;
            if (ux < 0 || vy < 0 || ux >= searchMaskWork.cols - 1 ||
                vy >= searchMaskWork.rows - 1)
                continue;
            if (searchMaskWork.at<uchar>((int)std::lround(vy), (int)std::lround(ux)) == 0)
                continue;
        }
        bool dup = false;
        if (fp.maxOverlap < 1.0)
        {
            try
            {
                const auto pa = projectAll(model, t.H);
                for (const auto& k : kept)
                {
                    const auto pb = projectAll(model, k.H);
                    if (overlapOf(pa, pb) > fp.maxOverlap)
                    {
                        dup = true;
                        break;
                    }
                }
            }
            catch (cv::Exception&)
            {
                dup = false;
            }
        }
        if (dup)
            continue;
        kept.push_back(t);
        if (fp.numMatches > 0 && (int)kept.size() >= fp.numMatches)
            break;
    }
    for (size_t i = 0; i < kept.size(); ++i)
    {
        Match m;
        m.score = kept[i].score;
        // 内部坐标含 expand_border 的填充偏移，输出前减掉。
        const cv::Matx33d Tpad(1, 0, -padL, 0, 1, -padT, 0, 0, 1);
        const cv::Matx33d Hout =
            Tpad * kept[i].H * cv::Matx33d(1, 0, 0.5, 0, 1, 0.5, 0, 0, 1);
        m.homMat2D = Hout;
        if (calibrated)
        {
            if (!homographyToPose(model, Hout, m.pose))
                continue;
            estimateCovPose(model, Hout, kept[i].refine, m.covPose,
                            gp.covariances ? m.covPoseMatrix : nullptr);
            m.covPoseCovariance = gp.covariances;
        }
        else
        {
            m.pose = Pose{};
            for (int k = 0; k < 6; ++k)
                m.covPose[k] = 0;
        }
        m.base = kept[i].base;
        m.timeMs = (i == 0) ? (nowMs() - tStart) : 0.0;
        out.push_back(m);
    }
    const double totalMs = nowMs() - tStart;
    if (tdbg)
        std::fprintf(stderr,
                     "[pdm] halcon timing total=%.2fms rectify=%.2f fields=%.2f coarse=%.2f "
                     "track=%.2f (l0=%.1f l1=%.1f l2=%.1f l3=%.1f) ncoarse=%zu kept=%zu\n",
                     totalMs, tRect - tStart, tField - tRect, tCoarse - tField,
                     tTrack - tCoarse, lvlMs[0], lvlMs[1], lvlMs[2], lvlMs[3],
                     coarse.size(), kept.size());
    return out;
}

} // namespace

// ------------------------------------------------------------------ 公开接口

Camera Camera::FromHalconTuple(const std::vector<double>& t, const std::string& type)
{
    if (type != "area_scan_division" && !type.empty())
        throw std::invalid_argument("planarDeform: only area_scan_division is supported");
    if (t.size() < 8)
        throw std::invalid_argument("planarDeform: Camera tuple needs 8 values");
    Camera c;
    c.focus = t[0];
    c.kappa = t[1];
    c.sx = t[2];
    c.sy = t[3];
    c.cx = t[4];
    c.cy = t[5];
    c.width = (int)std::lround(t[6]);
    c.height = (int)std::lround(t[7]);
    return c;
}

std::vector<double> Camera::ToHalconTuple() const
{
    return {focus, kappa, sx, sy, cx, cy, (double)width, (double)height};
}

cv::Matx33d Pose::Rotation() const
{
    return rotX(rx * kDeg2Rad) * rotY(ry * kDeg2Rad) * rotZ(rz * kDeg2Rad);
}

Pose Pose::FromRotationTranslation(const cv::Matx33d& R, const cv::Vec3d& t)
{
    Pose p;
    p.x = t[0];
    p.y = t[1];
    p.z = t[2];
    const double sy = std::max(-1.0, std::min(1.0, R(0, 2)));
    p.ry = std::asin(sy);
    p.rx = std::atan2(-R(1, 2), R(2, 2));
    p.rz = std::atan2(-R(0, 1), R(0, 0));
    p.rx = wrapDeg(p.rx * kRad2Deg);
    p.ry = wrapDeg(p.ry * kRad2Deg);
    p.rz = wrapDeg(p.rz * kRad2Deg);
    return p;
}

Pose Pose::FromHalconTuple(const std::vector<double>& t)
{
    if (t.size() < 6)
        throw std::invalid_argument("planarDeform: Pose tuple needs 7 values");
    Pose p;
    p.x = t[0];
    p.y = t[1];
    p.z = t[2];
    p.rx = t[3];
    p.ry = t[4];
    p.rz = t[5];
    return p;
}

std::vector<double> Pose::ToHalconTuple() const
{
    return {x, y, z, rx, ry, rz, 0.0};
}

Model CreatePlanarUncalibModel(const cv::Mat& templ, const CreateParams& params)
{
    return buildModel(templ, params, false);
}

Model CreatePlanarCalibModel(const cv::Mat& templ, const CreateParams& params)
{
    if (params.cam.focus <= 0 || params.cam.width <= 0)
        throw std::invalid_argument("planarDeform: calibrated model needs a valid camera");
    return buildModel(templ, params, true);
}

namespace
{
bool halconPathEnabled()
{
    const char* e = std::getenv("PDM_HALCON");
    return !(e && std::atoi(e) == 0);
}

std::vector<Match> findWithFallback(const Model& model, const cv::Mat& image,
                                    const FindParams& params, bool calibrated)
{
    if (!halconPathEnabled())
        return findImpl(model, image, params, calibrated);
    // 主遍：小 part 窗口（快）。没有任何结果时用大窗口重跑一遍，
    // 对应低分/大位移候选（车门 05）。
    std::vector<Match> out = findHalconImpl(model, image, params, calibrated, 8.0);
    if (out.empty() && params.minScore > 0.3 &&
        std::getenv("PDM_HALCON_NOFALLBACK") == nullptr)
    {
        if (debugEnabled())
            std::fprintf(stderr, "[pdm] halcon fallback: big part window\n");
        out = findHalconImpl(model, image, params, calibrated, 20.0);
    }
    // 自适应加深：低分单实例结果用 max_track_iter=2 再跟踪一遍。HALCON 的
    // 默认 max_track_iter=6，逐层多轮 part 搜索能把困难样本推到更好的
    // 局部最优；但对我们所有候选统一加深会丢掉 05（part 搜索过冲），
    // 因此只在主遍分数偏低时作为第二意见，取分数更高者。
    // 仅当分数明显高于 MinScore（>2%）时才值得加深；勉强过线的结果
    // （如车门 05）再跟踪一遍不会改善，直接跳过以省时。
    if (!out.empty() && out.size() == 1 && out[0].score < 0.85 &&
        out[0].score > params.minScore + 0.02 &&
        std::getenv("PDM_HALCON_NODEEP") == nullptr)
    {
        FindParams fp2 = params;
        fp2.gen.maxTrackIter = std::max(fp2.gen.maxTrackIter, 2);
        std::vector<Match> out2 = findHalconImpl(model, image, fp2, calibrated, 8.0);
        if (!out2.empty() && out2[0].score > out[0].score + 0.01)
        {
            if (debugEnabled())
                std::fprintf(stderr, "[pdm] deep track %.4f -> %.4f\n", out[0].score,
                             out2[0].score);
            out.swap(out2);
        }
    }
    return out;
}
} // namespace

std::vector<Match> FindPlanarUncalib(const Model& model, const cv::Mat& image,
                                     const FindParams& params)
{
    return findWithFallback(model, image, params, false);
}

std::vector<Match> FindPlanarCalib(const Model& model, const cv::Mat& image,
                                   const FindParams& params)
{
    return findWithFallback(model, image, params, true);
}

std::vector<cv::Point2f> ProjectModelPoints(const Model& model, const cv::Matx33d& H, int level)
{
    std::vector<cv::Point2f> out;
    if (level < 0 || level >= (int)model.shape.levels.size())
        return out;
    for (const auto& p : model.shape.levels[level].points)
    {
        double u, v, w;
        if (projectH(H, p.col, p.row, u, v, w) && w > 0)
            out.emplace_back((float)u, (float)v);
    }
    return out;
}

double ScoreAtHomography(const Model& model, const cv::Mat& image,
                         const cv::Matx33d& H, const std::string& metric,
                         double minContrast)
{
    return ScoreAtHomographyLevel(model, image, H, 0, metric, minContrast);
}

double ScoreAtHomographyLevel(const Model& model, const cv::Mat& image,
                              const cv::Matx33d& H, int level,
                              const std::string& metric, double minContrast)
{
    EdgeField f;
    f.build(image);
    const double base = minContrast > 0 ? minContrast : std::max(2.0, model.shape.minContrastUsed * 0.5);
    const double minMag = std::max(1.0, base * std::pow(0.5, (double)std::max(0, level)));
    return scoreHomography(model, f.gx, f.gy, H, parseMetric(metric), minMag,
                           std::max(0, level)).score;
}

PartScoreResult ScorePartsAtHomography(const Model& model, const cv::Mat& image,
                                       const cv::Matx33d& H, int level,
                                       const std::string& metric, double window,
                                       double cell, int minPts)
{
    PartScoreResult out;
    if (!model.valid || level < 0 || level >= (int)model.shape.levels.size())
        return out;
    Metric m = parseMetric(metric);
    cv::Mat work = toGray(image);
    for (int l = 0; l < level; ++l)
        cv::pyrDown(work, work);
    EdgeField f;
    f.build(work);
    const double minMag = std::max(1.0, std::max(2.0, model.shape.minContrastUsed * 0.5) *
                                            std::pow(0.5, (double)level));
    const double W = window > 0 ? window : std::max(2.0, 8.0 / (double)(1 << level));
    const std::vector<CoarsePart> parts = buildCoarseParts(model, level, cell, minPts);
    if (parts.empty())
        return out;
    const auto& pts = model.shape.levels[level].points;
    const double step = std::max(0.5, W / 8.0);
    const int nGrid = (int)std::floor(W / step + 1e-9);
    out.parts = (int)parts.size();

    double wsum = 0, ssum = 0;
    int good = 0;
    std::vector<cv::Vec2d> src, dst;
    std::vector<double> wgt;
    for (const CoarsePart& part : parts)
    {
        const int np = (int)part.idx.size();
        std::vector<double> qx(np), qy(np), nx(np), ny(np);
        bool ok = true;
        for (int k = 0; k < np; ++k)
        {
            const auto& p = pts[part.idx[k]];
            double u, v, wq;
            if (!projectH(H, p.col, p.row, u, v, wq) || wq <= 0)
            {
                ok = false;
                break;
            }
            const cv::Matx22d J = jacobianH(H, p.col, p.row);
            const cv::Vec2d n = normalTransform(J, cv::Vec2d(p.dCol, p.dRow));
            if (n[0] == 0 && n[1] == 0)
            {
                ok = false;
                break;
            }
            qx[k] = u;
            qy[k] = v;
            nx[k] = n[0];
            ny[k] = n[1];
        }
        if (!ok)
        {
            wsum += np;
            continue;
        }
        auto eval = [&](double dx, double dy) -> double {
            double sum = 0;
            int inside = 0;
            for (int k = 0; k < np; ++k)
            {
                const double x = qx[k] + dx, y = qy[k] + dy;
                if (x < 1 || y < 1 || x > f.w - 2 || y > f.h - 2)
                    continue;
                ++inside;
                double ix, iy;
                f.sample(x, y, ix, iy);
                const double mag = std::sqrt(ix * ix + iy * iy);
                if (mag < minMag)
                    continue;
                double s = (ix * nx[k] + iy * ny[k]) / mag;
                if (m != Metric::Signed)
                    s = std::fabs(s);
                if (s > 0)
                    sum += s;
            }
            return np > 0 ? sum / (double)np : 0.0;
        };
        double best = -1e30, bdx = 0, bdy = 0;
        const double tieEps = 0.01;
        for (int gy = -nGrid; gy <= nGrid; ++gy)
            for (int gx = -nGrid; gx <= nGrid; ++gx)
            {
                const double dx = gx * step, dy = gy * step;
                const double val = eval(dx, dy);
                const double d2 = dx * dx + dy * dy;
                if (val > best + tieEps ||
                    (val >= best - tieEps && d2 < bdx * bdx + bdy * bdy))
                {
                    if (val > best)
                        best = val;
                    bdx = dx;
                    bdy = dy;
                }
            }
        if (best < 0)
            best = 0;
        wsum += np;
        ssum += best * np;
        out.usedPoints += np;
        if (best >= 0.5)
            ++good;
        const double w = std::max(0.05, best);
        for (int k = 0; k < np; ++k)
        {
            src.emplace_back(qx[k], qy[k]);
            dst.emplace_back(qx[k] + bdx, qy[k] + bdy);
            wgt.push_back(w);
        }
    }
    out.score = wsum > 0 ? ssum / wsum : 0.0;
    out.goodFraction = parts.empty() ? 0.0 : (double)good / (double)parts.size();
    cv::Matx33d G;
    if (fitHomographyDLT(src, dst, wgt, G))
    {
        out.refined = G * H;
        out.refinedOk = true;
        const cv::Mat& gx = f.gx;
        const cv::Mat& gy = f.gy;
        out.refinedScore = scoreHomography(model, gx, gy, out.refined, m, minMag, level).score;
    }
    return out;
}

cv::Mat RectifyImageForModel(const Model& model, const cv::Mat& image)
{
    if (!model.calibrated)
        return toGray(image);
    return rectifyImage(toGray(image), model.cam, model.camRect);
}

} // namespace planarDeform
} // namespace match
