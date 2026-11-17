// planar deformable matching 的测试 / 对照工具（配 HALCON 20.11 参考程序）。
//
// 用法示例（发动机，标定）：
//   planarDeformTest --mode calib --templ engine_full.png --mask engine_mask.png
//     --cam 0.0124068,-268.149,9.30326e-6,9.3e-6,290.95,268.404,640,512
//     --pose 0.025914315110501206,0.010701862970079365,0.86931178965666323,1.3930502229454766,357.79109826937116,356.79686660698394,0
//     --dir <images> --glob engine_parts_ --limit 25
//     --num-levels 3 --scale-r-min 1 --scale-r-max 1 --scale-c-min 1 --scale-c-max 1
//     --f-angle-start 0 --f-angle-extent 6.283185307179586 --min-score 0.65
//     --num-matches 0 --max-overlap 0 --f-num-levels 3 --greediness 0.75
//     --out-csv engine_ours.csv
//
// 与参考程序同名参数一一对应；角度单位统一为弧度。

#include "planarDeformMatch.h"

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

using namespace match::planarDeform;

static std::vector<double> parseList(const std::string& s)
{
    std::vector<double> out;
    std::string cur;
    for (char c : s)
    {
        if (c == ',' || c == ' ')
        {
            if (!cur.empty())
            {
                out.push_back(std::atof(cur.c_str()));
                cur.clear();
            }
        }
        else
            cur.push_back(c);
    }
    if (!cur.empty())
        out.push_back(std::atof(cur.c_str()));
    return out;
}

int main(int argc, char** argv)
{
    std::string mode = "uncalib", templPath, maskPath, dir, glob = "*.png", csv;
    std::string camStr, poseStr, evalImage, evalHStr, evalHpixStr, evalPoseStr;
    std::string evalAffineStr, searchMaskPath;
    std::vector<std::pair<std::string, std::string>> genParams;
    int evalLevel = 0, limit = 0, repeat = 1, start = 1;
    double evalGrid = 0.0, evalGridStep = 1.0, evalPartW = -1.0;
    double evalScaleX = 1.0, evalScaleY = 1.0;
    CreateParams cp;
    FindParams fp;
    fp.minScore = 0.65;
    fp.numMatches = 0;
    fp.maxOverlap = 0;
    fp.greediness = 0.75;
    fp.numLevels = 0;
    fp.angleStart = 0;
    fp.angleExtent = 2 * kPi;
    for (int i = 1; i < argc; ++i)
    {
        std::string s = argv[i];
        auto next = [&]() { return std::string(argv[++i]); };
        if (s == "--mode") mode = next();
        else if (s == "--templ") templPath = next();
        else if (s == "--mask") maskPath = next();
        else if (s == "--dir") dir = next();
        else if (s == "--glob") glob = next();
        else if (s == "--limit") limit = std::atoi(next().c_str());
        else if (s == "--start") start = std::max(1, std::atoi(next().c_str()));
        else if (s == "--repeat") repeat = std::max(1, std::atoi(next().c_str()));
        else if (s == "--cam") camStr = next();
        else if (s == "--pose") poseStr = next();
        else if (s == "--num-levels") cp.numLevels = std::atoi(next().c_str());
        else if (s == "--angle-start") cp.angleStart = std::atof(next().c_str());
        else if (s == "--angle-extent") cp.angleExtent = std::atof(next().c_str());
        else if (s == "--angle-step") cp.angleStep = std::atof(next().c_str());
        else if (s == "--scale-r-step") cp.scaleRStep = std::atof(next().c_str());
        else if (s == "--scale-c-step") cp.scaleCStep = std::atof(next().c_str());
        else if (s == "--scale-r-min") cp.scaleRMin = std::atof(next().c_str());
        else if (s == "--scale-r-max") cp.scaleRMax = std::atof(next().c_str());
        else if (s == "--scale-c-min") cp.scaleCMin = std::atof(next().c_str());
        else if (s == "--scale-c-max") cp.scaleCMax = std::atof(next().c_str());
        else if (s == "--optimization") cp.optimization = next();
        else if (s == "--metric") cp.metric = next();
        else if (s == "--min-contrast") cp.minContrast = std::atof(next().c_str());
        else if (s == "--contrast")
        {
            auto v = parseList(next());
            if (v.size() >= 1) cp.contrastLow = v[0];
            if (v.size() >= 2) cp.contrastHigh = v[1];
        }
        else if (s == "--part-size") cp.partSize = next();
        else if (s == "--min-size") cp.minSize = std::atoi(next().c_str());
        else if (s == "--f-angle-start") fp.angleStart = std::atof(next().c_str());
        else if (s == "--f-angle-extent") fp.angleExtent = std::atof(next().c_str());
        else if (s == "--f-scale-r-min") fp.scaleRMin = std::atof(next().c_str());
        else if (s == "--f-scale-r-max") fp.scaleRMax = std::atof(next().c_str());
        else if (s == "--f-scale-c-min") fp.scaleCMin = std::atof(next().c_str());
        else if (s == "--f-scale-c-max") fp.scaleCMax = std::atof(next().c_str());
        else if (s == "--min-score") fp.minScore = std::atof(next().c_str());
        else if (s == "--num-matches") fp.numMatches = std::atoi(next().c_str());
        else if (s == "--max-overlap") fp.maxOverlap = std::atof(next().c_str());
        else if (s == "--f-num-levels") fp.numLevels = std::atoi(next().c_str());
        else if (s == "--greediness") fp.greediness = std::atof(next().c_str());
        else if (s == "--subpixel") fp.subpixel = next();
        else if (s == "--out-csv") csv = next();
        else if (s == "--eval-image") evalImage = next();
        else if (s == "--eval-h") evalHStr = next();
        else if (s == "--eval-hpix") evalHpixStr = next();
        else if (s == "--eval-pose") evalPoseStr = next();
        else if (s == "--eval-affine") evalAffineStr = next();
        else if (s == "--eval-level") evalLevel = std::max(0, std::atoi(next().c_str()));
        else if (s == "--eval-grid") evalGrid = std::atof(next().c_str());
        else if (s == "--eval-part-w") evalPartW = std::atof(next().c_str());
        else if (s == "--eval-hpix-scale")
        {
            auto v = parseList(next());
            if (v.size() >= 2)
            {
                evalScaleX = v[0];
                evalScaleY = v[1];
            }
        }
        else if (s == "--eval-grid-step") evalGridStep = std::atof(next().c_str());
        else if (s == "--angle-change-restriction") fp.angleChangeRestriction = std::atof(next().c_str());
        else if (s == "--aniso-restriction") fp.anisoScaleChangeRestriction = std::atof(next().c_str());
        else if (s == "--search-mask") searchMaskPath = next();
        else if (s == "--gen")
        {
            const std::string kv = next();
            const size_t eq = kv.find('=');
            if (eq == std::string::npos)
            {
                std::printf("--gen needs name=value (got %s)\n", kv.c_str());
                return 2;
            }
            genParams.emplace_back(kv.substr(0, eq), kv.substr(eq + 1));
        }
    }
    // 应用未公开 GenParam（对应 HALCON sub_1821FC214 的键，见算法文档 §6）。
    for (const auto& kv : genParams)
    {
        const std::string& k = kv.first;
        const std::string& v = kv.second;
        const double d = std::atof(v.c_str());
        const int i = std::atoi(v.c_str());
        if (k == "local_search") fp.gen.localSearch = i;
        else if (k == "max_track_iter") fp.gen.maxTrackIter = i;
        else if (k == "top_level_matches") fp.gen.topLevelMatches = i;
        else if (k == "top_min_score") fp.gen.topMinScore = d;
        else if (k == "stop_threshold") fp.gen.stopThreshold = d;
        else if (k == "min_out_track") fp.gen.minOutTrack = i;
        else if (k == "rigid_until_level") fp.gen.rigidUntilLevel = i;
        else if (k == "expand_border")
        {
            fp.gen.expandBorderTop = fp.gen.expandBorderBottom = i;
            fp.gen.expandBorderLeft = fp.gen.expandBorderRight = i;
        }
        else if (k == "expand_border_top") fp.gen.expandBorderTop = i;
        else if (k == "expand_border_bottom") fp.gen.expandBorderBottom = i;
        else if (k == "expand_border_left") fp.gen.expandBorderLeft = i;
        else if (k == "expand_border_right") fp.gen.expandBorderRight = i;
        else if (k == "deformation_smoothness") fp.gen.deformationSmoothness = d;
        else if (k == "angle_step") fp.gen.angleStep = d;
        else if (k == "scale_r_step") fp.gen.scaleRStep = d;
        else if (k == "scale_c_step") fp.gen.scaleCStep = d;
        else if (k == "max_proj_distortion") fp.gen.maxProjDistortion = d;
        else if (k == "max_angle_distortion") fp.gen.maxAngleDistortion = d;
        else if (k == "max_aniso_scale_distortion") fp.gen.maxAnisoScaleDistortion = d;
        else if (k == "angle_change_restriction") fp.angleChangeRestriction = d;
        else if (k == "aniso_scale_change_restriction") fp.anisoScaleChangeRestriction = d;
        else if (k == "cov_pose_mode")
            fp.gen.covariances = (v == "covariances");
        else if (k == "subpixel") fp.subpixel = v;
        else if (k == "least_squares_n") fp.gen.subpixelLevels = i;
        else if (k == "tolerance" || k == "smooth_type" || k == "extend_edge")
        {
            // 已接受但未闭环语义（与 HALCON 实测“无可见变化”一致）
        }
        else
            std::printf("warning: unknown gen param %s=%s\n", k.c_str(), v.c_str());
    }
    if (!searchMaskPath.empty())
    {
        fp.searchMask = cv::imread(searchMaskPath, cv::IMREAD_GRAYSCALE);
        if (fp.searchMask.empty())
        {
            std::printf("cannot read search mask %s\n", searchMaskPath.c_str());
            return 3;
        }
    }
    if (templPath.empty())
    {
        std::printf("usage: planarDeformTest --templ T --mask M --dir D --glob PREFIX "
                    "[--mode calib --cam ... --pose ...] [options]\n");
        return 2;
    }
    cv::Mat templ = cv::imread(templPath, cv::IMREAD_GRAYSCALE);
    if (templ.empty())
    {
        std::printf("cannot read template %s\n", templPath.c_str());
        return 3;
    }
    if (!maskPath.empty())
        cp.mask = cv::imread(maskPath, cv::IMREAD_GRAYSCALE);

    const bool calibrated = (mode == "calib");
    if (calibrated)
    {
        cp.calibrated = true;
        auto cam = parseList(camStr);
        if (cam.size() < 8)
        {
            std::printf("--cam needs f,kappa,sx,sy,cx,cy,w,h\n");
            return 4;
        }
        cp.cam = Camera::FromHalconTuple(cam);
        auto pose = parseList(poseStr);
        if (pose.size() < 6)
        {
            std::printf("--pose needs x,y,z,rx,ry,rz\n");
            return 5;
        }
        cp.referencePose = Pose::FromHalconTuple(pose);
    }

    Model model;
    try
    {
        double t0 = std::chrono::duration<double, std::milli>(
                        std::chrono::steady_clock::now().time_since_epoch())
                        .count();
        model = calibrated ? CreatePlanarCalibModel(templ, cp)
                           : CreatePlanarUncalibModel(templ, cp);
        double t1 = std::chrono::duration<double, std::milli>(
                        std::chrono::steady_clock::now().time_since_epoch())
                        .count();
        std::printf("model levels=%zu pts0=%zu pts1=%zu angleStep=%.6f "
                    "scaleStep=%.6f anisoStep=%.6f origin=(%.2f,%.2f) create=%.1fms\n",
                    model.shape.levels.size(),
                    model.shape.levels.empty() ? 0 : model.shape.levels[0].points.size(),
                    model.shape.levels.size() > 1 ? model.shape.levels[1].points.size() : 0,
                    model.shape.angleStep, model.shape.scaleStep, model.shape.anisoStep,
                    model.originRow, model.originCol, t1 - t0);
        if (calibrated)
        {
            std::printf("camRect = f=%.9g k=%.3g sx=%.9g sy=%.9g cx=%.6f cy=%.6f %dx%d\n",
                        model.camRect.focus, model.camRect.kappa, model.camRect.sx,
                        model.camRect.sy, model.camRect.cx, model.camRect.cy,
                        model.camRect.width, model.camRect.height);
            auto pt = model.modelPose.ToHalconTuple();
            std::printf("modelPose = %.12g,%.12g,%.12g,%.9g,%.9g,%.9g\n",
                        pt[0], pt[1], pt[2], pt[3], pt[4], pt[5]);
        }
    }
    catch (std::exception& e)
    {
        std::printf("create failed: %s\n", e.what());
        return 6;
    }

    // 评估给定（HALCON 行/列约定）homography 在本实现打分函数下的分数。
    // 用于判断 HALCON 的透视解与我们的解在物理对齐上的优劣。
    if (!evalHStr.empty() && !evalImage.empty())
    {
        auto hv = parseList(evalHStr);
        if (hv.size() >= 9)
        {
            cv::Mat img = cv::imread(evalImage, cv::IMREAD_GRAYSCALE);
            cv::Matx33d Hh(hv[0], hv[1], hv[2], hv[3], hv[4], hv[5], hv[6], hv[7], hv[8]);
            cv::Matx33d S(0, 1, 0, 1, 0, 0, 0, 0, 1);
            cv::Matx33d Hs = S * Hh * S * cv::Matx33d(1, 0, -0.5, 0, 1, -0.5, 0, 0, 1);
            const double sc = ScoreAtHomography(model, img, Hs, cp.metric, 0.0);
            std::printf("eval score at given H = %.6f\n", sc);
        }
    }
    // 评估给定“模型像素(col,row, HALCON 坐标) -> 搜索（校正）像素”的
    // homography；标定模型会先校正评估图。用于拿 HALCON 的位姿反推 H 后
    // 比较两边的物理对齐质量。
    if (!evalHpixStr.empty() && !evalImage.empty())
    {
        auto hv = parseList(evalHpixStr);
        if (hv.size() >= 9)
        {
            cv::Mat img = cv::imread(evalImage, cv::IMREAD_GRAYSCALE);
            const bool cal = model.calibrated;
            cv::Mat work = cal ? RectifyImageForModel(model, img) : img;
            cv::Matx33d Hh(hv[0], hv[1], hv[2], hv[3], hv[4], hv[5], hv[6], hv[7], hv[8]);
            if (evalScaleX != 1.0 || evalScaleY != 1.0)
                Hh = Hh * cv::Matx33d(evalScaleX, 0, 0, 0, evalScaleY, 0, 0, 0, 1);
            cv::Matx33d Hint = Hh * cv::Matx33d(1, 0, -0.5, 0, 1, -0.5, 0, 0, 1);
            const double sc = ScoreAtHomography(model, work, Hint, cp.metric, 0.0);
            std::printf("eval score at given Hpix = %.6f\n", sc);
            const PartScoreResult ps =
                ScorePartsAtHomography(model, work, Hint, evalLevel, cp.metric, evalPartW);
            std::printf(
                "eval-hpix part=%.4f good=%.2f parts=%d refined=%.4f\n", ps.score,
                ps.goodFraction, ps.parts, ps.refinedScore);
            if (ps.refinedOk)
            {
                const cv::Matx33d Hr =
                    ps.refined * cv::Matx33d(1, 0, 0.5, 0, 1, 0.5, 0, 0, 1);
                std::printf("eval-hpix refined Hpix=%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g\n",
                            Hr(0, 0), Hr(0, 1), Hr(0, 2), Hr(1, 0), Hr(1, 1), Hr(1, 2),
                            Hr(2, 0), Hr(2, 1), Hr(2, 2));
            }
        }
    }

    // 评估 HALCON 的标定位姿在本实现打分函数下、指定金字塔层的分数。
    // 用于判断 HALCON 的解是否落在我们的候选盆地内（例如车门 05）。
    if (!evalPoseStr.empty() && !evalImage.empty() && calibrated)
    {
        auto pv = parseList(evalPoseStr);
        if (pv.size() >= 6)
        {
            Pose fp0 = Pose::FromHalconTuple(pv);
            const cv::Matx33d R = fp0.Rotation();
            const cv::Vec3d t = fp0.Translation();
            const Camera& c = model.camRect;
            const cv::Matx33d K(c.focus / c.sx, 0, c.cx, 0, c.focus / c.sy, c.cy, 0, 0, 1);
            const cv::Matx33d Pm(R(0, 0), R(0, 1), t[0], R(1, 0), R(1, 1), t[1],
                                 R(2, 0), R(2, 1), t[2]);
            // HALCON 模型像素坐标（原点=模型原点）-> 校正搜索图像素
            const cv::Matx33d Hpix = K * Pm * model.H_metric2pix.inv();
            // 本实现内部坐标（像素中心 +0.5）约定
            const cv::Matx33d Tc(1, 0, 0.5, 0, 1, 0.5, 0, 0, 1);
            const cv::Matx33d Tci(1, 0, -0.5, 0, 1, -0.5, 0, 0, 1);
            cv::Matx33d H = Tc * Hpix * Tci;
            for (int l = 0; l < evalLevel; ++l)
            {
                cv::Matx33d Hc;
                for (int r = 0; r < 3; ++r)
                    for (int cc = 0; cc < 3; ++cc)
                        Hc(r, cc) = H(r, cc) * ((r < 2) ? 1.0 : 2.0) *
                                    ((cc < 2) ? 1.0 : 0.5);
                H = Hc;
            }
            cv::Mat img = cv::imread(evalImage, cv::IMREAD_GRAYSCALE);
            cv::Mat workAll = calibrated ? RectifyImageForModel(model, img) : img;
            cv::Mat work = workAll.clone();
            for (int l = 0; l < evalLevel; ++l)
                cv::pyrDown(work, work);
            double ox, oy, ow;
            const bool ok = (H(2, 0) * 0 + H(2, 1) * 0 + H(2, 2)) != 0;
            ox = H(0, 2) / H(2, 2);
            oy = H(1, 2) / H(2, 2);
            ow = ok ? 1.0 : 0.0;
            std::printf("eval-pose L%d origin=(%.3f,%.3f) w=%.4f\n", evalLevel, ox, oy, ow);
            {
                // 原点处 2x2 雅可比的奇异值与旋转（粗候选的 (angle,sr,sc) 语义）
                const double h00 = H(0, 0), h01 = H(0, 1), h10 = H(1, 0), h11 = H(1, 1);
                const double ang = std::atan2(-h10, h00);
                const double e00 = h00 * std::cos(ang) - h10 * std::sin(ang);
                const double e01 = h01 * std::cos(ang) - h11 * std::sin(ang);
                const double e10 = h00 * std::sin(ang) + h10 * std::cos(ang);
                const double e11 = h01 * std::sin(ang) + h11 * std::cos(ang);
                std::printf("eval-pose L%d affine ang=%.4f sr=%.4f sc=%.4f (J=[%.3f %.3f; %.3f %.3f])\n",
                            evalLevel, ang, std::sqrt(e10 * e10 + e11 * e11),
                            std::sqrt(e00 * e00 + e01 * e01), h00, h01, h10, h11);
            }
            const double s0 =
                ScoreAtHomographyLevel(model, work, H, evalLevel, cp.metric, 0.0);
            std::printf("eval-pose L%d score=%.6f\n", evalLevel, s0);
            if (evalGrid > 0)
            {
                double best = s0, bx = 0, by = 0;
                const int n = (int)std::floor(evalGrid / std::max(0.05, evalGridStep));
                for (int gy = -n; gy <= n; ++gy)
                    for (int gx = -n; gx <= n; ++gx)
                    {
                        cv::Matx33d Ht(1, 0, gx * evalGridStep, 0, 1, gy * evalGridStep,
                                       0, 0, 1);
                        const double s = ScoreAtHomographyLevel(model, work, Ht * H,
                                                                evalLevel, cp.metric, 0.0);
                        if (s > best)
                        {
                            best = s;
                            bx = gx * evalGridStep;
                            by = gy * evalGridStep;
                        }
                    }
                std::printf("eval-pose L%d grid best=%.6f at (%+.1f,%+.1f)\n", evalLevel,
                            best, bx, by);
            }
            const PartScoreResult ps =
                ScorePartsAtHomography(model, workAll, H, evalLevel, cp.metric, evalPartW);
            std::printf("eval-pose L%d part score=%.4f good=%.2f parts=%d refined=%.4f\n",
                        evalLevel, ps.score, ps.goodFraction, ps.parts, ps.refinedScore);
        }
    }
    // 在指定层上评估一个仿射假设（来自顶层粗候选的 row/col/angle/sr/sc）。
    if (!evalAffineStr.empty() && !evalImage.empty())
    {
        auto av = parseList(evalAffineStr);
        if (av.size() >= 5)
        {
            const double row = av[0], col = av[1], ang = av[2], sr = av[3], sc = av[4];
            const double ca = std::cos(ang), sa = std::sin(ang);
            const cv::Matx33d H(ca * sc, sa * sr, col, -sa * sc, ca * sr, row, 0, 0, 1);
            cv::Mat img = cv::imread(evalImage, cv::IMREAD_GRAYSCALE);
            cv::Mat workAll = calibrated ? RectifyImageForModel(model, img) : img;
            cv::Mat work = workAll.clone();
            for (int l = 0; l < evalLevel; ++l)
                cv::pyrDown(work, work);
            const double s = ScoreAtHomographyLevel(model, work, H, evalLevel, cp.metric, 0.0);
            const PartScoreResult ps =
                ScorePartsAtHomography(model, workAll, H, evalLevel, cp.metric, evalPartW);
            double rx0 = 0, ry0 = 0;
            if (ps.refinedOk)
            {
                rx0 = ps.refined(0, 2) / ps.refined(2, 2);
                ry0 = ps.refined(1, 2) / ps.refined(2, 2);
            }
            std::printf(
                "eval-affine L%d global=%.4f part=%.4f good=%.2f parts=%d refined=%.4f at (%.2f,%.2f)\n",
                evalLevel, s, ps.score, ps.goodFraction, ps.parts, ps.refinedScore, rx0, ry0);
        }
    }

    if (!csv.empty())
    {
        FILE* f = std::fopen(csv.c_str(), "wb");
        if (f)
        {
            std::fprintf(f, "mode,image,index,score,time_ms,h0,h1,h2,h3,h4,h5,h6,h7,h8,"
                            "px,py,pz,prx,pry,prz,cov0,cov1,cov2,cov3,cov4,cov5");
            for (int i = 0; i < 6; ++i)
                for (int j = 0; j < 6; ++j)
                    std::fprintf(f, ",covm%d%d", i, j);
            std::fprintf(f, "\n");
            std::fclose(f);
        }
    }

    std::vector<cv::String> files;
    if (!dir.empty())
    {
        std::string prefix = (glob == "*.png") ? std::string() : glob.substr(0, glob.find('*'));
        cv::glob(dir + "/" + (prefix.empty() ? std::string("*") : prefix) + "*.png", files, false);
        std::sort(files.begin(), files.end());
        if (start > 1)
            files.erase(files.begin(),
                        files.begin() + std::min<size_t>(files.size(), (size_t)(start - 1)));
        if (limit > 0 && (int)files.size() > limit)
            files.resize(limit);
    }

    for (auto& p : files)
    {
        const std::string pathStr = std::string(p);
        const std::string name = pathStr.substr(pathStr.find_last_of("/\\") + 1);
        cv::Mat img = cv::imread(pathStr, cv::IMREAD_GRAYSCALE);
        if (img.empty())
            continue;
        std::vector<Match> ms;
        double best = 1e30;
        for (int rep = 0; rep < repeat; ++rep)
        {
            auto t0 = std::chrono::steady_clock::now();
            ms = calibrated ? FindPlanarCalib(model, img, fp)
                            : FindPlanarUncalib(model, img, fp);
            best = std::min(best, std::chrono::duration<double, std::milli>(
                                      std::chrono::steady_clock::now() - t0)
                                      .count());
        }
        std::printf("%s n=%zu", name.c_str(), ms.size());
        if (!ms.empty())
            std::printf(" score0=%.4f time=%.1fms", ms[0].score, best);
        std::printf("\n");
        if (!csv.empty())
        {
            FILE* f = std::fopen(csv.c_str(), "ab");
            if (!f)
                continue;
            for (size_t k = 0; k < ms.size(); ++k)
            {
                const auto& m = ms[k];
                std::fprintf(f, "%s,%s,%zu,%.9g,%.3f",
                             calibrated ? "calib" : "uncalib",
                             name.c_str(), k, m.score,
                             k == 0 ? best : 0.0);
                for (int r = 0; r < 3; ++r)
                    for (int c = 0; c < 3; ++c)
                        std::fprintf(f, ",%.12g", m.homMat2D(r, c));
                std::fprintf(f, ",%.12g,%.12g,%.12g,%.9g,%.9g,%.9g",
                             m.pose.x, m.pose.y, m.pose.z, m.pose.rx, m.pose.ry, m.pose.rz);
                for (int c = 0; c < 6; ++c)
                    std::fprintf(f, ",%.6g", m.covPose[c]);
                for (int c = 0; c < 36; ++c)
                    std::fprintf(f, ",%.6g", m.covPoseMatrix[c]);
                std::fprintf(f, "\n");
            }
            std::fclose(f);
        }
    }
    return 0;
}
