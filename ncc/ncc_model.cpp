// ncc_model.cpp — NCC 对外接口的实现（句柄表、参数翻译、结果换算）。
//
// 这一层干的活与 FIPM 的 Halcon/ 层相同，只是把 HObject/HTuple 换成了
// cv::Mat / std::string / double / int，并且不再需要那套自研错误码：
// 核心抛出的 ncc::NccException 在这里统一翻译成 std::invalid_argument /
// std::runtime_error，与同命名空间下的 shape_model.h 一致。

#include "ncc_model.h"

#include "ncc_geometry.h"
#include "ncc_matcher.h"
#include "ncc_template.h"
#include "ncc_types.h"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <map>
#include <memory>
#include <mutex>
#include <set>

namespace match {

namespace {

// ---------------------------------------------------------------- 句柄表

std::mutex g_mutex;
std::map<NccModelID, std::shared_ptr<const ncc::TemplateModel>> g_models;
NccModelID g_next_id = 1;
std::set<std::string> g_warned;
bool g_use_simd = false;

void warnOnce(const std::string& key, const std::string& message)
{
    {
        std::lock_guard<std::mutex> lock(g_mutex);
        if (!g_warned.insert(key).second)
            return;
    }
    std::cerr << "[ncc_model] " << message << std::endl;
}

std::shared_ptr<const ncc::TemplateModel> findModel(NccModelID id)
{
    std::lock_guard<std::mutex> lock(g_mutex);
    std::map<NccModelID, std::shared_ptr<const ncc::TemplateModel>>::const_iterator it =
        g_models.find(id);
    if (it == g_models.end())
        throw std::invalid_argument("ncc_model: invalid model handle " + std::to_string(id));
    return it->second;
}

NccModelID registerModel(const std::shared_ptr<const ncc::TemplateModel>& model)
{
    std::lock_guard<std::mutex> lock(g_mutex);
    const NccModelID id = g_next_id++;
    g_models[id] = model;
    return id;
}

// ---------------------------------------------------------------- 小工具

/// 转成核心要求的 CV_8UC1（与 FIPM 的 HObject::ToGray8U 行为一致）
cv::Mat toGray8U(const cv::Mat& image, const char* what)
{
    if (image.empty())
        throw std::invalid_argument(std::string("ncc_model: ") + what + " is empty");

    cv::Mat img = image;
    if (img.depth() != CV_8U)
    {
        cv::Mat tmp;
        img.convertTo(tmp, CV_8U);
        img = tmp;
    }
    if (img.channels() == 1)
        return img.isContinuous() ? img : img.clone();

    cv::Mat gray;
    if (img.channels() == 3)
        cv::cvtColor(img, gray, cv::COLOR_BGR2GRAY);
    else if (img.channels() == 4)
        cv::cvtColor(img, gray, cv::COLOR_BGRA2GRAY);
    else
        throw std::invalid_argument(std::string("ncc_model: ") + what +
                                    " has unsupported channel count");
    return gray;
}

ncc::SubPixelMode parseSubPixel(const std::string& mode)
{
    if (mode.empty() || mode == "none" || mode == "false")
        return ncc::SubPixelMode::None;
    // 本内核的 interpolation 与 least_squares 走同一条最小二乘路径
    if (mode == "true" || mode == "interpolation" || mode == "least_squares")
        return ncc::SubPixelMode::LeastSquares;
    throw std::invalid_argument(
        "ncc_model: unknown SubPixel \"" + mode +
        "\" (none | true | interpolation | least_squares)");
}

ncc::Polarity parseMetric(const std::string& metric)
{
    if (metric.empty() || metric == "use_polarity")
        return ncc::Polarity::UsePolarity;
    if (metric == "ignore_global_polarity")
        return ncc::Polarity::IgnoreGlobalPolarity;
    throw std::invalid_argument("ncc_model: unknown Metric \"" + metric +
                                "\" (use_polarity | ignore_global_polarity)");
}

void checkGreediness(double greediness)
{
    if (greediness > 0.0)
        warnOnce("greediness",
                 "Greediness has no effect here: this NCC core has no early termination, "
                 "the parameter only trades speed for recall in Halcon.");
}

/// 结果 -> 旋转矩形（跨模型重叠抑制用），与上游 Halcon 层同一套算法
cv::RotatedRect resultRect(const ncc::MatchResult& res, const cv::Size& templateSize)
{
    const double rad = res.dAngleDeg * ncc::kDeg2Rad;
    const cv::Point2f lt(static_cast<float>(res.ptLT.x), static_cast<float>(res.ptLT.y));
    const cv::Point2f rt(lt.x + templateSize.width * static_cast<float>(std::cos(rad)),
                         lt.y - templateSize.width * static_cast<float>(std::sin(rad)));
    const cv::Point2f lb(lt.x + templateSize.height * static_cast<float>(std::sin(rad)),
                         lt.y + templateSize.height * static_cast<float>(std::cos(rad)));
    const cv::Point2f rb(rt.x + templateSize.height * static_cast<float>(std::sin(rad)),
                         rt.y + templateSize.height * static_cast<float>(std::cos(rad)));
    return cv::RotatedRect(lt, rt, rb);
}

/// 把界面/调用方给的扩展参数翻译成核心参数（含角度范围合法性校验）
ncc::MatchParams toCoreParams(const ncc::TemplateModel& model, const NccMatchOptions& opt)
{
    const ncc::LearnParams& lp = model.Params();
    const double model_end = lp.dAngleStartDeg + lp.dAngleExtentDeg;
    const double model_lo = std::min(lp.dAngleStartDeg, model_end);
    const double model_hi = std::max(lp.dAngleStartDeg, model_end);

    ncc::MatchParams mp;
    mp.iRangeCount = std::min(std::max(opt.range_count, 0), 2);
    for (int r = 0; r < mp.iRangeCount; ++r)
    {
        const double start_deg = opt.angle_range_deg[r][0];
        const double end_deg = opt.angle_range_deg[r][1];
        if (std::min(start_deg, end_deg) < model_lo - 1e-6 ||
            std::max(start_deg, end_deg) > model_hi + 1e-6)
            throw std::invalid_argument(
                "ncc_model: requested angle range exceeds the model's trained range");
        // 核心内部角度是"搜索图旋转角"，与对外的物体旋转角相反。
        // 这里只做取负、**不做角度归一化**：整圈范围的端点是 ±180，
        // 归一化会把 -180 变成 +180，使 [180,-180] 塌成单点 [180,180]，
        // 于是整圈搜索退化成"只搜 180 度"。
        // 端点取负后区间方向自然反转，EnumerateAngleGrid 用 min/max 处理，无需排序。
        mp.vecRanges[r].dStartDeg = -end_deg;
        mp.vecRanges[r].dEndDeg = -start_deg;
    }

    mp.dMinScore = opt.min_score;
    mp.iMaxPos = (opt.num_matches > 0)
                     ? std::min(opt.num_matches, static_cast<int>(ncc::kAllMatchesCap))
                     : 0;
    mp.dMaxOverlap = opt.max_overlap;
    mp.subPixel = parseSubPixel(opt.sub_pixel);
    mp.iStartLayer = opt.start_layer;
    mp.iStopLayer = opt.stop_layer;
    mp.dAngleStepDeg = lp.dAngleStepDeg;      // 沿用建模时的栅格步长
    mp.metric = model.Metric();
    mp.bUseSIMD = opt.use_simd;
    mp.bBitwiseNotSrc = opt.bitwise_not_src;
    mp.bCollectDebug = opt.collect_debug;
    return mp;
}

/// 跑一个模型，返回核心结果（含四角点）
std::vector<ncc::MatchResult> runOneModel(const cv::Mat& image, const ncc::TemplateModel& model,
                                          const NccMatchOptions& opt, ncc::FindResult* fullResult)
{
    const ncc::MatchParams mp = toCoreParams(model, opt);
    ncc::FindResult res;
    try
    {
        ncc::NccMatcher::Find(image, model, mp, &res);
    }
    catch (const ncc::NccException& e)
    {
        throw std::invalid_argument(std::string("ncc_model: ") + e.what());
    }
    if (fullResult != NULL)
        *fullResult = res;
    return res.vecMatches;
}

NccMatch toPublicMatch(const ncc::MatchResult& res, const cv::Size& templateSize)
{
    NccMatch out;
    double row = 0.0, column = 0.0;
    ncc::ReferencePointToRowCol(res, templateSize.width, templateSize.height,
                                cv::Point2d(0, 0), &row, &column);
    out.row = row;
    out.column = column;
    out.angle_deg = ncc::NormalizeAngleDeg(res.dAngleDeg);
    out.score = res.dScore;
    out.corners[0] = res.ptLT;
    out.corners[1] = res.ptRT;
    out.corners[2] = res.ptRB;
    out.corners[3] = res.ptLB;
    out.subpixel_applied = res.bSubPixelApplied;
    out.pos_on_border = res.bPosOnBorder;
    return out;
}

} // namespace

// ---------------------------------------------------------------- CreateNccModel

void CreateNccModel(const cv::Mat& Template, int NumLevels,
                    double AngleStart, double AngleExtent, double AngleStep,
                    const std::string& Metric, NccModelID* ModelID, int MinReduceArea)
{
    if (ModelID == NULL)
        throw std::invalid_argument("CreateNccModel: ModelID must not be null");
    *ModelID = kInvalidNccModelID;

    if (NumLevels < 0 || NumLevels > 10)
        throw std::invalid_argument("CreateNccModel: NumLevels must be 0 (auto) or in [1, 10]");
    if (AngleStep < 0.0)
        throw std::invalid_argument("CreateNccModel: AngleStep must not be negative");
    if (AngleStep > ncc::kPi / 16.0 + 1e-12)
        throw std::invalid_argument("CreateNccModel: AngleStep must not exceed pi/16 rad");
    if (MinReduceArea <= 0)
        throw std::invalid_argument("CreateNccModel: MinReduceArea must be positive");

    const cv::Mat templ = toGray8U(Template, "Template");

    ncc::LearnParams lp;
    lp.iMinReduceArea = MinReduceArea;
    lp.iNumLevels = (NumLevels <= 0) ? -1 : NumLevels;
    lp.dAngleStartDeg = AngleStart * ncc::kRad2Deg;
    lp.dAngleExtentDeg = AngleExtent * ncc::kRad2Deg;
    lp.dAngleStepDeg = (AngleStep <= 0.0) ? -1.0 : AngleStep * ncc::kRad2Deg;
    lp.metric = parseMetric(Metric);

    std::shared_ptr<ncc::TemplateModel> model = std::make_shared<ncc::TemplateModel>();
    try
    {
        model->Learn(templ, lp);
    }
    catch (const ncc::NccException& e)
    {
        throw std::invalid_argument(std::string("CreateNccModel: ") + e.what());
    }

    *ModelID = registerModel(std::shared_ptr<const ncc::TemplateModel>(model));
}

// ---------------------------------------------------------------- FindNccModelEx

void FindNccModelEx(const cv::Mat& Image, NccModelID ModelID, const NccMatchOptions& Options,
                    std::vector<NccMatch>* Matches, cv::Mat* TopLevelImage,
                    std::vector<NccCandidate>* TopCandidates)
{
    if (Matches == NULL)
        throw std::invalid_argument("FindNccModelEx: Matches must not be null");
    Matches->clear();
    if (TopLevelImage != NULL)
        TopLevelImage->release();
    if (TopCandidates != NULL)
        TopCandidates->clear();

    const std::shared_ptr<const ncc::TemplateModel> model = findModel(ModelID);
    const cv::Mat image = toGray8U(Image, "Image");

    const cv::Size template_size = model->Level0Size();

    // 只搜一次：调试信息与匹配结果都从同一个 FindResult 里取
    ncc::FindResult full;
    const std::vector<ncc::MatchResult> results = runOneModel(image, *model, Options, &full);

    Matches->reserve(results.size());
    for (size_t i = 0; i < results.size(); ++i)
        Matches->push_back(toPublicMatch(results[i], template_size));

    if (Options.collect_debug)
    {
        if (TopLevelImage != NULL)
            *TopLevelImage = full.matTopLevelSrc;
        if (TopCandidates != NULL)
        {
            TopCandidates->reserve(full.vecTopLayerCandidates.size());
            for (size_t i = 0; i < full.vecTopLayerCandidates.size(); ++i)
            {
                NccCandidate cand;
                cand.pt = full.vecTopLayerCandidates[i].pt;
                cand.score = full.vecTopLayerCandidates[i].dScore;
                cand.angle_deg = full.vecTopLayerCandidates[i].dAngleDeg;
                TopCandidates->push_back(cand);
            }
        }
    }
}

// ---------------------------------------------------------------- FindNccModel

void FindNccModel(const cv::Mat& Image, NccModelID ModelID,
                  double AngleStart, double AngleExtent, double MinScore, int NumMatches,
                  double MaxOverlap, const std::string& SubPixel, int NumLevels,
                  double Greediness, std::vector<double>* Row, std::vector<double>* Column,
                  std::vector<double>* Angle, std::vector<double>* Score)
{
    if (Row == NULL || Column == NULL || Angle == NULL || Score == NULL)
        throw std::invalid_argument("FindNccModel: output pointers must not be null");
    Row->clear();
    Column->clear();
    Angle->clear();
    Score->clear();

    if (NumMatches < 0)
        throw std::invalid_argument("FindNccModel: NumMatches must be >= 0");
    if (MinScore < 0.0 || MinScore > 1.0)
        throw std::invalid_argument("FindNccModel: MinScore must be in [0, 1]");
    if (MaxOverlap < 0.0 || MaxOverlap > 1.0)
        throw std::invalid_argument("FindNccModel: MaxOverlap must be in [0, 1]");
    checkGreediness(Greediness);

    NccMatchOptions opt;
    opt.angle_range_deg[0][0] = AngleStart * ncc::kRad2Deg;
    opt.angle_range_deg[0][1] = (AngleStart + AngleExtent) * ncc::kRad2Deg;
    opt.range_count = 1;
    opt.min_score = MinScore;
    opt.num_matches = NumMatches;
    opt.max_overlap = MaxOverlap;
    opt.sub_pixel = SubPixel;
    opt.start_layer = -1;
    opt.stop_layer = 0;
    if (NumLevels > 0)
    {
        // Halcon 的 NumLevels = 用最精细的几层；本内核用
        // [iStartLayer(起始=最粗), iStopLayer(结束=最细)] 表达，
        // 所以起始层 = 模型层数 - NumLevels（层数不够时用满）
        const int model_levels = findModel(ModelID)->LevelCount();
        const int used = std::min(std::max(1, NumLevels), model_levels);
        opt.start_layer = model_levels - used;
        opt.stop_layer = 0;
    }
    {
        // 只在这一个作用域里持锁：下面的 FindNccModelEx 内部还会取同一把锁
        std::lock_guard<std::mutex> lock(g_mutex);
        opt.use_simd = g_use_simd;
    }

    std::vector<NccMatch> matches;
    FindNccModelEx(Image, ModelID, opt, &matches, NULL, NULL);

    Row->reserve(matches.size());
    Column->reserve(matches.size());
    Angle->reserve(matches.size());
    Score->reserve(matches.size());
    for (size_t i = 0; i < matches.size(); ++i)
    {
        Row->push_back(matches[i].row);
        Column->push_back(matches[i].column);
        Angle->push_back(matches[i].angle_deg * ncc::kDeg2Rad);
        Score->push_back(matches[i].score);
    }
}

// ---------------------------------------------------------------- FindNccModels

void FindNccModels(const cv::Mat& Image, const std::vector<NccModelID>& ModelIDs,
                   double AngleStart, double AngleExtent, double MinScore, int NumMatches,
                   double MaxOverlap, const std::string& SubPixel, int NumLevels,
                   double Greediness, std::vector<double>* Row, std::vector<double>* Column,
                   std::vector<double>* Angle, std::vector<double>* Score,
                   std::vector<int>* Model)
{
    if (Row == NULL || Column == NULL || Angle == NULL || Score == NULL || Model == NULL)
        throw std::invalid_argument("FindNccModels: output pointers must not be null");
    Row->clear();
    Column->clear();
    Angle->clear();
    Score->clear();
    Model->clear();

    if (ModelIDs.empty())
        throw std::invalid_argument("FindNccModels: ModelIDs must not be empty");
    if (NumMatches < 0)
        throw std::invalid_argument("FindNccModels: NumMatches must be >= 0");
    if (MinScore < 0.0 || MinScore > 1.0)
        throw std::invalid_argument("FindNccModels: MinScore must be in [0, 1]");
    if (MaxOverlap < 0.0 || MaxOverlap > 1.0)
        throw std::invalid_argument("FindNccModels: MaxOverlap must be in [0, 1]");
    checkGreediness(Greediness);

    const cv::Mat image = toGray8U(Image, "Image");

    NccMatchOptions opt;
    opt.angle_range_deg[0][0] = AngleStart * ncc::kRad2Deg;
    opt.angle_range_deg[0][1] = (AngleStart + AngleExtent) * ncc::kRad2Deg;
    opt.range_count = 1;
    opt.min_score = MinScore;
    opt.num_matches = NumMatches;
    opt.max_overlap = MaxOverlap;
    opt.sub_pixel = SubPixel;
    if (NumLevels > 0)
    {
        // 多模型共用一份参数，按层数最少的模型取值，保证不会越界
        int model_levels = 0;
        for (size_t i = 0; i < ModelIDs.size(); ++i)
        {
            const int n = findModel(ModelIDs[i])->LevelCount();
            model_levels = (model_levels == 0) ? n : std::min(model_levels, n);
        }
        const int used = std::min(std::max(1, NumLevels), model_levels);
        opt.start_layer = model_levels - used;
        opt.stop_layer = 0;
    }
    {
        std::lock_guard<std::mutex> lock(g_mutex);
        opt.use_simd = g_use_simd;
    }

    // 逐模型搜索，结果带模型下标与旋转矩形
    std::vector<NccMatch> all;
    std::vector<int> all_model;
    std::vector<cv::RotatedRect> all_rect;
    for (size_t i = 0; i < ModelIDs.size(); ++i)
    {
        const std::shared_ptr<const ncc::TemplateModel> model = findModel(ModelIDs[i]);
        const cv::Size template_size = model->Level0Size();
        const std::vector<ncc::MatchResult> results = runOneModel(image, *model, opt, NULL);
        for (size_t k = 0; k < results.size(); ++k)
        {
            all.push_back(toPublicMatch(results[k], template_size));
            all_model.push_back(static_cast<int>(i));
            all_rect.push_back(resultRect(results[k], template_size));
        }
    }

    // 跨模型按分数降序（稳定排序保证同分时顺序确定）
    std::vector<size_t> order(all.size());
    for (size_t i = 0; i < order.size(); ++i)
        order[i] = i;
    std::stable_sort(order.begin(), order.end(),
                     [&all](size_t a, size_t b) { return all[a].score > all[b].score; });

    // 跨模型重叠抑制：分数低者被抑制（与上游 Halcon 层同一套判据）
    std::vector<char> drop(all.size(), 0);
    if (MaxOverlap < 1.0)
    {
        for (size_t a = 0; a < order.size(); ++a)
        {
            const size_t ia = order[a];
            if (drop[ia])
                continue;
            for (size_t b = a + 1; b < order.size(); ++b)
            {
                const size_t ib = order[b];
                if (drop[ib])
                    continue;
                std::vector<cv::Point2f> inter;
                const int type = cv::rotatedRectangleIntersection(all_rect[ia], all_rect[ib], inter);
                bool overlap = false;
                if (type == cv::INTERSECT_FULL)
                    overlap = true;
                else if (type != cv::INTERSECT_NONE && inter.size() >= 3)
                    overlap = (std::fabs(cv::contourArea(inter)) / all_rect[ia].size.area()) > MaxOverlap;
                if (overlap)
                    drop[ib] = 1;
            }
        }
    }

    for (size_t a = 0; a < order.size(); ++a)
    {
        const size_t i = order[a];
        if (drop[i])
            continue;
        Row->push_back(all[i].row);
        Column->push_back(all[i].column);
        Angle->push_back(all[i].angle_deg * ncc::kDeg2Rad);
        Score->push_back(all[i].score);
        Model->push_back(all_model[i]);
    }
}

// ---------------------------------------------------------------- Clear / IO

void ClearNccModel(NccModelID ModelID)
{
    std::lock_guard<std::mutex> lock(g_mutex);
    g_models.erase(ModelID);
}

void ClearAllNccModels()
{
    std::lock_guard<std::mutex> lock(g_mutex);
    g_models.clear();
}

void WriteNccModel(NccModelID ModelID, const std::string& FileName)
{
    if (FileName.empty())
        throw std::invalid_argument("WriteNccModel: FileName must not be empty");
    const std::shared_ptr<const ncc::TemplateModel> model = findModel(ModelID);
    try
    {
        model->Save(FileName);
    }
    catch (const ncc::NccException& e)
    {
        throw std::runtime_error(std::string("WriteNccModel: ") + e.what());
    }
}

void ReadNccModel(const std::string& FileName, NccModelID* ModelID)
{
    if (ModelID == NULL)
        throw std::invalid_argument("ReadNccModel: ModelID must not be null");
    *ModelID = kInvalidNccModelID;
    if (FileName.empty())
        throw std::invalid_argument("ReadNccModel: FileName must not be empty");

    std::shared_ptr<ncc::TemplateModel> model = std::make_shared<ncc::TemplateModel>();
    try
    {
        model->Load(FileName);
    }
    catch (const ncc::NccException& e)
    {
        throw std::runtime_error(std::string("ReadNccModel: ") + e.what());
    }
    *ModelID = registerModel(std::shared_ptr<const ncc::TemplateModel>(model));
}

void GetNccModelParams(NccModelID ModelID, int* NumLevels, double* AngleStart,
                       double* AngleExtent, double* AngleStep, std::string* Metric)
{
    const std::shared_ptr<const ncc::TemplateModel> model = findModel(ModelID);
    const ncc::LearnParams& lp = model->Params();
    if (NumLevels != NULL)
        *NumLevels = model->LevelCount();
    if (AngleStart != NULL)
        *AngleStart = lp.dAngleStartDeg * ncc::kDeg2Rad;
    if (AngleExtent != NULL)
        *AngleExtent = lp.dAngleExtentDeg * ncc::kDeg2Rad;
    if (AngleStep != NULL)
        *AngleStep = (lp.dAngleStepDeg < 0.0) ? 0.0 : lp.dAngleStepDeg * ncc::kDeg2Rad;
    if (Metric != NULL)
        *Metric = (model->Metric() == ncc::Polarity::IgnoreGlobalPolarity)
                      ? "ignore_global_polarity"
                      : "use_polarity";
}

void SetNccModelSIMD(bool Enable)
{
    std::lock_guard<std::mutex> lock(g_mutex);
    g_use_simd = Enable;
}

bool GetNccModelSIMD()
{
    std::lock_guard<std::mutex> lock(g_mutex);
    return g_use_simd;
}

int GetNccModelCount()
{
    std::lock_guard<std::mutex> lock(g_mutex);
    return static_cast<int>(g_models.size());
}

} // namespace match
