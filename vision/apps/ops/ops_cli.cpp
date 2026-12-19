// vision_ops：算子的无界面运行器。
//
// 用法：
//   vision_ops list [--json]
//   vision_ops run --op <id> --input <image> [--mask <region.png>]
//                  [--param k=v]... [--out-dir <dir>] [--json]
//   vision_ops selftest
//
// 输出（run）：
//   <out>/result.png      输入图 + Region/XLD 叠加
//   <out>/result.txt      参数、统计、耗时
//   <out>/result.json     机器可读（对照器使用）
//   <out>/region.png      Region 标签图（有 region 输出时）
//   <out>/contours.csv    XLD 点列（有轮廓输出时）
//   <out>/out_<name>.png  图像类算子输出
#include "ops_registry.h"
#include "ops_render.h"

#include "threshold.h"
#include "region_ops.h"
#include "vision_io.h"

#include <opencv2/imgcodecs.hpp>

#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#ifdef _WIN32
#include <direct.h>
#endif

namespace {

using vops::OpOutput;
using vops::OpSpec;

std::string jsonEscape(const std::string& s)
{
    std::string o;
    o.reserve(s.size() + 8);
    for (char c : s)
    {
        switch (c)
        {
        case '"': o += "\\\""; break;
        case '\\': o += "\\\\"; break;
        case '\n': o += "\\n"; break;
        case '\r': o += "\\r"; break;
        case '\t': o += "\\t"; break;
        default:
            if ((unsigned char)c < 0x20)
            {
                char buf[8];
                std::snprintf(buf, sizeof(buf), "\\u%04x", (unsigned)c);
                o += buf;
            }
            else
                o += c;
        }
    }
    return o;
}

std::string toJson(const std::string& op,
                   const std::map<std::string, std::string>& params,
                   const OpOutput& out, int width, int height)
{
    std::ostringstream os;
    os << "{";
    os << "\"op\":\"" << jsonEscape(op) << "\",";
    os << "\"image\":{\"width\":" << width << ",\"height\":" << height << "},";
    os << "\"params\":{";
    bool first = true;
    for (const auto& kv : params)
    {
        if (!first)
            os << ",";
        first = false;
        os << "\"" << jsonEscape(kv.first) << "\":\"" << jsonEscape(kv.second)
           << "\"";
    }
    os << "},";
    os << "\"ok\":" << (out.ok ? "true" : "false") << ",";
    if (!out.ok)
        os << "\"error\":\"" << jsonEscape(out.error) << "\",";
    os << "\"elapsed_ms\":" << out.ms << ",";
    os << "\"region_count\":" << out.regionCount << ",";
    os << "\"contour_count\":" << out.contourCount << ",";
    os << "\"point_count\":" << out.pointCount << ",";
    os << "\"text\":\"" << jsonEscape(out.text) << "\"";
    os << "}\n";
    return os.str();
}

bool writeTextFile(const std::string& path, const std::string& text)
{
    std::ofstream f(path.c_str(), std::ios::binary);
    if (!f)
        return false;
    f.write(text.data(), (std::streamsize)text.size());
    return (bool)f;
}

bool ensureDir(const std::string& dir)
{
#ifdef _WIN32
    return _mkdir(dir.c_str()) == 0 || errno == EEXIST;
#else
    return system(("mkdir -p '" + dir + "'").c_str()) == 0;
#endif
}

bool readGray(const std::string& path, cv::Mat& out)
{
    std::string err;
    if (!vision::loadGray(path, out, err) || out.empty())
    {
        std::fprintf(stderr, "vision_ops: 读图失败 %s: %s\n", path.c_str(),
                     err.c_str());
        return false;
    }
    return true;
}

// 读取 contours.csv（chain,point,row,col），供 fit_*_contour_xld 使用。
bool readContoursCsv(const std::string& path, std::vector<hv::XldCont>& out)
{
    std::ifstream in(path.c_str());
    if (!in)
    {
        std::fprintf(stderr, "vision_ops: 无法打开轮廓文件 %s\n", path.c_str());
        return false;
    }
    out.clear();
    std::string line;
    std::vector<float> xs, ys;
    int curChain = -1;
    while (std::getline(in, line))
    {
        if (line.empty())
            continue;
        std::istringstream ls(line);
        std::string a, b, c, d;
        if (!std::getline(ls, a, ',') || !std::getline(ls, b, ',') ||
            !std::getline(ls, c, ',') || !std::getline(ls, d, ','))
            continue;
        int chain = 0;
        try
        {
            if (a == "chain")
                continue;
            chain = std::stoi(a);
        }
        catch (...)
        {
            continue;
        }
        if (chain != curChain)
        {
            if (!xs.empty())
            {
                hv::XldCont c2;
                for (size_t i = 0; i < xs.size(); ++i)
                    c2.push_back(xs[i], ys[i]);
                out.push_back(std::move(c2));
                xs.clear();
                ys.clear();
            }
            curChain = chain;
        }
        xs.push_back((float)std::stod(d)); // col
        ys.push_back((float)std::stod(c)); // row
    }
    if (!xs.empty())
    {
        hv::XldCont c2;
        for (size_t i = 0; i < xs.size(); ++i)
            c2.push_back(xs[i], ys[i]);
        out.push_back(std::move(c2));
    }
    return true;
}

void printList(bool asJson)
{
    const auto& ops = vops::allOps();
    if (asJson)
    {
        std::ostringstream os;
        os << "[\n";
        for (size_t i = 0; i < ops.size(); ++i)
        {
            const OpSpec& o = ops[i];
            os << "  {\"id\":\"" << jsonEscape(o.id) << "\",\"category\":\""
               << jsonEscape(o.category) << "\",\"title\":\""
               << jsonEscape(o.title) << "\",\"params\":[";
            for (size_t k = 0; k < o.params.size(); ++k)
            {
                if (k)
                    os << ",";
                const vops::ParamSpec& p = o.params[k];
                os << "{\"name\":\"" << jsonEscape(p.name) << "\",\"label\":\""
                   << jsonEscape(p.label) << "\",\"kind\":\""
                   << jsonEscape(p.kind) << "\",\"default\":\""
                   << jsonEscape(p.def) << "\",\"choices\":\""
                   << jsonEscape(p.choices) << "\"}";
            }
            os << "]}";
            if (i + 1 < ops.size())
                os << ",";
            os << "\n";
        }
        os << "]\n";
        std::printf("%s", os.str().c_str());
        return;
    }
    for (const OpSpec& o : ops)
    {
        std::printf("%-18s %-8s %s\n", o.id.c_str(), o.category.c_str(),
                    o.title.c_str());
        for (const vops::ParamSpec& p : o.params)
        {
            std::printf("    --param %-18s %-10s default=%-12s %s\n",
                        p.name.c_str(), p.kind.c_str(), p.def.c_str(),
                        p.choices.c_str());
        }
    }
}

// 顺序执行脚本里的算子（同一进程内保持 metrology model 等状态）。
//   每行：<op> [key=value ...]，空行/# 注释跳过。
int runScript(int argc, char** argv)
{
    std::string file, input, mask, outDir = "ops_out";
    std::string contoursFile;
    for (int i = 2; i < argc; ++i)
    {
        if (!std::strcmp(argv[i], "--file") && i + 1 < argc)
            file = argv[++i];
        else if (!std::strcmp(argv[i], "--input") && i + 1 < argc)
            input = argv[++i];
        else if (!std::strcmp(argv[i], "--mask") && i + 1 < argc)
            mask = argv[++i];
        else if (!std::strcmp(argv[i], "--contours") && i + 1 < argc)
            contoursFile = argv[++i];
        else if (!std::strcmp(argv[i], "--out-dir") && i + 1 < argc)
            outDir = argv[++i];
        else
        {
            std::fprintf(stderr, "vision_ops script: 未知参数 %s\n", argv[i]);
            return 2;
        }
    }
    if (file.empty() || input.empty())
    {
        std::fprintf(stderr, "vision_ops script 需要 --file 与 --input\n");
        return 2;
    }
    std::ifstream in(file.c_str());
    if (!in)
    {
        std::fprintf(stderr, "vision_ops script: 无法打开 %s\n", file.c_str());
        return 2;
    }
    cv::Mat gray;
    if (!readGray(input, gray))
        return 2;
    hv::Image image = hv::Image::fromMat(gray);
    hv::Region region;
    bool hasRegion = false;
    if (!mask.empty())
    {
        cv::Mat m;
        if (!readGray(mask, m))
            return 2;
        region = hv::Region::fromMask(m);
        hasRegion = !region.empty();
    }
    std::vector<hv::XldCont> currentContours;
    if (!contoursFile.empty() && !readContoursCsv(contoursFile, currentContours))
        return 2;
    std::vector<hv::Region> currentRegions;
    if (hasRegion)
        currentRegions.push_back(region);
    if (!ensureDir(outDir))
    {
        std::fprintf(stderr, "vision_ops script: 无法创建输出目录 %s\n",
                     outDir.c_str());
        return 2;
    }

    std::ostringstream report;
    std::vector<hv::XldCont> allContours;
    std::vector<hv::Region> allRegions;
    int failures = 0;
    int lineNo = 0;
    std::string line;
    while (std::getline(in, line))
    {
        ++lineNo;
        const size_t hash = line.find('#');
        if (hash != std::string::npos)
            line = line.substr(0, hash);
        std::istringstream ls(line);
        std::string op;
        if (!(ls >> op))
            continue;
        std::map<std::string, std::string> params;
        std::string tok;
        while (ls >> tok)
        {
            const size_t eq = tok.find('=');
            if (eq == std::string::npos)
            {
                std::fprintf(stderr, "script:%d: 需要 key=value，实际 %s\n",
                             lineNo, tok.c_str());
                ++failures;
                continue;
            }
            params[tok.substr(0, eq)] = tok.substr(eq + 1);
        }
        const vops::OpSpec* spec = vops::findOp(op);
        if (!spec)
        {
            report << "### " << op << "  (line " << lineNo << ")\n";
            report << "ERROR: 未知算子\n";
            ++failures;
            continue;
        }
        for (const auto& kv : vops::defaultParams(*spec))
            if (params.find(kv.first) == params.end())
                params[kv.first] = kv.second;
        const vops::OpOutput out =
            vops::runOp(op, image, region, hasRegion, params, currentContours,
                        currentRegions);
        report << "### " << op << "  (line " << lineNo << ")\n";
        if (!out.ok)
        {
            report << "ERROR: " << out.error << "\n";
            ++failures;
        }
        if (!out.regions.empty())
        {
            currentRegions = out.regions;
            // 与 GUI 一致：区域输出的并集成为下一步的单区域输入；数组则供
            // InputKind::Regions 使用。
            region = hv::union1(out.regions);
            hasRegion = true;
        }
        if (!out.contours.empty())
            currentContours = out.contours;
        report << out.text;
        if (!out.text.empty() && out.text.back() != '\n')
            report << "\n";
        allContours.insert(allContours.end(), out.contours.begin(),
                           out.contours.end());
        allRegions.insert(allRegions.end(), out.regions.begin(),
                          out.regions.end());
        if (out.contours.empty() && out.regions.empty() && out.images.empty() &&
            out.text.empty())
        {
            report << "OK: no output\n";
        }
        report << "\n";
    }

    writeTextFile(outDir + "/script.txt", report.str());
    if (!allContours.empty())
        writeTextFile(outDir + "/script_contours.csv",
                      vops::contoursCsv(allContours));
    const cv::Mat base = vops::toBgr(gray);
    cv::imwrite(outDir + "/script_result.png",
                vops::drawOverlay(base, allRegions, allContours));
    std::printf("%s", report.str().c_str());
    std::printf("%s: %d failure(s)\n",
                failures ? "SCRIPT FAILED" : "SCRIPT OK", failures);
    return failures ? 1 : 0;
}

int runOne(int argc, char** argv)
{
    std::string op, input, mask, outDir = "ops_out";
    std::string contoursFile;
    std::map<std::string, std::string> params;
    bool asJson = false;
    for (int i = 2; i < argc; ++i)
    {
        if (!std::strcmp(argv[i], "--op") && i + 1 < argc)
            op = argv[++i];
        else if (!std::strcmp(argv[i], "--input") && i + 1 < argc)
            input = argv[++i];
        else if (!std::strcmp(argv[i], "--mask") && i + 1 < argc)
            mask = argv[++i];
        else if (!std::strcmp(argv[i], "--contours") && i + 1 < argc)
            contoursFile = argv[++i];
        else if (!std::strcmp(argv[i], "--out-dir") && i + 1 < argc)
            outDir = argv[++i];
        else if (!std::strcmp(argv[i], "--json"))
            asJson = true;
        else if (!std::strcmp(argv[i], "--param") && i + 1 < argc)
        {
            const std::string kv = argv[++i];
            const size_t eq = kv.find('=');
            if (eq == std::string::npos)
            {
                std::fprintf(stderr, "vision_ops: --param 需要 k=v，实际 %s\n",
                             kv.c_str());
                return 2;
            }
            params[kv.substr(0, eq)] = kv.substr(eq + 1);
        }
        else
        {
            std::fprintf(stderr, "vision_ops: 未知参数 %s\n", argv[i]);
            return 2;
        }
    }
    if (op.empty() || input.empty())
    {
        std::fprintf(stderr, "vision_ops run 需要 --op 与 --input\n");
        return 2;
    }
    const OpSpec* spec = vops::findOp(op);
    if (!spec)
    {
        std::fprintf(stderr, "vision_ops: 未知算子 %s（用 list 查看）\n",
                     op.c_str());
        return 2;
    }
    // 未给出的参数用默认值补齐（便于报告回显）。
    for (const auto& kv : vops::defaultParams(*spec))
        if (params.find(kv.first) == params.end())
            params[kv.first] = kv.second;

    cv::Mat gray;
    if (!readGray(input, gray))
        return 2;

    hv::Image image = hv::Image::fromMat(gray);
    hv::Region region;
    bool hasRegion = false;
    if (!mask.empty())
    {
        cv::Mat m;
        if (!readGray(mask, m))
            return 2;
        region = hv::Region::fromMask(m);
        hasRegion = !region.empty();
        if (!hasRegion)
            std::fprintf(stderr, "vision_ops: 注意 mask 为空\n");
    }
    std::vector<hv::XldCont> currentContours;
    if (!contoursFile.empty() &&
        !readContoursCsv(contoursFile, currentContours))
        return 2;

    std::vector<hv::Region> inputRegions;
    if (hasRegion)
        inputRegions.push_back(region);
    const OpOutput out = vops::runOp(
        op, image, region, hasRegion, params, currentContours, inputRegions);

    if (!ensureDir(outDir))
    {
        std::fprintf(stderr, "vision_ops: 无法创建输出目录 %s\n",
                     outDir.c_str());
        return 2;
    }

    const cv::Mat base = vops::toBgr(gray);
    const cv::Mat overlay =
        vops::drawOverlay(base, out.regions, out.contours);
    const std::string prefix = outDir + "/";
    cv::imwrite(prefix + "result.png", overlay);
    if (!out.regions.empty())
        cv::imwrite(prefix + "region.png",
                    vops::regionLabelImage(out.regions, gray.cols, gray.rows));
    for (size_t i = 0; i < out.images.size(); ++i)
    {
        const std::string name =
            out.imageNames.size() > i ? out.imageNames[i] : "out";
        cv::imwrite(prefix + "out_" + name + ".png",
                    vops::toGray8(out.images[i]));
    }
    if (!out.contours.empty())
        writeTextFile(prefix + "contours.csv", vops::contoursCsv(out.contours));

    const std::string text =
        vops::resultText(op, params, out, gray.cols, gray.rows);
    writeTextFile(prefix + "result.txt", text);
    writeTextFile(prefix + "result.json",
                  toJson(op, params, out, gray.cols, gray.rows));

    if (asJson)
        std::printf("%s", toJson(op, params, out, gray.cols, gray.rows).c_str());
    else
        std::printf("%s", text.c_str());
    return out.ok ? 0 : 1;
}

// 用合成图跑全部算子：无界面冒烟测试。
int selftest()
{
    const int w = 96, h = 96;
    cv::Mat gray(h, w, CV_8U);
    for (int r = 0; r < h; ++r)
        for (int c = 0; c < w; ++c)
        {
            const double dx = c - 47.5, dy = r - 47.5;
            double v = (dx * dx + dy * dy < 24 * 24) ? 200.0 : 30.0;
            v += ((r * 37 + c * 53) & 7) * 0.5; // 轻微纹理
            gray.at<uchar>(r, c) = (uchar)std::min(255.0, std::max(0.0, v));
        }
    hv::Image image = hv::Image::fromMat(gray);
    const hv::Region full = hv::Region::rectangle(0, 0, h - 1, w - 1);

    int fails = 0;
    for (const OpSpec& spec : vops::allOps())
    {
        hv::Region region;
        bool hasRegion = false;
        if (spec.input == vops::InputKind::Region ||
            spec.input == vops::InputKind::ImageAndRegion)
        {
            // 区域类算子用阈值结果作为输入区域。
            region = hv::threshold(image, 0, 128);
            hasRegion = true;
        }
        std::vector<hv::XldCont> testContours;
        if (spec.input == vops::InputKind::Contour)
        {
            hv::XldCont c;
            for (int k = 0; k <= 120; ++k)
            {
                const double t = 2.0 * 3.141592653589793 * k / 120.0;
                c.push_back((float)(47.5 + 24.0 * std::cos(t)),
                            (float)(47.5 + 24.0 * std::sin(t)));
            }
            c.setPointAttrib("angle",
                             std::vector<float>(c.size(), 0.0f));
            c.setGlobalAttrib("regr_norm_row", {0.0});
            testContours.push_back(std::move(c));
        }
        std::vector<hv::Region> testRegions;
        if (spec.input == vops::InputKind::Regions)
        {
            testRegions.push_back(hv::Region::rectangle(10, 10, 30, 30));
            testRegions.push_back(hv::Region::rectangle(20, 20, 50, 50));
        }
        auto params0 = vops::defaultParams(spec);
        auto params = params0;
        if (spec.id == "crop_rectangle1")
        {
            params["row2"] = std::to_string(h - 1);
            params["col2"] = std::to_string(w - 1);
        }
        bool needsReal = false;
        for (const char* id : {"sin_image", "cos_image", "tan_image",
                               "asin_image", "acos_image", "atan_image",
                               "atan2_image"})
            if (spec.id == id)
                needsReal = true;
        hv::Image runImage = image;
        if (needsReal)
        {
            cv::Mat f;
            gray.convertTo(f, CV_32F);
            runImage = hv::Image::fromMat(f);
        }
        const OpOutput out = vops::runOp(spec.id, runImage, region, hasRegion,
                                         params, testContours, testRegions);
        bool expectOutput = true;
        if (spec.id == "select_shape")
            expectOutput = true; // 默认 area>=100 在合成图上至少有圆
        const bool hasAny = !out.regions.empty() || !out.contours.empty() ||
                            !out.images.empty() || !out.text.empty();
        const bool ok = out.ok && (!expectOutput || hasAny);
        std::printf("%s %-18s %8.3f ms  regions=%zu contours=%zu pts=%zu%s\n",
                    ok ? "PASS" : "FAIL", spec.id.c_str(), out.ms,
                    out.regionCount, out.contourCount, out.pointCount,
                    out.ok ? "" : ("  error=" + out.error).c_str());
        if (!ok)
            ++fails;
    }
    (void)full;

    // 渲染冒烟
    const auto th = vops::runOp("threshold", image, hv::Region(), false,
                                vops::defaultParams(*vops::findOp("threshold")));
    cv::Mat ov = vops::drawOverlay(vops::toBgr(gray), th.regions, {});
    if (ov.empty() || ov.type() != CV_8UC3)
    {
        std::printf("FAIL render overlay\n");
        ++fails;
    }
    else
        std::printf("PASS render overlay %dx%d\n", ov.cols, ov.rows);

    std::printf("%s: %d failure(s)\n", fails ? "SELFTEST FAILED" : "SELFTEST OK",
                fails);
    return fails ? 1 : 0;
}

void usage()
{
    std::printf(
        "vision_ops <command> [options]\n"
        "  list [--json]                        列出算子与参数\n"
        "  run --op <id> --input <img> [--mask <m.png>] [--contours <csv>]\n"
        "      [--param k=v]... [--out-dir <dir>] [--json]\n"
        "  script --file <script.txt> --input <img> [--mask <m.png>]\n"
        "      [--contours <csv>] [--out-dir <dir>]  顺序执行（保持模型状态）\n"
        "  selftest                             合成图冒烟测试\n");
}

} // namespace

int main(int argc, char** argv)
{
    std::setvbuf(stdout, nullptr, _IONBF, 0);
    if (argc < 2)
    {
        usage();
        return 2;
    }
    const std::string cmd = argv[1];
    if (cmd == "--help" || cmd == "-h" || cmd == "help")
    {
        usage();
        return 0;
    }
    if (cmd == "list")
    {
        const bool json = argc > 2 && !std::strcmp(argv[2], "--json");
        printList(json);
        return 0;
    }
    if (cmd == "run")
        return runOne(argc, argv);
    if (cmd == "script")
        return runScript(argc, argv);
    if (cmd == "selftest")
        return selftest();
    usage();
    return 2;
}
