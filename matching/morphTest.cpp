// region 形态学复现的对照/自检工具。
// CLI 与 _work/matching/morph_ref/morph_ref.exe 完全一致，便于逐段对比：
//   morphTest --kind case --op erosion_circle --shape rect,5,5,13,13 --p1 2
//   morphTest --kind case --op dilation_rectangle1 --shape runs,file.txt --p1 4 --p2 3
// 输出格式：
//   CASE ...
//   AREA <n> RUNS <n>
//   RUN row cb ce
//
// --selftest 运行内置回归（数值来自 HALCON 20.11 实测）。

#include "regionMorphology.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

using namespace match::regionMorph;

static std::vector<double> parseList(const std::string& s)
{
    std::vector<double> out;
    const char* p = s.c_str();
    while (*p)
    {
        char* end = nullptr;
        double v = std::strtod(p, &end);
        if (end == p)
            break;
        out.push_back(v);
        p = end;
        while (*p == ',' || *p == ';' || *p == ' ')
            ++p;
    }
    return out;
}

static Region makeShape(const std::string& spec)
{
    Region r;
    if (spec.rfind("rect,", 0) == 0)
    {
        auto v = parseList(spec.substr(5));
        if (v.size() < 4)
            return r;
        return MakeRectangle((int)std::lround(v[0]), (int)std::lround(v[1]),
                             (int)std::lround(v[2]), (int)std::lround(v[3]));
    }
    if (spec.rfind("circle,", 0) == 0)
    {
        auto v = parseList(spec.substr(7));
        if (v.size() < 3)
            return r;
        // 用与结构元相同的栅格化规则生成 gen_circle 区域（含圆心/直径约定）。
        const double row = v[0], col = v[1], rad = v[2];
        const int k = CircleSEIndex(rad);
        const std::vector<Run> se = CircleStructuringElement(rad);
        const int cr = (int)std::lround(row), cc = (int)std::lround(col);
        for (const Run& s : se)
            r.runs.push_back(Run{cr + s.x, cc + s.y, cc + s.z});
        (void)k;
        r.normalize();
        return r;
    }
    if (spec.rfind("runs,", 0) == 0)
    {
        const std::string path = spec.substr(5);
        FILE* f = std::fopen(path.c_str(), "rb");
        if (!f)
            return r;
        char line[256];
        while (std::fgets(line, sizeof(line), f))
        {
            if (line[0] == '#' || line[0] == '\n')
                continue;
            int a, b, c;
            if (std::sscanf(line, "%d %d %d", &a, &b, &c) == 3)
                r.runs.push_back(Run{a, b, c});
        }
        std::fclose(f);
        r.normalize();
        return r;
    }
    return r;
}

static void dumpRegion(const Region& r, const char* tag)
{
    std::printf("%s AREA %.0f RUNS %zu\n", tag, r.area(), r.runs.size());
    for (const Run& run : r.runs)
        std::printf("RUN %d %d %d\n", run.x, run.y, run.z);
}

static Region applyOp(const std::string& op, const Region& in, double p1, double p2,
                      const Options& opt)
{
    if (op == "erosion_circle")
        return ErosionCircle(in, p1, opt);
    if (op == "dilation_circle")
        return DilationCircle(in, p1, opt);
    if (op == "opening_circle")
        return OpeningCircle(in, p1, opt);
    if (op == "closing_circle")
        return ClosingCircle(in, p1, opt);
    if (op == "erosion_rectangle1")
        return ErosionRectangle1(in, (int)p1, (int)p2, opt);
    if (op == "dilation_rectangle1")
        return DilationRectangle1(in, (int)p1, (int)p2, opt);
    if (op == "opening_rectangle1")
        return OpeningRectangle1(in, (int)p1, (int)p2, opt);
    if (op == "closing_rectangle1")
        return ClosingRectangle1(in, (int)p1, (int)p2, opt);
    if (op == "thinning")
        return Thinning(in);
    std::fprintf(stderr, "unknown op %s\n", op.c_str());
    return Region();
}

// ---------------------------------------------------------------- 自检

static bool expectRegion(const Region& got, const char* name, std::vector<Run> want)
{
    Region w;
    w.runs = std::move(want);
    w.normalize();
    bool ok = got.runs.size() == w.runs.size();
    if (ok)
        for (size_t i = 0; i < got.runs.size(); ++i)
            if (got.runs[i].x != w.runs[i].x || got.runs[i].y != w.runs[i].y ||
                got.runs[i].z != w.runs[i].z)
            {
                ok = false;
                break;
            }
    if (!ok)
    {
        std::printf("[FAIL] %s\n  got %zu runs:\n", name, got.runs.size());
        for (const Run& r : got.runs)
            std::printf("    %d %d %d\n", r.x, r.y, r.z);
        std::printf("  want %zu runs:\n", w.runs.size());
        for (const Run& r : w.runs)
            std::printf("    %d %d %d\n", r.x, r.y, r.z);
    }
    else
        std::printf("[ OK ] %s\n", name);
    return ok;
}

static int selftest()
{
    int fails = 0;
    auto rect = [](int r1, int c1, int r2, int c2) {
        Region r;
        for (int row = r1; row <= r2; ++row)
            r.runs.push_back(Run{row, c1, c2});
        r.normalize();
        return r;
    };
    // 1) 结构元圆：R=1 (2x2), R=1.5 (十字), R=2 (12 像素)
    {
        auto se = CircleStructuringElement(1.0);
        std::vector<Run> want = {{-1, -1, 0}, {0, -1, 0}};
        fails += !expectRegion(Region{se}, "SE circle R=1", want) ? 1 : 0;
    }
    {
        auto se = CircleStructuringElement(1.5);
        std::vector<Run> want = {{-1, 0, 0}, {0, -1, 1}, {1, 0, 0}};
        fails += !expectRegion(Region{se}, "SE circle R=1.5", want) ? 1 : 0;
    }
    {
        auto se = CircleStructuringElement(2.0);
        std::vector<Run> want = {{-2, -1, 0}, {-1, -2, 1}, {0, -2, 1}, {1, -1, 0}};
        fails += !expectRegion(Region{se}, "SE circle R=2", want) ? 1 : 0;
    }
    // 2) 矩形结构元：4x3 -> 行 [-1..1]，列 [-1..2]
    {
        auto se = RectangleStructuringElement(4, 3);
        std::vector<Run> want = {{-1, -1, 2}, {0, -1, 2}, {1, -1, 2}};
        fails += !expectRegion(Region{se}, "SE rect 4x3", want) ? 1 : 0;
    }
    // 3) 单像素膨胀出结构元：R=2
    {
        Region px;
        px.runs.push_back(Run{100, 100, 100});
        Region got = DilationCircle(px, 2.0);
        std::vector<Run> want;
        for (const Run& s : CircleStructuringElement(2.0))
            want.push_back(Run{100 + s.x, 100 + s.y, 100 + s.z});
        fails += !expectRegion(got, "dilation_circle single pixel R=2", want) ? 1 : 0;
    }
    // 4) 矩形腐蚀的偶数尺寸对齐：4x3 在 5..13 上得到 rows 6..12, cols 6..11
    {
        Region got = ErosionRectangle1(rect(5, 5, 13, 13), 4, 3);
        std::vector<Run> want;
        for (int row = 6; row <= 12; ++row)
            want.push_back(Run{row, 6, 11});
        fails += !expectRegion(got, "erosion_rectangle1 4x3 on rect 5..13", want) ? 1 : 0;
    }
    // 5) 圆腐蚀的反射对齐：R=2 在 0..20 上得到 rows/cols 1..18
    {
        Region got = ErosionCircle(rect(0, 0, 20, 20), 2.0);
        std::vector<Run> want;
        for (int row = 1; row <= 18; ++row)
            want.push_back(Run{row, 1, 18});
        fails += !expectRegion(got, "erosion_circle R=2 on rect 0..20", want) ? 1 : 0;
    }
    // 6) opening_circle R=2 在 5..13 上：首尾行向内缩 1 像素
    {
        Region got = OpeningCircle(rect(5, 5, 13, 13), 2.0);
        std::vector<Run> want;
        want.push_back(Run{5, 6, 12});
        for (int row = 6; row <= 12; ++row)
            want.push_back(Run{row, 5, 13});
        want.push_back(Run{13, 6, 12});
        fails += !expectRegion(got, "opening_circle R=2 on rect 5..13", want) ? 1 : 0;
    }
    // 7) 空结果
    {
        Region got = ErosionCircle(rect(0, 0, 0, 0), 5.0);
        fails += !expectRegion(got, "empty erosion", {}) ? 1 : 0;
    }
    // 7b) 5 像素宽的线用 R=3.5（直径 7）腐蚀：某一 SE 行的 1D 腐蚀为空，
    //     全局交集必须为空（回归：曾错误地返回上一行交集）。
    {
        Region line = rect(0, 0, 0, 4);
        fails += !expectRegion(ErosionCircle(line, 3.5), "erosion_circle R=3.5 narrow line",
                               {})
                     ? 1
                     : 0;
        fails += !expectRegion(OpeningCircle(line, 3.5), "opening_circle R=3.5 narrow line",
                               {})
                     ? 1
                     : 0;
    }
    // 8) clip_region：图像 10x10 时膨胀裁剪到 [0,9]
    {
        Options opt;
        opt.clip = true;
        opt.imageWidth = opt.imageHeight = 10;
        Region got = DilationRectangle1(rect(0, 0, 3, 3), 5, 5, opt);
        std::vector<Run> want;
        for (int row = 0; row <= 5; ++row)
            want.push_back(Run{row, 0, 5});
        fails += !expectRegion(got, "dilation_rectangle1 clip 10x10", want) ? 1 : 0;
    }
    std::printf("== morph selftest: %s (%d failures) ==\n", fails == 0 ? "PASS" : "FAIL", fails);
    return fails == 0 ? 0 : 1;
}

int main(int argc, char** argv)
{
    if (argc < 2)
    {
        std::printf("usage: morphTest --kind case --op OP --shape SHAPE [--p1 v --p2 v "
                    "--clip 0|1 --imgW W --imgH H] | --selftest\n");
        return 2;
    }
    for (int i = 1; i < argc; ++i)
        if (std::string(argv[i]) == "--selftest")
            return selftest();

    std::string kind = "case", op = "erosion_circle", shape = "rect,5,5,13,13";
    double p1 = 2, p2 = 2;
    int clip = 0, imgW = 0, imgH = 0, repeat = 0;
    for (int i = 1; i < argc; ++i)
    {
        const std::string s = argv[i];
        auto next = [&]() { return std::string(argv[++i]); };
        if (s == "--kind") kind = next();
        else if (s == "--op") op = next();
        else if (s == "--shape") shape = next();
        else if (s == "--p1") p1 = std::atof(next().c_str());
        else if (s == "--p2") p2 = std::atof(next().c_str());
        else if (s == "--clip") clip = std::atoi(next().c_str());
        else if (s == "--imgW") imgW = std::atoi(next().c_str());
        else if (s == "--imgH") imgH = std::atoi(next().c_str());
        else if (s == "--repeat") repeat = (std::max)(1, std::atoi(next().c_str()));
    }
    Options opt;
    opt.clip = clip != 0;
    opt.imageWidth = imgW;
    opt.imageHeight = imgH;

    const Region in = makeShape(shape);
    Region out;
    double bestMs = 1e30;
    const int reps = repeat > 0 ? repeat : 1;
    try
    {
        for (int rep = 0; rep < reps; ++rep)
        {
            const auto t0 = std::chrono::steady_clock::now();
            out = applyOp(op, in, p1, p2, opt);
            const auto t1 = std::chrono::steady_clock::now();
            const double ms =
                std::chrono::duration<double, std::milli>(t1 - t0).count();
            bestMs = (std::min)(bestMs, ms);
        }
    }
    catch (std::exception& e)
    {
        std::printf("ERROR %s\n", e.what());
        return 3;
    }
    std::printf("CASE op=%s shape=%s p1=%g p2=%g clip=%d img=%dx%d\n", op.c_str(), shape.c_str(),
                p1, p2, clip, imgW, imgH);
    if (repeat > 0)
        std::printf("TIME %.3f ms (%d reps)\n", bestMs, reps);
    dumpRegion(in, "IN");
    dumpRegion(out, "OUT");
    return 0;
}
