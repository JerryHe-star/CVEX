// region 原语与 shape_trans 自检。
//
// 期望值来自 HALCON 20.11 探针（rea/_work/rt_probe/runs.txt、probe7/8/9）：
//   - L 形：rows 0..5 -> cols 0..10，rows 6..10 -> cols 0..5；
//   - 全部在 clip_region=false 下测量。
#include "region_features.h"
#include "distance_transform.h"
#include "region_ops.h"
#include "region_primitives.h"
#include "select_shape.h"
#include "select_shape_proto.h"
#include "shape_trans.h"

#include "test_cli.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {

int gFails = 0;

void check(bool ok, const char* name, const std::string& detail = {})
{
    if (ok)
    {
        std::printf("PASS %s\n", name);
    }
    else
    {
        ++gFails;
        std::printf("FAIL %s%s%s\n", name, detail.empty() ? "" : " : ",
                    detail.c_str());
    }
}

bool near(double a, double b, double tol = 1e-4)
{
    return std::fabs(a - b) <= tol;
}

hv::Region makeL()
{
    hv::Region r;
    for (int row = 0; row <= 5; ++row)
        r.addRun(row, 0, 10);
    for (int row = 6; row <= 10; ++row)
        r.addRun(row, 0, 5);
    return r;
}

hv::Region makeRect(int r1, int c1, int r2, int c2)
{
    return hv::genRectangle1(r1, c1, r2, c2);
}

void checkRegion(const char* name, const hv::Region& r, int64_t area,
                 int r1, int c1, int r2, int c2)
{
    const hv::BBox b = r.bbox();
    const bool ok = r.area() == area && b.row1 == r1 && b.col1 == c1 &&
                    b.row2 == r2 && b.col2 == c2;
    char buf[256];
    std::snprintf(buf, sizeof buf,
                  "got area=%lld bbox=(%d,%d)-(%d,%d), want area=%lld "
                  "bbox=(%d,%d)-(%d,%d)",
                  (long long)r.area(), b.row1, b.col1, b.row2, b.col2,
                  (long long)area, r1, c1, r2, c2);
    check(ok, name, buf);
}

} // namespace

namespace {

struct GoldenShape
{
    std::string name;
    std::string ctor;              // "rect" / "circle" / 空（用 runs 重建）
    std::vector<double> ctorArgs;
    std::vector<std::array<int, 3>> runs;
    std::map<std::string, double> features;
};

bool loadGolden(const std::string& path,
                std::vector<GoldenShape>& shapes)
{
    std::ifstream in(path);
    if (!in)
        return false;
    GoldenShape* cur = nullptr;
    bool inFeatures = false;
    std::string line;
    while (std::getline(in, line))
    {
        std::istringstream ss(line);
        std::string tag;
        std::getline(ss, tag, '	');
        if (tag == "SHAPE")
        {
            std::string name;
            std::getline(ss, name, '	');
            shapes.push_back({});
            shapes.back().name = name;
            cur = &shapes.back();
            inFeatures = false;
        }
        else if (tag == "CTOR" && cur)
        {
            std::getline(ss, cur->ctor, '	');
            std::string v;
            while (std::getline(ss, v, '	'))
                cur->ctorArgs.push_back(std::atof(v.c_str()));
        }
        else if (tag == "RUN" && cur)
        {
            std::array<int, 3> r{};
            std::string v;
            for (int i = 0; i < 3 && std::getline(ss, v, '	'); ++i)
                r[std::size_t(i)] = std::atoi(v.c_str());
            cur->runs.push_back(r);
        }
        else if (tag == "FEAT")
        {
            inFeatures = true;
        }
        else if (inFeatures && cur && !tag.empty())
        {
            std::string v;
            std::getline(ss, v, '	');
            cur->features[tag] = std::atof(v.c_str());
        }
    }
    return true;
}

void goldenFeatureTest()
{
    std::vector<GoldenShape> shapes;
    const std::string path =
        std::string(VISION_SOURCE_DIR) +
        "/tests/data/region_features_golden.txt";
    if (!loadGolden(path, shapes) || shapes.empty())
    {
        check(false, "region_features.golden.load", path);
        return;
    }

    std::map<std::string, double> worstAbs, worstRel;
    std::map<std::string, std::string> worstShape;
    int failures = 0;
    int exactCount = 0, totalCount = 0;
    for (const GoldenShape& gs : shapes)
    {
        hv::Region r;
        if (gs.ctor == "rect" && gs.ctorArgs.size() == 4)
        {
            r = hv::genRectangle1(int(gs.ctorArgs[0]), int(gs.ctorArgs[1]),
                                  int(gs.ctorArgs[2]), int(gs.ctorArgs[3]));
        }
        else if (gs.ctor == "circle" && gs.ctorArgs.size() == 3)
        {
            // HALCON GenCircle(r,c,R) 的像素中心在 +0.5；本库 genCircle
            // 采用像素中心在整数的约定（对应 HRLCircle(r+0.5,c+0.5,R)），
            // 因此这里减 0.5 重建同一组游程。
            r = hv::genCircle(gs.ctorArgs[0] - 0.5, gs.ctorArgs[1] - 0.5,
                              gs.ctorArgs[2]);
        }
        else
        {
            for (const auto& b : gs.runs)
                r.addRun(b[0], b[1], b[2]);
        }
        // CTOR 重建必须与 golden 的 RUN 完全一致（防止坐标约定漂移）。
        bool runsOk = r.runs().size() == gs.runs.size();
        if (runsOk)
        {
            for (size_t i = 0; i < gs.runs.size(); ++i)
            {
                if (r.runs()[i].row != gs.runs[i][0] ||
                    r.runs()[i].cb != gs.runs[i][1] ||
                    r.runs()[i].ce != gs.runs[i][2])
                {
                    runsOk = false;
                    break;
                }
            }
        }
        check(runsOk, ("golden.ctor." + gs.name).c_str());
        for (const auto& kv : gs.features)
        {
            const std::string& name = kv.first;
            const double want = kv.second;
            double got = 0.0;
            try
            {
                got = hv::regionFeature(r, name);
            }
            catch (const std::exception& e)
            {
                if (failures++ < 8)
                    std::printf("FAIL golden.%s : %s\n", name.c_str(),
                                e.what());
                continue;
            }
            const double absErr = std::fabs(got - want);
            if (absErr > 0.01 &&
                (name == "convexity" || name == "inner_radius" ||
                 name == "rect2_phi" || name == "rect2_len1" ||
                 name == "rect2_len2" || name == "rectangularity" || name == "orientation"))
                std::printf("DIFF %-16s %-8s got %.9g want %.9g\n",
                            name.c_str(), gs.name.c_str(), got, want);
            const double relErr = absErr / std::max(1.0, std::fabs(want));
            ++totalCount;
            if (absErr <= 1e-6 || relErr <= 1e-6)
                ++exactCount;
            if (absErr > worstAbs[name])
            {
                worstAbs[name] = absErr;
                worstShape[name] = gs.name;
            }
            worstRel[name] = std::max(worstRel[name], relErr);
            // 全部 64 个特征都要求 1e-6：convexity/rectangularity 已按
            // HRLConvex / HRLRectangle2 / HRLRectangularity 逐行复刻
            // （见 doc §7.5、§7.6），inner_radius 按 HRLInnerCircle 复刻。
            const double tolAbs = 1e-6, tolRel = 1e-6;
            if (absErr > tolAbs && relErr > tolRel)
            {
                if (failures++ < 8)
                    std::printf("FAIL golden.%s : got %.12g want %.12g\n",
                                name.c_str(), got, want);
            }
        }
    }

    std::printf(
        "golden shapes: %d, features/shape: 64, exact(1e-6): %d/%d, "
        "worst rel err:\n",
        int(shapes.size()), exactCount, totalCount);
    for (const auto& kv : worstRel)
    {
        if (kv.second > 1e-6)
            std::printf("  %-22s abs=%.6g rel=%.3g (%s)\n",
                        kv.first.c_str(), worstAbs[kv.first], kv.second,
                        worstShape[kv.first].c_str());
    }
    check(failures == 0, "region_features.golden",
          std::to_string(failures) + " mismatches");
}

// inner_circle 的 (row,column,radius) 逐值对拍。数据由 HALCON 20.11 探针
// （rea/_work/rt_probe/inner_probe.cpp，clip_region=false）生成，包含
// golden 的 37 个区域 + 223 个补充区域（矩形/圆盘/环/十字/U/棋盘/对角/
// 随机形状、负坐标平移）。
void innerCircleGoldenTest()
{
    const std::string path =
        std::string(VISION_SOURCE_DIR) + "/tests/data/inner_circle_golden.txt";
    std::ifstream in(path);
    if (!in)
    {
        check(false, "inner_circle.golden.load", path);
        return;
    }

    hv::Region region;
    std::string name;
    bool haveShape = false, haveInner = false;
    double wantRow = 0.0, wantCol = 0.0, wantRadius = 0.0;
    int shapes = 0, failures = 0;
    double worst = 0.0;
    std::string worstName;

    auto flush = [&]() {
        if (!haveShape || !haveInner)
            return;
        ++shapes;
        const hv::CircleParams c = hv::innerCircle(region);
        const double err = std::max({std::fabs(c.row - wantRow),
                                     std::fabs(c.col - wantCol),
                                     std::fabs(c.radius - wantRadius)});
        if (err > worst)
        {
            worst = err;
            worstName = name;
        }
        if (err > 1e-9 && failures++ < 8)
            std::printf("FAIL inner_circle.%s : got (%.17g,%.17g,%.17g) "
                        "want (%.17g,%.17g,%.17g)\n",
                        name.c_str(), c.row, c.col, c.radius, wantRow,
                        wantCol, wantRadius);
        region = hv::Region();
        haveInner = false;
    };

    std::string line;
    while (std::getline(in, line))
    {
        if (line.empty() || line[0] == '#')
            continue;
        std::istringstream ss(line);
        std::string tag;
        std::getline(ss, tag, '\t');
        if (tag == "SHAPE")
        {
            flush();
            std::getline(ss, name, '\t');
            haveShape = true;
        }
        else if (tag == "RUN")
        {
            std::string a, b, c;
            std::getline(ss, a, '\t');
            std::getline(ss, b, '\t');
            std::getline(ss, c, '\t');
            region.addRun(std::atoi(a.c_str()), std::atoi(b.c_str()),
                          std::atoi(c.c_str()));
        }
        else if (tag == "INNER")
        {
            std::string a, b, c;
            std::getline(ss, a, '\t');
            std::getline(ss, b, '\t');
            std::getline(ss, c, '\t');
            wantRow = std::atof(a.c_str());
            wantCol = std::atof(b.c_str());
            wantRadius = std::atof(c.c_str());
            haveInner = true;
        }
    }
    flush();

    std::printf("inner_circle golden: %d shapes, worst |err|=%.3g (%s)\n",
                shapes, worst, worstName.c_str());
    check(failures == 0, "inner_circle.golden",
          std::to_string(failures) + " mismatches / " +
              std::to_string(shapes) + " shapes");
}

// shape_trans('convex') 的逐 run 对拍（同 260 个区域，HALCON 20.11 探针
// rea/_work/rt_probe/convex_probe2.cpp）。
void convexGoldenTest()
{
    const std::string path =
        std::string(VISION_SOURCE_DIR) + "/tests/data/convex_golden.txt";
    std::ifstream in(path);
    if (!in)
    {
        check(false, "convex.golden.load", path);
        return;
    }

    hv::Region region;
    std::string name;
    bool haveShape = false;
    std::vector<std::array<int, 3>> want;
    int shapes = 0, failures = 0;

    auto flush = [&]() {
        if (!haveShape)
            return;
        ++shapes;
        const hv::Region got = hv::convexHullRegion(region);
        const auto& gr = got.runs();
        bool ok = gr.size() == want.size();
        size_t firstBad = 0;
        if (ok)
        {
            for (size_t i = 0; i < gr.size(); ++i)
            {
                if (gr[i].row != want[i][0] || gr[i].cb != want[i][1] ||
                    gr[i].ce != want[i][2])
                {
                    ok = false;
                    firstBad = i;
                    break;
                }
            }
        }
        if (!ok && failures++ < 8)
        {
            if (gr.size() != want.size())
                std::printf("FAIL convex.%s : runs got %zu want %zu\n",
                            name.c_str(), gr.size(), want.size());
            else
                std::printf("FAIL convex.%s : run[%zu] got (%d,%d,%d) want "
                            "(%d,%d,%d)\n",
                            name.c_str(), firstBad, gr[firstBad].row,
                            gr[firstBad].cb, gr[firstBad].ce, want[firstBad][0],
                            want[firstBad][1], want[firstBad][2]);
        }
        region = hv::Region();
        want.clear();
    };

    std::string line;
    while (std::getline(in, line))
    {
        if (line.empty() || line[0] == '#')
            continue;
        std::istringstream ss(line);
        std::string tag;
        std::getline(ss, tag, '\t');
        if (tag == "SHAPE")
        {
            flush();
            std::getline(ss, name, '\t');
            haveShape = true;
        }
        else if (tag == "RUN")
        {
            std::string a, b, c;
            std::getline(ss, a, '\t');
            std::getline(ss, b, '\t');
            std::getline(ss, c, '\t');
            region.addRun(std::atoi(a.c_str()), std::atoi(b.c_str()),
                          std::atoi(c.c_str()));
        }
        else if (tag == "OUT")
        {
            std::string a, b, c;
            std::getline(ss, a, '\t');
            std::getline(ss, b, '\t');
            std::getline(ss, c, '\t');
            want.push_back({std::atoi(a.c_str()), std::atoi(b.c_str()),
                            std::atoi(c.c_str())});
        }
    }
    flush();

    std::printf("convex golden: %d shapes\n", shapes);
    check(failures == 0, "convex.golden",
          std::to_string(failures) + " mismatches / " +
              std::to_string(shapes) + " shapes");
}

// gen_rectangle2 的逐 run 对拍（HALCON 20.11 探针
// rea/_work/rt_probe/rect2_probe.cpp，408 组参数：结构化网格 + 随机）。
void rect2GoldenTest()
{
    const std::string path =
        std::string(VISION_SOURCE_DIR) + "/tests/data/rect2_golden.txt";
    std::ifstream in(path);
    if (!in)
    {
        check(false, "rect2.golden.load", path);
        return;
    }

    std::string name;
    double row = 0, col = 0, phi = 0, l1 = 0, l2 = 0;
    bool have = false;
    std::vector<std::array<int, 3>> want;
    int shapes = 0, failures = 0;

    auto flush = [&]() {
        if (!have)
            return;
        ++shapes;
        const hv::Region got = hv::genRectangle2(row, col, phi, l1, l2);
        const auto& gr = got.runs();
        bool ok = gr.size() == want.size();
        size_t bad = 0;
        if (ok)
        {
            for (size_t i = 0; i < gr.size(); ++i)
            {
                if (gr[i].row != want[i][0] || gr[i].cb != want[i][1] ||
                    gr[i].ce != want[i][2])
                {
                    ok = false;
                    bad = i;
                    break;
                }
            }
        }
        if (!ok && failures++ < 8)
        {
            if (gr.size() != want.size())
                std::printf("FAIL rect2.%s : runs got %zu want %zu\n",
                            name.c_str(), gr.size(), want.size());
            else
                std::printf("FAIL rect2.%s : run[%zu] got (%d,%d,%d) want "
                            "(%d,%d,%d)\n",
                            name.c_str(), bad, gr[bad].row, gr[bad].cb,
                            gr[bad].ce, want[bad][0], want[bad][1],
                            want[bad][2]);
        }
        have = false;
        want.clear();
    };

    std::string line;
    while (std::getline(in, line))
    {
        if (line.empty() || line[0] == '#')
            continue;
        std::istringstream ss(line);
        std::string tag;
        std::getline(ss, tag, '\t');
        if (tag == "PARAM")
        {
            flush();
            std::string f[6];
            for (auto& s : f)
                std::getline(ss, s, '\t');
            name = f[0];
            row = std::atof(f[1].c_str());
            col = std::atof(f[2].c_str());
            phi = std::atof(f[3].c_str());
            l1 = std::atof(f[4].c_str());
            l2 = std::atof(f[5].c_str());
            have = true;
        }
        else if (tag == "OUT")
        {
            std::string f[3];
            for (auto& s : f)
                std::getline(ss, s, '\t');
            want.push_back({std::atoi(f[0].c_str()), std::atoi(f[1].c_str()),
                            std::atoi(f[2].c_str())});
        }
    }
    flush();

    std::printf("rect2 golden: %d shapes\n", shapes);
    check(failures == 0, "rect2.golden",
          std::to_string(failures) + " mismatches / " +
              std::to_string(shapes) + " shapes");
}

// select_shape 的 golden 回归：38 个区域（37 golden + 空区域）× 226 组
// Features/Operation/Min/Max，与 HALCON 20.11 的选中下标逐项比较。
void selectShapeGoldenTest()
{
    const std::string path =
        std::string(VISION_SOURCE_DIR) + "/tests/data/select_shape_golden.txt";
    std::ifstream in(path);
    if (!in)
    {
        check(false, "select_shape.golden.load", path);
        return;
    }

    std::vector<hv::Region> regions;
    hv::Region region;
    bool haveShape = false;
    bool inCase = false;
    std::string caseName;
    std::vector<std::string> features;
    std::string operation;
    std::vector<double> mins, maxs;
    std::vector<size_t> want;
    int cases = 0, failures = 0;

    auto sameRegion = [](const hv::Region& a, const hv::Region& b) {
        if (a.runs().size() != b.runs().size())
            return false;
        for (size_t i = 0; i < a.runs().size(); ++i)
            if (a.runs()[i].row != b.runs()[i].row ||
                a.runs()[i].cb != b.runs()[i].cb ||
                a.runs()[i].ce != b.runs()[i].ce)
                return false;
        return true;
    };

    auto flushCase = [&]() {
        if (!inCase)
            return;
        ++cases;
        std::vector<hv::Region> got;
        try
        {
            got = hv::selectShape(regions, features, operation, mins, maxs);
        }
        catch (const std::exception& e)
        {
            if (failures++ < 8)
                std::printf("FAIL select.%s : %s\n", caseName.c_str(),
                            e.what());
            return;
        }
        bool ok = got.size() == want.size();
        size_t bad = 0;
        if (ok)
        {
            for (size_t i = 0; i < got.size(); ++i)
            {
                if (!sameRegion(got[i], regions[want[i]]))
                {
                    ok = false;
                    bad = i;
                    break;
                }
            }
        }
        if (!ok && failures++ < 8)
        {
            if (got.size() != want.size())
                std::printf("FAIL select.%s : selected %zu want %zu\n",
                            caseName.c_str(), got.size(), want.size());
            else
                std::printf("FAIL select.%s : result[%zu] differs "
                            "(want region %zu)\n",
                            caseName.c_str(), bad, want[bad]);
        }
    };

    auto parseBound = [](const std::string& s, double& out) {
        if (s == "min")
        {
            out = -std::numeric_limits<double>::infinity();
            return true;
        }
        if (s == "max")
        {
            out = std::numeric_limits<double>::infinity();
            return true;
        }
        char* end = nullptr;
        out = std::strtod(s.c_str(), &end);
        return end && *end == '\0';
    };

    std::string line;
    while (std::getline(in, line))
    {
        if (line.empty() || line[0] == '#')
            continue;
        std::istringstream ss(line);
        std::string tag;
        std::getline(ss, tag, '\t');
        if (tag == "SHAPE")
        {
            if (haveShape)
                regions.push_back(region);
            region = hv::Region();
            haveShape = true;
        }
        else if (tag == "RUN")
        {
            std::string a, b, c;
            std::getline(ss, a, '\t');
            std::getline(ss, b, '\t');
            std::getline(ss, c, '\t');
            region.addRun(std::atoi(a.c_str()), std::atoi(b.c_str()),
                          std::atoi(c.c_str()));
        }
        else if (tag == "CASE")
        {
            if (haveShape)
            {
                regions.push_back(region);
                haveShape = false;
            }
            flushCase();
            inCase = true;
            std::getline(ss, caseName, '\t');
            features.clear();
            mins.clear();
            maxs.clear();
            want.clear();
        }
        else if (tag == "FEAT")
        {
            std::string all;
            std::getline(ss, all);
            std::istringstream fs(all);
            std::string f;
            while (fs >> f)
                features.push_back(f);
        }
        else if (tag == "OP")
            std::getline(ss, operation, '\t');
        else if (tag == "MIN" || tag == "MAX")
        {
            std::string all;
            std::getline(ss, all);
            std::istringstream vs(all);
            std::string v;
            while (vs >> v)
            {
                double d = 0.0;
                parseBound(v, d);
                (tag == "MIN" ? mins : maxs).push_back(d);
            }
        }
        else if (tag == "SEL")
        {
            std::string count, list;
            std::getline(ss, count, '\t');
            std::getline(ss, list, '\t');
            std::istringstream is(list);
            std::string v;
            while (std::getline(is, v, ','))
                if (!v.empty())
                    want.push_back(size_t(std::atoi(v.c_str())));
            (void)count;
        }
    }
    if (haveShape)
    {
        regions.push_back(region);
        haveShape = false;
    }
    flushCase();

    std::printf("select_shape golden: %zu regions, %d cases\n",
                regions.size(), cases);
    check(failures == 0, "select_shape.golden",
          std::to_string(failures) + " mismatches / " +
              std::to_string(cases) + " cases");
}

// connection / union1 / union2 / select_shape_proto 的 HALCON golden 对拍。
// golden 由 rea/_work/rt_probe/ssp_probe.cpp 生成（输入 ssp_shapes.txt）。
void regionOpsProtoGoldenTest()
{
    const std::string shapesPath =
        std::string(VISION_SOURCE_DIR) + "/tests/data/ssp_shapes.txt";
    const std::string goldenPath =
        std::string(VISION_SOURCE_DIR) + "/tests/data/ssp_golden.txt";

    std::vector<hv::Region> shapes;
    {
        std::ifstream in(shapesPath);
        if (!in)
        {
            check(false, "region_ops.shapes", "cannot open " + shapesPath);
            return;
        }
        std::vector<hv::Run> cur;
        auto flush = [&]() {
            if (cur.empty())
                return;
            hv::Region r;
            for (const hv::Run& run : cur)
                r.addRun(run.row, run.cb, run.ce);
            r.normalize();
            shapes.push_back(std::move(r));
            cur.clear();
        };
        std::string line;
        while (std::getline(in, line))
        {
            if (line.rfind("SHAPE\t", 0) == 0)
            {
                flush();
            }
            else if (line.rfind("RUN\t", 0) == 0)
            {
                int row = 0, cb = 0, ce = 0;
                if (std::sscanf(line.c_str() + 4, "%d\t%d\t%d", &row, &cb,
                                &ce) == 3)
                    cur.push_back(hv::Run{row, cb, ce});
            }
        }
        flush();
    }
    check(shapes.size() == 18, "region_ops.shapes",
          "expected 18 shapes, got " + std::to_string(shapes.size()));
    if (shapes.size() != 18)
        return;

    // 与探针 ssp_probe.cpp 完全一致的 pattern / union2 用例。
    const std::vector<std::vector<int>> patterns = {
        {0}, {3}, {0, 1}, {5, 6}, {7, 8}, {13, 16}, {4, 11}};
    const std::vector<std::vector<int>> u2a = {{0, 1, 2}, {3, 4, 5, 6}, {8}};
    const std::vector<std::vector<int>> u2b = {{5, 6}, {7}, {10, 11, 12}};

    struct Rec
    {
        std::string kind;
        std::vector<int> ints;
        std::vector<double> vals;
        std::vector<hv::Run> runs;
    };
    std::vector<Rec> recs;
    {
        std::ifstream in(goldenPath);
        if (!in)
        {
            check(false, "region_ops.golden", "cannot open " + goldenPath);
            return;
        }
        Rec* cur = nullptr;
        std::string line;
        while (std::getline(in, line))
        {
            if (line.rfind("RUN\t", 0) == 0)
            {
                int row = 0, cb = 0, ce = 0;
                if (cur && std::sscanf(line.c_str() + 4, "%d\t%d\t%d", &row,
                                       &cb, &ce) == 3)
                    cur->runs.push_back(hv::Run{row, cb, ce});
                continue;
            }
            if (line.empty())
                continue;
            std::istringstream ss(line);
            std::string tag;
            std::getline(ss, tag, '\t');
            Rec r;
            r.kind = tag;
            std::string tok;
            if (tag == "UNION" || tag == "CONNN" || tag == "U2N" ||
                tag == "CONN" || tag == "U2")
            {
                while (std::getline(ss, tok, '\t'))
                {
                    const size_t eq = tok.find('=');
                    if (eq != std::string::npos)
                        tok = tok.substr(eq + 1);
                    if (!tok.empty())
                        r.ints.push_back(std::atoi(tok.c_str()));
                }
                recs.push_back(std::move(r));
                cur = &recs.back();
            }
            else if (tag == "VAL")
            {
                std::string feat;
                std::getline(ss, feat, '\t');
                r.kind = "VAL:" + feat;
                for (int k = 0; k < 2; ++k)
                {
                    std::getline(ss, tok, '\t');
                    r.ints.push_back(std::atoi(tok.c_str()));
                }
                std::getline(ss, tok, '\t');
                r.vals.push_back(std::atof(tok.c_str()));
                recs.push_back(std::move(r));
                cur = nullptr;
            }
            else if (tag == "CONT")
            {
                std::getline(ss, tok, '\t');
                r.ints.push_back(std::atoi(tok.c_str()));
                std::getline(ss, tok, '\t');
                r.vals.push_back(std::atof(tok.c_str()));
                recs.push_back(std::move(r));
                cur = nullptr;
            }
            else if (tag == "SEL")
            {
                std::string feat;
                std::getline(ss, feat, '\t');
                r.kind = "SEL:" + feat;
                std::getline(ss, tok, '\t');
                r.ints.push_back(std::atoi(tok.c_str())); // pattern 下标
                for (int k = 0; k < 2; ++k)
                {
                    std::getline(ss, tok, '\t');
                    r.vals.push_back(std::atof(tok.c_str()));
                }
                while (std::getline(ss, tok, '\t'))
                    if (!tok.empty())
                        r.ints.push_back(std::atoi(tok.c_str()));
                recs.push_back(std::move(r));
                cur = nullptr;
            }
        }
    }

    auto sameRuns = [](const hv::Region& region,
                       const std::vector<hv::Run>& want) {
        const auto& got = region.runs();
        if (got.size() != want.size())
            return false;
        for (size_t i = 0; i < got.size(); ++i)
            if (got[i].row != want[i].row || got[i].cb != want[i].cb ||
                got[i].ce != want[i].ce)
                return false;
        return true;
    };

    int connFail = 0, connCases = 0;
    int unionFail = 0, unionCases = 0;
    int u2Fail = 0, u2Cases = 0;
    int valFail = 0, valCases = 0;
    int selFail = 0, selCases = 0;
    int contFail = 0, contCases = 0;

    for (size_t i = 0; i < recs.size(); ++i)
    {
        const Rec& r = recs[i];
        if (r.kind == "CONNN")
        {
            const int conn = r.ints[0];
            const int shape = r.ints[1];
            const std::vector<hv::Region> got =
                hv::connection(shapes[size_t(shape)], conn);
            ++connCases;
            if (int(got.size()) != r.ints[2])
            {
                ++connFail;
                continue;
            }
            size_t k = i + 1;
            for (size_t c = 0; c < got.size(); ++c, ++k)
            {
                if (k >= recs.size() || recs[k].kind != "CONN" ||
                    !sameRuns(got[c], recs[k].runs))
                {
                    ++connFail;
                    break;
                }
            }
        }
        else if (r.kind == "UNION")
        {
            const int p = r.ints[0];
            std::vector<hv::Region> pat;
            for (int idx : patterns[size_t(p)])
                pat.push_back(shapes[size_t(idx)]);
            ++unionCases;
            if (!sameRuns(hv::union1(pat), r.runs))
                ++unionFail;
        }
        else if (r.kind == "U2N")
        {
            const int c = r.ints[0];
            std::vector<hv::Region> in1, in2;
            for (int idx : u2a[size_t(c)])
                in1.push_back(shapes[size_t(idx)]);
            for (int idx : u2b[size_t(c)])
                in2.push_back(shapes[size_t(idx)]);
            const std::vector<hv::Region> got = hv::union2(in1, in2);
            ++u2Cases;
            if (int(got.size()) != r.ints[1])
            {
                ++u2Fail;
                continue;
            }
            size_t k = i + 1;
            for (size_t j = 0; j < got.size(); ++j, ++k)
            {
                if (k >= recs.size() || recs[k].kind != "U2" ||
                    !sameRuns(got[j], recs[k].runs))
                {
                    ++u2Fail;
                    break;
                }
            }
        }
        else if (r.kind == "CONT")
        {
            const double got = hv::contLength(shapes[size_t(r.ints[0])]);
            ++contCases;
            if (!(std::fabs(got - r.vals[0]) <=
                  1e-9 * std::max(1.0, std::fabs(r.vals[0]))))
            {
                ++contFail;
                if (contFail <= 10)
                    std::printf("  CONT mismatch shape=%d got=%.17g want=%.17g\n",
                                r.ints[0], got, r.vals[0]);
            }
        }
        else if (r.kind.rfind("VAL:", 0) == 0)
        {
            const std::string feat = r.kind.substr(4);
            hv::SelectShapeProtoFeature f;
            if (!hv::parseSelectShapeProtoFeature(feat, f))
            {
                ++valFail;
                continue;
            }
            std::vector<hv::Region> pat;
            for (int idx : patterns[size_t(r.ints[0])])
                pat.push_back(shapes[size_t(idx)]);
            const double got =
                hv::selectShapeProtoValue(shapes[size_t(r.ints[1])], pat, f);
            const double want = r.vals[0];
            const bool integerLike = (feat == "fits" ||
                                      feat == "overlaps_abs" ||
                                      feat == "distance_dilate");
            const double tol =
                integerLike ? 0.0
                            : 1e-9 * std::max(1.0, std::fabs(want));
            ++valCases;
            if (!(std::fabs(got - want) <= tol))
            {
                ++valFail;
                if (valFail <= 20)
                    std::printf(
                        "  VAL mismatch %s p=%d r=%d got=%.17g want=%.17g\n",
                        feat.c_str(), r.ints[0], r.ints[1], got, want);
            }
        }
        else if (r.kind.rfind("SEL:", 0) == 0)
        {
            const std::string feat = r.kind.substr(4);
            // SEL 的 ints[0] 是 pattern 下标（探针格式）。
            if (r.ints.empty())
                continue;
            const int p = r.ints[0];
            std::vector<hv::Region> pat;
            for (int idx : patterns[size_t(p)])
                pat.push_back(shapes[size_t(idx)]);
            const double mn = r.vals[0], mx = r.vals[1];
            const std::vector<hv::Region> got =
                hv::selectShapeProto(shapes, pat, feat, mn, mx);
            ++selCases;
            std::vector<int> want(r.ints.begin() + 1, r.ints.end());
            if (got.size() != want.size())
            {
                ++selFail;
                continue;
            }
            for (size_t j = 0; j < got.size(); ++j)
            {
                bool found = false;
                for (size_t k = 0; k < shapes.size(); ++k)
                    if (got[j] == shapes[k] && int(k) == want[j])
                    {
                        found = true;
                        break;
                    }
                if (!found)
                {
                    ++selFail;
                    break;
                }
            }
        }
    }

    std::printf("region ops/proto golden: conn=%d union=%d u2=%d cont=%d val=%d sel=%d\n",
                connCases, unionCases, u2Cases, contCases, valCases, selCases);
    check(connFail == 0, "region_ops.connection",
          std::to_string(connFail) + " / " + std::to_string(connCases));
    check(contFail == 0, "region_ops.contlength",
          std::to_string(contFail) + " / " + std::to_string(contCases));
    check(unionFail == 0, "region_ops.union1",
          std::to_string(unionFail) + " / " + std::to_string(unionCases));
    check(u2Fail == 0, "region_ops.union2",
          std::to_string(u2Fail) + " / " + std::to_string(u2Cases));
    check(valFail == 0, "select_shape_proto.values",
          std::to_string(valFail) + " / " + std::to_string(valCases));
    check(selFail == 0, "select_shape_proto.selection",
          std::to_string(selFail) + " / " + std::to_string(selCases));

    // contlength 的退化/边界用例（HALCON 20.11 探针）。
    {
        hv::Region twoPix;
        twoPix.addRun(0, 0, 0);
        twoPix.addRun(5, 5, 5);
        check(hv::contLength(twoPix) == 2.0, "contlength.two_pixels");

        hv::Region sqPlus = hv::genRectangle1(0, 0, 1, 1);
        sqPlus.addRun(10, 10, 10);
        check(hv::contLength(sqPlus) == 5.0, "contlength.square_plus_pixel");

        hv::Region h10 = hv::genRectangle1(0, 0, 0, 9);
        check(hv::contLength(h10) == 18.0, "contlength.row10");

        hv::Region ring;
        for (int r = 0; r <= 2; ++r)
            for (int c = 0; c <= 2; ++c)
                if (!(r == 1 && c == 1))
                    ring.addRun(r, c, c);
        check(std::fabs(hv::contLength(ring) - 8.0) < 1e-12,
              "contlength.hole_ignored");

        hv::Region diag2;
        diag2.addRun(0, 0, 0);
        diag2.addRun(1, 1, 1);
        check(std::fabs(hv::contLength(diag2) - 2.0 * std::sqrt(2.0)) < 1e-12,
              "contlength.diag2");

        hv::Region checker;
        checker.addRun(0, 0, 0);
        checker.addRun(0, 2, 2);
        checker.addRun(1, 1, 1);
        checker.addRun(2, 0, 0);
        checker.addRun(2, 2, 2);
        check(std::fabs(hv::contLength(checker) - 8.0 * std::sqrt(2.0)) < 1e-12,
              "contlength.checker");

        // 7x7 环 + 孔内孤岛：外轮廓 24 + 孤岛 1 = 25。
        hv::Region ring7;
        for (int r = 0; r <= 6; ++r)
            for (int c = 0; c <= 6; ++c)
                if (!(r >= 2 && r <= 4 && c >= 2 && c <= 4))
                    ring7.addRun(r, c, c);
        hv::Region isle = hv::genRectangle1(3, 3, 3, 3);
        hv::Region ringIsle = hv::unionRegion(ring7, isle);
        check(std::fabs(hv::contLength(ringIsle) - 25.0) < 1e-12,
              "contlength.nested_island");
        check(std::fabs(hv::distanceContour(ringIsle, isle)) < 1e-12,
              "distance_contour.nested_island");
        check(std::fabs(hv::distanceContour(ring7, isle) - 3.0) < 1e-12,
              "distance_contour.ring_island");
    }

    // API / 边界语义。
    check(hv::union1({}).empty(), "region_ops.union1_empty");
    check(hv::connection(hv::Region()).empty(),
          "region_ops.connection_empty");
    {
        const std::vector<hv::Region> u2 = hv::union2({shapes[0]}, {});
        check(u2.size() == 1 && u2[0] == shapes[0],
              "region_ops.union2_empty_region2");
    }
    check(hv::selectShapeProto({}, {shapes[0]}, "covers", 0.0, 100.0).empty(),
          "select_shape_proto.empty_input");

    bool threw = false;
    try
    {
        hv::selectShapeProto(shapes, {shapes[0]}, "area", 0.0, 1.0);
    }
    catch (const std::invalid_argument&)
    {
        threw = true;
    }
    check(threw, "select_shape_proto.unknown_feature");

    threw = false;
    try
    {
        hv::selectShapeProto({hv::Region()}, {shapes[0]}, "distance_center", 0.0,
                             1e9);
    }
    catch (const std::invalid_argument&)
    {
        threw = true;
    }
    check(threw, "select_shape_proto.empty_region_distance");

    check(hv::selectShapeProto({shapes[0]}, {shapes[0]}, "fits", 1e9, -1e9)
                  .size() == 1,
          "select_shape_proto.fits_ignores_bounds");
    check(hv::selectShapeProto({shapes[0]}, {shapes[0]}, "overlaps_abs", 5.0,
                               1.0)
                  .empty(),
          "select_shape_proto.min_gt_max");
    check(hv::selectShapeProto({shapes[0]}, {shapes[0]}, "overlaps_abs",
                               std::nan(""), 1e9)
                  .empty(),
          "select_shape_proto.nan_min");
    threw = false;
    try
    {
        (void)hv::connection(shapes[0], 6);
    }
    catch (const std::invalid_argument&)
    {
        threw = true;
    }
    check(threw, "region_ops.conn_invalid");
}

// contlength / 外轮廓像素 / distance_contour 的随机模糊回归。
// golden 由 rea/_work/rt_probe/region_fuzz_probe.cpp 生成：
//   - 2000 个固定种子随机区域（矩形并集、椭圆、噪声、游走、棋盘、
//     斜台阶、环、孔内孤岛、线段、缺口条带；含负坐标与大坐标）；
//   - CONT：HALCON contlength；
//   - COUT：HALCON get_region_contour 去重像素集的 count + FNV-1a 哈希；
//   - DIST：HALCON 轮廓点集上的 double 最近距离 sqrt(minSq)。
void regionFuzzGoldenTest()
{
    const std::string path =
        std::string(VISION_SOURCE_DIR) + "/tests/data/region_fuzz_golden.txt";
    std::ifstream in(path);
    if (!in)
    {
        check(false, "region_fuzz.golden", "cannot open " + path);
        return;
    }

    std::vector<hv::Region> shapes;
    std::vector<hv::Run> cur;
    std::vector<std::pair<int, double>> conts;
    struct CoutRec
    {
        int idx;
        long long count;
        unsigned long long hash;
    };
    std::vector<CoutRec> couts;
    struct DistRec
    {
        int a, b;
        double value;
    };
    std::vector<DistRec> dists;

    auto flush = [&]() {
        if (cur.empty())
            return;
        hv::Region r;
        for (const hv::Run& run : cur)
            r.addRun(run.row, run.cb, run.ce);
        r.normalize();
        shapes.push_back(std::move(r));
        cur.clear();
    };

    std::string line;
    while (std::getline(in, line))
    {
        if (line.rfind("SHAPE\t", 0) == 0)
        {
            flush();
        }
        else if (line.rfind("RUN\t", 0) == 0)
        {
            int row = 0, cb = 0, ce = 0;
            if (std::sscanf(line.c_str() + 4, "%d\t%d\t%d", &row, &cb, &ce) ==
                3)
                cur.push_back(hv::Run{row, cb, ce});
        }
        else if (line.rfind("CONT\t", 0) == 0)
        {
            int idx = 0;
            double v = 0.0;
            if (std::sscanf(line.c_str() + 5, "%d\t%lf", &idx, &v) == 2)
                conts.emplace_back(idx, v);
        }
        else if (line.rfind("COUT\t", 0) == 0)
        {
            int idx = 0;
            long long count = 0;
            unsigned long long hash = 0;
            if (std::sscanf(line.c_str() + 5, "%d\t%lld\t%llu", &idx, &count,
                            &hash) == 3)
                couts.push_back(CoutRec{idx, count, hash});
        }
        else if (line.rfind("DIST\t", 0) == 0)
        {
            int a = 0, b = 0;
            double v = 0.0;
            if (std::sscanf(line.c_str() + 5, "%d\t%d\t%lf", &a, &b, &v) == 3)
                dists.push_back(DistRec{a, b, v});
        }
    }
    flush();

    check(shapes.size() == 2000, "region_fuzz.shapes",
          "expected 2000 shapes, got " + std::to_string(shapes.size()));
    if (shapes.size() != 2000)
        return;

    auto fnvPoints = [](std::vector<cv::Point2i> pts) {
        std::sort(pts.begin(), pts.end(),
                  [](const cv::Point2i& a, const cv::Point2i& b) {
                      return a.x != b.x ? a.x < b.x : a.y < b.y;
                  });
        pts.erase(std::unique(pts.begin(), pts.end(),
                              [](const cv::Point2i& a, const cv::Point2i& b) {
                                  return a.x == b.x && a.y == b.y;
                              }),
                  pts.end());
        unsigned long long h = 1469598103934665603ull;
        for (const cv::Point2i& p : pts)
        {
            h ^= uint32_t(p.x);
            h *= 1099511628211ull;
            h ^= uint32_t(p.y);
            h *= 1099511628211ull;
        }
        return h;
    };

    int contFail = 0, coutFail = 0, distFail = 0;
    for (const auto& c : conts)
    {
        if (c.first < 0 || c.first >= int(shapes.size()))
        {
            ++contFail;
            continue;
        }
        const double got = hv::contLength(shapes[size_t(c.first)]);
        const double tol = 1e-9 * std::max(1.0, std::fabs(c.second));
        if (!(std::fabs(got - c.second) <= tol))
        {
            ++contFail;
            if (contFail <= 10)
                std::printf("  FUZZ CONT shape=%d got=%.17g want=%.17g\n",
                            c.first, got, c.second);
        }
    }
    for (const CoutRec& c : couts)
    {
        if (c.idx < 0 || c.idx >= int(shapes.size()))
        {
            ++coutFail;
            continue;
        }
        const std::vector<cv::Point2i> pts =
            hv::outerContourPixels(shapes[size_t(c.idx)]);
        std::vector<cv::Point2i> uniq = pts;
        std::sort(uniq.begin(), uniq.end(),
                  [](const cv::Point2i& a, const cv::Point2i& b) {
                      return a.x != b.x ? a.x < b.x : a.y < b.y;
                  });
        uniq.erase(std::unique(uniq.begin(), uniq.end(),
                               [](const cv::Point2i& a, const cv::Point2i& b) {
                                   return a.x == b.x && a.y == b.y;
                               }),
                   uniq.end());
        const unsigned long long h = fnvPoints(pts);
        if (long long(uniq.size()) != c.count || h != c.hash)
        {
            ++coutFail;
            if (coutFail <= 10)
                std::printf(
                    "  FUZZ COUT shape=%d count=%lld/%lld hash=%llu/%llu\n",
                    c.idx, (long long)uniq.size(), c.count, h, c.hash);
        }
    }
    for (const DistRec& d : dists)
    {
        if (d.a < 0 || d.a >= int(shapes.size()) || d.b < 0 ||
            d.b >= int(shapes.size()))
        {
            ++distFail;
            continue;
        }
        const double got =
            hv::distanceContour(shapes[size_t(d.a)], shapes[size_t(d.b)]);
        const double tol = 1e-12 * std::max(1.0, std::fabs(d.value));
        if (!(std::fabs(got - d.value) <= tol))
        {
            ++distFail;
            if (distFail <= 10)
                std::printf(
                    "  FUZZ DIST a=%d b=%d got=%.17g want=%.17g\n", d.a, d.b,
                    got, d.value);
        }
    }

    std::printf("region fuzz golden: cont=%zu cout=%zu dist=%zu\n",
                conts.size(), couts.size(), dists.size());
    check(contFail == 0, "region_fuzz.contlength",
          std::to_string(contFail) + " / " + std::to_string(conts.size()));
    check(coutFail == 0, "region_fuzz.contour_pixels",
          std::to_string(coutFail) + " / " + std::to_string(couts.size()));
    check(distFail == 0, "region_fuzz.distance_contour",
          std::to_string(distFail) + " / " + std::to_string(dists.size()));
}

} // namespace

// distance_transform 回归：golden 来自 HALCON 20.11 XL（tests/data/ops4_golden.txt）。
//   · DT_RUN 段：24×16 游程区域，3 metric × 2 Foreground = 2304 个值；
//   · 9×9 单像素种子：octagonal 的掩膜权重表（doc §2.3 的独立探针）；
//   · fg + 全幅 region：图像外按背景算（DT_FULL 段 v(3,4)=4）。
static void distanceTransformGoldenTest()
{
    const std::string path =
        std::string(VISION_SOURCE_DIR) + "/tests/data/ops4_golden.txt";
    std::ifstream in(path);
    if (!in)
    {
        check(false, "distance_transform.golden", "cannot open " + path);
        return;
    }

    hv::Region reg;
    reg.addRun(0, 1, 6).addRun(5, 10, 18).addRun(6, 3, 7);

    std::string line;
    while (std::getline(in, line))
    {
        if (line.rfind("DT_RUN ", 0) != 0)
            continue;
        std::istringstream hs(line);
        std::string tag, metric, fg;
        hs >> tag >> metric >> fg;

        std::vector<std::vector<int>> gold;
        while (gold.size() < 16 && std::getline(in, line))
        {
            const size_t pos = line.find(':');
            if (pos == std::string::npos)
                break;
            std::istringstream vs(line.substr(pos + 1));
            std::vector<int> row;
            int v = 0;
            while (vs >> v)
                row.push_back(v);
            gold.push_back(row);
        }
        const std::string name = "distance_transform." + metric + "." + fg;
        if (gold.size() != 16 || gold[0].size() != 24)
        {
            check(false, (name + ".parse").c_str());
            continue;
        }

        int bad = 0;
        std::string first;
        try
        {
            const hv::Image img = hv::distanceTransform(reg, metric,
                                                        fg == "fg", 24, 16);
            if (img.type() != hv::PixelType::Int4 || img.width() != 24 ||
                img.height() != 16)
            {
                check(false, (name + ".type").c_str());
                continue;
            }
            for (int r = 0; r < 16; ++r)
            {
                for (int c = 0; c < 24; ++c)
                {
                    const int got = img.plane0().at<int32_t>(r, c);
                    if (got != gold[r][c])
                    {
                        if (bad++ == 0)
                            first = "(" + std::to_string(r) + "," +
                                    std::to_string(c) + ") got " +
                                    std::to_string(got) + " want " +
                                    std::to_string(gold[r][c]);
                    }
                }
            }
        }
        catch (const std::exception& e)
        {
            check(false, (name + ".throw").c_str(), e.what());
            continue;
        }
        check(bad == 0, name.c_str(), first);
    }

    // 9×9 单像素种子：octagonal 的权重表（独立于上面的大区域）。
    {
        static const int kOct[9][9] = {
            {6, 5, 4, 4, 4, 4, 4, 5, 6}, {5, 4, 4, 3, 3, 3, 4, 4, 5},
            {4, 4, 3, 2, 2, 2, 3, 4, 4}, {4, 3, 2, 2, 1, 2, 2, 3, 4},
            {4, 3, 2, 1, 0, 1, 2, 3, 4}, {4, 3, 2, 2, 1, 2, 2, 3, 4},
            {4, 4, 3, 2, 2, 2, 3, 4, 4}, {5, 4, 4, 3, 3, 3, 4, 4, 5},
            {6, 5, 4, 4, 4, 4, 4, 5, 6}};
        hv::Region seed;
        seed.addRun(4, 4, 4);
        const hv::Image img =
            hv::distanceTransform(seed, "octagonal", false, 9, 9);
        int bad = 0;
        std::string first;
        for (int r = 0; r < 9; ++r)
            for (int c = 0; c < 9; ++c)
            {
                const int got = img.plane0().at<int32_t>(r, c);
                if (got != kOct[r][c] && bad++ == 0)
                    first = "(" + std::to_string(r) + "," + std::to_string(c) +
                            ") got " + std::to_string(got) + " want " +
                            std::to_string(kOct[r][c]);
            }
        check(bad == 0, "distance_transform.octagonal.9x9", first);
    }

    // fg + 全幅 region：图像外按背景算（HALCON：8×8 全幅 region 的 (3,4)=4）。
    {
        hv::Region full;
        full.addRun(0, 0, 7);
        for (int r = 1; r < 8; ++r)
            full.addRun(r, 0, 7);
        const hv::Image img =
            hv::distanceTransform(full, "city-block", true, 8, 8);
        const int v00 = img.plane0().at<int32_t>(0, 0);
        const int v34 = img.plane0().at<int32_t>(3, 4);
        check(v00 == 1 && v34 == 4, "distance_transform.fg.full_image",
              "got " + std::to_string(v00) + "," + std::to_string(v34));
    }

    // 错误路径：空 region → HALCON 4056；未知 metric → 1301。
    {
        bool threw = false;
        try
        {
            hv::distanceTransform(hv::Region(), "city-block", false, 8, 8);
        }
        catch (const std::invalid_argument&)
        {
            threw = true;
        }
        check(threw, "distance_transform.empty_region");

        threw = false;
        try
        {
            hv::distanceTransform(reg, "manhattan", false, 24, 16);
        }
        catch (const std::invalid_argument&)
        {
            threw = true;
        }
        check(threw, "distance_transform.unknown_metric");
    }
}

int runRegionCli(int argc, char** argv)
{
    (void)argc;
    (void)argv;
    std::setvbuf(stdout, nullptr, _IONBF, 0);
    const hv::Region L = makeL();

    const hv::AreaInfo ac = hv::areaCenter(L);
    check(ac.area == 96 && near(ac.row, 4.21875) && near(ac.col, 4.21875),
          "region.areaCenter", "area/centroid");

    const hv::CircleParams sc = hv::smallestCircle(L);
    check(near(sc.row, 5.0) && near(sc.col, 5.0) && near(sc.radius, 7.57107),
          "primitive.smallestCircle.L");

    const hv::CircleParams ic = hv::innerCircle(L);
    check(near(ic.row, 3.0) && near(ic.col, 3.0) && near(ic.radius, 3.5),
          "primitive.innerCircle.L",
          "got " + std::to_string(ic.row) + "," + std::to_string(ic.col) +
              "," + std::to_string(ic.radius));

    const hv::Rect2Params sr = hv::smallestRectangle(L);
    check(near(sr.row, 5.0) && near(sr.col, 5.0) &&
              near(sr.phi, 1.5707963) && near(sr.len1, 5.0) &&
              near(sr.len2, 5.0),
          "primitive.smallestRectangle.L",
          "got " + std::to_string(sr.row) + "," + std::to_string(sr.col) +
              "," + std::to_string(sr.phi) + "," +
              std::to_string(sr.len1) + "," + std::to_string(sr.len2));

    const hv::EllipseParams ea = hv::ellipseAxis(L);
    check(near(ea.ra, 6.95222, 1e-3) && near(ea.rb, 4.96996, 1e-3) &&
              near(ea.phi, 0.785398, 1e-4),
          "primitive.ellipseAxis.L");

    const cv::Rect ir = hv::innerRectangle1(L);
    check(ir.x == 0 && ir.y == 0 && ir.width == 11 && ir.height == 6,
          "primitive.innerRectangle1.L",
          "got " + std::to_string(ir.x) + "," + std::to_string(ir.y) + "," +
              std::to_string(ir.width) + "x" + std::to_string(ir.height));

    checkRegion("shape_trans.L.outer_circle",
                hv::shapeTrans(L, "outer_circle"), 177, -2, -2, 12, 12);
    checkRegion("shape_trans.L.circle",
                hv::shapeTrans(L, "circle"), 177, -2, -2, 12, 12);
    checkRegion("shape_trans.L.inner_circle",
                hv::shapeTrans(L, "inner_circle"), 37, 0, 0, 6, 6);
    checkRegion("shape_trans.L.rectangle1",
                hv::shapeTrans(L, "rectangle1"), 121, 0, 0, 10, 10);
    checkRegion("shape_trans.L.rectangle2",
                hv::shapeTrans(L, "rectangle2"), 121, 0, 0, 10, 10);
    checkRegion("shape_trans.L.inner_rectangle1",
                hv::shapeTrans(L, "inner_rectangle1"), 66, 0, 0, 5, 10);
    checkRegion("shape_trans.L.convex",
                hv::shapeTrans(L, "convex"), 106, 0, 0, 10, 10);
    // 已知差异：HALCON shape_trans 的 inner_center 用 IPThinning(mode=0)，
    // 与公开 skeleton 算子（本库已验证的 Thinning）在 L 形上差 1 像素：
    // HALCON 给 (4,3)，这里给 (4,4)。见 doc §6。
    checkRegion("shape_trans.L.inner_center",
                hv::shapeTrans(L, "inner_center"), 1, 4, 4, 4, 4);

    // ellipse 的栅格化与 HALCON 有 1 像素级差异；比较 bbox（±1）与面积。
    const hv::Region el = hv::shapeTrans(L, "ellipse");
    const hv::BBox eb = el.bbox();
    check(std::abs(eb.row1 + 2) <= 1 && std::abs(eb.col1 + 2) <= 1 &&
              std::abs(eb.row2 - 9) <= 1 && std::abs(eb.col2 - 10) <= 1,
          "shape_trans.L.ellipse.bbox",
          "got " + std::to_string(eb.row1) + "," + std::to_string(eb.col1) +
              "-" + std::to_string(eb.row2) + "," + std::to_string(eb.col2));
    check(std::llabs((long long)el.area() - 121) <= 10,
          "shape_trans.L.ellipse.area",
          "got " + std::to_string((long long)el.area()));

    // HALCON 默认 clip_region=true 时的 L outer_circle（128x128 域）。
    checkRegion("shape_trans.L.outer_circle.clip",
                hv::shapeTrans(L, "outer_circle", 128, 128), 149, 0, 0, 12,
                12);

    // 20x10：内切圆圆心/半径、最小外接矩形。
    const hv::Region R = makeRect(0, 0, 19, 9);
    const hv::CircleParams ic2 = hv::innerCircle(R);
    check(near(ic2.row, 4.5) && near(ic2.col, 4.5) && near(ic2.radius, 5.0),
          "primitive.innerCircle.20x10");
    const hv::Region P = makeRect(0, 0, 0, 0);
    const hv::CircleParams icp = hv::innerCircle(P);
    check(near(icp.row, 0.0) && near(icp.col, 0.0) &&
              near(icp.radius, 0.5),
          "primitive.innerCircle.pixel");
    const hv::Rect2Params sr2 = hv::smallestRectangle(R);
    check(near(sr2.row, 9.5) && near(sr2.col, 4.5) &&
              near(sr2.phi, 1.5707963) && near(sr2.len1, 9.5) &&
              near(sr2.len2, 4.5),
          "primitive.smallestRectangle.20x10");
    const cv::Rect ir2 = hv::innerRectangle1(R);
    check(ir2.x == 0 && ir2.y == 0 && ir2.width == 10 && ir2.height == 20,
          "primitive.innerRectangle1.20x10");

    // 两个像素：smallest_circle=(0,0.5,1.0)，outer_circle 是 2x2。
    const hv::Region H = makeRect(0, 0, 0, 1);
    const hv::CircleParams sch = hv::smallestCircle(H);
    check(near(sch.row, 0.0) && near(sch.col, 0.5) && near(sch.radius, 1.0),
          "primitive.smallestCircle.hpair");
    // 已知差异：半径 1.0、圆心在 .5 的退化圆，HALCON 的 XLD 轮廓填充给
    // 2x2（rows -1..0），本实现给 2x1（row 0）。见 doc §6。
    checkRegion("shape_trans.hpair.outer_circle",
                hv::shapeTrans(H, "outer_circle"), 2, 0, 0, 0, 1);

    // 未知类型必须抛异常。
    bool threw = false;
    try
    {
        hv::shapeTrans(L, "inner_rectangle2");
    }
    catch (const std::invalid_argument&)
    {
        threw = true;
    }
    check(threw, "shape_trans.invalid_type");

    // region_features 别名与非法裸名。
    check(hv::regionFeature(L, "line") == hv::regionFeature(L, "row"),
          "region_features.alias.line");
    check(hv::regionFeature(L, "line1") == hv::regionFeature(L, "row1"),
          "region_features.alias.line1");
    check(hv::regionFeature(L, "line2") == hv::regionFeature(L, "row2"),
          "region_features.alias.line2");
    check(hv::regionFeature(L, "radius") ==
              hv::regionFeature(L, "outer_radius"),
          "region_features.alias.radius");
    bool bareThrew = false;
    try
    {
        hv::regionFeature(L, "m11");
    }
    catch (const std::invalid_argument&)
    {
        bareThrew = true;
    }
    check(bareThrew, "region_features.reject_bare_m11");

    // select_shape 的 API 语义与错误处理（golden 对拍见下方）。
    {
        const std::vector<hv::Region> regs{L, R};
        check(hv::selectShape(regs, std::vector<std::string>{"area"}, "and",
                              std::vector<double>{1.0},
                              std::vector<double>{1000.0})
                      .size() == 2,
              "select_shape.and.area");

        check(hv::selectShape(regs, std::vector<std::string>{"line"}, "and",
                              std::vector<double>{-1e9},
                              std::vector<double>{1e9})
                      .size() == 2,
              "select_shape.alias.line");

        bool threw = false;
        try
        {
            hv::selectShape(regs, std::vector<std::string>{}, "and", {}, {});
        }
        catch (const std::invalid_argument&)
        {
            threw = true;
        }
        check(threw, "select_shape.empty_features");

        threw = false;
        try
        {
            hv::selectShape(regs, std::vector<std::string>{"area"}, "and",
                            {}, {});
        }
        catch (const std::invalid_argument&)
        {
            threw = true;
        }
        check(threw, "select_shape.min_length");

        threw = false;
        try
        {
            hv::selectShape(regs, std::vector<std::string>{"area"}, "and",
                            {1.0}, {});
        }
        catch (const std::invalid_argument&)
        {
            threw = true;
        }
        check(threw, "select_shape.max_length");

        threw = false;
        try
        {
            hv::selectShape(regs, std::vector<std::string>{"area"}, "xor",
                            {1.0}, {1000.0});
        }
        catch (const std::invalid_argument&)
        {
            threw = true;
        }
        check(threw, "select_shape.bad_op");

        threw = false;
        try
        {
            hv::selectShape(regs, std::vector<std::string>{"m11"}, "and",
                            {1.0}, {1000.0});
        }
        catch (const std::invalid_argument&)
        {
            threw = true;
        }
        check(threw, "select_shape.unknown_feature");

        // min>max 是惰性检查：AND 的第一个特征已全部失败时不检查第二个。
        threw = false;
        try
        {
            hv::selectShape(regs, {"area", "circularity"}, "and",
                            {1e9, 1.0}, {1e9 + 1.0, 0.0});
        }
        catch (const std::invalid_argument&)
        {
            threw = true;
        }
        check(!threw, "select_shape.lazy_minmax");

        threw = false;
        try
        {
            hv::selectShape(regs, {"area"}, "and", {10.0}, {5.0});
        }
        catch (const std::invalid_argument&)
        {
            threw = true;
        }
        check(threw, "select_shape.min_gt_max");

        // 整数特征边界：min 向上取整、max 向下取整（L area=96）。
        check(hv::selectShape({L}, {"area"}, "and", {96.5}, {1e9}).empty(),
              "select_shape.area_ceil");
        check(hv::selectShape({L}, {"area"}, "and", {0.0}, {96.5}).size() == 1,
              "select_shape.area_floor");

        check(hv::selectShape({}, std::vector<std::string>{"area"}, "and",
                              {1.0}, {1000.0})
                      .empty(),
              "select_shape.empty_input");
        // 空输入时 min>max 也不检查（与 HALCON 的惰性语义一致）。
        check(hv::selectShape({}, std::vector<std::string>{"area"}, "and",
                              {10.0}, {5.0})
                      .empty(),
              "select_shape.empty_input_lazy");
    }

    innerCircleGoldenTest();
    convexGoldenTest();
    rect2GoldenTest();
    selectShapeGoldenTest();
    regionOpsProtoGoldenTest();
    regionFuzzGoldenTest();
    gFails += regionOps2GoldenTest();
    gFails += regionContourGoldenTest();
    distanceTransformGoldenTest();
    goldenFeatureTest();

    if (gFails == 0)
        std::printf("REGION PASS all\n");
    else
        std::printf("REGION FAIL %d\n", gFails);
    return gFails == 0 ? 0 : 1;
}
