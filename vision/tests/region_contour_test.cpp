// get_region_contour / gen_contour_region_xld('center') / gen_region_points /
// gen_region_line / gen_region_polygon / clip_region / clip_region_rel 的
// HALCON 20.11 golden 回归。
#include "contour.h"
#include "region_primitives.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

namespace {

constexpr int kShapes = 300;

uint64_t hashRegion(const hv::Region& r)
{
    uint64_t h = 1469598103934665603ull;
    for (const hv::Run& run : r.runs())
    {
        const int32_t v[3] = {run.row, run.cb, run.ce};
        for (int j = 0; j < 3; ++j)
        {
            h ^= uint32_t(v[j]);
            h *= 1099511628211ull;
        }
    }
    return h;
}

struct ShapeRun
{
    int row, cb, ce;
};

struct DigestRec
{
    std::string tag;
    std::vector<double> args;
    long long count = 0;
    unsigned long long hash = 0;
};

struct XldContour
{
    std::vector<cv::Point2d> pts;
};

} // namespace

int regionContourGoldenTest()
{
    const std::string path = std::string(VISION_SOURCE_DIR) +
                             "/tests/data/region_contour_golden.txt";
    std::ifstream in(path);
    int fails = 0;
    auto check = [&](bool ok, const char* name,
                     const std::string& detail = {}) {
        if (ok)
            std::printf("PASS %s\n", name);
        else
        {
            ++fails;
            std::printf("FAIL %s%s%s\n", name, detail.empty() ? "" : " : ",
                        detail.c_str());
        }
    };
    if (!in)
    {
        check(false, "region_contour.golden", "cannot open " + path);
        return fails;
    }

    std::vector<hv::Region> shapes;
    std::vector<ShapeRun> curRuns;
    std::map<int, std::vector<cv::Point2i>> wantContour; // row/col
    std::map<int, std::vector<XldContour>> wantXld;
    std::map<int, std::vector<XldContour>> wantBorder;
    std::map<int, std::vector<XldContour>> wantBorderHoles;
    std::map<int, std::vector<cv::Point2d>> xldTmp;
    std::vector<DigestRec> digests;

    auto flushShape = [&]() {
        if (curRuns.empty())
            return;
        hv::Region r;
        for (const ShapeRun& s : curRuns)
            r.addRun(s.row, s.cb, s.ce);
        r.normalize();
        shapes.push_back(std::move(r));
        curRuns.clear();
    };

    std::string line;
    while (std::getline(in, line))
    {
        if (line.rfind("SHAPE\t", 0) == 0)
        {
            flushShape();
        }
        else if (line.rfind("RUN\t", 0) == 0)
        {
            int row = 0, cb = 0, ce = 0;
            if (std::sscanf(line.c_str() + 4, "%d\t%d\t%d", &row, &cb, &ce) ==
                3)
                curRuns.push_back(ShapeRun{row, cb, ce});
        }
        else if (line.rfind("GCP\t", 0) == 0)
        {
            int idx = 0, row = 0, col = 0;
            if (std::sscanf(line.c_str() + 4, "%d\t%d\t%d", &idx, &row,
                            &col) == 3)
                wantContour[idx].emplace_back(col, row);
        }
        else if (line.rfind("XLDPT\t", 0) == 0)
        {
            int idx = 0, c = 0;
            double row = 0, col = 0;
            if (std::sscanf(line.c_str() + 6, "%d\t%d\t%lf\t%lf", &idx, &c,
                            &row, &col) == 4)
            {
                if (int(wantXld[idx].size()) <= c)
                    wantXld[idx].resize(size_t(c) + 1);
                wantXld[idx][size_t(c)].pts.emplace_back(col, row);
            }
        }
        else if (line.rfind("BORT\t", 0) == 0)
        {
            int idx = 0, c = 0;
            double x = 0, y = 0;
            if (std::sscanf(line.c_str() + 5, "%d\t%d\t%lf\t%lf", &idx, &c,
                            &x, &y) == 4)
            {
                if (int(wantBorder[idx].size()) <= c)
                    wantBorder[idx].resize(size_t(c) + 1);
                wantBorder[idx][size_t(c)].pts.emplace_back(x, y);
            }
        }
        else if (line.rfind("BHT\t", 0) == 0)
        {
            int idx = 0, c = 0;
            double x = 0, y = 0;
            if (std::sscanf(line.c_str() + 4, "%d\t%d\t%lf\t%lf", &idx, &c,
                            &x, &y) == 4)
            {
                if (int(wantBorderHoles[idx].size()) <= c)
                    wantBorderHoles[idx].resize(size_t(c) + 1);
                wantBorderHoles[idx][size_t(c)].pts.emplace_back(x, y);
            }
        }
        else if (line.rfind("GCERR\t", 0) == 0 ||
                 line.rfind("XLDERR\t", 0) == 0)
        {
            // 生成器没有记录错误；出现即视为 golden 损坏。
        }
        else if (line.rfind("PT\t", 0) == 0 ||
                 line.rfind("LINE\t", 0) == 0 ||
                 line.rfind("POLY\t", 0) == 0 ||
                 line.rfind("CLIP\t", 0) == 0 ||
                 line.rfind("CLIPREL\t", 0) == 0)
        {
            std::istringstream ss(line);
            std::vector<std::string> toks;
            std::string tok;
            while (std::getline(ss, tok, '\t'))
                toks.push_back(tok);
            if (toks.size() < 3)
                continue;
            DigestRec r;
            r.tag = toks[0];
            r.count = std::atoll(toks[toks.size() - 2].c_str());
            r.hash = std::strtoull(toks.back().c_str(), nullptr, 10);
            for (size_t k = 1; k + 2 < toks.size(); ++k)
                r.args.push_back(std::atof(toks[k].c_str()));
            digests.push_back(std::move(r));
        }
    }
    flushShape();

    check(shapes.size() == size_t(kShapes), "region_contour.shapes",
          "expected " + std::to_string(kShapes) + ", got " +
              std::to_string(shapes.size()));
    if (shapes.size() != size_t(kShapes))
        return fails;

    int contourFail = 0, xldFail = 0, borderFail = 0, holeFail = 0;
    for (int i = 0; i < kShapes; ++i)
    {
        const std::vector<cv::Point2i> got = hv::regionContour(shapes[size_t(i)]);
        const auto it = wantContour.find(i);
        const std::vector<cv::Point2i> want =
            it == wantContour.end() ? std::vector<cv::Point2i>() : it->second;
        if (got.size() != want.size())
        {
            ++contourFail;
            if (contourFail <= 8)
                std::printf("  GC shape=%d n=%zu want=%zu\n", i, got.size(),
                            want.size());
            continue;
        }
        for (size_t k = 0; k < got.size(); ++k)
            if (got[k] != want[k])
            {
                ++contourFail;
                if (contourFail <= 8)
                    std::printf(
                        "  GC shape=%d k=%zu got=(%d,%d) want=(%d,%d)\n", i,
                        k, got[k].x, got[k].y, want[k].x, want[k].y);
                break;
            }

        const std::vector<hv::XldCont> gx =
            hv::genContourRegionXld(shapes[size_t(i)], "center");
        const auto xit = wantXld.find(i);
        const std::vector<XldContour> wx =
            xit == wantXld.end() ? std::vector<XldContour>() : xit->second;
        bool ok = gx.size() == wx.size();
        if (ok)
        {
            for (size_t c = 0; c < wx.size() && ok; ++c)
            {
                if (gx[c].size() != wx[c].pts.size())
                {
                    ok = false;
                    break;
                }
                for (size_t k = 0; k < wx[c].pts.size(); ++k)
                {
                    const double dx = double(gx[c].x(k)) - wx[c].pts[k].x;
                    const double dy = double(gx[c].y(k)) - wx[c].pts[k].y;
                    if (std::fabs(dx) > 1e-9 || std::fabs(dy) > 1e-9)
                    {
                        ok = false;
                        break;
                    }
                }
            }
        }
        if (!ok)
        {
            ++xldFail;
            if (xldFail <= 8)
                std::printf("  XLD shape=%d n=%zu want=%zu\n", i, gx.size(),
                            wx.size());
        }

        auto compareSet = [&](const std::vector<hv::XldCont>& got,
                              const std::vector<XldContour>& want) {
            if (got.size() != want.size())
                return false;
            for (size_t c = 0; c < want.size(); ++c)
            {
                if (got[c].size() != want[c].pts.size())
                    return false;
                for (size_t k = 0; k < want[c].pts.size(); ++k)
                {
                    if (std::fabs(double(got[c].x(k)) - want[c].pts[k].x) >
                            1e-9 ||
                        std::fabs(double(got[c].y(k)) - want[c].pts[k].y) >
                            1e-9)
                        return false;
                }
            }
            return true;
        };
        const auto bit = wantBorder.find(i);
        const std::vector<XldContour> wb =
            bit == wantBorder.end() ? std::vector<XldContour>() : bit->second;
        if (!compareSet(hv::genContourRegionXld(shapes[size_t(i)], "border"),
                        wb))
        {
            ++borderFail;
            if (borderFail <= 8)
            {
                const std::vector<hv::XldCont> gb =
                    hv::genContourRegionXld(shapes[size_t(i)], "border");
                std::printf("  BORDER shape=%d got=%zu want=%zu", i,
                            gb.size(), wb.size());
                if (!gb.empty() && !wb.empty() &&
                    !gb[0].empty() && !wb[0].pts.empty())
                    std::printf(" g0=(%.17g,%.17g) w0=(%.17g,%.17g)",
                                gb[0].x(0), gb[0].y(0), wb[0].pts[0].x,
                                wb[0].pts[0].y);
                std::printf("\n");
            }
        }
        const auto hit = wantBorderHoles.find(i);
        const std::vector<XldContour> wh = hit == wantBorderHoles.end()
                                              ? std::vector<XldContour>()
                                              : hit->second;
        if (!compareSet(
                hv::genContourRegionXld(shapes[size_t(i)], "border_holes"),
                wh))
        {
            ++holeFail;
            if (holeFail <= 8)
                std::printf("  BORDER_HOLES shape=%d\n", i);
        }
    }
    check(contourFail == 0, "region_contour.get_region_contour",
          std::to_string(contourFail) + " / " + std::to_string(kShapes));
    check(xldFail == 0, "region_contour.gen_contour_region_xld",
          std::to_string(xldFail) + " / " + std::to_string(kShapes));
    check(borderFail == 0, "region_contour.gen_contour_border",
          std::to_string(borderFail) + " / " + std::to_string(kShapes));
    check(holeFail == 0, "region_contour.gen_contour_border_holes",
          std::to_string(holeFail) + " / " + std::to_string(kShapes));

    int genFail = 0;
    std::map<std::string, int> tagFail;
    for (const DigestRec& r : digests)
    {
        hv::Region got;
        if (r.tag == "PT")
        {
            const int n = int(r.args[0]);
            std::vector<double> rs(r.args.begin() + 1,
                                   r.args.begin() + 1 + n);
            std::vector<double> cs(r.args.begin() + 1 + n,
                                   r.args.begin() + 1 + 2 * n);
            got = hv::genRegionPoints(rs, cs);
        }
        else if (r.tag == "LINE")
        {
            got = hv::genRegionLine(r.args[0], r.args[1], r.args[2],
                                    r.args[3]);
        }
        else if (r.tag == "POLY")
        {
            const int n = int(r.args[0]);
            std::vector<double> rs(r.args.begin() + 1,
                                   r.args.begin() + 1 + n);
            std::vector<double> cs(r.args.begin() + 1 + n,
                                   r.args.begin() + 1 + 2 * n);
            got = hv::genRegionPolygon(rs, cs);
        }
        else if (r.tag == "CLIP")
        {
            const int i = int(r.args[0]);
            got = hv::clipRegion(shapes[size_t(i)], int(r.args[1]),
                                 int(r.args[2]), int(r.args[3]),
                                 int(r.args[4]));
        }
        else if (r.tag == "CLIPREL")
        {
            const int i = int(r.args[0]);
            got = hv::clipRegionRel(shapes[size_t(i)], int(r.args[1]),
                                    int(r.args[2]), int(r.args[3]),
                                    int(r.args[4]));
        }
        else
        {
            ++genFail;
            continue;
        }
        if ((long long)got.runCount() != r.count || hashRegion(got) != r.hash)
        {
            ++genFail;
            ++tagFail[r.tag];
            if (genFail <= 15)
                std::printf("  %s args=%zu got n=%lld hash=%llu want n=%lld "
                            "hash=%llu\n",
                            r.tag.c_str(), r.args.size(),
                            (long long)got.runCount(),
                            (unsigned long long)hashRegion(got), r.count,
                            r.hash);
        }
    }
    for (const auto& kv : tagFail)
        std::printf("  tag %s fail=%d\n", kv.first.c_str(), kv.second);
    check(genFail == 0, "region_contour.generators_clip",
          std::to_string(genFail) + " / " + std::to_string(digests.size()));

    // API 错误语义
    {
        bool threw = false;
        try
        {
            (void)hv::genContourRegionXld(shapes[0], "bogus");
        }
        catch (const std::invalid_argument&)
        {
            threw = true;
        }
        check(threw, "region_contour.xld_unsupported_mode");

        threw = false;
        try
        {
            (void)hv::genRegionPoints({1.0, 2.0}, {3.0});
        }
        catch (const std::invalid_argument&)
        {
            threw = true;
        }
        check(threw, "region_contour.points_length");
    }

    std::printf("region contour golden: %zu shapes, %zu digests\n",
                shapes.size(), digests.size());
    return fails;
}
