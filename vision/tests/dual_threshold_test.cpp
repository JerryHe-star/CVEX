// HALCON 20.11 dual_threshold 回归。
#include "hv_types.h"
#include "segmentation_ops.h"

#include <cstdio>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <tuple>
#include <vector>

#ifndef VISION_SOURCE_DIR
#define VISION_SOURCE_DIR "."
#endif

namespace {

int failCount = 0;
int checks = 0;

struct Golden
{
    int count = 0;
    std::vector<std::vector<int>> masks;
    std::vector<std::tuple<int, int, int, int, int>> bboxes;
};

hv::Image makeInt2(int w, int h, const std::vector<int>& vals)
{
    hv::Image img = hv::Image::create(hv::PixelType::Int2, w, h, false);
    for (int r = 0; r < h; ++r)
        for (int c = 0; c < w; ++c)
            img.rowPtr<int16_t>(r)[c] =
                static_cast<int16_t>(vals[size_t(r) * w + c]);
    return img;
}

hv::Image makeByte(int w, int h, const std::vector<int>& vals)
{
    hv::Image img = hv::Image::create(hv::PixelType::Byte, w, h, false);
    for (int r = 0; r < h; ++r)
        for (int c = 0; c < w; ++c)
            img.rowPtr<unsigned char>(r)[c] =
                static_cast<unsigned char>(vals[size_t(r) * w + c]);
    return img;
}

} // namespace

int runDualThresholdTest(int, char**)
{
    std::map<std::string, Golden> golden;
    std::ifstream in((std::string(VISION_SOURCE_DIR) +
                      "/tests/data/halcon_dual_threshold_golden.txt")
                         .c_str());
    if (!in)
    {
        std::printf("FAIL cannot open dual_threshold golden\n");
        return 1;
    }
    std::string line;
    std::string current;
    while (std::getline(in, line))
    {
        if (line.empty() || line[0] == '#')
            continue;
        std::istringstream ls(line);
        std::string tag;
        ls >> tag;
        if (tag == "case")
        {
            std::string name;
            int count = 0;
            ls >> name >> count;
            current = name;
            golden[name].count = count;
        }
        else if (tag == "mask")
        {
            int w = 0, h = 0;
            ls >> w >> h;
            std::vector<int> vals;
            int v = 0;
            while (ls >> v)
                vals.push_back(v);
            if (golden[current].count > 0)
                golden[current].masks.push_back(vals);
        }
        else if (tag == "bbox")
        {
            int area, r1, c1, r2, c2;
            ls >> area >> r1 >> c1 >> r2 >> c2;
            golden[current].bboxes.emplace_back(area, r1, c1, r2, c2);
        }
    }

    std::vector<int> img6(36, 0);
    for (int r = 1; r <= 2; ++r)
        for (int c = 1; c <= 2; ++c)
            img6[r * 6 + c] = 10;
    std::vector<int> img10(100, 0);
    for (int r = 1; r <= 2; ++r)
        for (int c = 1; c <= 2; ++c)
            img10[r * 10 + c] = 10;
    for (int r = 5; r <= 7; ++r)
        for (int c = 5; c <= 7; ++c)
            img10[r * 10 + c] = 20;
    for (int r = 1; r <= 2; ++r)
        for (int c = 6; c <= 7; ++c)
            img10[r * 10 + c] = -10;
    for (int r = 5; r <= 7; ++r)
        for (int c = 1; c <= 3; ++c)
            img10[r * 10 + c] = -20;
    img10[8 * 10 + 8] = 3;
    std::vector<int> val2(9, 0);
    val2[4] = 2;
    std::vector<int> valm2(9, 0);
    valm2[4] = -2;
    std::vector<int> sides(16, 0);
    sides[0] = 10;
    sides[15] = -10;
    std::vector<int> twopos(64, 0);
    for (int r = 1; r <= 2; ++r)
        for (int c = 1; c <= 2; ++c)
            twopos[r * 8 + c] = 10;
    for (int r = 5; r <= 6; ++r)
        for (int c = 5; c <= 6; ++c)
            twopos[r * 8 + c] = 10;

    struct Case
    {
        std::string name;
        hv::Image img;
        int minSize;
        double minGray;
        double threshold;
    };
    std::vector<Case> cases;
    cases.push_back({"main", makeInt2(10, 10, img10), 4, 8.0, 2.0});
    cases.push_back({"pos4_min4", makeInt2(6, 6, img6), 4, 8.0, 2.0});
    cases.push_back({"pos4_min3", makeInt2(6, 6, img6), 3, 8.0, 2.0});
    cases.push_back({"pos4_min0", makeInt2(6, 6, img6), 0, 8.0, 2.0});
    cases.push_back({"pos4_minGray11", makeInt2(6, 6, img6), 0, 11.0, 2.0});
    cases.push_back({"pos4_minGray10", makeInt2(6, 6, img6), 0, 10.0, 2.0});
    cases.push_back({"pos4_thr10", makeInt2(6, 6, img6), 0, 10.0, 10.0});
    cases.push_back({"thr2_val2", makeInt2(3, 3, val2), 0, 2.0, 2.0});
    cases.push_back({"thr2_valm2", makeInt2(3, 3, valm2), 0, 2.0, 2.0});
    cases.push_back({"two_pos_sep", makeInt2(8, 8, twopos), 0, 8.0, 2.0});
    cases.push_back({"two_sides", makeInt2(4, 4, sides), 0, 8.0, 2.0});
    cases.push_back({"byte_pos4", makeByte(6, 6, img6), 0, 8.0, 2.0});

    for (const Case& cs : cases)
    {
        const std::vector<hv::Region> got = hv::dualThreshold(
            cs.img, cs.minSize, cs.minGray, cs.threshold);
        const auto it = golden.find(cs.name);
        bool ok = it != golden.end() &&
                  int(got.size()) == it->second.count;
        ++checks;
        if (ok)
        {
            const Golden& g = it->second;
            if (!g.masks.empty())
            {
                for (size_t i = 0; i < got.size(); ++i)
                {
                    int ones = 0;
                    for (int r = 0; r < 10; ++r)
                        for (int c = 0; c < 10; ++c)
                        {
                            const int want = g.masks[i][size_t(r) * 10 + c];
                            const int val = got[i].contains(r, c) ? 1 : 0;
                            ones += val;
                            if (val != want)
                                ok = false;
                        }
                    if (got[i].area() != ones)
                        ok = false;
                }
            }
            else
            {
                for (size_t i = 0; i < got.size() && ok; ++i)
                {
                    const auto& bb = g.bboxes[i];
                    const int area = std::get<0>(bb);
                    const int r1 = std::get<1>(bb);
                    const int c1 = std::get<2>(bb);
                    const int r2 = std::get<3>(bb);
                    const int c2 = std::get<4>(bb);
                    const hv::BBox b = got[i].bbox();
                    if (got[i].area() != area || b.row1 != r1 ||
                        b.col1 != c1 || b.row2 != r2 || b.col2 != c2)
                        ok = false;
                }
            }
        }
        std::printf("%s %s\n", ok ? "PASS" : "FAIL", cs.name.c_str());
        if (!ok)
            ++failCount;
    }
    std::printf("dual-threshold: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
