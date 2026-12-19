// HALCON 20.11 zero_crossing 回归。
#include "hv_types.h"
#include "segmentation_ops.h"

#include <cmath>
#include <cstdio>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#ifndef VISION_SOURCE_DIR
#define VISION_SOURCE_DIR "."
#endif

namespace {

int failCount = 0;
int checks = 0;

struct GoldenMask
{
    int w = 0, h = 0;
    std::vector<int> v;
};

hv::Image makeIntImage(const std::vector<int>& vals, int w, int h,
                       hv::PixelType type)
{
    hv::Image img = hv::Image::create(type, w, h, false);
    for (int r = 0; r < h; ++r)
        for (int c = 0; c < w; ++c)
        {
            const int v = vals[size_t(r) * w + c];
            switch (type)
            {
            case hv::PixelType::Int2:
                img.rowPtr<int16_t>(r)[c] = int16_t(v);
                break;
            case hv::PixelType::Int1:
                img.rowPtr<int8_t>(r)[c] = int8_t(v);
                break;
            case hv::PixelType::Int4:
                img.rowPtr<int32_t>(r)[c] = int32_t(v);
                break;
            default:
                img.rowPtr<float>(r)[c] = float(v);
                break;
            }
        }
    return img;
}

} // namespace

int runZeroCrossingTest(int, char**)
{
    std::map<std::string, GoldenMask> golden;
    {
        std::ifstream in((std::string(VISION_SOURCE_DIR) +
                          "/tests/data/halcon_zero_crossing_golden.txt")
                             .c_str());
        if (!in)
        {
            std::printf("FAIL cannot open zero crossing golden\n");
            return 1;
        }
        std::string line;
        while (std::getline(in, line))
        {
            if (line.empty() || line[0] == '#')
                continue;
            std::istringstream ls(line);
            std::string key;
            GoldenMask g;
            if (!(ls >> key >> g.w >> g.h))
                continue;
            int x = 0;
            while (ls >> x)
                g.v.push_back(x);
            golden[key] = g;
        }
    }

    auto check = [&](const std::string& name, const std::vector<int>& vals,
                     int w, int h, hv::PixelType type) {
        ++checks;
        const hv::Image img = makeIntImage(vals, w, h, type);
        const hv::Region reg = hv::zeroCrossingRegion(img);
        const auto it = golden.find(name);
        bool ok = it != golden.end() && it->second.w == w &&
                  it->second.h == h &&
                  it->second.v.size() == size_t(w * h);
        double worst = 0.0;
        if (ok)
        {
            int ones = 0;
            for (int r = 0; r < h; ++r)
                for (int c = 0; c < w; ++c)
                {
                    const int want = it->second.v[size_t(r) * w + c];
                    const int got = reg.contains(r, c) ? 1 : 0;
                    ones += got;
                    if (got != want)
                        ok = false;
                    worst += 1.0;
                }
            if (reg.area() != ones)
                ok = false;
        }
        std::printf("%s %s", ok ? "PASS" : "FAIL", name.c_str());
        if (!ok)
            std::printf(" (mismatch)");
        std::printf("\n");
        if (!ok)
            ++failCount;
    };

    const std::vector<int> c0 = {1, 1, 1, 1, 0, 1, 1, 1, 1};
    const std::vector<int> cneg = {1, 1, 1, 1, -1, 1, 1, 1, 1};
    const std::vector<int> zc = {0, 1, 1, 1, 1, 1, 1, 1, 1};
    const std::vector<int> ze = {1, 1, 1, 0, 1, 1, 1, 1, 1};
    const std::vector<int> ztwo = {1, 0, 1, 1, 0, 1, 1, 1, 1};
    const std::vector<int> nz = {1, 1, 1, 1, -1, 0, 1, 1, 1};
    const std::vector<int> allp = {1, 1, 1, 1, 1, 1, 1, 1, 1};
    const std::vector<int> chk = {1, -1, 1, -1, 1, -1, 1, -1, 1};
    check("zc_center0_pos", c0, 3, 3, hv::PixelType::Int2);
    check("zc_center_neg_pos", cneg, 3, 3, hv::PixelType::Int2);
    check("zc_zero_corner_pos", zc, 3, 3, hv::PixelType::Int2);
    check("zc_zero_edge_pos", ze, 3, 3, hv::PixelType::Int2);
    check("zc_two_zero_adjacent_pos", ztwo, 3, 3, hv::PixelType::Int2);
    check("zc_neg_adj_zero", nz, 3, 3, hv::PixelType::Int2);
    check("zc_all_positive", allp, 3, 3, hv::PixelType::Int2);
    check("zc_checker", chk, 3, 3, hv::PixelType::Int2);
    // 其它 int1/int4/real 类型使用同一中心负值用例验证模板分发。
    check("zc_center_neg_pos", cneg, 3, 3, hv::PixelType::Int1);
    check("zc_center_neg_pos", cneg, 3, 3, hv::PixelType::Int4);
    check("zc_center_neg_pos", cneg, 3, 3, hv::PixelType::Float);

    const std::vector<int> orig = {0, 1, -1, 2, 0,
                                   3, -4, 0, 5, -6,
                                   0, 7, -8, -9, 0,
                                   1, 2, 3, 4, 5,
                                   -1, -2, -3, -4, -5};
    check("zc_initial_int2", orig, 5, 5, hv::PixelType::Int2);
    check("zc_initial_real", orig, 5, 5, hv::PixelType::Float);

    std::printf("zero-crossing: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
