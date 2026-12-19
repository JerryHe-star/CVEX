// HALCON 20.11 Segmentation/Thresholding 7 算子回归。
#include "hv_types.h"
#include "segmentation_ops.h"

#include <algorithm>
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

std::vector<int> runTriples(const hv::Region& r)
{
    std::vector<int> v;
    for (const hv::Run& run : r.runs())
    {
        v.push_back(run.row);
        v.push_back(run.cb);
        v.push_back(run.ce);
    }
    return v;
}

hv::Image makeByte(const std::vector<int>& vals, int w, int h)
{
    hv::Image img = hv::Image::create(hv::PixelType::Byte, w, h, false);
    for (int r = 0; r < h; ++r)
        for (int c = 0; c < w; ++c)
            img.rowPtr<unsigned char>(r)[c] =
                (unsigned char)vals[size_t(r * w + c)];
    return img;
}

hv::Image makeInt2(const std::vector<int>& vals, int w, int h)
{
    hv::Image img = hv::Image::create(hv::PixelType::Int2, w, h, false);
    for (int r = 0; r < h; ++r)
        for (int c = 0; c < w; ++c)
            img.rowPtr<int16_t>(r)[c] =
                (int16_t)vals[size_t(r * w + c)];
    return img;
}

void check(const std::string& label, const std::vector<int>& got,
           const std::map<std::string, std::vector<double>>& golden)
{
    ++checks;
    auto it = golden.find(label);
    if (it == golden.end())
    {
        std::printf("FAIL missing golden %s\n", label.c_str());
        ++failCount;
        return;
    }
    const std::vector<double>& want = it->second;
    bool ok = got.size() == want.size();
    if (ok)
        for (size_t i = 0; i < got.size(); ++i)
            if (double(got[i]) != want[i])
            {
                ok = false;
                break;
            }
    if (!ok)
    {
        std::printf("FAIL %s: got %zu want %zu\n", label.c_str(), got.size(),
                    want.size());
        for (size_t i = 0; i < got.size() && i < want.size(); ++i)
            if (double(got[i]) != want[i])
                std::printf("  [%zu] got %.12g want %.12g\n", i,
                            double(got[i]), want[i]);
        ++failCount;
    }
}

void checkArray(
    const std::string& base, const std::vector<hv::Region>& got,
    const std::map<std::string, std::vector<double>>& golden)
{
    auto it = golden.find(base + ".count");
    if (it == golden.end())
    {
        std::printf("FAIL missing golden count %s\n", base.c_str());
        ++failCount;
        return;
    }
    ++checks;
    if (got.size() != size_t(it->second[0]))
    {
        std::printf("FAIL %s count: got %zu want %.0f\n", base.c_str(),
                    got.size(), it->second[0]);
        ++failCount;
        return;
    }
    for (size_t i = 0; i < got.size(); ++i)
        check(base + "[" + std::to_string(i) + "]", runTriples(got[i]),
              golden);
}

} // namespace

int runSegmentationOpsTest(int, char**)
{
    std::string path = std::string(VISION_SOURCE_DIR) +
                       "/tests/data/halcon_segmentation_ops_golden.txt";
    std::ifstream in(path.c_str());
    if (!in)
    {
        std::printf("FAIL cannot open segmentation golden\n");
        return 1;
    }
    std::map<std::string, std::vector<double>> golden;
    std::string line;
    while (std::getline(in, line))
    {
        if (line.empty() || line[0] == '#')
            continue;
        std::istringstream ls(line);
        std::string label;
        if (!(ls >> label))
            continue;
        std::vector<double> v;
        double x = 0.0;
        while (ls >> x)
            v.push_back(x);
        golden[label] = v;
    }

    const int W = 5, H = 5;
    std::vector<int> maxImg(25, 0);
    maxImg[2 * W + 2] = 5;
    std::vector<int> minImg(25, 1);
    minImg[2 * W + 2] = 0;
    std::vector<int> plImg(25, 0);
    for (int r = 1; r <= 3; ++r)
        for (int c = 1; c <= 3; ++c)
            plImg[r * W + c] = 1;
    std::vector<int> plRect(25, 0);
    for (int r = 1; r <= 3; ++r)
        for (int c = 1; c <= 4; ++c)
            plRect[r * W + c] = 1;
    std::vector<int> lowImg(25, 1);
    for (int r = 1; r <= 3; ++r)
        for (int c = 1; c <= 3; ++c)
            lowImg[r * W + c] = 0;
    std::vector<int> lowRect(25, 1);
    for (int r = 1; r <= 3; ++r)
        for (int c = 1; c <= 4; ++c)
            lowRect[r * W + c] = 0;
    std::vector<int> diagImg(25, 0);
    diagImg[1 * W + 1] = 1;
    diagImg[2 * W + 2] = 1;
    std::vector<int> borderMax(16, 0);
    borderMax[0] = 5;
    std::vector<int> zero1 = {-1, -1, -1, -1, -1, -1, 0, 0, 0, -1,
                              -1, 0, 1, 0, -1, -1, 0, 0, 0, -1,
                              -1, -1, -1, -1, -1};
    std::vector<int> zero2 = {-1, -1, -1, -1, -1, -1, 1, 1, 1, -1,
                              -1, 1, 1, 1, -1, -1, 1, 1, 1, -1,
                              -1, -1, -1, -1, -1};

    const hv::Image imgMax = makeByte(maxImg, W, H);
    const hv::Image imgMin = makeByte(minImg, W, H);
    const hv::Image imgPl = makeByte(plImg, W, H);
    const hv::Image imgPlRect = makeByte(plRect, W, H);
    const hv::Image imgLow = makeByte(lowImg, W, H);
    const hv::Image imgLowRect = makeByte(lowRect, W, H);
    const hv::Image imgDiag = makeByte(diagImg, W, H);
    const hv::Image imgBorderMax = makeByte(borderMax, 4, 4);
    const hv::Image zi1 = makeInt2(zero1, W, H);
    const hv::Image zi2 = makeInt2(zero2, W, H);

    check("local_max_center", runTriples(hv::localMaxRegion(imgMax)), golden);
    check("local_min_center", runTriples(hv::localMinRegion(imgMin)), golden);
    check("local_max_border",
          runTriples(hv::localMaxRegion(imgBorderMax)), golden);
    check("zero_crossing_zero_center",
          runTriples(hv::zeroCrossingRegion(zi1)), golden);
    check("zero_crossing_no_zero", runTriples(hv::zeroCrossingRegion(zi2)),
          golden);
    checkArray("plateaus_3x3", hv::plateausRegions(imgPl), golden);
    checkArray("plateaus_center_3x3", hv::plateausCenterRegions(imgPl),
               golden);
    checkArray("plateaus_3x4", hv::plateausRegions(imgPlRect), golden);
    checkArray("plateaus_center_3x4", hv::plateausCenterRegions(imgPlRect),
               golden);
    checkArray("plateaus_diag", hv::plateausRegions(imgDiag), golden);
    checkArray("lowlands_3x3", hv::lowlandsRegions(imgLow), golden);
    checkArray("lowlands_center_3x3", hv::lowlandsCenterRegions(imgLow),
               golden);
    checkArray("lowlands_3x4", hv::lowlandsRegions(imgLowRect), golden);
    checkArray("lowlands_center_3x4", hv::lowlandsCenterRegions(imgLowRect),
               golden);

    {
        const int W7 = 7, H7 = 7;
        std::vector<int> grad(49);
        for (int r = 0; r < H7; ++r)
            for (int c = 0; c < W7; ++c)
                grad[r * W7 + c] = 100 - r - c;
        grad[2 * W7 + 2] = 200;
        grad[2 * W7 + 3] = 200;
        grad[3 * W7 + 2] = 200;
        grad[3 * W7 + 3] = 200;
        const hv::Image imgGrad = makeByte(grad, W7, H7);
        checkArray("plateaus_2x2_grad", hv::plateausRegions(imgGrad),
                   golden);
        checkArray("plateaus_center_2x2_grad",
                   hv::plateausCenterRegions(imgGrad), golden);
        std::vector<int> grad4(16);
        for (int r = 0; r < 4; ++r)
            for (int c = 0; c < 4; ++c)
                grad4[r * 4 + c] = 50 - r - c;
        const hv::Image imgGrad4 = makeByte(grad4, 4, 4);
        checkArray("plateaus_grad4", hv::plateausRegions(imgGrad4), golden);
        checkArray("plateaus_center_grad4",
                   hv::plateausCenterRegions(imgGrad4), golden);
    }

    std::printf("segmentation-ops: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
