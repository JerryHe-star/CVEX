// HALCON 20.11 gen_cooc_matrix / cooc_feature_image / cooc_feature_matrix 回归。
#include "hv_types.h"
#include "cooc.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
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

double pixelValue(const hv::Image& img, int r, int c)
{
    return double(img.rowPtr<float>(r)[c]);
}

bool near(double a, double b)
{
    return std::fabs(a - b) <= 1e-5 * std::max(1.0, std::fabs(b));
}

void checkImage(const std::string& label, const hv::Image& img,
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
    const int m = img.width();
    bool ok = img.height() == m && it->second.size() == size_t(m * m);
    if (ok)
        for (int r = 0; r < m; ++r)
            for (int c = 0; c < m; ++c)
                if (!near(pixelValue(img, r, c),
                          it->second[size_t(r) * m + c]))
                    ok = false;
    if (!ok)
    {
        std::printf("FAIL %s\n", label.c_str());
        ++failCount;
    }
}

void checkValues(const std::string& label, const std::vector<double>& got,
                 const std::map<std::string, std::vector<double>>& golden)
{
    ++checks;
    auto it = golden.find(label);
    bool ok = it != golden.end() && it->second.size() == got.size();
    if (ok)
        for (size_t i = 0; i < got.size(); ++i)
            if (!near(got[i], it->second[i]))
                ok = false;
    if (!ok)
    {
        std::printf("FAIL %s\n", label.c_str());
        ++failCount;
    }
}

std::vector<double> featVec(const hv::CoocFeatures& f)
{
    return {f.energy, f.correlation, f.homogeneity, f.contrast};
}

void appendFeat(std::vector<double>& out, const hv::CoocFeatures& f)
{
    out.push_back(f.energy);
    out.push_back(f.correlation);
    out.push_back(f.homogeneity);
    out.push_back(f.contrast);
}

hv::Image makeByte(const std::vector<int>& vals, int w, int h)
{
    hv::Image img = hv::Image::create(hv::PixelType::Byte, w, h, false);
    for (int r = 0; r < h; ++r)
        for (int c = 0; c < w; ++c)
            img.rowPtr<uint8_t>(r)[c] = uint8_t(vals[size_t(r * w + c)]);
    return img;
}

} // namespace

int runCoocTest(int, char**)
{
    std::map<std::string, std::vector<double>> golden;
    {
        std::ifstream in((std::string(VISION_SOURCE_DIR) +
                          "/tests/data/halcon_cooc_golden.txt")
                             .c_str());
        if (!in)
        {
            std::printf("FAIL cannot open cooc golden\n");
            return 1;
        }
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
    }

    const std::vector<int> gradVals = {0, 85, 170, 255, 0, 85, 170,
                                       255, 0, 85, 170, 255, 0, 85, 170, 255};
    const hv::Image grad = makeByte(gradVals, 4, 4);
    const hv::Region full = hv::Region::rectangle(0, 0, 3, 3);
    const std::vector<std::string> dirs = {"0", "45", "90", "135"};
    for (const std::string& d : dirs)
    {
        const std::vector<hv::Image> m =
            hv::genCoocMatrix({full}, grad, 2, d);
        ++checks;
        if (m.size() != 1)
        {
            std::printf("FAIL grad matrix count dir%s\n", d.c_str());
            ++failCount;
        }
        checkImage("matrix_grad_dir" + d, m[0], golden);
        const std::vector<hv::CoocFeatures> f =
            hv::coocFeatureImage({full}, grad, 2, d);
        checkValues("feature_grad_dir" + d, featVec(f[0]), golden);
    }
    {
        const std::vector<hv::CoocFeatures> f =
            hv::coocFeatureImage({full}, grad, 2, "mean");
        checkValues("feature_grad_mean", featVec(f[0]), golden);
        const std::vector<hv::Image> m =
            hv::genCoocMatrix({full}, grad, 2, "0");
        checkValues("feature_matrix_dir0",
                    featVec(hv::coocFeatureMatrix(m[0])), golden);
    }

    {
        const hv::Image img2 = makeByte({0, 85, 170, 255}, 2, 2);
        const hv::Region r = hv::Region::rectangle(0, 0, 1, 1);
        for (const std::string& d : dirs)
        {
            const std::vector<hv::Image> m =
                hv::genCoocMatrix({r}, img2, 2, d);
            checkImage("matrix_2x2_dir" + d, m[0], golden);
        }
    }

    for (int v : {63, 64, 127, 128, 191, 192, 255})
    {
        const hv::Image qi = makeByte({0, v}, 2, 1);
        const hv::Region qr = hv::Region::rectangle(0, 0, 0, 1);
        const std::vector<hv::Image> m = hv::genCoocMatrix({qr}, qi, 2, "0");
        checkImage("matrix_quant_" + std::to_string(v), m[0], golden);
    }

    {
        const hv::Image ci = makeByte(std::vector<int>(12, 100), 4, 3);
        const hv::Region cr = hv::Region::rectangle(0, 0, 2, 3);
        checkValues("feature_constant",
                    featVec(hv::coocFeatureImage({cr}, ci, 2, "0")[0]),
                    golden);
        const std::vector<hv::Image> m = hv::genCoocMatrix({cr}, ci, 2, "0");
        checkValues("feature_constant_matrix",
                    featVec(hv::coocFeatureMatrix(m[0])), golden);
    }

    {
        const hv::Image ti = makeByte(gradVals, 4, 4);
        const std::vector<hv::Region> rs = {
            hv::Region::rectangle(0, 0, 1, 1),
            hv::Region::rectangle(2, 2, 3, 3)};
        const std::vector<hv::Image> m = hv::genCoocMatrix(rs, ti, 2, "0");
        ++checks;
        if (m.size() != 2)
        {
            std::printf("FAIL tworeg count\n");
            ++failCount;
        }
        const std::vector<hv::CoocFeatures> f =
            hv::coocFeatureImage(rs, ti, 2, "0");
        std::vector<double> got;
        for (const hv::CoocFeatures& x : f)
            appendFeat(got, x);
        checkValues("feature_tworeg", got, golden);
        std::vector<double> got2;
        for (const hv::Image& x : m)
            appendFeat(got2, hv::coocFeatureMatrix(x));
        checkValues("feature_tworeg_matrix", got2, golden);
        auto it = golden.find("tworeg_gen_count");
        ++checks;
        if (it == golden.end() || it->second.size() != 1 ||
            int(it->second[0]) != 2)
        {
            std::printf("FAIL tworeg_gen_count\n");
            ++failCount;
        }
    }

    std::printf("cooc: %d checks, %d failure(s)\n", checks, failCount);
    return failCount ? 1 : 0;
}
