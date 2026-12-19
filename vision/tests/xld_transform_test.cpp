// HALCON 20.11 XLD 仿射/投影变换、闭合与端点裁剪回归。
#include "hv_types.h"
#include "xld_access.h"
#include "xld_creation.h"
#include "xld_transform_ops.h"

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

bool near(double got, double want)
{
    return std::fabs(got - want) <= 1e-4 * std::max(1.0, std::fabs(want));
}

std::vector<int> contourValues(const hv::XldCont& c)
{
    std::vector<int> v;
    v.push_back(c.size());
    for (size_t i = 0; i < c.size(); ++i)
    {
        v.push_back(int(std::lround(c.y(i))));
        v.push_back(int(std::lround(c.x(i))));
    }
    return v;
}

void checkContour(
    const std::string& label, const hv::XldCont& c,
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
    // want = closedFlag, n, then point pairs.
    bool ok = want.size() >= 3 &&
              size_t(want[1]) == c.size() &&
              want.size() == 2 + 2 * c.size();
    int closedFlag = -1;
    if (ok && want[0] >= 0.0)
    {
        closedFlag = hv::testClosedXld({c})[0];
        if (double(closedFlag) != want[0])
            ok = false;
    }
    if (ok)
    {
        for (size_t i = 0; i < c.size(); ++i)
        {
            if (!near(c.y(i), want[2 + 2 * i]) ||
                !near(c.x(i), want[3 + 2 * i]))
            {
                ok = false;
                break;
            }
        }
    }
    if (!ok)
    {
        std::printf("FAIL %s: size %zu want n=%.0f closed=%d\n",
                    label.c_str(), c.size(),
                    want.size() >= 2 ? want[1] : -1.0,
                    want.empty() ? -1 : int(want[0]));
        ++failCount;
    }
}

} // namespace

int runXldTransformTest(int, char**)
{
    std::string path = std::string(VISION_SOURCE_DIR) +
                       "/tests/data/halcon_xld_transform_golden.txt";
    std::ifstream in(path.c_str());
    if (!in)
    {
        std::printf("FAIL cannot open XLD transform golden\n");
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

    const hv::XldCont open = hv::genContourPolygonXld(
        {0, 0, 0, 0, 0}, {0, 10, 20, 30, 40});
    const hv::XldCont closed = hv::closeContoursXld({open})[0];
    const hv::XldCont poly = hv::genContourPolygonXld({0, 0}, {0, 40});
    const std::vector<double> M = {std::cos(0.3), -std::sin(0.3), 5.0,
                                   std::sin(0.3), std::cos(0.3), 7.0};
    const std::vector<double> H = {1.1, 0.2, 5.0, 0.1, 0.9, 7.0,
                                   0.01, 0.02, 1.0};

    checkContour("open", open, golden);
    checkContour("closed", closed, golden);
    checkContour("poly", poly, golden);
    checkContour("affine_open", hv::affineTransContourXld({open}, M)[0],
                 golden);
    checkContour("affine_closed", hv::affineTransContourXld({closed}, M)[0],
                 golden);
    checkContour("affine_poly", hv::affineTransPolygonXld({poly}, M)[0],
                 golden);
    checkContour("projective_open",
                 hv::projectiveTransContourXld({open}, H)[0], golden);
    checkContour("closed_twice", hv::closeContoursXld({closed})[0], golden);
    checkContour("clip_num_1",
                 hv::clipEndPointsContoursXld({open}, "num_points", 1)[0],
                 golden);
    checkContour("clip_num_2",
                 hv::clipEndPointsContoursXld({open}, "num_points", 2)[0],
                 golden);
    checkContour("clip_len_5",
                 hv::clipEndPointsContoursXld({open}, "length", 5)[0], golden);
    checkContour("clip_len_10",
                 hv::clipEndPointsContoursXld({open}, "length", 10)[0], golden);
    checkContour("clip_len_15",
                 hv::clipEndPointsContoursXld({open}, "length", 15)[0], golden);
    checkContour("clip_len_20",
                 hv::clipEndPointsContoursXld({open}, "length", 20)[0], golden);

    ++checks;
    if (!hv::clipEndPointsContoursXld({open}, "num_points", 3).empty())
    {
        std::printf("FAIL clip_num_3 should return no contour\n");
        ++failCount;
    }

    std::printf("xld-transform: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
