// HALCON 20.11 get_region_polygon 回归。
#include "hv_types.h"
#include "region_polygon.h"
#include "region_primitives.h"

#include <cstdio>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#ifndef VISION_SOURCE_DIR
#define VISION_SOURCE_DIR "."
#endif

namespace {

int failCount = 0;
int checks = 0;

} // namespace

int runGetRegionPolygonTest(int, char**)
{
    using P = std::pair<long long, long long>;
    std::map<std::string, std::vector<P>> golden;
    std::ifstream in((std::string(VISION_SOURCE_DIR) +
                      "/tests/data/halcon_get_region_polygon_golden.txt")
                         .c_str());
    if (!in)
    {
        std::printf("FAIL cannot open get_region_polygon golden\n");
        return 1;
    }
    std::string line;
    while (std::getline(in, line))
    {
        if (line.empty() || line[0] == '#')
            continue;
        std::istringstream ls(line);
        std::string key;
        int n = 0;
        if (!(ls >> key >> n))
            continue;
        std::vector<P> pts;
        for (int i = 0; i < n; ++i)
        {
            long long r = 0, c = 0;
            ls >> r >> c;
            pts.emplace_back(r, c);
        }
        golden[key] = pts;
    }
    const hv::Region rect = hv::genRectangle1(2, 3, 5, 7);
    const hv::Region circle = hv::genCircle(9.5, 9.5, 5);
    const hv::Region ellipse = hv::genEllipse(9.5, 9.5, 0, 5, 3);
    struct Case
    {
        const char* key;
        hv::Region reg;
        double tol;
    };
    std::vector<Case> cases = {
        {"rect_0", rect, 0.0},
        {"rect_1", rect, 1.0},
        {"rect_5", rect, 5.0},
        {"circle_0", circle, 0.0},
        {"circle_2", circle, 2.0},
        {"circle_5", circle, 5.0},
    };
    for (const Case& cs : cases)
    {
        const std::vector<cv::Point2i> got =
            hv::getRegionPolygon(cs.reg, cs.tol);
        const auto it = golden.find(cs.key);
        bool ok = it != golden.end() &&
                  got.size() == it->second.size();
        if (ok)
            for (size_t i = 0; i < got.size(); ++i)
                if (got[i].y != it->second[i].first ||
                    got[i].x != it->second[i].second)
                {
                    ok = false;
                    break;
                }
        ++checks;
        std::printf("%s %s\n", ok ? "PASS" : "FAIL", cs.key);
        if (!ok)
        {
            ++failCount;
            std::printf("  got n=%zu:", got.size());
            for (const cv::Point2i& p : got)
                std::printf(" (%d,%d)", p.y, p.x);
            std::printf("\n  want n=%zu:", it == golden.end() ? 0 : it->second.size());
            if (it != golden.end())
                for (const P& p : it->second)
                    std::printf(" (%lld,%lld)", p.first, p.second);
            std::printf("\n");
        }
    }
    std::printf("get-region-polygon: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
