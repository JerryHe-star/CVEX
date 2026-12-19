// HALCON 20.11 sort_contours_xld 回归。
#include "hv_types.h"
#include "xld_transform_ops.h"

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

hv::XldCont rectContour(double r1, double c1, double r2, double c2)
{
    const double rows[] = {r1, r1, r2, r2, r1};
    const double cols[] = {c1, c2, c2, c1, c1};
    hv::XldCont c;
    for (int i = 0; i < 5; ++i)
        c.push_back(float(cols[i]), float(rows[i]));
    return c;
}

} // namespace

int runSortContoursTest(int, char**)
{
    std::map<std::string, std::vector<std::string>> golden;
    {
        std::ifstream in((std::string(VISION_SOURCE_DIR) +
                          "/tests/data/halcon_sort_contours_golden.txt")
                             .c_str());
        if (!in)
        {
            std::printf("FAIL cannot open sort contours golden\n");
            return 1;
        }
        std::string line;
        while (std::getline(in, line))
        {
            if (line.empty() || line[0] == '#')
                continue;
            std::istringstream ls(line);
            std::string key, label;
            ls >> key;
            std::vector<std::string> labels;
            while (ls >> label)
                labels.push_back(label);
            golden[key] = labels;
        }
    }

    struct Entry
    {
        const char* label;
        hv::XldCont contour;
    };
    const std::vector<Entry> set1 = {
        {"A", rectContour(0, 0, 2, 2)}, {"B", rectContour(0, 6, 2, 8)},
        {"C", rectContour(3, 1, 5, 3)}, {"D", rectContour(4, 6, 6, 8)},
        {"E", rectContour(1, 3, 3, 5)}};
    const std::vector<Entry> set2 = {
        {"A2", rectContour(0, 0, 1, 9)}, {"B2", rectContour(0, 2, 4, 3)},
        {"C2", rectContour(2, 0, 3, 8)}, {"D2", rectContour(4, 6, 5, 8)},
        {"E2", rectContour(6, 0, 7, 1)}};

    auto labelFor = [](const std::vector<Entry>& es,
                       const hv::XldCont& c) -> std::string {
        const double r = c.y(0), col = c.x(0);
        for (const Entry& e : es)
            if (e.contour.y(0) == r && e.contour.x(0) == col)
                return e.label;
        return "?";
    };

    for (const auto& kv : golden)
    {
        const std::string& key = kv.first;
        std::string set = key.substr(0, 4);
        const size_t pos = (key.find("_row_") != std::string::npos)
                               ? key.find("_row_")
                               : key.find("_column_");
        if (pos == std::string::npos)
            continue;
        const std::string rc = key.substr(pos + 1,
                                          key.find('_', pos + 1) - pos - 1);
        const std::string orderStr = key.substr(key.rfind('_') + 1);
        const bool order = orderStr == "true";
        std::string mode = key.substr(pos + 1 + rc.size() + 1);
        mode = mode.substr(0, mode.rfind('_'));
        const std::vector<Entry>& es = set == "set1" ? set1 : set2;
        std::vector<hv::XldCont> input;
        for (const Entry& e : es)
            input.push_back(e.contour);
        const auto sorted = hv::sortContoursXld(input, mode, order, rc);
        std::vector<std::string> got;
        for (const auto& c : sorted)
            got.push_back(labelFor(es, c));
        ++checks;
        const bool ok = got == kv.second;
        std::printf("%s %s\n", ok ? "PASS" : "FAIL", key.c_str());
        if (!ok)
            ++failCount;
    }

    std::printf("sort-contours: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
