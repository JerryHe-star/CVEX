// HALCON 20.11 rectangularity_xld 回归。
#include "hv_types.h"
#include "xld_shape_features.h"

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

std::string dataPath(const std::string& name)
{
    return std::string(VISION_SOURCE_DIR) + "/tests/data/" + name;
}

hv::XldCont makeContour(const std::vector<double>& rows,
                        const std::vector<double>& cols)
{
    hv::XldCont c;
    for (size_t i = 0; i < rows.size(); ++i)
        c.push_back(float(cols[i]), float(rows[i]));
    return c;
}

bool loadPoints(const std::string& name, std::vector<double>& rows,
                std::vector<double>& cols)
{
    std::ifstream in(dataPath(name).c_str());
    if (!in)
        return false;
    std::string first;
    if (!std::getline(in, first) || first.rfind("n=", 0) != 0)
        return false;
    rows.clear();
    cols.clear();
    double r = 0.0, c = 0.0;
    while (in >> r >> c)
    {
        rows.push_back(r);
        cols.push_back(c);
    }
    return true;
}

} // namespace

int runRectangularityXldTest(int, char**)
{
    std::map<std::string, double> golden;
    {
        std::ifstream in(dataPath("halcon_rectangularity_xld_golden.txt").c_str());
        if (!in)
        {
            std::printf("FAIL cannot open rectangularity_xld golden\n");
            return 1;
        }
        std::string line;
        while (std::getline(in, line))
        {
            if (line.empty() || line[0] == '#')
                continue;
            std::istringstream ls(line);
            std::string key;
            double v = 0.0;
            if (ls >> key >> v)
                golden[key] = v;
        }
    }

    auto check = [&](const std::string& name, const hv::XldCont& c) {
        ++checks;
        const auto v = hv::rectangularityXld({c});
        const auto it = golden.find(name);
        const double want = it == golden.end() ? -999.0 : it->second;
        const bool ok = v.size() == 1 && std::fabs(v[0] - want) <= 1e-5;
        std::printf("%s %s got=%.12g want=%.12g\n", ok ? "PASS" : "FAIL",
                    name.c_str(), v.empty() ? -1.0 : v[0], want);
        if (!ok)
            ++failCount;
    };

    check("rect10x5", makeContour({0, 0, 5, 5}, {0, 10, 10, 0}));
    check("square", makeContour({0, 0, 10, 10}, {0, 10, 10, 0}));
    check("triangle", makeContour({0, 0, 10}, {0, 10, 0}));
    check("Lshape", makeContour({0, 0, 4, 4, 10, 10},
                               {0, 10, 10, 4, 4, 0}));
    check("thinL", makeContour({0, 0, 2, 2, 10, 10},
                               {0, 10, 10, 2, 2, 0}));
    {
        std::vector<double> r, c;
        for (int i = 0; i < 64; ++i)
        {
            const double a = 2.0 * 3.14159265358979323846 * i / 64.0;
            r.push_back(10.0 + 5.0 * std::sin(a));
            c.push_back(10.0 + 5.0 * std::cos(a));
        }
        r.push_back(10.0);
        c.push_back(15.0);
        check("circleR5", makeContour(r, c));
    }

    for (const char* n : {"open", "closed", "circle"})
    {
        std::vector<double> r, c;
        if (!loadPoints(std::string("halcon_xld_") + n + ".points.txt", r, c))
        {
            std::printf("FAIL cannot read %s points\n", n);
            ++failCount;
            continue;
        }
        check(std::string("probe_") + n, makeContour(r, c));
    }
    check("probe_nonconvex", makeContour({2, 2, 10, 10, 6, 2},
                                         {2, 10, 10, 4, 4, 2}));

    std::printf("rectangularity-xld: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
