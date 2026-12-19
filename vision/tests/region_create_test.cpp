// Regions/Creation + Access 回归：
//   gen_empty_region / gen_checker_region / gen_grid_region / gen_region_runs /
//   label_to_region / get_region_points / get_region_runs。
// 对照 HALCON 20.11 probe_region_create 的 mask/runs/points dump。
#include "region_creation.h"
#include "hv_types.h"

#include <algorithm>
#include <cstdio>
#include <fstream>
#include <functional>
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

bool readMask(const std::string& name, int& w, int& h,
              std::vector<int>& values)
{
    std::ifstream in(dataPath(name).c_str());
    if (!in)
        return false;
    std::string type;
    if (!(in >> w >> h >> type))
        return false;
    values.assign(size_t(w) * h, 0);
    for (size_t i = 0; i < values.size(); ++i)
        if (!(in >> values[i]))
            return false;
    return true;
}

int compareMask(const hv::Region& region, const std::string& file,
                int width, int height)
{
    ++checks;
    int w = 0, h = 0;
    std::vector<int> want;
    if (!readMask(file, w, h, want) || w != width || h != height)
    {
        std::printf("FAIL %s: cannot read/size\n", file.c_str());
        ++failCount;
        return 1;
    }
    const cv::Mat mask = region.toMask(width, height, 1);
    for (int y = 0; y < height; ++y)
        for (int x = 0; x < width; ++x)
        {
            const int got = (int)mask.ptr<uint8_t>()[y * width + x];
            const int exp = want[size_t(y) * width + x];
            if (got != exp)
            {
                std::printf("FAIL %s: (%d,%d) got %d want %d\n", file.c_str(),
                            y, x, got, exp);
                ++failCount;
                return 1;
            }
        }
    return 0;
}

bool readRunsFile(const std::string& name, std::vector<int>& rows,
                  std::vector<int>& cbs, std::vector<int>& ces)
{
    std::ifstream in(dataPath(name).c_str());
    if (!in)
        return false;
    std::string nline;
    if (!std::getline(in, nline))
        return false;
    rows.clear();
    cbs.clear();
    ces.clear();
    int r = 0, b = 0, e = 0;
    while (in >> r >> b >> e)
    {
        rows.push_back(r);
        cbs.push_back(b);
        ces.push_back(e);
    }
    return true;
}

bool readPointsFile(const std::string& name, std::vector<int>& rows,
                    std::vector<int>& cols)
{
    std::ifstream in(dataPath(name).c_str());
    if (!in)
        return false;
    std::string nline;
    if (!std::getline(in, nline))
        return false;
    rows.clear();
    cols.clear();
    int r = 0, c = 0;
    while (in >> r >> c)
    {
        rows.push_back(r);
        cols.push_back(c);
    }
    return true;
}

void expectThrow(const char* name, const std::function<void()>& fn)
{
    ++checks;
    try
    {
        fn();
        std::printf("FAIL %s: expected exception\n", name);
        ++failCount;
    }
    catch (const std::exception&)
    {
    }
}

} // namespace

int runRegionCreateTest(int, char**)
{
    // Creation from parameters.
    compareMask(hv::genCheckerRegion(12, 10, 4, 3),
                "halcon_regcreate_checker.txt", 12, 10);
    compareMask(hv::genGridRegion(3, 4, "lines", 12, 10),
                "halcon_regcreate_grid_lines.txt", 12, 10);
    compareMask(hv::genGridRegion(3, 4, "points", 12, 10),
                "halcon_regcreate_grid_points.txt", 12, 10);
    compareMask(hv::genGridRegion(3, 0, "lines", 12, 10),
                "halcon_regcreate_grid_rows.txt", 12, 10);
    compareMask(hv::genGridRegion(0, 4, "lines", 12, 10),
                "halcon_regcreate_grid_cols.txt", 12, 10);

    const hv::Region runs = hv::genRegionRuns({1, 1, 3}, {2, 8, 0}, {5, 9, 2});
    compareMask(runs, "halcon_regcreate_runs.txt", 12, 6);

    ++checks;
    if (hv::genEmptyRegion().area() != 0)
    {
        std::printf("FAIL gen_empty_region area\n");
        ++failCount;
    }

    // get_region_points / get_region_runs
    {
        std::vector<int> expRows, expCbs, expCes;
        readRunsFile("halcon_regcreate_runs_runs.txt", expRows, expCbs, expCes);
        const std::vector<hv::Run>& rr = runs.runs();
        ++checks;
        if (rr.size() != expRows.size())
        {
            std::printf("FAIL get_region_runs count\n");
            ++failCount;
        }
        else
        {
            for (size_t i = 0; i < rr.size(); ++i)
                if (rr[i].row != expRows[i] || rr[i].cb != expCbs[i] ||
                    rr[i].ce != expCes[i])
                {
                    std::printf("FAIL get_region_runs order %zu\n", i);
                    ++failCount;
                    break;
                }
        }

        std::vector<int> expPRows, expPCols;
        readPointsFile("halcon_regcreate_runs_points.txt", expPRows, expPCols);
        std::vector<int> pointsRows, pointsCols;
        hv::getRegionPoints(runs, pointsRows, pointsCols);
        ++checks;
        if (pointsRows != expPRows || pointsCols != expPCols)
        {
            std::printf("FAIL get_region_points order/count\n");
            ++failCount;
        }
    }

    // label_to_region: labels i%4 in a 6x4 int2 image -> 4 regions sorted by
    // label value (including 0).
    {
        hv::Image lbl = hv::Image::create(hv::PixelType::Int2, 6, 4, true);
        int16_t* p = lbl.plane0().ptr<int16_t>();
        for (int i = 0; i < 24; ++i)
            p[i] = (int16_t)(i % 4);
        const std::vector<hv::Region> regions = hv::labelToRegion(lbl);
        ++checks;
        if (regions.size() != 4)
        {
            std::printf("FAIL label_to_region count %zu\n", regions.size());
            ++failCount;
        }
        for (size_t i = 0; i < regions.size() && i < 4; ++i)
        {
            const std::string file =
                "halcon_regcreate_label_" + std::to_string(i) + ".txt";
            compareMask(regions[i], file, 6, 4);
        }
    }

    // Errors.
    expectThrow("checker invalid", [] {
        hv::genCheckerRegion(0, 4, 2, 2);
    });
    expectThrow("grid invalid size", [] {
        hv::genGridRegion(3, 3, "lines", 0, 4);
    });
    expectThrow("grid invalid type", [] {
        hv::genGridRegion(3, 3, "foo", 8, 8);
    });
    expectThrow("grid points step 1", [] {
        hv::genGridRegion(1, 3, "points", 8, 8);
    });
    expectThrow("runs mismatch", [] {
        hv::genRegionRuns({1, 2}, {0}, {1});
    });
    expectThrow("runs invalid interval", [] {
        hv::genRegionRuns({1}, {5}, {2});
    });
    expectThrow("label_to_region unsupported", [] {
        hv::Image dir =
            hv::Image::create(hv::PixelType::Direction, 2, 2, true);
        hv::labelToRegion(dir);
    });

    std::printf("region-create: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
