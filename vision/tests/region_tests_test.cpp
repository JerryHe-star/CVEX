// HALCON 20.11 test_equal_region / test_subset_region 回归。
#include "hv_types.h"
#include "region_more_ops.h"

#include <cstdio>
#include <fstream>
#include <string>
#include <vector>

#ifndef VISION_SOURCE_DIR
#define VISION_SOURCE_DIR "."
#endif

namespace {

int failCount = 0;
int checks = 0;

int pick(const std::string& name, const hv::Region& a, const hv::Region& c,
         const hv::Region& d, const hv::Region& e, hv::Region& outA,
         hv::Region& outB)
{
    if (name == "A_A")
    {
        outA = a;
        outB = a;
    }
    else if (name == "A_C")
    {
        outA = a;
        outB = c;
    }
    else if (name == "D_A")
    {
        outA = d;
        outB = a;
    }
    else if (name == "A_D")
    {
        outA = a;
        outB = d;
    }
    else if (name == "E_E")
    {
        outA = e;
        outB = e;
    }
    else if (name == "E_A")
    {
        outA = e;
        outB = a;
    }
    else if (name == "A_E")
    {
        outA = a;
        outB = e;
    }
    else
        return 0;
    return 1;
}

} // namespace

int runRegionTestsTest(int, char**)
{
    const hv::Region a = hv::Region::rectangle(1, 1, 2, 3);
    const hv::Region c = hv::Region::rectangle(1, 2, 2, 4);
    const hv::Region d = hv::Region::rectangle(1, 1, 1, 2);
    const hv::Region e;
    std::ifstream in((std::string(VISION_SOURCE_DIR) +
                      "/tests/data/halcon_region_tests_golden.txt")
                         .c_str());
    if (!in)
    {
        std::printf("FAIL cannot open region tests golden\n");
        return 1;
    }
    std::string line;
    while (std::getline(in, line))
    {
        if (line.empty() || line[0] == '#')
            continue;
        char op[32];
        char name[32];
        int expected = 0;
        if (std::sscanf(line.c_str(), "%31s %31s = %d", op, name,
                        &expected) != 3)
            continue;
        hv::Region ra, rb;
        if (!pick(name, a, c, d, e, ra, rb))
            continue;
        bool got = false;
        if (std::string(op) == "equal")
            got = hv::testEqualRegion(ra, rb);
        else if (std::string(op) == "subset")
            got = hv::testSubsetRegion(ra, rb);
        else
            continue;
        ++checks;
        const bool ok = got == (expected != 0);
        std::printf("%s %s %s = %d\n", ok ? "PASS" : "FAIL", op, name,
                    got ? 1 : 0);
        if (!ok)
            ++failCount;
    }
    std::printf("region-tests: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
