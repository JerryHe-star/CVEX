// HALCON 20.11 hamming_distance / hamming_distance_norm 回归。
#include "hv_types.h"
#include "region_more_ops.h"

#include <cmath>
#include <cstdio>
#include <fstream>
#include <string>

#ifndef VISION_SOURCE_DIR
#define VISION_SOURCE_DIR "."
#endif

namespace {

int failCount = 0;
int checks = 0;

bool pick(const std::string& name, const hv::Region& a, const hv::Region& c,
          const hv::Region& d, const hv::Region& e, const hv::Region& a2,
          const hv::Region& b, const hv::Region& b2, hv::Region& outA,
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
    else if (name == "A_D")
    {
        outA = a;
        outB = d;
    }
    else if (name == "A_E")
    {
        outA = a;
        outB = e;
    }
    else if (name == "E_E")
    {
        outA = e;
        outB = e;
    }
    else if (name == "A_A2")
    {
        outA = a;
        outB = a2;
    }
    else if (name == "A_B")
    {
        outA = a;
        outB = b;
    }
    else if (name == "A_B2")
    {
        outA = a;
        outB = b2;
    }
    else
        return false;
    return true;
}

} // namespace

int runHammingDistanceTest(int, char**)
{
    const hv::Region a = hv::Region::rectangle(1, 1, 2, 3);
    const hv::Region c = hv::Region::rectangle(1, 2, 2, 4);
    const hv::Region d = hv::Region::rectangle(1, 1, 1, 2);
    const hv::Region e;
    const hv::Region a2 = hv::Region::rectangle(3, 1, 4, 3);
    const hv::Region b = hv::Region::rectangle(2, 1, 3, 2);
    const hv::Region b2 = hv::Region::rectangle(2, 1, 4, 2);
    std::ifstream in((std::string(VISION_SOURCE_DIR) +
                      "/tests/data/halcon_hamming_distance_golden.txt")
                         .c_str());
    if (!in)
    {
        std::printf("FAIL cannot open hamming golden\n");
        return 1;
    }
    std::string line;
    while (std::getline(in, line))
    {
        if (line.empty() || line[0] == '#')
            continue;
        char op[32], name[32], norm[32];
        long long expectedDistance = 0;
        double expectedSimilarity = 0.0;
        int n = 0;
        if (line.rfind("hamming_norm ", 0) == 0)
            n = std::sscanf(line.c_str(),
                            "hamming_norm %31s norm=%31s distance=%lld "
                            "similarity=%lf",
                            name, norm, &expectedDistance,
                            &expectedSimilarity);
        else
            n = std::sscanf(line.c_str(),
                            "hamming %31s distance=%lld similarity=%lf", name,
                            &expectedDistance, &expectedSimilarity);
        if (n < 3 && n != 4)
            continue;
        hv::Region ra, rb;
        if (!pick(name, a, c, d, e, a2, b, b2, ra, rb))
            continue;
        hv::HammingDistanceResult got;
        const bool isNorm = line.rfind("hamming_norm ", 0) == 0;
        if (isNorm)
        {
            if (n != 4)
                continue;
            got = hv::hammingDistanceNorm(ra, rb, norm);
        }
        else
        {
            if (n != 3)
                continue;
            got = hv::hammingDistance(ra, rb);
        }
        ++checks;
        const bool ok =
            got.distance == expectedDistance &&
            std::fabs(got.similarity - expectedSimilarity) <= 1e-9;
        std::printf("%s %s %s distance=%lld similarity=%.12g\n",
                    ok ? "PASS" : "FAIL",
                    isNorm ? "hamming_norm" : "hamming", name,
                    (long long)got.distance, got.similarity);
        if (!ok)
            ++failCount;
    }
    std::printf("hamming-distance: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
