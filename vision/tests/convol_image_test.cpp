// HALCON 20.11 convol_image 回归。
#include "convol_image.h"
#include "hv_types.h"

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

struct Golden
{
    int w = 0, h = 0;
    std::vector<double> vals;
};

hv::Image makeImage(hv::PixelType type, int w, int h,
                    const std::vector<double>& vals)
{
    hv::Image img = hv::Image::create(type, w, h, false);
    for (int r = 0; r < h; ++r)
        for (int c = 0; c < w; ++c)
        {
            const double v = vals[size_t(r) * w + c];
            switch (type)
            {
            case hv::PixelType::Byte:
                img.rowPtr<unsigned char>(r)[c] = (unsigned char)v;
                break;
            case hv::PixelType::Int2:
                img.rowPtr<int16_t>(r)[c] = (int16_t)v;
                break;
            case hv::PixelType::UInt2:
                img.rowPtr<uint16_t>(r)[c] = (uint16_t)v;
                break;
            case hv::PixelType::Float:
                img.rowPtr<float>(r)[c] = (float)v;
                break;
            default:
                break;
            }
        }
    return img;
}

} // namespace

int runConvolImageTest(int, char**)
{
    std::map<std::string, Golden> golden;
    std::ifstream in((std::string(VISION_SOURCE_DIR) +
                      "/tests/data/halcon_convol_image_golden.txt")
                         .c_str());
    if (!in)
    {
        std::printf("FAIL cannot open convol_image golden\n");
        return 1;
    }
    std::string line;
    while (std::getline(in, line))
    {
        if (line.empty() || line[0] == '#')
            continue;
        std::istringstream ls(line);
        std::string key;
        Golden g;
        if (!(ls >> key >> g.w >> g.h))
            continue;
        double v = 0.0;
        while (ls >> v)
            g.vals.push_back(v);
        golden[key] = g;
    }
    std::vector<double> ramp(25), one(9, 1), none(9, -1), three(9, 3);
    for (int i = 0; i < 25; ++i)
        ramp[i] = i;

    struct Case
    {
        const char* key;
        hv::PixelType type;
        std::vector<double> vals;
        int w, h;
        const char* filter;
        const char* margin;
    };
    const std::vector<Case> cases = {
        {"mirrored", hv::PixelType::Int2, ramp, 5, 5,
         "3,3,1,1,2,3,4,5,6,7,8,9", "mirrored"},
        {"continued", hv::PixelType::Int2, ramp, 5, 5,
         "3,3,1,1,2,3,4,5,6,7,8,9", "continued"},
        {"cyclic", hv::PixelType::Int2, ramp, 5, 5,
         "3,3,1,1,2,3,4,5,6,7,8,9", "cyclic"},
        {"constant0", hv::PixelType::Int2, ramp, 5, 5,
         "3,3,1,1,2,3,4,5,6,7,8,9", "0"},
        {"k2_continued", hv::PixelType::Int2, ramp, 5, 5,
         "3,3,16,1,2,1,2,4,2,1,2,1", "continued"},
        {"k2_mirrored", hv::PixelType::Int2, ramp, 5, 5,
         "3,3,16,1,2,1,2,4,2,1,2,1", "mirrored"},
        {"sobel", hv::PixelType::Byte, ramp, 5, 5, "sobel", "continued"},
        {"laplace4", hv::PixelType::Byte, ramp, 5, 5, "laplace4",
         "continued"},
        {"lowpas_3_3", hv::PixelType::Byte, ramp, 5, 5, "lowpas_3_3",
         "continued"},
        {"half_pos_int2", hv::PixelType::Int2, one, 3, 3, "1,1,2,1", "0"},
        {"half_neg_int2", hv::PixelType::Int2, none, 3, 3, "1,1,2,1", "0"},
        {"half3_int2", hv::PixelType::Int2, three, 3, 3, "1,1,2,1", "0"},
        {"half_pos_byte", hv::PixelType::Byte, one, 3, 3, "1,1,2,1",
         "0"},
        {"ref_02", hv::PixelType::Int2, ramp, 5, 5,
         "3,3,1,0,0,1,0,0,0,0,0,0", "0"},
    };
    for (const Case& cs : cases)
    {
        const hv::Image img = makeImage(cs.type, cs.w, cs.h, cs.vals);
        const hv::Image got =
            hv::convolImage(img, cs.filter, cs.margin);
        const auto it = golden.find(cs.key);
        bool ok = it != golden.end() && got.type() == cs.type &&
                  got.width() == cs.w && got.height() == cs.h &&
                  it->second.w == cs.w && it->second.h == cs.h &&
                  it->second.vals.size() == size_t(cs.w * cs.h);
        if (ok)
            for (int r = 0; r < cs.h && ok; ++r)
                for (int c = 0; c < cs.w; ++c)
                {
                    double v = 0.0;
                    switch (got.type())
                    {
                    case hv::PixelType::Byte:
                        v = got.rowPtr<unsigned char>(r)[c];
                        break;
                    case hv::PixelType::Int2:
                        v = got.rowPtr<int16_t>(r)[c];
                        break;
                    case hv::PixelType::UInt2:
                        v = got.rowPtr<uint16_t>(r)[c];
                        break;
                    case hv::PixelType::Float:
                        v = got.rowPtr<float>(r)[c];
                        break;
                    default:
                        break;
                    }
                    if (std::fabs(v - it->second.vals[size_t(r) * cs.w + c]) >
                        1e-4)
                    {
                        ok = false;
                        break;
                    }
                }
        ++checks;
        std::printf("%s %s\n", ok ? "PASS" : "FAIL", cs.key);
        if (!ok)
            ++failCount;
    }
    std::printf("convol-image: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
