// HALCON 20.11 prewitt_dir / highpass_image（byte+uint2）回归。
#include "hv_types.h"
#include "fixed_edge_filters.h"
#include "image_stat_filters.h"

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

bool parseType(const std::string& s, hv::PixelType& t)
{
    if (s == "byte") t = hv::PixelType::Byte;
    else if (s == "int2") t = hv::PixelType::Int2;
    else if (s == "uint2") t = hv::PixelType::UInt2;
    else if (s == "direction") t = hv::PixelType::Direction;
    else if (s == "real") t = hv::PixelType::Float;
    else return false;
    return true;
}

hv::Image makeImage(hv::PixelType type, const std::vector<double>& base)
{
    hv::Image img = hv::Image::create(type, 8, 8, false);
    for (int r = 0; r < 8; ++r)
        for (int c = 0; c < 8; ++c)
        {
            const double v = base[size_t(r * 8 + c)];
            if (type == hv::PixelType::Byte)
                img.rowPtr<uint8_t>(r)[c] = uint8_t(v);
            else if (type == hv::PixelType::Int2)
                img.rowPtr<int16_t>(r)[c] = int16_t(v);
            else if (type == hv::PixelType::UInt2)
                img.rowPtr<uint16_t>(r)[c] = uint16_t(v);
            else if (type == hv::PixelType::Direction)
                img.rowPtr<uint8_t>(r)[c] = uint8_t(v);
        }
    return img;
}

double pixelValue(const hv::Image& img, int r, int c)
{
    switch (img.type())
    {
    case hv::PixelType::Byte:
    case hv::PixelType::Direction:
        return double(img.rowPtr<uint8_t>(r)[c]);
    case hv::PixelType::Int2:
        return double(img.rowPtr<int16_t>(r)[c]);
    case hv::PixelType::UInt2:
        return double(img.rowPtr<uint16_t>(r)[c]);
    default:
        return 0.0;
    }
}

void check64(const std::string& label, const hv::Image& img,
             const std::vector<double>& want)
{
    ++checks;
    bool ok = want.size() == 64;
    if (ok)
        for (int r = 0; r < 8; ++r)
            for (int c = 0; c < 8; ++c)
                if (pixelValue(img, r, c) != want[size_t(r * 8 + c)])
                {
                    ok = false;
                    break;
                }
    if (!ok)
    {
        std::printf("FAIL %s\n", label.c_str());
        ++failCount;
    }
}

} // namespace

int runEdgeDirectionTest(int, char**)
{
    std::vector<double> base(64);
    for (int y = 0; y < 8; ++y)
        for (int x = 0; x < 8; ++x)
            base[size_t(y * 8 + x)] = 10 + 3 * x + 5 * y;
    base[3 * 8 + 3] = 250;
    base[6 * 8 + 0] = 0;
    base[1 * 8 + 7] = 255;

    {
        std::ifstream in((std::string(VISION_SOURCE_DIR) +
                          "/tests/data/halcon_prewitt_dir_golden.txt").c_str());
        if (!in)
        {
            std::printf("FAIL cannot open prewitt_dir golden\n");
            return 1;
        }
        std::string line;
        while (std::getline(in, line))
        {
            if (line.empty() || line[0] == '#')
                continue;
            std::istringstream ls(line);
            std::string typeS, kind, outType;
            if (!(ls >> typeS >> kind >> outType))
                continue;
            std::vector<double> want;
            double v = 0.0;
            while (ls >> v)
                want.push_back(v);
            hv::PixelType type;
            if (!parseType(typeS, type))
                continue;
            const hv::Image img = makeImage(type, base);
            const hv::PrewittDirResult r = hv::prewittDir(img);
            check64(typeS + " prewitt_dir " + kind,
                    kind == "amp" ? r.amplitude : r.direction, want);
        }
    }
    {
        std::ifstream in((std::string(VISION_SOURCE_DIR) +
                          "/tests/data/halcon_highpass_golden.txt").c_str());
        if (!in)
        {
            std::printf("FAIL cannot open highpass golden\n");
            return 1;
        }
        std::string line;
        while (std::getline(in, line))
        {
            if (line.empty() || line[0] == '#')
                continue;
            std::istringstream ls(line);
            std::string typeS;
            if (!(ls >> typeS))
                continue;
            std::vector<double> want;
            double v = 0.0;
            while (ls >> v)
                want.push_back(v);
            hv::PixelType type;
            if (!parseType(typeS, type))
                continue;
            const hv::Image img = makeImage(type, base);
            check64(typeS + " highpass", hv::highpassImage(img, 5, 5), want);
        }
    }

    std::printf("edge-direction: %d checks, %d failure(s)\n", checks,
                failCount);
    return failCount ? 1 : 0;
}
