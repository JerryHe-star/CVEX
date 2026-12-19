// Filters/Enhancement + 固定核边缘回归：
//   tests/data/enhance_ops_golden.txt (28 条, 64 值/条)
//   tests/data/edge_ops_golden.txt    (15 条, 64 值/条)
#include "image_enhancement.h"
#include "fixed_edge_filters.h"
#include "hv_types.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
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

const std::vector<double> kEnhanceBase = {
    20, 27, 34, 41, 48, 250, 250, 250,
    31, 38, 45, 52, 59, 250, 250, 250,
    42, 49, 56, 63, 70, 250, 250, 250,
    53, 60, 67, 74, 81, 88, 95, 102,
    64, 71, 78, 85, 92, 99, 106, 113,
    75, 82, 89, 96, 103, 110, 117, 124,
    86, 93, 100, 107, 114, 121, 128, 135,
    3, 104, 111, 118, 125, 132, 139, 255};

const std::vector<double> kEdgeBase = {
    10, 13, 16, 19, 22, 25, 28, 31,
    15, 18, 21, 24, 27, 30, 33, 255,
    20, 23, 26, 29, 32, 35, 38, 41,
    25, 28, 31, 250, 37, 40, 43, 46,
    30, 33, 36, 39, 42, 45, 48, 51,
    35, 38, 41, 44, 47, 50, 53, 56,
    0, 43, 46, 49, 52, 55, 58, 61,
    45, 48, 51, 54, 57, 60, 63, 66};

bool parseType(const std::string& s, hv::PixelType& t)
{
    if (s == "byte") { t = hv::PixelType::Byte; return true; }
    if (s == "int2") { t = hv::PixelType::Int2; return true; }
    if (s == "uint2") { t = hv::PixelType::UInt2; return true; }
    if (s == "int4") { t = hv::PixelType::Int4; return true; }
    if (s == "real") { t = hv::PixelType::Float; return true; }
    return false;
}

const char* typeName(hv::PixelType t)
{
    switch (t)
    {
    case hv::PixelType::Byte: return "byte";
    case hv::PixelType::Int2: return "int2";
    case hv::PixelType::UInt2: return "uint2";
    case hv::PixelType::Int4: return "int4";
    case hv::PixelType::Float: return "real";
    default: return "?";
    }
}

hv::Image makeImage(hv::PixelType type, const std::vector<double>& v)
{
    const int w = 8, h = 8;
    hv::Image img = hv::Image::create(type, w, h, true);
    switch (type)
    {
    case hv::PixelType::Byte:
    {
        uint8_t* p = img.plane0().ptr<uint8_t>();
        for (size_t i = 0; i < v.size(); ++i) p[i] = (uint8_t)v[i];
        break;
    }
    case hv::PixelType::Int2:
    {
        int16_t* p = img.plane0().ptr<int16_t>();
        for (size_t i = 0; i < v.size(); ++i) p[i] = (int16_t)v[i];
        break;
    }
    case hv::PixelType::UInt2:
    {
        uint16_t* p = img.plane0().ptr<uint16_t>();
        for (size_t i = 0; i < v.size(); ++i) p[i] = (uint16_t)v[i];
        break;
    }
    case hv::PixelType::Int4:
    {
        int32_t* p = img.plane0().ptr<int32_t>();
        for (size_t i = 0; i < v.size(); ++i) p[i] = (int32_t)v[i];
        break;
    }
    case hv::PixelType::Float:
    {
        float* p = img.plane0().ptr<float>();
        for (size_t i = 0; i < v.size(); ++i) p[i] = (float)v[i];
        break;
    }
    default:
        break;
    }
    return img;
}

double valueAt(const hv::Image& img, int i)
{
    switch (img.type())
    {
    case hv::PixelType::Byte: return img.plane0().ptr<uint8_t>()[i];
    case hv::PixelType::Int2: return img.plane0().ptr<int16_t>()[i];
    case hv::PixelType::UInt2: return img.plane0().ptr<uint16_t>()[i];
    case hv::PixelType::Int4: return img.plane0().ptr<int32_t>()[i];
    case hv::PixelType::Float: return img.plane0().ptr<float>()[i];
    default: return 0.0;
    }
}

hv::Image applyEnhanceOp(const std::string& op, const hv::Image& a)
{
    if (op == "scale_image_max") return hv::scaleImageMax(a);
    if (op == "equ_histo_image") return hv::equHistoImage(a);
    if (op == "emphasize") return hv::emphasizeImage(a, 3, 3, 1.5);
    if (op == "illuminate") return hv::illuminateImage(a, 3, 3, 0.55);
    if (op == "mirror_row") return hv::mirrorImage(a, "row");
    if (op == "mirror_column") return hv::mirrorImage(a, "column");
    if (op == "mirror_diagonal") return hv::mirrorImage(a, "diagonal");
    throw std::invalid_argument("unknown enhance op " + op);
}

hv::Image applyEdgeOp(const std::string& op, const hv::Image& a)
{
    if (op == "prewitt_amp") return hv::prewittAmp(a);
    if (op == "kirsch_amp") return hv::kirschAmp(a);
    if (op == "roberts_max") return hv::roberts(a, "roberts_max");
    if (op == "gradient_max") return hv::roberts(a, "gradient_max");
    if (op == "gradient_sum") return hv::roberts(a, "gradient_sum");
    throw std::invalid_argument("unknown edge op " + op);
}

int failCount = 0;
int checks = 0;
int rows = 0;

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

// approximate=true：允许整数输出最多 ±1（HALCON 非 byte 整数定点的已知差异）。
bool compareGoldenFile(const std::string& path,
                       const std::vector<double>& base,
                       bool isEnhance)
{
    std::ifstream in(path.c_str());
    if (!in)
    {
        std::printf("FAIL cannot open %s\n", path.c_str());
        return false;
    }
    std::string line;
    int localRows = 0;
    while (std::getline(in, line))
    {
        if (line.empty() || line[0] == '#')
            continue;
        std::istringstream ls(line);
        std::string typeS, op, outType;
        if (!(ls >> typeS >> op >> outType))
            continue;
        std::vector<double> want;
        double v = 0.0;
        while (ls >> v)
            want.push_back(v);
        hv::PixelType type;
        if (!parseType(typeS, type))
        {
            std::printf("FAIL unknown type %s\n", typeS.c_str());
            ++failCount;
            continue;
        }
        if (want.size() != 64)
        {
            std::printf("FAIL %s %s: expected 64 values, got %zu\n",
                        typeS.c_str(), op.c_str(), want.size());
            ++failCount;
            continue;
        }
        const hv::Image ia = makeImage(type, base);
        hv::Image out;
        try
        {
            out = isEnhance ? applyEnhanceOp(op, ia) : applyEdgeOp(op, ia);
        }
        catch (const std::exception& e)
        {
            std::printf("FAIL %s %s: unexpected exception %s\n",
                        typeS.c_str(), op.c_str(), e.what());
            ++failCount;
            ++checks;
            continue;
        }
        ++checks;
        ++localRows;
        ++rows;
        bool ok = typeName(out.type()) == outType;
        if (!ok)
            std::printf("FAIL %s %s: output type %s want %s\n",
                        typeS.c_str(), op.c_str(), typeName(out.type()),
                        outType.c_str());
        const bool allowApprox =
            isEnhance && (op == "illuminate" || op == "scale_image_max");
        for (size_t i = 0; ok && i < want.size(); ++i)
        {
            const double got = valueAt(out, (int)i);
            const double w = want[i];
            bool same = got == w;
            if (!same && allowApprox)
            {
                if (op == "scale_image_max" && typeS == "real")
                    same = false;
                else
                    same = std::fabs(got - w) <= 1.0 + 1e-9;
            }
            if (!same)
            {
                std::printf("FAIL %s %s: index %zu got %.9g want %.9g\n",
                            typeS.c_str(), op.c_str(), i, got, w);
                ok = false;
            }
        }
        if (!ok)
            ++failCount;
    }
    return localRows > 0;
}

} // namespace

int runImageEnhanceTest(int, char**)
{
    const std::string dir = std::string(VISION_SOURCE_DIR) + "/tests/data/";
    compareGoldenFile(dir + "enhance_ops_golden.txt", kEnhanceBase, true);
    compareGoldenFile(dir + "edge_ops_golden.txt", kEdgeBase, false);

    // 类型约束。
    const std::vector<double> d = kEnhanceBase;
    const hv::Image byteA = makeImage(hv::PixelType::Byte, d);
    const hv::Image int2A = makeImage(hv::PixelType::Int2, d);
    const hv::Image uint2A = makeImage(hv::PixelType::UInt2, d);
    const hv::Image int4A = makeImage(hv::PixelType::Int4, d);
    const hv::Image realA = makeImage(hv::PixelType::Float, d);
    hv::Image int1A = hv::Image::create(hv::PixelType::Int1, 8, 8, true);
    expectThrow("scale_image_max int1", [&] { hv::scaleImageMax(int1A); });
    expectThrow("equ_histo_image int2", [&] { hv::equHistoImage(int2A); });
    expectThrow("equ_histo_image real", [&] { hv::equHistoImage(realA); });
    expectThrow("emphasize real", [&] { hv::emphasizeImage(realA); });
    expectThrow("illuminate real", [&] { hv::illuminateImage(realA); });
    expectThrow("mirror int1", [&] { hv::mirrorImage(int1A); });
    expectThrow("mirror bad mode", [&] { hv::mirrorImage(byteA, "foo"); });
    expectThrow("prewitt real", [&] { hv::prewittAmp(realA); });
    expectThrow("kirsch int4", [&] { hv::kirschAmp(int4A); });
    expectThrow("roberts real", [&] { hv::roberts(realA, "roberts_max"); });
    expectThrow("roberts bad filter", [&] {
        hv::roberts(byteA, "bad");
    });
    expectThrow("emphasize bad mask", [&] {
        hv::emphasizeImage(byteA, 0, 3, 1.0);
    });

    // scale_image_max 常量图 -> 128。
    {
        ++checks;
        const hv::Image c = hv::Image::create(hv::PixelType::Byte, 4, 4, true);
        const hv::Image o = hv::scaleImageMax(c);
        if (typeName(o.type()) != std::string("byte") ||
            o.plane0().ptr<uint8_t>()[0] != 128)
        {
            std::printf("FAIL scale_image_max constant\n");
            ++failCount;
        }
    }
    // mirror_image diagonal（非方阵）应转置。
    {
        ++checks;
        hv::Image img = hv::Image::create(hv::PixelType::Byte, 3, 2, true);
        uint8_t* p = img.plane0().ptr<uint8_t>();
        for (int i = 0; i < 6; ++i) p[i] = (uint8_t)(i + 1);
        const hv::Image t = hv::mirrorImage(img, "diagonal");
        bool ok = t.width() == 2 && t.height() == 3;
        if (ok)
        {
            const uint8_t* q = t.plane0().ptr<uint8_t>();
            for (int y = 0; y < 3 && ok; ++y)
                for (int x = 0; x < 2; ++x)
                    if (q[y * 2 + x] != p[x * 3 + y]) ok = false;
        }
        if (!ok)
        {
            std::printf("FAIL mirror diagonal non-square\n");
            ++failCount;
        }
    }

    std::printf("filter-extra: %d golden rows, %d checks, %d failure(s)\n",
                rows, checks, failCount);
    return failCount ? 1 : 0;
}
