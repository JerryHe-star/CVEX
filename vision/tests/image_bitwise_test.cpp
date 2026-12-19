// Filters/Bit 算子回归：与 HALCON 20.11 probe_bit_ops 生成的 golden 逐位比较。
// golden: tests/data/bit_ops_golden.txt（type op fnv1a64）。
#include "image_bitwise.h"
#include "hv_types.h"

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <functional>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>

#ifndef VISION_SOURCE_DIR
#define VISION_SOURCE_DIR "."
#endif

namespace {

uint64_t fnv1a(const uint8_t* data, size_t n)
{
    uint64_t h = 1469598103934665603ULL;
    for (size_t i = 0; i < n; ++i)
    {
        h ^= data[i];
        h *= 1099511628211ULL;
    }
    return h;
}

const char* typeName(hv::PixelType t)
{
    switch (t)
    {
    case hv::PixelType::Byte: return "byte";
    case hv::PixelType::Int1: return "int1";
    case hv::PixelType::Int2: return "int2";
    case hv::PixelType::UInt2: return "uint2";
    case hv::PixelType::Int4: return "int4";
    default: return "?";
    }
}

bool parseType(const std::string& s, hv::PixelType& t)
{
    if (s == "byte") { t = hv::PixelType::Byte; return true; }
    if (s == "int1") { t = hv::PixelType::Int1; return true; }
    if (s == "int2") { t = hv::PixelType::Int2; return true; }
    if (s == "uint2") { t = hv::PixelType::UInt2; return true; }
    if (s == "int4") { t = hv::PixelType::Int4; return true; }
    return false;
}

bool inputsFor(const std::string& name, std::vector<long long>& a,
               std::vector<long long>& b)
{
    using V = std::vector<long long>;
    if (name == "byte")
    {
        a = V{0, 1, 2, 7, 8, 15, 16, 63, 64, 127, 128, 129, 200, 254, 255, 85};
        b = V{0, 1, 3, 5, 15, 16, 85, 170, 240, 255, 1, 2, 3, 4, 5, 6};
    }
    else if (name == "int1")
    {
        a = V{-128, -127, -64, -2, -1, 0, 1, 2, 63, 64, 126, 127, -3, 3, 100,
              -100};
        b = V{-128, -1, 0, 1, 2, 3, 7, 15, 64, 127, -64, 42, -5, 6, -7, 8};
    }
    else if (name == "int2")
    {
        a = V{-32768, -32767, -4096, -2, -1, 0, 1, 2, 1000, 16384, 32766,
              32767, -3, 3, -12345, 12345};
        b = V{-32768, -1, 0, 1, 2, 3, 255, 256, 4095, 32767, -4096, 42, -5, 6,
              -7, 8};
    }
    else if (name == "uint2")
    {
        a = V{0, 1, 2, 255, 256, 4095, 4096, 32767, 32768, 65534, 65535, 3, 4,
              5, 6, 7};
        b = V{0, 1, 3, 5, 15, 16, 255, 256, 32768, 65535, 1, 2, 3, 4, 5, 6};
    }
    else if (name == "int4")
    {
        a = V{-2147483647LL - 1, -2147483647LL, -65536, -2, -1, 0, 1, 2, 65535,
              65536, 2147483646LL, 2147483647LL, -3, 3, -12345678LL, 12345678LL};
        b = V{-2147483647LL - 1, -1, 0, 1, 2, 3, 255, 65535, 2147483647LL,
              -65536, 42, -5, 6, -7, 8, 9};
    }
    else
        return false;
    return a.size() == b.size();
}

hv::Image makeImage(hv::PixelType type, const std::vector<long long>& v)
{
    const int n = (int)v.size();
    hv::Image img = hv::Image::create(type, n, 1, true);
    switch (type)
    {
    case hv::PixelType::Byte:
    {
        uint8_t* p = img.plane0().ptr<uint8_t>();
        for (int i = 0; i < n; ++i) p[i] = (uint8_t)v[(size_t)i];
        break;
    }
    case hv::PixelType::Int1:
    {
        int8_t* p = img.plane0().ptr<int8_t>();
        for (int i = 0; i < n; ++i) p[i] = (int8_t)v[(size_t)i];
        break;
    }
    case hv::PixelType::Int2:
    {
        int16_t* p = img.plane0().ptr<int16_t>();
        for (int i = 0; i < n; ++i) p[i] = (int16_t)v[(size_t)i];
        break;
    }
    case hv::PixelType::UInt2:
    {
        uint16_t* p = img.plane0().ptr<uint16_t>();
        for (int i = 0; i < n; ++i) p[i] = (uint16_t)v[(size_t)i];
        break;
    }
    case hv::PixelType::Int4:
    {
        int32_t* p = img.plane0().ptr<int32_t>();
        for (int i = 0; i < n; ++i) p[i] = (int32_t)v[(size_t)i];
        break;
    }
    default:
        break;
    }
    return img;
}

uint64_t hashImage(const hv::Image& img)
{
    const cv::Mat& m = img.plane0();
    return fnv1a(m.data, size_t(m.total()) * m.elemSize());
}

bool parseOp(const std::string& op, std::string& kind, int& arg)
{
    arg = 0;
    if (op == "and" || op == "or" || op == "xor" || op == "not")
    {
        kind = op;
        return true;
    }
    for (const char* p : {"lshift", "rshift", "mask", "slice"})
    {
        const std::string pref(p);
        if (op.compare(0, pref.size(), pref) == 0)
        {
            kind = pref;
            try
            {
                arg = std::stoi(op.substr(pref.size()));
            }
            catch (...)
            {
                return false;
            }
            return true;
        }
    }
    return false;
}

int failCount = 0;
int checks = 0;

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

int runImageBitwiseTest(int, char**)
{
    const std::string path =
        std::string(VISION_SOURCE_DIR) + "/tests/data/bit_ops_golden.txt";
    std::ifstream in(path.c_str());
    if (!in)
    {
        std::printf("FAIL cannot open %s\n", path.c_str());
        return 1;
    }
    std::string line;
    int golden = 0;
    while (std::getline(in, line))
    {
        if (line.empty() || line[0] == '#')
            continue;
        std::istringstream ls(line);
        std::string typeNameS, op;
        std::string wantHex;
        if (!(ls >> typeNameS >> op >> wantHex))
            continue;
        hv::PixelType type;
        if (!parseType(typeNameS, type))
        {
            std::printf("FAIL unknown golden type %s\n", typeNameS.c_str());
            ++failCount;
            continue;
        }
        std::vector<long long> a, b;
        if (!inputsFor(typeNameS, a, b))
        {
            std::printf("FAIL no inputs for %s\n", typeNameS.c_str());
            ++failCount;
            continue;
        }
        std::string kind;
        int arg = 0;
        if (!parseOp(op, kind, arg))
        {
            std::printf("FAIL unknown op %s\n", op.c_str());
            ++failCount;
            continue;
        }
        const hv::Image ia = makeImage(type, a);
        const hv::Image ib = makeImage(type, b);
        hv::Image out;
        try
        {
            if (kind == "and") out = hv::bitAnd(ia, ib);
            else if (kind == "or") out = hv::bitOr(ia, ib);
            else if (kind == "xor") out = hv::bitXor(ia, ib);
            else if (kind == "not") out = hv::bitNot(ia);
            else if (kind == "lshift") out = hv::bitLShift(ia, arg);
            else if (kind == "rshift") out = hv::bitRShift(ia, arg);
            else if (kind == "mask") out = hv::bitMask(ia, arg);
            else if (kind == "slice") out = hv::bitSlice(ia, arg);
        }
        catch (const std::exception& e)
        {
            std::printf("FAIL %s %s: unexpected exception %s\n",
                        typeNameS.c_str(), op.c_str(), e.what());
            ++failCount;
            ++checks;
            continue;
        }
        ++checks;
        ++golden;
        std::ostringstream hs;
        hs << std::hex << std::setw(16) << std::setfill('0') << hashImage(out);
        const bool typeOk = typeName(out.type()) == typeNameS;
        if (!typeOk || hs.str() != wantHex)
        {
            std::printf("FAIL %s %s: type=%s hash=%s want=%s\n",
                        typeNameS.c_str(), op.c_str(), typeName(out.type()),
                        hs.str().c_str(), wantHex.c_str());
            ++failCount;
        }
    }

    // 参数/类型边界与 HALCON probe 的 1301 错误行为一致。
    hv::PixelType bt = hv::PixelType::Byte;
    std::vector<long long> ba, bb;
    inputsFor("byte", ba, bb);
    const hv::Image byteA = makeImage(bt, ba);
    const hv::Image byteB = makeImage(bt, bb);
    expectThrow("shift == bits", [&] { hv::bitLShift(byteA, 8); });
    expectThrow("negative shift", [&] { hv::bitRShift(byteA, -1); });
    expectThrow("slice 0", [&] { hv::bitSlice(byteA, 0); });
    expectThrow("slice bits+1", [&] { hv::bitSlice(byteA, 9); });
    expectThrow("mismatched type", [&] {
        std::vector<long long> ta, tb;
        inputsFor("int1", ta, tb);
        hv::bitAnd(byteA, makeImage(hv::PixelType::Int1, ta));
    });
    expectThrow("mismatched size", [&] {
        hv::bitOr(byteA, makeImage(bt, {1, 2, 3}));
    });
    expectThrow("unsupported float", [&] {
        hv::Image f = hv::Image::create(hv::PixelType::Float, 2, 2, true);
        hv::bitNot(f);
    });

    std::printf("bitwise: %d checks, %d golden, %d failure(s)\n", checks,
                golden, failCount);
    return failCount ? 1 : 0;
}
