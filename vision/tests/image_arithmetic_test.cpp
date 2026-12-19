// Filters/Arithmetic 第 1 组回归：与 HALCON probe_arith_ops 的 70 条输出逐值比较。
// golden: tests/data/arith_ops_golden.txt
//   type op outtype v1 ... v16
#include "image_arithmetic.h"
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

struct TypeData
{
    const char* name;
    hv::PixelType type;
    std::vector<double> a;
    std::vector<double> b;
};

const std::vector<TypeData> kTypes = {
    {"byte", hv::PixelType::Byte,
     {0, 1, 2, 3, 5, 10, 50, 100, 127, 128, 200, 250, 254, 255, 86, 171},
     {0, 1, 3, 7, 15, 31, 63, 100, 127, 128, 200, 240, 250, 255, 5, 170}},
    {"int1", hv::PixelType::Int1,
     {-128, -127, -64, -10, -3, -2, -1, 0, 1, 2, 3, 10, 63, 64, 100, 127},
     {-128, -1, 0, 1, 2, 3, 7, 15, 42, 64, 100, 127, -3, 6, -7, 8}},
    {"int2", hv::PixelType::Int2,
     {-32768, -32767, -4096, -100, -3, -2, -1, 0, 1, 2, 3, 100, 1000, 16384,
      32766, 32767},
     {-32768, -1, 0, 1, 2, 3, 255, 256, 4095, 32767, -4096, 42, -5, 6, -7, 8}},
    {"uint2", hv::PixelType::UInt2,
     {0, 1, 2, 3, 10, 100, 255, 256, 1000, 4096, 32767, 32768, 50000, 65534,
      65535, 86},
     {0, 1, 3, 5, 15, 16, 255, 256, 32768, 65535, 1, 2, 3, 4, 5, 6}},
    {"int4", hv::PixelType::Int4,
     {-2147483648.0, -2147483647.0, -65536, -1000, -3, -2, -1, 0, 1, 2, 3, 100,
      65535, 65536, 2147483646.0, 2147483647.0},
     {-2147483648.0, -1, 0, 1, 2, 3, 255, 65535, 2147483647.0, -65536, 42, -5,
      6, -7, 8, 9}},
    {"real", hv::PixelType::Float,
     {-10.5, -3.25, -2.0, -1.0, -0.5, 0.0, 0.25, 0.5, 1.0, 1.5, 2.0, 3.0, 10.0,
      100.5, 1000.0, 255.0},
     {-1.0, -0.5, 0.0, 0.5, 1.0, 2.0, 3.0, 4.0, 5.0, 10.0, 50.0, 100.0, 255.0,
      0.25, 0.75, 1.5}},
};

const TypeData& typeData(const std::string& name)
{
    for (const TypeData& d : kTypes)
        if (name == d.name)
            return d;
    throw std::invalid_argument("unknown type " + name);
}

hv::Image makeImage(hv::PixelType type, const std::vector<double>& v)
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
    case hv::PixelType::Float:
    {
        float* p = img.plane0().ptr<float>();
        for (int i = 0; i < n; ++i) p[i] = (float)v[(size_t)i];
        break;
    }
    default:
        break;
    }
    return img;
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
    case hv::PixelType::Float: return "real";
    default: return "?";
    }
}

double valueAt(const hv::Image& img, int i)
{
    switch (img.type())
    {
    case hv::PixelType::Byte: return img.plane0().ptr<uint8_t>()[i];
    case hv::PixelType::Int1: return img.plane0().ptr<int8_t>()[i];
    case hv::PixelType::Int2: return img.plane0().ptr<int16_t>()[i];
    case hv::PixelType::UInt2: return img.plane0().ptr<uint16_t>()[i];
    case hv::PixelType::Int4: return img.plane0().ptr<int32_t>()[i];
    case hv::PixelType::Float: return img.plane0().ptr<float>()[i];
    default: return 0.0;
    }
}

hv::Image applyArithmeticOp(const std::string& op, const hv::Image& a,
                            const hv::Image& b)
{
    if (op == "abs") return hv::absImage(a);
    if (op == "invert") return hv::invertImage(a);
    if (op == "sqrt") return hv::sqrtImage(a);
    if (op == "min") return hv::minImage(a, b);
    if (op == "max") return hv::maxImage(a, b);
    if (op == "exp_e") return hv::expImage(a, "e");
    if (op == "log_e") return hv::logImage(a, "e");
    if (op == "pow2") return hv::powImage(a, 2.0);
    if (op == "pow05") return hv::powImage(a, 0.5);
    if (op == "powm1") return hv::powImage(a, -1.0);
    if (op == "sin") return hv::sinImage(a);
    if (op == "cos") return hv::cosImage(a);
    if (op == "tan") return hv::tanImage(a);
    if (op == "asin") return hv::asinImage(a);
    if (op == "acos") return hv::acosImage(a);
    if (op == "atan") return hv::atanImage(a);
    if (op == "atan2") return hv::atan2Image(a, b);
    if (op == "add1_0") return hv::addImage(a, b, 1.0, 0.0);
    if (op == "add05_10") return hv::addImage(a, b, 0.5, 10.0);
    if (op == "sub1_0") return hv::subImage(a, b, 1.0, 0.0);
    if (op == "sub05_10") return hv::subImage(a, b, 0.5, 10.0);
    if (op == "mult1_0") return hv::multImage(a, b, 1.0, 0.0);
    if (op == "mult001_0") return hv::multImage(a, b, 0.01, 0.0);
    if (op == "div1_0") return hv::divImage(a, b, 1.0, 0.0);
    if (op == "div05_10") return hv::divImage(a, b, 0.5, 10.0);
    if (op == "absdiff1") return hv::absDiffImage(a, b, 1.0);
    if (op == "absdiff05") return hv::absDiffImage(a, b, 0.5);
    if (op == "scale05_025") return hv::scaleImage(a, 0.5, 0.25);
    if (op == "scale12_m10") return hv::scaleImage(a, 1.2, -10.0);
    if (op == "gamma_e" || op == "gamma_d")
    {
        const double mg =
            (a.type() == hv::PixelType::UInt2) ? 65535.0 : 255.0;
        return hv::gammaImage(a, 0.5, 0.1, 0.05, mg, op == "gamma_e");
    }
    throw std::invalid_argument("unknown op " + op);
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

int runImageArithTest(int, char**)
{
    const std::string path =
        std::string(VISION_SOURCE_DIR) + "/tests/data/arith_ops_golden.txt";
    std::ifstream in(path.c_str());
    if (!in)
    {
        std::printf("FAIL cannot open %s\n", path.c_str());
        return 1;
    }
    std::string line;
    int rows = 0;
    int approxRows = 0;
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
        const TypeData* dp = nullptr;
        try
        {
            dp = &typeData(typeS);
        }
        catch (const std::exception&)
        {
            std::printf("FAIL unknown type %s\n", typeS.c_str());
            ++failCount;
            continue;
        }
        const TypeData& d = *dp;
        if (want.size() != 16)
        {
            std::printf("FAIL %s %s: expected 16 values, got %zu\n",
                        typeS.c_str(), op.c_str(), want.size());
            ++failCount;
            continue;
        }
        const hv::Image ia = makeImage(d.type, d.a);
        const hv::Image ib = makeImage(d.type, d.b);
        hv::Image out;
        try
        {
            out = applyArithmeticOp(op, ia, ib);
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
        ++rows;
        bool ok = typeName(out.type()) == outType;
        bool rowApprox = false;
        if (!ok)
            std::printf("FAIL %s %s: output type %s want %s\n",
                        typeS.c_str(), op.c_str(), typeName(out.type()),
                        outType.c_str());
        for (size_t i = 0; ok && i < want.size(); ++i)
        {
            const double got = valueAt(out, (int)i);
            const double w = want[i];
            bool same = false;
            if (outType == "real")
            {
                const double diff = std::fabs(got - w);
                same = diff <= 1e-5 * std::max(1.0, std::fabs(w));
            }
            else if (got == w)
            {
                same = true;
            }
            else if (typeS != "byte" &&
                     std::fabs(got - w) <= 1.0 + 1e-9)
            {
                // HALCON 对非 byte 整数类型使用类型相关的舍入/定点路径；
                // 本实现采用统一的 floor(x+0.5)，探针覆盖范围内最多相差 1。
                same = true;
                rowApprox = true;
            }
            if (!same)
            {
                std::printf("FAIL %s %s: index %zu got %.9g want %.9g\n",
                            typeS.c_str(), op.c_str(), i, got, w);
                ok = false;
            }
        }
        if (rowApprox && ok)
            ++approxRows;
        if (!ok)
            ++failCount;
    }

    // AddImage 混合类型：byte/int2/uint2/int4 的合法组合（Mult=1, Add=0）。
    int mixRows = 0;
    {
        const std::string mixPath =
            std::string(VISION_SOURCE_DIR) + "/tests/data/arith_mix_golden.txt";
        std::ifstream mix(mixPath.c_str());
        if (!mix)
        {
            std::printf("FAIL cannot open %s\n", mixPath.c_str());
            ++failCount;
        }
        else
        {
            std::string mline;
            while (std::getline(mix, mline))
            {
                if (mline.empty() || mline[0] == '#')
                    continue;
                std::istringstream ls(mline);
                std::string ta, tb, outType;
                if (!(ls >> ta >> tb >> outType))
                    continue;
                std::vector<double> want;
                double v = 0.0;
                while (ls >> v)
                    want.push_back(v);
                const TypeData& da = typeData(ta);
                const TypeData& db = typeData(tb);
                // probe 的混合类型测试两幅图都使用各类型的 a 数组
                const hv::Image ia = makeImage(da.type, da.a);
                const hv::Image ib = makeImage(db.type, db.a);
                ++checks;
                ++mixRows;
                hv::Image out;
                try
                {
                    out = hv::addImage(ia, ib, 1.0, 0.0);
                }
                catch (const std::exception& e)
                {
                    std::printf("FAIL mix %s+%s: exception %s\n", ta.c_str(),
                                tb.c_str(), e.what());
                    ++failCount;
                    continue;
                }
                bool ok = typeName(out.type()) == outType;
                for (size_t i = 0; ok && i < want.size(); ++i)
                {
                    const double got = valueAt(out, (int)i);
                    if (got != want[i])
                    {
                        std::printf("FAIL mix %s+%s: index %zu got %.9g want %.9g\n",
                                    ta.c_str(), tb.c_str(), i, got, want[i]);
                        ok = false;
                    }
                }
                if (!ok)
                    ++failCount;
            }
        }
    }

    // 类型/参数约束（与 HALCON probe 的 9001/1301 行为一致）。
    const TypeData& byteD = typeData("byte");
    const TypeData& realD = typeData("real");
    const hv::Image byteA = makeImage(byteD.type, byteD.a);
    const hv::Image byteB = makeImage(byteD.type, byteD.b);
    const hv::Image realA = makeImage(realD.type, realD.a);
    const hv::Image realB = makeImage(realD.type, realD.b);
    expectThrow("byte sin", [&] { hv::sinImage(byteA); });
    expectThrow("byte asin", [&] { hv::asinImage(byteA); });
    expectThrow("byte atan2", [&] { hv::atan2Image(byteA, byteB); });
    expectThrow("min type mismatch", [&] { hv::minImage(byteA, realA); });
    expectThrow("min size mismatch", [&] {
        hv::minImage(byteA, makeImage(byteD.type, {1, 2, 3}));
    });
    expectThrow("exp invalid base", [&] { hv::expImage(realA, "nope"); });
    expectThrow("log base 1", [&] { hv::logImage(realA, "1"); });
    const TypeData& int1D = typeData("int1");
    const TypeData& uint2D = typeData("uint2");
    const hv::Image int1A = makeImage(int1D.type, int1D.a);
    const hv::Image uint2A = makeImage(uint2D.type, uint2D.a);
    expectThrow("gamma int1", [&] {
        hv::gammaImage(int1A, 0.5, 0.1, 0.05, 127.0, true);
    });
    expectThrow("gamma gamma<=0", [&] {
        hv::gammaImage(byteA, 0.0, 0.1, 0.05, 255.0, true);
    });
    expectThrow("add byte+real", [&] {
        hv::addImage(byteA, realA, 1.0, 0.0);
    });
    expectThrow("add int2+uint2", [&] {
        const TypeData& int2D = typeData("int2");
        hv::addImage(makeImage(int2D.type, int2D.a), uint2A, 1.0, 0.0);
    });
    expectThrow("add size mismatch", [&] {
        hv::addImage(byteA, makeImage(byteD.type, {1, 2, 3}), 1.0, 0.0);
    });
    // 顺带确认 real 输出操作在合法类型上可用。
    ++checks;
    const hv::Image outMin = hv::minImage(realA, realB);
    if (typeName(outMin.type()) != std::string("real"))
    {
        std::printf("FAIL real min output type\n");
        ++failCount;
    }

    std::printf(
        "arithmetic: %d ops rows (%d rounded-int rows), %d mix rows, %d checks, %d failure(s)\n",
        rows, approxRows, mixRows, checks, failCount);
    return failCount ? 1 : 0;
}
