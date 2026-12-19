// Image/Creation/Access/Format 回归（copy/get_size/get_type/gen_image_* /
// change_format/crop_part/get_grayval/set_grayval/region_to_label）。
// 输出与 HALCON 20.11 probe_image_ops/probe_grayval 的 dump 逐像素比较。
#include "image_ops.h"
#include "hv_types.h"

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

struct Dump
{
    int width = 0;
    int height = 0;
    std::string type;
    std::vector<double> values;
};

bool readDump(const std::string& path, Dump& d)
{
    std::ifstream in(path.c_str());
    if (!in)
        return false;
    if (!(in >> d.width >> d.height >> d.type))
        return false;
    d.values.clear();
    double v = 0.0;
    while (in >> v)
        d.values.push_back(v);
    return true;
}

bool parseType(const std::string& s, hv::PixelType& t)
{
    if (s == "byte") { t = hv::PixelType::Byte; return true; }
    if (s == "int1") { t = hv::PixelType::Int1; return true; }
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

hv::Image makeSource()
{
    hv::Image img = hv::Image::create(hv::PixelType::Byte, 8, 8, true);
    uint8_t* p = img.plane0().ptr<uint8_t>();
    for (int y = 0; y < 8; ++y)
        for (int x = 0; x < 8; ++x)
            p[y * 8 + x] = (uint8_t)(10 + 3 * x + 5 * y);
    return img;
}

int failCount = 0;
int checks = 0;

bool compareDump(const hv::Image& img, const std::string& file, int tol = 0)
{
    ++checks;
    Dump d;
    const std::string path = std::string(VISION_SOURCE_DIR) + "/tests/data/" + file;
    if (!readDump(path, d))
    {
        std::printf("FAIL cannot read %s\n", path.c_str());
        ++failCount;
        return false;
    }
    if (img.width() != d.width || img.height() != d.height)
    {
        std::printf("FAIL %s: size %dx%d want %dx%d\n", file.c_str(),
                    img.width(), img.height(), d.width, d.height);
        ++failCount;
        return false;
    }
    if (typeName(img.type()) != d.type)
    {
        std::printf("FAIL %s: type %s want %s\n", file.c_str(),
                    typeName(img.type()), d.type.c_str());
        ++failCount;
        return false;
    }
    if (d.values.size() != size_t(d.width) * d.height)
    {
        std::printf("FAIL %s: dump value count\n", file.c_str());
        ++failCount;
        return false;
    }
    for (size_t i = 0; i < d.values.size(); ++i)
    {
        const double got = valueAt(img, (int)i);
        if (std::fabs(got - d.values[i]) > double(tol))
        {
            std::printf("FAIL %s: index %zu got %.9g want %.9g\n", file.c_str(),
                        i, got, d.values[i]);
            ++failCount;
            return false;
        }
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

int runImageAccessTest(int, char**)
{
    const hv::Image src = makeSource();

    // copy_image
    {
        ++checks;
        const hv::Image c = hv::copyImage(src);
        if (c.type() != src.type() || c.width() != src.width() ||
            c.height() != src.height())
        {
            std::printf("FAIL copy_image metadata\n");
            ++failCount;
        }
        else
        {
            for (int i = 0; i < 64; ++i)
                if (valueAt(c, i) != valueAt(src, i))
                {
                    std::printf("FAIL copy_image pixel %d\n", i);
                    ++failCount;
                    break;
                }
        }
    }

    // get_image_size / get_image_type
    ++checks;
    if (src.width() != 8 || src.height() != 8 ||
        std::string(hv::imageTypeString(src)) != "byte")
    {
        std::printf("FAIL get_image_size/type\n");
        ++failCount;
    }
    ++checks;
    {
        const hv::Image f = hv::genImageConst(hv::PixelType::Float, 2, 2);
        if (std::string(hv::imageTypeString(f)) != "real")
        {
            std::printf("FAIL get_image_type real\n");
            ++failCount;
        }
    }

    // gen_image_const
    for (hv::PixelType t : {hv::PixelType::Byte, hv::PixelType::Int1,
                            hv::PixelType::Int2, hv::PixelType::UInt2,
                            hv::PixelType::Int4, hv::PixelType::Float})
    {
        ++checks;
        const hv::Image img = hv::genImageConst(t, 4, 3);
        if (img.type() != t || img.width() != 4 || img.height() != 3)
        {
            std::printf("FAIL gen_image_const metadata %s\n", typeName(t));
            ++failCount;
            continue;
        }
        for (int i = 0; i < 12; ++i)
            if (valueAt(img, i) != 0.0)
            {
                std::printf("FAIL gen_image_const nonzero %s\n", typeName(t));
                ++failCount;
                break;
            }
    }

    // gen_image_proto
    for (double g : {100.7, -5.0, 300.0, 0.5, 255.5})
    {
        ++checks;
        const hv::Image p = hv::genImageProto(src, g);
        const double exp = g == 100.7 ? 101.0 : g == 0.5 ? 1.0 : g == 255.5
                                                                    ? 255.0
                                                                    : (g < 0 ? 0.0 : 255.0);
        if (p.type() != hv::PixelType::Byte)
        {
            std::printf("FAIL gen_image_proto type\n");
            ++failCount;
            continue;
        }
        for (int i = 0; i < 64; ++i)
            if (valueAt(p, i) != exp)
            {
                std::printf("FAIL gen_image_proto %g -> %.9g\n", g, valueAt(p, i));
                ++failCount;
                break;
            }
    }

    // gen_image_gray_ramp（探针值来自 probe_image_ops；允许 1 灰度舍入差）
    compareDump(hv::genImageGrayRamp(1.0, 2.0, 10.0, 3, 4, 8, 8),
                "halcon_ramp_byte.txt", 0);
    compareDump(hv::genImageGrayRamp(0.5, 1.3, 10.2, 2, 3, 8, 8),
                "halcon_ramp_frac.txt", 1);

    // change_format
    compareDump(hv::changeFormat(src, 5, 12), "halcon_change_5x12.txt");
    compareDump(hv::changeFormat(src, 12, 5), "halcon_change_12x5.txt");

    // crop_part
    compareDump(hv::cropPart(src, 3, 2, 4, 4), "halcon_crop_3_2_4x4.txt");
    compareDump(hv::cropPart(src, 2, 3, 6, 6), "halcon_crop_2_3_6x6.txt");
    compareDump(hv::cropPart(src, 0, 0, 10, 10), "halcon_crop_0_0_10x10.txt");

    // get_grayval / set_grayval
    ++checks;
    {
        const std::vector<double> g =
            hv::getGrayval(src, {0, 3}, {1, 4});
        if (g.size() != 2 || g[0] != 13.0 || g[1] != 37.0)
        {
            std::printf("FAIL get_grayval values\n");
            ++failCount;
        }
    }
    compareDump(hv::setGrayval(src, {2, 5}, {3, 1}, {200.7, -7.0}),
                "halcon_setgrayval.txt");

    // set_grayval 的截断 + 按位宽回绕（probe_grayval 逐值确认）
    {
        const struct
        {
            hv::PixelType type;
            double in;
            double want;
        } cases[] = {
            {hv::PixelType::Byte, 0.4, 0}, {hv::PixelType::Byte, 1.5, 1},
            {hv::PixelType::Byte, 100.7, 100}, {hv::PixelType::Byte, -7.0, 249},
            {hv::PixelType::Byte, 300.0, 44},
            {hv::PixelType::UInt2, -7.0, 65529},
            {hv::PixelType::UInt2, 70000.0, 4464},
            {hv::PixelType::Int2, 70000.0, 4464},
            {hv::PixelType::Int2, -7.0, -7}};
        for (const auto& c : cases)
        {
            ++checks;
            hv::Image one = hv::genImageConst(c.type, 1, 1);
            hv::Image out = hv::setGrayval(one, {0}, {0}, {c.in});
            const double got = hv::getGrayval(out, {0}, {0})[0];
            if (got != c.want)
            {
                std::printf("FAIL set_grayval wrap %g -> %.9g want %.9g\n",
                            c.in, got, c.want);
                ++failCount;
            }
        }
    }

    // region_to_label
    compareDump(hv::regionToLabel({hv::Region::rectangle(1, 1, 3, 4)},
                                  hv::PixelType::Byte, 8, 8),
                "halcon_region_label_byte.txt");
    {
        ++checks;
        hv::Image lbl2 = hv::regionToLabel({hv::Region::rectangle(1, 1, 3, 4)},
                                           hv::PixelType::Int2, 8, 8);
        hv::Image lbl4 = hv::regionToLabel({hv::Region::rectangle(1, 1, 3, 4)},
                                           hv::PixelType::Int4, 8, 8);
        if (lbl2.type() != hv::PixelType::Int2 ||
            lbl4.type() != hv::PixelType::Int4)
        {
            std::printf("FAIL region_to_label type\n");
            ++failCount;
        }
        else
        {
            for (int y = 0; y < 8; ++y)
                for (int x = 0; x < 8; ++x)
                {
                    const bool in = y >= 1 && y <= 3 && x >= 1 && x <= 4;
                    if (valueAt(lbl2, y * 8 + x) != (in ? 1.0 : 0.0) ||
                        valueAt(lbl4, y * 8 + x) != (in ? 1.0 : 0.0))
                    {
                        std::printf("FAIL region_to_label pixel (%d,%d)\n", y, x);
                        ++failCount;
                        y = 8;
                        break;
                    }
                }
        }
    }
    {
        ++checks;
        hv::Image lbl = hv::regionToLabel(
            {hv::Region::rectangle(0, 0, 2, 2),
             hv::Region::rectangle(1, 1, 3, 3)},
            hv::PixelType::Int2, 8, 8);
        if (valueAt(lbl, 0) != 1.0 || valueAt(lbl, 8 + 1) != 2.0 ||
            valueAt(lbl, 3 * 8 + 3) != 2.0 || valueAt(lbl, 3) != 0.0)
        {
            std::printf("FAIL region_to_label overlap/order\n");
            ++failCount;
        }
    }

    // validation errors
    expectThrow("gen_image_const invalid", [] {
        hv::genImageConst(hv::PixelType::Byte, 0, 4);
    });
    expectThrow("crop_part bad origin", [&] {
        hv::cropPart(src, 8, 0, 2, 2);
    });
    expectThrow("crop_part bad size", [&] {
        hv::cropPart(src, 0, 0, 0, 2);
    });
    expectThrow("change_format bad size", [&] {
        hv::changeFormat(src, 0, 2);
    });
    expectThrow("get_grayval mismatch", [&] {
        hv::getGrayval(src, {0, 1}, {0});
    });
    expectThrow("get_grayval outside", [&] {
        hv::getGrayval(src, {8}, {0});
    });
    expectThrow("set_grayval mismatch", [&] {
        hv::setGrayval(src, {0}, {0}, {1.0, 2.0});
    });
    expectThrow("region_to_label type", [&] {
        hv::regionToLabel({hv::Region::rectangle(0, 0, 1, 1)},
                          hv::PixelType::Float, 8, 8);
    });

    std::printf("image-ops: %d checks, %d failure(s)\n", checks, failCount);
    return failCount ? 1 : 0;
}
