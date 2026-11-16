// fill_up / fill_up_shape / boundary / skeleton / 集合算子 / threshold 的
// HALCON 20.11 golden 回归（数据由 rea/_work/rt_probe/region_ops2_probe.cpp
// 生成）。
#include "boundary.h"
#include "fill_up.h"
#include "region_ops.h"
#include "region_primitives.h"
#include "skeleton.h"
#include "threshold.h"

#include <opencv2/core.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

namespace {

constexpr int kExpectedShapes = 300;

struct ShapeRun
{
    int row, cb, ce;
};

uint64_t hashRegion(const hv::Region& r)
{
    uint64_t h = 1469598103934665603ull;
    for (const hv::Run& run : r.runs())
    {
        const int32_t v[3] = {run.row, run.cb, run.ce};
        for (int j = 0; j < 3; ++j)
        {
            h ^= uint32_t(v[j]);
            h *= 1099511628211ull;
        }
    }
    return h;
}

struct ImageCase
{
    std::string type;
    int w = 0, h = 0, channels = 1;
    std::vector<double> px;
};

hv::Image buildImage(const ImageCase& ic, bool* ok)
{
    *ok = true;
    hv::PixelType type = hv::PixelType::Byte;
    int cvType = CV_8U;
    if (ic.type == "byte")
    {
        type = hv::PixelType::Byte;
        cvType = CV_8U;
    }
    else if (ic.type == "int1")
    {
        type = hv::PixelType::Int1;
        cvType = CV_8S;
    }
    else if (ic.type == "int2")
    {
        type = hv::PixelType::Int2;
        cvType = CV_16S;
    }
    else if (ic.type == "uint2")
    {
        type = hv::PixelType::UInt2;
        cvType = CV_16U;
    }
    else if (ic.type == "int4")
    {
        type = hv::PixelType::Int4;
        cvType = CV_32S;
    }
    else if (ic.type == "real")
    {
        type = hv::PixelType::Float;
        cvType = CV_32F;
    }
    else
    {
        *ok = false;
        return hv::Image();
    }
    // HALCON threshold 只使用多通道图像的第 0 通道；hv::Image 这里按
    // 单通道平面建模，取 IMG 像素记录中的 ch0。
    cv::Mat mat(ic.h, ic.w, cvType);
    for (int r = 0; r < ic.h; ++r)
        for (int col = 0; col < ic.w; ++col)
        {
            const size_t base = size_t(r) * ic.w * ic.channels +
                                size_t(col) * ic.channels;
            const double v = ic.px[base];
            switch (cvType)
            {
            case CV_8U:
                mat.ptr<uint8_t>(r)[col] = uint8_t(int(v));
                break;
            case CV_8S:
                mat.ptr<int8_t>(r)[col] = int8_t(int(v));
                break;
            case CV_16S:
                mat.ptr<int16_t>(r)[col] = int16_t(int(v));
                break;
            case CV_16U:
                mat.ptr<uint16_t>(r)[col] = uint16_t(int(v));
                break;
            case CV_32S:
                mat.ptr<int32_t>(r)[col] = int32_t(v);
                break;
            case CV_32F:
                mat.ptr<float>(r)[col] = float(v);
                break;
            default:
                *ok = false;
                return hv::Image();
            }
        }
    return hv::Image::wrap(mat, type);
}

struct Rec
{
    std::string op;
    int a = 0, b = 0;
    int flag = 0;
    long long count = 0;
    unsigned long long hash = 0;
    double area = 0.0;
};

struct ThErr
{
    int img = 0;
    double lo = 0, hi = 0;
    int code = 0;
};

struct Dom
{
    int img = 0;
    int r1 = 0, c1 = 0, r2 = 0, c2 = 0;
};

bool parseRec(const std::string& line, Rec& r)
{
    std::istringstream ss(line);
    std::string tag;
    if (!std::getline(ss, tag, '\t') || tag != "RES")
        return false;
    if (!std::getline(ss, r.op, '\t'))
        return false;
    std::string f;
    std::getline(ss, f, '\t');
    r.a = std::atoi(f.c_str());
    std::getline(ss, f, '\t');
    r.b = std::atoi(f.c_str());
    std::getline(ss, f, '\t');
    r.flag = std::atoi(f.c_str());
    std::getline(ss, f, '\t');
    r.count = std::atoll(f.c_str());
    std::getline(ss, f, '\t');
    r.hash = std::strtoull(f.c_str(), nullptr, 10);
    std::getline(ss, f, '\t');
    r.area = std::atof(f.c_str());
    return true;
}

bool splitFeature(const std::string& op, std::string& feat, double& lo,
                  double& hi)
{
    const size_t p1 = op.find(':');
    const size_t p2 = op.find(':', p1 + 1);
    const size_t p3 = op.find(':', p2 + 1);
    if (p1 == std::string::npos || p2 == std::string::npos ||
        p3 == std::string::npos)
        return false;
    feat = op.substr(p1 + 1, p2 - p1 - 1);
    lo = std::atof(op.substr(p2 + 1, p3 - p2 - 1).c_str());
    hi = std::atof(op.substr(p3 + 1).c_str());
    return true;
}

} // namespace

int regionOps2GoldenTest()
{
    const std::string path =
        std::string(VISION_SOURCE_DIR) + "/tests/data/region_ops2_golden.txt";
    std::ifstream in(path);
    int fails = 0;
    auto check = [&](bool ok, const char* name,
                     const std::string& detail = {}) {
        if (ok)
            std::printf("PASS %s\n", name);
        else
        {
            ++fails;
            std::printf("FAIL %s%s%s\n", name, detail.empty() ? "" : " : ",
                        detail.c_str());
        }
    };
    if (!in)
    {
        check(false, "region_ops2.golden", "cannot open " + path);
        return fails;
    }

    std::vector<hv::Region> shapes;
    std::vector<ShapeRun> curRuns;
    std::vector<ImageCase> images;
    std::vector<Rec> recs;
    std::vector<ThErr> therrs;
    std::vector<Dom> doms;

    auto flushShape = [&]() {
        if (curRuns.empty())
            return;
        hv::Region r;
        for (const ShapeRun& s : curRuns)
            r.addRun(s.row, s.cb, s.ce);
        r.normalize();
        shapes.push_back(std::move(r));
        curRuns.clear();
    };

    std::string line;
    while (std::getline(in, line))
    {
        if (line.rfind("SHAPE\t", 0) == 0)
        {
            flushShape();
        }
        else if (line.rfind("RUN\t", 0) == 0)
        {
            int row = 0, cb = 0, ce = 0;
            if (std::sscanf(line.c_str() + 4, "%d\t%d\t%d", &row, &cb, &ce) ==
                3)
                curRuns.push_back(ShapeRun{row, cb, ce});
        }
        else if (line.rfind("IMG\t", 0) == 0)
        {
            ImageCase ic;
            int idx = 0;
            char type[32] = {0};
            if (std::sscanf(line.c_str() + 4, "%d\t%31s\t%d\t%d\t%d", &idx,
                            type, &ic.w, &ic.h, &ic.channels) == 5)
            {
                ic.type = type;
                if (int(images.size()) <= idx)
                    images.resize(size_t(idx) + 1);
                images[size_t(idx)] = ic;
            }
        }
        else if (line.rfind("PX\t", 0) == 0)
        {
            int idx = 0, row = 0;
            int consumed = 0;
            if (std::sscanf(line.c_str() + 3, "%d\t%d\t%n", &idx, &row,
                            &consumed) >= 2)
            {
                std::string list = line.substr(size_t(3 + consumed));
                std::istringstream ss(list);
                std::string tok;
                while (std::getline(ss, tok, ','))
                    images[size_t(idx)].px.push_back(std::atof(tok.c_str()));
            }
        }
        else if (line.rfind("RES\t", 0) == 0)
        {
            Rec r;
            if (parseRec(line, r))
                recs.push_back(std::move(r));
        }
        else if (line.rfind("THERR\t", 0) == 0)
        {
            ThErr e;
            if (std::sscanf(line.c_str() + 6, "%d\t%lf\t%lf\t%d", &e.img,
                            &e.lo, &e.hi, &e.code) == 4)
                therrs.push_back(e);
        }
        else if (line.rfind("DOM\t", 0) == 0)
        {
            Dom d;
            if (std::sscanf(line.c_str() + 4, "%d\t%d\t%d\t%d\t%d", &d.img,
                            &d.r1, &d.c1, &d.r2, &d.c2) == 5)
                doms.push_back(d);
        }
    }
    flushShape();

    check(shapes.size() == size_t(kExpectedShapes), "region_ops2.shapes",
          "expected " + std::to_string(kExpectedShapes) + ", got " +
              std::to_string(shapes.size()));
    if (shapes.size() != size_t(kExpectedShapes))
        return fails;

    std::vector<hv::Image> imgs;
    for (size_t i = 0; i < images.size(); ++i)
    {
        bool ok = false;
        imgs.push_back(buildImage(images[i], &ok));
        if (!ok)
        {
            check(false, "region_ops2.image",
                  "bad image spec " + std::to_string(i));
            return fails;
        }
    }

    auto eval = [&](const Rec& r, hv::Region& out) -> bool {
        const std::string& op = r.op;
        if (r.a < 0 || r.a >= int(shapes.size()))
            return false;
        if (op == "I")
        {
            out = hv::intersection(shapes[size_t(r.a)], shapes[size_t(r.b)]);
            return true;
        }
        if (op == "D")
        {
            out = hv::difference(shapes[size_t(r.a)], shapes[size_t(r.b)]);
            return true;
        }
        if (op == "S")
        {
            out = hv::symmDifference(shapes[size_t(r.a)],
                                     shapes[size_t(r.b)]);
            return true;
        }
        if (op == "FU")
        {
            out = hv::fillUp(shapes[size_t(r.a)]);
            return true;
        }
        if (op.rfind("FUS:", 0) == 0)
        {
            std::string feat;
            double lo = 0, hi = 0;
            if (!splitFeature(op, feat, lo, hi))
                return false;
            out = hv::fillUpShape(shapes[size_t(r.a)], feat, lo, hi);
            return true;
        }
        if (op.rfind("BD:", 0) == 0)
        {
            out = hv::boundary(shapes[size_t(r.a)], op.substr(3));
            return true;
        }
        if (op == "SK")
        {
            out = hv::skeleton(shapes[size_t(r.a)]);
            return true;
        }
        if (op == "IC")
        {
            out = hv::intersection(hv::complement(shapes[size_t(r.a)]),
                                   shapes[size_t(r.b)]);
            return true;
        }
        if (op == "DC")
        {
            out = hv::difference(hv::complement(shapes[size_t(r.a)]),
                                 shapes[size_t(r.b)]);
            return true;
        }
        if (op == "IDC")
        {
            out = hv::difference(shapes[size_t(r.a)],
                                 hv::complement(shapes[size_t(r.b)]));
            return true;
        }
        if (op == "SC")
        {
            out = hv::symmDifference(hv::complement(shapes[size_t(r.a)]),
                                     shapes[size_t(r.b)]);
            return true;
        }
        if (op == "ICC")
        {
            out = hv::intersection(hv::complement(shapes[size_t(r.a)]),
                                   hv::complement(shapes[size_t(r.b)]));
            return true;
        }
        if (op == "DCC")
        {
            out = hv::difference(hv::complement(shapes[size_t(r.a)]),
                                 hv::complement(shapes[size_t(r.b)]));
            return true;
        }
        if (op == "UC")
        {
            out = hv::union1({hv::complement(shapes[size_t(r.a)]),
                              shapes[size_t(r.b)]});
            return true;
        }
        if (op.rfind("TH:", 0) == 0)
        {
            int idx = 0;
            double lo = 0, hi = 0;
            if (std::sscanf(op.c_str() + 3, "%d:%lf:%lf", &idx, &lo, &hi) != 3)
                return false;
            if (idx < 0 || idx >= int(imgs.size()))
                return false;
            out = hv::threshold(imgs[size_t(idx)], lo, hi);
            return true;
        }
        if (op.rfind("THD:", 0) == 0)
        {
            int idx = 0;
            if (std::sscanf(op.c_str() + 4, "%d", &idx) != 1)
                return false;
            const Dom* d = nullptr;
            for (const Dom& cand : doms)
                if (cand.img == idx)
                    d = &cand;
            if (!d || idx < 0 || idx >= int(imgs.size()))
                return false;
            const hv::Region dom = hv::genRectangle1(d->r1, d->c1, d->r2,
                                                      d->c2);
            out = hv::threshold(imgs[size_t(idx)], 0, 255, &dom);
            return true;
        }
        return false;
    };

    int opFail = 0, throwFail = 0;
    for (const Rec& r : recs)
    {
        hv::Region out;
        if (!eval(r, out))
        {
            ++opFail;
            if (opFail <= 10)
                std::printf("  unknown/failed op %s\n", r.op.c_str());
            continue;
        }
        const long long count = (long long)out.runCount();
        const uint64_t h = hashRegion(out);
        const bool flag = out.isComplement();
        const double area = double(out.area());
        bool ok = count == r.count && h == r.hash && flag == (r.flag != 0);
        const double tol = 1e-9 * std::max(1.0, std::fabs(r.area));
        ok = ok && std::fabs(area - r.area) <= tol;
        if (!ok)
        {
            ++opFail;
            if (opFail <= 20)
                std::printf(
                    "  OP %s a=%d b=%d got count=%lld flag=%d hash=%llu "
                    "area=%.17g, want count=%lld flag=%d hash=%llu "
                    "area=%.17g\n",
                    r.op.c_str(), r.a, r.b, count, int(flag),
                    (unsigned long long)h, area, r.count, r.flag,
                    (unsigned long long)r.hash, r.area);
        }
    }
    check(opFail == 0, "region_ops2.operators",
          std::to_string(opFail) + " / " + std::to_string(recs.size()));

    for (const ThErr& e : therrs)
    {
        bool threw = false;
        try
        {
            (void)hv::threshold(imgs[size_t(e.img)], e.lo, e.hi);
        }
        catch (const std::invalid_argument&)
        {
            threw = true;
        }
        if (!threw)
        {
            ++throwFail;
            if (throwFail <= 10)
                std::printf("  THERR expected img=%d [%.17g,%.17g]\n", e.img,
                            e.lo, e.hi);
        }
    }
    check(throwFail == 0, "region_ops2.threshold_errors",
          std::to_string(throwFail) + " / " + std::to_string(therrs.size()));

    // ---- API 语义与错误处理
    {
        const hv::Region a = hv::genRectangle1(0, 0, 1, 1);
        const hv::Region b = hv::genRectangle1(5, 5, 6, 6);
        const hv::Region c = hv::genRectangle1(1, 1, 1, 1);

        const std::vector<hv::Region> iv = hv::intersection({a, b}, {c});
        check(iv.size() == 2 && iv[0] == c && iv[1].empty(),
              "region_ops2.tuple_intersection");

        const std::vector<hv::Region> dv = hv::difference({a, b}, {c});
        check(dv.size() == 2 && dv[0].area() == 3 && dv[1] == b,
              "region_ops2.tuple_difference");

        const std::vector<hv::Region> sv = hv::symmDifference({a, b}, {c});
        check(sv.size() == 2 && sv[0].area() == 3 && sv[1].area() == 5,
              "region_ops2.tuple_symm_difference");

        const hv::Region full = hv::union1({hv::complement(a), a});
        check(full.isComplement() && full.runCount() == 0,
              "region_ops2.complement_full_plane");

        const hv::Region inter = hv::intersection(hv::complement(hv::Region()), a);
        check(inter == a, "region_ops2.complement_empty_intersection");

        bool threw = false;
        try
        {
            (void)hv::fillUpShape(a, "eccentricity", 0.0, 1.0);
        }
        catch (const std::invalid_argument&)
        {
            threw = true;
        }
        check(threw, "region_ops2.fill_up_shape_bad_feature");

        threw = false;
        try
        {
            (void)hv::boundary(a, "bogus");
        }
        catch (const std::invalid_argument&)
        {
            threw = true;
        }
        check(threw, "region_ops2.boundary_bad_type");

        hv::Image f = hv::Image::create(hv::PixelType::Float, 4, 1);
        f.fill(1.0);
        check(hv::threshold(f, std::nan(""), 2.0).empty(),
              "region_ops2.threshold_float_nan_empty");

        hv::Image by = hv::Image::create(hv::PixelType::Byte, 4, 1);
        by.fill(1.0);
        threw = false;
        try
        {
            (void)hv::threshold(by, std::nan(""), 2.0);
        }
        catch (const std::invalid_argument&)
        {
            threw = true;
        }
        check(threw, "region_ops2.threshold_byte_nan_throws");
        check(hv::skeleton(hv::Region()).empty(),
              "region_ops2.skeleton_empty");
    }

    std::printf("region ops2 golden: %zu ops, %zu threshold errors\n",
                recs.size(), therrs.size());
    return fails;
}
