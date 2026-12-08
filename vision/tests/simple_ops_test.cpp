// 2026-12-07 “简单算子”批次回归：
//   用 128x128 合成图（(r*37 + c*53 + 11) & 0xFF）跑 25 个算子，
//   与 HALCON 20.11 真值（tests/data/simple_ops_golden.txt）逐 run / 逐像素 /
//   逐标量比较。
//
// 真值由 apps/probe/probe_simple_ops*.cpp 在 HALCON 20.11 上生成，格式：
//   R <key> runs=<n> area=<a> hash=<16 hex>      region（row/cb/ce 12 字节序列）
//   I <key> w=<w> h=<h> type=<byte|real> hash=<16 hex>   图像平面原始字节
//   S <key> value=<%.17g>                        标量
// hash = FNV-1a 64。
#include "test_cli.h"

#include "binary_threshold.h"
#include "domain_ops.h"
#include "dyn_threshold.h"
#include "gray_morphology.h"
#include "hv_types.h"
#include "mean_image.h"
#include "region_bridge.h"
#include "region_ops.h"
#include "region_primitives.h"
#include "threshold.h"
#include "zoom_image.h"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

namespace {

constexpr uint64_t kFnvOffset = 1469598103934665603ULL;
constexpr uint64_t kFnvPrime = 1099511628211ULL;

uint64_t fnvBytes(uint64_t h, const void* data, size_t n)
{
    const uint8_t* p = static_cast<const uint8_t*>(data);
    for (size_t i = 0; i < n; ++i)
    {
        h ^= p[i];
        h *= kFnvPrime;
    }
    return h;
}

std::string hex64(uint64_t v)
{
    char buf[32];
    std::snprintf(buf, sizeof buf, "%016llx", (unsigned long long)v);
    return buf;
}

uint64_t hashRegion(const hv::Region& r)
{
    uint64_t h = kFnvOffset;
    for (const hv::Run& run : r.runs())
    {
        const int32_t v[3] = {run.row, run.cb, run.ce};
        h = fnvBytes(h, v, sizeof v);
    }
    return h;
}

uint64_t hashImage(const hv::Image& img)
{
    uint64_t h = kFnvOffset;
    const size_t bytes = size_t(img.width()) * img.height() * img.bytesPerPixel();
    return fnvBytes(h, img.plane0().ptr<uint8_t>(0), bytes);
}

const char* typeName(hv::PixelType t)
{
    switch (t)
    {
    case hv::PixelType::Byte:
        return "byte";
    case hv::PixelType::Float:
        return "real";
    default:
        return "other";
    }
}

hv::Image syntheticImage()
{
    hv::Image img = hv::Image::create(hv::PixelType::Byte, 128, 128, false);
    uint8_t* p = img.plane0().ptr<uint8_t>(0);
    for (int r = 0; r < 128; ++r)
        for (int c = 0; c < 128; ++c)
            p[r * 128 + c] = uint8_t((r * 37 + c * 53 + 11) & 0xFF);
    return img;
}

struct Golden
{
    std::map<std::string, std::string> lines; // key -> 整行
};

bool loadGolden(const std::string& path, Golden& g)
{
    std::ifstream in(path);
    if (!in)
        return false;
    std::string line;
    while (std::getline(in, line))
    {
        if (line.empty() || line[0] == '#')
            continue;
        const size_t sp = line.find(' ');
        if (sp == std::string::npos)
            continue;
        const std::string type = line.substr(0, sp);
        const size_t sp2 = line.find(' ', sp + 1);
        if (sp2 == std::string::npos)
            continue;
        const std::string key = line.substr(sp + 1, sp2 - sp - 1);
        g.lines[key] = line;
    }
    return true;
}

int gFailures = 0;
int gChecks = 0;
bool gEmit = false;
std::ostringstream gEmitted;

std::string field(const std::string& line, const std::string& name)
{
    const std::string pat = name + "=";
    size_t pos = line.find(pat);
    if (pos == std::string::npos)
        return {};
    pos += pat.size();
    size_t end = pos;
    while (end < line.size() && line[end] != ' ')
        ++end;
    return line.substr(pos, end - pos);
}

void record(const std::string& line)
{
    if (gEmit)
        gEmitted << line << "\n";
}

void fail(const std::string& key, const std::string& what)
{
    ++gFailures;
    std::printf("FAIL %-28s %s\n", key.c_str(), what.c_str());
}

void checkRegion(const Golden& g, const std::string& key, const hv::Region& r)
{
    ++gChecks;
    std::ostringstream os;
    os << "R " << key << " runs=" << r.runCount() << " area=" << r.area()
       << " hash=" << hex64(hashRegion(r));
    record(os.str());
    auto it = g.lines.find(key);
    if (it == g.lines.end())
    {
        fail(key, "golden missing");
        return;
    }
    const std::string& line = it->second;
    const std::string wantRuns = field(line, "runs");
    const std::string wantArea = field(line, "area");
    const std::string wantHash = field(line, "hash");
    if (wantRuns != std::to_string(r.runCount()) ||
        wantArea != std::to_string(r.area()) || wantHash != hex64(hashRegion(r)))
    {
        std::ostringstream m;
        m << "region mismatch (want runs=" << wantRuns << " area=" << wantArea
          << " hash=" << wantHash << ", got runs=" << r.runCount()
          << " area=" << r.area() << " hash=" << hex64(hashRegion(r)) << ")";
        fail(key, m.str());
    }
}

void checkImage(const Golden& g, const std::string& key, const hv::Image& img)
{
    ++gChecks;
    std::ostringstream os;
    os << "I " << key << " w=" << img.width() << " h=" << img.height()
       << " type=" << typeName(img.type()) << " hash=" << hex64(hashImage(img));
    record(os.str());
    auto it = g.lines.find(key);
    if (it == g.lines.end())
    {
        fail(key, "golden missing");
        return;
    }
    const std::string& line = it->second;
    if (field(line, "w") != std::to_string(img.width()) ||
        field(line, "h") != std::to_string(img.height()) ||
        field(line, "type") != typeName(img.type()) ||
        field(line, "hash") != hex64(hashImage(img)))
    {
        std::ostringstream m;
        m << "image mismatch (want " << line << ", got w=" << img.width()
          << " h=" << img.height() << " type=" << typeName(img.type())
          << " hash=" << hex64(hashImage(img)) << ")";
        fail(key, m.str());
    }
}

void checkScalar(const Golden& g, const std::string& key, double v)
{
    ++gChecks;
    char buf[64];
    std::snprintf(buf, sizeof buf, "%.17g", v);
    record(std::string("S ") + key + " value=" + buf);
    auto it = g.lines.find(key);
    if (it == g.lines.end())
    {
        fail(key, "golden missing");
        return;
    }
    const std::string want = field(it->second, "value");
    if (want.empty())
    {
        fail(key, "golden has no value");
        return;
    }
    const double w = std::stod(want);
    // HALCON 探针的标量用 %.9g / %.17g 输出，按 1e-6 相对误差比较。
    const double tol = 1e-6 * std::max(1.0, std::fabs(w));
    if (std::fabs(w - v) > tol)
    {
        char m[160];
        std::snprintf(m, sizeof m, "scalar mismatch (want %.17g, got %.17g)", w, v);
        fail(key, m);
    }
}

void checkScalarInt(const Golden& g, const std::string& key, int v)
{
    ++gChecks;
    record("S " + key + " value=" + std::to_string(v));
    auto it = g.lines.find(key);
    if (it == g.lines.end())
    {
        fail(key, "golden missing");
        return;
    }
    if (field(it->second, "value") != std::to_string(v))
    {
        fail(key, "int scalar mismatch (want " + field(it->second, "value") +
                      ", got " + std::to_string(v) + ")");
    }
}

hv::GraySe flatSe5()
{
    hv::GraySe se;
    se.values = hv::Image::create(hv::PixelType::Byte, 5, 5, true);
    uint8_t* p = se.values.plane0().ptr<uint8_t>(0);
    const int rows[5][5] = {{0, 1, 1, 1, 0},
                            {1, 1, 1, 1, 1},
                            {1, 1, 1, 1, 1},
                            {1, 1, 1, 1, 1},
                            {0, 1, 1, 1, 0}};
    for (int y = 0; y < 5; ++y)
        for (int x = 0; x < 5; ++x)
        {
            p[y * 5 + x] = rows[y][x] ? 255 : 0;
            se.domain.addRun(y, x, x);
        }
    se.domain.normalize();
    se.anchorRow = 2;
    se.anchorCol = 2;
    return se;
}

void runAll(const hv::Image& img, const Golden& g)
{
    // ---- 图像：zoom / mean / 灰度形态学 / domain
    checkImage(g, "zoom_05_nearest",
               hv::zoomImageFactor(img, 0.5, 0.5, "nearest_neighbor"));
    checkImage(g, "zoom_05_bilinear",
               hv::zoomImageFactor(img, 0.5, 0.5, "bilinear"));
    checkImage(g, "zoom_2x_nearest",
               hv::zoomImageFactor(img, 2.0, 2.0, "nearest_neighbor"));
    checkImage(g, "zoom_2x_bilinear",
               hv::zoomImageFactor(img, 2.0, 2.0, "bilinear"));
    checkImage(g, "zoom_2x_constant",
               hv::zoomImageFactor(img, 2.0, 2.0, "constant"));
    checkImage(g, "zoom_1x05_nearest",
               hv::zoomImageFactor(img, 1.0, 0.5, "nearest_neighbor"));
    checkImage(g, "zoom_05x1_bilinear",
               hv::zoomImageFactor(img, 0.5, 1.0, "bilinear"));

    checkImage(g, "mean_5x5", hv::meanImage(img, 5, 5));
    checkImage(g, "mean_7x9", hv::meanImage(img, 7, 9));

    checkImage(g, "gerect_5x7", hv::grayErosionRect(img, 5, 7));
    checkImage(g, "gorect_5x7", hv::grayOpeningRect(img, 5, 7));
    checkImage(g, "gcrect_5x7", hv::grayClosingRect(img, 5, 7));
    const hv::GraySe se = flatSe5();
    checkImage(g, "gose5", hv::grayOpening(img, se));
    checkImage(g, "gcse5", hv::grayClosing(img, se));

    const hv::Region circle = hv::genCircle(100.5, 120.5, 40.25);
    const hv::Region dom = hv::intersection(
        hv::Region::rectangle(0, 0, img.width() - 1, img.height() - 1), circle);
    hv::ImageTuple t = hv::ImageTuple::fromImage(img, true);
    t.setDomain(dom);
    const hv::ImageTuple reduced = hv::reduceDomain(t, dom);
    checkImage(g, "reduce_image", reduced.channel(0));
    checkRegion(g, "reduce_domain", reduced.domain());
    const hv::ImageTuple cropped = hv::cropDomain(reduced);
    checkImage(g, "crop_image", cropped.channel(0));
    checkRegion(g, "crop_domain", cropped.domain());

    // ---- 区域：threshold / dyn / binary
    const hv::Region th = hv::threshold(img, 0, 128);
    checkRegion(g, "threshold", th);
    const hv::Image mean5 = hv::meanImage(img, 5, 5);
    for (const char* ld : {"light", "dark", "equal", "not_equal"})
    {
        const std::string key = std::string("dyn_") + ld;
        checkRegion(g, key, hv::dynThreshold(img, mean5, 10.0, ld));
    }
    for (const char* method : {"max_separability", "smooth_histo"})
    {
        for (const char* ld : {"light", "dark"})
        {
            const hv::BinaryThresholdResult bt =
                hv::binaryThreshold(img, method, ld);
            const std::string m = std::string(method) == "max_separability"
                                      ? "maxsep"
                                      : "smooth";
            const std::string key = std::string("bt_") + m + "_" + ld;
            checkRegion(g, key, bt.region);
            checkScalarInt(g, key + "_used", bt.usedThreshold);
        }
    }

    // ---- 区域生成
    checkRegion(g, "gen_rect1", hv::genRectangle1(10, 20, 40, 60));
    checkRegion(g, "gen_rect2", hv::genRectangle2(100.5, 200.5, 0.35, 30, 12));
    checkRegion(g, "gen_circle", hv::genCircle(50.5, 60.5, 15.75));
    const std::vector<double> rows = {10, 20, 20, 30, 30, 40, 40, 10};
    const std::vector<double> cols = {15, 15, 45, 45, 70, 70, 95, 95};
    checkRegion(g, "gen_points", hv::genRegionPoints(rows, cols));
    checkRegion(g, "gen_polygon", hv::genRegionPolygon(rows, cols));
    checkRegion(g, "gen_polygon_filled",
                hv::genRegionPolygonFilled(rows, cols));

    // ---- 圆形态学
    const match::regionMorph::Region in = hv::toRegionMorph(th);
    const match::regionMorph::Options opt;
    checkRegion(g, "dil_circle",
                hv::fromRegionMorph(
                    match::regionMorph::DilationCircle(in, 3.5, opt)));
    checkRegion(g, "open_circle",
                hv::fromRegionMorph(
                    match::regionMorph::OpeningCircle(in, 3.5, opt)));
    checkRegion(g, "close_circle",
                hv::fromRegionMorph(
                    match::regionMorph::ClosingCircle(in, 3.5, opt)));

    // ---- 几何特征
    const hv::Rect1Params r1 = hv::smallestRectangle1(th);
    checkScalarInt(g, "smallest_rect1_row1", r1.row1);
    checkScalarInt(g, "smallest_rect1_col1", r1.col1);
    checkScalarInt(g, "smallest_rect1_row2", r1.row2);
    checkScalarInt(g, "smallest_rect1_col2", r1.col2);
    const hv::Rect2Params r2 = hv::smallestRectangle(th);
    checkScalar(g, "smallest_rect2_row", r2.row);
    checkScalar(g, "smallest_rect2_col", r2.col);
    checkScalar(g, "smallest_rect2_phi", r2.phi);
    checkScalar(g, "smallest_rect2_len1", r2.len1);
    checkScalar(g, "smallest_rect2_len2", r2.len2);
    const hv::CircleParams c = hv::smallestCircle(th);
    checkScalar(g, "smallest_circle_row", c.row);
    checkScalar(g, "smallest_circle_col", c.col);
    checkScalar(g, "smallest_circle_radius", c.radius);
    const hv::AreaInfo a = hv::areaCenter(th);
    checkScalar(g, "area_center_area", double(a.area));
    checkScalar(g, "area_center_row", a.row);
    checkScalar(g, "area_center_col", a.col);
}

} // namespace

int runSimpleOpsTest(int argc, char** argv)
{
    std::string goldenPath =
        std::string(VISION_SOURCE_DIR) + "/tests/data/simple_ops_golden.txt";
    std::string emitPath;
    for (int i = 1; i < argc; ++i)
    {
        const std::string a = argv[i];
        if (a == "--golden" && i + 1 < argc)
            goldenPath = argv[++i];
        else if (a == "--emit" && i + 1 < argc)
            emitPath = argv[++i];
    }

    Golden golden;
    if (!loadGolden(goldenPath, golden))
    {
        std::fprintf(stderr, "simple: cannot read golden %s\n",
                     goldenPath.c_str());
        return 2;
    }
    if (!emitPath.empty())
        gEmit = true;

    const hv::Image img = syntheticImage();
    runAll(img, golden);

    if (!emitPath.empty())
    {
        std::ofstream out(emitPath);
        out << gEmitted.str();
        out.close();
        std::printf("simple: wrote %s\n", emitPath.c_str());
    }

    std::printf("simple: %d checks, %d failures\n", gChecks, gFailures);
    if (gFailures == 0)
        std::printf("SIMPLE PASS all\n");
    return gFailures == 0 ? 0 : 1;
}
