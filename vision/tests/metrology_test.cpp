// 2D Metrology（metrology model）回归：
//   create / set_image_size / add_* / apply / get_result / get_result_contour
// 与 HALCON 20.11 真值对拍。真值在 tests/data/metrology_golden.txt，
// 由 apps/probe/gen_metrology_golden.py 在 tests/data/metrology/*.png 上生成
// （见 doc/METROLOGY.md）。
//
// 注意：metrology 是“1D 边缘 + 鲁棒拟合”的高层算子，HALCON 内部的剖面采样
// 与 RANSAC 细节未逐位复刻；本测试用位置容差（见 golden 文件）验证结果，
// 而不是逐位哈希。
#include "test_cli.h"

#include "metrology.h"
#include "vision_io.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

namespace {

struct Case
{
    std::string name;
    std::string image;
    hv::MetrologyShape shape;
    std::vector<double> shapeParams;
    int numMeasures;
    double measureLength1;
    double measureLength2;
    double sigma;
    double threshold;
    std::vector<double> expected;
    int expectedContourPoints;
    double tolPos;
    double tolAngle;
};

std::vector<double> parseCsv(const std::string& csv)
{
    std::vector<double> out;
    std::istringstream is(csv);
    std::string item;
    while (std::getline(is, item, ','))
        if (!item.empty())
            out.push_back(std::stod(item));
    return out;
}

bool loadGolden(const std::string& path, std::vector<Case>& cases)
{
    std::ifstream in(path.c_str());
    if (!in)
        return false;
    std::string line;
    while (std::getline(in, line))
    {
        if (line.empty() || line[0] == '#')
            continue;
        std::istringstream ls(line);
        std::string tag;
        if (!(ls >> tag) || tag != "M")
            continue;
        Case c;
        std::string shape, sp, expected;
        ls >> c.name >> c.image >> shape >> sp >> c.numMeasures >>
            c.measureLength1 >> c.measureLength2 >> c.sigma >> c.threshold >>
            expected >> c.expectedContourPoints >> c.tolPos >> c.tolAngle;
        if (!ls)
            return false;
        c.shape = hv::parseMetrologyShape(shape);
        c.shapeParams = parseCsv(sp);
        c.expected = parseCsv(expected);
        cases.push_back(c);
    }
    return !cases.empty();
}

std::string imagePath(const std::string& name)
{
    return std::string(VISION_SOURCE_DIR) + "/tests/data/metrology/" + name;
}

bool loadImage(const std::string& name, hv::Image& out)
{
    cv::Mat gray;
    std::string err;
    if (!vision::loadGray(imagePath(name), gray, err) || gray.empty())
    {
        std::fprintf(stderr, "  load %s failed: %s\n", name.c_str(), err.c_str());
        return false;
    }
    out = hv::Image::fromMat(gray);
    return true;
}

int runCase(const Case& c, bool verbose)
{
    hv::Image image;
    if (!loadImage(c.image, image))
        return 1;

    hv::MetrologyModel model;
    model.setImageSize(image.width(), image.height());
    hv::MetrologyObjectParams gp;
    gp.numMeasures = c.numMeasures;
    model.addObject(c.shape, c.shapeParams, c.measureLength1, c.measureLength2,
                    c.sigma, c.threshold, gp);
    model.apply(image);

    const hv::MetrologyObject& obj = model.object(0);
    if (obj.results().empty())
    {
        std::printf("FAIL %-8s no result\n", c.name.c_str());
        return 1;
    }
    const hv::MetrologyResult& r = obj.results()[0];
    int fails = 0;
    const char* names[] = {"p0", "p1", "p2", "p3", "p4"};
    for (size_t i = 0; i < c.expected.size(); ++i)
    {
        const bool isAngle =
            i == 2 && (c.shape == hv::MetrologyShape::Ellipse ||
                       c.shape == hv::MetrologyShape::Rectangle2);
        const double tol = isAngle ? c.tolAngle : c.tolPos;
        const double d = std::fabs(r.params[i] - c.expected[i]);
        if (d > tol)
        {
            std::printf("FAIL %-8s %s: got %.9g expected %.9g (|d|=%.4g > %.4g)\n",
                        c.name.c_str(), names[i], r.params[i], c.expected[i], d,
                        tol);
            ++fails;
        }
        else if (verbose)
            std::printf("ok   %-8s %s = %.9g (d=%.3g)\n", c.name.c_str(),
                        names[i], r.params[i], d);
    }
    if (std::fabs(r.score - 1.0) > 0.02)
    {
        std::printf("FAIL %-8s score: got %.4f expected 1\n", c.name.c_str(),
                    r.score);
        ++fails;
    }
    if (!r.usedEdges.empty() && int(r.usedEdges.size()) != c.numMeasures)
    {
        std::printf("FAIL %-8s used_edges: got %zu expected %d\n",
                    c.name.c_str(), r.usedEdges.size(), c.numMeasures);
        ++fails;
    }

    // 结果轮廓：点数与 HALCON 一致（自适应采样）。
    const std::vector<hv::XldCont> contours = obj.resultContours(0, 1.5);
    if (contours.size() != 1 || contours[0].size() < 8)
    {
        std::printf("FAIL %-8s contour empty/small\n", c.name.c_str());
        ++fails;
    }
    else
    {
        const int got = int(contours[0].size());
        if (std::abs(got - c.expectedContourPoints) > 2)
        {
            std::printf("FAIL %-8s contour points: got %d expected %d\n",
                        c.name.c_str(), got, c.expectedContourPoints);
            ++fails;
        }
        else if (verbose)
            std::printf("ok   %-8s contour points = %d (expected %d) "
                        "first=(%.3f,%.3f)\n",
                        c.name.c_str(), got, c.expectedContourPoints,
                        contours[0].x(0), contours[0].y(0));
    }
    return fails;
}

int defaultCountTest()
{
    struct Item
    {
        hv::MetrologyShape shape;
        std::vector<double> params;
        int expected;
    };
    const std::vector<Item> items = {
        {hv::MetrologyShape::Circle, {64.3, 63.6, 20.4}, 13},
        {hv::MetrologyShape::Ellipse, {63.8, 64.2, 0.4, 28.3, 13.7}, 14},
        {hv::MetrologyShape::Line, {57.1, 30.0, 71.3, 100.0}, 8},
        {hv::MetrologyShape::Rectangle2, {64.1, 63.9, 0.3, 30.2, 17.6}, 20},
    };
    int fails = 0;
    for (const Item& it : items)
    {
        hv::MetrologyModel m;
        m.setImageSize(128, 128);
        hv::MetrologyObjectParams gp;
        gp.numMeasures = 0; // auto via measure_distance = 10
        m.addObject(it.shape, it.params, 5, 3, 1, 30, gp);
        const int got = m.object(0).measureRegionCount();
        if (got != it.expected)
        {
            std::printf("FAIL default measures %-10s: got %d expected %d\n",
                        hv::metrologyShapeName(it.shape), got, it.expected);
            ++fails;
        }
    }
    return fails;
}

int genericTest()
{
    hv::Image image;
    if (!loadImage("circle.png", image))
        return 1;
    hv::MetrologyModel m;
    m.setImageSize(image.width(), image.height());
    hv::MetrologyObjectParams gp;
    gp.numMeasures = 12;
    const int idx = m.addObject(hv::MetrologyShape::Circle, {64.3, 63.6, 20.4},
                                10, 3, 1, 30, gp);
    m.apply(image);
    if (idx != 0 || m.objectCount() != 1 || m.object(0).results().empty())
    {
        std::printf("FAIL generic/add/apply\n");
        return 1;
    }
    const std::vector<double> r = m.object(0).resultParams(0);
    if (std::fabs(r[0] - 64.194) > 0.2 || std::fabs(r[2] - 20.295) > 0.05)
    {
        std::printf("FAIL generic result (%.4f, %.4f)\n", r[0], r[2]);
        return 1;
    }
    return 0;
}

int storeTest()
{
    hv::MetrologyModelStore::instance().clear();
    hv::MetrologyModelStore& store = hv::MetrologyModelStore::instance();
    const int h = store.create();
    if (h <= 0 || store.current() != h || store.get(h) == nullptr)
    {
        std::printf("FAIL store create\n");
        return 1;
    }
    hv::MetrologyModel* m = store.get(h);
    m->setImageSize(64, 64);
    const int idx = m->addObject(hv::MetrologyShape::Circle, {32, 32, 10}, 5, 2,
                                 1, 30);
    if (idx != 0)
    {
        std::printf("FAIL store add index\n");
        return 1;
    }
    store.clear();
    if (store.get(h) != nullptr || store.current() != 0)
    {
        std::printf("FAIL store clear\n");
        return 1;
    }
    return 0;
}

int validationTest()
{
    hv::MetrologyModel m;
    m.setImageSize(64, 64);
    int fails = 0;
    try
    {
        m.addObject(hv::MetrologyShape::Circle, {32, 32, 5}, 6, 2, 1, 30);
        std::printf("FAIL validation: accepted measure_length1 >= radius\n");
        ++fails;
    }
    catch (const std::invalid_argument&)
    {
    }
    try
    {
        m.addObject(hv::MetrologyShape::Rectangle2, {32, 32, 0, 10, 5}, 6, 2, 1,
                    30);
        std::printf("FAIL validation: accepted measure_length1 >= length\n");
        ++fails;
    }
    catch (const std::invalid_argument&)
    {
    }
    try
    {
        m.addObject(hv::MetrologyShape::Circle, {32, 32, 10}, 5, 2, 0.1, 30);
        std::printf("FAIL validation: accepted sigma < 0.4\n");
        ++fails;
    }
    catch (const std::invalid_argument&)
    {
    }
    return fails;
}

} // namespace

int runMetrologyTest(int argc, char** argv)
{
    bool verbose = false;
    for (int i = 1; i < argc; ++i)
        if (!std::strcmp(argv[i], "-v") || !std::strcmp(argv[i], "--verbose"))
            verbose = true;

    const std::string goldenPath =
        std::string(VISION_SOURCE_DIR) + "/tests/data/metrology_golden.txt";
    std::vector<Case> cases;
    if (!loadGolden(goldenPath, cases))
    {
        std::printf("metrology: cannot load golden %s\n", goldenPath.c_str());
        return 1;
    }

    std::printf("metrology: HALCON 20.11 golden cases\n");
    int fails = 0;
    for (const Case& c : cases)
        fails += runCase(c, verbose);
    fails += storeTest();
    fails += validationTest();
    fails += defaultCountTest();
    fails += genericTest();
    std::printf("metrology: %d failure(s)\n", fails);
    return fails ? 1 : 0;
}
