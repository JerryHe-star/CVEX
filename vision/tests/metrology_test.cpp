// 2D Metrology（metrology model）回归：
//   create / set_image_size / add_* / apply / get_result / get_result_contour
// 与 HALCON 20.11 真值对拍。真值由 apps/probe/probe_metrology.cpp 在
// tests/data/metrology/*.png 上生成（见 doc/METROLOGY.md）。
//
// 注意：metrology 是“1D 边缘 + 鲁棒拟合”的高层算子，HALCON 内部的剖面采样
// 与 RANSAC 细节未逐位复刻；本测试用位置容差（默认 0.2 px / 0.01 rad）
// 验证结果，而不是逐位哈希。
#include "test_cli.h"

#include "metrology.h"
#include "vision_io.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

namespace {

struct Case
{
    const char* name;
    const char* image;
    hv::MetrologyShape shape;
    std::vector<double> shapeParams;
    int numMeasures;
    double measureLength1;
    double measureLength2;
    double sigma;
    double threshold;
    std::vector<double> expected;
    double tolPos;
    double tolAngle;
};

const std::vector<Case>& cases()
{
    static const std::vector<Case> c = {
        {"circle", "circle.png", hv::MetrologyShape::Circle,
         {64.3, 63.6, 20.4}, 12, 10, 3, 1.0, 30.0,
         {64.1940482582, 63.5816303847, 20.2950723825}, 0.2, 0.0},
        {"rect", "rect.png", hv::MetrologyShape::Rectangle2,
         {64.1, 63.9, 0.3, 30.2, 17.6}, 16, 8, 3, 1.0, 30.0,
         {64.0996857503, 63.9026867428, 0.30003213759, 30.1981848654,
          17.6034546602},
         0.25, 0.01},
        {"ellipse", "ellipse.png", hv::MetrologyShape::Ellipse,
         {63.8, 64.2, 0.4, 28.3, 13.7}, 16, 5, 3, 1.0, 30.0,
         {63.8071887717, 64.1716158811, 0.400760564494, 28.0348443688,
          13.6877322686},
         0.1, 0.01},
        {"line", "line.png", hv::MetrologyShape::Line,
         {57.1, 30.0, 71.3, 100.0}, 12, 10, 3, 1.0, 30.0,
         {57.7295205369, 33.0548639303, 70.6962417873, 97.061613273}, 0.05,
         0.0},
    };
    return c;
}

std::string imagePath(const char* name)
{
    return std::string(VISION_SOURCE_DIR) + "/tests/data/metrology/" + name;
}

bool loadImage(const char* name, hv::Image& out)
{
    cv::Mat gray;
    std::string err;
    if (!vision::loadGray(imagePath(name), gray, err) || gray.empty())
    {
        std::fprintf(stderr, "  load %s failed: %s\n", name, err.c_str());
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
        std::printf("FAIL %-8s no result\n", c.name);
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
                        c.name, names[i], r.params[i], c.expected[i], d, tol);
            ++fails;
        }
        else if (verbose)
            std::printf("ok   %-8s %s = %.9g (d=%.3g)\n", c.name, names[i],
                        r.params[i], d);
    }
    if (std::fabs(r.score - 1.0) > 0.02)
    {
        std::printf("FAIL %-8s score: got %.4f expected 1\n", c.name, r.score);
        ++fails;
    }
    if (!r.usedEdges.empty() && int(r.usedEdges.size()) != c.numMeasures)
    {
        std::printf("FAIL %-8s used_edges: got %zu expected %d\n", c.name,
                    r.usedEdges.size(), c.numMeasures);
        ++fails;
    }

    // 结果轮廓：点数/首点与 HALCON 同一量级。
    const std::vector<hv::XldCont> contours = obj.resultContours(0, 1.5);
    if (contours.size() != 1 || contours[0].size() < 8)
    {
        std::printf("FAIL %-8s contour empty/small\n", c.name);
        ++fails;
    }
    else if (verbose)
        std::printf("ok   %-8s contour points = %zu first=(%.3f,%.3f)\n",
                    c.name, contours[0].size(), contours[0].x(0),
                    contours[0].y(0));
    return fails;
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

    std::printf("metrology: HALCON 20.11 golden cases\n");
    int fails = 0;
    for (const Case& c : cases())
        fails += runCase(c, verbose);
    fails += storeTest();
    fails += validationTest();
    std::printf("metrology: %d failure(s)\n", fails);
    return fails ? 1 : 0;
}
