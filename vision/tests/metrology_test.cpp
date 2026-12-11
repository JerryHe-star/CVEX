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

// 1D 测量算子：合成暗带/亮带图，与 HALCON 20.11 的 measure_pos /
// measure_pairs 输出对拍（真值由 apps/probe/probe_measure2.exe 得到）。
int measureOpsTest()
{
    const int w = 200, h = 100;
    hv::Image img = hv::Image::create(hv::PixelType::Byte, w, h);
    cv::Mat& pix = img.plane0();
    pix.setTo(200);
    auto fillRows = [&](int r0, int r1, int value) {
        for (int r = r0; r <= r1; ++r)
            for (int c = 0; c < w; ++c)
                pix.at<uint8_t>(r, c) = uint8_t(value);
    };
    fillRows(20, 24, 40); // 暗带
    fillRows(40, 42, 40); // 暗带
    fillRows(50, 70, 40); // 暗块
    fillRows(56, 62, 200); // 暗块里的亮带

    int fails = 0;
    hv::MeasureStore::instance().clear();
    const int handle = hv::genMeasureRectangle2(
        50, 100, 1.5707963267948966, 45, 5, w, h,
        hv::MetrologyInterpolation::Bilinear);
    if (handle <= 0 ||
        hv::MeasureStore::instance().current() != handle)
    {
        std::printf("FAIL measure: gen handle\n");
        return 1;
    }

    auto checkRow = [&](const char* what, double got, double expected) {
        if (std::fabs(got - expected) > 0.1)
        {
            std::printf("FAIL measure %s: %.4f expected %.4f\n", what, got,
                        expected);
            return 1;
        }
        return 0;
    };

    // measure_pos：8 条边缘 + 7 个距离。
    {
        const hv::MeasurePosResult pos =
            hv::measurePos(img, handle, 1.5, 20,
                           hv::MetrologyTransition::All, hv::MetrologySelect::All);
        if (pos.edges.size() != 8 || pos.distance.size() != 7)
        {
            std::printf("FAIL measure_pos counts: %zu / %zu\n",
                        pos.edges.size(), pos.distance.size());
            ++fails;
        }
        else
        {
            const double rows[8] = {70.500946, 62.4998512, 55.503521,
                                    49.4965019, 42.8909683, 39.1084328,
                                    24.5274048, 19.4694214};
            const double dist[7] = {8.00109482, 6.99633026, 6.00701904,
                                    6.6055336, 3.78253555, 14.581028,
                                    5.0579834};
            for (int i = 0; i < 8; ++i)
                fails += checkRow("pos row", pos.edges[size_t(i)].row, rows[i]);
            for (int i = 0; i < 7; ++i)
                fails += checkRow("pos distance", pos.distance[size_t(i)],
                                  dist[i]);
        }
    }

    // measure_pairs：暗带 4 对，亮带 3 对。
    {
        const hv::MeasurePairsResult neg = hv::measurePairs(
            img, handle, 1.5, 20, "negative", hv::MetrologySelect::All);
        if (neg.first.size() != 4 || neg.second.size() != 4 ||
            neg.intraDistance.size() != 4 || neg.interDistance.size() != 3)
        {
            std::printf("FAIL measure_pairs negative counts\n");
            ++fails;
        }
        else
        {
            const double first[4] = {70.500946, 55.503521, 42.8909683,
                                     24.5274048};
            const double second[4] = {62.4998512, 49.4965019, 39.1084328,
                                      19.4694214};
            const double intra[4] = {8.00109482, 6.00701904, 3.78253555,
                                     5.0579834};
            const double inter[3] = {6.99633026, 6.6055336, 14.581028};
            for (int i = 0; i < 4; ++i)
            {
                fails += checkRow("pair first", neg.first[size_t(i)].row,
                                  first[i]);
                fails += checkRow("pair second", neg.second[size_t(i)].row,
                                  second[i]);
                fails += checkRow("pair intra", neg.intraDistance[size_t(i)],
                                  intra[i]);
            }
            for (int i = 0; i < 3; ++i)
                fails += checkRow("pair inter", neg.interDistance[size_t(i)],
                                  inter[i]);
        }

        const hv::MeasurePairsResult posp = hv::measurePairs(
            img, handle, 1.5, 20, "positive", hv::MetrologySelect::All);
        if (posp.first.size() != 3)
        {
            std::printf("FAIL measure_pairs positive count: %zu\n",
                        posp.first.size());
            ++fails;
        }
        else
        {
            const double first[3] = {62.4998512, 49.4965019, 39.1084328};
            for (int i = 0; i < 3; ++i)
                fails += checkRow("positive first",
                                  posp.first[size_t(i)].row, first[i]);
        }
    }

    // select=first/last 作用在边缘/对上。
    {
        const hv::MeasurePosResult f =
            hv::measurePos(img, handle, 1.5, 20,
                           hv::MetrologyTransition::All, hv::MetrologySelect::First);
        if (f.edges.size() != 1 || !f.distance.empty())
        {
            std::printf("FAIL measure_pos select first\n");
            ++fails;
        }
        else
            fails += checkRow("pos first", f.edges[0].row, 70.500946);

        const hv::MeasurePairsResult l =
            hv::measurePairs(img, handle, 1.5, 20, "negative",
                             hv::MetrologySelect::Last);
        if (l.first.size() != 1 || !l.interDistance.empty())
        {
            std::printf("FAIL measure_pairs select last\n");
            ++fails;
        }
        else
            fails += checkRow("pair last", l.first[0].row, 24.5274048);
    }

    // 图像尺寸必须与 gen 时一致。
    {
        hv::Image other = hv::Image::create(hv::PixelType::Byte, w - 10, h);
        bool threw = false;
        try
        {
            hv::measurePos(other, handle, 1.5, 20,
                           hv::MetrologyTransition::All, hv::MetrologySelect::All);
        }
        catch (const std::invalid_argument&)
        {
            threw = true;
        }
        if (!threw)
        {
            std::printf("FAIL measure: accepted mismatched image size\n");
            ++fails;
        }
    }

    // 任意角度：第 2 次调用起使用预计算采样表，结果须与通用路径一致。
    {
        const int hr = hv::genMeasureRectangle2(
            50, 100, 1.8707963267948966, 45, 5, w, h,
            hv::MetrologyInterpolation::Bilinear);
        const hv::MeasurePosResult a = hv::measurePos(
            img, hr, 1.5, 20, hv::MetrologyTransition::All,
            hv::MetrologySelect::All);
        const hv::MeasurePosResult b = hv::measurePos(
            img, hr, 1.5, 20, hv::MetrologyTransition::All,
            hv::MetrologySelect::All);
        if (a.edges.size() != b.edges.size() || a.edges.empty())
        {
            std::printf("FAIL measure plan: count mismatch %zu/%zu\n",
                        a.edges.size(), b.edges.size());
            ++fails;
        }
        else
        {
            for (size_t i = 0; i < a.edges.size(); ++i)
                if (std::fabs(a.edges[i].row - b.edges[i].row) > 0.01 ||
                    std::fabs(a.edges[i].column - b.edges[i].column) > 0.01)
                {
                    std::printf("FAIL measure plan: point %zu differs\n", i);
                    ++fails;
                    break;
                }
        }
        const hv::MeasureObject* mo = hv::MeasureStore::instance().get(hr);
        if (!mo || !mo->plan || !mo->plan->valid)
        {
            std::printf("FAIL measure plan: not built\n");
            ++fails;
        }
        hv::closeMeasure(hr);
    }
    // 近轴角度走快速路径，不建表。
    {
        const int hn = hv::genMeasureRectangle2(
            50, 100, 1.5707963267948966, 45, 5, w, h,
            hv::MetrologyInterpolation::Bilinear);
        hv::measurePos(img, hn, 1.5, 20, hv::MetrologyTransition::All,
                       hv::MetrologySelect::All);
        hv::measurePos(img, hn, 1.5, 20, hv::MetrologyTransition::All,
                       hv::MetrologySelect::All);
        const hv::MeasureObject* mo = hv::MeasureStore::instance().get(hn);
        if (mo && mo->plan)
        {
            std::printf("FAIL measure plan: built for axis-like angle\n");
            ++fails;
        }
        hv::closeMeasure(hn);
    }

    // close_measure 之后 handle 失效。
    if (!hv::closeMeasure(handle))
    {
        std::printf("FAIL measure: close\n");
        ++fails;
    }
    bool threw = false;
    try
    {
        hv::measurePos(img, handle, 1.5, 20, hv::MetrologyTransition::All,
                       hv::MetrologySelect::All);
    }
    catch (const std::invalid_argument&)
    {
        threw = true;
    }
    if (!threw)
    {
        std::printf("FAIL measure: closed handle still usable\n");
        ++fails;
    }
    return fails;
}

// 模糊测量：与 HALCON 20.11 fuzzy_measure_* 探针对拍。
int fuzzyMeasureTest()
{
    const int w = 200, h = 100;
    auto makeImage = [&](const std::vector<std::array<int, 3>>& rows) {
        hv::Image img = hv::Image::create(hv::PixelType::Byte, w, h);
        cv::Mat& pix = img.plane0();
        pix.setTo(200);
        for (const auto& rv : rows)
            for (int r = rv[0]; r <= rv[1]; ++r)
                for (int c = 0; c < w; ++c)
                    pix.at<uint8_t>(r, c) = uint8_t(rv[2]);
        return img;
    };
    // 4 条对比度不同的边缘（row 89.5/79.5/69.5/59.5）。
    const hv::Image steps = makeImage({{80, 89, 100}, {70, 79, 150}, {60, 69, 30}});
    // 4 根暗带（20-24、40-42、50-70，其中 56-62 为亮带）-> 8 条边缘。
    const hv::Image bands =
        makeImage({{20, 24, 40}, {40, 42, 40}, {50, 70, 40}, {56, 62, 200}});

    int fails = 0;
    auto checkNear = [&](const char* what, double got, double expected,
                         double tol) {
        if (std::fabs(got - expected) > tol)
        {
            std::printf("FAIL fuzzy %s: %.5f expected %.5f\n", what, got,
                        expected);
            return 1;
        }
        return 0;
    };
    auto checkScores = [&](const hv::FuzzyMeasurePosResult& r,
                           const double* expected, int n, double tol) {
        int f = 0;
        if (int(r.fuzzyScore.size()) != n)
            return 1;
        for (int i = 0; i < n; ++i)
            f += checkNear("score", r.fuzzyScore[size_t(i)], expected[i], tol);
        return f;
    };

    hv::MeasureStore::instance().clear();
    const int hs = hv::genMeasureRectangle2(
        50, 100, 1.5707963267948966, 45, 3, w, h,
        hv::MetrologyInterpolation::Bilinear);

    // position / position_center / position_end（HALCON 真值）。
    {
        hv::setFuzzyMeasure(hs, "position", {-90, 90}, {0, 1});
        const double expPos[4] = {0.530545, 0.586105, 0.641662, 0.697222};
        fails += checkScores(hv::fuzzyMeasurePos(steps, hs, 1.5, 20, 0,
                                                 hv::MetrologyTransition::All),
                             expPos, 4, 1e-3);
        hv::resetFuzzyMeasure(hs, "position");

        hv::setFuzzyMeasure(hs, "position_center", {-90, 90}, {0, 1});
        const double expCenter[4] = {0.277767, 0.333327, 0.388884, 0.444444};
        fails += checkScores(hv::fuzzyMeasurePos(steps, hs, 1.5, 20, 0,
                                                 hv::MetrologyTransition::All),
                             expCenter, 4, 1e-3);
        hv::resetFuzzyMeasure(hs, "position_center");

        hv::setFuzzyMeasure(hs, "position_end", {-90, 90}, {0, 1});
        const double expEnd[4] = {0.024989, 0.080550, 0.136106, 0.191667};
        fails += checkScores(hv::fuzzyMeasurePos(steps, hs, 1.5, 20, 0,
                                                 hv::MetrologyTransition::All),
                             expEnd, 4, 1e-3);
        hv::resetFuzzyMeasure(hs, "position_end");
    }

    // contrast + FuzzyThresh：0.6 滤掉对比度 50 的边缘 -> 3 条，距离 20/10。
    {
        hv::setFuzzyMeasure(hs, "contrast", {0, 25, 50, 100, 255},
                            {0, 0.25, 0.5, 1, 1});
        const hv::FuzzyMeasurePosResult r = hv::fuzzyMeasurePos(
            steps, hs, 1.5, 20, 0.6, hv::MetrologyTransition::All);
        if (r.edges.size() != 3 || r.distance.size() != 2)
        {
            std::printf("FAIL fuzzy contrast counts\n");
            ++fails;
        }
        else
        {
            fails += checkNear("contrast d0", r.distance[0], 20.001, 0.05);
            fails += checkNear("contrast d1", r.distance[1], 10.001, 0.05);
            fails += checkNear("contrast s0", r.fuzzyScore[0], 0.987, 0.03);
            fails += checkNear("contrast s1", r.fuzzyScore[1], 1.0, 0.03);
        }
        // 同类型再设置一次 = 替换（这里全部权重 0）。
        hv::setFuzzyMeasure(hs, "contrast", {0, 1}, {0, 0});
        const hv::FuzzyMeasurePosResult r0 = hv::fuzzyMeasurePos(
            steps, hs, 1.5, 20, 0, hv::MetrologyTransition::All);
        if (r0.edges.size() != 4)
        {
            std::printf("FAIL fuzzy contrast replace\n");
            ++fails;
        }
        hv::resetFuzzyMeasure(hs, "contrast");
        hv::closeMeasure(hs);
    }

    const int hb = hv::genMeasureRectangle2(
        50, 100, 1.5707963267948966, 45, 5, w, h,
        hv::MetrologyInterpolation::Bilinear);

    // size 函数：贪心配对选中 (70.5,49.5) 与 (42.9,19.5) 两对。
    {
        hv::setFuzzyMeasure(hb, "size", {0, 10, 20, 40}, {0, 0.5, 1, 0});
        const hv::FuzzyMeasurePairsResult r =
            hv::fuzzyMeasurePairs(bands, hb, 1.5, 20, 0, "negative");
        if (r.first.size() != 2)
        {
            std::printf("FAIL fuzzy pairs size count %zu\n", r.first.size());
            ++fails;
        }
        else
        {
            fails += checkNear("pair0 first", r.first[0].row, 70.5009, 0.1);
            fails += checkNear("pair0 second", r.second[0].row, 49.4965, 0.1);
            fails += checkNear("pair0 score", r.fuzzyScore[0], 0.94978, 0.01);
            fails += checkNear("pair0 intra", r.intraDistance[0], 21.0044,
                               0.05);
            fails += checkNear("pair1 first", r.first[1].row, 42.8910, 0.1);
            fails += checkNear("pair1 second", r.second[1].row, 19.4694, 0.1);
            fails += checkNear("pair1 score", r.fuzzyScore[1], 0.82892, 0.01);
            fails += checkNear("pair1 intra", r.intraDistance[1], 23.4215,
                               0.05);
            fails += checkNear("pair0 center", r.centerRow[0], 59.9987, 0.1);
        }

        // pairing：NumPairs=0 返回全部 10 个候选，NumPairs=2 取前二。
        const hv::FuzzyMeasurePairingResult all = hv::fuzzyMeasurePairing(
            bands, hb, 1.5, 20, 0, "negative", "no_restriction", 0);
        if (all.first.size() != 10)
        {
            std::printf("FAIL fuzzy pairing all count %zu\n", all.first.size());
            ++fails;
        }
        const hv::FuzzyMeasurePairingResult top = hv::fuzzyMeasurePairing(
            bands, hb, 1.5, 20, 0, "negative", "no_restriction", 2);
        if (top.first.size() != 2)
        {
            std::printf("FAIL fuzzy pairing top count %zu\n", top.first.size());
            ++fails;
        }
        else
        {
            fails += checkNear("pairing top0", top.fuzzyScore[0], 0.94978,
                               0.01);
            fails += checkNear("pairing top1", top.fuzzyScore[1], 0.82892,
                               0.01);
        }

        // 归一化 size（PairSize=8，三角函数）。
        hv::resetFuzzyMeasure(hb, "size");
        hv::setFuzzyMeasureNormPair(hb, 8, "size", {0.7, 1, 1.3}, {0, 1, 0});
        const hv::FuzzyMeasurePairsResult nr =
            hv::fuzzyMeasurePairs(bands, hb, 1.5, 20, 0, "negative");
        if (nr.first.size() != 4)
        {
            std::printf("FAIL fuzzy norm size count %zu\n", nr.first.size());
            ++fails;
        }
        else
        {
            fails += checkNear("norm0 score", nr.fuzzyScore[0], 0.99954, 0.01);
            fails += checkNear("norm1 score", nr.fuzzyScore[1], 0.16959, 0.01);
            fails += checkNear("norm1 intra", nr.intraDistance[1], 6.0070,
                               0.05);
        }
        hv::resetFuzzyMeasure(hb, "size");

        // 没有模糊函数时退化为相邻配对，分数为 1。
        const hv::FuzzyMeasurePairsResult adj =
            hv::fuzzyMeasurePairs(bands, hb, 1.5, 20, 0, "negative");
        if (adj.first.size() != 4)
        {
            std::printf("FAIL fuzzy pairs no set count %zu\n",
                        adj.first.size());
            ++fails;
        }
        else
            fails += checkNear("no set score", adj.fuzzyScore[0], 1.0, 1e-9);
        hv::closeMeasure(hb);
    }

    hv::MeasureStore::instance().clear();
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
    fails += measureOpsTest();
    fails += fuzzyMeasureTest();
    std::printf("metrology: %d failure(s)\n", fails);
    return fails ? 1 : 0;
}
