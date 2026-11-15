// hv::Region / Image / XldCont / ImageTuple 自检。
#include "test_cli.h"

#include "hv_types.h"
#include "region_bridge.h"

#include <opencv2/core.hpp>

#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

int g_failures = 0;

void check(bool ok, const char* name, const std::string& detail = std::string())
{
    if (ok)
        std::printf("PASS %s\n", name);
    else
    {
        std::printf("FAIL %s", name);
        if (!detail.empty())
            std::printf(" (%s)", detail.c_str());
        std::printf("\n");
        ++g_failures;
    }
}

template <typename F>
bool throwsInvalid(F&& f)
{
    try
    {
        f();
    }
    catch (const std::invalid_argument&)
    {
        return true;
    }
    catch (...)
    {
        return false;
    }
    return false;
}

template <typename F>
bool throwsOutOfRange(F&& f)
{
    try
    {
        f();
    }
    catch (const std::out_of_range&)
    {
        return true;
    }
    catch (...)
    {
        return false;
    }
    return false;
}

template <typename F>
bool throwsOverflow(F&& f)
{
    try
    {
        f();
    }
    catch (const std::overflow_error&)
    {
        return true;
    }
    catch (...)
    {
        return false;
    }
    return false;
}

bool near(double a, double b, double eps = 1e-9)
{
    return std::fabs(a - b) <= eps;
}

void testRegion()
{
    // 矩形
    {
        hv::Region r = hv::Region::rectangle(2, 2, 10, 10);
        check(r.area() == 81, "region.rectangle.area");
        const hv::BBox b = r.bbox();
        check(b.row1 == 2 && b.col1 == 2 && b.row2 == 10 && b.col2 == 10,
              "region.rectangle.bbox");
        check(r.isRectangle(), "region.rectangle.isRectangle");
        check(r.runCount() == 9, "region.rectangle.runCount");
        check(r.contains(2, 2) && r.contains(10, 10) && !r.contains(1, 1) &&
                  !r.contains(11, 10),
              "region.rectangle.contains");
        cv::Mat m = r.toMask(12, 12);
        check(cv::countNonZero(m) == 81, "region.rectangle.toMask");
        check(m.at<uint8_t>(2, 2) == 255 && m.at<uint8_t>(1, 1) == 0,
              "region.rectangle.toMask.values");
    }

    // 参数交换
    {
        hv::Region a = hv::Region::rectangle(10, 10, 2, 2);
        hv::Region b = hv::Region::rectangle(2, 2, 10, 10);
        check(a == b, "region.rectangle.swapped");
    }

    // fromMask / toMask 往返
    {
        cv::Mat mask = cv::Mat::zeros(8, 10, CV_8U);
        mask(cv::Rect(1, 1, 2, 3)).setTo(1); // rows 1..3, cols 1..2
        mask(cv::Rect(1, 4, 5, 3)).setTo(1); // rows 4..6, cols 1..5
        hv::Region r = hv::Region::fromMask(mask);
        check(r.area() == 21, "region.fromMask.area");
        const hv::BBox b = r.bbox();
        check(b.row1 == 1 && b.col1 == 1 && b.row2 == 6 && b.col2 == 5,
              "region.fromMask.bbox");
        check(!r.isRectangle(), "region.fromMask.notRectangle");
        cv::Mat back = r.toMask(10, 8);
        bool same = back.size() == mask.size();
        for (int y = 0; same && y < mask.rows; ++y)
            for (int x = 0; same && x < mask.cols; ++x)
                same = ((mask.at<uint8_t>(y, x) != 0) ==
                        (back.at<uint8_t>(y, x) != 0));
        check(same, "region.fromMask.roundtrip");
    }

    // 乱序 addRun 惰性归一化
    {
        hv::Region r;
        r.addRun(5, 0, 2);
        r.addRun(3, 1, 1);
        r.addRun(3, 3, 3);
        check(!r.isNormalized(), "region.addRun.unsorted.flag");
        check(r.runCount() == 3, "region.addRun.normalized.count");
        check(r.area() == 5, "region.addRun.area");
        const hv::BBox b = r.bbox();
        check(b.row1 == 3 && b.col1 == 0 && b.row2 == 5 && b.col2 == 3,
              "region.addRun.bbox");
    }

    // 同行相邻段合并
    {
        hv::Region r;
        r.addRun(1, 0, 2);
        r.addRun(1, 3, 5);
        check(r.runCount() == 1, "region.addRun.merge.count");
        check(r.area() == 6, "region.addRun.merge.area");
        check(r.runs().front().cb == 0 && r.runs().front().ce == 5,
              "region.addRun.merge.range");
    }

    // clip / translate
    {
        hv::Region r = hv::Region::rectangle(-2, -1, 3, 4);
        hv::Region c = r.clipped(10, 10);
        const hv::BBox b = c.bbox();
        check(c.area() == 20 && b.row1 == 0 && b.col1 == 0 &&
                  b.row2 == 3 && b.col2 == 4,
              "region.clipped");

        hv::Region t = hv::Region::rectangle(1, 1, 2, 2).translated(2, 3);
        const hv::BBox tb = t.bbox();
        check(tb.row1 == 3 && tb.col1 == 4 && tb.row2 == 4 && tb.col2 == 5,
              "region.translated");
    }

    // 非连续 Mat（ROI）
    {
        cv::Mat big = cv::Mat::zeros(10, 20, CV_8U);
        big(cv::Rect(2, 2, 6, 6)).setTo(1);
        cv::Mat roi = big(cv::Rect(2, 2, 6, 6));
        check(!roi.isContinuous(), "region.fromMask.roi.noncontinuous");
        hv::Region r = hv::Region::fromMask(roi);
        check(r.area() == 36 && r.bbox().row1 == 0 &&
                  r.bbox().col2 == 5 && r.isRectangle(),
              "region.fromMask.roi");
    }

    // 空 region
    {
        hv::Region r;
        check(r.empty() && r.area() == 0 && r.bbox().empty() &&
                  !r.isRectangle(),
              "region.empty");
        cv::Mat m = r.toMask(4, 4);
        check(cv::countNonZero(m) == 0, "region.empty.mask");
    }

    // int32 大坐标（HALCON XL）
    {
        hv::Region r = hv::Region::rectangle(0, 1000000, 3, 1000000);
        check(r.area() == 4 && r.bbox().col1 == 1000000 &&
                  r.bbox().col2 == 1000000 && r.isRectangle(),
              "region.int32.large_coord");
        cv::Mat m = r.toMask(1000001, 4);
        check(cv::countNonZero(m) == 4, "region.int32.large_mask");

        hv::Region tall = hv::Region::rectangle(0, 0, 100000, 3);
        check(tall.area() == 400004 && tall.bbox().height() == 100001,
              "region.int32.large_area");

        hv::Region span;
        span.addRun(0, hv::kMinCoord, hv::kMaxCoord);
        check(span.bbox().width() == (int64_t(1) << 31),
              "region.int32.max_span");
        check(throwsOverflow([&] { span.bboxRect(); }),
              "region.bboxRect.overflow");
        check(throwsOutOfRange([&] {
                  hv::Region::rectangle(0, 0, 1, 1)
                      .translated(hv::kMaxCoord, 0);
              }),
              "region.translate.overflow");
    }

    // 越界/非法参数
    check(throwsOutOfRange([] {
              hv::Region::rectangle(0, 0, hv::kMaxDim + 1, 1);
          }),
          "region.range.throw");
    check(throwsInvalid([] { hv::Run(0, 5, 4); }), "region.run.invalid.throw");
}

void testImage()
{
    {
        hv::Image img = hv::Image::create(hv::PixelType::Byte, 4, 3);
        check(img.width() == 4 && img.height() == 3 &&
                  img.bytesPerPixel() == 1 &&
                  img.type() == hv::PixelType::Byte,
              "image.create.byte");
        check(img.plane0().type() == CV_8U && img.plane0().isContinuous(),
              "image.create.byte.mat");
        img.plane0().at<uint8_t>(0, 0) = 7;
        check(img.rowPtr(0)[0] == 7, "image.rowPtr");
    }

    {
        hv::Image img = hv::Image::create(hv::PixelType::Float, 4, 3);
        img.fill(3.5);
        check(img.plane0().type() == CV_32F && img.bytesPerPixel() == 4 &&
                  img.plane0().at<float>(0, 0) == 3.5f,
              "image.create.float.fill");
    }

    {
        hv::Image c = hv::Image::create(hv::PixelType::Complex, 2, 2);
        check(c.plane0().type() == CV_32FC2 && c.channels() == 2 &&
                  c.bytesPerPixel() == 8,
              "image.create.complex");
    }
    {
        hv::Image v = hv::Image::create(hv::PixelType::VectorField, 2, 2);
        check(v.plane0().type() == CV_32F && v.plane1().type() == CV_32F &&
                  v.bytesPerPixel() == 8 && v.isVectorField(),
              "image.create.vector_field");
    }
    check(throwsInvalid([] {
              hv::Image::create(hv::PixelType::Int8, 2, 2);
          }),
          "image.create.int8.throw");
    check(throwsInvalid([] {
              hv::Image::create(hv::PixelType::Byte, 0, 3);
          }),
          "image.create.zero_dim.throw");
    check(throwsOutOfRange([] {
              hv::Image::create(hv::PixelType::Byte, hv::kMaxDim + 1, 1);
          }),
          "image.create.too_large.throw");
    {
        hv::Image wide = hv::Image::create(hv::PixelType::Byte, 1000000, 1);
        check(wide.width() == 1000000 && wide.height() == 1 &&
                  wide.pixelCount() == 1000000,
              "image.int32.large_width");
    }

    // fromMat + clone
    {
        cv::Mat m = (cv::Mat_<uint8_t>(2, 3) << 1, 2, 3, 4, 5, 6);
        hv::Image a = hv::Image::fromMat(m);
        hv::Image b = a.clone();
        b.plane0().setTo(9);
        check(a.plane0().at<uint8_t>(0, 0) == 1 &&
                  b.plane0().at<uint8_t>(0, 0) == 9,
              "image.clone.independent");
        check(a.type() == hv::PixelType::Byte, "image.fromMat.type");
    }

    // 非连续 Mat 自动 clone
    {
        cv::Mat big = cv::Mat::zeros(10, 20, CV_8U);
        big(cv::Rect(2, 2, 4, 3)).setTo(5);
        cv::Mat roi = big(cv::Rect(2, 2, 4, 3));
        hv::Image img = hv::Image::fromMat(roi);
        check(img.plane0().isContinuous() && img.width() == 4 &&
                  img.height() == 3 &&
                  img.plane0().at<uint8_t>(0, 0) == 5,
              "image.fromMat.noncontinuous");
        check(throwsInvalid([&] {
                  hv::Image::wrap(roi, hv::PixelType::Byte);
              }),
              "image.wrap.noncontinuous.throw");
    }

    // 类型转换
    {
        cv::Mat m8 = (cv::Mat_<uint8_t>(1, 2) << 3, 4);
        hv::Image f = hv::Image::fromMat(m8, hv::PixelType::Float);
        check(f.type() == hv::PixelType::Float &&
                  f.plane0().at<float>(0, 0) == 3.0f,
              "image.fromMat.convert.float");

        hv::Image sat = hv::Image::fromMat(
            cv::Mat(1, 1, CV_32F, cv::Scalar(300.0f)));
        hv::Image b = sat.convert(hv::PixelType::Byte);
        check(b.plane0().at<uint8_t>(0, 0) == 255,
              "image.convert.saturate");
    }

    // fromPlanes 校验
    {
        cv::Mat p0 = cv::Mat::zeros(2, 2, CV_32F);
        cv::Mat p1 = cv::Mat::zeros(3, 2, CV_32F);
        check(throwsInvalid([&] { hv::Image::fromPlanes(p0, p1); }),
              "image.fromPlanes.mismatch.throw");
    }

    // ImageTuple
    {
        hv::Image a = hv::Image::create(hv::PixelType::Byte, 4, 3);
        hv::Image b = hv::Image::create(hv::PixelType::Byte, 4, 3);
        hv::Image c = hv::Image::create(hv::PixelType::Byte, 4, 3);
        hv::ImageTuple t;
        t.addChannel(a);
        t.addChannel(b);
        t.addChannel(c);
        check(t.channelCount() == 3 && t.width() == 4 && t.height() == 3 &&
                  !t.hasDomain(),
              "imagetuple.channels");
        hv::Region d = t.effectiveDomain();
        check(d.area() == 12 && d.isRectangle(),
              "imagetuple.effective_domain");
        t.setDomain(hv::Region::rectangle(1, 1, 2, 2));
        check(t.hasDomain() && t.domain().area() == 4,
              "imagetuple.set_domain");
        check(throwsInvalid([&] {
                  t.addChannel(hv::Image::create(hv::PixelType::Byte, 5, 3));
              }),
              "imagetuple.size_mismatch.throw");

        hv::ImageTuple t2 =
            hv::ImageTuple::fromImage(hv::Image::create(hv::PixelType::Byte, 4, 3),
                                      true);
        check(t2.hasDomain() && t2.domain().area() == 12,
              "imagetuple.fromImage.full_domain");

        hv::ImageTuple emptyT;
        check(emptyT.effectiveDomain().empty(), "imagetuple.empty.domain");
    }
}

void testXldCont()
{
    {
        hv::XldCont c(std::vector<float>{0.f, 3.f, 3.f},
                      std::vector<float>{0.f, 0.f, 4.f}, false);
        check(c.size() == 3, "xld.size");
        check(near(c.length(), 7.0), "xld.length.open");
        check(near(c.area(), 6.0), "xld.area");
        const cv::Rect2f b = c.bounds();
        check(b.x == 0 && b.y == 0 && b.width == 3 && b.height == 4,
              "xld.bounds");
        c.setClosed(true);
        check(near(c.length(), 12.0), "xld.length.closed");
    }

    // Mat 往返
    {
        cv::Mat m = (cv::Mat_<float>(3, 2) << 0, 0, 3, 0, 3, 4);
        hv::XldCont c = hv::XldCont::fromMat(m);
        check(c.size() == 3 && c.x(1) == 3 && c.y(2) == 4,
              "xld.fromMat.Nx2");
        cv::Mat out = c.toMat();
        check(out.rows == 3 && out.cols == 2 &&
                  out.at<float>(2, 1) == 4.0f,
              "xld.toMat");

        cv::Mat m2(3, 1, CV_32FC2);
        m2.at<cv::Vec2f>(0, 0) = cv::Vec2f(1, 2);
        m2.at<cv::Vec2f>(1, 0) = cv::Vec2f(3, 4);
        m2.at<cv::Vec2f>(2, 0) = cv::Vec2f(5, 6);
        hv::XldCont c2 = hv::XldCont::fromMat(m2);
        check(c2.size() == 3 && c2.x(2) == 5 && c2.y(2) == 6,
              "xld.fromMat.Nx1C2");

        cv::Mat m64 = (cv::Mat_<double>(1, 2) << 1.5, 2.5);
        hv::XldCont c64 = hv::XldCont::fromMat(m64);
        check(c64.size() == 1 && c64.x(0) == 1.5f && c64.y(0) == 2.5f,
              "xld.fromMat.float64");
    }

    // 点属性：push_back 自动补 0
    {
        hv::XldCont c(std::vector<float>{0.f, 1.f},
                      std::vector<float>{0.f, 1.f});
        c.setPointAttrib("edge_amp", std::vector<float>{1.f, 2.f});
        c.push_back(2.f, 2.f);
        const std::vector<float>* a = c.pointAttrib("edge_amp");
        check(a && a->size() == 3 && (*a)[2] == 0.0f,
              "xld.point_attrib.push_back");
        check(throwsInvalid([&] {
                  c.setPointAttrib("bad", std::vector<float>{1.f});
              }),
              "xld.point_attrib.size.throw");
        c.setGlobalAttrib("score", std::vector<double>{0.5});
        check(c.globalAttrib("score") &&
                  c.globalAttrib("score")->size() == 1,
              "xld.global_attrib");
    }

    // 变换
    {
        hv::XldCont c(std::vector<float>{0.f, 1.f},
                      std::vector<float>{0.f, 1.f});
        c.transform(cv::Matx23f(1, 0, 2, 0, 1, 3));
        check(c.x(0) == 2 && c.y(0) == 3 && c.x(1) == 3 && c.y(1) == 4,
              "xld.transform");
    }

    // append
    {
        hv::XldCont a(std::vector<float>{0.f, 1.f},
                      std::vector<float>{0.f, 1.f});
        hv::XldCont b(std::vector<float>{2.f, 3.f},
                      std::vector<float>{2.f, 3.f});
        a.append(b);
        check(a.size() == 4 && a.x(2) == 2 && a.y(3) == 3,
              "xld.append");
    }

    check(throwsInvalid([] {
              cv::Mat bad = cv::Mat::zeros(3, 3, CV_32F);
              hv::XldCont::fromMat(bad);
          }),
          "xld.fromMat.bad_shape.throw");
    check(hv::XldCont().bounds().width == 0, "xld.empty.bounds");
}

void testMorphBridge()
{
    {
        hv::Region r = hv::Region::rectangle(2, 2, 10, 10);
        match::regionMorph::Region old = hv::toRegionMorph(r);
        check(old.shape == 1 && old.runs.size() == 9,
              "bridge.toRegionMorph.rect");
        auto dilated = match::regionMorph::DilationRectangle1(old, 3, 3);
        hv::Region back = hv::fromRegionMorph(dilated);
        const hv::BBox b = back.bbox();
        check(back.area() == 121 && b.row1 == 1 && b.col1 == 1 &&
                  b.row2 == 11 && b.col2 == 11 && back.isRectangle(),
              "bridge.dilation");
    }

    {
        cv::Mat mask = cv::Mat::zeros(16, 16, CV_8U);
        mask(cv::Rect(2, 3, 5, 4)).setTo(1);
        mask(cv::Rect(8, 9, 3, 3)).setTo(1);
        hv::Region a = hv::Region::fromMask(mask);
        auto old = match::regionMorph::FromMask(mask.data, mask.cols, mask.rows);
        hv::Region b = hv::fromRegionMorph(old);
        check(a.runs() == b.runs(), "bridge.fromMask.runs_equal");
    }
}

} // namespace

int runCoreTypesCli(int argc, char** argv)
{
    (void)argc;
    (void)argv;
    std::setvbuf(stdout, nullptr, _IONBF, 0); // 崩溃时也能看到最后一条
    g_failures = 0;
    std::printf("CORE TYPES start\n");
    testRegion();
    testImage();
    testXldCont();
    testMorphBridge();
    if (g_failures == 0)
        std::printf("CORE TYPES PASS all\n");
    else
        std::printf("CORE TYPES FAIL total=%d\n", g_failures);
    return g_failures == 0 ? 0 : 1;
}
