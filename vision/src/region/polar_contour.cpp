#include "polar_contour.h"

#include <cmath>
#include <stdexcept>

namespace hv {

std::vector<XldCont> polarTransContourXld(
    const std::vector<XldCont>& contours, double row, double column,
    double angleStart, double angleEnd, double radiusStart, double radiusEnd,
    int width, int height)
{
    if (width <= 0 || height <= 0)
        throw std::invalid_argument(
            "polar_trans_contour_xld: Width/Height must be > 0");
    if (std::fabs(angleEnd - angleStart) < 1e-15)
        throw std::invalid_argument(
            "polar_trans_contour_xld: angle range is empty");
    if (std::fabs(radiusEnd - radiusStart) < 1e-15)
        throw std::invalid_argument(
            "polar_trans_contour_xld: radius range is empty");
    std::vector<XldCont> out;
    out.reserve(contours.size());
    for (const XldCont& c : contours)
    {
        const std::vector<cv::Point2f> pts = c.toPoints();
        std::vector<float> xs, ys;
        xs.reserve(pts.size());
        ys.reserve(pts.size());
        for (const cv::Point2f& p : pts)
        {
            const double dx = p.x - column;
            const double dy = row - p.y;
            const double radius = std::sqrt(dx * dx + dy * dy);
            double angle = std::atan2(dy, dx);
            double orow =
                (radius - radiusStart) / (radiusEnd - radiusStart) *
                double(height - 1);
            double ocol =
                (angle - angleStart) / (angleEnd - angleStart) *
                double(width - 1);
            xs.push_back(float(ocol));
            ys.push_back(float(orow));
        }
        out.emplace_back(xs, ys, c.closed());
    }
    return out;
}

std::vector<XldCont> polarTransContourXldInv(
    const std::vector<XldCont>& contours, double row, double column,
    double angleStart, double angleEnd, double radiusStart, double radiusEnd,
    int widthIn, int heightIn, int width, int height)
{
    (void)width;
    (void)height;
    if (widthIn <= 0 || heightIn <= 0)
        throw std::invalid_argument(
            "polar_trans_contour_xld_inv: WidthIn/HeightIn must be > 0");
    if (std::fabs(angleEnd - angleStart) < 1e-15)
        throw std::invalid_argument(
            "polar_trans_contour_xld_inv: angle range is empty");
    if (std::fabs(radiusEnd - radiusStart) < 1e-15)
        throw std::invalid_argument(
            "polar_trans_contour_xld_inv: radius range is empty");
    std::vector<XldCont> out;
    out.reserve(contours.size());
    for (const XldCont& c : contours)
    {
        const std::vector<cv::Point2f> pts = c.toPoints();
        std::vector<float> xs, ys;
        xs.reserve(pts.size());
        ys.reserve(pts.size());
        for (const cv::Point2f& p : pts)
        {
            const double radius =
                radiusStart + p.y / double(heightIn - 1) *
                                  (radiusEnd - radiusStart);
            const double angle =
                angleStart + p.x / double(widthIn - 1) *
                                 (angleEnd - angleStart);
            const double orow = row - radius * std::sin(angle);
            const double ocol = column + radius * std::cos(angle);
            xs.push_back(float(ocol));
            ys.push_back(float(orow));
        }
        out.emplace_back(xs, ys, c.closed());
    }
    return out;
}

} // namespace hv
