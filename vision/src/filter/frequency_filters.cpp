#include "frequency_filters.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace hv {

namespace {

Image idealFrequencyFilter(double frequency, const std::string& norm,
                           const std::string& mode, int width, int height,
                           bool highpass)
{
    if (width <= 0 || height <= 0)
        throw std::invalid_argument("frequency filter: Width/Height must be > 0");
    if (frequency < 0.0)
        throw std::invalid_argument("frequency filter: Frequency must be >= 0");
    if (mode != "dc_center" && mode != "dc_edge")
        throw std::invalid_argument(
            "frequency filter: only dc_center/dc_edge modes are implemented");
    if (norm != "none" && norm != "n")
        throw std::invalid_argument(
            "frequency filter: Norm must be none or n");
    const double cutoff = frequency * std::max(width, height) / 2.0;
    const double scale =
        norm == "n" ? 1.0 / (double(width) * double(height)) : 1.0;
    Image out = Image::create(PixelType::Float, width, height, false);
    float* p = out.plane0().ptr<float>(0);
    const int centerR = height / 2;
    const int centerC = width / 2;
    const int halfR = (height + 1) / 2;
    const int halfC = (width + 1) / 2;
    for (int r = 0; r < height; ++r)
        for (int c = 0; c < width; ++c)
        {
            int fr = 0, fc = 0;
            if (mode == "dc_center")
            {
                fr = r - centerR;
                fc = c - centerC;
            }
            else
            {
                fr = r < halfR ? r : r - height;
                fc = c < halfC ? c : c - width;
            }
            const double d = std::sqrt(double(fr) * fr + double(fc) * fc);
            const bool inside = d <= cutoff;
            const bool pass = highpass ? !inside : inside;
            p[size_t(r) * width + size_t(c)] = pass ? float(scale) : 0.0f;
        }
    return out;
}

} // namespace

Image genLowpass(double frequency, const std::string& norm,
                 const std::string& mode, int width, int height)
{
    return idealFrequencyFilter(frequency, norm, mode, width, height, false);
}

Image genHighpass(double frequency, const std::string& norm,
                  const std::string& mode, int width, int height)
{
    return idealFrequencyFilter(frequency, norm, mode, width, height, true);
}

} // namespace hv
