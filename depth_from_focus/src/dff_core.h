#pragma once

#include <opencv2/core.hpp>

#include <vector>

namespace dff {

enum class Filter {
    Highpass,         // HALCON highpass: |n_8_isotropic Laplacian|
    Bandpass,         // HALCON bandpass: (|gx| + |gy|) / 2
    HighpassCompass,  // HALCON highpass_compass: 4 directional 2nd differences
};

enum class Selection {
    Local,
    NextMaximum,
};

struct Options {
    Filter filter = Filter::Highpass;
    // Optional mean smoothing of the focus response. 0 means disabled.
    // Even values are bumped to the next odd value, like HALCON.
    int maskWidth = 0;
    int maskHeight = 0;
    bool interpolation = false;  // HALCON's internal 'interpolation' modifier
    int interpMode = 1;          // 0: sym+threshold, 1: sym, 2: start+threshold, 3: start
    Selection selection = Selection::NextMaximum;
    int threads = 0;             // 0: auto
};

struct Result {
    // CV_8U for Local/NextMaximum, CV_32F for interpolation.
    cv::Mat depth;
    // Always CV_8U.
    cv::Mat confidence;
};

// layers: CV_8U, single-channel, same size. Channel order is focus order.
Result depthFromFocus(const std::vector<cv::Mat>& layers, const Options& opt);

// Exposed for numerical comparison with HALCON.
cv::Mat focusResponse(const cv::Mat& layer, Filter filter);
cv::Mat meanFilterInt16(const cv::Mat& src, int maskWidth, int maskHeight);

// HALCON select_grayvalues_from_channels with a byte index image.
// channels: N planar CV_8U images of equal size (must be continuous);
// index: CV_8U, same size.  out(p) = channels[min(index(p), N-1)](p), i.e.
// indexes >= N are clamped to the last channel like HALCON does.
cv::Mat selectGrayvaluesFromChannels(const std::vector<cv::Mat>& channels,
                                     const cv::Mat& index, int threads = 0);

}  // namespace dff
