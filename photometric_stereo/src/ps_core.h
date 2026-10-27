// photometric_stereo 的 C++ 复刻实现（算法自己写，OpenCV 仅用于 I/O 与 DCT/DFT）。
#pragma once

#include <opencv2/opencv.hpp>

#include <string>
#include <vector>

struct PsOptions
{
    std::vector<double> slants;                 // 度
    std::vector<double> tilts;                  // 度
    std::vector<std::string> resultTypes{"all"};// all/gradient/normalized_gradient/albedo/height_field
    std::string method = "poisson";             // poisson/fft_cyclic/rft_cyclic/fft_mirrored/rft_mirrored
    std::string domainSpec;                     // "" | same,row,col,radius | distinct,row,col,radius
    double grayScale = 1.0 / 255.0;             // byte: 1/255, uint2: 1/65535
    std::string fftwPlan = "estimate";          // estimate | measure | patient（仅 FFTW 后端）

    bool wantHeight = false;
    bool wantGradient = false;
    bool wantAlbedo = false;
    bool normalized = false;
    int threads = 0;                            // 0 = OpenCV/OpenMP 默认
};

struct PsOutputs
{
    cv::Mat height;    // CV_32F
    cv::Mat gradRow;   // CV_32F, +x1/x2（HALCON vector_field 的 Row 分量）
    cv::Mat gradCol;   // CV_32F, -x0/x2（HALCON 的 Col 分量）
    cv::Mat albedo;    // CV_32F
    double tGradientMs = 0.0;
    double tHeightMs = 0.0;
};

// imagesRaw: 每幅图为 CV_32F 单通道原始灰度（byte 0..255 或 uint2 0..65535），尺寸一致。
bool runPhotometricStereo(const std::vector<cv::Mat>& imagesRaw, const PsOptions& opt,
                          PsOutputs& out, std::string& err);

// HALCON 参考程序同款 float32 原始格式："PSR1" + int32 W,H,C + float32 数据
bool writePsr1(const cv::Mat& img, const std::string& path);

// 8-bit 预览（1%–99% 拉伸）
bool writePreview(const cv::Mat& img, const std::string& path);
