// HALCON 20.11 derivate_gauss / derivate_vector_field 的 C++ 复刻。
//
// 两者共用同一套“像素积分高斯导数”可分离卷积核：
//   g[n] = Phi((n+0.5)/sigma) - Phi((n-0.5)/sigma)
//   一阶/二阶/三阶核为 g 对 x 的连续导数，最外侧 tap 吸收剩余尾巴。
// 边界使用 BORDER_REFLECT_101（不重复边缘像素），double 累加、float 输出。
#pragma once

#include <opencv2/opencv.hpp>

#include <string>

struct DerivOptions
{
    // 与 HALCON 一致：第一个值是列方向（x）的 sigma，第二个是行方向（y）的 sigma。
    double sigmaCol = 1.0;
    double sigmaRow = 1.0;
    int threads = 0; // 0 = OpenMP 默认
};

// derivate_gauss：src 可为 CV_8U/CV_16U/CV_32F，单通道或多通道。
// component 见 HALCON 文档（none/x/y/xx/xy/yy/xxx/.../gradient/...）。
bool derivateGauss(const cv::Mat& src, const std::string& component,
                   const DerivOptions& opt, cv::Mat& dst, std::string& err);

// derivate_vector_field：row/col 为同一尺寸的 CV_32F 分量图。
// component: curl / divergence / mean_curvature / gauss_curvature。
bool derivateVectorField(const cv::Mat& row, const cv::Mat& col,
                         const std::string& component, const DerivOptions& opt,
                         cv::Mat& dst, std::string& err);
