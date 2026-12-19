// HALCON 灰度形态学（Morphology / Gray Values）：
//   gray_erosion_rect / gray_dilation_rect / gray_opening_rect / gray_closing_rect
//   gray_erosion / gray_dilation / gray_opening / gray_closing（任意结构元）
//
// 语义依据（HALCON 20.11 探针 probe_simple_ops3/4/7）：
//   · 矩形掩膜偶数尺寸按 +1 处理（4x6 → 5x7）；边界为“窗口裁剪到图像内”
//     （等价于复制边界，min/max 下与镜像一致），不引入外部像素；
//   · 任意结构元 SE 的偏移集合 = SE 图像的 domain（不含 domain 外的像素），
//     参考点 = (height/2, width/2)（整数除法，偶数尺寸时参考点偏右下）；
//   · erosion(x)  = clip( min_{y∈S} (I(x+y) - s(y)) )
//     dilation(x) = clip( max_{y∈S} (I(x+y) + s(y)) )
//     opening     = dilation(erosion(I))，中间结果不 clip，最后才 clip
//     closing     = erosion(dilation(I))，同上
//   · 边界为 reflect-101（镜像且不重复边缘像素）；
//   · byte 结果饱和到 [0,255]；real 结果不饱和。
#pragma once

#include "hv_types.h"

#include <string>

namespace hv {

/// 灰度结构元：SE 图像 + 其 domain + 参考点。
struct GraySe
{
    Image values;
    Region domain;
    int anchorRow = 0;
    int anchorCol = 0;
};

/// gen_disc_se 的“平坦”版本：宽高为直径（像素），椭圆内部取 value，
/// domain 为椭圆内部的像素集合，参考点 (height/2, width/2)。
GraySe genFlatDiscSe(int width, int height, int value = 255);

// ---- 矩形结构元（MaskHeight × MaskWidth，偶数按 +1）
Image grayErosionRect(const Image& src, int maskHeight, int maskWidth);
Image grayDilationRect(const Image& src, int maskHeight, int maskWidth);
Image grayOpeningRect(const Image& src, int maskHeight, int maskWidth);
Image grayClosingRect(const Image& src, int maskHeight, int maskWidth);

// ---- 任意结构元
Image grayErosion(const Image& src, const GraySe& se);
Image grayDilation(const Image& src, const GraySe& se);
Image grayOpening(const Image& src, const GraySe& se);
Image grayClosing(const Image& src, const GraySe& se);
Image grayTophat(const Image& src, const GraySe& se);
Image grayBothat(const Image& src, const GraySe& se);

// ---- 形状结构元（rectangle/rhombus/octagon，整数尺寸偶数按 +1 处理）
GraySe makeShapeSe(int maskHeight, int maskWidth, const std::string& shape);
Image grayErosionShape(const Image& src, int maskHeight, int maskWidth,
                       const std::string& shape);
Image grayDilationShape(const Image& src, int maskHeight, int maskWidth,
                        const std::string& shape);
Image grayOpeningShape(const Image& src, int maskHeight, int maskWidth,
                       const std::string& shape);
Image grayClosingShape(const Image& src, int maskHeight, int maskWidth,
                       const std::string& shape);

} // namespace hv
