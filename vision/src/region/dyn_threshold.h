// HALCON 20.11 dyn_threshold 复刻。
//
// 语义（【探针】rea/_work/rt_probe/probe_filters.cpp，filters_golden.txt）：
//   dyn_threshold(Image, ImageMean : RegionDynThresh : Offset, LightDark)
//     'light'     : Image >  ImageMean + Offset
//     'dark'      : Image <  ImageMean - Offset
//     'equal'     : |Image - ImageMean| <= Offset
//     'not_equal' : |Image - ImageMean| >  Offset
//   LightDark 非法 → 1302；两幅图尺寸不同 → 1201；第二个输入只接受 image
//   （给 region 返回 9003，本实现按“必须是同尺寸 image”处理）。
#pragma once

#include "hv_types.h"

#include <string>

namespace hv {

/// HALCON `dyn_threshold`：把 Image 与局部均值图 ImageMean 逐像素比较。
/// 输出 region 的 domain 是整幅图（与 HALCON 一样不额外裁剪）。
Region dynThreshold(const Image& image, const Image& meanImage, double offset,
                    const std::string& lightDark);

} // namespace hv
