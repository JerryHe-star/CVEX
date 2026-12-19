// HALCON 图像 domain 算子：
//   crop_domain   —— 把图像裁剪到 domain 的包围盒，输出 domain 为整幅矩形；
//   reduce_domain —— 把图像 domain 缩小为 (原 domain ∩ region)，像素数据不变。
//
// 语义依据（HALCON 20.11 探针 probe_simple_ops2/4）：
//   · reduce_domain 保留全部像素值（domain 外不是 0），输出尺寸不变；
//     region 超出图像时按图像范围裁剪（domain = region ∩ 图像矩形）；
//   · crop_domain 的输出宽高 = domain bbox 的宽高；像素值按 bbox 偏移取原图，
//     bbox 内、domain 外的像素置 0；输出 domain = 原 domain 平移到 bbox 原点
//     （保留形状，不是整幅矩形）。
#pragma once

#include "hv_types.h"

namespace hv {

/// reduce_domain：返回同一尺寸、domain = (src.domain ∩ region) 的图像元组。
ImageTuple reduceDomain(const ImageTuple& src, const Region& region);

/// crop_domain：返回按 domain bbox 裁剪后的图像元组；bbox 内 domain 外的像素
/// 置 0，domain 平移保留形状。
ImageTuple cropDomain(const ImageTuple& src);

/// 单幅图像的便捷版本（无 domain 视为整幅矩形）。
Image reduceDomain(const Image& src, const Region& region,
                   Region* outDomain = nullptr);
Image cropDomain(const Image& src, Region* outDomain = nullptr);

/// expand_domain_gray：把 domain 边界灰度沿行/列向外复制 ExpansionRange 像素，
/// 同时把 domain 扩大到相同范围；输出 domain 外像素置 0。
Image expandDomainGray(const Image& src, const Region& domain, int expansionRange,
                       Region* outDomain = nullptr);

} // namespace hv
