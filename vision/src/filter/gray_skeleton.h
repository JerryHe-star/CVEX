// HALCON 20.11 gray_skeleton 复刻（CIPGreySkel.c → CSIPGreySkeleton）。
//
// 语义（HALCON 20.11 探针 + 反编译，见 doc/SKELETON_OPS.md）：
//   · 对 byte / uint2 图像做一次灰度细化（不是迭代到不动点；连续调用两次
//     会把斜坡再削一层，探针已确认）；
//   · 对每个像素 p，令 b[k] = 邻居 k 的灰度 >= p（8 邻域，镜像边界）；
//   · 若四个“半平面”{N,NE,NW,N2} / {S,SE,SW,S2} / {W,NW,SW,W2} /
//     {E,NE,SE,E2} 至少一个全为真，且存在单坡结构
//     ((!W && rightHalf) || (!E && leftHalf) || (!N && downHalf) ||
//      (!S && upHalf))，且 8 项连通性表之和 >= 0，则
//     p = min(4 邻域中位于图像内的像素)；否则保持不变。
//   · 连通性表 = {0,-2,-2,-1,0,1,1,1}（halcon.dll RVA 0x36EDC14）。
#pragma once

#include "hv_types.h"

namespace hv {

/// HALCON `gray_skeleton(Image : GraySkeleton : :)`。
/// 仅支持 Byte / UInt2（与 HALCON 一致）；其它类型抛 std::invalid_argument。
Image graySkeleton(const Image& image);

} // namespace hv
