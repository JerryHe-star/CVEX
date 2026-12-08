// HALCON 20.11 edges_sub_pix 复刻。
//
// 流程：滤波（sobel 3×3 / shen 递归指数滤波 / deriche·canny 平滑）→
// 非极大抑制 / facet 选点 → Low/High 滞后（或段级过滤）→ 8 邻域链化
// （复用 genContoursSkeletonXld）→ facet 或抛物线亚像素。
//
// 验证状态：
//   · 12×12 阶跃图：sobel/shen/canny/deriche1/deriche2/lanser1/lanser2/mshen
//     均得到 12 点、col≈5.5 的直线；sobel/shen/mshen 逐点一致，
//     canny/deriche/lanser 的亚像素差 < 5e-3 px；
//   · shen 已按 HALCON 的真实滤波器复刻（2026-11-29）：
//     反编译 IPRecFilter.c 的 IPFFVShEFilter（sub_181880C80）/
//     IPFFVShSFilter（sub_181894880）显示二者都是 xdest_fsize(3, mode,
//     alpha, b=0.01) 的递归指数滤波；探针 probe_shen_kernel2 逐点拟合出
//       导数 g[d] = sign(d)·E^(|d|-1)（d≠0, g[0]=0）
//       平滑 s[d] = (1-E)²/(1+E)·E^|d|，E=exp(-α)
//     2D 组合 gx = g_x * s_y(I)、gy = s_x * g_y(I)（reflect-101），幅值
//     按 HALCON 的 uint2 量化。探针 probe_shen_amp（阶跃：幅值=对比度、
//     每远离一像素乘 E）与 probe_shen_rand_amp（16×16 随机图：
//     249/256 像素逐值一致，其余 ±1）验证。
//     edges_sub_pix 的 shen 链化走 IPEdgesFacet 同一套 facet 判据
//     （H<0、|t·a|,|t·b|<=0.5），High 按链段最大幅值过滤。
//   · 12×12 高斯斑 shen：1 条闭合链 21 点；facet 点与 golden 是同一
//     圆环（循环对齐后最大曼哈顿误差 < 0.05 px）。
//   · 12×12 高斯斑 'sobel_fast'（HALCON 的 fast 路径）已逐点/逐方向
//     复刻：整数 Sobel÷4（IPB3I2SobelXYOffs，边框 1px=0）→
//     IPB3SobelXYNMS（IPSobel.c:40994，1024/724 方向判据、固定对角邻域、
//     平局保留）→ IPThinning → HRLSeg 段级 High 过滤 → sub_180EB85A0
//     尾部的 3×3 和 Newton 亚像素步。BLOB golden 1 链/13 点（12 唯一
//     像素 + 闭合重复首点）逐点误差 <=2e-6，顺序与起点完全一致。
//   · 12×12 高斯斑 'sobel'：HALCON 走 IPEdgesSubPix + IPEdgesFacet。
//     2026-11-22 已复刻：amp=|gx|+|gy|（Sobel÷4，hook 逐值验证）→
//     amp>=Low + 5×5 膨胀 → 逐像素 3×3 facet 平面 → |λ| 较大特征向量
//     (a,b) → t=−L/H → 点 (r+t·a, c+t·b)；worker sub_180EA75C0 只
//     接受 |t·a|、|t·b| <= 0.5 的点（BLOB 上 8 个 |t·a|=0.82 的
//     像素被排除）。STEP 12 点逐点通过；facet **公式**对 BLOB 的 44 个
//     golden 唯一点逐值一致（max |Δ| 6.7e-7）。
//     注意：当前管线把“有效像素 → 骨架链 → 只输出链上的点”组合后，
//     BLOB 实际输出 18 链/53 点，只覆盖 golden 44 个唯一点中的 35 个；
//     缺口来自链化阶段（我们的 genContoursSkeletonXld 会漏掉分支点）。
//     2026-11-29 用旧 hook（work_01_out{0..4}）定量核对：facet worker
//     实际接受 **48 个像素**，其中 44 个与 golden 逐值一致（<=1e-6），
//     另 4 个对角尖角像素在 HALCON 链化阶段被丢弃。golden 20 链/68 点
//     是这 44 个像素的极大路径（4 臂像素处分裂并复制结点）。因此
//     plain sobel 的点集已完全复刻，剩余仅在链分组/方向。2026-11-29
//     已在运行时把链化输出 dump 出来并完整解码：7660 对 BLOB 只输出
//     12 条原始链 + 12 条连接记录 {mainChain,attachChain,index,row,col}，
//     最终 20 条链 = 按记录把原始链切成连续段（段间共享边界点）；
//     方向编码为 θ=atan2(o2,-o3) 折到 [0,π) 后 code=floor(0.5+4θ/π)，
//     再按前一步做连续性重映射，8 表 3 候选取“距离+折角”最小。
//     离线重放已逐点复现 8/12 条原始链；剩余 4 条角链依赖 7660 的
//     种子/已用像素语义（见 doc/todo.md §F 2026-11-29 追加）。
//     记录切分阶段已实现并逐点验收：src/filter/facet_chain.{h,cpp}，
//     golden tests/data/facet_chain_slice_golden.txt（12 原始链 + 12
//     记录 → 20 链/68 点，测试 facet_chain.slice.*）。
//     sobel 的 Low/High 已按 HALCON 的归一化幅值（Sobel÷4）解释。
//   · 随机图 golden（tests/data/edges_rand_golden.txt，4 例 16×16，
//     Low=20/High=40）：shen 全部得到 1 链/16 点，位置误差 <=2.2e-2 px
//     （残差来自振幅 uint2 量化在 x.5 附近的 ±1）；sobel_fast 4/4 例
//     链数、每链点数与逐点坐标（<=2e-6）完全一致。两者的开链方向由
//     HALCON 内部链化遍历决定（同一几何链可能正向/反向），测试对两个
//     方向取较小误差；BLOB 闭合环仍逐点逐序严格比较。
//   · 'mshen' 目前按 'shen' 处理（剥掉 'm' 前缀），但 HALCON 中 mshen
//     是 shen 的**对角边缘幅值偏置修正版**（文档："bias is removed in
//     ... 'mshen'"，Alpha 相同）。探针 probe_mshen：同一随机图上 shen
//     只出竖直强边 1 链/16 点，mshen 出 3 链（16+6+6，水平弱边也检出）。
//     mshen 的修正公式与 golden 待补。
//   · 其余滤波为近似（canny=gauss+Sobel；deriche1/lanser1=deriche1；
//     deriche2=deriche2；lanser2=deriche1(2α) 回退），复杂图未逐链对拍。
#pragma once

#include "hv_types.h"

#include <string>
#include <vector>

namespace hv {

/// HALCON `edges_sub_pix(Image : Edges : Filter, Alpha, Low, High)`。
/// Filter 支持 "sobel"/"shen"/"sobel_fast"/"canny"/"deriche1"/"deriche2"/
/// "lanser1"/"lanser2"（可带 'm' 前缀与 '_junctions' 后缀）；未知 filter
/// 抛 std::invalid_argument。
std::vector<XldCont> edgesSubPix(const Image& src, const std::string& filter,
                                 double alpha, double low, double high);

/// 诊断/对照用：shen（mshen=false）或 mshen（true）的内部 float 幅值图
/// （IPShEAmpPhi 的输出，未经 uint2 量化）。与 HALCON
/// `edges_image(...,'shen',Alpha,'none',-1,-1)` 的 Amp 对照。
cv::Mat shenAmplitudeMap(const Image& src, double alpha, bool mshen = false);

} // namespace hv
