// HALCON 20.11 smooth_image 复刻。
//
// smooth_image(Image : ImageSmooth : Filter, Alpha : )
//   Filter = "gauss" | "deriche1" | "deriche2"
//
// 验证状态：
//   · gauss    ：256×256 随机图 + 多 Alpha 冲激 + 常量图逐值一致。
//                系数表来自 HALCON info_smooth（1/1024 整数核）。
//   · deriche1 ：(1+α|d|)e^{-α|d|} 的可分离递推；9×9 冲激/常量图逐值一致，
//                64×64 随机图仅个别边界像素差（边界填充长度仍在收敛）。
//   · deriche2 ：可分离二阶 IIR。已按 IPRecFilter.c sub_18185A960 的
//                F/B 状态形式复刻：
//                  F[k]=x[k-1]+v16·x[k-2]+d1·F[k-1]+d2·F[k-2]
//                  B[k]=v17·x[k]+d2·x[k+1]+d1·B[k+1]+d2·B[k+2]
//                  out[k]=g·(F[k+1]+B[k+1])
//                v16=(sinα-cosα)E, v17=(sinα+cosα)E, d1=2Ecosα,
//                d2=-E², g=(1+E²-2Ecosα)/(2Esinα+1-E²)。
//                边界初值来自 xdest_fsize(2,0)（halcon.dll 导出符号，
//                probe_xdest 实测）：w[0]=1，
//                w[k]=(cosαk+sinαk)E^k（αk<3π/4）；
//                F[1]/F[2]（输出 out[0]/out[1] 使用）与 B[n-1]/B[n]
//                用该权重对 reflect-101 镜像样本做卷积，递推从 F[3]/
//                B[n-2] 开始。
//                验证：64×64 随机 byte 图（tests/data/der2_rand_golden.txt）
//                在 α=0.5/1.0/1.5 下逐字节 **0 失配**（含边界）；
//                9×9 冲激 golden 逐值一致。
//                real 路径（2026-11-23）：与 HALCON 公开
//                smooth_image('deriche2',0.5) 的 real 输出逐值
//                <=1.53e-5（含首/末 2 行的 +3.4% 边界增益），
//                golden: tests/data/smooth_real_der2_golden.txt。
//   · gauss real：用**未量化**的 double 高斯核（byte 路径才用
//     1/1024 整数核），与 HALCON real 输出逐值 <=1.53e-5
//     （tests/data/smooth_real_gauss_golden.txt）。
//   · deriche1 real：同一递推、double 累加；α=0.25/0.5/1/1.5 下与
//     HALCON real 输出最大差 0.0062/0.0073/0.0077/0.011，全部在
//     首/末行与首/末列。中心 (32,32) 逐值 100，差异来自 HALCON 的
//     deriche1 边界 prologue **不保持常数**（常值 100 的角点为
//     99.9946，而我们镜像填充得 100）；byte 路径的舍入掩盖了该
//     5e-5 相对差。golden: smooth_real_der1_multi_golden.txt。
#pragma once

#include "hv_types.h"

#include <string>
#include <vector>

namespace hv {

/// HALCON `smooth_image`（byte 图；gauss/deriche1/deriche2 额外支持
/// real/Float）。
/// Alpha > 0。Filter 非法 → std::invalid_argument（HALCON 1301）；
/// Alpha <= 0 → 1201。
Image smoothImage(const Image& src, const std::string& filter, double alpha);

/// HALCON `edges_image(..., 'deriche2', Alpha, 'none', ...)` 的幅值图
/// （等价于内部 IPEdges(filter=deriche2) 的 amp 平面），CV_64F。
///
/// 证据与推导（_work/rt_probe/gauss_probe）：
///   · 1D 核（probe_line2/3，real 输入逐值到 1e-8）：
///       smoothing s[k] = g·(cos αk + sin αk)·E^k（双边对称），
///         g=(1+E²−2Ecosα)/(2Esinα+1−E²)，E=e^{−α}；
///       derivative d[k] = −c·sin(αk)·E^k（k≥1，奇对称），
///         c = 1/Σ_{k≥1} sin(αk)E^k（单位阶跃响应峰值 = 1）；
///   · 2D 可分离：gx = S_y(H_x I)，gy = S_x(H_y I)。
///     幅值合成与 HALCON sub_181839160 一致：ratio=min/max、
///     idx=trunc(ratio·64)、deg=round(atan(idx/64)·180/π)（0..45°）、
///     coef=sec(deg)（IPCDCorrection 表），amp=floor(max·coef+0.5)。
///     平滑轴用 `deriche2Line`：反编译确认 IPFFVDSFilter(deriche2)
///     用的是 xdest_fsize(2,0) **平滑**权重，其 prologue 递推已在
///     smooth_image 的 deriche2 golden 上逐字节验证。
///   · **导数轴（2026-11-22 精确复刻）**：不是直接卷积，而是递推
///       F[k] = d1·F[k-1] + d2·F[k-2] + d[1]·x[k-1]
///       B[k] = d1·B[k+1] + d2·B[k+2] + d[1]·x[k+1]，y = F − B，
///       d1=2Ecosα、d2=−E²；初值用截断到 αk<π 的核对 reflect-101 样本
///       求和（F[0..1]、B[n-2..n-1]）。1D 阶跃位于行 3/60 时边界值也
///       逐值一致（含端点 0.0）。
///     修复后：公开 golden 3899/4096 逐值、平均差 0.048、最大 1；
///     内部 IPFBVDEAmpPhi（byte 表）structural 图像 3945/4096 逐值、
///     平均差 0.037、最大 2，直方图 low（P10/25/50）与 HALCON 同为
///     8/13/21。
///   · **两条内部 AmpPhi 路径（2026-12-06 修正）**：HALCON 的 IPEdges 有两个
///     选择位——`type` 选输出平面类型（1=byte amp、2=float amp），`a10` 选
///     幅值修正表（0=3143 项毫弧度 sec 表、1=IPCDCorrection 的 91 项整度
///     表，45°=4/3、0°/90°=1）。probe_amp_file 的 oracle 实测：
///       - `type=2, a10=0` → 与 sec 表（`internalByteCorrect=true`、
///         `cdByteTable=false`）**逐值一致**（blister 262143/262144）；
///       - `type=2, a10=1` → 与 CD 表（`cdByteTable=true`）94.5% 逐值，
///         差 −1.4..+1.6（仅 float32 递推舍入）；
///       - `type=1, a10=1` → CD 表四舍五入后 94.95%（blister）、96.73%
///         （64×64，即 3962/4096），P20 分位 q 完全相同。
///     两表互差 +3.07%（a10=0 更高），与 `edges_image` / `edges_sub_pix` 的
///     公开结果无关（公开路径走 `internalByteCorrect=false` 的独立链路）。
///   · **estimate_noise 用哪一个**：CIPNoise.c `sub_181119480` 的原始调用是
///     `IPEdges(..., filter=2, type=1, alpha=0.5, 0, -1, -1, a10=1, a11=0, ...)`
///     且 amp 平面由 `HTmpImage(..., 1 /*byte*/, ...)` 建为 byte 图 → 走的
///     就是 **CD 表**，因此 `selectHomogeneous` 的 `cdByteTable=true` 是对的。
///   · 在 noise golden 的 64×64 结构图上，CD 表与 byte amp oracle 逐值
///     3962/4096（±1 共 133、±2 共 1），P10/P25/P50 的选区与 HALCON 仅差
///     1–2 像素；mean/least_squares 的 P10/P25/P50 因此全部通过
///     （mean P10/P25 逐值、P50 rel 3e-6）。
///     公开 edges_image/smooth_image 路径仍用整数度 sec（下方 else）。
///
/// Alpha <= 0 → std::invalid_argument。src 必须是 CV_8U。
/// lanserTable：内部 AmpPhi 的表选择。HALCON edges_sub_pix 的 lanser 标志
/// （字符串映射的 v9 → IPEdges a12 → worker a7）选择第二张系数表
/// （amp_phi_lanser_table.inc，由探针 dump）；deriche2/lanser2 共用同一
/// 递推滤波系数，只有幅值合成表不同。
/// cdByteTable：byte 图 IPFBVDEAmpPhi（estimate_noise 的选区幅值）走
/// IPCDCorrection 的 91 项整度修正表（45°=4/3），与 edges_sub_pix 的
/// 3143 项毫弧度 sec 表（float32 链路）不同；两者由 HALCON 按输入类型
/// 分派（IPEdge.c：*a2==1 → IPFBVDEAmpPhi，type 4 → IPFFBVDEAmpPhi）。
cv::Mat deriche2Amplitude(const cv::Mat& src, double alpha,
                          bool internalByteCorrect = false,
                          bool lanserTable = false,
                          bool cdByteTable = false);

/// region 版 byte amp：只在 mask 非零像素上做 deriche2 递推（行/列都按
/// region runs 独立递推，prologue 用 run 内 reflect-101），对应 HALCON
/// `IPEdges(..., region, filter=deriche2, type=1, a10=1)` 的行为。
/// estimate_noise 的 m1b/sub_181119480 用的是这种「region 版」幅值：
/// 与全域版在 run 边界差很多（blister 上 6.5% 像素差 ±1..2、少数差 200+），
/// 是 estimate_noise σ 最后 0.1–0.4% 残差的来源（见 todo §G.54）。
/// src 必须 CV_8U；mask CV_8U 同尺寸（非 0 = 在区域内）。
/// 诊断：region 版原始编导数（H 沿 axis，每个 run 段内 reflect-101）。
cv::Mat deriche2DerivRawRegion(const cv::Mat& src, double alpha, int axis,
                                const cv::Mat& mask);

/// 诊断：worker 版 region amp（§G.124 破解的组合方式）。
cv::Mat deriche2AmplitudeRegionWorker(const cv::Mat& src, double alpha,
                                       const cv::Mat& mask);

cv::Mat deriche2AmplitudeRegion(const cv::Mat& src, double alpha,
                                const cv::Mat& mask, bool cdByteTable = true);

/// 同上的「截断上下文重启」版本（第四十二轮 §G.56 推出的 HALCON 模型）：
/// 每个 run 的 F/B 初值用 run **外**的真实样本做 prologue 卷积（图像边界
/// reflect-101），run 内才用一阶递推；两遍可分离滤波都是如此。
/// 与 `deriche2AmplitudeRegion` 的区别：后者把每个 run 当独立信号（段内
/// reflect-101），本函数只在 run 边界「重启」，内部与全域递推一致。
cv::Mat deriche2AmplitudeRegionCtx(const cv::Mat& src, double alpha,
                                   const cv::Mat& mask,
                                   bool cdByteTable = true);

/// edges_image/edges_sub_pix 的 deriche1/lanser1 幅值（内部 AmpPhi）。
/// 平滑核 s[k]=(1+α|k|)E^{|k|}，导数核 h[k]=kE^{|k|}（奇对称），
/// 幅值合成与 deriche2 相同（tab0；lanser 标志用第二张表）。
/// 证据：xdest_fsize(1,0/1) 权重 + IPEdges(filter=1) 探针的 STEP 剖面。
cv::Mat deriche1Amplitude(const cv::Mat& src, double alpha,
                          bool lanserTable = false);

/// 同 deriche1Amplitude，但复用调用方已算好的 gx/gy（避免重复两次递推；
/// gx/gy 由 deriche1Gradients 产生）。
cv::Mat deriche1AmplitudeFromGradients(const cv::Mat& gx, const cv::Mat& gy,
                                       bool lanserTable = false);

/// 同一滤波的 gx/gy（CV_64F，gx=D_x(S_y I)、gy=D_y(S_x I)）。
void deriche1Gradients(const cv::Mat& src, double alpha, cv::Mat& gx,
                       cv::Mat& gy);

/// AmpPhi 的 3143 项毫弧度系数表（IPRecFilter.c sub_1818383A0 生成）。
/// 仅供测试/诊断：tab[i] = a<π/4 ? 1/cos(a) : a≤3π/4 ? 1/sin(a)
/// : −1/cos(a)，a = i·π/3142。
const std::vector<float>& ampPhiTableForTest();

} // namespace hv
