// HALCON 20.11 lines_gauss 复刻。
//
// 高斯导数 → Hessian 特征分解（response = ±|λ|max，见
// sub_1810B765B）→ 脊线判据（沿法线的一阶方向导数异号/零陷，拒绝阶跃
// 边缘）→ Low/High 滞后 → 种子+方向连续路径追踪
// （CIPLinesGauss.c sub_1810B9440 → sub_1810CA720）→ 亚像素。
//
// 响应方向：HALCON 取 |特征值| 较大的一支（λ 或 μ）作为响应方向，
// light 时 response = -λ_sel、dark 时 = +λ_sel；各向异性处该支可能为
// 正曲率，使响应变号并被排除，这是追踪区域只在脊线附近的根因。
//
// 追踪语义（2026-11-24 依据 sub_1810B9440/1810CD600 逐值复刻；
// 证据见 _work/rt_probe/gauss_probe 的 probe_hook_lwalk2 / probe_veh /
// probe_walkdump，及 doc/todo.md §E）：
//   · 分类图 a4 = ridge/NMS 通过 ? (response>High ? 2 : 1) : 0；
//     BLOB 与 STEP 上与该平面逐像素一致（STEP 响应非零但 a4 全零）。
//   · 种子 = a4==2 的像素，按 float response 降序 HQSort。HQSort 的
//     tie 顺序按 0x7F8660 反汇编复刻：显式栈、mid=(n-1)/2、
//     先 (mid,first) 再 (last,mid) 选轴、以轴值双指针划分、
//     区间元素数 <=5 插入排序；对 HALCON 的响应平面可复现其 24 个
//     种子的精确顺序。
//   · 方向：theta = modpi(atan2(dirR, -dirC))，q = floor(4θ/π+0.5)
//     ∈{0..4}；pass1 d=q，pass2 d=(q+4)%8；每步按 q 的 5 分支把 d
//     校正为 4/5/6/7/0；移动候选为 0x36F0020 表（8×3）。
//   · 代价 = walk 点平面 (Y=r-t·dirR, X=c-t·dirC) 的欧氏距离 +
//     min(|Δθ|, π-|Δθ|)（与 sub_1810CD600 的 subss/atan2 序列一致）。
//   · 所有权：owner 平面（链 id）与 seed-rank 平面。种子与每步用
//     0x36EFFA0 表预标记两邻域（夹角 < π/6），并把其种子项标记已用；
//     走到他人像素：在对方链点列中找精确同点 → 记录 {owner,hitter,idx}
//     并结束；找不到 → 把对方最近点复制进本链（merge copy）再结束；
//     走到自己预标记的像素执行去重/闭环分支。
//   · 每种子两遍相反方向（pass2 先反转点列），记录排序后把 owner 链
//     在 idx 处切开，切点像素在相邻两段各出现一次（golden 的
//     28 唯一点/44 点即由此产生）。
//   · dark 路径（probe_lines_dark，16×16 暗线 200−150·G(1.5)）：
//     HALCON light=0、dark=1 链/16 点、col=7.5290；本实现一致。
//   · 角度属性：angle = wrap2pi(modpi(θ) + π/2)，θ 为该像素的 modpi 方向
//     （sub_1810CD600 4370-4385/4700-4760）；链内后续点在上式基础上按
//     “离上一点更近”选择是否 +π（平局取 +π），种子不翻转。与 HALCON 的
//     44 个 'angle' 属性逐值一致（除共享交点处两条链各取相反分支）。
//
// 验证状态（2026-11-24 宽度阶段逐值复刻后）：
//   · 12×12 阶跃图：0 条（HALCON 也是 0）；
//   · 12×12 高斯斑：14 链/44 点，与 HALCON 的 14 链/44 点逐链一致；
//     其中 42/44 个输出点与 golden 差 ≤2e-6（float 意义上的逐值），
//     仅 1 条链的 2 个点（C3 的 (4,4)/(2.97,4.05)）差约 1–2e-3 px。
//   · 全部属性：response 与 golden 差 ≤4e-6（nodeResponse：在亚像素点处
//     对响应平面做 3×3 四次插值，即 sub_1810CA0C0/sub_1810CA100）；
//     angle ≤2e-6；其余 42 个点的 width/asymmetry/contrast 逐值一致。
//   · 唯一残余：C3 链的 2 个点（(4,4) 与 (2.97,4.05)）width 2.451 vs
//     golden 0.937931、position -0.00766 vs 0.00905，坐标差 1–2e-3 px。
//     2026-11-26 根因定位：HALCON 在这两点的 d± 直接命中模型表边界
//     （x≈2.15 → width 0.9379）；本实现的 d± 为 0，被 completeRuns 用
//     邻居 (5,5) 的 2.451 补齐。扫描端的 float 复刻已加强（3×3 模板
//     按 HALCON 的 float 分组、特征向量旋转用 float、亚微米 Newton 步与
//     8 ulp 内的 h1/h2 视为相等），中心样本的 dist 现在精确为 0、其余
//     42/44 点不变；这两点要闭环需先让响应平面 a5 与 HALCON 逐位一致。
//
// XLD 点属性（ExtractWidth/LineModel）：
//   · angle、response 与 HALCON 语义一致：angle 为轮廓方向角 [0,2π)；
//     response 为响应平面在亚像素点处的 3×3 四次插值（见下）。
//   · width_left/width_right（2026-11-24 逐值复刻 sub_1810C01A0 +
//     sub_1810C29E0）：沿该像素的角度方向 (cos,sin) 用 3×3 模板 + Newton/
//     四次修正求两侧响应极大值，得到原始距离 d± 与响应 r±（中心样本不
//     参与取极大，侧数组初值 0，只有 resp>当前值才更新）；先用弧长插值
//     补齐两侧距离/响应中的 0（complete junctions），再以 x=(d+ + d-)/σ、
//     ratio=min(r+,r-)/max(r+,r-) 查 41×21×8 模型表：宽度=field0*σ（两侧
//     相同）、asymmetry=field1、position=field2*σ；r+ ≥ r- 时 position 取
//     负号，否则 asymmetry 取负号。随后按弧长插值补齐 width/position/
//     asymmetry 的 0 区间，并按链状态把首点（状态 1/3/5）与末点（1/2/5）
//     之外的 position 清零；最后 XLD 坐标做 row += cos(angle)*position、
//     col += sin(angle)*position 的位置修正（BLOB 上 42/44 点与 golden
//     逐值一致，误差 ≤2e-6）。
//   · contrast：按 sub_1810C29E0 的三种线模型公式（bar-shaped/parabolic/
//     gaussian，含 Φ/G/G'/G''）由 response、宽度、asymmetry 计算。
//   · 逐值验证：tests/data/lines_attrs_golden.txt（GAU1.5/GAU2 剖面 ×
//     σ=1/1.5/2 × 三种模型，18 组）width/contrast/response 相对误差
//     <1e-6、asymmetry 绝对误差 <1e-6；region_test 的 lines_gauss.attrs.*
//     覆盖。对应反编译为 _work/lines_c01a0_typed.c / lines_c29e0_typed.c。
//   · 仍存在的检测层差异：见上方“残余”（a5 的 1e-6 级差异导致的 tie
//     顺序、角点最终坐标的点修正）。模型表 field2（position）在 HALCON
//     中除 contrast 外还由宽度阶段 sub_1810BB520 用于点修正，尚未复刻。
#pragma once

#include "hv_types.h"

#include <string>
#include <vector>

namespace hv {

std::vector<XldCont> linesGauss(const Image& src, double sigma, double low,
                                double high, const std::string& lightDark = "light",
                                const std::string& extractWidth = "true",
                                const std::string& lineModel = "bar-shaped",
                                const std::string& completeJunctions = "true");

} // namespace hv
