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
// 追踪语义（反编译 0x1836F0020/0x1836F0024 方向表 + 实测 Low/High 扫描）：
//   · 种子 = 响应 > High 的像素，按响应降序处理；
//   · 方向 = 所选特征向量的垂线（行/列坐标 45° 一档：0=下、2=右、4=上、
//     6=左）；每步只考察该方向的 3 个邻域候选，且邻域方向与当前方向的
//     夹角不超过 π/6；方向索引每步只允许 ±1 档变化；
//   · Low 对输出区域无影响（HALCON 实测 low=1..7 输出完全相同），因此
//     追踪区域取正响应像素，Low 只参与滞后掩膜；
//   · 链在已访问的交叉点处收尾（该点同时属于多条链，HALCON 的 BLOB
//     中心 2×2 像素各出现 4 次）。
//   · 候选代价按反编译 sub_1810CA720：两个特征向量平面的欧氏差
//     sqrt(Δa²+Δb²) + 角度罚项 2·Δθ（早期用 |Δstrength|+2Δθ，
//     改为向量差后 BLOB 链数 9→10，更接近 golden 的 12 条）。
//   · 种子顺序：响应降序（HQSort 比较器按 float response，已证实），
//     实测升序/行优先/列优先都会降低覆盖率与点数。golden 的 44 点按
//     相邻性还原为 12 条链（sizes=3,7,3,4,2,4,6,3,4,2,3,3，含一条
//     闭合环），当前实现 10 链/42 点。
//   · dark 路径（probe_lines_dark，16×16 暗线 200−150·G(1.5)）：
//     HALCON light=0、dark=1 链/16 点、col=7.5290；本实现位置逐值
//     正确，但在对称暗线两侧各起一条链（7.5290/7.4710），属已知的
//     种子/visited 链分裂差异；12×12 暗斑也能检出（链更碎）。
//   · 反编译（sub_1810CA720）：种子为 class==2 像素，每项
//     {row,col,response,used}；walk 维护逐像素 owner（链 id）与
//     seed-rank 平面，链踏入某像素时把该像素上的未用种子标记 used
//     （“链抢占种子”，不是全局 visited）。初始步用表 0x1836EFFA0
//     （8 轴×2 个反向步）；后续步用 0x1836F0020/24（8×3，与本实现
//     的 kSteps 完全一致）。owner/rank 的接受条件尚未解析。
//
// 验证状态：
//   · 12×12 阶跃图：0 条（HALCON 也是 0）；
//   · 12×12 高斯斑：10 链/42 点，HALCON 44 点（按相邻性还原为 12 条链）；
//     亚像素位置按
//     sub_1810B765B 的 Newton 步计算后，36/44 个点与 HALCON 逐值一致
//     （<1e-4），其余 8 个各向异性点偏差 <0.01px；44/44 在 0.5px 内。
//     链的分裂位置仍与 HALCON 不同。
//
// XLD 点属性（ExtractWidth/LineModel）：
//   · angle、response 与 HALCON 语义一致（angle 为轮廓切向角，[0,2π)；
//     response 为线中心处的二阶方向导数 |λ|）。
//   · width_left/width_right：沿法线用 HALCON 的 3×3 模板 + Newton/四次
//     修正（CIPLinesGauss.c sub_1810C01A0）在左右两侧求响应（梯度幅值）
//     极大值，得到原始距离 dL,dR；x=(dL+dR)/σ、ratio=min/max 后查三张
//     41×21×8 模型表（line_model_tables.inc，直接从 halcon.dll 导出）
//     双线性修正，宽度 = field0*σ（两侧相同）。field1 给出 asymmetry。
//   · contrast：按 sub_1810C29E0 的三种线模型公式（bar-shaped/parabolic/
//     gaussian，含 Φ/G/G'/G''）由 response、宽度、asymmetry 计算。
//   · 逐值验证：tests/data/lines_attrs_golden.txt（GAU1.5/GAU2 剖面 ×
//     σ=1/1.5/2 × 三种模型，18 组）width/contrast/response 相对误差
//     <1e-6、asymmetry 绝对误差 <1e-6；region_test 的 lines_gauss.attrs.*
//     覆盖。对应反编译为 _work/lines_c01a0_typed.c / lines_c29e0_typed.c。
//   · 仍存在的检测层差异：链的分裂/合并位置尚未逐点对齐
//     （10 链 vs golden 还原的 12 条链）。
//     模型表 field2 是位置修正量，但在 HALCON 中只参与 contrast 公式；
//     输出点坐标由 sub_1810B765B 的 Newton 步决定（已实现）。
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
