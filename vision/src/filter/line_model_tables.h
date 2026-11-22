// HALCON 20.11 lines_gauss 线模型表（从 halcon.dll 直接导出）。
//
// 三张表各 41×21×8 个 float，布局 [ratio 0..20][distance 0..40][8]：
//   · distance 轴 = 左右扫描距离之和 / Sigma，表内坐标 2.1 + 0.1*x；
//   · ratio 轴   = min(dL,dR) / max(dL,dR)，0..1，步长 0.05；
//   · field0 = 宽度/Sigma，field1 = 非对称修正，field2 = 位置修正（×Sigma），
//     field3..7 = 表内坐标与辅助量。
//
// 查表语义见 laundry 反编译 hlib/filter/CIPLinesGauss.c sub_1810C29E0：
//   x = (dL+dR)/Sigma 必须落在 [2,6]，否则宽度置 0；双线性；索引 40/20 截断。
#pragma once

namespace hv {

/// 线模型：0=bar-shaped, 1=parabolic, 2=gaussian。
struct LineModelResult
{
    float width = 0.0f;     // field0 * Sigma（左右宽度相同）
    float asymmetry = 0.0f; // field1（带符号）
    float position = 0.0f;  // field2 * Sigma（带符号）
    bool valid = false;
};

LineModelResult lookupLineModel(int model, float x, float ratio, float sigma);

} // namespace hv
