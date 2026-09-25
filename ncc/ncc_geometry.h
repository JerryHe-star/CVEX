// ncc_geometry.h — 角度与坐标换算（纯函数，无 HALCON 依赖，可单测）
#pragma once

#include "ncc_types.h"
#include <vector>

namespace match {
namespace ncc {

// 归一化到 (-180, 180]
double NormalizeAngleDeg (double dAngleDeg) noexcept;

// 归一化到 (-pi, pi]
double NormalizeAngleRad (double dRad) noexcept;

// 内部匹配角 -> 对外物体旋转角（逆时针为正）：取负，再归一化
// 内部约定：dMatchAngle = "搜索图需旋转多少度才能与模板对齐"（OpenCV getRotationMatrix2D 正角）
double InternalToObjectAngleDeg (double dInternalAngleDeg) noexcept;

// 对外物体旋转角 -> 内部匹配角
double ObjectToInternalAngleDeg (double dObjectAngleDeg) noexcept;

// 自适应角度步长：atan(2 / max(顶层模板宽, 高))，单位度
// （与原实现 MatchToolDlg.cpp 顶层粗搜的取法一致）
double AutoAngleStepDeg (const cv::Size& sizeTopLevelTemplate) noexcept;

// 按区间与步长枚举角度；包含首个"到达或越过"终点的值，与原实现的取法一致。
// dStepDeg <= 0 时只压入区间起点。
void EnumerateAngles (const AngleRangeDeg& range, double dStepDeg, std::vector<double>* pvecOut);

// 枚举"以 0 为对齐点"的角度栅格：取所有 k*step 落在 [dStartDeg, dEndDeg] 内（含两端附近）的角度。
// 这是 HALCON 的角度栅格语义（保证 0 度一定在栅格上），也是本实现对外的统一行为。
void EnumerateAngleGrid (double dStartDeg, double dEndDeg, double dStepDeg, std::vector<double>* pvecOut);

// 模型参考点（模板域中心）在搜索图中的位置，HALCON 的 Row/Column 语义。
// iTemplateW/H 为第 0 层模板尺寸；ptOriginOffset 为模板域被裁剪时的原点偏移（一般填 0）。
// 换算关系：P = ptLT + x*(cosθ, -sinθ) + y*(sinθ, cosθ)，θ = dAngleDeg * kDeg2Rad
void ReferencePointToRowCol (const MatchResult& res, int iTemplateW, int iTemplateH,
	const cv::Point2d& ptOriginOffset, double* pdRow, double* pdColumn) noexcept;

// 上式的逆运算：由参考点位置与角度反算模型矩形左上角（供只需要 Row/Column 的调用方还原矩形）
cv::Point2d RowColToReferenceOrigin (double dRow, double dColumn, double dAngleDeg,
	int iTemplateW, int iTemplateH, const cv::Point2d& ptOriginOffset) noexcept;

} // namespace ncc
} // namespace match
