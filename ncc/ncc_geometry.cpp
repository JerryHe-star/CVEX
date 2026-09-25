// ncc_geometry.cpp — 角度与坐标换算实现
#include "ncc_geometry.h"

#include <algorithm>
#include <cmath>

namespace match {
namespace ncc {

double NormalizeAngleDeg (double dAngleDeg) noexcept
{
	// 归一化到 (-180, 180]，与原实现 MatchToolDlg.cpp 的输出约定一致
	while (dAngleDeg > 180.0)
		dAngleDeg -= 360.0;
	while (dAngleDeg <= -180.0)
		dAngleDeg += 360.0;
	return dAngleDeg;
}

double NormalizeAngleRad (double dRad) noexcept
{
	return NormalizeAngleDeg (dRad * kRad2Deg) * kDeg2Rad;
}

double InternalToObjectAngleDeg (double dInternalAngleDeg) noexcept
{
	return NormalizeAngleDeg (-dInternalAngleDeg);
}

double ObjectToInternalAngleDeg (double dObjectAngleDeg) noexcept
{
	return NormalizeAngleDeg (-dObjectAngleDeg);
}

double AutoAngleStepDeg (const cv::Size& sizeTopLevelTemplate) noexcept
{
	const double dMaxDim = (double)std::max (sizeTopLevelTemplate.width, sizeTopLevelTemplate.height);
	if (dMaxDim <= 0.0)
		return 0.0;
	return std::atan (2.0 / dMaxDim) * kRad2Deg;
}

void EnumerateAngles (const AngleRangeDeg& range, double dStepDeg, std::vector<double>* pvecOut)
{
	if (!pvecOut)
		return;
	const double dStep = std::fabs (dStepDeg);
	if (dStep <= kVisionTol)
	{
		pvecOut->push_back (range.dStartDeg);
		return;
	}

	// 走向：起点 <= 终点为升序，否则降序（对应 HALCON 的负 AngleExtent）
	const bool bAscending = (range.dEndDeg >= range.dStartDeg);
	const double dSigned = bAscending ? dStep : -dStep;

	// 上限保护：避免参数异常导致无限循环
	const int iMaxCount = 100000;
	for (double dAngle = range.dStartDeg; (int)pvecOut->size () < iMaxCount; dAngle += dSigned)
	{
		pvecOut->push_back (dAngle);
		// 含"首个到达或越过终点"的值：与原实现 `a < end + step` / `a > end - step` 等价
		if (bAscending ? (dAngle + kVisionTol >= range.dEndDeg) : (dAngle - kVisionTol <= range.dEndDeg))
			break;
	}
}

void EnumerateAngleGrid (double dStartDeg, double dEndDeg, double dStepDeg, std::vector<double>* pvecOut)
{
	if (!pvecOut)
		return;
	const double dStep = std::fabs (dStepDeg);
	const double dLo = std::min (dStartDeg, dEndDeg);
	const double dHi = std::max (dStartDeg, dEndDeg);

	// 栅格以 0 为对齐点：角度 = k * step
	if (dStep <= kVisionTol)
	{
		// 步长无效：退化成"区间内是否包含某个角度"，此时只给区间内最接近 0 的角度
		pvecOut->push_back (std::max (dLo, std::min (0.0, dHi)));
		return;
	}

	// 含两端：k 从 floor(lo/step) 到 ceil(hi/step)，
	// 但仅当 k*step 落在 [lo - tiny, hi + tiny] 内才采用（避免把刚好越界的格子算进来）
	const double dTiny = dStep * 1e-9;
	long long kLo = (long long)std::ceil (dLo / dStep - 1e-12);
	long long kHi = (long long)std::floor (dHi / dStep + 1e-12);
	if (kHi - kLo > 100000)
		kHi = kLo + 100000;    // 上限保护
	for (long long k = kLo; k <= kHi; k++)
	{
		const double dAngle = (double)k * dStep;
		if (dAngle >= dLo - dTiny && dAngle <= dHi + dTiny)
			pvecOut->push_back (dAngle);
	}
}

void ReferencePointToRowCol (const MatchResult& res, int iTemplateW, int iTemplateH,
	const cv::Point2d& ptOriginOffset, double* pdRow, double* pdColumn) noexcept
{
	const double dTheta = res.dAngleDeg * kDeg2Rad;
	const double dX0 = (iTemplateW - 1) * 0.5 + ptOriginOffset.x;
	const double dY0 = (iTemplateH - 1) * 0.5 + ptOriginOffset.y;
	const double dCos = std::cos (dTheta);
	const double dSin = std::sin (dTheta);

	// 与 MatchResult 的角点约定一致：P = ptLT + x*(cosθ, -sinθ) + y*(sinθ, cosθ)
	if (pdColumn)
		*pdColumn = res.ptLT.x + dX0 * dCos + dY0 * dSin;
	if (pdRow)
		*pdRow = res.ptLT.y - dX0 * dSin + dY0 * dCos;
}

cv::Point2d RowColToReferenceOrigin (double dRow, double dColumn, double dAngleDeg,
	int iTemplateW, int iTemplateH, const cv::Point2d& ptOriginOffset) noexcept
{
	const double dTheta = dAngleDeg * kDeg2Rad;
	const double dX0 = (iTemplateW - 1) * 0.5 + ptOriginOffset.x;
	const double dY0 = (iTemplateH - 1) * 0.5 + ptOriginOffset.y;
	const double dCos = std::cos (dTheta);
	const double dSin = std::sin (dTheta);
	return cv::Point2d (dColumn - (dX0 * dCos + dY0 * dSin),
		dRow - (-dX0 * dSin + dY0 * dCos));
}

} // namespace ncc
} // namespace match
