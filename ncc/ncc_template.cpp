// ncc_template.cpp — 模型学习（金字塔与逐层统计量）
#include "ncc_template.h"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cfloat>
#include <cmath>

namespace match {
namespace ncc {

namespace {

// 原 CMatchToolDlg::GetTopLayer：按面积每次除 4，直到不大于最小面积
int GetTopLayerByArea (const cv::Size& sizeTempl, int iMinDstLength)
{
	const int iMinReduceArea = std::max (1, iMinDstLength) * std::max (1, iMinDstLength);
	int iTopLayer = 0;
	int iArea = sizeTempl.width * sizeTempl.height;
	while (iArea > iMinReduceArea)
	{
		iArea /= 4;
		iTopLayer++;
	}
	return iTopLayer;
}

// 尺寸允许的最大层数：保证顶层模板宽高都不小于 3（再小 NCC 没有意义）
int GetTopLayerBySize (const cv::Size& sizeTempl)
{
	int iTopLayer = 0;
	int iW = sizeTempl.width, iH = sizeTempl.height;
	while (iW / 2 >= 3 && iH / 2 >= 3 && iTopLayer < 20)
	{
		iW /= 2;
		iH /= 2;
		iTopLayer++;
	}
	return iTopLayer;
}

} // anonymous namespace

void TemplateModel::Clear () noexcept
{
	m_vecLevel.clear ();
	m_params = LearnParams ();
	m_iBorderColor = 0;
	m_bLearned = false;
}

const cv::Mat& TemplateModel::PyramidLevel (int iLevel) const
{
	if (iLevel < 0 || iLevel >= (int)m_vecLevel.size ())
		throw NccException (ErrorCode::BadParameter,
			"PyramidLevel: level " + std::to_string (iLevel) + " out of range [0," +
			std::to_string ((int)m_vecLevel.size () - 1) + "]");
	return m_vecLevel[iLevel].matPyr;
}

cv::Size TemplateModel::Level0Size () const noexcept
{
	return m_vecLevel.empty () ? cv::Size () : m_vecLevel[0].matPyr.size ();
}

cv::Size TemplateModel::TopLevelSize () const noexcept
{
	return m_vecLevel.empty () ? cv::Size () : m_vecLevel.back ().matPyr.size ();
}

void TemplateModel::Learn (const cv::Mat& matTemplate, const LearnParams& params)
{
	Clear ();

	if (matTemplate.empty ())
		throw NccException (ErrorCode::EmptyImage, "Learn: template image is empty");
	if (matTemplate.type () != CV_8UC1)
		throw NccException (ErrorCode::UnsupportedImageType,
			"Learn: template must be CV_8UC1 (got type " + std::to_string (matTemplate.type ()) + ")");

	m_params = params;

	// 层数：显式指定 or 按原 GetTopLayer 规则自动推导，再按尺寸夹紧
	int iTopLayer = 0;
	if (m_params.iNumLevels > 0)
		iTopLayer = m_params.iNumLevels - 1;      // HALCON 的 NumLevels 是 1-based
	else
		iTopLayer = GetTopLayerByArea (matTemplate.size (),
			(int)std::sqrt ((double)std::max (1, m_params.iMinReduceArea)));
	iTopLayer = std::min (iTopLayer, GetTopLayerBySize (matTemplate.size ()));
	if (iTopLayer < 0)
		throw NccException (ErrorCode::PyramidTooDeep, "Learn: invalid pyramid level count");

	// 边框填充色：与模板整体明暗相反，用于旋转时的边界填充（原 iBorderColor）
	m_iBorderColor = (cv::mean (matTemplate).val[0] < 128.0) ? 255 : 0;

	std::vector<cv::Mat> vecPyramid;
	cv::buildPyramid (matTemplate, vecPyramid, iTopLayer);

	m_vecLevel.resize (vecPyramid.size ());
	for (size_t i = 0; i < vecPyramid.size (); i++)
	{
		TemplateLevel& level = m_vecLevel[i];
		level.matPyr = vecPyramid[i];
		level.dInvArea = 1.0 / ((double)level.matPyr.rows * level.matPyr.cols);

		cv::Scalar mean, sdv;
		cv::meanStdDev (level.matPyr, mean, sdv);
		level.mean = mean;

		// 与原实现一致：先判断是否为常数图（此时分母置 1），再做归一化
		double dNorm = sdv[0] * sdv[0] + sdv[1] * sdv[1] + sdv[2] * sdv[2] + sdv[3] * sdv[3];
		level.bEqual1 = (dNorm < DBL_EPSILON);
		level.dNorm = std::sqrt (dNorm) / std::sqrt (level.dInvArea);   // care of accuracy here
	}

	m_bLearned = true;
}

} // namespace ncc
} // namespace match
