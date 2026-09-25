// ncc_matcher.cpp — 金字塔 NCC 搜索的实现
//
// 代码由 MatchTool/MatchToolDlg.cpp 的算法部分迁出（原实现见该文件的
// Match / MatchTemplate / CCOEFF_Denominator / GetRotatedROI / GetBestRotationSize /
// ptRotatePt2f / SubPixEsimation / FilterWithScore / FilterWithRotatedRect /
// GetNextMaxLoc / SortPtWithCenter / IM_Conv_SIMD 等），做了以下改动：
//   * 去掉全部 UI/MFC 依赖（控件读取、imshow、AfxMessageBox 等）；
//   * 模板数据由 s_TemplData 改为 const TemplateModel&；
//   * 参数由对话框成员改为 MatchParams；
//   * 层数改用 model.TopLayer()（原实现按 m_iMinReduceArea 重算层数再索引模板金字塔，
//     用户在 LearnPattern 之后修改该参数会越界）；
//   * 支持任意角度区间（含 HALCON 的负 AngleExtent）与 Polarity；
//   * 并行结构（cv::parallel_for_ + 迭代数保护 + 按序合并）与原实现保持一致。
#include "ncc_matcher.h"
#include "ncc_geometry.h"

#include <opencv2/imgproc.hpp>

// SSE2 只在 x86 上可用；其它平台走 OpenCV 路径（见下方 IM_Conv_SIMD 处的说明）
#if defined(_M_X64) || defined(_M_IX86) || defined(__SSE2__) || defined(__x86_64__)
#  include <emmintrin.h>
#  define NCC_HAS_SSE2 1
#endif

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cfloat>
#include <cstdio>
#include <string>

namespace match {
namespace ncc {

namespace {

// ---------------- 内部候选（对应原 s_MatchParameter，去掉 UI 专用字段） ----------------
struct Candidate
{
	cv::Point2d pt;
	double dMatchScore = 0.0;
	double dMatchAngle = 0.0;          // 内部约定：搜索图需旋转的角度（度）
	cv::Rect rectRoi;
	double dAngleStart = 0.0;
	double dAngleEnd = 0.0;
	cv::RotatedRect rectR;
	bool   bDelete = false;
	double vecResult[3][3] = {};       // 最低层 3x3 邻域 NCC
	int    iMaxScoreIndex = 0;
	// 注意：默认构造必须初始化为 false（原实现的默认构造未初始化该成员，
	// 依赖内存恰好为 0 才能走到 3x3 邻域填充与次像素估计，这里按原意图显式初始化）
	bool   bPosOnBorder = false;
	bool   bSubPixelApplied = false;
	double dAngleStepDeg = 0.0;
	cv::Point2d ptSubPixel;
	double dNewAngle = 0.0;

	Candidate () = default;
	Candidate (const cv::Point2d& ptIn, double dScoreIn, double dAngleIn)
		: pt (ptIn), dMatchScore (dScoreIn), dMatchAngle (dAngleIn),
		  bDelete (false), iMaxScoreIndex (0), bPosOnBorder (true),
		  ptSubPixel (ptIn), dNewAngle (dAngleIn) {}
};

bool CompareScoreBig2Small (const Candidate& lhs, const Candidate& rhs) { return lhs.dMatchScore > rhs.dMatchScore; }
bool ComparePtWithAngle (const std::pair<cv::Point2f, double> lhs, const std::pair<cv::Point2f, double> rhs) { return lhs.second < rhs.second; }

// ---------------- SSE2 卷积（原 MatchToolDlg.cpp 的 _mm_hsum_epi32 / IM_Conv_SIMD） ----------------
// x86 之外的平台（例如 ARM）没有这套 intrinsic：整段编译掉，
// MatchTemplateAt 会退回 OpenCV 的 matchTemplate，结果一致只是慢一些。
#ifdef NCC_HAS_SSE2
inline int _mm_hsum_epi32 (__m128i V)
{
	__m128i T = _mm_add_epi32 (V, _mm_srli_si128 (V, 8));
	T = _mm_add_epi32 (T, _mm_srli_si128 (T, 4));
	return _mm_cvtsi128_si32 (T);
}

inline int IM_Conv_SIMD (const unsigned char* pCharKernel, const unsigned char* pCharConv, int iLength)
{
	const int iBlockSize = 16, Block = iLength / iBlockSize;
	__m128i SumV = _mm_setzero_si128 ();
	__m128i Zero = _mm_setzero_si128 ();
	for (int Y = 0; Y < Block * iBlockSize; Y += iBlockSize)
	{
		__m128i SrcK = _mm_loadu_si128 ((__m128i*)(pCharKernel + Y));
		__m128i SrcC = _mm_loadu_si128 ((__m128i*)(pCharConv + Y));
		__m128i SrcK_L = _mm_unpacklo_epi8 (SrcK, Zero);
		__m128i SrcK_H = _mm_unpackhi_epi8 (SrcK, Zero);
		__m128i SrcC_L = _mm_unpacklo_epi8 (SrcC, Zero);
		__m128i SrcC_H = _mm_unpackhi_epi8 (SrcC, Zero);
		__m128i SumT = _mm_add_epi32 (_mm_madd_epi16 (SrcK_L, SrcC_L), _mm_madd_epi16 (SrcK_H, SrcC_H));
		SumV = _mm_add_epi32 (SumV, SumT);
	}
	int Sum = _mm_hsum_epi32 (SumV);
	for (int Y = Block * iBlockSize; Y < iLength; Y++)
		Sum += pCharKernel[Y] * pCharConv[Y];
	return Sum;
}
#endif // NCC_HAS_SSE2

// ---------------- 分块最大值（原 s_BlockMax） ----------------
class BlockMax
{
public:
	struct Block
	{
		cv::Rect rect;
		double dMax = 0.0;
		cv::Point ptMaxLoc;
	};

	std::vector<Block> vecBlock;
	cv::Mat matSrc;

	BlockMax (const cv::Mat& matSrcIn, cv::Size sizeTemplate)
	{
		matSrc = matSrcIn;
		const int iBlockW = sizeTemplate.width * 2;
		const int iBlockH = sizeTemplate.height * 2;
		if (iBlockW <= 0 || iBlockH <= 0)
			return;

		const int iCol = matSrc.cols / iBlockW;
		const bool bHResidue = matSrc.cols % iBlockW != 0;
		const int iRow = matSrc.rows / iBlockH;
		const bool bVResidue = matSrc.rows % iBlockH != 0;

		if (iCol == 0 || iRow == 0)
		{
			vecBlock.clear ();
			return;
		}

		vecBlock.resize ((size_t)iCol * iRow);
		int iCount = 0;
		for (int y = 0; y < iRow; y++)
		{
			for (int x = 0; x < iCol; x++)
			{
				cv::Rect rectBlock (x * iBlockW, y * iBlockH, iBlockW, iBlockH);
				vecBlock[iCount].rect = rectBlock;
				cv::minMaxLoc (matSrc (rectBlock), 0, &vecBlock[iCount].dMax, 0, &vecBlock[iCount].ptMaxLoc);
				vecBlock[iCount].ptMaxLoc += rectBlock.tl ();
				iCount++;
			}
		}
		if (bHResidue && bVResidue)
		{
			cv::Rect rectRight (iCol * iBlockW, 0, matSrc.cols - iCol * iBlockW, matSrc.rows);
			Block blockRight;
			blockRight.rect = rectRight;
			cv::minMaxLoc (matSrc (rectRight), 0, &blockRight.dMax, 0, &blockRight.ptMaxLoc);
			blockRight.ptMaxLoc += rectRight.tl ();
			vecBlock.push_back (blockRight);

			cv::Rect rectBottom (0, iRow * iBlockH, iCol * iBlockW, matSrc.rows - iRow * iBlockH);
			Block blockBottom;
			blockBottom.rect = rectBottom;
			cv::minMaxLoc (matSrc (rectBottom), 0, &blockBottom.dMax, 0, &blockBottom.ptMaxLoc);
			blockBottom.ptMaxLoc += rectBottom.tl ();
			vecBlock.push_back (blockBottom);
		}
		else if (bVResidue)
		{
			cv::Rect rectBottom (0, iRow * iBlockH, iCol * iBlockW, matSrc.rows - iRow * iBlockH);
			Block blockBottom;
			blockBottom.rect = rectBottom;
			cv::minMaxLoc (matSrc (rectBottom), 0, &blockBottom.dMax, 0, &blockBottom.ptMaxLoc);
			blockBottom.ptMaxLoc += rectBottom.tl ();
			vecBlock.push_back (blockBottom);
		}
		else if (bHResidue)
		{
			cv::Rect rectRight (iCol * iBlockW, 0, matSrc.cols - iCol * iBlockW, matSrc.rows);
			Block blockRight;
			blockRight.rect = rectRight;
			cv::minMaxLoc (matSrc (rectRight), 0, &blockRight.dMax, 0, &blockRight.ptMaxLoc);
			blockRight.ptMaxLoc += rectRight.tl ();
			vecBlock.push_back (blockRight);
		}
		else
		{
			cv::Rect rectBottom (0, iRow * iBlockH, matSrc.cols, matSrc.rows - iRow * iBlockH);
			Block blockBottom;
			blockBottom.rect = rectBottom;
			cv::minMaxLoc (matSrc (rectBottom), 0, &blockBottom.dMax, 0, &blockBottom.ptMaxLoc);
			blockBottom.ptMaxLoc += rectBottom.tl ();
			vecBlock.push_back (blockBottom);
		}
	}

	void UpdateMax (cv::Rect rectIgnore)
	{
		const int iSize = (int)vecBlock.size ();
		for (int i = 0; i < iSize; i++)
		{
			const cv::Rect rectIntersec = rectIgnore & vecBlock[i].rect;
			if (rectIntersec.width == 0 && rectIntersec.height == 0)
				continue;
			cv::minMaxLoc (matSrc (vecBlock[i].rect), 0, &vecBlock[i].dMax, 0, &vecBlock[i].ptMaxLoc);
			vecBlock[i].ptMaxLoc += vecBlock[i].rect.tl ();
		}
	}

	void GetMaxValueLoc (double& dMax, cv::Point& ptMaxLoc)
	{
		const int iSize = (int)vecBlock.size ();
		if (iSize == 0)
		{
			cv::minMaxLoc (matSrc, 0, &dMax, 0, &ptMaxLoc);
			return;
		}
		int iIndex = 0;
		dMax = vecBlock[0].dMax;
		for (int i = 1; i < iSize; i++)
		{
			if (vecBlock[i].dMax >= dMax)
			{
				iIndex = i;
				dMax = vecBlock[i].dMax;
			}
		}
		ptMaxLoc = vecBlock[iIndex].ptMaxLoc;
	}
};

// ---------------- 旋转与几何（原 ptRotatePt2f / GetBestRotationSize / GetRotatedROI） ----------------
cv::Point2f ptRotatePt2f (cv::Point2f ptInput, cv::Point2f ptOrg, double dAngle)
{
	const double dWidth = ptOrg.x * 2;
	const double dHeight = ptOrg.y * 2;
	const double dY1 = dHeight - ptInput.y, dY2 = dHeight - ptOrg.y;

	const double dX = (ptInput.x - ptOrg.x) * cos (dAngle) - (dY1 - ptOrg.y) * sin (dAngle) + ptOrg.x;
	const double dY = (ptInput.x - ptOrg.x) * sin (dAngle) + (dY1 - ptOrg.y) * cos (dAngle) + dY2;

	return cv::Point2f ((float)dX, (float)(-dY + dHeight));
}

cv::Size GetBestRotationSize (cv::Size sizeSrc, cv::Size sizeDst, double dRAngle)
{
	const double dRAngle_radian = dRAngle * kDeg2Rad;
	const cv::Point ptLT (0, 0), ptLB (0, sizeSrc.height - 1), ptRB (sizeSrc.width - 1, sizeSrc.height - 1), ptRT (sizeSrc.width - 1, 0);
	const cv::Point2f ptCenter ((sizeSrc.width - 1) / 2.0f, (sizeSrc.height - 1) / 2.0f);
	const cv::Point2f ptLT_R = ptRotatePt2f (cv::Point2f (ptLT), ptCenter, dRAngle_radian);
	const cv::Point2f ptLB_R = ptRotatePt2f (cv::Point2f (ptLB), ptCenter, dRAngle_radian);
	const cv::Point2f ptRB_R = ptRotatePt2f (cv::Point2f (ptRB), ptCenter, dRAngle_radian);
	const cv::Point2f ptRT_R = ptRotatePt2f (cv::Point2f (ptRT), ptCenter, dRAngle_radian);

	const float fTopY = std::max (std::max (ptLT_R.y, ptLB_R.y), std::max (ptRB_R.y, ptRT_R.y));
	const float fBottomY = std::min (std::min (ptLT_R.y, ptLB_R.y), std::min (ptRB_R.y, ptRT_R.y));
	const float fRightX = std::max (std::max (ptLT_R.x, ptLB_R.x), std::max (ptRB_R.x, ptRT_R.x));
	const float fLeftX = std::min (std::min (ptLT_R.x, ptLB_R.x), std::min (ptRB_R.x, ptRT_R.x));

	if (dRAngle > 360)
		dRAngle -= 360;
	else if (dRAngle < 0)
		dRAngle += 360;

	if (fabs (fabs (dRAngle) - 90) < kVisionTol || fabs (fabs (dRAngle) - 270) < kVisionTol)
		return cv::Size (sizeSrc.height, sizeSrc.width);
	else if (fabs (dRAngle) < kVisionTol || fabs (fabs (dRAngle) - 180) < kVisionTol)
		return sizeSrc;

	double dAngle = dRAngle;
	if (dAngle > 0 && dAngle < 90)
	{
		;
	}
	else if (dAngle > 90 && dAngle < 180)
	{
		dAngle -= 90;
	}
	else if (dAngle > 180 && dAngle < 270)
	{
		dAngle -= 180;
	}
	else if (dAngle > 270 && dAngle < 360)
	{
		dAngle -= 270;
	}
	// 正常角度（0/90/180/270）已在上方提前返回；此函数会被 OpenCV 工作执行绪调用，
	// 因此不使用 AfxMessageBox 之类的 UI 呼叫。

	const float fH1 = sizeDst.width * (float)sin (dAngle * kDeg2Rad) * (float)cos (dAngle * kDeg2Rad);
	const float fH2 = sizeDst.height * (float)sin (dAngle * kDeg2Rad) * (float)cos (dAngle * kDeg2Rad);

	const int iHalfHeight = (int)ceil (fTopY - ptCenter.y - fH1);
	const int iHalfWidth = (int)ceil (fRightX - ptCenter.x - fH2);

	cv::Size sizeRet (iHalfWidth * 2, iHalfHeight * 2);

	const bool bWrongSize = (sizeDst.width < sizeRet.width && sizeDst.height > sizeRet.height)
		|| (sizeDst.width > sizeRet.width && sizeDst.height < sizeRet.height
			|| sizeDst.area () > sizeRet.area ());
	if (bWrongSize)
		sizeRet = cv::Size ((int)(fRightX - fLeftX + 0.5), (int)(fTopY - fBottomY + 0.5));

	return sizeRet;
}

void GetRotatedROI (const cv::Mat& matSrc, cv::Size size, cv::Point2f ptLT, double dAngle, cv::Mat& matROI)
{
	const double dAngle_radian = dAngle * kDeg2Rad;
	const cv::Point2f ptC ((matSrc.cols - 1) / 2.0f, (matSrc.rows - 1) / 2.0f);
	const cv::Point2f ptLT_rotate = ptRotatePt2f (ptLT, ptC, dAngle_radian);
	const cv::Size sizePadding (size.width + 6, size.height + 6);

	cv::Mat rMat = cv::getRotationMatrix2D (ptC, dAngle, 1);
	rMat.at<double> (0, 2) -= ptLT_rotate.x - 3;
	rMat.at<double> (1, 2) -= ptLT_rotate.y - 3;
	cv::warpAffine (matSrc, matROI, rMat, sizePadding);
}

// ---------------- NCC 分母（原 CCOEFF_Denominator） ----------------
void CCOEFF_Denominator (const cv::Mat& matSrc, const TemplateModel& model, int iLayer,
	bool bIgnorePolarity, cv::Mat& matResult)
{
	const TemplateLevel& level = model.Levels ()[iLayer];
	if (level.bEqual1)
	{
		matResult = cv::Scalar::all (1);
		return;
	}

	cv::Mat sum, sqsum;
	cv::integral (matSrc, sum, sqsum, CV_64F);

	double* q0 = (double*)sqsum.data;
	double* q1 = q0 + level.matPyr.cols;
	double* q2 = (double*)(sqsum.data + level.matPyr.rows * sqsum.step);
	double* q3 = q2 + level.matPyr.cols;

	double* p0 = (double*)sum.data;
	double* p1 = p0 + level.matPyr.cols;
	double* p2 = (double*)(sum.data + level.matPyr.rows * sum.step);
	double* p3 = p2 + level.matPyr.cols;

	const int sumstep = sum.data ? (int)(sum.step / sizeof (double)) : 0;
	const int sqstep = sqsum.data ? (int)(sqsum.step / sizeof (double)) : 0;

	const double dTemplMean0 = level.mean[0];
	const double dTemplNorm = level.dNorm;
	const double dInvArea = level.dInvArea;

	// 每一列只写入自己的 rrow，且积分图为唯读，可平行
	cv::parallel_for_ (cv::Range (0, matResult.rows), [&] (const cv::Range& range)
	{
		for (int i = range.start; i < range.end; i++)
		{
			float* rrow = matResult.ptr<float> (i);
			int idx = i * sumstep;
			int idx2 = i * sqstep;

			for (int j = 0; j < matResult.cols; j += 1, idx += 1, idx2 += 1)
			{
				double num = rrow[j], t;
				double wndMean2 = 0, wndSum2 = 0;

				t = p0[idx] - p1[idx] - p2[idx] + p3[idx];
				wndMean2 += t * t;
				num -= t * dTemplMean0;
				wndMean2 *= dInvArea;

				t = q0[idx2] - q1[idx2] - q2[idx2] + q3[idx2];
				wndSum2 += t;

				const double diff2 = std::max (wndSum2 - wndMean2, 0.0);
				if (diff2 <= std::min (0.5, 10 * FLT_EPSILON * wndSum2))
					t = 0; // avoid rounding errors
				else
					t = std::sqrt (diff2) * dTemplNorm;

				if (fabs (num) < t)
					num /= t;
				else if (fabs (num) < t * 1.125)
					num = num > 0 ? 1 : -1;
				else
					num = 0;

				// ignore_global_polarity：得分取 |NCC|
				// （NCC(T, 255-I) = -NCC(T,I)，故取绝对值等价于同时尝试反相）
				rrow[j] = (float)(bIgnorePolarity ? fabs (num) : num);
			}
		}
	});
}

// ---------------- 模板匹配（原 MatchTemplate） ----------------
void MatchTemplateAt (const cv::Mat& matSrc, const TemplateModel& model, int iLayer,
	bool bUseSIMD, bool bIgnorePolarity, cv::Mat& matResult)
{
#ifdef NCC_HAS_SSE2
	if (bUseSIMD)
	{
		//From ImageShop（SSE2 路径）
		matResult.create (matSrc.rows - model.Levels ()[iLayer].matPyr.rows + 1,
			matSrc.cols - model.Levels ()[iLayer].matPyr.cols + 1, CV_32FC1);
		matResult.setTo (0);

		cv::Mat matSrcCont = matSrc.isContinuous () ? matSrc : matSrc.clone ();
		const cv::Mat& matTemplate = model.Levels ()[iLayer].matPyr;

		// 每一列只写入自己的 matResult.ptr<float>(r)，且 matTemplate 为唯读，可平行
		cv::parallel_for_ (cv::Range (0, matResult.rows), [&] (const cv::Range& range)
		{
			for (int r = range.start; r < range.end; r++)
			{
				float* r_matResult = matResult.ptr<float> (r);
				const uchar* r_source = matSrcCont.ptr<uchar> (r);
				const uchar* r_template;
				const uchar* r_sub_source;
				const int t_r_end = matTemplate.rows;
				for (int c = 0; c < matResult.cols; ++c, ++r_matResult, ++r_source)
				{
					r_template = matTemplate.ptr<uchar> ();
					r_sub_source = r_source;
					for (int t_r = 0; t_r < t_r_end; ++t_r, r_sub_source += matSrcCont.cols, r_template += matTemplate.cols)
						*r_matResult = *r_matResult + IM_Conv_SIMD (r_template, r_sub_source, matTemplate.cols);
				}
			}
		});
	}
	else
#endif
		cv::matchTemplate (matSrc, model.Levels ()[iLayer].matPyr, matResult, cv::TM_CCORR);

	CCOEFF_Denominator (matSrc, model, iLayer, bIgnorePolarity, matResult);
}

// ---------------- 次像素估计（原 SubPixEsimation，3x3x3 邻域最小二乘） ----------------
bool SubPixEsimation (std::vector<Candidate>* vec, double* dNewX, double* dNewY, double* dNewAngle,
	double dAngleStep, int iMaxScoreIndex)
{
	//Az=S, (A.T)Az=(A.T)s, z = ((A.T)A).inv (A.T)s
	cv::Mat matA (27, 10, CV_64F);
	cv::Mat matZ (10, 1, CV_64F);
	cv::Mat matS (27, 1, CV_64F);

	const double dX_maxScore = (*vec)[iMaxScoreIndex].pt.x;
	const double dY_maxScore = (*vec)[iMaxScoreIndex].pt.y;
	const double dTheata_maxScore = (*vec)[iMaxScoreIndex].dMatchAngle;
	int iRow = 0;
	for (int theta = 0; theta <= 2; theta++)
	{
		for (int y = -1; y <= 1; y++)
		{
			for (int x = -1; x <= 1; x++)
			{
				//xx yy tt xy xt yt x y t 1
				const double dX = dX_maxScore + x;
				const double dY = dY_maxScore + y;
				const double dT = (dTheata_maxScore + (theta - 1) * dAngleStep) * kDeg2Rad;
				matA.at<double> (iRow, 0) = dX * dX;
				matA.at<double> (iRow, 1) = dY * dY;
				matA.at<double> (iRow, 2) = dT * dT;
				matA.at<double> (iRow, 3) = dX * dY;
				matA.at<double> (iRow, 4) = dX * dT;
				matA.at<double> (iRow, 5) = dY * dT;
				matA.at<double> (iRow, 6) = dX;
				matA.at<double> (iRow, 7) = dY;
				matA.at<double> (iRow, 8) = dT;
				matA.at<double> (iRow, 9) = 1.0;
				matS.at<double> (iRow, 0) = (*vec)[iMaxScoreIndex + (theta - 1)].vecResult[x + 1][y + 1];
				iRow++;
			}
		}
	}
	matZ = (matA.t () * matA).inv () * matA.t () * matS;
	cv::Mat matZ_t;
	cv::transpose (matZ, matZ_t);
	double* dZ = matZ_t.ptr<double> (0);
	cv::Mat matK1 = (cv::Mat_<double> (3, 3) <<
		(2 * dZ[0]), dZ[3], dZ[4],
		dZ[3], (2 * dZ[1]), dZ[5],
		dZ[4], dZ[5], (2 * dZ[2]));
	cv::Mat matK2 = (cv::Mat_<double> (3, 1) << -dZ[6], -dZ[7], -dZ[8]);
	cv::Mat matDelta = matK1.inv () * matK2;

	*dNewX = matDelta.at<double> (0, 0);
	*dNewY = matDelta.at<double> (1, 0);
	*dNewAngle = matDelta.at<double> (2, 0) * kRad2Deg;
	return true;
}

// ---------------- 后处理（原 GetNextMaxLoc / FilterWithScore / FilterWithRotatedRect / SortPtWithCenter） ----------------
cv::Point GetNextMaxLoc (cv::Mat& matResult, cv::Point ptMaxLoc, cv::Size sizeTemplate,
	double& dMaxValue, double dMaxOverlap)
{
	const int iStartX = ptMaxLoc.x - (int)(sizeTemplate.width * (1 - dMaxOverlap));
	const int iStartY = ptMaxLoc.y - (int)(sizeTemplate.height * (1 - dMaxOverlap));
	cv::rectangle (matResult, cv::Rect (iStartX, iStartY,
		(int)(2 * sizeTemplate.width * (1 - dMaxOverlap)),
		(int)(2 * sizeTemplate.height * (1 - dMaxOverlap))), cv::Scalar (-1), cv::FILLED);
	cv::Point ptNewMaxLoc;
	cv::minMaxLoc (matResult, 0, &dMaxValue, 0, &ptNewMaxLoc);
	return ptNewMaxLoc;
}

cv::Point GetNextMaxLoc (cv::Mat& matResult, cv::Point ptMaxLoc, cv::Size sizeTemplate,
	double& dMaxValue, double dMaxOverlap, BlockMax& blockMax)
{
	const int iStartX = int (ptMaxLoc.x - sizeTemplate.width * (1 - dMaxOverlap));
	const int iStartY = int (ptMaxLoc.y - sizeTemplate.height * (1 - dMaxOverlap));
	const cv::Rect rectIgnore (iStartX, iStartY,
		int (2 * sizeTemplate.width * (1 - dMaxOverlap)),
		int (2 * sizeTemplate.height * (1 - dMaxOverlap)));
	cv::rectangle (matResult, rectIgnore, cv::Scalar (-1), cv::FILLED);
	blockMax.UpdateMax (rectIgnore);
	cv::Point ptReturn;
	blockMax.GetMaxValueLoc (dMaxValue, ptReturn);
	return ptReturn;
}

void FilterWithScore (std::vector<Candidate>* vec, double dScore)
{
	std::sort (vec->begin (), vec->end (), CompareScoreBig2Small);
	const int iSize = (int)vec->size ();
	int iIndexDelete = iSize + 1;
	for (int i = 0; i < iSize; i++)
	{
		if ((*vec)[i].dMatchScore < dScore)
		{
			iIndexDelete = i;
			break;
		}
	}
	if (iIndexDelete == iSize + 1)   // 没有任何元素小于 dScore
		return;
	vec->erase (vec->begin () + iIndexDelete, vec->end ());
}

void SortPtWithCenter (std::vector<cv::Point2f>& vecSort)
{
	const int iSize = (int)vecSort.size ();
	cv::Point2f ptCenter;
	for (int i = 0; i < iSize; i++)
		ptCenter += vecSort[i];
	ptCenter /= (float)iSize;

	std::vector<std::pair<cv::Point2f, double>> vecPtAngle ((size_t)iSize);
	for (int i = 0; i < iSize; i++)
	{
		vecPtAngle[i].first = vecSort[i];
		const cv::Point2f vec1 (vecSort[i].x - ptCenter.x, vecSort[i].y - ptCenter.y);
		const float fNormVec1 = vec1.x * vec1.x + vec1.y * vec1.y;
		const float fDot = vec1.x;

		if (vec1.y < 0)          // 点在中心上方
			vecPtAngle[i].second = acos (fDot / fNormVec1) * kRad2Deg;
		else if (vec1.y > 0)     // 下方
			vecPtAngle[i].second = 360 - acos (fDot / fNormVec1) * kRad2Deg;
		else                     // 与中心同 Y
			vecPtAngle[i].second = (vec1.x - ptCenter.x > 0) ? 0.0 : 180.0;
	}
	std::sort (vecPtAngle.begin (), vecPtAngle.end (), ComparePtWithAngle);
	for (int i = 0; i < iSize; i++)
		vecSort[i] = vecPtAngle[i].first;
}

void FilterWithRotatedRect (std::vector<Candidate>* vec, int iMethod, double dMaxOverLap)
{
	const int iMatchSize = (int)vec->size ();
	for (int i = 0; i < iMatchSize - 1; i++)
	{
		if (vec->at (i).bDelete)
			continue;
		for (int j = i + 1; j < iMatchSize; j++)
		{
			if (vec->at (j).bDelete)
				continue;
			const cv::RotatedRect rect1 = vec->at (i).rectR;
			const cv::RotatedRect rect2 = vec->at (j).rectR;
			std::vector<cv::Point2f> vecInterSec;
			const int iInterSecType = cv::rotatedRectangleIntersection (rect1, rect2, vecInterSec);
			if (iInterSecType == cv::INTERSECT_NONE)
				continue;
			else if (iInterSecType == cv::INTERSECT_FULL)   // 一个矩形包覆另一个
			{
				int iDeleteIndex;
				if (iMethod == cv::TM_SQDIFF)
					iDeleteIndex = (vec->at (i).dMatchScore <= vec->at (j).dMatchScore) ? j : i;
				else
					iDeleteIndex = (vec->at (i).dMatchScore >= vec->at (j).dMatchScore) ? j : i;
				vec->at (iDeleteIndex).bDelete = true;
			}
			else                                            // 有交点
			{
				if (vecInterSec.size () < 3)                // 一个或两个交点
					continue;
				SortPtWithCenter (vecInterSec);
				const double dArea = cv::contourArea (vecInterSec);
				const double dRatio = dArea / rect1.size.area();
				if (dRatio > dMaxOverLap)                   // 交叠比例过大，保留分数高的
				{
					int iDeleteIndex;
					if (iMethod == cv::TM_SQDIFF)
						iDeleteIndex = (vec->at (i).dMatchScore <= vec->at (j).dMatchScore) ? j : i;
					else
						iDeleteIndex = (vec->at (i).dMatchScore >= vec->at (j).dMatchScore) ? j : i;
					vec->at (iDeleteIndex).bDelete = true;
				}
			}
		}
	}
	for (auto it = vec->begin (); it != vec->end ();)
	{
		if (it->bDelete)
			it = vec->erase (it);
		else
			++it;
	}
}

} // anonymous namespace

void NccMatcher::Find (const cv::Mat& matSrc, const TemplateModel& model,
	const MatchParams& params, FindResult* pResult)
{
	if (!pResult)
		throw NccException (ErrorCode::BadParameter, "Find: result pointer is null");
	if (!model.IsLearned ())
		throw NccException (ErrorCode::NotLearned, "Find: model is not learned");
	if (matSrc.empty ())
		throw NccException (ErrorCode::EmptyImage, "Find: search image is empty");
	if (matSrc.type () != CV_8UC1)
		throw NccException (ErrorCode::UnsupportedImageType, "Find: search image must be CV_8UC1");

	const auto tStart = std::chrono::steady_clock::now ();
	pResult->vecMatches.clear ();
	pResult->vecTopLayerCandidates.clear ();

	// 层数：一律用模型自己的层数（不再按外部参数重算，避免与模型金字塔不一致）
	const int iModelTopLayer = model.TopLayer ();
	const int iStartLayer = (params.iStartLayer < 0) ? iModelTopLayer
		: std::max (0, std::min (params.iStartLayer, iModelTopLayer));
	const int iStopLayer = std::max (0, std::min (params.iStopLayer, iStartLayer));
	pResult->iTopLayer = iStartLayer;

	const std::vector<TemplateLevel>& vecLevels = model.Levels ();
	const cv::Size sizeTemplTop = vecLevels[iStartLayer].matPyr.size ();
	if (matSrc.cols < sizeTemplTop.width || matSrc.rows < sizeTemplTop.height)
		throw NccException (ErrorCode::TemplateTooLarge,
			"Find: search image is smaller than the template at the start level");
	if (params.iRangeCount > 2)
		throw NccException (ErrorCode::BadParameter, "Find: at most 2 angle ranges are supported");

	// ---- 角度表（内部约定：搜索图需旋转的角度，度） ----
	// 每段区间按"以 0 为对齐点的角度栅格"枚举（HALCON 的语义），保证 0 度会被搜到
	std::vector<double> vecAngles;
	{
		double dStep = params.dAngleStepDeg;
		if (dStep < 0.0)
			dStep = AutoAngleStepDeg (sizeTemplTop);

		if (params.iRangeCount <= 0)
			vecAngles.push_back (0.0);
		else
		{
			for (int r = 0; r < params.iRangeCount; r++)
			{
				const AngleRangeDeg& range = params.vecRanges[r];
				const size_t uBefore = vecAngles.size ();
				if (std::fabs (range.dEndDeg - range.dStartDeg) <= kVisionTol)
				{
					// 单点区间（HALCON: AngleExtent = 0）：只搜该角度本身
					vecAngles.push_back (range.dStartDeg);
					continue;
				}
				EnumerateAngleGrid (range.dStartDeg, range.dEndDeg, dStep, &vecAngles);
				if (vecAngles.size () == uBefore)
				{
					// 区间内没有落在 0 对齐栅格上的角度：退回区间两端点，避免"什么都没搜"
					vecAngles.push_back (range.dStartDeg);
					vecAngles.push_back (range.dEndDeg);
				}
			}
			if (vecAngles.empty ())
				throw NccException (ErrorCode::AngleRangeInvalid, "Find: angle range is empty");
		}
	}
	const int iAngleCount = (int)vecAngles.size ();

	// ---- 搜索图金字塔（可选反相） ----
	std::vector<cv::Mat> vecMatSrcPyr;
	if (params.bBitwiseNotSrc)
	{
		cv::Mat matInverted;
		cv::bitwise_not (matSrc, matInverted);
		cv::buildPyramid (matInverted, vecMatSrcPyr, iStartLayer);
		pResult->matInvertedSrc = matInverted;
	}
	else
		cv::buildPyramid (matSrc, vecMatSrcPyr, iStartLayer);
	pResult->matTopLevelSrc = vecMatSrcPyr[iStartLayer];

	const int iBorderColor = model.BorderColor ();
	const bool bIgnorePolarity = (params.metric == Polarity::IgnoreGlobalPolarity);

	// ---- 逐层分数阈值（早停用） ----
	std::vector<double> vecLayerScore ((size_t)iStartLayer + 1, params.dMinScore);
	for (int iLayer = 1; iLayer <= iStartLayer; iLayer++)
		vecLayerScore[iLayer] = vecLayerScore[iLayer - 1] * 0.9;

	// ================= 第一阶段：起始层粗搜（原 Phase 4） =================
	const cv::Size sizeSrcTop = vecMatSrcPyr[iStartLayer].size ();
	const cv::Point2f ptCenter ((sizeSrcTop.width - 1) / 2.0f, (sizeSrcTop.height - 1) / 2.0f);
	std::vector<Candidate> vecMatchParameter;

	const bool bCalMaxByBlock = ((double)sizeSrcTop.area () / (double)sizeTemplTop.area () > 500.0) && params.iMaxPos > 10;
	const int iMaxCandidatesPerAngle = (params.iMaxCandidatesPerAngle > 0)
		? params.iMaxCandidatesPerAngle
		: (std::min (params.iMaxPos, kAllMatchesCap) + kMatchCandidateNum - 1);

	// 各角度彼此独立（各有自己的 matResult）可平行；结果先写入各自的角度缓冲，
	// 循环结束后再依角度顺序合并，确保结果顺序与单执行绪版本一致（可重复性）
	std::vector<std::vector<Candidate>> vecAngleResults ((size_t)iAngleCount);
	auto fnCoarseAngle = [&] (int iBegin, int iEnd)
	{
		for (int i = iBegin; i < iEnd; i++)
		{
			cv::Mat matRotatedSrc, matResult;
			cv::Mat matR = cv::getRotationMatrix2D (ptCenter, vecAngles[i], 1);
			cv::Point ptMaxLoc;
			double dValue = 0.0, dMaxVal = 0.0;
			const cv::Size sizeBest = GetBestRotationSize (sizeSrcTop, sizeTemplTop, vecAngles[i]);

			const float fTranslationX = (sizeBest.width - 1) / 2.0f - ptCenter.x;
			const float fTranslationY = (sizeBest.height - 1) / 2.0f - ptCenter.y;
			matR.at<double> (0, 2) += fTranslationX;
			matR.at<double> (1, 2) += fTranslationY;
			cv::warpAffine (vecMatSrcPyr[iStartLayer], matRotatedSrc, matR, sizeBest,
				cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar (iBorderColor));

			// 粗搜恒用 OpenCV 的 matchTemplate（与原实现一致）
			MatchTemplateAt (matRotatedSrc, model, iStartLayer, false, bIgnorePolarity, matResult);

			if (bCalMaxByBlock)
			{
				BlockMax blockMax (matResult, sizeTemplTop);
				blockMax.GetMaxValueLoc (dMaxVal, ptMaxLoc);
				if (dMaxVal < vecLayerScore[iStartLayer])
					continue;
				vecAngleResults[i].push_back (Candidate (
					cv::Point2d (ptMaxLoc.x - fTranslationX, ptMaxLoc.y - fTranslationY), dMaxVal, vecAngles[i]));
				for (int j = 0; j < iMaxCandidatesPerAngle; j++)
				{
					ptMaxLoc = GetNextMaxLoc (matResult, ptMaxLoc, sizeTemplTop, dValue, params.dMaxOverlap, blockMax);
					if (dValue < vecLayerScore[iStartLayer])
						break;
					vecAngleResults[i].push_back (Candidate (
						cv::Point2d (ptMaxLoc.x - fTranslationX, ptMaxLoc.y - fTranslationY), dValue, vecAngles[i]));
				}
			}
			else
			{
				cv::minMaxLoc (matResult, 0, &dMaxVal, 0, &ptMaxLoc);
				if (dMaxVal < vecLayerScore[iStartLayer])
					continue;
				vecAngleResults[i].push_back (Candidate (
					cv::Point2d (ptMaxLoc.x - fTranslationX, ptMaxLoc.y - fTranslationY), dMaxVal, vecAngles[i]));
				for (int j = 0; j < iMaxCandidatesPerAngle; j++)
				{
					ptMaxLoc = GetNextMaxLoc (matResult, ptMaxLoc, sizeTemplTop, dValue, params.dMaxOverlap);
					if (dValue < vecLayerScore[iStartLayer])
						break;
					vecAngleResults[i].push_back (Candidate (
						cv::Point2d (ptMaxLoc.x - fTranslationX, ptMaxLoc.y - fTranslationY), dValue, vecAngles[i]));
				}
			}
		}
	};
	// 只有多个角度时才让外层平行：单一角度时外层平行会使内部 OpenCV 核心被降级为单执行绪，反而更慢
	if (iAngleCount > 1)
		cv::parallel_for_ (cv::Range (0, iAngleCount), [&] (const cv::Range& range) { fnCoarseAngle (range.start, range.end); });
	else
		fnCoarseAngle (0, iAngleCount);
	// 依角度顺序合并（与单执行绪版本的 push_back 顺序相同）
	for (int i = 0; i < iAngleCount; i++)
		vecMatchParameter.insert (vecMatchParameter.end (), vecAngleResults[i].begin (), vecAngleResults[i].end ());
	std::sort (vecMatchParameter.begin (), vecMatchParameter.end (), CompareScoreBig2Small);

	if (params.bCollectDebug)
	{
		pResult->vecTopLayerCandidates.reserve (vecMatchParameter.size ());
		for (const Candidate& c : vecMatchParameter)
		{
			TopLayerCandidate tc;
			tc.pt = cv::Point2f ((float)c.pt.x, (float)c.pt.y);
			tc.dScore = c.dMatchScore;
			tc.dAngleDeg = InternalToObjectAngleDeg (c.dMatchAngle);
			pResult->vecTopLayerCandidates.push_back (tc);
		}
	}

	// ================= 第二阶段：候选逐层下降（原 Phase 6） =================
	// 各候选点独立往下层收敛（仅写入自己的 vecMatchParameter[i]）可平行；
	// 每个候选最多产生一个结果，先写入各自的索引槽，循环结束后依候选顺序合并，
	// 确保结果顺序与单执行绪版本一致（可重复性）
	const int iCandidateSize = (int)vecMatchParameter.size ();
	std::vector<Candidate> vecResultSlot ((size_t)iCandidateSize);
	std::vector<char> vecHasResult ((size_t)iCandidateSize, 0);
	const bool bSubPixel = (params.subPixel != SubPixelMode::None);

	auto fnRefineCandidate = [&] (int iBegin, int iEnd)
	{
		for (int i = iBegin; i < iEnd; i++)
		{
			const double dRAngle = -vecMatchParameter[i].dMatchAngle * kDeg2Rad;
			cv::Point2f ptLT = ptRotatePt2f (cv::Point2f ((float)vecMatchParameter[i].pt.x, (float)vecMatchParameter[i].pt.y), ptCenter, dRAngle);

			double dAngleStep = std::atan (2.0 / std::max (sizeSrcTop.width, sizeSrcTop.height)) * kRad2Deg;
			vecMatchParameter[i].dAngleStart = vecMatchParameter[i].dMatchAngle - dAngleStep;
			vecMatchParameter[i].dAngleEnd = vecMatchParameter[i].dMatchAngle + dAngleStep;

			if (iStartLayer <= iStopLayer)
			{
				vecMatchParameter[i].pt = cv::Point2d (ptLT * (double)(1 << iStopLayer));
				vecResultSlot[i] = vecMatchParameter[i];
				vecHasResult[i] = 1;
			}
			else
			{
				for (int iLayer = iStartLayer - 1; iLayer >= iStopLayer; iLayer--)
				{
					dAngleStep = std::atan (2.0 / std::max (vecLevels[iLayer].matPyr.cols, vecLevels[iLayer].matPyr.rows)) * kRad2Deg;
					std::vector<double> vecAnglesRef;
					const double dMatchedAngle = vecMatchParameter[i].dMatchAngle;
					// 精修层始终试 ±1 个步长共三个角度：这样次像素估计才有意义
					// （HALCON 也允许结果略微超出调用者给定的角度范围）
					for (int k = -1; k <= 1; k++)
						vecAnglesRef.push_back (dMatchedAngle + dAngleStep * k);

					const int iAngleSize = (int)vecAnglesRef.size ();
					std::vector<Candidate> vecNewMatchParameter ((size_t)iAngleSize);
					int iMaxScoreIndex = 0;
					double dBigValue = -1.0;
					const cv::Point2f ptSrcCenter ((vecMatSrcPyr[iLayer].cols - 1) / 2.0f, (vecMatSrcPyr[iLayer].rows - 1) / 2.0f);

					for (int j = 0; j < iAngleSize; j++)
					{
						cv::Mat matResult, matRotatedSrc;
						double dMaxValue = 0;
						cv::Point ptMaxLoc;
						GetRotatedROI (vecMatSrcPyr[iLayer], vecLevels[iLayer].matPyr.size (), ptLT * 2, vecAnglesRef[j], matRotatedSrc);

						MatchTemplateAt (matRotatedSrc, model, iLayer, params.bUseSIMD, bIgnorePolarity, matResult);
						cv::minMaxLoc (matResult, 0, &dMaxValue, 0, &ptMaxLoc);
						vecNewMatchParameter[j] = Candidate (cv::Point2d (ptMaxLoc), dMaxValue, vecAnglesRef[j]);

						if (vecNewMatchParameter[j].dMatchScore > dBigValue)
						{
							iMaxScoreIndex = j;
							dBigValue = vecNewMatchParameter[j].dMatchScore;
						}
						if (ptMaxLoc.x == 0 || ptMaxLoc.y == 0 || ptMaxLoc.x == matResult.cols - 1 || ptMaxLoc.y == matResult.rows - 1)
							vecNewMatchParameter[j].bPosOnBorder = true;
						if (!vecNewMatchParameter[j].bPosOnBorder)
						{
							for (int y = -1; y <= 1; y++)
								for (int x = -1; x <= 1; x++)
									vecNewMatchParameter[j].vecResult[x + 1][y + 1] = matResult.at<float> (ptMaxLoc + cv::Point (x, y));
						}
					}
					if (vecNewMatchParameter[iMaxScoreIndex].dMatchScore < vecLayerScore[iLayer])
						break;

					// 次像素估计
					if (bSubPixel
						&& iLayer == iStopLayer
						&& (!vecNewMatchParameter[iMaxScoreIndex].bPosOnBorder)
						&& iMaxScoreIndex != 0
						&& iMaxScoreIndex != iAngleSize - 1)
					{
						double dNewX = 0, dNewY = 0, dNewAngle = 0;
						SubPixEsimation (&vecNewMatchParameter, &dNewX, &dNewY, &dNewAngle, dAngleStep, iMaxScoreIndex);
						vecNewMatchParameter[iMaxScoreIndex].pt = cv::Point2d (dNewX, dNewY);
						vecNewMatchParameter[iMaxScoreIndex].dMatchAngle = dNewAngle;
						vecNewMatchParameter[iMaxScoreIndex].bSubPixelApplied = true;
					}

					const double dNewMatchAngle = vecNewMatchParameter[iMaxScoreIndex].dMatchAngle;

					// 让座标系回到旋转时（GetRotatedROI）的 (0, 0)
					const cv::Point2f ptPaddingLT = ptRotatePt2f (ptLT * 2, ptSrcCenter, dNewMatchAngle * kDeg2Rad) - cv::Point2f (3, 3);
					cv::Point2f pt ((float)(vecNewMatchParameter[iMaxScoreIndex].pt.x + ptPaddingLT.x),
						(float)(vecNewMatchParameter[iMaxScoreIndex].pt.y + ptPaddingLT.y));
					// 再旋转
					pt = ptRotatePt2f (pt, ptSrcCenter, -dNewMatchAngle * kDeg2Rad);

					if (iLayer == iStopLayer)
					{
						vecNewMatchParameter[iMaxScoreIndex].pt = cv::Point2d (pt * (double)(1 << iStopLayer));
						vecResultSlot[i] = vecNewMatchParameter[iMaxScoreIndex];
						vecResultSlot[i].dAngleStepDeg = dAngleStep;
						vecHasResult[i] = 1;
					}
					else
					{
						vecMatchParameter[i].dMatchAngle = dNewMatchAngle;
						vecMatchParameter[i].dAngleStart = vecMatchParameter[i].dMatchAngle - dAngleStep / 2;
						vecMatchParameter[i].dAngleEnd = vecMatchParameter[i].dMatchAngle + dAngleStep / 2;
						ptLT = pt;
					}
				}
			}
		}
	};
	// 只有多个候选点时才让外层平行（理由同粗搜角度循环）
	if (iCandidateSize > 1)
		cv::parallel_for_ (cv::Range (0, iCandidateSize), [&] (const cv::Range& range) { fnRefineCandidate (range.start, range.end); });
	else
		fnRefineCandidate (0, iCandidateSize);

	std::vector<Candidate> vecAllResult;
	for (int i = 0; i < iCandidateSize; i++)
		if (vecHasResult[i])
			vecAllResult.push_back (vecResultSlot[i]);

	// ================= 后处理（原 Phase 7/8） =================
	FilterWithScore (&vecAllResult, params.dMinScore);

	const int iShift = 1 << iStopLayer;
	const int iDstW = vecLevels[iStopLayer].matPyr.cols * iShift;
	const int iDstH = vecLevels[iStopLayer].matPyr.rows * iShift;

	for (size_t i = 0; i < vecAllResult.size (); i++)
	{
		const double dRAngle2 = -vecAllResult[i].dMatchAngle * kDeg2Rad;
		const cv::Point2f ptLT2 ((float)vecAllResult[i].pt.x, (float)vecAllResult[i].pt.y);
		const cv::Point2f ptRT2 (ptLT2.x + iDstW * (float)cos (dRAngle2), ptLT2.y - iDstW * (float)sin (dRAngle2));
		const cv::Point2f ptLB2 (ptLT2.x + iDstH * (float)sin (dRAngle2), ptLT2.y + iDstH * (float)cos (dRAngle2));
		const cv::Point2f ptRB2 (ptRT2.x + iDstH * (float)sin (dRAngle2), ptRT2.y + iDstH * (float)cos (dRAngle2));
		vecAllResult[i].rectR = cv::RotatedRect (ptLT2, ptRT2, ptRB2);
	}
	FilterWithRotatedRect (&vecAllResult, cv::TM_CCOEFF_NORMED, params.dMaxOverlap);
	std::sort (vecAllResult.begin (), vecAllResult.end (), CompareScoreBig2Small);

	const int iLayer0W = model.Level0Size ().width, iLayer0H = model.Level0Size ().height;
	const int iMaxOut = (params.iMaxPos > 0) ? std::min (params.iMaxPos, kAllMatchesCap) : kAllMatchesCap;
	for (size_t i = 0; i < vecAllResult.size () && (int)i < iMaxOut; i++)
	{
		MatchResult res;
		const double dRAngle2 = -vecAllResult[i].dMatchAngle * kDeg2Rad;
		res.ptLT = vecAllResult[i].pt;
		res.ptRT = cv::Point2d (res.ptLT.x + iLayer0W * cos (dRAngle2), res.ptLT.y - iLayer0W * sin (dRAngle2));
		res.ptLB = cv::Point2d (res.ptLT.x + iLayer0H * sin (dRAngle2), res.ptLT.y + iLayer0H * cos (dRAngle2));
		res.ptRB = cv::Point2d (res.ptRT.x + iLayer0H * sin (dRAngle2), res.ptRT.y + iLayer0H * cos (dRAngle2));
		res.ptCenter = cv::Point2d ((res.ptLT.x + res.ptRT.x + res.ptRB.x + res.ptLB.x) / 4,
			(res.ptLT.y + res.ptRT.y + res.ptRB.y + res.ptLB.y) / 4);
		res.dAngleDeg = InternalToObjectAngleDeg (vecAllResult[i].dMatchAngle);
		res.dScore = vecAllResult[i].dMatchScore;
		res.bPosOnBorder = vecAllResult[i].bPosOnBorder;
		res.bSubPixelApplied = vecAllResult[i].bSubPixelApplied;
		res.iMaxScoreIndex = vecAllResult[i].iMaxScoreIndex;
		res.dAngleStepDeg = vecAllResult[i].dAngleStepDeg;
		for (int y = 0; y < 3; y++)
			for (int x = 0; x < 3; x++)
				res.vecScore3x3[x][y] = vecAllResult[i].vecResult[x][y];
		pResult->vecMatches.push_back (res);
	}

	pResult->dElapsedMs = std::chrono::duration<double, std::milli> (std::chrono::steady_clock::now () - tStart).count ();
}

} // namespace ncc
} // namespace match
