// ncc_types.h — NCC 模板匹配核心：数据类型、参数与错误处理
// 本模块不依赖 MFC，也不依赖 HALCON，只依赖 OpenCV 与 STL，可独立使用与单测。
#pragma once

#include <opencv2/core.hpp>
#include <stdexcept>
#include <string>
#include <vector>

namespace match {
namespace ncc {

// ---------------- 常量（原为 MatchToolDlg.cpp 顶部的宏） ----------------
constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg2Rad = kPi / 180.0;
constexpr double kRad2Deg = 180.0 / kPi;
constexpr double kVisionTol = 1e-7;        // 原 VISION_TOLERANCE
constexpr int    kMatchCandidateNum = 5;   // 原 MATCH_CANDIDATE_NUM
constexpr int    kAllMatchesCap = 200;     // NumMatches=0(全部) 时的内部上限

// ---------------- 错误处理 ----------------
enum class ErrorCode
{
	Ok = 0,
	EmptyImage,             // 输入图像为空
	UnsupportedImageType,   // 图像类型不支持（要求 CV_8UC1）
	TemplateTooLarge,       // 模板比搜索图还大
	NotLearned,             // 模型未学习
	BadParameter,           // 参数非法
	AngleRangeInvalid,      // 角度范围设定异常（原 UI 的 AfxMessageBox 分支）
	PyramidTooDeep,         // 金字塔层数非法
	SerializeFormat,        // 模型文件格式错误
	SerializeVersion,       // 模型文件版本不支持
	IoError,                // 文件读写失败
	Internal
};

// 返回错误码的可读名称（用于日志与错误消息）
const char* ErrorCodeName (ErrorCode code) noexcept;

// 核心统一异常类型。核心对外不抛 MFC/HALCON 异常；
// HALCON 适配层负责把它翻译成 HalconCpp::HException。
class NccException : public std::runtime_error
{
public:
	NccException (ErrorCode code, const std::string& strMsg)
		: std::runtime_error (strMsg), m_code (code) {}
	ErrorCode Code () const noexcept { return m_code; }
private:
	ErrorCode m_code;
};

// ---------------- 枚举 ----------------
// 极性模式：对应 HALCON 的 Metric 参数
enum class Polarity
{
	UsePolarity,             // 只认可正相关（本核心的历史行为）
	IgnoreGlobalPolarity     // 得分取 |NCC|，等价于同时尝试反相（HALCON 语义）
};

// 亚像素模式：对应 HALCON 的 SubPixel 参数
enum class SubPixelMode
{
	None,                    // 不估计
	Interpolation,           // 目前同样使用最小二乘估计（见 README 的语义说明）
	LeastSquares             // 3x3 邻域最小二乘（原 SubPixEsimation）
};

// ---------------- 角度区间（单位：度，内部约定） ----------------
// 枚举规则：从 dStartDeg 出发按步长走向 dEndDeg，**包含首个到达或越过 dEndDeg 的值**
// （与原实现 `for (a = tol...; a < end + step; a += step)` 的取法一致）。
// start <= end 为升序，start > end 为降序（HALCON 的负 AngleExtent 即降序）。
struct AngleRangeDeg
{
	double dStartDeg = 0.0;
	double dEndDeg = 0.0;
};

// ---------------- 学习（建模）参数 ----------------
struct LearnParams
{
	int    iMinReduceArea = 256;    // 原 UI 的 MinReduceArea，用于推导自动金字塔层数
	int    iNumLevels = -1;         // -1 = 自动；>=1 = 显式层数（含第 0 层）
	double dAngleStartDeg = -180.0; // 模型训练角度范围（内部约定，度）
	double dAngleExtentDeg = 360.0; // 可负
	double dAngleStepDeg = -1.0;    // <0 = 自适应 atan(2/max(顶层模板宽,高))
	Polarity metric = Polarity::UsePolarity;
};

// ---------------- 搜索参数 ----------------
struct MatchParams
{
	// ---- 阈值与数量 ----
	double dMinScore = 0.5;                 // 原 m_dScore / HALCON MinScore
	int    iMaxPos = 70;                    // 原 m_iMaxPos / HALCON NumMatches
	int    iMaxCandidatesPerAngle = -1;     // -1 => iMaxPos + kMatchCandidateNum - 1（保持原行为）
	double dMaxOverlap = 0.0;               // 原 m_dMaxOverlap / HALCON MaxOverlap

	// ---- 角度 ----
	// 最多两段搜索区间（HALCON 的 [AngleStart, AngleStart+AngleExtent]，单位：内部约定度）。
	// 每段区间按"以 0 为对齐点的角度栅格"枚举（见 EnumerateAngleGrid），保证 0 度在栅格上。
	AngleRangeDeg vecRanges[2];
	int    iRangeCount = 1;                 // 0 => 只搜 0 度
	double dAngleStepDeg = -1.0;            // <0 => 自适应

	// ---- 极性 ----
	bool     bBitwiseNotSrc = false;        // 原 m_ckBitwiseNot：对搜索图取 255-x
	Polarity metric = Polarity::UsePolarity;// HALCON Metric

	// ---- 层 ----
	int    iStartLayer = -1;                // -1 = 模型顶层
	int    iStopLayer = 0;                  // 原 m_bStopLayer1 ? 1 : 0

	// ---- 精度与加速 ----
	SubPixelMode subPixel = SubPixelMode::None;
	bool   bUseSIMD = false;                // 只作用于精修层，粗搜恒用 OpenCV 的 matchTemplate

	// ---- 调试 ----
	bool   bCollectDebug = false;
};

// ---------------- 结果 ----------------
struct MatchResult
{
	cv::Point2d ptLT, ptRT, ptRB, ptLB, ptCenter;
	double dAngleDeg = 0.0;                 // (-180, 180]，逆时针为正的物体旋转（= 原 dMatchedAngle 取负）
	double dScore = 0.0;
	bool   bPosOnBorder = false;
	bool   bSubPixelApplied = false;
	int    iMaxScoreIndex = -1;             // 亚像素估计用的角度下标（0..2）
	double dAngleStepDeg = 0.0;             // 最低层的角度步长
	double vecScore3x3[3][3] = {};          // 最低层 3x3 邻域 NCC 值
};

// 顶层粗搜产生的候选点（仅 bCollectDebug 时收集，供 UI 画图）
struct TopLayerCandidate
{
	cv::Point2f pt;
	double dScore = 0.0;
	double dAngleDeg = 0.0;
};

struct FindResult
{
	std::vector<MatchResult> vecMatches;    // 分数降序，数量 <= iMaxPos
	double dElapsedMs = 0.0;
	int    iTopLayer = 0;                   // 实际使用的起始层
	std::vector<TopLayerCandidate> vecTopLayerCandidates;   // 仅 bCollectDebug
	cv::Mat matTopLevelSrc;                 // 顶层搜索图（UI 画框用，浅拷贝共享数据）
	cv::Mat matInvertedSrc;                 // bBitwiseNotSrc 时的取反图（UI 的调试窗口用）
};

} // namespace ncc
} // namespace match
