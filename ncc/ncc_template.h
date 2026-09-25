// ncc_template.h — 已学习的 NCC 模板模型（金字塔 + 逐层统计量）
// 不依赖 MFC / HALCON；Save/Load 定义在 ncc_serialize.cpp
#pragma once

#include "ncc_types.h"

namespace match {
namespace ncc {

// 模型的一层金字塔数据（对应原 s_TemplData 的逐层数组）
struct TemplateLevel
{
	cv::Mat matPyr;            // 该层模板（CV_8UC1）
	cv::Scalar mean;           // 该层均值
	double dNorm = 0.0;        // 归一化后的标准差范数
	double dInvArea = 0.0;     // 1 / 面积
	bool   bEqual1 = false;    // 常数图：分母直接置 1
};

class TemplateModel
{
public:
	TemplateModel () = default;
	// 模型内含 cv::Mat，按值拷贝代价高且易误用，统一用 shared_ptr 传递
	TemplateModel (const TemplateModel&) = delete;
	TemplateModel& operator= (const TemplateModel&) = delete;

	// 从模板图学习（等价原 CMatchToolDlg::LearnPattern）
	// matTemplate 必须为 CV_8UC1；失败抛 NccException
	void Learn (const cv::Mat& matTemplate, const LearnParams& params = LearnParams ());

	void Clear () noexcept;
	bool IsLearned () const noexcept { return m_bLearned; }

	int  LevelCount () const noexcept { return (int)m_vecLevel.size (); }
	int  TopLayer () const noexcept { return (int)m_vecLevel.size () - 1; }
	const std::vector<TemplateLevel>& Levels () const noexcept { return m_vecLevel; }
	const cv::Mat& PyramidLevel (int iLevel) const;   // 越界抛 NccException
	cv::Size Level0Size () const noexcept;            // 原尺寸模板
	cv::Size TopLevelSize () const noexcept;          // 顶层模板
	int  BorderColor () const noexcept { return m_iBorderColor; }
	const LearnParams& Params () const noexcept { return m_params; }
	Polarity Metric () const noexcept { return m_params.metric; }

	// 序列化（实现在 ncc_serialize.cpp）
	void Save (const std::string& strFileName) const;
	void Load (const std::string& strFileName);

private:
	std::vector<TemplateLevel> m_vecLevel;
	LearnParams m_params;
	int  m_iBorderColor = 0;
	bool m_bLearned = false;
};

} // namespace ncc
} // namespace match
