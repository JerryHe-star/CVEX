// ncc_matcher.h — 在搜索图中查找已学习的模板（金字塔 NCC 搜索）
// 不依赖 MFC / HALCON。内部使用 cv::parallel_for_ 并行，且外层循环带
// "迭代数 > 1 才并行"的保护（单次迭代时再套一层并行会让内部 OpenCV 核心被
// 嵌套守卫降级为单线程，实测更慢）。
#pragma once

#include "ncc_template.h"
#include "ncc_types.h"

namespace match {
namespace ncc {

class NccMatcher
{
public:
	// 在 matSrc 中搜索 model。matSrc 必须为 CV_8UC1。
	// 结果写入 pResult（分数降序，数量 <= params.iMaxPos）；失败抛 NccException。
	static void Find (const cv::Mat& matSrc, const TemplateModel& model,
		const MatchParams& params, FindResult* pResult);
};

} // namespace ncc
} // namespace match
