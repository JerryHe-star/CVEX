// HALCON morphology 分类的测试辅助层：
//   · 从图像/掩膜构造 RL region（对应 HALCON threshold / read_region）；
//   · 按算子名分发到 regionMorphology.h 里的 8 个形态学算子 + thinning；
//   · region 统计（面积、游程数、包围盒），供命令行输出。
//
// 本层不做任何算法近似：所有形态学语义都在 regionMorphology.cpp 中按
// HALCON 20.11 反编译实现，这里只负责参数解析与数据搬运。
#pragma once

#include "regionMorphology.h"

#include <opencv2/core.hpp>

#include <cstddef>
#include <string>

namespace halcon_morph {

using match::regionMorph::Region;

enum class Op {
    ErosionCircle,
    DilationCircle,
    OpeningCircle,
    ClosingCircle,
    ErosionRectangle1,
    DilationRectangle1,
    OpeningRectangle1,
    ClosingRectangle1,
    Thinning,
};

struct Params {
    double radius = 1.0;   // circle 类算子
    int width = 0;         // rectangle1 类算子（列方向）
    int height = 0;        // rectangle1 类算子（行方向）
    match::regionMorph::Options regionOpt; // clip 语义
};

bool parseOp(const std::string& name, Op& op);
const char* opName(Op op);
bool isCircleOp(Op op);
bool isRectangleOp(Op op);

// HALCON threshold 的包含边界语义：low <= gray <= high。
// gray 支持 CV_8U / CV_16U / CV_32F；invert 时取补（在图像范围内）。
Region thresholdRegion(const cv::Mat& gray, double low, double high, bool invert);

// 二值掩膜（非 0 = 前景）→ region。
Region maskRegion(const cv::Mat& mask);

Region applyOp(const Region& in, Op op, const Params& p);

struct RegionStats {
    double area = 0.0;
    std::size_t runs = 0;
    int row1 = 0, col1 = 0, row2 = -1, col2 = -1; // 空 region 时 row2 < row1
    bool empty() const { return row1 > row2 || col1 > col2; }
};

RegionStats computeStats(const Region& r);

} // namespace halcon_morph
