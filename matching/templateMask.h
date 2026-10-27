#ifndef SHAPE_BASED_MATCHING_TEMPLATEMASK_H
#define SHAPE_BASED_MATCHING_TEMPLATEMASK_H

// 模板 mask：创建时接收二值图（CV_8U，0/255），内部与模型文件使用行主序
// 游程编码（RLE）。255/非零 = 参与模板，0 = 排除。
//
// RLE 布局：
//   rowOffset[r] .. rowOffset[r+1]  是第 r 行的 runs 下标范围
//   每个 run = (start, length)，行内列区间 [start, start+length)
//
// 约定与 HALCON 的模板 domain 类似：mask 可以为任意形状，不要求矩形；
// 全 1 mask 是“整幅模板”的特例。

#include <opencv2/core.hpp>

#include <fstream>
#include <vector>

namespace match {

struct MaskRun
{
    int start = 0;
    int length = 0;
};

class TemplateMask
{
public:
    int width = 0;
    int height = 0;
    int area = 0;                       ///< mask 内像素总数
    std::vector<int> rowOffset;         ///< height + 1
    std::vector<MaskRun> runs;

    TemplateMask() = default;

    bool empty() const { return width <= 0 || height <= 0 || area <= 0; }
    bool full() const { return width > 0 && height > 0 && area == width * height; }

    /// 从二值图构造；mask 的 0 表示排除，非 0 表示参与。
    /// 若 mask 尺寸与 width/height 不一致，会先用最近邻缩放到目标尺寸。
    static TemplateMask fromMat(const cv::Mat& mask, int width = 0, int height = 0);

    /// 全 1 mask。
    static TemplateMask fullMask(int width, int height);

    /// 转回二值图（CV_8U，0/255），用于 UI 显示/调试。
    cv::Mat toMat() const;

    /// 最近邻缩放到新的尺寸；用于金字塔层。
    TemplateMask resized(int newWidth, int newHeight) const;

    /// 按角度旋转（同一尺寸、最近邻、边界填 0）；用于 NCC 每个角度 pattern。
    TemplateMask rotated(double angleRad) const;

    /// 第 r 行的 runs 区间 [begin,end)。
    int rowRunBegin(int r) const { return rowOffset[r]; }
    int rowRunEnd(int r) const { return rowOffset[r + 1]; }

    /// 点 (row,col) 是否在 mask 内。
    bool contains(int row, int col) const;

    /// 当前 mask 与另一个 mask 的像素交集/较小面积；用于结果 NMS 的近似 footprint。
    /// 这里只实现轴对齐 mask 的重叠（两个 mask 必须同尺寸）；旋转 footprint
    /// 在调用方用 `rotated()` 后再比较。
    double overlapRatio(const TemplateMask& other) const;

    /// 序列化：宽、高、area、rowOffset、runs（扁平、无版本号）。
    void write(std::ofstream& f) const;
    static TemplateMask read(std::ifstream& f);

};

} // namespace match

#endif // SHAPE_BASED_MATCHING_TEMPLATEMASK_H
