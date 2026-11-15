#ifndef SHAPE_BASED_MATCHING_REGIONMORPHOLOGY_H
#define SHAPE_BASED_MATCHING_REGIONMORPHOLOGY_H

// HALCON 20.11 region 形态学算子复现：
//   erosion_circle / dilation_circle / opening_circle / closing_circle
//   erosion_rectangle1 / dilation_rectangle1 / opening_rectangle1 / closing_rectangle1
//
// 原理与反编译依据见
//   rea/_work/halcon_decomp/final/source/hlib/morphology/
//   CIPGolay.c（圆/矩形腐蚀膨胀包装）、CIPMorpho.c（开闭运算包装）、
//   HRLOpenClose.c（开闭组合顺序）、HRLMinkowski.c（任意结构元的 RL 算法）、
//   morph_rect_workers.c（HRLEroDilRect，矩形可分离算法）。
//
// 关键语义（均由 HALCON 20.11 实测确认）：
//   · 结构元圆 = gen_circle(0,0,Radius)：直径按 k=floor(2R) 量化；
//     k 偶数的圆心在两像素之间 (-0.5,-0.5)，k 奇数的圆心在像素 (0,0)；
//     k=3 是 5 像素十字的特殊情况；R<0.5 非法。
//   · 圆膨胀用结构元 B 本身，erosion_circle 用其反射 -B（HALCON 文档称
//     erosion_circle 为 Minkowski subtraction）；矩形腐蚀/膨胀都用同一个
//     非对称矩形 B（偶数尺寸时右侧/下侧多一像素）。
//   · opening = erosion → dilation，closing = dilation → erosion；
//     开闭运算内部两步都用 B 本身（文档 C 示例：erosion1 + minkowski_add1），
//     中间结果不裁剪，只有最终结果按 clip_region 裁剪。
//   · clip_region 使用进程内的“当前图像尺寸”；HALCON 初始为 128×128，
//     之后取见过的最大图像尺寸。这里由 Options::imageWidth/Height 显式给出。
//   · 空结果：HALCON 默认 store_empty_region='true' 返回一个空 region；
//     本接口返回空 Region，调用方可自行决定是否输出。

#include <cstdint>
#include <vector>

#include <opencv2/core/types.hpp>

namespace match {
namespace regionMorph {

/// 一段像素：x = row，y = 起始列 cb，z = 结束列 ce（闭区间）。
/// 与 HALCON 内部 RLNum 的 3×int16 段表一致，便于逐段复刻
/// IPRLErosion / IPThinning / HRLSeg。
using Run = cv::Point3i;

/// 游程编码 region：按 (row, cb) 升序，同行相邻/重叠段已合并。
struct Region
{
    std::vector<Run> runs;
    /// HALCON 的 region 形状标志：1 = 轴对齐实心矩形（gen_rectangle1 设置）。
    /// 矩形形态学算子会像 HALCON 一样走 bbox 快速路径。
    unsigned char shape = 0;

    bool empty() const { return runs.empty(); }
    bool isRectangle() const { return shape == 1; }
    double area() const;
    void normalize();          ///< 排序并合并同行相邻/重叠段
    void clear() { runs.clear(); shape = 0; }
};

struct Options
{
    bool clip = false;         ///< HALCON set_system('clip_region')
    int imageWidth = 0;        ///< clip 矩形宽（<=0 表示 0）
    int imageHeight = 0;       ///< clip 矩形高（<=0 表示 0）
    bool storeEmptyRegion = true; ///< false 时调用方应丢弃空结果
};

/// 8 个算子（名称与 HALCON 一一对应）。参数非法时抛 std::invalid_argument。
Region ErosionCircle(const Region& in, double radius, const Options& opt = Options());
Region DilationCircle(const Region& in, double radius, const Options& opt = Options());
Region OpeningCircle(const Region& in, double radius, const Options& opt = Options());
Region ClosingCircle(const Region& in, double radius, const Options& opt = Options());

Region ErosionRectangle1(const Region& in, int width, int height,
                         const Options& opt = Options());
Region DilationRectangle1(const Region& in, int width, int height,
                          const Options& opt = Options());
Region OpeningRectangle1(const Region& in, int width, int height,
                         const Options& opt = Options());
Region ClosingRectangle1(const Region& in, int width, int height,
                         const Options& opt = Options());

// ---------------------------------------------------------------- 工具

/// 从二值掩膜生成 region（mask[r*w+c] != 0 为前景）。
Region FromMask(const uint8_t* mask, int width, int height);

/// 生成矩形 region，并设置 HALCON 形状标志（对应 gen_rectangle1）。
/// 端点自动交换；无效矩形返回空 region。
Region MakeRectangle(int row1, int col1, int row2, int col2);

/// 生成前景掩膜（调用方给 bbox 与掩膜尺寸）；用于可视化/调试。
void ToMask(const Region& region, int width, int height, uint8_t* mask);

/// 按 HALCON 规则生成圆结构元的偏移集合 B（膨胀方向）。
std::vector<Run> CircleStructuringElement(double radius);

/// 按 HALCON 规则生成矩形结构元的偏移集合 B（膨胀方向）。
std::vector<Run> RectangleStructuringElement(int width, int height);

/// 圆结构元内部：k=floor(2R)。
int CircleSEIndex(double radius);

/// HALCON IPThinning（skeleton 算子内部的细化算法）的逐像素复现。
///
/// 反编译依据：rea/_work/halcon_decomp/final/source/hlib/region/CIPSkel.c
///   sub_1827DE540 (0x27de540)。语义：
///   · 网格值 0=背景、1=游程端点/上下边界、2=游程内部；
///   · 候选像素按 0/1/2 邻域规则迭代删除，删除后把 4 邻域的 2 提升为 1；
///   · 再做一次 2×2 角点预清理和两趟楼梯端点清理（带提升的迭代）。
/// 已用 HALCON 20.11 公开算子 skeleton 做 oracle：116 组真实 NMS 输入
/// （bigModel1 建模全部阈值扫描）逐像素完全一致。
Region Thinning(const Region& in);

// ---------------------------------------------------------------- 任意结构元
//
// select_shape_proto 的 covers/fits 需要“region 作为结构元”的腐蚀/开运算。
// 语义与 HALCON 内部 HRLErosion2 / HRLOpening 一致：
//   ErosionSE(R, M)  = { q | q + M ⊆ R }（HRLErosion2 对 M 先反射，
//                      再交给 HRLMinkowskiSub2，两者反射抵消）
//   DilationSE(R, M) = R ⊕ M（HRLMinkowskiAdd1）
//   OpeningSE        = DilationSE(ErosionSE(R, M), M)
// 结构元坐标按像素偏移使用；调用方通常先把 M 平移到 (0,0)，结果只用到
// 面积/非空等与平移无关的量。
Region ErosionSE(const Region& in, const Region& se);
Region DilationSE(const Region& in, const Region& se);
Region OpeningSE(const Region& in, const Region& se);

} // namespace regionMorph
} // namespace match

#endif
