# 2D Metrology 与 1D 测量（HALCON 20.11）实现说明

> 2026-12-10。实现位于 [`src/metrology/metrology.h`](../src/metrology/metrology.h) /
> [`metrology.cpp`](../src/metrology/metrology.cpp)，CLI/GUI 注册在
> [`apps/ops/ops_registry.cpp`](../apps/ops/ops_registry.cpp)。
> 真值生成探针：[`apps/probe/probe_metrology.cpp`](../apps/probe/probe_metrology.cpp)
> （metrology）、[`apps/probe/probe_measure2.cpp`](../apps/probe/probe_measure2.cpp)
> （1D 测量）；
> 回归：[`tests/metrology_test.cpp`](../tests/metrology_test.cpp) +
> [`tests/data/metrology_golden.txt`](../tests/data/metrology_golden.txt)。

## 1. 覆盖的算子

| 算子 | 说明 |
|---|---|
| `create_metrology_model` | 创建模型；返回 handle（1 起），并设为当前模型 |
| `set_metrology_model_image_size` | 设置/修改图像尺寸；会重建已有对象的测量区域 |
| `add_metrology_object_circle_measure` | 加圆：`row, column, radius` |
| `add_metrology_object_ellipse_measure` | 加椭圆：`row, column, phi, radius1, radius2` |
| `add_metrology_object_line_measure` | 加直线：`row_begin, column_begin, row_end, column_end` |
| `add_metrology_object_rectangle2_measure` | 加旋转矩形：`row, column, phi, length1, length2` |
| `add_metrology_object_generic` | 通用入口：`shape` + `shape_param` 逗号分隔参数 |
| `apply_metrology_model` | 在图像上执行测量并拟合；结果写回模型 |
| `get_metrology_object_result` | 取 `all_param` / `score` / `used_edges`（row/column/amplitude） |
| `get_metrology_object_result_contour` | 取结果 XLD 轮廓，`resolution` 控制点距 |

`measure_length1`（垂直边界半宽）、`measure_length2`（沿边界半宽）、
`measure_sigma`、`measure_threshold` 在 add 时给出；其余通用参数通过
`num_measures` / `measure_distance` / `measure_select` / `measure_transition` /
`measure_interpolation` / `min_score` / `num_instances` / `distance_threshold` /
`max_num_iterations` / `rand_seed` / `start_phi` / `end_phi` / `point_order`
控制（与 HALCON `set_metrology_object_param` 名称一致）。

### 1.1 1D 测量算子（HALCON 兼容）

| 算子 | 说明 |
|---|---|
| `gen_measure_rectangle2` | 创建测量对象并返回 handle；参数 `row, column, phi, length1, length2, width, height, interpolation` |
| `measure_pos` | 沿主轴提取边缘：`RowEdge / ColumnEdge / Amplitude / Distance` |
| `measure_pairs` | 提取边缘对：`RowEdgeFirst/Second`、`IntraDistance`、`InterDistance` |
| `close_measure` | 释放测量对象 |
| `set_fuzzy_measure` | 给测量对象设置模糊函数（`contrast/gray/position/.../size`） |
| `set_fuzzy_measure_norm_pair` | 设置按 `PairSize` 归一化的 pair 模糊函数 |
| `reset_fuzzy_measure` | 删除某个模糊集合 |
| `fuzzy_measure_pos` | 带模糊评分的边缘（返回 `FuzzyScore`） |
| `fuzzy_measure_pairs` | 带模糊评分的边缘对（禁止交叉/包含） |
| `fuzzy_measure_pairing` | 带模糊评分、允许交叉/包含的配对（`NumPairs`） |

语义见 §3.5 / §3.6；这些算子是 HALCON 1D Measuring 的原生接口，可用于在
ROI 内自己组合（例如用 `measure_pairs` 或 `fuzzy_measure_pairs` 一次取出一根
粗线的两条边缘）。

## 2. 用法

### 2.1 C++

```cpp
#include "metrology.h"
#include "vision_io.h"

cv::Mat gray;
std::string err;
vision::loadGray("part.png", gray, err);
hv::Image image = hv::Image::fromMat(gray);

hv::MetrologyModel model;
model.setImageSize(image.width(), image.height());

hv::MetrologyObjectParams gp;
gp.numMeasures = 12;                 // 0 = 按 measure_distance 自动
model.addObject(hv::MetrologyShape::Circle, {64.3, 63.6, 20.4},
                10.0, 3.0, 1.0, 30.0, gp);
model.apply(image);

const hv::MetrologyResult& r = model.object(0).results().at(0);
// circle: r.params = {row, column, radius}
const std::vector<hv::XldCont> contour =
    model.object(0).resultContours(0, 1.5);
```

### 2.2 CLI（同一进程内保持模型状态）

```bat
vision_ops script --file circle.metrology --input part.png --out-dir out
```

`circle.metrology`：

```text
create_metrology_model
set_metrology_model_image_size width=128 height=128
add_metrology_object_circle_measure row=64.3 col=63.6 radius=20.4 \
    measure_length1=10 measure_length2=3 num_measures=12
apply_metrology_model
get_metrology_object_result result_type=all_param
get_metrology_object_result_contour resolution=1.5
```

`vision_ops run` 是单算子、单进程，无法跨进程保存 handle；需要
create→add→apply→get 链时用 `script`（或 GUI 里连续运行）。
`handle=0` 表示“当前模型”，通常不用显式传 handle。

### 2.3 GUI

`vision_ops`/`vision_gui` 的算子表新增「度量」分类。GUI 里依次运行
create → add → apply → get 即可；handle 默认使用最近创建的模型。

## 3. 算法

### 3.1 测量区域

每个对象的测量区域是沿边界布置的旋转矩形，中心在边界上；
`Length1` 沿法向（边缘搜索方向），`Length2` 沿切线。

- **圆**：`N` 个区域沿圆周均布，`theta_i = 2*pi*i/N`，
  center = `(cy - r*sin(theta), cx + r*cos(theta))`，phi = `theta`；
  自动 `N = max(3, round(2*pi*r/measure_distance))`。
- **椭圆**：参数 `t = -2*pi*i/N`，点 `(a*cos t, b*sin t)` 旋转 phi；
  外法向为隐函数梯度；自动 `N = max(5, round(perimeter/measure_distance))`。
- **直线**：沿线段等距放置（两端各内缩 `measure_length2`），
  profile 方向为“面向终点时的右侧法向”；自动
  `N = max(2, round((length-2*L2)/measure_distance)+1)`。
- **矩形**：四条边分别布置；长边/短边数量按长度分配，最少 2/边；
  位置从角落内缩 `2*measure_length2`；自动数量 = `round(2*L/measure_distance)`
  每边，最少 2。

> **关键 HALCON 行为（探针发现）**：`gen_measure_rectangle2` 内部把测量
> 矩形中心**取整到像素网格**，但 `get_metrology_object_measures` 返回的是
> 未取整的名义矩形。复刻时在 `makeProfile()` / `extractEdges()` 里对
> `region.row/column` 做 `round`，这是圆形/矩形结果能对到 0.1 px 的关键。

### 3.2 1D 剖面与亚像素边缘

对每个测量区域：

1. 沿主轴取整数距离 `s = -floor(L1) .. floor(L1)`；
2. 每个 `s` 在切线方向取 `t = -floor(L2) .. floor(L2)`，双线性/最近邻/
   双三次插值后平均（切片平均）；
3. 与高斯一阶导数核（半径 `ceil(4*sigma)`）卷积；
4. `|response| >= measure_threshold` 的局部极值；
5. 三点抛物线插值得到亚像素 `s`，边缘点 = 取整后的中心 + `s*主轴`；
6. `measure_transition` 过滤符号（positive = 暗→亮），`measure_select`
   取 first/last/all。

### 3.3 拟合

- **直线**：总体最小二乘（TLS），端点为内点投影的极值（保持初始
  begin→end 方向）。
- **圆**：Kasa 代数初值 + 几何距离 Gauss-Newton。
- **椭圆**：二次曲线线性最小二乘（`F=-1` 参数化）→ 中心/轴/角度；
  与初值同向。
- **矩形**：按初始矩形把点分到四条边，每边 TLS 拟合，求四条边线的
  中心/朝向/半边长。
- **RANSAC**：先用全部点做确定性拟合；score 不足时按
  `min_score`/`distance_threshold`/`max_num_iterations`/`rand_seed`
  随机采样（line 2、circle 3、ellipse 5、rect 8 点）并用内点重拟合。
  `num_instances > 1` 时移除已用边缘后重复。
- score = 使用边缘数 / 测量区域数（上限 1）。

### 3.4 结果轮廓采样

- 圆：`n = max(8, round(2*pi*r/resolution))`，t=0 起，闭合重复首点。
- 椭圆：先 64 等分参数 t，再对弦长 > resolution 的段递归细分
  （HALCON 的 117 点/1.5 px 即由此得到）。
- 矩形：每条边 `ceil(len/resolution)` 等分，从角点 `(+L1,-L2)` 起。
- 直线：`n = max(1, round(len/resolution))` 等分，不闭合。

### 3.5 1D 测量算子（gen_measure_rectangle2 / measure_pos / measure_pairs）

**坐标/参数约定**（HALCON 20.11 探针验证）：

- `Phi` 是测量矩形的**主轴**方向，剖面沿 `(-sin(phi), cos(phi))`（row, col）
  方向：`phi = 0` 沿列方向，`phi = pi/2` 沿行方向（向上，行号减小）。
- `Length1` 是沿主轴的半长（剖面长度 = `2*Length1`），`Length2` 是垂直主轴
  的半宽（切片平均宽度 = `2*Length2+1`）。
- 测量矩形中心在内部**取整到像素网格**（与 metrology 相同）。
- `Amplitude` 符号：沿主轴方向**由暗到亮为正**（HALCON 的 positive）。
  幅值与本实现的一阶导数响应成正比；与 HALCON 的差异约 1–5%
  （σ 越小差异越大，σ=1.5 时约 2.6%），阈值语义一致。

**tuple 长度与配对语义**（HALCON 文档 + 探针验证）：

- `measure_pos`：`Distance` 比边缘少 1，`Distance[i] = Edge[i+1] - Edge[i]`。
- `measure_pairs`：`IntraDistance` 与对数相同，`InterDistance` 少 1；
  `IntraDistance[i] = Second[i] - First[i]`，
  `InterDistance[i] = First[i+1] - Second[i]`。
- `Transition`：`positive` = 第一边缘暗→亮（第二亮→暗）；`negative` 相反；
  `all` = 用**第一条边缘**的极性决定整组；`*_strongest` 先在连续同号边缘里
  取 |amplitude| 最大的那条。连续同号边缘按 HALCON 规则取第一条参与配对。
- `Select`：`first`/`last` 作用在边缘（measure_pos）或边缘对（measure_pairs）。
- handle 语义与 metrology 一致：`handle=0` 表示当前测量对象；`close_measure`
  后失效。

**实测**（`E:\test\measure\sample\1.png`，ROI 中心 (1431.43, 5197.22)，
`phi = pi/2`，`length1 = 160.18`，`length2 = 5`）：

```text
gen_measure_rectangle2 row=1431.43 col=5197.22 phi=1.5707963268 length1=160.18 length2=5 width=0 height=0
measure_pos sigma=1.5 threshold=30
measure_pairs sigma=1.5 threshold=30 transition=negative
```

`measure_pos` 得到 8 条边缘（从下到上：1487.27 / 1472.17 / 1436.05 /
1421.68 / 1409.34 / 1395.21 / 1358.56 / 1343.15），`measure_pairs` 一次
得到 4 对（每根粗黑线的上下边缘），`IntraDistance` = 15.10 / 14.37 /
14.13 / 15.41 px。也就是说“4 根粗线 → 8 条边缘线”可以直接用 HALCON 原生
算子完成：`measure_pairs` 给出每根粗线的两条边缘与宽度，`measure_pos`
给出所有边缘。

**限制**：

- 与 HALCON 一样忽略 Image 的 domain；需要排除区域请新建测量对象。
- 双线性/双三次插值要求 ROI 外还有 1/2 px 余量；越界采样本实现按边缘
  像素钳制（HALCON 直接不计算灰度），贴边 ROI 的边缘位置可能略有差异。
- `Amplitude` 未做 HALCON 的精确归一化（见上，差 1–5%）。

### 3.6 模糊测量（fuzzy_measure_pos / fuzzy_measure_pairs / fuzzy_measure_pairing）

**接口**：

```text
gen_measure_rectangle2 ...
set_fuzzy_measure set_type=size function=0,0,10,0.5,20,1,40,0
set_fuzzy_measure_norm_pair pair_size=13.45 set_type=size function=0.7,0,1,1,1.3,0
reset_fuzzy_measure set_type=size
fuzzy_measure_pos sigma=1.5 amp_thresh=30 fuzzy_thresh=0.5
fuzzy_measure_pairs sigma=1.5 amp_thresh=30 fuzzy_thresh=0.5 transition=negative
fuzzy_measure_pairing sigma=1.5 amp_thresh=30 fuzzy_thresh=0.5 transition=negative pairing=no_restriction num_pairs=0
```

- 模糊函数 = 分段线性（`x,y,x,y,...`，x 严格升序，y∈[0,1]，区间外按端点
  值常量延伸），与 `create_funct_1d_pairs` 等价；同类型再次设置会替换。
- 支持的集合类型（与 HALCON 一致）：
  - 绝对：`contrast`、`gray`、`position`、`position_center`、`position_end`、
    `position_first_edge`、`position_last_edge`、`position_pair_center`、
    `position_pair_end`、`position_first_pair`、`position_last_pair`、`size`；
  - 归一化 pair：上述 `position*` / `position_pair*`、`size`、`size_diff`、
    `size_abs_diff`，x 再除以 `pair_size`。
- 评分 = 已定义集合权重的**几何平均**；`contrast`/`position*` 用在 pair 上时
  取两边缘权重的几何平均；`size`/`gray`/`position_pair*` 只用于 pair。
  `fuzzy_thresh` 过滤 `score < fuzzy_thresh` 的结果（范围 [0,1]）。
- 特征坐标：`q = s + floor(Length1)`（s 为相对取整后中心的剖面坐标）；
  参考点 `begin=0`、`center=half1+0.5`、`end=2*half1+1`；pair 用两边缘
  中点，`position_first/last_pair` 取候选 pair 的最小/最大中心；
  `gray` = 两边缘之间剖面采样均值；`size` = 两边缘剖面距离。
- `fuzzy_measure_pairs`：生成**所有**起始/结束边缘组合，按分数从高到低贪心
  选取互不重叠（禁止交叉/包含）的 pair，再按位置排序；没有 `Select`。
- `fuzzy_measure_pairing`：同样生成所有组合，按分数从高到低返回前
  `num_pairs` 个（0 = 全部），允许交叉/包含；没有 `InterDistance`。
- 三个 `fuzzy_measure_*` 都没有 `Select` 参数（与 HALCON 一致），
  过滤只由 `FuzzyThresh` 完成。
- 输出比 `measure_*` 多 `FuzzyScore`；pairs 还多 `RowEdgeCenter/ColumnEdgeCenter`。

**实测**（`E:\test\measure\sample\1.png`，4 根粗黑线，ROI 中心
(1431.43, 5197.22)，`phi=pi/2`）：

```text
gen_measure_rectangle2 row=1431.43 col=5197.22 phi=1.5707963268 length1=160.18 length2=5 width=0 height=0
set_fuzzy_measure set_type=size function=0,0,10,0,13,1,16,1,20,0
fuzzy_measure_pairs sigma=1.5 amp_thresh=30 fuzzy_thresh=0.5 transition=negative
```

得到 4 对（每根线的上下边缘），宽度 15.10 / 14.38 / 14.13 / 15.41 px，
与 HALCON 输出一致（误差 < 0.03 px）。

**限制**：

- `position` 类特征用剖面采样坐标（`q`），已与 HALCON 逐值对齐；
  `gray` 用严格位于两边缘之间的采样均值，与 HALCON 差约 0.1%（边缘
  亚像素加权不同）。
- 多个候选 pair 分数完全相同时，本实现的贪心按（起始边、结束边）顺序
  取舍；HALCON 在“分数并列”的极端情况下可能给出另一组等分解（用有明确
  峰值的三角函数时两者一致）。
- `fuzzy_measure_pos` 的 `Amplitude` 与 `measure_pos` 同源，幅值差 1–5%，
  因此 `contrast` 集合的分数会有 ~0.02 的差异。

## 4. HALCON 20.11 对拍

测试图：`tests/data/metrology/*.png`（128×128，16×16 超采样抗锯齿，
由 [`apps/probe/make_metrology_images.py`](../apps/probe/make_metrology_images.py)
生成）。HALCON 真值由 `probe_metrology.exe` 生成，见
[`tests/data/metrology_golden.txt`](../tests/data/metrology_golden.txt)。

| 对象 | 参数最大偏差 | 结果轮廓点数 |
|---|---|---|
| circle（12 区域） | center 0.11 px，radius 0.0065 px | 86（HALCON 86） |
| rectangle2（16 区域） | center 0.19 px，phi 0.0004 rad，L1 0.07 px | 131（HALCON 131） |
| ellipse（16 区域） | center 0.017 px，phi 7e-6 rad，轴 0.007 px | 117（HALCON 117） |
| line（12 区域） | 端点 < 0.001 px | 45（HALCON 45） |

`vision_tests metrology` 的容差按上表留余量：circle 0.2 px、rect 0.25 px、
ellipse 0.1 px、line 0.05 px；角度 0.01 rad。全部 0 失败。

### 重新生成真值

```bat
rem 1) 构建 HALCON 探针（HALCON 20.11 SDK）
apps\probe\build_metrology.bat

rem 2) 生成测试图（如未提交）
python apps\probe\make_metrology_images.py
rem 把 build\metrology\{circle_aa,rect_aa,ellipse_aa,line_edge_aa}.png
rem 复制为 tests\data\metrology\{circle,rect,ellipse,line}.png

rem 3) 生成 golden
python apps\probe\gen_metrology_golden.py

rem 4) 验证
build\bin\Release\vision_tests.exe metrology -v
```

## 5. 已知限制
- **剖面细节**：HALCON 的 measure 对象用预计算采样表/定点权重，本实现用
  连续双线性。圆形 center 约 0.1 px、矩形约 0.2 px 的系统差来自这里；
  干净图像上不影响工程使用，但未做到逐位一致。
- **RANSAC 随机性**：`rand_seed`/`max_num_iterations` 只影响随机采样，
  随机序列未与 HALCON 对齐；多实例/强遮挡场景下实例顺序可能不同。
- **`instances_outside_measure_regions`**：参数已解析，但未实现
  “结果必须落在测量区域主轴内”的完整校验。
- **圆弧**：`start_phi`/`end_phi`/`point_order` 已用于测量区域布置；
  `get_metrology_object_result_contour` 目前仍按整圆/整椭圆输出。
- **`used_edges`**：返回原始测量边缘点；HALCON 可能返回投影到拟合形状后的点。
- **未实现的 metrology 算子**：`get_metrology_object_measures`、
  `get_metrology_object_model_contour`、`set/get_metrology_object_param`、
  `align_metrology_model`、read/write/serialize 等（不在本次需求内）。
- **度量单位**：只支持图像坐标；`camera_param`/`plane_pose` 世界坐标未实现。

## 6. 速度

与 HALCON 20.11 的分阶段耗时、full pipeline 对比、瓶颈分析与复现命令见
[METROLOGY_SPEED.md](METROLOGY_SPEED.md)；1D 测量/模糊测量的单独对比见
[MEASURE_SPEED.md](MEASURE_SPEED.md)（单张流程 7–80×；稳态轴向/近轴
0.6–0.7× HALCON 耗时，旋转 ~1.1×）。
