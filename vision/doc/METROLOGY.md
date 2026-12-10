# 2D Metrology（metrology model）实现说明

> 2026-12-08。实现位于 [`src/metrology/metrology.h`](../src/metrology/metrology.h) /
> [`metrology.cpp`](../src/metrology/metrology.cpp)，CLI/GUI 注册在
> [`apps/ops/ops_registry.cpp`](../apps/ops/ops_registry.cpp)。
> 真值生成探针：[`apps/probe/probe_metrology.cpp`](../apps/probe/probe_metrology.cpp)；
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
[METROLOGY_SPEED.md](METROLOGY_SPEED.md)。
