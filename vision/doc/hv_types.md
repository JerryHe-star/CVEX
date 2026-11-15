# hv 基础数据结构
## Region / Image / XldCont / ImageTuple

`vision_core` 的基础类型层，位于 `src/core/hv_types.h/.cpp`，设计目标：

- **高效**：Region 用 12 B 游程 + bbox/矩形缓存；Image 用连续 `cv::Mat`；
  XldCont 用 SoA 的 `x[]/y[]` float 数组；对象复制共享底层数据。
- **便利**：`fromMask/toMask`、`fromMat/toMat`、属性表、仿射变换、
  与现有 `regionMorphology` 的适配层。
- **与 HALCON XL 语义对齐**：12 B `{int32 row, cb, ce}` 闭区间、
  图像类型码、XLD 点属性/全局属性、domain 与通道分离。

```cpp
#include "hv_types.h"

hv::Region r = hv::Region::fromMask(mask);
hv::Image img = hv::Image::fromMat(cv::imread("in.png", cv::IMREAD_GRAYSCALE));
hv::XldCont c = hv::XldCont::fromMat(contourPoints);
```

---

## 1. Region

### 1.1 表示

```cpp
struct Run { int32_t row, cb, ce; };   // 12 B，闭区间 [cb, ce]
class Region { ... };
```

- 坐标范围 `[-2^30, 2^30-1]`，与 HALCON XL 的
  `MAX_FORMAT=1,073,741,824` 对齐；越界抛 `std::out_of_range`。
- 这对应 HALCON XL 的 RL 记录：`get_region_runs` 的每条游程是
  **int32 三元组**（12 B），而不是标准 HALCON 的 6 B/int16。
- 对外保证：按 `(row, cb)` 升序、同行相邻/重叠段已合并。
- `const` 方法可能惰性 normalize（内部 `runs_` 是 `mutable`），因此
  **不要并发读写同一个 Region**；需要线程安全时先调用 `normalize()`
  并只读共享。

### 1.2 构造

```cpp
hv::Region a = hv::Region::rectangle(2, 2, 10, 10); // 自动交换端点
hv::Region b = hv::Region::fromMask(mask);          // CV_8U，非 0 为前景
hv::Region c = hv::Region::fromMask(data, w, h, stride);

hv::Region d;
d.addRun(1, 0, 2);      // O(1) 追加；同行相邻自动合并
d.addRun(1, 3, 5);      // -> 合并成 [0..5]
d.addRun(5, 0, 2);      // 乱序也可以，下次查询时 normalize
```

`fromMask(const cv::Mat&)` 支持非连续 ROI（内部 clone）；`stride` 版本
可直接扫描外部 buffer。

### 1.3 查询/变换

```cpp
r.area();          // 矩形 O(1)，其他首次 O(n) 后缓存
r.bbox();          // BBox { row1, col1, row2, col2 }
r.isRectangle();   // 几何矩形检测（不只来源标记）
r.contains(row, col);
r.runCount();
r.runs();          // const std::vector<Run>&，保证已归一化

r.clipped(width, height);   // 裁剪到图像范围
r.translated(dr, dc);
cv::Mat mask = r.toMask(width, height, 255);
```

复杂度：

| 操作 | 复杂度 |
|---|---|
| `addRun`（顺序输入） | 均摊 O(1) |
| `normalize` | O(n log n)，仅在乱序时触发 |
| `area` 首次 / `bbox` 首次 | O(n)，之后 O(1) |
| `isRectangle` | O(n)，之后 O(1) |
| `contains` | O(log n + 同行段数) |
| `toMask` | O(游程覆盖像素) |

> 12 B 游程对齐 HALCON XL；图像单边上限 `2^30=1,073,741,824`。
> 如果以后需要超过 2^30，再考虑 int64 Region 变体（当前未实现）。

### 1.4 HALCON XL 内存对照（探针）

`_work/obj_probe_xl` 用 `halconcppxl.lib`/`halconxl.lib` 创建对象后读
RL 内存，确认了以下布局：

| 字段 | HALCON XL |
|---|---|
| `nRuns` | `+0x08`（int32） |
| `capacity` | `+0x10`（int32） |
| bbox | `+0xc8..+0xd4`（4×int32，row1/col1/row2/col2） |
| area | `+0xc0`（int64） |
| runs 指针 | `+0x130` |
| 内联 runs | `+0x138` |
| 游程记录 | `{int32 row, int32 cb, int32 ce}` = **12 B** |
| RL 头大小 | `0x138` |
| 图像单边上限 | `1,073,741,824`（官方扩展包手册） |

探针实例：`rect(1,2,4,6)` 的 runs 内存为 `1 2 6 / 2 2 6 / 3 2 6 / 4 2 6`，
每条 3 个 int32；`HImage("byte", 1000000, 1)` 可正常创建。

> XL 20.11 探针里 `gen_rectangle1(0,0,1000,3)` 返回 bbox `(0,0)-(127,3)`，
> 疑似 `clip_region` 的初始 128×128 当前图像域；该现象尚未闭环，但
> 不影响本库对 int32 坐标的建模。

---

## 2. Image

### 2.1 表示

```cpp
enum class PixelType : int32_t { Byte=1, Int4=2, Float=4, ... };

class Image {
    PixelType type_;
    cv::Mat plane0_;   // 单通道、continuous（Complex 为 CV_32FC2）
    cv::Mat plane1_;   // 仅 VectorField 的第二平面
    int64_t timestamp_;
};
```

- `cv::Mat` 只作为**像素平面存储**；domain 不放在 Image 里（用
  `ImageTuple` 或外部 Region）。
- 不变量：`plane0_` 非空时 `isContinuous()`；非连续 Mat 在
  `fromMat` 时自动 clone，`wrap` 则直接拒绝。
- `Image` 的拷贝是浅拷贝（`cv::Mat` 共享像素）；需要独立数据用
  `clone()`。

### 2.2 类型映射

| PixelType | 码 | plane0 | 字节/像素 |
|---|---:|---|---:|
| Byte | 1 | CV_8U | 1 |
| Int1 | 32 | CV_8S | 1 |
| Direction | 8 | CV_8U（语义靠 type） | 1 |
| Cyclic | 16 | CV_8U（语义靠 type） | 1 |
| Int2 | 512 | CV_16S | 2 |
| UInt2 | 1024 | CV_16U | 2 |
| Int4 | 2 | CV_32S | 4 |
| Float | 4 | CV_32F | 4 |
| Complex | 128 | CV_32FC2（交错 re,im） | 8 |
| VectorField | 2048 | 两个 CV_32F 平面 | 8 |
| Int8 | 4096 | 不支持（cv::Mat 无 CV_64S） | 8 |

### 2.3 构造/访问

```cpp
hv::Image img = hv::Image::create(hv::PixelType::Byte, 640, 480);
hv::Image f   = hv::Image::fromMat(cv::imread("in.png", 0)); // 推断 Byte
hv::Image g   = hv::Image::fromMat(mat, hv::PixelType::Float); // 自动转换
hv::Image vf  = hv::Image::fromPlanes(rowPlane, colPlane);     // VectorField
hv::Image w   = hv::Image::wrap(std::move(mat), hv::PixelType::Byte);

img.plane0();                 // cv::Mat&
img.rowPtr<uint8_t>(row);     // 原始行指针
img.convert(hv::PixelType::Float);
img.fill(0); img.setZero();
```

- `fromMat(mat)` 的多通道 Mat 会抛异常；颜色请拆成多个 `Image` 放进
  `ImageTuple`（或先用 `cv::split`）。
- `convert` 只支持简单标量类型；Complex / VectorField / Int8 抛异常。
- `convert` 目标与源类型相同时返回浅拷贝；需要独立像素用 `clone()`。

---

## 3. XldCont

### 3.1 表示

```cpp
class XldCont {
    std::vector<float> x_, y_;   // SoA，便于几何拟合顺序遍历
    bool closed_;
    int state_;                  // HALCON XLD +24 兼容
    std::vector<PointAttrib> pointAttrib_;   // name + float[n]
    std::vector<GlobalAttrib> globalAttrib_; // name + double[]
};
```

### 3.2 构造/访问

```cpp
hv::XldCont c(std::vector<float>{0, 3, 3},
              std::vector<float>{0, 0, 4}, true);
hv::XldCont d = hv::XldCont::fromMat(pts);   // Nx2 CV_32F 或 Nx1 CV_32FC2
hv::XldCont e = hv::XldCont::fromArrays(x, y, n);

c.size(); c.empty();
c.x(i); c.y(i); c.point(i);
c.xData(); c.yData();        // 直接指针，适合拟合
c.length(); c.area(); c.bounds();
c.transform(cv::Matx23f(1,0,2, 0,1,3)); // [a b tx; c d ty]
c.translate(dx, dy); c.scale(sx, sy);
cv::Mat m = c.toMat();       // Nx2 CV_32F
```

- `length()` 在 `closed()==true` 时加末点→首点；
- `area()` 按闭合多边形 shoelace 计算（不管 `closed_`，n<3 返回 0）；
- `bounds()` 返回 `cv::Rect2f`，空轮廓返回空 Rect。

### 3.3 属性

```cpp
c.setPointAttrib("edge_amp", std::vector<float>{1,2,3}); // 长度必须 == size()
const std::vector<float>* a = c.pointAttrib("edge_amp");
c.setGlobalAttrib("score", std::vector<double>{0.97});
```

- `push_back` 会给所有逐点属性补 0，保持“属性长度 == 点数”的不变量；
- `append(other)` 按名字合并逐点属性；全局属性只补充本对象没有的名字。

---

## 4. ImageTuple（domain + 多通道）

```cpp
hv::ImageTuple t;
t.addChannel(hv::Image::create(hv::PixelType::Byte, 640, 480));
t.addChannel(hv::Image::create(hv::PixelType::Byte, 640, 480));
t.addChannel(hv::Image::create(hv::PixelType::Byte, 640, 480));

t.setDomain(hv::Region::rectangle(10, 10, 200, 300));
const hv::Region& d = t.domain();
hv::Region full = t.effectiveDomain(); // 无 domain 时返回整幅图
```

- 通道用 `std::shared_ptr<Image>` 共享；`addChannel(Image)` 接受浅拷贝，
  多通道 `Compose3` 不会复制像素；
- 所有通道必须同尺寸；
- domain 用 `std::shared_ptr<Region>` 共享；无 domain 表示“整幅图”，
  `effectiveDomain()` 按需生成矩形。

---

## 5. 与现有 morphology 的桥

`src/morphology/region_bridge.h`：

```cpp
match::regionMorph::Region old = hv::toRegionMorph(r);
hv::Region back = hv::fromRegionMorph(old);
```

用途：新类型先经过已验证的 HALCON 形态学实现，再转回新类型；迁移期
用 runs 全等 A/B 保证行为不变。`toRegionMorph` 对几何矩形设置
`shape=1`，对应 regionMorphology 的 bbox 快速路径。

---

## 6. 自检

```bat
build\bin\Release\vision_tests.exe types
ctest --test-dir build -C Release
```

当前覆盖 75 项：Region 矩形/掩膜/乱序/合并/裁剪/平移/越界、int32 大坐标、
Image 全部类型/转换/非连续 Mat/ImageTuple、XldCont 长度/面积/Mat 往返/
属性/变换，以及 hv::Region ↔ regionMorphology 的 runs 全等。

---

## 7. 设计取舍

| 选择 | 理由 | 代价 |
|---|---|---|
| Region 用 int32 游程 | 12 B/段、HALCON XL 兼容、缓存友好 | 坐标上限 2^30 |
| const 方法惰性 normalize | 构造方便（addRun 乱序） | 非线程安全；需读写分离 |
| bbox/矩形/面积缓存 | 形态学/统计常用操作 O(1) | 每次修改失效，需维护 |
| Image 用 cv::Mat | I/O/refcount/SIMD/OpenCV 互操作 | 无 int64；多通道需 tuple |
| Int8 暂不支持 | cv::Mat 无 CV_64S | 需要时用自定义 buffer |
| XldCont SoA + 属性表 | 几何拟合连续、属性可扩展 | 属性长度需手动保持一致（push_back 已自动补 0） |
| ImageTuple 共享 domain | 对应 HALCON 元组 | 修改共享 domain 会影响所有引用者 |

---

## 8. 后续扩展

- `Region` 的 int64 变体（若需要超过 2^30 的单边尺寸）；
- `Image` Int8 的自定义存储（`std::vector<int64_t>` + 访问器）；
- `XldPoly`（多边形）/ `XldParallel` 等 HALCON XLD class；
- `ImageTuple::toMergedMat()` 与颜色 I/O 适配；
- Region 的 `std::pmr`/小缓冲优化（如果 profile 显示 vector 分配是瓶颈）。
