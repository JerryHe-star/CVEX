# HALCON 20.11 基础对象结构反编译分析
## HImage / HRegion / HXLDCont 的句柄、元组与数据布局

> 证据等级：
> - **【反编译】** 直接读到 Hex-Rays 伪代码 / 汇编；
> - **【探针】** 用 HALCON 20.11 创建对象后读取 `HObject::Key()` 指向的内存；
> - **【Oracle】** 公开算子的行为；
> - **【推断】** 由字段使用方式推出，未逐条闭环。
>
> 反编译树路径：`D:\Repos\ThirdParty\rea\_work\halcon_decomp\final\source\hlib\...`
> 探针：`D:\Repos\ThirdParty\rea\_work\obj_probe\halcon_obj_probe.cpp`
> 探针输出：`D:\Repos\ThirdParty\rea\_work\obj_probe\probe_output.txt`
>
> HALCON 整体分层、HTuple/HHandle/Hproc/算子分派见姊妹文档
> [`halcon_architecture.md`](halcon_architecture.md)。
>
> **本文分析的是标准 HALCON 20.11（`halcon.dll`，int16 游程）。**
> 本工程 `hv` 库的坐标模型改为对齐 **HALCON XL**：游程
> `{int32 row, int32 cb, int32 ce}`（12 B）、图像单边上限 2^30。
> XL 的 RL 布局、探针证据与标准版的差异见 **附录 A**；实现侧见
> [`hv_types.md`](hv_types.md) §1.4。

---

## 0. 结论速览

1. **HALCON 的 `HObject`（`Hkey`）就是内部 DB 对象记录的指针**。C++ 的
   `HImage` / `HRegion` / `HXLDCont` 只是这个指针的 RAII 包装，句柄本身
   没有额外结构。【探针】
2. 图像和 region 是**元组对象**（magic `1234567893`，72 B）：
   - `+16` 指向 **domain region**（一个 80 B 的 region 对象）；
   - `+24` 指向**通道对象指针数组**，`+32` 是通道数。
   - `HRegion` 是“0 个通道 + 一个 domain region”的元组；
     region 的 RL 数据不在通道里，而在 domain region 里。【反编译 + 探针】
3. 每个通道对象有独立记录：
   - image：216 B，magic `1234567892`，图像头在 `+8`（64 B）；
   - region：80 B，magic `1234567891`，`+8` 指向 RL（288 B 头 + 内联游程）；
   - XLD：96 B，magic `类型 + 1234567890`，`+16` 指向 64 B 的轮廓头。
4. XLD **不是元组**：`HXLDCont::Key()` 直接就是 class 5 的 XLD 对象
   （magic `1234567895`）。【探针】
5. 图像类型码不能用“名字直觉”猜：`int2=512`、`uint2=1024`、
   `int8=4096`、`complex=128`、`vector_field=2048`；`float` 与 `real`
   是同一个码 4，而 `integer` 在 20.11 里不是合法类型名（返回 5217）。【探针】
6. `complex` 是**交错的 2×float**（8 B/像素，单指针）；
   `vector_field` 是**两个分离的 float 平面**（`+16` 第二平面，
   `+24=1`）。【探针 + 反编译】
7. region 的游程是 **6 B：`{int16 row, int16 cb, int16 ce}`，闭区间**；
   头部 288 B，游程数组默认内联在 `+288`，容量在 `+8`，已用数在 `+4`。
   矩形 region 在 `+16 bit0`、`+17 bit7` 有快速路径标志，bbox 缓存在
   `+188..+194`（4 个 int16）。【反编译 + 探针】
   **HALCON XL 不同**：游程是 12 B 的 int32 三元组，header `0x138`，
   bbox 在 `+0xc8..+0xd4`（int32），见附录 A。
8. **结构选型结论**（详见 §7）：
   - 图像可以用 `cv::Mat`，但只作为**单通道、continuous 的像素平面
     存储**；外层仍需要 `PixelType + domain + 通道元组`，不能把
     `cv::Mat` 直接当 HALCON 图像。
   - 现有 `regionMorphology::Region` 的 `cv::Point3i` 游程（12 B/int32）
     恰好与 **HALCON XL** 一致；作为库级 Region 需要补的是 bbox/矩形
     缓存、封装 normalize/范围不变量，而不是把坐标缩成 int16。

---

## 1. 对象模型总览

```text
HObject (Hkey)  ──指针──> DB 记录
                           │
        ┌──────────────────┴───────────────────┐
        │ 元组 tuple (magic 1234567893, 72B)    │   XLD 对象 (magic 1234567895..99, 96B)
        │  +16 domain region ──> region 对象     │     +16 ──> 64B contour 头
        │  +24 channel[0..n-1] ──> image/XLD 对象│
        │  +32 nChannels                        │
        └───────────────────────────────────────┘
```

- **HImage**：1 个（或 Compose 后 N 个）image 通道 + 共享 domain。
- **HRegion**：0 个通道，只有 domain；domain 的 RL 就是 region 本身。
- **HXLDCont**：单个 XLD 对象，没有 domain/通道数组。
- **HObject 元组本身不是图像/区域**，它只是“通道集合 + domain”的容器；
  这也解释了为什么 `count_channels(Region)` 返回 0、`get_domain(Image)`
  能得到 region。【探针】

### 1.1 HObject 元组（72 B）

| 偏移 | 类型 | 字段 | 证据 |
|---:|---|---|---|
| +0 | int32 | magic `1234567893` (0x499602D5) | 反编译 DBStoreObject |
| +8 | int64 | 尺寸估计：`nChannels * 宽 * 游程数`；0 通道时 = 游程数 | 反编译 sub_1807088DE + 探针 |
| +16 | ptr | domain region 对象（80 B，magic `1234567891`） | 反编译 DBFetchObject / DBObjectNewRegion |
| +24 | ptr | 通道对象指针数组（8 B/项） | 反编译 DBObjectNewImage + 探针 |
| +32 | uint16 | 通道数 | 反编译 + 探针 |
| +34 | uint16 | 创建者/线程 id | 反编译 + 探针 |
| +40 | int64 | 引用计数 | 反编译 DBCopyObject/DBDelObject |
| +48 | ptr | 空闲链表 next（DB 关闭时用于回收） | 反编译 DBStoreObject |
| +64 | uint8 | DB 开关标志 | 反编译 DBStoreObject |

> `Compose3(byte,byte,byte)` 探针：3 个通道指针**完全相同**，
> image 对象 `ref=4`，domain 共享——说明多通道是“同一对象多引用”，
> 不是复制像素。【探针】

### 1.2 DB 记录的分配大小

DB 初始化时一次性建好各类型的空闲链表，大小可直接读出【反编译
`DBNew.c:6059-6287`】：

| 记录类型 | magic | 大小 |
|---|---|---:|
| HObject 元组 | 1234567893 | 72 B |
| region 对象 | 1234567891 | 80 B |
| image 对象 | 1234567892 | 216 B |
| XLD 对象 | 1234567895..99 | 96 B |
| HTuple 值对象 | 1234567894 | 56 B |

> 注意：`1234567893` 是 **HObject（图标对象）元组**，`1234567894` 是
> **HTuple（控制值数组）**，两者都由 `DBStoreTuple` 系列的
> `qword_183CAD528` 管理，但用途完全不同。不要混用 magic。

---

## 2. HImage

### 2.1 image 对象记录（216 B）

image 通道对象的 payload（64 B 图像头）**内联在对象 +8**，不是单独分配。

| 偏移 | 类型 | 字段 | 证据 |
|---:|---|---|---|
| +0 | int32 | magic `1234567892` | DBStoreImage / 探针 |
| +8 | 64 B | image header（见 2.2） | DBStoreImage 复制 `*a2..a2[3]` |
| +72 | uint16 | 创建者/线程 id | DBStoreImage |
| +80 | int64 | 引用计数 | DBDelImage |
| +88 | ptr | creator | DBStoreImage |
| +96/+104 | ptr | 链表 | DBStoreImage |
| +112 | ptr | DB manager | DBStoreImage |
| +120 | uint8 | DB 开关标志 | DBStoreImage |
| +128 | int32 | 对象类型码 = **5**（image） | DBStoreImage + 探针 |
| +184/+200 | ptr | 附加字段（未逐字段确认） | 反编译 |

### 2.2 image header（64 B）

| 偏移 | 类型 | 字段 | 证据 |
|---:|---|---|---|
| +0 | int32 | 图像类型码 | HNewImagePtr / 探针 |
| +8 | ptr | 像素数据（plane 0） | HNewImagePtr |
| +16 | ptr | 第二平面（仅 vector_field 有效） | HNewImagePtr case 2048 |
| +24 | int32 | 双平面标志：vector_field = 1；其他类型不初始化 | 探针（其他类型为垃圾值） |
| +32 | int32 | width | HNewImagePtr |
| +36 | int32 | height | HNewImagePtr |
| +40 | ptr | 释放回调；0 表示用 HXFreeGeneral | HFreeImage |
| +48 | uint8 | 是否拥有像素内存（1=拥有） | HFreeImage |
| +50 | uint16 | 毫秒 | HNewImagePtr |
| +52 | uint8 | 秒 | 探针（23:24:51） |
| +53 | uint8 | 分 | 探针 |
| +54 | uint8 | 时 | 探针 |
| +55 | uint8 | 日 | HNewImagePtr |
| +56 | uint16 | 月（+1） | HNewImagePtr |
| +58 | uint8 | 星期/辅助字段（+1，localtime 分解） | HNewImagePtr |
| +60 | uint16 | 年（+1900） | HNewImagePtr |

> 尺寸上限：`HPrepNewImage` / `HNewImagePtr` 检查 width/height ∈
> `[0, 0x8000]`，越界返回 3520/3521/3522/3523。

### 2.3 类型码与像素布局

`HImageName2Type`（RVA `0x794ce0`，`HBaseGP.c:2030`）做名字到码的映射；
探针直接调用该导出函数得到下表【探针】。每像素字节数由
`HNewImage` / `HAllocImageMatrix` / `HClearImage` 的 switch 决定【反编译】。

| 名字 | 码 | 字节/像素 | 内存布局 |
|---|---:|---:|---|
| `byte` | 1 | 1 | uint8 |
| `int1` | 32 | 1 | int8 |
| `direction` | 8 | 1 | uint8 方向 |
| `cyclic` | 16 | 1 | uint8 周期值 |
| `int2` | 512 | 2 | int16 |
| `uint2` | 1024 | 2 | uint16 |
| `int4` | 2 | 4 | int32 |
| `float` / `real` | 4 | 4 | float32（两个名字同码） |
| `int8` | 4096 | 8 | int64 |
| `complex` | 128 | 8 | 2×float32 **交错**（re,im,re,im…） |
| `vector_field` | 2048 | 8 | 两个 **分离** float32 平面；`+16 = data + 4·W·H`，`+24=1` |

> **易错点**：`complex` 与 `vector_field` 的码看起来像“反的”。
> 分配函数里 `case 2048` 走双指针（`+8`/`+16`），`case 128` 只设 `+8`
> 且按 8 B/像素清零；探针也看到 vector_field 的 `plane2 = data + 48`
> （4×3×4），complex 的 `plane2` 是未初始化值。以探针为准。
>
> `integer` 不是 20.11 的合法类型名：`HImageName2Type("integer")`
> 先把输出码写成 2（与 `int4` 同码），但最终仍返回错误 5217【探针 +
> 反编译 HImageName2Type 的 `if (!v7) *a2 = 2;` 分支】。不要把
> `integer` 当成可用别名。

### 2.4 domain

- `get_domain` 返回元组 `+16` 的 region 对象。
- `HImage` 构造后 domain 是整幅图的矩形 RL：探针中 4×3 图像的 domain
  有 3 条游程 `(0,0,3),(1,0,3),(2,0,3)`，bbox `(0,0)-(2,3)`，
  `flags16=0x1f`、`b17=0x80`、`b20..24=1`。【探针】
- 图像本身不含 domain；domain 只在元组层。这解释了为什么
  `Compose3` 后三个通道共享同一 domain。

---

## 3. HRegion

### 3.1 region 对象记录（80 B）

| 偏移 | 类型 | 字段 | 证据 |
|---:|---|---|---|
| +0 | int32 | magic `1234567891` | DBStoreRegion + 探针 |
| +8 | ptr | **RL 指针** | DBFetchRegion |
| +16 | uint16 | 创建者/线程 id | DBStoreRegion + 探针 |
| +24 | int64 | 引用计数 | DBDelRegion / DBObjectNewRegion |
| +32 | ptr | creator | DBStoreRegion + 探针 |
| +40/+48 | ptr | 链表 | DBStoreRegion |
| +64 | ptr | manager | DBStoreRegion + 探针 |
| +72 | uint8 | DB 开关标志 | DBStoreRegion |

> `HRegion` 的 `Key()` 是元组（0 通道），真正的 region 对象在
> `tuple+16`；探针 `regionObj magic=1234567891` 即在 domain 上。

### 3.2 RL（run-length）结构

RL 是 HALCON region 的唯一内部表示；分配大小 = `6·capacity + 294`
（header 288 B + 内联游程 + 6 B 对齐余量）【反编译 HXAllocRLNum】。

> 本节是**标准 HALCON** 的布局。HALCON XL 把游程放大成 int32 三元组
> （12 B）、header 变为 `0x138`，nRuns/容量在 `+8/+0x10`，bbox 移到
> `+0xc8..+0xd4`，area 在 `+0xc0`（int64），runs 指针在 `+0x130`。
> 详见 **附录 A**；`hv::Region` 采用 XL 布局。

| 偏移 | 类型 | 字段 | 证据 |
|---:|---|---|---|
| +0 | uint8 | kind/编码版本（实测 0） | HRLTest / 探针 |
| +4 | int32 | **已用游程数 nRuns** | HRLCopy / HRLTest |
| +8 | int32 | **容量 capacity** | HRLCopy / HXAllocRLNum |
| +16 | uint8 | 缓存标志位；bit0 = 矩形 | HRLIsRectangle / 探针 |
| +17 | uint8 | bit7 = 矩形/bbox 快速路径；非矩形为 0 | DBObjectNewRegion + 探针 |
| +18 | uint8 | bit0 = bbox/特征缓存有效（矩形与圆都为 1） | HRLIsRectangle + 探针 |
| +20 | uint8 | 属性缓存：矩形 | HRLRectangle1 / 探针 |
| +21 | uint8 | 属性缓存 | HRLRectangle1 / 探针 |
| +22 | uint8 | 属性缓存 | HRLRectangle1 / 探针 |
| +23 | uint8 | 属性缓存 | HRLRectangle1 / 探针 |
| +24 | uint8 | 属性缓存 | HRLRectangle1 / 探针 |
| +188 | int16 | bbox row1 | HRLIsRectangle + 探针 |
| +190 | int16 | bbox col1 | 探针（rect(1,2,4,6)→(1,2)） |
| +192 | int16 | bbox row2 | 探针 |
| +194 | int16 | bbox col2 | 探针 |
| +272 | double | 缓存的形状特征（如矩形度）；shape 操作写入 1.0 | HRLShape.c:952/974 |
| +280 | ptr | 游程数组指针（默认 = RL+288） | HXAllocRLNum / HRLCopy |
| +288 | Run[] | 内联游程数组 | 分配公式 / 探针 |

游程记录 **6 B**：

```c
typedef struct {
    int16_t row;   // 行号
    int16_t cb;    // 起始列（闭区间）
    int16_t ce;    // 结束列（闭区间）
} Run;
```

探针：矩形 `(1,2)-(4,6)` 得到 4 条 `(1,2,6)…(4,2,6)`；
圆 `gen_circle(5,5,3.5)` 得到 7 条游程、`flags16=0x1e`、`b17=0`、
`b20=0`（非矩形）。【探针】

> **矩形快速路径**：`HRLIsRectangle` 检查 `nRuns == row2-row1+1` 且
> 每条游程的 cb/ce 相同，然后写 bbox、置 `+16 bit0`、`+17 bit7`、
> `+20=1`。【反编译 HRLStd.c:2633】
> 注意 `+0 kind` 不是矩形标志（矩形与圆都是 0）。

### 3.3 空 region

`HXAllocRLNum` 初始化：`+16=0, +20=0, +0=0, +4=0, +8=cap,
+280=+288`。空 region 的 `nRuns=0`，但 `+280` 仍指向内联数组。

---

## 4. HXLDCont

### 4.1 XLD 对象记录（96 B）

XLD 不是元组。`HXLDCont::Key()` 直接指向这个对象。

| 偏移 | 类型 | 字段 | 证据 |
|---:|---|---|---|
| +0 | int32 | magic = `class + 1234567890` | DBStoreXLD + 探针 |
| +8 | int64 | 点数缓存（class 5/6 = payload+0；7-9 由端点算） | DBStoreXLD |
| +16 | ptr | payload（class 5/6 是 64 B 轮廓头） | DBFetchXLD / 探针 |
| +24 | ptr | 附加 XLD 对象数组（8 B/项） | DBStoreXLD / DBFetchXLD |
| +32 | uint16 | 附加对象数 | DBFetchXLD |
| +34 | uint16 | 创建者/线程 id | DBStoreXLD |
| +40 | int64 | 引用计数 | DBCopyXLD |
| +48 | ptr | creator | DBStoreXLD |
| +56/+64 | ptr | 链表 | DBStoreXLD |
| +72 | ptr | 释放回调（如 HXLDFreeContour） | DBStoreXLD |
| +80 | ptr | manager | DBStoreXLD |
| +88 | uint8 | DB 开关标志 | DBStoreXLD |

### 4.2 XLD class 码

`DBStoreXLD` 的第三参数 + `1234567890` = magic；`DBFetchXLD` 接受
`1234567895..1234567899`，即 class 5..9【反编译】：

| class | magic | 含义 | 释放函数 |
|---:|---|---|---|
| 5 | 1234567895 | contour（轮廓） | `HXLDFreeContour` |
| 6 | 1234567896 | polygon（多边形） | `HXLDFreePolygon` |
| 7 | 1234567897 | parallel（平行线对） | `HXLDFreeParallel` |
| 8 | 1234567898 | modified parallel | `HXLDFreeModParallel` |
| 9 | 1234567899 | extended parallel | `HXLDFreeExtParallel` |

证据：`HAgInterface.c:21837/21877` 的 5/6；`IPBarCodePQI.c:14188/15166`
的 8/7；`CIPXLDFeatures.c:43161` 的 9 + `HXLDFreeExtParallel`。

### 4.3 contour payload（64 B）

`HAllocXLDCont` 固定分配 64 B 头 + 两个 `4·n` 的 float 数组
（x、y 分开存）。【反编译 HXLD.c:3-151 + 探针】

| 偏移 | 类型 | 字段 | 证据 |
|---:|---|---|---|
| +0 | int32 | numPoints | HAllocXLDCont / 探针 |
| +8 | ptr | x 数组（float32[n]） | HAllocXLDCont / HXLDLength |
| +16 | ptr | y 数组（float32[n]） | HAllocXLDCont / HXLDLength |
| +24 | int32 | 轮廓状态/端点分类（0 或 1..5） | CIPXLDCont.c:12959-12979 |
| +28 | int32 | 逐点属性数 | HAddXLDContAttrib |
| +32 | ptr | 逐点属性表（16 B/项） | HAddXLDContAttrib |
| +40 | int32 | 全局属性数 | HAddXLDContGlobalAttrib |
| +48 | ptr | 全局属性表（16 B/项） | HAddXLDContGlobalAttrib |

- **逐点属性项**（16 B）：`+0 = char* name`，`+8 = float* values[n]`
  （值数组长度 = 点数）。【反编译 HAddXLDContAttrib】
- **全局属性项**（16 B）：`+0 = char* name`，`+8 = 值/元组指针`
  （不按点数分配）。【反编译 HAddXLDContGlobalAttrib】
- `+24` 状态在 skeleton 轮廓生成函数 `sub_182CE7700`（RVA `0x2ce7700`，
  `CIPXLDCont.c:12643` 起；`gen_contours_skeleton_xld` 走的代码路径）
  里按端点/闭合情况写 1..5：5=闭合、4=两端 junction、3/2=单端
  junction、1=普通开放链；`gen_contour_polygon_xld` 创建时为 0。
  【反编译 CIPXLDCont.c:12959 + 探针】

### 4.4 点访问方式

`HXLDLength` 直接用两个 `float*` 计算相邻点欧氏距离，确认 x/y 是两个
独立的 `float` 数组，不是 `{x,y}` 结构体数组。【反编译
`CIPXLDFeatures.c:24157` + 探针 `x`/`y` 指针相差 `4·n`】

---

## 5. 生命周期与引用计数

- 创建：`DBStoreImage` / `DBStoreRegion` / `DBStoreXLD` 从对应 free-list
  取记录，写 magic、pid、DB 标志，增加 manager 计数。【反编译】
- 复制：`DBCopyObject` / `DBCopyXLD` 对 refcount 做 `lock inc`；
  通道复制是**共享指针**，不复制像素。【反编译 + 探针 ref=4】
- 释放：`DBDelImage` / `DBDelRegion` / `DBDelObject` 对 refcount 做
  `lock dec`，为 0 时调用类型释放函数（`HFreeImage`、`HXLDFreeContour`、
  `sub_180703B80` 等）。【反编译】
- 句柄层 `HPGetImage` / `HPGetRL` / `HPGetXLD` 都只是
  `DBFetch*` + 按值拷贝 64 B 头/返回 RL 指针，没有隐藏分配。

---

## 6. 对 vision 库建模的建议（纯 HALCON 对应草图）

> 本节只做“HALCON 字段 → C++ 字段”的一一对应；结合 OpenCV 的最终选型
> 见 §7，那里会把 `cv::Mat` 与现有 `regionMorphology::Region` 的取舍讲清楚。

HALCON 的结构可以映射成“句柄 + 共享数据 + 元组”的三层模型：

```cpp
namespace hv {

// 标准 HALCON 是 int16_t；本工程按 HALCON XL 用 int32_t（12 B）
struct Run { int32_t row, cb, ce; };          // 闭区间

struct Region {
    std::vector<Run> runs;                    // 或固定容量 + 内联
    int32_t row1 = 0, col1 = 0, row2 = -1, col2 = -1;
    uint8_t flags = 0;                        // bit0 = 矩形
    double  cachedFeature = 0.0;              // 对应 +272
};

struct Image {
    int type = 1;                             // HImage 类型码
    int width = 0, height = 0;
    std::vector<uint8_t> plane0;              // 按 type 解释
    std::vector<uint8_t> plane1;              // 仅 vector_field
    int64_t timestamp = 0;
};

struct AttribTable {                          // 16 B/项 的 name + values
    struct Entry { std::string name; std::vector<float> values; };
    std::vector<Entry> entries;
};

struct XldCont {
    std::vector<float> x, y;
    int state = 0;                            // +24
    AttribTable pointAttrib, globalAttrib;    // +28/+32, +40/+48
};

struct ObjectTuple {
    std::shared_ptr<Region> domain;           // +16
    std::vector<std::shared_ptr<Image>> images; // +24 通道
    uint16_t creatorId = 0;                   // +34
};

} // namespace hv
```

实现时建议保留的 HALCON 语义：

1. region 用 int32 游程（XL 12 B；标准版 6 B）+ 闭区间，矩形走 bbox
   快速路径；
2. image 单平面，多通道由 tuple 管；vector_field 双平面；
3. XLD 的 x/y 分开存 float，属性表按 `name -> values[n]`；
4. 复制对象 = 共享底层数据 + 引用计数，写时再复制；
5. 句柄本身不暴露内部指针，只暴露 `data()`/`key()` 供探针调试。

---

## 7. 与 OpenCV 结合：Region 与 cv::Mat 的取舍

### 7.1 HALCON 结构设计的优势（设计动机）

结合反编译与探针，HALCON 的基础结构不是“随便定的字段”，每一条都在
为某个使用场景服务：

1. **图像 = 单通道 dense buffer + 类型标签，没有 stride/ROI。**
   所有算子都用 `row * width + col` 线性索引，SIMD 连续、模型点/梯度
   的线性偏移可以跨算子复用（shape matching 的 16 B 点记录就是例子）。
   代价是子图必须复制，或者用 domain 表达“只处理某块”。
2. **多通道 = 元组 + 共享 domain，而不是交错像素。**
   探针 `Compose3` 后 3 个通道指针完全相同、`ref=4`，说明通道是共享
   引用；颜色、多光谱、派生图可以共享同一 domain，且每个通道独立
   做单通道算子，不需要到处写 `channels()` 分支。
3. **domain 与像素分离。**
   `reduce_domain` 只换一个 RL region，不改像素；算子按游程迭代、
   自动跳过域外；坐标始终是全局坐标，不会出现“ROI 原点偏移”。
   这是 HALCON 与 OpenCV ROI 最大的结构性差异。
4. **Region 用游程（标准版 6 B，XL 12 B int32）。**
   行区间做形态学/集合运算的复杂度与游程数成正比，而不是像素数；
   矩形/bbox 缓存让面积与包围盒接近 O(1)；稀疏 region 非常省内存。
   本工程 braille 示例（按标准版 6 B）：mask 1126×549 = 618 KB，而
   6322 条游程 = 38 KB，约 16 倍压缩；XL 布局为 76 KB，仍约 8 倍。
5. **句柄 + 引用计数 + free-list。**
   拷贝对象只是 `lock inc`；compose/decompose 不复制像素；DB 记录
   按类型复用，减少分配。
6. **XLD 用 SoA（x[]/y[] 分开）+ 属性表。**
   几何拟合直接遍历连续 float 数组；逐点属性与全局属性分开，可按需
   扩展而不改几何布局。

对应的代价也要承认：

- 标准版坐标是 `int16`，图像上限 32768（两者自洽）；XL 用 int32、
  上限 2^30，游程翻倍到 12 B——本工程选 XL；
- 无 stride/ROI，子图只能复制或 domain；
- RL 随机点访问是 O(log n)/O(n)，需要 `HRLPointGrid`/`HRLInclPoint`
  这类索引；
- 对象/分配数量多，靠 free-list 和引用计数摊薄。

### 7.2 现有 `regionMorphology::Region` 是否适合做库级 Region

现状（`vision/src/morphology/regionMorphology.h`）：

```cpp
using Run = cv::Point3i;                 // 3 × int32 = 12 B
struct Region {
    std::vector<Run> runs;
    unsigned char shape = 0;             // 1 = gen_rectangle1 来源
    ...
};
```

**优点**：

- 算法内核已经用 HALCON 20.11 验证（8 个形态学算子 + thinning，
  `morph_tools --selftest` 与真实 HALCON 逐段对照）；
- 纯值类型、无图像耦合，适合作为算法内部工作类型；
- `cv::Point3i` 调试方便，与 OpenCV 生态一致。

**作为库级 Region 的差距**：

1. **12 B/游程 vs 标准 HALCON 6 B**：相对标准版内存翻倍、缓存局部性
   差（braille 6322 条游程 38 KB → 76 KB）；但这正是 HALCON XL 的
   布局，换来 2^30 的坐标范围，属于有意取舍。
2. **没有 bbox/面积缓存**：`area()`、`computeStats()` 每次都 O(n)
   扫描；HALCON 在 `+188..194` 与 `+272` 缓存，矩形/面积是 O(1)。
3. **`shape==1` 只是来源标记，不是几何检测**：只有 `gen_rectangle1`
   产生的 region 才走 bbox 快速路径；而 HALCON 的 `HRLIsRectangle`
   会把膨胀/交集产生的任何矩形识别出来。当前对“矩形但不是
   MakeRectangle 生成”的 region 会退化为逐段运算。
4. **不变量靠调用方**：`runs` 是公开的，`normalize()` 需要手动调用；
   无法保证排序/合并/bbox 始终一致。
5. **坐标范围未检查**：`int32` 可以写入任意值，也没有和图像尺寸绑定；
   标准 HALCON 的 6 B 游程在转换时会溢出。`hv::Region` 现在统一检查
   `[-2^30, 2^30-1]`（XL `MAX_FORMAT`）。
6. **没有 domain/clip 上下文**：clip 通过 `Options` 临时传入，作为
   库级 region 需要与 Image/domain 解耦但可组合。

**结论**：

- 作为 **morphology 引擎的内部类型**：合适，不要为了抽象重写已经
  验证过的算法；
- 作为 **vision 库的公共 Region**：不完全合适，需要三件事：
  1. `Run` 固定成 packed `int32_t row, cb, ce`（12 B），与 **HALCON XL**
     对齐（标准版是 int16/6 B，但 XL 才是本工程的坐标模型）；
     可以保留 `.x/.y/.z` 成员名/别名，减少算法改动；
  2. 增加 bbox + 矩形标志缓存，提供 `bbox()` 与几何意义的
     `isRectangle()`（不只是来源 `shape`）；
  3. 封装不变量（自动 normalize、范围检查、bbox 失效）。

**迁移策略**（按 skill 的“先对齐语义、再做等价加速”）：

1. 先定义 `hv::Region`（12 B int32 游程、bbox、flags、封装），保留
   `regionMorphology` 的 API 作为适配层；
2. 用现有 selftest + 对每个算子的输出 runs 做**逐段全等** A/B；
3. 确认无差异后，再把 morphology 引擎内部切到 `hv::Region`；
4. 最后才接 shape matching / 其他模块。

### 7.3 图像能否用 `cv::Mat`

**结论：可以，但只把 `cv::Mat` 当作“像素平面的存储”，不能把它直接
当作 HALCON 语义的图像对象。**

可以的理由：

- `cv::imread`/`imwrite`、`cv::split`/`merge`、`cv::resize` 等 I/O 与
  基础处理成熟；
- `cv::Mat` 浅拷贝就是共享数据 + 引用计数，正好对应 HALCON 的通道
  共享；
- 连续内存 + OpenCV 的 SIMD 内核，适合作为像素 buffer。

不能单独用的理由：

1. **没有 domain**：`cv::Mat` 的 ROI 只有矩形；HALCON 的 domain 是
   任意 RL region，且与像素分离。用 mask 表达 domain 会多一次分配、
   且坐标/边界处理复杂。
2. **多通道是交错的**：`CV_8UC3` 与 HALCON 的“单通道元组”语义不同；
   颜色在核心层应保持 tuple，调用 OpenCV 时再 `merge`。
3. **step/ROI**：非连续 `cv::Mat` 不满足 `row*W+col` 索引；核心算子
   应要求 `isContinuous()` 且无 ROI，子图用 domain 表达。
4. **类型语义丢失**：`direction`/`cyclic`/`vector_field`/`complex`
   在 `cv::Mat` 里只是 `CV_8U`/`CV_32FC2`，需要额外的 `PixelType`。
5. **没有 `int8`**：OpenCV 没有 `CV_64S`，只能自定义 buffer 或
   `CV_64F`（>2^53 不精确）。
6. **`channels()` 不等于 HALCON 通道数**：HALCON 的通道是元组元素，
   `cv::Mat::channels()` 是像素内分量，不能混用。

推荐模型：

```cpp
namespace hv {

enum class PixelType : int32_t {
    Byte = 1, Int4 = 2, Float = 4, Direction = 8, Cyclic = 16, Int1 = 32,
    Complex = 128, Int2 = 512, UInt2 = 1024, VectorField = 2048, Int8 = 4096
};

struct Image {                     // 对应 HALCON image 通道对象
    PixelType type = PixelType::Byte;
    cv::Mat plane0;                // 单通道、continuous
    cv::Mat plane1;                // 仅 vector_field；其他为空
    int64_t timestamp = 0;
};

struct ImageTuple {                // 对应 HObject 元组
    std::shared_ptr<Region> domain;              // 任意形状
    std::vector<std::shared_ptr<Image>> channels;
};

} // namespace hv
```

像素类型映射：

| HALCON | code | `cv::Mat` | 备注 |
|---|---:|---|---|
| `byte` | 1 | `CV_8U` | |
| `int1` | 32 | `CV_8S` | |
| `int2` | 512 | `CV_16S` | |
| `uint2` | 1024 | `CV_16U` | |
| `int4` | 2 | `CV_32S` | |
| `int8` | 4096 | 无 | 自定义 `std::vector<int64_t>`，或 `CV_64F`（限 2^53） |
| `float`/`real` | 4 | `CV_32F` | |
| `direction`/`cyclic` | 8/16 | `CV_8U` + `PixelType` | 语义靠 `PixelType` |
| `complex` | 128 | `CV_32FC2` | 交错 re,im |
| `vector_field` | 2048 | 两个 `CV_32F` | `plane0`/`plane1` |

使用约束：

- `plane0/plane1` 必须是 `isContinuous() && channels() == 1`；如果
  输入是 ROI，先 `clone()` 或用 domain；
- 核心算法优先走 `Region` 的 12 B（XL）游程，OpenCV 需要 mask 时再
  `Region::toMask()`；
- 颜色 I/O：`imread` 后 `split` 成 tuple；需要 OpenCV 颜色算子时再
  `merge`，不要在核心层长期保存 `CV_8UC3`；
- `int8` 建议用 `std::variant`/独立 buffer，不要用 `CV_64F` 假装
  精确。

### 7.4 推荐落地顺序

1. 定义 `hv::Region`：12 B packed int32 run（XL）、bbox/flags 缓存、
   封装不变量，提供 `toMask()` / `fromMask()` 与 OpenCV 互联；
2. 定义 `hv::Image` / `hv::ImageTuple`：`cv::Mat` 只做 plane 存储，
   domain 用 `hv::Region`；
3. 给现有 `regionMorphology` 加适配层，用 runs 全等 A/B 证明
   `hv::Region` 与旧实现一致，再迁移内核；
4. 最后接 shape matching：它的 `regionMorphology::Region` 与图像接口
   也一起切到新类型，仍用 221/1105 回归把关。

---

## 8. 验证方法与可复现命令

### 8.1 类型码 Oracle

```python
# Python ctypes 直接调用 halcon.dll 导出函数
import ctypes
h = ctypes.CDLL(r"D:\Repos\ThirdParty\rea\test2\halcon.dll")
f = h.HImageName2Type
f.argtypes = [ctypes.c_char_p, ctypes.POINTER(ctypes.c_int)]
for n in ["byte","int1","int2","uint2","int4","int8","float","real",
          "direction","cyclic","complex","vector_field"]:
    v = ctypes.c_int(-1); print(n, f(n.encode(), ctypes.byref(v)), v.value)
```

### 8.2 结构探针

```bat
cd /d D:\Repos\ThirdParty\rea\_work\obj_probe
build_obj_probe.bat
halcon_obj_probe.exe > probe_output.txt
```

探针读取 `HObject::Key()` 并打印元组、domain、通道、RL、XLD payload 的
字段；`probe_output.txt` 是本文所有【探针】结论的原始输出。

### 8.3 已覆盖的用例

- 11 种图像类型各建 4×3 图像；
- `Compose3` 三通道共享；
- 矩形 region、圆 region（非矩形标志）；
- `gen_contour_polygon_xld` 生成的 class 5 轮廓（点数/坐标/状态）。

---

## 9. 未闭环

1. **RL `+12`、`+19`、`+25..+187`、`+196..+271` 未逐字段确认**：
   `HRLCopy` 整块拷贝 256 B，说明其中有更多缓存/预留字段；
   目前只确认了本表列出的字段。
2. **RL `+20..+24` 五个属性字节的具体含义**：矩形与圆都出现
   `1,1,1,1,1`，只有 `+20`（矩形）不同；可能是 convex/connected/
   empty 等缓存，需要针对空 region、带孔 region、多连通 region 再做
   探针。
3. **XLD `+24` 状态码 1..5 的精确语义**：从 skeleton 生成代码看与
   “闭合/端点是否 junction”相关，但未用 HALCON Oracle 逐类验证。
4. **DB 记录的 `+128`（image=5）等类型码**：只确认 image 为 5；
   region/XLD 的类型码在各自 magic 里，`+128` 仅 image 记录有。
5. **写时复制策略**：目前只确认 refcount 共享；`reduce_domain` 等
   操作是否复制 image payload 未做探针。
6. **`complex` 的 `plane2` 字段**：探针显示未初始化；确认 complex
   只有单个交错缓冲区（HClearImage case 128 清 8 B/像素），但若后续
   发现某算子用 `+16` 访问复数第二平面，需要复测。

---

## 10. 一句话总结

**HALCON 的对象模型是“元组（domain + 通道数组）+ 每通道独立记录 +
引用计数”；HImage/HRegion/HXLDCont 三个 C++ 类只是同一套 DB 指针的
不同视图。** 建模时先把“句柄 / 元组 / 通道 / payload”四层分开，
再谈像素与游程，才不会把 region 的 RL 当成 image 的通道。

---

## 附录 A：HALCON XL 的差异（本工程的目标模型）

标准版（`halcon.dll`）与 XL（`halconxl.dll`）在**对象记录层**（元组
72 B、image 216 B、region 80 B、XLD 96 B）完全相同，差异集中在
**RL（region 的游程数据）** 和坐标上限。【探针 + 官方文档】

| 字段 | 标准 HALCON | HALCON XL |
|---|---|---|
| 游程记录 | 6 B `{int16 row, cb, ce}` | **12 B `{int32 row, cb, ce}`** |
| RL header | 288 B（`0x120`） | **`0x138`** |
| nRuns | `+4`（int32） | `+8`（int32） |
| capacity | `+8`（int32） | `+0x10`（int32） |
| bbox | `+188..+194`（4×int16） | `+0xc8..+0xd4`（4×int32） |
| area 缓存 | 无（/`+272` 形状特征） | `+0xc0`（int64） |
| runs 指针 | `+280`（默认 `RL+288`） | `+0x130`（默认 `RL+0x138`） |
| 内联游程 | `+288` | `+0x138` |
| 图像单边上限 | 32768 | **1,073,741,824（2^30）** |

证据：

1. **【探针】** `_work/obj_probe_xl/halcon_obj_probe_xl2.cpp`：链接
   `halconxl.lib`/`halconcppxl.lib`，读取 `HObject::Key()` 后的 RL：
   - `rect(1,2,4,6)` 的 run words 为 `1 2 6 / 2 2 6 / 3 2 6 / 4 2 6`，
     每条 3 个 **int32**；
   - `nRuns@8`、`cap@16`、`runsPtr@130`、`bbox@c8`（int32）、
     `area@c0`（int64）全部可读；
   - `HImage("byte", 1000000, 1)` 可正常创建，宽度远超 32768。
2. **【官方文档】** HALCON XL 扩展包手册
   （`extension_package_programmers_manual_0076.html`）给出的
   `MAX_FORMAT = 1,073,741,824`。
3. **【探针】** `GetRegionRuns` 在 XL 下返回的 row/cb/ce 是 int64 元组，
   但底层每条仍压成 int32。

未闭环：XL 20.11 探针里 `gen_rectangle1(0,0,1000,3)` 的 bbox 被截到
`row2=127`、area=512，疑似 `clip_region` 的初始 128×128 当前图像域；
`SetSystem("clip_region","false")` 因元组类型不匹配未能验证。该现象
不影响 `hv::Region` 的 int32 建模（我们自己的 region 不经过 XL 算子）。
