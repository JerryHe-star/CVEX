# vision 项目交接文档（HALCON 20.11 算子复刻）

> 最后更新：2026-11-15（本轮：HALCON XL 对照 + get_region_contour
> 整段走 / boundary / skeleton / threshold 优化 + 全量回归与基准重测）
> 代码根目录：`D:\Repos\ThirdParty\shape_based_matching\vision`
> 反编译/探针资产：`D:\Repos\ThirdParty\rea\_work\`
>
> 给下一个接手的人/AI：先读 §1–§3，再按 §8 选任务。所有数值结论都以
> HALCON 20.11 golden 对拍为准，不要凭经验改默认值。

---

## 0. 项目目标与硬性约束

**目标**：把 HALCON 20.11 的 region 算子逐值/逐 run 复刻到一个不链接
HALCON 的 C++ 库 `vision_core` 中，并用真实 HALCON 输出做 golden 对拍。

**硬性约束**：

1. 永远用中文回复用户。
2. **不要修改 `shape_based_matching/matching/`**（用户明确要求“matching 先不动”）。
3. 不许猜参数。默认值、取整、边界、坐标约定必须先查反编译或探针。
4. 保持 HALCON 的数值行为，不做“更精确”的替换。
5. 行为改动必须过 golden：`vision_tests region` + `ctest` 全绿。
6. 代码修改总结按 `CLAUDE.md` 的格式：先列文件，再按文件列功能+可点击行号。

---

## 1. 快速上手

### 1.1 构建

```bat
cmd /c "D:\Repos\ThirdParty\shape_based_matching\vision\build.bat"
```

等价手工命令（VS2022 x64 + OpenCV 4.13）：

```bat
cmake -S . -B build -G "Visual Studio 17 2022" -A x64 ^
      -DOpenCV_DIR="D:/Repos/Projects/CVEX/ThirdParty/opencv/opencv-4.13.0/build"
cmake --build build --config Release --target vision_tests
rem 匹配族（可选，单独一个库 + 三个对照程序）
cmake --build build --config Release --target vision_matching
cmake --build build --config Release --target matchTest planarDeformTest morphTest
```

产物：

- `build\lib\Release\vision_core.lib`
- `build\lib\Release\vision_matching.lib`（匹配族）
- `build\bin\Release\vision_tests.exe`
- `build\bin\Release\matchTest.exe` / `planarDeformTest.exe` / `morphTest.exe`

MFC 界面 `match_tool` 也在 vision 的 CMake 里（源码仍留在仓库根目录
`MatchTool/`，`vision/MatchTool/CMakeLists.txt` 只做接线）。它需要 MFC
组件 + 能识别 `Visual Studio 18 2026` 生成器的 CMake，所以单独用
`vision/build_matchtool.bat`（会挑装了 atlmfc 的工具集、用 VS 自带的 CMake）：

```bat
D:\Repos\ThirdParty\shape_based_matching\vision\build_matchtool.bat
rem 等价：
rem   cmake -S vision -B vision\build-mfc -G "Visual Studio 18 2026" -A x64
rem   cmake --build vision\build-mfc --config Release --target match_tool
```

产物 `vision\build-mfc\bin\Release\match_tool.exe`。VS2022 Community 没有
atlmfc，用 `build.bat` 配置时只会打印「跳过 match_tool」，不影响
`vision_core` / `vision_tests`。

> Git Bash 里 `cmd //c` 必须给 bat 的**绝对路径**；相对路径偶尔会报
> “不是内部或外部命令”。shell 的 cwd 在多次调用之间可能被重置到
> `D:\Repos\ThirdParty\rea`，命令里最好显式 `cd` 或写绝对路径。

### 1.2 测试

```bat
build\bin\Release\vision_tests.exe region
build\bin\Release\matchTest.exe --selftest
build\bin\Release\morphTest.exe --selftest
ctest --test-dir build -C Release
```

`region` 子命令会跑（2026-11-15 实测 stdout 摘要，与 `tests/data/` 的
golden 文件一一对应）：

```text
inner_circle golden: 260 shapes, worst |err|=0
convex golden: 260 shapes
rect2 golden: 408 shapes
select_shape golden: 38 regions, 226 cases
region ops/proto golden: conn=36 union=7 u2=3 cont=18 val=882 sel=210
region fuzz golden: cont=2000 cout=2000 dist=2021
region ops2 golden: 6926 ops, 6 threshold errors
region contour golden: 300 shapes, 2110 digests
golden shapes: 37, features/shape: 64, exact(1e-6): 2368/2368
REGION PASS all
```

展开说明：

- 64 特征 ×37 区域 = **2368/2368**（1e-6）
- `select_shape` 38 区域 ×226 组
- `inner_circle` 260、`convex` 260、`gen_rectangle2` 408
- `select_shape_proto` 882 个值 + 210 组筛选
- `connection` 36 组、`union1` 7 组、`union2` 3 组
- `contlength` 18 个形状 + 若干退化边界
- 随机 fuzz：2000 区域（CONT 2000、外轮廓 COUT 2000、DIST 2021）
- 新算子 golden：300 区域 ×6926 组
  `intersection/difference/symm_difference/complement/fill_up/fill_up_shape/
  boundary/skeleton/threshold`
- 轮廓 golden：300 区域 `get_region_contour`（18 238 点）/
  `gen_contour_region_xld` 三种模式 + 2110 组生成/裁剪
- `distance_transform` golden：`tests/data/ops4_golden.txt` 的 `DT_RUN` 段
  （24×16，3 metric × 2 `Foreground` = 2304 值）+ 9×9 单种子表 + fg 全幅
- `dyn_threshold` golden：`tests/data/filters_golden.txt` 的 `DYN2` 段
  （12×6，4 种 LightDark × Offset ∈ {−5,0,5} = 12 组）
- `binomial_filter` golden：同一文件的 `BINOMIAL` 段
  （9×9 冲激响应，k=3..15 共 6 组）

`vision_tests region` 当前共 **291 条 `PASS`**，末尾为
`REGION PASS all`。2026-11 新增的 golden 包括：
`smooth_image` deriche2 随机图（3 个 Alpha 逐字节）、
`deriche2_amp_golden.txt`（幅值 2897/4096 逐值）、
`lines_attrs_golden.txt`（width/contrast/asymmetry/response）、
`lines_gauss` 位置/覆盖与 dark 路径（暗线 1×16 点、位置 7.5290）、
以及 `noise2_golden.txt`
（UNI/GAU/LOW × 四方法 × P10/25/50）。

### 1.3 基准

```bat
cd /d D:\Repos\ThirdParty\rea\_work\rt_probe
set HALCON_SINGLE_THREAD=1
bench_vision.exe bench_shapes.txt 5 > bvA.txt
bench_halcon.exe bench_shapes.txt 5 > bhA.txt
bench_vision.exe bench_shapes.txt 5 > bvB.txt
bench_halcon.exe bench_shapes.txt 5 > bhB.txt
bench_vision.exe bench_shapes.txt 5 > bvC.txt
bench_halcon.exe bench_shapes.txt 5 > bhC.txt
python agg_best.py          rem 每轮 best-of-5，再跨 3 轮取 best
```

- `bench_shapes.txt`：300 个大区域 / 11.1M 像素。
- 小区域集用 `sel_shapes.txt`（38 个形状，SHAPE/RUN 格式）。
- 输出格式：`VISION|HALCON  <op>  <总时间 ms>  <每区域 µs>`
  （`threshold_4MP` 的第二列/第三列是整幅图的 ms）。
- **机器负载会让结果波动 2–4×**。HALCON 和本库要交替跑、取 best-of-5
  × 3 轮，不要拿单次数字下结论。
- `agg_best.py` 会打印 `op / vision µs / halcon µs / 倍率`，可直接贴到
  §2.3 的表格。


### 1.4 重新生成 golden

以 `select_shape_proto` / `connection` / `contlength` 为例：

```bat
cd /d D:\Repos\ThirdParty\rea\_work\rt_probe
ssp_probe.exe
copy ssp_golden.txt D:\Repos\ThirdParty\shape_based_matching\vision\tests\data\
```

- `ssp_shapes.txt`：18 个确定性形状（矩形、圆盘、环、L、十字、棋盘、
  斜链、双分量、随机 blob 等）。
- `ssp_golden.txt`：`UNION / CONNN / CONN / U2N / U2 / CONT / VAL / SEL`
  七类记录。
- 探针源码：`rt_probe\ssp_probe.cpp`；构建脚本模式见 `build_ssp.bat`。

随机模糊回归（contlength / 外轮廓 / distance_contour）：

```bat
cd /d D:\Repos\ThirdParty\rea\_work\rt_probe
region_fuzz_probe.exe region_fuzz_golden.txt
copy region_fuzz_golden.txt D:\Repos\ThirdParty\shape_based_matching\vision\tests\data\
```

- 固定种子 `20261115`，2000 个区域（10 类构型：矩形并集、椭圆、
  噪声、8 连通游走、棋盘、斜台阶、环、孔内孤岛、线段、缺口条带；
  含负坐标与 ±1200 的大坐标）。
- `CONT` = HALCON `contlength`；`COUT` = `get_region_contour` 去重像素集
  的 count + FNV-1a(64)；`DIST` = 轮廓点集上的 double `sqrt(minSq)`
  （不要用 `distance_rr_min` 的 float 输出当 golden）。
- 探针源码：`rt_probe\region_fuzz_probe.cpp`（`build_region_fuzz.bat`）。

新算子（集合/fill_up/boundary/skeleton/threshold）golden：

```bat
cd /d D:\Repos\ThirdParty\rea\_work\rt_probe
region_ops2_probe.exe region_fuzz_golden.txt region_ops2_golden.txt
copy region_ops2_golden.txt D:\Repos\ThirdParty\shape_based_matching\vision\tests\data\
```

- 以 `region_fuzz_golden.txt` 的前 300 个区域为输入；每个输出记录
  runs count + FNV-1a 哈希 + area，threshold 的图像以 `IMG/PX` 记录。
- `sem_probe.cpp` 是语义探针（boundary 三种模式、fill_up 孔洞、补集、
  阈值截断/NaN/多通道/domain），不是 golden 生成器。
- 探针源码：`region_ops2_probe.cpp`（`build_ops2.bat`）、
  `sem_probe.cpp`（`build_sem.bat`）。

区域轮廓/生成/裁剪 golden：

```bat
cd /d D:\Repos\ThirdParty\rea\_work\rt_probe
region_contour_probe.exe region_fuzz_golden.txt region_contour_golden.txt
copy region_contour_golden.txt D:\Repos\ThirdParty\shape_based_matching\vision\tests\data\
```

- 轮廓：300 区域逐点记录 `get_region_contour` 与 XLD center/border/border_holes；
  生成/裁剪：`PT/LINE/POLY/CLIP/CLIPREL` 记录 runs count + FNV。
- 语义探针：`cont_gen_probe.cpp`（`build_cont_gen.bat`），含 border/
  holes/单像素/多边形填充等人工小例。
- 源码：`region_contour_probe.cpp`（`build_region_contour.bat`）。

---

## 2. 当前完成度（2026-11-15 复核）

### 2.0 复核记录

| 检查 | 命令 | 结果 |
|---|---|---|
| 构建 | `build.bat` | Release 构建成功（`vswhere` 提示可忽略） |
| region 全量回归 | `vision_tests.exe region` | **REGION PASS all**（166 条 PASS） |
| CTest | `ctest --test-dir build -C Release` | **3/3**（morphology / core_types / region） |
| 性能 | `bench_vision` / `bench_halcon` 交替 3 轮（每轮 best-of-5） | 见 §2.3 |

本轮原始输出：`rea\_work\rt_probe\region_selftest_latest.txt`、
`bv{A,B,C}.txt`（本库）、`bh{A,B,C}.txt`（HALCON）、
汇总脚本 `agg_best.py`（每轮取 best，再跨轮取 best）。

### 2.1 已实现算子清单

**Region 分类（本轮全量回归覆盖）**

| 组 | HALCON 算子 | 本库 API | 对拍结果 |
|---|---|---|---|
| 特征 | `region_features`（64 个） | `regionFeature` / `regionFeatures` / `regionFeatureNames` | 37 区域 ×64 = **2368/2368**（1e-6） |
| 筛选 | `select_shape` | `selectShape` | 38 区域 ×226 组，下标全等 |
| 筛选 | `select_shape_proto`（7 关系特征） | `selectShapeProto` / `selectShapeProtoValue` | **882** 值 + **210** 组筛选全等 |
| 变换 | `shape_trans`（9 模式） | `shapeTrans` | Oracle 对拍 + doc §3；3 处已知差见 §6 第 5 条 |
| 几何 | `smallest_circle` / `inner_circle` / `smallest_rectangle2` / `inner_rectangle1` / `elliptic_axis` / `orientation_region` / `area_center` / `border` | `smallestCircle` / `innerCircle` / `smallestRectangle` / `innerRectangle1` / `ellipseAxis` / `orientationRegion` / `areaCenter` / `border` | `inner_circle` 260/260 逐值（worst \|err\|=0）；其余经 2368 特征值间接覆盖 |
| 凸包 | `convex` | `convexHullRegion` / `convexHullPoints` | 260/260 逐 run |
| 连通 | `connection`（4/8） | `connection` / `connectedComponents` | 36/36 组逐 run |
| 集合 | `union1` / `union2` | `union1` / `union2` / `unionRegions` | 7/7、3/3 逐 run |
| 集合 | `intersection` / `difference` / `symm_difference` / `complement` | `intersection` / `difference` / `symmDifference` / `complement` | 300 对 + 60 组补集结合律 + tuple/满平面 API |
| 填充 | `fill_up` / `fill_up_shape` | `fillUp` / `fillUpShape` | 300 / **4320** 组（9 特征 × 多范围 × 120 形状） |
| 边界 | `boundary`（inner/outer/inner_filled） | `boundary` | **900** 组逐 run |
| 骨架 | `skeleton` | `skeleton` / `thinRegion`（共用 `regionMorph::Thinning`） | 300 组逐 run |
| 阈值 | `threshold`（byte/int1/int2/uint2/int4/real） | `threshold` | 7 种图像 ×44 组 + 6 组 3100 错误分支 |
| 轮廓 | `get_region_contour` | `regionContour` | 300 区域 **18 238 点**逐点 |
| XLD | `gen_contour_region_xld`（center/border/border_holes） | `genContourRegionXld` | 300×3 逐点 |
| 生成 | `gen_region_points` / `gen_region_line` / `gen_region_polygon` | `genRegionPoints` / `genRegionLine` / `genRegionPolygon` | 60 / 400 / 150 组逐 run |
| 裁剪 | `clip_region` / `clip_region_rel` | `clipRegion` / `clipRegionRel` | 300 + 600 组逐 run |
| 绘制原语 | `gen_circle` / `gen_rectangle1` / `gen_rectangle2` / `gen_ellipse` | `genCircle` / `genRectangle1` / `genRectangle2` / `genEllipse` | `gen_rectangle2` 408/408；其余由 shape_trans 覆盖 |

**Morphology / Filters / 3D Reconstruction（早期完成，本轮未重跑）**

| 分类 | 已实现算子 | 状态 |
|---|---|---|
| Morphology | `erosion_circle`、`dilation_circle`、`opening_circle`、`closing_circle`、`erosion_rectangle1`、`dilation_rectangle1`、`opening_rectangle1`、`closing_rectangle1`、`thinning` | `morphology_selftest` 通过 |
| Filters | `derivate_gauss`、`derivate_vector_field` | 既有分析文档 + 示例 |
| 3D Reconstruction | `photometric_stereo`；`depth_from_focus`、`select_grayvalues_from_channels` | 既有分析文档 + 示例 |

**尚未实现**（不要误认为已完成）：`gen_region_polygon_filled`、
`sort_region`、`rank_region`、`expand_region`、`interjacent`、
`partition_rectangle`、`select_shape_std`；`connection` 的
`max_connection`；`region_features` 的 `neighborhood=4` 口径；
XLD 侧 `gen_polygons_xld`、`split_contours_xld`、`select_contours_xld`、
`smooth_contours_xld`。

### 2.2 精度对拍口径

- region 结果按 **run（`row/cb/ce`）逐条**、轮廓按**逐点顺序**、
  浮点特征按 **1e-6 相对误差**比较；**没有“差不多”的容差档**。
- `region_features` 的唯一非零误差来自浮点累加顺序，仍在 1e-6 内。
- 已知非逐值一致项集中在 `shape_trans`（`inner_center` 差 1 px、
  `ellipse` 面积 129 vs 121、极小圆 2×2 vs 2×1），见 §6 第 5 条与
  doc §6.2。
- 生成 golden 时必须保持 §4.3 的 `distance_contour` double 口径，否则会
  出现“差 1 个像素”的假失败。

### 2.3 性能现状（300 大区域，与 HALCON 交替，best-of-5 × 3 轮）

测试条件：本机、Release x64、`bench_shapes.txt`（300 区域 / 11.1M 像素）；
每个进程 `passes=5`，`bench_vision` / `bench_halcon` 交替跑 3 轮
（V→H→V→H→V→H），下表取“每轮 best-of-5 再跨轮 best”，括号内是三轮
极差；HALCON 20.11 标准版，口径 `set HALCON_SINGLE_THREAD=1`。
**机器负载会让单次结果波动 2–4×**，不要拿单次数字下结论。
HALCON XL 的公平基线见 §2.4（两版速度基本相同）。
单位：µs/区域（`threshold` 为每幅 4 MP 图像的 ms）。

| 操作 | 本库 | HALCON 20.11 | 倍率（本库/HALCON） |
|---|---:|---:|---:|
| 64 特征一次扫描 | 878 (878–885) | 10731 (10731–10810) | **0.08×（约 12× 更快）** |
| 5 特征一次扫描 | 15.8 (15.8–15.9) | 22.1 (22.1–22.3) | **0.71×（本轮 contlength/compactness 提速）** |
| contlength | 14.7 (14.7–14.9) | 21.3 (21.3–21.7) | **0.69×（本轮：翻转流扫 + 无孔免填）** |
| compactness | 15.1 (15.1–15.2) | 21.6 (21.6–21.7) | **0.70×** |
| convexity | 7.1–7.3 | 4.8 (4.8–6.4) | **1.28×（本轮：流式栅格化 + 单 vector 凸包顶点）** |
| rectangularity | 11.0–11.7 | 11.6 (11.6–12.4) | **1.01×（本轮：genRectangle2 去中间缓冲）** |
| roundness / dist_mean | 10.4 | 12.6 | **0.83×（本轮：按列区间 sqrt，去掉 hypot）** |
| rect2_len1 | 6.5 | 4.9 | **1.34×** |
| max_diameter | 5.4 | 4.5 | **1.22×** |
| inner_radius | 495 (旧 620) | 451 | **1.10×（腐蚀缓冲复用）** |
| inner_width | 283 | 4350 | **0.07×（本库快约 15×）** |
| moments_i1 / psi4 | 1.9 | 113 | **0.02×（本库快约 60×）** |
| connect_num | 1.6 | 3.2 | **0.50×** |
| euler_number | 11.4 | 19.3 | **0.59×** |
| connection（逐区域） | 3.2 | 2.0 | 1.62× |
| union1（300 个） | 1.19 | 1.0 | **1.19×（本轮：乒乓缓冲按线程复用，消除 2×588 KB 缺页）** |
| union2（前后两半） | 2.9 | 5.3 | **0.54×** |
| intersection / difference | 2.2 / 2.6 | 2.6 / 2.8 | **0.81× / 0.88×（本轮去冗余 normalize）** |
| symm_difference | 6.2 | 5.2 | **1.15×（本轮单遍按行 XOR）** |
| fill_up / fill_up_shape(area) | 8.8 / 9.5 | 8.3 / 11.4 | 1.06× / **0.83×** |
| boundary inner / outer | 3.1 / 4.9 | 6.2 / 6.9 | **0.50× / 0.71×（本轮更快）** |
| boundary inner_filled | 107–123 | 96–119 | **0.9–1.2×（本轮位图构造）** |
| skeleton | 357–372 (旧 520–585) | 272–274 | **1.3×（本轮偏移候选 + 分支判定）** |
| get_region_contour | 21–26 (旧 148–160) | 23–37 | **0.6–0.95×（本轮更快：east/west 整段走 + 共享输出）** |
| clip_region（半 bbox） | 3.1–3.6 | 2.4–3.0 | 1.1–1.4× |
| threshold 4 MP（ms/幅） | 3.66–3.72 (旧 8.8–9.1) | 3.4–6.7 | **1.0–1.1×（本轮翻转位提取 + tzcnt + 行缓冲）** |
| proto covers / fits / distance_dilate | 67.9 / 44.6 / 17.5 | 49.6 / 39.9 / 11.5 | 1.37× / 1.12× / 1.52× |
| select_shape（area+circularity） | 1.14 | 0.50 | 2.27× |
| 小区域 64 特征（`sel_shapes.txt`） | 24.8 | 31.4 | **0.79×（更快）** |

换算到每批 300 个区域：`features64` 约 **0.26 s vs 3.2 s**；
`contlength` 约 **4.4 ms vs 6.4 ms**。

**关键认知（2026-11-15 用 `halconxl.dll` 实测修正）**：HALCON 标准版是
6 字节 int16 游程、XL 是 12 字节 int32 游程（§2.4 有二进制证据），但
**XL 与标准版速度基本相同，有些算子 XL 更快**。所以“本库用 12 B 游程
所以慢”的旧结论**不成立**，剩余差距全部是算法/代码生成（HALCON 的关键
热循环是 AVX2 向量化的——但要逐算子确认：`threshold` 的掩码确实用 AVX2，
`skeleton` 的 AVX2 只出现在网格初始化，判定仍是标量（见 §2.4 / §4.7）。

**本轮性能小结**（倍率按 `halconxl.dll` 公平基线）：

- 已经**快于** HALCON XL 的项目：64 特征整扫（11×）、`inner_width`（15×）、
  矩不变量（60×）、`connect_num`/`euler`、`union2`、`fill_up_shape`、
  `boundary inner/outer`（2× / 1.4×）、`get_region_contour`（1.1×）、
  `contlength`/`compactness`（0.77×）、`roundness`/`dist_mean`（0.81×）、
  5 特征（0.78×）、`intersection`（0.81×）、`difference`（0.88×）、
  `rectangularity`（1.01×）、`threshold`（1.06×）、小区域 64 特征。
- **同量级（≤1.5×）**：`inner_radius`（1.10×）、fill_up、boundary
  inner_filled、clip_region、proto covers/fits、distance_dilate、
  `symm_difference`（1.15×）、`max_diameter`（1.22×）、
  `convexity`（1.28×）、`rect2_len1`（1.34×）、`skeleton`（1.35×）。
- 仍明显偏慢、值得继续优化：`select_shape` 2.8×（绝对值 1 µs）、
  `skeleton` 的清理趟、`fill_up` 1.1×、`rect2_len1` 1.34×。

### 2.4 HALCON XL 对照（2026-11-15，二进制级证据）

本机装的是完整 HALCON 20.11，同时带 XL 变体：
`bin\x64-win64\halconxl.dll`（64.4 MB）、`halconcppxl.dll`、
`halconxl.lib`、`halconcppxl.lib`、`hdevelopxl.exe`。XL 不是标准版的
license 开关，而是**一套独立 DLL**，导出表与标准版完全一致（3977 个）。

**怎么跑起来**（本轮新增，可复现）：

```bat
cd /d D:\Repos\ThirdParty\rea\_work\rt_probe
build_xl_probe.bat          rem 输出 xl_probe_xl.exe（链接 halconxl.lib）
xl_probe_xl.exe             rem -> halcon_xl=true，version=20.11
build_bench_halconxl.bat    rem 输出 bench_halconxl.exe
bench_halconxl.exe bench_shapes.txt 5
```

**RL 头部与游程宽度（反汇编 `HRLMergePacked`）**：

| | 标准版 | XL |
|---|---|---|
| 游程数 | `[rl+4]` int32 | `[rl+8]` int64 |
| 游程数组 | `[rl+0x118]` | `[rl+0x130]` |
| 每游程步长 | `3*count*2` → **6 B** | `3*count*4` → **12 B** |
| RL 结构大小 | 0x120 | 0x138 |
| 坐标打包掩码 | `0xffff7fff` | `0xbfffffff` |

**同一份源码**：`HRLUnion` 在两个 DLL 里逐指令相同（只有 `call` 目标
地址不同），改的只是 `HRLMergePacked` 等底层按 6 B/12 B 取游程。
`HLRRegion` 的字段整体后移 0x18 字节，正好是“count 变 8 字节 + 对齐”。

**性能对照（同一台机器，300 区域/11.1M px，best-of-5）**：

| 操作（µs/区域） | 本库 | HALCON XL | HALCON 标准版 |
|---|---:|---:|---:|
| 64 特征整扫 | 876 | 9946 | 10731 |
| contlength | 14.9 | 19.3 | 21.3 |
| compactness | 15.2 | 19.8 | 21.6 |
| roundness / dist_mean | 10.4 | 12.8 | 12.6 |
| convexity | 7.3 | 5.6 | 4.8 |
| rectangularity | 11.7 | 11.5 | 11.6 |
| intersection / difference | 2.2 / 2.6 | 2.7 / 2.9 | 2.6 / 2.8 |
| symm_difference | 6.2 | 5.4 | 5.2 |
| connection | 3.2 | 2.2 | 2.0 |
| union1 | 1.19 | 1.0 | 1.0 |
| union2 | 3.2 | 4.7 | 5.3 |
| fill_up | 9.2 | 8.3 | 8.3 |
| skeleton | 374 | 277 | 283 |
| get_region_contour | 21–26 | 24–37 | 31–33 |
| threshold 4 MP（ms） | 3.66–3.72 | 3.45–3.48 | 3.1–3.6 |

结论：**12 B 游程不是差距来源**。`IPThinning` 入口按 CPU 特性在 3 个
实现间分派，但 `sub_1827DE540` 里的 `vmovdqu ymm1` / `xmm6..xmm15`
只用于**网格初始化/常量填充**（疑似早期把这段当成判定内核，是误判）；
细化判定本身是标量分支树。本库按同一数据布局重写后 skeleton 从
1.9–2.1× 降到 **1.3×**（见 §2.3 / §4.7）。

### 2.5 四个新算子：精度/速度（2026-11-17）

`edges_sub_pix` / `distance_transform` / `gen_contours_skeleton_xld` /
`estimate_noise` 的 HALCON 侧基线与 golden 见
`doc/halcon_edges_noise_dist_skeleton_trans.md` §8。要点：

| 算子 | 实现 | 精度 | 速度（4.2 MP，单线程 vs XL 默认线程） |
|---|---|---|---|
| `distance_transform` | `hv::distanceTransform`（`src/region/distance_transform.*`） | 3 metric × 2 `Foreground` 共 **2304/2304** 值 + 9×9 单种子 **81/81** | city-block 14.3 vs 11.0 ms（**1.30×**）；chessboard 15.4 vs 12.9（**1.19×**）；octagonal 17.5 vs 16.7（**1.04×**） |
| `estimate_noise` | `vision_matching` 的 `match::shapeMatch::EstimateNoise` | 四方法均已实现：`foerstner` / `immerkaer` 逐值（结构图+UNI/LOW；GAU 的 immerkaer 差 0.31%）；`least_squares` 纯噪声图 0.1–0.9%、结构带 4.1%；`mean` P10 逐值、P25 2.6%、P50 7.5% | foerstner 50.3 vs 49.7 ms（**1.01×**）；immerkaer 14.0 vs 5.1（**2.72×**） |
| `edges_sub_pix` | `hv::edgesSubPix`（`src/filter/edges_sub_pix.*`），8 个 Filter 名称均可调用 | STEP 12 点：sobel/shen/mshen 逐点，其余 <5e-3 px；BLOB shen 1 链/21 点逐点；BLOB plain sobel 的 facet 精确路径（20 链/68 点）未实现 | 只有 XL：canny 34.4、sobel 22.0、deriche2 45.6、lanser2 48.2、shen 40.7 ms |
| `gen_contours_skeleton_xld` | `hv::genContoursSkeletonXld`（`src/region/contour_skeleton.*`） | T 形 3 条/32 点、`Length` 过滤；大/小 T 与 ops4 SKEL 逐点 | 未做 4.2 MP 计时；XL 3.77 ms（len=1） |

`distance_transform` 的 octagonal 权重本轮已反推闭环（4 邻域 1、对角 2、
马步 2，前向/后向两遍），不再是未闭环项。

### 2.6 视角缓存（views 跨 find 复用，2026-11-18）

问题：`views`/`viewBuilt` 原来是 find 的局部对象，同一个模型反复 find 时
每次重建同样的视角。整圈模型（188×120 模板，nA=344/172/86/43）实测
**每次 find 建 135 个视角**。

实现（`shapeMatch.cpp`）：

- `ShapeModel::viewCache`（`mutable shared_ptr<ViewCache>`，[shapeMatch.h:153](D:/Repos/ThirdParty/shape_based_matching/vision/src/matching/shapeMatch.h#L153)）；
- `ViewCache` 键 = **(层, 角度, 行尺度, 列尺度)**（精确 double），
  `std::map` + 互斥量，上限 20000 条；构建在锁外，插入在锁内；
- find 内仍保留 `views[l][idx]` + `viewReady` 的**无锁读**（per-find 去重），
  只是 miss 时先查全局缓存；
- `SBM_NO_VIEW_CACHE=1` 可退回“只在本次 find 内复用”（A/B 用）。

实测（`_work/rt_probe/bench_views.cpp`，752×480 搜索图，360° 模型，5 次 find）：

| | 第 1 次 | 稳态 4 次 | 每次建视角 |
|---|---:|---:|---:|
| 缓存关闭 | 2.9 ms | 1.8–2.0 ms | 155–179 |
| 缓存开启 | 3.9 ms（含首次建缓存） | **1.4–1.9 ms** | **0**（`mcnt=0`） |

稳态快 **约 13%**；`view` 计时在多线程下是各线程墙钟之和（偏大），
单线程 `OMP_NUM_THREADS=1` 时缓存命中后 `view=0.0 ms`、`build=0.0 ms`。

**本轮据此做的改动**：

1. `get_region_contour`：位图 → run 行索引 + 4 邻域状态机（160 → 64–129 µs）；
   本轮再改 4 条：每步方向判定压成 64 项 LUT（`d` × 4 邻域位）、
   east/west 整段走（一次跨完一段水平裂缝）、`pairBits` 返回 2 个位、
   所有分量直接追加到同一个输出 vector 并按 bbox 周长预分配。
   **64–129 → 21–26 µs（HALCON XL 28–37，已反超）**。
2. `threshold`：**按 `IPBRLThresh` 反编译重写 byte/int1 路径**（RVA
   0x2997F20，运行时按 CPU 分派到 AVX2 `sub_1829C6C80` / SSE
   `sub_1829C2700` / 标量 `sub_182999000`）。现在：SSE2
   `min(lo,v)==lo && max(hi,v)==hi` 出 16 位掩码拼 64 位 → 每行
   256 B 位图 → 64 位 `bsf` 两两配对产 run（跨字 carry），不再建掩膜、
   不再有两遍扫描。8.8–9.1 → **6.1–7.0 ms**（同进程 A/B 比旧路径快 25%；
   HALCON XL 4.1–6.7 ms，XL 自身波动大，约 1.0–1.4×）。
3. `skeleton`：候选缓冲改成 **int32 网格偏移**（HALCON `sub_1827DE540`
   的 `v20` 就是 `int32 offset` 数组），主判定改回**分支树**
   （`CIPSkel.c LABEL_48` 原链，含早退），清理两趟保留 3^8 LUT；
   候选仍由相邻两行 run 区间求交产生，cells/输出整字跳零。
   520–585 → **357–372 µs**（vs XL 272–274，约 1.3×）。
4. 正确性：基准集 300 个形状上 `get_region_contour` 与 HALCON
   **逐点哈希 300/300 一致**；`fromMask` 在 20×20×11 组随机尺寸/密度
   掩膜上往返逐像素一致（`bench_threshold.exe`）。
5. 凸包：`rowExtremePoints` 本来就按 `(row,col)` 有序，去掉 `std::sort`
   改用“y 主序”单调链（300 个基准形状顶点集 0 差异）→
   `rect2_len1` 18.4 → 6.6 µs、`max_diameter` 17.3 → 5.5 µs。
6. `boundary` inner/outer：输出直接写 `vector<Run>` 并以
   `assumeNormalized=true` 构造，删掉逐 run `addRun` 和末尾的
   `normalize()`（它对已排序输出仍会整块排序）；3 元素排序手写。
   inner 9.3 → 3.1 µs、outer 12.5 → 4.9 µs（**均快于 HALCON**）。
   `inner_filled` 改 bbox 位图 + 整字跳零扫行，107–123 µs
   （HALCON 96–119，基本持平）。
7. 形态学 `erodeSE` / `dilateSE`：每个 SE 行原来各建一个 `Region`
   （vector 分配 + 通用 union/intersect），改成**三块预分配缓冲**上
   原地做行腐蚀/膨胀 + 行交/并（HALCON `HRLMinkowskiSub2` 也是
   预分配 RL 后逐行原地求交）。`inner_radius`（9.6 次腐蚀 × ~100 SE 行）
   615 → **497 µs**（HALCON XL 445，**1.12×**）；`opening/closing_circle`
   同样受益（无单独基准，由 `morph --selftest` 覆盖）。
8. `contlength`：原来每对相邻行把两行游程的 4×N 个事件列 `std::sort` +
   `unique`，再对每个事件做 4 次二分查找。改成 **`HRLContDist` 式的
   翻转流**：每游程只产生 2 个状态翻转（cb→1、ce+1→0），两行归并后在
   翻转列上做 2×2 顶点判定，段内按「列数 × (a≠b)」一次累加；同时
   每行仅单游程时跳过 `filledRegion`（孔必须来自行内两段前景）。
   33.7 → **14.7 µs**（XL 19.3，**0.76×**），300 形状逐值 0 差异、
   fuzz 2000/2000 一致。`compactness` 同步 15.1 µs。
9. `roundness`/`dist_mean`：按 `HRLContDist`（RVA 0x2857DA0）反编译，
   HALCON 逐轮廓像素做 `trunc(centroid-row/col)` 后累加 Σd、Σd²
   （没有 `hypot`）。去掉 `std::hypot`、按列区间成批累加（行内 dy 恒定），
   21.5 → **10.4 µs**（XL 12.9，**0.81×**）；golden 37 形状 2368/2368
   特征全部 1e-6 内一致（改前反而是 2240/2368）。
10. `convexity`：`HRLConvexity`（RVA 0x28630A0）→ `HRLConvex`
   （0x27FB5C0）→ `HConvexHull` + `HRLInterpol` 栅格化成立 region 再取面积。
   我们的语义已一致（convex golden 260 形状），纯常数问题：
   `interpolSlots` 的列主导分支原来为每条边分配 `lo`/`hi` 两个按行数组，
   改成**流式逐行 min/max 归并**（dc<0 时反转该子区间）；槽直接写入
   左/右链（去掉中间 `slots` + `insert`）；凸包顶点从 pr/pc/out 三个
   vector 合并为一个；输出用 `Region(vector<Run>, assumeNormalized=true)`
   直接构造。10.4 → **7.1 µs**（XL 5.55，**1.28×**）。
   `genRectangle2` 用同一套写法（rectangularity 每次要调 1–6 次），
   `rectangularity` 15.6 → **11.0–11.7 µs**（XL 11.5，**1.01×**）。
11. 集合算子：`differenceRegionPlain` / `intersectRegionPlain` 末尾原来都调
    `Region::normalize()`，而输出天然已按 (row,cb) 升序、同行已合并——
   等于每次多一次 `std::sort` + 整表拷贝 + 分配，已删。
    `symm_difference` 从"(A\B) ∪ (B\A)"（3 遍 + 3 次分配）改成
    **单遍按行 XOR**：逐行扫两边边界翻转，只在 `a xor b` 的 0→1/1→0
    处开合游程；补集输入仍走原 `(A\B) ∪ (B\A)` 分支。
    intersection 3.3 → **2.2**、difference 4.1 → **2.6**、
    symm_difference 10.2 → **6.2**（XL 5.4，**1.15×**）。
12. `threshold`：`IPBRLThresh` 的 run 提取改成**翻转位掩码**
    `t = w ^ (w<<1)`（bit i 表示 w[i]≠w[i-1]），每个 run 一次循环迭代：
    成对取两次最低置位（开, 闭），字首的 bit0 只在“跨字延续”时清掉；
    最低置位改用 `_tzcnt_u64`（编码是 `rep bsf`，无 BMI1 的老 CPU 退化为
    `bsf`，非零输入结果相同），去掉 `~(w>>s)` 与变长掩码。行内先写进
    bbox 宽的本地 `vector<Run>`（裸指针写，无容量检查），整行一次
    `insert`——对应 HALCON 直接写预分配 RL 指针。
    5.6–7.0 → **3.66–3.72 ms**（XL 3.45，**1.06×**）；同进程自检
    `fused threshold selfcheck bad=0/3584`。
    踩坑：新写法“开启”只记 `openCb`、闭合时才 append，字首闭合那条
    路径漏了落盘，会改写上一条 run 的 `ce`（65×1 单行用例暴露）。


---

## 3. 代码结构地图

```text
vision/
├── src/
│   ├── core/hv_types.h/.cpp        Region（int32 run）、Image、XldCont
│   ├── common/vision_io.*          读图 / PSR1 输出
│   ├── 3d_reconstruction/
│   │   ├── ps_core.*               photometric_stereo
│   │   └── dff_core.*              depth_from_focus、select_grayvalues_from_channels
│   ├── filter/deriv_core.*         derivate_gauss、derivate_vector_field
│   ├── filter/binomial_filter.*    binomial_filter（3×3 反复 + 镜像边界，byte）
│   ├── morphology/
│   │   ├── regionMorphology.*      8 个形态学 + Thinning + 任意 SE
│   │   ├── region_bridge.*         hv::Region <-> regionMorph::Region
│   │   └── morph_core.*            阈值/掩膜/形态学 CLI 分发
│   └── region/
│       ├── region_primitives.*     HRL* 原语、集合运算、contLength、距离
│       ├── region_ops.*            connection/union1/union2/集合运算
│       ├── fill_up.*               fill_up / fill_up_shape
│       ├── boundary.*              boundary inner/outer/inner_filled
│       ├── contour.*               get_region_contour / XLD 3 模式
│       │                           + contour_border_table.h（运行时 dump 的偏移表）
│       ├── skeleton.*              skeleton（IPThinning）
│       ├── threshold.*             threshold（IP*RLThresh）
│       ├── distance_transform.*    distance_transform（CIPDistTrans；int4 输出）
│       ├── dyn_threshold.*         dyn_threshold（light/dark/equal/not_equal）
│       ├── region_features.*       64 特征 + RegionFeatureContext 惰性缓存
│       ├── select_shape.*          select_shape
│       ├── select_shape_proto.*    select_shape_proto 7 关系特征
│       ├── shape_trans.*           9 种 shape_trans 模式
│       └── matching/               vision_matching 库（= matching/ 的副本）
│           ├── templateMask.*      模板 domain 的 RLE
│           ├── shapeMatch.*        create/find_shape_model（scale/aniso）
│           ├── nccMatch.*          create/find_ncc_model
│           └── planarDeformMatch.* create/find_planar_(un)calib_deformable_model
├── MatchTool/
│   └── CMakeLists.txt              只接线：vision_legacy + match_tool（MFC GUI），
│                                   源码仍在仓库根目录 MatchTool/
├── tests/
│   ├── region_test.cpp             region 子命令全部 golden/边界测试
│   ├── region_ops2_test.cpp        新算子 golden + API 断言
│   ├── region_contour_test.cpp     轮廓/生成/裁剪 golden
│   ├── matching/                   匹配族独立对照程序（原 matching/ 的三个）
│   │   ├── matchTest.cpp           matchTest --selftest / <tpl> <img>
│   │   ├── planarDeformTest.cpp
│   │   ├── morphTest.cpp           morphTest --selftest
│   │   └── make_scale*_images.py   测试图生成脚本
│   └── data/
│       ├── region_features_golden.txt  2368 个特征值
│       ├── inner_circle_golden.txt
│       ├── convex_golden.txt
│       ├── rect2_golden.txt
│       ├── select_shape_golden.txt
│       ├── ssp_shapes.txt               18 个形状输入
│       ├── ssp_golden.txt               connection/union/proto/contlength
│       ├── region_fuzz_golden.txt       2000 个随机构型 + CONT/COUT/DIST
│       ├── region_ops2_golden.txt       300 区域 ×6926 组新算子 + 图像
│       └── region_contour_golden.txt    300 区域轮廓 + 生成/裁剪
├── doc/
│   ├── halcon_region_features_shape_trans.md  ★ 主要证据文档
│   ├── halcon_edges_noise_dist_skeleton_trans.md
│   │                                          ★ edges_sub_pix / distance_transform /
│   │                                            gen_contours_skeleton_xld / estimate_noise
│   ├── halcon_basic_types.md
│   ├── halcon_architecture.md
│   ├── hv_types.md
│   └── matching/                     匹配族文档（= matching/ 下 .md 的副本，
│       │                             链接前缀已改到 ../../src/matching/）
│       ├── README.md / HANDOVER.md
│       ├── SHAPEMATCH_ALGORITHM.md / NCCMATCH_ALGORITHM.md
│       ├── HALCON_VS_OURS.md / HALCON_GAP_AND_SPEEDUP.md
│       └── HALCON_CANDIDATES_NMS.md / todo.md
├── README.md
└── build.bat
```

**`matching/` 的整理规则**（2026-11-17）：仓库根目录的 `matching/` **原样保留**
（顶层 CMake 的 `SBM_SOURCES` 仍指向它），`vision/` 下是**逐字节复制**：
源码 → `src/matching/`、对照程序与脚本 → `tests/matching/`、
文档 → `doc/matching/`。新增的只有两个 `CMakeLists.txt`：
`src/matching/` 编成 `vision_matching` 静态库（PUBLIC 链接 `vision_core`，
因为 `shapeMatch.cpp` 用 `regionMorphology.h` 的 IPThinning），
`tests/matching/` 编出 `matchTest` / `planarDeformTest` / `morphTest` 三个 exe。

**MatchTool 的接线**（同日）：GUI 源码仍留在仓库根目录 `MatchTool/`
（不复制），`vision/MatchTool/CMakeLists.txt` 里：
`vision_legacy` = 根目录的旧引擎（`shape_model*.cpp` / `line2Dup.cpp` /
`cuda_icp` CPU 路径 / `ncc/*.cpp`），`match_tool` = MFC 界面，链接
`vision_matching` + `vision_legacy`。`MatchToolDlg.h` 里匹配族的两个 include
已改成 `../vision/src/matching/*.h`，所以 GUI 编的就是 vision 这一份源码。
构建入口是**仓库根目录的 `build_matchtool.bat`**（它挑装了 MFC 的 VS、
用 VS 自带 CMake 配置 `vision\build-mfc`），不再 msbuild 根目录
`build-mfc\MatchTool\match_tool.vcxproj`。根目录那套 CMake/MatchTool 目标
仍可构建（同一份 GUI 源码 + 根目录 `matching/` 的库）。

**先读**：`doc/halcon_region_features_shape_trans.md`
（§7.8 contlength、§9 select_shape_proto、§10 connection/union1/union2、
§10.4 性能差异分析）。

---

## 4. 关键实现与 HALCON 证据（摘要）

### 4.1 Region 表示

- `hv::Run{row, cb, ce}` 是 **int32 三元组（12 B）**，闭区间，按
  `(row,cb)` 升序、同行相邻/重叠已合并。
- `Region` 有惰性 normalize/bbox/area 缓存；`convexPrimitive` 对应
  HALCON 的“凸原始 region”标志。
- 坐标范围 ±2^30（HALCON XL），越界抛异常。

### 4.2 主要 RVA

| 内容 | 位置 |
|---|---|
| `region_features` CIP | RVA 0x27D7C40 |
| `select_shape` CIP | RVA 0x27D49A0 |
| `select_shape_proto` CIP | RVA 0x27DA800 |
| proto 分派（SSE/AVX） | RVA 0x27DAD13 / 0x27DB6B2 |
| `connection` CChSeg | RVA 0x27EF940 |
| `HRLConnectedComponents` | RVA 0x27F86A0 |
| connection 并查集 | RVA 0x27F8E80 |
| `union1` CUnion1 | RVA 0x27DCB40 |
| `union2` CUnion2 | RVA 0x27DD180 |
| `HRLUnion` | RVA 0x286A020 |
| `HRLMergePacked` | RVA 0x286BD00 |
| `HRLRegionFits/FitsB` | RVA 0x2858A60 / 0x2858900 |
| `HRLRegionOverlapsRel/Abs` | RVA 0x2859A40 / 0x2859BC0 |
| `HRLDistance1/2` | RVA 0x2858C80 / 0x28051C0 |
| `HRLToCont` | RVA 0x2DF00A0 |
| `HContLength` | RVA 0x287DE40 |
| `shape_trans` CIP | RVA 0x27EB560 |

反编译树：`rea\_work\halcon_decomp\final\source\hlib\region\`。
查找：`bash tools/lookup.sh func|rva|str|op <key>`。

### 4.3 select_shape_proto（易错点）

- Feature **不是** `select_shape` 的 64 个形状特征，只有 7 个：
  `covers / fits / overlaps_abs / overlaps_rel / distance_center /
  distance_contour / distance_dilate`。
- `Pattern` 是 region 元组，**先整体求并**，再逐个与 `Regions` 比较。
- 闭区间 `min <= value <= max`；**NaN 不通过**（与 select_shape 相反）。
- `fits` 完全忽略 Min/Max。
- `distance_dilate`：`d = min 像素对 Chebyshev 距离`；
  相交→`-1`，否则 `d` 奇数取 `d`、偶数取 `d-1`。
  注意列距是**像素列差**，不是中间背景像素个数（曾因此差 2）。
- `distance_contour`：内部比较的是 **double** `sqrt(minSq)`；
  但公开算子 `distance_rr_min` 的 HTuple 输出会经过 float 转换。
  生成 golden 时必须用 `get_region_contour` 的点集自己复算 double，
  否则边界测试会错（`Min=Max=sqrt(74)` 选中，`float32(sqrt(74))` 不选中）。
  随机 fuzz（`region_fuzz_probe.cpp` 的 `DIST`）同样按此口径：在 HALCON
  轮廓点集上算 `sqrt(minSq)`，再与 `hv::distanceContour` 对拍。

### 4.4 contlength（易错点）

HALCON 按 **8 连通分量分别**求外轮廓再求和：

- 孔洞不计；
- 嵌套在别的分量孔洞里的孤岛要单独算（7×7 环 + 孔内单像素 = 25）；
- 孤立单像素分量贡献 1；
- 链长 = 轴向步 + 对角步·√2，可用 2×2 网格顶点计数：
  - 1 个前景像素（凸角）→ 0
  - 3 个前景像素（凹角）→ 1 对角步
  - 2 个边相邻前景 → 1 轴向步
  - 2 个对角前景 → 2 对角步

实现：`region_primitives.cpp` 的 `filledRegion` + `contLengthComponent` +
公开 `contLength`（按分量拆分；单分量有 O(R) 快速判定）。
**不要**用全局填孔替代逐分量处理，否则岛中岛会少算。
随机 fuzz：2000 个构型（含随机噪声、棋盘、环中岛、±1200 大坐标）
CONT 2000/2000、外轮廓像素集 2000/2000、distance_contour 2021/2021。

### 4.5 connection / union1 / union2

- `connection`：只合并**相邻行**；8 连通列容差 1、4 连通容差 0；
  根取最小游程下标；输出按各分量首个游程的行优先顺序；游程原样复制。
- `union1`：HALCON 是**两两配对的锦标赛**（`ceil(n/2)` 个临时 RL，
  每轮减半），不是 k 路归并。
- `union2`：先并 **全部 Region2** 成一个 U2，再逐个 `union(R1[i], U2)`；
  输出个数 `== |Region1|`，不具交换性。Region2 为空时本库输出
  Region1 的副本（HALCON 默认 `no_object_result` 行为未在本库建模）。

### 4.6 性能经验（重要）

1. **不要在每个输出游程上调用 `Run(int,int,int)`**：
   它会对 row/cb/ce 做越界检查和空段检查。热路径直接写字段，
   或用仅用于临时缓冲的 POD `PackedRun`。这是 union1 从 1.2 ms
   降到 0.55 ms 的主要原因。
2. 归并缓冲区用 `new PackedRun[n]`（POD 默认不初始化），
   不要用 `std::vector<Run>(n)`（会初始化整块内存）。
3. `connection` 用两遍重建：先按根统计游程数、精确 `reserve`，
   再填充；不要用会增长的 `vector<vector<Run>>`。
4. 基准要在 HALCON 与本库之间交替跑；单次数字在负载下不可信。
5. HALCON 标准版是 6 B int16 游程，本库是 12 B int32；比较时要把
   这一点算进去。

### 4.7 fill_up / boundary / 集合 / threshold / skeleton（2026-11-15）

- **集合算子**：`hv::intersection/difference/symmDifference/complement`
  支持 HALCON RL 头部补集标志（`Region::isComplement()`）。分派规则：
  `~A∩B=B\A`、`~A\B=~(A∪B)`、`A\~B=A∩B`、`~A∪~B=~(A∩B)`；
  `HRLComplement` 只翻转标志、不动 runs。补集 `area()/area_center`
  返回负面积（探针 −16）。
- **元组语义**：`intersection/difference/symm_difference` 的第二个输入
  是 object tuple 时，先 `union1` 成一个 RL，再逐个与 Region1 运算；
  输出个数恒为 `|Region1|`。空 region 对象=空集。
- **fill_up**：bbox 外扩 1 → `rect \ region` → 背景 **4 连通**
  （neighborhood=8 时）分段；第一段是外部背景，`rect \ 外部背景`
  即填掉全部孔。runs<4 直接复制；补集输入返回空。
- **fill_up_shape**：外部背景无条件保留；孔只有 Feature 值**不**在
  `[Min,Max]` 时才保留。等价于 `region ∪ 匹配的孔`；Min>Max 返回原
  region。Feature 只接受 area/compactness/convexity/anisometry/phi/
  ra/rb/inner_radius/outer_radius（其它 1301）。
- **boundary**：`inner = region \ erode(3×3 全结构元)`；
  `outer = dilate(3×3 全结构元) \ region`；
  `inner_filled = outerContourPixels(region)` 的 1 像素 run（孔不计，
  孔内孤岛单独取环）。三个模式在 900 组 fuzz 上逐 run 一致。
  2026-11-15 优化：输出直接写 `vector<Run>` 后以 `assumeNormalized`
  构造（跳过逐 run `addRun` 校验与末尾 `normalize()` 的整块排序），
  3 元素排序改为手写；inner 9.3 → 3.1 µs、outer 12.5 → 4.9 µs，
  **均快于 HALCON XL**（6.2 / 6.9 µs）。`inner_filled` 的点集不是按行
  有序的，改为 bbox 位图 + 整字跳零扫行后直接产 run，省掉 3400 点排序。
- **skeleton**：公开算子就是 `IPThinning(0x27DE500)`，直接复用
  `regionMorph::Thinning`；300 组 fuzz 逐 run 一致。2026-11-15 性能优化：
  候选改成 **int32 网格偏移**（HALCON `sub_1827DE540` 的候选缓冲 `v20`
  就是 int32 offset，邻域全用 `p[±1]/p[±w]`，省掉每次 `r*w+c`）、主判定
  用**分支树**（`CIPSkel.c LABEL_48` 原链，多数候选早退）、清理两趟用
  3^8 LUT（`thinCleanup1Pure/2Pure`）、初始候选用相邻行 run 区间求交、
  迭代缓冲复用、cells/输出整字跳零；520–585 → **357–372 µs/区域**
  （HALCON XL 272–274 µs，约 1.3×）。注意 `sub_1827DE540` 里的 AVX2
  只用于**网格初始化/常量填充**（`vpbroadcastb` + `vmovdqu`），
  判定循环本身是标量。
- **threshold**：整数类型先把 Min/Max **钳位 + 向零截断**成该类型整数
  （byte `[0.5,254.5]→[0,254]`、`[100.9,100.1]→[100,100]`），再检查
  Min<=Max，非法→3100；real 边界转 float32，NaN 边界→空；
  多通道只用 **ch0**；domain 可选。
  byte/int1 的**实现按 HALCON 反编译重写**（2026-11-15）：
  `IPBRLThresh`（RVA 0x2997F20）在 stride≥32 时走 AVX2
  `sub_1829C6C80`（内核 `sub_1829C79A0`）、stride≥16 走 SSE
  `sub_1829C2700`、否则标量 `sub_182999000`（4 张 256 项类表 +
  4 像素 nibble 的 32 分支 switch）。三者共同点：**单遍**扫描、
  掩码 → 位图 → 64 位 bsf 配对产 run，输出容量上界
  `ceil(width/2)*height`（`HXAllocRLNumLocal` 一次分配）。
  本库用 SSE2 `min/max/cmpeq` 出掩码 + 每行 64 位位图 + 64 位 bsf
  配对（跨字 carry），**不再用 `cv::inRange` + `Region::fromMask`**。
  其余类型（int2/uint2/int4/real）仍走 `inRange + fromMask`。
- **性能**：集合/fill/boundary/`get_region_contour` 已与 HALCON 同量级
  或更快；`threshold` 经过上述重写从 1.9× 降到 **1.0–1.4×**；`skeleton`
  从 1.9–2.1× 降到 **1.3×**（int32 偏移候选 + 分支树判定）。

### 4.8 区域轮廓 / 生成 / 裁剪（2026-11-15）

- **get_region_contour**：HRLToCont 的 crack 环像素链。每个 8 连通
  分量从**第一个 run 最右像素的左上角**向东走，区域保持在行进方向
  右侧；每条单位 crack 边记录右侧前景像素，连续去重。鞍点（两个对角
  前景）选“右侧像素不同于上一条边”的分支。单像素分量输出两个相同点；
  孔洞不计，孔内孤岛单独成链。
- **gen_contour_region_xld**：`center` 用像素链（x=col,y=row）；
  单像素退化为 `(col-0.5,row-0.5)`。`border`/`border_holes` 用
  `HCCFromCont` 方向码 + `HContourToBorder` 的 8×8 偏移表（RVA
  0x3C61120，运行时 dump 到 `contour_border_table.h`）；border_holes
  用 `fill_up(region)\region` 按 8 连通拆孔递归。`center_holes` 非法。
- **gen_region_points**：取整是 `(int)(v+0.5)`（C 截断，负数半值向
  +∞，如 -25.5→-25），**不是** gen_region_line/polygon 的
  round-half-away。
- **gen_region_line**：端点 round-half-away；同行一条 run；否则调用
  两次 `interpolSlots`（a8=0/1）合成每行 [cb,ce]（列主导时行宽可 2）。
- **gen_region_polygon**：逐边 HRLLine 后求并，**首尾不自动闭合**。
- **clip_region**：与 [Row1..Row2]×[Col1..Col2] 求交，端点反序→空。
  **clip_region_rel**：`row1+Top .. row2-Bottom`、
  `col1+Left .. col2-Right`（相对自身 bbox，负值扩张）。
- 验证：300 区域轮廓 18 238 点逐点一致；XLD center/border/
  border_holes 各 300/300；生成/裁剪 2110/2110 digest 一致。
- 性能（2026-11-15 优化）：`get_region_contour` 从 148–160 µs 降到
  21–26 µs/区域（vs HALCON XL 28–37 µs，**已反超**）。实现要点：
  1. 不再按 bbox 建位图，改为“每行 run 下标区间 + 4 邻域状态机”的 crack
     行走；每条边只需 A=(r,c) B=(r,c-1) C=(r-1,c) D=(r-1,c-1) 四个状态，
     east=A&&!C、south=B&&!A、west=D&&!B、north=C&&!D。
  2. 方向判定压成 64 项 LUT：`(上一方向 d, 4 邻域位)` 完全决定下一步；
     鞍点规则等价于“上一条边的右侧像素（E→B、S→D、W→C、N→A）不等于
     候选边的右侧像素（E→A、S→B、W→D、N→C）”，也只依赖 d。
  3. east/west **整段走**：只要“本行前景 && 相邻行背景”连续成立，该处
     唯一可走方向就是 east；west 只要求“D 前景 && B 背景”，所以还要被
     “本行左侧最近前景 + 1”夹住（漏这条会跨过本行的其它 run，已踩过）。
     每段一次产出全部点，南/北仍逐点（需要列方向游程）。
  4. 所有分量直接追加到同一个输出 vector，按 bbox 周长预分配；不再
     每分量一个临时 vector + `insert` 拷贝（1M 点级别省 2–3 ms）。
  5. 行内 run 多时 `pairBits`/span 查询用二分（一行几十个 run 的复杂形状）。
  基准集 300 个形状与 HALCON **逐点哈希 301/301 一致**
  （`bench_cont_probe` vs `bench_cont_vision`，行/列 FNV）。
- 尚未实现：`gen_region_polygon_filled`、`sort_region`、
  `rank_region`、`expand_region`、`interjacent`、`partition_rectangle`、
  `select_shape_std`。
- **已实现**（曾误记为未实现，别再重复做）：XLD `border`、`border_holes`、
  `gen_contour_region_xld` 三种模式全部已闭环。

---

## 5. 踩过的坑（按血泪程度排序）

1. **HALCON 探针必须 `SetSystem("clip_region","false")`**，
   否则负坐标区域会被裁到 0，所有 golden 都错。
2. **`select_shape_proto` 不是形状特征筛选**。第一版误以为是 64 特征
   的距离版，查文档后才发现只有 7 个关系特征。
3. **`union2` 不是逐元素配对**。先 union 全部 Region2 再逐个合并。
4. **`distance_contour` 的 float/double 精度陷阱**（见 §4.3）。
5. **`distance_dilate` 列距 off-by-one**：`cb - ce` 而不是 `cb - ce - 1`。
6. **contlength 的嵌套分量**：全局填孔会把孔内孤岛吞掉，必须按
   8 连通分量分别处理。
7. **`Run` 构造函数校验**是隐藏性能杀手（见 §4.6）。
8. **HALCON 空 region 探针**：`store_empty_region=true` 下对空 region
   调 `union2` 可能让 HALCON 内部崩溃（0xC0000409）；不要用 HALCON
   验证空 region 的 union2，库内语义按文档自行定义。
9. **HALCON 探针进程缺 DLL**：用 `cl` 编译后直接在 Git Bash 运行可能
   报 exit 127；用绝对路径 + 正确的 cwd，或 Python `subprocess` 看
   真实返回码。
10. **`.pdata` 的 size 不可信**（ICF 折叠）；用 `flow.py`/capstone/IDA
    重新界定函数边界。
11. **`halcon_xl` 是字符串**（`"true"/"false"`），不是整数；`HTuple::L()`
    取它会报错/崩溃。用 `S()`。
12. **HALCON `neighborhood` 是全局参数**（默认 8）。本库的
    `connection` 接受 connectivity 参数；`region_features` 的
    `contlength/connect_num` 固定按 8 连通实现，未建模全局参数。
13. **bench 用错输入文件**：`bench_vision_small.txt` 是输出日志不是
    形状文件；小区域集用 `sel_shapes.txt`。输入为空时 bench 会崩。
14. **`convex` / `gen_rectangle2` 的槽填充**：相邻边共享槽位时后写
    覆盖前写；照抄 HALCON 的 `dst.back() = slots.front()`。
15. **select_shape 与 select_shape_proto 的 Min/Max 语义不同**：
    前者整数特征 ceil/floor、NaN 通过、min>max 惰性报错；后者闭区间、
    NaN 不通过、无 min>max 检查。
16. **`get_region_contour` 是闭合链不是像素集合**：首点会在末尾重复，
    凹角处的像素也可能重复出现（例如 L 形 `(1,0)`、`(2,1)` 各两次）。
    做外轮廓像素集合/哈希比较前必须去重；孔洞不计，多分量按 8 连通
    分量分别走环后拼接。
17. **threshold 的整数边界是“截断”不是四舍五入**：byte `[100.9,100.1]`
    先变 `[100,100]` 所以合法且选中 100；`[-1,-1]` 先变 `[0,-1]` 所以
    报 3100。NaN 边界在整数类型上会落进 3100，在 real 上是空 region，
    不要统一处理。
18. **boundary 的 inner/outer 用 3×3 全结构元**，不是十字。用十字会把
    3×3 方块的角去掉（inner 只给 4 个像素），与 HALCON 差 4 个像素。
    `inner_filled` 是外轮廓点集（HRLToCont），不是 inner 的“填孔版”。
19. **fill_up/fill_up_shape 的背景分段第一段是外部背景**：fill_up 用
    `rect \ 外部` 填全部孔；fill_up_shape 无条件保留外部，只对后续孔
    做特征判断。Min>Max 时一个孔都不填，返回原 region（不报错）。
20. **三个生成算子的取整不同**：`gen_region_points` 是 `(int)(v+0.5)`
    （C 截断，负数半值向 +∞），`gen_region_line/polygon` 是
    round-half-away。混用会让 -0.5/-25.5 这类点差 1。
21. **`clip_region_rel` 的加减方向**：Top/Left 加到 bbox 起点，
    Bottom/Right 从 bbox 终点减；负值向外扩。写成“减 Top/加 Bottom”
    会让 474/600 组 golden 失败。
22. **轮廓链不是边界像素集合**：crack 环在凹角会产生重复像素
    （例如 L 形 `(2,1)` 两次），单像素分量输出两个相同点；XLD center
    的单像素又是 `(col-0.5,row-0.5)`。用集合/排序去重会破坏顺序与长度。

---

## 6. 已知差异与限制

1. **表示层**：本库 int32 / HALCON 标准版 int16。XL 语义是本项目的
   设计选择，不要为了跑分改成 int16。**2026-11-15 已用 `halconxl.dll`
   证伪旧结论**：XL（12 B int32 游程）与标准版速度基本相同，有些算子
   （`get_region_contour`）XL 反而更快（22.9 vs 31.5 µs）。所以剩余差距
   不是表示层造成的，见 §2.4。
2. **contlength** 仍比 HALCON 慢约 1.4–1.5×（逐分量 fill + 顶点扫描）。
3. **convexity** 约 1.8×、**roundness/dist_mean** 约 1.6×、
   **rect2_len1** 约 1.3×、**max_diameter** 约 1.2×、
   **select_shape** 小数据约 2.8×（绝对值 ~1 µs）。
4. **union1** 约 1.3–1.8×（每 region 的 Region 对象管理 + 归并缓冲）；
   归并内核微基准已与 HALCON 同级（0.30 ms vs 0.33 ms）。
5. **shape_trans**：
   - `inner_center` 在 L 形上与 HALCON 差 1 像素（HALCON 用
     `IPThinning(mode=0)`，本库用的是 `skeleton` 同款 Thinning）；
   - `ellipse` 栅格化：HALCON 走 XLD 采样，本库走解析二次方程，
     L 形面积 129 vs 121（几何参数一致）；
   - 半径 1.0、圆心 .5 的极小圆有 2×2 vs 2×1 的退化差异。
   均记录在 doc §6.2。
6. **空输入/空 region 的全局语义**（`no_object_result`、
   `empty_region_result`、`store_empty_region`）未完整建模；本库
   按各 API 注释返回空/抛异常。
7. **`max_connection`**（connection 的分量数上限）未实现。
8. **`distance_*` 遇到空 region/pattern** 抛 `std::invalid_argument`
   （对应 HALCON 3111）；covers/fits/overlaps 对空输入返回 0/false。
9. **新算子性能差距**（2026-11-15 最新）：`skeleton` 1.3×、`threshold`
   1.0–1.4×、`get_region_contour` 0.6–0.9×（已反超）；集合/fill_up/
   boundary 1–2×，`boundary inner/outer` 已反超。剩余 1.9× 量级的
   还有 `symm_difference`、`union1`、`convexity`。
10. **补集 region 只用于集合运算**：`bbox/width/height/contour/
    region_features` 等几何查询未针对无限补集建模；`area()/area_center`
   已按 HALCON 返回负面积。
11. **`threshold` 的图像类型**：支持 byte/int1/int2/uint2/int4/real
   （含 direction/cyclic 按 byte）；complex/vector_field/int8 抛异常。
   多通道只处理 ch0（与 HALCON 探针一致）。
12. **`boundary` 默认参数**：HALCON 20.11 的 `boundary` 需要一个
   BoundaryType 字符串；本库默认 `"inner"`。补集 region 返回空。
13. **`get_region_contour` 约 2.6×**（64–129 vs 23–25 µs/区域）：
   已从 bbox 位图改成 run 行索引 + 4 邻域状态机；后续可再按 HALCON
   的“逐行 run 起点/终点数组”重写，把 walking 也降成 O(run)。
14. **轮廓/生成未实现部分**：`gen_region_polygon_filled`、`sort_region`、
    `rank_region`、`expand_region`、`interjacent`、`partition_rectangle`、
    `select_shape_std`。

---

## 7. 资产地图

| 资产 | 路径 |
|---|---|
| 本库 | `D:\Repos\ThirdParty\shape_based_matching\vision` |
| HALCON 20.11 | `D:\Program Files\MVTec\HALCON-20.11-Steady` |
| HALCON XL | 同目录 `bin\x64-win64\halconxl.dll`、`halconcppxl.dll`、`lib\x64-win64\halconxl.lib`、`halconcppxl.lib` |
| halcon.dll / IDA | `rea\test2\halcon.dll`、`rea\_work\halcon.dll.i64` |
| 反编译树 | `rea\_work\halcon_decomp\final\source\hlib\` |
| 索引 | `rea\_work\halcon_decomp\final\index_lines.tsv`、`INDEX.md` |
| 快速查找 | `rea\_work\halcon_decomp\final\tools\lookup.sh` |
| 探针/基准 | `rea\_work\rt_probe\` |
| 技能说明 | `rea\.claude\skills\halcon-reverse-engineering\SKILL.md` |

常用探针：

- `ssp_probe.exe`：proto/connection/union/contlength golden 生成；
- `region_fuzz_probe.exe`：2000 区域随机 fuzz golden（CONT/COUT/DIST）；
- `region_ops2_probe.exe`：新算子 golden（300 区域 ×6926 组）；
- `region_contour_probe.exe`：轮廓/生成/裁剪 golden（300 区域 + 2110 组）；
- `border_table.exe` / `chain_probe.exe`：dump HContourToBorder 的 8×8
  偏移表与 HCCFromCont 方向码（border 模式）；
- `cont_gen_probe.exe`：轮廓/生成/裁剪语义小例（含 border/holes/填充）；
- `sem_probe.exe`：boundary/fill_up/阈值/补集语义探针；
- `cont_probe.exe`：contlength 轮廓与规则；
- `dist_probe.exe`：distance 精度（double vs float）；
- `merge_bench.exe`：归并内核 int32/int16 微基准；
- `lib_union_bench.exe`：库内 union1 vs 本地内核；
- `union_fast_probe.exe`：rect 快速路径；
- `xl_probe.exe`：标准版 `get_system('halcon_xl')`；
- `xl_probe_xl.exe`（`build_xl_probe.bat`）：XL 版同一探针，输出
  `halcon_xl=true`；
- `bench_vision.exe` / `bench_halcon.exe` / `bench_halconxl.exe`
  （`build_bench_halconxl.bat`）：性能对比，HALCON 列请以 XL 为准；
- `xl_func.py`：按导出名同时反汇编标准版/XL 的函数，对比游程步长与
  结构偏移（只需 `python xl_func.py HRLMergePacked 70`）；
- `bench_cont_probe.exe` / `bench_cont_vision.exe`：在 `bench_shapes.txt`
  上逐点比对 `get_region_contour`（点数 + 行/列 FNV）；
- `bench_detail.exe`（`build_bench_detail.bat`）：把 contour / connection /
  Thinning 分段计时，定位热点；
- `bench_threshold.exe`（`build_bench_threshold.bat`）：`inRange` 与
  `fromMask` 分段计时 + 20×20×11 组随机掩膜往返自检；
- `bench_hull2.exe`（`build_bench_hull2.bat`）：验证“凸包免排序”与
  x 主序结果逐顶点相同，并对比耗时；
- `agg_best.py` / `agg_xl.py` / `agg_final.py` / `agg_final2.py` /
  `agg_j.py`：基准结果汇总。

---

## 8. 后续工作清单（建议顺序）

### P0：收尾/稳态（2026-11-15 已完成）

1. [x] 重跑 `bench_vision`/`bench_halcon`，README §5 与 §2.3 已固定为
   “区间 + 测试条件”（300 区域/11.1M px、best-of-5 × 3 轮交替、
   `HALCON_SINGLE_THREAD=1` 口径）。本轮复核：135 条 PASS、ctest 3/3。
2. [x] `contlength` 随机形状 fuzz：`region_fuzz_probe.cpp` 生成 2000 个
   区域，`CONT` 2000/2000 与 HALCON `Contlength` 一致。
3. [x] `outerContourPixels`/`distanceContour` 随机 fuzz：同一 golden 里
   `COUT`（`get_region_contour` 去重像素集 count+FNV 哈希）2000/2000、
   `DIST`（double `sqrt(minSq)`）2021/2021 一致。
   数据：`tests/data/region_fuzz_golden.txt`。

### P1：性能

4. `inner_radius`：[x] 2026-11-15 已完成：`erodeSE`/`dilateSE` 改成
   三块预分配缓冲上原地行腐蚀/膨胀 + 行交/并（HALCON
   `HRLMinkowskiSub2` 同样是预分配 RL 后逐行原地求交）。
   620 → **495 µs**（XL 451，1.10×）。下一步若要再压，可看
   `HRLMinkowskiSub2` 的提前退出条件（我们目前是"某 SE 行结果为空即
   返回"，HALCON 按最宽行优先，顺序已一致）。
4b. 集合算子：[x] 2026-11-17 删除 `differenceRegionPlain` /
   `intersectRegionPlain` 末尾冗余的 `normalize()`（输出本就已归一化，
   等于每次多一次 sort + 整表拷贝）；`symmDifferenceRegion` 非补集路径改
   **单遍按行 XOR**（补集仍走 (A\B)∪(B\A)）。intersection 3.3 → 2.2、
   difference 4.1 → 2.6、symm_difference 10.2 → 6.2（XL 5.4，1.15×）。
   集合算子的 6926 组 golden + 60 对补集结合律仍全通过。
5. `contlength`：[x] 2026-11-17 已完成：每游程只保留 2 个状态翻转
   （cb→1、ce+1→0），两行翻转流归并后在翻转列做 2×2 顶点判定，
   段内按「列数 × (a≠b)」一次累加（原实现每行对 `std::sort` 4N 个事件
   再逐事件二分）。每行单游程时跳过 `filledRegion`（无孔）。
   33.7 → **14.7 µs**（XL 19.3，**0.76×**），300 形状逐值 0 差异、
   fuzz CONT 2000/2000。下一步若要再压：`filledRegion` 的间隙流化
   （目前仍对全 bbox 背景建并查集，8.9 µs 中约 8.6 属它）。
6. `union1`：[x] 2026-11-17 定位到剩余 1.8× 不是归并内核（`merge_bench`
  用同样锦标赛、预分配缓冲是 0.30 ms，与 HALCON 的 0.33 ms 持平），
  而是**每次重新分配 2×total×12 B** 的大块（300 区域 48 997 游程 =
  2×588 KB）反复触发缺页。改成 `thread_local` 乒乓缓冲按需增长并复用
  （>1M 游程时不缓存、退回临时分配），对应 HALCON `HXAllocRLNumTmp`
  的临时 RL 池。1.84 → **1.19 µs/区域**（XL 1.0，1.19×）。
  验证：882/36/7/3 组 golden + 随机形状仍逐 run 一致。
   注意：缓存只按“游程数”增长、不缩容，单线程长期驻留 ≤24 MB。
6. `convexity` / `roundness/dist` / `rect2_len1` / `max_diameter`：
   [x] `rect2_len1` / `max_diameter` 已通过“凸包免排序”降到 1.34× /
   1.22×；[x] 2026-11-17 `roundness/dist` 去掉 `hypot` + 按列区间累加
   → 10.4 µs（XL 12.9，**0.81×**）；[x] `convexity` 流式栅格化 +
   单 vector 凸包 → 7.1–7.3 µs（XL 5.6，**1.28×**）；[x] `genRectangle2`
   同款改造 → `rectangularity` 11.0–11.7 µs（XL 11.5，**1.01×**）。
   剩余主要是 `HConvexHull` 的 `(dy<<15)/dx` 整数除法与 `rect2` 的
   O(h²) 旋转卡壳（若要再压需改成增量卡壳，注意保持 tie-break 不变）。
   [x] 试过 `hull()` 改 reserve+push_back（省 2n 点零初始化）：
   反而更慢（6.4→6.9），已回退。 
7. `skeleton`：[x] 2026-11-15 最后一轮：候选缓冲改 **int32 网格偏移**
   （HALCON `sub_1827DE540` 的 `v20` 就是这个布局）、主判定改**分支树**
   （`CIPSkel.c LABEL_48` 原链，早退快于 3^8 LUT）、清理两趟保留 LUT。
   520–585 → **357–374 µs**（vs XL 277，约 **1.35×**）。
   已确认 `sub_1827DE540` 的 AVX2 只用于初始化常量填充，判定是标量；
   剩余差距主要在清理趟（~61 µs）与每候选 ~20 cycle 的标量判定。
   下一步可选：把主判定与清理合并成单遍扫描。
8. `threshold`：[x] 计数遍 SSE2 popcount；[x] 填充遍 16 字节位图 +
   `ctz` 产出 run（8.8 → 6.5–6.9 ms）。[x] 试过“融合直扫”（两遍读灰度）：
   同进程 A/B **7.05 vs 6.45 ms**，已回退。[x] 照 HALCON 反编译重写：
   `IPBRLThresh` 分派到 AVX2/SSE/标量三版，共同点是单遍“掩码→位图→
   64 位 bsf 配对”，输出按 `ceil(w/2)*h` 一次分配。
   [x] 2026-11-17 再按 AVX2 内核的**翻转位**结构重写 run 提取：
   `t = w ^ (w<<1)`、每 run 一次成对取位、`_tzcnt_u64`、行内裸指针写
   本地缓冲 + 整行 `insert`。6.1–7.0 → **3.66–3.72 ms**
   （HALCON XL 3.45–3.48，**1.06×**）。
   踩坑 1：`_BitScanForward64` 对 0 的索引是**未定义**；踩坑 2：新写法
   把“开启”延后到闭合时落盘，字首闭合路径必须显式落盘，否则会改写
   上一条 run 的 `ce`（65×1 用例暴露）。
   进一步优化空间：掩码换 AVX2 一次 32 像素（需 /arch:AVX2，本轮
   0.6 ms 掩码已只占 ~16%）。
9. `get_region_contour`：[x] 已完成三轮：bbox 位图 → run 行索引 +
   4 邻域状态机（160 → 64–129 µs）→ 本轮 64 项方向 LUT + east/west
   整段走 + 共享输出 vector（**21–26 µs，HALCON XL 24–37 µs，已反超**）。
   踩坑记录：west 整段走必须额外用“本行左侧最近前景 + 1”夹住（west 只
   要求 D 前景 && B 背景，不要求 A 前景）；试过“run 游标”缓存反而更慢
   （行内 run 只有 1–4 个时分支更贵），已回退。下一步可选：南/北也用
   列方向游程整段走（需要按列建 run 索引，收益待评估）。

### P2：功能

10. [x] `intersection` / `difference` / `symm_difference` / `complement` /
    `fill_up` / `fill_up_shape` / `boundary` / `skeleton` / `threshold`
    （2026-11-15 完成，见 §4.7 与 doc §11）。
11. [x] `get_region_contour` / `gen_contour_region_xld` 3 模式 /
    `gen_region_points` / `gen_region_line` / `gen_region_polygon` /
    `clip_region` / `clip_region_rel`（2026-11-15，见 §4.8 与 doc §12）。
11a. [x] `distance_transform`（3 metric × `Foreground`，int4 输出）
    2026-11-17：golden 2304+81 值全等、145 条 PASS；AVX2 两段式后
    4 MP 上 city-block 1.30×、chessboard 1.19×、octagonal 1.04×（§2.5）。
11b. [x] `edges_sub_pix`：已实现 `src/filter/edges_sub_pix.*`，8 个
    Filter 名称均可调用；STEP 12 点 sobel/shen/mshen 逐点、其余
    <5e-3 px，BLOB shen 逐点。剩余：plain `'sobel'` 的
    `IPEdgesSubPix + IPEdgesFacet` 精确路径（BLOB 20 链/68 点）。
11c. [x] `gen_contours_skeleton_xld` 公开算子：已搬到
    `src/region/contour_skeleton.*`，shapeMatch 改为调用
    `hv::genContoursSkeletonXld`；ops4 SKEL 逐点。
11d. [x] `estimate_noise` 的 `least_squares` / `mean`（mode 2/3）：
    `least_squares` 按 `sub_18111A257` 校准（纯噪声 0.1–0.9%）；
    `mean` P10 逐值、P25 2.6%、P50 7.5%（残差为内部 amp 的
    边界 prologue/合入舍入）。
12. 继续常用区域算子：`gen_region_polygon_filled`、`sort_region`、
    `rank_region`、`expand_region`、`interjacent`、`partition_rectangle`、
    `select_shape_std`；XLD `gen_polygons_xld`、`split_contours_xld`、
    `select_contours_xld`、`smooth_contours_xld`。
13. `max_connection`、`neighborhood=4` 对 `region_features` 的影响
    （目前固定 8）。
14. 空输入/空 region 的全局系统参数语义（可选）。

### P3：文档

15. 每次行为改动后同步更新：
    - `doc/halcon_region_features_shape_trans.md` 对应章节；
    - `doc/halcon_edges_noise_dist_skeleton_trans.md`（`edges_sub_pix` /
      `distance_transform` / `gen_contours_skeleton_xld` / `estimate_noise`）；
    - `README.md` 的算子表/测试/性能；
    - 本 `HANDOVER.md` 的“现状”和“后续”。

---

## 9. 交接检查清单

接手后先做：

- [x] `build.bat` 能构建，`vision_tests region` 输出 `REGION PASS all`
      （含 `region_fuzz.*`、`region_ops2.operators/threshold_errors`、
      `region_contour.*`、`distance_transform.*`）——2026-11-17 复核
      145 条 PASS
- [x] `ctest --test-dir build -C Release` 3/3
- [x] 跑一次 `bench_vision.exe bench_shapes.txt 3` 确认基准可运行
      （本轮 5 passes × 3 轮交替，结果见 §2.3）
- [ ] 读 `doc/halcon_region_features_shape_trans.md` §7.8/§9/§10/§11/§12
- [ ] 确认 `matching/` 没有被修改
- [ ] 任何新算子先写探针/golden，再写实现，最后跑全量回归

**提交/交付前**：

- [ ] `git diff` 只包含预期文件（本仓库可能不是 git repo，按实际检查）
- [ ] 删除临时日志/损坏的探针文件
- [ ] golden 数据与探针源码保持一致（重新生成后要 copy 到 `tests/data/`）
