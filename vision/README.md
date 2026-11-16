# vision — HALCON 20.11 算子复刻视觉库

工程分成两部分：

- **vision_core**：视觉库（静态库）。所有算子实现集中在库里，内部按
  HALCON 分类放在 `src/<分类>/`，但只编译成一个库目标。
- **vision_tests**：测试工程。只链接 `vision_core`，提供 `ps / dff /
  deriv / morph` 子命令，从磁盘读图片、输出结果。

所有工具都**不链接 HALCON**，只依赖 OpenCV 做图像 I/O。算法实现（位深、
结构元、边界、坐标约定）依据 HALCON 20.11 反编译与真实 HALCON 对照得到，
详细证据见各分类的 analysis 文档（见 §5）。

> **接手/继续开发先读 [`HANDOVER.md`](HANDOVER.md)**：包含快速上手、
> 当前完成度、性能现状、关键坑与后续工作清单。

---

## 1. 目录结构

```text
vision/
├── CMakeLists.txt             # 顶层：OpenCV/FFTW 检测，加入 src 与 tests
├── build.bat                  # VS2022 x64 + OpenCV 4.13，构建 vision_tests
├── run_examples.bat           # 每个分类跑一个示例（无需 HALCON）
├── README.md
├── src/                       # vision_core 静态库
│   ├── CMakeLists.txt         # add_library(vision_core STATIC ...)
│   ├── core/                  # 基础数据结构
│   │   ├── hv_types.h/.cpp    # Region / Image / XldCont / ImageTuple
│   ├── common/                # 公共 I/O
│   │   ├── vision_io.h
│   │   └── vision_io.cpp
│   ├── 3d_reconstruction/     # HALCON 分类：3D Reconstruction
│   │   ├── ps_core.h/.cpp     # photometric_stereo
│   │   └── dff_core.h/.cpp    # depth_from_focus / select_grayvalues_from_channels
│   ├── filter/                # HALCON 分类：Filters
│   │   └── deriv_core.h/.cpp  # derivate_gauss / derivate_vector_field
│   ├── morphology/            # HALCON 分类：Morphology
│   │   ├── regionMorphology.h/.cpp  # 8 个形态学算子 + thinning
│   │   ├── morph_core.h/.cpp        # 阈值/掩膜 → region，算子分发
│   │   └── region_bridge.h/.cpp     # hv::Region ↔ regionMorph 适配
│   └── region/                # HALCON 分类：Region
│       ├── region_primitives.h/.cpp # HRL* 原语 + gen_circle/rectangle/ellipse
│       ├── region_ops.h/.cpp        # connection/union1/union2/集合运算
│       ├── fill_up.h/.cpp           # fill_up / fill_up_shape
│       ├── boundary.h/.cpp          # boundary（inner/outer/inner_filled）
│       ├── contour.h/.cpp           # get_region_contour / gen_contour_region_xld
│       ├── skeleton.h/.cpp          # skeleton（IPThinning）
│       ├── threshold.h/.cpp         # threshold（IP*RLThresh）
│       ├── region_features.h/.cpp   # region_features 的 64 个特征
│       ├── select_shape.h/.cpp      # select_shape 特征筛选
│       ├── select_shape_proto.h/.cpp# select_shape_proto 的 7 个关系特征
│       └── shape_trans.h/.cpp       # shape_trans 的 9 种模式
├── tests/                     # vision_tests 测试工程
│   ├── CMakeLists.txt         # add_executable(vision_tests ...) + 链接 vision_core
│   ├── test_main.cpp          # 子命令分发
│   ├── test_cli.h
│   ├── ps_cli.cpp             # vision_tests ps
│   ├── dff_cli.cpp            # vision_tests dff
│   ├── deriv_cli.cpp          # vision_tests deriv
│   ├── morph_cli.cpp          # vision_tests morph
│   ├── region_test.cpp        # vision_tests region
│   ├── region_ops2_test.cpp   # 集合/fill_up/boundary/skeleton/threshold
│   ├── region_contour_test.cpp# 轮廓/生成/裁剪
│   └── data/
│       ├── region_features_golden.txt # HALCON 20.11 特征真值
│       ├── inner_circle_golden.txt    # HALCON 20.11 inner_circle 真值
│       ├── convex_golden.txt          # HALCON 20.11 shape_trans(convex) 真值
│       ├── rect2_golden.txt           # HALCON 20.11 gen_rectangle2 真值
│       ├── select_shape_golden.txt    # HALCON 20.11 select_shape 真值
│       ├── ssp_shapes.txt             # select_shape_proto/connection 输入形状
│       ├── ssp_golden.txt             # connection/union/proto/contlength 真值
│       ├── region_fuzz_golden.txt     # 2000 区域 fuzz：CONT/COUT/DIST 真值
│       ├── region_ops2_golden.txt     # 300 区域 × 6926 组新算子真值
│       └── region_contour_golden.txt  # 300 区域轮廓 + 生成/裁剪 golden
├── doc/
│   ├── hv_types.md            # Region / Image / XldCont / ImageTuple 使用说明
│   ├── halcon_basic_types.md  # HImage/HRegion/HXLDCont 内部结构反编译
│   ├── halcon_architecture.md # HALCON 整体分层/DB/HTuple/HHandle/算子分派
│   └── halcon_region_features_shape_trans.md
│                              # region_features / shape_trans 反编译
├── build/                     # CMake 生成（不提交）
└── out/                       # 示例输出（不提交）
```

分类名采用 HALCON 源码树目录名（反编译树
`rea/_work/halcon_decomp/final/source/hlib/<分类>/`），便于从算子名反查
反编译文件。分类只影响库内源码的组织，不改变“一个视觉库 + 一个测试工程”
的结构。

---

## 2. 分类与算子对照

| HALCON 分类 | vision_core 源码 | 复刻的 HALCON 算子 | 反编译依据 |
|---|---|---|---|
| 3D Reconstruction | `src/3d_reconstruction/ps_core.*` | `photometric_stereo` | `3d_reconstruction/CIPShapeFrom.c` |
| 3D Reconstruction | `src/3d_reconstruction/dff_core.*` | `depth_from_focus`、`select_grayvalues_from_channels` | `3d_reconstruction/CIPDFF.c` |
| Filters | `src/filter/deriv_core.*` | `derivate_gauss`、`derivate_vector_field` | `filter/CIPGauss.c` |
| Morphology | `src/morphology/regionMorphology.*` | `erosion_circle`、`dilation_circle`、`opening_circle`、`closing_circle`、`erosion_rectangle1`、`dilation_rectangle1`、`opening_rectangle1`、`closing_rectangle1`、`thinning`（`skeleton` 内部算法） | `morphology/CIPGolay.c`、`CIPMorpho.c`、`HRLOpenClose.c`、`HRLMinkowski.c`、`HRLEroDilRect.c`、`CIPSkel.c` |
| Region | `src/region/region_primitives.*`、`region_ops.*`、`fill_up.*`、`boundary.*`、`contour.*`、`skeleton.*`、`threshold.*`、`region_features.*`、`select_shape.*`、`select_shape_proto.*`、`shape_trans.*` | `region_features`（64 特征）、`select_shape`、`select_shape_proto`（7 个关系特征）、`connection`、`union1`、`union2`、`intersection`、`difference`、`symm_difference`、`complement`、`fill_up`、`fill_up_shape`、`boundary`、`get_region_contour`、`gen_contour_region_xld('center'/'border'/'border_holes')`、`gen_region_points/line/polygon`、`clip_region`、`clip_region_rel`、`skeleton`、`threshold`、`smallest_circle`、`inner_circle`、`smallest_rectangle2`、`inner_rectangle1`、`elliptic_axis`、`convex`、`shape_trans`、`gen_circle/gen_rectangle1/gen_rectangle2/gen_ellipse` | `region/CIPSelectReg.c`、`HRLClip.c`、`HRLConvex.c`、`CIPSet.c`、`CIPFillUp.c`、`HRLFillUp.c`、`CIPMorpho.c`、`HRLContour.c`、`HRLToCont.c`、`HRLSpire.c`、`HRLGen.c`、`CIPPolygon.c`、`CIPSkel.c`、`CIPThresh.c`、`HRLMorphShape.c`、`HRLDistance.c`、`HRLHull.c`、`HRLShape.c`、`CIPTransRegs.c` |

> 独立参考工程 `photometric_stereo/`、`depth_from_focus/` 保持原样，
> 本工程不修改它们。

---

## 3. 构建

依赖：

- Visual Studio 2022（MSVC v143，x64）
- CMake ≥ 3.16
- OpenCV 4.13（本机预编译 world 库，路径见 `build.bat`）
- FFTW3f（可选，仅 `photometric_stereo` 的 DCT/DFT 后端；默认开启，
  找不到时自动回退到 OpenCV DCT/DFT）

```bat
build.bat
```

等价的手工命令：

```bat
cmake -S . -B build -G "Visual Studio 17 2022" -A x64 ^
      -DOpenCV_DIR="D:/Repos/Projects/CVEX/ThirdParty/opencv/opencv-4.13.0/build"
cmake --build build --config Release --target vision_tests
```

生成物：

- `build\lib\Release\vision_core.lib`
- `build\bin\Release\vision_tests.exe`

用 VS 打开 `build/vision.sln`，解决方案里只有 `vision_core` 与
`vision_tests` 两个工程；`vision_tests` 依赖并链接 `vision_core`。
`build.bat` 会把 `opencv_world4130.dll`（以及找到时的 `fftw3f.dll`）
复制到 exe 旁边。

---

## 4. 测试 / 运行

统一入口：

```bat
vision_tests <command> [options]
```

| 子命令 | HALCON 分类 | 对应算子 |
|---|---|---|
| `ps` | 3D Reconstruction | `photometric_stereo` |
| `dff` | 3D Reconstruction | `depth_from_focus`、`select_grayvalues_from_channels` |
| `deriv` | Filters | `derivate_gauss`、`derivate_vector_field` |
| `morph` | Morphology | 8 个形态学算子 + `thinning` |
| `types` | 基础类型 | `hv::Region / Image / XldCont / ImageTuple` 自检 |
| `region` | Region | `region_features`（64 特征 ×37 区域全部 1e-6 内对拍）+ `select_shape`（38 区域 ×226 组参数）+ `inner_circle`（260 区域）+ `convex`（260 区域）+ `gen_rectangle2`（408 组参数）+ `select_shape_proto`（18 形状 ×7 pattern ×7 特征 = 882 值 / 210 组筛选）+ `connection`/`union1`/`union2`（36/7/3 组逐 run）+ `contlength`（18 形状）+ 2000 区域随机 fuzz（CONT/COUT/DIST）+ 300 区域 ×6926 组 `intersection`/`difference`/`symm_difference`/`complement`/`fill_up`/`fill_up_shape`/`boundary`/`skeleton`/`threshold` 真值 + 300 区域 `get_region_contour`/`gen_contour_region_xld('center'/'border'/'border_holes')` 逐点 + 2110 组生成/裁剪 golden + `shape_trans` 与各几何原语 |
| `selftest` | — | 等价于 `morph --selftest` |

`run_examples.bat` 会依次跑四个分类的示例（使用本机 HALCON 20.11 示例图，
**不需要 HALCON 运行库**），输出在 `vision/out/`。

### 4.1 photometric_stereo（3D Reconstruction）

```bat
build\bin\Release\vision_tests.exe ps ^
  --images img1.png img2.png img3.png img4.png ^
  --slants 41.4 42.6 41.7 40.9 --tilts 6.1 95.0 -176.1 -86.8 ^
  --result all --method poisson --preview --out out\blister --prefix blister
```

- `--result`：`all` / `height_field` / `gradient` / `normalized_gradient` / `albedo`
- `--method`：`poisson` / `fft_cyclic` / `rft_cyclic` / `fft_mirrored` / `rft_mirrored`
- 输出：`*_height.bin`、`*_grad0.bin`（Row）、`*_grad1.bin`（Col）、`*_albedo.bin`

### 4.2 depth_from_focus（3D Reconstruction）

```bat
build\bin\Release\vision_tests.exe dff ^
  --images focus_01.png ... focus_10.png ^
  --filter highpass --selection next_maximum ^
  --depth-out out\focus_depth.bin --conf-out out\focus_conf.bin ^
  --depth-png out\focus_depth.png --conf-png out\focus_conf.png
```

- 输入必须是 byte 单通道，按聚焦层顺序传入
- `--filter highpass|bandpass|highpass_compass [W H]`
- `--interp` 输出浮点层坐标；`--index-file idx.raw` 只做
  `select_grayvalues_from_channels`

### 4.3 derivate_gauss / derivate_vector_field（Filters）

```bat
rem derivate_gauss
build\bin\Release\vision_tests.exe deriv dg --image in.png --sigma 1.5 ^
  --component gradient --out out\gradient.psr1

rem derivate_vector_field（从 PSR1 分量图或有符号合成场）
build\bin\Release\vision_tests.exe deriv dvf --row-bin row.psr1 --col-bin col.psr1 ^
  --sigma 2.0 --component mean_curvature --out out\mean_curv.psr1
```

`dg` 的 component：`none/x/y/xx/xy/yy/xxx/.../gradient/laplace/det/
eigenvalue1/mean_curvature/gauss_curvature/...`；
`dvf` 的 component：`curl/divergence/mean_curvature/gauss_curvature`。

### 4.4 morphology（Morphology）

```bat
rem 自检：不需要输入图片，用手算真值验证结构元与边界语义
build\bin\Release\vision_tests.exe morph --selftest

rem 图像 → 阈值 → 形态学 → 掩膜/游程输出
build\bin\Release\vision_tests.exe morph --image in.png --threshold 0 80 ^
  --op closing_circle --radius 3.5 ^
  --out-mask out\closing.png --out-runs out\closing.txt --out-raw out\closing.psr1

rem 矩形结构元
build\bin\Release\vision_tests.exe morph --image in.png --threshold 100 255 ^
  --op erosion_rectangle1 --width 5 --height 3 --out-mask out\erosion.png

rem 二值掩膜直接输入
build\bin\Release\vision_tests.exe morph --mask mask.png --op thinning --out-mask out\skel.png
```

- `--threshold LOW HIGH` 与 HALCON `threshold` 一致：`LOW <= gray <= HIGH`
  （含两端）；`--invert` 取补。
- 默认 `clip_region=false`（与 HALCON 默认一致），region 可以超出图像
  边界；需要裁剪时加 `--clip`（按图像尺寸）或 `--clip-size W H`。
- 输出画布自动扩展为「图像范围 ∪ region 包围盒」，并通过
  `CANVAS origin=(row,col)` 报告偏移，保证边界外的像素不丢失。
- `--out-runs` 输出 `row cb ce` 文本（闭区间），可直接与 HALCON 的
  `get_region_runs` 逐行对比。

### 4.5 CTest

```bat
ctest --test-dir build -C Release
```

当前注册了 `morphology_selftest`（`vision_tests morph --selftest`）、
`core_types_selftest`（`vision_tests types`）、`region_selftest`
（`vision_tests region`，含 region_features、select_shape、
select_shape_proto、connection/union1/union2、contlength、inner_circle、
convex 与 gen_rectangle2 的 HALCON golden 对拍）。

---

## 5. 数值约定与验证依据

本工程严格保持 HALCON 的数值行为，不做“更精确”的替换：

- `photometric_stereo`：光照矩阵、SVD 伪逆、`albedo=||x||`、
  `Row=+x1/x2`、`Col=-x0/x2`、`|x2|/||x|| ≤ cos75°` 置零；五种高度积分。
  见 `3d_reconstruction/CIPShapeFrom.photometric_stereo.analysis.md`。
- `depth_from_focus`：highpass 为未归一化 Laplacian 绝对值，
  bandpass 为 `(|gx|+|gy|)/2`，3×3 滤波用 `BORDER_REFLECT_101`；
  `select_grayvalues_from_channels` 对越界索引截断到最后一层。
  见 `3d_reconstruction/CIPDFF.depth_from_focus.analysis.md`、
  `CIPDFF.select_grayvalues_from_channels.analysis.md`。
- `derivate_gauss` / `derivate_vector_field`：像素积分高斯导数核
  `g[n]=Phi((n+0.5)/σ)-Phi((n-0.5)/σ)`，最外侧 tap 吸收尾巴，
  double 累加、float 输出。
  见 `filter/derivate_gauss_derivate_vector_field.analysis.md`。
- 形态学：圆结构元按 `k=floor(2R)` 栅格化（k 偶数圆心在两像素之间，
  k=3 为 5 像素十字）；`erosion_circle` 用反射结构元（Minkowski
  subtraction），矩形与开闭内部腐蚀用 B 本身；开闭中间结果不裁剪。
  见 `morphology/region_morphology.analysis.md`、
  `region_morphology_vs_opencv_rl.md`。
- Region：`region_features` 的 64 个特征、`shape_trans` 的 9 种模式都按
  反编译逐行复刻。`inner_circle` 是整数直径二分 + 数字圆盘 Minkowski
  减法（不是连续距离场），260 个区域的 `(row,column,radius)` 与
  HALCON 20.11 逐值一致；`convex` 用 HConvexHull + HRLInterpol 槽填充，
  260 个区域逐 run 一致；`gen_rectangle2` 用角度归一 + 四角
  round-half-away + HRLInterpol 槽填充，408 组参数逐 run 一致。
  `region_features` 的 2368/2368 个值全部在 1e-6 内（含 convexity/
  rectangularity）；`select_shape` 的 226 组筛选（38 个区域，含空
  region、别名、and/or、整数特征 ceil/floor 与惰性 min>max）与 HALCON
  逐下标一致。`select_shape_proto` 的 7 个关系特征（covers/fits/
  overlaps_abs/overlaps_rel/distance_center/distance_contour/
  distance_dilate）在 18 个形状 ×7 个 pattern 上与 HALCON 的 882 个值
  和 210 组筛选逐值/逐下标一致；`connection`（4/8 连通）36 组、
   `union1` 7 组、`union2` 3 组逐 run 一致；随机 fuzz 的 2000 个区域
  （矩形并集/椭圆/噪声/8 连通游走/棋盘/斜台阶/环中岛/线段/缺口条带，
  含负坐标与 ±1200 大坐标）`contlength` CONT 2000/2000、外轮廓像素集
  COUT 2000/2000、`distance_contour` DIST 2021/2021 全部一致。见
  `doc/halcon_region_features_shape_trans.md` §7.8–§10。
  性能（本机 300 个大区域 / 11.1M 像素、Release x64、best-of-5 × 3 轮
  VISION/HALCON 交替；HALCON 20.11 标准版，`HALCON_SINGLE_THREAD=1`
  口径；机器负载会让单次结果波动 2–4×。完整表格见
  `HANDOVER.md` §2.3）：64 特征一次扫描约 0.32 s（HALCON 3.2 s，约 10×
  更快），小区域约 24.8 µs/区域（HALCON 31.4）；roundness/dist、连通拓扑、
  circularity、orientation 已改为 run 级/端点算法，`regionFeatures` 在
  一次调用内复用原语结果。`contlength` 已改为“按 8 连通分量分别填孔 +
  网格顶点计数”的 O(runs) 算法（与 HRLToCont/HContLength 逐值一致，
  含孔内孤岛），从 73 ms 降到约 9.5 ms（HALCON 6.4 ms）。集合算子
  （300 区域）：connection 3.2 µs/区域（HALCON 2.0）、union1 1.9
  （HALCON 1.0）、union2 2.9（HALCON 5.3，**本库更快**）；差距主要来自
  HALCON 标准版用 6 字节 int16 游程，而本库按 HALCON XL 语义用 12 字节
  int32 游程（见 doc §10.4）。
  select_shape_proto 的 covers/fits 与 HALCON 同量级（67.9/44.6 µs vs
  49.6/39.9 µs），distance_dilate 用游程 Chebyshev 距离代替迭代膨胀
  （17.5 µs vs 11.5 µs）。
  新增算子（同一 300 区域基准）：intersection 3.3 µs/区域（HALCON 2.6）、
  difference 4.1（HALCON 2.8）、symm_difference 10.2（HALCON 5.2）、
  fill_up 8.8（HALCON 8.3，持平）、fill_up_shape(area) 9.5（HALCON 11.4，
  更快）、boundary inner 3.1（HALCON 6.2，**更快**）、outer 4.9（6.9，
  **更快**）、
  inner_filled 112（99.5）、skeleton 357–372（272–274，本轮 int32 偏移候选 +
  分支树判定）、inner_radius 497（445，本轮腐蚀缓冲复用）、
  get_region_contour 21–26（HALCON XL 24–37，**更快**）、
  threshold 4 MP 6.1–7.0 ms
  （HALCON XL 4.1–6.7 ms，约 1.0–1.4×；按 `IPBRLThresh` 反编译改成
  “SSE 掩码 + 每行位图 + 64 位 bsf 配对”，同进程比旧路径快 25%）。
- `fill_up` / `fill_up_shape` / `boundary` / `skeleton` / `threshold` /
  `intersection` / `difference` / `symm_difference` / `complement`：
  300 区域 ×6926 组 HALCON 20.11 golden 全部一致
  （`tests/data/region_ops2_golden.txt`）。语义要点：`fill_up_shape`
  只接受 area/compactness/convexity/anisometry/phi/ra/rb/
  inner_radius/outer_radius，且 Min>Max 时返回原 region；`boundary`
  的 inner/outer 用 3×3 全结构元，inner_filled 取每个 8 连通分量的
  外轮廓；`threshold` 对整数图像先把 Min/Max 钳位并**向零截断**
  （byte[0.5,254.5]→[0,254]、[100.9,100.1]→[100,100]），real 用
  float 边界，多通道只看第 0 通道；集合运算的第二个输入是元组时
  先整体求并，`complement` 用 RL 头部补集标志参与 ~A∩B、~A\B 等分派。
- `get_region_contour` / `gen_contour_region_xld('center'/'border'/'border_holes')` /
  `gen_region_points/line/polygon` / `clip_region` / `clip_region_rel`：
  300 区域轮廓**逐点**一致（18 238 个轮廓点；center/border/border_holes
  各 300/300），2110 组生成/裁剪 golden
  全等（`tests/data/region_contour_golden.txt`）。要点：轮廓链沿
  8 连通分量外边界 crack 环顺时针、右侧前景像素去重；单像素退化链为
  两个相同点；XLD center 单像素为 `(col-0.5,row-0.5)`，border/border_holes 用 HCCFromCont 方向码 + HContourToBorder 偏移表；
  `gen_region_points` 取整是 `(int)(v+0.5)`（负数半值向 +∞），
  而 line/polygon 是 round-half-away；`clip_region_rel` 的 Top/Left
  加到 bbox 起点、Bottom/Right 从终点减。性能：clip_region
  3.2 µs/区域（HALCON 2.4）；get_region_contour **21–26 µs vs
  HALCON XL 28–37（已反超）**——64 项方向 LUT + east/west 整段走 +
  全分量共享输出 vector 并按 bbox 周长预分配；基准集 300 个
  形状与 HALCON 逐点哈希 301/301 全等。

每个结论在分析文档中都标注了证据等级（反编译 / 运行时探针 /
公开算子 Oracle / 回归 A/B）。新增算子时请沿用同一流程，不要凭经验
设默认值。

---

## 6. 输出格式

| 扩展名 | 格式 |
|---|---|
| `.psr1` / `.bin` | `"PSR1"` + `int32 W,H,C` + `float32` 数据（行优先，通道交错） |
| `.png` | 8 位预览；浮点图按 1%–99% 分位拉伸 |
| `.txt`（`--out-runs`） | 每行 `row cb ce`，region 游程闭区间 |

PSR1 与 `tools/halcon_ref`、参考工程的输出一致，可直接用脚本逐像素比较。

---

## 7. 扩展新算子

1. 先在反编译树 `rea/_work/halcon_decomp/final/source/hlib/<分类>/`
   定位实现，写 analysis 文档（RVA、数据结构、公式、验证方法）；
2. 在 `src/<分类>/` 增加 core 实现，并在 `src/CMakeLists.txt` 的
   `vision_core` 源文件列表里注册；
3. 在 `tests/` 增加命令行入口（在 `test_cli.h` 声明、`test_main.cpp`
   分发），复用 `vision_io.h` 的读图 / PSR1 输出；
4. 在 `run_examples.bat` 加示例，必要时在 CTest 注册自检；
5. 数值结果必须能与 HALCON 逐像素/逐点对拍，或在已知误差内。

---

## 8. 许可提示

- `photometric_stereo` 可选用 FFTW3f（GPL）。如需避免 GPL，
  配置时加 `-DVISION_USE_FFTW=OFF`，回退到 OpenCV 的 DCT/DFT
  （精度相同，Poisson 高度积分约慢 2 倍）。
