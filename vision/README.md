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

## 0. 工具（2026-12-06 新增）

| 工具 | 用途 | 文档 |
|---|---|---|
| `vision_gui` | 算子测试界面：读图 → 选算子/参数 → 运行 → Region/XLD 叠加 → 导出 | [doc/GUI.md](doc/GUI.md) |
| `vision_ops` | 无界面算子运行器（94 个算子；`list` / `run` / `script` / `selftest`） | [doc/GUI.md](doc/GUI.md) §4 |
| `vision_compare` | 本实现 vs HALCON 20.11 的速度/精度对照器（可选链接 HALCON） | [doc/COMPARE_REPORT.md](doc/COMPARE_REPORT.md) |

```bat
cmake --build build --config Release
build\bin\Release\vision_gui.exe --open out\blister\blister_albedo.png
build\bin\Release\vision_ops.exe --help
build\bin\Release\vision_compare.exe --input out\blister\blister_albedo.png
```

任务计划与实测结论见 [doc/PLAN_2026-12-06.md](doc/PLAN_2026-12-06.md)、
[doc/COMPARE_REPORT.md](doc/COMPARE_REPORT.md)。对照器已把逐值闭环的
算子子集接入 ctest（`halcon_compare_exact`，`--fail-on-diff`），精度回归
会直接让测试失败；`--json` 可输出机器可读结果。

> **总览请先读 [doc/FINAL_REPORT.md](doc/FINAL_REPORT.md)**：19 个算子的
> 覆盖矩阵、精度分级、速度比值、8 项已落地优化的前后对比，以及未闭环项的
> 根因与已排除假设（5 分钟能读完）。逐轮的完整证据链在
> [doc/todo.md](doc/todo.md) §G.30–§G.40。

---

## 1. 目录结构

```text
vision/
├── CMakeLists.txt             # 顶层：OpenCV/FFTW/MFC 检测，加入 src/tests/MatchTool
├── build.bat                  # VS2022 x64 + OpenCV 4.13，构建 vision_tests
├── build_matching.bat         # 只构建匹配族（vision_matching + 三个对照程序）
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
│   ├── region/                # HALCON 分类：Region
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
│   ├── metrology/             # HALCON 分类：2D Metrology
│   │   └── metrology.h/.cpp   # metrology model + measure regions + RANSAC 拟合
│   └── matching/              # HALCON 分类：Matching（vision_matching 库）
│       ├── CMakeLists.txt     # add_library(vision_matching STATIC ...)
│       ├── templateMask.h/.cpp      # 模板 domain 的 RLE
│       ├── shapeMatch.h/.cpp        # create/find_shape_model（含 scale/aniso）
│       ├── nccMatch.h/.cpp          # create/find_ncc_model
│       └── planarDeformMatch.h/.cpp # create/find_planar_(un)calib_deformable_model
├── MatchTool/                 # 只接线：GUI 源码在仓库根目录 MatchTool/
│   └── CMakeLists.txt         # vision_legacy（旧引擎）+ match_tool（MFC 界面）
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
│   ├── matching/              # 匹配族的独立对照程序（原 matching/ 的三个）
│   │   ├── CMakeLists.txt
│   │   ├── matchTest.cpp      # matchTest --selftest / <tpl> <img>
│   │   ├── planarDeformTest.cpp
│   │   ├── morphTest.cpp      # morphTest --selftest
│   │   ├── make_scale_test_images.py
│   │   └── make_scale_rot_test_images.py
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
│       └── ops4_golden.txt            # edges_sub_pix / distance_transform /
│                                       # gen_contours_skeleton_xld / estimate_noise
│                                       # 的 HALCON 20.11 XL golden（§8）
├── doc/
│   ├── hv_types.md            # Region / Image / XldCont / ImageTuple 使用说明
│   ├── halcon_basic_types.md  # HImage/HRegion/HXLDCont 内部结构反编译
│   ├── halcon_architecture.md # HALCON 整体分层/DB/HTuple/HHandle/算子分派
│   ├── halcon_region_features_shape_trans.md
│   │                          # region_features / shape_trans 反编译
│   ├── halcon_edges_noise_dist_skeleton_trans.md
│   │                          # edges_sub_pix / distance_transform /
│   │                          # gen_contours_skeleton_xld / estimate_noise 反编译
│   ├── halcon_filters_golden.md
│   │                          # binomial_filter / gauss_filter / smooth_image /
│   │                          # dyn_threshold 的探针与 golden
│   └── matching/              # 匹配族文档（自 matching/ 整理过来）
│       ├── README.md          # 匹配族总览
│       ├── HANDOVER.md        # 匹配族交接
│       ├── SHAPEMATCH_ALGORITHM.md
│       ├── NCCMATCH_ALGORITHM.md
│       ├── HALCON_VS_OURS.md
│       ├── HALCON_GAP_AND_SPEEDUP.md
│       ├── HALCON_CANDIDATES_NMS.md
│       └── todo.md
├── build/                     # CMake 生成（不提交）
└── out/                       # 示例输出（不提交）
```

`src/matching/` 是匹配族的**唯一源码位置**（2026-11-17 起，仓库根目录的
`matching/` 已删除）；`src/matching/CMakeLists.txt`、`tests/matching/CMakeLists.txt`
是接线文件。匹配族单独编成 `vision_matching` 静态库（依赖 OpenMP/AVX2，并
PUBLIC 链接 `vision_core` 以复用 `regionMorphology` 的 IPThinning 复刻）。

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
| Filters | `src/filter/deriv_core.*`、`binomial_filter.*`、`gauss_filter.*`、`smooth_image.*`、`edges_sub_pix.*`、`lines_gauss.*`、`zoom_image.*`、`mean_image.*`、`gray_skeleton.*`、`image_ops.*`、`image_filters2.*` | `derivate_gauss`、`derivate_vector_field`、`binomial_filter`（正方形掩膜，byte）、`gauss_filter`（Size 3/5/7/9/11，byte）、`smooth_image`（gauss/deriche1/deriche2；deriche2 边界 2px 内近似）、`edges_sub_pix`（8 个 Filter 名；BLOB sobel 链分组未闭环）、`lines_gauss`（脊线+方向/响应/宽度属性；模型表修正未闭环）、`zoom_image_factor`（nearest/bilinear/constant；二进制比例逐像素）、`mean_image`（镜像边界、byte 四舍五入）、`gray_skeleton`（byte/uint2 灰度细化，一次局部判定 + 8 项连通性表）、`convert_image_type`（byte/int1/int2/uint2/int4/real；饱和 + round-half-away）、`crop_rectangle1`、`min_max_gray`（Percent 两端裁剪）、`gray_histo`（byte 256/uint2 65536 档）、`median_image`、`laplace`（n_4/n_8）、`diff_of_gauss`（幅度近似）、`edges_image`（幅值/方向近似）、`points_foerstner`（简化） | `filter/CIPGauss.c`、`CIPBinomial.c`、`IPSmooth.c`、`CIPEdgeSub.c`、`CIPLinesGauss.c`、`IPZoom.c`、`CIPGreySkel.c`、`CIPConversion.c`、`CIPThresholding.c` |
| Morphology | `src/morphology/regionMorphology.*`、`gray_morphology.*` | `erosion_circle`、`dilation_circle`、`opening_circle`、`closing_circle`、`erosion_rectangle1`、`dilation_rectangle1`、`opening_rectangle1`、`closing_rectangle1`、`thinning`（`skeleton` 内部算法）、`gray_erosion/dilation/opening/closing`（任意 SE 图像）、`gray_erosion_rect/gray_opening_rect` | `morphology/CIPGolay.c`、`CIPMorpho.c`、`HRLOpenClose.c`、`HRLMinkowski.c`、`HRLEroDilRect.c`、`CIPSkel.c`、`CIPGreyMorph.c` |
| Region | `src/region/region_primitives.*`、`region_ops.*`、`fill_up.*`、`boundary.*`、`contour.*`、`contour_skeleton.*`、`skeleton.*`、`skeleton_ops.*`、`fit_xld.*`、`region_morph_ops.*`、`threshold_ops2.*`、`threshold.*`、`binary_threshold.*`、`domain_ops.*`、`threshold_sub_pix.*`、`local_extrema.*`、`distance_transform.*`、`dyn_threshold.*`、`region_features.*`、`select_shape.*`、`select_shape_proto.*`、`shape_trans.*` | `region_features`（64 特征）、`select_shape`、`select_shape_proto`（7 个关系特征）、`connection`、`union1`、`union2`、`intersection`、`difference`、`symm_difference`、`complement`、`fill_up`、`fill_up_shape`、`boundary`、`get_region_contour`、`gen_contour_region_xld('center'/'border'/'border_holes')`、`gen_contours_skeleton_xld`、`junctions_skeleton`、`split_skeleton_lines`、`split_skeleton_region`、`fit_line_contour_xld`、`fit_circle_contour_xld`、`fit_ellipse_contour_xld`、`fit_rectangle2_contour_xld`、`area_center_xld`、`length_xld`、`orientation_xld`、`smallest_rectangle2_xld`、`select_shape_xld`、`erosion1`、`dilation1`、`opening`、`closing`、`hit_or_miss`、`fast_threshold`、`hysteresis_threshold`、`auto_threshold`、`threshold_sub_pix`、`local_max_sub_pix`/`local_min_sub_pix`、`gen_region_points/line/polygon/polygon_filled`、`region_to_bin`、`clip_region`、`clip_region_rel`、`crop_domain`、`reduce_domain`、`skeleton`、`threshold`、`binary_threshold`（max_separability/smooth_histo）、`distance_transform`（city-block/chessboard/octagonal，输出 int4）、`dyn_threshold`（light/dark/equal/not_equal）、`smallest_circle`、`inner_circle`、`smallest_rectangle1/2`、`inner_rectangle1`、`elliptic_axis`、`convex`、`shape_trans`、`gen_circle/gen_rectangle1/gen_rectangle2/gen_ellipse` | `region/CIPSelectReg.c`、`HRLClip.c`、`HRLConvex.c`、`CIPSet.c`、`CIPFillUp.c`、`HRLFillUp.c`、`CIPMorpho.c`、`HRLContour.c`、`HRLToCont.c`、`HRLSpire.c`、`HRLGen.c`、`CIPPolygon.c`、`CIPSkel.c`、`CIPLabel.c`、`CIPThresh.c`、`CIPDistTrans.c`、`CIPZCSubPix.c`、`CIPLocMax.c`、`HRLMorphShape.c`、`HRLDistance.c`、`HRLHull.c`、`HRLShape.c`、`CIPTransRegs.c` |
| Matching | `src/matching/templateMask.*`、`shapeMatch.*`、`nccMatch.*`、`planarDeformMatch.*`（`vision_matching` 库） | `create_shape_model`/`find_shape_model`（含 `*_shape_model` 的 scale/aniso 变体）、`create_ncc_model`/`find_ncc_model`、`create_planar_(un)calib_deformable_model`/`find_planar_(un)calib_deformable_model` | 算法文档见 `doc/matching/`；核心链：`filter/CIPEdgeSub.c`（边缘提取）、`region/CIPSkel.c`（IPThinning）、`matching/CIPMatch*.c` |
| 2D Metrology | `src/metrology/metrology.*` | `create_metrology_model`、`set_metrology_model_image_size`、`add_metrology_object_{circle,ellipse,line,rectangle2}_measure`、`add_metrology_object_generic`、`apply_metrology_model`、`get_metrology_object_result`、`get_metrology_object_result_contour`；1D 测量 `gen_measure_rectangle2`、`measure_pos`、`measure_pairs`、`close_measure`、`set_fuzzy_measure*`、`reset_fuzzy_measure`、`fuzzy_measure_pos/pairs/pairing`；测量区域/1D 边缘/鲁棒拟合见 [doc/METROLOGY.md](doc/METROLOGY.md) | `2d_metrology/IPMetrology.c`、`1d_measuring/CIPMeasure.c`（算法框架；数值用 HALCON 探针对拍） |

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
- `build\lib\Release\vision_matching.lib`（匹配族，链接 `vision_core`）
- `build\bin\Release\vision_tests.exe`
- `build\bin\Release\matchTest.exe` / `planarDeformTest.exe` / `morphTest.exe`

用 VS 打开 `build/vision.sln`，解决方案里有 `vision_core`、`vision_matching`、
`vision_tests` 与 `tests/matching` 下的三个对照程序；`vision_tests` 只链接
`vision_core`（不拖入匹配库），三个匹配程序链接 `vision_matching`。
`build.bat` 会把 `opencv_world4130.dll`（以及找到时的 `fftw3f.dll`）
复制到 exe 旁边（新目标也走同一个 `vision_copy_runtime_dlls`）。

只构建匹配族：

```bat
cmake --build build --config Release --target vision_matching
cmake --build build --config Release --target matchTest planarDeformTest morphTest
```

### 3.1 MatchTool（MFC 界面，从 vision 构建）

`match_tool` 是仓库根目录 `MatchTool/` 的 MFC 对话框界面，也在 vision 的
CMake 里编（源码不复制，只在 `MatchTool/CMakeLists.txt` 里接线）：

```bat
rem vision\build_matchtool.bat：自动挑装了 MFC 的工具集，
rem 然后 cmake -S vision -B vision\build-mfc --target match_tool
D:\Repos\ThirdParty\shape_based_matching\vision\build_matchtool.bat
```

- 生成物 `vision\build-mfc\bin\Release\match_tool.exe`（连同
  `opencv_world4130.dll` / `fftw3f.dll` / `mfc140*.dll` 一起拷好）；
- 界面里的匹配族来自 `vision/src/matching/`（`vision_matching`），
  `MatchToolDlg.h` 的 include 已指向这一份；旧引擎（`shape_model*` /
  `line2Dup` / `ncc/*`）由 `vision_legacy` 从仓库根目录源码编出，只给 GUI 用；
- 需要 MFC 组件。本机 VS2022 Community 没有 atlmfc，VS18
  （`Visual Studio 18 2026` 生成器 + VS 自带的 CMake 4.2）有，脚本会自动选；
  用默认的 `build.bat`（VS2022）配置时只会打印「跳过 match_tool」，不影响
  `vision_core` / `vision_tests`。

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
| `region` | Region | `region_features`（64 特征 ×37 区域全部 1e-6 内对拍）+ `select_shape`（38 区域 ×226 组参数）+ `inner_circle`（260 区域）+ `convex`（260 区域）+ `gen_rectangle2`（408 组参数）+ `select_shape_proto`（18 形状 ×7 pattern ×7 特征 = 882 值 / 210 组筛选）+ `connection`/`union1`/`union2`（36/7/3 组逐 run）+ `contlength`（18 形状）+ 2000 区域随机 fuzz（CONT/COUT/DIST）+ 300 区域 ×6926 组 `intersection`/`difference`/`symm_difference`/`complement`/`fill_up`/`fill_up_shape`/`boundary`/`skeleton`/`threshold` 真值 + 300 区域 `get_region_contour`/`gen_contour_region_xld('center'/'border'/'border_holes')` 逐点 + 2110 组生成/裁剪 golden + `distance_transform`（3 metric × 2 `Foreground`，24×16 区域 2304 个值 + 9×9 单种子表）+ `shape_trans` 与各几何原语 + `gray_skeleton`（HALCON 探针逐像素）+ `junctions_skeleton`（plus/T/L/X/直线/单点）+ `split_skeleton_lines`/`split_skeleton_region`（直线/L/大阈值）+ `fit_line/circle/ellipse/rectangle2_contour_xld`（HALCON 探针 golden）+ `convert_image_type`/`crop_rectangle1`/`min_max_gray`/`gray_histo`/`region_to_bin`（HALCON 探针 golden）+ `xldFeatureTest`（XLD 特征）+ `morphThresholdTest`（形态/阈值）+ `filterOps2Test`（中值/拉普拉斯/DoG/edges_image/Foerstner） |
| `selftest` | — | 等价于 `morph --selftest` |
| `simple` | 全部 | 25 个“简单算子”批次：zoom/crop/reduce、mean_image、灰度形态学、binary_threshold、gen_*、圆形态学、smallest_*、area_center；55 项 HALCON golden 检查（`tests/data/simple_ops_golden.txt`） |
| `metrology` | 2D Metrology | 4 个形状（circle/rectangle2/ellipse/line）的模型创建、测量、拟合、结果参数与结果轮廓；HALCON golden 见 `tests/data/metrology_golden.txt`，容差 0.05–0.25 px；另含 1D 测量（`gen_measure_rectangle2`/`measure_pos`/`measure_pairs`/`close_measure`）与模糊测量（`fuzzy_measure_pos/pairs/pairing`、模糊函数）与 HALCON 探针真值对拍 |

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

### 4.5 matching（Matching）

三个独立程序（命令行接口与仓库根目录的原工程一致）：

```bat
rem 合成图自检（不需要外部图片）：shape / NCC 各一组用例
build\bin\Release\matchTest.exe --selftest

rem auto-Contrast 回归锁（固定合成图的 low/high/min_size/min_contrast）
build\bin\Release\matchTest.exe --ac-selftest
rem 需要更新 golden 时：--ac-emit tests\data\auto_contrast_golden.txt

rem 真实图片：模板 + 搜索图（后续参数见 --help 前的 usage）
build\bin\Release\matchTest.exe tpl.png img.png

rem region 形态学对照（只需 vision_core）
build\bin\Release\morphTest.exe --selftest

rem 平面可变形匹配：模板/掩膜 + 一组图
build\bin\Release\planarDeformTest.exe --templ T --mask M --dir D --glob PREFIX
```

- `matchTest --selftest` 覆盖：polarity 三种 metric、金字塔层、亚像素、
  NCC 360° 环绕、mask（RLE 序列化、紧凑系数）等；
- 生成测试图的脚本在 `tests/matching/make_scale_test_images.py`、
  `make_scale_rot_test_images.py`；
- 匹配族的算法说明/与 HALCON 的差异见 `doc/matching/`（`README.md`、
  `SHAPEMATCH_ALGORITHM.md`、`NCCMATCH_ALGORITHM.md`、`HALCON_VS_OURS.md`
  等），性能与差距分析见 `doc/matching/HALCON_GAP_AND_SPEEDUP.md`。

### 4.6 CTest

```bat
ctest --test-dir build -C Release
```

当前注册了 `morphology_selftest`（`vision_tests morph --selftest`）、
`core_types_selftest`（`vision_tests types`）、`region_selftest`
（`vision_tests region`，含 region_features、select_shape、
select_shape_proto、connection/union1/union2、contlength、inner_circle、
convex 与 gen_rectangle2 的 HALCON golden 对拍）、`simple_ops`
（`vision_tests simple`，25 个简单算子的 55 项 golden 对拍）与
`metrology`（`vision_tests metrology`，4 个形状的 2D Metrology 对拍），
当前为 **10/10 全绿**。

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
  `HANDOVER.md` §2.3）：64 特征一次扫描约 0.26 s（HALCON 3.2 s，约 12×
  更快），小区域约 24.8 µs/区域（HALCON 31.4）；roundness/dist、连通拓扑、
  circularity、orientation 已改为 run 级/端点算法，`regionFeatures` 在
  一次调用内复用原语结果。`contlength` 已改为“按 8 连通分量分别填孔 +
  网格顶点计数”的 O(runs) 算法（与 HRLToCont/HContLength 逐值一致，
  含孔内孤岛）；2026-11-17 再改为**翻转流**（每游程 2 个状态翻转、
  段内批量计数）并跳过无孔情形的填孔，9.5 → **4.4 ms**（HALCON 6.4 ms，
  已反超）。`roundness`/`dist_mean` 按 `HRLContDist` 去掉 `hypot`
  并成段累加，10.4 µs（HALCON XL 12.9）；`convexity` 的凸包栅格化
  改流式逐行归并，7.1 µs（HALCON XL 5.6）；`genRectangle2` 同款改造后
  `rectangularity` 11.0–11.7 µs（HALCON XL 11.5，**追平**）。集合算子
  （300 区域）：connection 3.2 µs/区域（HALCON 2.0）、union1 **1.19**
  （HALCON 1.0，本轮乒乓缓冲按线程复用）、union2 2.9（HALCON 5.3，
  **本库更快**）；`difference`/`intersect` 删掉冗余 `normalize()`，
  `symm_difference` 改单遍按行 XOR（见 doc §10.4）。
  select_shape_proto 的 covers/fits 与 HALCON 同量级（67.9/44.6 µs vs
  49.6/39.9 µs），distance_dilate 用游程 Chebyshev 距离代替迭代膨胀
  （17.5 µs vs 11.5 µs）。
  新增算子（同一 300 区域基准）：intersection **2.2** µs/区域（HALCON 2.7）、
  difference **2.6**（HALCON 2.9）、symm_difference **6.2**（HALCON 5.4）、
  fill_up 9.2（HALCON 8.3，持平）、fill_up_shape(area) 9.5（HALCON 11.4，
  更快）、boundary inner 3.1（HALCON 6.0，**更快**）、outer 4.8（6.6，
  **更快**）、
  inner_filled 112（99.5）、skeleton 374（277，int32 偏移候选 +
  分支树判定）、inner_radius 495（451，腐蚀缓冲复用）、
  contlength 14.9（19.3，翻转流）、compactness 15.2（19.8）、
  roundness 10.4（12.8）、convexity 7.3（5.6，流式栅格化）、
  get_region_contour 21–26（HALCON XL 24–37，**更快**）、
  threshold 4 MP **3.66–3.72 ms**（HALCON XL 3.45–3.48，**1.06×**；
  在 `IPBRLThresh` 位图结构上再做翻转位提取 + `tzcnt` + 行缓冲）。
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
- `gray_skeleton` / `junctions_skeleton` / `split_skeleton_lines` /
  `split_skeleton_region`：证据链与已知差异见
  [doc/SKELETON_OPS.md](doc/SKELETON_OPS.md)，速度对比见
  [doc/SKELETON_SPEED.md](doc/SKELETON_SPEED.md)（全图 `gray_skeleton`
  比 HALCON 快 17.3×，`junctions_skeleton` 快 1.4×，`skeleton` 慢 1.5×；
  `split_skeleton_*` 在 512²/1024² 持平或更快，单条长分支 region 快 1.9×）。
  `gray_skeleton` 在 22 张 HALCON 探针图上逐像素 0 差；`junctions_skeleton`
  的 256 项邻域表在 40 张随机骨架上 543 端点 / 1403 分叉点 0 FP/FN；
  `split_skeleton_*` 的直线（端点无序）与干净 L 形和 HALCON 一致，
  阶梯拐点允许 1 px 差异。
- `fit_line_contour_xld` / `fit_circle_contour_xld` /
  `fit_ellipse_contour_xld` / `fit_rectangle2_contour_xld`：证据链、
  算法和已知差异见 [doc/FIT_XLD.md](doc/FIT_XLD.md)。line 的
  regression/huber/tukey 与 HALCON **逐值一致**（含 MaxNumPoints /
  ClippingEndPoints）；circle 中心/半径/角度 ≤1e-9；ellipse ≤1e-7；
  rectangle ≤5e-6（受 XLD float 坐标精度限制）。
- `convert_image_type` / `crop_rectangle1` / `min_max_gray` / `gray_histo` /
  `region_to_bin`：HALCON 探针 golden 见 [doc/IMAGE_OPS.md](doc/IMAGE_OPS.md)。
  `convert_image_type` 整数→整数饱和、real→整数 round-half-away；
  `min_max_gray` 的 Percent 是两端各裁 `round(area*Percent/100)` 个像素；
  `gray_histo` byte 256 档、uint2 65536 档。
- 第二批形态/阈值与滤波/XLD 特征：
  [doc/MORPH_THRESHOLD_OPS.md](doc/MORPH_THRESHOLD_OPS.md)、
  [doc/FILTER_OPS2.md](doc/FILTER_OPS2.md)、
  [doc/XLD_FEATURES.md](doc/XLD_FEATURES.md)。`erosion1/dilation1/opening/
  closing/hit_or_miss`、三种阈值、`area_center_xld/length_xld/
  orientation_xld/smallest_rectangle2_xld/select_shape_xld` 有 HALCON
  探针 golden；`median_image`、`laplace` 逐值对齐；`diff_of_gauss`
  （幅度约小 1.43×）、`edges_image`、`points_foerstner` 为同族近似。
  速度对比见 [doc/BATCH2_SPEED.md](doc/BATCH2_SPEED.md)（单核绑定：
  18 个算子 0.10–3.21×；`median_image` circle 比 HALCON 快约 10×、
  square 0.80×；`laplace` 0.98×）。`median_image` 全掩膜/半径已对齐
  （circle r=1 十字、r≥2 `d²<=r²+r`；r=1/2 AVX2、r≥3 滑窗直方图；
  尺寸小于 `2r+1` 与 HALCON 一样抛异常），内核与掩膜证据见
  [doc/MEDIAN_AVX2.md](doc/MEDIAN_AVX2.md)。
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
