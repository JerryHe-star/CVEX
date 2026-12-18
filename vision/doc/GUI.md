# 算子测试界面 vision_gui

> 位置：`apps/gui/vision_gui.cpp`，构建产物 `build/bin/Release/vision_gui.exe`。
> 形态：Win32 原生窗口 + OpenCV 渲染，**不依赖 MFC / HALCON**。
> 与 `vision_ops`（CLI）共用 `apps/ops` 的算子注册表与渲染代码。

## 1. 启动

```bat
:: 直接打开
build\bin\Release\vision_gui.exe

:: 打开指定图片
build\bin\Release\vision_gui.exe --open out\blister\blister_albedo.png

:: 打开 + 选中算子 + 立即运行（可脚本化/截图）
build\bin\Release\vision_gui.exe --open out\blister\blister_albedo.png ^
    --op edges_sub_pix --run

:: 无界面自检（8 个算子 + 渲染，写 %TEMP%\vision_gui_selftest.png）
build\bin\Release\vision_gui.exe --selftest
```

依赖：`build/bin/Release/opencv_world4130.dll`（构建时自动复制）。

## 2. 界面

![GUI 总览](images/gui_overview.png)

- **顶部工具栏**：打开图片（Ctrl+O）、导出结果（Ctrl+S）、运行（F5）、
  适配窗口、1:1、清空区域。
- **左侧**：
  - 分类下拉（滤波器 / 边缘 / 线段 / 亚像素 / 区域 / 特征）+ 算子列表；
  - 「当前区域」——区域类算子的输出会成为后续算子的输入（无区域时
    区域类算子用整幅图）；
  - 参数区按算子动态生成（int/double 编辑框、enum 下拉、bool 复选）；
  - 底部：`显示区域` / `显示轮廓` 开关、`运行`。
- **中间画布**：滚轮缩放、左键拖动、双击适配窗口；Region 半透明彩色叠加，
  XLD 绿色折线/点叠加。
- **右侧**：结果文本（参数回显、统计、耗时），等宽字体、可滚动。
- **底部状态栏**：文件名/尺寸、最近一次耗时与计数。

运行 `edges_sub_pix` 的效果：

![边缘结果](images/gui_edges.png)

区域流水线（先 `threshold`，再 `connection`，可用 `select_shape`/`shape_trans`
继续）：

![区域结果](images/gui_region.png)

`estimate_noise`（Method 4 种；foerstner/immerkaer 与 HALCON 逐值）：

![噪声估计](images/gui_noise.png)

## 3. 内置算子

| 分类 | 算子 | 参数 |
|---|---|---|
| 图像 | `zoom_image_factor` | ScaleWidth、ScaleHeight、Interpolation nearest_neighbor/bilinear/constant |
| 图像 | `crop_domain` / `reduce_domain` | 当前区域作为 domain（无区域时整幅图） |
| 图像 | `convert_image_type` | Type byte/int1/int2/uint2/int4/real |
| 图像 | `crop_rectangle1` | Row1、Col1、Row2、Col2 |
| 滤波器 | `gauss_filter` | Size 3/5/7/9/11 |
| 滤波器 | `smooth_image` | Filter gauss/deriche1/deriche2、Alpha |
| 滤波器 | `sobel_amp` | FilterType 6 种、Size 3..13 |
| 滤波器 | `derivate_gauss` | Component x/y/xx/xy/yy/none/gradient/laplace、Sigma |
| 滤波器 | `mean_image` | MaskWidth、MaskHeight（偶数自动 +1） |
| 滤波器 | `median_image` | MaskType circle/square、Radius、Margin |
| 滤波器 | `laplace` | ResultType absolute/signed、MaskSize、FilterMask n_4/n_8 |
| 滤波器 | `diff_of_gauss` | Sigma、SigFactor |
| 滤波器 | `edges_image` | Filter、Alpha、NMS、Low、High（输出幅值/方向图） |
| 滤波器 | `points_foerstner` | SigmaGrad/SigmaInt/SigmaPoints、ThreshInhom/Shape、Smoothing |
| 边缘 | `edges_sub_pix` | Filter 9 种、Alpha、Low、High |
| 线段 | `lines_gauss` | Sigma、Low、High、LightDark、ExtractWidth、LineModel、CompleteJunctions |
| 亚像素 | `threshold_sub_pix` | Threshold |
| 亚像素 | `local_max_sub_pix` / `local_min_sub_pix` | Filter、Sigma、Threshold |
| 区域生成 | `gen_rectangle1` / `gen_rectangle2` / `gen_circle` | 矩形/旋转矩形/圆的几何参数 |
| 区域生成 | `gen_region_points` / `gen_region_polygon` / `gen_region_polygon_filled` | Rows、Columns（逗号分隔） |
| 区域生成 | `region_to_bin` | ForegroundGray、BackgroundGray、Width、Height |
| 区域 | `threshold` | MinGray、MaxGray |
| 区域 | `dyn_threshold` | Offset、LightDark 4 种、MeanWidth/MeanHeight（内建 mean_image） |
| 区域 | `binary_threshold` | Method max_separability/smooth_histo、LightDark |
| 区域 | `connection` | Connectivity、MaxConnection |
| 区域 | `dilation_circle` / `opening_circle` / `closing_circle` | Radius |
| 区域 | `erosion1` / `dilation1` / `opening` / `closing` | StructElement square/rectangle/cross/circle、Width/Height/Radius、Iterations |
| 区域 | `hit_or_miss` | SE1/SE2 尺寸、Row、Column |
| 区域 | `fast_threshold` | MinGray、MaxGray、MinSize |
| 区域 | `hysteresis_threshold` | Low、High、MaxLength |
| 区域 | `auto_threshold` | Sigma（输出多个灰度段区域） |
| 区域 | `gray_opening` / `gray_closing` | Width、Height（平坦圆盘 SE） |
| 区域 | `gray_opening_rect` / `gray_erosion_rect` | MaskHeight、MaskWidth |
| 区域 | `select_shape` | Feature、Min、Max、Operation |
| 区域 | `shape_trans` | Type |
| 区域 | `fill_up` | — |
| 区域 | `boundary` | Type inner/outer/inner_filled |
| 区域 | `skeleton` / `junctions_skeleton` | 当前区域（`junctions` 输出端点 + 分叉点两个 region） |
| 区域 | `split_skeleton_lines` / `split_skeleton_region` | MaxDistance（`lines` 输出 XLD 线段） |
| 滤波器 | `gray_skeleton` | 无参数（byte/uint2 灰度细化） |
| 特征 | `fit_line_contour_xld` / `fit_rectangle2_contour_xld` | Algorithm、MaxNumPoints、ClippingEndPoints、Iterations、ClippingFactor |
| 特征 | `fit_circle_contour_xld` / `fit_ellipse_contour_xld` | 同上 + MaxClosureDist（椭圆另有 VossTabSize） |
| 特征 | `area_center_xld` / `length_xld` / `orientation_xld` / `smallest_rectangle2_xld` | 上一次输出的轮廓 |
| 特征 | `select_shape_xld` | Features、Operation and/or、Min、Max |

> 四个 `fit_*_contour_xld` 都是轮廓输入：GUI 使用**上一次运行输出的
> 轮廓**（先用 `edges_sub_pix` / `lines_gauss` 等）；CLI 用
> `--contours contours.csv` 显式传入，`script` 模式自动把上一步轮廓
> 传给下一步。
| 区域 | `distance_transform` | Metric、Foreground |
| 特征 | `smallest_rectangle1` / `smallest_rectangle2` / `smallest_circle` / `area_center` | 当前区域 |
| 特征 | `intensity` | 当前区域 |
| 特征 | `region_features` | Features（逗号分隔） |
| 特征 | `min_max_gray` | Percent |
| 特征 | `gray_histo` | 当前区域（byte 256 / uint2 65536 档） |
| 特征 | `estimate_noise` | Method 4 种、Percent |
| 度量 | `create_metrology_model` | —（创建并设为当前模型） |
| 度量 | `set_metrology_model_image_size` | Handle、Width/Height（0 = 输入图尺寸） |
| 度量 | `add_metrology_object_circle_measure` | Row/Column/Radius、MeasureLength1/2、NumMeasures |
| 度量 | `add_metrology_object_ellipse_measure` | Row/Column/Phi/Radius1/Radius2、MeasureLength1/2、NumMeasures |
| 度量 | `add_metrology_object_line_measure` | RowBegin/ColumnBegin/RowEnd/ColumnEnd、MeasureLength1/2、NumMeasures |
| 度量 | `add_metrology_object_rectangle2_measure` | Row/Column/Phi/Length1/Length2、MeasureLength1/2、NumMeasures |
| 度量 | `add_metrology_object_generic` | Shape、ShapeParam、MeasureLength1/2、NumMeasures |
| 度量 | `apply_metrology_model` | Handle（0 = 当前模型） |
| 度量 | `get_metrology_object_result` | Handle、Index、Instance、ResultType、Parameter |
| 度量 | `get_metrology_object_result_contour` | Handle、Index、Instance、Resolution |
| 度量 | `gen_measure_rectangle2` | Row/Column/Phi/Length1/Length2、Width/Height、Interpolation |
| 度量 | `measure_pos` | Handle、Sigma、Threshold、Transition、Select |
| 度量 | `measure_pairs` | Handle、Sigma、Threshold、Transition（含 `*_strongest`）、Select |
| 度量 | `close_measure` | Handle |
| 度量 | `set_fuzzy_measure` | Handle、SetType、Function（`x,y,x,y,...`） |
| 度量 | `set_fuzzy_measure_norm_pair` | Handle、PairSize、SetType、Function |
| 度量 | `reset_fuzzy_measure` | Handle、SetType |
| 度量 | `fuzzy_measure_pos` | Handle、Sigma、AmpThresh、FuzzyThresh、Transition |
| 度量 | `fuzzy_measure_pairs` | Handle、Sigma、AmpThresh、FuzzyThresh、Transition |
| 度量 | `fuzzy_measure_pairing` | Handle、Sigma、AmpThresh、FuzzyThresh、Transition、Pairing、NumPairs |

> 1D 测量算子（`gen_measure_rectangle2` / `measure_pos` / `measure_pairs` /
> `close_measure`，以及 `set_fuzzy_measure*` / `reset_fuzzy_measure` /
> `fuzzy_measure_*`）与 HALCON 1D Measuring 接口一致：`gen` 创建对象并设为
> 当前 handle，后续算子默认 `handle=0` 使用它。用 `measure_pairs` 或
> `fuzzy_measure_pairs` 可以在一个矩形 ROI 内一次拿到一根粗线的两条边缘
> （`pair[i]`）与宽度（`IntraDistance`）。详见
> [METROLOGY.md](METROLOGY.md) §3.5、§3.6。

> Metrology 的 `measure_sigma`、`measure_threshold`、`measure_distance`、
> `measure_select`、`measure_transition`、`measure_interpolation`、
> `min_score`、`num_instances`、`distance_threshold` 等高级参数不在 GUI
> 面板中显示（面板高度有限），可在 CLI `vision_ops script` 里用
> `key=value` 传入；默认值与 HALCON 一致。

> 新增算子只需在 `apps/ops/ops_registry.cpp` 的 `buildOps()` 加一项并在
> `runOp` 分派；CLI、GUI、对照器自动获得。

## 4. 导出

`导出结果` 选择路径后写：

- `<base>.png`：当前叠加图（原图 + Region/XLD）；
- `<base>.txt`：右侧结果文本；
- `<base>.csv`：XLD 点列（仅当有轮廓输出；列：chain,point,row,col）。

CLI 的 `vision_ops run --out-dir` 输出相同语义的文件
（`result.png` / `result.txt` / `result.json` / `contours.csv` /
`region.png` / `out_<name>.png`）。

`vision_ops script --file <script.txt> --input <img> [--out-dir <dir>]`
在**同一进程**顺序执行脚本里的算子，保持 metrology model 等状态；
每行 `<op> [key=value ...]`，空行/# 注释跳过。输出
`script.txt` / `script_result.png` / `script_contours.csv`。
示例：

```text
create_metrology_model
set_metrology_model_image_size width=128 height=128
add_metrology_object_circle_measure row=64.3 col=63.6 radius=20.4 \
    measure_length1=10 measure_length2=3 num_measures=12
apply_metrology_model
get_metrology_object_result result_type=all_param
get_metrology_object_result_contour resolution=1.5
```

## 5. 限制与后续

- 参数控件为固定行高；普通算子最多约 7 行，Metrology 的 add_* 把高级参数
  收敛到 CLI `script`（见 §3 注）；
- 画布用 `StretchDIBits`（COLORONCOLOR），超大图缩放不插值；
- 区域类算子当前只把**区域并集**作为下一步输入（不保留 region 元组下标）；
- 尚未接入的库能力：XLD 属性表格、超大图分块显示；
  `estimate_noise` 已接入（`vision_matching`），边界/距离变换已接入。
- 已知精度/性能差异见 [COMPARE_REPORT.md](COMPARE_REPORT.md)。
