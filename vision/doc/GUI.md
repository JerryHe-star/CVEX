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
  - 分类下拉（图像 / 滤波器 / 边缘 / 线段 / 亚像素 / 区域 / 区域生成 / 特征 / 度量 / 匹配 / 3D / 位运算 / 算术 / 变换 / 几何 / 分割 / 纹理）+ 算子列表；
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
| 图像 | `get_grayval_interpolated` | Rows、Columns（逗号分隔）、Interpolation bilinear/bicubic/bicubic_clipped |
| 图像 | `get_grayval_contour_xld` | 当前轮廓 + Interpolation；当前图像作为灰度来源 |
| 滤波器 | `gauss_filter` | Size 3/5/7/9/11 |
| 滤波器 | `smooth_image` | Filter gauss/deriche1/deriche2、Alpha |
| 滤波器 | `sobel_amp` | FilterType 6 种、Size 3..13 |
| 滤波器 | `derivate_gauss` | Component x/y/xx/xy/yy/none/gradient/laplace、Sigma |
| 滤波器 | `mean_image` | MaskWidth、MaskHeight（偶数自动 +1） |
| 滤波器 | `median_image` | MaskType circle/square、Radius、Margin |
| 滤波器 | `highpass_image` | Width、Height（奇数 ≥3；byte/uint2） |
| 滤波器 | `lut_trans` | Lut（identity 或 256/65536 项 CSV 整数） |
| 纹理 | `deviation_image` | Width、Height（偶数自动 +1；总体标准差×2） |
| 纹理 | `entropy_image` | Width、Height（byte；局部熵×32 后取整） |
| 滤波器 | `median_rect` / `rank_rect` | MaskWidth/MaskHeight（奇数）、Rank（rank_rect） |
| 滤波器 | `sigma_image` / `mean_sp` / `eliminate_sp` | MaskHeight/MaskWidth/Sigma、MinThresh/MaxThresh |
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
| 区域 | `get_region_index` / `select_region_point` | Row、Column（整数） |
| 特征 | `runlength_distribution` / `runlength_features` / `diameter_region` | 当前区域/区域数组 |
| 滤波器 | `gray_skeleton` | 无参数（byte/uint2 灰度细化） |
| 特征 | `fit_line_contour_xld` / `fit_rectangle2_contour_xld` | Algorithm、MaxNumPoints、ClippingEndPoints、Iterations、ClippingFactor |
| 特征 | `fit_circle_contour_xld` / `fit_ellipse_contour_xld` | 同上 + MaxClosureDist（椭圆另有 VossTabSize） |
| 特征 | `area_center_xld` / `length_xld` / `orientation_xld` / `smallest_rectangle2_xld` | 上一次输出的轮廓 |
| 特征 | `select_shape_xld` | Features、Operation and/or、Min、Max |
| 特征 | `moments_xld` / `moments_points_xld` / `test_xld_point` / `select_xld_point` | 当前轮廓；Row/Column（CSV）或单个测试点 |
| 特征 | `gray_histo_abs` / `gray_histo_range` / `gray_projections` | Quantization、Min/Max/NumBins、Mode（投影 rectangle 暂未实现） |
| 特征 | `area_center_gray` / `elliptic_axis_gray` / `entropy_gray` / `moments_gray_plane` / `plane_deviation` | —（当前区域/区域数组） |
| 图像 | `gen_image_surface_first_order` / `gen_image_surface_second_order` / `region_to_mean` | Type、Alpha/Beta/Gamma 等曲面系数、Width/Height |
| 变换 | `hom_mat2d_identity` / `hom_mat2d_translate(_local)` / `hom_mat2d_rotate(_local)` / `hom_mat2d_scale(_local)` / `hom_mat2d_slant(_local)` / `hom_mat2d_reflect(_local)` | Matrix（6 元组 `a,b,Tx,c,d,Ty`）、Tx/Ty、Phi、Sx/Sy、Theta/Axis、P/Px/Py/Qx/Qy |
| 变换 | `hom_mat2d_compose` / `invert` / `transpose` / `determinant` / `to_affine_par` | Matrix（compose 为 Left/Right） |
| 变换 | `affine_trans_point_2d` / `affine_trans_pixel` | Matrix、Px/Py 或 Row/Column（以当前图像为占位输入） |
| 变换 | `affine_trans_contour_xld` / `affine_trans_polygon_xld` / `projective_trans_contour_xld` / `close_contours_xld` / `clip_end_points_contours_xld` | 当前轮廓；Matrix（6/9 元组）或 Mode/Length |
| 几何 | `angle_lx` / `angle_ll` / `line_orientation` / `line_position` | Row/Col 点参数（坐标以逗号分隔） |
| 几何 | `distance_pp` / `distance_pl` / `distance_ps` / `distance_ss` / `distance_sl` / `projection_pl` | 点、线、线段坐标参数 |
| 几何 | `intersection_lines` / `intersection_segments` / `intersection_segment_line` / `get_points_ellipse` | 坐标参数与 angles CSV |
| 几何 | `distance_pr` / `distance_lr` / `distance_sr` | 当前区域 + 点/直线/线段参数 |
| 几何 | `distance_pc` / `distance_lc` / `distance_sc` | 当前轮廓 + Row/Column（CSV）或直线/线段参数 |
| 几何 | `intersection_line_circle` / `intersection_segment_circle` / `intersection_circles` | 线/线段端点、圆参数（Row/Column/Radius/StartPhi/EndPhi/PointOrder） |
| 几何 | `area_intersection_rectangle2` | Rect1/Rect2 的 Row/Column/Phi/Length1/Length2 |
| 几何 | `intersection_line_contour_xld` / `intersection_segment_contour_xld` / `intersection_circle_contour_xld` | 当前轮廓 + 线/线段端点或圆参数，输出 Row/Column 与 IsOverlapping |
| 分割 | `local_max` / `local_min` / `plateaus` / `plateaus_center` | 无参数（固定 8 邻域） |
| 分割 | `lowlands` / `lowlands_center` / `zero_crossing` | 无参数（固定邻域；zero_crossing 为 4 邻域） |
| 分割 | `var_threshold` | MaskWidth/MaskHeight、StdDevScale、AbsThreshold、LightDark dark/equal/light/not_equal |
| 特征 | `fit_surface_first_order` / `fit_surface_second_order` | 当前 Regions + Algorithm regression/huber/tukey、Iterations、ClippingFactor |
| 几何 | `get_contour_angle_xld` / `dist_rectangle2_contour_points_xld` | 当前 Contour + AngleMode/CalcMode/Lookaround；或旋转矩形 Row/Column/Phi/Length1/Length2/ClippingEndPoints |
| 特征 | `get_regress_params_xld` | 当前 Contour；输出 Length/Nx/Ny/Dist/Fp/Lp/Mean/Deviation |
| 特征 | `moments_any_xld` / `moments_any_points_xld` | 当前 Contour + Mode、P/Q 列表；Area/Center/PointOrder 由当前轮廓自动计算 |
| 变换 | `vector_angle_to_rigid` / `vector_to_rigid` / `vector_to_similarity` / `vector_to_hom_mat2d` | 点/角度 CSV；输出 6 元组 HomMat2D |
| 变换 | `vector_to_proj_hom_mat2d` / `projective_trans_point_2d` / `projective_trans_pixel` | 点列表 + method（dlt/normalized_dlt）；9 元组投影矩阵/齐次点/像素变换 |
| 滤波器 | `fill_interlace` / `bandpass_image` | fill_interlace Mode odd/even/rmeven/rmodd/switch；bandpass FilterType lines |
| 图像 | `zoom_image_size` / `rotate_image` | width/height/phi 与 interpolation nearest_neighbor/bilinear/constant |
| 变换 | `affine_trans_image` / `affine_trans_image_size` | Matrix 6 元组、Interpolation、AdaptImageSize 或 Width/Height |
| 特征 | `rectangularity_xld` | 轮廓矩形度（无参数） |
| 几何 | `dist_ellipse_contour_points_xld` | DistanceMode unsigned/signed、ClippingEndPoints、椭圆中心/Phi/Radius1/Radius2 |
| 几何 | `dist_ellipse_contour_xld` | Mode geometric/algebraic/focpoints/bisec、MaxNumPoints、ClippingEndPoints、椭圆参数 |
| 变换 | `sort_contours_xld` / `clip_contours_xld` | sort：sort_mode/order/row_or_col；clip：row1,column1,row2,column2 |
| 变换 | `projective_trans_image` / `projective_trans_image_size` | 9 元组 Matrix、Interpolation、AdaptImageSize/Width/Height、TransformDomain |
| 变换 | `polar_trans_image_ext` / `polar_trans_image_inv` | Row/Column、AngleStart/End、RadiusStart/End、Width/Height、Interpolation |
| 变换 | `crop_contours_xld` | Row1、Col1、Row2、Col2、CloseContours |
| 变换 | `polar_trans_contour_xld` | Row、Column、AngleStart、AngleEnd、RadiusStart、RadiusEnd、Width、Height |
| 变换 | `polar_trans_contour_xld_inv` | Row、Column、AngleStart、AngleEnd、RadiusStart、RadiusEnd、WidthIn、HeightIn、Width、Height |
| 区域 | `mirror_region` / `move_region` / `transpose_region` | mirror：Mode/WidthHeight；move：Row/Column；transpose：参考点 Row/Column |
| 区域 | `zoom_region` / `remove_noise_region` / `test_region_point` | zoom：ScaleWidth/Height；noise：Type n_4/n_8/n_48；point：Row/Column |
| 区域 | `eliminate_runs` / `affine_trans_region` | run：ElimShorter/ElimLonger；affine：Matrix、Interpolate nearest_neighbor |
| 区域 | `test_equal_region` / `test_subset_region` | SecondFile（空 = 输入全图） |
| 区域 | `hamming_distance` / `hamming_distance_norm` | SecondFile；norm：Norm=center |
| 特征 | `get_polygon_xld` / `get_lines_xld` | 无参数；文本输出逐点/逐线坐标、length、phi |
| 分割 | `local_threshold` | Method=adapted_std_deviation；LightDark；MaskSize；Scale；Range |
| 变换 | `hom_mat3d_project` | HomMat3D（12 元组）；PrincipalPointRow/Col；Focus |
| 分割 | `dual_threshold` | MinSize；MinGray；Threshold |
| 分割 | `check_difference` | SecondImageFile；Mode；DiffLower/UpperBound；GrayOffset；AddRow/AddCol |
| 滤镜 | `convol_image` | FilterMask（内置名/CSV/文件）；Margin |
| 滤镜 | `gray_range_rect` | MaskHeight；MaskWidth（局部 max-min、偶数核降奇数） |
| 滤镜 | `midrange_image` | Margin；当前 Region 作掩膜，输出 (min+max)/2 |
| 滤镜 | `trimmed_mean` | Number；Margin；当前 Region 作掩膜，排序取中间 Number 均值 |
| 滤镜 | `eliminate_min_max` | MaskWidth；MaskHeight；Gap；Mode（局部极值去除） |
| 滤镜 | `gray_tophat` / `gray_bothat` | SecondImageFile（SE 图；空=3×3 零 SE） |
| 滤镜 | `info_smooth` | Filter（deriche1/deriche2/gauss/shen）；Alpha |
| 滤镜 | `monotony` | 无参数（仅 byte/int2/uint2；边界本实现置0） |
| 滤镜 | `read_gray_se` | FileName（.gse 路径，可省扩展名；空=内置3×3零SE） |
| 滤镜 | `dual_rank` | MaskType（当前仅 square）；Radius；ModePercent；Margin |
| 滤镜 | `gray_erosion_shape` / `gray_dilation_shape` / `gray_opening_shape` / `gray_closing_shape` | MaskHeight；MaskWidth；MaskShape（octagon/rectangle/rhombus） |
| 滤镜 | `median_separate` | MaskWidth；MaskHeight（奇数）；Margin |
| 滤镜 | `rank_image` | Rank；Margin；当前 Region 作掩膜 |
| 分割 | `char_threshold` | Sigma；Percent；当前 Region 作 HistoRegion |
| 分割 | `histo_to_thresh` | Histogram（256 个逗号值，空=当前图直方图）；Sigma |
| 图像 | `histo_2dim` | SecondImageFile（ImageRow；空=当前图像）；当前 Region 作统计区域 |
| 图像 | `expand_domain_gray` | ExpansionRange；当前 Region 作输入 domain |
| 图像 | `paint_gray` / `overpaint_gray` | SecondImageFile（ImageSource；空=当前图像）；当前 Region 作源 domain |
| 分割 | `bin_threshold` | 无参数（Legacy；仅 byte 图像） |
| 区域 | `gen_region_hline` | Orientation；Distance（均可为逗号分隔数组） |
| 区域 | `get_region_polygon` | Tolerance；文本输出 row/column 顶点 |
| 区域 | `find_neighbors` | MaxDistance；文本输出相邻区域索引对（Regions1 为空全排列模式） |
| 区域 | `spatial_relation` | Percent；文本输出区域对及左/右/上/下关系（Regions1 为空全排列模式） |
| 区域 | `select_region_spatial` | Direction；按面积中心方向筛选并输出区域索引对 |
| 区域 | `top_hat` / `bottom_hat` | StructElement（square/rectangle/cross/circle）；Width；Height；Radius |
| 区域 | `erosion2` / `dilation2` | StructElement；Width；Height；Radius；Row；Col；Iterations |
| 区域 | `minkowski_add1` / `minkowski_sub1` / `minkowski_add2` / `minkowski_sub2` | StructElement；Width；Height；Radius；Iterations（add2/sub2 另有 Row/Col） |
| 区域 | `distance_rr_min` | SecondMaskFile（第二 mask 图；空=整幅当前图） |
| 区域 | `distance_rr_min_dil` | SecondMaskFile（第二 mask 图；空=整幅当前图）；输出最大度量距离 |
| 区域 | `gen_circle_sector` | Row；Col；Radius；StartAngle；EndAngle |
| 区域 | `get_region_chain` | 无参数；文本输出起点行列与8方向链码 |
| 特征 | `gray_features` / `select_gray` | 当前 Regions + Features 列表；select_gray 另有 Operation and/or、Min、Max（数值或 min/max，按特征一一对应） |
| 纹理 | `gen_cooc_matrix` / `cooc_feature_image` / `cooc_feature_matrix` | LdGray、Direction（0/45/90/135，feature_image 另有 mean）；gen 输出矩阵图像 |
| 边缘 | `prewitt_dir` | 无参数；输出 prewitt_amp 与方向图（Direction，2°步长） |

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
| 匹配 | `find_shape_models` / `find_scaled_shape_models` / `find_aniso_shape_models` / `find_ncc_models` | Handles（逗号分隔，0=当前）、Angle、MinScore、NumMatches（全局合计）、MaxOverlap、SubPixel 等 |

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
每行 `<op> [key=value ...]`，空行/# 注释跳过。区域类算子的输出会按
“并集 → 下一步单区域输入、原数组 → `InputKind::Regions`”传播；轮廓输出
同样传给下一步（与 GUI 一致）。输出 `script.txt` / `script_result.png` /
`script_contours.csv`。示例：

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
- 区域输出同时保留两种形态：`currentRegion` 取区域并集，供普通 Region 输入；
  `currentRegions` 保留完整区域数组，供 `InputKind::Regions`（`union1` /
  `sort_region` / `expand_region` / `interjacent`）使用。script 模式现在也会
  把区域输出并集回填为下一步单区域输入；
- 匹配/平面可变形算子（分类“匹配”）使用进程内模型 store：`create_*` 产出
  `handle`，`find_*`/`adapt_shape_model_high_noise` 的 `handle=0` 使用当前对应
  变体模型；平面可变形标定版使用 `cam`、`pose` 参数（`cam` 为空时按模板尺寸
  生成简单相机内参）。`template_file` 为空时用当前输入图作模板，否则从指定
  路径读模板图，因此可用当前图作搜索图；模型 store 只在同一进程内有效，
  CLI 需用 `script` 模式做 create→find，GUI 在多次点击之间保持 store；
- 区域二元集合算子（`union2`/`intersection`/`difference`/`symm_difference`）
  的第二操作数用 `second_file` mask 路径，`select_shape_proto` 的 Pattern 用
  `pattern_file`；为空时默认使用当前输入图像的全图 domain。`complement` 在
  图像范围内反相显示（run 坐标仍保持补集标志语义）；
- 3D 算子与 `derivate_vector_field` 用文件列表/分量子图：`images` 为逗号分隔
  图像路径（空 = 当前输入图；`photometric_stereo` 空时复制 3 份），
  `select_grayvalues_from_channels` 另有 `index_file`，向量场用
  `row_file`/`col_file`；
- 尚未接入的库能力：XLD 属性表格、超大图分块显示；
  `estimate_noise` 已接入（`vision_matching`），边界/距离变换已接入。
- 已知精度/性能差异见 [COMPARE_REPORT.md](COMPARE_REPORT.md)。
