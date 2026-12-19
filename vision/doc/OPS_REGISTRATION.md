# HALCON 算子注册进度（2026-12-18 起）

本文件跟踪 [`HALCON_OPS_GAP.md`](HALCON_OPS_GAP.md) 中“库内已有实现但未注册进
`vision_ops`/GUI”的算子接线进度。当前全量口径：

- HALCON 20.11.1.0 公开算子：2216
- `vision_ops` 注册：454
- 库内有实现但未注册：0
- 库内有实现合计：454
- 仍完全未实现：1762（其中 2D/视觉应用相关 822）

> 数据源与完整的未实现名单见 [`HALCON_OPS_GAP.md`](HALCON_OPS_GAP.md) 和
> [`HALCON_OPS_GAP_ALL.tsv`](HALCON_OPS_GAP_ALL.tsv)。

## 第 1 批：27 个算子接入（2026-12-18）

只改注册/调度/包装，算法实现复用既有库函数；`apps/ops/ops_registry.cpp`。

| 分组 | 新注册算子 |
|---|---|
| 滤波器 | `binomial_filter` |
| 灰度形态学（矩形） | `gray_dilation_rect`、`gray_closing_rect` |
| 灰度形态学（圆盘 SE） | `gray_erosion`、`gray_dilation` |
| 区域形态学 | `erosion_circle`、`erosion_rectangle1`、`dilation_rectangle1`、`opening_rectangle1`、`closing_rectangle1` |
| 区域裁剪/填孔/分区/秩 | `clip_region`、`clip_region_rel`、`fill_up_shape`、`partition_rectangle`、`rank_region` |
| 区域特征/标准筛选 | `elliptic_axis`、`inner_circle`、`inner_rectangle1`、`select_shape_std` |
| 区域生成 | `gen_ellipse`、`gen_region_line` |
| 区域→XLD | `get_region_contour`、`gen_contour_region_xld`、`gen_contours_skeleton_xld` |
| XLD 处理 | `select_contours_xld`、`smooth_contours_xld`、`gen_polygons_xld` |

### 参数/输入约定

- 区域类算子优先使用 `InputKind::Region`（先对图像做阈值/选择，产生当前区域）；
  `erosion_circle`、`erosion_rectangle1`、`dilation_rectangle1`、`opening_rectangle1`、
  `closing_rectangle1` 与既有 `dilation_circle` 等一致使用 `ImageAndRegion`；
  `select_shape_std` 与既有 `select_shape` 一致使用 `ImageAndRegion`。
- `select_contours_xld`、`smooth_contours_xld`、`gen_polygons_xld` 使用
  `InputKind::Contour`（CLI `--contours`，GUI 用上次输出轮廓）。
- `gen_polygons_xld` 仅支持 `Type='ramer'`；`select_shape_std` 仅支持
  `Shape='max_area'/'rectangle1'`，`rectangle2` 仍按既有反编译文档抛错。
- 灰度形态学 `gray_erosion`/`gray_dilation` 以及既有 `gray_opening`/`gray_closing`
  的 CLI/GUI 包装改为 `opsFlatDiscSe()`：整幅矩形 SE 图像 domain，圆内 255、
  圆外 0。此前包装使用 `hv::genFlatDiscSe()`（domain 仅圆内，圆外 0 偏移丢失），
  与 HALCON 的 SE 图口径不一致；本次顺带修正。库函数 `hv::grayOpening` 等不变。

### 验证

1. 构建：`vision_tests`、`vision_ops`、`vision_gui` 全部编译通过。
2. `ctest --test-dir build -C Release --output-on-failure`：10/10 通过。
3. `vision_ops selftest`：138 个已注册算子全部 PASS，0 failure；
   新算子已逐个用合成图冒烟（图像/区域/区域数组/XLD/轮廓五类输入）。
4. `vision_tests simple`：55/55；`vision_tests region`：全 PASS。
5. HALCON probe7 逐像素对拍（`build/simple7_se5_*.txt`，5×5 平坦 SE、
   128×128 合成图）：`gray_erosion`、`gray_dilation`、`gray_opening`、
   `gray_closing` 四个包装输出均为 **0 像素差异**（最大差 0）。
6. 其余新算子的底层库实现已有 HALCON 探针/golden 覆盖，本次只做接线，
   未改动算法；相关测试在 `vision_tests simple`、`region` 中运行。
7. 第 2 批后的 CLI script 冒烟：
   `threshold → connection → sort_region → union1` 在同一进程内得到
   45 个连通区域，排序后并集 1 个区域，脚本 0 failure；GUI selftest 新增
   `union1`/`sort_region`，ctest `gui_selftest` 通过。

## 第 2 批：区域数组输入 + 4 个算子（2026-12-18）

| 变更 | 内容 |
|---|---|
| 新输入类型 | `InputKind::Regions`；`runOp` 末尾新增可选参数 `currentRegions`，不传时退化为 `[currentRegion]`，保持既有调用兼容 |
| 注册算子 | `union1`、`sort_region`、`expand_region`、`interjacent` |
| CLI | `run --mask` 传 1 元数组；`script` 中区域输出并集回填为下一步单区域输入，同时保留区域数组 |
| GUI | 保存 `currentRegions`，输入为 `Regions` 时自动播种 threshold 区域；区域输出同时更新 `currentRegion`（并集）和 `currentRegions`（数组） |
| 限制 | `expand_region` 的 `ForbiddenArea` 固定为空（CLI/GUI 暂无第二区域输入）；`complement`/二元集合运算仍缺操作数对 |
| 验证 | `ctest` 10/10；第 2 批当时 `vision_ops selftest` 125 算子 0 failure；GUI selftest 含 `union1`/`sort_region`；script 四步流水线 0 failure |

## 第 3 批：9 个匹配算子 + 模型 store（2026-12-18）

| 项 | 内容 |
|---|---|
| 新注册算子 | `create_shape_model`、`create_scaled_shape_model`、`create_aniso_shape_model`、`find_shape_model`、`find_scaled_shape_model`、`find_aniso_shape_model`、`adapt_shape_model_high_noise`、`create_ncc_model`、`find_ncc_model` |
| 分类 | 新增 GUI 分类“匹配” |
| 模型 store | `vision_ops_core` 内进程内 `std::map` + 自增 handle；`handle=0` 表示当前对应变体模型（base/scaled/aniso/NCC 各自 current）；`adapt` 使用最近创建的形状模型 |
| 模板图 | `template_file` 参数：空 = 当前输入图；非空时用 `vision::loadGray` 读入模板图，因此 CLI `script`/GUI 可以用不同模板图与搜索图 |
| 结果输出 | 文本列出 handle、matches、row/column/angle/score/scale/scale_row/scale_col；每个匹配追加十字标记到 XLD 叠加；`adapt` 输出 lowest_level/noise_sigma/length_ratio |
| 可选参数 | GUI 只列 6–7 个常用参数；`angle_step`、`scale_step`/`scale_row_step`、`contrast_low/high`、`min_size`、`min_contrast`、`optimization`、`num_levels`（部分变体）、`max_overlap`、`greediness`、`lowest_level` 可通过 CLI/script 任意传入 |
| 验证 | `ctest` 10/10；`vision_ops selftest` 134 算子 0 failure；匹配 script 分离模板/场景测试通过 |

匹配 script 实测（用 `tests/matching/make_scale_rot_test_images.py` 生成图）：

- 模板图 `asym_template.png`（128×128）→ 同图搜索：`find_shape_model`
  score 0.99894，位置 (63.4998, 63.5002)；`find_ncc_model` score 0.999998，
  位置 (63.5, 63.5)。
- 场景 `asym_s090_r30.png`（truth: row 210, col 190, scale 0.90, angle 30°）：
  `find_scaled_shape_model` 找到 (209.8232, 189.3957)，scale 0.89961，
  angle 0.52346 rad（30.0°），score 0.99645。
- 场景 `asym_a110_090_r30.png`（truth: row 240, col 320, scaleRow 1.10,
  scaleCol 0.90, angle 30°）：`find_aniso_shape_model` 找到
  (239.7450, 319.3269)，scaleRow 1.09938、scaleCol 0.89969，
  angle 0.52356 rad，score 0.99694。
- 说明：HALCON 20.11 的匹配算法本身已由既有 `matchTest`/HALCON 探针覆盖，
  本批只增加模型生命周期、参数接线与模板图输入。

## 第 4 批：4 个平面可变形匹配算子（2026-12-18）

| 项 | 内容 |
|---|---|
| 新注册算子 | `create_planar_uncalib_deformable_model`、`create_planar_calib_deformable_model`、`find_planar_uncalib_deformable_model`、`find_planar_calib_deformable_model` |
| 模型 store | 独立的进程内平面模型 store；`handle=0` 分别取当前 uncalib/calib 模型；find 会检查模型 calibrated 标志与算子是否匹配 |
| 参数 | `template_file`、角度范围、行/列尺度范围、MinScore/NumMatches 等；标定版附加 `cam`（f,k,sx,sy,cx,cy,w,h）和 `pose`（x,y,z,rx,ry,rz）。`cam` 为空时按模板尺寸生成简单相机内参，便于 GUI/selftest；真实标定应显式传参 |
| 可选参数（CLI/script） | `num_levels`、`angle_step`、`scale_r_step`/`scale_c_step`、`scale_c_min`/`scale_c_max`（GUI 未列时）、`optimization`、`metric`、`contrast_low/high`、`min_contrast`、`part_size`、`min_size`、`max_overlap`、`greediness`、`sub_pixel`、`angle_change_restriction`、`aniso_scale_change_restriction` |
| 输出 | handle、calibrated、levels、origin、valid；find 输出 score、homography（h00..h22）、H 原点图坐标、base 角度/尺度、标定版位姿（x,y,z,rx,ry,rz）；每个匹配追加十字标记 |
| 限制 | 底层 planarDeformMatch 与 HALCON 有已知近似/差异（见 `src/matching/planarDeformMatch.h` 头注释）；本批只做包装接线 |
| 验证 | `ctest` 10/10；`vision_ops selftest` 138 算子 0 failure；planar uncalib script 在 `asym_s090_r30.png`（truth row 210, col 190, scale 0.90, angle 30°）得到 score 0.99354、同原点图坐标 (209.60, 190.26)；calib script 显式 `cam=1,0,1,1,64,64,128,128`、`pose=0,0,0.5,0,0,0` 在模板图上 score 0.99710、位姿约 (0, 0, 0.5, 0, 0, 0) |

## 第 5 批：10 个算子（2026-12-18）——库内实现注册阶段完成

| 组 | 新注册算子 | 关键参数/语义 |
|---|---|---|
| 区域集合 | `union2`、`intersection`、`difference`、`symm_difference` | 第一操作数为当前区域数组；第二操作数用 `second_file` mask 图，空 = 输入图像全图 domain；输出个数与第一操作数数组一致（库函数元组语义） |
| 区域补集 | `complement` | 输出带 HALCON 补集标志的 region；`ops_render` 对补集在图像范围内取反显示（runs 仍为正坐标，stats 面积按库语义为负） |
| Pattern 筛选 | `select_shape_proto` | 候选为当前区域数组；Pattern 用 `pattern_file`（空 = 全图）；Feature/Min/Max |
| 3D 重建 | `depth_from_focus`、`select_grayvalues_from_channels`、`photometric_stereo` | 多图用逗号分隔 `images` 文件列表（空 = 当前输入图；photometric 空时复制 3 份作演示）；`filter/mask_width/mask_height/interpolation/selection`、`index_file`、`slants/tilts/result_types/method/domain` |
| 向量场 | `derivate_vector_field` | `row_file`/`col_file` 两个分量图（空 = 当前输入图）；`component`、`sigma` |

- 代码结构：`runOp` 的尾部调度（`union1` 起的全部新算子）抽取为静态
  `runOpExtended(...)`，避免 MSVC C1061 嵌套过深；后续新增大批算子应继续按组
  拆 helper，不要无限加长 if/else 链。
- 验证：`ctest` 10/10；`vision_ops selftest` **148 算子 0 failure**；
  - mask 文件脚本：`threshold/intersection/union2/difference/symm_difference/
    select_shape_proto` 全部 0 failure；
  - complement `vision_ops run` 输出补集（面积 -8192，region 标签图非零像素
    数与补集一致）；
  - 多图文件：`depth_from_focus`（3 层）、`select_grayvalues_from_channels`
    （3 通道+索引图）、`photometric_stereo`（3 图，albedo 输出）、
    `derivate_vector_field`（row/col 文件，divergence 输出）均 0 failure。
- 说明：`depth_from_focus` 目前要求 `images` 为 8-bit 单通道（库函数的约束）；
  `photometric_stereo` 支持 8U/16U/32F 输入并按 HALCON 缩放（1/255、1/65535、
  1）；`select_grayvalues_from_channels` 为 8-bit。

## 剩余未注册的 0 个

库内已有实现的 **148 个 HALCON 算子名已全部接入 `vision_ops`/GUI**。
原报告 55 个“未注册”中 `thinning` 是独立 Golay 算子（库内只有 `skeleton`
内部 IPThinning），已重新归类为未实现；因此实际可接线的库内算子为 54 个，
现已全部注册。

## 2D 核心第 1 批：Filters/Bit（2026-12-18）

库内已有实现注册阶段完成后，开始实现完全未实现的 2D 核心算子。第 1 批新增
Filters/Bit 8 个新实现：`bit_and`、`bit_or`、`bit_xor`、`bit_not`、
`bit_lshift`、`bit_rshift`、`bit_mask`、`bit_slice`。

- 实现：`src/filter/image_bitwise.h/.cpp`；分类“位运算”。
- 测试：`tests/image_bitwise_test.cpp` + `tests/data/bit_ops_golden.txt`
  （HALCON probe_bit_ops 的 164 条 golden），`vision_tests bitwise` 171 checks
  0 failure；`ctest` 11/11。
- 语义/探针细节见 [`BIT_OPS.md`](BIT_OPS.md)。
- 当前全量：156 注册 / 156 有实现 / 2060 未实现；2D 相关 1120。

## 2D 核心第 2 批：Filters/Arithmetic 第 1 组（2026-12-18）

新增 15 个新实现：`abs_image`、`invert_image`、`sqrt_image`、`min_image`、
`max_image`、`exp_image`、`log_image`、`pow_image`、`sin_image`、
`cos_image`、`tan_image`、`asin_image`、`acos_image`、`atan_image`、
`atan2_image`。

- 实现：`src/filter/image_arithmetic.h/.cpp`；分类“算术”。
- 测试：`tests/image_arithmetic_test.cpp` + `tests/data/arith_ops_golden.txt`
  （HALCON probe_arith_ops 的 70 条 golden，每条 16 个值）；
  `vision_tests arithmetic` 70 rows / 78 checks / 0 failure；`ctest` 12/12。
- 类型规则：abs（int1→byte）、invert、sqrt、min/max、exp/log/pow、
  sin/cos/tan/asin/acos/atan、atan2 的 HALCON 输入类型限制已按探针实现；
  Direction/Cyclic 暂不支持。
- 剩余 Arithmetic（7）：`add_image`、`sub_image`、`mult_image`、`div_image`、
  `abs_diff_image`、`scale_image`、`gamma_image`；随后在第 3 批完成。
- 本批完成时全量：171 注册 / 171 有实现 / 2045 未实现；2D 相关 1105。
- 语义/探针细节见 [`ARITH_OPS.md`](ARITH_OPS.md)。

## 2D 核心第 3 批：Filters/Arithmetic 第 2 组（2026-12-18）

补齐剩余 7 个 Arithmetic 算子：`add_image`、`sub_image`、`mult_image`、
`div_image`、`abs_diff_image`、`scale_image`、`gamma_image`。

- 实现：`src/filter/image_arithmetic.h/.cpp`；分类“算术”。
- 类型：同类型 byte/int1/int2/uint2/int4/real；`add_image` 支持 HALCON 的
  byte+int2/uint2/int4、int2+int4、uint2+int4 混合类型（双方向）；
  `gamma_image` 仅 byte/uint2/real。
- 测试：golden 扩展为 148 条 ops + 8 条 AddImage 混合类型；`arithmetic` 测试
  148 ops rows（13 条非 byte 整数舍入行）/ 8 mix rows / 169 checks / 0 failure。
- 整数舍入：byte 精确；非 byte 整数受 HALCON 类型相关舍入/定点路径影响，
  统一 round-half-up 实现下最多 ±1；real 以 1e-5 相对容差比较。
- 当前全量：178 注册 / 178 有实现 / 2038 未实现；2D 相关 1098。
- 细节见 [`ARITH_OPS.md`](ARITH_OPS.md)。

## 2D 核心第 4 批：Filters/Enhancement + 固定核边缘 + mirror（2026-12-19）

新增 8 个算子：`scale_image_max`、`equ_histo_image`、`emphasize`、
`illuminate`、`mirror_image`、`prewitt_amp`、`kirsch_amp`、`roberts`。

- 实现：`src/filter/image_enhancement.*`、`src/filter/fixed_edge_filters.*`；
  分类“滤波器”/“图像”/“边缘”。
- 测试：`tests/image_filter_extra_test.cpp` +
  `tests/data/enhance_ops_golden.txt`（28 条）、
  `tests/data/edge_ops_golden.txt`（15 条）；
  `vision_tests enhance` 43 golden rows / 57 checks / 0 failure；`ctest` 13/13。
- 已知差异：`scale_image_max` 对非 real 整数、`illuminate` 个别值最多 ±1；
  `prewitt_amp`/`kirsch_amp`/`roberts`、`equ_histo_image`、`emphasize`、
  `mirror_image` 逐值一致。`illuminate` 的 int2/uint2 val 实测为全图均值
  （非文档字面 median），byte val=128。
- 尚未纳入：Direction 版边缘算子、`frei_amp`/`robinson_amp`（边界/归一化
  细节待确认）、`highpass_image`（非对称 mask 待确认）。
- 当前全量：186 注册 / 186 有实现 / 2030 未实现；2D 相关 1090。
- 细节见 [`FILTER_ENHANCE_EDGE.md`](FILTER_ENHANCE_EDGE.md)。

## 2D 核心第 5 批：Image/Creation、Access、Format（2026-12-19）

新增 11 个算子：`copy_image`、`get_image_size`、`get_image_type`、
`gen_image_const`、`gen_image_proto`、`gen_image_gray_ramp`、
`change_format`、`crop_part`、`get_grayval`、`set_grayval`、
`region_to_label`。

- 实现：`src/filter/image_ops.h/.cpp`；分类“图像”；`region_to_label`
  的 ops 输入类型为 `Regions`。
- 探针：`apps/probe/probe_image_ops.cpp`、`probe_grayval.cpp`；
  `tests/data/halcon_change_*.txt`、`halcon_crop_*.txt`、`halcon_ramp_*.txt`、
  `halcon_setgrayval.txt`、`halcon_region_label_byte.txt`。
- 测试：`tests/image_access_test.cpp`，命令 `vision_tests imageops`，
  43 checks / 0 failure；`ctest` 14/14。
- 关键语义：gen_image_const 全 0；set_grayval 向 0 截断后按位宽回绕；
  region_to_label 标签 1..n、背景 0、byte 按 256 取模；crop_part/change_format
  越界区域为 0（图像不保存 domain）。
- 类型限制：单通道 byte/int1/int2/uint2/int4/real；int8/complex/direction/
  cyclic/vector field、多通道以及指针/多图操作未实现。
- 当前全量：197 注册 / 197 有实现 / 2019 未实现；2D 相关 1079。
- 细节见 [`IMAGE_ACCESS_OPS.md`](IMAGE_ACCESS_OPS.md)。

## 2D 核心第 6 批：Regions/Creation + Access（2026-12-19）

新增 7 个算子：`gen_empty_region`、`gen_checker_region`、`gen_grid_region`、
`gen_region_runs`、`label_to_region`、`get_region_points`、`get_region_runs`。

- 实现：`src/region/region_creation.*`；分类“区域生成”/“区域”。
- 探针：`apps/probe/probe_region_create.cpp`；mask/runs/points dump 存入
  `tests/data/halcon_regcreate_*`。
- 测试：`tests/region_create_test.cpp`，命令 `vision_tests regioncreate`，
  21 checks / 0 failure；`ctest` 15/15。
- 语义：checker 左上为白、黑格属于 region；grid 从 0 起取步长倍数并返回
  单 region；label_to_region 按灰度值升序且包含 0 区域；runs/points 按
  行优先归一化；ops 文本输出前 256 项截断。
- 未实现：gen_circle_sector/gen_ellipse_sector、gen_region_hline、
  gen_region_polygon_xld/gen_region_contour_xld、gen_region_histo、
  gen_random_region(s)、get_region_polygon/get_region_convex。
- 当前全量：204 注册 / 204 有实现 / 2012 未实现；2D 相关 1072。
- 细节见 [`REGION_CREATE_OPS.md`](REGION_CREATE_OPS.md)。

## 2D 核心第 7 批：XLD Access + 点云特征（2026-12-19）

新增 7 个算子：`get_contour_xld`、`contour_point_num_xld`、
`test_closed_xld`、`smallest_rectangle1_xld`、`area_center_points_xld`、
`circularity_xld`、`compactness_xld`。

- 实现：`src/region/xld_access.*`；分类“特征”；ops 输入类型 `Contour`。
- 探针：`apps/probe/probe_xld_access.cpp`（open/closed/circle 三条轮廓）；
  点文件与 golden 在 `tests/data/halcon_xld_*` 与
  `tests/data/xld_access_golden.txt`。
- 测试：`tests/xld_access_test.cpp`，命令 `vision_tests xldaccess`，
  20 checks / 0 failure；`ctest` 16/16。
- 关键公式：闭合判定按首末点相等；area_center_points 的 area=点数（闭合去
  重复末点）；circularity=F/(π*max²)；compactness=L²/(4πF)，其中开放轮廓
  自动闭合。
- 未实现：orientation_points_xld（需再确认最远点 π 调整）、属性
  query/get、smallest_circle/diameter/moments 等，以及 XLD Creation。
- 当前全量：211 注册 / 211 有实现 / 2005 未实现；2D 相关 1065。
- 细节见 [`XLD_ACCESS_OPS.md`](XLD_ACCESS_OPS.md)。

## 2D 核心第 8 批：XLD Creation + 属性访问（2026-12-19）

新增 7 个算子：`gen_contour_polygon_xld`、`gen_cross_contour_xld`、
`gen_rectangle2_contour_xld`、`query_contour_attribs_xld`、
`query_contour_global_attribs_xld`、`get_contour_attrib_xld`、
`get_contour_global_attrib_xld`。

- 实现：`src/region/xld_creation.*`、`src/region/xld_access.*`；分类“特征”。
- 探针：`apps/probe/probe_xld_create.cpp`、`probe_xld_attrib.cpp`；
  golden：`tests/data/halcon_xld_cross*/rect*/poly*.points.txt` 与
  `halcon_xld_attr_*`。
- 测试：`tests/xld_creation_test.cpp`，命令 `vision_tests xldcreate`，
  16 checks / 0 failure；`ctest` 17/17。
- 语义：cross 5 点开轮廓（v1/v2 公式、Size/2）；rectangle2 5 点闭合且按
  -Phi 旋转；属性 query/get 按轮廓顺序，缺失属性抛错；ops 文本值最多前
  256 项。
- 未实现：gen_circle/ellipse_contour_xld、rounded polygon、NURBS、
  parallels、orientation/elliptic_axis_points、属性写入等。
- 当前全量：218 注册 / 218 有实现 / 1998 未实现；2D 相关 1058。
- 细节见 [`XLD_CREATION_OPS.md`](XLD_CREATION_OPS.md)。

## 2D 核心第 9 批：Matching 模型管理层（2026-12-19）

新增 11 个算子：`get_shape_model_origin`、`set_shape_model_origin`、
`get_shape_model_params`、`clear_shape_model`、`get_ncc_model_origin`、
`set_ncc_model_origin`、`get_ncc_model_params`、`clear_ncc_model`、
`get_deformable_model_origin`、`set_deformable_model_origin`、
`clear_deformable_model`。

- 实现：`apps/ops/ops_registry.cpp` 的进程内模型 store；分类“匹配”，
  `handle=0` 表示最近创建的对应类型模型。
- 探针：`apps/probe/probe_match_manage.cpp`；输出在
  `tests/data/halcon_match_*`。
- 测试：新增 `vision_ops_model_test`（`tests/ops_model_manage_test.cpp`），
  CTest `ops_model_manage`，29 checks / 0 failure；`ctest` 18/18。
- 语义：origin 相对模板 domain 质心（本库按整图模板中心记录）；
  默认 (0,0)；clear 后 getter 失效；shape/NCC params 与 HALCON 探针一致。
- 未实现：deformable params、get_shape_model_contours、
  get_ncc_model_region、set_*_param、read/write/serialize 等。
- 当前全量：229 注册 / 229 有实现 / 1987 未实现；2D 相关 1047。
- 细节见 [`MATCH_MODEL_MANAGE_OPS.md`](MATCH_MODEL_MANAGE_OPS.md)。

## 2D 核心第 10 批：XLD 形状特征（2026-12-19）

新增 10 个算子：`elliptic_axis_points_xld`、`orientation_points_xld`、
`eccentricity_points_xld`、`elliptic_axis_xld`、`eccentricity_xld`、
`height_width_ratio_xld`、`convexity_xld`、`smallest_circle_xld`、
`diameter_xld`、`test_self_intersection_xld`。

- 实现：`src/region/xld_shape_features.*`；分类“特征”。
- 探针：`apps/probe/probe_xld_features2.cpp`；golden
  `tests/data/xld_shape_golden.txt`（42 行）；输入点集复用
  `halcon_xld_open/closed/circle.points.txt` + nonconvex/bowtie。
- 测试：`tests/xld_shape_test.cpp`，命令 `vision_tests xldshape`，
  42 checks / 0 failure；`ctest` 19/19。
- 关键公式：点云/面积椭圆轴、`eccentricity_xld` 三特征、
  `convexity=area/hull`、height/width/ratio、最小包围圆、最大点距、
  自交检测；点云闭合时去掉重复末点。
- 限制：近圆 diameter 端点可有等价多解（测试对 circle 只比 Diameter）；
  rectangularity、moments 等未实现。
- 当前全量：239 注册 / 239 有实现 / 1977 未实现；2D 相关 1037。
- 细节见 [`XLD_SHAPE_OPS.md`](XLD_SHAPE_OPS.md)。

## 2D 核心第 11 批：XLD 圆/转换 + Region + Image paint（2026-12-19）

新增 6 个算子：`gen_circle_contour_xld`、`gen_region_contour_xld`、
`gen_region_polygon_xld`、`get_region_convex`、`paint_region`、
`overpaint_region`。

- 实现：`src/region/xld_creation.*`、`region_creation.*`、
  `region_primitives.*`、`src/filter/image_ops.*`；分类“特征/区域生成/区域/图像”。
- 探针：`probe_xld_circle_ellipse`、`probe_region_xld_convert`、
  `probe_region_line`、`probe_paint_region`；golden 在
  `tests/data/halcon_ce_*`、`halcon_regxldconv_*`、`halcon_paint_*`。
- 测试：`vision_tests xldregion` 17 checks / 0 failure；`ctest` 20/20。
- 语义要点：圆轮廓按弦长步长+有向跨度采样；contour→region 坐标圆整后
  Bresenham；polygon→region 用亚像素边插值后按行填充（二者不能混用）；
  get_region_convex 从最上行最右点开始反向遍历并重复首点；paint margin
  用 inner 边界、Grayval 四舍五入饱和。
- 未实现：gen_ellipse_contour_xld、gen_region_hline/histo、领域 sector、
  get_region_polygon、paint 的 region 数组/多通道/Grayval 元组。
- 当前全量：245 注册 / 245 有实现 / 1971 未实现；2D 相关 1031。
- 细节见 [`XLD_REGION_PAINT_OPS.md`](XLD_REGION_PAINT_OPS.md)。

## 2D 核心第 12 批：独立区域特征算子（2026-12-19）

新增 19 个算子：`area_holes`、`circularity`、`compactness`、
`connect_and_holes`、`contlength`、`convexity`、`eccentricity`、
`euler_number`、`height_width_ratio`、`moments_region_2nd`、
`moments_region_2nd_invar`、`moments_region_2nd_rel_invar`、
`moments_region_3rd`、`moments_region_3rd_invar`、
`moments_region_central`、`moments_region_central_invar`、
`orientation_region`、`rectangularity`、`roundness`。

- 实现：`src/region/region_features.*` 新增 `regionFeatureOperator`；
  ops 输入类型 `Regions`，分类“特征”，支持区域数组。
- 探针：`apps/probe/probe_region_feature_ops.cpp`（矩形、带孔矩形、L 形）；
  golden：`tests/data/halcon_region_feature_ops.txt`（57 行）。
- 测试：`tests/region_feature_ops_test.cpp`，命令 `vision_tests regionfeature`，
  57 checks / 0 failure；`ctest` 21/21。
- 当前全量：264 注册 / 264 有实现 / 1952 未实现；2D 相关 1012。
- 细节见 [`REGION_FEATURE_OPS.md`](REGION_FEATURE_OPS.md)。

## 2D 核心第 13 批：Transformations/2D hom_mat2d（2026-12-19）

新增 18 个算子：`hom_mat2d_identity`、`hom_mat2d_translate(_local)`、
`hom_mat2d_rotate(_local)`、`hom_mat2d_scale(_local)`、
`hom_mat2d_slant(_local)`、`hom_mat2d_reflect(_local)`、
`hom_mat2d_compose`、`hom_mat2d_invert`、`hom_mat2d_transpose`、
`hom_mat2d_determinant`、`hom_mat2d_to_affine_par`、
`affine_trans_point_2d`、`affine_trans_pixel`。

- 实现：`src/common/hom_mat2d.*`；ops 分类“变换”。
- 探针：`probe_hom_mat2d_golden.cpp`；golden 40 条。
- 测试：`vision_tests transforms` 40 checks / 0 failure；`ctest` 22/22。
- 语义：6 元组 `[a,b,Tx,c,d,Ty]`；global 左乘/local 右乘；transpose
  返回 9 元组；affine_trans_pixel 使用 ±0.5 像素中心规则。
- 限制：ops 以 Image 占位输入；`vector_*`、projective、serialize 未实现。
- 当前全量：282 注册 / 282 有实现 / 1934 未实现；2D 相关 994。
- 细节见 [`HOM_MAT2D_OPS.md`](HOM_MAT2D_OPS.md)。

## 2D 核心第 14 批：Tools/Geometry（2026-12-19）

新增 14 个算子：`angle_lx`、`angle_ll`、`line_orientation`、
`line_position`、`distance_pp`、`distance_pl`、`distance_ps`、
`distance_ss`、`distance_sl`、`projection_pl`、`intersection_lines`、
`intersection_segments`、`intersection_segment_line`、`get_points_ellipse`。

- 实现：`src/common/geometry.*`；ops 分类“几何”。
- 探针：`probe_geometry_ops.cpp`、`probe_geometry_details.cpp`；
  golden `tests/data/halcon_geometry_golden.txt`（81 行）。
- 测试：`vision_tests geometryops` 43 checks / 0 failure；`ctest` 23/23。
- 语义：角度为图像数学正方向；距离区分点到线段/线段-线段/线段-直线；
  交点结果返回完整 Row/Col 元组及 overlap 标志；椭圆点包含旋转与半径语义。
- 限制：ops 以 Image 占位输入；Region/Contour 几何与距离变换家族未实现。
- 当前全量：296 注册 / 296 有实现 / 1920 未实现；2D 相关 980。
- 细节见 [`GEOMETRY_OPS.md`](GEOMETRY_OPS.md)。

## 2D 核心第 15 批：Image/Features + Image/Creation（2026-12-19）

新增 11 个算子：`gray_histo_abs`、`gray_histo_range`、
`gray_projections`、`area_center_gray`、`elliptic_axis_gray`、
`entropy_gray`、`moments_gray_plane`、`plane_deviation`、
`gen_image_surface_first_order`、`gen_image_surface_second_order`、
`region_to_mean`。

- 实现：`src/filter/image_ops.*`。
- 探针：`probe_image_features.cpp`；golden 24 行。
- 测试：`vision_tests imagefeatures` 24 checks / 0 failure；`ctest` 24/24。
- 语义：灰度直方图量化/范围桶；按行/列投影（空行/列 -1）；灰度加权矩、
  熵/各向异性、平面拟合与偏差；一阶/二阶曲面生成；区域均值填充。
- 限制：`gray_projections` 的 rectangle 模式未实现；
  `get_grayval_interpolated`、`fit_surface_*`、`gray_features`、
  `select_gray`、cooc/histo_2dim 等未实现。
- 当前全量：307 注册 / 307 有实现 / 1909 未实现；2D 相关 969。
- 细节见 [`IMAGE_FEATURE_OPS.md`](IMAGE_FEATURE_OPS.md)。

## 2D 核心第 16 批：Filters/Smoothing 矩形核（2026-12-19）

新增 5 个算子：`median_rect`、`rank_rect`、`sigma_image`、`mean_sp`、
`eliminate_sp`。

- 实现：`src/filter/smoothing_ops.*`。
- 探针：`probe_smoothing_ops.cpp`；golden 11 行。
- 测试：`vision_tests smoothing` 11 checks / 0 failure；`ctest` 25/25。
- 语义：所有矩形核边界为镜像；`sigma_image` 使用样本标准差；
  `eliminate_sp` 替换值为 `floor(mean)+1`（探针确认的 HALCON 行为）。
- 限制：其余 14 个 Smoothing 算子未实现；偶数 mask 不自动提升到奇数；
  reduced-domain 行为未复刻。
- 当前全量：312 注册 / 312 有实现 / 1904 未实现；2D 相关 964。
- 细节见 [`SMOOTHING_OPS.md`](SMOOTHING_OPS.md)。

## 2D 核心第 17 批：Region/Contour 几何距离（2026-12-19）

新增 6 个算子：`distance_pr`、`distance_lr`、`distance_sr`、
`distance_pc`、`distance_lc`、`distance_sc`。

- 实现：`src/region/region_contour_distance.*`；ops 分类“几何”。
- 探针：`probe_distance_rc.cpp`；golden 17 行。
- 测试：`vision_tests distancerc` 17 checks / 0 failure；`ctest` 26/26。
- 语义：点到区域像素距离（区域内 min=0）；区域到直线/线段距离范围；
  点到轮廓、直线到轮廓、线段到轮廓的最小/最大距离；`distance_pc`
  多测试点逐点输出。
- 限制：offline ops 仅单个 Region；未实现 distance_cc/rr 系列、轮廓/圆交点、
  area_intersection_rectangle2、XLD 距离变换家族；Region 运算逐像素。
- 当前全量：318 注册 / 318 有实现 / 1898 未实现；2D 相关 958。
- 细节见 [`REGION_CONTOUR_DISTANCE_OPS.md`](REGION_CONTOUR_DISTANCE_OPS.md)。

## 2D 核心第 18 批：XLD 点/矩特征（2026-12-19）

新增 4 个算子：`moments_xld`、`moments_points_xld`、`test_xld_point`、
`select_xld_point`。

- 实现：`src/region/xld_shape_features.*`、`src/region/xld_features.*`。
- 探针：`probe_xld_features3.cpp`；golden 21 行。
- 测试：`vision_tests xldpoint` 22 checks / 0 failure；`ctest` 27/27。
- 语义：面积二阶矩（M11/M20/M02）按 Green 定理；点云矩非归一化且闭合
  重复末点不计权；点在轮廓内采用偶奇射线法；边界点不做统一 inside 特判；
  test 输出按逐点/逐轮廓/等长配对规则。
- 限制：自相交轮廓与点数/轮廓数不等异常未逐项对拍；其余 11 个
  XLD/Features 算子（moments_any、angle、rectangularity、dist_* 等）未实现。
- 当前全量：322 注册 / 322 有实现 / 1894 未实现；2D 相关 954。
- 细节见 [`XLD_POINT_MOMENT_OPS.md`](XLD_POINT_MOMENT_OPS.md)。

## 2D 核心第 19 批：Regions 剩余特征（2026-12-19）

新增 5 个算子：`get_region_index`、`select_region_point`、
`runlength_distribution`、`runlength_features`、`diameter_region`。

- 实现：`src/region/region_ops.*`、`region_features.*`。
- 探针：`probe_region_misc.cpp`；golden 35 行。
- 测试：`vision_tests regionmisc` 35 checks / 0 failure；`ctest` 28/28。
- 语义：1-based 多命中索引；游程前景/背景直方图；KFactor/LFactor/
  MeanLength/Bytes（Bytes=6*NumRuns+288）；直径端点按列/行规范化。
- 限制：未实现 find_neighbors、get_region_thickness、hamming_distance(_norm)、
  select_region_spatial、spatial_relation；空区域/更多 tie-break 未逐项对拍。
- 当前全量：327 注册 / 327 有实现 / 1889 未实现；2D 相关 949。
- 细节见 [`REGION_MISC_OPS.md`](REGION_MISC_OPS.md)。

## 2D 核心第 20 批：Segmentation/Thresholding 局部极值（2026-12-19）

新增 7 个算子：`local_max`、`local_min`、`plateaus`、
`plateaus_center`、`lowlands`、`lowlands_center`、`zero_crossing`。

- 实现：`src/region/segmentation_ops.*`；新增 ops 分类“分割”。
- 探针：`probe_threshold_ops.cpp`；golden 31 行。
- 测试：`vision_tests segmentation` 31 checks / 0 failure；`ctest` 29/29。
- 语义：local_max/min 严格 8 邻域且包含边界；plateaus/lowlands 要求完整
  8 邻域（边界排除）、候选按 8 邻域连通；重心为质心 half-away 单像素；
  zero_crossing 为自身 0 或存在符号相反的 4 邻域（零邻域不算）。
- 限制：未处理 domain 与 4 邻域 set_system；未实现 var_threshold、
  dual_threshold、nonmax_suppression_*、auto_threshold、histo_to_thresh、
  watersheds/regiongrowing 等。
- 当前全量：334 注册 / 334 有实现 / 1882 未实现；2D 相关 942。
- 细节见 [`SEGMENTATION_LOCAL_EXTREMA_OPS.md`](SEGMENTATION_LOCAL_EXTREMA_OPS.md)。

## 2D 核心第 21 批：XLD 几何变换/闭合/端点裁剪（2026-12-19）

新增 5 个算子：`affine_trans_contour_xld`、`affine_trans_polygon_xld`、
`projective_trans_contour_xld`、`close_contours_xld`、
`clip_end_points_contours_xld`。

- 实现：`src/region/xld_transform_ops.*`；ops 分类“变换”。
- 探针：`probe_xld_transform_ops.cpp`；golden 15 行。
- 测试：`vision_tests xldtransform` 15 checks / 0 failure；`ctest` 30/30。
- 语义：仿射/投影采用像素坐标 +0.5/-0.5；close 追加首点并保持已闭合
  轮廓不变；clip 支持 num_points/length，按两端移除且不插值。
- 限制：XldCont 不区分 contour/polygon；未实现 crop/clip_contours、
  sort_contours、polar/projective 变体、XLD 集合运算等。
- 当前全量：339 注册 / 339 有实现 / 1877 未实现；2D 相关 937。
- 细节见 [`XLD_TRANSFORM_OPS.md`](XLD_TRANSFORM_OPS.md)。

## 2D 核心第 22 批：Matching 多模型查找（2026-12-19）

新增 4 个算子：`find_shape_models`、`find_scaled_shape_models`、
`find_aniso_shape_models`、`find_ncc_models`。

- 实现：`apps/ops/ops_registry.cpp` 中的 `runOpAuxPluralMatching`。
- 探针：`probe_find_models.cpp`；输出存
  `tests/data/halcon_matching_plural_probe.txt`。
- 测试：扩展 `ops_model_manage` 到 49 checks / 0 failure；`ctest` 30/30。
- 语义：NumMatches 为跨模型全局合计；输出 Model 为 ModelIDs 下标；
  本实现再输出 handle；等分按句柄降序；空当前模型返回空结果。
- 限制：不支持逐模型参数元组；未严格校验模型类型；其余 shape/NCC
  模型管理/序列化/XLD 模型算子未实现。
- 当前全量：343 注册 / 343 有实现 / 1873 未实现；2D 相关 933。
- 细节见 [`MATCHING_PLURAL_OPS.md`](MATCHING_PLURAL_OPS.md)。

## 2D 核心第 23 批：图像统计/增强滤波（2026-12-19）

新增 4 个算子：`highpass_image`、`deviation_image`、`entropy_image`、
`lut_trans`。

- 实现：`src/filter/image_stat_filters.*`；新增 ops 分类“纹理”。
- 探针：`probe_enhancement_filters.cpp`、`probe_entropy_patterns.cpp`；
  golden 2 份（5×5 斜坡 5 组输出 + 10 种熵分布）。
- 测试：`vision_tests imagestat` 15 checks / 0 failure；`ctest` 31/31。
- 语义：highpass=original-mean_image+128；deviation 使用总体标准差×2、
  整数四舍五入、偶数窗口自动+1；entropy=clamp(round(H*32)-1)；lut 按
  类型与 LUT 长度规则映射，范围外为 0。
- 限制：uint2 highpass、deviation 非 byte、entropy 半整数、lut int2/uint2
  未逐类型探针对拍；其余增强/纹理算子未实现。
- 当前全量：347 注册 / 347 有实现 / 1869 未实现；2D 相关 929。
- 细节见 [`IMAGE_STAT_FILTER_OPS.md`](IMAGE_STAT_FILTER_OPS.md)。

## 2D 核心第 24 批：Tools/Geometry 交集（2026-12-19）

新增 4 个算子：`intersection_line_circle`、`intersection_segment_circle`、
`intersection_circles`、`area_intersection_rectangle2`。

- 实现：`src/common/geometry.*` 及几何 ops helper。
- 探针：`probe_geometry_intersections.cpp`；golden 39 行。
- 测试：`vision_tests geomintersect` 29 checks / 0 failure；`ctest` 32/32。
- 语义：直线/线段-圆支持正负圆弧与整圆；输出先 `base+perp` 后
  `base-perp`；同心同半径圆弧按共同弧返回 `IsOverlapping=1` 和端点
  （整圆/包含/部分重叠分别对拍）；矩形交集用凸多边形裁剪。
- 限制：标量接口；多共同弧段、负向整圆的边界差异、零/负半边长报错
  语义未完全覆盖；其余 Tools/Geometry 算子未实现。
- 当前全量：351 注册 / 351 有实现 / 1865 未实现；2D 相关 925。
- 细节见 [`GEOMETRY_INTERSECTION_OPS.md`](GEOMETRY_INTERSECTION_OPS.md)。

## 2D 核心第 25 批：亚像素灰度访问（2026-12-19）

新增 2 个算子：`get_grayval_interpolated`、`get_grayval_contour_xld`。

- 实现：`src/filter/image_interpolation.*`。
- 探针：`probe_grayval_interpolated.cpp`；golden 6 组（3 插值 × 12 点 +
  3 插值 × 5 点轮廓）。
- 测试：`vision_tests grayval` 57 数值检查 / 0 failure；`ctest` 33/33。
- 语义：bilinear 4 邻域；bicubic 16 邻域 Keys a=-0.5；边界 clamp；
  bicubic_clipped 裁剪到图像类型范围；输出 float 序列；不处理 domain。
- 限制：Complex 不支持；Direction/Cyclic 按 byte；上界 clipped 未单独
  探针；轮廓数组/闭合轮廓未逐项对拍。
- 当前全量：353 注册 / 353 有实现 / 1863 未实现；2D 相关 923。
- 细节见 [`GRAYVAL_INTERPOLATION_OPS.md`](GRAYVAL_INTERPOLATION_OPS.md)。

## 2D 核心第 26 批：var_threshold / prewitt_dir（2026-12-19）

新增 2 个算子：`var_threshold`、`prewitt_dir`；并修正
`highpass_image` 的 uint2 偏移量为 32767。

- 实现：`src/region/var_threshold.*`、`src/filter/fixed_edge_filters.*`；
  highpass 修正位于 `src/filter/image_stat_filters.cpp`。
- 探针：`probe_threshold_segmentation.cpp`、`probe_edge_ops.cpp`。
- 测试：`vision_tests varthreshold` 8 checks、`vision_tests prewittdir`
  8 checks（含 highpass byte/uint2），`ctest` 35/35。
- 语义：var_threshold 使用局部总体标准差与 reflect-101，偶数掩膜 +1，
  light/dark/equal/not_equal 按探针；prewitt_dir 幅度同 prewitt_amp，
  方向为 atan2(B,A) 按 2 度量化（含 0.3 度经验偏置，零梯度为 255）。
- 限制：dual_threshold 的负区域/region-array 返回行为待查；
  kirsch_dir/frei_dir/robinson_dir/sobel_dir、frei_amp/robinson_amp、
  laplace_of_gauss 等未实现。
- 当前全量：355 注册 / 355 有实现 / 1861 未实现；2D 相关 921。
- 细节见 [`VAR_THRESHOLD_PREWITT_DIR_OPS.md`](VAR_THRESHOLD_PREWITT_DIR_OPS.md)。

## 2D 核心第 27 批：fit_surface 一/二阶曲面拟合（2026-12-19）

新增 2 个算子：`fit_surface_first_order`、`fit_surface_second_order`。

- 实现：`src/filter/fit_surface.*`；ops 输入类型为 Regions。
- 探针：`probe_fit_surface.cpp`；golden 12 行。
- 测试：`vision_tests fitsurface` 12 checks / 0 failure；`ctest` 36/36。
- 语义：一阶/二阶参数顺序由探针确认；支持 regression/huber/tukey，
  IRLS 使用 MAD 尺度与小截断因子；干净与离群输入均与 HALCON 对齐
  （测试 1e-3 容差）。
- 限制：HALCON 文档类型之外还接受了 int2/int4；区域越出图像裁剪语义
  未单独探针；其余 Image/Features 算子（select_gray、gray_features、
  cooc、histo_2dim 等）未实现。
- 当前全量：357 注册 / 357 有实现 / 1859 未实现；2D 相关 919。
- 细节见 [`FIT_SURFACE_OPS.md`](FIT_SURFACE_OPS.md)。

## 2D 核心第 28 批：XLD 轮廓求交（2026-12-19）

新增 3 个算子：`intersection_line_contour_xld`、
`intersection_segment_contour_xld`、`intersection_circle_contour_xld`。

- 实现：`src/region/contour_intersections.*`。
- 探针：`probe_contour_intersections.cpp`；golden 23 行。
- 测试：`vision_tests contourint` 12 checks / 0 failure；`ctest` 37/37。
- 语义：逐段求交，结果按 Column 升序、Row 升序；line/segment 与轮廓
  共线时返回重叠端点并置 IsOverlapping；circle 版按圆弧过滤。
- 限制：退化直线（两端点相同）行为未复刻；多轮廓/多段重叠顺序、
  顶点去重、闭合标志边界未逐项探针。
- 当前全量：360 注册 / 360 有实现 / 1856 未实现；2D 相关 916。
- 细节见 [`CONTOUR_INTERSECTION_OPS.md`](CONTOUR_INTERSECTION_OPS.md)。

## 2D 核心第 29 批：gray_features / select_gray（2026-12-19）

新增 2 个算子：`gray_features`、`select_gray`；同时修正共享原语
`min_max_gray` 的中心秩取值。

- 实现：`src/filter/gray_region_features.*`；修正位于
  `src/filter/image_ops.cpp`。
- 探针：`probe_gray_features.cpp`、`probe_minmax_trim.cpp`；golden
  32 行。
- 测试：`vision_tests grayfeatures` 32 checks / 0 failure；现有
  `vision_tests region` 通过；`ctest` 38/38。
- 语义：支持 18 个灰度特征，按区域优先输出；select_gray 的
  Min/Max 与 Features 等长、端点包含、and/or、min/max 字符串界限；
  fuzzy_entropy/fuzzy_perimeter 未实现；entropy/anisotropy 仅 byte。
- 修正：min_max_gray 的 trim 取 round；2*trim >= n 时第二个秩为
  n-trim；例如 n=9/Percent=50 从 23 修正为 22。
- 当前全量：362 注册 / 362 有实现 / 1854 未实现；2D 相关 914。
- 细节见 [`GRAY_FEATURES_OPS.md`](GRAY_FEATURES_OPS.md)。

## 2D 核心第 30 批：灰度共生矩阵（2026-12-19）

新增 3 个算子：`gen_cooc_matrix`、`cooc_feature_image`、
`cooc_feature_matrix`。

- 实现：`src/filter/cooc.*`；ops 分类“纹理”。
- 探针：`probe_cooc.cpp`；golden 26 条。
- 测试：`vision_tests cooc` 31 checks / 0 failure；`ctest` 39/39。
- 语义：LdGray 为位深（矩阵 2^LdGray）；byte 灰度取高 LdGray 位；
  方向偏移 0=(0,+1)、45=(+1,-1)、90=(+1,0)、135=(+1,+1)；
  配对像素可以跨出区域边界但必须在图像内；每个区域一张对称归一化
  矩阵；四特征按标准 GLCM 公式，mean 方向对四方向结果取平均。
- 限制：仅 byte；cooc_feature_matrix 只支持单张矩阵图像；空区域行为
  未探针。
- 当前全量：365 注册 / 365 有实现 / 1851 未实现；2D 相关 911。
- 细节见 [`COOC_OPS.md`](COOC_OPS.md)。

## 2D 核心第 31 批：XLD 额外特征（2026-12-19）

新增 3 个算子：`get_contour_angle_xld`、`get_regress_params_xld`、
`dist_rectangle2_contour_points_xld`。

- 实现：`src/region/xld_more_features.*`。
- 探针：`probe_xld_more_features.cpp`、`probe_xld_regress.cpp`；
  golden 20 行。
- 测试：`vision_tests xldmore` 22 checks / 0 failure；`ctest` 40/40。
- 语义：切向角窗口为 end=min(n-1,i+L)、start=max(0,end-2L)；
  mean 模式对相邻段角解缠后算术平均；regress 模式为 TLS 且方向以
  首末点弦定向；rel 为相邻 abs 角差。回归参数为全点 TLS，法向从原点
  指向直线，Deviation 为样本标准差。矩形距离为到旋转矩形**边界**的
  距离，ClippingEndPoints 丢弃首尾点。
- 限制：未实现 regress_contours_xld，故 get_regress_params_xld 不
  支持 HALCON 的稳健回归属性接口，且未强制 HALCON 的“先调用
  regress_contours_xld”前置要求；退化窗口/零弦等未探针。
- 当前全量：368 注册 / 368 有实现 / 1848 未实现；2D 相关 908。
- 细节见 [`XLD_MORE_FEATURES_OPS.md`](XLD_MORE_FEATURES_OPS.md)。

## 2D 核心第 32 批：XLD 任意阶矩（2026-12-19）

新增 2 个算子：`moments_any_xld`、`moments_any_points_xld`。

- 实现：`src/region/xld_moments_any.*`。
- 探针：`probe_moments_any.cpp`；golden 15 行（含重复标签，实际
  14 组唯一用例）。
- 测试：`vision_tests xldmoments` 14 checks / 0 failure；
  `ctest` 41/41。
- 语义：M(p,q)=∫row^p col^q dA 或 Σrow^p col^q；P 为行指数、Q 为
  列指数；输出按 (P,Q) 顺序与轮廓顺序；点云排除重复闭合末点。四种
  Mode：unnormalized、unnormalized_central、normalized、central；
  central 使用传入中心，normalized/central 除以 Area。面积矩用
  Green 定理按点序符号修正。
- 限制：ops 接口未暴露 HALCON 的 Area/Center/PointOrder 输入，改由
  `area_center_xld`/`area_center_points_xld` 自动计算；其他形状、
  交错轮廓、大指数未逐项探针。
- 当前全量：370 注册 / 370 有实现 / 1846 未实现；2D 相关 906。
- 细节见 [`XLD_MOMENTS_ANY_OPS.md`](XLD_MOMENTS_ANY_OPS.md)。

## 2D 核心第 33 批：vector_* 变换矩阵（2026-12-19）

新增 4 个算子：`vector_angle_to_rigid`、`vector_to_rigid`、
`vector_to_similarity`、`vector_to_hom_mat2d`。

- 实现：`src/common/vector_transforms.*`；分类“变换”。
- 探针：`probe_vector_transforms.cpp`；golden 11 行。
- 测试：`vision_tests vectortrans` 11 checks / 0 failure；`ctest`
  42/42。
- 语义：输出 `[a,b,Tx,c,d,Ty]`；vector_angle 使用角度差与
  t=p2-R*p1；rigid 使用二维 Procrustes 旋转；similarity 采用最小二乘
  均匀缩放；vector_to_hom_mat2d 为 6 参数仿射最小二乘。探针覆盖平移、
  旋转 90°、一般角度、2/3 点刚体、3 点相似、3/5 点仿射。
- 限制：未实现 vector_to_aniso 及投影/向量场变体；镜像、退化点集、
  更多噪声用例未逐项探针。
- 当前全量：374 注册 / 374 有实现 / 1842 未实现；2D 相关 902。
- 细节见 [`VECTOR_TRANSFORMS_OPS.md`](VECTOR_TRANSFORMS_OPS.md)。

## 2D 核心第 34 批：投影变换（2026-12-19）

新增 3 个算子：`vector_to_proj_hom_mat2d`、
`projective_trans_point_2d`、`projective_trans_pixel`。

- 实现：`src/common/projective_transforms.*`；分类“变换”。
- 探针：`probe_projective.cpp`、`probe_proj_sign.cpp`；golden 15 行。
- 测试：`vision_tests projective` 15 checks / 0 failure；`ctest`
  43/43。
- 语义：9 元组行优先投影矩阵；dlt 归一化 Frobenius 范数并令 h8>=0；
  normalized_dlt 用 Hartley 标准化后反标准化并令 h8<=0；点变换保持
  齐次坐标，像素变换加/减 0.5。H1-H5 探针覆盖 h8 正负、无投影项、
  整体符号和缩放。
- 限制：gold_standard、协方差传播、hom_vector_to_proj_hom_mat2d
  未实现；超定/退化点集未逐项探针。
- 当前全量：377 注册 / 377 有实现 / 1839 未实现；2D 相关 899。
- 细节见 [`PROJECTIVE_TRANSFORMS_OPS.md`](PROJECTIVE_TRANSFORMS_OPS.md)。

## 2D 核心第 35 批：fill_interlace / bandpass_image（2026-12-19）

新增 2 个算子：`fill_interlace`、`bandpass_image`。

- 实现：`src/filter/simple_filter_ops.*`；分类“滤波器”。
- 探针：`probe_simple_filters_more.cpp`；golden 14 行。
- 测试：`vision_tests simplefilters` 14 checks / 0 failure；`ctest`
  44/44。
- 语义：fill_interlace 五种 Mode：even/odd 用上下行平均（向下取整）、
  rmeven/rmodd 删奇偶行、switch 交换相邻行；bandpass_image 仅 lines
  5×5 核，边界 reflect-101，结果裁剪到类型范围。
- 限制：仅 byte/uint2；bandpass 仅 lines；`eliminate_min_max` 曾探针，
  但 Mode=3 median 在大平台邻域的结果无法用“包含中心的中值”解释，
  Mode=2 边界也与文档不同（镜像），因此暂未注册。
- 当前全量：379 注册 / 379 有实现 / 1837 未实现；2D 相关 897。
- 细节见 [`FILL_BANDPASS_OPS.md`](FILL_BANDPASS_OPS.md)。

## 2D 核心第 36 批：zoom_image_size / rotate_image（2026-12-19）

新增 2 个图像变换算子：`zoom_image_size`、`rotate_image`。

- 实现：`src/filter/zoom_image.*`、`src/filter/image_rotate.*`。
- 探针：`probe_image_transforms.cpp`；golden 9 行。
- 测试：`vision_tests imgtransforms` 9 checks / 0 failure；`ctest`
  45/45。
- 语义：zoom_image_size 复用 zoom_image_factor 的定点缩放；支持
  nearest_neighbor/bilinear/constant；rotate_image 对 0/90/180/270
  精确重排，其他角度绕中心逆映射，输出域为旋转矩形交集，支持
  nearest_neighbor/bilinear/constant。
- 限制：zoom_image_size 在非二进制比例（如 4×4→7×5）bilinear/
  constant 仍有 ±1 差异；rotate_image 45° nearest 在半像素 tie 上
  2/16 像素差异；两者均未实现 bicubic/weighted。
- 当前全量：381 注册 / 381 有实现 / 1835 未实现；2D 相关 895。
- 细节见 [`IMAGE_ZOOM_ROTATE_OPS.md`](IMAGE_ZOOM_ROTATE_OPS.md)。

## 2D 核心第 37 批：affine_trans_image 系列（2026-12-19）

新增 2 个算子：`affine_trans_image`、`affine_trans_image_size`。

- 实现：`src/filter/affine_image.*`；分类“变换”。
- 探针：`probe_affine_image.cpp`；golden 25 行。
- 测试：`vision_tests affineimage` 25 checks / 0 failure；`ctest`
  46/46。
- 语义：6 元组 HomMat2D（x=Row,y=Column）；输出像素中心逆映射后
  减 0.5；源域半开区间；nearest/bilinear/constant；AdaptImageSize
  按变换后输入域的最大坐标 `floor(max)+1` 扩展；显式尺寸版本共用
  相同映射。
- 限制：仅 nearest/bilinear/constant（无 bicubic/weighted）；constant
  在缩小场景的抗锯齿平均未实现；绕原点 90° 等极端 adapt 尺寸致
  HALCON #3121 的报错不复刻；仅 byte 探针。
- 当前全量：383 注册 / 383 有实现 / 1833 未实现；2D 相关 893。
- 细节见 [`AFFINE_TRANS_IMAGE_OPS.md`](AFFINE_TRANS_IMAGE_OPS.md)。

## 2D 核心第 38 批：XLD rectangularity / ellipse distance（2026-12-19）

新增 2 个 XLD 算子：`rectangularity_xld`、
`dist_ellipse_contour_points_xld`。

- 实现：`src/region/xld_shape_features.*`、
  `src/region/xld_more_features.*`；通用多边形交集
  `src/common/geometry.*`。
- 探针：`probe_rectangularity.cpp`、`probe_xld_features2.cpp`、
  `probe_ellipse_dist.cpp`；golden 10 + 6 行。
- 测试：`vision_tests rectxld` 10 checks、`ellipsedist` 6 checks，
  均 0 failure；`ctest` 48/48。
- 语义：rectangularity_xld 用 0.866 二阶矩半轴系数构造等效矩形，
  近圆（Ra/Rb≥0.95）做 3 轮方向 hill-climb；椭圆点距离使用几何
  正交距离、signed/unsigned 和 ClippingEndPoints。
- 限制：XldCont 使用 float 导致近各向同性形状的 Phi 有 1e-6 量级
  误差；只实现点距离，未实现 dist_ellipse_contour_xld 的其它模式。
- 当前全量：385 注册 / 385 有实现 / 1831 未实现；2D 相关 891。
- 细节见 [`XLD_RECT_ELLIPSE_OPS.md`](XLD_RECT_ELLIPSE_OPS.md)。

## 2D 核心第 39 批：dist_ellipse_contour_xld（2026-12-19）

新增 1 个 XLD 几何算子：`dist_ellipse_contour_xld`。

- 实现：`src/region/xld_more_features.*`。
- 探针：`probe_ellipse_contour.cpp`；golden 14 行。
- 测试：`vision_tests ellipsecontourdist` 14 checks / 0 failure；
  `ctest` 49/49。
- 语义：geometric 几何距离；algebraic 为 `|(u/a)^2+(v/b)^2-1|*b`；
  focpoints 为 `||P-F1|+|P-F2|-2a|`；bisec 为角平分线与椭圆交点
  的最小距离；先 ClippingEndPoints、再按 `round(k*(n-1)/(m-1))`
  均匀取 MaxNumPoints 点；SigmaDist 为样本标准差。
- 限制：MaxNumPoints 的 .5 平局取整、过大的剪裁、焦点/圆退化
  bisec 行为未全面探针。
- 当前全量：386 注册 / 386 有实现 / 1830 未实现；2D 相关 890。
- 细节见 [`DIST_ELLIPSE_CONTOUR_OPS.md`](DIST_ELLIPSE_CONTOUR_OPS.md)。

## 2D 核心第 40 批：sort_contours_xld / clip_contours_xld（2026-12-19）

新增 2 个 XLD 变换算子：`sort_contours_xld`、`clip_contours_xld`。

- 实现：`src/region/xld_transform_ops.*`。
- 探针：`probe_sort_contours.cpp`、`probe_clip_contours.cpp`；
  golden 20 + 6 组。
- 测试：`vision_tests sortcontours` 20 checks、`clipcontours` 6 checks，
  0 failure；另补既有 `zero_crossing`/`clip_region` 探针回归
  （13/14 checks）；`ctest` 53/53。
- 语义：sort 使用包围矩形参考角，按 row/column 主次坐标排序；
  clip 按 `[row1-0.5,row2+0.5)` 区域保留连续内点、分段、不插值。
- 限制：sort 的 `character` 模式未实现；clip 的闭合轮廓跨越边界时
  首尾合并等细节未覆盖。
- 当前全量：388 注册 / 388 有实现 / 1828 未实现；2D 相关 888。
- 细节见 [`XLD_SORT_CLIP_OPS.md`](XLD_SORT_CLIP_OPS.md)。

## 2D 核心第 41 批：projective_trans_image 系列（2026-12-19）

新增 2 个图像投影变换算子：`projective_trans_image`、
`projective_trans_image_size`。

- 实现：`src/filter/projective_image.*`。
- 探针：`probe_projective_image.cpp`；golden 32 组。
- 测试：`vision_tests projectiveimage` 32 checks / 0 failure；
  `ctest` 54/54。
- 语义：9 元组齐次矩阵逆映射；nearest 使用半开域
  `[-0.5,h-0.5)` 与向下半值取整；bilinear 使用
  `[0,h-1]` 闭域、clamp 四邻点、向下半值取整；AdaptImageSize
  对输入域四角正向投影取 `floor(max)+1`；显式尺寸版本共用映射。
- 限制：`TransformDomain=true` 未实现；仅 nearest/bilinear；
  未逐类型探针 uint2/real。
- 当前全量：390 注册 / 390 有实现 / 1826 未实现；2D 相关 886。
- 细节见
  [`PROJECTIVE_TRANS_IMAGE_OPS.md`](PROJECTIVE_TRANS_IMAGE_OPS.md)。

## 2D 核心第 42 批：polar_trans_image 系列（2026-12-19）

新增 2 个极坐标图像变换算子：`polar_trans_image_ext`、
`polar_trans_image_inv`。

- 实现：`src/filter/polar_image.*`。
- 探针：`probe_polar_image.cpp`；golden 8 组。
- 测试：`vision_tests polarimage` 8 checks / 0 failure；`ctest`
  55/55。
- 语义：ext 按 `(Height-1)/(Width-1)` 线性映射半径/角度，源坐标
  `row=Row-r*sin(a)`、`col=Column+r*cos(a)`；nearest 半开域/半值向上，
  bilinear 上界开区间；inv 按极坐标反算 `atan2` 与线性索引，
  完整圆 nearest 最后一列回绕到第0列。
- 限制：仅 nearest/bilinear；uint2/int2/real 未逐类型探针；部分弧/
  跨0角/Width=1 等退化未覆盖。
- 当前全量：392 注册 / 392 有实现 / 1824 未实现；2D 相关 884。
- 细节见 [`POLAR_TRANS_IMAGE_OPS.md`](POLAR_TRANS_IMAGE_OPS.md)。

## 2D 核心第 43 批：crop_contours_xld（2026-12-19）

新增 1 个 XLD 精确裁剪算子：`crop_contours_xld`。

- 实现：`src/region/xld_crop.cpp`。
- 探针：`probe_crop_contours.cpp`；golden 19 组。
- 测试：`vision_tests cropcontours` 19 checks / 0 failure；
  `ctest` 56/56。
- 语义：连续矩形精确求交并插入交点；切点保留单点轮廓；闭合输入
  首尾段循环合并；`CloseContours=true` 沿最短矩形周长闭合、输出
  从出口后首个角点开始；闭合轮廓包围裁剪矩形时返回矩形边界。
- 限制：边界闭合路径方向等分/多内段未覆盖；包围判定仅用矩形
  中心点；未复制点/全局属性。
- 当前全量：393 注册 / 393 有实现 / 1823 未实现；2D 相关 883。
- 细节见 [`CROP_CONTOURS_OPS.md`](CROP_CONTOURS_OPS.md)。

## 2D 核心第 44 批：mirror/move/transpose region（2026-12-19）

新增 3 个区域几何变换算子：`mirror_region`、`move_region`、
`transpose_region`。

- 实现：`src/region/region_transforms_ops.*`。
- 探针：`probe_region_transforms_masks.cpp`；golden 27 组。
- 测试：`vision_tests regiontransforms` 27 checks / 0 failure；
  `ctest` 57/57。
- 语义：mirror row/column 使用 `WidthHeight-1-coordinate`，diagonal
  交换行列；move 平移后按当前图像尺寸裁剪；transpose 绕点
  `(Row,Column)` 反射、丢弃负坐标但不按图像尺寸裁剪。
- 限制：负输入/补集区域、zoom/affine/projective/polar 区域变换未实现。
- 当前全量：396 注册 / 396 有实现 / 1820 未实现；2D 相关 880。
- 细节见 [`REGION_TRANSFORM_OPS.md`](REGION_TRANSFORM_OPS.md)。

## 2D 核心第 45 批：zoom/remove_noise/test_region_point（2026-12-19）

新增 3 个区域算子：`zoom_region`、`remove_noise_region`、
`test_region_point`。

- 实现：`src/region/region_more_ops.*`。
- 探针：`probe_region_more.cpp`、`probe_zoom_edge.cpp`；
  golden 13 组掩膜。
- 测试：`vision_tests regionmore` 17 checks / 0 failure；`ctest`
  58/58。
- 语义：zoom 用 `floor(out/scale)` 反查源像素，不按图像裁剪；
  remove_noise 保留具有 n_4/n_8/n_48 对应邻居的像素；点测试对
  点/区域数组做 OR，实数坐标内部取整。
- 限制：正比例 0.5/1.5/2.0 之外未探针；半值取整/补集/空区域等
  边界未全面覆盖。
- 当前全量：399 注册 / 399 有实现 / 1817 未实现；2D 相关 877。
- 细节见 [`REGION_MORE_OPS.md`](REGION_MORE_OPS.md)。

## 2D 核心第 46 批：eliminate_runs / affine_trans_region（2026-12-19）

新增 2 个区域算子：`eliminate_runs`、`affine_trans_region`。

- 实现：`src/region/region_more_ops.*`。
- 探针：`probe_eliminate_runs.cpp`、`probe_affine_region.cpp`；
  golden 4 + 5 组。
- 测试：`vision_tests regionmore2` 10 checks / 0 failure；`ctest`
  59/59。
- 语义：eliminate_runs 过滤长度 `<ElimShorter` 或 `>ElimLonger`
  的游程；affine_trans_region 支持 nearest_neighbor，逆仿射像素中心
  映射后取整查源区域，负输出丢弃；constant 暂抛错。
- 限制：constant 插值未实现；大范围/负坐标/精确 .5 取整等边界未
  全面探针；projective/polar 区域变换未实现。
- 当前全量：401 注册 / 401 有实现 / 1815 未实现；2D 相关 875。
- 细节见
  [`ELIMINATE_AFFINE_REGION_OPS.md`](ELIMINATE_AFFINE_REGION_OPS.md)。

## 2D 核心第 47 批：test_equal_region / test_subset_region（2026-12-19）

新增 2 个区域测试算子：`test_equal_region`、`test_subset_region`。

- 实现：`src/region/region_more_ops.*`。
- 探针：`probe_region_tests.cpp`；golden 10 组布尔结果。
- 测试：`vision_tests regiontests` 10 checks / 0 failure；`ctest`
  60/60。
- 语义：相等=双向差集为空；子集=Region1\Region2 为空；空集按集合
  语义。Ops 通过 `second_file` 提供第二操作数，当前仅单区域比较；
  多区域输入结果为 0。
- 限制：区域数组逐元素比较、补集语义、hamming 距离类算子未实现。
- 当前全量：403 注册 / 403 有实现 / 1813 未实现；2D 相关 873。
- 细节见 [`REGION_TEST_OPS.md`](REGION_TEST_OPS.md)。

## 2D 核心第 48 批：hamming_distance / hamming_distance_norm（2026-12-19）

新增 2 个区域距离算子：`hamming_distance`、
`hamming_distance_norm`。

- 实现：`src/region/region_more_ops.*`。
- 探针：`probe_hamming_distance.cpp`；golden 12 组。
- 测试：`vision_tests hammingdistance` 12 checks / 0 failure；
  `ctest` 61/61。
- 语义：距离=对称差面积；similarity=`1-d/(area1+area2)`，双空为
  0；norm 支持 center，重心差按 `floor(delta+0.5)` 取整平移 Region1。
- 限制：仅 center 归一化；Ops 仅单区域与 second_file 比较，区域数组
  逐元素输出未暴露；半值取整/补集未专门探针。
- 当前全量：405 注册 / 405 有实现 / 1811 未实现；2D 相关 871。
- 细节见 [`HAMMING_DISTANCE_OPS.md`](HAMMING_DISTANCE_OPS.md)。

## 2D 核心第 49 批：get_polygon_xld / get_lines_xld（2026-12-19）

新增 2 个 XLD Access 算子：`get_polygon_xld`、`get_lines_xld`。

- 实现：`src/region/xld_access.*`。
- 探针：`probe_get_polygon_xld.cpp`；golden 10 组。
- 测试：`vision_tests getpolygonxld` 20 checks / 0 failure；`ctest`
  62/62；既有 `xldaccess` 20、`xldcreate` 16 checks 通过。
- 语义：返回逐点坐标、相邻点长度/方向；phi=`atan2(dcol,drow)`
  归一化 `[0,π)`；末点 len/phi=0；闭合重复首点时重复点前的线段
  计入，lines 为 n-1 条。
- 限制：不区分 HALCON `HXLDPoly` 对象类型；文本输出；未实现
  `get_parallels_xld`；极端空/单点/零长度内部线段未专门探针。
- 当前全量：407 注册 / 407 有实现 / 1809 未实现；2D 相关 869。
- 细节见 [`XLD_ACCESS_OPS.md`](XLD_ACCESS_OPS.md)。

## 2D 核心第 50 批：local_threshold（2026-12-19）

新增 1 个 Segmentation/Threshold 算子：`local_threshold`。

- 实现：`src/region/segmentation_ops.*`。
- 探针：`probe_local_threshold*.cpp`；golden 8 组掩膜（4 图 × dark/light）。
- 测试：`vision_tests localthreshold` 8 checks / 0 failure；`ctest`
  63/63。
- 语义：`adapted_std_deviation`（Sauvola），窗口 mask_size×mask_size
  （偶数取下一个奇数）；reflect-101 边界；局部均值/总体标准差；
  `T=mean*(1+scale*(std/range-1))`；dark 选 `<T`，light 以
  maxGray 反转后按 dark；byte range 默认128，uint2 文档默认
  32767.5。
- 限制：仅 byte/uint2 单通道；仅 adapted_std_deviation；Op range
  默认128（uint2 需显式设置）；mask_size > 图像尺寸行为未专门探针。
- 当前全量：408 注册 / 408 有实现 / 1808 未实现；2D 相关 868。
- 细节见 [`LOCAL_THRESHOLD_OPS.md`](LOCAL_THRESHOLD_OPS.md)。

## 2D 核心第 51 批：hom_mat3d_project（2026-12-19）

新增 1 个 2D 变换算子：`hom_mat3d_project`。

- 实现：`src/common/hom_mat3d_project.*`。
- 探针：`probe_hom_mat3d_project.cpp`；golden 8 组。
- 测试：`vision_tests hommat3dproject` 8 checks / 0 failure；`ctest`
  64/64。
- 语义：3x4 仿射 3D 矩阵经 K/T 投影、合并平面 z=f、行列交换得到
  9 元组 HomMat2D；输出保持齐次尺度不归一化（单位矩阵 -> f*I）。
- 限制：仅实现该投影算子；其余 3D hom_mat3d 系列、负/零焦距、
  非标准最后一行等未探针/未实现。
- 当前全量：409 注册 / 409 有实现 / 1807 未实现；2D 相关 867。
- 细节见 [`HOM_MAT3D_PROJECT.md`](HOM_MAT3D_PROJECT.md)。

## 2D 核心第 52 批：dual_threshold（2026-12-19）

新增 1 个 Segmentation/Threshold 算子：`dual_threshold`。

- 实现：`src/region/segmentation_ops.*`。
- 探针：`probe_dual_threshold.cpp`、`probe_dual_threshold2.cpp`；
  golden 12 组。
- 测试：`vision_tests dualthreshold` 12 checks / 0 failure；`ctest`
  65/65。
- 语义：正 `>=Threshold`、负 `<=-Threshold`（byte 仅正侧），8 邻域
  连通分量；逐分量 `area>MinSize`、`maxAbsGray>=MinGray`；输出正
  分量在前、负分量在后，各分量独立，不合并同类；阈值边界包含，
  不满足对称数量时省略空侧。
- 限制：固定8邻域；域未建模；空图/极端参数和复杂形状内部顺序未
  穷举。
- 当前全量：410 注册 / 410 有实现 / 1806 未实现；2D 相关 866。
- 细节见 [`DUAL_THRESHOLD_OPS.md`](DUAL_THRESHOLD_OPS.md)。

## 2D 核心第 53 批：check_difference（2026-12-19）

新增 1 个 Segmentation/Threshold 算子：`check_difference`。

- 实现：`src/region/segmentation_ops.*`。
- 探针：`probe_check_difference.cpp`；golden 5 组。
- 测试：`vision_tests checkdifference` 5 checks / 0 failure；`ctest`
  66/66。
- 语义：byte Image/Pattern；Pattern 按 `(AddRow,AddCol)` 平移；对
  Image 像素 `(r,c)` 使用 `Pattern(r-AddRow,c-AddCol)`；差值
  `g_o-g_p-GrayOffset`；inside 选闭区间 `[lower,upper]`，outside
  选区间外；仅处理 Image 域与平移 Pattern 域交集。
- 限制：仅 byte；域未建模；空交集/反序上下界/极大平移等未专门探针。
- 当前全量：411 注册 / 411 有实现 / 1805 未实现；2D 相关 865。
- 细节见 [`CHECK_DIFFERENCE_OPS.md`](CHECK_DIFFERENCE_OPS.md)。

## 2D 核心第 54 批：convol_image（2026-12-19）

新增 1 个 Filters 算子：`convol_image`。

- 实现：`src/filter/convol_image.*`。
- 探针：`probe_convol_*.cpp`；golden 14 组。
- 测试：`vision_tests convolimage` 14 checks / 0 failure；`ctest`
  67/67。
- 语义：相关不翻转核；非零权重区域中心四舍五入为参考点；内置
  sobel/laplace4/lowpas_3_3；支持 `[h,w,inv,matrix...]` 元组/文件；
  margin mirrored(reflect-101)/continued/cyclic/常量；整数输出 round
  half-away-from-zero 后按类型裁剪。
- 限制：无 SIMD 优化；2x2 两向量/完整矩阵歧义按完整矩阵；非方形/
  偶数核参考点未全探针；输入不含 int1/int4。
- 当前全量：412 注册 / 412 有实现 / 1804 未实现；2D 相关 864。
- 细节见 [`CONVOL_IMAGE_OPS.md`](CONVOL_IMAGE_OPS.md)。

## 2D 核心第 55 批：gen_region_hline（2026-12-19）

新增 1 个 Regions/Creation 算子：`gen_region_hline`。

- 实现：`src/region/region_primitives.*`。
- 探针：`probe_gen_region_hline.cpp`；golden 13 组（20×20 最大格式）。
- 测试：`vision_tests genregionhline` 13 checks / 0 failure；`ctest`
  68/68。
- 语义：Hesse 直线 `col*cos(Or)+row*sin(Or)=Distance`；与最大矩形
  `[0,W-1]×[0,H-1]` 求交；端点取整后使用 `gen_region_line` 的
  Bresenham 光栅化；无交返回空；Orientation/Distance 支持数组。
- 限制：HALCON 使用进程级最大图像格式；本库无系统状态，改用输入
  图像/显式 width,height；无交/相切/边界重合等极端情况未专门探针。
- 当前全量：413 注册 / 413 有实现 / 1803 未实现；2D 相关 863。
- 细节见 [`GEN_REGION_HLINE_OPS.md`](GEN_REGION_HLINE_OPS.md)。

## 2D 核心第 56 批：get_region_polygon（2026-12-19）

新增 1 个 Regions/Access 算子：`get_region_polygon`。

- 实现：`src/region/region_polygon.*`。
- 探针：`probe_get_region_polygon.cpp`；golden 6 组（矩形/圆）。
- 测试：`vision_tests getregionpolygon` 6 checks / 0 failure；`ctest`
  69/69。
- 语义：沿 regionContour 边界链做闭合 RDP 简化（首点最远点切分），
  `Tolerance` 为点到线段最大距离，输出整数顶点并闭合重复首点。
- 限制：带孔/多分量/极端 tolerance/空区域未专门探针；椭圆输入域因
  既有 genEllipse 栅格差异未纳入本批；输出为文本。
- 当前全量：414 注册 / 414 有实现 / 1802 未实现；2D 相关 862。
- 细节见 [`GET_REGION_POLYGON_OPS.md`](GET_REGION_POLYGON_OPS.md)。

## 2D 核心第 57 批：gray_range_rect（2026-12-19）

新增 1 个 Filters 算子：`gray_range_rect`。

- 实现：`src/filter/gray_range.*`。
- 探针：`probe_gray_range_rect.cpp`；golden 5 组。
- 测试：`vision_tests grayrangerect` 5 checks / 0 failure；`ctest`
  70/70。
- 语义：矩形窗口 max-min；偶数 MaskHeight/MaskWidth 各自减 1（4→3、
  2→1）；1x1 输出0；mirrored 边界（实现 reflect-101）。
- 限制：不支持 cyclic 类型；非 byte 类型未单独探针；本组图像未区分
  reflect-101/边界重复/clamp；溢出裁剪未单独探针。
- 当前全量：415 注册 / 415 有实现 / 1801 未实现；2D 相关 861。
- 细节见 [`GRAY_RANGE_RECT_OPS.md`](GRAY_RANGE_RECT_OPS.md)。

## 2D 核心第 58 批：find_neighbors（2026-12-19）

新增 1 个 Regions/Features 算子：`find_neighbors`。

- 实现：`src/region/region_neighbors.*`。
- 探针：`probe_find_neighbors.cpp`；golden 4 组。
- 测试：`vision_tests findneighbors` 4 checks / 0 failure；`ctest`
  71/71。
- 语义：棋盘距离 `<=MaxDistance`；输出 1-based 索引对；Regions1
  空/单区域/同数量三种模式。Ops 层当前只暴露 Regions1 为空的
  i<j 全排列模式。
- 限制：独立 Regions1/Regions2 对象数组 GUI 输入未开放；大区域性能
  未优化；MaxDistance=0/极大值未专门探针。
- 当前全量：416 注册 / 416 有实现 / 1800 未实现；2D 相关 860。
- 细节见 [`FIND_NEIGHBORS_OPS.md`](FIND_NEIGHBORS_OPS.md)。

## 2D 核心第 59 批：spatial_relation（2026-12-19）

新增 1 个 Regions/Features 算子：`spatial_relation`。

- 实现：`src/region/region_spatial.*`。
- 探针：`probe_spatial_relation.cpp`；golden 5 组。
- 测试：`vision_tests spatialrelation` 5 checks / 0 failure；`ctest`
  72/72。
- 语义：以 Region1 外接矩形为基准，统计 Region2 落在左侧/右侧/上方/
  下方的面积；达 Percent% 阈值输出关系；并列取 right（水平）/
  below（垂直）；Relation1 实际为垂直、Relation2 实际为水平（与文档
  字段文字描述相反，按探针实现）；1-based 索引；三个 Regions1 模式。
- 限制：Ops 层仅 Regions1 为空的全排列模式；带孔/重叠/复杂边界、
  Percent 超界之外极端情况未专门探针。
- 当前全量：417 注册 / 417 有实现 / 1799 未实现；2D 相关 859。
- 细节见 [`SPATIAL_RELATION_OPS.md`](SPATIAL_RELATION_OPS.md)。

## 2D 核心第 60 批：select_region_spatial（2026-12-19）

新增 1 个 Regions/Features 算子：`select_region_spatial`。

- 实现：`src/region/region_spatial.*`。
- 探针：`probe_select_region_spatial.cpp`；golden 8 组。
- 测试：`vision_tests selectregionspatial` 8 checks / 0 failure；`ctest`
  73/73。
- 语义：按面积中心连线角度与 ±45° 半开扇区筛选（right[-45,45)、
  below[45,135)、left[135,225)、above[225,315)）；中心重合不输出；
  1-based 索引；Regions1 空/单区域/同数量三模式。Ops 层当前仅空
  Regions1 全排列模式。
- 限制：独立 Regions1/Regions2 GUI 输入未开放；极小角/浮点边界、
  空区域、非法 Direction 之外情况未专门探针。
- 当前全量：418 注册 / 418 有实现 / 1798 未实现；2D 相关 858。
- 细节见 [`SELECT_REGION_SPATIAL_OPS.md`](SELECT_REGION_SPATIAL_OPS.md)。

## 2D 核心第 61 批：top_hat / bottom_hat（2026-12-19）

新增 2 个 Morphology/Region 算子：`top_hat`、`bottom_hat`。

- 实现：`src/region/region_morph_ops.*`。
- 探针：`probe_top_bottom_hat.cpp`；golden 4 组（3×3 矩形 SE、
  突起/孔洞两区域）。
- 测试：`vision_tests topbottomhat` 4 checks / 0 failure；`ctest`
  74/74。
- 语义：`top_hat = Region \ opening(Region,SE)`；
  `bottom_hat = closing(Region,SE) \ Region`；位置无关；复用既有
  `opening`/`closing` 参考点规则。
- 限制：Ops 层仅参数化 SE（square/rectangle/cross/circle）；任意
  区域 SE 走库函数；其它 SE/多孔/空区域未专门探针。
- 当前全量：420 注册 / 420 有实现 / 1796 未实现；2D 相关 856。
- 细节见 [`REGION_MORPH_HAT_OPS.md`](REGION_MORPH_HAT_OPS.md)。

## 2D 核心第 62 批：gen_circle_sector（2026-12-19）

新增 1 个 Regions/Creation 算子：`gen_circle_sector`。

- 实现：`src/region/region_sector.*`。
- 探针：`probe_gen_circle_sector.cpp`；golden 6 组（20×20）。
- 测试：`vision_tests gencirclesector` 6 checks / 0 failure；`ctest`
  75/75。
- 语义：半径 `floor(2R)/2`；偶数直径（整数半径）圆心自适应到 .5，
  奇数直径圆心取整；圆盘用自适应圆心，角度判定用输入原始圆心；
  `atan2(-(r-row),c-col)` 归一化 [0,2π)，Start==End 为空，
  End<Start 视为跨 2π；边界包含；按图像尺寸裁剪。
- 限制：标量参数（不支持数组）；非整数圆心/半径仅按文档实现；
  负起始角 HALCON 报错而本实现归一化；未模拟 clip_region 全局开关。
- 当前全量：421 注册 / 421 有实现 / 1795 未实现；2D 相关 855。
- 细节见 [`GEN_CIRCLE_SECTOR_OPS.md`](GEN_CIRCLE_SECTOR_OPS.md)。

## 2D 核心第 63 批：midrange_image（2026-12-19）

新增 1 个 Filters/Smoothing 算子：`midrange_image`。

- 实现：`src/filter/midrange_image.*`。
- 探针：`probe_midrange_image.cpp`；golden 4 组（3×3 矩形掩膜）。
- 测试：`vision_tests midrangeimage` 4 checks / 0 failure；`ctest`
  76/76。
- 语义：当前 Region 作掩膜；每点取掩膜内图像 min/max 的均值；
  mirrored(reflect-101)/continued/cyclic/常量边界；整数向零截断，
  real 保持实数。
- 限制：掩膜只能来自当前 Region；参考点为掩膜外接矩形中心（未探
  非对称/偶数尺寸）；非 byte 未单独探针；朴素 O(W·H·maskArea)
  实现，大图像慢。
- 当前全量：422 注册 / 422 有实现 / 1794 未实现；2D 相关 854。
- 细节见 [`MIDRANGE_IMAGE_OPS.md`](MIDRANGE_IMAGE_OPS.md)。

## 2D 核心第 64 批：trimmed_mean（2026-12-19）

新增 1 个 Filters/Smoothing 算子：`trimmed_mean`。

- 实现：`src/filter/trimmed_mean.*`。
- 探针：`probe_trimmed_mean.cpp`；golden 4 组。
- 测试：`vision_tests trimmedmean` 4 checks / 0 failure；`ctest`
  77/77。
- 语义：当前 Region 作掩膜；F=面积，排序后忽略前 (F-Number)/2 个，
  取 Number 个求平均；mirrored/continued/cyclic/常量边界；整数
  输出 round。
- 限制：掩膜只来自当前 Region；参考点为 bbox 中心；非 byte 未单独
  探针；朴素排序实现，selftest 约 916 ms。
- 当前全量：423 注册 / 423 有实现 / 1793 未实现；2D 相关 853。
- 细节见 [`TRIMMED_MEAN_OPS.md`](TRIMMED_MEAN_OPS.md)。

## 2D 核心第 65 批：eliminate_min_max（2026-12-19）

新增 1 个 Filters/Smoothing 算子：`eliminate_min_max`。

- 实现：`src/filter/eliminate_min_max.*`。
- 探针：`probe_eliminate_min_max.cpp`、`probe_eliminate_min_max2.cpp`
  及补充 3/4/5/6；golden 6 组。
- 测试：`vision_tests eliminateminmax` 6 checks / 0 failure；`ctest`
  78/78。
- 语义：局部极值判定（gap），Mode1 实测替换为 max(E)，Mode2 含中心
  邻域均值截断，Mode3 含中心邻域中值；Mode2/3 实际使用 reflect-101
  镜像补边（与文档“边界外不参与”不一致，按探针实现）。
- 限制：仅 byte/uint2、3×3/Gap=1 探针；Mode1 与文档不一致且未穷举
  复杂邻域；其它边界语义/非方形掩膜未专门探针。
- 当前全量：424 注册 / 424 有实现 / 1792 未实现；2D 相关 852。
- 细节见 [`ELIMINATE_MIN_MAX_OPS.md`](ELIMINATE_MIN_MAX_OPS.md)。

## 2D 核心第 66 批：gray_tophat / gray_bothat（2026-12-19）

新增 2 个 Morphology/Gray Values 算子：`gray_tophat`、`gray_bothat`。

- 实现：`src/morphology/gray_morphology.*`。
- 探针：`probe_gray_hat.cpp`；golden 2 组（3×3 全0 平 SE）。
- 测试：`vision_tests grayhat` 2 checks / 0 failure；`ctest` 79/79。
- 语义：gray_tophat = Image - gray_opening(Image,SE)；
  gray_bothat = gray_closing(Image,SE) - Image；SE 参考点
  (height/2,width/2)；Ops 层 `second_file` 加载 SE（空=3x3 全0
  byte 平 SE）。
- 限制：SE domain 固定整幅矩形；不支持 uint2；不支持 read_gray_se
  的任意 domain；非平坦/real/多尺寸 SE 未单独探针。
- 当前全量：426 注册 / 426 有实现 / 1790 未实现；2D 相关 850。
- 细节见 [`GRAY_HAT_OPS.md`](GRAY_HAT_OPS.md)。

## 2D 核心第 67 批：median_separate（2026-12-19）

新增 1 个 Filters/Smoothing 算子：`median_separate`。

- 实现：`src/filter/median_separate.*`。
- 探针：`probe_median_separate.cpp`；golden 4 组。
- 测试：`vision_tests medianseparate` 4 checks / 0 failure；`ctest`
  80/80。
- 语义：水平→竖直中值与竖直→水平中值两张中间图平均；4 种边界；
  整数截断；MaskWidth/MaskHeight 仅支持奇数。
- 限制：偶数掩膜抛错（HALCON 接受偶数，本实现未复刻）；仅探针
  3×3/byte；大掩膜性能未优化。
- 当前全量：427 注册 / 427 有实现 / 1789 未实现；2D 相关 849。
- 细节见 [`MEDIAN_SEPARATE_OPS.md`](MEDIAN_SEPARATE_OPS.md)。

## 2D 核心第 68 批：rank_image（2026-12-19）

新增 1 个 Filters/Smoothing 算子：`rank_image`。

- 实现：`src/filter/rank_image.*`。
- 探针：`probe_rank_image.cpp`；golden 9 组。
- 测试：`vision_tests rankimage` 9 checks / 0 failure；`ctest`
  81/81。
- 语义：当前 Region 作掩膜；每个像素的掩膜灰度升序取 Rank（1-based，
  1=min、F=max）；mirrored/continued/cyclic（及常量）；bbox 中心。
- 限制：掩膜仅当前 Region；仅 byte/3×3/字符串边界探针；数值常量边界
  未对拍；朴素排序性能（selftest 约 843 ms）。
- 当前全量：428 注册 / 428 有实现 / 1788 未实现；2D 相关 848。
- 细节见 [`RANK_IMAGE_OPS.md`](RANK_IMAGE_OPS.md)。

## 2D 核心第 69 批：get_region_chain（2026-12-19）

新增 1 个 Legacy/Regions 算子：`get_region_chain`。

- 实现：`src/region/region_chain.*`。
- 探针：`probe_get_region_chain.cpp`；golden 3 组。
- 测试：`vision_tests getregionchain` 3 checks / 0 failure；`ctest`
  82/82。
- 语义：起点最小行该行最大列；顺时针 8 方向链码（0=E,1=NE,...,
  7=SE）；复用 regionContour 顶点链并展开；矩形/圆/空区域一致。
- 限制：带孔/多连通分量/复杂轮廓/非常规顶点序列未专门探针；空对象
  数组与 Region() 的起点输出差异未统一。
- 当前全量：429 注册 / 429 有实现 / 1787 未实现；2D 相关 847。
- 细节见 [`GET_REGION_CHAIN_OPS.md`](GET_REGION_CHAIN_OPS.md)。

## 2D 核心第 70 批：erosion2 / dilation2（2026-12-19）

新增 2 个 Morphology/Region 算子：`erosion2`、`dilation2`。

- 实现：`src/region/region_morph_ops.*`。
- 探针：`probe_erosion2.cpp`；golden 18 组（9 参考点×2 算子）。
- 测试：`vision_tests erosion2` 18 checks / 0 failure；`ctest`
  83/83。
- 语义：任意 SE 参考点 Row/Column；腐蚀按 (-row,-col) 平移 SE；
  膨胀在平移后做坐标反射以匹配 HALCON；Iterations 支持。
- 限制：仅探针 3x3 矩形 SE、SE 位于(0,0)、参考点0..2、迭代1；
  非方形/复杂 SE、越界/负参考点、多轮迭代未单独探针；Ops SE 仅
  参数化构造。
- 当前全量：431 注册 / 431 有实现 / 1785 未实现；2D 相关 845。
- 细节见 [`EROSION2_DILATION2_OPS.md`](EROSION2_DILATION2_OPS.md)。

## 2D 核心第 71 批：minkowski_add1/sub1/add2/sub2（2026-12-19）

新增 4 个 Morphology/Region 算子：`minkowski_add1`、`minkowski_sub1`、
`minkowski_add2`、`minkowski_sub2`。

- 实现：`src/region/region_morph_ops.*`。
- 探针：`probe_minkowski.cpp`、`probe_minkowski2.cpp`；golden 4 组。
- 测试：`vision_tests minkowski` 4 checks / 0 failure；`ctest` 84/84。
- 语义：add/sub1 用结构元重心（取整）作参考；add/sub2 显式
  Row/Column；加法不镜像 SE，减法按反射方向调用 ErosionSE。
- 限制：仅一个 2x3 SE、Iterations=1；重心取整只探针半值边界；
  复杂/负坐标/非 (0,0) SE 未探针；Ops 仅参数化 SE。
- 当前全量：435 注册 / 435 有实现 / 1781 未实现；2D 相关 841。
- 细节见 [`MINKOWSKI_OPS.md`](MINKOWSKI_OPS.md)。

## 2D 核心第 72 批：char_threshold（2026-12-19）

新增 1 个 Segmentation/Threshold 算子：`char_threshold`。

- 实现：`src/region/binary_threshold.*`（复用已有直方图平滑/阈值区域）。
- 探针：`probe_char_threshold.cpp`、`probe_char_threshold2.cpp`；
  golden 8 组。
- 测试：`vision_tests charthreshold` 8 checks / 0 failure；`ctest`
  85/85。
- 语义：HistoRegion 内字节直方图；高斯平滑（同 binary_threshold
  实现）；最大 bin（并列取第一个）；从左侧找
  `hist*100 < max*(100-Percent)`；找不到回退127；输出
  `gray<=threshold` 区域。
- 限制：仅 byte；平滑仅 Sigma=0/2 验证；部分 Region/domain/输出
  范围未单独探针；并列最大/回退127由渐变图推断。
- 当前全量：436 注册 / 436 有实现 / 1780 未实现；2D 相关 840。
- 细节见 [`CHAR_THRESHOLD_OPS.md`](CHAR_THRESHOLD_OPS.md)。

## 2D 核心第 73 批：histo_to_thresh（2026-12-19）

新增 1 个 Segmentation/Threshold 算子：`histo_to_thresh`。

- 实现：`src/region/binary_threshold.*`。
- 探针：`probe_histo_to_thresh2.cpp`、`probe_histo_to_thresh3.cpp`；
  golden 4 组。
- 测试：`vision_tests histotothresh` 4 checks / 0 failure；`ctest`
  86/86。
- 语义：256-bin 直方图；Gaussian Sigma 平滑；极小值由现有状态机
  提取；MinThresh=0+极小值、MaxThresh=极小值-1+255，形成分段。
- 限制：直方图值先 llround 为整数（相对/实数直方图未验证）；仅
  两个尖峰形状和 Sigma=0/2 探针；Ops 输入图像仅在 histogram 为空
  时用于 byte 直方图。
- 当前全量：437 注册 / 437 有实现 / 1779 未实现；2D 相关 839。
- 细节见 [`HISTO_TO_THRESH_OPS.md`](HISTO_TO_THRESH_OPS.md)。

## 2D 核心第 74 批：distance_rr_min（2026-12-19）

新增 1 个 Tools/Geometry 算子：`distance_rr_min`。

- 实现：`src/region/region_distance.*`。
- 探针：`probe_distance_rr_min.cpp`；golden 3 组。
- 测试：`vision_tests distancerrmin` 3 checks / 0 failure；`ctest`
  87/87。
- 语义：比较两个区域轮廓像素的最小 Euclidean 距离；输出距离与
  两个轮廓点坐标；不检查包含关系、洞忽略；并列按轮廓顺序先到。
- 限制：Ops 第二区域仅通过 mask 图像/整幅图提供；复杂孔/多分量/
  重叠等未穷举；暴力 O(P1×P2)。
- 当前全量：438 注册 / 438 有实现 / 1778 未实现；2D 相关 838。
- 细节见 [`DISTANCE_RR_MIN_OPS.md`](DISTANCE_RR_MIN_OPS.md)。

## 2D 核心第 75 批：distance_rr_min_dil（2026-12-19）

新增 1 个 Tools/Geometry 算子：`distance_rr_min_dil`。

- 实现：`src/region/region_distance.*`。
- 探针：`probe_distance_rr_min_dil.cpp`、
  `probe_distance_rr_min_dil2.cpp`；golden 11 组。
- 测试：`vision_tests distancerrrmindil` 11 checks / 0 failure；
  `ctest` 88/88。
- 语义：等价于区域像素集合最小棋盘距离 D 的
  `2*ceil(D/2)-1` 映射，重叠（D=0）→ -1；Ops 第二区域为 mask
  图像/整幅图。
- 限制：简单点/矩形探针；复杂/带孔/多分量/空区域未穷举；暴力
  距离扫描。
- 当前全量：439 注册 / 439 有实现 / 1777 未实现；2D 相关 837。
- 细节见 [`DISTANCE_RR_MIN_DIL_OPS.md`](DISTANCE_RR_MIN_DIL_OPS.md)。

## 2D 核心第 76 批：info_smooth（2026-12-19）

新增 1 个 Filters/Smoothing 算子：`info_smooth`。

- 实现：`src/filter/info_smooth.*`。
- 探针：`probe_info_smooth.cpp` 等；golden 16 组。
- 测试：`vision_tests infosmooth` 16 checks / 0 failure；`ctest`
  89/89。
- 语义：返回 deriche1/deriche2/gauss/shen 平滑宽度 Size，gauss 额外
  返回 1/1024 半核 Coeffs；4 滤波器×4 alpha=0.5/1/2/5 对拍。
- 限制：仅标准 alpha/4滤波器探针；非标准 gauss 回退复制现有
  smooth_image 逻辑；shen 回退公式由标准值推断。
- 当前全量：440 注册 / 440 有实现 / 1776 未实现；2D 相关 836。
- 细节见 [`INFO_SMOOTH_OPS.md`](INFO_SMOOTH_OPS.md)。

## 2D 核心第 77 批：bin_threshold（2026-12-19）

新增 1 个 Legacy/Segmentation 算子：`bin_threshold`。

- 实现：`src/region/binary_threshold.*`。
- 探针：`probe_bin_threshold.cpp`；对拍 BinThreshold 与
  BinaryThreshold(smooth_histo,dark)，3 组合成 byte 图像完全相等。
- 测试：`vision_tests binthreshold` 3 checks / 0 failure；`ctest`
  90/90。
- 语义：直接包装 binaryThreshold smooth_histo dark；参数无。
- 限制：仅 byte（文档允许 uint2/real）；等价性仅 3 个合成图像
  对拍；边界直方图未单独验证。
- 当前全量：441 注册 / 441 有实现 / 1775 未实现；2D 相关 835。
- 细节见 [`BIN_THRESHOLD_OPS.md`](BIN_THRESHOLD_OPS.md)。

## 2D 核心第 78 批：gray_*_shape（2026-12-19）

新增 4 个 Morphology/Gray Values 算子：`gray_erosion_shape`、
`gray_dilation_shape`、`gray_opening_shape`、`gray_closing_shape`。

- 实现：`src/morphology/gray_morphology.*`。
- 探针：`probe_gray_shape_ops.cpp`；golden 12 组（4算子×3形状，
  每组49像素）。
- 测试：`vision_tests grayshapeops` 12 checks / 0 failure；`ctest`
  91/91。
- 语义：平坦 SE，shape=rectangle/rhombus/octagon；整数偶数尺寸+1；
  rhombus `|dr|+|dc|<=r`，octagon 方框内 `|dr|+|dc|<=r+1`；复用
  现有灰度形态学内核。
- 限制：不支持 float 尺寸插值；仅 byte + 7×5/5×5 探针；rhombus/
  octagon 高宽不等抛错。
- 当前全量：445 注册 / 445 有实现 / 1771 未实现；2D 相关 831。
- 细节见 [`GRAY_SHAPE_OPS.md`](GRAY_SHAPE_OPS.md)。

## 2D 核心第 79 批：dual_rank（2026-12-19）

新增 1 个 Filters/Rank 算子：`dual_rank`。

- 实现：`src/filter/dual_rank.*`（复用现有 rank_image）。
- 探针：`probe_dual_rank3.cpp`（rank 映射）、
  `probe_dual_rank2.cpp`（x7 输出）；golden 3 组。
- 测试：`vision_tests dualrank` 3 checks / 0 failure；`ctest` 92/92。
- 语义：两次 rank_image；square mask；ModePercent→rank1 =
  1+round((A-1)*mp/100)，rank2=A+1-rank1；探针 square Radius1
  mp0/10/50/100 → (1,9)/(2,8)/(5,5)/(9,1)。
- 限制：circle mask 未实现；仅 square Radius1/mirrored/byte 探针；
  其它 ModePercent/半径/边界未穷举。
- 当前全量：446 注册 / 446 有实现 / 1770 未实现；2D 相关 830。
- 细节见 [`DUAL_RANK_OPS.md`](DUAL_RANK_OPS.md)。

## 2D 核心第 80 批：histo_2dim（2026-12-19）

新增 1 个 Image/统计算子：`histo_2dim`。

- 实现：`src/region/histo_2dim.*`。
- 探针：`probe_histo_2dim.cpp`；golden 9 bin。
- 测试：`vision_tests histo2dim` 1 check / 0 failure；`ctest`
  93/93。
- 语义：两个 byte 图像与 Region；ImageCol 灰度作行、ImageRow 灰度
  作列；输出 256×256 int4 计数图；探针3×3反序图像得到9个对角 bin。
- 限制：仅 byte 单通道；输出固定256×256；Ops 第二图像仅文件/复用
  当前图；边界/空区域/多通道未验证。
- 当前全量：447 注册 / 447 有实现 / 1769 未实现；2D 相关 829。
- 细节见 [`HISTO_2DIM_OPS.md`](HISTO_2DIM_OPS.md)。

## 2D 核心第 81 批：expand_domain_gray（2026-12-19）

新增 1 个 Filters/Misc 算子：`expand_domain_gray`。

- 实现：`src/region/domain_ops.*`（新增 expandDomainGray）。
- 探针：`probe_expand_domain_gray.cpp`、
  `probe_expand_domain_gray2.cpp`；golden 3 组。
- 测试：`vision_tests expanddomaingray` 3 checks / 0 failure；`ctest`
  94/94。
- 语义：domain 边界灰度向外复制 ExpansionRange 像素并扩大 domain；
  探针确认先竖直后水平扩张，矩形 range1/2 与 L形 range1 的 area/
  bbox/49值一致。
- 限制：仅 byte/矩形/L形/range1/2 探针；复杂 domain/多通道/其它
  类型未验证；domain外置0依据探针。
- 当前全量：448 注册 / 448 有实现 / 1768 未实现；2D 相关 828。
- 细节见 [`EXPAND_DOMAIN_GRAY_OPS.md`](EXPAND_DOMAIN_GRAY_OPS.md)。

## 2D 核心第 82 批：monotony（2026-12-19）

新增 1 个 Filters/Misc 算子：`monotony`。

- 实现：`src/filter/monotony.*`。
- 探针：`probe_monotony.cpp` 等；golden 仅内部3×3（边界未定义）。
- 测试：`vision_tests monotony` 1 check / 0 failure；`ctest` 95/95。
- 语义：内部像素统计8邻域严格较小数；输出同类型；探针内部
  梯度全4；HALCON 边界输出未初始化/未定义（可大于8）。
- 限制：本实现边界置0，不与 HALCON 边界对拍；仅 byte 内部数值
  验证；未穷举 plateau/max/domain 等。
- 当前全量：449 注册 / 449 有实现 / 1767 未实现；2D 相关 827。
- 细节见 [`MONOTONY_OPS.md`](MONOTONY_OPS.md)。

## 2D 核心第 83 批：read_gray_se（2026-12-19）

新增 1 个 Morphology/Gray Values 算子：`read_gray_se`。

- 实现：`src/morphology/gray_se_io.*`。
- 探针：`probe_read_gray_se.cpp`；数据 `tests/data/test_se.gse`；
  golden 1 组（5x5 byte/domain area9/25值）。
- 测试：`vision_tests readgrayse` 1 check / 0 failure；`ctest` 96/96。
- 语义：解析 .gse type/width/height/chords/values；返回 GraySe
  values/domain/anchor；文件名可省 .gse；非 domain 像素值保留。
- 限制：仅 byte 探针；uint2/real 解析未验证；Ops 空文件名回退
  3x3 零 SE 非 HALCON 行为。
- 当前全量：450 注册 / 450 有实现 / 1766 未实现；2D 相关 826。
- 细节见 [`READ_GRAY_SE_OPS.md`](READ_GRAY_SE_OPS.md)。

## 2D 核心第 84 批：polar_trans_contour_xld（2026-12-19）

新增 1 个 XLD/Geometric Transformations 算子：
`polar_trans_contour_xld`。

- 实现：`src/region/polar_contour.*`。
- 探针：`probe_polar_contour.cpp`；golden 2 点。
- 测试：`vision_tests polarcontour` 1 check / 0 failure；`ctest`
  97/97。
- 语义：逐点将轮廓映射到 Width×Height 虚拟图；row按半径、col按角度
  线性映射；探针两点 (row10,col0)/(row0,col10) → (50,0)/(50,100)。
- 限制：未实现边界裁剪、角度区间切分、>2π周期与逆变换；仅两点轮廓
  探针。
- 当前全量：451 注册 / 451 有实现 / 1765 未实现；2D 相关 825。
- 细节见 [`POLAR_TRANS_CONTOUR_XLD_OPS.md`](POLAR_TRANS_CONTOUR_XLD_OPS.md)。

## 2D 核心第 85 批：polar_trans_contour_xld_inv（2026-12-19）

新增 1 个 XLD/Geometric Transformations 算子：
`polar_trans_contour_xld_inv`。

- 实现：`src/region/polar_contour.*`。
- 探针：`probe_polar_contour_inv.cpp`；golden 2 点。
- 测试：`vision_tests polarcontourinv` 1 check / 0 failure；`ctest`
  98/98。
- 语义：极坐标→笛卡尔逐点逆映射；row/WidthIn映射半径、col/
  HeightIn映射角度；探针两点 (50,0)/(50,100) → (10,0)/(0,10)。
- 限制：仅两点轮廓；Width/Height 未用于裁剪；角度周期/分裂/属性
  未实现；零范围抛错。
- 当前全量：452 注册 / 452 有实现 / 1764 未实现；2D 相关 824。
- 细节见 [`POLAR_TRANS_CONTOUR_XLD_INV_OPS.md`](POLAR_TRANS_CONTOUR_XLD_INV_OPS.md)。

## 2D 核心第 86 批：paint_gray / overpaint_gray（2026-12-19）

新增 2 个 Image/Manipulation 算子：`paint_gray`、`overpaint_gray`。

- 实现：`src/filter/image_paint.*`。
- 探针：`probe_paint_gray.cpp`；golden 5×5。
- 测试：`vision_tests paintgray` 2 checks / 0 failure；`ctest`
  99/99。
- 语义：按 source domain 复制 source 灰度到 destination；探针
  source100..124/dest10..34/domain(1,1)-(3,3) 时内部3×3复制；
  paint 与 overpaint 像素结果一致。
- 限制：仅 byte 探针；Ops 第二图仅文件/当前图；尺寸/类型不等抛错；
  overpaint 原地副作用未单独暴露。
- 当前全量：454 注册 / 454 有实现 / 1762 未实现；2D 相关 822。
- 细节见 [`PAINT_GRAY_OPS.md`](PAINT_GRAY_OPS.md)。

## 2D 核心缺失算子的后续批次（待做）

按 `HALCON_OPS_GAP.md` 第 4 节优先级继续，优先 Filters/Image/Transformations
与 Tools 几何函数；每批保持：

1. 先补 HALCON 探针对拍或复用现有库测试；
2. 注册进 `buildOps()` 与 `runOp()`/`runOpExtended()`；
3. 更新本文件和 README/HANDOVER；
4. 运行 `ctest`、`vision_ops selftest`。
