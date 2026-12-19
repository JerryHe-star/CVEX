# Image/Creation、Access、Format 批次（2026-12-19，11 个算子）

本批新增 11 个 HALCON Image 类别算子：

- Creation：`gen_image_const`、`gen_image_proto`、`gen_image_gray_ramp`
- Access：`get_image_size`、`get_image_type`、`get_grayval`、`set_grayval`
- Format/转换：`copy_image`、`change_format`、`crop_part`
- Region→Image：`region_to_label`

实现集中在 `src/filter/image_ops.h/.cpp`；注册分类“图像”。

## 按 HALCON 探针确认的语义

探针：`apps/probe/probe_image_ops.cpp`、`apps/probe/probe_grayval.cpp`
（HALCON 20.11）。

- `gen_image_const(Type, Width, Height)`：创建全 0 图像；byte/int1/int2/
  uint2/int4/real 均探测过；输出类型/尺寸由参数决定。
- `gen_image_proto(Image, Grayval)`：同尺寸、同类型常量图；整数类型按
  round-half-away 后裁剪（byte 100.7→101、-5→0、300→255）；direction 的
  特殊规则不在本批支持范围。
- `gen_image_gray_ramp(Alpha, Beta, Mean, Row, Column, Width, Height)`：
  `g(r,c)=Alpha*(r-Row)+Beta*(c-Column)+Mean`，输出 byte，裁剪到 [0,255]；
  HALCON 在少数恰好 .5 的值上受内部定点影响，本实现 double+round 可能相差 1
  （测试允许 ±1）。
- `change_format(Width, Height)`：不缩放；左上角保留原图，超出原图区域补 0，
  尺寸缩小时截断右侧/下侧。
- `crop_part(Row, Column, Width, Height)`：左上角必须在图内；右侧/下侧可越界，
  输出图像为请求的 `Width×Height`，越界部分为 0（HALCON 通过 domain 裁剪；
  本库图像不携带 domain，因此保留完整矩形 + 0 值）。
- `copy_image`：深拷贝（`Image::clone`）。
- `get_image_size`：返回宽高；`get_image_type` 返回 HALCON 类型名
  （byte/int1/int2/uint2/int4/real/...；内部的 float 对外显示为 real）。
- `get_grayval(Row, Column)`：按元组读取像素；不在 domain 之外做额外约束，
  但坐标必须位于图像矩形内（越界抛错）。
- `set_grayval(Row, Column, Grayval)`：整数类型先把浮点值**向 0 截断**，
  再按目标类型位宽**回绕**（不裁剪）；探针确认：
  byte 0.4→0、1.5→1、100.7→100、-7→249、300→44；
  uint2 -7→65529、70000→4464；int2 70000→4464、-7→-7。
- `region_to_label(Type, Width, Height)`：输入 region 数组，按顺序画标签
  1..n，背景 0；重叠区域由后画的 region 覆盖；byte 标签按 256 取模；
  支持 byte/int2/int4（HALCON 还支持 int8，本库不支持 int8）。
  在 `vision_ops` 中输入类型为 `Regions`。

## 探针输出与测试

- `tests/data/halcon_change_*.txt`、`halcon_crop_*.txt`、
  `halcon_ramp_*.txt`、`halcon_setgrayval.txt`、
  `halcon_region_label_byte.txt`：从 HALCON 探针 dump 复制而来。
- 新增 `tests/image_access_test.cpp`（命令 `vision_tests imageops`）：
  - 覆盖 copy_image、get_image_size、get_image_type、gen_image_const、
    gen_image_proto、gen_image_gray_ramp、change_format、crop_part、
    get_grayval、set_grayval、region_to_label；
  - 对 `halcon_*` dump 逐像素比较；ramp_frac 允许 ±1；
  - 额外覆盖 set_grayval 截断/回绕、region 重叠顺序、类型约束与坐标越界；
  - 结果：**43 checks，0 failure**。
- `ctest -C Release`：**14/14**。
- `vision_ops selftest`：**197 个已注册算子全部 PASS**。

## 本批限制

- 只支持单通道数值类型 byte/int1/int2/uint2/int4/real；不支持 int8、complex、
  direction、cyclic、vector field 以及多通道图像（`gen_image_const` 也只开放
  数值六类型）。
- 本库 `Image` 不保存 domain；`crop_part`/`change_format` 的越界/裁剪按完整
  矩形 + 0 像素呈现，与 HALCON 的 domain 语义不同（HALCON 的 domain 外像素
  通常不可见）。
- `get_image_pointer1*`、`gen_image1*`、多图/通道操作、`tile_*`、
  `region_to_mean` 等未在本批实现。
- `gen_image_gray_ramp` 少数 .5 舍入值可能相差 1。

## 当前统计

- 注册 197 / 有实现 197 / 未实现 2019；2D/应用相关 1079。
