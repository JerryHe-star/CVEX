# fill_interlace / bandpass_image 批次（2026-12-19，2 个算子）

本批新增 2 个 Filters 算子：

- `fill_interlace`
- `bandpass_image`

实现：`src/filter/simple_filter_ops.h/.cpp`；分类“滤波器”。

## HALCON 探针确认的语义

探针：`apps/probe/probe_simple_filters_more.cpp`
golden：`tests/data/halcon_simple_filters_golden.txt`

### fill_interlace

输入/输出均为 byte 或 uint2。

- `even`：偶数行 i（0-based）在同时存在上下邻行时，重算为
  `floor((row[i-1] + row[i+1]) / 2)`；奇数行及无法取双邻行的边界行
  保持原值。
  - 4×6 非等差行图：`even` 只改 row2、row4。
  - 4×4 行值 [0,1,2,4]：row2 结果 2，确认向下取整（2.5→2）。
- `odd`：奇数行同理；没有下邻行的末行保持原值。
- `rmeven`：删除偶数行，只保留奇数行；高度为 `floor(h/2)`。
- `rmodd`：删除奇数行，只保留偶数行；高度为 `ceil(h/2)`。
- `switch`：相邻行交换 `(0↔1, 2↔3, ...)`；奇数高度时末行不变。
- 探针覆盖 4×6、4×4、4×5、3×3 及所有 5 种 Mode，逐值对齐。

### bandpass_image

- 仅支持 `FilterType='lines'`。
- 固定 5×5 卷积核：
  ```
   0 -2 -2 -2  0
  -2  0  3  0 -2
  -2  3 12  3 -2
  -2  0  3  0 -2
   0 -2 -2 -2  0
  ```
- 边界按 reflect-101（镜像）处理；结果按输入类型范围裁剪。
- 探针：
  - 5×5 斜坡图：内部输出全 0（核行/列一阶矩为 0），边界处出现
    12、26、34、48、60、72、86、104、118、130、142、156 等镜像响应。
  - 中心单点 255、其余 0 的脉冲图：输出中心十字形
    `0/255` 结构，与核形状一致。
- 输入/输出类型按文档为 byte/uint2；探针使用 byte。

## Ops 参数

- `fill_interlace`：`mode = odd/even/rmeven/rmodd/switch`。
- `bandpass_image`：`filter_type = lines`（当前唯一取值）。

## 测试

- 新增 `vision_tests simplefilters`（`tests/simple_filter_ops_test.cpp`）：
  - fill_interlace 12 组（5 种 Mode + 取整/奇数高度/3×3 边界）、
    bandpass_image 2 组；
  - 结果：**14 checks，0 failure**。
- `ctest -C Release`：**44/44**。
- `vision_ops selftest`：**379 个已注册算子全部 PASS**。

## 限制与未实现

- `fill_interlace` 仅支持 byte/uint2；整数平均使用向下取整。
  `even`/`odd` 在行数过小、无法取得上下邻行时保留原值；该边界规则
  由 3×3 探针确认，未覆盖所有极小尺寸。
- `bandpass_image` 仅实现 `FilterType='lines'`；不支持其他潜在滤波
  类型；输入仅支持 byte/uint2。
- 本批曾探针 `eliminate_min_max`，但其 Mode=3（Median）在含大平台
  邻域的像素上得到与“包含中心的矩形中值”不一致的结果，且
  Mode=2 的边界行为与文档文字不符（探针表现为镜像边界）；在未完全
  复刻前未注册该算子，仍列在缺失清单中。
- `fill_interlace` 的 'switch' 是否等价于 HALCON 的内部场交换仅按
  当前行交换探针实现；其他图像类型的支持未探针。
- 其余 Filters/Smoothing 算子仍未实现：`mean_n`、`deviation_n`、
  `rank_n`、`median_separate`、`median_weighted`、`midrange_image`、
  `rank_image`、`trimmed_mean`、`guided_filter`、`bilateral_filter`、
  `eliminate_min_max` 等。

## 当前统计

- 注册 379 / 有实现 379 / 未实现 1837；2D/应用相关 897。
