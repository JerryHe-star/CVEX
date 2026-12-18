# 形态学与阈值算子：erosion1 / dilation1 / opening / closing / hit_or_miss / fast_threshold / hysteresis_threshold / auto_threshold

> 2026-12-13。源码 `src/region/region_morph_ops.*`、
> `src/region/threshold_ops2.*`；探针 `apps/probe/probe_region_morph.cpp`、
> `apps/probe/probe_thresholds.cpp`。

## 1. 形态学

| 算子 | 语义 |
|---|---|
| `erosion1(Region, StructElement, Iterations)` | 结构元**包围盒中心**为参考点，迭代腐蚀 |
| `dilation1(Region, StructElement, Iterations)` | 同上，膨胀 |
| `opening(Region, StructElement)` | 先腐蚀后膨胀（各一次） |
| `closing(Region, StructElement)` | 先膨胀后腐蚀 |
| `hit_or_miss(Region, SE1, SE2, Row, Column)` | `erosion(Region,SE1) ∩ erosion(complement,SE2)` 再平移 `(Row,Column)` |

验证（输入 7×7 矩形 (2,2)-(8,8)，SE=3×3 方形）：

- `erosion1` → bbox (3,3)-(7,7)，面积 25；
- `dilation1` → bbox (1,1)-(9,9)，面积 81；
- `opening` / `closing` → 原样，面积 49；
- `hit_or_miss`：输入单点 (5,5)、SE1=单点 (1,1)、SE2=3×3 边框、
  `Row=Col=0` → 输出 (4,4)；`Row=Col=1` → (5,5)。

结构元由 `vision_ops` 参数生成：`struct_element` 支持
`square` / `rectangle` / `cross` / `circle`（`width/height/radius`）。

## 2. fast_threshold

`fast_threshold(Image : Region : MinGray, MaxGray, MinSize)`

HALCON 的快路径：只扫描 `row % MinSize == 0` 的行作为种子，再按 8 邻域
生长所有满足阈值的像素。**结果不是完整 threshold**：若某连通块不接触
采样行，会被漏掉。

验证：8×8 图（3×3 块 + 单个像素，灰度 200）：

- `MinSize=2` → 10 像素；
- `MinSize=4` → 0（采样行 0/4/8 均未命中）。

## 3. hysteresis_threshold

`hysteresis_threshold(Image : RegionHysteresis : Low, High, MaxLength)`

- `>= High` 为种子；`< Low` 拒绝；
- 从种子按 8 邻域向 `>= Low` 的像素生长，最多 `MaxLength` 步。

验证：9×5 图，种子 (2,1)/(2,6)，中间 4 个灰度 100 的桥：

- `MaxLength=1` → 4 像素（种子+左右各 1）；
- `MaxLength=2` → 6 像素（全部桥接）。

## 4. auto_threshold

`auto_threshold(Image : Regions : Sigma)`

- 256 档直方图（可 Gaussian 平滑 Sigma）；
- 找局部峰，峰间取最小值作为分割阈值；
- 按灰度区间生成 Region（含背景段），按灰度升序返回。

验证：30×10、三峰（50/150/250 各 10 像素，其余 0）：

- 返回 4 个 Region，面积 `270 / 10 / 10 / 10`。

## 5. 测试

`vision_tests region` 的 `morphThresholdTest()`：

```
PASS morph.erosion1
PASS morph.dilation1
PASS morph.opening
PASS morph.closing
PASS morph.hit_or_miss
PASS threshold.fast.2
PASS threshold.fast.4
PASS threshold.hyst.1
PASS threshold.hyst.2
PASS threshold.auto
```

已知差异：`hit_or_miss` 的 `Row/Column` 参考点语义按上述探针拟合，
极端结构元组合未穷举；`auto_threshold` 的峰合并规则是简化版，复杂
直方图可能与 HALCON 分段数不同。
