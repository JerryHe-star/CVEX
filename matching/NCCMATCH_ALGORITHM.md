# nccMatch 算法说明（HALCON create/find_ncc_model 复刻）

- 最后更新：2026-11-16
- 代码：`matching/nccMatch.cpp` / `matching/nccMatch.h`（下文行号均指该 .cpp）
- 目标：按 `halcon.dll` 20.11 的 `create_ncc_model` / `find_ncc_model`
  反编译与运行时探针结果，复现**旋转灰度模板 + 金字塔 + 局部归一化 NCC**
  的建模、查找、细化、亚像素与结果 NMS。
- 与开源的 `ncc/`（Fastest_Image_Pattern_Matching，查找时旋转搜索图）是
  两套不同实现；本文件只描述 `nccMatch`。

---

## 0. 速览

```
create_ncc_model
  ├─ 灰度（OpenCV cvtColor）+ ROI/mask
  ├─ 2×2 均值金字塔（floor 尺寸）
  ├─ auto 层数 = floor(log2(min(w,h))) - 2
  ├─ auto 角度步长 = 2 / R，R = hypot(w/2,(h-1)/2)，上限 π/16
  ├─ 每层角度表：步长逐层×2（上限 π/16）、整圈/部分区间离散、0° 对齐
  └─ 每个角度预生成旋转模板：
       旋转（默认 cv2 warp；实验：HALCON IPBImageTransform 语义）
       → mask 内去均值/单位化 → int8 量化（K=127/max|T|）
       → 逐行能量/前缀和（早停上界）→ 顶层另留 float 供 OpenCV 回退

find_ncc_model
  ├─ 请求角度范围 ∩ 模型范围 → 每层参与的 pattern 索引（整圈按 2π 环绕）
  ├─ 搜索图 2×2 均值金字塔 + 顶层积分图
  ├─ 顶层：每个 pattern 全图相关（masked runs / int8 AVX2 / OpenCV float）
  │        → 阈值 minScore·0.9^top → 3×3 局部极大 → 完全相同候选合并
  ├─ 逐层细化（top-1 … 0）：5×5 位置 × ±1 pattern 索引
  │        → 每层后按 NumMatches 做软容量裁剪（0.9/0.8 分数带）
  ├─ 子像素：最低层 3×3×3 分数曲面（位置 ±1、pattern ±1）二次拟合
  └─ 结果 NMS（mask footprint 重叠比）+ MinScore/NumMatches 截断
```

---

## 1. 约定与数据结构

- 图像坐标：行 `row` 向下、列 `col` 向右；像素中心整数。
- 角度：**弧度**，正方向逆时针；API 输出弧度，MatchTool 显示角度。
- 模型参考点（模板中心）：`originCol=roi.x+(roi.width-1)/2`，
  `originRow=roi.y+(roi.height-1)/2`（[nccMatch.cpp:1745-1749](../shape_based_matching/matching/nccMatch.cpp#L1745-L1749)）。
- `NccPattern`：某层某角度的预旋转模板
  - `templ`（CV_32F，仅顶层全 mask 保留，OpenCV 回退用）
  - `templI8`（CV_8S，全 mask 稠密 int8 系数）
  - `coeff`（部分 mask 的紧凑 int8 系数）+ `coeffRowOffset`
  - `qScale`（`templ ≈ i8/qScale`）、`rowEnergy/rowSum/energyTotal`（早停）、
    `sumT/normT`（量化后的统计量）、`mask`（该角度参与像素的 RLE）、
    `refRow/refCol`（参考点在画布中的位置，默认画布中心）。
- `NccLevel`：`templ`（该层图）、`mask`、`numAngle/angleStep`、`patterns`。

---

## 2. 创建模板（create_ncc_model）

入口：`CreateNccModel`（[nccMatch.cpp:1728](../shape_based_matching/matching/nccMatch.cpp#L1728)）。

### 2.1 灰度、ROI 与 mask

- 彩色图用 OpenCV `cvtColor`（BGR2GRAY / BGRA2GRAY）转灰度并转 CV_8U。
- ROI 缺省为整幅模板；小于 8×8 报错。
- `mask` 为空 = ROI 内全 1；支持整幅模板或 ROI 尺寸，内部裁到 ROI 并转 RLE。
- 模型记录 ROI、mask、mask 的最小外接旋转矩形（结果 NMS 的 footprint）。

### 2.2 金字塔

HALCON `IPCreatePyramid` 的 **2×2 均值 + floor 尺寸**
（[nccMatch.cpp:322-349](../shape_based_matching/matching/nccMatch.cpp#L322-L349)）：

```
out(r,c) = (I(2r,2c)+I(2r,2c+1)+I(2r+1,2c)+I(2r+1,2c+1)+2) >> 2
尺寸 = floor(w/2) × floor(h/2)
```

不是 OpenCV 的 Gaussian `pyrDown`；模型侧与搜索侧必须同一套金字塔。

### 2.3 自动层数与自动角度步长

- **层数**：`floor(log2(shortSide)) - 2`（shortSide = min(ROI 宽,高)），
  最少 1 层；显式 NumLevels 不得超过 auto 值，最终夹到 [1,10]
  （[1798-1808](../shape_based_matching/matching/nccMatch.cpp#L1798-L1808)）。
- **角度步长 auto**：`step = 2/R`，其中
  `R = hypot(roi.width/2, (roi.height-1)/2)`（列半宽 w/2、行半高 (h-1)/2，
  反映 HALCON RL 的列包含语义）；上限 `π/16`，工程下限 `π/720`
  （[352-372](../shape_based_matching/matching/nccMatch.cpp#L352-L372)）。
  实测 `create_ncc_model` 的 angle_step 反推 R：case2 103.945、nut 60.81、
  gear 83.45、Dst5 112.43，与该式逐位吻合（Dst6 差 0.05%）。

### 2.4 每层角度表（离散化）

`makeAngleGrid`（[397-431](../shape_based_matching/matching/nccMatch.cpp#L397-L431)）：

- 该层步长：`step_l = min(π/16, baseStep × 2^l)`；
- **整圈**（extent ≥ 2π）：`n = max(2, round(2π/step_l))`，
  `step_eff = 2π/n`；起始角向下对齐到 `step_eff` 的整数倍（保证 0° 在网格上）；
- **部分区间**：`n = max(2, round(extent/step_l)+1)`，
  `step_eff = extent/(n-1)`；若区间跨 0°，起点再向下对齐并多留一个角。

每层保存 `numAngle/angleStep`；查找侧请求范围再映射到这些离散索引。

### 2.5 每个角度的旋转模板

`makePattern`（[620](../shape_based_matching/matching/nccMatch.cpp#L620)）：

1. **旋转模板**（默认路径）：
   `cv::getRotationMatrix2D(中心=(w-1)/2,(h-1)/2, angle)` +
   `warpAffine(INTER_LINEAR, BORDER_REPLICATE)`。
   `SBM_NCC_HALCON_WARP=1` 时改用 HALCON `IPBImageTransform` 的精确语义：
   6-double 矩阵按 (row,col) 解释
   （`row'=c·row−s·col+ty`、`col'=s·row+c·col+tx`），双线性
   `(int)(v+0.5)`，源坐标落在 `[-0.5,W−0.5]²` 才写出；与 HALCON pattern
   dump 逐像素平均差 0.0075 / 最大 1。
2. **域**：全 mask 用矩形；部分 mask 用旋转后的 mask；HALCON warp 模式下
   用“变换有效域”（等价于 HALCON 的 pattern region）。
3. **归一化**：mask 内去均值 → 若范数>1e-12 则单位化；mask 外置 0。
4. **量化**：`K = 127 / max|T|`，系数量化到 int8（`templI8` 或紧凑 `coeff`），
   并重新计算量化后的 `sumT/normT/rowEnergy/rowSum/energyTotal`
   （[433-518](../shape_based_matching/matching/nccMatch.cpp#L433-L518)）。
5. **顶层 float 模板**：全 mask 且预估内存 ≤512MB 时保留 `templ`，供
   OpenCV `matchTemplate` 粗搜回退；其余层/角度释放 float，只留 int8。
6. 模型大小估算 ≈ `角度数 × mask 像素数 × 1 B`（顶层 float 另加 4 B/px）；
   可用 `SBM_NCC_MODEL_MAX_MB=<MB>` 主动限制，默认交给分配器。

### 2.6 序列化

- 当前格式 **V5**（int8 系数 + 紧凑 mask + 每 pattern 的 RLE）。
- 读取同时兼容 **V6**（int16 系数，2026-11-16 实验格式）：按
  `q8 = round(q16 × 127/32767)`、`qScale ×= 127/32767` 转回 int8。
- 文件含模型头（origin/角度范围/步长/模板尺寸/metric）、每层图与 mask、
  每 pattern 的系数/统计量/mask。

---

## 3. 查找模板（find_ncc_model）

入口：`findNccImpl`（[1911](../shape_based_matching/matching/nccMatch.cpp#L1911)）。

### 3.1 请求角度范围与 pattern 索引

HALCON 语义（[1934-2005](../shape_based_matching/matching/nccMatch.cpp#L1934-L2005)）：

- 部分角度模型：请求范围夹到 `[modelStart, modelStart+extent]`；
- 整圈模型：请求角度按 2π 环绕映射到 pattern 索引（跨 ±180° 不丢）；
- 每层只枚举落在请求范围内的 pattern（`useIdx[l]`）；单角度请求不在网格上时
  补最近的 pattern；
- 角度输出按模型范围归一化（整圈折回 `[start,start+2π)`）。

### 3.2 搜索图与顶层准备

- 灰度化 + 2×2 均值金字塔（可用 `NccSearchCache` 预构建复用）；
- 顶层建两张积分图（`ΣI`、`ΣI²`），一次算好全图窗口均值/方差
  `NormMap`（仅全 1 mask 的 int8/float 路径使用）；
- 顶层阈值：`coarseThresh = max(0, minScore·0.9^top)`（HALCON 的 MinScore
  原样传入核心，粗层按 0.9 层差放宽；没有 0.25 下限）。

### 3.3 顶层全图相关（三条路径）

对每个参与 pattern（[2056-2185](../shape_based_matching/matching/nccMatch.cpp#L2056-L2185)）：

1. **非全 1 mask**（含 HALCON warp 模式）：按 mask 的 RLE runs 用积分图求
   `ΣI/ΣI²`，用紧凑系数的 `dotI8MaskAt` 做点积；
2. **全 1 mask + 小模板**（面积≤240 且工作量≤20M）：int8 稠密系数的
   AVX2 内核，一次给同一行 8 个输出位置打分；
3. **全 1 mask + 大模板**：`cv::matchTemplate(TM_CCORR)` + NormMap。

分数公式（全路径一致）：

```
n     = h*w（或 mask 面积）
sum   = Σ I
var   = Σ I² - sum²/n
dot   = Σ I · T_q / qScale
score = (dot - (sum/n)·ΣT_q) / (sqrt(var) · normT)
       use_polarity: max(0,score)；ignore_global_polarity: |score|
       最终 clamp 到 [0,1]
```

阈值以上做 **3×3 局部极大**（同一 scoreMap 跨视角复用，边界按 -1 处理），
得到顶层候选。候选按“行/列/角度/分数完全相同”去重（1e-6 容差，等价
HALCON 候选表插入的合并规则）。

### 3.4 候选列表语义

- 顶层不按 NumMatches 截断（HALCON 在“细化后的目标层”才做容量约束）；
- 逐层细化后，`dedupCands(2px, 1.5×该层角度步长)` 合并相邻角度/位置的重复；
- 若 `NumMatches>0` 且候选数超过它：保留前 N 名，再保留后面
  `≥0.9×`（第 0 层）/`≥0.8×`（更深层）第 N 名分数的条目
  （HALCON `HMatchInfoListNCC` 的分数带裁剪，名单可超过 N 条）；
  `NumMatches=0` 表示不限制。
- 历史启发式（best−0.35 全局余量、每位置轮转配额、pickCands）已删除。

---

## 4. 逐层细化

`for (l = top-1; l >= 0; --l)`（[2187-2343](../shape_based_matching/matching/nccMatch.cpp#L2187-L2343)）：

1. **位置窗口**：候选中心 ±2 像素（5×5）；
2. **角度窗口**：`ai0±1` 个该层 pattern 索引（整圈首尾回绕；部分角度越界跳过）；
3. **打分**：
   - 全 1 mask 且该层 pattern 都是全 mask：先对 5×5 每个位置算一次
     `ΣI/ΣI²`，3 个角度共用，再用 `nccDotGivenSums`（带 Cauchy-Schwarz
     逐行剩余能量上界早停）；
   - 其他情况：按 pattern 的 mask 逐角度逐位置 `nccAtIntI8`
     （masked 求和 + 点积，带同一早停上界；`ref` 不是画布中心时会先换算
     patch top-left）；
4. 每个候选只保留最优 `(row,col,angle,score)`；
5. 层末：`dedupCands` → 排序 → 上面的 NumMatches 软容量裁剪。

注意：细化阶段打分传 `Greediness=0`（只剪确定到不了 MinScore 的），
避免 HALCON 的贪心阈值误杀“粗层分数低、细层反超”的真候选。

---

## 5. 子像素

最低层每个候选取 **3×3 位置 × 3 个 pattern（角度 ±1）** 共 27 个分数
（[2348-2410](../shape_based_matching/matching/nccMatch.cpp#L2348-L2410)）：

- 位置邻域：`(row+dy, col+dx)`，`dy,dx ∈ {-1,0,1}`；
- 角度邻域：`ai0+dt`（整圈回绕）；
- 27 个分数拟合二次曲面（10 项基：`1,x,y,t,x²,y²,t²,xy,xt,yt`），
  解 3 元增量为 `(dx,dy,dt)`（`fitQuadraticNcc`）；
- 输出 `row+dy, col+dx, angle+dt·angleStep`；
- 参考点离最低层图像边界 `<2px` 时跳过子像素（HALCON 文档规则），
  避免越界样本的 0 分把二次曲面拉偏；
- `SubPixel` 只区分 none / 非 none（`interpolation` 与 `least_squares`
  在本实现中走同一条曲面拟合）。

---

## 6. 结果 NMS 与输出

[2411-2450](../shape_based_matching/matching/nccMatch.cpp#L2411-L2450)：

1. 位姿按 `(score 降序, row, col)` 排序；
2. 逐条检查 `score ≥ MinScore`；
3. `MaxOverlap < 1` 时，与已接受结果做 footprint 重叠比（mask 的最小外接
   旋转矩形 / 全 mask 用模板矩形，凸多边形交集 / min(面积)），
   超过 `MaxOverlap` 丢弃；
4. `NumMatches>0` 时截断到 NumMatches；
5. 输出 `row/col/angle/score`（弧度）。

---

## 7. 性能实现

| 手段 | 说明 | 代码 |
|---|---|---|
| int8 系数 + AVX2 | `vpmovsxbw` 展开 + `vpmaddwd`，16 lane 点积 | [809-876](../shape_based_matching/matching/nccMatch.cpp#L809-L876) |
| 顶层 8 输出并行 | 同一行 8 个候选位置同时累加 | [856-905](../shape_based_matching/matching/nccMatch.cpp#L856-L905) |
| mask runs 求和 | 顶层积分图 + 紧凑系数，按 RLE run 扫描 | [960-999](../shape_based_matching/matching/nccMatch.cpp#L960-L999) |
| 严格早停 | 逐行剩余能量上界 + 前缀中心化 | [1097-1158](../shape_based_matching/matching/nccMatch.cpp#L1097-L1158) |
| OpenMP | 顶层按 pattern、细化/子像素按候选并行 | 全文件 `#pragma omp` |
| 紧凑模型 | 部分 mask 只存 mask 内系数；非顶层释放 float | [433-518](../shape_based_matching/matching/nccMatch.cpp#L433-L518) |
| 搜索缓存 | `NccSearchCache` 复用灰度金字塔/顶层积分图 | `NccSearchCache::prepare` |

实测（同机）：case2 60° 1.4ms、case2 360° 1.7ms、螺母 1.0ms、齿轮 3.1ms、
Dst5 200 结果 5.1ms、Dst6 848×446 360° 约 35–40ms；Dst6 模型约 617MB。

---

## 8. 调试开关（默认均不影响结果）

| 开关 | 作用 |
|---|---|
| `SBM_NCC_DEBUG=1` | 准备/顶层/每层细化/子像素耗时与候选数 |
| `SBM_NCC_TOP_FLOAT=1` | 强制顶层走 OpenCV 浮点 `matchTemplate` |
| `SBM_NCC_MODEL_MAX_MB=<MB>` | 建模内存诊断上限 |
| `SBM_NCC_VERIFY_INTEGRAL=1` | 积分图和逐点求和的对照校验 |
| `SBM_NCC_HALCON_WARP=1` | 实验：HALCON `IPBImageTransform` 精确旋转（默认关） |
| `SBM_NCC_PAD_CANVAS=1` | 实验：居中大画布 pattern（需同时开 HALCON warp，默认关） |

历史开关（已删除）：`SBM_NCC_COARSE_MARGIN`（best−0.35 余量）、
`SBM_NCC_DUMP_CANDS`（粗层候选 dump）、pickCands 轮转配额。

---

## 9. 验证与已知差距

**验证基线（2026-11-16，默认参数）**

- `matchTest --selftest`：**PASS**
- `tools/halcon_ref/compare_with_halcon.py`：**20/21**（唯一超差：螺母
  1.21° 六角对称平台）
- NCC 用例（MinScore=0.5）：
  - case2 60° N=3：2/3（缺第三个 0.60 弱匹配）
  - case2 360° N=3：2/2（0.02/0.07px、0.011°）
  - 螺母 360°：1/1（0.03/0.01px，角度在 60° 对称平台）
  - 齿轮 360°：1/1（0.01px）
  - Dst5 360° N=200：2/2（第二匹配 1.2px/0.8°）
  - Dst6 360° N=5：5/5（≤0.05px、~0.0015）

**已知差距**

1. case2 60° 的 0.60 弱匹配在粗层被主目标的相邻角度响应挤出；
2. Dst5 第二匹配与 HALCON 差 ~1.2px/0.8°；
3. 根因不是打分（OpenCV/HALCON 单角度复算一致到 1e-4），而是 **pattern
   域/系数合成语义**：HALCON 的 240B 记录用 A/B 系数基按角度插值，
   画布是 `max(IPImageMinFormat(该角及相邻角)) + 3`、边距随层变化
   （实测 L0/L1/L2/L3 = 20/11/7/5）。`SBM_NCC_HALCON_WARP` /
   `SBM_NCC_PAD_CANVAS` 是这条线的实验开关，尚未达到可用状态。

---

## 10. 代码地图

| 功能 | 位置 |
|---|---|
| 灰度/金字塔 | [294-349](../shape_based_matching/matching/nccMatch.cpp#L294-L349) |
| auto 角度步长 / 角度网格 | [352-431](../shape_based_matching/matching/nccMatch.cpp#L352-L431) |
| 量化（int8） | [433-518](../shape_based_matching/matching/nccMatch.cpp#L433-L518) |
| 旋转 pattern / mask / 归一化 | [520-780](../shape_based_matching/matching/nccMatch.cpp#L520-L780) |
| 积分图 / NormMap | [103-320](../shape_based_matching/matching/nccMatch.cpp#L103-L320) |
| 顶层提取（float/int8/mask） | [790-1108](../shape_based_matching/matching/nccMatch.cpp#L790-L1108) |
| 细化点积 / 早停 | [1097-1333](../shape_based_matching/matching/nccMatch.cpp#L1097-L1333) |
| 3×3×3 子像素 | [2348-2410](../shape_based_matching/matching/nccMatch.cpp#L2348-L2410) |
| 结果 NMS / footprint | [1598-1760](../shape_based_matching/matching/nccMatch.cpp#L1598-L1760)、[2411-2450](../shape_based_matching/matching/nccMatch.cpp#L2411-L2450) |
| 建模主流程 | [1728-1910](../shape_based_matching/matching/nccMatch.cpp#L1728-L1910) |
| 查找主流程 | [1911-2450](../shape_based_matching/matching/nccMatch.cpp#L1911-L2450) |
| 序列化 | [2470-2778](../shape_based_matching/matching/nccMatch.cpp#L2470-L2778) |
