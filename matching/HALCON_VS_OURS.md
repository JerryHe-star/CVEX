# HALCON 20.11 形状匹配 vs 本实现：逐项对照

> 日期：2026-11-07
> 范围：`create_shape_model` / `find_shape_model`（含 scaled / aniso）的完整链路。
> 不含平面可变形匹配（`planarDeformMatch.cpp`）与 NCC（`nccMatch.cpp`），这两块另有文档。
> HALCON 版本：20.11 x64（`halcon.dll`），RVA 均相对模块基址。

本文回答三个问题：**HALCON 用的是什么、我们用的是什么、两者差在哪**。
所有“HALCON 行为”都来自反编译、运行时钩子或公开算子 oracle，不做参数猜测；
所有“本实现行为”都给出源码位置，读者可以逐行核对。

---

## 0. 证据等级

| 标记 | 含义 |
|---|---|
| **【反编译】** | 直接读 `CIPMatchShape.c` / `IPSBMMetrics.c` / `CIPNoise.c` / `CIPPyramid.c` / `CIPSkel.c` 的伪代码或汇编 |
| **【探针】** | 在本进程内钩住 HALCON 内部函数，dump 输入/输出逐像素或逐点比对 |
| **【Oracle】** | 用 HALCON 公开算子（`skeleton`、`estimate_noise`、`determine_shape_model_params`）作为参考实现 |
| **【A/B】** | 221 案例回归套件上切换某一实现，比较 recall / 位姿 / 角度 / 耗时 |

---

## 1. 一张表看完整链路

| 阶段 | HALCON 20.11 | 本实现 | 结论 |
|---|---|---|---|
| 彩色→灰度 | `(9797R + 19234G + 3735B + 0x4000) >> 15` | 同式 | **一致**（44 图 / 2358 万像素 0 差异） |
| 图像金字塔 | `IPCreatePyramid`：2×2 均值 `(a+b+c+d+2)>>2`，尺寸 floor | `reduceHalfHalcon` | **逐像素一致** |
| 搜索侧 NMS | **不做**（NMS 只在建模侧） | **不做** | **一致** |
| 模型侧梯度 | 3×3 Sobel 后算术 `>>2`，整数域；模型点不做预平滑 | 同（存 float，数值等同 int32） | **数值一致** |
| 模型侧 NMS | 4 方向量化 `\|gx\|,\|gy\|,\|gx±gy\|·724/1024`，`>=` 保留 | 同 | **一致** |
| 模型侧亚像素 | 3×3 幅值二次曲面，沿梯度方向，`\|t*\|>1.5` 放弃 | `gradientSubpixel` | **一致** |
| 细化 | `IPThinning`（CIPSkel.c） | `regionMorphology::Thinning` 逐像素复刻 | **一致**（117 组输入 0 差异） |
| 滞后 | low 阈值 NMS → 细化 → high→low 8 邻域生长 | 同序 | **一致** |
| 点缩减 | `Optimization` 按细化面积选 stride 1/2/3/4 | 同规则 | **一致** |
| 模型点坐标 | XLD 轮廓，像素中心 `+0.5`；3 度分叉点重复 3 次 | 同 | **一致**（wire 774/393/172/60 vs 777/390/172/61） |
| auto Contrast | 阈值稳定性扫描（`sub_1823EDC80`） | 逐行复刻 | **25/25 一致** |
| auto MinContrast | `IPEstimateNoise`（foerstner → immerkaer）+ `round(2.5σ)` | 逐行复刻 | **25/25 一致** |
| auto NumLevels | `floor(log2(max_extent))−2`；另有 `IPEstimateShapeModelLevels` 距离变换判据 | 只用前者 | **有差异**（wire 5 vs 4 层） |
| auto AngleStep | `acos(1−2/R²)`，钳制 ≤ π/16 | `2/R`，钳制 [0.25°,15°] | **一阶近似差 ~1.2%** |
| 视图生成 | **训练期**按 (angle, scale, aniso) 预生成点集 + 每视图 LSQ 校正 | **查找期**按请求角度解析旋转（`makeView`） | **机制不同** |
| 视图点记录 | 16B：整数偏移 + float 法向，偏移 `cvtss2si(x−0.5)` | 整数偏移（行 round、列 floor）+ float 法向 | **取整细节待闭环** |
| 搜索侧梯度 | 两平面 **int32**，stride=width，RL + `vmaskmovps`，内核里 `vcvtdq2ps` | 两平面 **float32**，padded，replicate 边界 | **数值等价，内存布局不同** |
| 打分核 | `sum += (gx·nx+gy·ny)·\|g\|⁻¹`；`\|g\|²>MinContrast²`；分母恒为 n | 同 | **一致** |
| 归一化 | AVX2/SSE-p 用未精化 `rsqrtps`，SSE-s 用 `1/sqrt`+Newton | AVX2 `rsqrtps`，标量精确 `1/sqrt` | **一致** |
| Metric | 0 有符号、1 取 `\|Σ\|`、2/3 逐点 `\|·\|` | 同 | **一致** |
| 贪心早停 | `thr(k)=min(k·s, k·e+(s−1)n)`，每 8 点 | 同式 | **一致** |
| 顶层扫描 | 按行/RL 段扫描，分数图取局部极大 | 按视角逐行扫 + 3×3 局部极大 | **结构等价** |
| 候选管理 | `HMatchInfoList`（136B/条），每层插入排序 | `vector<Pose>` + 排序 + 按位置轮转 | **策略不同** |
| 逐层细化 | 5×5 位置（粗层×2 ±2）、角度 ±1 档（环形回绕）、尺度 ±1 档 | 同位置/角度/尺度，角度越界跳过 | **基本一致** |
| 亚像素 | 27/81/243 个离散分数 + 二次曲面 LU 解 2~5 元；无连续重打分 | 同网格 + `fitQuadraticND`；**另加连续位姿重打分** | **多一步校验** |
| 训练侧视图 LSQ | 每个预生成视图求 `(x,y,angle,scale,aniso)` 校正 | 未复刻，用连续重打分补偿 | **已知差异** |
| 结果 NMS | `HRectangleOverlap` 旋转矩形 + AABB 预筛，组内 + 跨模型两轮 | 精确凸多边形交集 / min(面积)，一轮 | **语义一致，细节不同** |

---

## 2. 建模侧：参数自动值

### 2.1 auto Contrast（`sub_1823EDC80`）

HALCON 不是分位数，也不是 Otsu，而是**按阈值扫描轮廓的稳定性**：

1. 以步长 2 从低到高生成候选阈值；每个阈值做 NMS + `IPThinning` + 滞后，得到细化区域；
2. 用 3×3 膨胀后的对称差衡量相邻阈值区域稳定性：
   `score = 2 − symdiff(area) / max(area)`；
3. 保留 `≥0.9·最优` 的平台，再用 0.99 回溯；
4. 高阈值向上扩展：面积 `≥0.95·参考`、碎片度 `≤1.08·最小`；
   低阈值向下扩展：面积/碎片度容差 1.02 / 1.1；
5. 碎片度 `F = 连通分量数 / Σ round(area_i^1.25)`（`sub_1823F0F60`）。

本实现：[acEstimate](shapeMatch.cpp#L1462) 逐行复刻，包含候选生成、F 公式、
高斯平滑极值、上扫/下扫与直方图回退。

**验证**：25 个模板的 `contrast_low/high` 与 `determine_shape_model_params`
**25/25 完全一致**（无损 23/23 + JPEG 2/2）。

### 2.2 auto MinContrast：`IPEstimateNoise`

反编译链路：`IPEstimateNoise`（0x1110260）→ AVX `sub_1811102A0` / 标量
`sub_1811119E0`，前置步骤是 `CIPNoise.c` 的公共部分：

1. 灰度直方图取首/末非空 bin `f/l`；区间内非空 bin < 3 视为失败；
2. 端部 bin 与相邻 bin 之比 > 2（或相邻为空）时，两端各内移一格；
3. 对 `[lo,hi]` 阈值化，再做 **3×3 腐蚀**（`sub_1825EEB20(...,3,3,0)`）；
   面积 < 50 失败；
4. mode 0（`foerstner`）：中心差分 `gx=I(c+1)−I(c−1)`、`gy=I(r+1)−I(r−1)`，
   `τ ← 2.39221119 · mean(|g|² | |g|² ≤ trunc(τ+0.5))`；
   初值 `4σ_i²`，`|Δτ|≤0.05` 收敛，振荡取中点，最多 100 轮；
   首轮 <50 像素时用 `16σ_i²` 重试；`σ0 = 0.5√τ`；
5. mode 1（`immerkaer`）：`σ1 = √(π/2) · Σ|M*I| / (6|R|)`；
6. `IPCheckShapeModelParams` 先 mode 0（percent 20），失败才 mode 1；
   `σ0==0` 时取第二输出 `σ1`；两者失败 `σ=-1`；
7. `minContrast = round(2.5·max(σ,1))`，再钳到 `contrastLow`。

本实现：[estimateNoiseHalcon](shapeMatch.cpp#L387)，噪声在**模板 bbox** 上估计
（不是整幅原图，也不按 alpha 域）。25 个模板 `min_contrast` **25/25 一致**；
与 `estimate_noise('foerstner'/'immerkaer')` 逐值误差 **<1e-4**
（第 25 个是 alpha 图，公开算子按 alpha 域、create 按 bbox）。

### 2.3 auto NumLevels

- HALCON `create_shape_model` 主流程（反编译 `decompiled.c:1085-1106`）：
  `maxLevels = floor(log2(max_extent))`，auto 时 `levels = maxLevels − 2`
  （`maxLevels ≤ 3` 时取 1）。本实现同式（[shapeMatch.cpp:2872-2878](shapeMatch.cpp#L2872-L2878)）。
- HALCON 另有 `IPEstimateShapeModelLevels`：用距离变换 + 椭圆轴估计
  “最细结构能保留几层”。本实现**未复刻**。
- 实测差异：wire 模板 HALCON 4 层、我们 5 层（第 5 层只有 13 点）。
  这会影响粗层候选生成，是当前已知差异之一。

### 2.4 auto AngleStep

- HALCON：`acos(1 − 2/R²)`，即“最远模型点移动 2px”的**精确**圆心角；
  上限 `π/16`（11.25°），逐层翻倍。
- 本实现：`2/R`（一阶近似），钳制 [0.25°, 15°]，逐层 stride 翻倍
  （[autoAngleStep](shapeMatch.cpp#L2696)）。
- 两者在 R=24 时：`acos` 给 0.08271 rad，`2/R` 给 0.08368 rad，差 1.2%。
- 模型角度范围会向外扩半个步长（HALCON `get_shape_model_params` 实测行为），
  本实现相同（[shapeMatch.cpp:3098-3108](shapeMatch.cpp#L3098-L3108)）。

### 2.5 auto Optimization

HALCON 按**细化后轮廓区域面积**选点缩减档位（`IPMatchShape.c:36829-36848`）：

| 细化面积 | stride |
|---|---:|
| ≤ 1400 | 1（none） |
| ≤ 2100 | 2（low） |
| ≤ 2800 | 3（medium） |
| 其它 | 4（high） |

本实现先按 stride 1 提取 L0、拿到细化面积后重提
（[shapeMatch.cpp:2887-2991](shapeMatch.cpp#L2887-L2991)）。
用 `determine_shape_model_params` 交叉验证：bigModel1 685→1、bigModel2 723→1、
case2 608→1、印刷瓶盖 22306→4，四项全部一致。

---

## 3. 建模侧：梯度、边缘与点表

### 3.1 梯度算子

- HALCON `IPB3I2SobelXYOffs(..., 2, ...)`：3×3 Sobel 后**算术右移 2**
  （1/4 归一化），因此 `Contrast`/`MinContrast` 直接是灰度差刻度。
- 本实现 [sobelRow](shapeMatch.cpp#L576)：同样的核与 `>>2`，存成 float；
  金字塔层上不再做 5 抽头预平滑（HALCON 的 `IPGauss` 只用于 auto Contrast
  的阈值估计，不进模型点；实测模型在 `high = max|grad|/4+1` 处失效可证）。
- 搜索侧 [sobelPadded](shapeMatch.cpp#L726)：只在原图求导，边缘梯度复制进
  padding；HALCON 用 RL + `vmaskmovps` 不扩边。数值相同，布局不同。

### 3.2 NMS 与亚像素

- 4 方向量化：比较 `|gx|`、`|gy|`、`|gx±gy|·724/1024`，`>=` 保留。
- 亚像素：[gradientSubpixel](shapeMatch.cpp#L2253) 对 3×3 幅值拟合二次曲面，
  沿梯度方向求峰值 `t*`；`|t*|>1.5` 放弃修正。与 HALCON `IPGradientSubpixel` 同构。

### 3.3 细化与滞后

- HALCON 顺序：low 阈值 NMS → `IPThinning` → 以 high 为种子、在 low 的细化
  轮廓内做 8 邻域生长（`sub_1823F1660` / `sub_1823F0C80`）。
- 本实现 [extractEdgesHalcon](shapeMatch.cpp#L2401)：同序；
  细化调用 [thinMaskDispatch](shapeMatch.cpp#L2346)，内部是
  `regionMorphology::Thinning`——按 `CIPSkel.c` 逐像素复刻的 `IPThinning`
  （0/1/2 网格、8 邻域两趟删除、4 邻域提升、2×2 角点预清理、楼梯端点清理）。
- **验证**：在 HALCON 建模过程钩出的 **117 组真实 NMS 输入**上，
  与公开算子 `skeleton`（内部即 `IPThinning`）**逐像素 0 差异**。

### 3.4 轮廓采样与点表

本实现 [extractEdgesHalcon](shapeMatch.cpp#L2401)：

```
findContours(RETR_LIST, CHAIN_APPROX_NONE)
  → 每 stride 个轮廓点取一个
  → 丢弃最外一圈
  → 法向 = 整数像素处 Sobel 方向
  → 沿法向 gradientSubpixel 细化位置
  → 坐标 = 像素中心 + 0.5
  → 按原始像素去重（保留幅值最大）
  → 按细化骨架 8 邻域度数重复（deg≥3 重复 deg 次）
```

HALCON 的 out40 点表是 16B 记录 `{x, y, dr, dc}`（float），来自细化后的
分支 XLD：

- 3 度分叉像素会被每个分支各收录一次。dump 实测 wire L0：649 个不同像素、
  777 条记录，64 个 3 度像素 ×3，其余 ×1（度分布 2:583、3:64、1:6）。
- 本实现原来按像素去重，复刻后 wire 各层点数
  **774/393/172/60** vs HALCON **777/390/172/61**（改前 648/322/148/60）。
- bigModel2 各层 **618/306/151/75/36/16** vs HALCON **609/304/151/75/36/16**；
  整体平移后最近邻误差 **0.02–0.04px**。

> 平移量是每层坐标原点约定差 `δ_l = 1 − 0.5/2^l`：
> HALCON 用 `cx=(center+0.5)/2^l−0.5` 的 +0.5 中心约定，我们用 `(w−1)/2`。
> 该差值在候选网格上相互抵消，**不是几何误差**。

### 3.5 45° 方向过滤

HALCON 对**全分辨率轮廓列表**（模型头 `+0x48`）额外做
`|gx·gmag|≤0.8 && |gy·gmag|≤0.8` 的方向过滤；匹配点表（`+0x40`）没有这一步。
本实现没有全分辨率轮廓列表，因此也没有该过滤——对匹配点集**无影响**。

---

## 4. 模型表示与视图生成（最大的机制差异）

### 4.1 HALCON：训练期预生成 + 每视图 LSQ

- 模型每个视角存 128B 描述符 + 点数组；`(angle, scale, aniso)` 网格在
  `create_*_shape_model` 时就展开。
- 每个预生成视图跑 `IPFitShapeModelLeastSquares`，求该视图的等效
  `(x, y, angle, scale, aniso)` 校正；查找时用 `nominal + correction`。
- 校正的目的是补偿“把模板图像旋转/缩放后重新提边”带来的离散化误差。

### 4.2 本实现：查找期解析旋转

- 模型只存每层点集；`makeView` 在查找期按请求角度/尺度解析旋转
  （[makeView](shapeMatch.cpp#L3360)）：

```
offsetR = −sin(a)·col·scaleC + cos(a)·row·scaleR
offsetC =  cos(a)·col·scaleC + sin(a)·row·scaleR
```

- 法向按 `A^{-T}`（`A = R·S`）变换并重新单位化。
- **没有训练期视图 LSQ**；位姿是连续的，但每个候选的分数是在离散网格上
  采样后再做亚像素拟合。

### 4.3 差异与影响

| 项 | HALCON | 本实现 |
|---|---|---|
| 视图生成时机 | 训练期，全部预生成 | 查找期，按需生成并缓存 |
| 内存 | 视角数 × 点数 × 16B | 只存当前层用到的视图 |
| 离散视角误差 | 训练期 LSQ 校正 | 亚像素阶段连续重打分补偿 |
| 宽角度启动成本 | 建模慢、查找快 | 建模快、查找按需付 `makeView` |

这是**结构性差异**，不是参数差异。我们的 `makeView` 解析旋转在数学上更连续，
但 HALCON 的“先旋转图像再提边 + 每视图 LSQ”会产生不同的点集离散误差，
这是 1105 弱匹配位姿差异的一个来源。

---

## 5. 查找侧：梯度、打分与早停

### 5.1 搜索金字塔

与建模侧相同：`IPCreatePyramid` 的 2×2 均值、floor 尺寸。
已用 `dump_pyramid` 探针 dump HALCON **模型侧和查找侧**金字塔，
与 `reduceHalfHalcon` **逐像素 0 差异**；`cv::pyrDown` 已删除。

### 5.2 梯度存储

| 项 | HALCON | 本实现 |
|---|---|---|
| 类型 | 两平面 int32 | 两平面 float32 |
| 布局 | 行连续，stride=width | padded（pad = 最大半径 + 16） |
| 边界 | RL 有效区 + `vmaskmovps`，不扩边 | replicate 到 padding |
| 打分时转换 | `vcvtdq2ps` | 已是 float |

数值上等价：整数 Sobel `>>2` 的结果在 float 中可精确表示。
差异只在内存带宽、缓存行为和边界扫描范围。

### 5.3 打分核

HALCON（`IPSBMMetrics.c`，21 个 CPU 档实现）：

- 视图点记录 16B：`整数偏移 + float 法向`，偏移 = `cvtss2si(x−0.5)`
  （HALCON 坐标下等价于最近邻），**不做双线性**。
- 逐点：

```
m2  = gx² + gy²
sum += (gx·nx + gy·ny) · (1/√m2)      // 仅当 m2 > MinContrast²
score = metric(sum) / n               // 分母恒为 n，未通过阈值的点记 0
```

- `1/√m2`：AVX2/SSE-p 档用**未精化** `_mm_rsqrt_ps`；SSE-s 档用
  `1/sqrt` + 一次 Newton。
- Metric：0 有符号，累加后 `max(0,·)`；1 累加后 `|Σ|`；
  2/3 逐点 `|dot|` 后累加。
- 每 8 个模型点检查一次早停；每 8 列（AVX2）并行。

本实现 [scoreRow8](shapeMatch.cpp#L3829)：

- 每个模型点**一次 load** 取 `[nx,ny]` 像素对（整数偏移）；
- AVX2 8 lane、FMA、`_mm256_rsqrt_ps`；标量路径
  [scoreViewScalar](shapeMatch.cpp#L3684) 用精确 `1/sqrt`；
- `m2 > minContrast²` 才累加，分母仍为 n；
- Metric 0/1/2 映射与 HALCON 相同。

**视图偏移取整（2026-11-07 复核）**：HALCON 对两个分量都做
`cvtss2si(x−0.5)`。本实现的模型点是“像素中心 +0.5”、原点 `(w−1)/2`，
坐标约定与 HALCON 相差一个常数，取整不能直接照抄成 round 或 floor。
三种组合的实测：

| 版本 | selftest 合成尺度图（真值 0.85） | 221 recall / accurate / pos | 结论 |
|---|---|---|---|
| 两轴 round | 锁到 0.90，score 0.69，**FAIL** | 61.58% / 218 / 0.97px | 否决 |
| 两轴 floor | 0.85 / 0.996，PASS | 61.03% / 179 / 1.24px | 通过但指标更差 |
| **行 round / 列 floor（当前）** | **0.85 / 0.998，PASS** | **61.03% / 191 / 1.13px** | **保留** |

两轴 round 在 221 上指标最好，但它在合成真值图上把 0.85 锁成 0.90，
是**采样错误**造成的假提升，不能采用。两轴 floor 最接近
`cvtss2si(x−0.5)` 的字面语义，但在我们的整数候选网格下会改变尺度峰
位置，221 指标也更差。最终逐轴语义需要 dump HALCON 视图的 16B
偏移记录来闭环（§7 第 2 条）。

### 5.4 贪心早停

HALCON（`Greediness.analysis.md`，已确证）：

```
g' = min(g, 0.99999988)
e  = (1 − g'·s) / (1 − g')
thr(k) = min(k·s, k·e + (s−1)·n)     // k = 0, 8, 16, …, n
```

- `k < (1−g)n`：宽容期，阈值多为负，几乎不剪枝；
- `k ≥ (1−g)n`：要求运行平均分 ≥ s。
- 每模型目标分数 `s = MinScore · pow(0.9 + 0.1·y, NumLevels−1)`；
  `y` 的确切语义尚未完全闭环。

本实现 [scoreRow8](shapeMatch.cpp#L3841) 同式，每 8 点检查；
细化阶段固定 `greediness=0`（保守下界，避免剪掉“粗层低、细层反超”的真候选）；
顶层粗阈值取 `s = MinScore·pow(0.9+0.1·MinScore, levels−1)`，并钳到
`[0.30, MinScore]`（[shapeMatch.cpp:4622-4631](shapeMatch.cpp#L4622-L4631)）。

### 5.5 顶层扫描与候选管理

| 项 | HALCON | 本实现 |
|---|---|---|
| 顶层分数图 | 按行/RL 段扫描，内核内归一化/阈值 | 按视角逐行扫，写 `scoreMap` |
| 局部极大 | 未在反编译中看到显式 3×3 NMS | 3×3 `>=` 局部极大 + 粗阈值 |
| 候选表 | `HMatchInfoList`（136B/条），每层插入排序 | `vector<Pose>` + 排序 |
| 名额 | 未见显式全局名额 | `candCap=max(800,8N)`；细化下限按点数/角度分档 |
| 角度分段 | 查询范围按 2π 分 1–3 段与模型范围求交 | 单一线性网格，不做环形回绕 |
| 位置轮转 | 无 | `pickByPosition`：4px 格先发最高分，再发次高 |

我们的 `pickByPosition` 是为宽角度（0–360°）加的：同一位置会有几十个角度副本，
纯按分数截断会让少数目标吃光名额。HALCON 用 `HMatchInfoList` 的插入/排序
策略，没有这个“位置轮转”概念，但两者都保证同位置多角度假设不会被过早全剪。

### 5.6 逐层细化

- HALCON：粗层坐标 ×2 ±2（5×5），角度 ±1 档并**环形回绕**，尺度/aniso ±1 档。
- 本实现：[shapeMatch.cpp:4906-4975](shapeMatch.cpp#L4906-L4975) 位置 5×5、
  角度 ±1 档（越界跳过）、尺度/aniso ±1 档；5 个相邻列合并成一次 8 lane 打分。
- 差异：角度回绕（HALCON 在 0/360 边界连续，我们在边界少一档候选），
  以及尺度/aniso 的候选预算。

### 5.7 亚像素

HALCON：

1. 以候选为中心取 `3×3 位置 × 3 角度 × 3 尺度 × 3 aniso` 的离散分数
   （普通 27、scaled 81、aniso 243 个）；
2. 拟合二次曲面，解 2/3/4/5 元线性方程组（LU）；
3. `|Δ|>0.501` 或矩阵奇异 → 逐轴三点抛物线；
4. **没有连续位姿重打分**；`SubPixel` 只控制是否做、以及 `least_squares`
   的迭代档位。

本实现：

1. 同样取 27/81/243 个分数（[shapeMatch.cpp:5082-5141](shapeMatch.cpp#L5082-L5141)）；
2. [fitQuadraticND](shapeMatch.cpp#L4141)：利用 3 进制网格的正交性直接求
   二次项系数，LDL^T 检查正定，`|Δ|≤0.501` 才接受；
3. 失败时逐轴 `parabPeak` 兜底；
4. **额外**用连续位姿 `scoreContinuous` 双线性重打分，分数不低于离散分数
   才接受 LSQ 位姿（[shapeMatch.cpp:5205-5225](shapeMatch.cpp#L5205-L5225)）。

为什么保留这“多出来的一步”：HALCON 在训练期对每个预生成视图做过 LSQ 校正，
查找侧只解 2~5 元并直接采用；我们没有训练期校正，如果也直接采用离散 LSQ，
A/B 显示 mean angle 从 0.97° 退化到 1.41°。连续重打分是**等效校验**，
不是 HALCON 原语。A/B（旧基线）：

| 配置 | recall | mean pos | mean angle | find |
|---|---:|---:|---:|---:|
| 连续重打分（保留） | 60.85% | 1.15px | **0.97°** | 2287ms |
| 去掉连续重打分 | 60.66% | **1.13px** | 1.41° | **2145ms** |

因此保留连续重打分；它换来的是角度精度，代价约 140ms。

### 5.8 结果 NMS

- HALCON：`HRectangleOverlap`（旋转矩形）+ AABB 预筛；组内一轮 + 跨模型一轮；
  `HQSort` 多键（`+0x40`、score、`+0x10`）。
- 本实现：[rectOverlapRatio](shapeMatch.cpp#L4325) 精确凸多边形裁剪，
  交集面积 / 较小矩形面积；按 score 降序、`NumMatches` 截断，**只有一轮**
  （[shapeMatch.cpp:5259-5292](shapeMatch.cpp#L5259-L5292)）。
- 语义一致（`MaxOverlap` 定义相同），差异在轮次和 tie-break 键。

---

## 6. 数值验证与实测

### 6.1 与 HALCON 逐像素/逐点一致的项目

| 项目 | 验证方式 | 结果 |
|---|---|---|
| 2×2 均值金字塔 | `dump_pyramid` 钩 35 个调用点，模型侧 + 查找侧 | **0 差异**，尺寸 floor 一致 |
| 模型点表 | `dump_model_points` 钩 `sub_1823D7100` | 点数 774/393/172/60 vs 777/390/172/61；平移后 **0.02–0.04px** |
| 分叉点权重 | 同上，逐像素度分布 | 3 度点 ×3，其余 ×1 |
| IPThinning | 117 组真实 NMS 输入 vs `skeleton` | **逐像素 0 差异** |
| auto Contrast | 25 模板 vs `determine_shape_model_params` | **25/25** |
| auto MinContrast | 25 模板 vs `determine_shape_model_params` | **25/25** |
| 噪声 σ | vs `estimate_noise` 公开算子 | 24/25 **<1e-4**（第 25 个 alpha 域） |
| 灰度公式 | 44 张彩图 / 2358 万像素 | **0 差异** |
| 模型梯度刻度 | `IPB3I2SobelXYOffs(...,2,...)` | 内部像素 100% 一致（边界舍入另计） |

### 6.2 221 案例回归（2026-11-07，当前偏移规则）

- recall **61.03%**（旧基线 58.46%）
- matched **332**，accurate **191**，precision **56.95%**
- mean pos **1.13px**
- mean angle **1.35°**；剔除唯一的对称歧义案例（src_dst Dst10）后 **0.17°**
- find 总耗时 **2405ms**，**0 error**

补充：两轴 round 变体在 221 上是 61.58% / 335 / 218 / 0.97px，
但它在合成尺度图上把真值 0.85 锁成 0.90（score 0.69），
`matchTest --selftest` 直接失败，因此不采用（见 §5.3）。

### 6.3 1105 电池托盘（360°，min-score 0.5，各取 50 个匹配，角度按 180° 对称折算）

| 模板 | 平均角误差（mod 180°） | 中位角误差 | 我们 / HALCON 匹配数 |
|---|---:|---:|---:|
| bigModel1 | 0.23° | 0.15° | 50 / 80 |
| bigModel2 | 0.18° | 0.18° | 41 / 46 |
| bigModel3 | 0.93° | 0.67° | — |
| bigModel4 | 2.29° | 1.41° | — |

bigModel3/4 是弱纹理/重复纹理模板，位置配对本身存在歧义；bigModel1 的
HALCON 匹配数包含较多重复/弱匹配。

### 6.4 速度（历史同机基准，Ryzen 7 5800H，16 线程）

| 场景 | HALCON 20.11 | 本实现 |
|---|---:|---:|
| Dst10/Src10（3648²，14 角度，200 候选） | 26–29ms | 35–40ms |
| 同上进程端到端 | 200–215ms | 180–195ms |
| Dst5/Src5 `least_squares` | 8.8ms | 20.75ms（旧 ICP 版本） |

主要的剩余速度差在搜索侧梯度带宽（float32 双平面 vs int32 双平面）
和候选数/早停效率；搜索算法本身已经不是瓶颈。

---

## 7. 已知差异清单（按影响排序）

1. **训练期视图 LSQ**：HALCON 对每个预生成视图求 `(x,y,angle,scale,aniso)`
   校正；我们未复刻，改用亚像素连续重打分（A/B 见 §5.7）。
2. **视图偏移逐轴取整**：HALCON 用 `cvtss2si(x−0.5)`；我们当前是
   “行 round、列 floor”。两轴 round 会在合成尺度图上锁错尺度，
   两轴 floor 的 221 指标更差；最终语义需要 dump HALCON 视图的
   16B 偏移记录来闭环（§5.3）。
3. **auto NumLevels**：`IPEstimateShapeModelLevels` 的距离变换/椭圆轴判据
   未复刻；wire 5 层 vs HALCON 4 层。
4. **候选管理**：HALCON `HMatchInfoList` 136B/条、每层插入排序、
   角度范围 1–3 段求交；我们用 vector + 位置轮转 + 单一线性格。
5. **打分数值细节**：HALCON int32 梯度 + 内核内转换、RL/掩码边界；
   我们 float32 padded 梯度 + replicate 边界。数值等价，累加顺序与
   FMA 收缩会带来 1e-7 级差异。
6. **结果 NMS**：HALCON 组内 + 跨模型两轮、`HQSort` 多键；我们一轮、
   score 降序 + 位置/角度 tie-break。
7. **45° 方向过滤**：HALCON 只作用于全分辨率轮廓列表（`+0x48`），
   匹配点（`+0x40`）不受影响；我们没有该列表，因此也没有这一步。
8. **平面可变形匹配 / NCC**：不在本文范围，分别见
   `planarDeformMatch.cpp` 与 `nccMatch.cpp`。

---

## 8. 源码索引

| 功能 | 位置 |
|---|---|
| 灰度化（HALCON 整数公式） | [shapeMatch.cpp:229](shapeMatch.cpp#L229) |
| 2×2 均值金字塔 | [shapeMatch.cpp:280](shapeMatch.cpp#L280) |
| 金字塔构建 | [shapeMatch.cpp:302](shapeMatch.cpp#L302) |
| IPEstimateNoise 复刻 | [shapeMatch.cpp:387](shapeMatch.cpp#L387) |
| Sobel（整数 >>2） | [shapeMatch.cpp:576](shapeMatch.cpp#L576) |
| padded 搜索梯度 | [shapeMatch.cpp:726](shapeMatch.cpp#L726) |
| auto Contrast | [shapeMatch.cpp:1462](shapeMatch.cpp#L1462) |
| 模型侧二次曲面亚像素 | [shapeMatch.cpp:2253](shapeMatch.cpp#L2253) |
| IPThinning 调度 | [shapeMatch.cpp:2346](shapeMatch.cpp#L2346) |
| 模型点提取（NMS/细化/滞后/抽样/分叉权重） | [shapeMatch.cpp:2401](shapeMatch.cpp#L2401) |
| 建模主流程 | [shapeMatch.cpp:2804](shapeMatch.cpp#L2804) |
| auto AngleStep | [shapeMatch.cpp:2696](shapeMatch.cpp#L2696) |
| 视图生成（整数偏移 + 法向） | [shapeMatch.cpp:3360](shapeMatch.cpp#L3360) |
| 连续位姿打分 | [shapeMatch.cpp:3711](shapeMatch.cpp#L3711) |
| AVX2 打分核 + 贪心早停 | [shapeMatch.cpp:3829](shapeMatch.cpp#L3829) |
| 二次曲面 LSQ | [shapeMatch.cpp:4141](shapeMatch.cpp#L4141) |
| 查找主流程 | [shapeMatch.cpp:4376](shapeMatch.cpp#L4376) |
| 顶层扫描 | [shapeMatch.cpp:4619](shapeMatch.cpp#L4619) |
| 逐层细化 | [shapeMatch.cpp:4906](shapeMatch.cpp#L4906) |
| 亚像素 LSQ + 连续重打分 | [shapeMatch.cpp:5082](shapeMatch.cpp#L5082) |
| 结果 NMS | [shapeMatch.cpp:5259](shapeMatch.cpp#L5259) |

---

## 9. 一句话总结

两边的**数学模型已经对齐**：同一套灰度化、2×2 均值金字塔、整数 Sobel 刻度、
NMS/细化/滞后、点表、归一化点积、贪心早停、二次曲面 LSQ 和旋转矩形 NMS。
剩余差异集中在**工程实现和训练侧预处理**：HALCON 预生成视图并做训练期 LSQ，
我们用查找期解析旋转 + 连续重打分；HALCON 用 int32 梯度和 RL 掩码，
我们用 float32 padded 梯度；自动层数与候选管理尚未逐行复刻。
在 221 案例上，当前实现 recall 61.03%、mean pos 1.13px、mean angle 0.17°
（剔除对称歧义案例）、0 error。
