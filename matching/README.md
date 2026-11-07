# matching —— 形状匹配的复现实现

本目录按 `reference/halcon_shape_model_decompiled.c`（HALCON 20.11 `halcon.dll` 的
Hex-Rays 反编译）复现了 `create_shape_model` / `find_shape_model` 的边缘方向匹配，
与仓库里原有的 `line2Dup.cpp`（Linemod）是**两套独立算法**。

```
shapeMatch.h / .cpp            形状匹配公开接口与实现（AVX2 + OpenMP）
nccMatch.h / .cpp              NCC 匹配（预旋转模板 + int8/AVX2 + 按 mask 紧凑存储）
templateMask.h / .cpp          模板 mask：二值输入、行主序 RLE、旋转/缩放/序列化
matchTest.cpp                  自检 + 两种算法的对照工具（--ncc / --mask）
HALCON_GAP_AND_SPEEDUP.md         与反编译的逐项对比、速度差距归因、提速清单、
                                  scaled/aniso、NCC 与 SubPixel 的实现记录
```

## 0. 模板 mask / ROI

- 创建接口接收二值 `cv::Mat`（`CV_8U`，0 = 排除，非 0 = 参与）；
- 内部与模型文件使用**行主序游程编码（RLE）**存储：`rowOffset + (start,length)`；
- 空 mask = ROI 内全 1，行为与旧版矩形模板一致；
- `shapeMatch`：按 mask 过滤每层特征点，查找阶段无额外成本；
- `nccMatch`：严格 masked NCC——均值/方差/面积、系数、点积都只在 mask 内计算；
  全 1 mask 仍走原来的矩形快速路径；
- NMS footprint 用 mask 的最小外接旋转矩形，而不是整幅模板矩形（全 1 mask
  退化为模板矩形）；与 HALCON `smallest_rectangle2` 语义一致。

MFC 测试界面（`MatchTool`）：

- `Draw ROI`：在 **Src/搜索图** 上拖矩形，裁出小图作为模板；
- `Brush`：在 Dst 模板上涂刷；`Erase` 勾选时擦除，右键涂刷恢复；
- `Apply Mask`：用当前 mask 重建模型；
- `Clear`：恢复全 1 mask；
- 右侧参数区改成 **Basic / Shape / Scale / Mask** 四页 Tab：
  Basic 放 Language/Algorithm 和 Parameter Setting，Shape/Scale 放各自建模参数，
  Mask 放 ROI/涂刷按钮，避免原来的分组框互相压住；
- 模板创建与匹配分离：创建模板后，换 Src 图可直接 Execute，模型不会因换搜索图而重建。

命令行：

```bash
matchTest template.png search.png --ncc --mask mask.png \
  --angle-start -180 --angle-extent 360 --min-score 0.5 --num-matches 5
```

## 1. 从反编译代码里能确定的（本实现照抄）

| 项目 | 反编译位置 | 本实现 |
|---|---|---|
| `create_shape_model` 主流程 | `decompiled.c:8` | `CreateShapeModel` |
| 边缘提取 + 包围盒 | `:1044` `HRLBorder` | `edgeMaskQuantized()`（4 方向量化 NMS + 双阈值滞后 + 亚像素点/方向） |
| 缩边半径 | `:1045-1049` `v106 = (v9<=0)?64:max(8,1<<v9)` | `CreateShapeModel` 里的 `shrink` |
| 金字塔最大层数 | `:1085` `v119 = floor(log2(max_extent))` | 同 |
| auto 层数 | `:1102-1106` `v120 = v119-2; if (v119<=3) v120=1; levels = min(请求, v120)` | 同 |
| 模型归心 | `:1094` `HRLMove2(..., -v164, -v165, ...)` | 参考点 = 模板 ROI 中心 |
| 模型收尾 | `:1113` `IPFinishShapeModel` | 每层特征点 + 角度表 |
| `find_shape_model` 主流程 | `decompiled.c:1358` | `FindShapeModel` |
| 金字塔搜索骨架 | `:6875` `IPFindShapeModel_core` | 顶层穷举 + 逐层细化 |
| 搜索图金字塔 | `:7986` `IPCreateSearchPyramid` | `buildPyramid()`（`cv::pyrDown`）+ `sobelBoth()`（AVX2 16 像素/轮 + NT store + OpenMP） |
| 相似度计算 | `:9307` `IPMatchShapeSimilarity` | 顶层 `scoreRow8I16()`（int16 madd，8 候选/条）/ 细化 `scoreRow8()`（AVX2 float 8 lane）+ `scoreViewScalar()` |
| 候选/早停 | `:9307` 内核 a10 | 顶层分数图局部极大 + 8 点严格上界早停 + 跨角度 NMS |
| 子像素几何 | `:12997-13170` `IPAngle_ll` / `IPAbstand_pl` / `IPAbstand_pp` / `IPProjection_pl` | 3×3×3 分数曲面 LSQ（`fitQuadratic`）+ Top-K 局部点到线 ICP（`refinePose`） |
| 结果重叠抑制 | `IPRemoveOverlappingMatches` | 旋转矩形交集 / min(面积)，与 MaxOverlap 比较 |
| 结果结构 136 字节/条 | `:12539` `HQSort(..., 136LL, ...)` | `Match` |
| `create_scaled_shape_model` | `CIPMatchShape.c:1593-2426` | `CreateScaledShapeModel` |
| `create_aniso_shape_model` | `CIPMatchShape.c:3070-3977` | `CreateAnisoShapeModel` |
| `find_scaled_shape_model` | `CIPMatchShape.c:5538-5546` | `FindScaledShapeModel` |
| `find_aniso_shape_model` | `CIPMatchShape.c:6564-6590` | `FindAnisoShapeModel` |
| 尺度自动步长 | `IPFinishShapeModelSub` §3.4 | `autoScaleStep` / `autoAnisoStep` |
| 尺度逐层离散化 | `IPFinishShapeModelSub` §4.3 | `discretizeRange`（每层重算 numScale/numAniso） |
| 连续范围 → 索引 | `IPComputeLevelRanges` 0x23B94A0 | 按请求子区间重建每层网格 |

**auto 角度步长**：反编译里没直接读到，用真实 HALCON 实测反推得到
`AngleStep · R_max = 2`（`R_max` = 特征点到参考点的最大距离）。
四组不同尺寸模型的验证：

| 模型 | 实测 R_max | HALCON auto step | `2 / R_max` |
|---|---|---|---|
| 64×64 圆 | 21.6 | 0.092681 | 0.0926 |
| 128×128 圆 | 42.8 | 0.046782 | 0.0467 |
| 256×256 圆 | 85.8 | 0.023299 | 0.0233 |
| 512×512 圆 | 170.8 | 0.011706 | 0.0117 |

## 2. 相似度

HALCON 文档给出的度量是方向向量的归一化点积均值：

```
Score = (1/n) · Σ cos(φ_model_i − φ_image_i)
```

实测（白色圆盘，搜索图与模板逐像素相同）：

| 场景 | HALCON 分数 | 结论 |
|---|---|---|
| 正立 | 0.9847 | 取带符号 cos 的均值 |
| 对比度减半 | 0.9847 | 与幅值无关，只看方向 |
| 反相 + `use_polarity` | 找不到高分 | 不是 `|cos|` |
| 反相 + `ignore_global_polarity` | 0.9846 | 允许整体取反 |

本实现按 `Metric` 分三种：

| Metric | 分数 |
|---|---|
| `use_polarity` | `max(0, Σcos / n)` |
| `ignore_global_polarity` | `|Σcos| / n` |
| `ignore_local_polarity` | `Σ|cos| / n` |

### 2.1 搜索侧 NMS 的四个阶段

搜索阶段不是一次 NMS，而是逐层收紧的四步：

1. **顶层 scoreMap 的 3×3 局部极大**
   对每个 `(角度, 行尺度, 列尺度)` 组合生成顶层分数图，逐像素与 8 邻域比较，
   `>=` 保留平台值，并过滤掉低于粗层阈值 `coarseThresh` 的点。
   此时只保证“位置局部最大”，不同角度/尺度之间尚未去重。
   [shapeMatch.cpp:3243-3295](../shape_based_matching/matching/shapeMatch.cpp#L3243-L3295)

2. **跨角度/尺度候选 NMS**
   所有视角的候选按分数降序排序，用 2px 网格查周围 3×3 格；位置差 ≤1.5px、
   角度索引差 ≤`1.5×strideAng`、尺度差 ≤`1.5×该层步长` 的候选只留高分者。
   之后用 `pickByPosition()` 按 4px 空间格轮转发名额：每个位置先拿最高分假设，
   再拿第二高，避免宽角度时少数目标吃光候选。
   [shapeMatch.cpp:3319-3369](../shape_based_matching/matching/shapeMatch.cpp#L3319-L3369)

3. **每层细化后的 NMS**
   每往下一层，重新产生候选并去重：位置差 ≤2px、角度差 ≤`1.5×该层角度步长`、
   尺度差 ≤`1.5×该层尺度步长`；再按 4px 网格轮转截断。
   [shapeMatch.cpp:3500-3529](../shape_based_matching/matching/shapeMatch.cpp#L3500-L3529)

4. **最终结果 NMS**
   用旋转矩形计算交集面积 / 较小矩形面积；超过 `MaxOverlap` 时抑制低分候选，
   最后按 `NumMatches` 截断。
   [shapeMatch.cpp:3833-3862](../shape_based_matching/matching/shapeMatch.cpp#L3833-L3862)

建模侧另有一套“4 方向量化 NMS + 双阈值滞后 + MinContrast 过滤”，
负责把边缘带压成一条脊线，属于模型点提取，不是搜索候选 NMS。
[shapeMatch.cpp:610-714](../shape_based_matching/matching/shapeMatch.cpp#L610-L714)

### 2.2 `makeView`：旋转模型点，不旋转搜索图

查找时搜索图始终不旋转。`makeView` 对每个模型点先按 `(scaleR, scaleC)` 缩放，
再按角度旋转，得到相对候选中心的偏移：

```
offsetR = -sin(a)·col·scaleC + cos(a)·row·scaleR
offsetC =  cos(a)·col·scaleC + sin(a)·row·scaleR
```

法向按 `A^{-T}`（`A = R·S`）变换并重新单位化。连续偏移被拆成整数偏移
`iR/iC` + 双线性权重 `w00..w11`，见
[shapeMatch.cpp:1633-1688](../shape_based_matching/matching/shapeMatch.cpp#L1633-L1688)。

顶层还有 `makeViewI16`：偏移四舍五入成整数，法向量化到 Q9（±512），
打分用整数 `madd`，不做双线性；它只用于选候选，最终分数仍走 float 路径。
[shapeMatch.cpp:1720-1769](../shape_based_matching/matching/shapeMatch.cpp#L1720-L1769)

`ensureViews()` 按需生成并缓存当前层、当前角度/尺度组合的视图，
所以搜索图只需建一次金字塔和梯度，所有角度共用同一份梯度平面。
[shapeMatch.cpp:3050-3087](../shape_based_matching/matching/shapeMatch.cpp#L3050-L3087)

### 2.3 “第 0 层 + 亚像素”的两级

代码中的“第 0 层 + 亚像素”是最后一大阶段：先回到最低可用层
（普通模型是 level 0，做 `lowestLevel` 自适应后是 `lowest0`）重新打全分数，
再做两级亚像素。

**第一级：分数曲面拟合**

对候选取 3×3 位置 × 角度 ±1 档 × 行/列尺度 ±1 档：普通模型 27 个分数，
scaled 81 个，aniso 243 个。拟合二次曲面，解出
`Δrow/Δcol/Δangle/Δscale`；矩阵奇异或偏移过大时退回逐轴三点抛物线。
最后用连续位姿重新打分，分数不下降才接受。
[shapeMatch.cpp:3540-3710](../shape_based_matching/matching/shapeMatch.cpp#L3540-L3710)

**第二级：局部点到线 ICP**

只对 `SubPixel='least_squares'` 及更高档位执行。对 Top-K 候选：

1. 在候选附近裁 ROI，重新提取亚像素边缘（位置 + 法向）；
2. 每个模型点找最近边缘点；
3. 用“模型点到该边缘切线的距离”做残差；
4. 解 `(dRow, dCol, dAngle[, dScaleR, dScaleC])` 的加权最小二乘；
5. 最多 15 次迭代，收敛即停；
6. 新位姿重新打分，分数不下降超过 0.003 才接受。

[shapeMatch.cpp:2026-2140](../shape_based_matching/matching/shapeMatch.cpp#L2026-L2140)、
[shapeMatch.cpp:3721-3813](../shape_based_matching/matching/shapeMatch.cpp#L3721-L3813)

HALCON 只有第一级分数曲面 LSQ；第二级 ICP 是本实现为实拍件/弱纹理增加的精度步骤，
也是亚像素阶段的主要额外成本。

### 2.4 亚像素耗时：与 HALCON 的差别和优化方向

旧基准（同机，具体数字随图像/候选数变化）：

| 项 | HALCON | 本实现 |
|---|---|---|
| 第一级 | 27/81/243 个分数 + 二次曲面 LSQ | 相同思路 |
| 第二级 | 无 | 点到线 ICP |
| 实测 | ~6.4ms / ~150 候选 | ~8.9ms / ~314 候选（其中 ICP ~8.7ms） |

差距主要不是解方程，而是：

- 每个候选都重新 `extractImageEdgesROI`：Sobel、NMS、滞后、亚像素边缘；
- 候选数更多（0–360°、scaled/aniso 时成倍增加）；
- `refinePose` 每次遍历该层全部模型点，最多 15 轮；
- 开启尺度时方程从 3 维变 4/5 维。

按收益排序的优化手段：

1. **不需要 ICP 时关掉**：`SubPixel='interpolation'` 只做第一级，
   `'none'` 完全不做亚像素；这是最直接的速度档位。
2. **整帧边缘图复用**：最低层只建一次边缘/距离图，所有候选查同一张图，
   避免每候选重复 Sobel/NMS/滞后；或直接用已有的 `gxP/gyP` 建 mask。
3. **削减 ICP 候选**：已有 4px 位置聚类，但还可每个位置只 ICP 最高分假设、
   只 ICP 低置信度候选、降低 `NumMatches` 或加强 NMS。
4. **降低单次 ICP 成本**：模型点抽样、减少迭代/收敛阈值、固定尺度时
   `scaleParams=0`、避免不必要的 `max_deformation`。
5. **大模板的 ICP**：默认仍按 `roiAreaIcp > 150000` 跳过。2026-11-05 曾
   为 477×354 模板取消该门限，但 test_angle 的 550px 瓶盖 find 从 6ms
   涨到 23–30ms；已恢复默认，`SBM_ICP_BIG=1` 可对个别大模板开启（代价是
   该模板的 ICP 时间）。

### 2.5 分数比 HALCON 低时，先查什么

相似度公式两边一致，都是 `Σ metric(cos)/n`，所以不存在固定的“我们低一个系数”。
本仓库的对比里也出现过相反情况：某些干净场景我们满分 1.0000、HALCON 约 0.985
（见 §3 第 3 条）。如果实拍场景里我们的分数系统性偏低，按影响排序检查：

1. **模型点集不同（最常见）**：HALCON 若用 `create_*_shape_model_xld`，模型点来自
   干净 XLD 轮廓；我们从模板图像提边，背景纹理/弱边/噪声都会进入模型。
   HALCON 还有 45° 方向过滤（`|gx·gmag|<=0.8 && |gy·gmag|<=0.8`），我们没有。
   模板 ROI、mask、Contrast 都会改变点集。
2. **搜索梯度方向不同**：HALCON 内部导数滤波器 + int32 梯度 + 自己的金字塔；
   我们是 `pyrDown` + Sobel 3×3。噪声/模糊图上 Sobel 方向误差更大，平均余弦更低。
3. **MinContrast 口径**：低于 `minContrast2` 的模型点贡献 0，但分母仍是 `n`；
   我们只有一套来自第 0 层的 `minContrastUsed`，粗层弱边可能被大量置 0。
4. **角度/尺度离散误差**：`SubPixel='none'` 时输出停在离散格点；
   用 `'interpolation'/'least_squares'` 可看出分数是否回升。
5. **候选管理**：最高分候选可能在 NMS/`pickByPosition` 阶段被同位置的其他假设
   压掉，最终输出的是次高分。

排查手段（不改代码）：

- `SBM_DUMP=<file>`：导出最终 NMS 前的全部 `finalPoses`，看原始最高分；
- `SBM_DEBUG=1`：看每层 refine 的候选数和最高分；
- 对比 `SubPixel='none'` 与 `'least_squares'`；
- 收紧模板 ROI、加 mask、提高 Contrast，看背景/弱纹理点的影响；
- 用 `DumpModelPoints` 对比模型点数与分布。

## 3. 与 HALCON 的差异

1. **梯度算子**：HALCON 的内部导数算子不可见。本实现用「金字塔层上直接
   Sobel 3×3 + 4 方向量化 NMS + 双阈值滞后」，并在亚像素位置重新插值
   梯度得到模型法向，是同类算子里最接近的等效实现。
2. **auto Contrast**：HALCON 的 `IPEstimateShapeModelContrast`（0x23edc80）
   不是分位数，而是**基于细化轮廓稳定性的阈值扫描**：
   - `sub_1823F1AE0` 以步长 2 逐阈值生成轮廓区域（阈值 + NMS +
     `IPThinning` + 滞后），并计算碎片度 `F = 段数 / 段长`（4 方向腐蚀
     并集与原区域的差再分段，`sub_1823F0F60`）；
   - `sub_1823F2140` 对 `F(t)` 做高斯平滑（σ 从 max(min(255/7.7979,
     max(count/75,1)·5), 0.3) 起、每轮 ×0.9，直到 ≤3），取局部极值作候选，
     并只保留细化区域面积 ∈ [sqrt(maskArea), 0.3·maskArea]、阈值 ≥
     MinContrast 的候选；
   - 主扫描用 `score = 2 − symdiff(area)/max(area)` 衡量相邻阈值轮廓的
     稳定性（IPMatchShape.c:41893-41903），保留 ≥0.9·最优的平台、再用
     0.99 回溯；高阈值向上扩展时要求面积 ≥0.95·参考、碎片度 ≤1.08·最小，
     低阈值向下扩展时用 1.02/1.1 的面积/碎片度容差（42562-42813）。
   **默认仍用已验证的近似** `high = 0.35 × P90`、`low = high/2`，
   因为完整平台扫描还没逐行移植。这个近似在两个方向都会失效：
   `determine_shape_model_params` 给 bigModel2 52/102，本实现只给 5.5/11；
   给 case2 10/13，本实现给 42.5/85。bigModel2 因此把 MinContrast 也钳到
   5.5（正确应为 15），默认参数下 360° 只剩 1 个匹配。
   2026-11-05 曾尝试改成 Otsu：它让 1105 电池托盘的分数对齐了 HALCON，
   但 `test_angle`（印刷瓶盖）的点分布被改变，9 张图分数从 0.894–0.998
   掉到 0.640–0.858，find 时间也变长，因此已回退。Otsu 仅保留为
   `SBM_AUTO_CONTRAST=otsu` 实验；正确做法是实现上面的稳定平台扫描，
   而不是换另一个分位数近似。
   **补充规则**（`test_angle` 数据集上暴露）：纹理模板（瓶盖、印刷面）会用弱纹理
   填满模型，这些点的方向在实拍图暗部会翻转，把正确位姿的分数从 0.8 拖到 0.3。
   若某层 >50% 的点幅值不足该层 P99 的一半、且原始点数 ≥8000，则只保留
   `>=0.85·P99` 的强边点。圆环、case2、case0 的眼睛等模板不触发，行为不变。
3. **分数尺度**：两边定义相同（`Σ cos / n`），强匹配上几乎一致：
   模板自匹配 ours 0.99954 vs HALCON 0.99960（bigModel1）、
   0.99935 vs 0.99876（bigModel2）。差异集中在弱匹配/旋转/模糊场景：
   我们的双边性梯度采样会比 HALCON 的 RL 边缘匹配高约 0.003–0.035，
   而在实拍旋转件上又可能低 0.02–0.04。**这不是固定偏移**，加一个全局
   scale 会让强匹配和另一类场景同时失准，所以没有做分数校准；
   同一 `MinScore` 下判定可能略宽松/略严，按场景标定。原因与排查见 §2.5。
4. **Greediness**：从 2026-10 起照 HALCON 的阈值表实现（`Greediness.analysis.md`
   已确证）：`g'=min(g,0.99999988)`、`e=(1-g'·s)/(1-g')`、
   `thr(k)=min(k·s, k·e+(s-1)·n)`，每 8 点查一次。旧公式
   `s·n-(n-k)(2-g)` 几乎不剪枝，细层慢 2–4 倍；`SBM_GREEDY_LINEAR=1` 可切回。
5. **亚像素 / SubPixel 模式**：完整支持 HALCON 的字符串组合。
   - `none` / `false`：只用离散网格位姿；
   - `interpolation` / `true`：3×3×3 分数曲面二次拟合（位置/角度/尺度），
     不做点到线 ICP；
   - `least_squares`：分数曲面 + Top-K 的局部点到线 ICP（实拍件精度关键）；
   - `least_squares_high` / `least_squares_very_high` / `least_squares_<N>`：
     在 `least_squares` 基础上做 2 / 3 / N 轮 ICP，对应半径逐轮收紧
     （N 超过 10 按 10 轮执行；ICP 已收敛时几种档位的最终位姿可能相同）；
   - `max_deformation <D>`（D=0..32）：ICP 的对应半径放宽到 D，并用
     Huber 权降权大残差；最终打分沿模型法向在 ±D 内取最好的方向匹配，
     因此形变件的分数会升高（与 HALCON 文档一致）。
     例：`"least_squares,max_deformation 2"`。
   第一级 3×3×3 分数曲面仍是所有 least-squares 模式的基础；大模板
   （ROI > 15 万像素）跳过 ICP。两级流程与耗时分析见 §2.3、§2.4。
6. **scaled / aniso**：已实现（2026-10-23）。变换顺序与 HALCON 文档一致——
   先在模型坐标系按 `(ScaleRow, ScaleColumn)` 缩放，再旋转；法向按 `R·S⁻¹`
   变换。自动步长用反编译公式 `2/R`、`√2/R_row`、`√2/R_col`，逐层翻倍；
   查找时按「角度 × 行尺度 × 列尺度」三维网格逐层细化，亚像素 LSQ 扩到
   4/5 元（81/243 样本），ICP 同时解尺度。deformation 与 scaled/aniso 可
   组合使用。
7. **候选名额按位置轮转**：角度范围宽时（例如 0–360°），同一个目标会产生
   几十个角度副本，若直接按分数截断全局候选，少数目标会吃光名额、其余目标
   在细化前就被丢掉（实测 161 个环只剩 93–115 个）。`pickByPosition()` 先给
   每个 4px 位置格发它分数最高的假设，再发第二高的，直到候选上限；候选数
   不超过上限时保持原样，因此矩形件 90°/180° 这类合法的等价角度不会被误删。
   名额下限按模型大小分档（≤600 点：候选 800 / 细化 600；大模型：128 / 16）：
   小模型养得起深候选，大模型每候选几十万次点乘，必须收紧。
8. **金字塔层数**：与 HALCON 一样会砍掉顶层点数不足的层（阈值 8 点）。550px
   模板自动出 7 层时顶层只有 7 个点，粗层分数面太糙、9 张实拍图里 5 张完全
   找不到；砍成 6 层后与 HALCON 的层数一致。
9. **视图按需生成**：宽角度 + 大模板时（0–360°、550px）全量预生成是
   「几百个角度 × 上万点」，光 `makeView` 就要 200ms。改为顶层只建粗角度网格、
   每层只建候选用到的 `j±idxStep`（第 0 层是 `j` 与 `j±1`）。
10. **速度**：全流程 SIMD：
   - 梯度：搜索侧 `sobelPadded` 只在原图求导（不再 `copyMakeBorder` 复制
     整幅图），内部直接写 padded 平面；AVX2 16 像素/轮（int16 运算），
     第 0 层用非临时存储跳过写分配；梯度平面按线程缓存复用；
   - 打分：AVX2 8 列 + FMA + 8 点早停 + 预旋转视图；
   - 细化 / 子像素：5 个相邻列、3 个相邻列合并成一次 8 lane 打分
     （75 次标量 → 15 次向量调用）；
   - 边缘 NMS：AVX2 一次判定 8 像素的 4 方向量化非极大值；
   - ICP：CSR 桶 + 按 maxDist 精确计算桶范围 + 线程本地缓冲（不再每候选
     新建 600 多个小 vector / 21KB Mat）。

   实测（16 线程，同一台机器）：
   - Dst10/Src10（3648²，14 角度，200 候选）：find ≈ 35–40ms（其中约 11ms
     是 BGR→GRAY），进程端到端 ≈ 180–195ms。
   - 同参数真实 HALCON 20.11：`find` ≈ **26–29ms**、端到端 ≈ 200–215ms。
     算法内还差 ~1.3 倍，差距归因与提速清单见 `HALCON_GAP_AND_SPEEDUP.md`。
   - 同上但 Tolerance=0（单角度，MFC 默认）：find ≈ 40ms。
   - case2（532×1445，40 角度）：find ≈ 7–9ms。
   - test_angle（550px 模板，0–360°）：find ≈ 16–22ms（优化前 250–306ms）。

   14 角度 / 200 候选时的典型分解：
   `pyr 1.4 · grad 17 · top 7 · 跨角度 NMS 0.5 · refine 2.4 · ICP 5.3 · 结果 NMS 1.4` ms。

## 4. 用法

```cpp
#include "matching/shapeMatch.h"

match::shapeMatch::CreateParams cp;
cp.angleStart  = match::deg2rad(-180);
cp.angleExtent = match::deg2rad(360);
cp.metric      = "use_polarity";

match::shapeMatch::ShapeModel model = match::shapeMatch::CreateShapeModel(templ, cp);

auto res = match::shapeMatch::FindShapeModel(scene, model,
                                         match::deg2rad(-30), match::deg2rad(60),
                                         /*MinScore*/ 0.5, /*NumMatches*/ 5);
for (const auto& m : res)
    printf("Row=%.3f Col=%.3f Angle=%.3f deg Score=%.4f\n",
           m.row, m.col, match::rad2deg(m.angle), m.score);

// ---- 高噪声图像：估计最低金字塔层（对应 adapt_shape_model_high_noise）----
// sampleRoi 应包含一个目标和周围背景；roi 为空表示整幅图。
match::shapeMatch::AdaptHighNoiseResult adapt =
    match::shapeMatch::AdaptShapeModelHighNoise(sampleScene, model, sampleRoi, "all");
printf("noise=%.3f r0=%.3f r1=%.3f lowest=%d\n", adapt.noiseSigma,
       adapt.lengthRatio0, adapt.lengthRatio1, adapt.lowestLevel);
// 之后 Find* 默认只细化到 model.lowestLevel；也可以在最后一个参数显式覆盖：
auto resCoarse = match::shapeMatch::FindShapeModel(
    scene, model, match::deg2rad(-30), match::deg2rad(60), 0.5, 5, 0.5,
    "least_squares", /*numLevels*/ 0, /*greediness*/ 0.9, /*lowestLevel*/ 0);
// lowestLevel = 0 表示用模型估计值；1 = 强制回到原图。

// ---- 各向同性缩放 ----
match::shapeMatch::CreateParams cp;
cp.angleStart = match::deg2rad(-180);
cp.angleExtent = match::deg2rad(360);
cp.scaleMin = 0.8;
cp.scaleMax = 1.2;
cp.scaleStep = 0.0;                     // auto = 2 / R_max
auto sm = match::shapeMatch::CreateScaledShapeModel(templ, cp);
auto sr = match::shapeMatch::FindScaledShapeModel(scene, sm, match::deg2rad(-30),
                                              match::deg2rad(60), 0.8, 1.2, 0.5, 5);
printf("scale=%.4f\n", sr[0].scale);

// ---- 各向异性缩放（行/列独立）----
cp.scaleRowMin = 0.9; cp.scaleRowMax = 1.2;
cp.scaleColMin = 0.8; cp.scaleColMax = 1.0;
auto am = match::shapeMatch::CreateAnisoShapeModel(templ, cp);
auto ar = match::shapeMatch::FindAnisoShapeModel(scene, am, match::deg2rad(-30),
                                             match::deg2rad(60), 0.9, 1.2, 0.8, 1.0, 0.5, 5);
printf("scaleRow=%.4f scaleCol=%.4f\n", ar[0].scaleRow, ar[0].scaleCol);

// ---- nccMatch（create_ncc_model / find_ncc_model 的复现）----
#include "matching/nccMatch.h"
match::nccMatch::NccCreateParams np;
np.angleStart = match::deg2rad(-180);
np.angleExtent = match::deg2rad(360);
np.angleStep = 0.0;                 // auto = 2 / R_max
np.metric = "use_polarity";
auto nm = match::nccMatch::CreateNccModel(templ, np);
auto nr = match::nccMatch::FindNccModel(scene, nm, match::deg2rad(-30),
                                      match::deg2rad(60), 0.5, 5, 0.5,
                                      "interpolation", 0);
printf("NCC row=%.3f col=%.3f angle=%.3f score=%.4f\n",
       nr[0].row, nr[0].col, match::rad2deg(nr[0].angle), nr[0].score);

// 同一帧上多次 find（多个模型 / 多段角度）：金字塔只建一次
match::nccMatch::NccSearchCache cache;
cache.prepare(scene, (int)nm.levels.size());
auto nr2 = match::nccMatch::FindNccModel(scene, nm, match::deg2rad(-30),
                                       match::deg2rad(60), 0.5, 5, 0.5,
                                       "interpolation", 0, cache);
```

命令行（与 `match_cli` 同一套参数）：

```bash
matchTest <模板图> <搜索图> --angle-start -30 --angle-extent 60 --min-score 0.5
matchTest --selftest          # 合成图自检，不需要外部图片
matchTest ... --repeat 5      # 同一进程内跑 5 次并逐次打印耗时（看热态性能）
match_cli <模板图> <搜索图> --algo my
```

### 4.1 高噪声自适应（`AdaptShapeModelHighNoise`）

对应 HALCON 20.11 的 `adapt_shape_model_high_noise`：

1. 在样例搜索图 ROI 上用 Immerkær 估计噪声 sigma；`sigma < 2.0` 不调整，
   `lowestLevel` 保持 1（HALCON 内部用 Foerstner，示例图两者都远高于阈值）。
2. `sigma >= 2.0` 时最多建 3 层金字塔，每层用 Canny(1,1,1) + 轮廓长度
   统计边缘总长度 `L1/L2/L3`，计算 `r0 = L2/L1`、`r1 = L3/L2`。
3. 按反编译公式选择最低层：

   ```text
   lowest = 1
   if (!(r1 <= r0 || r0 >= 0.5)) lowest = 2
   if (r0 > r1 && r1 < 0.5)      lowest = 3
   lowest = min(lowest, 模型层数)
   ```

4. 结果写回 `model.lowestLevel`（1-based）；后续 `FindShapeModel` /
   `FindScaledShapeModel` / `FindAnisoShapeModel` 默认只细化到该层，输出
   坐标再乘回 `2^(lowest-1)` 转成原图坐标。`lowestLevel` 会随 V4 模型
   文件保存/加载；旧 V1–V3 文件加载后默认为 1。

与 HALCON 的差异：HALCON 用 `IPEdgesSubPix` 的 XLD 轮廓长度，并且有
「最长轮廓缩短 1% 就提前退出」的保护；本实现用 OpenCV 轮廓，噪声连通域
会把最长轮廓放大，因此只复现层间总长度比值，不复现该提前退出条件。

### 4.2 HALCON 风格模型点提取（2026-10-28，默认）

反编译 `IPFinishShapeModelSub` 后，把模型点提取从“NMS 点 + 网格取最大”
改成更接近 HALCON 的流程：

1. 模板先做 `GaussianBlur(sigma=0.9)`（对应 auto Contrast 的 `IPGauss`）；
2. Sobel + 4 方向量化 NMS + 双阈值滞后；
3. Zhang-Suen 细化到单像素脊线（对应 `IPThinning`）；
4. `findContours` 取轮廓，按 `optimizationCell()` 的 stride 等间隔抽样；
5. 点坐标取像素中心 `+0.5`，方向取该点 Sobel 单位方向；
6. 新路径不再做网格最大值抽稀，也不再加 `3000 >> level` 的固定点数上限。

> **模型点密度实验（2026-11-05，已回退）**：用 HALCON 的 515 点轮廓复算，
> bigModel1 的同一顶部横条误匹配分数是 0.869（HALCON 0.867），而 325 点
> stride-3 抽样给 0.924；把 L0 改成全轮廓后顶部误匹配确实降到 0.878、
> MinScore=0.9 不再出框。但这是一个全局启发式：`determine_shape_model_params`
> 显示 HALCON 的 auto Optimization 是 **bigModel1/bigModel2/case2 = none、
> 印刷瓶盖 = point_reduction_high**；一刀切全轮廓会把瓶盖模型从 stride 4
> 变成全轮廓，拖慢并改变结果，所以默认已回退为 stride 抽样。正确实现是
> 按反编译的 area 规则（≤1400/≤2100/≤2800 → stride 1/2/3/4）选择档位，
> 而不是固定全轮廓或固定 stride 3。

> **auto Optimization 的 area 规则已实现（2026-11-05，默认关闭）**：
> 最细层先按 stride 1 提取，用 `IPThinning` 后的细化像素数选档。用
> `determine_shape_model_params` 交叉验证：bigModel1 685→stride 1、
> bigModel2（Contrast 52/102）723→stride 1、case2 608→stride 1、
> 印刷瓶盖 22306→stride 4，四项都与 HALCON auto 完全一致。
> 之前打开后 case2 360° 会丢 0°、先出 90° 镜像峰；根因已定位为
> **细化候选预算**：`ptsL0 > 600` 的模型每层只留 16 个候选，把同一位置的
> 多角度假设全剪掉。现在“稠密模型 + 角度范围 > 180°”时下限改为 64，
> case2 用 stride 1 也能回到 0° 0.9991（`SBM_REFINE_FLOOR` 可覆盖）。
> 但在 221 个案例的全量套件上，面积规则默认开启仍会让 pcb_focus 的一批
> 亚像素精度变差（最多 ~2.7px）、Dst4 少 2 个匹配，总 recall −0.55pp；
> 所以规则仍保留为 `SBM_AUTO_OPT_AREA=1` 实验开关，等这些误差源解决后再评估。

代码：[shapeMatch.cpp:894-992](../shape_based_matching/matching/shapeMatch.cpp#L894-L992)、
[shapeMatch.cpp:1290-1425](../shape_based_matching/matching/shapeMatch.cpp#L1290-L1425)。

#### Dst5 / Src5 分数对比

参数：`-180°..180°`、`MinScore=0.5`、`NumMatches=200`、`SubPixel=least_squares`、
`--repeat 9` 中位数。

| 图像 | 旧模型（NMS+网格） | 新模型（HALCON 风格） | HALCON |
|---|---:|---:|---:|
| Src5-0 | 0.999949 | 0.994867 | 0.996717 |
| Src5-45 | 0.813954 | 0.956914 | 0.994662 |
| Src5-90 | 0.754735 | 0.957191 | 0.993214 |
| Src5-135 | 0.767668 | 0.956029 | 0.983218 |
| Src5-180 | 0.712350 | 0.941293 | 0.976966 |
| Src5-225 | 0.730280 | 0.947761 | 0.990112 |
| Src5-270 | 0.750865 | 0.957267 | 0.985766 |
| Src5-315 | 0.819094 | 0.968835 | 0.993512 |

旧模型旋转图分数 0.708–0.820；新模型 0.941–0.995，明显接近 HALCON 的
0.977–0.997。Src5-0 新模型略低（0.995 vs 0.999），但其余旋转图全部大幅回升。

#### 耗时对比

| 指标（同机中位数） | 旧模型 | 新模型 | HALCON |
|---|---:|---:|---:|
| `least_squares` find | 22.6ms | 20.75ms | 8.8ms |
| `interpolation` find | 15.0ms | 14.05ms | 约 8.8ms |
| 第二级 ICP | 6.9ms | 5.2ms | 无 |

新路径 L0 点数从 1534 降到约 1142，ICP 随模型点数下降；剩余与 HALCON 的
速度差距主要在核心搜索/梯度阶段。

#### test_angle 回归

`test/test_angle`（550px 瓶盖，9 张实拍图，360°）：

- 新模型：**9/9 找到**，score **0.894–0.998**；
- 旧模型：9/9，score 0.84–0.99；
- HALCON：8/9，score 0.69–0.92。

#### 平滑尺度 A/B（记录，不默认）

| sigma | Dst5/Src5-90 | test_angle 03/07/09 |
|---|---:|---|
| 0.8 | 0.929 | 0.936 / 0.888 / 0.907 |
| 0.9 | 0.950 | 0.937 / 0.894 / 0.911 |
| 1.0 | 0.960 | 0.0 / 0.0 / 0.0（未找到） |
| 1.2 | 0.977 | 0.558 / 0.0 / 0.0 |

sigma 越大，Dst5/Src5 分数越接近 HALCON，但瓶盖纹理模板会先丢分；
最终默认取 **0.9**，在两组数据上都保持召回。

#### HALCON 细节默认值与 A/B 开关

- **自动 MinContrast = min(round(2.5 × 噪声 RMS), contrastLow)**：按
  `IPCheckShapeModelParams` 的公式设为默认。它与 Contrast 解耦：手动调高
  Contrast 不再顺带抬高搜索侧门限（旧实现 `low/4` 会这样，导致“调 Contrast
  没效果/越调越差”）。旧行为保留为 `SBM_MINCONTRAST_LEGACY=1`。
  Src5-315 默认仍找到 -36.13°、score 0.9966。
- 手动 Contrast 的绝对刻度与 HALCON 不完全一致。HALCON
  `determine_shape_model_params` 给出的参考值：bigModel1 35/63、
  bigModel2 52/102、印刷瓶盖 39/46、case2 10/13；本实现按模板实测标定。
  （早期“约为 HALCON 的 2.7 倍”来自合成阶跃图，不能推广到实拍模板。）
- **`SBM_MODEL_RAW=1`**：关闭模型预平滑，Dst5-90 降到 0.705，test_angle
  03/07/09 全部找不到；默认必须保留平滑。
- **`SBM_MODEL_LEGACY=1`**：切回旧 NMS+网格路径，仅用于 A/B。
- **`SBM_MODEL_SIGMA=<f>`**：覆盖默认 0.9。
- **`SBM_HALCON_HYST=1`**：按 `sub_1823F1660` 的顺序“阈值→NMS→细化→在
  细化轮廓上 high→low 生长”（默认仍是先滞后再细化）。模型点数只差 <1%，
  221 案例上暂为 2 回归/5 改进，保留 A/B。
- **`SBM_HALCON_THIN=1`**：细化改用 `regionMorphology.cpp: Thinning()`，
  即 HALCON `IPThinning`（`CIPSkel.c: sub_1827DE540`）的逐像素复刻：
  0/1/2 网格 + 8 邻域迭代删除 + 4 邻域提升 + 2×2 角点预清理 + 两趟
  楼梯端点清理。用公开算子 `skeleton` 做 oracle，在建模钩出的 117 组
  真实 NMS 输入上输出完全一致。默认配置全量 recall 58.46%→**60.29%**、
  find 2303→2131ms，但 24 回归/29 改进，暂不设为默认；HALCON 对比度
  配置下反而 −1.47pp，说明 NMS 侧仍有 3–5 像素差异。
- **`SBM_DUMP_THIN=<前缀>`**（研究用）：把每层 `edge`（NMS）和 `thin`
  二值掩膜写成 `<前缀>_edge_N.pgm` / `<前缀>_N.pgm`，用于和 HALCON
  内部区域逐像素对比；默认不写文件。
- **`SBM_REFINE_FLOOR=<n>`**：覆盖稠密模型整圈搜索的细化候选下限（默认 64）。
- **`SBM_AUTO_OPT_AREA=1`**：启用按细化面积选 Optimization 档位（实验）。
- **`SBM_DISABLE_ICP=1`**：关闭第二级图像边缘 ICP（HALCON 没有这一级）。
  `least_squares` 下 bigModel1 59→37ms、wafer 50→8ms；全量套件 recall
  58.46%→57.90%（14 个边界案例变差），所以暂不设为默认。
- **`SBM_ORIGIN_HALF=1`**：模型原点用 `w/2`（默认 `(w-1)/2`）。配合关 ICP
  时 recall 58.46%→59.38%，但 pcb_focus/Dst5 仍有回归，默认关闭。
- **`SBM_MODEL_INT=1`**：模型点用整数索引（默认像素索引+0.5）。用于验证
  HALCON 16B 整数偏移点表示；合成模板上可把角度偏差从 −0.28° 压到 0，
  但位置会高 0.5px，尚未闭环。
- `SBM_ICP_POINT_CAP` / `SBM_ICP_K` / `SBM_ICP_ITERS`：ICP 点数、Top-K、
  迭代上限的 A/B 开关（默认不限制；实测 ICP 成本主要随 ROI 面积/候选数，
  点数与迭代上限的收益有限）。
- **`SBM_MODEL_SUBPIX=1`**：细化轮廓点沿梯度做 `IPGradientSubpixel`，
  并在亚像素位置重算法向（HALCON 的模型点链）。与 HALCON 轮廓点距离
  mean 0.75→0.18px；合成模板位姿几乎完全对齐。`..._RAWNORMAL=1` 保留
  原始 Sobel 法向，`SBM_MODEL_KEEP_BORDER=1` 保留最外圈点，用于 A/B。
- **`SBM_LSQ_STEP=<1..3>`**：亚像素 LSQ 的位置采样间距（默认 1px）。
  step=3 时 Dst5-135 误差 1.42→0.84px，但 wire 仍退化，默认不改。
- **`SBM_LSQ_FINAL=1`**：在第一段 LSQ 之后用连续打分再做一次 3×3×3
  二次曲面收尾（实验；全量未改善）。
- **`SBM_ICP_TIGHT_ROI=1`**：ICP 用当前位姿角度的模型点包围盒替代
  最大半径正方形 ROI。位姿与默认完全一致（221 unchanged），
  bigModel1 sub 29.6→16.3ms、wafer 53.6→42.0ms。
- **`SBM_AUTO_CONTRAST_P90=<f>`**：覆盖 auto Contrast 的 `0.35×P90`
  系数（实验）。pcb_focus 上即使降到 0.1，L0 仍只有 783 点，
  说明轮廓密度差在 NMS/滞后/细化链，而不是阈值。
- **`SBM_AUTO_CONTRAST=halcon`**：启用按反编译逐行复刻的 auto Contrast
  （2026-11-06 第八轮）：候选生成按 `sub_1823F2140`（F(t) 高斯平滑、
  平台中点极小、面积/突显度过滤、1% 平台左沿），低阈值稳定性扫描按
  `sub_1823EDC80`（候选区域用**平滑梯度**、扫描区域用**原始 Sobel**，
  score=2−|dilate(cand) Δ R(t)|/max，0.9 提前结束、0.99 回溯、向下
  下扫），高阈值 F 扫描（两趟 + 已测项回退 + fresh 滞后复验）与低阈值
  F 细化（步长 4 再 1）。bm1 的 score 序列与 HALCON 内部逐值一致，
  candidate/low/high=32/35/63；bm2=56/52/102、Dst2=24/22/26、
  Dst9=72/13/14、asym=73/3/4、case2=32/10/13、Dst10(JPEG)=12/8/14、
  test_scaled model1=24/33/51、model2=10/9/16 完全一致。
  25 模板表（注入 HALCON MinContrast）**25/25 完全一致**
  （无损 23/23 + JPEG 2/2）。**`rgb1_to_gray` 精确公式**（反编译
  `IPBGreyFromRGB`：`(9797*R + 19234*G + 3735*B + 0x4000) >> 15`，
  与 HALCON 在 44 张彩图 / 2358 万像素上 0 差异；本模式启用，默认仍
  用 OpenCV BT.601）。**Dst11** 的旧 −1 实际来自直方图空 bin：
  `sub_1823F2140` 在 `F[n]==0` 时跳过 1% 平台回溯，且 `HRLHistoAbs`
  的 bin j 覆盖 `[j*scale,(j+1)*scale)`——修正后 71/67/72 与 HALCON
  一致。**阈值刻度 v35 = 2^(bitlen(max 原始|grad|)−8)**：F 曲线在
  “灰度阈值”下标空间采样（真实阈值 = 下标×scale，首个空区域处
  截断），候选 `round(x*scale)`；wafer_mirror（scale=2）候选
  50→**52**、低阈值 32→**34**（低阈值细化的粗/中/细三段分别用
  灰度步长 4、灰度步长 1、真实步长 1，内部调用序列与 HALCON
  逐值一致）。
  **F 的 4 个结构元已修正**：M2/M3 此前抄成旋转 90° 的形状，F 系统性
  偏低（wafer_rot t=0: 0.0730 vs 正确的 0.0925/HALCON 0.0930）；
  修正后 25 表从 11/23 跃升到 20/23。**PNG alpha 通道 = HALCON 的
  image domain**（瓶盖 237608 px，阈值/NMS/细化/面积/模型提取都裁剪
  到域内）。**梯度最外圈置零**（IPU2I4SobelXYOffs 只写有效区域）。
  **IPGauss 边界为镜像反射**（reflect，不重复边缘）：brake 的平滑
  梯度与 HALCON 全图逐像素 100% 一致。**NMS 阈值语义**：候选像素
  mag ≥ thr（thr=0 时零幅值也参与，wire t=0 细化输入面积 16296）。
  **直方图回退分支**：F 曲线无内部极小（wire/Dst11）时用原始梯度
  幅值直方图（256 bin、σmax=5.0）再生成候选，且**不跑稳定性扫描**
  （low 直接取候选）；wire 因此得到 17/18。
  全量 recall **67.83%**（基线 58.46%，与注入 determine 参数表的
  配置持平），accurate 226，mean pos 1.26px，find 2237ms，
  19 回归/27 改进，**0 error**；叠加
  `SBM_VIEW_NO_BILINEAR=floor + SBM_LSQ_2D=1 + SBM_DISABLE_ICP=1 +
  SBM_NO_WEAK_FILTER=1` 后 recall 67.28%、accurate 232、
  mean pos 1.05px（这些开关是为旧参数表调的）。
  默认套件仍 221 unchanged。默认关闭；剩余差异主要是 MinContrast
  的噪声估计（HALCON `IPEstimateNoise`，0x1740 SIMD，未复刻）。
- **`SBM_LSQ_2D=1`**：角度范围 0 且无尺度搜索时也做 HALCON 的 2 元
  （仅 row/col）LSQ。pcb_focus 031 误差 0.502→0.298px，但全量
  −0.37pp/7 个边界退化，默认关闭。
- **`SBM_VIEW_NO_BILINEAR=floor|round`**：细层视图用 HALCON 的整数
  偏移 + 方向（floor/round 取整），不做双线性。用 HALCON 真实模型点
  时 pcb_focus 031 可到 (237.95,375.29)/0.7267（golden 238.02,375.50/
  0.7342，误差 0.22px）；用我们自己的点全量仍 −0.74pp/30 回归。
- **`SBM_NO_WEAK_FILTER=1`**：关闭 auto Contrast 后的“弱纹理只留
  0.85×P99 强边”启发式。pcb_focus 会从 785 点涨到 11966 点，
  但 HALCON 真实匹配点只有 974——该过滤是 HALCON 没有的启发式。
- **`SBM_MODEL_POINTS_DIR=<dir>`**（仅 matchTest）：用
  `_work/model_cmp/dump_model.cpp` 从 HALCON 进程内存 dump 的
  `halcon_data_lN.txt` 替换各层模型点，用于隔离打分核差异。

> **HALCON auto 参数注入实验（2026-11-06，不在产品代码内）**：
> `_work/model_cmp/run_halcon_params.py` 把
> `determine_shape_model_params` 的 25 模板结果按 4× 梯度刻度注入
> `--contrast/--optimization/--num-levels`，同时打开
> `SBM_VIEW_NO_BILINEAR=floor`、`SBM_LSQ_2D=1`、`SBM_DISABLE_ICP=1`、
> `SBM_NO_WEAK_FILTER=1`：全量 recall **58.46%→67.83%**，accurate
> 199→242，mean pos 1.32→0.99px，find 2303→2098ms；剩余 11 个回归
> 全是 pcb_focus。sigma=0.5 时 recall 68.20%、mean pos 0.86px，
> 但回归 16 个。pcb_focus 的差距已由内存探针证明是模型点提取
> （HALCON 974 点 vs 我们 ~930 点、覆盖/方向不同），下一步是实现
> HALCON 的 auto Contrast 稳定性扫描以摆脱 determine 参数表。

仍保留的差异：auto Contrast 仍是 `P90 × 0.35` 近似，没有实现 HALCON 的
阈值稳定性扫描（细化轮廓碎片度极小值 + 面积过滤 + 2−对称差/max 平台 +
0.9/0.99 回溯）。该链路的两个关键原语已在 2026-11-06 闭环：
`regionMorphology.cpp: Thinning()` 逐像素复刻 `IPThinning`
（117 组真实输入 0 差异），`sub_1823F0F60` 的碎片度公式
`F = 分量数 / Σ round(area^1.25)` 在 HALCON 真实区域上逐样本精确复现；
高阈值扫描规则也已用 HALCON 自己的 F/面积序列在 bm1/bm2/瓶盖三例上
完整复现（前向 1.08·Fmin / 0.95·area0 停止 + 回退 1.02·area/1.1·F）。
剩余阻塞是梯度：`IPU2I4SobelXYOffs` 已确认是“3×3 二项式平滑 + 3×3
Sobel >>2”，幅值 `floor(sqrt(gx²+gy²))` 与 HALCON 100% 一致，但
`IPGauss` 的整数舍入顺序未复刻，逐像素仍有 ±1–3 差异，导致 F 失效。
`sub_1823F2140` 的 candidate 生成和“不稳定模板下扫”分支尚未移植。
auto Optimization 的 area 规则已实现但默认关闭
（`SBM_AUTO_OPT_AREA=1`；90° 镜像峰已通过稠密模型整圈候选预算修复，
但全量套件上面积规则仍会让 pcb_focus 部分亚像素变差、Dst4 少 2 个匹配）。
`SBM_AUTO_CONTRAST=otsu` 是
可选的实验分支（会改变 test_angle 结果，不要作为默认）。匹配点坐标取
`+0.5` 后由本实现自己的亚像素/ICP 补偿，不是 HALCON 的 XLD `gr/gc` 属性链。
这条 `+0.5` 约定会在合成模板上带来约 −0.28° 的分数面角度偏差（HALCON
约 0°）；`SBM_MODEL_SUBPIX=1` 已能把点位置对齐到 HALCON 轮廓（0.18px）。
内存探针实测 HALCON 对 pcb_focus 的真实匹配点是 **974**（全分辨率
轮廓 3764），我们默认 L0=785；把 Contrast 按 4× 梯度刻度显式设到
120/220 后我们 L0=930、6 层结构与 HALCON 一致，但位姿仍差 0.5px——
剩余差异在 HALCON 搜索侧 int32 梯度/1/|g| 表/点偏移的打分核，
而不是模型点数或 LSQ 公式。复刻打分核之后才能默认关闭第二级 ICP。

MatchTool 的 **Shape → Search** 组新增两个下拉框，便于直接对比：
`SubPixel`（none / interp / LSQ / LSQ hi / LSQ vhi）和
`Metric`（use / global / local）。切换 Metric 会重建 nccMatch 模型；
shapeMatch 每次 Execute 都会按新参数重建。

Shape 页的建模参数列现在是：Pyramid Level / Angle(deg) / Contrast /
**Min Contrast** / Reduction / Search Level。`Min Contrast` 留 0 = 自动
（`2.5 × 噪声 RMS`，与 HALCON `IPCheckShapeModelParams` 一致），
非 0 直接作为 `CreateParams::minContrast`。执行状态栏会显示
`Lv 层数, pts L0 点数, learn 耗时`，调 Contrast/MinContrast 时点数会即时变化。

### 4.3 Metric 模式：global 的早停修复与 local 的误匹配

#### `ignore_global_polarity` 的时间修复

全局极性分数是 `|Σcos|/n`。早停时不能用 `|部分和|` 当上界：剩余点可能把
和从接近 0 拉到很大，也可能反向抵消。旧代码在全局模式下：

- 打分核用 `|部分和|` 剪枝，可能误剪；
- 细化阶段直接 `refTarget=-1` 关闭早停，所有候选都要扫完整模型点。

2026-10-28 改成合法上界：

```text
全局模式下，剩余 n-k 个点最多还能贡献 n-k
上界 = |已累加| + (n-k)
```

代码：[shapeMatch.cpp:2016-2022](../shape_based_matching/matching/shapeMatch.cpp#L2016-L2022)、
[shapeMatch.cpp:2535-2540](../shape_based_matching/matching/shapeMatch.cpp#L2535-L2540)。
细化阶段也恢复 `refTarget=minScore` 的早停
[shapeMatch.cpp:3602](../shape_based_matching/matching/shapeMatch.cpp#L3602)。

Dst5/Src5-90、360°、`NumMatches=20`、`SubPixel=interpolation`：

| 指标 | 修复前 global | 修复后 global | use_polarity |
|---|---:|---:|---:|
| 顶层 raw 候选 | 59 | 84 | 35 |
| 跨角度 NMS 后 | 45 | 66 | 26 |
| 细化 L3 后 | 44 | 15 | 2 |
| 最终候选 | 2 | 2 | 2 |
| find 总时间 | 14–19ms | 10–13ms | 8–13ms |

修复后 global 与 use 的耗时同一量级；顶层候选因安全上界更保守而略多，
但细化阶段快速收敛。

#### `ignore_local_polarity` 的误匹配

`local` 对每个点的 `|cos|` 求和，天然允许单点方向翻转。背景中与模型边缘
接近、但极性相反的结构局部分数也很高，因此：

- 候选数会明显增加（Dst5/Src5-90：顶层 raw 326，细化后 57）；
- `MinScore=0.5` 时会出现大量 0.60–0.65 的误匹配；
- ICP 会对这些候选继续做局部提边，耗时随候选数增长。

实测同一张图：

| 实现 | local find | 结果数 |
|---|---:|---:|
| 本实现（interpolation） | ~22ms | 10 |
| 本实现（least_squares） | ~53ms | 10 |
| HALCON（interpolation） | **37s** | 6 |

HALCON 在这个用例上同样出现误匹配且更慢，说明这是 `local` 语义本身的问题，
不是我们独有的 bug。建议：

- 目标极性稳定时用 `use` / `global`；
- 必须用 `local` 时提高 `MinScore`、限制 `NumMatches`、缩小 ROI/角度范围；
- 对实时性敏感时用 `SubPixel='interpolation'`，避免对大量低分候选做 ICP。

### 4.4 重复 Execute 的模型稳定性（2026-10-28）

现象：调整 Metric 后连续点 Execute，匹配数量越来越少。

根因不是 Metric 或候选 NMS，而是模型预平滑把模板图本身逐次模糊了：

```cpp
cv::Mat edgeGray = gray;          // toGray() 对单通道模板返回浅拷贝
GaussianBlur(gray, edgeGray, ...); // dst 与 src 共用同一块数据 → 原地平滑
```

第一次 L0 点 1142、contrastLow 18.58；连续调用变成 962、938、880……
阈值也一路从 18.58 降到 14.18，所以每点一次 Execute，模型点集和匹配数量都会变。

修复：`edgeGray` 改为空 Mat，让 OpenCV 重新分配输出：

```cpp
cv::Mat edgeGray;
GaussianBlur(gray, edgeGray, ...);  // 不再修改调用者的模板
```

修复后同一进程连续 5 次 `CreateShapeModel`，Dst5 的 `L0=1142`、
`contrastLow=18.580`、`contrastHigh=37.159` 完全一致；`use/global` 结果数稳定为 1，
`local` 稳定为 10。

代码：[shapeMatch.cpp:1290-1312](../shape_based_matching/matching/shapeMatch.cpp#L1290-L1312)。

## 5. 测试

### 5.1 合成图自检（`matchTest --selftest`）

六组「已知真值」的合成图（圆 / 矩形 / 十字 × 不同尺寸与旋转），加上极性、
对比度不变性、序列化往返，以及 NCC 低方差白背景、360° 细线命中、跨 ±180°
的整圈角度请求、紧凑 mask 往返，共 62 项断言。当前结果：

```
circle 256 rot=+0   → (327.500, 367.500,  -0.000°) score 1.0000
rect   256 rot=+0   → (277.500, 307.500,  -0.000°) score 1.0000
rect   256 rot=+20  → (247.498, 287.498,  19.997°) score 0.9995
rect   256 rot=-17  → (337.499, 257.499, -16.999°) score 0.9995
cross  256 rot=+33  → (287.499, 327.499,  33.005°) score 0.9992
rect   128 rot=+8   → (153.498, 173.501,   7.998°) score 0.9996
极性 / 对比度不变性 / 序列化 → 全部通过
```

### 5.2 与真实 HALCON 对照（`tools/halcon_ref`）

`tools/halcon_ref/halcon_ref.exe` 直接调用本机装有 license 的 HALCON 20.11，
输出同样的 `MATCH Row Column Angle Score` 行，便于逐项比对。

```bash
# 1) 先编译参考工具（需要 HALCON 20.11 SDK）
tools/halcon_ref/build_ref.bat

# 2) 对照
python tools/halcon_ref/compare_with_halcon.py
```

当前结果（5/5 组位置 < 1px 且角度 < 1°）：

| 用例 | HALCON | 本实现 | 偏差 |
|---|---|---|---|
| case2 主匹配 | 294.497, 223.959, -0.001° | 294.487, 223.964, 0.000° | 0.009px / 0.001° |
| case2 弱匹配 | 299.225, 869.373, 3.075° | 299.334, 869.820, 3.850° | 0.45px / 0.775° |
| case1 自匹配 | 235.999, 299.500, 0.000° | 236.001, 299.498, 0.000° | 0.002px / 0.000° |

> case1 的 `train.png` 是一张带窗口边框的截图，用整图当模板时 HALCON 在
> `AngleExtent=60°` 下反而找不回 0° 位置（只有 `AngleExtent=0` 能对上），
> 所以对照脚本里这一项用的是 0°。

#### 5.2.1 全量案例套件（221 个案例）

`tools/halcon_ref/cases_all.py` 把 `test/` 下现有图片都组织成案例，并在
授权机器上录好 HALCON 结果：

```bash
# 有 license 时重录（约 2–3 分钟）
python tools/halcon_ref/record_halcon_golden_all.py

# 改动后自动对比；--baseline 会列出每个变好/变坏的案例
python tools/halcon_ref/compare_all.py --baseline tools/halcon_ref/baseline_all.json
```

覆盖：1105 大模型、test_angle 9 张、Test Images 的 Dst/Src 15 组、
pcb_rotation 10 张、pcb_focus 121 张、brake_disk 20 张、wafer 5 组、
铁丝图 11 张、scaled/aniso、NCC 等。派生模板（裁剪/降采样）生成到
`build/halcon_cases/`，不改原始数据；铁丝图因 HALCON 打不开中文路径，
使用 0.25 倍 ASCII 副本。

对比按位姿做一对一贪心匹配（5px/5°/0.05 算找到，1px/1°/0.02 算精确），
并输出 missing/extra、位置/角度/分数差和耗时。`pcb_focus`、`wire` 等
重复纹理用 `match_mode=position/count` 避免“等价角度/不同实例”被误判。
当前默认参数的基线：221 个案例、HALCON 544 个结果、匹配上 318 个
（recall 58.5%），已知大缺口集中在 1105 bigModel2（自动 Contrast）、
Dst3（低对比度）和 scaled 的 brake bike。

auto 参数另有独立审计（`contrast_audit.py`，25 个模板）：

```bash
python tools/halcon_ref/contrast_audit.py --only 1105
```

结果：HALCON auto high 与本实现 P90 只有 **1/25 在 ±10%**、3/25 在 ±25%，
中位误差 0.73 倍；bigModel2 是 0.11×、case2 是 6.5×、asym_template 是 50×。
这组基准用于后续移植 `IPEstimateShapeModelContrast` 时逐模板对齐。

2026-11-05 通过 hook halcon.dll 的内部调用点，已拿到六组完整阈值轨迹
（`_work/matching/halcon_traces/`）：候选生成器每个模板只给 1 个候选
（bm1=32、bm2=56、case2=32、瓶盖=36），随后在 `candidate+60` 内步长 3
扫描、端点细化；高阈值在 `[low, 2*low]` 上扫描滞后区域。稳定平台用
碎片度 F 判断，实测 **F = 1/L，L 是整数直线段长度**（bm1 从 1/136
降到 1/292）。目前卡在 L 的复现：它依赖 HALCON 的 `IPRLErosion` +
`IPThinning` 内部 RLE 区域，我们用公开 `HitOrMiss`、`edges_sub_pix`
和线结构元腐蚀都得不到同样的 L。因此 auto Contrast 仍未改默认值，
也不在没有这层的情况下猜实现。

### 5.3 Dst10 / Src10（3648² 指定用例，160+ 个小圆）

```bash
matchTest "test/Test Images/Dst10.jpg" "test/Test Images/Src10.bmp" \
  --angle-start -30 --angle-extent 60 --min-score 0.5 --num-matches 200
```

| 项 | 结果 |
|---|---|
| 模板 | 54×54 环形件（Dst10.jpg） |
| 搜索图 | 3648×3648（Src10.bmp） |
| 匹配 | **161 个环形件**，score 0.693–0.9998 |
| 召回对照 | HoughCircles 找到 163 个，其中 **160 个** 与本实现的结果在 4px 内 |
| 建模 | < 1ms |
| 查找 | 55–60ms（200 候选，14 角度，含 ~11ms 灰度转换）；Tolerance=0 时约 45ms；只要 5 个时约 50ms |
| 端到端 | 195–205ms（含 13MB BMP + JPG 读入）；同参数 HALCON 200–215ms，其中 `find` 26–29ms |

> 环形件是旋转对称的，角度输出没有物理意义；位置与 HALCON 在同一量级。

**0–360° + 200 候选（auto 步长，灰度输入）**：顶层 int16 路径启用，
算法内 `[time] total` 约 **60ms**（float 双线性约 82ms），MFC 界面状态栏
find 约 **80–90ms**；同参数 HALCON find 约 **60–65ms**。界面如果误填 1°
步长（顶层角度数 76→360）会变成 ~200ms 量级，详见
`tools/halcon_ref/HALCON_TEST_MANUAL.md` 的计时 FAQ。
> 剩余 3 个 Hough 圆多为背景大圆/边缘假圆（最近的也差 16px 以上）。
>
> MFC 测试界面 `MatchTool` 的算法下拉框里选 `shapeMatch`，
> `NumMatches` 填 200 即可一次列出全部小圆；右侧 Shape 参数对
> Linemod / HALCON 两种形状匹配都生效。

### 5.4 `test/test_angle`（550px 瓶盖模板 + 9 张实拍图，360° 搜索）

```bash
matchTest test/test_angle/model1.png test/test_angle/cap_illumination_01.png \
  --angle-start -180 --angle-extent 360 --min-score 0.5 --num-matches 1
```

模板是印刷瓶盖（550×550），9 张搜索图 1280×1024，瓶盖朝向各不相同、光照差异很大。
这是目前最难的用例：纹理模板 + 全圆搜索 + 大模板。

| 项 | 优化前 | 优化后 | 真实 HALCON |
|---|---|---|---|
| 找到 | **4/9**（minScore 0.5） | **9/9** | 8/9（06 找不到） |
| score | 0.36–0.93 | 0.84–0.99 | 0.69–0.92 |
| find | 250–306ms | **16–22ms** | 7.4ms |
| 位置 vs HALCON | — | 0.01–1.3px | — |

优化点（见第 3 节第 2/8/9 条与第 7 条的"分档名额"）：层数 7→6（顶层不再只有
7 个点）、视图按需生成（`makeView` 从 200ms 降到 <2ms）、自动对比度补强
（剔除弱纹理点）、大模板按预算收紧候选与 ICP。

### 5.5 scaled / aniso（`test/test_scale`）

用 `test/case2/test.png` 生成已知缩放/旋转的场景，与真实 HALCON 20.11 对照。
场景生成约定与实现一致：先缩放（行/列分别），再旋转。生成脚本：

```bash
python matching/make_scale_test_images.py   # 输出到 test/test_scale/
```

```bash
# 各向同性：场景 0.90，模型范围 0.7–1.1
matchTest test/case2/train.png test/test_scale/scene_s090.png \
  --angle-start -30 --angle-extent 60 --scale-min 0.7 --scale-max 1.1 \
  --scale-step 0.02 --min-score 0.4 --num-matches 3

# 各向异性：场景 ScaleRow=1.10, ScaleColumn=0.90
matchTest test/case2/train.png test/test_scale/scene_a110_090.png \
  --angle-start -30 --angle-extent 60 \
  --aniso-row-min 0.8 --aniso-row-max 1.2 --aniso-row-step 0.02 \
  --aniso-col-min 0.8 --aniso-col-max 1.2 --aniso-col-step 0.02 \
  --min-score 0.4 --num-matches 3
```

| 场景 | HALCON | 本实现 | 偏差 |
|---|---|---|---|
| case2 均匀 0.90 | 291.628, 273.806, -0.006°, scale 0.90107 | 291.571, 273.781, -0.008°, 0.90117 | 0.06px / 0.002° / 0.0001 |
| case2 aniso 1.10/0.90 | 297.354, 273.810, -0.018°, 1.10025 / 0.90164 | 297.389, 273.773, -0.032°, 1.10024 / 0.90088 | 0.05px / 0.014° / 0.0008 |
| case2 aniso 0.90/1.10 + 10° | 386.483, 186.891, 10.0005°, 0.90215 / 1.10138 | 386.321, 187.035, 10.0068°, 0.90204 / 1.10080 | 0.22px / 0.006° / 0.0006 |
| 瓶盖 uniform 0.90 | 503.464, 617.041, 0.0005°, 0.89999* | 503.574, 617.035, -0.0049°, 0.89917 | 0.11px / 0.005° / 0.0008 |
| 瓶盖 aniso 1.10/0.90 | 501.583, 617.034, 0.0038°, 1.09981 / 0.90000 | 502.000, 617.000, 0.0000°, 1.10000 / 0.90000 | 0.42px / 0.004° / 0.0002 |

\* 瓶盖的 HALCON 结果需要 `--optimization none`：HALCON 的 auto 点抽稀在
scaled 搜索下会把模型抽到找不到（同一张图 plain 也找不到）；本实现的 auto
点预算仍能稳定找到，这不是算法差异。

自检里另加了两组合成用例（十字缩放 0.85 / aniso 1.15×0.85），位置 < 1px、
角度 < 0.5°、尺度误差 < 0.02，并覆盖「scaled 模型用 `FindShapeModel` 查
[1,1]」与模型序列化往返。

**缩放 + 旋转 / 不同比例 + 旋转**另有一套强不对称模板（F + 圆点），
尺度/角度唯一，避免真实场景的尺度曲面多峰：

```bash
python matching/make_scale_rot_test_images.py   # 输出 test/test_scale_rot/

# 均匀 0.90 + 30°
matchTest test/test_scale_rot/asym_template.png \
  test/test_scale_rot/asym_s090_r30.png \
  --angle-start -60 --angle-extent 120 --scale-min 0.85 --scale-max 1.15 \
  --scale-step 0.02 --min-score 0.5 --num-matches 1

# 行 1.10 / 列 0.90 + 30°
matchTest test/test_scale_rot/asym_template.png \
  test/test_scale_rot/asym_a110_090_r30.png \
  --angle-start -60 --angle-extent 120 \
  --aniso-row-min 1.05 --aniso-row-max 1.15 --aniso-row-step 0.02 \
  --aniso-col-min 0.85 --aniso-col-max 0.95 --aniso-col-step 0.02 \
  --min-score 0.5 --num-matches 1
```

四个场景（0.90@30°、1.10@−20°、1.10/0.90@30°、0.90/1.10@−20°）与 HALCON
的 Row/Col 偏差 <0.32px、角度 <0.01°、尺度 <0.001，已加入
`compare_with_halcon.py`（当前 22/22 通过）。`asym_multi.png` 里 4 个目标
同框，可在 MFC 界面里一次 Execute 观察多个尺度。

> 注：case2 的 30° aniso 场景（`scene_a110_090_r30.png`）尺度曲面有多个局部峰，
> HALCON 与本实现会落到不同峰上（尺度差约 0.027），因此只作为压力用例保留，
> 不作为硬性回归；10° 版本 `scene_a110_090_r10.png` 两边一致。

HALCON 对照的完整操作流程（含 license/2036 排查、无 license 时的 golden 对照
与合成真值验证）见：
[tools/halcon_ref/HALCON_TEST_MANUAL.md](../tools/halcon_ref/HALCON_TEST_MANUAL.md)。

性能（同机，含 BGR→GRAY）：case2 均匀/scaled 约 9.5ms（HALCON 4.6ms）；
case2 aniso 约 12.8ms（HALCON 19.7ms）；550px 瓶盖 aniso 约 19.8ms
（HALCON 14.3ms）。细化阶段启用了 `g=0` 的保守早停（只剪掉确定到不了
`MinScore` 的候选），把 aniso 瓶盖的细化从 44ms 降到 7ms；`g>0` 的
HALCON 启发式会误剪粗层分数低、细层才反超的真候选。

### 5.6 `test/test_scaled`（真实多尺度螺母 / 齿轮）

`model1.png` 是六角螺母（外形 58×58，模板图 87×86），`model2.png` 是齿轮
（外形 98×97，模板图 120×117）；`rings_and_nuts.png`（640×480）里有
4 个螺母和 3 个齿轮，尺寸各不相同：

| 目标 | 位置（行,列） | 外形尺寸 | 相对模板的尺度 |
|---|---|---|---|
| 螺母 1（最左） | ~323, 110 | 107×107 | 1.84 |
| 螺母 2 | ~323, 279 | 88×77 | ~1.4 |
| 螺母 3 | ~323, 411 | 76×72 | ~1.27 |
| 螺母 4（最右） | ~323, 525 | 58×58 | 1.00 |
| 齿轮 1（最左） | ~121, 130 | 105×105 | 1.07 |
| 齿轮 2 | ~121, 299 | 98×97 | 1.00 |
| 齿轮 3（最右） | ~121, 458 | 76×77 | 0.78 |

```bash
# 螺母：尺度向上到 1.84 倍
matchTest test/test_scaled/model1.png test/test_scaled/rings_and_nuts.png \
  --angle-start -180 --angle-extent 360 --scale-min 0.8 --scale-max 2.0 \
  --scale-step 0.02 --min-score 0.5 --num-matches 10

# 齿轮：尺度 0.78–1.07
matchTest test/test_scaled/model2.png test/test_scaled/rings_and_nuts.png \
  --angle-start -180 --angle-extent 360 --scale-min 0.6 --scale-max 1.2 \
  --scale-step 0.02 --min-score 0.5 --num-matches 10
```

与真实 HALCON 20.11 对照（同一张图、同范围）：

| 目标 | HALCON | 本实现 | 偏差 |
|---|---|---|---|
| 螺母 4（1.0×） | 323.494, 525.996, 0.004°, 1.00013 | 323.552, 526.022, -0.203°, 1.00075 | 0.06px / 0.21° / 0.0006 |
| 螺母 3（1.29×） | 323.325, 411.323, -36.018°, 1.28523 | 323.794, 410.955, -36.130°, 1.28680 | 0.59px / 0.11° / 0.0016 |
| 螺母 1（1.84×） | 324.588, 110.504, -121.769°, 1.87827 | 324.411, 108.323, -121.924°, 1.86236 | 2.21px / 0.15° / 0.0159 |
| 螺母 2（~1.4×） | 323.649, 278.491, 74.529°, 1.47221 | 323.000, 279.000, 73.679°, 1.48000 | 0.81px / 0.85° / 0.0078 |
| 齿轮 2（1.0×） | 121.994, 299.496, -0.005°, 1.00000 | 121.994, 299.508, 0.007°, 1.00000 | 0.01px / 0.012° / 0 |
| 齿轮 1（1.07×） | 121.037, 130.947, -26.706°, 1.11815 | 121.310, 130.932, -26.780°, 1.12910 | 0.27px / 0.07° / 0.011 |
| 齿轮 3（0.78×） | 121.833, 458.181, 16.378°, 0.80344 | 122.117, 456.808, -73.698°, 0.80528 | 1.4px / 90°* / 0.0018 |

\* 齿轮 3 的角度差 90°；该齿轮 12 齿、30° 一个周期，90° 是等价姿态。

螺母 1 的 2.2px 位置差不是尺度搜索误差：模板螺母的孔中心相对外形中心
偏了约 (0.9, 0.9)px，而场景里最大螺母的孔偏方向不同（真实件不是模板的
精确缩放），方向匹配的分数面在 2px 范围内几乎是平的；HALCON 的方向也不
唯一。其余目标的尺度和位置都在 1px / 0.016 以内。

> 这个数据集还暴露并修复了 `alignScaleRangeToOne` 的一个边界 bug：
> 当请求范围整体大于 1（例如 1.75–1.95）时，旧代码会把下限错误地拉到
> 1.0，导致模型范围变成 [1.0,1.205] 而完全搜不到目标。现在只有“修正后
> 的区间仍包含 1.0 且下移不超过一个 step”时才调整范围。

#### 耗时对比（同机，`--repeat 5` 取中位数）

“本实现算法内”= `SBM_DEBUG` 的 `[time] total`，不含 BGR→GRAY；“CLI find”=
`matchTest` 打印的 `TIME find`，含灰度转换；HALCON 的 `find` 同样是
纯 find（不含图像读入/灰度）。两边模型点集/优化参数可能不同，结果数量也
略有差异（见上表）。

| 用例 | 本实现算法内 | 本实现 CLI find | HALCON find | 对比 |
|---|---|---|---|---|
| test_scaled 螺母 uniform | 17.8ms (16.1–19.3) | 21–25ms | 9.5ms (8.1–12.2) | 慢约 1.9× |
| test_scaled 齿轮 uniform | 11.3ms (10.8–12.5) | 15–17ms | 15.5ms (14.8–18.3) | 算法内快约 1.3× |
| test_scaled 螺母 aniso | 19.3ms (18.0–22.5) | 25–30ms | 28.7ms (23.3–29.7) | 算法内快约 1.5× |
| case2 uniform | 7.2ms (6.3–9.4) | 7.8–11.3ms | 2.6ms (2.4–3.9) | 慢约 3× |
| case2 aniso | 9.8ms (9.2–12.7) | 11.8–15.5ms | 20.6ms (18.5–24.4) | 快约 2× |
| 瓶盖 uniform（opt none, step 0.01） | 10.7ms (10.1–13.6) | 12.8–18.7ms | 6.4ms (5.9–8.7) | 慢约 1.7× |
| 瓶盖 aniso（opt none） | 21.8ms (17.3–29.8) | 28.9–33.7ms | 19.5ms (14.7–26.4) | 相当 |
| Dst10 plain | 39.9ms (36.1–43.3) | 50.5–55.5ms | 26.6ms (25.3–33.0) | 慢约 1.5× |
| Dst10 scaled（5 尺度） | 48.4ms (42.8–49.1) | 54.1–60.8ms | 46.5ms (42.0–48.6) | 相当 |
| test_angle plain（360°） | 10.3ms (8.9–10.9) | 11.5–14.2ms | 3.3ms (2.9–6.3) | 慢约 3× |

**建模耗时**：test_scaled 螺母 7–10ms vs HALCON 8–9ms；齿轮 8ms vs 13.7ms；
瓶盖（opt none）35ms vs 215–310ms；test_angle 30ms vs 205ms；Dst10 7ms vs 8ms。
HALCON 在建模时预生成全部视角，我们按需生成，所以大模板建模快 5–7 倍；
代价是一次性查找时要把视角生成算进去。

**差距来源**：
1. **梯度**：我们仍是 float32 双平面 Sobel（Dst10 约 20ms，占一半；小图 7ms）。
   HALCON 的搜索侧梯度是**两平面 int32**（8B/px，和我们的 float32 双平面同
   字节数），并不是 int16；它的“紧凑”体现在**模型点记录 16B（int 偏移 +
   float dx/dy）、整数偏移不做双线性、有效区域用 RL + masked load 而不用
   padding 扩边**。我们旧实现是 32B/点 + 4 个双线性 tap + copyMakeBorder。
2. **顶层打分**：2026-10 起顶层改为 int16：搜索图预存 Q9 归一化单位梯度
   `CV_16SC2`（4B/px），模型点只存整数偏移 + Q9 方向，8 个候选列一次
   `_mm256_madd_epi16`。Dst10 0–360°/auto/200 候选：顶层 **42→25ms**，
   算法内 total **82→60ms**；小图/窄角度按“顶层像素×视角 ≥2M”自动走
   float 双线性，可用 `SBM_TOPI16=0/1` 强制 A/B。
3. **细化候选数**：scaled/aniso 的 27 组逐层细化 + 候选 NMS，在小模板上
   单次几十微秒；HALCON 的候选更少、NMS 更便宜。
4. **aniso 反而占优**：视角数 = 角度 × 行尺度 × 列尺度，HALCON 的粗层组合数
   增长更快；我们用 g=0 的保守早停把细化压下来后，case2/nut aniso 比
   HALCON 快 1.5–2×。
5. **大图 scaled 基本持平**：Dst10 5 个尺度时两边都在 42–49ms（算法内）。

### 5.7 nccMatch（`nccMatch.h/cpp`）

按 `CIPMatchNCC.c` 的反编译结论实现：训练时**预生成每个角度的旋转模板**，
查找时不旋转搜索图；金字塔每层一张角度表（步长逐层翻倍、上限 π/16）；
粗层全角度扫分数图，细层只对候选做 5×5 位置 + ±1 角度；
局部窗口均值/方差归一化；子像素用 3×3×3 分数曲面。

MFC 测试界面里在下拉框选 **`nccMatch`**：模型用自动层数/自动角度步长，
勾选 `SubPixel` 后走 3×3×3 子像素；结果与 `shapeMatch` 共用同一张表格
（`ScaleR/ScaleC` 恒为 1）。模板换图或切换算法时模型会按需重建。

```bash
matchTest test/case2/train.png test/case2/test.png --ncc \
  --angle-start -30 --angle-extent 60 --min-score 0.5 --num-matches 3 \
  --subpixel interpolation

# 同一帧上多次 find（多模型/多角度区间）：预构建金字塔后复用
matchTest test/case2/train.png test/case2/test.png --ncc-cache \
  --angle-start -30 --angle-extent 60 --min-score 0.5 --num-matches 3 --repeat 5
```

与 HALCON 20.11 对照（case2，角度 −30°–60°，`SubPixel='true'`）：

| 结果 | HALCON | 本实现 | 偏差 |
|---|---|---|---|
| 主匹配 | 294.505, 223.960, -0.0018°, 1.0000 | 294.499, 224.006, 0.0000°, 1.0000 | 0.006 / 0.047px, 0.002° |
| 弱匹配 1 | 302.153, 869.755, 1.193°, 0.9119 | 302.132, 869.824, 1.181°, 0.9103 | 0.021 / 0.069px, 0.012° |
| 弱匹配 2 | 296.296, 548.956, 1.568°, 0.6081 | 296.175, 549.024, 1.765°, 0.6041 | 0.121 / 0.068px, 0.196° |

模型参数也对上了：case2 自动 **5 层**、角度步长 **1.106°**（HALCON 1.102°）；
螺母模板自动 4 层、步长 1.895°（HALCON 1.885°）。

test_scaled（NCC 不抗尺度，只应找到 1.0× 的件）：

| 目标 | HALCON | 本实现 |
|---|---|---|
| 螺母 1.0× | 323.487, 526.005, 0.684°, 1.0000 | 323.498, 526.000, 0.086°, 1.0000 |
| 齿轮 1.0× | 122.011, 299.498, 0.004°, 1.0000 | 122.001, 299.500, 0.001°, 0.9973 |

性能（同机 `--repeat 20` 中位数，本实现含 BGR→GRAY；HALCON 为纯 find）：

| 用例 | 本实现（2026-10-25，5×5 之前） | 本实现+搜索缓存 | HALCON | 相对 HALCON |
|---|---|---|---|---|
| case2 60° | **1.3ms** | **0.7ms** | 3.3ms | 2.5× / 4.7× |
| case2 360° | **1.4ms** | **0.9ms** | 6.3ms | 4.5× / 7.0× |
| 螺母 360° | **1.5ms** | — | 5.3ms | 3.5× |
| 齿轮 360° | **1.8ms** | — | 6.7ms | 3.7× |

2026-10-29 细化改为每层 5×5 后：case2 60° 为 **1.3–1.4ms**、360° 为
**1.7ms**（缓存 **1.6–1.7ms**）；螺母/齿轮本轮未重测。Dst6 848×446 360°
为 **39–42ms**（之前 22.9–39.7ms）。仍比 HALCON 快 2.4–3.6×。

建模（learn）：case2 60°/360°、螺母、齿轮约 **14 / 35–45 / 16 / 27ms**
（HALCON 29.8 / 148.5 / 52.0 / 77.1ms）。HALCON 的 find 数字随机型/系统负载有
10–30% 波动，上表是同一轮对照的代表值；结论是各用例均已快于 HALCON 2.4× 以上。

2026-10-25 的优化（对应用户“按 HALCON 优化”）：

- **粗层也走整数相关**：模板面积 ≤240 且乘加量 ≤20M 时，粗层用 8 个输出位置并行
  的 int8 相关 + int32 累加，直接算分数并做 3×3 极大；更大的粗层模板退回
  OpenCV 浮点 `matchTemplate`。case2 360° 的顶层从约 1.1–1.3ms 降到 0.5ms。
- **非顶层释放 float 模板**：只保留 int8 系数，case2 360° 模型从约 **50MB
  降到 9.5MB**，与 HALCON 的 1 B/像素 byte 模板存储一致。
- **细化复用局部和**：3×3 位置的 ΣI/ΣI² 只扫描一次，3 个角度共用；
  case2 360° 的 refine 从约 0.8ms 降到 0.5ms。
- 结果与优化前一致（golden 22/22），只是更快、更省内存。

#### 2026-10-28 大模板 / 紧凑 mask（Dst6 848×446，360° auto）

旧版 `CreateNccModel` 有一条固定内存检查：按“4B float + 2B int16 × 所有层所有角度”
估算，超过 1GB 直接抛 `model too large`。Dst6 被估成 3.7GB，实际只需要约 0.7GB；
HALCON 能正常创建（同一台机器实测约 **702MB、13.8–38.5s**），所以我们误拒了
HALCON 能处理的模板。

按反编译核对，HALCON 对 **byte 模板每个角度只存 1 字节模板值**（`CIPMatchNCC.c`
的 pattern 缓冲按 region 像素数分配），并且只存 **domain/region 内像素**，
不是外接矩形。本次对齐为：

- 量化系数从 int16（2 B/像素）改为 **int8（1 B/像素）**；查找时 AVX2
  `vpmovsxbw` 展开成 int16 再 `vpmaddwd`，与 HALCON 的
  `vpmovzxbw + vpmaddwd` 同构；
- 部分 mask 只把 mask runs 内的系数紧凑存进 `coeff`（每行 `coeffRowOffset`），
  不再按 ROI 外接矩形分配；
- 非顶层 pattern 在 `makePattern` 返回前就释放 float 模板，避免“所有层所有
  角度的 float 同时驻留”造成建模峰值翻倍；
- 删除固定 1GB 上限，改为按实际存储估算；默认不拒绝，分配失败时给出估算
  MB 数。可用 `SBM_NCC_MODEL_MAX_MB=<MB>` 主动加诊断上限；
- 序列化升到 V5（int8 + 紧凑 mask）；不保留旧模型文件兼容；
- 顺带修复模板与搜索图同尺寸时顶层 3×3 邻域不足导致返回空的问题：
  顶层小网格改为直接取过阈值位置，细化位置夹到合法范围。Dst6 自匹配
  score=1.0（此前 0 个结果）。

实测（Dst6 848×446 + Src6 3000×4096，360°，MinScore=0.5）：

| 指标 | HALCON 20.11 | 本实现 |
|---|---|---|
| 建模 | 13.8–38.5s / 约 702MB | **1.70–1.90s / 峰值约 705MB（估算 617MB）** |
| 查找 | 141.3ms | **39–42ms**（每层 5×5 细化后；之前 22.9–39.7ms） |
| 主匹配 | 1101.114, 1008.481, −0.012°, 0.9968 | 1101.064, 1008.416, −0.004°, 0.9954 |
| 次匹配 | 1556.131, 1006.646, 0.006°, 0.9695 | 1556.087, 1006.586, 0.015°, 0.9681 |
| 第三匹配 | 645.815, 1010.188, 0.014°, 0.9576 | 645.764, 1010.116, 0.021°, 0.9561 |
| 第四匹配 | 2011.169, 1004.468, −0.032°, 0.9464 | 2011.119, 1004.409, −0.023°, 0.9449 |

位置差 < 1px，角度差 < 0.05°。HALCON 的层数为 6、本实现为 6（`auto` 按短边
计算），模型大小与查找时间都在同一量级。

同一模板加 300×300 稀疏 mask 时，模型估算从 617MB 降到 **117MB**、进程峰值
约 **209MB**（HALCON 同样按 region 像素存），查找约 15.7–17.5ms。这解决了
“大图 + 小 mask 反而建不出来”的问题。

#### 2026-10-29 低方差白背景假匹配（WX60-1 铁丝）

`WX60-1.bmp` 是 5472×3648 的白底黑铁丝图。取一小段铁丝轮廓（400×220，
大部分是白底）建 NCC 模板、整图搜索：

- 修复前：自动 6 层时，白背景位置出现 **多个 score=1.0** 的假匹配；
- 修复后：0° 只剩真实位置 1.0，第二名为 0.667，与 HALCON 一致；
- 360° 时真实位置 + 其余铁丝的角度/位置也与 HALCON 对齐。

0° 对照（HALCON 与修复后的本实现）：

| 结果 | HALCON | 本实现 |
|---|---|---|
| 真实铁丝 | 1039.498, 1849.517, 0.000°, 1.0000 | 1039.500, 1849.501, 0.000°, 0.99998 |
| 第二位置 | 917.435, 3333.784, 0.000°, 0.6679 | 917.556, 3333.682, 0.000°, 0.6668 |

根因是三层问题叠加：

1. **量化统计量与点积不一致**：`sumT/normT` 原先来自 float 模板，点积却用
   int8 系数。白背景方差很小时，量化残差 ×255 再除以极小的图像标准差，
   会被放大并 clamp 成 1.0。现在 `sumT/normT` 全部从量化系数计算；顶层
   float 回退模板单独保存 `sumTF`，两套统计量不再混用。
2. **顶层 int8 打分漏除 `normT`**：小模板量化后范数不为 1，白噪声窗口
   会被放大；现在顶层也除以量化模板范数。
3. **自动层数按长边**：400×220 原先给 6 层，顶层只剩 12×6，细线几乎
   不可辨认。改为按短边 `floor(log2(min_extent))-2`，与 HALCON 的 5 层
   一致；整圈角度网格也调整为让 0° 落在 pattern 网格上。

这类“模板几乎全白”的场景 NCC 本身是病态的；如果 ROI 里几乎没有结构，
任何 NCC 实现都无法可靠区分背景。实际使用时仍建议模板 ROI 收紧到铁丝，
或用 mask 排除白底。以上 ROI 下 HALCON 不会定位到白背景，修复后我们也不会。

自检新增了对应的低方差白背景回归项（`NCC 低方差白背景：无背景假匹配`）。

#### 2026-10-29 HALCON 查找语义对齐（角度环绕 / 5×5 / NMS / 子像素边界）

继续按反编译核对 HALCON 的查找侧，修了四处之前没对齐的语义：

1. **整圈角度请求环绕**（`sub_18236B9A0`、`CIPMatchNCC.c:10885-10965`）：
   部分模型把请求角度夹到模型区间；整圈模型则按 2π 环绕映射到 pattern，
   索引 `-1 → count-1`、`count → 0`。旧实现只做线性区间求交，`0..360°`
   请求在 `[-180°,180°]` 模型上只搜 `[0°,180°]`，`170°..190°` 请求漏掉
   185°。新增两个回归项（62 项断言）。
2. **细化窗口 ±2（5×5）**（`sub_182342720`）：HALCON 在候选周围取 ±2 像素
   再乘 ±1 角度。旧实现 3×3 在“粗层中心取整 + 半像素偏移”误差达 1.5px 时
   会够不到真正的峰；现在每层都用 5×5。case2 弱匹配 3
   从 `296.175, 549.024, 1.765°` 修正到 `296.346, 548.949, 1.567°`
   （HALCON：`296.296, 548.956, 1.568°`）。
3. **NMS footprint**：HALCON 按 `smallest_rectangle2` 计算重叠；稀疏 mask
   现在用模型里已有的 `maskObb`，全 mask 仍用模板矩形，不再用旋转后的
   轴对齐 bbox 近似。
4. **子像素边界保护**：HALCON 文档明确参考点离最低层边界 <2px 时只返回
   像素精度 + 建模角度分辨率；旧实现越界样本返回 0 分，会把二次曲面
   拟合拉偏。现在同样跳过子像素。

性能（同机，每层 5×5 细化后）：case2 60° 1.3–1.4ms、360° 约 1.7ms
（HALCON 3.3 / 6.3ms）；Dst6 848×446 360° 约 39–42ms
（HALCON 141.3ms）。精度提升来自 5×5 和角度环绕，代价是 refine 约 2.8 倍，
但总体仍比 HALCON 快 3.4–3.6×。

已落地的工程化手段：
1. **预生成旋转模板**：查找时不旋转搜索图，和 HALCON 同构；训练期用
   `cv::parallel_for_` 并行生成 pattern。
2. **int8 系数 + AVX2 `_mm256_madd_epi16`**：每个 pattern 按 `max|T|→127`
   量化，查找时用 `vpmovsxbw` 展开成 int16 再做 16 lane 点积；累加走
   int64/分段 int32。粗层在模板面积 ≤240 且工作量 ≤40M 时也走 int8 全图
   相关（8 输出并行），更大的粗层模板才退回 OpenCV 浮点 `matchTemplate`。
3. **局部和不再建整幅积分图**：细化/子像素的 `ΣI / ΣI²` 在 patch 内联扫描里
   用 AVX2 算（`madd(iv,1)` / `madd(iv,iv)`）；不需要早停的窗口（子像素、首个
   窗口）把求和与点积合并成一次扫描。只有最小的顶层建一张小积分图给全图
   `mean/1σ` 用。细化时位置窗口的 `ΣI/ΣI²` 只算一次、3 个角度共用。
4. **融合分数图 + 局部极大**：顶层不再物化每角度的整幅 float 分数图，
   滚动三行缓冲里完成 `(corr-mean·ΣT)·invStd`、极性、阈值和 3×3 极大（AVX2）；
   int8 粗层路径把相关、缩放、阈值、极大融合在同一遍。
5. **点积早停**：用剩余系数能量的 Cauchy-Schwarz 上界逐行剪枝；前缀相关
   同时做中心化（`dot/K - mean·Σprefix f`），保证上界严格。细化阶段多数
   非最优窗口在扫几行后就被剪掉。
6. **OpenMP 并行**：顶层按角度 pattern、细化与子像素按候选并行；int8 粗层
   不需要顶层 `convertTo`，避免每层浮点转换和积分图的 12B/px 写入。
7. **候选去重 + 分数余量过滤 + 每位置角度名额**：360° 下避免对称件真角度
   被挤掉，同时把细化候选从上百个压到几十个。
8. **细化窗口**：每层 5×5（HALCON `sub_182342720` 的 ±2 位置 + 层内
   ±1 角度）。5×5 修复了粗层中心取整 + 半像素偏移导致 3×3 够不到峰的问题
   （185° 非对称件回归从 (149.478,180.500)/-175.673° 变为
   (149.500,179.513)/-175.030°）。
9. **`NccSearchCache`**：同一帧上多次 find 时复用灰度金字塔与顶层浮点图，
   `prepare` 只做一次，后续每次 find 约 1.6–1.7ms（5×5 细化后）。
10. **紧凑模型**：非顶层 pattern 释放 float 模板，只留 int8 系数；全 mask
    按 1 B/像素，部分 mask 只按 mask 内像素存。case2 360° 模型约 9.5MB
    （旧版约 50MB），缓存密度更高。
11. **整圈角度环绕**：请求角度先按 2π 映射到整圈模型；pattern 索引在
    首尾回绕（`sub_18236B9A0` 的 `index<0 → count+index`、`index==count → 0`）。
    修复了 `0..360°` 请求只搜半边、以及 170°..190° 请求漏掉 185° 目标。
12. **NMS footprint**：稀疏 mask 用最小外接旋转矩形（`smallest_rectangle2`
    语义，模型里已算好的 `maskObb`），全 mask 仍用模板矩形；不再用轴对齐
    bbox 近似旋转后的重叠。
13. **子像素边界保护**：参考点离最低层图像边界 <2px 时跳过 3×3×3 拟合，
    只返回像素精度 + 建模角度分辨率（与 HALCON 文档一致），避免越界样本
    的 0 分把二次曲面拉偏。

与 HALCON 的差异：
- 不做每视角训练期自标定（`+200/+208/+216`）——那是精度项，不是速度项；
- 不做 OpenCL；
- 不再有固定 1GB 上限。模型按 **1 B/像素 × 角度数** 估算（部分 mask 只算
  mask 像素），默认交给分配器决定；需要诊断时可设
  `SBM_NCC_MODEL_MAX_MB=<MB>` 主动限制，超出会给出实际估算值。

### 5.8 与 HALCON 的速度 / 精度总表

同机、同参数中位数；`matchTest` 的 find 含 BGR→GRAY，HALCON 的 find 不含
（灰度输入时差距很小）。机器负载会让绝对值有 20–50% 波动，HALCON 数字取
§5.7 同一轮对照。

| 用例 | My 实现（2026-10-29，5×5 后） | HALCON 20.11 | 相对速度 |
|---|---|---|---|
| nccMatch case2 60° | 1.3–1.4ms | 3.3ms | **快 2.4×** |
| nccMatch case2 360° | 1.7ms | 6.3ms | **快 3.7×** |
| nccMatch 螺母 360° | 1.5ms（5×5 前） | 5.3ms | **快 3.5×** |
| nccMatch 齿轮 360° | 1.8ms（5×5 前） | 6.7ms | **快 3.7×** |
| nccMatch Dst6 848×446 360° | 39–42ms | 141.3ms | **快约 3.5×** |
| shapeMatch Dst10 0–360° / 200 候选 | 80–145ms（算法内 60ms） | 64–89ms | 慢 1.2–1.6× |
| shapeMatch case2 360° | 7–10ms | 2.5–5ms | 慢 2–3× |
| shapeMatch 瓶盖 360° | 13–22ms | 2–4ms | 慢 4–5× |

精度（`compare_with_halcon.py` / `compare_with_golden.py`，22/22 通过）：

| 项目 | 偏差 |
|---|---|
| nccMatch case2 主匹配 | 0.006 / 0.047px，0.002° |
| nccMatch case2 弱匹配 | 0.02–0.12px，0.01–0.48° |
| nccMatch 螺母 1.0× | 0.011px，0.6°（六角螺母角度接近对称，角度本身很平） |
| nccMatch 齿轮 1.0× | 0.010px，0.003° |
| shapeMatch 普通 / scaled / aniso | 22/22：位置 <1px、角度 <1°、尺度 <0.02 |
| shapeMatch 合成 F 模板 | <0.32px、<0.01°、<0.001 scale |

结论：

- **nccMatch 在速度上全面领先 HALCON**（粗层/细层 int8 + 点积早停 + 候选压缩
  + 紧凑模型）；
- **shapeMatch 大图 360° 已接近 HALCON**（顶层 int16 把算法内从 82→60ms），
  小图/强纹理仍慢 2–5×，主要是 HALCON 的贪婪早停和更少的细化候选；
- 两者精度都在结果级对照阈值内，没有系统性偏差。

#### Dst5 / Src5 本实现实测

Dst5.bmp（159×160）+ Src5-0.bmp（2592×1944），`MinScore=0.5`、
`NumMatches=200`、`MaxOverlap=0.5`、`SubPixel=interpolation`，
`--repeat 10` 中位数：

| 算法 | 0° find | 360° find |
|---|---|---|
| shapeMatch | ~11ms | ~15ms（算法内约 11–13ms） |
| nccMatch | ~3.4ms | ~6.8–7.2ms |

同参数 HALCON 20.11（`NumMatches=200`、`MaxOverlap=0.5`、
`SubPixel=interpolation`、shape `Greediness=0.9`）在同一张图上：

| 算法 | 360° find |
|---|---|
| HALCON shape | ~9.5ms |
| HALCON NCC | ~8.9ms |

结论：这张图上 **nccMatch 略快于 HALCON NCC**；**shapeMatch 已基本持平**
（算法内 1.0–1.3×，优化前约 2.5×）。shapeMatch 的内部计时
（`--repeat 20` 中位）：`pyr 0.7 · grad 5.8 · top 3.3 · refine 1.1 ·
sub 0.1 · total 11.2ms`。剩余差距主要在梯度（float32 双平面 + padded
平面，5–7ms）；顶层已改为隔行粗扫（`SBM_TOP_ROWSTEP=2`），由下一层
5×5 细化覆盖。旧 NCC / Linemod 未改、也未参与本次优化。

shapeMatch 本轮新增的工程开关：

- `SBM_NO_CACHE=1`：关闭线程本地梯度平面复用（默认开启，省 50–70MB
  分配/触页；连续查找同一尺寸图像时收益最大）；
- `SBM_COARSE_LEGACY=1`：粗层目标分数切回旧的 `minScore-0.15`（默认用
  反编译的 HALCON 公式 `minScore·(0.9+0.1·minScore)^(NumLevels-1)`）；
- `SBM_TOP_ROWSTEP=1`：顶层恢复逐行扫描（默认 2；只在 `NumLevels=1`
  时自动退回 1）；
- `SBM_NO_NT=1`：关闭第 0 层梯度的非临时存储。

带非矩形 mask 时（椭圆 mask，NCC 严格 masked）：nccMatch 360° 约 12–13ms；
shapeMatch 360° 约 18–19ms。

### 5.9 回归

`matching` 只新增文件，不改动 `line2Dup.cpp` / `shape_model.cpp` 的行为；
原有 `shape_model_demo`、`ncc_model_demo`、`shape_based_matching_test` 不受影响。

---

## 6. 平面透视可变形匹配（planar deformable matching）

`planarDeformMatch.h / .cpp` 按 HALCON 20.11 的
`create_planar_(un)calib_deformable_model` /
`find_planar_(un)calib_deformable_model` 的行为复现。
反编译记录见
`rea/_work/halcon_decomp/final/source/hlib/matching/CIPDeformShape.planar_deformable_matching.analysis.md`，
参考探针与对照脚本在 `rea/_work/matching/deform_ref/`。

### 6.1 原理

自由度对比：`find_shape_model` = 4（平移 2 + 旋转 + 均匀缩放）；
`find_aniso_shape_model` = 5（加行/列独立缩放）；
本算子非标定版输出 **8 自由度单应**（含 2 个透视项，等价于平面在
3D 中倾斜的成像），标定版输出 **6 自由度 3D 位姿**（含 tilt）。
它假设对象是平面（或非平面物体的平面子部分），不是任意 3D 物体搜索；
“deformable”指 ~80 个 part 的局部搜索（容忍遮挡/局部形变），
最终仍输出单个单应/位姿。

```
建模：
  Sobel + 4 方向 NMS + 双阈值滞后 + 细化 → 亚像素边缘点（按金字塔层存）
  angle 全圆离散；ScaleR/ScaleC 各向异性离散（复用 shapeMatch）
  模型原点 = ROI 域质心；标定版先把图像校正到无畸变网格（Sx=Sy），
  用参考位姿平面把质心视线映射成模型位姿，并预计算
  H_metric2pix = K_rect·[r1 r2 t_model]

查找（默认：HALCON 式逐层跟踪）：
  1) 顶层：shapeMatch 的 score-map 引擎做 (角度, 行尺度, 列尺度) 穷举
     （Greediness 提前终止），只返回最粗层候选（top_level_matches≈20）；
     粗搜专用视角抽稀（尺度按 2）只影响候选生成，细化层用完整网格；
  2) 每个候选从 top 层向 0 层跟踪：
     a. H ← D·H·D^{-1}（层间 2× 坐标换算）；
     b. 局部搜索：±2 px 平移（默认；PDM_HALCON_AS=1 可加 ±1 档角度/尺度）；
     c. 每层 part 级搜索：12 px 网格分 part，每 part 在 ±W 内独立搜索
        2D 平移（W=8/2^l；无结果时整图 W=20/2^l 兜底），
        用 part 内点的边缘对齐均值打分；deformation_smoothness 可对
        part 位移做高斯平滑；
     d. 归一化 + Huber-DLT 拟合图像空间 homography 增量 G，H ← G·H；
     e. 用该层分数与 minScore·(0.9+0.1·minScore)^level 决定是否继续；
     候选表逐层做分数阈值、位置邻域 NMS（K=4）、限量（24）；
  3) 0 层：逐点细化（法向剖面 4→1 px，残差用图像边缘法向 =
     点到线距离）+ 按候选并行；score 在细化前确定（与 HALCON 一致，
     subpixel 只改位姿）；
  4) 过滤、排序、NMS、位姿分解（同下）；低分单实例自动用
     max_track_iter=2 再跟踪一遍取高分（PDM_HALCON_NODEEP=1 关闭）。

  PDM_HALCON=0 可切回旧路径：shapeMatch 一次搜到最细层 + 两阶段
  part 增强 + 低阈值兜底（19/20，05 漏检）。
```

### 6.2 接口

```cpp
#include "planarDeformMatch.h"
using namespace match::planarDeform;

CreateParams cp;
cp.numLevels = 3;                  // 0 = auto
cp.scaleRMin = cp.scaleRMax = 1;   // 建模只用到 ScaleMin/Max
cp.optimization = "none";          // HALCON hdev 示例用 'none'
cp.calibrated = true;
cp.cam = Camera::FromHalconTuple({0.0124068,-268.149,9.30326e-6,9.3e-6,
                                  290.95,268.404,640,512});
cp.referencePose = Pose::FromHalconTuple(
    {0.0259143,0.0107019,0.8693118,1.39305,357.791,356.797,0});
Model model = CreatePlanarCalibModel(templateImage, cp);   // 或 Uncalib

FindParams fp;
fp.angleStart = 0; fp.angleExtent = 2*3.14159265358979323846;
fp.scaleRMin = fp.scaleRMax = 1;
fp.scaleCMin = fp.scaleCMax = 1;
fp.minScore = 0.65; fp.numMatches = 0; fp.maxOverlap = 0;
fp.numLevels = 3; fp.greediness = 0.75;
// HALCON 未公开 GenParam（对应 find 的 GenParamName/Value）
fp.gen.maxTrackIter = 6;            // 默认 0 = 内部默认(1)，低分自适应 2
fp.gen.maxAngleDistortion = 0.3;    // <0 = 不限制
fp.gen.deformationSmoothness = 10;  // 0 = 关
fp.gen.expandBorderLeft = fp.gen.expandBorderRight = 16; // 搜索域扩边
fp.gen.covariances = true;          // 输出 36 协方差而不是 6 标准差
std::vector<Match> ms = FindPlanarCalib(model, image, fp);
// ms[i].score / homMat2D / pose / covPose[6] / covPoseMatrix[36]
// 诊断：ScoreAtHomographyLevel / ScorePartsAtHomography
```

完整键表与语义见算法文档 §6；`planarDeformTest --gen name=value`
可直接对拍 HALCON 的 `--gen`。

命令行工具 `planarDeformTest` 与 HALCON 参考程序参数一一对应，示例见
`rea/_work/matching/deform_ref/`（`halcon_deform_ref.cpp`、
`compare_planar_deform.py`）。

### 6.3 实测（HALCON 20.11 参考 vs 本实现）

计时 `--repeat 3` 取最优（本机 Ryzen 7 5800H，8C/16T）；HALCON 参考值
用同一命令/同一机器。

发动机 `locate_engine_parts.hdev`，25 张 640×512，标定版：

| 指标 | HALCON | 本实现（HALCON 式默认路径） |
|---|---|---|
| 检出实例（25 图，MinScore 0.65） | 97 | 96 |
| 最佳分数均值 | 0.978 | 0.981 |
| 单图 find（min/中位/max） | 9.9/21.7/24.3 ms | 31.3/48.5/86.8 ms |
| 平移误差（实例关联后） | – | 中位 2.21 mm / 均值 3.32 mm / 最大 21.5 mm |
| 旋转误差 | – | 中位 3.74° / 均值 4.20° / 最大 14.84° |
| 模型原点（非标定） | (283.801, 329.541) | (283.80, 329.54) |
| 非标定版单应点误差 | – | 均值 0.71 px / 最大 1.31 px |

车门 `locate_car_door.hdev`，20 张，标定版：

| 指标 | HALCON | 本实现（HALCON 式默认路径） |
|---|---|---|
| 检出张数（MinScore 0.7） | 20/20 | **19/20**（05 最好 0.6966；06=0.8991） |
| 最佳分数均值（检出 19 张） | 0.949 | 0.939 |
| 与 HALCON 解的 2D part 位移（除 05） | – | 中位 0.22 px / 中位 p90 0.68 px |
| 单图 find（min/中位/max） | 57.7/68.6/129.9 ms | 33.0/42.1/86.1 ms |

模型点去重后与 HALCON 对齐：engine 759/363/138 vs 774/341/136，
cardoor 822/404/180/87 vs 824/401/175/89。05/06 仍是门边周期纹理上的
不同局部最优：HALCON 的解在本实现打分下为 0.801/0.913。05 的目标解
在顶层只有 0.611（低于阈值 0.639），顶层仿射 `sr=1.167` 超出请求范围
[0.6,1.0]——差距在候选生成/点集，不在跟踪或阈值（part 级顶层打分
0.810，仍低于干扰候选 0.930）。

### 6.4 已知差异

- 模型点集来自 shapeMatch，与 HALCON 内部点集不逐点相同；车门这类
  细带 ROI 需要覆盖式 mask 降采样，否则高层模型点会被误删（L1 28 点
  vs HALCON 372）；纹理型模板（发动机）的弱边过滤只在 L0 应用；
  轮廓点按像素去重后点数与 HALCON 基本一致（见 §6.3），
  `findContours` 的内/外双轮廓不再重复计权；
- 默认路径按 HALCON 结构实现“顶层候选 → 逐层候选表调度 → 每层
  part 位移 + 附加投影 → 0 层点到线细化”（见 §6.1）。车门 19/20，
  已检出的 19 张与 HALCON 解 2D 对齐中位 0.22 px；05/06 收敛到
  另一个局部最优（05 低于 MinScore）；
- 逐层角度/尺度搜索默认关闭（`PDM_HALCON_AS=1` 打开）：检出同为
  19/20，分数均值略高（0.9441 vs 0.9394）；每层位置邻域默认 K=4；
  part 级搜索是必需环节（`PDM_HALCON_NOPARTS=1` 只剩 5/20）；
- 局部搜索有 AVX2（8 lane 双线性 gather）和标量两条路径
  （`PDM_NO_SIMD` 可强制标量）；本机两者差异 <5%；
- part 搜索窗主遍 W=8/2^l，无结果时整图用 W=20/2^l 重跑；
- 低分单实例（0.02 < score−MinScore < 0.15）自动用
  `max_track_iter=2` 再跟踪一遍取高分（`PDM_HALCON_NODEEP=1` 关闭）；
  当前基准图主遍分数都 >0.85，不再触发；
- 隐藏参数已实现（`FindParams::gen`，见 §6.2 与算法文档 §6）；
  `max_angle_distortion` 的度量比 HALCON 宽松（0.3 时 05 失败，
  HALCON 01/05/06 失败），`max_aniso_scale_distortion=0.2` 比 HALCON
  严格；`min_out_track`/`tolerance`/`smooth_type`/`extend_edge`
  仅接受不生效；
- `expand_border*` 的扩边量向上取整到 2^top，保证各层平移为整数；
  内部目标与不扩边逐位一致；
- `omp_set_dynamic(0)` 固定线程数，保证同一输入结果可复现；
- `get_deformable_model_params` 的 `clu_*`/`int_*` 探针确认 HALCON
  模型约 80 个 part、每 part 约 10 点（engine 77/774，cardoor 82/824）；
  单纯细化分块粒度无收益，必须复刻 part 级**搜索**；
- 速度：车门中位 42.1 ms（HALCON 68.6，我们更快）；发动机中位
  48.5 ms，仍慢约 2.2×（HALCON 的顶层 score-map 为 SIMD/RL 内核）；
  `SBM_TOPI16=1` 可把发动机再快约 25%，但个别多实例位姿退化，未作默认；
- 标定校正网格是自洽实现，与 HALCON `cam_param_rect` 的像素位置差
  约 0.1–0.2 px；
- `CovPose` 为近似传播，`ignore_part_polarity` 按 `ignore_local_polarity`；
- `reduce_domain` 只用于结果过滤（模型原点必须在搜索掩膜内），
  不减少搜索位置。

## 7. region 形态学（HALCON erosion/dilation/opening/closing_{circle,rectangle1}）

`regionMorphology.h / .cpp` 按 HALCON 20.11 的 8 个 region 形态学算子
复现：`erosion_circle`、`dilation_circle`、`opening_circle`、
`closing_circle`、`erosion_rectangle1`、`dilation_rectangle1`、
`opening_rectangle1`、`closing_rectangle1`。反编译与逐像素验证见
`rea/_work/halcon_decomp/final/source/hlib/morphology/region_morphology.analysis.md`。

- region 用游程 `(row, cb, ce)` 表示；结构元也按行存成连续列区间。
- 圆结构元不是简单距离阈值：按 `k=floor(2R)` 量化，偶数直径圆心在
  两像素之间、奇数直径圆心在像素中心，`k=3` 是 5 像素十字；
  整数半径会产生半像素重心取整（HALCON 建议半径用 x.5）。
- 方向约定：`erosion_circle` 用圆的反射（Minkowski subtraction），
  `dilation_circle` 用圆本身；矩形两者都用同一个非对称矩形
  （偶数尺寸右侧/下侧多一像素）；opening/closing 内部两步都用结构元本身。
- `Options::clip` 对应 `set_system('clip_region')`，
  `imageWidth/Height` 对应 HALCON 进程的“当前图像尺寸”
  （初始 128×128，之后取见过的最大图像尺寸）；opening/closing 只在
  最终结果裁剪。注意 HALCON 的 `gen_rectangle1`/`gen_circle` 在
  `clip_region=true` 时会把**输入本身**裁掉，所以对拍时要先用
  `clip_region=false` 建输入；本接口直接接收 Region，不做输入裁剪。
- 单位结构元快速路径：`0.5 ≤ R < 1.0`（单像素 SE）时
  `opening_circle`/`closing_circle` 直接返回输入副本且**不裁剪**
  （HALCON 实测行为）；`erosion_circle`/`dilation_circle` 仍裁剪。

```cpp
#include "regionMorphology.h"
using namespace match::regionMorph;

Region r;                       // r.runs = {{row, cb, ce}, ...}
Options opt;                    // opt.clip / imageWidth / imageHeight
Region e = ErosionCircle(r, 3.5, opt);
Region d = DilationRectangle1(r, 5, 5, opt);
Region o = OpeningCircle(r, 3.5, opt);
Region c = ClosingRectangle1(r, 4, 3, opt);
```

实现结构对齐 HALCON：矩形走可分离 + 二进制倍增（宽度一次 1D 行段
操作，高度 O(log h) 次 region 级并/交）；`Region::shape=1`（由
`MakeRectangle` 设置，对应 `gen_rectangle1` 的形状标志）时走 bbox
快速路径；圆/任意 SE 逐 SE 行做 1D 行段操作，再与累计 region 求并/交
（HRLMinkowskiAdd2/Sub2 的结构）。

验证：`morphTest --selftest` 覆盖结构元栅格化、偶数矩形对齐、圆腐蚀
反射、开闭组合、空结果、裁剪与窄线回归；`compare_morph.py` 在固定 +
随机 region、8 个算子、半径 0.5–5.5、矩形 1×1–9×9、clip 开关的
全量用例上与 HALCON 逐段完全一致（详见该目录日志）。

性能（同机，`--repeat 20` 最优）：矩形形状输入 **0.5–1.0×**（µs 级，
与 HALCON 相同）；典型连通区域（圆环）圆算子 **0.6–1.9×**、矩形算子
1.2–4.4×；噪声型稠密 region 的矩形算子 1.3–2.8×；噪声 region 的圆
膨胀仍慢 4.5–24×（绝对值 0.5–2 ms vs 0.08–0.11 ms，结果一致），
其余圆算子为数十微秒级。
