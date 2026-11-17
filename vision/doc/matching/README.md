> **本目录的位置**：`vision/doc/matching/`。
> 这里的文件是仓库根目录 `matching/` 下同名文档的副本（2026-11-17 整理，
> 原目录未改动）；源码在 `vision/src/matching/`、对照程序在
> `vision/tests/matching/`，文内源码链接已改成 `../../src/matching/...` 前缀。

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
HALCON_VS_OURS.md                  HALCON 与我们逐阶段的详细对照（实现机制、
                                  参数语义、已验证一致项与剩余差异）
SHAPEMATCH_ALGORITHM.md            shapeMatch 当前算法的完整说明（建模、查找、
                                  细化、亚像素、NMS 的策略与公式）
FINDSHAPEMODEL_ALGORITHM.md        find_shape_model 的逐阶段流程（顶层扫描、
                                  候选 NMS、BCC40 细化、两级亚像素、最终 NMS）
NCCMATCH_ALGORITHM.md              nccMatch（HALCON NCC）当前算法的完整说明
                                  （建模、金字塔/角度表、粗搜、细化、子像素、NMS）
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
| 搜索图金字塔 | `:7986` `IPCreateSearchPyramid` | `buildPyramid()`（HALCON 2×2 均值，floor 尺寸）+ `sobelBoth()`（AVX2 16 像素/轮 + NT store + OpenMP） |
| 相似度计算 | `:9307` `IPMatchShapeSimilarity` | 顶层/细化共用 `scoreRow8()`（AVX2 float 8 lane）+ `scoreViewScalar()` |
| 候选/早停 | `:9307` 内核 a10 | 顶层分数图局部极大 + 8 点严格上界早停 + 跨角度 NMS；逐层阈值已对齐 HALCON（`MinScore·(0.9+0.1·G)^l`），对照见 [HALCON_CANDIDATES_NMS.md](HALCON_CANDIDATES_NMS.md) |
| 子像素几何 | `:12997-13170` `IPAngle_ll` / `IPAbstand_pl` / `IPAbstand_pp` / `IPProjection_pl` | 两级：① 分数曲面 LSQ（`fitQuadraticND`）；② 边缘搜索 + 稳健刚体 LSQ（`stage2Refine`，2026-11-10，仅未缩放模型） |
| 结果重叠抑制 | `IPRemoveOverlappingMatches` | 旋转矩形交集 / min(面积)，与 MaxOverlap 比较；HALCON 为条件执行，见 [HALCON_CANDIDATES_NMS.md](HALCON_CANDIDATES_NMS.md) |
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

> **阅读提示（2026-11-07）**：§2.2–§2.4 保留的是 2026-11-06 的实现记录
> （双线性视图权重、第二级点到线 ICP）。这些在 2026-11-07 的 HALCON 语义
> 清理中已全部删除；当前实现见 §4.2 的「HALCON 语义默认值」以及
> `HALCON_VS_OURS.md`。数学定义（下式）仍然有效。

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
   [shapeMatch.cpp:5033-5158](shapeMatch.cpp#L5033-L5158)

2. **跨角度/尺度候选 NMS**
   所有视角的候选按分数降序排序，用 2px 网格查周围 3×3 格；位置差 ≤1.5px、
   角度索引差 ≤`1.5×strideAng`、尺度差 ≤`1.5×该层步长` 的候选只留高分者。
   之后用 `pickByPosition()` 按 4px 空间格轮转发名额：每个位置先拿最高分假设，
   再拿第二高，避免宽角度时少数目标吃光候选。
   [shapeMatch.cpp:5179-5233](shapeMatch.cpp#L5179-L5233)

3. **每层细化后的 NMS**
   每往下一层，重新产生候选并去重：位置差 ≤2px、角度差 ≤`1.5×该层角度步长`、
   尺度差 ≤`1.5×该层尺度步长`；再按 4px 网格轮转截断。
   [shapeMatch.cpp:5398-5431](shapeMatch.cpp#L5398-L5431)

4. **最终结果 NMS**
   用旋转矩形计算交集面积 / 较小矩形面积；超过 `MaxOverlap` 时抑制低分候选，
   最后按 `NumMatches` 截断。
   [shapeMatch.cpp:5700-5733](shapeMatch.cpp#L5700-L5733)

建模侧另有一套“4 方向量化 NMS + 双阈值滞后 + MinContrast 过滤”，
负责把边缘带压成一条脊线，属于模型点提取，不是搜索候选 NMS。
[shapeMatch.cpp:610-714](shapeMatch.cpp#L610-L714)

HALCON 的候选管理不是这四步：顶层由 SIMD 核把过阈值点追加到
`HMatchInfoList`（136B/条），之后是**细化级联**——每层只把
`best > s_l = MinScore·(0.9+0.1·Greediness)^l` 的候选写入表，逐层
收敛到最细层，再用空间哈希去重；结果 NMS 还是**条件执行**的。
本实现的逐层阈值已按此对齐（2026-11-08）。**NumMatches 逐层配额**
（块超过 N 时按第 N 名 × 0.8/0.9 截断）与**最终层空间桶 3×3 邻域
合并**也已复刻（2026-11-08 起默认；`SBM_HALCON_QUOTA=0` 回退；
221 A/B：extra 316→194、precision 52.55%→64.21%）。详见
[HALCON_CANDIDATES_NMS.md](HALCON_CANDIDATES_NMS.md)。

### 2.2 `makeView`：旋转模型点，不旋转搜索图

查找时搜索图始终不旋转。`makeView` 对每个模型点先按 `(scaleR, scaleC)` 缩放，
再按角度旋转，得到相对候选中心的偏移：

```
offsetR = -sin(a)·col·scaleC + cos(a)·row·scaleR
offsetC =  cos(a)·col·scaleC + sin(a)·row·scaleR
```

法向按 `A^{-T}`（`A = R·S`）变换并重新单位化。连续偏移被拆成整数偏移
`iR/iC` + 双线性权重 `w00..w11`，见
[shapeMatch.cpp:1633-1688](../../src/matching/shapeMatch.cpp#L1633-L1688)。

顶层还有 `makeViewI16`：偏移四舍五入成整数，法向量化到 Q9（±512），
打分用整数 `madd`，不做双线性；它只用于选候选，最终分数仍走 float 路径。
[shapeMatch.cpp:1720-1769](../../src/matching/shapeMatch.cpp#L1720-L1769)

`ensureViews()` 按需生成并缓存当前层、当前角度/尺度组合的视图，
所以搜索图只需建一次金字塔和梯度，所有角度共用同一份梯度平面。
[shapeMatch.cpp:3050-3087](../../src/matching/shapeMatch.cpp#L3050-L3087)

### 2.3 “第 0 层 + 亚像素”的两级

代码中的“第 0 层 + 亚像素”是最后一大阶段：先回到最低可用层
（普通模型是 level 0，做 `lowestLevel` 自适应后是 `lowest0`）重新打全分数，
再做两级亚像素。

**第一级：分数曲面拟合**

对候选取 3×3 位置 × 角度 ±1 档 × 行/列尺度 ±1 档：普通模型 27 个分数，
scaled 81 个，aniso 243 个。拟合二次曲面，解出
`Δrow/Δcol/Δangle/Δscale`；矩阵奇异或偏移过大时退回逐轴三点抛物线。
**LSQ 只更新位姿；输出分数保留该层离散候选分数**（HALCON 记录 +56 不随
LSQ 改变，2026-11-08 探针验证）。
[shapeMatch.cpp:3540-3710](../../src/matching/shapeMatch.cpp#L3540-L3710)

**第二级：HALCON 轮廓点→图像边缘的稳健 LSQ（2026-11-10/11 已复刻）**

[stage2Refine](../../src/matching/shapeMatch.cpp#L4700) 在
最低层→原图坐标转换后、候选合并前对每个候选执行**一次**（HALCON 每候选
也只做一轮）。未知量个数按模型范围选择（与 `sub_1823C2820` 分支一致）：

1. 用候选位姿变换 level 0 的模型点与法向
   （`row = t_row − 0.5 + cosθ·sr·(x+0.5) − sinθ·sc·(y+0.5)`，
   法向 `normalize(R·diag(1/sr,1/sc)·n)`）；
2. 按法向的 4 类方向表做 ±1 局部极大；失败时先在 ±法向、再在另外 4 个
   方向做 3 点窗搜索，取 `(edge−model)·n` 最小者；Sobel 二阶差分做
   亚像素修正（`|Δrow|,|Δcol| ≤ 0.8`）；
3. `|r| ≤ 2.965204430954·median(|r|)` 稳健剔除（HSUBCSelect 取第 n/2 个）；
   **所有分支都用“图像法向”残差** `(E−P)·n_img` 选点；
4. 解正规方程并更新位姿：
   - 3 元（角度可变、尺度不变）：含二阶项，`h=−δ`，
     `pose += (−(cos h·d0−sin h·d1), −(sin h·d0+cos h·d1), −δ)`；
   - 4 元（统一尺度）：`[row,col,scale,angle]`，
     `φ=−atan2(x3,1+x2)`、`S=√((1+x2)²+x3²)`、`k=1/S−1`，平移旋转后
     除以 S，`scaleRow/scaleCol += k`；
   - 5 元（aniso）：模型系 `q=S⁻¹R⁻¹(E+0.5−T)`、`r=n·(q−u)`，解直接
     加到 `(row,col,angle,sr,sc)`；
   - 2 元（角度/尺度都固定）：`pose += −x`。

**入口早停**：候选位姿恰好等于模型角度/尺度/aniso 范围的端点时不执行
第二级（HALCON 23302-23305；case2 scaled 的 30.769° 候选因此不移动）。
限幅：平移 ≤3px、角度 ≤3·angleStep、尺度 ≤3·scaleStep、aniso ≤3·anisoStep。

阈值 = 模型 MinContrast；梯度用 `Sobel>>2`，幅值 `floor(sqrt(gx²+gy²))`。
同一输入点集时逐点边缘与 HALCON 位精确（max 1e-6）；4/5 元的 M、rhs、
解与 HALCON 逐值一致（GAP 第三十七轮）。case2 的 scaled/aniso 六个场景
与 HALCON 位置差 ≤0.03px、角度差 ≤0.04°。固定角度下的 3 元尺度与固定列
的 aniso 4 元分支尚未复刻，遇到时保持第一阶段结果。

旧的 `refinePose`（点到线 ICP）代码保留但查找主流程不调用，仅作历史参考。

### 2.4 亚像素耗时：与 HALCON 的差别和优化方向

旧基准（同机，具体数字随图像/候选数变化）：

| 项 | HALCON | 本实现 |
|---|---|---|
| 第一级 | 27/81/243 个分数 + 二次曲面 LSQ | 相同思路（LSQ 位姿 + 离散分数） |
| 第二级 | 轮廓点→边缘 + 稳健 LSQ（2/3/4/5 元） | 已复刻（`stage2Refine`） |
| 实测 | ~6.4ms / ~150 候选 | 随候选数变化，见 §2.5 的 221 计时 |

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
2. **搜索梯度方向不同**：HALCON 内部导数滤波器 + int32 梯度 + 2×2 均值金字塔；
   我们已对齐为相同的 2×2 均值金字塔 + Sobel 3×3（2026-11-07），剩余差异在
   粗层模型点中心映射与亚像素重采样。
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
   **上面的稳定平台扫描已完整移植，2026-11-07 清理后是唯一实现**；旧的
   `0.35×P90` 与 Otsu 分支已删除。25 模板表与
   `determine_shape_model_params` **25/25 完全一致**（无损 23/23 +
   JPEG 2/2）。221 套件在“HALCON 语义清理”后的默认值：recall 64.71%
   （旧基线 58.46%）、mean angle 2.20→0.80°、0 error。
   旧的“弱纹理只留 0.85×P99 强边”启发式也已删除（HALCON 没有这一步）。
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
   `s·n-(n-k)(2-g)`（几乎不剪枝、细层慢 2–4 倍）已删除。
5. **亚像素 / SubPixel 模式**：完整支持 HALCON 的字符串组合。
   - `none` / `false`：只用离散网格位姿；
   - `interpolation` / `true`：3×3×3 分数曲面二次拟合（位置/角度/尺度）；
   - `least_squares`：分数曲面 + HALCON 第二级（`stage2Refine`：边缘搜索 +
     稳健刚体 LSQ），2026-11-10 起落地；仅未缩放/非 aniso 模型启用第二级；
   - `least_squares_high` / `least_squares_very_high` / `least_squares_<N>`：
     当前与 `least_squares` 等价（HALCON 高精度档在第一级的差异未复刻）；
     第二级无论档位都只做一轮（反编译里每个候选只调用一次 0x23C2820）。
   - `max_deformation <D>`（D=0..32）：保留字符串解析；HALCON 的形变分支
     （Huber 权 + 沿法向 ±D 取最好方向）未复刻，当前按 D=0 处理。
     例：`"least_squares,max_deformation 2"`。
   第一级 3×3×3 分数曲面是所有 least-squares 模式的基础。两级流程与耗时
   分析见 §2.3、§2.4。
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
   - Dst10/Src10（3648²，14 角度，200 候选）：find ≈ 30–35ms（8 位灰度图直读，
     不再有 BGR→GRAY），进程端到端 ≈ 180–195ms。
   - 同参数真实 HALCON 20.11：`find` ≈ **26–29ms**、端到端 ≈ 200–215ms。
     算法内还差 ~1.45 倍，差距归因与提速清单见 `HALCON_GAP_AND_SPEEDUP.md`。
   - Dst10/Src10 0–360° + 200 候选：find 61.9ms，同参数 HALCON 63.6ms。
   - 1105 电池托盘（4096×3000）：bigModel1 35.5ms（HALCON 57.9）、
     bigModel4 62.1ms（HALCON 159.0）。
   - 同上但 Tolerance=0（单角度，MFC 默认）：find ≈ 40ms。
   - case2（532×1445，40 角度）：find ≈ 7–9ms。
   - test_angle（550px 模板，0–360°）：find ≈ 16–22ms（优化前 250–306ms）。

   14 角度 / 200 候选时的典型分解（2026-11-08 速度第二轮后）：
   `pyr 6.9 · grad 13.8 · top 10.6 · 跨角度 NMS 1.3 · refine 2.8 · sub 3.4 · 结果 NMS 0.8` ms。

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
> case2 用 stride 1 也能回到 0° 0.9991。2026-11-07 按 HALCON 语义清理后，
> 面积规则已是**默认**（不再有开关），代价计入 221 重新基线。

代码：[shapeMatch.cpp:894-992](../../src/matching/shapeMatch.cpp#L894-L992)、
[shapeMatch.cpp:1290-1425](../../src/matching/shapeMatch.cpp#L1290-L1425)。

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
| 第二级 ICP | 6.9ms | 5.2ms | 有（当时误记为无；2026-11-10 已复刻，见 §2.3） |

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

#### HALCON 语义默认值（2026-11-07 清理）

按“HALCON 语义优先”清理后，以下行为是**唯一实现**（对应的 A/B 环境变量
已删除），不再有运行时算法开关：

- **auto Contrast**：`sub_1823EDC80` 复刻（候选生成 + 稳定性扫描 +
  高/低阈值细化 + 直方图回退）。`contrast_audit.py` 的 25 个模板
  low/high/min_contrast **25/25 逐值一致**（2026-11-11；须用
  `--min-contrast auto` 与 determine_shape_model_params 同口径。
  旧脚本用字面 0，会把 MinContrast 口径差误记成 Dst9/Dst11/asym 的
  low 平台差异，见 GAP 第四十轮）。
  **空候选兜底**（2026-11-11 探针）：F 曲线与直方图两次候选生成都为空
  时，HALCON 用区域**梯度幅值**的标准差 σ（`HRLU2Grey` 的第二个输出）
  取 `candidate=(int)(1.6σ+1)`，然后跳过低阈值细化；此前误用灰度均值
  （M12 U.png 得到 372 而不是 66，见 GAP 第三十八轮）。
  **数值语义**（2026-11-10 探针）：单值 `v` 是 `lo=hi=v`（不是 `low=v/2`），
  `[low,high]` 分别使用，第三项是 `min_size`；数值 0 是**字面零阈值**，
  只有 `'auto'` 才走估计。库内用 `CreateParams::contrastAuto` 区分；
  matchTest 的 `--contrast 0` 是字面 0，`--contrast auto` 才是 auto。
  bigModel2 的 auto 阈值/点数与 HALCON 完全相同（52/102/min_size 10、
  L0=609）；26→946（HALCON 952）、52→643（644）、[30,60,20]→609（609）。
- **彩色→灰度**：`Rgb1ToGray` 精确整数公式
  `(9797*R + 19234*G + 3735*B + 0x4000) >> 15`（44 张彩图 / 2358 万像素
  与 HALCON 0 差异）。
- **梯度刻度**：与 `IPB3I2SobelXYOffs(..., 2, ...)` 一致，整数 `>>2`
  （1/4 归一化）。`Contrast`/`MinContrast` 因此直接是 HALCON 的灰度刻度。
- **auto MinContrast**：`IPEstimateNoise` 复刻（`CIPNoise.c` 的
  sub_1811119E0 / sub_1811102A0）：灰度直方图选带 → 3×3 腐蚀 → 区域 R；
  首选 mode 0（`foerstner`：|∇|² 阈值不动点
  `τ ← 2.39221119·mean(|∇|² | |∇|²≤τ)`，σ=0.5·√τ），σ0==0 或 mode 0
  失败时退回 mode 1（R 上的 Immerkær）；最后
  `round(2.5·max(σ,1))` 并钳到 contrastLow。25 个模板的 `min_contrast`
  与 `determine_shape_model_params` **25/25 完全一致**；与
  `estimate_noise('foerstner'/'immerkaer')` 逐值误差 <1e-4（alpha 图按
  create 的 bbox 语义）。**参数语义**：`minContrast < 0` 才是 auto，
  `>= 0` 是字面值（0 就是 0），与 HALCON 的数值参数一致。
- **auto AngleStep / ScaleStep / AnisoStep**：**逐层独立**计算
  `angle_l=acos(1-2/R_l²)`（数组无 π/16 上限）、`scale_l=2/R_l`、
  `aniso_l=√2/Rrow_l/√2/Rcol_l`；R_l 取**该层区域像素**到取整层中心的
  最大距离（行/列方向各自取最大偏移），与 HALCON 的 `radiusPerLevel`
  逐位一致。角度上层模型网格暂按 2× 递推（find 侧粗层限制，见 GAP
  第四十八轮）；scale/aniso 离散直接用逐层值。
- **auto 步长 0.85 自检（角度轴，2026-11-13）**：`sub_1823E7D60` 在每层
  ±半步位姿把模板层图做仿射变换（R(δ) 绕取整原点、双线性）。HALCON 的
  视图记录域是 `erode(V,3×3)∩R_t`（V=变换写出区域，R_t=该层 pyramid
  region 的变换），分数=记录单位梯度与中心平面（仅在 `erode(V,3)∩R_t`
  内有效）的带符号 cos 均值、分母=全部记录数。本实现的**角度轴**用细化
  区域位图近似（0/255 → 仿射 → 阈值 128），任一层任一方向 <0.85 就把
  auto 角度步长数组**所有层** ×0.5。27 个普通模型（25 模板 + U.png +
  1113“7”）的减半决策 **27/27 与 HALCON 一致**，减半后的 step0 与
  `angleStepOut[0]` 逐位相同（U 0.036353625、1113 0.033870749）。
  scale/aniso 轴（已默认启用）：第五十轮闭环仿射插值核（n=1 双线性、
  n>1 为 n×n 子样本抗混叠，每子样本取整后 `(Σ+N/2)/N`）。第五十一/
  五十二轮闭环区域语义：V=变换后的图像矩形，R_t=变换后的 pyramid
  region（图像域，PNG alpha 即 domain），阈值域=`erode(V,3)∩R_t`，
  Sobel 域=`erode(V,3)∩dilate(R_t,2r+1)`；norm 只在 Sobel 域内计算
  （域外为 0）。评分平面有效域=`erode(V_center,3)`（图像内缩 1）。
  第五十三轮逐行复刻 auto min_size（`sub_1823F3A25` 的 3% 面积分位 +
  去重回退；cap 7→4、pcb 18、model2 4、wafer_mirror 130 全对）。
  逐视图分数：test_scaled/model1 L3 **0.4938/0.6770** vs
  0.493704/0.676945，cap L4 四值与 HALCON 数组逐位相同；25 模板决策
  审计 **scaled 25/25、aniso 25/25**（角度 27/27），221 套件启用前后
  逐案 0 变化（见 GAP 第五十三轮）。
- **auto NumLevels**：逐行复刻 `IPEstimateShapeModelLevels`（0x23F3C80）：
  1. `s = min(scaleMin, anisoMin)`；图像按原始 sRow/sCol 缩放
     （`IPImageTransform`），对比度/min_size 用等效尺度调整：
     `s>1` → Contrast/s 且等效尺度 1；`0.6<s<0.7` → 等效尺度线性映射；
     `0.7≤s≤1` → 等效尺度 1（图像仍缩放）；`s≤0.6` 保持。
  2. `IPThresholdToRL`（0x23E6500）逐层：low NMS → 细化 →
     段面积 `>= (min_size>>L)` 且含 high 像素的 8 连通段保留；
     最外一圈 `HRLClipp(1,1,H-2,W-2)`；任一层面积 `<4` 截断。
  3. 第 L 层区域用**像素中心** `r·2^L+2^(L-1)` 单像素放大回 L0，
     `HRLDistanceTransform(...,3,0)`（int4 chamfer-3-4，公开
     `distance_transform('chamfer-3-4')` 可逐值复现），在 L0 区域全部
     像素上采样；`S/(C·sqrt(π·Ra·Rb)) > 0.1` 返回 L。
  实测层数 8/8 与 HALCON 一致：合成十字 5、cap 6、cap@0.8 5、
  bigModel2 6、wire 4、case2 4、brake 5、brake@0.3 3。
- **min_size**：HALCON `Contrast` 元组第三项；`sub_1823F3820` 的自动规则
  是对 L0 细化区域做 8 连通分段、按面积升序累计，取累计面积首次 `>=3%`
  的段，`min_size = 前一段面积+1`（下限 4；落在最小段时取 4）。
  模型点提取按 `min_size>>level` 过滤；bigModel2 各层点数因此
  **609/304/151/75/36/16**，与 HALCON **逐层完全相同**。
- **模型点提取**：原始图梯度（无预平滑）→ low 阈值 NMS → `IPThinning`
  （regionMorphology 复刻）→ high→low 滞后 → min_size 段过滤 →
  注意阈值先按 `sub_1823D7100` 入口钳位（低阈值 0 按 1、high≥low；
  反编译 IPMatchShape.c:31547，探针 wire 实测 NMS 675px→细化 654px），
  auto 参数估计链（F 曲线/自检视图）仍按未钳位的 0 语义；
  **`gen_contours_skeleton_xld` 链生成 + 每链采样** → `IPGradientSubpixel`
  亚像素（原始 Sobel 法向）。链生成按公开算子语义复刻：先做两步预处理
  （`sub_182CE93E0`/`sub_182CE8EC0`）——填补“上下左右四邻域全为前景”的
  孔洞、按行优先顺序删除 8 连通冗余像素（直角拐点/环角/2×2 块对角，判定
  逐条对照 `sub_182CE9420` 的守卫与保留条件）；再按文档的 6 个 junction
  3×3 模板（×4 旋转）标 junction。外层用线性游标扫描，找到任一未访问像素
  后先按固定优先级 N,E,S,W,NW,NE,SE,SW 预走到端点（邻域数 ≤1）或 junction
  再起轮廓（预走回到游标像素即纯闭环，末尾重复起点）；普通走法按方向评分
  （未访问 3 分、junction 2 分、环上相邻抑制、前一像素清零、并列取大索引），
  junction 起点的首步用 `sub_182CE8A30`（正交邻居 3 分/对角 2 分/值 3 得
  1 分）；走到 junction 结束；junction 的最终出现次数等于 8 邻域度数
  （合并分支用单点补）。
  每条链取下标 0,s,2s,…，`L % s ≠ 0` 时补最后一个点，梯度为 0 的点不输出；
  s 由 `Optimization` 决定（none=1；auto 按细化面积选 1/2/3/4，阈值
  1400/2100/2800；low/medium/high=2/3/4）。点表写完后按 `sub_1823ED540`
  的 LCG（seed 0、5n 次交换）随机置换：**先用 0..n-1 建下标数组并做 5n 次
  交换，再按 `out[perm[k]] = emitted[k]` 写槽位**（`sub_1823D7100` 的写表
  循环）。直接交换点数组得到的是逆置换（`out[j]=emitted[perm[j]]`），
  顺序与 HALCON 不同；修正后 U.png 的 L2/L1 与 HALCON dump 同槽 34/40、
  80/90（L0 因链序相反仍 0/192，见 GAP 第四十五轮）。
  逐点验证（oracle = `gen_contours_skeleton_xld(mask,1,'filter')`）：
  预处理后的前景点集在 16 个合成骨架上**逐像素一致**；pcb_focus L0
  114 链/3256 点、L1 103 链/1515 点与 HALCON 总点数一致，L0 的 114 条链
  **逐点顺序也完全一致**（此前 12 条方向相反）；red=2/red=4 缩减点数
  1694/934（wire 315）也完全一致；合成圆 832/211 点与置换后顺序一致。
  模型点为像素中心 +0.5 坐标；第 l 层相对该层原点
  `(centerRow+0.5)/2^l − 0.5`（`IPShapeModelExtractLevelPoints` 的
  cx/cy），修正后 U.png 的 L1/L2 点与 HALCON dump 逐点对齐
  （均值差 0.003px；曾整体偏 0.25/0.375px，导致高 MinScore 粗层漏检）。
- **搜索/位姿**：每层用 HALCON 的**模型网格**（`IPComputeLevelRanges`）：
  查询范围只映射到 `model.Min + idx*level.step` 的索引区间，不再按请求
  区间重新离散化；全圆 `n=round(2π/step)`，细化角度 ±1 仅在整圈模型时
  环形回绕；LSQ 的 angle/scale/aniso delta 用模型该层 step。
  单视图/零步长层（最粗层退化或零 extent）按 `IPComputeLevelRanges` 的
  clamp 语义：请求角度区间与模型角度范围（按 2π 平移）有交集就包含
  索引 0（2026-11-13 修复；此前窄角请求会得到空列表，如 1113 的“7”
  模板 + NumLevels=3 在 0..5° 下 0 命中）。视图偏移为
  整数（**两轴 floor**，2026-11-09 起配套模型点 +0.5；对应
  `cvtps(x-0.5)`）+ 方向（HALCON 的 16B 视图记录）；每层逐行全扫；HALCON 的 greedy
  早停公式；2 元 LSQ（无角度搜索时也做）+ 1px 采样。
  **HALCON 的 least_squares 实际有两级亚像素**（2026-11-10 探针确认）：
  ① 评分面二次曲面 LSQ（0x23D92C0，本文档复刻的部分）；
  ② 模型轮廓点到图像边缘的边缘搜索 + 稳健刚体 LSQ（0x23C2820），它才是
  最终报告位姿的来源。第②级已于 2026-11-10 复刻（`stage2Refine`，
  仅未缩放/非 aniso 模型；见 GAP 第三十五轮）。
  这样 scaled/aniso 的粗层/细化网格与 HALCON 一致；窄请求范围会落在
  模型网格的最近索引上（HALCON 语义），而不是请求端点。
- **打分核**：搜索梯度与 HALCON 同刻度（整数 Sobel >>2 存成 float，
  数值等同 HALCON 的 int32 平面）；模型点按整数偏移（**两轴 floor**）
  取单像素，
  内核只发一次 load（与 HALCON 的整数偏移记录一致，无插值）；逐点
  `(g·n)/|g|`（AVX2 用 `rsqrtps`，标量用精确 `1/sqrt`），
  `|g|² > MinContrast²` 才计入（分母仍为 n）；Metric 0 有符号、1 取 |Σ|、
  2 逐点绝对值；每 8 点用 HALCON 的 greedy 阈值剪枝。原先的 Q9 int16
  顶层近似路径（归一化梯度表 + `madd`，偏移用 lround）不是 HALCON
  行为，已删除。
- **图像金字塔**：HALCON `IPCreatePyramid` 的 2×2 均值下采样
  `(a+b+c+d+2)>>2`、尺寸 floor(w/2)×floor(h/2)（奇数行列丢弃）。
  已用 `dump_pyramid` 探针 dump HALCON 内部金字塔（模型侧与查找侧）
  逐像素比对，0 差异；`cv::pyrDown`（5×5 高斯）已移除。
- **剩余研究探针**（不影响结果）：`SBM_DEBUG`、`SBM_DUMP`、
  `SBM_DUMP_ACF`、`SBM_DUMP_THIN`、`SBM_LSQ_TRACE`；matchTest 独占
  `SBM_MODEL_POINTS_DIR`。NCC 匹配器的 4 个 `SBM_NCC_*` 属于另一套
  算法，后续单独清理。

**默认套件 221**（2026-11-08，min_size + 图像版 auto NumLevels）：
recall **64.71%**（上一轮 HALCON 网格版 63.97%，旧基线 61.03%），
matched 352，accurate 198，mean pos **1.19px**，precision 53.17%，
**0 error**；find 总耗时 **7210ms**（HALCON golden 同套件合计 6873ms；
brake bike 现在与 HALCON 一样是 3 层，单例 300–380ms vs HALCON 300–670ms）。
mean angle **1.28°**，Dst10 的 180° 对称歧义把均值拉高；剔除后 **0.18°**
（上一轮 0.20°）。
scaled 子集：case2 6 个 scaled/aniso 场景全部 ok；test_scale_rot 4/4；
cap_s090/r25 仍 0 匹配；brake bike/part 仍是弱场景（但 bike 开始有命中）。
关于视图偏移取整：HALCON 用 `cvtss2si(x−0.5)`。两轴 round 在合成尺度图
（真值 0.85）会锁到 0.90、score 0.69，selftest 失败；两轴 floor 的 221
accurate 179、mean angle 2.00°。当前保留“行 round、列 floor”
（selftest PASS），列为**待闭环项**：最终需要 dump HALCON 视图的 16B
偏移记录。
剩余差距：cap_s090 宽尺度范围下粗层位置峰偏 1–2 个粗层像素，5×5 细化
窗覆盖不到真峰；wire 的 auto Contrast low 偏差（1 vs 17）导致 auto
min_size 4 vs 5；这些是未闭环项，没有用经验窗口或候选 bin 补偿。

1105 电池托盘（360°、min-score 0.5、各取 50 个匹配，角度按模板 180°
对称折算）：bigModel1 平均 0.34°/中位 0.19°、bigModel2 0.45°/0.29°
（2026-11-08 复测；bigModel3 1.11°/1.06°、bigModel4 2.78°/1.59° 为
上一轮测量）；bigModel2 找到 50 个
（HALCON 46），bigModel1 找到 50 个（HALCON 50）。

仍保留的差异：
1. 打分累加顺序（我们按视角，HALCON 按行列位置并行）只影响浮点舍入；
   HALCON 的 AVX2 档用未精化的 `rsqrtps`，我们 AVX2 相同、标量档用
   精确 `1/sqrt`（与 HALCON 标量档一致）；
2. 亚像素阶段：第①级（27/81/243 个离散分数 + 二次曲面 LSQ）已对齐，
   输出分数都保留离散候选分数；第②级（模型轮廓→边缘搜索 + 稳健 LSQ，
   0x23C2820）2026-11-10/11 已复刻（`stage2Refine`），2/3/4/5 元
   （含缩放与 aniso）均落地，并复刻了模型范围端点的入口早停；固定角度
   下的 3 元尺度、固定列的 aniso 4 元分支尚未复刻。其 contourPoints 表
   2026-11-11 起由 `ModelLevel::contourPoints`（细化前边缘区域逐像素）
   生成，与 HALCON 121 点逐点一致，第二级亚像素用反编译的精确式
   （评分点表仍用旧拟合，因为我们的评分点集与 HALCON a15 表在部分模板
   不同，见 GAP 第三十六/三十七轮）；
3. 视图偏移取整已改两轴 floor（2026-11-09）；±1 档角/±1px 角点的
   打分仍有小幅位置耦合；
4. cap_s090/r25 的宽尺度范围丢目标；
5. wire 的 auto Contrast low 偏差（1 vs 17）使 auto min_size 4 vs 5，
   模型点 771/397/182/70 vs HALCON 777/390/172/61；
6. 平面可变形匹配（planarDeformMatch.cpp）与 NCC 不在本轮范围。

模型点已用探针 `dump_model_points` 与 HALCON 内部 out40 点表逐点核对：
bigModel2 各层 **609/304/151/75/36/16**，与 HALCON 完全相同；case2
581/283/121/42 vs 584/284/131/54；wire 见上。平移量是每层坐标原点
约定差，不是几何误差。

MatchTool 的 **Shape → Search** 组新增两个下拉框，便于直接对比：
`SubPixel`（none / interp / LSQ / LSQ hi / LSQ vhi）和
`Metric`（use / global / local）。切换 Metric 会重建 nccMatch 模型；
shapeMatch 每次 Execute 都会按新参数重建。

Shape 页的建模参数列现在是：Pyramid Level / Angle(deg) / Contrast /
**Min Contrast** / Reduction / Search Level。`Min Contrast` **负数 = 自动**
（`2.5 × 噪声 RMS`，与 HALCON `IPCheckShapeModelParams` 一致），
`>= 0` 直接作为字面值（0 就是 0，与 HALCON 的数值参数一致）。执行状态栏会显示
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

代码：[shapeMatch.cpp:2016-2022](../../src/matching/shapeMatch.cpp#L2016-L2022)、
[shapeMatch.cpp:2535-2540](../../src/matching/shapeMatch.cpp#L2535-L2540)。
细化阶段也恢复 `refTarget=minScore` 的早停
[shapeMatch.cpp:3602](../../src/matching/shapeMatch.cpp#L3602)。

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

代码：[shapeMatch.cpp:1290-1312](../../src/matching/shapeMatch.cpp#L1290-L1312)。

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
当前默认参数的基线：221 个案例、HALCON 544 个结果、匹配上 464 个
（recall 85.29%）、精确 426 个（precision 86.57%）、平均位置误差
0.23px、角度 0.41°，**wire 11 例全部 ok**、`cap_s090` 两例 OK，
find 总耗时 7407ms（HALCON 6873ms）。第五十八至六十一轮修正了 BCC40
best-first 的平手规则（无效视角不再参与“最优”比较）、去掉顶层候选上限、
细化列窗口改 ±4 对称、最终层桶合并默认关闭（大模板会误合并真实实例），
并把尺度离散改为 HALCON 的“半值向上”（cap L3 格点 0.9333、bike L2
0.4333）。已知大缺口集中在**粗层分数差 ~1e-3 级导致的近并列峰翻转**
（1105 的 0°/180° 对称峰与重复晶格、pcb_focus 的 extent-0 用例、wafer
重复 die），其余为 src_dst 的旋转对称歧义；建模侧评分点表已与 HALCON
对齐（wire L0 436/436 点 <8.2e-6px）。scale/aniso/角度三轴的自检均已逐行
复刻并默认启用（scaled 25/25、aniso 25/25、角度 27/27；插值核、V/R_t、
Sobel 域与 auto min_size 全部对齐 HALCON）。

auto 参数另有独立审计（`contrast_audit.py`，25 个模板）：

```bash
python tools/halcon_ref/contrast_audit.py --only 1105
```

结果：**25/25 模板的 low/high/min_contrast 逐值一致**（2026-11-11；
脚本已改为 `--min-contrast auto`，与 determine_shape_model_params 的
口径一致）。此前记录的“1/25 在 ±10%”是复刻完成前、且 MinContrast
用字面 0 的旧口径结果，已作废。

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
| 匹配 | **148 个环形件**（同参数 HALCON 152；精度轮后模型点更接近 HALCON，旧模型是 161） |
| 召回对照 | 旧模型（161）上与 HoughCircles 163 个中的 160 个在 4px 内 |
| 建模 | ~13ms |
| 查找 | **30–35ms**（200 候选，14 角度，8 位灰度 BMP 直读）；同参数 HALCON `find` 27.5ms |
| 端到端 | 195–205ms（含 13MB BMP + JPG 读入）；同参数 HALCON 200–215ms |

> 环形件是旋转对称的，角度输出没有物理意义；位置与 HALCON 在同一量级。

**0–360° + 200 候选（auto 步长，灰度输入）**：顶层 int16 路径启用，
算法内 `[time] total` 约 **62ms**，MFC 界面状态栏 find 同样约 **62ms**
（灰度图不再有 BGR→GRAY）；同参数 HALCON find 约 **64ms**。界面如果误填
1° 步长（顶层角度数 76→360）会变成 ~200ms 量级，详见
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
[tools/halcon_ref/HALCON_TEST_MANUAL.md](../../../tools/halcon_ref/HALCON_TEST_MANUAL.md)。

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
   float 双线性（内部自适应，无开关）。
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
   整数粗层路径把相关、缩放、阈值、极大融合在同一遍。
5. **点积早停**：用剩余系数能量的 Cauchy-Schwarz 上界逐行剪枝；前缀相关
   同时做中心化（`dot/K - mean·Σprefix f`），保证上界严格。细化阶段多数
   非最优窗口在扫几行后就被剪掉。
6. **OpenMP 并行**：顶层按角度 pattern、细化与子像素按候选并行；整数粗层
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
    按 1 B/像素，部分 mask 只按 mask 内像素存。case2 360° 模型约 9.5MB，
    Dst6 约 617MB（HALCON 实测 ~696MB）。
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

#### 2026-11-15 候选语义对齐（运行时探针实测）

用 `_work/ncc_halcon_probe` 钩住 `find_ncc_model` 的搜索核调用点
（RVA 0x2335D52）和候选表插入点（`sub_1823984E0`，扫描 .text 里所有
E8 rel32 调用），实测确认：

- 核心参数 `a13[0] = NumMatches`（每层名单容量），`a11[0] = MinScore`
  （原样传入，不是 0.9^level 放宽后的值；放宽应发生在裁剪常量上）；
- 搜索从最粗层开始，候选先**细化到下一层**再按该层分数插入容量为
  NumMatches 的名单；名单超出容量时保留前 N 名，并删除后面低于
  0.9×（第 1 层）/0.8×（更深层）第 N 名分数的条目（可超过 N 条）；
- 位姿与分数完全相同的候选会被合并（容差 1.19e-6）；
- `create_ncc_model` 用的是 `IPCreatePyramid`（2×2 均值 + floor 尺寸），
  不是 OpenCV 的 Gaussian `pyrDown`；
- auto 角度步长 `step = 2/R`，`R = hypot(w/2, (h-1)/2)`（列半宽用 w/2、
  行半高用 (h-1)/2，反映 RL 的列包含语义）。用 `create` 返回的 step 反推
  R，case2/nut/gear/Dst5 分别 103.945/60.81/83.45/112.43，与该式逐位吻合
  （Dst6 差 0.05%）；修改后四个模板的 `angle_step` 与 HALCON 完全一致。

据此改动 `nccMatch.cpp`：金字塔换成 HALCON 的 2×2 均值；auto 角度步长
半径改为 `hypot(w/2,(h-1)/2)`；粗层阈值改为 `MinScore·0.9^top`（去掉
0.25 下限）；去掉自加的“最优 −0.35”过滤和“每位置轮转 8 个角度”的配额；
NumMatches 改为在**每层细化后**按 HALCON 的软容量规则裁剪；候选合并去重；
顶层路径改为**按每个 pattern 自己的 mask** 选择（旋转后同层不同角度的
mask 可以不同）。

结果对照（同机，HALCON 20.11，MinScore=0.5）：

| 用例 | HALCON 结果数 | 本实现 | 位姿/分数差 |
|---|---|---|---|
| case2 60° NumMatches=3 | 3 | 2 | 缺失第 3 个 0.60 弱匹配 |
| case2 360° NumMatches=3 | 2 | **2** | 0.02/0.07px，0.011° |
| 螺母 360° NumMatches=5 | 1 | **1** | 0.03/0.01px，0.0012（角度在 60° 对称平台上） |
| 齿轮 360° NumMatches=5 | 1 | **1** | 0.01/0.002px，4e-6 |
| Dst5 360° NumMatches=200 | 2 | **2** | 主匹配 0.14px；第二匹配 1.2px/0.8° |
| Dst6 360° NumMatches=5 | 5 | **5** | 0.05px，<0.01°，~0.0015 |

`matchTest --selftest` PASS；`tools/halcon_ref/compare_with_halcon.py`
20/21 组在 1px/1°/0.02 尺度内（唯一超差是螺母 1.21°，六角对称平台）。
剩余差异：case2 60° 的第 3 个弱匹配（0.60）在粗层被主目标的相邻角度
响应挤出名单——根因是粗层分数与 HALCON 仍有 ~0.01–0.05 的差距
（旋转 pattern 的重采样/相位），不是候选策略结构问题。

参考 shapeMatch 的两个实验（均未启用）：
- “pattern 域始终用旋转后的 mask”：case2 60° 立刻 3/3，但 case2 360°
  会锁到 −89.5° 的错误峰（HALCON 是 +1.19°），整圈不安全；
- “按 HALCON 加画布 + 变换区域 mask”（P=ceil(hypot(w,h))+2，双线性
  +(int)(v+0.5)）：Dst5 第二匹配位姿明显更接近 HALCON（0.14px），
  但主匹配分数掉 ~0.004、齿轮 360° 锁到 45° 的错误峰，selftest 2 项失败。
  说明 HALCON 的 pattern 生成还差相位/边界细节，需用创建侧探针 dump
  旋转 pattern 逐像素对齐后再启用。

**创建侧探针的新发现（2026-11-15，`_work/ncc_pattern_probe`）**：
在 NCC 的两条 CPU 变体（`sub_18232DF20`/`sub_182331000`）里把
`IPBImageTransform` / `IPU2ImageTransform` 的调用点都钩住后运行
`create_ncc_model`（nut 87×86，4 层，360°）：共有 **3 次**变换调用，
矩阵全是 `diag(2^l)`（`[2,0,0;0,2,0]`、`[4,…]`、`[8,…]`），源图是 43×43/
21×21/10×10、目标是 86×86/84×84/80×80——这是**各层上采样到全分辨率**，
没有观察到任何旋转矩阵。
结合反编译的 240B pattern 记录：记录里是 int16 系数基
（`+40/+48`、`+80/+88`、`+96/+104`），运行期由
`sub_182322D60` / `sub_182322E72` 合成
`out[i] = int16A[i] + k·int16B[i]`（相邻角度线性组合、整圈回绕）。
因此 NCC 的角度 pattern 不是“创建时把模板图按角度旋转后存起来”：
图像变换只用于层上采样，角度方向是**系数级合成**。我们“每角度旋转图像 +
归一化”的建模是近似，这可以解释粗层分数残差。
下一步若要继续对齐，应复刻 int16 系数基的生成（创建侧）与 k 的取法
（查找侧），而不是继续调图像旋转的插值。

**HALCON 旋转 pattern 的精确变换（2026-11-15 校准）**：从
`sub_18232B6E0`/`sub_18232CAA0` 的字节调用点（`0x232CA23`/`0x232DE48`）
dump 出每个角度 pattern 的变换图后，用 6-double 仿射矩阵按 **(row,col)**
顺序解释、双线性 `(int)(v+0.5)`、目标像素源坐标落在
`[-0.5,W-0.5]×[-0.5,H-0.5]` 才写出，可逐像素复现 HALCON 的 pattern
（nut 4 层：平均差 **0.0075**、最大 **1**、非零像素数全等）。
`SBM_NCC_HALCON_WARP=1` 已实现该变换。A/B：
- 只换 warp（仍全 1 mask）：螺母主匹配 **0.99999 / 0.013px**（HALCON 1.0），
  但 Dst5 第二匹配丢失、selftest 的整圈 wrap 两项失败；
- 再换成“变换有效域 mask”：Dst5 第二匹配 **0.27px / 0.4°**（当前最好）、
  螺母仍 0.99999，但 case2 360° 会锁到 **90°** 的并列峰
  （0.9098 vs 真角度 0.9103）。
**2026-11-16 int16 系数实验：已回退。** 一度把 `NccPattern` 改为
`CV_16S`/`K=32767`/V6；实测 HALCON Dst6 模型 **~696MB**（与 1 B/像素
一致），int16 版约 **1210MB**，而结果只有“主分数 0.9999969→1.0”的
变化，位姿与 case2/Dst5/Dst6 完全不变；exact warp+mask 的 case2 360°
仍锁 90° 并列峰。因此恢复 **int8 / V5**（Dst6 估算 617MB），V6 文件
仍可读（按 127/32767 自动转换）。剩余差异不是量化精度，而是
**pattern 域/系数合成语义**。

进一步从 `IPImageMinFormat`（RVA `0x1594560`）逐值校准出画布公式：
每个 pattern 用“该角 + 前后相邻角”3 个矩阵，画布 =
`max(IPImageMinFormat(M)) + 3`；矩阵 = 绕 `(W/2,H/2)` 旋转 + 平移 +20。
nut L0 的 111×111 / 110×111 / 112×113 / 113×114 / 115×116 /
116×117 / 117×118 全部复现。**边距随层变化**：identity 平移
L0/L1/L2/L3 = 20/11/7/5（源 87×86/43×43/21×21/10×10），固定 +20
会让粗层 pattern 大于顶层搜索图（case2 L4 直接 0 匹配），实验已回退。
“居中大画布”（`SBM_NCC_PAD_CANVAS=1`）让 Dst5 第二匹配达到
**0.27px/0.4°**（最接近 HALCON），但齿轮锁 45°、螺母/case2 主分数略降、
wrap selftest 失败 2 项——画布不是唯一差异，下一步需复刻按层边距 +
A/B 系数基 + k 插值。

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

- **nccMatch 在速度上全面领先 HALCON**（粗层/细层 int16 + 点积早停 + 候选压缩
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
平面，5–7ms）。旧 NCC / Linemod 未改、也未参与本次优化。

2026-11-07 清理后，上述性能相关的环境开关全部删除，固定为：
线程本地梯度平面复用开启（省 50–70MB 分配/触页）；粗层目标分数用
HALCON 公式 `minScore·(0.9+0.1·minScore)^(NumLevels-1)`；顶层**逐行**
全扫（HALCON 语义，不再隔行）；第 0 层梯度用非临时存储。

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
  顶层 int16 内核按“像素×视角”自适应启用（无开关）；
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
