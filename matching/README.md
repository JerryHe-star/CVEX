# matching —— 形状匹配的复现实现

本目录按 `reference/halcon_shape_model_decompiled.c`（HALCON 20.11 `halcon.dll` 的
Hex-Rays 反编译）复现了 `create_shape_model` / `find_shape_model` 的边缘方向匹配，
与仓库里原有的 `line2Dup.cpp`（Linemod）是**两套独立算法**。

```
shapeMatch.h / .cpp            形状匹配公开接口与实现（AVX2 + OpenMP）
nccMatch.h / .cpp              NCC 匹配（预旋转模板 + int16/AVX2 + 局部归一化）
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
- NMS footprint 用 mask 的包围盒，而不是整幅模板矩形（全 1 mask 退化为原行为）。

MFC 测试界面（`MatchTool`）：

- `Draw ROI`：在 **Src/搜索图** 上拖矩形，裁出小图作为模板；
- `Brush`：在 Dst 模板上涂刷；`Erase` 勾选时擦除，右键涂刷恢复；
- `Apply Mask`：用当前 mask 重建模型；
- `Clear`：恢复全 1 mask；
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

## 3. 与 HALCON 的差异

1. **梯度算子**：HALCON 的内部导数算子不可见。本实现用「金字塔层上直接
   Sobel 3×3 + 4 方向量化 NMS + 双阈值滞后」，并在亚像素位置重新插值
   梯度得到模型法向，是同类算子里最接近的等效实现。
2. **auto Contrast**：HALCON 的自动阈值算法不可见。本实现取
   `high = 0.35 × P90(非零梯度幅值)`、`low = high/2`。这个系数是拿 case2 的
   「部分匹配得分」对着 HALCON 标出来的（见第 5 节）。
   **补充规则**（`test_angle` 数据集上暴露）：纹理模板（瓶盖、印刷面）会用弱纹理
   填满模型，这些点的方向在实拍图暗部会翻转，把正确位姿的分数从 0.8 拖到 0.3。
   若某层 >50% 的点幅值不足该层 P99 的一半、且原始点数 ≥8000，则只保留
   `>=0.85·P99` 的强边点。圆环、case2、case0 的眼睛等模板不触发，行为不变。
3. **分数尺度**：模型方向来自亚像素位置插值的 Sobel，已比早期版本更接近
   HALCON；但在**弧线边缘**上满分仍略高（1.0000 vs HALCON 约 0.985），
   弱匹配的分数也高约 0.03。同一 `MinScore` 下判定会略宽松。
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
   （ROI > 15 万像素）跳过 ICP。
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
   - 梯度：`sobelBoth` AVX2 16 像素/轮（int16 运算），第 0 层用非临时存储
     跳过写分配（106MB 平面，省掉 RFO 的一半流量）；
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

## 5. 测试

### 5.1 合成图自检（`matchTest --selftest`）

六组「已知真值」的合成图（圆 / 矩形 / 十字 × 不同尺寸与旋转），加上极性、
对比度不变性、序列化往返三项，共 31 项断言。当前结果：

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
粗层全角度扫分数图，细层只对候选做 3×3 位置 + ±1 角度；局部窗口均值/方差
归一化；子像素用 3×3×3 分数曲面。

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

| 用例 | 本实现（2026-10-25 优化后） | 本实现+搜索缓存 | HALCON | 相对 HALCON |
|---|---|---|---|---|
| case2 60° | **1.3ms** | **0.7ms** | 3.3ms | 2.5× / 4.7× |
| case2 360° | **1.4ms** | **0.9ms** | 6.3ms | 4.5× / 7.0× |
| 螺母 360° | **1.5ms** | — | 5.3ms | 3.5× |
| 齿轮 360° | **1.8ms** | — | 6.7ms | 3.7× |

建模（learn）：case2 60°/360°、螺母、齿轮约 **14 / 35–45 / 16 / 27ms**
（HALCON 29.8 / 148.5 / 52.0 / 77.1ms）。HALCON 的 find 数字随机型/系统负载有
10–30% 波动，上表是同一轮对照的代表值；结论是各用例均已快于 HALCON 2.5–4.5×。

2026-10-25 的优化（对应用户“按 HALCON 优化”）：

- **粗层也走 int16**：模板面积 ≤240 且乘加量 ≤20M 时，粗层用 8 个输出位置并行
  的 int16 相关 + int32 累加，直接算分数并做 3×3 极大；更大的粗层模板退回
  OpenCV 浮点 `matchTemplate`。case2 360° 的顶层从约 1.1–1.3ms 降到 0.5ms。
- **非顶层释放 float 模板**：只保留 int16 系数，case2 360° 模型从约 **50MB
  降到 17MB**，与 HALCON 的 int16-only 存储一致。
- **细化复用局部和**：3×3 位置的 ΣI/ΣI² 只扫描一次，3 个角度共用；
  case2 360° 的 refine 从约 0.8ms 降到 0.5ms。
- 结果与优化前一致（golden 22/22），只是更快、更省内存。

已落地的工程化手段：
1. **预生成旋转模板**：查找时不旋转搜索图，和 HALCON 同构；训练期用
   `cv::parallel_for_` 并行生成 pattern。
2. **int16 系数 + AVX2 `_mm256_madd_epi16`**：每个 pattern 按 `max|T|→32767`
   量化，16 lane 整数点积；累加走 int64/分段 int32，量化误差 <1e-4。
   粗层在模板面积 ≤240 且工作量 ≤40M 时也走 int16 全图相关（8 输出并行），
   更大的粗层模板才退回 OpenCV 浮点 `matchTemplate`。
3. **局部和不再建整幅积分图**：细化/子像素的 `ΣI / ΣI²` 在 patch 内联扫描里
   用 AVX2 算（`madd(iv,1)` / `madd(iv,iv)`）；不需要早停的窗口（子像素、首个
   窗口）把求和与点积合并成一次扫描。只有最小的顶层建一张小积分图给全图
   `mean/1σ` 用。细化时 3×3 位置的 `ΣI/ΣI²` 只算一次、3 个角度共用。
4. **融合分数图 + 局部极大**：顶层不再物化每角度的整幅 float 分数图，
   滚动三行缓冲里完成 `(corr-mean·ΣT)·invStd`、极性、阈值和 3×3 极大（AVX2）；
   int16 粗层路径把相关、缩放、阈值、极大融合在同一遍。
5. **点积早停**：用剩余系数能量的 Cauchy-Schwarz 上界逐行剪枝；前缀相关
   同时做中心化（`dot/K - mean·Σprefix f`），保证上界严格。细化阶段多数
   非最优窗口在扫几行后就被剪掉。
6. **OpenMP 并行**：顶层按角度 pattern、细化与子像素按候选并行；int16 粗层
   不需要顶层 `convertTo`，避免每层浮点转换和积分图的 12B/px 写入。
7. **候选去重 + 分数余量过滤 + 每位置角度名额**：360° 下避免对称件真角度
   被挤掉，同时把细化候选从上百个压到几十个。
8. **细化 3×3 位置**（不是 5×5）+ 层内 ±1 角度：位姿量化误差 ±1，3×3 足够。
9. **`NccSearchCache`**：同一帧上多次 find 时复用灰度金字塔与顶层浮点图，
   `prepare` 只做一次，后续每次 find 0.7–0.9ms。
10. **紧凑模型**：非顶层 pattern 释放 float 模板，只留 int16 系数；case2
    360° 模型约 17MB（旧版约 50MB），缓存密度更高。

与 HALCON 的差异：
- 不做每视角训练期自标定（`+200/+208/+216`）——那是精度项，不是速度项；
- 不做 OpenCL；
- 单个模型的预旋转模板有 **1GB 上限保护**（NCC 面向小模板；大模板请减小
  角度范围或改用形状匹配）。

### 5.8 与 HALCON 的速度 / 精度总表

同机、同参数中位数；`matchTest` 的 find 含 BGR→GRAY，HALCON 的 find 不含
（灰度输入时差距很小）。机器负载会让绝对值有 20–50% 波动，HALCON 数字取
§5.7 同一轮对照。

| 用例 | My 实现（2026-10-25 优化后） | HALCON 20.11 | 相对速度 |
|---|---|---|---|
| nccMatch case2 60° | 1.3ms | 3.3ms | **快 2.5×** |
| nccMatch case2 360° | 1.4ms | 6.3ms | **快 4.5×** |
| nccMatch 螺母 360° | 1.5ms | 5.3ms | **快 3.5×** |
| nccMatch 齿轮 360° | 1.8ms | 6.7ms | **快 3.7×** |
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
| shapeMatch | ~20ms | ~24–26ms |
| nccMatch | ~3.4ms | ~6.8–7.2ms |

同参数 HALCON 20.11（`NumMatches=200`、`MaxOverlap=0.5`、
`SubPixel=interpolation`、shape `Greediness=0.9`）在同一张图上：

| 算法 | 360° find |
|---|---|
| HALCON shape | ~9.5ms |
| HALCON NCC | ~8.9ms |

结论：这张图上 **nccMatch 略快于 HALCON NCC**；**shapeMatch 约慢 2.5×**。
shapeMatch 的内部计时显示主要差在搜索图金字塔/梯度（padding + Sobel，
约 13–15ms）和顶层（约 4ms），不是细化/亚像素。旧 NCC / Linemod 未改、
也未参与本次优化。

带非矩形 mask 时（椭圆 mask，NCC 严格 masked）：nccMatch 360° 约 12–13ms；
shapeMatch 360° 约 18–19ms。

### 5.9 回归

`matching` 只新增文件，不改动 `line2Dup.cpp` / `shape_model.cpp` 的行为；
原有 `shape_model_demo`、`ncc_model_demo`、`shape_based_matching_test` 不受影响。
