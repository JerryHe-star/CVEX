# halcon_shape —— HALCON 形状匹配的复现实现

本目录按 `reference/halcon_shape_model_decompiled.c`（HALCON 20.11 `halcon.dll` 的
Hex-Rays 反编译）复现了 `create_shape_model` / `find_shape_model` 的边缘方向匹配，
与仓库里原有的 `line2Dup.cpp`（Linemod）是**两套独立算法**。

```
halcon_shape.h                    公开接口
halcon_shape.cpp                  实现（~2100 行，AVX2 + OpenMP）
halcon_shape_test.cpp             自检 + 与真实 HALCON 的对照工具
HALCON_GAP_AND_SPEEDUP.md         与反编译的逐项对比、速度差距归因、提速清单、
                                  scaled/aniso 的反编译结论（后续实现用）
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
| 相似度计算 | `:9307` `IPMatchShapeSimilarity` | `scoreRow8()`（AVX2 8 lane）/ `scoreViewScalar()`（预旋转视图） |
| 候选/早停 | `:9307` 内核 a10 | 顶层分数图局部极大 + 8 点严格上界早停 + 跨角度 NMS |
| 子像素几何 | `:12997-13170` `IPAngle_ll` / `IPAbstand_pl` / `IPAbstand_pp` / `IPProjection_pl` | 3×3×3 分数曲面 LSQ（`fitQuadratic`）+ Top-K 局部点到线 ICP（`refinePose`） |
| 结果重叠抑制 | `IPRemoveOverlappingMatches` | 旋转矩形交集 / min(面积)，与 MaxOverlap 比较 |
| 结果结构 136 字节/条 | `:12539` `HQSort(..., 136LL, ...)` | `Match` |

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
5. **亚像素**：第一级 3×3×3 分数曲面 LSQ，第二级对 Top-K 候选做局部
   点到线 ICP；后者是实拍件位置/角度精度（case2 主匹配 0.009px）的关键。
   大模板（ROI > 15 万像素）跳过 ICP：单候选要提 60 万像素的 ROI 边缘、实测
   4ms，而位姿只改善 0.05–0.2px。
6. **不做** scaled / aniso shape model 和 deformation。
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
#include "halcon_shape/halcon_shape.h"

match::halcon::CreateParams cp;
cp.angleStart  = match::deg2rad(-180);
cp.angleExtent = match::deg2rad(360);
cp.metric      = "use_polarity";

match::halcon::ShapeModel model = match::halcon::CreateShapeModel(templ, cp);

auto res = match::halcon::FindShapeModel(scene, model,
                                         match::deg2rad(-30), match::deg2rad(60),
                                         /*MinScore*/ 0.5, /*NumMatches*/ 5);
for (const auto& m : res)
    printf("Row=%.3f Col=%.3f Angle=%.3f deg Score=%.4f\n",
           m.row, m.col, match::rad2deg(m.angle), m.score);
```

命令行（与 `match_cli` 同一套参数）：

```bash
halcon_shape_test <模板图> <搜索图> --angle-start -30 --angle-extent 60 --min-score 0.5
halcon_shape_test --selftest          # 合成图自检，不需要外部图片
halcon_shape_test ... --repeat 5      # 同一进程内跑 5 次并逐次打印耗时（看热态性能）
match_cli <模板图> <搜索图> --algo halcon
```

## 5. 测试

### 5.1 合成图自检（`halcon_shape_test --selftest`）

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
halcon_shape_test "test/Test Images/Dst10.jpg" "test/Test Images/Src10.bmp" \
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
> 剩余 3 个 Hough 圆多为背景大圆/边缘假圆（最近的也差 16px 以上）。
>
> MFC 测试界面 `MatchTool` 的算法下拉框里选 `HALCON Shape`，
> `NumMatches` 填 200 即可一次列出全部小圆；右侧 Shape 参数对
> Linemod / HALCON 两种形状匹配都生效。

### 5.4 `test/test_angle`（550px 瓶盖模板 + 9 张实拍图，360° 搜索）

```bash
halcon_shape_test test/test_angle/model1.png test/test_angle/cap_illumination_01.png \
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

### 5.5 回归

`halcon_shape` 只新增文件，不改动 `line2Dup.cpp` / `shape_model.cpp` 的行为；
原有 `shape_model_demo`、`ncc_model_demo`、`shape_based_matching_test` 不受影响。
