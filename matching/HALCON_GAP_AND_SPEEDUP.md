# 与 HALCON 20.11 的算法对比、差距定位与提速路线

> 对象：本仓库 `matching/`（HALCON `find_shape_model` 复现）vs `halcon.dll` 20.11。
> 证据来源：
> - 反编译树 `D:\Repos\ThirdParty\rea\_work\halcon_decomp\final\source\hlib\matching\`
>   （`IPFinishShapeModelSub.analysis.md`、`Greediness.analysis.md`、
>   `IPMatchShapeSimilarity.analysis.md`、`IPMatchShapeWorker.analysis.md`、
>   `SubPixelLeastSquares.analysis.md`、`ScaledAnisoMatching.analysis.md`、
>   `MatchResultNMS.analysis.md`、`SIMD_vectorization_analysis.md`）；
> - 本机实测：`tools/halcon_ref`（真实 HALCON，刚加了 `TIME` 输出）vs `matchTest`。
> 标注：✅ 反编译直接证据 ｜ ⚠️ 推断/待验证。

---

## 0. 结论速览

> **阅读提示（2026-11-07）**：本文件是按时间累积的研究日志。§0–§2.9 和 §3
> 保留了 2026-10 至 11-06 的历史基准与归因，其中提到的 int16 顶层内核、
> 第二级 ICP、双线性视图等已被删除。**当前实现以 `HALCON_VS_OURS.md` 为准**；
> 本文 §6（第十六轮）之后是最新结论。

1. **骨架已经对齐**：边缘点集 + 单位梯度 + 金字塔 + 8 lane 打分 + 8 点早停 +
   5×5 位置细化 + ±1 角度 + 二次曲面亚像素 + 旋转矩形 NMS，与反编译结构一一对应。
2. **大图 360° 已反超**（Dst10/Src10，0–360°，auto，200 候选，interpolation）：
   2026-10-27 的 `sobelPadded` + 梯度缓存 + 顶层隔行后算法内 total
   **约 45ms**，HALCON **67ms**；界面状态栏约 60ms（含 UI 的灰度输入）。
   优化前我们约 60ms，HALCON 60–65ms。
   剩余差距主要来自（见 §3）：
   - 搜索侧梯度已改为 `sobelPadded`（原图直接求导 + 边缘梯度复制，不再
     `copyMakeBorder`），并按线程缓存梯度平面；仍是 float32 双平面，
     HALCON 是 int32 双平面 + RL/`vmaskmovps`、模型点 16B 整数偏移；
   - 亚像素第二级 ICP 是我们的额外成本，约 8.7ms（HALCON 只有 LSQ，6.4ms）；
   - 粗层目标分数已按反编译公式；细层仍用 `g=0` 保守早停以避免误剪，
     比 HALCON 的 `g=0.9` 多算一些（`numLevels=1` 时仍慢约 1.7×）。
3. **精度上我们并不差**：case2 主匹配 0.004px/0.003°（HALCON 基准），
   分数尺度比 HALCON 高 0.01–0.07（同一 MinScore 判定更宽松）。
4. **功能缺口**：scaled / aniso、彩色 metric、`max_deformation`、多模型复数版。
   scaled/aniso 的反编译机制与自动步长已在 §5 梳理清楚，可直接照着实现。

---

## 1. 实测基准（同一台机器，Ryzen 7 5800H，8C/16T，无 AVX-512）

### 1.1 Dst10/Src10（3648²，14 角度，MinScore 0.5，NumMatches 200）

| 配置 | HALCON find | 我们 total（内部计时） |
|---|---|---|
| 默认（3 层 + least_squares） | **26.8 / 27.6 / 25.9 ms** | **43.5 ms**（2026-11-08 速度第二轮后 39.5） |
| SubPixel=none / interpolation | 22.6 ms | 34.8 ms |
| NumMatches=1 | 23.5 ms | 35.5 ms |
| NumLevels=2（只搜 0–1 层） | 60.2 ms | 203.4 ms |
| NumLevels=1（只搜全分辨率） | 589.4 ms | 2705.5 ms |

> HALCON 的 `find` 不含图像读入与灰度化；我们的 `total` 同样不含。2026-11-08
> 之前命令行打印的 `find` 还多一笔 BGR→GRAY（8 位灰度图也被 `IMREAD_COLOR`
> 展开再转回，13MP 时 ~35ms）；现在灰度图直读，两者一致。进程端到端两者都在
> 195–215ms（读图占大头）。

### 1.2 case2（532×1445，40 角度）

| | HALCON | 我们 |
|---|---|---|
| find | 3.1–3.4 ms | 7.8–9.3 ms（其中 ICP 3.1） |

### 1.3 归因（Dst10，默认路径，我们 43.5ms）

| 阶段 | 我们 | HALCON（反推） | 差 |
|---|---|---|---|
| 金字塔 | 1.4 | ~1 | — |
| **梯度** | **18.3** | ~10（int32 双平面 + 无 padding/双线性） | **+8** |
| 顶层扫描 | 9.8 | ~8 | +2 |
| 跨角度 NMS | 0.6 | — | — |
| 细化 | 3.0 | ~2 | +1 |
| **亚像素** | **8.9（ICP 8.7）** | 6.4（纯 LSQ） | +2.5 |
| 结果 NMS | 1.5 | 5.5 | **−4（我们更快）** |

2026-11-08 速度第二轮后同一条命令的分解（`SBM_DEBUG=1`，同一台机器）：
pyr 6.9 / grad 13.8 / top 10.6 / 跨角度 NMS 1.3 / refine 2.8 / sub 3.4 /
nms2 0.8 = **39.5ms**。金字塔与梯度的数值与上表口径不同（上表是更早的
一次测量，含当时不同的 padding/路径），以日期为准。

HALCON 的 `NumMatches=1` 比 200 快 5.5ms，说明它的结果 NMS + 输出比我们贵；
我们用精确凸多边形求交，它用 `HRectangleOverlap` + AABB 预筛 + 多轮排序。

---

## 2. 逐项算法对比

### 2.1 模型表示与点提取

| 项 | HALCON（反编译） | 我们 | 影响 |
|---|---|---|---|
| NMS | 4 方向量化 `|gx|,|gy|,|gx±gy|·724/1024`，`>=` 保留 | 相同 ✅ | — |
| 亚像素 | 3×3 幅值二次拟合，沿梯度方向；`|t*|>1.5` 放弃 | 相同 ✅ | — |
| 方向过滤 | `|gx·gmag|<=0.8 && |gy·gmag|<=0.8` 只作用于 `+0x48` 全分辨率点表；`+0x40` 匹配点由细化后的 XLD 轮廓生成，循环里只排除零梯度 | 无此过滤 | 不是匹配点差异的直接原因 |
| 点缩减 | auto 由 `IPCheckShapeModelParams` 按细化轮廓区域的**面积**选档：≤1400→stride 1、≤2100→2、≤2800→3、else 4（IPMatchShape.c:36829-36848）；显式 none/low/med/high = 1/2/3/4 | 已按该规则实现并**默认启用**（L0 先 stride 1 提取、按细化像素数选档；[shapeMatch.cpp:2887-2991](shapeMatch.cpp#L2887-L2991)）：bigModel1 685→1、bigModel2 723→1、case2 608→1、印刷瓶盖 22306→4，与 `determine_shape_model_params` 完全一致 | 2026-11-07 清理后不再有 `SBM_AUTO_OPT_AREA` 开关；case2 360° 的候选预算问题由 §2.6 的“稠密模型整圈细化下限 64”解决 |
| 每层点数（54px 环） | 未知（轮廓 358 点，匹配点数未输出） | 新路径 L0≈1142（Dst5） | — |
| 层裁剪 | 任一视角点数 < 4 → 丢弃该层 | 点数 < 8 丢弃 | 极端小模板时 HALCON 更稳 |

> 反编译出处：`ShapeMatching.principles.md` §3.1、`IPFinishShapeModelSub.analysis.md` §7。

### 2.2 视角预生成与 LSQ 校正

- HALCON：训练期按 `(angle, scale, aniso)` **预生成每个视角的点集**（128B 描述符 + 点数组），
  并对每个视角做 `IPFitShapeModelLeastSquares`，把离散视角的等效 `(x,y,angle,scale,aniso)`
  求出来，查找时用 `nominal + correction`。
- 我们：查找期按请求角度**解析旋转**点集（`makeView`），不预生成、不需要校正。
- 结论：我们的位姿是连续的，**这一项不缺精度**；HALCON 的 LSQ 是用来补偿“把模板图像
  旋转/缩放后重新提边”的离散化误差的。若以后要做 scaled/aniso 且沿用解析旋转，
  同样不需要视角 LSQ —— 这是我们可以省掉的开销。

### 2.3 搜索金字塔与梯度

| 项 | HALCON | 我们 |
|---|---|---|
| 金字塔滤波 | `IPCreatePyramid`（2×2 均值，`(a+b+c+d+2)>>2`；已 dump 验证） | 同 HALCON（2×2 均值，floor 尺寸） |
| 搜索侧 NMS | **不做**（NMS 只在建模侧） | 不做 ✅ |
| 梯度存储 | **int32 × 2 平面**，行连续、stride=width；打分时 `vcvtdq2ps` 转 float | **float32 × 2 平面**（字节数相同，8B/px） |
| 归一化 | 打分内核内 `vrsqrtps`（不是查表）；MinContrast 作为幅值门限 | 逐点 `rsqrt(m2)` + `m2 > minContrast²` 判断 |
| 模型点记录 | **16B**：`int 偏移 + float dx/dy`，整数偏移、**不做双线性** | 同 HALCON：16B 视图记录（整数偏移 + float 法向），单次 load、无插值 |
| 边界 | 有效区域用 RL + `vmaskmovps`，**不扩边** | 保留 `pad`（模型半径+16）的 padded 平面，但不再 `copyMakeBorder`：原图直接求导，边缘梯度复制进 padding |
| Level 0 内存 | ~106MB（int32 ×2） | ~106MB（float ×2 padded 平面，线程缓存复用） |

> 出处：`IPSBMMetrics.dispatch.analysis.md` §5.3–5.5（`vcvtdq2ps ymm, [gx + ...]`、
> 16B 点记录、8 点/块、RL 窗口）、`ShapeMatching.principles.md` §6。
>
> 注意：HALCON **形状匹配**的梯度是 int32 + float 打分，不是 int16 madd；
> HALCON **NCC** 存的是 byte 模板值（1 B/像素），查找时
> `vpmovzxbw + vpmaddwd`（见 §8.2）。

### 2.4 打分内核

| 项 | HALCON | 我们 |
|---|---|---|
| 列并行 | AVX-512 16 列 / AVX2 8 列 / SSE 4 列，运行时按 CPU 分派 | AVX2 8 列（本机无 AVX-512） |
| 检查粒度 | 每 8 个模型点一次 | 每 8 点一次 ✅ |
| 组级早停 | 16 列掩码为 0 才停 | 8 lane 掩码为 0 才停 ✅ |
| Metric | 0 有符号、1 总分取 \|·\|、2/3 逐点 \|dot\| | kSigned / kGlobal / kLocal ✅ |
| 点积 | `dx·gx + dy·gy` 后乘 `vrsqrtps(m2)`；Metric 2/3 再取 `fabs` | `dot·rsqrt(m2)`，float 梯度 |
| 模型点访问 | 整数偏移，一次 load；8 点/128B 块 | 整数偏移，一次 load（每模型点一个 `[nx,ny]` 像素对），无插值 |

### 2.5 贪婪度/早停阈值（**关键差异**）

HALCON（`Greediness.analysis.md`，已确证）：

```
g' = min(g, 0.99999988)
e  = (1 − g'·s) / (1 − g')
threshold(k) = min( k·s , k·e + (s−1)·n )     // k = 0,8,16,…,n
```

- `k < (1−g)n`：宽容期（阈值多为负，几乎不剪枝）；
- `k ≥ (1−g)n`：要求运行平均分 ≥ s（严格）。
- 另有每模型目标分数 `s = MinScore · pow(0.9 + 0.1·y, NumLevels−1)`（y 语义未闭环，⚠️）。

我们：已按同一阈值表实现（[shapeMatch.cpp:3841](shapeMatch.cpp#L3841)），
每 8 个模型点检查一次；细化阶段固定 `greediness=0`（保守下界，避免剪掉
“粗层低、细层反超”的真候选）。旧的线性公式
`thr(k) = s·n − (n−k)·(2−g)` 已删除。

顶层每模型目标分数取 `s = MinScore·pow(0.9+0.1·MinScore, levels−1)`；
HALCON 公式里的 `y` 语义尚未完全闭环（⚠️）。

### 2.6 候选管理

| 项 | HALCON | 我们 |
|---|---|---|
| 候选表 | `HMatchInfoList`（136B/条），每层插入、按分数排序 | `std::vector<Pose>` + 排序 |
| 上限 | 未在反编译中看到显式“全局名额” | `candCap=max(800,8N)`；细化下限 `ptsL0≤600 → 600`，稠密模型 → 16（整圈 >180° 时为 64），超限按位置轮转 |
| 角度分段 | 查询范围按 2π 分成 1–3 段与模型范围求交 | 单一线性网格（我们不做环形回绕） |

> **稠密模型的角度候选预算（2026-11-05 修复）**：`ptsL0 > 600` 时细化下限
> 固定为 16，会把同一位置的多角度假设全剪掉。case2 用 HALCON 的
> `Optimization=none`（608 点）做 360° 搜索时，0° 与 270° 在粗层同分，
> 16 个名额只留下 270°，最终 0.95 的镜像峰压过真位姿。改为
> “稠密模型 + 角度范围 >180° → 64”后，真 0° 以 0.9991 排在首位，
> find 仍约 10ms（test_angle 550px 瓶盖不变慢）。0°/窄角度搜索保持 16，
> 避免 pcb_focus 这类单目标场景因多留候选而改变亚像素结果。
> 2026-11-07 清理后该分档规则是唯一实现，`SBM_REFINE_FLOOR` 已删除。

### 2.7 细化

| 项 | HALCON | 我们 |
|---|---|---|
| 位置 | 5×5（粗层坐标 ×2 ±2） | 相同 ✅ |
| 角度 | ±1 档，**按 numAngle 环形回绕** | ±1 档，越界跳过 |
| 尺度/aniso | ±1 档（scaled/aniso 时） | ±1 档（scaled/aniso）✅ |
| 打分 | 8 列 SIMD | 8 lane（5 列一次算完） ✅ |

### 2.8 亚像素

| 项 | HALCON | 我们 |
|---|---|---|
| 第一级 | ±1 网格采样（3 元 27 / 4 元 81 / 5 元 243 个分数），二次曲面正则方程，**LU 解 2/3/4/5 元** | 同网格 + `fitQuadraticND`（LDL^T），**解 2/3/4/5 元** ✅ |
| 兜底 | `|Δ|>0.501` 或矩阵奇异 → 逐轴三点抛物线 | 相同 ✅ |
| 第二级 | 无 | **无**（2026-11-07 整段删除点到线 ICP） |
| 附加 | 训练侧对每个预生成视图做 LSQ 校正 | 查找侧连续位姿双线性重打分，作为无训练侧校正的等效校验 |

> 2026-11-07 清理后，亚像素只剩 HALCON 的“离散分数面 + 二次曲面 LSQ”；
> 去掉第二级 ICP 后 221 套件 find 2303→1985ms、recall −0.55pp（旧基线），
> 且 HALCON 没有这一级，所以不再保留。连续重打分不是 HALCON 原语，
> 但它是训练侧视图 LSQ 的等效校验：去掉后 mean angle 0.97°→1.41°
> （旧基线 A/B），故保留。当前完整实现见 `HALCON_VS_OURS.md` §5.7。

> **2026-11-06 实测（MatchTool 同参数）**：Dst10+Src10 的 find 约 40ms
> （HALCON 44–46ms），但 `least_squares` 下 bigModel1 是 **59ms vs HALCON
> 38–40ms**、wafer rotated self 是 **50ms vs HALCON 4.4ms**；差异几乎全在
> 第二级 ICP（bigModel1 sub=22ms，wafer sub=42ms）。`SBM_DISABLE_ICP=1`
> 后分别回到 37–42ms / 7.6–10.8ms，Dst10 约 42ms。
> 全量 221 案例关 ICP：find 总耗时 2303→1985ms，recall 58.46%→57.90%
> （−0.55pp，14 个边界案例退化、2 个改善），所以暂不设为默认。
>
> 为修这 14 个案例做的两项 A/B（均默认关闭）：
> - `SBM_ORIGIN_HALF=1`：模型原点从 `(w-1)/2` 改为 `w/2`（模型点是
>   像素索引+0.5）。关 ICP 时 recall 58.46%→59.38%（+0.92pp），
>   wire/bigModel1 的系统性 −0.5px 误差明显改善；但 pcb_focus/Dst5
>   旋转等 26 个案例变差，仍未零回归。
> - `SBM_MODEL_INT=1`：模型点改用整数索引（HALCON 16B 整数偏移的语义）。
>   合成 L 形模板上，整数点+半原点给出 score 0.995、angle 0、位置比
>   HALCON 高 0.5px；当前 +0.5 点+旧原点则 angle −0.28°、位置低 0.18px。
>   说明剩余偏差来自模型点/梯度面的采样约定，而不是 LSQ 公式本身。
>
> 2026-11-06 第二轮的进一步结论：
> - 模型点沿梯度做 `IPGradientSubpixel` 亚像素细化后，与 HALCON
>   `get_shape_model_contours` 的轮廓距离从 mean 0.75px 降到 **0.18px**
>   （p50 0.08px）；合成 L 形模板的位姿/角度/分数已与 HALCON 对齐到
>   ≤0.03px / 0.025° / 1e-5。`SBM_MODEL_SUBPIX=1` 启用。
> - 修掉一个真 bug：亚像素点的去重键原来用 `floor(p.row/p.col)`，
>   相邻轮廓点会落进同一格、按幅值二选一丢掉另一侧，导致模型质心偏移
>   （pcb_focus 031 的 col 峰值偏 +2px）。改为按细化轮廓的原始像素去重后
>   该偏移消失；默认（非亚像素）行为不变。
> - 但 `SBM_MODEL_SUBPIX=1` + 关 ICP 的全量仍 **−1.47pp**（36 回归/37 改进）：
>   根因是模型轮廓密度/选点不同。HALCON 对 pcb_focus 的 auto Contrast 是
>   30/55、Optimization=high，`get_shape_model_contours` 有 **3345 点**；
>   我们即使把 `SBM_AUTO_CONTRAST_P90` 降到 0.1（阈值 4.4/8.9）L0 仍是
>   **783 点**。说明差距在 `IPFinishShapeModel` 的 NMS/滞后/IPThinning
>   轮廓链，而不是阈值或 LSQ 公式。
> - `SBM_LSQ_STEP=3` 能把 Dst5-135 的误差从 1.42px 降到 0.84px，但 wire
>   仍退化（16 回归）；`SBM_ICP_TIGHT_ROI=1` 位姿与默认完全相同（221 全
>   unchanged），bigModel1 sub 29.6→16.3ms、wafer 53.6→42.0ms，但整套
>   总耗时受进程噪声影响、尚未设为默认。
>
> 下一步：按反编译复刻 HALCON 的模型侧 NMS/滞后/IPThinning/IPGradientSubpixel
> 轮廓链（含 auto Contrast 的阈值选择），让模型点数/选点与 HALCON 一致；
> 之后纯 LSQ 才能在不依赖 ICP 的情况下复现 HALCON 位姿，再把 ICP 默认关闭。
>
> 2026-11-06 第三轮（模型内存探针 + 打分核）：
> - 新增探针 `_work/model_cmp/dump_model.cpp`：在 HALCON 进程内按
>   `IPShapeModel` 200B 布局扫描模型头，直接读出真实匹配点。pcb_focus
>   （Contrast 30/55、Optimization=high）各层点数为
>   **974/506/249/116/37/21**，全分辨率轮廓 3764；我们默认是
>   785/384/160/96/69/16（弱纹理过滤后）。
> - 我们的梯度刻度与 HALCON 不同：HALCON 的 Sobel 是 1/4 归一化
>   （≈灰度差）。把显式 Contrast 乘 4（120/220）后我们 L0=**930**，
>   与 HALCON 974 接近、6 层结构一致；但 pcb_focus 031 的位姿仍是
>   (238,376) vs HALCON (238.02,375.50)——残差不在点数/阈值，而在打分面。
> - 用 HALCON 真实模型点替换我们的点（matchTest `SBM_MODEL_POINTS_DIR`）
>   后，MinContrast≈5 时我们的整数分数峰与 HALCON 位姿只差 ~0.5px；
>   默认 MinContrast=4/阈值 20 会偏到 2px。剩余差异锁定在搜索侧
>   梯度/打分核（int32 梯度、contrast 表、点偏移语义）。
> - HALCON 的 LSQ 支持 2 元（仅 row/col）；我们原来在角度范围 0 且无
>   尺度搜索时完全跳过亚像素。`SBM_LSQ_2D=1` 启用后 pcb_focus 031
>   误差 0.502→0.298px，但全量相对旧基线 −0.37pp/7 个边界退化，
>   暂默认关闭。
> - **细层视图的点偏移语义**：HALCON 的 16B 视图点是“整数偏移 + 方向”，
>   没有双线性权重；我们的 `makeView` 是 floor + 双线性。离线用 HALCON
>   的 974 点验证：`floor` 整数偏移时分数峰在 (238,375)、score 0.7329，
>   与 HALCON (238.02,375.50, 0.7342) 只差 0.5px；再用 2D LSQ 后我们
>   得到 (237.95,375.29, 0.7267)，误差 **0.22px**，分数面基本对齐。
>   `SBM_VIEW_NO_BILINEAR=floor|round` 启用该语义。
> - 但把这套语义用在**我们自己的模型点**上，全量仍是 −0.74pp/30 回归：
>   因为我们的 785 点与 HALCON 974 点的覆盖/方向不同，分数面只对齐了
>   “一半”。必须先把运行时的模型点提取复刻到 HALCON 的 974 点，整数
>   偏移 + 2D LSQ 的收益才能在全量上体现。
>
> 下一步：复刻 `IPShapeModelExtractLevelPoints` 的运行时点集（NMS/滞后/
> IPThinning/优化抽样），让各层点数与内存探针的 974/506/249/116/37/21
> 一致；随后用 `SBM_VIEW_NO_BILINEAR=floor` + `SBM_LSQ_2D=1` +
> `SBM_DISABLE_ICP=1` 跑全量，目标零回归后再改默认。
>
> 2026-11-06 第四轮（HALCON auto 参数注入全量）：
> - 用 `determine_shape_model_params` 给 25 个模板生成 auto 参数表
>   （`_work/model_cmp/halcon_auto_params.json`），按 **4× 梯度刻度**
>   注入 `--contrast`、`--optimization`、`--num-levels`，并打开
>   `SBM_VIEW_NO_BILINEAR=floor` + `SBM_LSQ_2D=1` +
>   `SBM_DISABLE_ICP=1` + `SBM_NO_WEAK_FILTER=1`：
>   - scale=4（文档的 1/4 Sobel 归一化）：recall 58.46%→**67.83%**，
>     accurate 199→**242**，mean pos 1.32→**0.99px**，find 2303→2098ms；
>     11 个回归（**全部是 pcb_focus**，acc−1 / pos +0.3–2.1px）。
>   - sigma=0.5：recall **68.20%**，accurate 262，mean pos 0.86px，16 回归。
>   - scale=3/5、bilinear 视图、关 2D LSQ 都更差（66.4–67.5%，14–26 回归）。
> - pcb_focus 仍是唯一回归簇；用 HALCON 真实模型点在同一管线下 pcb 031
>   误差 **0.22px**，用我们自己的点 0.41–0.48px——差距就是模型点提取。
> - auto Contrast 不能用分位数近似：25 个模板上 HALCON high×4 与我们
>   梯度 p90 的比值从 **0.11 到 2.95**（p99 也从 0.09 到 0.85），没有统一的
>   百分位；必须按反编译的稳定性扫描 + F 实现。
>
> 下一步：实现 `sub_1823EDC80` 的阈值稳定性低扫描 + 高扫描 F=1/L
> （IPRLErosion/HRLSeg），用 `halcon_auto_params.json` 的 25 模板验收；
> 目标是不依赖 `determine_shape_model_params` 也能复现 67.8% 的配置，
> 再消掉 pcb_focus 的 11 个回归。
>
> 2026-11-06 第五轮（IPThinning 逐像素复刻 + F 公式闭环）：
> - 按 `CIPSkel.c` 反编译完整还原了 HALCON `IPThinning`
>   （`sub_1827DE540`）：0/1/2 网格（游程端点/上下边界/内部）、
>   8 邻域 0/1/2 迭代删除、删除后 4 邻域 2→1 提升、一次性 2×2 角点
>   预清理、两趟楼梯端点清理（含再次提升的迭代）。用 HALCON 公开算子
>   `skeleton` 做 oracle（已实测确认 `skeleton` 内部就是 `IPThinning`），
>   在 bigModel1 建模过程钩出的 **117 组真实 NMS 输入**上逐像素完全
>   一致（0 差异，输入规模 8–5500 像素）。实现见
>   `regionMorphology.cpp: Thinning()`；`SBM_HALCON_THIN=1` 启用，
>   默认仍走 Zhang-Suen。
> - `sub_1823F0F60` 的碎片度公式已闭环并在 HALCON 真实区域上逐样本
>   验证：`F = 连通分量数 / Σ round(area_i^1.25)`，
>   `D = R \ ∪(4 个 3 像素结构元腐蚀)`（结构元与参考点由
>   `sub_1823F1AE0` 的初始化直接读出）。bm1 的 24 个 F 采样值全部精确
>   复现：0.007328 = 13/1774、0.004522 = 8/1769、0.003425 = 6/1752。
> - F 公式对这个区域的拓扑极其敏感：我们的 NMS 与 HALCON 只差
>   3–5 像素（573/576 重合）时，F 仍会差 1.5–2 倍；把细化换成逐像素
>   复刻后，F 曲线（随 high 的平台/下降结构）与 HALCON 对齐：
>   bm1 在 low=128 时 high=256 处 F 从 0.00392 降到 0.00283，对应
>   HALCON 在 63（×4=252）的 0.00342→0.0025 级下降。
> - 低阈值稳定性扫描按反编译实现（3×3 矩形膨胀后的对称差、
>   score=2−symdiff/max(area)、0.9 平台、0.99 回溯）；原型在 bm1 上
>   low=128（HALCON 32×4）能正确回溯。但 **candidate 生成
>   `sub_1823F2140` 与不稳定模板的下扫分支尚未移植**：bm2 的 low
>   偏到 38（HALCON 52），因此高阈值范围 [low,2·low] 不够，
>   必须先补全候选/下扫逻辑。
> - 全量 A/B（默认配置 + `SBM_HALCON_THIN=1`）：recall
>   58.46%→**60.29%**，accurate 199→210，find 2303→**2131ms**，
>   但 24 回归/29 改进，暂不设为默认。
> - HALCON 参数配置 + `SBM_HALCON_THIN=1`：recall **66.36%**
>   （不启用时 67.83%，−1.47pp），17 回归——说明在 HALCON 对比度下
>   NMS 的 3–5 像素差会放大到 pcb 的亚像素，下一步应先把
>   `IPU2SobelXYNMS` 的梯度/幅值/方向规则逐项复刻到位。
>
> 2026-11-06 第六轮（梯度算子与 auto 扫描规则反编译闭环）：
> - `IPU2I4SobelXYOffs`（0x18f6680，本机走 `sub_18190C400`）已读通：
>   · 梯度是 **3×3 Sobel 作用在平滑后的 U2 图像**上，再算术右移 2：
>     `gx = (row+1 的 [1,2,1] - row-1 的 [1,2,1]) >> 2`，
>     `gy = (col+1 的 [1,2,1] - col-1 的 [1,2,1]) >> 2`；
>   · 幅值 `a4 = floor(sqrt(gx²+gy²))` 在 HALCON 自己的 a2/a3/a4 上
>     **100% 精确复现**；
>   · 用 `skeleton/norm` 同法验证：平滑核是 3×3 二项式 [1,2,1]/4
>     （或 σ≈0.74 高斯），组合出的等效 5×5 核 =
>     `[1,4,6,4,1] ⊗ [1,2,0,-2,-1]` 级形状。
> - 但**逐像素仍有 ±1–3 的差**（内部像素 gx≈87%、gy≈84% 完全一致，
>   边界更差）：原因在 `IPGauss` 的整数舍入顺序尚未逐行复刻。
>   F 对区域拓扑极敏感，这一层不解决就无法用我们的区域跑 auto 扫描。
> - 高阈值扫描规则已用 HALCON 自己的 F/面积序列在 bm1/bm2/瓶盖三例上
>   **完整复现**：前向从 low 扫到 2·low（步长 4），遇到
>   `F > 1.08·Fmin` 或 `area < 0.95·area0` 停止；再从停止前一点向后
>   回退，取满足 `area ≤ 1.02·area_start` 且 `F ≤ 1.1·F_start` 的
>   最低位。bm1→63、bm2→102、瓶盖→46，均与 determine 的 auto 值一致。
> - 低阈值扫描（3×3 膨胀后对称差、score=2−symdiff/max、0.9/0.99）
>   已在 bm1 上复现 candidate=32 → low=35 的走向，但仍依赖
>   `sub_1823F2140` 的候选；该函数与下扫分支尚未移植。
> - 结论：auto Contrast 的公式层已闭环，**剩余阻塞是 IPGauss 的整数
>   算术**；下一步按 `sub_180FB5AA0` 逐行还原（或从公开 `gauss_filter`
>   的整数实现反推），之后再移植 candidate 生成。
>
> 2026-11-06 第七轮（auto Contrast 全链路复刻落地，env 门控）：
> - **两套梯度已完全解密**：
>   · 候选生成：IPGauss 的 Q16 平滑核 `[15808,33920,15808]/2^16`，
>     二维一次舍入 `(Σ K·I + 2^31) >> 32`，再 `3×3 Sobel >>2`；
>   · 阈值扫描：原始图像直接 `3×3 Sobel >>2`；
>   · 两者在 bm1/bm2 上与 HALCON 内存 dump 的 a2/a3 **内部区域逐像素
>     0 差异**（扫描梯度的幅值 `floor(sqrt(gx²+gy²))` 也 0 差异）。
> - **NMS 规则已验证**：用 HALCON 自己的 NMS 输出（thinning 输入 dump）
>   按阈值重建，多档阈值（10–40）**集合完全相等**。
> - **高阈值 F 全链路复现**：NMS→IPThinning→组件级滞后→F 在 bm1 上得到
>   F(35)=0.00733、F(39..59)=0.00452、F(63..70)=0.00342，与 HALCON 内部
>   轨迹逐值一致；组件级滞后（保留含 ≥high 像素的整个 8 连通组件）与
>   `sub_1823F0C80` 反编译一致；F 公式 `分量数/Σround(area^1.25)` 不变。
> - **候选生成规则实测**：对 F(t)（步长 2）做高斯平滑（σ =
>   max(min((n−1)/7.7979, max(n/75,1)·5), 0.3)），取平滑曲线最小值后
>   **向左回退到最后一个“相对当前最小值涨幅 ≤5%”的位置**（阈值 1.05）。
>   用 HALCON 内部 F(t) 轨迹标定：bm1=32、bm2=56、瓶盖=36、case2=32、
>   Dst10=12、case0/1=92，**六个模板全部一致**。C++ 实现后 bm1/bm2/
>   case2/Dst10 的 candidate 也全部命中（瓶盖 38 vs 36，彩色转灰 ±1）。
> - 高阈值在本轮修正后：bm1=63、bm2=**102**、Dst10=**14** 与 HALCON 的
>   determine 值完全一致；瓶盖 45 vs 46（低阈值差 1 步导致）。
> - **低阈值下扫分支已补上**：0.99 回溯触底后，从候选下方 3 开始继续
>   以步长 3 向下扩展（score > 0.99·best 才继续），再在上沿 +1/+2 精化。
>   case2 从 32 降到 13、Dst10 从 12 降到 11，两者高阈值随之变成
>   **13 / 14**，与 HALCON 完全一致；bm2 因我们的稳定性分数与 HALCON
>   差 ~0.2% 而下扫过头（40 vs 52）。
> - **C++ 落地**（`SBM_AUTO_CONTRAST=halcon`，默认关闭）：
>   `acGaussSmooth/acGradients/acNms/acThinMask/acFragmentation/acHysteresis/
>   acDilate3/acEstimate`。bm1 自动得到 candidate=32 / low=32 / high=63
>   （HALCON 35/63），learn 49ms。
> - 全量 A/B（`SBM_AUTO_CONTRAST=halcon` + 下扫）：recall
>   **62.68%**（基线 58.46%，未下扫版 56.99%），accurate 203，
>   mean pos 1.26px，find 2366ms；29 回归/31 改进。默认行为已验证
>   221 unchanged。
> - 仍然存在的结构性差异：JPEG 模板的 HALCON/OpenCV 解码像素不同，
>   auto Contrast 无法逐值对齐（case0/1.jpg 的 F 曲线形状都不同）；
>   稳定性分数与 HALCON 差 ~0.2%，导致 bm2/瓶盖低阈值差 2–12。
> - 下一步：用无损（PNG/BMP）模板完成 25 模板表验收；JPEG 模板接受
>   解码差异，或改用与 HALCON 一致的 JPEG 解码路径。
> - 下一步：把候选的 σ 序列/回退容差和低阈值 0.9/0.99 扫描逐行对齐，
>   用 25 模板表验收，再评估 `SBM_AUTO_CONTRAST=halcon` 的全量收益。
>
> 2026-11-06 第八轮（auto Contrast 全链路逐行移植 + 25 模板验收）：
> - **关键结构修正：候选区域用平滑梯度，扫描区域用原始梯度**。
>   `sub_1823EDC80` 里候选区域 `v253` 由
>   `sub_1823F1660(&v264,&v261,&v258)`（IPGauss 平滑梯度）生成，
>   其后的稳定性/滞后调用全部用 `v274/v273/&v267`（原始图 Sobel）。
>   之前两处都用原始梯度，score 曲线因此完全不对。
> - **候选生成按 `sub_1823F2140` 逐行实现**（`acBuildCandidates`）：
>   F 数组按 gray 阈值 0..maxT 建立（当前偶数采样、奇数线性插值）；
>   σ = max(min((n−1)/7.7979, max(n/75,1)·5), 0.3)，每轮 ×0.9，
>   首个有候选的 σ 再缩 0.9 复算一次；内部局部极小（平台取中点）经
>   `t ≥ MinContrast` 与面积 ∈ [√maskArea, 0.3·maskArea] 过滤；
>   突显度 `1 − F(min)/min(F(左峰),F(右峰))`、同盆地合并、≥0.5% max；
>   最后在原始 F 上向右到谷底、向左到 1% 平台左沿，≤2 或 <MinContrast
>   时回退谷底。
> - **低阈值稳定性扫描按 `sub_1823EDC80` 移植**：score 是
>   `2 − |dilate(候选区域) Δ region(t)| / max(area)`（不是相邻阈值），
>   第 1 趟 candidate..candidate+60 步长 3、低于当前最优 0.9 立即结束；
>   第 2 趟 best±2 步长 1（跳过 best）；0.99 回溯跳过未存分数；
>   触底后下扫：candidate−3 向下步长 3 到 MinContrast，再在最后一格
>   步长 1 精化。
> - **补上缺失的第三阶段：低阈值 F 细化**。高阈值固定后，低阈值从
>   stability low 向下步长 4 到 MinContrast、再步长 1 精化；
>   用 fresh `region(low=t)+滞后(high)` 的 F，F 更小就更新低阈值，
>   当前 F ≥ 1.1×运行最小值时停止。
> - **高阈值扫描也改为逐行移植**：第 1 趟 low..min(2·low,255) 步长 4
>   （失败点 v140、正常结束越过末点）；第 2 趟
>   max(low,v140−3)..min(end,v140−1) 步长 1，运行最小值延续；
>   回退在已测阈值中跳过未测项（area<1.02·areaRef、F<1.1·Fref）；
>   最后用 fresh 滞后调用从回退结果−1 起逐档复验，首个不满足即停。
> - **证据**：bm1 的稳定性 score 序列与 HALCON 内部逐值一致
>   （1.28790 / 1.29318 / 1.29612 / … / 1.30259），第 2 趟
>   63,64,66,67，回溯 low=35，高阈值 63——candidate/low/high 三项
>   全部等于 determine。bm2=56/52/102、Dst2=24/22/26、Dst9=72/13/14、
>   asym=73/3/4、case2=32/10/13、Dst10(JPEG)=12/8/14、
>   test_scaled model1=24/33/51、model2=10/9/16 也全部精确命中。
>   其中 Dst9/asym/bm1/bm2 的高阈值是本轮高扫移植后才对上的。
> - **25 模板验收**（`_work/model_cmp/check_auto_25.py`，注入 HALCON 的
>   MinContrast 以隔离噪声估计）：**23/25 完全一致**（无损 21/23 +
>   JPEG 2/2）。仅剩 Dst11（RGB，`Rgb1ToGray` 与 `BGR2GRAY` 有 ±1，
>   整体差 1）和 wafer_mirror（low 32 vs 34）两处。
> - **PNG alpha = HALCON image domain（第九轮的关键修正）**：
>   公开探针确认 `read_image` 对带 alpha 的 PNG 返回的是
>   **1 通道图 + alpha>0 的域**（瓶盖 raw channels=1、
>   domain_area=237608=alpha>0 像素数；RGBA 的 case1 同样
>   domain=283800）。HALCON 的阈值/NMS/IPThinning/面积过滤全部
>   裁剪到域内。我们在 matchTest 里自动从 alpha 生成 mask，
>   并让 `acEstimate` 对每张 NMS 掩膜做 domain 求交、候选面积用
>   domain 面积；模型提取也在细化前裁剪到域。
>   效果（瓶盖）：candidate 38→**36**（HALCON 36）、
>   high 58→**46/47**（HALCON 46）、low 38 vs 39；用 Python 复算
>   t=36 的 F=0.01500（HALCON 0.0151482）、分量数 412 vs 413
>   —— domain 求交把背景渗色排除后 F 曲线整体对齐。
>   默认套件 221 unchanged（alpha 域单独 +0.18pp）。
> - **梯度最外圈置零（同轮修正）**：内存 dump 确认
>   `IPU2I4SobelXYOffs` 的 a2/a3/a4 四边整圈为 0（平滑梯度与原始
>   梯度都一样）。我们的 acGradients 原来用边界复制，导致 NMS 在
>   第 1/倒数第 2 行的比较不同。
> - **IPGauss 边界 = 镜像反射（第十轮的关键修正）**：
>   `IPGaussB/U2` 的边界不是边缘复制，而是 **reflect（不重复边缘：
>   s(-1)=s(1)、s(n)=s(n-2)）**。用 brake 的 HALCON 内存 dump 验证：
>   镜像后 a2/a3/a4 **全图 450×450 逐像素 100.000% 一致**（边缘复制
>   时第 1 行只有 53%）。
> - **F 的 4 个结构元修正（第十一轮，最关键）**：`sub_1823F0F60` 的
>   4 个 3 像素结构元是
>   M1{(0,0),(1,-1),(1,1)}、M2{(-1,-1),(0,0),(1,-1)}、
>   M3{(-1,-1),(-1,1),(0,0)}、M4{(-1,1),(0,0),(1,1)}；
>   C++ 里 M2/M3 此前被抄成了旋转 90° 的形状，导致 F 系统性偏低
>   （wafer_rot t=0: 0.0730 vs 正确的 0.0925/HALCON 0.0930）。
>   修正后 25 表从 11/23 精确跃升到 **21/23**，pcb_focus、wafer_dies、
>   wafer_rot、Dst5、pcb_rotation、case1 等全部与 determine 精确一致。
> - **NMS 阈值语义（同轮，已启用）**：`IPB3SobelXYNMS` 的阈值只是
>   掩膜——候选像素是 mag ≥ low，邻居用阈值化后的幅值比较；
>   **low=0 时零幅值像素也是候选**（平坦区整片进入细化，wire_single
>   t=0 的 HALCON 细化输入面积 16296）。方向判据用合成垂直/水平
>   边缘 dump 确认：a3=列梯度、a4=行梯度，dir2 当 |行|>|列|。
> - **直方图回退分支（第十一轮）**：F 曲线没有内部极小（wire/Dst11）
>   时，`sub_1823EDC80` 用**原始梯度幅值**的 256 bin 直方图
>   （区域内、`hist[0]=hist[1]`、σmax=5.0）再次调用候选生成器；
>   仍失败才用 `1.6×mean` 兜底。回退候选**不跑稳定性扫描**
>   （HALCON 实测 wire/Dst11 的 [r] 只出现在高扫/细化段，low 直接取
>   候选）。实现后 wire_single = 17/18 **完全一致**，Dst11 只差 1
>   （彩色灰度转换）。
> - **全量 221 案例**（`SBM_AUTO_CONTRAST=halcon`）：
>   recall **67.83%**（基线 58.46%，与注入 determine 参数表的配置
>   持平），accurate 226，mean pos 1.26px，find 2237ms，
>   19 回归/27 改进，**0 error**；
>   叠加 `SBM_VIEW_NO_BILINEAR=floor + SBM_LSQ_2D=1 +
>   SBM_DISABLE_ICP=1 + SBM_NO_WEAK_FILTER=1` → recall 67.28%，
>   accurate 232，mean pos 1.05px，19 回归/57 改进，0 error
>   （这些开关是为旧参数表调的）。19 个回归里 17 个是 pcb_focus 的
>   亚像素 ok↔warn 翻转（其模板的 auto Contrast 已与 HALCON 精确
>   一致，差异在模型点/亚像素链），另 2 个是 Dst4/Dst6。
>   默认行为 221 unchanged。
> - **新探针 `dump_gauss_in`（noise_probe）的关键发现**：
>   `sub_1823F2140` 传给 `HGaussReals` 的数组长度 = maxT+1，
>   且**每个 gray 阈值都有 F 值**（奇数项是相邻偶数项的线性插值，
>   已逐值核对）；bm1 的数组在 t≥18 与我们的 acF 逐值相同。
> - **剩余阻塞（下一轮）**：
>   1. **彩色灰度转换**：`Rgb1ToGray` 与 OpenCV `BGR2GRAY` 在约
>      0.3% 的彩色像素上差 1，Dst11 因此 candidate/low/high 整体差 1；
>      HALCON 的精确舍入公式未定位。
>   2. wafer_mirror low 32 vs 34（候选/平滑平台的小差异）。
>   3. `IPEstimateNoise`（MinContrast 自动值）尚未复刻。公开
>      `estimate_noise('immerkaer',20)` 只在均匀噪声图上等于经典
>      Immerkær；Dst9 等真实图给出 5.01 而经典公式只有 0.84
>      （对应 HALCON MinContrast 13 vs 我们 3），需移植
>      `sub_1811102A0`（0x1740 SIMD）。
>   4. 默认化评估：auto Contrast 已 67.83% vs 基线 58.46%，但仍有
>      19 个 pcb_focus/Dst4/Dst6 回归，按“默认改动零回归”的规则
>      暂不设为默认。
>
> 2026-11-07 第十二轮（收尾：25/25 模板精确一致）：
> - **`rgb1_to_gray` 精确公式已从反编译定位**（`IPBGreyFromRGB`，
>   `sub_18199B21E` 标量 + AVX 路径）：
>   `gray = (9797*R + 19234*G + 3735*B + 0x4000) >> 15`，`>=255` 截断；
>   系数和 32766（不是 32768），故与 OpenCV BT.601 有 ±1 差异。
>   探针 `noise_probe/dump_gray.cpp` + `check_gray_batch.py` 在
>   **44 张彩图 / 23,582,456 像素上 0 差异**（R=OpenCV 的 ch2）。
>   `SBM_AUTO_CONTRAST=halcon` 时启用此公式，默认仍 OpenCV。
> - **Dst11 的旧 −1 不是灰度转换**（Dst11 是 r=g=b 的 14×14 图）。
>   真正原因有二：① `sub_1823F2140` 的平台回溯有
>   `if (1.01*F[n] > F[n])` 守卫，**F[n]==0（直方图空 bin）时跳过
>   向左回溯**，`v143 = n+1`；我们之前无条件回溯，正好少 1。
>   ② `HRLHistoAbs(…, (float)v35, 256, …)` 的 bin j 覆盖原始梯度幅值
>   `[j*scale,(j+1)*scale)`，不是把 ≥256 夹到 255。修正后 Dst11
>   candidate/low/high = **71/67/72**，与 determine 完全一致。
> - **阈值刻度 v35 的正确用法（wafer_mirror 的关键）**：
>   `v35 = 1 << (bitlen(max 原始梯度幅值) + 24)`，x64 的 32 位移位
>   回绕后等于 `2^(bitlen−8)`（bitlen≤8 时为 1）。据此：
>   1. F 曲线在**灰度阈值下标空间**采样：第 i 个样本的真实梯度阈值
>      = i*scale（`sub_1823F1AE0` 的 `v26 += 2*a6`），数组长度 =
>      最后一个非空偶数下标 + 1（首个空区域处 `break`）；
>   2. 候选生成器输出 `x` 后 `round(x*scale)` 还原为梯度阈值；
>   3. 低阈值 F 细化的三段：粗扫灰度步长 4、中扫灰度步长 1、
>      细扫真实阈值步长 1（仅 scale>1）。
>   wafer_mirror（scale=2）因此：候选 50→**52**、低阈值 32→**34**，
>   内部调用序列 28/20/12 → 34/32/30 → 33/32/31 与 HALCON hook
>   （`hook_candidates` 的 `[r] site=23f0484`）逐值一致。
> - **25 模板验收：25/25 完全一致**（无损 23/23 + JPEG 2/2）。
> - **全量 221（`SBM_AUTO_CONTRAST=halcon`）不变**：
>   recall **67.83%**、accurate 226、mean pos 1.26px、
>   19 回归/27 改进、**0 error**；默认套件 221 unchanged。
> - **剩余阻塞**：`IPEstimateNoise`（MinContrast 自动值，
>   `sub_1811102A0`，0x1740 SIMD）仍未复刻；本表注入 HALCON 的
>   MinContrast。默认化仍被 19 个 pcb_focus/Dst4/Dst6 回归阻塞。
>
> 2026-11-07 第十三轮（HALCON auto Contrast 设为默认，用户确认）：
> - 模式解析统一为 `autoContrastMode()`：未设置 `SBM_AUTO_CONTRAST`
>   或 `=halcon` → HALCON 复刻（**默认**）；`=p90`/`legacy` → 旧的
>   0.35×P90 近似；`=otsu` 保留实验分支。彩色→灰度也随之默认使用
>   `Rgb1ToGray` 的精确整数公式（p90 模式仍 OpenCV BT.601）。
> - **默认套件 221**（无环境变量）：
>   recall **58.46% → 67.83%**（+9.38pp），matched 318→369，
>   accurate 199→226，missing 226→175，mean pos 1.32→1.26px，
>   **19 回归 / 27 改进 / 175 不变，0 error**。
>   1105 bigModel2：matched +23、accurate +7；
>   bigModel1：matched +5、accurate +10。
> - **回退验证**：`SBM_AUTO_CONTRAST=p90` → regressed 0 / improved 0 /
>   unchanged 221（recall 58.46%），与旧默认逐案完全一致。
> - 已知代价：19 个回归（17 个 pcb_focus 亚像素 ok↔warn、Dst4/Dst6），
>   用户已确认接受；后续继续对齐 pcb_focus 的评分/亚像素链。
>
> 2026-11-07 第十四轮（按 HALCON 语义清理所有行为开关，用户确认）：
> - 删除全部运行时算法开关（共 40+ 个），保留的行为只有 HALCON 语义：
>   · **梯度整数 >>2**（与 `IPB3I2SobelXYOffs(...,2,...)` 一致），
>     Contrast/MinContrast 直接是 HALCON 灰度刻度，删除 4× 换算与
>     `SBM_MINCONTRAST_LEGACY`；
>   · **模型提取用原始图梯度**（删除预平滑与 `SBM_MODEL_RAW/SIGMA`；
>     实测 HALCON 模型在 Contrast high=207 失效 = 原始 Sobel 最大值/4），
>     顺序 = low 阈值 NMS → `IPThinning`(regionMorphology) → high→low 滞后
>     （删除 `SBM_HALCON_THIN/HYST` 开关并设为唯一路径）；梯度亚像素
>     使用原始 Sobel 法向（`SBM_MODEL_SUBPIX` 固定启用）；
>     `Optimization='auto'` 面积规则改为默认（删除 `SBM_AUTO_OPT_AREA`）；
>     删除弱纹理过滤（`SBM_NO_WEAK_FILTER`）与高层点数上限启发式；
>     删除 `SBM_MODEL_INT/KEEP_BORDER/NO_DEDUP/ORIGIN_HALF`；
>   · **搜索/位姿**：细层视图整数偏移 floor（删除 `SBM_VIEW_NO_BILINEAR`）；
>     顶层逐行全扫（删除 `SBM_TOP_ROWSTEP`）；HALCON greedy 公式为唯一
>     实现（删除 `SBM_GREEDY_LINEAR`）；2 元 LSQ 固定启用、步长 1
>     （删除 `SBM_LSQ_2D/STEP`）；删除 `SBM_LSQ_FINAL`；**整段删除第二级
>     图像 ICP**（HALCON 没有这一级，连同 `SBM_DISABLE_ICP/ICP_*`）；
>     删除 `SBM_COARSE_LEGACY/COARSE_*_STRIDE/REFINE_FLOOR`，以及性能开关
>     `SBM_NO_NT/NO_CACHE/TOPI16/DYNAMIC_OMP`（NCC 的 4 个开关下一轮清理）。
>   · auto Contrast 的 P90/Otsu 分支删除，`sub_1823EDC80` 为唯一实现。
> - **默认套件 221**：recall **58.46%→64.71%**（+6.25pp），matched
>   318→352，accurate 199→206，mean pos 1.32→1.19px，
>   **mean angle 2.20→0.80°**，0 error。recall 低于上一版 67.83%，
>   因为上一版依赖的预平滑/弱纹理过滤/ICP/双线性视图都不是 HALCON 行为。
> - **1105 强匹配（score>0.9）角度误差**：bigModel1 0.13°、
>   bigModel2 0.22°、bigModel3 0.38°、bigModel4 0.80°（max 2.14°）；
>   bigModel2 找到 48 个（HALCON 46）。
> - 保留的只有开发探针：`SBM_DEBUG/SBM_DUMP*/SBM_LSQ_TRACE`、
>   matchTest 的 `SBM_MODEL_POINTS_DIR`、NCC 的 4 个 `SBM_NCC_*`
>   （另一套匹配器，下一轮清理）。
> - 剩余阻塞：`IPEstimateNoise`（MinContrast 自动值）与搜索侧打分核
>   （int32 梯度 / 1/|g| 表 / 点偏移）仍与 HALCON 有差异。
>
> 2026-11-07 第十五轮（IPEstimateNoise + 打分核核对）：
> - **IPEstimateNoise 复刻**（`CIPNoise.c`：IPEstimateNoise 0x1110260 →
>   sub_1811102A0 AVX / sub_1811119E0 标量）：
>   · 公共前置：灰度直方图找首/末非空 bin f/l，[f,l] 内非空 bin <3 →
>     错误；当 hist 端 bin 与相邻 bin 之比 >2 或相邻为空时两端内移一格；
>     仅两端都内移时按 [lo,hi] 阈值化；区域做 3×3 **腐蚀**
>     （sub_1825EEB20(...,3,3,0)），面积 <50 → 错误。
>   · mode 0（'foerstner'）：中心差分 gx=I(c+1)-I(c-1)、gy=I(r+1)-I(r-1)，
>     |g|² 为 int；τ←2.39221119·mean(|g|² | |g|²≤trunc(τ+0.5))，
>     初值 4σ_i²，|Δτ|≤0.05 收敛、振荡取中点、最多 100 轮；
>     首轮 <50 像素时 τ=16σ_i² 重试一次；σ0=0.5√τ。
>   · mode 1（'immerkaer'）：σ1=√(π/2)·Σ|M*I|/(6|R|)，同样在 R 上。
>   · IPCheckShapeModelParams：先 mode 0（percent 20），失败才 mode 1；
>     σ0==0 时取第二输出 σ1；两者失败 σ=-1；
>     minContrast=round(2.5·max(σ,1))，再钳 contrastLow。
>   · **校验**：25 模板 min_contrast **25/25 与 HALCON 完全一致**；
>     与 `estimate_noise('foerstner'/'immerkaer')` 公开算子逐值比对，
>     24/25 误差 <1e-4（第 25 个是 alpha 图：公开算子按 alpha 域、
>     create 按 bbox，我们的 bbox 结果与 min_contrast 一致）。
> - **搜索打分核核对**（IPSBMMetrics.c：sub_182414260 / sub_1824263E0 /
>   sub_182420D60 等 21 个实现）：
>   · HALCON 用两平面 **int32** gx/gy（`vcvtdq2ps` 逐点转 float）；模型
>     视图是 16B 记录 = {int 偏移, 保留, float 法向}，偏移 =
>     `cvtss2si(x-0.5)`，等价于 **floor**，不做双线性。
>   · 逐点 `sum += (gx·nx + gy·ny)·inv`，`inv=|g|⁻¹`：AVX2/SSE-p 档用
>     **rsqrtps**（不精化），SSE-s 档 `1/sqrt` + 一次 Newton；
>     `|g|² ≤ MinContrast²` 时记 0（分母仍为 n）。
>   · Metric 0 有符号；Metric 1 在累加后取 **|Σ|**（fabs(Total)）；
>     Metric 2/3 逐点绝对值。
>   · 我们的 float 打分（整数 Sobel>>2 存 float、单像素 floor 偏移、
>     AVX2 rsqrtps / 标量 1/sqrt、Metric 0/1/2 映射）与上述一致；
>     **删除**了非 HALCON 的 Q9 int16 顶层近似路径（归一化梯度平面 +
>     `madd`，且偏移用 lround），并把 float 内核从“4 tap 双线性（权重
>     恒为 1/0/0/0）”简化为**单像素 load**。221 套件 find 3330→2472ms
>     （−26%），精度指标完全不变。
> - **默认套件 221**（HALCON MinContrast + 无 int16 路径）：recall
>   **62.50%**（旧基线 58.46%），matched 340，accurate 205，
>   precision 59.75%，mean pos **1.17px**，mean angle **0.95°**，0 error。
>   相对上一版 64.71% 略降：MinContrast 现在取 HALCON 真实值（更大），
>   弱匹配分数下调；参数语义优先。
> - **剩余差异**：搜索金字塔滤波核（cv::pyrDown vs IPCreatePyramid）未核对；
>   打分累加顺序只影响浮点舍入；HALCON 各 CPU 档 rsqrt 精化不同。
>
> 2026-11-07 第十六轮（图像金字塔对齐，HALCON 语义）：
> - **反编译 + 实机 dump 双重确认**：`IPCreatePyramid`（0x12387c0，导出
>   ord 2468）对 byte 图走 `sub_1812482C0` → `sub_181248B80` /
>   `sub_18125C2E0`，核心是 **2×2 均值**：
>   `out = (I(2r,2c)+I(2r,2c+1)+I(2r+1,2c)+I(2r+1,2c+1)+2)>>2`
>   （`vphaddw` + `vpaddw 2` + `vpsrlw 2`），常数向量
>   `xmmword_1836F1DA0 = [2,2,...]`；奇数行/列由 `vpavgb`
>   `(a+b+1)>>1` 处理并**丢弃**（层尺寸 = `w>>l`、`h>>l`，floor）。
> - **dump_pyramid 探针**（钩 IPCreatePyramid 全部 35 个调用点）：
>   模型侧（CreateShapeModel）与查找侧（FindShapeModel）的金字塔
>   L0/L1/L2… 与 `cv::pyrDown` 最大差 90 灰度级，与 2×2 均值
>   **逐像素 0 差异**；层尺寸 floor 也与 `w>>l` 一致。
> - **实现**：`buildPyramid` 改为 `reduceHalfHalcon`（2×2 均值，floor），
>   模型/搜索/adapt 三条路径统一。`cv::pyrDown` 删除。
> - **默认套件 221**（金字塔对齐后）：recall **60.48%**，matched 329，
>   accurate 187，precision 55.57%，mean pos **1.23px**，
>   mean angle **1.44°**，find 2490ms，0 error。
>   对比上一版 62.50%/1.17px/0.95°：金字塔已证明与 HALCON 逐像素一致，
>   一致度下降集中在 1105 bigModel1（39→31）与 wire/pcb 弱匹配，
>   说明剩余误差在模型点/粗层坐标与细化链，不在金字塔本身。
> - **模型点表核对**（新探针 `dump_model_points`，钩每层提取函数
>   `sub_1823D7100`，dump out40 的 16B 点记录 {row, col, dr, dc}）：
>   bigModel2 各层点数 HALCON **609/304/151/75/36/16**，我们
>   **618/306/151/75/36/16**；把 HALCON 点表整体平移后与我们的点集
>   最近邻误差 **0.02–0.04px**（L0/L1/L2）。平移量 L0=0.5、L1=0.75、
>   L2=0.875，正是每层坐标原点约定差 `δ_l = 1 − 0.5/2^l`
>   （`cx=(centerRow+0.5)/2^l−0.5` 的 +0.5 中心约定），在匹配中与
>   候选网格的约定相互抵消，**不是几何误差**。
> - **点采样取整（未闭环）**：ScoreCore 的 `cvtss2si(x−0.5)` 是两个分量
>   共用的规则；但本实现的原点/坐标约定与 HALCON 差一个常数，不能直接
>   等价成 round。221 A/B：行 round/列 floor（当前）61.03%，两轴 floor
>   60.48%（含分叉权重后 61.03%/accurate 179），两轴 round 61.58%。
>   两轴 round 虽然 221 指标最高，但在合成尺度图上把真值 0.85 锁到
>   0.90、score 0.69，`matchTest --selftest` FAIL，因此否决；
>   最终逐轴语义待 dump HALCON 16B 视图记录（见 `HALCON_VS_OURS.md` §5.3）。
> - **分叉点权重复刻**：HALCON 的 out40 点表里，同一骨架像素并非去重——
>   dump 实测 3 度分叉像素各出现 **3 次**（wire L0：649 个不同像素、
>   777 条记录，64 个 3 度点 ×3，其余 ×1；degree 直方图 2:583、3:64、1:6），
>   我们原来按像素去重。现在按细化骨架的 8 邻域度数复刻（deg≥3 的点
>   重复 deg 次）。复刻后 wire 各层点数 **774/393/172/60** vs HALCON
>   **777/390/172/61**（改前 648/322/148/60）。混合取整 A/B：recall
>   **61.03%** vs 60.85%，matched 332 vs 331，accurate 191 vs 189，
>   precision 56.95% vs 56.48%，pos 1.13 vs 1.15px；mean angle 1.35° 被
>   唯一的对称歧义案例（src_dst Dst10，3 对 90–180°）拉高，剔除后 0.17°。
> - **视图偏移取整的最终结论（2026-11-07 复核）**：HALCON 生成偏移用
>   `cvtss2si(x−0.5)`。两轴 round 在合成尺度图（真值 0.85）会锁到
>   0.90、score 0.69，`matchTest --selftest` 直接失败；两轴 floor 通过
>   selftest，但 221 的 accurate 179、mean angle 2.00°（剔除 Dst10
>   0.24°），比当前混合规则差。当前保留“行 round、列 floor”
>   （selftest PASS，且与 HALCON 合成尺度/位姿最接近），列为**待闭环项**：
>   需要 dump HALCON 视图的 16B 偏移记录，最终确定逐轴取整语义。
> - **最终 221（当前偏移规则 + 分叉权重）**：recall **61.03%**，matched 332，
>   accurate **191**，precision 56.95%，mean pos **1.13px**，mean angle
>   1.35°（剔除 Dst10 后 0.17°），find 2405ms，0 error。
>   1105（180° 对称，平均/中位）：bigModel1 0.23°/0.15°、
>   bigModel2 0.18°/0.18°、bigModel3 0.93°/0.67°、bigModel4 2.29°/1.41°；
>   bigModel2 找到 41 个（HALCON 46）。
> - **剩余差异**：亚像素阶段我们用连续位姿双线性重算分数（HALCON 在
>   训练侧对每个预生成视图做 LSQ 校正，查找侧只解 2~5 元；旧基线 A/B
>   去掉连续重打分后 mean angle 0.97→1.41°，故保留）；搜索/打分的
>   累加顺序只影响浮点舍入；auto NumLevels 与训练侧视图 LSQ 尚未复刻，
>   详见 `HALCON_VS_OURS.md`。

> 2026-11-08 第十七轮（scaled/aniso 网格与 auto levels）：
> - **MinContrast 语义**：`CreateParams.minContrast < 0` = auto，
>   `>= 0` = 字面值（0 就是 0）。`matchTest` 默认 0、`--min-contrast auto`
>   走 auto；221 与 `halcon_ref` 的 `MinContrast=0` 口径终于一致。
> - **创建侧 auto 参数**：`autoAngleStep = acos(1-2/R²)`、上限 π/16、
>   不乘 `scaleHi`；整圈模型不再扩半步（`start=angleStart, extent=2π`）；
>   尺度/aniso 只消费第 0 层步长，粗层 2× 递推。模型头与 golden 对齐：
>   cap angle_start=0、extent=2π、step 0.007257 vs HALCON 0.007255；
>   case2 0.026687 vs 0.026566。
> - **查找侧网格**：每层用模型网格 `model.Min + idx*level.step`；
>   查询范围只映射索引（`IPComputeLevelRanges`），不再按请求区间重离散。
>   全圆 `n=round(2π/step)`；细化角度 ±1 仅整圈模型回绕；LSQ 的
>   angle/scale/aniso delta 用模型该层 step；Y 轴尺度越界检查改为
>   模型 0..n-1（与 HALCON 一致）。
> - **auto NumLevels**：`estimateHalconLevels` 复刻 0x23F3C80 的距离判据：
>   各层点集 ×2^L 回 L0、距离图、L0 点采样、
>   `S/(C·sqrt(π·Ra·Rb))>0.1` 时丢弃该层及更粗层。默认启用；
>   `SBM_HALCON_AUTO_LEVELS=0` 可回退。关键模板：cap 5、wire 4、
>   bigModel2 6、case2 4，与 HALCON 一致；brake 5 vs 3（低尺度
>   `s=min(scaleMin,anisoMin)` 预处理未复刻）。
> - **scaled 修复**：`case2 scaled 0.90 rot30` 从锁到 0.84/27.2° 变为
>   (224.0,853.0,30.76°,0.98)，与 HALCON 一致；case2 6 个 scaled/aniso
>   场景全 ok；test_scale_rot 4/4。
> - **221 最终**（HALCON 网格 + auto levels + 字面 MinContrast）：
>   recall **63.97%**（旧 61.03%），matched 348，accurate 199，
>   precision 52.73%，mean pos **1.21px**，mean angle **0.99°**
>   （剔除 Dst10 0.20°），find **4103ms**，0 error。
>   find 比旧基线慢 70%，主要是粗层模型点数/角度视角数增加。
> - **1105**（180° 对称，平均/中位）：bigModel1 0.34°/0.19°、
>   bigModel2 0.38°/0.27°、bigModel3 1.11°/1.06°、bigModel4 2.78°/1.59°；
>   bigModel2 找到 50 个（HALCON 46）。
> - **仍未闭环**：cap_s090/r25 宽尺度范围下粗层峰偏 1–2 个粗层像素，
>   5×5 细化窗覆盖不到真峰；brake 低尺度层数与模型点提取；HALCON 的
>   hysteresis 段长门限（hyst>>l）；视图偏移逐轴取整。按用户要求不做
>   7×7 窗口/候选 bin 等经验补偿。

> 2026-11-08 第十八轮（min_size + 图像版 auto NumLevels）：
> - **min_size（Contrast 第三项）**：`sub_1823D7100` 在细化后按 8 连通段过滤：
>   段面积 `< (min_size>>L)` 或无 `>=high` 像素的段丢弃。自动值来自
>   `sub_1823F3820`（0x23F3820）：L0 细化区域分段、按面积升序累计，
>   取累计首次 `>=3%` 的段，`min_size = 前一段面积+1`（下限 4）。
>   探针实测 cap 4、wire 5、bigModel2 10、case2 4，与我们 3/4 条公式一致
>   （wire 因 auto Contrast low 偏差得 4）。
> - **auto NumLevels 完整复刻**：图像按原始 sRow/sCol 缩放；对比度/min_size
>   用等效尺度规则；`IPThresholdToRL` 逐层 `min_size>>L`；回放大用
>   **像素中心** `r·2^L+2^(L-1)` 单像素（不是块放大）；`HRLDistanceTransform`
>   的 int4 chamfer-3-4 已用公开 `distance_transform` 逐值复现；判据
>   `S/(C·Rgeo)>0.1`。8/8 模板层数一致（cap 6、cap@0.8 5、bm2 6、wire 4、
>   case2 4、brake 5、brake@0.3 3、合成十字 5）。
> - **点数验证**：bigModel2 各层 **609/304/151/75/36/16** 与 HALCON 逐层
>   完全相同；case2 581/283/121/42 vs 584/284/131/54；wire 771/397/182/70
>   vs 777/390/172/61（auto Contrast low 1 vs 17）。
> - **selftest**：缩放合成图恢复 0.8496/0.9973（PASS）；ground truth 5/5；
>   25 模板 MinContrast 25/25。
> - **221**：recall **64.71%**、matched **352**、accurate 198、precision
>   53.17%、mean pos **1.19px**、mean angle 1.28°（剔除 Dst10 0.18°）、
>   find **7210ms**（HALCON golden 6873ms）、0 error。
> - **仍未闭环**：cap_s090/r25 粗层峰偏；wire 的 auto Contrast low；
>   视图偏移逐轴取整；候选管理/结果 NMS 细节。

> 2026-11-08 第十九轮（候选管理与结果 NMS 深入研究）：
> - **候选表**：`HMatchInfoList` 136B/条，主表初始 5000，追加时
>   `<5000` +5000、否则翻倍；空间哈希（单元=模型 bbox，桶内双向链
>   `+120/+128`）用于邻域去重。
> - **候选来源**：顶层 SIMD 核把过阈值 RL 游程 append 到共享表；
>   之后是**细化级联**逐层写入存活候选（第二十轮实测更正：不是每层
>   独立全图扫描）。探针实测 cap（360°/minScore 0.1）2031 条：
>   L0=2、L1=6、L2=20、L3=85、L4=912、L5=1006；rings 1770 条集中在
>   L2/L3。
> - **细化**：每候选最多 100 个 48B 视图，`IPMatchShapeRefineCandidates`
>   批量重打分，再对目标层候选做 `IPFitShapeModelLeastSquares`。
> - **结果 NMS 是条件执行**：`IPRemoveOverlappingMatches` 仅在
>   多模型/多角度段/不同层号等分支进入；单模型单段简单搜索的探针
>   捕获到 0 次调用（append 正常计数）。`MaxOverlap` 在这些路径上由
>   候选局部极大/细化阈值承担。该结论修正了旧文档“单模型也走组内 NMS”。
> - **候选配额 A/B**：`floorCand` 128→5000 后 221 recall 64.71→65.44%、
>   matched 352→356、accurate 198→200，但 find 7210→10607ms（+47%），
>   增量几乎全在 brake bike；cap_s090 仍 0（顶层仅 102 条候选，
>   配额未触发，失败在 refine L3→0）。默认保持 128/800，不做盲调。
> - **cap_s090 根因证据**：HALCON scaled find 在 L4 append 339 条、
>   **L3 4 条**（细化级联）；真值候选是 L3 的 (63,77,scale 0.9333)，
>   放大 8 倍 =(504,616)，与最终 (503.46,617.05) 一致。我们的顶层
>   候选 (32,40) 映射到 L3 的 5×5 窗是 col 78..82，真候选 col=77 差
>   1 列，所以 `refine L3→0`。第二十轮更正：HALCON 的 L3 候选来自
>   L4 候选 (30,38) 的细化，不是独立扫描；更根本的差异是双方
>   **L4 分数面的局部极大位置不同**（模型点集/归一化），见第二十轮。
> - **视图偏移 A/B**：两轴 round 在 auto levels 修复后 selftest 已 PASS，
>   221 recall 62.13%、accurate 232、mean pos 0.89px、find 6327ms
>   （当前 64.71%/198/1.19px/7210ms）；两轴 floor selftest FAIL。
>   两轴 round 精度更好但召回下降，未用 HALCON 视图 16B 记录闭环，
>   默认仍保持“行 round/列 floor”。
> - 完整对照、探针数据与后续 P0/P1/P2 建议见
>   `matching/HALCON_CANDIDATES_NMS.md`。

> 2026-11-08 第二十轮（候选级联与逐层阈值闭环）：
> - **候选生命周期更正**：候选不是每层独立全图扫描，而是
>   顶层全图扫描 + 细化级联。新增 `0x2390660` 拷贝入口和
>   `0x23BCC40` 阈值钩子后测得 cap_s090 的完整轨迹：
>   L4 append 339 → L3 copy 4 → L2 copy 1 → L1 copy 1 → L0 copy 1，
>   最终 (503.456,617.049,score 0.9213)。
> - **逐层阈值闭环**：`s_l = MinScore·(0.9+0.1·Greediness)^l`，
>   l 为 0-based 层号。探针抓到细化阈值 0.2910897 (=0.3·0.99³)、
>   0.29403 (=0.99²)、0.297 (=0.99¹)、0.3 (=0.99⁰)；
>   三个模型的顶层最小 append 分数与 `0.3·0.99^(L−1)` 误差 < 1e-4。
>   即 `Greediness.analysis.md` 长期未闭环的 x/y 身份是
>   **x=MinScore、y=Greediness**。
> - **cap_s090 判定修正**：L3 的 (63,77) 来自 L4 候选 (30,38) 的细化；
>   双方 L4 分数面的局部极大位置不同（HALCON：
>   (30,38)/(32,42)/(48,13)/(50,34..42)；我们：(32,25)/(32,34)/
>   (32,38)/(32,40)），网格完全相同（54 角度×2 尺度）。
>   根因在模型点集/打分面，不是候选层数。
> - **实现**：`shapeMatch.cpp` 顶层阈值改为
>   `MinScore·(0.9+0.1·Greediness)^(NumLevels−1)`（去掉 0.30 钳制），
>   细化目标层改为 `s_l`，且 best ≤ s_l 的候选不再向下传递。
> - **四关**：selftest PASS；ground truth 5/5；221 recall 64.71%、
>   matched 352、accurate 198、mean pos 1.19px 不变，
>   precision 53.17→52.85%；find 7046ms（重复 8308ms，环境噪声，
>   基准 7210ms）；逐案 33 reg / 45 imp（1105 bigModel1 matched+15、
>   bigModel2 matched+30）。
> - **未闭环**：细化窗口中心/坐标映射的 ±1px 偏移
>   （rings L3→L2 距离 0 占 92%，cap L4→L3 出现 (3,1) 偏移）；
>   候选表空间哈希的逐层去重细节；cap_s090 的分数面差异。

> 2026-11-08 第二十一轮（LSQ 分数语义 + brake bike 聚焦）：
> - **HALCON 的 LSQ 只更新位姿，不改分数**：调用点只传
>   row/col/angle/scale/aniso，不传 +56；探针验证 cap_s090 的
>   L0 候选分数 `0.921259` = golden `0.921259339`，brake bike 01 的
>   `0.6998` = golden `0.699809447`。
> - **实现**：删除 `scoreContinuous` 连续重打分；输出 = LSQ 位姿 +
>   该层离散候选分数（`shapeMatch.cpp` 最终亚像素段）。
> - **A/B（221）**：matched 352→350、accurate 198→**200**、
>   mean pos 1.19→1.22px、mean angle 1.28→1.30°、
>   **mean dscore 0.0203→0.0032（约 6 倍）**、find 同量级；
>   brake bike matched 4→**6**、bigModel1 matched 38→34。
> - **brake bike 根因（探针 + 分数对照）**：
>   - 模板是刹车盘中央轮毂的 450×450 局部裁剪（白孔 + 弧边），
>     在整盘上有大量近简并的弧对齐位置；
>   - HALCON 3 层、角度步长 0.007157403，与我们的 3 层一致；
>     顶层 append 79,902 条（s=0.3·0.99²），细化 L2→L1 35,339、
>     L1→L0 仅 58 条（层间去重后），最终 3 条；
>   - 我们的顶层 70k、NMS 后 37k、配额 3.2k、L1 2k、L0 1.3k；
>   - 所有 HALCON 位姿都能在我们的最终列表中找到（bike01 H1
>     同名位姿在列；bike06 H1 最近距离 0.2px），但同一位置的
>     分数差 3–7%，导致近简并排序不同；
>   - 两轴 round 视图偏移的复测没有一致改善（bike01 部分位姿更近、
>     部分更远），默认仍保持行 round/列 floor。
> - **注入实验（2026-11-08，已更正）**：最初在受限角度/尺度下注入
>   HALCON 点表得到 0.7273≈0.7269，但受限范围的 create 参数会改变模型
>   （层数/网格），实验无效。用**完整 benchmark 参数**重做：
>   - 我们的点：top-1 `(286.84,259.27,133.11°)` 0.7070；
>   - 注入 HALCON scaled 点表（L0 561/L1 359/L2 165）：top-1
>     `(286.89,259.09,131.43°)` **0.7198**，位姿不变；
>   - HALCON 自身：top-1 `(255.85,280.26,88.31°)` 0.7181。
>   同姿势分数对照（HALCON 的 L0 记录）：
>   HALCON H1(256.0,280.0,88.15°,0.44)=**0.7181**，
>   我们 0.6708（−0.047）；HALCON (287.2,259.0,131.83°,0.3)=**0.6759**，
>   我们 0.707–0.720（+0.03~0.04）。分数差随位姿/角度变号、量级
>   0.01–0.05，**不是点表**（完整模型注入只 +0.013、位姿不变）。
> - **默认路径不预生成视图（运行时确认）**：`byte_183CAD600=0`；
>   benchmark 参数创建 brake 模型时 `IPShapeModelGenerateView` 只被调用
>   9 次（3 层 × {0,±step}，scale=1，dRow..dAniso 全 0）。搜索按需旋转
>   点集（与我们的 makeView 同架构），“训练期视图 LSQ”不参与默认 find。
> - **查找侧取整公式已反编译**：`sub_1823A7180`（IPMatchShape.c:5437/
>   5725）用 `cvtps_epi32(rotated − 0.5)`，两轴 floor。我们当前是
>   行 round/列 floor，且模型点坐标差逐层平移 δ_l=1−0.5/2^l。
> - **帧对齐 A/B**（点 +δ_l、两轴 floor）：ground truth 5/5，brake bike 06
>   第 2 名与 HALCON 对齐（0.6535@273.37,530.66,123.20° vs
>   0.6490@273.31,530.82,123.27°），但 selftest 角度项 1 项失败、
>   #1/#3 仍不同 → **未采用**，默认维持原状。
> - **下一步**：继续闭环“模型点坐标帧 + 取整”的精确组合（先解释 selftest
>   角度失败，再决定是否切换），而不是复刻视图 LSQ。
> - 四关：selftest PASS、ground truth 5/5、221 见上、1105
>   bigModel1 34/12（原 38/15）、bigModel2 31/12（不变）。

> 2026-11-08 第二十二轮（NumMatches 逐层配额 + 最终层空间合并）：
> - **rings_and_nuts 根因**：不是结果 NMS，是 HALCON 把 NumMatches 当
>   **搜索预算**。同一模型/参数下 n=10 只返回 4 条、n=100 返回 21 条、
>   n=0 返回 27 条；n=10 与 n=100 的 L3 顶层扫描（982）和 L2 细化（748）
>   完全相同，差异从 L2→L1 开始（22 vs 218 条继续细化）。
> - **反编译规则**（`sub_1823906A0` / `sub_1823A1580`）：候选表按
>   (level, score 降序) 维护，每次插入后若该层块 > NumMatches，取第
>   NumMatches 名分数 × **0.8（level>1）/ 0.9（level≤1）** 作 cutoff 截断；
>   完全同位姿记录跳过。运行时读到配额数组就是 NumMatches（10/100）。
> - **数值验证**：把探针抓到的 HALCON 候选流按上述规则重放，L2
>   22/22、218/218，L1 18/18、139/139，四组全部精确一致。
> - **最终层合并**：L0 记录链入空间哈希，同一桶（3×3 邻域）只保留
>   最高分。桶单元观测 model1 L2=17、model2 L2=27；L0 的 17 条候选 →
>   4 条（golden 4 条）、91 条 → 21 条（golden 21 条）、model2 16 → 2。
> - **实现**（2026-11-08 起默认；`SBM_HALCON_QUOTA=0` 回退）：逐层细化后
>   按粗候选顺序做增量分数带配额（含精确位姿去重）；最终层用模型 top-1
>   层包围盒做桶邻域保留最高分，再按 NumMatches 兜底。
> - **四关**：selftest PASS（开关两态）、ground truth 5/5、221
>   **extra 316→194（−122）、precision 52.55%→64.21%（+11.7pp）**、
>   matched 350→348、accurate 200→201、recall 64.34%→63.97%、
>   find 8859→8344ms、0 error；默认态复跑数字完全一致（find 5820ms）。
>   1105（221 套件 n=200）bigModel1 matched 34 不变/accurate +1/
>   extra −28，bigModel2 matched 31→33/missing −2/extra −25。
> - **rings model1 自身反而变差**（10→1，golden 4）：我们的顶层候选在
>   对称位置的角度多样性高于 HALCON（12 个不同 L2 角度 vs 6），
>   L2 块的前 10 名全是 A 簇，cutoff 抬高后 B 簇被剪。修这个需要对齐
>   顶层候选的逐视角局部极大/角度收敛，属于候选生成侧，另开一轮。
> - 1105 的 n=50 抽查：bigModel1 matched 33→34、bigModel2 26→24
>   （ours_n 与 HALCON 一致都是 46）；基准配置 n=200 两项均改善。

> 2026-11-08 第二十三轮（速度：有效位置范围 / 梯度 padding / 候选 NMS）：
> - **HALCON 默认 border_shape_models=false**：模型必须完整落在图像内，
>   只有显式打开 `set_shape_model_param(...,"border_shape_models","true")`
>   才搜索部分出界位姿（文档原文；case0 的模型大于图像，HALCON 1.7ms
>   返回 0 条）。我们此前固定扫 1..rows-2 全图，模型大于图像时白扫。
> - **有效范围必须用视图的实际整数偏移包围盒（旋转后）**：评分核按
>   `offR = cos·row − sin·col` 取梯度，45° 时未旋转的模型点包围盒会
>   低估约 1.4 倍，读到图像外（pad=24 的崩溃即此原因，用
>   `SBM_CHECK_READS` 定位）。`View` 现在记录 minR/maxR/minC/maxC。
> - 顶层逐视角按自己的偏移包围盒扫描；细化/亚像素按候选视图的偏移
>   包围盒钳制（不再用“最小尺度并集”，避免大尺度候选停在只对小尺度
>   有效的位置）。
> - **梯度 padding**：从“模型半径×最大尺度+16”（L0 可达几十 MB、逐行
>   复制边缘）降到 16；范围收紧后评分核最多读到图像外 ~7px。
> - **顶层候选 NMS**：`unordered_map+vector` 换成扁平网格 + 紧凑节点，
>   内层改为整数判定（位置 ±1px、角度/尺度索引 ±1）。各向同性时旧实现
>   的 aniso 检查容差是 0（scaleC 复用 scaleR），实际要求尺度索引完全
>   相等——用参照实现逐候选对拍后精确复刻。
> - **四关**：selftest PASS、ground truth 5/5、221 **find 5820→3620ms
>   （−38%）**、extra 194→174、matched 348→349、accurate 201→202、
>   precision 64.2→66.7%、recall 64.15%、0 error；1105（n=200）
>   bigModel1 extra −3、bigModel2 accurate+1/extra −2；n=50 抽查
>   bigModel1 matched 34、bigModel2 26→24（少 1 个边界实例）。
> - 典型：case0 94→3ms（HALCON 1.7）、wafer mirror 01->04 118→5ms
>   （HALCON 1.9）、pcb_focus 5.4→2.0ms（HALCON 1.9）、
>   brake bike 04 264→150ms（HALCON 585）。

> 2026-11-08 第二十四轮（速度第二轮：大图灰度直读 / AVX2 灰度 / 候选 NMS 扁平化）：
> - **现象**：1105（4096×3000）bigModel1 360° find 71ms、bigModel4 116ms；
>   Dst10/Src10（3648²，0–360°）212ms。HALCON 同参数 58 / 159 / 342ms；
>   10-25 构建（更早的版本）74 / 105 / —。用户反馈"以前 ~10ms、现在 70–80ms"。
> - **归因 1（+34ms，只有命令行/脚本链路）**：`matchTest` 用 `IMREAD_COLOR`
>   读 8 位灰度 BMP（1105 与 Src10 都是 bpp=8），先展开成 BGR，再由
>   `toGray` 按 HALCON 整数公式转回灰度。该公式自 2026-11-07（5b5eb7b）
>   起是逐像素标量实现，13MP 固定 ~35ms。灰度图 R=G=B 时公式恒等于原值
>   （(9797+19234+3735)·g+0x4000 >> 15 ≡ g），所以直读 8 位单通道与旧链路
>   逐像素一致；`MatchTool` 本来就是 `IMREAD_GRAYSCALE`，没有这笔开销。
> - **归因 2（~80ms）**：顶层候选 NMS 在 13.6 万候选（0–360°、MinScore 0.3、
>   环件）时：`std::sort` 6ms + 邻域链 27ms + `countCells` 5ms +
>   `pickByPosition` 19ms。后两者是 `unordered_set`/`unordered_map` +
>   每个 bin 一个 `vector<int>`（7.9 万次小堆分配）。
> - **修改（输出逐条保持不变）**：
>   1. `matchTest` 对 8 位单通道图直接 `IMREAD_UNCHANGED`（`imreadGrayFast`），
>      其它格式仍走 `IMREAD_COLOR`；
>   2. `rgb1_to_gray` 的整数公式改 AVX2（每批 8 像素，3/4 通道各一套
>      `pshufb` 解交织），随机彩色图与标量逐像素对拍 0 差异；
>   3. `countCells`/`pickByPosition` 改扁平网格 + 计数排序，bin 编号顺序与
>      轮转输出顺序和旧实现完全相同；
>   4. 顶层 NMS 在 2^k 网格单元内再按"精确整数像素"分桶：|Δrow|,|Δcol|≤1
>      由桶地址保证，链上只剩同一像素的角度/尺度副本（长度有界）；
>      接受/拒绝判据与旧链表实现逐条等价。
> - **四关**：selftest PASS、ground truth 5/5、221 **find 3301→2601ms
>   （−21%）**，matched 349、accurate 202、extra 174、ours_n 523、
>   precision 66.73%、recall 64.15% **与上一轮完全相同**，0 error。
> - **单点（同参数，ours / HALCON）**：1105 bigModel1 35.5 / 57.9ms、
>   bigModel4 62.1 / 159.0ms、Dst10/Src10 14 角度 n=200 39.9 / 27.5ms、
>   Dst10/Src10 0–360° n=200 61.9 / 63.6ms。10-25 构建在同三条上是
>   74.0 / 104.7 / 53.8ms —— 现在比旧版和 HALCON 都快（14 角度小图仍
>   慢 1.45 倍，差在梯度/顶层内核）。

> 2026-11-08 第二十五轮（NumMatches=0 语义修正）：
> - **现象**：用 HALCON 原始参数
>   `create_shape_model(Model,'auto',-3.14,6.28,'auto','auto','use_polarity','auto','auto',ID)`
>   + `find_shape_model(Image,ID,-3.14,6.28,0.5,**0**,0.5,'least_squares',0,0.9,...)`
>   在 Dst10/Src10 上 HALCON 返回 **161** 条，我们只有 159。
> - **根因**：最终层空间桶合并没有挂在 NumMatches 上。HALCON 的
>   `if (a13 > 0)`（a13 = NumMatches）守卫的是**整个候选管理**
>   （逐层分数带配额 + 最终桶合并）；NumMatches=0 时直接返回全部
>   过阈值候选。
> - **修改**：`if (sbmHalconQuota() && numMatches > 0)`。
> - **验证**：n=0 时全圆与 -30..60 两个角度窗，两边都是 **161**；
>   n=200 全圆两边都是 **154**。221 套件没有 n=0 用例，指标不变；
>   selftest PASS、ground truth 5/5。
> - **余留**：n=200 + 窄角度窗 -30..+30（extent 60） 仍是 148 vs 152（4 条被 L1
>   配额带剪掉、1 条被最终桶合并吃掉），详见
>   `HALCON_CANDIDATES_NMS.md` §9.6 第 5 条；需要重新抓 HALCON 在
>   该场景的候选流才能继续对齐。

> 2026-11-09 第二十六轮（最终层合并加位置判据 / test/1109 剃刀用例）：
> - **现象**：`test/1109/razors_model2.png`（21×49）在 `razors2.png`
>   （480×640）上、MinScore 0.9、全圆：HALCON n=0/50/200 都返回
>   **24** 条；我们 n=200/50 只有 **14** 条（"基本找不到"），n=0 为 24
>   条但角度抖动 ±3.5°（HALCON ±0.8°）。
> - **根因（n>0 少 10 条）**：最终层空间桶合并只按"桶索引 3×3 邻接"
>   判断，没有位置距离判据。该模型合并单元 = top-1 层包围盒
>   18.65×36.44，剃刀列间距 48px，相邻桶会把相邻目标误合并：30 条
>   候选 → 14 条。n=0 不做合并 → 24 条，与 HALCON 一致。
> - **修改**：`halconFinalBucketMerge` 在桶邻接之外增加位置判据
>   |Δrow| ≤ cellH 且 |Δcol| ≤ cellW（桶只是哈希搜索范围，判同需要
>   位置落在同一单元尺寸内）。
> - **验证**：剃刀 n=0/50/200 全部 **24 = HALCON 24**；221 全量
>   matched 349 不变、accurate 202→203、extra 174→173、
>   precision 66.73→66.86%、0 error（1105 bigModel1 ours_n 81→80 =
>   HALCON 80；src_dst Dst4 matched +1/extra −1）；selftest PASS、
>   ground truth 5/5。
> - **代价**：Src10 全圆 n=200 154→157（HALCON 154，多 3 条；这 3 条
>   是位置 >1 个单元外的孤立候选，HALCON 的候选流里没有）。
> - **未闭环**：
>   1. 模型层数：razors_model2 我们的 auto NumLevels=2、HALCON=3。我们的
>      `estimateHalconLevelsImage` 在 L=2 给出 crit=0.1093（阈值 0.1），
>      差一点没进第 3 层；强制 3 层后 razors 23 条（HALCON 24），
>      说明层数不是主因，但仍需 oracle 校准。
>   2. 角度稳定性：HALCON 建模时对每个预生成视图做 LSQ 校正，我们没有；
>      剃刀真角 180.4° 正好落在两个 5.2° 网格点（177.4/182.6）中间，
>      分数面沿角度近乎平坦，二次曲面插值被噪声主导。当前
>      `least_squares` 与 `interpolation` 输出完全相同（点到线 ICP 已于
>      11-07 按"HALCON 无此级"删除）。
> - 更正（2026-11-09）：**“训练侧逐视图 LSQ”不在 HALCON 默认查找路径里**
>   （`byte_183CAD600=0`，建模时 `IPShapeModelGenerateView` 只被调用 9 次
>   且校正量全 0），不能拿它当角度问题的修复方向。角度差异的真实来源是
>   模型点集（见第二十七轮）。

> 2026-11-09 第二十七轮（1109 剃刀：模型点提取探针，结论未采用）：
> - 新探针 `_work/noise_probe/dump_extract_masks.exe`：钩 halcon.dll 的
>   `IPB3SobelXYNMS`(0x18f7860) / `IPU2SobelXYNMS`(0x18f7d20) /
>   `IPThinning`(0x27de500)，把建模链路的 RL 区域 dump 成 PGM；
>   `SBM_MASK_PLANES=1` 时连幅值/gx/gy 平面一起 dump。
> - 反编译确认 HALCON 建模点提取（`sub_1823D7100`，IPMatchShape.c:31347）：
>   `HRLClipp(region,1,1,H-2,W-2)` → `IPLRLThresh/IPU2RLThresh` →
>   `IPB3SobelXYNMS`（uint16 幅值平面、对角系数 724/1024）→ `IPThinning`。
> - 两个此前未对齐的细节：1) 图像最外一圈梯度为 0（区域先裁掉 1 像素、
>   梯度 tmp 图初值 0）；2) NMS 比较的是**截断取整**的 uint16 幅值，
>   不是 float hypot。补上这两点后，剃刀模板 L0 的 NMS 输出与 HALCON
>   **逐像素相同**（122 px），细化 103 px 相同；模型点 L0/L1/L2 =
>   102/44/15（HALCON 103/44/15），auto NumLevels 也变成 3（与 HALCON 一致）。
> - 但把这套模型点接回查找侧会整体回归：221 matched 349→328、
>   recall 64.15→60.29%、precision 66.86→63.69%（60 个用例变化）。
>   根因是模型点相对参考点仍差 +0.5/层的帧：给粗层补 +0.5 后 1109 在
>   MinScore 0.9 下能找全 24（= HALCON），但 221 仍是 matched 328；
>   完整 +0.5 还会让合成真值掉到 2/5。故**未采用**，代码已回退。
> - 结论：模型点集“更忠实 HALCON”不等于整体更准——查找侧的采样帧/
>   金字塔偏移是按旧点集标定的，换点集必须连同查找侧一起重新标定。
>   1109 的条数问题仍由第二十六轮的“最终层合并加位置判据”解决
>   （n=0/50/200 都是 24 = HALCON 24）。

> 2026-11-09 第二十八轮（两套坐标系对齐：模型点 +0.5 / 参考点重心 / 两轴 floor）：
> - **坐标系解释（用户提出、反编译证实）**：
>   1. 模型点 = **像素中心坐标系**（`IPMatchShape.c:32150`：
>      `p.x = contour_col + 0.5f; p.y = contour_row + 0.5f`），与
>      `area_center`/`points_foerstner` 的约定一致；
>   2. 模型参考点 = **区域重心**，由 `HRLCalcArea` 在 RL（像素左上角）
>      坐标系给出（`IPFinishShapeModelSub` 的 a5/a6；21×49 模板实测
>      (10,24) = (w-1)/2）。
>   两者混用，模型点相对参考点天然带 +0.5——这就是第二十七轮量到的
>   “每层差 +0.5”的来源，也是 1109 剃刀点集差异的根。
> - **必须一起切的三处**（单切任何一处都不自洽）：
>   1. 模型点改像素中心：`nr = r + 0.5 + uy*t`；
>   2. 视图偏移取整改**两轴 floor**（HALCON `cvtps(x−0.5)`）；
>   3. 建模 NMS：图像最外一圈梯度置 0（`HRLClipp(region,1,1,W-2,H-2)`）、
>      幅值比较用 uint16 截断（`floor(mag)`）。
> - **四关**：selftest PASS、合成真值 5/5、221 **matched 349→368、
>   accurate 203→285、extra 173→140、recall 64.15→67.65%、
>   precision 66.86→72.44%、ok/warn/fail 104/57/60→120/42/59、0 error**；
>   1105 bigModel1 matched 33→49 / accurate 13→41、bigModel2 accurate 13→25；
>   1109 剃刀 n=0/50/200 全 24 = HALCON，位置差 0.01/0.04px，
>   角度 mean 1.04° / max 3.11°（原 1.33°/3.50°）。
> - **代价**：221 find 2054→2751ms（采样帧变化后顶层候选略增），后续可再优化。
> - 说明：2026-11-08 单独测“两轴 floor → selftest FAIL”是模型点仍在
>   左上角坐标造成的错配；与 +0.5 配套后通过全部四关。

> 2026-11-09 第二十九轮（auto AngleStep 用区域半径 + 第 0 层角度网格对齐）：
> - **根因**：`create_shape_model(-3.14, 6.28)` 在 HALCON 里会变成
>   `start=-π, extent=2π, n=70, step=2π/70`（`get_shape_model_params` 实测），
>   网格 `-180° + k×5.1429°` **恰好含 0°/±180°**；旧实现按“非整圈扩半步”
>   得到 `start=-182.5°, step=5.29°`，0/180 都落在两格之间，1109 底排
>   对象只能锁到 177.25°，LSQ 也拉不回 180°，角度差约一个步长。
> - **反编译语义**（`IPMatchShape.c:28946-29075`，`DiscretizeRange` 角度分支）：
>   1. 第 0 层网格对齐：`off = fmod(start, step)`（负起点 `fmod+step`），
>      start/end 一起下移；|off|≈0 或 ≈step 时不处理；
>   2. 对齐后非整圈**补一个采样点**（`++n; end += step`）；若 extent 因此
>      越过 `float(2π)`，提升为整圈：`--n`、`step=2π/n`、
>      用**原始**起点按新步长重新对齐、`end=start+2π`。
>   上层步长仍从名义 step0 逐层翻倍，不参与对齐。
> - **auto 步长的 R² 来源**（`IPCheckShapeModelParams`，`IPMatchShape.c:36195-36430`）：
>   R² 走**区域像素 RL**（模板阈值/NMS/细化链路），中心是
>   `(center+0.5)/2^l-0.5` 后**四舍五入到整数**。旧实现用最终模型点，
>   razors 少算被细化掉的边缘像素（R²=474.8 vs 481），步长差 0.66%，
>   刚好把 n 从 70 推到 69、丢掉了整圈提升。改用第 0 层细化区域像素 +
>   取整圆心后，razors/bigModel1/sq200 的 `angle_step` 与 HALCON
>   **逐位相同**（0.091223778 / 0.014958873 / 0.072515831），model1 差 1e-7。
> - **四关**（相对第二十八轮）：selftest PASS、合成真值 5/5；
>   221 **matched 368→378、accurate 285→292、missing 176→166、
>   recall 67.65→69.49%、precision 72.44→72.69%、ok/warn/fail 120/42/59 不变、
>   0 error**；1105 bigModel1 accurate +36、bigModel2 +23；find 2751→2680ms
>   （回到基线）。1109 剃刀与 HALCON 配对 24/24：|Δangle| mean 2.40→0.62°、
>   max 5.57→2.85°，|Δpos| mean 0.475→0.138px，分数与 HALCON 对齐
>   （0.9994 vs 0.9995）；n=0/50/200 仍都是 24。
> - **未闭环**：auto ScaleStep/AnisoStep 的 R² 口径。反编译公式是
>   `2/√R²`（同一 R²），但 HALCON 实际公布值对不上：bigModel1 是
>   `2/R` 的一半、razors 是 0.1（对齐到范围整数分）、model1 又用
>   R≈275 的整数值。**不猜**，本轮只把角度改到区域口径，尺度/aniso
>   仍用模型点口径（221 的 scaled 用例无状态回归）。另：两例
>   `brake part 01/08` 在 MinScore=0.3 下由“命中但超差”变为未命中
>   （warn→fail），HALCON 同参数也是 0 命中，属边界翻转。

> 2026-11-09 第三十轮（auto ScaleStep/AnisoStep 探查：视图质量校验）：
> - 新探针 `_work/noise_probe/dump_auto_steps.exe`（钩
>   `IPCheckShapeModelParams` RVA 0x23e4620）直接 dump angle/scale/aniso
>   三个步长数组与 `radiusPerLevel`。
> - 估计阶段（`IPMatchShape.c:36195-36430`）：
>   `scaleStep[l] = 2/√R_l²`、`anisoStepRow[l] = √2/√rowR_l²`、
>   `anisoStepCol[l] = √2/√colR_l²`，R_l 是**第 l 层区域像素**到取整原点的
>   半径（与角度同源）。
> - 模型头的 auto 步长随后被**覆盖为第 0 层离散后的有效步长**
>   （`IPMatchShape.c:29201-29204`：`if (scaleAuto) model->scaleStep =
>   level[0].scaleStep`；aniso 同理），所以 `get_shape_model_params` 返回的
>   是 `range/n` 的量化值；显式步长则原样保存（探针已验证）。
> - 决定性的第二步：`sub_1823E7D60`（IPCheckShapeModelParams 末尾调用，
>   0x23e7d60）对每个自动轴做**视图质量校验**：在名义位姿 **±半个离散步**
>   生成视图——即相邻两个离散视图的中点。`view_probe` 实测 sq200
>   （L=3，scaleStepOut[0]=0.0725）：L0 用 ±0.03625、L1 ±0.0725、L2 ±0.145，
>   即 `step0·2^(l−1)`；scale 校验只变 scale 轴、aniso 校验只变 aniso 轴，
>   另有 angle=0 的基准视图。视图与模板层图像按 `Σ|cos|/N`（阈值取
>   MinContrast）打分；任一层同轴样本 **< 0.85** 就把该轴**全部层的 auto
>   步长数组减半**并重新离散/校验。
> - 注意：估计数组的**第 1 层以上只用于校验**，模型仍只消费 step0 并按
>   `2^l` 标称翻倍（与之前“只消费 step[0]”的结论一致）。
> - 实测触发矩阵（与尺度范围无关）：brake_part01 **L1** 就减半、wire L3
>   （角度+尺度）、wafer_dies/rot L4、pcb_focus L5、bigModel1 L5、model1 L6、
>   sq200 L4。所以 HALCON 公布的 auto scale step 常是 `2/R` 的一半，
>   不是公式错。
> - 视图 16B 点记录的实际布局（本轮修正）：`{int32 亚像素残差(16.16),
>   int16 row, int16 col, float dRow, float dCol}`，位移是**整数偏移**、
>   亚像素残差单独存；`ref≈(-0.5,-0.5)·scale` 是像素中心/左上角的半像素
>   修正。缩放视图的点确实按位姿缩放（sq200 s=1.03625 时偏移到 ±21），
>   即校验视图就是“位姿视图”，与基准层图像比较。
> - 复现尝试（已回退）：先按 ±1 个离散步做“旋转点集”打分（bigModel1 L5
>   缩放 0.92–0.99），后按 `IPBImageTransform` 语义实现“变换层图像→
>   Sobel/NMS/细化重提取→按 ref 打分”。我们的重提取版本在合成方图 L0
>   的中点样本分数 0.998/0.973（与 HALCON 不触发一致），但在 bigModel1
>   L5 的中点仍 ≥0.9（HALCON 却减半），触发矩阵对不上；差异集中在 ref
>   半像素配准与每层梯度阈值口径。为避免猜参数，**校验实现已回退**，
>   scale/aniso 仍用模型点半径（与已验证的 221/1105 行为一致）。
> - 影响评估（回退依据之一）：把 scale/aniso 改成区域半径/减半的等价
>   实验里，221 的 matched/accurate/recall/precision **完全不变**，只把
>   find 从 ~2.7s 拉到 ~4.1s。也就是说该开放项目前只影响视图密度/耗时，
>   不影响套件精度，优先级低于角度/位置项。
> - 下一步（正确的闭环方式）：再用 `view_probe` 抓一次 bigModel1 L5 的
>   校验视图记录（点在层图像里的绝对索引/ref），把我们的“变换图像重提取”
>   与 HALCON 的点集逐点对齐后，再决定是否启用校验。

> 2026-11-10 第三十一轮（Contrast 数值语义探针 + 1109 右上角 LSQ 角度）：
>
> **A. Contrast：单值 = lo=hi，数值 0 是字面零，不是 auto。**
> 用 `dump_model_points.exe`（钩 `IPShapeModelExtractLevelPoints`，本轮加了
> Contrast 实参）在 bigModel2 上实测 HALCON 20.11：
> `'auto'` → lo=52/hi=102/min_size=10、L0=609 点；`0` → lo=hi=0、min_size=0、
> L0=40515；`26` → 26/26、952；`52` → 52/52、644；`[30,60]` → 30/60、660；
> `[30,60,20]` → 30/60/20、609。
> 旧实现有两处偏差：① 单值拆成 `high=v, low=v/2`，low 阈值减半；
> ② 0/0 被当成 auto。已在 `CreateParams` 加 `contrastAuto`（默认 true），
> `--contrast auto` 走估计、数字（含 0）走字面值；单值统一 lo=hi=v。
> 修正后：auto 的 52/102/10 与 609 点与 HALCON 完全一致；26→946（HALCON
> 952）、52→643（644）；0→41736（40515，零阈值下的提取/优化细节差异）。
> MatchTool 的 Contrast 数值框仍保留 0=auto 的界面约定（未指定时），
> 正数单值同样改为 lo=hi。→ `HALCON_VS_OURS.md` §2.1b。
>
> **B. 1109 razors 右上角角度 -2.266° vs HALCON +0.684°。**
> 复现（razors_model2 模板、razors2、score 0.9、整圈、auto Contrast/
> MinContrast）：两边都找到 24 个，右上角 (row≈64,col≈605) 的离散分数
> 0.996381 vs 0.996391。`SubPixel='none'` 时两边 24 个的整数位置、离散角度
> 与分数**完全对齐**（分数差 ≤2e-5），说明粗搜/逐层细化/离散角度没有问题。
> 差异全部来自亚像素 LSQ：该候选的 27 个样本里，中心位置沿角度轴的三个
> 分数是 `0.986902 / 0.996380 / 0.861506`（-1/0/+1 档，档距 0.09106 rad
> = 5.217°），+1 档明显偏低，逐轴抛物线给出 Δangle=-0.434 档 → -2.266°；
> N-D 二次曲面解为 (-0.623, -0.216, -0.107)，|Δcol|>0.501 触发兜底。
> 但 +1 档视角在 (row-1,col-1) 处分数有 0.994633（细 0.25° 网格实验里
> 两边的最优位置也都是 (63,604)），即该视角本身不差，是“位置-角度”强耦合
> 让固定候选点的 +1 档样本偏低。HALCON 的最终位移 (Δrow,Δcol)=(-0.38,-0.86)
> 同样超过 0.501，说明它大概率也走兜底；其 +0.684° 对应 +1 档中心样本
> ≈0.99，而我们是 0.86——差异在 find 侧 ±1 档视角的点集/取整/打分，
> 不在 LSQ 的公式（采样网格、0.501 判据、LU 回代均已按反编译对齐）。
> 本轮没有猜参数去“修”角度：要闭环需要拿到 HALCON **no_pregeneration**
> 路径下 ±1 档视图的实际点集（`view_probe` 目前只抓到 create 的 9 个
> ±半步校验视图），或者逐行复刻 find 侧的点旋转+取整+RL 打分。
> 相关但与本案无关：`fitQuadraticND` 多了一个 LDL 正定检查，HALCON 的
> `HLUDecompose` 只判奇异（9205）；本案失败于 |Δ|>0.501，未改动。

> 2026-11-10 第三十二轮（重大发现：least_squares 有**两级**亚像素）：
> 用新探针 `_work/noise_probe/lsq_probe.cpp` 同时钩住
> `IPFitShapeModelLeastSquares`（0x23D92C0）、最终处理
> `sub_1823C2820`（0x23C2820）和输出 `sub_1823C0AE0`，在 1109
> 右上角裁剪图上看到完整链路：
> - 0x23D92C0 入口 `(row=36,col=39,angle=0)`，出口
>   `(35.577684, 38.501662, -0.038865)` —— **与我们的 LSQ 结果几乎相同**
>   （我们 35.5649/38.5021/-2.2661°，角度差约 0.04°）；
> - 随后记录被复制进最终表，`sub_1823C2820` 以该 LSQ 位姿为输入，
>   输出 `(35.622791, 38.136100, +0.011932)` —— **正是 HALCON 报告的
>   MATCH**（0.6837°）；分数字段保持离散分数 0.996391。
> - `SubPixel='none'`：采样函数调用 0 次、`sub_1823C2820` 不调用，输出
>   就是整数候选 `(36,39,0)`。所以两级都只属于 least_squares。
>
> **第二级的性质**（反编译 0x23C2820，44KB）：
> - 输入记录位姿 → `HHomMat2DIdentity/Rotate` 变换模型点（16B 点表，
>   像素中心 `+0.5`），法向同变换；
> - `sub_1823CEC20` / `sub_1823CD600` 为每个变换点找最近图像边缘（RL
>   表示；后者带 max_deformation 路径）；
> - 逐点残差 `r = (P−E)·n`，法方程累加
>   `M00+=nx², M01+=nx·ny, M02+=nx·Jθ, M11+=ny², M12+=ny·Jθ,
>   M22+=Jθ², RHS+=r·[nx,ny,Jθ]`，其中 `Jθ = −y·nx + x·ny`；
>   `HLUDecompose/HLUBacksub` 解 2/3/4/5 元，更新
>   `(row,col,angle[,scale,aniso])`；调用实参里有 `3.0`（max_deformation
>   默认值）与逐轴 subpixel 标志（a37..a39）。
> - 即 HALCON 的 least_squares = **分数面二次曲面 LSQ（第一级，我们已复刻）
>   + 模型轮廓到图像边缘的迭代最小二乘（第二级，我们完全缺失）**。
>
> **影响**：1109 右上角的 -2.266° 根因不在第一级（我们与 HALCON 第一级
> 出口差 0.04°），而在缺失的第二级——它把 -2.227° 调成 +0.684°。221/1105
> 的 least_squares 位姿残差（0.2–0.5px、角度尾部）也来自这里；离散/none
> 链路仍然逐项一致。此前文档里“没有第二级 ICP”的结论作废。
>
> **下一步（未实施，禁止猜）**：逐行还原第二级的边缘查找
> （`sub_1823CEC20`→0x23CEE98/0x23D019E 的 SIMD 主体，Hex-Rays 为
> JUMPOUT/positive-sp，需反汇编）、点集来源（HALCON 动态视图 103 点 vs
> 我们 102 点）、迭代/收敛与 max_deformation 语义，再实现并用探针的
> 输入/输出逐例比对。

> 2026-11-10 第三十三轮（第二级原型：刚体 LSQ 骨架复现；razors 样本内 0.03px/0.15°，留出 case2 0.23px/0.14°）：
> - **点集来源已确认**：第二级用 `level+0x48` 的 `contourPoints`
>   （`{ModelPoint*; int count}`，16B/点 `{x,y,dx,dy}`，像素中心用
>   `+0.5` 换算）。razors L0 实测 **121 点**（含 3 度分叉点的重复），
>   不是第一级动态视图的 103 点，也不是我们去重后的 102 点。
>   `lsq_probe` 新增 `LSQ_PROBE_PTS=<前缀>` 可整表 dump。
> - **算法原型**（`_work/razor_angle/stage2_batch.py`）：从 HALCON 第一级
>   出口出发，对每个点沿其法向找**最近的局部梯度极大**（±1.2px、0.5px
>   步长、抛物线细化），以 `r=(P-E)·n` 累加法方程并解
>   `(Δrow,Δcol,Δangle)`，迭代 3 次。用探针抓到的 16 个 razors 用例
>   （覆盖 0°/180° 两排）与 HALCON 第二级输出对比：
>   **位置 RMS (0.027, 0.019)px、角度 RMS 0.150°、max 0.297°**
>   （注意：搜索参数是在 razors 上选的，这组数是**样本内**结果）；
>   作为对照，第一级直接输出在 razors 上的角度误差是 0.2–3°。
>   **留出验证**（case2，623 点模型、4 个候选，未参与参数选择）：角度
>   RMS 0.140°、max 0.223°；位置行 RMS 0.227px、最大 0.392px。说明
>   刚体 LSQ 的骨架正确，但边缘查找的细节还会带来 0.2–0.4px 的位置差。
> - **不需要额外的参考点偏移**：变换采用反编译里的 `x+0.5` / `t−0.5`
>   约定即可；早先用“全局最大 + 单次迭代”时出现的 +0.1px 行向偏差，
>   是搜索判据造成的，换成“最近的局部极大 + 3 次迭代”后两排
>   （0/180°）的位置误差同时收敛。最终统计（无任何偏移）：
>   mean (0.009,0.002,−0.040)、RMS (0.027,0.019,0.150)、max|angle| 0.297°。
> - **仍未闭环**：边缘查找的精确判据（局部极大的阈值/搜索半径/迭代次数）
>   目前是 **拟合**出来的（±1.2px、0.5px 步长、3 次迭代最接近），
>   不能据此改产品代码。调用实参里 `a36=3.0`（max_deformation 默认值）
>   与 3 次迭代是否同一含义，尚未确认。
> - IDA 对边缘查找主体 `0x23CEC79..0x23D019E` 的 Hex-Rays 反编译失败
>   （positive-sp；重建函数边界后 `decompile()` 返回 None），需要
>   反汇编级还原或更多黑盒探针。**本轮不改产品代码。**
> - 复现探针：
>   `lsq_probe.exe <tpl> <scene> 0.9 least_squares -180 360`，环境变量
>   `LSQ_PROBE_ENTRY=1`（第一级进出口）、`LSQ_PROBE_PROC=1`（第二级进
>   出口）、`LSQ_PROBE_PTS=<prefix>`（121 点表）。

> 2026-11-10 第三十四轮（第二级边缘查找：指令级确认 DDA + 局部极大）：
> 用 capstone 反汇编 `0x23CEC79..0x23D019E`（Hex-Rays 失败，见上）后确认：
> - 入口按法向分量的 |nx|/|ny| 分类，用一张 48B/方向的邻域偏移表构造
>   数字直线（DDA）上的相邻像素坐标；
> - 沿这条直线逐像素走，比较 **当前像素梯度幅值 vs 直线上前后两个邻点**
>   （`comiss` 三连），且当前幅值要大于阈值 `xmm8`/`xmm6`；
>   图像类型 0x200（int16 双平面）与 0x400/int32 走不同取幅值路径；
> - 找到局部极大后，用邻域梯度值算一个沿法向的**亚像素修正**，
>   并检查 |修正| ≤ 0.5（常量 `0x3F000000`），输出
>   `图像点 − 变换后的模型点` 两个分量到调用者的数组；
> - 阈值来自函数的第 2/3 个 double 实参（与 MinContrast/Contrast 的
>   关系待确认）。
> 这与原型（沿法向浮点采样 + 最近局部极大 + 抛物线细化）是同一算法族；
> 剩余 0.2–0.4px 的差异可归因于 DDA 的整数像素序列 vs 浮点采样与
> 亚像素修正的具体公式。**已试过**用 `round(P+t·n)` 的简单数字直线
> 替代浮点采样（±1..3px、单/双向、1/3 次迭代）：razors 最好 0.19°
> （浮点版 0.15°），case2 最好 0.05° 但 razors 变差，说明简单的
> round 序列不等价于 HALCON 的 48B 方向表 DDA。下一步需按方向表精确
> 重放 DDA 与三邻点/0.5 修正公式，再用 razors + case2 + case0 留出集验证。

> 2026-11-10 第三十五轮（第二级完全闭环并落地：边缘搜索 + 稳健刚体 LSQ）：
> 前几轮对 `0x23CEC79` 的解释不完整（真实入口是 **0x23CEC20**，前面
> 0x59 字节做参数预处理），本轮用 capstone 全函数反汇编 + IDA 反编译
> 的调用点 + 新探针 `lsq_probe_edge.exe`（包装 0x23CEC20，asm thunk
> 保存/恢复 xmm2/xmm3 以免改变行为）逐点对齐，得到完整算法：
>
> 1. **输入与变换**：位姿 `(t_row,t_col,θ)` + 模型第 0 层轮廓点表
>    `(x,y,dx,dy)`（16B/点，含分叉重复点）。点变换
>    `row = t_row − 0.5 + cosθ·(x+0.5) − sinθ·(y+0.5)`，
>    法向 `(nx,ny)=R(θ)(dx,dy)`（实测残差 ≤2e-5，打印精度）。
> 2. **内部图像平面**：梯度 = 我们已有的 `Sobel>>2`（逐像素相等）；
>    幅值 = `floor(sqrt(gx²+gy²))`（uint16；探针窗口 39.81/62.63/
>    111.54 等样本证明是 floor，round 不符）。
> 3. **方向表**（RVA `0x3C5CB60`，4 类 × 48B，每类 6 个 (row,col)
>    方向）：法向按 `1/√2` 四分量化；前两方向 = ±法向。
> 4. **fast 路径**：中心 = `cvtss2si` 就近偶数，须在 `[2,H−2)×[2,W−2)`；
>    `M(中心) ≥ MinContrast` 且 ≥ 两个 ±1 邻点；亚像素修正
>    `t = [(B−T)gx+(R−L)gy] / [gx(2gx·Drow+3gy·Ddiag)+2gy²·Dcol]`，
>    `Δ=t·(gx,gy)`，要求 **|Δrow|,|Δcol| ≤ 0.8**（第三十四轮记的 0.5
>    是像素中心偏移常量，不是界限）。修正失败直接跳过该点。
> 5. **slow 路径**：fast 局部极大失败时，先沿 ±法向（k=0,1）再沿另外
>    4 个方向（k=2..5）做 3 点窗 `M[c+v] ≥ M[c+v±v0]`，在候选里取
>    `(edge−model)·n` **最小**者；都没有则跳过。
> 6. **LSQ**（每次调用只迭代一轮）：`r=(E−P)·n`；
>    `|r| ≤ 2.965204430954·median(|r|)`（HSUBCSelect 取第 n/2 个）稳健
>    剔除；3 元正规方程 `J=[nx,ny,−C·nx+A·ny]`（A,C 为位姿相对的
>    边缘坐标），`M22 += r·(−C·ny−A·nx)` 二阶项，`rhs=−ΣrJ`；解出的
>    δ 按 `h=−δ`、`pose += (−(cos h·d0−sin h·d1), −(sin h·d0+cos h·d1), −δ)`，
>    `|drow|,|dcol| ≤ 3.0` 才更新。
> 7. **阈值 = 模型 MinContrast**（探针：`MinContrast=30` 时边缘阈值
>    也是 30），与 Contrast 无关。
> 8. **验证**：同一输入点集时逐点边缘与 HALCON **位精确**（max 1e-6），
>    找到/跳过的点数完全一致（razors 16 个候选 117–120 点；case2 2 个
>    候选 402/418 点）。用本实现自己的 L0 点（razors 102 点 vs HALCON
>    121）时位姿增量角度 RMS 0.0015°、位置 RMS 0.03px。
> 9. **落地**：`shapeMatch.cpp` 的新增 `stage2Refine`，在
>    `findShapeModelImpl` 最低层→原图坐标转换后、候选合并前，对每个
>    候选执行；仅 `SubPixel=least_squares*` 且未缩放/非 aniso 模型启用
>    （HALCON 的 4/5 未知量路径未复刻）。razors_model2/razors2 右上角：
>    −2.266° → **0.775°**（HALCON 0.808°，差 −0.033°）。
>    四关：selftest PASS；合成真值 5/5；221 套件 matched 378→380、
>    accurate 292→300、recall 69.49→69.85%、precision 72.69→73.08%、
>    mean pos 0.71→0.61px、angle 0.66→0.60°，0 error，ok/warn/fail
>    120/42/59 不变；1105 bigModel1 50=50、33 对 `|Δangle| mod 180`
>    均值 0.117→0.073°、≤0.25° 90.9→93.9%。
>
> 仍未闭环：模型侧 contourPoints 的完整构造（HALCON 121 点 vs 我们
> 102 点，差异在分叉点的多分支亚像素位置）；缩放/各向异性模型的
> 4/5 元第二阶段；角度更新上限（反编译里的 `a25` 身份）。

> 2026-11-11 第三十六轮（contourPoints 与亚像素公式完全闭环，已落地）：
> 第三十五轮的两处遗留已解决。
>
> 1. **`level+0x48` 不是 XLD 轮廓**，而是 `sub_1823D7100` 的 a16 分支
>    （`IPMatchShape.c:31795-31840`）生成的**细化前边缘区域逐像素**表：
>    对 NMS 区域每个像素调用 `sub_1823D9000` 求 (gr,gc,t)，保留
>    `|gr·t|≤0.8 且 |gc·t|≤0.8` 的点，记录
>    `x = row − refRow − gr·t`，`y = col − refCol − gc·t`（**没有** +0.5；
>    ref=(ROI 中心 + 0.5)/2^l − 0.5）。评分点表（a15）才是细化后的
>    轮廓点 + `|t|≤1.5`，两表不同。
> 2. **亚像素公式修正**：`sub_1823D9000` 的二阶差分为
>    `Drow=B+T−2·Mrow`、`Ddiag=(AL+BR)−(AR+BL)`、`Dcol=L+R−2·C`（M 为
>    uint16 `floor(sqrt(gx²+gy²))`），
>    `den = gr(2gr·Drow + 3gc·Ddiag) + 2gc²·Dcol`，
>    `t = [gr(B−T)+gc(R−L)]/den`，全 double。我们旧实现的交叉项是
>    `1/3·gc·Ddiag`（少了 9 倍），只在斜向梯度上偏差。
> 3. **验证**：razors_model2 的 121 个 contourPoints 与 HALCON 逐点
>    完全一致（最大 5.4e-5，float32 舍入；法向 5e-7）；用精确式时
>    razors 右上角最终位姿与 HALCON 的 r1 探针出口差 (2e-5, 2e-5)px、
>    3e-4°。交付状态（评分点仍用旧拟合，见第 4 条）差 ~0.001px/0.003°。
> 4. **落地与取舍**：`ModelLevel` 新增 `contourPoints`（模型文件 V5），由
>    `extractEdgesHalcon` 在细化前用 `edge` 掩膜生成；`stage2Refine`
>    改用 `levels[0].contourPoints`（旧模型文件无此表时退回评分点）。
>    **精确式只用于第二级**（`gradientSubpixelRaw`）；评分点表保持旧的
>    二次拟合（`gradientSubpixel`）。原因：我们的评分点集与 HALCON 的
>    a15 表在部分模板上本就不同（如 pcb_focus L0：我们 1286 vs HALCON
>    934，来自 min_size/轮廓点集的差异），换精确式会让 221 的边界案例
>    打分峰翻转（A/B：ok 121→119、accurate 300→297），故只把已闭环的
>    第二级路径切到精确式。注意：评分点本身换成精确式后与 HALCON 的
>    a15 表逐点一致（razors 102/103 去重后全部 <1e-3），评分集的差异
>    在提取侧而非公式侧，留待后续复刻 a15 的点集与 reduction 顺序。
>    四关（交付二进制）：selftest PASS；合成真值 5/5；221 套件
>    ok/warn/fail **121/41/59**、0 error，matched 379、accurate 300、
>    recall 69.67%、precision 73.03%、mean pos 0.59px、angle 0.60°；
>    1105 bigModel1 50=50、33 对 `|Δangle| mod 180` 均值 0.064°、
>    中位数 0.024°、p90 0.146°、93.9% ≤0.25°。
>
> 仍未闭环：缩放/各向异性模型的 4/5 元第二阶段；角度更新上限
> （`a25` 身份）；评分点表（a15）的 XLD 轮廓点集与 stride 顺序；
> 边缘区域 min_size 过滤与 HALCON RL 段的逐字口径（razors 上两者
> 一致，其它模板未逐项验证）。

> 2026-11-11 第三十七轮（第二阶段 4/5 元：缩放与各向异性，已落地）：
> 第三十六轮的“缩放/各向异性 4/5 元未复刻”已闭环。
>
> 1. **分支树**（`sub_1823C2820`，入口早停 23302-23305）：记
>    `v45 = (a29==0 || a30==0 || (!a38 && !a39))`（aniso 关闭），
>    `a37/a38/a39` = 模型角度/行尺度/列尺度范围是否可变。
>    - `v45`：角度+尺度 → 4 元；角度只变 → 3 元（两条路径由 `a33`
>      选择，第三十五轮已复刻）；角度固定+尺度 → 3 元（row,col,scale）；
>      都不变 → 2 元。
>    - `!v45`（aniso）：角度+尺度+aniso → 5 元；其余组合走另外的
>      4 元/3 元分支（尚未复刻）。
>    **入口早停**：候选位姿恰好等于模型角度/尺度/aniso 范围的端点时
>    直接返回，不调用边缘函数（探针实测：case2 scaled 30.769° 的候选
>    enter==exit、0 次 edge 调用）。
> 2. **稳健剔除对所有分支都用“图像法向”残差**
>    `r_f=(E−P)·n_img`（`n_img = normalize(R·S⁻¹·n_model)`），
>    `|r_f| ≤ 2.965204430954·median(|r_f|)`；4 元直接把它当残差，
>    5 元只用它选点，正规方程另算模型系残差（用 5 元的残差选点会
>    得到不同的 keep 集与 M，探针已证）。
> 3. **4 元（统一尺度）**：位姿相对坐标 `E_c=E−T`、`P_c=P−T`、
>    `n=n_img`；`r=(E_c−P_c)·n`；未知量顺序
>    `[row, col, scale, angle]`，`J=[n, n·E_c, E_c.row·n.col−E_c.col·n.row]`；
>    `M=JᵀJ`、`rhs=−Jᵀr`。更新：
>    `φ=−atan2(x3,1+x2)`、`S=√((1+x2)²+x3²)`、`k=1/S−1`，
>    `pose.row += (x0·cosφ−x1·sinφ)(−1−k)`、
>    `pose.col += (x1·cosφ+x0·sinφ)(−1−k)`、`angle += φ`、
>    `scaleRow/scaleCol += k`。限幅：|Δrow|,|Δcol|≤3、
>    |φ|≤3·angleStep、|k|≤3·scaleStep。
> 4. **5 元（aniso）**：在**模型系**做逆变换参数化。`Δ = E+0.5−T`、
>    `u = p_model+0.5`、`n = 模型法向`，`q=S⁻¹R⁻¹Δ`、
>    `r=n·(q−u)`；未知量 `[row,col,angle,sr,sc]`：
>    `J0=−nx·c/sr+ny·s/sc`、
>    `J1=−nx·s/sr−ny·c/sc`、
>    `J2=nx(cΔy−sΔx)/sr+ny(−cΔx−sΔy)/sc`、
>    `J3=−nx(cΔx+sΔy)/sr²`、`J4=−ny(cΔy−sΔx)/sc²`。
>    解**直接**加到 `(row,col,angle,sr,sc)`；限幅
>    |x0|,|x1|≤3、|x2|≤3·angleStep、|x3|≤3·scaleStep、|x4|≤3·anisoStep。
> 5. **验证方法**：把边缘函数产出的 6 个数组（模型点+0.5、边缘+0.5、
>    视图法向）在 hook 里整体改写为常数（`LSQ_POKE`），使 M 退化为
>    秩 1，直接读出 HALCON 的 J 与 r；再用真实数组对比 5×5 的
>    M、rhs、解。最终：M 逐元素一致（打印精度 1e-9 下 1e-4），
>    rhs 误差 <3e-4，解误差 <1e-7。
> 6. **落地**：`stage2Refine` 增加 mode 2/4/5（2 元按反编译
>    `pose += −x`）；查找入口按模型范围选 2/3/4/5，并复刻边界早停。
>    `case2 scaled 0.90 rot 30`：我们 (224.3754,852.2115,30.7692°,
>    0.93202) vs HALCON (224.3715,852.2342,30.7692°,0.93217)；
>    `case2 aniso 1.10/0.90 rot 10`：差 0.002px/0.0013°；
>    `cap_a110_090` 位置/角度一致，行尺度差 0.022 来自建模侧视图
>    标定（SubPixel='none' 时同样差 0.022），不是第二阶段问题。
>    四关：selftest PASS；合成真值 5/5；221 套件
>    ok/warn/fail **122/40/59**、0 error，matched 379、accurate 301、
>    recall 69.67%、precision 73.03%、mean pos **0.58px**、angle 0.60°；
>    1105 bigModel1 50=50、33 对均值 0.064°、中位数 0.024°、p90 0.146°、
>    93.9% ≤0.25°（与上一轮相同）。
>
> 仍未闭环：固定角度下的 3 元尺度、固定列的 aniso 4 元分支；边界
> 早停的逐 double 相等依赖候选角保持网格值（我们的一阶段 LSQ 在
> 边界不更新角度，已对齐）；建模侧每视图 LSQ（cap aniso 的行尺度
> 0.9458 vs 0.9236）；评分点表 a15；min_size 的 RL 段口径。

> 2026-11-11 第三十八轮（auto Contrast 空候选兜底修正，实拍 M12 U.png）：
> - **现象**：模板 `test/M12/U.png`（43×66，白底黑 U）配
>   `M12_D_TrainTest.bmp`，默认 auto 参数下本实现建模失败/对比度
>   157,255，HALCON 为 66,72；固定 Contrast=66,72,4 时两者前 3 个
>   匹配位姿 <0.4px、分数几乎一致，说明差异全在 auto Contrast。
> - **探针**：钩 `sub_1823F2140`（候选生成）见两次调用（F 曲线、
>   直方图回退，σ=6.867/5.0）都返回 **0 个候选**；钩导出的
>   `HRLU2Grey`（0x281B160）得到该区域的**梯度幅值**统计
>   `(mean=20.599366, dev=40.626331)`（mean 与 `Sobel>>2` 的
>   `floor(sqrt(gx²+gy²))` 均值逐位一致，dev 为同一序列的标准差）。
> - **HALCON 兜底**（LABEL_195..197）：`candidate = (int)(1.6·dev + 1.0)`
>   = **66**（截断）；随后直接跳到 LABEL_198，**不跑稳定性扫描和低阈值
>   细化**；高阈值扫描给出 72。此前我们误用“区域灰度均值”，得到 372。
>   另外探针确认候选函数收到的 MinContrast 是解析后的 auto 值（129），
>   不是 0。
> - **落地**：`acEstimate` 的兜底改为梯度幅值标准差公式，并标记
>   `candFromFallback` 跳过稳定性/低阈值细化；`mcHint` 恢复为 auto
>   估计值。U.png 建模点数 L0 **191**（HALCON 192）、L1/L2 90/40；
>   `SubPixel='none'` 前 3 名分数 0.983911/0.980898/0.859085 vs
>   0.983626/0.980817/0.859969；least_squares 前 2 名位置差
>   ≤0.003px、角度差 ≤0.006°，第 3 名 0.39px。
> - **四关**：selftest PASS；合成真值 5/5；221 套件
>   ok/warn/fail **122/40/59**、0 error，matched 379、accurate 301、
>   recall 69.67%、precision 73.03%、mean pos 0.58px、angle 0.60°；
>   1105 bigModel1 50=50、33 对均值 0.064°、中位数 0.024°、p90 0.146°、
>   93.9% ≤0.25°（与上一轮完全相同）。
> - **仍未闭环**：U.png 模型点 191 vs 192（a15/min_size 的段口径）；
>   第 4/5 名候选排序仍不同（(568.8,275.5) vs (655.8,550.1)、
>   (128.8,518.6,179.94°)）；contrast_audit 仍有 3/25 模板的 low
>   不一致（Dst9/Dst11/asym 的候选平台），高阈值 22/25 一致。

> 2026-11-11 第三十九轮（XLD 闭合轮廓首点重复：U.png 模型点 192 对齐）：
> - **现象**：U.png 的 L0 模型点我们 191、HALCON 192（L1/L2 的 90/40
>   两边一致）。逐点比对发现 HALCON 表里恰有一条**逐位相同**的重复
>   记录（row=−24.5492、col=−8.4034，法向也相同），位置正是该层细化
>   轮廓按扫描顺序的第一个像素（绝对行列 7.95/12.60，U 形左上角）。
> - **探针验证**（`dump_model_points.exe`，钩 sub_1823D7100）：
>   合成圆模板（内外两条同心闭环）HALCON L0 = **832 = 830 唯一点 + 2**；
>   合成直线（一个矩形闭环）**339 = 338 + 1**；合成十字符
>   **624 = 623 + 1**；重复项都落在各自闭环的扫描起点。U.png 的
>   L1/L2 细化区域是**开放链**（各有 2 个 1 度端点），不产生重复，
>   90/40 与 HALCON 一致。→ HALCON 的 XLD 对每条无分叉的闭合轮廓把
>   起点在末尾再收录一次。
> - **实现**：细化掩膜上先算每个像素的 8 邻域度数；8 连通域内所有像素
>   度数都为 2 判为闭环，把该连通域扫描顺序第一个像素对应的模型点再
>   追加一份（与“度数 >=3 的像素按度数加权”的规则并存）。
> - **结果**：U.png L0/L1/L2 = **192/90/40**（与 HALCON 完全一致）；
>   wire 模板 L0/L2/L3 = **777/172/61**（一致），L1 394 vs 390——差在
>   一处三像素“粗对角”簇的分支重数（8 邻域度数规则在该簇多算 4 条
>   记录，HALCON 的 XLD 走法不同）；合成圆/直线/十字的 L0–L3 逐层
>   一致（832/416/208/134、339/169/82/38、624/309/146/64）。
> - **四关**：selftest PASS；合成真值 5/5；221 套件
>   ok/warn/fail **122/40/59**、0 error，matched **378**、accurate 301、
>   recall **69.49%**、precision **72.83%**、mean pos 0.58px、angle
>   0.60°；1105 bigModel1 50=50、33 对均值 0.064°、中位数 0.024°、
>   p90 0.146°、93.9% ≤0.25°（不变）。A/B（临时关闭闭环重复）为
>   matched 379 / recall 69.67% / precision 73.03%，唯一差异是
>   `src_dst Dst11 vs Src11` 的一处位置配对 7→6（旋转对称圆环、
>   按位置配对），其余 220 个案例逐项相同。
> - **仍未闭环**：wire L1 的分支重数（同模板 L0/L2/L3 已一致）；最粗层
>   （L4）合成圆/十字点数 80/60 vs HALCON 68/51。

> 2026-11-11 第四十轮（auto Contrast 审计口径修正：25/25 逐值一致）：
> - **发现**：`contrast_audit.py` 一直用 `MinContrast=0` 跑本实现，却拿
>   `determine_shape_model_params`（内部按 MinContrast='auto' 解析）作
>   参照。候选函数收到的阈值不同，导致 wire（我们 low=1 vs HALCON 17）、
>   Dst11（10 vs 67）、Dst9（2 vs 13）、asym（1 vs 3）、brake（12 vs 26）
>   的 low 被误记为“候选平台差异”。
> - **复核**：25 个模板全部改用 `--min-contrast auto` 后，
>   **low/high/min_contrast 25/25 与 determine_params 逐值一致**
>   （含 wire 17/18/8、Dst11 67/72/57、Dst9 13/14/13、asym 3/4/3、
>   brake 26/68/24）；min_size 也一致。
> - **落地**：`tools/halcon_ref/contrast_audit.py` 的命令加
>   `--min-contrast auto`，输出新增 `low/high/min_contrast exact: 25/25`；
>   文档中“22/25 在 ±10% / 3/25 low 平台差异”的说法全部作废。
> - **四关**：纯工具/文档口径修正，不动产品代码；沿用第三十九轮的
>   selftest PASS、GT 5/5、221（122/40/59、matched 378、recall 69.49%）、
>   1105（50=50、0.064°）结果。

> 2026-11-11 第四十一轮（XLD 链分解、点缩减与点表置换，逐点复刻）：
> - **反编译**（`sub_1823D7100` @0x23D7100）：
>   1. 细化区域经 `HXLDGenBin`/`HXLDGenCont` 生成 XLD 链；
>   2. 每条链按梯度属性写点：取下标 `0,s,2s,…`，`L%s≠0` 时补最后一个点，
>      `|gr|`、`|gc|` 都为 0 的点跳过；`s=1`（Optimization 未开启），
>      否则 `s=red`；
>   3. 写表后 `sub_1823ED540`/`sub_1823ED642` 用 LCG（seed 0，
>      `state=1664525·state+1013904223`，下标 `int(state·n/4294967295)`，
>      共 `5n` 次交换）随机置换输出槽位。
> - **旧实现的问题**：对 OpenCV `findContours` 的边界轮廓抽样再按像素
>   去重。1 像素宽的轮廓会被外/内两条边界各遍历一次，`s>1` 时点数系统性
>   偏多（wire MinContrast=0：653 vs 436，+50%；pcb_focus +38%、
>   Dst6 +41%）。
> - **新实现**：细化掩膜的 8 邻域骨架图 → 度数 !=2 的像素为链端点，
>   每个端点沿每条邻接边追踪一条链（端点像素在每条链各出现一次）；
>   无端点的纯闭环是一条链、扫描起点在末尾重复；孤立像素单独成 1 点链。
>   按上面的规则采样后做 LCG 置换。
> - **同时修正**：`acEstimate` 的 `minContrast` 参数此前被夹到 `≥1`，
>   字面 0 时低阈值细化扫不到 t=0（wire 得 low=1 vs HALCON 0，并连带
>   min_size 5 vs 4、auto Optimization 选成 stride 1）。去掉下限后
>   wire 的 low=0 / min_size=4 / stride=2 与 HALCON 一致。
> - **逐点验证**：
>   * 合成圆（832 点）：未缩减点表与 red=4（211 点）点表的**像素多重集
>     完全相同**，且经同一 LCG 置换后与 HALCON dump 的顺序
>     **832/832 逐点一致**；
>   * wire 777 点：未缩减 777=777、red=4 后 315=315，置换后顺序 87% 一致；
>   * 25 模板（MinContrast=0）：opt1/r4 的 L0 点数差从 +38%…+63% 降到
>     +2.1%…+22.8%，opt0/r1 全部 ≤2%；
>   * wire 显式档位 none/low/medium/high：817/456/414/367 vs HALCON
>     782/436/366/318（s=1/2 基本只剩细化区域差）。
> - **四关**：selftest PASS；GT 5/5；221 ok/warn/fail **120/34/67**、
>   0 error，matched **390**、accurate **323**、recall **71.69%**、
>   precision **73.31%**、mean pos **0.46px**、angle **0.57°**
>   （上一轮 122/40/59、matched 378、accurate 301、69.49%、72.83%、
>   0.58px）；1105 bigModel1 50=50、33 对、均值 0.064°、中位数 0.024°、
>   p90 0.146°、93.9% ≤0.25°（不变）。
> - **代价**：pcb_focus 121 帧中 31 帧在周期纹理上翻到相邻 lattice 峰
>   （ok 75 不变、warn 34→26、fail 12→20；matched 109→101，
>   meanpos 0.976→0.845）；test_scale 的 2 个 cap_a110 案例
>   ok→fail/warn。wire 全面改善（matched 77→100、accurate 58→83、
>   meanpos 0.896→0.483）。
> - **仍未闭环**：复杂分叉簇的 XLD 链拆分。已找到**精确 oracle**：
>   `gen_contours_skeleton_xld(Skeleton, Length=1, 'filter')` 的输出与
>   create_shape_model 的模型点表逐点一致（wire 777=777、pcb_focus
>   3256=3256）。对比发现：合成 L 形直角拐点会被预处理**删除**
>   （8 连通下冗余像素），junction 按文档的 6 个 3×3 模板（×4 旋转）
>   标记；`junctions_skeleton` 在 wire 上给出 64 个 3 度点，与模型表
>   的 3 重记录数一致。我们的骨架图规则在 wire 上 98/98 条链、97 条
>   起点/方向一致，但在 pcb_focus 上 138 条 vs oracle 114 条（分叉簇的
>   配对/预处理不同）。彻底对齐需移植 `gen_contours_skeleton_xld` 的
>   预处理 + junction 模板 + 方向选择（`sub_182CE85F0` 的邻域评分/
>   抑制表），oracle 可逐点回归。

> 2026-11-11 第四十二轮（`gen_contours_skeleton_xld` 链生成完整复刻）：
> - **oracle**：公开算子 `gen_contours_skeleton_xld(Skeleton, 1, 'filter')`
>   的输出与 create_shape_model 的 out40 逐点一致（wire 777、pcb_focus
>   3256、合成圆 832/211），用它做链级回归。
> - **复刻语义**（文档 + `sub_182CE7700`/`sub_182CE85F0` 反编译 + oracle）：
>   1. junction：文档的 6 个 3×3 模板（1=前景、0=背景、2=中心）×4 旋转；
>   2. 起点：只在端点（邻域数 ≤1）或 junction 处起轮廓；纯闭环回退到
>      剩余首个像素（即扫描起点）；
>   3. 走法：方向评分（未访问区域 3 分、junction/visited 2 分；visited
>      邻域抑制环上相邻方向；指向前一像素的方向清零），并列取方向索引
>      大者；方向顺序必须是顺时针 NW,N,NE,E,SE,S,SW,W；
>   4. 走到 junction 结束；junction 的最终出现次数 = 8 邻域度数（走法把
>      两条分支并进同一轮廓时用单点轮廓补齐）；闭环末尾重复起点。
> - **验证**：wire（MinContrast=auto）98 链/777 点、pcb_focus 114 链/
>   3256 点**逐像素多重数完全一致**；red=2/red=4 缩减点数 wire 315、
>   pcb 1694/934 完全一致；U.png 192/90/40 不变；wire 各层
>   **777/390/172/61** 与 HALCON 全等（此前 L1 394 vs 390 已闭环）；
>   合成圆显式 red=4 各层 211/107/55/61 全等（L4 仍差，见下）。
> - **四关**：selftest PASS；GT 5/5；221 ok/warn/fail **127/32/62**、
>   0 error，matched **391**、accurate **326**、recall **71.88%**、
>   precision **73.36%**、mean pos **0.44px**、angle 0.56°
>   （上一轮 120/34/67、390、323、71.69%、73.31%、0.46px）；
>   1105 bigModel1 50=50、33 对、0.064°、93.9% ≤0.25°（不变）。
>   pcb_focus 恢复为 ok 82 帧/108 匹配（上一轮 75/101），此前的 lattice
>   峰翻转大部分消失；wire 00 fail→ok。
> - **仍未闭环**：预处理（8 连通冗余像素删除）未实现——wire/pcb 掩膜
>   没有这类像素，但含直角拐点的骨架（合成 L/C/D）会差；16/114 条
>   pcb 链的遍历方向相反（采样相位差）；pcb L1 492 vs 485；wire 在
>   MinContrast=0 口径下的细化区域仍比 HALCON 大（我们 1513 像素 vs
>   HALCON ~782 模型点；low=0 时 NMS 平坦区/阈值严格性待查）。

### 2.9 结果 NMS

| 项 | HALCON | 我们 |
|---|---|---|
| 重叠判据 | `HRectangleOverlap`（旋转矩形）+ AABB 预筛 | 精确凸多边形交集 / min(面积) |
| 轮次 | 组内一轮 + 跨模型一轮 | 一轮 |
| 排序 | `HQSort` 多键（+0x40、score、+0x10） | score 降序 + 位置/角度 tie-break |

### 2.10 自动参数

| 参数 | HALCON（已确证） | 我们 |
|---|---|---|
| AngleStep | `acos(1 − 2/R²)`（最远点移动 2px 的**精确**圆心角），钳制 ≤ π/16，逐层翻倍；R² 取第 0 层**区域像素**（阈值+NMS+细化 RL）到**取整**原点的最大平方距离；第 0 层再做 fmod 网格对齐与近整圈提升 | 同式（2026-11-09 起改用区域像素 + 取整圆心，并复刻对齐/提升；razors、bigModel1、sq200 与 HALCON 逐位一致） |
| ScaleStep | `2/√R²`（非 aniso，名义公式） | 同式，但 R² 仍用模型点口径（2026-11-09 实测 HALCON 的公布值与公式对不上，见第二十九轮，未闭环） |
| AnisoStep | `√2/√rowR²`、`√2/√colR²`（名义公式） | 同式，R² 仍用模型点口径（同上未闭环） |
| NumLevels | `IPEstimateShapeModelLevels`：尺度预处理 + 逐层阈值区域 + 像素中心放大 + chamfer DT + 椭圆轴 | 已逐行复刻（`estimateHalconLevelsImage`），8/8 模板层数一致 |
| Contrast | 阈值稳定性扫描：3×3 膨胀区域、`score = 2 − 对称差面积/max(面积)`，取 0.9 平台 + 0.99 回溯；单值 `v` → `lo=hi=v`，数值 0 是字面零（`'auto'` 才估计） | 已按 `sub_1823EDC80` 逐行复刻（候选生成 + F + 上扫/下扫），25 模板与 `determine_shape_model_params` **25/25 一致**；单值/零语义 2026-11-10 探针对齐（bigModel2 auto 52/102/10→609 点、26→946 vs 952、52→643 vs 644、[30,60,20]→609 vs 609） |
| MinContrast | `round(2.5·‖max(σ_c,1)‖₂)`（IPEstimateNoise：mode0 foerstner，失败退回 mode1 immerkaer），并 clamp 到 contrastLow | 已逐行复刻同上（2026-11-07），25 模板 min_contrast **25/25 一致** |

> auto AngleStep/ScaleStep/AnisoStep/NumLevels 已在 2026-11-08 对齐；
> 自动 Contrast 的 low 端在少数模板仍有偏差（wire 1 vs 17）。

---

### 2.11 模型点提取 HALCON 化（2026-10-28，默认）

旧路径：NMS 点 + `reducePoints()` 网格取最大 + `3000 >> level` 点数上限。
新路径默认改为：

```
GaussianBlur(sigma=0.9) → Sobel + 4 方向 NMS + 双阈值滞后
→ Zhang-Suen 细化（对应 IPThinning）
→ findContours → 按 optimizationCell() 的 stride 等间隔抽样
→ 像素中心 +0.5，方向取 Sobel 单位方向
```

> 2026-11-05 实验（已回退）：把 L0 改成全轮廓后，用 HALCON 515 点轮廓复算的
> bigModel1 顶部误匹配从 0.924 降到 0.878（HALCON 0.885），MinScore=0.9
> 不再出框；但 `determine_shape_model_params` 表明 HALCON 对印刷瓶盖选的
> 是 `point_reduction_high`，一刀切全轮廓会拖慢并改变 test_angle 结果。
> 因此默认回到 stride 抽样，待按 area 规则实现 auto 档位。

代码：[shapeMatch.cpp:894-992](../shape_based_matching/matching/shapeMatch.cpp#L894-L992)、
[shapeMatch.cpp:1290-1425](../shape_based_matching/matching/shapeMatch.cpp#L1290-L1425)。

> 2026-10-28 修复：`toGray()` 对单通道模板返回浅拷贝，早期代码
> `cv::Mat edgeGray = gray; GaussianBlur(gray, edgeGray, ...)` 会原地模糊
> 调用者的模板；连续 Execute 时模型阈值/点数逐次变化。现在 `edgeGray`
> 为空 Mat，由 OpenCV 重新分配，连续建模结果稳定。

Dst5/Src5（8 张旋转图，`-180..180°`，`NumMatches=200`，repeat 9 中位数）：

| 指标 | 旧路径 | 新路径 | HALCON |
|---|---:|---:|---:|
| score 中位数 | 0.761 | 0.957 | 0.992 |
| `least_squares` find | 22.6ms | 20.75ms | 8.8ms |
| ICP | 6.9ms | 5.2ms | 无 |

`test/test_angle`：新路径 9/9 找到、score 0.894–0.998；旧路径 9/9、0.84–0.99；
HALCON 8/9、0.69–0.92。

平滑尺度试验：0.8 → Dst5-90 0.929；0.9 → 0.950；1.0 → 0.960 但 test_angle
03/07/09 全找不到；1.2 → 0.977 但同样丢 3 张。默认取 **0.9**。

仍保留的差异：

- auto Contrast 仍是 `P90 × 0.35` 近似，没有实现 HALCON 的阈值稳定性扫描；
  Otsu 仅作实验分支（会改变 test_angle 结果）。
- auto Optimization 还没按反编译的 area 规则（≤1400/≤2100/≤2800）选
  stride，仍是固定 `optimizationCell()`；
- 自动 MinContrast = `min(round(2.5 × 噪声 RMS), contrastLow)` 已设为默认，
  与 Contrast 解耦；旧 `low/4` 行为保留为 `SBM_MINCONTRAST_LEGACY=1`。
  Src5-315 默认仍找到正确角度（-36.13°，0.9966）；
- HALCON 匹配点来自细化后的 XLD 轮廓 + `gr/gc` 属性，本实现用 OpenCV
  轮廓 + Sobel 单位方向 + 自己的亚像素/ICP 补偿；
- 旧路径保留为 `SBM_MODEL_LEGACY=1`，仅用于 A/B。

## 3. 差距归因

### 3.1 速度（Dst10 默认路径；Dst5 见 §5.8）

1. **梯度阶段**：2026-10-27 起搜索侧不再 `copyMakeBorder`，改为原图直接
   求导 + 边缘梯度复制 + 线程缓存。Dst5 L0 梯度从约 8ms 降到 4–5ms，
   全层梯度从 13–15ms 降到 6–7ms。剩余差距是 float32 双平面写带宽、
   HALCON 的 int32/归一化梯度 + RL/`vmaskmovps` 无 padding。
2. **亚像素 +2.5ms**：ICP 与候选数（我们 314，HALCON ~150，因为我们的分数更高、候选更多）。
3. **顶层扫描**：粗层目标分数已改成 HALCON 的
   `minScore·(0.9+0.1·minScore)^(NumLevels-1)`；顶层默认隔行扫描
   （`SBM_TOP_ROWSTEP=2`），由下一层 5×5 细化覆盖 1 个粗层像素的偏差。
   Dst5 top 从约 6.5ms 降到 3–4ms；剩余是逐像素扫 scoreMap，HALCON 在
   RL 行段上推进并在内核里做归一化/阈值。
4. **细层扫描差距更大**（`numLevels=2`：203 vs 60ms）：我们用 `g=0` 保守
   早停避免误剪，HALCON 用 `g=0.9`，细层多算。
5. 我们在结果 NMS/输出上反而比 HALCON 快 ~4ms（精确几何 + 简单存储）。

### 3.2 精度/分数

- **分数尺度不是固定偏移**：模板自匹配几乎一致（bigModel1 ours 0.99954 /
  HALCON 0.99960；bigModel2 0.99935 / 0.99876）。差异集中在弱匹配、旋转
  或插值模糊的场景：我们双线性采样梯度场，HALCON 在整数像素 RL 边缘上按
  方向/距离判定，弱匹配可差 +0.003…+0.035；实拍旋转件上我们反而可能低
  0.02–0.04。加全局 scale 会同时破坏另一类场景，因此不做分数校准。
  两边公式都是 `Σ metric(cos)/n`，差异来自输入/位姿而不是系数：
  - **模型点集**：HALCON 的 XLD 模型点更干净，还有 45° 方向过滤
    （`|gx·gmag|<=0.8 && |gy·gmag|<=0.8`）；我们从模板图像提边，
    背景纹理/弱边/噪声可能进入模型。2026-11-05 起 auto Contrast 改为
    Otsu，已明显减少这类点（1105 托盘案例分数与 HALCON 对齐）。
  - **搜索梯度**：HALCON 内部导数滤波器 + int32 梯度 + 自己的金字塔；
    2026-11-07 已确认两侧 Sobel 同为 `IPB3I2SobelXYOffs(...,2,...)`
    （整数 >>2），我们存 float 但数值等同 int32 平面；金字塔也已改为
    HALCON 的 2×2 均值（floor 尺寸）并逐像素 dump 验证。剩余差异只在
    粗层模型点中心映射与亚像素重采样。
  - **MinContrast 口径**：低于 `minContrast2` 的点贡献 0 但分母仍是 `n`；
    我们只有一套来自第 0 层的门限，粗层弱边可能被大量置 0。
  - **离散位姿**：`SubPixel='none'` 时输出停在离散角度/尺度格点。
  - **候选管理**：最高分候选可能在 NMS/位置轮转阶段被同位置假设压掉。
  - **排查**：`SBM_DUMP` 看最终 NMS 前最高分；`SBM_DEBUG=1` 看逐层候选；
    对比 `interpolation`/`least_squares`；收紧 ROI/mask/Contrast；
    `DumpModelPoints` 对比点数。详见 `matching/README.md` §2.5。
  HALCON 搜索侧梯度是 int32（`vcvtdq2ps`），不是 int16；
  ⚠️ MinContrast/归一化细节仍有少量未逐行确认。
- **位置二义性**：环形件在“内圆/外圆”两个边缘上有近乎等高的极小值，
  不同角度范围会落到不同的边（差 ~3px），HALCON 同样存在。
- **扫描顺序/平局**：我们细化按 (angle, row, col) 字典序，HALCON 按 (row, col, angle)；
  对称件同分时保留的角度可能不同（角度本身无物理意义，可忽略）。

### 3.3 功能缺失

- 彩色 metric（`ignore_color_polarity`）
- `max_deformation`
- 复数版 `find_shape_models`（多模型一次查找，跨模型 NMS）
- XLD 创建路径

已补齐：`adapt_shape_model_high_noise` 的 `lowest_level` 估计（2026-10-28，
`AdaptShapeModelHighNoise` + `ShapeModel::lowestLevel`；噪声用 Immerkær，
HALCON 内部为 Foerstner）。

---

## 4. 工程化提速清单

按“收益 / 风险”排序。收益为本机 Dst10 默认路径的估计值。

### P0-1 顶层 int16 归一化梯度 + madd（✅ 已实现）

- 做法：顶层预计算 `CV_16SC2` 交错平面 `[nx,ny]`（Q9 单位梯度，低幅值写 0）；
  模型视图改为整数偏移 + Q9 方向；8 个候选列一次 `_mm256_madd_epi16`。
  每个模型点只读 1 个 32-bit 像素对，不再做 4 tap 双线性。
- 收益（Dst10 0–360°、auto、200 候选）：顶层 **42.4 → 25.4ms**，
  算法内 total **82.3 → 60.1ms**；MFC 界面 find 约 **80–90ms**（HALCON 60–65ms）。
- 自适应：`顶层像素数 × 视角数 ≥ 2M` 才启用；小图/窄角度自动走 float
  双线性，避免归一化平面的固定成本。`SBM_TOPI16=0/1` 可强制 A/B。
- 精度：顶层只影响候选排序，细化/子像素仍用 float 全精度；自检、HALCON
  22/22、golden 22/22、合成真值 5/5、test_angle 9/9 均通过。
- 注意：原始 `gx/gy` 平面仍是 float32，int16 只用于顶层候选扫描；
  没有改建模侧/细化侧的梯度。

### P0-2 采用 HALCON 的贪婪阈值表（−2~3ms 默认，细层 −50%+）

- 做法：预生成每档 k 的阈值 `min(k·s, k·e+(s−1)n)`（e 按上式），每 8 点查表；
  保留 `SBM_GREEDY_LINEAR=1` 切回现在的宽松公式做 A/B。
- 收益：默认路径主要作用在细化层的全分数扫描；`numLevels=2/1` 这类“从细层起搜”
  的场景收益最大（有望 203 → ~80ms）。
- 风险：低-中（可能漏掉“慢启动”匹配，A/B 用自检 + 161 个环 + case2 弱匹配校验）。

### P0-3 ICP 前按位置聚类（sub −4ms）

- 做法：`finalPoses` 按 4px 聚类，每个位置只对分数最高的假设做 ICP；
  其余保留 LSQ 位姿参与后续 NMS（若要精度可对最终入选的再做一次）。
- 收益：314 → ~161 次 ICP，8.7 → ~4.5ms。
- 风险：低（对称件/多角度假设时，非最优假设本来也会被 NMS 抑制）。

### P1-4 梯度缓冲区跨调用复用（✅ 2026-10-27 已实现）

- 做法：`thread_local` 缓存每层 `gx/gy` 的 `cv::Mat`，按尺寸 `create`（同尺寸不重分配）。
- 收益：省掉 50–70MB（Dst5 四层）的 `VirtualAlloc`/首次触碰页错误；
  Dst5 360° 中位 total **20.3 → 11–13ms**（`--repeat 20`，含阈值与顶层隔行）。
- 风险：低；代价是每线程常驻 ~70MB（`SBM_NO_CACHE=1` 关闭）。

### P1-5 BGR→GRAY 用 AVX2 自己写（−5ms，仅彩色输入）

- 现状：`toGray` 在 13MP 彩色图上约 11ms（OpenCV `cvtColor`）。
- 做法：`y = (77R + 150G + 29B + 128) >> 8` 的 AVX2 版本，一次处理 16 像素。
- 收益：11 → ~4ms。MFC 界面用 `IMREAD_GRAYSCALE` 读图，不受影响。

### P1-6 顶层“边缘投票”预筛（大图 −30~60%，需实验）

- 想法：顶层搜索图先做二值边缘掩膜；对每个角度视图，用前 K 个模型点的
  掩膜移位**交集/投票**出“至少 m 个点能落在边缘上”的位置，仅对这些位置跑完整打分。
- 依据：HALCON 的搜索在 RL 上按行段推进，天然跳过平坦区域；我们逐像素稠密扫描。
- 风险：中（投票阈值要调；密集边缘场景收益小）；先用 Dst10（背景平坦）验证。

### P2-7 其他

- 顶层分数图复用（每角度 3.3MB，避免反复分配）；
- 模型点按行排序 + `_mm_prefetch`（局部性）；
- OpenMP `schedule(guided)` + `OMP_PROC_BIND`；
- `numLevels` 自动估计改成 HALCON 的距离变换法（精度相关，非速度）；
- AVX-512 分派（本机 Zen3 不支持，仅对未来机器有意义）。

---

## 5. scaled / aniso 的反编译结论（已实现，见 §7）

来源：`ScaledAnisoMatching.analysis.md`、`IPFinishShapeModelSub.analysis.md`、
`SubPixelLeastSquares.analysis.md`（均为 ✅/⚠️ 标注过的结论）。

### 5.1 模型结构（200B 头 + 每层 88B）

```
model +0x18/+0x20/+0x28 : angleStart / angleEnd / angleStep
model +0x30/+0x38/+0x40 : scaleMin / scaleMax / scaleStep      （行方向）
model +0x48/+0x50/+0x58 : anisoMin / anisoMax / anisoStep      （列方向）
level +0x18/+0x1C/+0x20 : numAngle / numScale / numAniso
level +0x28/+0x30/+0x38 : 该层 angleStep / scaleStep / anisoStep
```

- 三个算子的区别被压进这组字段：
  | 算子 | Scale | Aniso |
  |---|---|---|
  | find_shape_model | [1,1] | [0,0] |
  | find_scaled_shape_model | 用户范围 ∩ 模型范围 | [0,0] |
  | find_aniso_shape_model | 行范围 ∩ 模型范围 | 列范围 ∩ 模型范围 |
- `anisoMin==0 || anisoMax==0` ⇒ 各向同性，列尺度 = 行尺度。
- 视角索引：`view = angleIdx + numAngle·(scaleIdx + numScale·anisoIdx)`。

### 5.2 创建侧参数与**自动步长**

`create_scaled_shape_model` 控制参数（0 基）：
`NumLevels, AngleStart, AngleExtent, AngleStep, ScaleMin, ScaleMax, ScaleStep,
Optimization, Metric, Contrast, MinContrast`。

`create_aniso_shape_model` 在 Angle* 之后插两段：
`ScaleRMin, ScaleRMax, ScaleRStep, ScaleCMin, ScaleCMax, ScaleCStep`。

**自动步长（每层重算，已确证）**：

```c
R2 = max over 区域像素 ((row-cy)^2 + (col-cx)^2);

angleStep = acos(1 - 2/R2);          // 最远点移动 2px 的精确圆心角
scaleStep = 2 / sqrt(R2);            // 非 aniso：最远点移动 2px 的缩放量
anisoStepRow = sqrt(2) / sqrt(rowR2);// aniso 行方向（⚠️ rowR2 取行向最大偏移²）
anisoStepCol = sqrt(2) / sqrt(colR2);// aniso 列方向
```

物理含义：**“当模型被缩放/旋转时，离参考点最远的那个特征点最多移动 2 个像素”**
—— 与 angleStep 的 `acos(1−2/R²)` 同源（弦长 ≈ 2px）。

### 5.3 离散化（每层）

```c
// 角度：step 钳制 ≤ π/16；逐层翻倍；非全圆 n = round(extent/step)+1，全圆 n = round(extent/step)
step = min(step, π/16);
for (level) {
    if (level > 0) step = min(π/16, 2 * prevStep);
    n = round(extent / step);
    if (extent < 2π) { n += 1; step = extent / (n - 1); }
    else             {         step = extent / n; }
    n = max(n, 2);
    level.numAngle = n; level.angleStep = step;
}

// 尺度 / aniso：完全同构，无 π/16 钳制
n = round((max - min) / step);  n = max(n, 2);
step = (max - min) / (n - 1);
level.numScale = n; level.scaleStep = step;

// 最粗层退化：若 0.5 · 2^(numLevels-1) · step0 > 范围，则该层 n = 1
```

视角总数 `numAngle × numScale × numAniso`（每层）。

### 5.4 查找侧

1. **范围求交**（否则直接返回无匹配）：
   ```c
   if (ScaleMin > model.ScaleMax + eps) return 无匹配;
   if (model.ScaleMin - eps > ScaleMax) return 无匹配;
   scaleMin = max(model.ScaleMin, ScaleMin);
   scaleMax = min(model.ScaleMax, ScaleMax);
   ```
   aniso 同理，行/列各自求交；模型 aniso 范围为 0/0 时列范围强制 0/0。
2. **连续范围 → 索引区间**（`IPComputeLevelRanges` 0x23B94A0）：
   ```c
   lo = clamp((int)((scaleMin - model.ScaleMin) / level.scaleStep + 0.5), 0, numScale-1);
   hi = clamp((int)((scaleMax - model.ScaleMin) / level.scaleStep + 0.5), 0, numScale-1);
   // 角度同样处理；aniso 用 level.anisoStep / numAniso
   ```
3. **粗层**：三层循环 `angle × scale × aniso`，每个组合取一个预生成视角，
   用同一套 8/16 lane 内核打分。**成本 ∝ 视角数**。
4. **细化**（`sub_1823BCC40`）：位置 5×5，角度 ±1（环形回绕），行尺度 ±1，列尺度 ±1：
   - 各向同性：≤ 3 组（角度）；
   - scaled：≤ 9 组（角度 × 行尺度）；
   - aniso：≤ 27 组（角度 × 行 × 列）。
5. **亚像素 LSQ**：未知量 3/4/5 个，采样数 27/81/243：
   - 4 元（scaled）：`row, col, angle, scale`，行/列尺度得到**相同**增量；
   - 5 元（aniso）：`row, col, angle, scaleRow, scaleCol`，各用不同换算因子。
6. **输出**：scaled 多一个 `Scale`；aniso 多 `ScaleRow, ScaleColumn`。

### 5.5 复杂度与开放问题

- 视角数 ≈ 角度数 × 尺度数（× aniso 数）。例：`0.8–1.2`、`scaleStep=0.02` → 21 个尺度；
  aniso 行/列各 21/18 → 378 个组合。粗层成本 = 视角数 × 位置数 × 点数，
  因此 aniso 必须依赖粗层的高效剪枝，否则不可接受。
- ⚠️ **待实测**：用 `halcon_ref` 扩展出 `find_scaled/aniso` 的计时，确认 HALCON
  在 21 尺度 / 378 aniso 组合下的实际耗时曲线，再决定我们的实现策略
  （是否也做视角预生成、粗层是否额外降采样）。

### 5.6 落地到本仓库的改造点

| 模块 | 改动 |
|---|---|
| `shapeMatch.h` | `CreateParams` 加 6 个尺度字段 + `CreateAnisoShapeModel`；`ShapeModel` 加 6 个 double 与每层 3 个 int/step；`Match` 加 `scale/scaleRow/scaleCol` |
| `CreateShapeModel` | 自动步长公式换成 acos/2/R/√2/R；逐层离散化 numAngle/numScale/numAniso；`maxRadius` 改为按轴统计 |
| `makeView` | 支持 `(angle, scale, aniso)`：点变换 `r' = s_r·(cos·r − sin·c)`, `c' = s_c·(sin·r + cos·c)`；KPoint 的整数偏移按缩放后取整 + 双线性权重 |
| `FindShapeModel` | 增加 scale/aniso 范围参数；范围求交；范围→索引；顶层三层循环；细化 ±1 三维；候选去重加尺度维度 |
| 亚像素 | LSQ 扩到 4/5 元（81/243 采样）或沿用我们的二次曲面 + ICP（ICP 只需在 2D 刚体上再解尺度） |
| 结果 NMS | 旋转矩形尺寸按 scale 缩放；aniso 时用行/列两个尺度 |
| 模型序列化 | 文件格式加版本号与 6 个 double |

---

## 6. 本轮已落地（2026-10-23，`test/test_angle` 驱动）

`test_angle`（550px 瓶盖模板 + 9 张实拍图 + 360° 搜索）暴露了三个结构性问题，
优先修完后才做微优化：

| # | 改动 | 做法 | 效果 |
|---|---|---|---|
| 1 | **层数截断** | 顶层点数 < 8 就丢掉该层（原来 < 6） | 550px 模板 7→6 层，与 HALCON 一致；顶层不再只有 7 个点 |
| 2 | **点数预算** | 每层 `max(64, 3000>>l)`，超了加大网格重抽 | 瓶盖 L0 17363→2507 点 |
| 3 | **视图按需生成** | 顶层只建粗网格；每层只建候选的 `j±idxStep`；L0 建 `j, j±1` | `makeView` 从 200ms+ 降到 <2ms |
| 4 | **HALCON 贪婪阈值** | `min(k·s, k·e+(s−1)n)`，每 8 点检查（§2.5） | Dst10 顶层 9.8→7ms；细层剪枝显著 |
| 5 | **自动对比度补强** | 弱纹理点 >50% 且原始点 ≥8000 时只留 `≥0.85·P99` 的强边 | test_angle 4/9→9/9，score 0.36–0.93→0.84–0.99 |
| 6 | **候选名额分档** | ≤600 点：候选 800/细化 600；大模型：128/16 | 大模板细化 20ms→5–7ms；对称件宽角度不退化成 90° |
| 7 | **ICP 面积预算 + 位置聚类** | ROI >15 万像素跳过 ICP；同 4px 位置只 ICP 最优假设 | 大模板 ICP 18ms→~1ms；圆环 314→~161 次 |

实测（同机）：

| 用例 | 改前 | 改后 | HALCON |
|---|---|---|---|
| test_angle（360°） | 250–306ms，4/9 | **16–22ms，9/9** | 7.4ms，8/9 |
| Dst10/Src10（14 角度 / 200 候选） | 43.5ms，161 | **35–39ms，161** | 26–29ms，152 |
| Dst10/Src10（0–360° / auto / 200 候选） | 82ms（float 顶层） | **60ms（int16 顶层）** | 60–65ms |
| case2（40 角度） | 8ms，5/5 对照 | 7–9ms，5/5 对照 | 3.1ms |
| 自检 / demo | PASS / 48+18 | PASS / 48+18 | — |

剩余差距与未落地项：

1. **原始梯度仍是 float32 双平面**：2026-10-27 已去掉整幅 `copyMakeBorder`
   并按线程缓存梯度平面；Dst5 梯度从 13–15ms 降到 6–7ms。下一步可把原始
   Sobel 直接写 int16，或彻底去掉 padded 平面改 RL + masked load。
2. **顶层仍是扫完整 scoreMap（隔行）**：Dst5 top 约 3–4ms；HALCON 在 RL
   行段上推进并在内核里做归一化/阈值。融合局部极大或 RL 跳过是下一项大收益。
3. **大模板的 refine 仍是主要成本**（test_angle 5–7ms）：每个候选 75 次全分数
   打分，受限于点数 × 候选数；HALCON 靠更小的模型点集（其 Optimization 抽样）
   把这里压低。
3. **结果 NMS 我们比 HALCON 快**（1.4 vs 5.5ms），不需要动。
4. scaled / aniso 已在 2026-10-23 落地（见 §7），不再是缺口。

### 6.1 平面可变形匹配带来的 shapeMatch 扩展（2026-11-01）

- `FindAnisoShapeModelCoarse` 增加 `angleStepOverride` /
  `scaleRStepOverride` / `scaleCStepOverride` / `topRowStep`，对应
  HALCON find 的未公开 `angle_step`/`scale_*_step`；
- `coarseOnly` 路径的顶层尺度默认按 2 抽稀（`SBM_COARSE_SCALE_STRIDE`
  覆盖）：平面可变形匹配的 part DLT 能吸收半步尺度误差，车门
  20/20 与分数不变、耗时约 −20%；
- 两个 TU 启动时 `omp_set_dynamic(0)`：动态线程数会改变逐点求和的
  合并顺序，使同一输入的结果不可复现（实测 0.9647/0.9702 漂移）。
- **模型点去重**（2026-11-01）：`findContours(RETR_LIST)` 对 1 px 细线
  返回内/外双轮廓，同一像素被计两次。`extractEdgesHalcon` 现在按像素
  去重（保留幅值最大者），模型点约减半（车门 L0 1433→822，HALCON
  824；发动机 1245→759，HALCON 774），自检的小模板 mask 用例由 FAIL
  变 PASS，test_angle 仍 9/9。注意 §2.11 的 Dst5/`test_angle` 基准和
  点数是在去重前测的；去重后模型更小，理论上前景分数与耗时都会变化，
  需要重跑那组基准再更新数字。

---

## 7. scaled / aniso 已落地（2026-10-23）

按 §5 的反编译结论实现，API 与 HALCON 三个算子一一对应：

| HALCON | 本实现 |
|---|---|
| `create_scaled_shape_model` | `CreateScaledShapeModel`（`CreateParams.scaleMin/Max/Step`） |
| `create_aniso_shape_model` | `CreateAnisoShapeModel`（`scaleRow*` / `scaleCol*`） |
| `find_scaled_shape_model` | `FindScaledShapeModel`（输出 `Match.scale`） |
| `find_aniso_shape_model` | `FindAnisoShapeModel`（输出 `scaleRow/scaleCol`） |

实现要点：

1. **变换约定**：HALCON 文档明确「scalings are applied first, followed by the
   rotation」，即 `p' = R(θ)·S(sr,sc)·p`。法向按 `A^{-T} = R·S^{-1}` 变换后
   归一化（`makeView` / `scoreContinuous` / `scoreRow8` 一致）。
2. **自动步长**：`2/R`、`√2/R_row`、`√2/R_col`，每层按该层点集重算；
   用户给定步长按 `2^l` 翻倍。每层用 `discretizeRange` 做
   `n=max(2, round(range/step)+1)`、端点对齐。
3. **范围对齐 1.0**：按 HALCON 文档，创建时若 1.0 不在尺度网格上，把下限
   降到最近网格点、上限补足到范围增加一个 step（`alignScaleRangeToOne`）。
4. **查找网格**：每层按「请求子区间 + 该层步长」重建，而不是在模型网格上
   取最近索引 —— 这样 `FindShapeModel` 的 [1,1] 窄范围在粗层也精确落在 1.0。
5. **顶层**：三层循环 `angle × scaleRow × scaleCol`，每个组合生成一个视图、
   扫一遍分数图；局部极大进入跨角度/尺度 NMS。
6. **细化**：位置 5×5，角度 ±1 档，行/列尺度各 ±1 档（最多 27 组），
   与 §5.4 一致。
7. **亚像素**：位置 3×3 + 角度/行尺度/列尺度各 ±1，共 27/81/243 个样本；
   `fitQuadraticND` 用全因子网格的正交性直接解二次曲面（等价于 HALCON 的
   LU 正则方程）；失败时逐轴抛物线兜底。ICP 也扩展为可解 1 或 2 个尺度。
8. **结果 NMS**：旋转矩形按各自的 (scaleRow, scaleCol) 缩放后求交。

验证（同机，与 HALCON 20.11 对照）：

| 场景 | 位置/角度偏差 | 尺度偏差 |
|---|---|---|
| case2 均匀 0.90 | 0.06px / 0.002° | 0.0001 |
| case2 aniso 1.10/0.90 | 0.05px / 0.014° | 0.0008 |
| case2 aniso 0.90/1.10 + 10° | 0.22px / 0.006° | 0.0006 |
| 瓶盖 uniform 0.90 | 0.11px / 0.005° | 0.0008 |
| 瓶盖 aniso 1.10/0.90 | 0.42px / 0.004° | 0.0002 |
| `test/test_scaled` 螺母 4 个尺度（1.0–1.84×） | 0.06–2.21px / 0.15–0.85° | 0.0006–0.0159 |
| `test/test_scaled` 齿轮 3 个尺度（0.78–1.07×） | 0.01–1.4px / 0.07° | 0–0.011 |

`test/test_scaled` 的最大螺母（1.84×）位置差 2.2px：模板孔中心相对外形
中心偏约 0.9px，场景真实件的孔偏方向不同，方向分数面在 2px 内接近平坦；
其余目标均在 1px / 0.016 尺度内。该数据集还暴露了 `alignScaleRangeToOne`
在“范围整体大于 1”时错误把下限拉到 1.0 的 bug，已修复为只在修正后区间
仍包含 1.0 时调整。

性能（同机，`--repeat 5` 取中位数；本实现为 `SBM_DEBUG` 的算法内 `total`，
不含 BGR→GRAY；HALCON 为纯 find）：

| 用例 | 本实现 | HALCON | 对比 |
|---|---|---|---|
| test_scaled 螺母 uniform | 17.8ms | 9.5ms | 慢 1.9× |
| test_scaled 齿轮 uniform | 11.3ms | 15.5ms | 快 1.3× |
| test_scaled 螺母 aniso | 19.3ms | 28.7ms | 快 1.5× |
| case2 uniform | 7.2ms | 2.6ms | 慢 3× |
| case2 aniso | 9.8ms | 20.6ms | 快 2× |
| 瓶盖 uniform（opt none） | 10.7ms | 6.4ms | 慢 1.7× |
| 瓶盖 aniso（opt none） | 21.8ms | 19.5ms | 相当 |
| Dst10 plain | 39.9ms | 26.6ms | 慢 1.5× |
| Dst10 scaled（5 尺度） | 48.4ms | 46.5ms | 相当 |
| test_angle plain（360°） | 10.3ms | 3.3ms | 慢 3× |

建模：大模板我们快 5–7×（瓶盖 35 vs 215–310ms、test_angle 30 vs 205ms），
因为 HALCON 建模时预生成全部视角、我们按需生成；代价是首查时把视角生成
算进去。plain 路径的 1.5–3× 差距主要来自 float32 双平面梯度（Dst10 约
20ms，占一半；小图约 7ms）。2026-10-27 的 `sobelPadded` + 梯度缓存 +
顶层隔行落地后，Dst5 360° 中位 total 从约 20ms 降到 11–13ms（梯度 5–7ms）；
Dst10 0–360° 从约 60ms 降到 ~45ms（HALCON 67ms）。aniso 因视角数增长更快，
HALCON 反而更慢。

**细化早停**：把 `scoreRow8` 的 `target` 从“不剪枝”改成 `MinScore`、
`greediness=0`。g=0 时阈值退化为严格下界（剩余每个点最多贡献 1），不会
误剪；`g=0.9` 的 HALCON 启发式会剪掉粗层分数低、细层才反超的真候选
（实测 0.85 缩放的十字在 L1 丢失）。该改动让 aniso 瓶盖的 refine 从
44ms 降到 7ms，且自检/对照结果不变。`ignore_global_polarity` 因部分和
可能变号，仍保持完整打分。

## 8. NCC 与 SubPixel 模式（2026-10-24）

### 8.1 `find_shape_model` 的 SubPixel 解析（反编译确证）

`CIPMatchShape.c:4660-4950` 把字符串元组解析成 4 个内部量：

| 字符串 | subpixel | least_squares | accuracy | 说明 |
|---|---|---|---|---|
| `none` / `false` | 0 | 0 | — | 离散位姿 |
| `interpolation` / `true` | 1 | 0 | — | 分数面插值，不做点到线 LSQ |
| `least_squares` | 1 | 1 | `v119=1` | 点到线最小二乘 |
| `least_squares_high` | 1 | 1 | `v119=2` | 更高精度 |
| `least_squares_very_high` | 1 | 1 | `v119=3` | 最高档 |
| `least_squares_<N>` | 1 | 1 | `v119=N`，钳制 1..100 | 自定义精度 |
| `max_deformation <D>` | — | — | `v113=D`，钳制 0..32 | 可与上面模式组合 |

这些值随 `IPFindShapeModel` 的参数表传进搜索 core（`CIPMatchShape.c:5030-5060`），
`SubPixel='interpolation'` 时不做点到线 LSQ；`max_deformation` 会改变分数
（HALCON 文档明确：允许形变后更多模型点能找到对应边缘，分数可能升高）。

**本实现的映射**：
- `interpolation` = 3×3×3 分数曲面二次拟合，不做 ICP（已有）；
- `least_squares` = 分数曲面 + 1 轮点到线 ICP（已有）；
- `high/very_high/N` = 2/3/N 轮 ICP，每轮把对应半径从 3.0 逐步收紧；
- `max_deformation D` = ICP 对应半径 `max(3, 1+0.5D)`、大残差 Huber 降权；
  最终打分沿模型法向在 ±D 内搜索最好的方向匹配，因此形变件分数升高。
  实测瓶盖弱匹配：0.839（无）→ 0.934（D=2）→ 0.959（D=4）。

⚠️ 未闭环：HALCON 内部对 `v119` 的精确用法（迭代轮数/采样密度）没有逐行
还原；以上是按"精度档 → 多轮细化"的行为等价实现。`max_deformation` 的
内部线性系统是否显式包含每点法向位移也未完全确认。

### 8.2 `find_ncc_model`（新模块 `nccMatch.h/cpp`）

反编译结论（`NCC.analysis.md`）：训练侧预生成每个离散角度的旋转模板，
查找侧不再旋转搜索图；金字塔每层 24B 角度表（步长逐层翻倍、上限 π/16）；
粗层全角度、细层 ±1 角度 + 候选周围 ±2 位置；局部窗口归一化；子像素 3×3×3。

本实现：
- 模型：每层 `{模板, numAngle, angleStep, patterns[]}`；pattern 存
  **CV_8S int8 系数**（全 mask 为稠密 h×w，部分 mask 只按 mask runs 紧凑存
  `coeff/coeffRowOffset`），按 `max|T|→127` 量化，`qScale` 还原，`normT`
  用于分母；只有顶层全 mask 额外保留 CV_32F 供 `matchTemplate` 回退；
- 自动角度步长 `2/R_max`（case2：1.106°，HALCON 1.102°）；自动层数
  `floor(log2(min_extent))-2`（按短边；case2 5 层、Dst6 6 层，与 HALCON 一致）；
- 查找：粗层在小模板/小工作量时用 **int8 全图相关**（8 个输出位置并行、
  int32 累加），直接融合缩放/极性/阈值/3×3 极大；更大的粗层模板退回
  `matchTemplate(TM_CCORR)` + 共享 `mean/1σ`。细层把 int8 用
  `vpmovsxbw` 展开成 int16，再用 AVX2 `madd_epi16` 做 16 lane 点积
  （HALCON 对 byte 模板是 `vpmovzxbw + vpmaddwd`），局部 `ΣI/ΣI²` 在
  patch 内联扫描（不再为每层建 12B/px 的积分图），且位置窗口的 ΣI/ΣI²
  只算一次、3 个角度共用；
- 点积早停：剩余系数的 Cauchy-Schwarz 上界（前缀相关做中心化修正），
  严格剪枝不超过当前 best 的窗口；
- 顶层分数图不物化：滚动三行缓冲里完成缩放、极性、阈值、3×3 极大（AVX2）；
- 非顶层 pattern 释放 float 模板，只保留 int8 系数；全 mask 1 B/像素，
  部分 mask 只按 mask 像素存（case2 360° 模型约 9.5MB，旧版约 50MB）；
- 模板 mask：创建接口收二值图，模型用行主序 RLE 存储；shapeMatch 按 mask
  过滤每层点；nccMatch **全程严格 mask**（均值/方差/面积/系数/点积都只按
  mask 内像素算，全 1 mask 走原矩形快速路径）；
- 结果 NMS 用 mask 的最小外接旋转矩形（`maskObb`，与
  `smallest_rectangle2` 一致；全 1 mask 用模板矩形）。

验证（case2，−30°–60°）：主匹配与 HALCON 差 0.006/0.047px、0.002°，
弱匹配 0.02–0.12px；`--selftest` 的合成 NCC 用例仍 < 0.01px。
性能（2026-10-29，`--repeat 20` 中位数，本实现含 BGR→GRAY）：
case2 60° **1.3–1.4ms**（HALCON 3.3ms）、360° **1.7ms**（HALCON 6.3ms）；
test_scaled 螺母 **1.5ms**、齿轮 **1.8ms**（5×5 前数据；HALCON 5.3/6.7ms）。
搜索缓存路径约 1.6–1.7ms。建模约 14/35–45/16/27ms，HALCON 为
29.8/148.5/52.0/77.1ms。

大模板（Dst6 848×446，360° auto，Src6 3000×4096）：

| 指标 | HALCON 20.11 | 本实现（2026-10-29） |
|---|---|---|
| 建模 | 13.8–38.5s / 约 702MB | 1.70–1.90s / 峰值约 705MB（估算 617MB） |
| 查找 | 141.3ms | 39–42ms（每层 5×5 细化后） |
| 主匹配 | 1101.114, 1008.481, −0.012°, 0.9968 | 1101.064, 1008.416, −0.004°, 0.9954 |

旧版用固定 1GB 上限（按 4B float + 2B int16 × 所有角度）把 Dst6 估成
3.7GB 而拒绝创建；HALCON 的 byte 模板每个角度只存 1 B/region 像素，
所以能建。现在改为 int8 + 按 mask 像素紧凑存储 + 非顶层立即释放 float，
并删除固定上限；需要诊断时用 `SBM_NCC_MODEL_MAX_MB`。同模板加 300×300
稀疏 mask，模型估算 617→117MB、进程峰值约 209MB。另修复了模板与搜索图同尺寸时顶层
3×3 邻域不足返回空的问题（Dst6 自匹配现在 score=1.0）。

低方差白背景（WX60-1 铁丝，400×220 轮廓段，5472×3648 整图）：修复前
自动 6 层会在白底产生多个 score=1.0 的假匹配；HALCON 同一模板只给真实
位置 1.0 和 917.435,3333.784 的 0.6679。根因是 `sumT/normT` 取自 float
模板而点积用 int8 系数、顶层漏除量化范数、自动层数按长边导致顶层过小。
现在改为量化统计量、顶层 float 用独立 `sumTF`、按短边取层数，并把 0°
对齐到角度网格；修复后 0°/360° 的位置、角度、分数均与 HALCON 对齐。

已落地的工程化提速：
- int8 系数 + AVX2 `vpmovsxbw` 展开 + `_mm256_madd_epi16`（16 lane），
  int64/分段 int32 累加；模型 1 B/像素；
- 粗层 int8 全图相关（8 输出并行、int32 累加），小模板/小工作量时替代
  OpenCV 浮点 `matchTemplate`；大模板保留浮点回退；
- 非顶层只留 int8 系数，释放 float 模板；部分 mask 按 runs 紧凑存
  （case2 360° 模型 50→9.5MB，Dst6 848×446 360° 估算 617MB）；
- 细层局部和在 patch 内联扫描；无早停的窗口把求和与点积融合在单次 8U 扫描；
  细化位置窗口的 ΣI/ΣI² 只算一次、3 个角度共用；只有顶层建小积分图；
- 顶层融合相关/分数缩放/阈值/3×3 局部极大，滚动三行，不物化整幅 float 图；
- NCC 点积严格早停（剩余能量上界 + 前缀中心化）；
- 顶层按 pattern、细化/子像素按候选并行（OpenMP）；训练期 pattern 并行；
- 候选去重 + 最优分数余量过滤 + 每位置角度名额；
- 细化：每层 5×5（HALCON `sub_182342720` 的 ±2 位置 + 层内 ±1 角度）；
  粗层中心取整 + 半像素偏移的误差可达 1.5 个细层像素，3×3 不够；
- `NccSearchCache`：同一帧多次 find 复用灰度金字塔/顶层浮点图。

2026-10-29 又对齐了四处查找语义：

1. **整圈角度环绕**：`sub_18236B9A0` 把请求角度按 2π 映射到 pattern，
   索引 `-1 → count-1`、`count → 0`。旧实现只做线性求交，`0..360°`
   在 `[-180°,180°]` 模型上只搜半边，`170°..190°` 请求漏掉 185°。
2. **细化 ±2**：3×3 在粗层中心取整 + 半像素偏移误差达 1.5px 时够不到峰；
   每层 5×5 后，185° 非对称件从 (149.478,180.500)/−175.673° 修正到
   (149.500,179.513)/−175.030°；case2 弱匹配 3 的角度也从 1.765° 修正到
   1.567°（HALCON 1.568°）。
3. **NMS footprint**：稀疏 mask 改用 `maskObb`（最小外接旋转矩形），
   与 HALCON 的 `smallest_rectangle2` 语义一致。
4. **子像素边界保护**：参考点离最低层边界 <2px 时跳过 3×3×3，避免越界
   样本的 0 分把二次曲面拉偏（HALCON 文档明确该行为）。

剩余/未做：训练期每视角自标定（精度项，实验显示我们的旋转插值误差
<0.005px，收益可能很小）、AVX-512 分派、OpenCL。预旋转模板不再有固定
1GB 上限，按实际存储估算并由分配器决定；`SBM_NCC_MODEL_MAX_MB` 可主动限制。

与 HALCON 的差异：不做每视角训练期自标定、AVX-512/OpenCL；其余查找路径
已对齐，速度在本机对照中快于 HALCON 约 2.4–3.6×。

### 8.3 HALCON NCC 的 mask/region（反编译核对）

HALCON 的 `create_ncc_model` 没有显式 mask 参数；mask 来自模板图像的 domain
（`reduce_domain` 后的 region）。反编译里能确认：

- 每个角度视图先 `IPBImageTransform` 旋转图像，再用同一变换 `HRLRegionTransform`
  旋转 domain region（`CIPMatchNCC.c:14448-14473`、`15265-15295`）；
- `HRLCalcArea` 得到 region 面积；随后按 region 的 RLE runs 逐行只拷贝 mask
  内像素，累加 `ΣI/ΣI²/area`，算出 mask 内的 `mean/invStd/invArea`
  （`CIPMatchNCC.c:15329-15420`）；
- 系数数组长度 = mask 面积，不是外接矩形面积；
- region 用 `HRLMove2` + `DBStoreRegion` 存进每个角度 pattern
  （`CIPMatchNCC.c:6909-6912`、`8255-8258`）；查找侧用 `HRLBorder/HRLMove`
  处理有效区域（`21953`、`22662`）；模型读写带 region（`5571-5572`、
  `59026-59028`）。

因此 HALCON 的 NCC 是**粗层/细层全程严格 mask**，不是"顶层矩形近似"。
本实现按同样语义：非全 1 mask 的粗层也按 RLE runs 做相关和归一化；全 1
mask 才走原来的矩形快速路径。2026-10-28 起模型系数也按 mask runs 紧凑
存放（`coeff/coeffRowOffset`），模型大小与 HALCON 一样是 mask 面积 ×
角度数 × 1 B，而不是 ROI 外接矩形。`MaxOverlap` 的具体 region 重叠公式
仍未逐行闭环，本实现先用 mask 包围盒的旋转 footprint 近似。

## 9. 证据索引

| 主题 | 文档（`rea/_work/halcon_decomp/final/source/hlib/matching/`） |
|---|---|
| 创建侧全流程、自动步长公式 | `IPFinishShapeModelSub.analysis.md` §3.4 |
| 贪婪度阈值表 | `Greediness.analysis.md` §4 |
| 主匹配编排、角度分段 | `IPMatchShapeSimilarity.analysis.md` |
| 线程流水线与打分核心 | `IPMatchShapeWorker.analysis.md` |
| 亚像素 LSQ（2–5 元） | `SubPixelLeastSquares.analysis.md` |
| scaled / aniso | `ScaledAnisoMatching.analysis.md` |
| NCC 创建/查找、与开源实现对比 | `NCC.analysis.md` |
| SubPixel 字符串解析 | `CIPMatchShape.c:4660-4950` |
| NMS | `MatchResultNMS.analysis.md` |
| SIMD 分派（SSE/AVX/AVX-512） | `SIMD_vectorization_analysis.md` |
| 原理与分数定义 | `ShapeMatching.principles.md` |
| 全流程状态图 | `ShapeMatching.pipeline.md` |
