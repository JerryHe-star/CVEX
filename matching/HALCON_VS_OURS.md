# HALCON 20.11 形状匹配 vs 本实现：逐项对照

> 日期：2026-11-08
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
| min_size 过滤 | 细化后 8 连通段面积 `< (min_size>>L)` 或无 high 像素的段丢弃（`sub_1823D7100`，`sub_1823F3820` 自动估） | 同（`autoMinSizeFromThin` + `filterSmallSegments`） | **bigModel2 逐层点数完全一致**；wire 的 auto Contrast 17/18、min_size 5 也已一致 |
| 点缩减 | `Optimization` 按细化面积选 stride 1/2/3/4；**每条 XLD 链**取下标 0,s,2s,…，`L%s≠0` 补最后一点，梯度 0 不输出；写表后 LCG（seed 0、5n 次交换）随机置换 | 同规则；链生成按 `gen_contours_skeleton_xld` 语义复刻（两步预处理：孔洞填补 + 按行优先删除 8 连通冗余像素；6 个 junction 3×3 模板；线性游标 + 固定优先级预走起点选择；普通/junction 起点两套方向评分；junction 度数补齐、闭环首点重复） | **pcb_focus L0 114 链/3256 点、L1 103 链/1515 点与 HALCON 总点数一致，L0 的 114 条链逐点顺序完全一致（此前 12 条方向相反）；预处理点集在 16 个合成骨架上逐像素一致；red=2/red=4 缩减点数 1694/934（wire 315）完全一致；合成圆 832/211 点与置换后顺序一致** |
| 点表置换 | `sub_1823ED540`：下标数组 0..n-1 做 5n 次 LCG 交换，写表循环按 `out[perm[k]]=emitted[k]` 写槽位 | 2026-11-12 起同槽位语义（此前直接交换点数组 = 逆置换） | **U.png L2 34/40、L1 80/90 与 HALCON dump 同索引**（位置差 ≤0.06px）；L0 因链遍历方向相反仍 0/192（见 GAP 第四十五轮） |
| 模型点坐标 | XLD 轮廓，像素中心 `+0.5`；第 l 层相对 `(centerRow+0.5)/2^l − 0.5`；3 度分叉点重复 3 次；无分叉闭合轮廓的首点重复 1 次 | 同（含闭环首点） | **一致**（bigModel2 609/304/151/75/36/16、U.png 192/90/40 完全相同；U.png 的 L1/L2 点与 HALCON dump 均值差 0.003px，2026-11-12 修正了此前 0.25/0.375px 的层原点偏差） |
| 候选早停 | SIMD 内核按 **8 点/组**检查：组内**所有** lane 都低于阈值才停止整组，单个 lane 中途低、后来恢复仍算分（`Greediness.analysis.md` §4.4） | 同（2026-11-12 由“逐 lane 永久淘汰”改为组级判定） | **阈值 s=MinScore·(0.9+0.1·Greediness)^(层数−1) 与 HALCON 探针逐值一致**（U.png 0.9 → s=0.88209） |
| auto Contrast | 阈值稳定性扫描（`sub_1823EDC80`） | 逐行复刻（含空候选的梯度 std 兜底） | **low/high/min_contrast 25/25 逐值一致**（`--min-contrast auto` 口径；2026-11-11） |
| Contrast 数值语义 | 单值 `v` → `lo=hi=v`；`[low,high]` 分别使用；第三项 `min_size`；数值 0 是**字面零阈值**（不是 auto） | 同（2026-11-10 起；`contrastAuto` 显式区分，UI 仍保留 0=auto 的界面约定） | **探针逐项一致**（bigModel2：auto 52/102/min_size 10；26→lo=hi=26，952 vs 我们 946；52→644 vs 643；[30,60]→30/60） |
| auto MinContrast | `IPEstimateNoise`（foerstner → immerkaer）+ `round(2.5σ)` | 逐行复刻 | **25/25 一致** |
| auto NumLevels | `IPEstimateShapeModelLevels`：尺度预处理 + 逐层区域 + 像素中心放大 + chamfer DT + 椭圆轴判据 | 已逐行复刻（`estimateHalconLevelsImage`） | **8/8 模板一致**（含 cap 0.8、brake 0.3） |
| auto AngleStep | **逐层** `acos(1−2/R_l²)`（R_l 为该层区域像素半径；数组本身**无 π/16 上限**，仅自检视图偏移的逐层放大截断 π/16）；之后 `sub_1823E7D60` 的 0.85 视图自检可把数组**所有层**整体减半 | 同式逐层（`angleAutoL[]`）+ 0.85 自检（角度轴，2026-11-13 启用）；角度上层模型网格仍按 2× 递推（find 侧粗层限制，见 GAP 第四十八轮） | **27/27 决策一致**（仅 brake/wire/U/1113 减半）；步长与 HALCON `angleStepOut[l]` 逐位相同（U 0.036353625、1113 0.033870749；test_scaled/model1 全层一致） |
| auto ScaleStep/AnisoStep | **逐层** `2/R_l`（均匀）、`√2/rowR_l`/`√2/colR_l`（aniso）；0.85 自检可整体减半 | 同式逐层（`scaleAutoL/anisoAutoL`，2026-11-13 改用逐层半径，逐位一致）；scale/aniso 的 0.85 自检**未启用**（EA800 语义下决策 22/25，最后一环是变换的边界外推与 Sobel 边界语义） | 步长公式逐位一致；减半尚未复刻 |
| 视图生成 | 默认 **no_pregeneration**：查找时按 (angle,scale,aniso) 逐点旋转构造；`IPShapeModelGenerateView`（变换图像+重提取）只用于预生成/每层 9 个校验视图 | 查找期旋转模型点（`makeView`） | **架构相同**；±1 档角/±1px 角点的取整与打分仍待闭环（见 GAP 第三十一轮） |
| 视图点记录 | 16B：整数偏移 + float 法向，偏移 `cvtps(x−0.5)`（两轴 floor） | 整数偏移（**两轴 floor**，配合模型点 +0.5）+ float 法向 | **取整一致**；±1 档角样本仍有位置耦合，见 GAP 第三十一轮 |
| 搜索侧梯度 | 两平面 **int32**，stride=width，RL + `vmaskmovps`，内核里 `vcvtdq2ps` | 两平面 **float32**，padded，replicate 边界 | **数值等价，内存布局不同** |
| 打分核 | `sum += (gx·nx+gy·ny)·\|g\|⁻¹`；`\|g\|²>MinContrast²`；分母恒为 n | 同 | **一致** |
| 归一化 | AVX2/SSE-p 用未精化 `rsqrtps`，SSE-s 用 `1/sqrt`+Newton | AVX2 `rsqrtps`，标量精确 `1/sqrt` | **一致** |
| Metric | 0 有符号、1 取 `\|Σ\|`、2/3 逐点 `\|·\|` | 同 | **一致** |
| 贪心早停 | `thr(k)=min(k·s, k·e+(s−1)n)`，每 8 点 | 同式 | **一致** |
| 顶层扫描 | 按行/RL 段扫描，分数图取局部极大 | 按视角逐行扫 + 3×3 局部极大 | **结构等价** |
| 查询范围→层网格索引 | `IPComputeLevelRanges`：请求子区间映射到模型该层网格索引；单视图层（n=1）clamp 到 0 | 同（2026-11-13 修复：此前单视图层在非零 extent 请求下返回空列表） | **一致**（1113“7”模板 + NumLevels=3 + 0..5°：修复前 0 命中，修复后 2 个、score 0.9987） |
| 候选管理 | `HMatchInfoList`（136B/条），每层插入排序 | `vector<Pose>` + 排序 + 按位置轮转 | **策略不同** |
| 逐层细化 | 5×5 位置（粗层×2 ±2）、角度 ±1 档（环形回绕）、尺度 ±1 档 | 同位置/角度/尺度，角度越界跳过 | **基本一致** |
| 亚像素 | **两级**：① 27/81/243 个离散分数 + 二次曲面 LU 解（0x23D92C0）；② 模型轮廓点到图像边缘的边缘搜索 + 稳健刚体 LSQ（0x23C2820，阈值 = MinContrast，每候选一轮）；输出分数不变 | ①②均复刻（第②级 `stage2Refine`，2026-11-10）；②只做未缩放/非 aniso 的 3 元刚体路径 | **①一致；②未缩放模型一致（逐点边缘位精确），缩放/aniso 的 4/5 元路径未复刻**（见 GAP 第三十五轮） |
| 训练侧视图 LSQ | 每个预生成视图求 `(x,y,angle,scale,aniso)` 校正 | 未复刻（不再用连续重打分补偿） | **已知差异** |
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

### 2.1b Contrast 数值语义（2026-11-10 探针闭环）

钩 `IPShapeModelExtractLevelPoints`（`_work/noise_probe/dump_model_points.exe`）
直接读 HALCON 传入每层提取的 `lo/hi/min_size`，以 `bigModel2.png` 为例：

| Contrast 实参 | HALCON `lo/hi/min_size` | HALCON L0 点数 |
|---|---|---|
| `'auto'` | 52 / 102 / 10 | 609 |
| `0` | 0 / 0 / 0 | 40515（5 层，auto Optimization 降采样） |
| `26` | 26 / 26 / 0 | 952 |
| `52` | 52 / 52 / 0 | 644 |
| `30` | 30 / 30 / 0 | 747 |
| `[30,60]` | 30 / 60 / 0 | 660 |
| `[30,60,20]` | 30 / 60 / 20 | 609 |

结论与实现：

1. **单值 `v` 是 `lo=hi=v`**，不是旧实现的 `high=v, low=v/2`。旧的拆分让
   low 阈值减半，同一自定义值下点数明显偏多（bigModel2 Contrast=26：
   旧 1788 → 新 946；HALCON 952）。
2. **数值 0 是字面零阈值**，不是 auto；只有字符串 `'auto'` 才走
   `sub_1823EDC80` 估计。库内用 `CreateParams::contrastAuto` 区分；
   matchTest 的 `--contrast auto` = auto、`--contrast 0` = 字面 0。
   MatchTool 的数值框仍沿用 0=auto 的界面约定（用户没指定 Contrast）。
3. auto 路径的 `lo/hi/min_size` 与点数与 HALCON **完全一致**
   （52/102/10、609 点）；非零单值阈值下的点数误差 ≤1%；
   `[30,60,20]` 复现为 609 点，与 HALCON 逐点相同。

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
8. 参数语义：只有字符串 `'auto'` 走上面的估计；数值（含 0）是字面值。
   本实现用 `minContrast < 0` 表示 auto、`>= 0` 表示字面值；221 套件的
   `halcon_ref` 默认是 `0`，因此对比时也传字面 0。

本实现：[estimateNoiseHalcon](shapeMatch.cpp#L387)，噪声在**模板 bbox** 上估计
（不是整幅原图，也不按 alpha 域）。25 个模板 `min_contrast` **25/25 一致**；
与 `estimate_noise('foerstner'/'immerkaer')` 逐值误差 **<1e-4**
（第 25 个是 alpha 图，公开算子按 alpha 域、create 按 bbox）。

### 2.3 auto NumLevels

HALCON 主流程先给 `floor(log2(max_extent))−2`，再由
`IPEstimateShapeModelLevels`（0x23F3C80）用距离变换收窄。2026-11-08
逐行闭环后的完整语义：

1. **尺度预处理**：`s = scaleMin`；若 `anisoMin != 0` 则 `s = min(anisoMin, scaleMin)`。
   图像按**原始** `sRow/sCol` 做 `IPImageTransform`（缩放到 `round(w·sCol)×round(h·sRow)`，
   各向异性时行列分别缩）。对比度与 min_size 的调整另用等效尺度：
   `s>1` → `Contrast /= s` 且等效尺度置 1；`0.6<s<0.7` → 等效尺度线性映射到
   `[0.6,1]`；`0.7≤s≤1` → 等效尺度置 1（**图像仍然按 s 缩放**）；
   `s≤0.6` → 保持。`min_size` 乘以等效尺度。
2. **逐层区域**：`IPThresholdToRL`（0x23E6500）在缩放后的模板上逐层
   low 阈值 NMS → `IPThinning` → 8 连通段过滤：段面积 `>= min_size>>L`
   且段内存在 `>= high` 的像素。最外一圈先 `HRLClipp(1,1,H-2,W-2)`。
   任一层面积 `<4` 即截断。
3. **判据**：`Rgeo = sqrt(π·Ra·Rb)` 由 L0 区域的等效椭圆（`HRLEllipseAxis`）给出；
   第 L 层区域回放大到 L0 用**像素中心**约定 `r·2^L + 2^(L-1)`（单像素，
   不是块放大）；`HRLDistanceTransform(...,3,0)` 是 int4 chamfer-3-4 距离
   （公开 `distance_transform('chamfer-3-4')` 可逐值复现）。在 L0 区域**全部**
   像素上采样 `S=ΣDT`、`C=像素数`；`S/(C·Rgeo) > 0.1` 时返回 L。

本实现 [estimateHalconLevelsImage](shapeMatch.cpp#L2893) 复刻以上全部步骤；
min_size 的自动值来自 `sub_1823F3820`（0x23F3820）：对 L0 细化区域做
8 连通分段，按面积升序累计，取累计面积首次 `>= 3%` 的段，`min_size` =
前一段面积 + 1（下限 4；3% 落在最小段时取 4）。该值在
[extractEdgesHalcon](shapeMatch.cpp#L2472) 里按 `min_size >> level` 过滤。

实测层数（2026-11-08，同一模板/参数）：

| 模板 | HALCON | 本实现 |
|---|---:|---:|
| 合成十字 256 | 5 | 5 |
| cap（plain） | 6 | 6 |
| cap（scale 0.8–1.2） | 5 | 5 |
| bigModel2 | 6 | 6 |
| wire | 4 | 4 |
| case2 | 4 | 4 |
| brake（plain） | 5 | 5 |
| brake（scale 0.3–0.5） | 3 | 3 |

### 2.4 auto AngleStep

- HALCON：`acos(1 − 2/R²)`，即“最远点移动 2px”的**精确**圆心角；
  上限 `π/16`，只消费第 0 层，粗层 `min(π/16, 2×prev)`。
  R² 是第 0 层**区域像素**（阈值+NMS+IPThinning 后的 RL）到
  **取整**原点的最大平方距离（`IPMatchShape.c:36195-36430`），
  不是最终模型点——模型点经 +0.5/亚像素拟合会越界。
- 本实现：[autoAngleStep](shapeMatch.cpp#L2696) 同式，2026-11-09 起
  R² 改用 L0 细化区域像素 + 取整圆心；razors/bigModel1/sq200 的
  `angle_step` 与 `get_shape_model_params` **逐位一致**。
- 第 0 层角度网格（`DiscretizeRange`，`IPMatchShape.c:28946-29075`）：
  先按 `off=fmod(start,step)`（负起点 `fmod+step`）把 start/end 下移到
  步长整数倍；非整圈对齐后补一个采样点，若 extent 因此越过 `float(2π)`，
  提升为整圈（`n` 退回、`step=2π/n`、用原始起点重新对齐、`end=start+2π`）。
  本实现已逐行复刻（`halconAngleLevel0`）：`create_shape_model(-3.14,6.28)`
  得到与 HALCON 相同的 `start=-π, extent=2π, step=2π/70`。
- ScaleStep/AnisoStep：估计公式同样是 `2/√R_l²`、`√2/√rowR_l²`、
  `√2/√colR_l²`（R_l 为第 l 层**区域像素**半径），但模型头的 auto 值会被
  **覆盖为第 0 层离散后的有效步长**（`IPMatchShape.c:29201-29204`），
  因此公布值呈 `range/n` 的量化（razors 0.1 等）。2026-11-13 起本实现的
  auto ScaleStep/AnisoStep 也改用**第 0 层区域像素**到取整原点的整体/
  行向/列向最大距离（与角度同源）；此前用最终模型点，会因亚像素/点缩减
  略偏小。
- **auto 步长 0.85 自检**（`sub_1823E7D60`，0x23e7d60）：在名义位姿
  **±半个离散步**（`v365/v366/v367[0]=各轴步长/2`，逐层 ×2，角度截断
  π/16）生成视图。每个视图由 `sub_1823EA800` 调 `IPBImageTransform` 把
  **该层图像**变换到填充画布（a9=6 double 内部仿射 `[s,0,tr|0,s,tc]`，
  a3/a4=源高/宽，a7/a8=画布高/宽），同时得到变换写出的**有效像素区域 V**
  （RL 区域，每行一个 run）；`HRLRegionTransform` 把该层 **pyramid
  region**（输入区域，不是建模细化区域）变换为 R_t。记录管线（反编译
  39415-40660）：阈值域 = `erode(V,3×3) ∩ R_t`；Sobel 域 =
  `erode(V,3×3) ∩ dilate(R_t,2r+1)`；先按 a9 阈值，再 NMS、细化，按段
  做 a10 滞后、丢弃面积 < a11 的段，得到视图记录。a9/a10/a11 运行时实测
  = 模型 Contrast 的 low/high 与 **level-0 min_size**（所有层传同一值）。
  分数 = Σ(记录单位梯度 · 中心平面梯度)/|g_center| ÷ 记录数；中心平面
  （源图 Sobel）**只在 `erode(V,3×3) ∩ R_t` 内有效，其外为 0**，因此
  落在未计算区域的记录计入分母但贡献 0；|g_center|≤MinContrast 的项也
  记 0。任一层任一方向 <0.85 时该轴 auto 步长数组整体 ×0.5。
  **角度轴已复刻并验证**（2026-11-13）：27 个普通模型（25 模板 + U.png +
  1113 的“7”）中仅 brake/wire/U/1113 减半，其余 23 个不减半，本实现
  **27/27 一致**；减半后的 step0 与 HALCON 的 `angleStepOut[0]` 逐位相同
  （U 0.036353625、1113 0.033870749、brake 0.003578701、wire 0.010460076）。
  **scale/aniso 轴已默认启用**（2026-11-14）：第五十轮闭环仿射插值核
  （n=1 双线性、n>1 为 n×n 子样本抗混叠，每子样本取整后 `(Σ+N/2)/N`）；
  第五十一/五十二轮闭环区域语义：V=变换后的图像矩形，R_t=变换后的
  **pyramid region（图像域，PNG alpha 即 domain）**，阈值域=
  `erode(V,3)∩R_t`，Sobel 域=`erode(V,3)∩dilate(R_t,2r+1)`；norm 只在
  Sobel 域内计算（域外为 0，NMS 邻域按 0 比较）。评分平面的有效域是
  `erode(V_center,3)`（图像内缩 1，不按 alpha 域裁剪）。第五十三轮
  逐行复刻 auto min_size（`sub_1823F3A25` 的 3% 面积分位 + 去重回退，
  cap 7→4、pcb 18、model2 4、wafer_mirror 130 全对）。
  逐视图分数：test_scaled/model1 L3 **0.4938/0.6770** vs
  0.493704/0.676945；cap L4 四值与栈帧数组逐位相同。25 模板决策审计
  **scaled 25/25、aniso 25/25**，角度仍 27/27；221 套件启用前后逐案
  0 变化。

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
- 本实现 [extractEdgesHalcon](shapeMatch.cpp#L2472)：同序；
  细化调用 [thinMaskDispatch](shapeMatch.cpp#L2346)，内部是
  `regionMorphology::Thinning`——按 `CIPSkel.c` 逐像素复刻的 `IPThinning`
  （0/1/2 网格、8 邻域两趟删除、4 邻域提升、2×2 角点预清理、楼梯端点清理）。
- **验证**：在 HALCON 建模过程钩出的 **117 组真实 NMS 输入**上，
  与公开算子 `skeleton`（内部即 `IPThinning`）**逐像素 0 差异**。

### 3.4 轮廓采样与点表

本实现 [extractEdgesHalcon](shapeMatch.cpp#L2472)：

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
- **min_size 过滤**（2026-11-08 起）：`IPShapeModelExtractLevelPoints`
  对细化区域做 8 连通分段，段面积 `< (min_size >> level)` 或段内无
  `>= high` 像素的段整段丢弃（`sub_1823D7100`，过滤点在细化之后、
  XLD 采样之前）。这解释了粗层点数下降：
  bigModel2 各层 **609/304/151/75/36/16**，与 HALCON **逐层完全相同**；
  wire **771/397/182/70** vs HALCON **777/390/172/61**（我们的 auto
  Contrast low=1，HALCON=17，导致 auto min_size 4 vs 5）；
  case2 **581/283/121/42** vs **584/284/131/54**。
- cap 的点数仍是 3431 vs HALCON 2424：本实现默认把 PNG alpha 作为模板域，
  HALCON 的 `ReadImage` 不消费 alpha；这是产品侧的 mask 语义差异，
  不是点提取公式差异。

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
| 离散视角误差 | 训练期 LSQ 校正 | 未复刻（2026-11-08 起不再用连续重打分补偿） |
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

> 上表是旧网格（请求区间重新离散）下的 A/B。2026-11-08 改成模型网格
> + auto levels 后，当前实现为 64.71% / 198 / 1.19px。
> **复核更新**：两轴 round 在 auto levels 修复后 selftest 已 **PASS**
> （合成尺度 0.8492 / score 0.9985），221 为 recall **62.13%**、
> accurate **232**、mean pos **0.89px**、find 6327ms；行 round/列 floor
> 仍为 64.71% / 198 / 1.19px。两轴 round 明显更适合“位置精度”，
> 但召回更低；尚未用 HALCON 视图 16B 偏移记录闭环，默认不改。
>
> **2026-11-09 闭环**：取整方式必须和模型点坐标帧配套。HALCON 的模型
> 点是像素中心（`p.x = contour_col + 0.5f`）、参考点是 RL 区域重心
> （左上角坐标），两者差 +0.5。把“模型点 +0.5 + 两轴 floor”一起切换后，
> selftest PASS、合成真值 5/5，221 **matched 349→368、accurate 203→285、
> extra 173→140、recall 67.65%、precision 72.44%**。单切两轴 floor
> （模型点仍是左上角坐标）会 selftest FAIL——之前的 A/B 就是这种错配。

### 5.4 贪心早停

HALCON（`Greediness.analysis.md`，已确证）：

```
g' = min(g, 0.99999988)
e  = (1 − g'·s) / (1 − g')
thr(k) = min(k·s, k·e + (s−1)·n)     // k = 0, 8, 16, …, n
```

- `k < (1−g)n`：宽容期，阈值多为负，几乎不剪枝；
- `k ≥ (1−g)n`：要求运行平均分 ≥ s。
- 阈值已闭环（2026-11-08 运行时探针）：
  `s_l = MinScore · pow(0.9 + 0.1·Greediness, l)`，`l` 为 0-based 层号；
  顶层用 `l = NumLevels(model)−1`，细化到层 l 时用该层指数重算。

本实现 [scoreRow8](shapeMatch.cpp#L3841) 同式，每 8 点检查；
细化阶段固定 `greediness=0`（保守下界，避免剪掉“粗层低、细层反超”的真候选）；
顶层与细化阈值均按上式（[shapeMatch.cpp:5036-5038](shapeMatch.cpp#L5036-L5038)、
[shapeMatch.cpp:5290-5291](shapeMatch.cpp#L5290-L5291)、
[shapeMatch.cpp:5400](shapeMatch.cpp#L5400)）。

#### 5.5 顶层扫描与候选管理

| 项 | HALCON | 本实现 |
|---|---|---|
| 候选来源 | 顶层全图扫描 append，之后**细化级联**逐层写入存活候选（不是每层独立扫描） | 顶层 ScoreMap 局部极大，再逐层细化；2026-11-08 起按层阈值淘汰 |
| 顶层分数图 | 按行/RL 段扫描，内核内归一化/阈值 | 按视角逐行扫，写 `scoreMap` |
| 局部极大 | 结果 RL 只含过阈值点；同一视图内 append 点无 4 邻接（等价 3×3 局部极大） | 3×3 `>=` 局部极大 + 粗阈值 |
| 顶层阈值 | `MinScore·(0.9+0.1·Greediness)^(NumLevels−1)`（实测，误差<1e-4） | 同左（2026-11-08 起）；此前用 MinScore 当 G 且钳到 0.30 |
| 逐层阈值 | 细化到层 l 用 `MinScore·(0.9+0.1·G)^l`，best 不达标即淘汰 | 同左（2026-11-08 起） |
| 候选表 | `HMatchInfoList`（136B/条，初始 5000，+5000/翻倍） | `vector<Pose>` + 排序 |
| 空间去重 | 空间哈希（单元=模型 bbox，双向链），下一层收敛；最终层同桶 3×3 邻域只留最高分 | 默认复刻最终层桶邻域合并（`SBM_HALCON_QUOTA=0` 回退旧路径） |
| 名额 | **NumMatches 逐层配额**：块 > NumMatches 时按第 N 名 × 0.8（层>1）/0.9（层≤1）截断（2026-11-08 闭环） | 同左（2026-11-08 起默认） |
| 角度分段 | 查询范围按 2π 分 1–3 段与模型范围求交 | 单一线性网格，不做环形回绕 |
| 候选细化 | 位置 5×5 + 角度/尺度/aniso ±1 档（≤27 组合） | 同左 |

我们的 `pickByPosition` 是为宽角度（0–360°）加的经验配额；HALCON 用
`HMatchInfoList` + 空间哈希/层间收敛，没有这个“位置轮转”概念。
逐层阈值、候选写入的两个入口、NMS 触发条件的完整分析见
[HALCON_CANDIDATES_NMS.md](HALCON_CANDIDATES_NMS.md)。

2026-11-08 补：HALCON 的 **NumMatches 是搜索预算**（文档明确写“逐层
reject less promising matches based on NumMatches”），反编译为逐层
分数带配额（第 N 名 × 0.8/0.9）+ 最终层空间桶邻域合并，已用探针候选流
精确复现（L2 22/218、L1 18/139）。2026-11-08 起默认启用
（`SBM_HALCON_QUOTA=0` 回退）的 221 A/B：
extra 316→194、precision 52.55%→64.21%，matched 350→348、
accurate 200→201。rings model1 自身仍差（我们顶层候选在对称位置的
角度多样性更高，12 vs 6，配额把弱簇剪掉），属于顶层候选生成差异。

2026-11-08 速度轮：有效位置范围按 HALCON 默认 `border_shape_models=false`
收紧（模型必须完整在图像内），并按**每个视图旋转后的实际整数偏移**包围盒
计算（不能用未旋转的模型点包围盒，45° 时低估 ~1.4 倍）；梯度 padding
从模型半径×最大尺度降到 16；顶层候选 NMS 换成扁平网格 + 整数判定。
221 find 5820→3620ms、extra 194→174、matched +1、precision +2.5pp、
0 error。典型：case0 94→3ms（HALCON 1.7）、wafer mirror 118→5ms
（HALCON 1.9）、pcb_focus 5.4→2.0ms（HALCON 1.9）。

2026-11-08 速度轮 2（大图）：`matchTest` 对 8 位单通道图直读（HALCON
`read_image` 语义；原来 `IMREAD_COLOR` 展开成 BGR 后再按 HALCON 整数公式
转回，13MP 白花 ~35ms）；该整数公式改成 AVX2（逐位一致）；`countCells`/
`pickByPosition` 换扁平网格 + 计数排序；顶层 NMS 在网格单元内按精确像素
分桶。221 find 3301→2601ms，**质量指标与上一轮逐项相同**（matched 349、
accurate 202、extra 174、ours_n 523、precision 66.73%、0 error）。
单点（ours / HALCON）：1105 bigModel1 35.5/57.9ms、bigModel4 62.1/159.0ms、
Dst10/Src10（14 角度、n=200）39.9/27.5ms、Dst10/Src10（0–360°、n=200）
61.9/63.6ms。

2026-11-08 补充：HALCON 的 `if (a13 > 0)`（a13 = NumMatches）守卫覆盖
**整个候选管理**，`NumMatches=0` 时连最终空间桶合并不做、返回全部过阈值
候选。我们此前只把逐层配额挂在 n>0 上，桶合并无条件执行，导致 Dst10/Src10
在 HALCON 原始参数（NumMatches=0）下 159 vs HALCON 161。已修正为
`numMatches > 0` 才合并：n=0 两个角度窗两边都是 161，n=200 全圆两边都是
154。n=200 + 窄角度窗 -30..+30（extent 60） 仍有 148 vs 152 的差，见
`HALCON_CANDIDATES_NMS.md` §9.6 第 5 条。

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

> 2026-11-10 修正：以上只是 least_squares 的**第一级**。HALCON 随后还会
> 调用 `sub_1823C2820`（0x23C2820）做**模型轮廓点→图像边缘的边缘搜索 +
> 稳健刚体最小二乘**，最终报告的位姿来自这一级（阈值 = MinContrast，
> 每候选一轮）。`SubPixel='none'` 时两级都不调用。
>
> 第二级已于 2026-11-10/11 完全复刻并落地（`stage2Refine`，见 GAP 第三十五/三十六轮）：
> 用 `level+0x48` 的 contourPoints（细化前边缘区域逐像素 + 0.8 过滤，
> 2026-11-11 起由 `ModelLevel::contourPoints` 生成，与 HALCON 121 点逐点一致）、
> Sobel>>2 梯度与 floor(sqrt) 幅值、4 类方向表的 fast/slow 边缘搜索
> （局部极大 + 亚像素修正 |Δ|≤0.8）、`|r|≤2.965204430954·median(|r|)`
> 稳健剔除、含二阶项的 3 元正规方程。同一输入点集时逐点边缘与 HALCON
> 位精确；razors 右上角最终位姿与 HALCON 探针出口差 ~0.002px/0.003°。
> 第二级的亚像素用反编译的精确式（`gradientSubpixelRaw`）；**评分点表**
> 仍用旧的二次拟合（`gradientSubpixel`）——我们的评分点集与 HALCON 的
> a15 表在部分模板上不同（如 pcb_focus 1286 vs 934），换精确式会让 221
> 出现边界摇摆，故只把精确式用于已闭环的 stage-2 路径。
>
> 2026-11-11 再修正：4/5 元路径（缩放/各向异性）也已完全复刻（GAP 第三十七轮）。
> 缩放的 4 元解按 `[row,col,scale,angle]` 求，`φ=−atan2(x3,1+x2)`、
> `S=√((1+x2)²+x3²)`、`k=1/S−1`，平移旋转后再除以 S；aniso 的 5 元在
> 模型系用 `q=S⁻¹R⁻¹(E+0.5−T)`、`u=p_model+0.5`、`r=n·(q−u)`，解直接
> 加到 `(row,col,angle,sr,sc)`。两种模式的稳健剔除仍用“图像法向”残差
> `(E−P)·n_img`（5 元的模型系残差只用于正规方程）。候选位姿恰好落在
> 模型角度/尺度/aniso 范围端点时，HALCON 在 `sub_1823C2820` 入口直接
> 跳过第二级，本实现同样复刻（case2 scaled 的 30.769° 候选不移动）。
> 验证：用 hook 改写边缘函数输出的 6 个数组使 M 退化为秩 1，直接读出
> HALCON 的每个 J 列；真实数据下 5×5 的 M 逐元素一致（打印精度 1e-9
> 下差 1e-4）、rhs 差 <3e-4、解差 <1e-7。case2 的 scaled/aniso 六个场景
> 与 HALCON 位置差 ≤0.03px、角度差 ≤0.04°。

本实现：

1. 同样取 27/81/243 个分数（[shapeMatch.cpp:5445-5504](shapeMatch.cpp#L5445-L5504)）；
2. [fitQuadraticND](shapeMatch.cpp#L4396)：利用 3 进制网格的正交性直接求
   二次项系数，LDL^T 检查正定，`|Δ|≤0.501` 才接受；
3. 失败时逐轴 `parabPeak` 兜底；
4. 2026-11-08 起与 HALCON 一致：**采用 LSQ 位姿，分数保留该层离散候选分数**，
   不做连续位姿重打分（原 `scoreContinuous` 已删除）。

HALCON 的记录 +56（score）不随 LSQ 改变，有两处运行时证据：

- LSQ 调用 `IPMatchShape.c:13373` 只传 `+16/+24/+32/+40/+48/+72`（row/col/
  angle/scale/aniso 与保留字段），不传 +56；
- cap_s090 golden score `0.921259339` 与探针抓到的 L0 候选分数
  `0.921259` 完全相等；brake bike 01 的 L0 候选 `0.6998` 与 golden
  `0.699809447` 也完全相等。

A/B（2026-11-08，新逐层阈值基线）：

| 配置 | recall | accurate | mean pos | mean angle | mean dscore | find |
|---|---:|---:|---:|---:|---:|---:|
| 连续重打分（旧） | **64.71%** | 198 | **1.19px** | **1.28°** | 0.0203 | ~7.0–8.3s |
| LSQ 位姿+离散分数（当前） | 64.34% | **200** | 1.22px | 1.30° | **0.0032** | ~8.3–8.9s |

分数一致性（dscore）提升约 6 倍，accurate +2，brake bike matched 4→6；
matched −2、recall −0.37pp。剩余差距来自训练侧视图 LSQ 未复刻（见 §4.1/§7）。

2026-11-09 补（角度稳定性，已闭环）：`test/1109` 剃刀模板（21×49）的
24 个实例，HALCON `least_squares` 角度集中在 180.2–181.0°（±0.4°），
我们曾散布 177.9–184.4°（±3.5°）。根因不是训练侧视图 LSQ（HALCON 默认
路径不预生成视图，见第二十八轮下修复），而是 **auto AngleStep 与第 0 层
角度网格**：HALCON 的 `create_shape_model(-3.14, 6.28)` 会归一成
`start=-π, extent=2π, step=2π/70`，网格 `-180°+k×5.1429°` 恰好含
0°/±180°；旧实现用模型点算 R²（少算被细化掉的边缘像素）且按“非整圈
扩半步”，网格落成 -182.5°+k×5.29°，真角 180 落在两格之间，LSQ 插值
再准也拉不回来。2026-11-09 复刻 `DiscretizeRange` 的第 0 层 fmod 对齐/
近整圈提升、并把 R² 改为**区域像素 + 取整圆心**后，角度 mean
2.40→0.62°、max 5.57→2.85°，位置 0.475→0.138px，分数与 HALCON 对齐
（0.9994 vs 0.9995），n=0/50/200 仍都是 24。详见 HALCON_GAP_AND_SPEEDUP
第二十九轮。

### 5.8 结果 NMS

- HALCON：`IPRemoveOverlappingMatches`（旋转矩形 + AABB 预筛），**条件执行**：
  组内/跨模型分支取决于多模型、角度段、层号差等（`a35<=1` 时跳过最终跨模型
  NMS）。单模型单段的简单搜索在我们的探针中 0 次调用；`MaxOverlap` 在这些
  路径上由候选局部极大/细化阈值承担。输出前 `score` 排序 → `NumMatches`
  截断 → 多键稳定排序。
- 本实现：[rectOverlapRatio](shapeMatch.cpp#L4670) 先 AABB 预筛，再精确凸
  多边形裁剪，交集面积 / 较小矩形面积；按 score 降序、`NumMatches` 截断，
  **只有一轮、每次 find 都执行**（[shapeMatch.cpp:5700-5733](shapeMatch.cpp#L5700-L5733)）。
- 语义一致（`MaxOverlap` 定义相同），差异在**触发条件**、轮次和 tie-break 键。
  详见 [HALCON_CANDIDATES_NMS.md](HALCON_CANDIDATES_NMS.md)。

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

### 6.2 221 案例回归（2026-11-08，min_size + 图像版 auto NumLevels）

- recall **64.71%**（上一轮 HALCON 网格版 63.97%，旧基线 61.03%）
- matched **352**，accurate **198**，precision **53.17%**
- mean pos **1.19px**
- mean angle **1.28°**；Dst10 的 180° 对称歧义把均值拉高，剔除后 **0.18°**
  （上一轮剔除 Dst10 为 0.20°）
- find 总耗时 **7210ms**（HALCON golden 同套件合计 **6873ms**），**0 error**

scaled 子集：case2 的 6 个 scaled/aniso 场景全部 ok；test_scale_rot 4/4；
cap_s090/r25 仍 0 匹配（粗层峰偏，未做经验补偿）；brake bike 现在与
HALCON 一样用 3 层（之前 5 层），部分场景开始命中（11 个里 5 个有匹配），
总耗时 300–380ms/例，仍快于 HALCON 的 300–670ms/例。

与上一轮相比：33 个变差/45 个变好（相对更旧的 baseline）；相对上一轮
HALCON 网格版是 15 个变差/13 个变好，整体 matched +4、recall +0.74pp、
mean pos 1.21→1.19、剔除 Dst10 的角度 0.20→0.18°。变差集中在
pcb_focus 的 acc−1（亚像素位置小幅变化）与 wire（auto Contrast low
偏差导致 min_size 4 vs 5，属已知的 auto Contrast 未闭环项）。

### 6.3 1105 电池托盘（360°，min-score 0.5，各取 50 个匹配，角度按 180° 对称折算）

| 模板 | 平均角误差（mod 180°） | 中位角误差 | 我们 / HALCON 匹配数 |
|---|---:|---:|---:|
| bigModel1 | 0.34° | 0.19° | 50 / 50 |
| bigModel2 | 0.45° | 0.29° | 50 / 46 |
| bigModel3 | 1.11° | 1.06° | — |
| bigModel4 | 2.78° | 1.59° | — |

bigModel1/2 为 2026-11-08 复测（`cmp_1105.py --auto-halcon`）；bigModel3/4
沿用上一轮测量。bigModel3/4 是弱纹理/重复纹理模板，位置配对本身存在歧义。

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

1. **视图构造/坐标约定（当前主要缺口，2026-11-08 两次更正）**：
   - ✅ 默认路径**不预生成视图**：运行时 `byte_183CAD600=0`；benchmark
     参数创建 brake 模型时 `IPShapeModelGenerateView` 只被调用 9 次
     （3 层 × {0,±step}，scale=1，dRow..dAniso 全 0）。搜索时按需构造视图，
     与我们的 `makeView` 同架构；“训练期视图 LSQ”不是默认路径的一部分。
   - ✅ 查找侧点变换的取整已反编译（`sub_1823A7180`，
     `IPMatchShape.c:5437/5725`）：
     `offset = cvtps_epi32(rotated − 0.5)`，两轴都是 floor。
   - 我们的 `makeView` 是“行 round、列 floor”，且模型点坐标与 HALCON 差
     逐层平移 `δ_l = 1 − 0.5/2^l`（L0 561 vs 540 点，89% 点在 0.5px 内）。
   - A/B：把点平移 δ_l 并两轴 floor 后，brake bike 06 的第 2 名与 HALCON
     对齐（我们 `0.6535 @ (273.37,530.66,123.20°)` vs HALCON
     `0.6490 @ (273.31,530.82,123.27°)`），ground truth 5/5；但 selftest
     “角度误差 <0.5°”1 项失败，且 #1/#3 仍不同，因此**未采用**。
   - 近简并姿势上的分数差仍是 0.01–0.04 且随角度变号
     （bike06：HALCON H1 `0.7181` vs 我们 `0.6708`；HALCON 的我们位姿
     `0.6759` vs 我们 `0.707–0.720`），机制尚未完全闭环。
   > 更正：早先“注入 HALCON 点表后 0.6818→0.7273”的实验是在受限
   > 角度/尺度下做的，create 参数不同导致**模型不同**（层数/网格），
   > 不能作为证据，该结论已撤销；完整 benchmark 模型下注入只 +0.013。
2. **模型点表小缺口**：brake 模板（benchmark scaled 模型）L0 561 vs
   我们 540 点；按逐层原点约定对齐后 89% 点在 0.5px 内（L1 77%、
   L2 79%）。在完整 benchmark 模型上注入 HALCON 点表只把 top-1 分数
   从 0.707 提到 0.720、**位姿不变**，因此它是 ~0.01 级的小项。
   逐点对齐仍有价值（`IPShapeModelExtractLevelPoints` 的亚像素定位与
   thinning/min_size 区域），但不是当前主要矛盾。
3. **视图偏移逐轴取整（与第 1 条合并）**：HALCON 的精确公式已确认是
   `cvtps_epi32(x−0.5)`（两轴 floor）；我们保持“行 round、列 floor”。
   历史 A/B：两轴 round selftest PASS、221 accurate 232 / pos 0.89px
   但 recall 62.13%；两轴 floor selftest FAIL。δ_l+floor 组合也因 selftest
   角度项失败未采用。默认暂不改。
4. **auto Contrast 的 low 端在少数模板上偏差**：25 模板 MinContrast 是
   25/25，但 Contrast low 未做全量 oracle；wire 的 create 自动值是
   17/18，我们给 1/18，导致 auto min_size 4 vs HALCON 5、模型点
   771/397/182/70 vs 777/390/172/61。这属于 auto Contrast 机制
   （0x23EDC80）尚未逐行闭环的部分，不是 min_size 公式的问题。
5. **cap_s090/r25 的宽尺度范围**：粗层位置峰偏 1–2 个粗层像素，
   5×5 细化窗覆盖不到真峰；按用户要求不做窗口/候选 bin 经验补偿，
   在 HALCON 语义内仍未闭环。
6. **候选管理**：HALCON 是“顶层全图扫描 + 细化级联”——顶层 SIMD 核
   append 到 `HMatchInfoList`，之后每层只把 best > s_l 的细化候选取入表，
   逐层收敛（不是每层独立全图扫描）；2026-11-08 已按实测阈值
   `s_l = MinScore·(0.9+0.1·Greediness)^l` 对齐顶层与逐层淘汰。
   剩余差异是候选表结构/空间哈希与我们的 vector + 位置轮转配额。
   完整对照见 [HALCON_CANDIDATES_NMS.md](HALCON_CANDIDATES_NMS.md)。
7. **打分数值细节**：HALCON int32 梯度 + 内核内转换、RL/掩码边界；
   我们 float32 padded 梯度 + replicate 边界。数值等价，累加顺序与
   FMA 收缩会带来 1e-7 级差异。
8. **结果 NMS 的触发条件**：HALCON 的 `IPRemoveOverlappingMatches` 是
   条件执行（单模型/单段/同层可能一次都不调用）；我们每次 find 都做
   一轮贪心。两者 `MaxOverlap` 定义相同，但触发/轮次/tie-break 不同。
9. **45° 方向过滤**：HALCON 只作用于全分辨率轮廓列表（`+0x48`），
   匹配点（`+0x40`）不受影响；我们没有该列表，因此也没有这一步。
10. **平面可变形匹配 / NCC**：不在本文范围，分别见
    `planarDeformMatch.cpp` 与 `nccMatch.cpp`。
11. **高层点数截断阈值**：HALCON 用 `<4`（无预生成时看该层点数），
    本实现历史上用 `<8` 的经验阈值；这是已知的非 HALCON 项，早于本轮
    scaled/min_size 改造，暂保留以避免无关回归。

---

## 8. 源码索引

| 功能 | 位置 |
|---|---|
| 灰度化（HALCON 整数公式） | [shapeMatch.cpp:249](shapeMatch.cpp#L249) |
| 2×2 均值金字塔 | [shapeMatch.cpp:281](shapeMatch.cpp#L281) |
| 金字塔构建 | [shapeMatch.cpp:303](shapeMatch.cpp#L303) |
| IPEstimateNoise 复刻 | [shapeMatch.cpp:388](shapeMatch.cpp#L388) |
| Sobel（整数 >>2） | [shapeMatch.cpp:676](shapeMatch.cpp#L676) |
| padded 搜索梯度 | [shapeMatch.cpp:727](shapeMatch.cpp#L727) |
| auto Contrast（含空候选兜底） | [shapeMatch.cpp:1553](shapeMatch.cpp#L1553) |
| 模型点提取（NMS/细化/滞后/gen_contours_skeleton_xld 链/LCG 置换） | [shapeMatch.cpp:2634](shapeMatch.cpp#L2634) |
| auto min_size（3% 面积分位） | [shapeMatch.cpp:2569](shapeMatch.cpp#L2569) |
| min_size 8 连通段过滤 | [shapeMatch.cpp:2608](shapeMatch.cpp#L2608) |
| 自动层数 `IPEstimateShapeModelLevels`（图像版） | [shapeMatch.cpp:2893](shapeMatch.cpp#L2893) |
| 建模主流程 | [shapeMatch.cpp:3049](shapeMatch.cpp#L3049) |
| auto AngleStep | [shapeMatch.cpp:2773](shapeMatch.cpp#L2773) |
| 视图生成（整数偏移 + 法向） | [shapeMatch.cpp:3705](shapeMatch.cpp#L3705) |
| 连续位姿打分 | [shapeMatch.cpp:3891](shapeMatch.cpp#L3891) |
| AVX2 打分核 + 贪心早停 | [shapeMatch.cpp:4181](shapeMatch.cpp#L4181) |
| 二次曲面 LSQ | [shapeMatch.cpp:4493](shapeMatch.cpp#L4493) |
| 查找主流程 | [shapeMatch.cpp:4728](shapeMatch.cpp#L4728) |
| 每层角度/尺度网格 + 顶层扫描 | [shapeMatch.cpp:4789](shapeMatch.cpp#L4789) |
| 逐层细化 | [shapeMatch.cpp:5280](shapeMatch.cpp#L5280) |
| 亚像素 LSQ + 连续重打分 | [shapeMatch.cpp:5553](shapeMatch.cpp#L5553) |

---

## 9. 一句话总结

两边的**数学模型已经对齐**：同一套灰度化、2×2 均值金字塔、整数 Sobel 刻度、
NMS/细化/滞后、点表、归一化点积、贪心早停、二次曲面 LSQ 和旋转矩形 NMS。
剩余差异集中在**工程实现和训练侧预处理**：HALCON 预生成视图并做训练期 LSQ，
我们用查找期解析旋转 + 连续重打分；HALCON 用 int32 梯度和 RL 掩码，
我们用 float32 padded 梯度；候选管理与结果 NMS 仍是简化版。
auto NumLevels（含低尺度预处理）与 min_size 已逐行复刻并在 8 个模板上
逐层对齐。2026-11-12 修正了点表 LCG 的槽位写语义（此前直接交换点数组，
得到的是 HALCON 的逆置换）：U.png 的 L2/L1 点表与 HALCON dump 同索引
**34/40、80/90**（修正前 3/40、2/90），用户 U.png + M12 在 MinScore 0.9
下双实例全中（HALCON 的 2 个实例位置差 ≤0.014px）。
2026-11-13 起 auto **角度步长的 0.85 自检**也已复刻（变换层图 + 区域位图
+ 带符号 cos 均值）：27 个普通模型的减半决策 **27/27 与 HALCON 一致**，
减半后的 step0 与 `angleStepOut[0]` 逐位相同。
同一轮把 auto 步长改为**逐层独立**：每层用该层区域半径
`acos(1-2/R_l²)`/`2/R_l`/`√2/行|列半径`，探针 dump 与本实现逐位一致
（scale/aniso 模型行/列全层亦然）；自检减半是整轴所有层 ×0.5。
scale/aniso 轴的自检：用“栈帧分数数组 oracle”（聚合前读 sub_1823E7D60
的 6 个分数/层）与记录/平面 dump **逐位验证了分数公式**（同像素单位
梯度、中心平面只在 `erode(V_center,3)` 内有效、MinContrast 门限、
分母=全部视图记录数），并按 EA800 的区域语义（填充画布 + 有效域腐蚀 +
中心平面 1px 内缩判有效）移植；逐视图分数与 HALCON 栈帧数组逐位相同
（cap L4 四值 0.979719/0.977264/0.938662/0.865407），三套自检审计
**scaled 25/25、aniso 25/25、角度 27/27**，自 2026-11-14 起
scale/aniso 自检在建模时**默认启用**（触发时该轴 auto 步长全层 ×0.5，
a11 用 level-0 min_size）。
在 221 案例上，当前实现 recall **85.29%**、mean pos **0.23px**、
mean angle **0.41°**、matched **464**、accurate **426**、0 error；
**wire 11 例全部 ok**、`cap_s090` 两例 OK，find 总耗时 **7407ms**
（HALCON 6873ms）。第五十八至六十一轮的默认变更：best-first 平手规则
（无效视角不参与“最优”）、去掉顶层候选上限、细化列窗口 ±4、最终层桶合并
关闭、尺度离散“半值向上”（cap L3 0.9333、bike L2 0.4333）。
仍未闭环：**粗层分数差 ~1e-3 级导致近并列峰翻转 argmax**（1105 的
0°/180° 对称峰与重复晶格、pcb_focus extent-0、wafer 重复 die、brake bike；
这是 80 missing 的总根因，FMA 假说已 A/B 排除）、配额块插入/裁切的精确
顺序、scale/aniso 自检的仿射简单路径边界语义（IPBImageTransform 的越界
外推 + Sobel 边界）、U.png L0 的 junction 起点分支（emitted 链序整体逆序）、
pcb L1 的 junction 链分组（10/108 组）、pcb L0 细化掩膜差异。
