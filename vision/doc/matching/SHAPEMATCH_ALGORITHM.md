# shapeMatch 算法说明（HALCON 20.11 复刻）

- 最后更新：2026-11-16
- 代码：`matching/shapeMatch.cpp` / `matching/shapeMatch.h`（下文行号均指该文件）
- 目标：`create_shape_model` / `create_scaled_shape_model` /
  `create_aniso_shape_model` 与对应的 `find_*_shape_model` 的**逐像素/逐点/
  逐分数**复刻。每个关键行为都在代码里标了 HALCON RVA、反编译行号或探针结论；
  本文件把这些结论按“建模 → 查找 → 细化 → 亚像素”串成一份可读的实现说明。
- 证据等级：`【反编译】`= 直接读到伪代码/汇编；`【探针】`= 运行时钩内部函数
  dump；`【Oracle】`= 用公开算子/独立实现对照；`【A/B】`= 回归套件切换实验。

---

## 0. 速览

```
create_shape_model
  ├─ 灰度化 (9797R+19234G+3735B+0x4000)>>15
  ├─ 2×2 均值金字塔 (floor 尺寸)
  ├─ 逐层整数 Sobel（>>2 归一化）
  ├─ 阈值(low) → NMS → IPThinning → 滞后(high→low) → 8 连通段 min_size 过滤
  ├─ XLD 链分解 → stride 采样 → 每点亚像素(t) → 法向 → LCG 置换
  ├─ auto Contrast / MinContrast / min_size / Optimization / NumLevels
  ├─ 每层区域半径 R_l → auto 角度/尺度/aniso 步长 → 0.85 自检
  └─ 每层角度/尺度离散化 → 模型头 + 点表 (+ stage-2 轮廓点表)

find_shape_model
  ├─ 请求范围 ∩ 模型范围 → 每层角度/尺度索引区间
  ├─ 搜索图 2×2 均值金字塔 + Sobel padding 平面
  ├─ 逐层按需生成“视角”（先缩放后旋转，法向 A^-T，整数偏移）
  ├─ 顶层：角度×尺度全区域 AVX2 打分 → 3×3 局部极大
  ├─ 跨角度/尺度候选 NMS（1.5px / ±1 网格）
  ├─ 逐层细化：5×5 位置 + ±1 角度/尺度种子 → BCC40 best-first 26 邻域
  ├─ 每层按 s_l 过滤 + NumMatches 分数带配额
  ├─ 最低层：分数面 3^k 二次 LSQ（位置/角度/尺度）
  ├─ 第二级亚像素：全分辨率边缘搜索 + 稳健 LSQ（2/3/4/5 元）
  └─ 结果 NMS（旋转矩形重叠）+ NumMatches
```

---

## 1. 约定与数据结构

### 1.1 坐标/角度

- 图像坐标：行 `row` 向下、列 `col` 向右；像素中心为整数坐标。
- 模型参考点（`get_shape_model_origin`）：`originCol=(roi.width-1)/2`、
  `originRow=(roi.height-1)/2`（[shapeMatch.cpp:3844-3845](shapeMatch.cpp#L3844-L3845)）。
- 第 `l` 层模型点坐标的相对原点：
  `orgR=(originRow+0.5)/2^l - 0.5`，`orgC=(originCol+0.5)/2^l - 0.5`
  【反编译 `IPShapeModelExtractLevelPoints`；探针逐点验证】。
- 角度单位弧度，正方向为逆时针；输出角度与 HALCON 同号。
- 变换顺序与 HALCON 一致：**先按 (ScaleRow, ScaleColumn) 缩放，再旋转**；
  法向按 `A^{-T}` 变换（`A=R·S`），即先逐轴除以尺度再旋转
  （[shapeMatch.cpp:5222-5245](shapeMatch.cpp#L5222-L5245)）。

### 1.2 主要结构

| 结构 | 内容 | 代码 |
|---|---|---|
| `CreateParams` | Contrast/MinContrast/min_size/Optimization/Metric/NumLevels/角度/尺度/ROI/mask | `shapeMatch.h` |
| `ModelPoint` | 相对参考点的 `(row,col)`、单位梯度 `(dRow,dCol)`、`mag` | [shapeMatch.h:92](shapeMatch.h#L92) |
| `ModelLevel` | 该层评分点 `points`、stage-2 轮廓点 `contourPoints`、`numScale/scaleStep/numAniso/anisoStep/numAngle/angleStep` | `shapeMatch.h` |
| `ShapeModel` | 层数组、`originRow/Col`、`angleStart/Extent/Step`、`scale*`、`aniso*`、`minContrastUsed` 等 | `shapeMatch.h` |
| `Pose` | 查找/细化中的候选（层坐标 row/col、angle、scaleR/C、score、角度/尺度索引） | [shapeMatch.cpp:4903](shapeMatch.cpp#L4903) |
| `View`/`KPoint` | 某 (角度,尺度) 的量化视图：整数偏移 `(iR,iC)` + 单位方向 `(dR,dC)` | [shapeMatch.cpp:5199-5283](shapeMatch.cpp#L5199-L5283) |

---

## 2. 创建模板

入口：`createShapeModelImpl`（[shapeMatch.cpp:3808](shapeMatch.cpp#L3808)）；
三个公开创建函数只是 `scaleKind` 不同（[4811-4825](shapeMatch.cpp#L4811-L4825)）。

### 2.1 输入、ROI 与 mask

- 任意通道转灰度：HALCON 定点权重 `(9797R+19234G+3735B+0x4000)>>15`
  （[339-364](shapeMatch.cpp#L339-L364)）。
- ROI 缺省为整幅模板；ROI 小于 8×8 报错。
- `mask` 为空表示 ROI 内全 1；尺寸可以是整幅模板或 ROI，内部裁到 ROI 并转 RLE。
- 逐层 mask 用 `downsampleMaskCoverage` 按覆盖率降采样；非全 mask 时模型点还要
  经过该层 mask 过滤。

### 2.2 金字塔

HALCON `IPCreatePyramid` 的 2×2 均值 + floor 尺寸：

```
out(r,c) = (I(2r,2c)+I(2r,2c+1)+I(2r+1,2c)+I(2r+1,2c+1)+2) >> 2
out 尺寸 = floor(w/2) × floor(h/2)
```

代码 [shapeMatch.cpp:371-404](shapeMatch.cpp#L371-L404)。用 `dump_pyramid` 探针
钩 35 个调用点，模型侧/查找侧逐像素 0 差异【探针】。

### 2.3 梯度

- 对**原始层图**做整数 Sobel（模型点提取不做任何高斯预平滑；HALCON 的
  `IPGauss` 只用于 auto Contrast 的阈值估计）【反编译 + A/B】。
- 单边最多 `4×255=1020`，SIMD 全程 int16，最后 `>>2` 转 float：
  `gx=(I(r-1,c+1)+2I(r,c+1)+I(r+1,c+1)) - (I(r-1,c-1)+2I(r,c-1)+I(r+1,c-1))`
  再除 4（[shapeMatch.cpp:766-830](shapeMatch.cpp#L766-L830)）。
- 建模侧最外一圈梯度置 0（HALCON `HRLClipp(region,1,1,W-2,H-2)`，[2656-2685](shapeMatch.cpp#L2656-L2685)）。
- 查找侧用 `sobelPadded`：只对原图求导，再把边缘梯度按 replicate 扩到 padding，
  避免整幅 copyMakeBorder（[832-900](shapeMatch.cpp#L832-L900)）。

### 2.4 边缘提取链（模型点与轮廓点）

`extractEdgesHalcon`（[shapeMatch.cpp:2857](shapeMatch.cpp#L2857)）内部已按
HALCON 建模链命名拆成若干段；它**不是**公开算子 `edges_sub_pix`，而是
`create_shape_model` 内部的 Sobel→阈值/NMS→细化→滞后→XLD 链：

1. 阈值/NMS：`edgeMaskQuantized(gx,gy,mag,low,low,max(low,MinContrast))`
   （[2266](shapeMatch.cpp#L2266)）。建模入口按 HALCON 钳位：`low==0 → 1`、
   `high>=low`（[2899-2910](shapeMatch.cpp#L2899-L2910)）【反编译 IPMatchShape.c:31547-31558】。
2. 图像域裁剪（alpha/ROI）在阈值/NMS 之后、细化之前。
3. `IPThinning`（区域形态学细化，`thinMaskDispatch` [2553](shapeMatch.cpp#L2553)）。
4. 滞后：在细化轮廓内做 `high→low` 的 8 连通生长（`thinHysteresis`
   [2572](shapeMatch.cpp#L2572)）。
5. 段过滤：8 连通段面积 `< min_size` 删除（`filterSmallSegments`
   [2672](shapeMatch.cpp#L2672)）。
6. 两条输出：
   - `contourPoints`：**细化前**边缘区域的逐像素亚像素点表（stage-2 用，
     `|gr·t|≤0.8 && |gc·t|≤0.8`，记录 `x=row-refRow-gr·t`），由
     `emitContourPoints` [2788-2834](shapeMatch.cpp#L2788-L2834) 生成，
     对应 HALCON `level+0x48`【反编译 31795-31840】；
   - `points`：细化后的 XLD 链采样点（评分点表），每个像素由
     `scorePointAt` [2835-2856](shapeMatch.cpp#L2835-L2856) 做亚像素修正，
     XLD 预处理在 `preprocessXldSkeleton` [2703-2787](shapeMatch.cpp#L2703-L2787)。

两次调用建模链（[4070-4116](shapeMatch.cpp#L4070-L4116)）对应 HALCON 的
“先估参数、再正式提取”：第一遍在 `Contrast='auto'` 时估 `min_size` 并取
未钳位阈值的 L0 细化区域（面积定 stride、半径与 0.85 自检区域）；第二遍
把阈值 0→1、`high>=low` 钳位后生成评分点与 `contourPoints`。

### 2.5 auto 参数

| 参数 | 语义 | 代码/证据 |
|---|---|---|
| Contrast | `auto` 走 F 曲线 + 直方图两次候选扫描（`acEstimate`）；单值元组 → `lo=hi=v`；`[lo,hi]` 分别使用；第三项是 `min_size` | [925-2289](shapeMatch.cpp#L925-L2289)（`acEstimate` [1554](shapeMatch.cpp#L1554)） |
| MinContrast | `<0`=auto：`round(2.5·σ)`，σ 由 `IPEstimateNoise`（Foerstner→Immerkær）得到；反编译语义：`contrastGiven || minContrastAuto` 时再钳到 `contrastLow`（显式 Contrast 也钳，显式 MinContrast + auto Contrast 不钳）。详见 2.5.1 | [3964-4053](shapeMatch.cpp#L3964-L4053)、[742-769](shapeMatch.cpp#L742-L769) |
| min_size | 显式值直接用；auto 在 L0 细化区域上取 3% 面积分位；逐层 `>>l` | [3985-4010](shapeMatch.cpp#L3985-L4010) |
| Optimization | `auto` 按 L0 细化面积分档 stride：≤1400→1、≤2100→2、≤2800→3、否则 4 | [4048-4064](shapeMatch.cpp#L4048-L4064)【反编译 IPMatchShape.c:36829-36848】 |
| NumLevels | `IPEstimateShapeModelLevels` 的距离变换判据（`estimateHalconLevelsImage`） | [3633](shapeMatch.cpp#L3633)、[4145-4166](shapeMatch.cpp#L4145-L4166) |

#### 2.5.1 `MinContrast='auto'` 与 `estimateNoiseHalcon`

`estimateNoiseHalcon`（[742-769](shapeMatch.cpp#L742-L769)）复刻 HALCON
`IPEstimateNoise`，内部拆成 `buildNoiseContext`（公共前置，[570-639](shapeMatch.cpp#L570-L639)）、
`immerkaerNoise`（mode 1，[641-660](shapeMatch.cpp#L641-L660)）、
`foerstnerNoise`（mode 0，[662-731](shapeMatch.cpp#L662-L731)）。
它在**模板 bbox/ROI** 的 8 位灰度图上估计噪声；调用点
[3964-3971](shapeMatch.cpp#L3964-L3971)：

```cpp
const HalconNoiseEstimate ne = estimateNoiseHalcon(gray(roi));
const double noise = ne.ok ? ne.sigma : -1.0;
autoMinContrastValue = std::round(2.5 * std::max(noise, 1.0));
```

输出结构 `HalconNoiseEstimate`（[734-740](shapeMatch.cpp#L734-L740)）：

| 字段 | 含义 |
|---|---|
| `ok` | 直方图/区域面积等公共前置是否成功 |
| `sigma` | 最终 σ：Foerstner 非 0 用它，否则用 Immerkær |
| `foerstner` | mode 0 结果 `0.5·√τ` |
| `immerkaer` | mode 1 结果 `√(π/2)·Σabs(M*I) / (6·area(R))` |

处理流程：

1. **直方图选带**（[580-609](shapeMatch.cpp#L580-L609)）：统计 256 bin 灰度
   直方图，首/末非空 bin 记为 `f/l`；区间内非空 bin 少于 3 个直接失败。若
   端部 bin 数超过相邻 bin 的 2 倍（或相邻为空），则 `lo=f+1`、`hi=l-1`；
   **只有两端都内移**时才按 `[lo,hi]` 阈值化，否则用整幅区域。
2. **区域 + 腐蚀**（[610-640](shapeMatch.cpp#L610-L640)）：按上述阈值生成
   0/255 掩膜，做 3×3 腐蚀（边界补 0）；腐蚀后像素数 `< 50` 失败。该区域
   `R` 是后续所有统计的支撑域。
3. **Immerkær**（[641-660](shapeMatch.cpp#L641-L660)）：只在 `R` 上累加
   3×3 拉普拉斯响应绝对值，得到 `σ1`。
4. **Foerstner**（[662-731](shapeMatch.cpp#L662-L731)）：在 `R` 上对梯度平方
   做阈值不动点迭代，得到 `σ0`。
5. **输出选择**（[748-766](shapeMatch.cpp#L748-L766)）：`σ0 != 0` 时
   `sigma=σ0`，否则回退到 Immerkær；`ok` 只表示公共前置成功，mode 0 失败
   不会把 `ok` 置 false。

**Foerstner 的不动点迭代**（[662-731](shapeMatch.cpp#L662-L731)）：

这里的“平坦区域”不是空间连通区域，也不会“处理完一个区域再处理下一个”。
区域 `R` 固定不变；每轮只是按新阈值 `tau` 从同一批像素里重新选低梯度集合：

```text
g² = gx² + gy²，gx=I(c+1)-I(c-1)，gy=I(r+1)-I(r-1)
tau = 4·s²                         // s = Immerkær σ
repeat:
    t = floor(tau + 0.5)
    S = { p∈R | g²[p] <= t }       // 本轮“平坦”像素集合
    tau_new = 2.39221119 · mean(g²[S])
    delta = tau_new - tau
    if |delta| <= 0.05: 收敛，取 tau_new
    if 更新方向反复且幅度不降: 振荡，取 (tau+tau_new)/2
    tau = tau_new
until 收敛 / 失败
sigma0 = 0.5·sqrt(tau)
```

- 首轮 `|S| < 50` 时把 `tau` 跳到 `16s²` 重试一次；仍不足则 mode 0 失败，
  调用方使用 Immerkær 的 `sigma`。
- 最多 100 轮；整数取整可能造成小范围振荡，因此专门有“振荡取中点”分支。
- 系数 `2.39221119` 按截断卡方分布标定：对加性白噪声，`gx`、`gy` 的方差
  都是 `2σ²`，所以 `E[g²]=4σ²`；该系数使固定点落在 `tau≈4σ²`，从而
  `σ0=0.5√tau≈σ`。

**MinContrast 的钳位（反编译确证）**：`EstimateMinContrast` 末尾为
`if (contrastGiven || minContrastAuto) minContrast = min(minContrast, contrastLow);`
（`IPFinishShapeModelSub.clean.c`；IPMatchShape.c:35972 之后）。因此显式
Contrast + 显式 MinContrast 也会钳位；只有 `Contrast='auto'` 且 MinContrast
为字面值时不钳。旧实现只钳 auto 分支，2026-11-17 按证据修正
（[4043-4053](shapeMatch.cpp#L4043-L4053)）。

#### 2.5.2 公开的 `estimate_noise(Image,Method,Percent:Sigma)`

`shapeMatch.h` 暴露 `NoiseMethod` / `NoiseStatus` / `NoiseEstimate` 和
`EstimateNoise(image, method, percent)`（实现
[8425-8465](shapeMatch.cpp#L8425-L8465)）。

- Method 整数映射（反编译 CIPNoise.c 的算子包装）：`'foerstner'=0`、
  `'immerkaer'=1`、`'least_squares'=2`、`'mean'=3`。
- Percent：文档为“所用图像点的百分比”，默认 20；包装里校验
  `1 < Percent <= 50`（否则错误 1302；`sub_181114CA0` / `0x181115501`）。
  mode 0/1 完全不读 Percent（文档也明示结果与 Percent 无关）；mode 2/3
  才用它选“最均匀的 Percent% 像素”
  （`sub_181119E20`/`sub_181119480`：IPEdges → HPercentRange → 阈值区域）。
- 当前只交付 mode 0/1（25 个模板与 HALCON 误差 <1e-4）；mode 2/3 返回
  `UnsupportedMethod`，不给出未验证数值。
- 状态码：非法方法 1301、非法 Percent 1302、均匀区域不足/不收敛 3175。

### 2.6 XLD 链分解与点表

细化区域经 `HXLDGenBin/HXLDGenCont` 等价实现转 XLD：

1. 预处理：把区域编码成 1/2，先填补“上下左右四邻域全前景”的孔洞，再按
   行优先删除 8 连通冗余像素（直角拐点、2×2 块对角等）——不能跳过
   （[2760-2860](shapeMatch.cpp#L2760-L2860) 注释与实现）。
2. junction 用 6 个 3×3 模板×4 旋转标记；外层线性游标；普通走法按方向评分
   （未访问=3、junction/visited=2，visited 抑制环上方向），方向顺序
   **顺时针 NW,N,NE,E,SE,S,SW,W**；junction 起点首步用另一套方向评分。
3. 每条链取下标 `0,s,2s,…`，`L%s≠0` 时补最后一点；梯度为 0 的点不输出。
4. 无分叉闭合轮廓在末尾重复扫描起点一次。
5. 写表后做 LCG 置换：`state=1664525·state+1013904223`，seed 0，5n 次交换，
   下标 `(int)(state·n/4294967295)`；**语义是写槽位** `out[perm[k]]=emitted[k]`
   （[3300-3330](shapeMatch.cpp#L3300-L3330)）【反编译 IPMatchShape.c:32148-32156】。

Oracle：公开算子 `gen_contours_skeleton_xld(Skeleton,1,'filter')` 与本实现的
链/点表逐点一致（wire 777=777、合成圆 832=832、pcb_focus 3256=3256）。

### 2.7 每点亚像素

细化后每个边缘像素沿法向 `(uy,ux)` 用 3 邻域灰度/梯度求位移 `t`
（`sub_1823D9000` 语义，`|t|≤1.5`），模型点为

```
p.row = row + 0.5 - uy·t
p.col = col + 0.5 - ux·t
```

（a15 约定，[2835-2856](shapeMatch.cpp#L2835-L2856)）。梯度方向取该点的单位梯度，
与亚像素位置一起进入 `ModelPoint`。

**是的，模板点是亚像素的**：细化只决定“哪些像素”，随后 `scorePointAt`
（评分点）和 `emitContourPoints`（stage-2 轮廓点）都会调用
`gradientSubpixelRaw`（[2521](shapeMatch.cpp#L2521)，HALCON
`sub_1823D9000`）求 `t`，再按 `row+0.5−uy·t` 输出。旧的
`gradientSubpixel`（3×3 二次拟合）、`thinEdgeMask`（Zhang-Suen）和
`extractEdges` 已确认无调用点并在 2026-11-17 删除；`thinMaskDispatch`
（`regionMorphology::Thinning`）是唯一在用的细化入口。

### 2.8 层数裁剪

- auto 层数由距离变换判据决定后，若某层点数过少会被裁掉。
- 当前保留一条历史经验：顶层点数 `<8` 时砍掉该层（HALCON 的截断阈值是 4，
  本实现用 8，属于已知的非 HALCON 项，[4216-4222](shapeMatch.cpp#L4216-L4222)）。

### 2.9 auto 步长与 0.85 自检

每层区域半径（`computeLevelRadii`，[3807-3852](shapeMatch.cpp#L3807-L3852)）：

```
R_l       = max sqrt(dr²+dc²)   （该层细化区域像素到取整层中心）
rowR_l    = max |dr|,  colR_l = max |dc|
```

auto 步长（逐层独立，不是从 L0 按 2× 递推）：

```
angleStep_l   = acos(1 - 2/R_l²)              （无 π/16 上限）
scaleStep_l   = 2/R_l
anisoRowStep_l= √2/rowR_l,  anisoColStep_l = √2/colR_l
```

【反编译 `sub_1823E4620` 36245-36350 + 探针 `dump_auto_steps`】

**0.85 自检**（`sub_1823E7D60`，[4258-4740](shapeMatch.cpp#L4258-L4740)）：
对每层按名义位姿 ±半步生成视图（角度偏移 `step0/2`、逐层 ×2、上限 π/16），
把该层图做 `IPBImageTransform`（角度轴：双线性；尺度轴：抗混叠
`n=trunc(1/s+0.995)` 的 n×n 子样本取整平均），在变换图上重走
Sobel→阈值/NMS→细化→滞后，取同像素单位梯度的带符号 cos 均值；任一层任一方向
`<0.85` → 该轴 auto 步长数组**所有层 ×0.5**。

- 角度轴：27 个模板逐项一致（仅 brake/wire/U/1113 减半），减半后的
  `angleStepOut[0]` 与 HALCON 逐位相同【探针 oracle】。
- scale/aniso 轴：25 模板决策审计 25/25【探针】。
- 变换区域语义：`V`=变换图写出区域，`R_t=HRLRegionTransform(该层 pyramid region)`，
  阈值域 `erode(V,3)∩R_t`，Sobel 域 `erode(V,3)∩dilate(R_t,2r+1)`；
  非矩形域边界用切比雪夫半径 √0.5 栅格化【探针 `probe_rt`】。

### 2.10 离散化与网格对齐

- 第 0 层角度：`halconAngleLevel0` 做“起点按步长对齐 + 近整圈提升”
  （[3502](shapeMatch.cpp#L3502)、[4731-4737](shapeMatch.cpp#L4731-L4737)）：
  对齐后补一个采样点，若 extent 越过 `float(2π)` 就转整圈
  （`n=round(2π/step)`、`step=2π/n`、用原始起点重新对齐）。
- 上层角度：`min(π/16, 2·prevStep)`，非整圈 `n=round(extent/step)+1`、
  整圈 `n=round(2π/step)`；`n=max(n,2)`（[4770-4800](shapeMatch.cpp#L4770-L4800)）。
- 尺度/aniso：`n=max(2, round(range/step)+1)`，`stepEff=range/(n-1)`；
  `alignScaleRangeToOne` 让 1.0 落在网格上（[3455-3478](shapeMatch.cpp#L3455-L3478)）。
- 最粗层退化：半边已超过整个范围时该维 `n=1`。

### 2.11 模型内容与序列化

- `ShapeModel` 保存层点表、stage-2 轮廓点、每层网格、auto 使用的
  Contrast/MinContrast/min_size、角度/尺度范围与步长。
- `save/load`（[8285-8410](shapeMatch.cpp#L8285-L8410)）用于跨进程复用；
  模型文件格式版本变化会给出明确错误。

### 2.12 createShapeModel 逐层执行顺序

这一节把 2.1–2.11 串成实际执行顺序，入口
`createShapeModelImpl`（[3854-4819](shapeMatch.cpp#L3854-L4819)）。

#### 循环前（全局只做一次）

1. 灰度化、ROI（默认整幅）、mask；模型原点为
   `origin=(roi.x+(w-1)/2, roi.y+(h-1)/2)`（[3885-3893](shapeMatch.cpp#L3885-L3893)）。
2. 按 `scaleKind` 确定尺度范围；层数先按 `floor(log2(maxExtent))-2`
   计算，用户给了 `NumLevels` 就取较小值（[3925-3933](shapeMatch.cpp#L3925-L3933)）。
3. `buildPyramid` 建 2×2 均值金字塔（[3936](shapeMatch.cpp#L3936)）；逐层
   mask 用 `downsampleMaskCoverage` 降采样（[3978-3979](shapeMatch.cpp#L3978-L3979)）。
4. auto `MinContrast`：`estimateNoiseHalcon(gray(roi))`，再算
   `round(2.5·max(σ,1))`；之后按 `contrastGiven || minContrastAuto` 钳到
   `contrastLow`（[3964-4053](shapeMatch.cpp#L3964-L4053)，详见 2.5.1）。
5. 初始化 `cell`（auto Optimization 先按 1）、`modelLevels/levelEps/levelThin`；
   auto Contrast 只在第一次进层时由 `acEstimate` 计算一次，所有层复用
   （[4027-4040](shapeMatch.cpp#L4027-L4040)）。

#### 每层循环（`l=0..levels-1`，[4002-4214](shapeMatch.cpp#L4002-L4214)）

1. 取该层金字塔图 `pyr[l]`，计算 Sobel 梯度 `gx/gy/mag`。
2. 组装该层 `EdgeParams`：
   - `Contrast`：显式 low/high，或全局 auto 值；
   - `MinContrast`：显式值，或 auto 值；`contrastGiven || minContrastAuto`
     时再钳到 `ep.low`；
   - `minSize`：显式值，或 L0 自动估计后逐层右移 `minSize >> l`。
3. **第一遍 `extractEdgesHalcon`（不钳位）**：只为拿该层细化区域
   `levelThin[l]` 和面积 `thinArea`。L0 用面积决定 auto stride：
   `≤1400→1`、`≤2100→2`、`≤2800→3`、否则 `4`
   （[4070-4106](shapeMatch.cpp#L4070-L4106)）。
4. **第二遍 `extractEdgesHalcon`（钳位）**：生成评分点 `pts` 和 stage-2
   轮廓点 `contourPts`；提取链见 2.4（[4116](shapeMatch.cpp#L4116)）。
5. 点先按 `/2^l` 换回原图坐标，过滤 ROI 与该层 mask；再减去该层参考原点
   `(origin+0.5)/2^l-0.5`，写入
   `modelLevels[l].points/contourPoints`（[4129-4152](shapeMatch.cpp#L4129-L4152)、[4189-4191](shapeMatch.cpp#L4189-L4191)）。
6. L0 额外用 `levelThin[0]` 算 `maxRadius/regionRowR/regionColR`，供 auto
   步长使用（[4155-4187](shapeMatch.cpp#L4155-L4187)）。

#### 循环结束（[4216-4820](shapeMatch.cpp#L4216-L4820)）

1. `estimateHalconLevelsImage` 按距离变换收窄层数；顶层点数 `<8` 的层砍掉
   （[4144-4172](shapeMatch.cpp#L4144-L4172)）。
2. 用每层 `levelThin[l]` 算 `R_l/rowR_l/colR_l`，再算该层 auto
   angle/scale/aniso 步长（[4187-4250](shapeMatch.cpp#L4187-L4250)）。
3. 角度轴、尺度/aniso 轴分别做 0.85 自检；任一层任一方向低于阈值 →
   该轴所有层步长 ×0.5（[4272-4702](shapeMatch.cpp#L4272-L4702)）。
4. 尺度范围对齐到 1.0；L0 角度做网格对齐与近整圈提升
   （[4704-4726](shapeMatch.cpp#L4704-L4726)）。
5. 逐层离散化：`numScale/scaleStep`、`numAniso/anisoStep`、
   `numAngle/angleStep`；高层角度按 `min(π/16, 2·prevStep)` 递推
   （[4728-4790](shapeMatch.cpp#L4728-L4790)）。
6. 最粗层退化（半步超过范围 → 该维 1 个采样），返回 `ShapeModel`
   （[4792-4807](shapeMatch.cpp#L4792-L4807)）。

---

## 3. 查找模板

> 逐阶段展开（含伪代码、每个窗口/阈值/配额规则和代码行号）见
> [FINDSHAPEMODEL_ALGORITHM.md](FINDSHAPEMODEL_ALGORITHM.md)。本节只保留索引。

入口：`findShapeModelImpl`（[6744-8221](../../src/matching/shapeMatch.cpp#L6744-L8221)），
公开包装见 [8225-8273](../../src/matching/shapeMatch.cpp#L8225-L8273)。

### 3.1 请求范围 ∩ 模型范围

- 尺度/角度范围先与模型范围求交；无效直接返回空（[6625-6655](shapeMatch.cpp#L6625-L6655)）。
- 每层建三个轴网格（角度 `ag`、行尺度 `sg`、列尺度 `cg`）：
  `start=模型起点`、`n=该层离散数`、`step=该层步长`；
  请求范围只用来算索引区间 `lo/hi`（HALCON `IPComputeLevelRanges` 语义）：
  `lo=clamp(floor((req-start)/step+0.5),0,n-1)`（[6680-6745](shapeMatch.cpp#L6680-L6745)）。
- 角度查询区间按 2π 周期平移后与模型范围求交，整圈模型可跨 0/2π；
  单视图层（`n<=1`）只要请求区间与模型范围有交集就返回 idx 0
  （修复窄角请求下粗层无视图的问题，[6720-6800](shapeMatch.cpp#L6720-L6800)）。

### 3.2 搜索图金字塔、梯度与位置范围

整段已抽成 `buildSearchPyramid`（[6626-6742](shapeMatch.cpp#L6626-L6742)），
返回 `SearchPyramid{pyr,gx,gy,pad,stride,rows,cols,rLo/rHi/cLo/cHi}`：

- `buildPyramid`（2×2 均值）+ 顶层按 `floor(w/2^l)` 尺寸；搜索图小于 8×8 的层直接截断。
- 每层 `sobelPadded(pyr[l], 16, gx, gy)`：梯度平面带 16px replicate padding，
  评分时用 `rowP+pad` 访问。
- 梯度平面用 `thread_local` 复用，省 50–70MB 的分配/触页。
- 有效位置范围：默认 `border_shape_models=false`，用该层模型点包围盒
  （按请求最小尺度放宽）限制原点范围，模型放不下的位置不扫。

### 3.3 视角（view）生成

`makeView`（[5214](shapeMatch.cpp#L5214)）把模型点表转成某 (angle, scaleR, scaleC) 的
量化视图：

```
先缩放: (sr0,sc0) = (scaleR·p.row, scaleC·p.col)
再旋转: offR = -sa·sc0 + ca·sr0
        offC =  ca·sc0 + sa·sr0
法向:   aniso 时按 (dRow/scaleR, dCol/scaleC) 再旋转并归一化
```

- 位置偏移取整按 HALCON 打分核的 `cvtss2si(x-0.5)`，两轴 **floor**；
  与“模型点用像素中心坐标、参考点用区域重心（左上角坐标）”配套
  （[5240-5262](shapeMatch.cpp#L5240-L5262)）。
- 每个 KPoint 只存整数偏移 + 单位方向（16B），不做插值；视图补 0 到 8 的倍数，
  配合 AVX2 一次 8 lane。
- 视角按需生成并缓存：`views[l][(j,js,jc)]`，`viewBuilt` 原子标记；
  读路径无锁、首次构建加锁（[6930-6990](shapeMatch.cpp#L6930-L6990)）。

### 3.4 顶层扫描

- 对顶层所有（请求角度索引 × 行尺度 × 列尺度）组合：
  - 每个视角按自己的整数偏移包围盒算有效位置（不能用未旋转模型点包围盒）；
  - 逐行、每 8 列调用 `scoreRow8`（AVX2）打分，余下列用 `scoreViewScalar`；
  - 3×3 局部极大（同一 scoreMap 跨视角复用，视角外按 -1 处理）
    （[7000-7145](shapeMatch.cpp#L7000-L7145)）。
- 打分公式（[5963-6060](shapeMatch.cpp#L5963-L6060)）：

```
sum = Σ_i  d_i · g(p_i) / |g(p_i)|      （仅 |g|² > MinContrast² 的点）
score = sum / n
mode: use_polarity → max(0, score)
      ignore_global_polarity → |score|
      ignore_local_polarity  → Σ|cos| / n
```

- 早停（Greediness）：每 8 个模型点检查一次
  `g'=min(G,0.99999988)`、`e=(1-g'·s)/(1-g')`、
  `thr(k)=min(k·s, k·e+(s-1)·n)`；8 个 lane 全部低于阈值才整组停止
  （[6022-6100](shapeMatch.cpp#L6022-L6100)，`kLinearGreedy=false`）。
- 顶层阈值：`s_l = MinScore·(0.9+0.1·Greediness)^l`（l 为 0-based 层号），
  顶层用 `NumLevels-1` 计算；`coarseOnly` 接口另有保守阈值
  （[7000-7025](shapeMatch.cpp#L7000-L7025)）【探针 `candidate_nms_probe`】。

### 3.5 顶层候选 NMS

- 候选按分数降序；用“单元 + 精确像素桶”的整数网格做 1.5px/±1 网格去重：
  位置 `|Δrow|,|Δcol|≤1`、角度索引差 `≤1`（整圈环形折算）、
  尺度索引差 `≤1`（各向同性时要求尺度索引相等）（[7145-7300](shapeMatch.cpp#L7145-L7300)）。
- 默认**不做全局候选上限**（HALCON 没有；探针实测 bigModel1 顶层 append 8764、
  细化 6589）。`SBM_TOP_CAP=1` 可恢复旧的“小模型 800 / 大模型 128 × NumMatches·8”
  经验上限（A/B 用）[7300-7325](shapeMatch.cpp#L7300-L7325)。

---

## 4. 细化查找结果

从 `top-1` 层逐层下降到 `lowest0`（默认最低层 = 模型 `lowestLevel-1`）。

### 4.1 每层窗口与种子

对每个候选 `(row,col,angle,scale)`：

1. 位置窗口：行 ±2、列 **[-4,+6]**（两个 8-lane 组）。反编译 BCC40 的 ROI 是
   `[2r-2,2r+2]²`，但打分核实际输出位置可以超出 ROI：探针钩层内 LSQ 输入，
   L0 列偏移 [-4,+1]、L3→L2 列偏移 [-4,+6]、行 [-2,+2]；旧的非对称窗口
   会让同列区间右偏【探针】。`SBM_REFINE_WIN=n` 可切对称 ±n（A/B）。
2. 角度/尺度种子：各轴 ±1 个网格索引（整圈角度回绕、尺度越界跳过），
   顺序 aniso 外 → scale → angle 内（[7556-7566](shapeMatch.cpp#L7556-L7566)）。

### 4.2 BCC40 best-first 扩张

- 先给 ±1 种子三元组打分；之后反复选当前最优元组，把它 26 邻域
  （`(da,ds,dc)∈{-1,0,1}³\{0}`）里还没打分的补进来，直到“最优元组的 26 邻域
  全部已打分”为止（[7560-7640](shapeMatch.cpp#L7560-L7640)）【反编译
  IPMatchShape.c:19080-19330】。
- 平手规则：反编译是 `if (v202 >= v98)`（后打分者胜），但**无效视角**
  （本实现的 `score=-1` 哨兵）不参与比较，否则 -1 会反复夺冠、把 26 邻域
  扩张到网格边界。默认 `bfMode=2`；`SBM_BF_STRICT=0/1` 仅 A/B
  （[7440-7500](shapeMatch.cpp#L7440-L7500)）。
- 每个候选最后只取最优元组；若 `best.score <= s_l` 则丢弃，不再向下细化
  （HALCON：只有 `best>s_l` 才写入候选表，[7645-7665](shapeMatch.cpp#L7645-L7665)）。

### 4.3 每层目标分数

```
s_l = MinScore · (0.9 + 0.1·Greediness)^l      （l 为 0-based 层号）
```

细化阶段打分时 `Greediness` 传 0（只剪掉确定到不了 minScore 的），
避免“粗层分数低、细层反超”的真候选被启发式剪掉（[7470-7490](shapeMatch.cpp#L7470-L7490)）。

### 4.4 候选表配额（HALCON 语义）

- 中间层按 `NumMatches` 做分数带配额（`applyHalconLevelQuota`，
  [5104-5160](shapeMatch.cpp#L5104-L5160)）：
  - 完全相同位姿的记录先跳过（5 个位姿字段差 `<2^-23`）；
  - 保持“粗候选处理顺序”增量插入，不按细化后分数重排：
    HALCON 的增量配额有滞后性，先入的低分记录会在后续高分记录抬高 cutoff
    后仍被保留（rings 的 B 簇就是这样活下来的）；
  - 超出 `NumMatches` 时保留前 N 名，并保留后面 `≥0.9×`（第 1 层）/
    `≥0.8×`（更深层）第 N 名分数的条目（名单可超过 N 条）【反编译】。
- 非 HALCON 路径（`sbmHalconQuota()` 关闭时）仍用“2px/1.5 步长去重 +
  按位置轮转”的历史预算（A/B 用）。
- 最终层：默认只做 L0 分数带配额；`SBM_FINAL_MERGE=1` 可恢复空间桶合并
  （反编译里没有“同桶位姿合并”的证据，默认关闭，[8055-8085](shapeMatch.cpp#L8055-L8085)）。

### 4.5 最低层与子像素

1. 最低层对每个候选做一次完整打分，`score < MinScore` 丢弃（[7790-7810](shapeMatch.cpp#L7790-L7810)）。
2. **第一级亚像素**（分数面 LSQ，[7820-7990](shapeMatch.cpp#L7820-L7990)）：
   - 采样维度 = 位置 3×3 + 启用轴（角度、行尺度、列尺度）各 3 档；
   - `fitQuadraticND`（[6334](shapeMatch.cpp#L6334)）解二次曲面，
     奇异/越界时逐轴抛物线 `parabPeak` 兜底（[6231](shapeMatch.cpp#L6231)）；
   - 只更新位姿 `(row,col,angle,scale)`，**不修改分数**（HALCON LSQ 不重打分，
     cap_s090 golden score 与离散候选分数逐位相同）【探针】；
   - 位置步长固定 1px，角度/尺度步长用该层网格步长。
3. **第二级亚像素**（`least_squares`，[7980-8055](shapeMatch.cpp#L7980-L8055)、
   `stage2Refine` [5725](shapeMatch.cpp#L5725)）：
   - 用全分辨率 `contourPoints`（细化前边缘点表；旧模型无该表时退回评分点）；
   - 未知量个数由模型范围决定：固定角度/尺度 → 2 元，角度或尺度单轴 → 3 元，
     角度+尺度 → 4 元，aniso → 5 元（`sub_1823C2820`）；
   - 候选位姿落在角度/尺度范围的**边界**上时直接跳过（HALCON 入口早停，
     否则 LSQ 会把它推出范围）；
   - 局部边缘搜索 + 稳健 LSQ 更新位姿。

### 4.6 结果 NMS

- 位姿转回原图坐标（`×2^lowest0`），按分数降序；
- 用模型区域的最小外接旋转矩形（`modelRect`，`cv::minAreaRect` 语义，
  [6482](shapeMatch.cpp#L6482)）做重叠比 `rectOverlapRatio`
  （凸多边形交集 / `min(面积)`，[6552](shapeMatch.cpp#L6552)）；
- 与已接受结果重叠 `> MaxOverlap` 的丢弃；`NumMatches>0` 时截断到 NumMatches
  （[8090-8140](shapeMatch.cpp#L8090-L8140)）。

---

## 5. 打分与数值细节

- 模型点方向是单位向量；查找侧对每个像素取 `g=(gx,gy)` 并归一化
  `g/|g|`，`|g|² > MinContrast²` 才参与（否则贡献 0，但**分母仍是 n**）。
- `MinContrast` 是建模时估出的整数（`minContrastUsed`），查找侧用其平方作为
  阈值；`minContrastUsed=0` 时取 `1e-6` 防止除零。
- 打分核只做整数偏移单像素取值（无插值），与 HALCON 视图记录 16B 的语义一致。
- AVX2 用 `rsqrtps`（未做 Newton 精化），FMA 编译期开启；A/B 实验显示
  FMA 与 mul+add 对结果无影响（差 ≤1e-10）。
- `ignore_global_polarity` 在细化阶段保持完整打分（fabs 后前缀不再是严格下界）。

---

## 6. 性能实现

| 手段 | 说明 | 代码 |
|---|---|---|
| AVX2 8 lane | 同一行 8 个候选列并行；每模型点两次 load | [6022](shapeMatch.cpp#L6022) |
| 组级早停 | 每 8 点检查一次，8 lane 全低才停 | 同上 |
| 梯度 plane 复用 | `thread_local`，省 50–70MB 分配/触页 | [6830](shapeMatch.cpp#L6830) |
| 视角按需缓存 | 原子标记 + 读路径无锁；只建用到的 (j,js,jc) | [6930](shapeMatch.cpp#L6930) |
| 候选网格 NMS | 扁平数组 + 精确像素桶，整数比较 | [7145](shapeMatch.cpp#L7145) |
| 按模型包围盒收紧位置 | 模型放不下的位置不扫 | [6880](shapeMatch.cpp#L6880) |
| 无临时存储写 | L0 梯度平面 NT store | [766](shapeMatch.cpp#L766) |

---

## 7. 调试开关（默认均不影响结果）

| 开关 | 作用 |
|---|---|
| `SBM_DEBUG=1` | 每层网格、候选数、细化三元组数、耗时 |
| `SBM_TOP_CAP=1` | 恢复旧顶层候选上限（默认无上限） |
| `SBM_BF_STRICT=0/1` | best-first 平手规则 A/B（默认 2） |
| `SBM_REFINE_WIN=n` / `46` | 细化列窗口对称 ±n / 旧 [-4,+6] |
| `SBM_FINAL_MERGE=1` | 恢复最终层空间桶合并 |
| `SBM_LSQ_TRACE` | 打印高分的 LSQ 增量 |
| `SBM_DUMP` / `SBM_DUMP_CANDS` / `SBM_DUMP_LEVELS` | dump 结果/每层候选/模型点表（`SBM_DUMP_LEVELS` 在 `matchTest`） |

---

## 8. 验证与已知差距

**验证基线（2026-11-15，默认参数）**

- `matchTest --selftest`：PASS
- 合成真值：5/5
- 221 套件：matched **464** / accurate **426**，recall **85.29%**，
  precision **86.57%**，pos **0.23px**，angle **0.41°**，find 总 6.8–7.4s
- 1105 bigModel1：50/50，位置对 46/50，对称角差 ≤0.25° 44/46
- 自检审计：scaled 25/25、aniso 25/25、角度 27/27

**已知未闭环**

1. 顶层候选配额/最终桶合并仍有近似（matched 464 vs HALCON 544；missing 80 集中
   在 1105 38、brake 18、pcb_focus 11、src_dst 10）。
2. 点表残余：pcb 类模板 L1/L4 的链分组（同一掩膜 16 vs 17 条链）、L1 采样相位。
3. 弱匹配带（score 0.5–0.75）的候选集合与 HALCON 有双向差异，根因是粗层分数
   0.01–0.08 的差距与近并列峰的选择。
4. 第二级亚像素的固定角度/固定列等分支尚未复刻（遇到时保持第一级结果）。
5. 不支持 deformation。

---

## 9. 代码地图

| 功能 | 位置 |
|---|---|
| 灰度化 | [339-364](shapeMatch.cpp#L339-L364) |
| 金字塔 `buildPyramid` | [470-503](shapeMatch.cpp#L470-L503) |
| 噪声公共前置/两方法 | [561-731](shapeMatch.cpp#L561-L731) |
| 噪声内部组合 `estimateNoiseHalcon` | [734-769](shapeMatch.cpp#L734-L769) |
| 公开 `estimate_noise` | [8425-8465](shapeMatch.cpp#L8425-L8465) |
| 梯度/Sobel | [786-1050](shapeMatch.cpp#L786-L1050) |
| auto Contrast | [1688-2289](shapeMatch.cpp#L1688-L2289) |
| 阈值/NMS | [2266](shapeMatch.cpp#L2266) |
| 细化/滞后/段过滤 | [2553](shapeMatch.cpp#L2553)、[2572](shapeMatch.cpp#L2572)、[2672](shapeMatch.cpp#L2672) |
| XLD 预处理/轮廓点/评分点/提取主链 | [2703-2856](shapeMatch.cpp#L2703-L2856)、[2857-3120](shapeMatch.cpp#L2857-L3120) |
| 距离变换 helpers | [3624-3664](shapeMatch.cpp#L3624-L3664) |
| auto levels | [3666-3805](shapeMatch.cpp#L3666-L3805) |
| 每层半径 `computeLevelRadii` | [3807-3852](shapeMatch.cpp#L3807-L3852) |
| 模型创建主流程 | [3854-4819](shapeMatch.cpp#L3854-L4819)、逐层顺序见 2.12 |
| auto 步长与 0.85 自检 | [4258-4740](shapeMatch.cpp#L4258-L4740) |
| 离散化/网格对齐 | [3481](shapeMatch.cpp#L3481)、[4731](shapeMatch.cpp#L4731) |
| 视角生成 | [5225-5290](shapeMatch.cpp#L5225-L5290) |
| 搜索金字塔 `buildSearchPyramid` | [6626-6742](shapeMatch.cpp#L6626-L6742) |
| 查找主流程 | [6744-8260](shapeMatch.cpp#L6744-L8260) |
| 顶层扫描 / 候选 NMS | [7072](shapeMatch.cpp#L7072)、[7289](shapeMatch.cpp#L7289) |
| BCC40 细化 | [7441](shapeMatch.cpp#L7441) |
| 配额 | [4999](shapeMatch.cpp#L4999)、[7402](shapeMatch.cpp#L7402) |
| 打分核 | [5974](shapeMatch.cpp#L5974) |
| 第一级亚像素 | [7821](shapeMatch.cpp#L7821) |
| 第二级亚像素 | [5546-5960](shapeMatch.cpp#L5546-L5960)、[8073](shapeMatch.cpp#L8073) |
| 结果 NMS | [8162](shapeMatch.cpp#L8162) |
| 序列化 | [8275-8420](shapeMatch.cpp#L8275-L8420) |

更细的历史记录与证据链见 `HALCON_GAP_AND_SPEEDUP.md`、`HANDOVER.md` 与
`HALCON_VS_OURS.md`。
