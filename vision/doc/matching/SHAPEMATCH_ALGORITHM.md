# shapeMatch 算法说明（HALCON 20.11 复刻）

- 最后更新：2026-11-18
- 代码：`matching/shapeMatch.cpp` / `matching/shapeMatch.h`（下文行号均指该文件）
- 目标：`create_shape_model` / `create_scaled_shape_model` /
  `create_aniso_shape_model` 与对应的 `find_*_shape_model` 的**逐像素/逐点/
  逐分数**复刻。每个关键行为都在代码里标了 HALCON RVA、反编译行号或探针结论；
  本文件把这些结论按“建模 → 查找 → 细化 → 亚像素”串成一份可读的实现说明。
- 证据等级：`【反编译】`= 直接读到伪代码/汇编；`【探针】`= 运行时钩内部函数
  dump；`【Oracle】`= 用公开算子/独立实现对照；`【A/B】`= 回归套件切换实验。

> **链接约定**：新增的 2.13 节使用 `../../src/matching/shapeMatch.cpp#L…`
> 且行号为 2026-11-18 的源码；更早章节里的 `shapeMatch.cpp#L…` 是旧式相对路径，
> 在本目录下不解析，行号也早于 2026-11-17 的代码变动，阅读时以节内描述为准。

---

## 0. 速览

```
create_shape_model
  ├─ 灰度化 (9797R+19234G+3735B+0x4000)>>15
  ├─ 2×2 均值金字塔 (floor 尺寸)
  ├─ 逐层整数 Sobel（>>2 归一化）
  ├─ 阈值(low) → NMS → IPThinning → 滞后(high→low) → 8 连通段 min_size 过滤
  ├─ 两遍提取：不钳位版 → 面积/半径/层数等 auto 决策；钳位版 → 评分点/轮廓点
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

`extractEdgesHalcon`（[L2867](../../src/matching/shapeMatch.cpp#L2867)）内部已按
HALCON 建模链命名拆成若干段；它**不是**公开算子 `edges_sub_pix`，而是
`create_shape_model` 内部的 Sobel→阈值/NMS→细化→滞后→XLD 链：

1. 阈值/NMS：`edgeMaskQuantized(gx,gy,mag,low,low,max(low,MinContrast))`
   （[L2361](../../src/matching/shapeMatch.cpp#L2361)）。建模入口按 HALCON 钳位：`low==0 → 1`、
   `high>=low`（[L2923-L2932](../../src/matching/shapeMatch.cpp#L2923-L2932)）【反编译 IPMatchShape.c:31547-31558】。
2. 图像域裁剪（alpha/ROI）在阈值/NMS 之后、细化之前。
3. `IPThinning`（区域形态学细化，`thinMaskDispatch` [L2648](../../src/matching/shapeMatch.cpp#L2648)）。
4. 滞后：在细化轮廓内做 `high→low` 的 8 连通生长（`thinHysteresis`
   [L2667](../../src/matching/shapeMatch.cpp#L2667)）。
5. 段过滤：8 连通段面积 `< min_size` 删除（`filterSmallSegments`
   [L2767](../../src/matching/shapeMatch.cpp#L2767)）。
6. 两条输出：
   - `contourPoints`：**细化前**边缘区域的逐像素亚像素点表（stage-2 用，
     `|gr·t|≤0.8 && |gc·t|≤0.8`，记录 `x=row-refRow-gr·t`），由
     `emitContourPoints` [L2798-L2837](../../src/matching/shapeMatch.cpp#L2798-L2837) 生成，
     对应 HALCON `level+0x48`【反编译 31795-31840】；
   - `points`：细化后的 XLD 链采样点（评分点表），每个像素由
     `scorePointAt` [L2845-L2865](../../src/matching/shapeMatch.cpp#L2845-L2865) 做亚像素修正，
     XLD 预处理在 `hv::genContoursSkeletonXld`（[L2993-L3010](../../src/matching/shapeMatch.cpp#L2993-L3010)）内部完成。

两次调用建模链（[L3742-L3770](../../src/matching/shapeMatch.cpp#L3742-L3770)）对应 HALCON 的
“先估参数、再正式提取”：第一遍在 `Contrast='auto'` 时估 `min_size` 并取
未钳位阈值的 L0 细化区域（面积定 stride、半径与 0.85 自检区域）；第二遍
把阈值 0→1、`high>=low` 钳位后生成评分点与 `contourPoints`。
两遍各自的产物去向、钳位造成的实测差异，以及“面积 / 半径 / 层间距离”
三个 auto 决策的具体推导见本文 2.13 节。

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

### 2.7 模型点的亚像素（`IPGradientSubpixel`）

两张模型点表都在**建模时**逐点求亚像素，调用同一个
`gradientSubpixelRaw`（[L2616-L2641](../../src/matching/shapeMatch.cpp#L2616-L2641)，
HALCON `sub_1823D9000` / `IPGradientSubpixel`）：

| 点表 | 调用点 | find 里的用途 |
|---|---|---|
| 评分点 `points` | `scorePointAt`（[L2845-L2865](../../src/matching/shapeMatch.cpp#L2845-L2865)） | 打分核的模型点 |
| 轮廓点 `contourPoints` | `emitContourPoints`（[L2798-L2837](../../src/matching/shapeMatch.cpp#L2798-L2837)） | 第二级亚像素的几何初值（见 4.5） |

#### 2.7.1 在幅值平面上沿梯度方向求极值

不是灰度曲面，也不是 `cv::cornerSubPix`。先把该层梯度转成 HALCON 的
uint16 幅值平面（`floor`，不是四舍五入）：

```cpp
M(rr,cc) = floor( sqrt(gx² + gy²) )        // L2619-L2623
```

取 3×3 并按行/列/对角分组（[L2624-L2635](../../src/matching/shapeMatch.cpp#L2624-L2635)）：

```text
T = AL+AT+AR    B = BL+BT+BR    Mrow = L+C+R
Lsum = AL+L+BL  Rsum = AR+R+BR  Csum = AT+C+BT
Drow = B+T − 2·Mrow
Dcol = Lsum+Rsum − 2·Csum
Ddiag = (AL+BR) − (AR+BL)
```

把这 9 个值当作局部二次曲面，沿该点单位梯度
`(uy,ux) = (gy,gx)/|∇|` 求极值，得到相对像素中心的位移 `t`：

```text
den = uy·(2·uy·Drow + 3·ux·Ddiag) + 2·ux²·Dcol
t   = [ uy·(B − T) + ux·(Rsum − Lsum) ] / den
```

（[L2636-L2639](../../src/matching/shapeMatch.cpp#L2636-L2639)）。分子是沿
方向的一阶差分，分母是该方向上的二阶导数；交叉项系数是 HALCON 的
`3·ux·Ddiag`（旧实现用 `e=sijf/36` 的普通二次拟合，系数不对，
2026-11-11 已改正）。`den == 0.0` 返回 `false`，该点不做亚像素修正。

#### 2.7.2 两张表的坐标与门限不同

评分点（`scorePointAt`，[L2856-L2860](../../src/matching/shapeMatch.cpp#L2856-L2860)）：

```cpp
ok     = gradientSubpixelRaw(gx, gy, r, col, uy, ux, &t);
refine = ok && std::fabs(t) <= 1.5;
p.row  = r   + 0.5 − (refine ? uy·t : 0.0);
p.col  = col + 0.5 − (refine ? ux·t : 0.0);
```

- 门限是 **`|t| ≤ 1.5`**；超限时 `t` 归零、**点仍保留**（退化为像素中心）。
- `+0.5` 把像素索引变成像素中心坐标；这里**不减参考点**。减
  `(origin+0.5)/2^l−0.5` 发生在外层 `createShapeModelImpl` 的 `kept` 循环里
  （[L3796-L3799](../../src/matching/shapeMatch.cpp#L3796-L3799)），与 find
  侧视图偏移 `floor(x−0.5)` 是配套的三件事。
- 最外一圈直接丢弃（[L2849](../../src/matching/shapeMatch.cpp#L2849)），
  因为 3×3 邻域越界时拟合不可靠。

轮廓点（`emitContourPoints`，[L2798-L2837](../../src/matching/shapeMatch.cpp#L2798-L2837)）：

- 输入是**细化前**的边缘区域，先做 high→low 滞后 + `min_size` 过滤
  （[L2804-L2806](../../src/matching/shapeMatch.cpp#L2804-L2806)）；
- 逐像素求 `t`，只保留 `|uy·t| ≤ 0.8` **且** `|ux·t| ≤ 0.8`——这是两个
  **分量**门限，超限**丢弃该点**（[L2826-L2827](../../src/matching/shapeMatch.cpp#L2826-L2827)）；
- 直接写模型系：`row = (r − refRow) − uy·t + 0.5`（[L2829-L2830](../../src/matching/shapeMatch.cpp#L2829-L2830)）。

| | 评分点 | 轮廓点 |
|---|---|---|
| 输入 | 细化后，XLD 链按 `stride` 抽样 | 细化前边缘区域，逐像素 |
| 门限 | `|t| ≤ 1.5`，超限归零并保留 | `|uy·t|,|ux·t| ≤ 0.8`，超限丢弃 |
| 参考点 | 外层循环减 | 函数内减 `refRow/refCol` |

#### 2.7.3 与上下游的关系

- 亚像素**只改该点坐标**，不改拓扑：细化掩膜、XLD 链分解、`stride` 抽样、
  `min_size` 都在它之前完成；每点独立求解，不是整条链拟合曲线。
- 梯度为 0 的点不产生亚像素修正：评分点表里 `scorePointAt` 直接返回
  `false`（[L2853-L2854](../../src/matching/shapeMatch.cpp#L2853-L2854)），
  轮廓点表里 `continue`（[L2820-L2825](../../src/matching/shapeMatch.cpp#L2820-L2825)）。
- 验证：与 HALCON `out40` 点表逐位对拍，wire L0 **355/452**、L2
  **70/103** 点完全一致，`max|Δt| = 0`（旧的 3×3 二次拟合只有 168/17）。
- 历史：`gradientSubpixel`（旧二次拟合）、`thinEdgeMask`（Zhang-Suen）和
  `extractEdges` 已确认无调用点并在 2026-11-17 删除；`thinMaskDispatch`
  （`regionMorphology::Thinning`）是唯一在用的细化入口。

### 2.8 层数裁剪

- auto 层数由距离变换判据决定后，若某层点数过少会被裁掉（判据推导见 2.13.5）。
- 当前保留一条历史经验：顶层点数 `<8` 时砍掉该层（HALCON 的截断阈值是 4，
  本实现用 8，属于已知的非 HALCON 项，[L3869-L3874](../../src/matching/shapeMatch.cpp#L3869-L3874)）。

### 2.9 auto 步长与 0.85 自检

> 半径的定义、逐层独立性与三个 auto 决策的联动见 2.13.4；本节只列公式。

每层区域半径（`computeLevelRadii`，[L3460-L3505](../../src/matching/shapeMatch.cpp#L3460-L3505)）：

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

**0.85 自检**（`sub_1823E7D60`，[L3936-L4366](../../src/matching/shapeMatch.cpp#L3936-L4366)）：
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
  （[L3164](../../src/matching/shapeMatch.cpp#L3164)、[L4389-L4390](../../src/matching/shapeMatch.cpp#L4389-L4390)）：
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
`createShapeModelImpl`（[L3507-L4472](../../src/matching/shapeMatch.cpp#L3507-L4472)）。

#### 循环前（全局只做一次）

1. 灰度化、ROI（默认整幅）、mask；模型原点为
   `origin=(roi.x+(w-1)/2, roi.y+(h-1)/2)`（[L3542-L3544](../../src/matching/shapeMatch.cpp#L3542-L3544)）。
2. 按 `scaleKind` 确定尺度范围；层数先按 `floor(log2(maxExtent))-2`
   计算，用户给了 `NumLevels` 就取较小值（[L3575-L3581](../../src/matching/shapeMatch.cpp#L3575-L3581)）。
3. `buildPyramid` 建 2×2 均值金字塔（[L3589](../../src/matching/shapeMatch.cpp#L3589)）；
   逐层 mask 用 `downsampleMaskCoverage` 降采样（[L3630-L3632](../../src/matching/shapeMatch.cpp#L3630-L3632)）。
4. auto `MinContrast`：`estimateNoiseHalcon(gray(roi))`，再算
   `round(2.5·max(σ,1))`（[L3619-L3624](../../src/matching/shapeMatch.cpp#L3619-L3624)）；
   之后按 `contrastGiven || minContrastAuto` 钳到 `contrastLow`
   （[L3696-L3706](../../src/matching/shapeMatch.cpp#L3696-L3706)，详见 2.5.1）。
5. 初始化 `cell`（auto Optimization 先按 1，
   [L3597-L3599](../../src/matching/shapeMatch.cpp#L3597-L3599)）、
   `modelLevels/levelEps/levelThin`；auto Contrast 只在第一次进层时由
   `acEstimate` 计算一次，所有层复用
   （[L3674-L3695](../../src/matching/shapeMatch.cpp#L3674-L3695)）。

#### 每层循环（`l=0..levels-1`，[L3655-L3844](../../src/matching/shapeMatch.cpp#L3655-L3844)）

1. 取该层金字塔图 `pyr[l]`，计算 Sobel 梯度 `gx/gy/mag`
   （[L3657-L3660](../../src/matching/shapeMatch.cpp#L3657-L3660)）。
   注：这三份梯度在循环内**没有被使用**（`extractEdgesHalcon` 会自己重算），
   属于已知死代码，保留不影响结果。
2. 组装该层 `EdgeParams`：
   - `Contrast`：显式 low/high，或全局 auto 值；
   - `MinContrast`：显式值，或 auto 值；`contrastGiven || minContrastAuto`
     时再钳到 `ep.low`（[L3704-L3706](../../src/matching/shapeMatch.cpp#L3704-L3706)）；
   - `minSize`：显式值，或 L0 自动估计后逐层右移 `minSize >> l`
     （[L3712-L3732](../../src/matching/shapeMatch.cpp#L3712-L3732)）。
3. **第一遍 `extractEdgesHalcon`（不钳位）**：只为拿该层细化区域
   `levelThin[l]` 和面积 `thinArea`（[L3742-L3751](../../src/matching/shapeMatch.cpp#L3742-L3751)）。
   L0 用面积决定 auto stride：`≤1400→1`、`≤2100→2`、`≤2800→3`、否则 `4`
   （[L3752-L3763](../../src/matching/shapeMatch.cpp#L3752-L3763)）。
4. **第二遍 `extractEdgesHalcon`（钳位）**：生成评分点 `pts` 和 stage-2
   轮廓点 `contourPts`；提取链见 2.4、两遍差异见 2.13
   （[L3764-L3770](../../src/matching/shapeMatch.cpp#L3764-L3770)）。
5. 点先按 `/2^l` 换回原图坐标，过滤 ROI 与该层 mask；再减去该层参考原点
   `(origin+0.5)/2^l-0.5`，写入 `modelLevels[l].points/contourPoints`
   （[L3781-L3804](../../src/matching/shapeMatch.cpp#L3781-L3804)、
   [L3795-L3799](../../src/matching/shapeMatch.cpp#L3795-L3799)）。
6. L0 额外用 `levelThin[0]` 算 `maxRadius/regionRowR/regionColR`，供 auto
   步长使用（[L3809-L3840](../../src/matching/shapeMatch.cpp#L3809-L3840)）。

#### 循环结束（[L3846-L4471](../../src/matching/shapeMatch.cpp#L3846-L4471)）

1. `estimateHalconLevelsImage` 按距离变换收窄层数
   （[L3846-L3866](../../src/matching/shapeMatch.cpp#L3846-L3866)）；顶层点数
   `<8` 的层砍掉（[L3869-L3874](../../src/matching/shapeMatch.cpp#L3869-L3874)）。
2. 用每层 `levelThin[l]` 算 `R_l/rowR_l/colR_l`，再算该层 auto
   angle/scale/aniso 步长（[L3887-L3914](../../src/matching/shapeMatch.cpp#L3887-L3914)）。
3. 角度轴、尺度/aniso 轴分别做 0.85 自检；任一层任一方向低于阈值 →
   该轴所有层步长 ×0.5（[L3936-L4366](../../src/matching/shapeMatch.cpp#L3936-L4366)）。
4. 尺度范围对齐到 1.0；L0 角度做网格对齐与近整圈提升
   （[L4368-L4390](../../src/matching/shapeMatch.cpp#L4368-L4390)）。
5. 逐层离散化：`numScale/scaleStep`、`numAniso/anisoStep`、
   `numAngle/angleStep`；高层角度按 `min(π/16, 2·prevStep)` 递推
   （[L4392-L4454](../../src/matching/shapeMatch.cpp#L4392-L4454)）。
6. 最粗层退化（半步超过范围 → 该维 1 个采样），返回 `ShapeModel`
   （[L4456-L4469](../../src/matching/shapeMatch.cpp#L4456-L4469)）。

### 2.13 两遍提取与三个 auto 决策（面积 / 半径 / 层间距离）

> 本节行号按 2026-11-18 的 `shapeMatch.cpp` 标注（2.4 / 2.12 已同步刷新）。

`createShapeModel` 对**每一层**调用两次 `extractEdgesHalcon`
（[L3747-L3770](../../src/matching/shapeMatch.cpp#L3747-L3770)）。两次跑的是同一套
梯度 → 阈值/NMS → 细化 → 滞后 → XLD 链流程，唯一差别是入口的阈值钳位开关
`clampContrast`。原因：HALCON 的 auto 参数估计链用**未钳位**的阈值语义，
而模型点表必须用**钳位后**的阈值语义，两者不能共用一次提取。

#### 2.13.1 数据流

```text
第一遍 extractEdgesHalcon(clampContrast=false)     ← 只做决策，点表丢弃
  └─ thin[l]（min_size 过滤前的细化区域）
       ├─ countNonZero(thin)          → 面积         → auto Optimization / stride（仅 L0）
       ├─ max|pixel − 取整层中心|      → R_l/rowR_l    → auto angle / scale / aniso 步长（每层）
       └─ 上采样到 L0 + 倒角距离变换   → meanDt/Rgeo  → auto NumLevels

第二遍 extractEdgesHalcon(clampContrast=true)      ← 唯一的点表来源
  └─ pts / contourPts → modelLevels[l].points / .contourPoints
```

三条决策都只读 `thin` 掩膜，**模型点不参与任何决策**——这是第一遍即使不带
任何模型点也必须跑的原因。

#### 2.13.2 钳位开关到底改了什么

```cpp
double lowEff = ep.low, highEff = ep.high;
if (clampContrast)
{
    lowEff  = ep.low  != 0.0 ? ep.low  : 1.0;
    highEff = ep.high != 0.0 ? ep.high : 1.0;
    if (lowEff >= highEff) highEff = lowEff;
}
edgeMaskQuantized(gx, gy, mag, lowEff, lowEff,
                  std::max(lowEff, ep.minContrast), edge);
```

（[L2923-L2932](../../src/matching/shapeMatch.cpp#L2923-L2932)）
依据是反编译 `IPMatchShape.c:31547-31558`：`v25 = a8?a8:1; v26 = a9?a9:1;
if (v25>=v26) v26=v25;`【反编译】。

| 项目 | 第一遍（`false`） | 第二遍（`true`） |
|---|---|---|
| 阈值 | `ep.low/high` 字面值 | `0→1`、强制 `high>=low` |
| 梯度 / NMS / 细化 / 滞后 / min_size / XLD / 亚像素 | 完全相同 | 完全相同 |
| 输出 | `levelThin[l]`、`thinArea` | `pts`、`contourPts` |

差别之所以巨大，是因为 NMS 的判定含 `>= low`
（[L2431-L2439](../../src/matching/shapeMatch.cpp#L2431-L2439)）：`low=0` 时平坦像素
`mag=0`、邻域也是 0，`0>=0` 成立 → **整片平坦区通过 NMS**。

#### 2.13.3 决策一：auto Optimization = 面积

```cpp
if (l == 0 && autoOptimization)
{
    const int autoStride = thinArea <= 1400 ? 1
                         : thinArea <= 2100 ? 2
                         : thinArea <= 2800 ? 3
                                            : 4;
    if (autoStride != cell) cell = autoStride;
}
```

（[L3752-L3763](../../src/matching/shapeMatch.cpp#L3752-L3763)）

- `thinArea` 在 [L2982-L2983](../../src/matching/shapeMatch.cpp#L2982-L2983) 写入，
  位置在 `filterSmallSegments`（[L2988](../../src/matching/shapeMatch.cpp#L2988)）
  **之前**，因此统计的是「未做 min_size 过滤的细化区域面积」。
- 面积只数掩膜像素，**与 `stride` 无关**（抽样发生在后面的链取点
  [L3016-L3018](../../src/matching/shapeMatch.cpp#L3016-L3018)：每条链取
  `0,s,2s,…`，`L%s≠0` 时补最后一点）。所以第一遍固定用 stride 1 算面积也是对的。
- 显式 `Optimization` 走 `optimizationCell`（[L3056-L3067](../../src/matching/shapeMatch.cpp#L3056-L3067)）：
  `none=1 / low=2 / medium=3 / high=4`。
- 这是**两遍提取的根本原因**：必须先按 stride 1 跑出面积，才能决定第二遍的
  `cell`。

#### 2.13.4 决策二：auto 步长 = 半径 `R_l`

半径（`computeLevelRadii`，[L3460-L3505](../../src/matching/shapeMatch.cpp#L3460-L3505)）：

```text
orgR = (originRow+0.5)/2^l − 0.5,  cy = round(orgR)（负数远离零）
对 thin[l] 的每个前景像素 (r,c)：
    R_l    = max √(dr²+dc²)
    rowR_l = max |dr|,   colR_l = max |dc|
```

关键：用的是**区域像素**到取整层中心的最大距离，**不是模型点**
（[L3809-L3815](../../src/matching/shapeMatch.cpp#L3809-L3815)：模型点经
`+0.5`/亚像素会略微越界，`sq200` 达 27.87 vs 区域 27.58，用点会把步长算小）。

步长公式（[L3069-L3101](../../src/matching/shapeMatch.cpp#L3069-L3101)）：

```text
angleStep_l    = acos(1 − 2/R_l²)      // R²=0 回退 1.0 rad
scaleStep_l    = 2/R_l                 // R=0 回退 0.02
anisoStep_l    = √2/rowR_l, √2/colR_l
```

几何含义统一：**最远点允许移动 2px**（aniso 为 √2px）所对应的角度/缩放量。
**逐层独立计算**，不是从 L0 按 2× 递推（[L3902-L3914](../../src/matching/shapeMatch.cpp#L3902-L3914)）。

随后三步加工（顺序不能换）：

1. **0.85 自检**（角度 [L3936-L4041](../../src/matching/shapeMatch.cpp#L3936-L4041)、
   尺度/aniso [L4043-L4366](../../src/matching/shapeMatch.cpp#L4043-L4366)）：
   每层按名义位姿 ± 偏移做仿射（`δ0=step0/2`、`δ_l=min(π/16, 2·δ_{l-1})`），
   角度轴的视图 region 直接取该层 `thin`（尺度轴按 `erode(V,3)∩R_t` 变换域，
   见 2.9）；重提取后取同像素单位梯度的带符号 cos 均值，
   任一层任一方向 `<0.85` → **该轴所有层**步长 ×0.5。
2. **范围网格对齐**：`alignScaleRangeToOne`（[L3108-L3130](../../src/matching/shapeMatch.cpp#L3108-L3130)）
   让 1.0 落在尺度网格上；`halconAngleLevel0`（[L4389-L4390](../../src/matching/shapeMatch.cpp#L4389-L4390)）
   做起点对齐 + 近整圈提升。
3. **逐层离散化**：`discretizeRange`（[L3134-L3153](../../src/matching/shapeMatch.cpp#L3134-L3153)），
   最粗层半步超过范围时该维退化为 1 个采样
   （[L4456-L4469](../../src/matching/shapeMatch.cpp#L4456-L4469)）。

注意两点：π/16 **不是** auto 步长上限（小模板 L0 可达 0.4 rad，它只限制自检
视图偏移的逐层放大，[L3932-L3934](../../src/matching/shapeMatch.cpp#L3932-L3934)）；
`l≥1` 的角度步长目前仍按 `min(π/16, 2·上一层)` 递推而不是逐层 `acos`，
属于已知的非 HALCON 项（[L4417-L4448](../../src/matching/shapeMatch.cpp#L4417-L4448)）。

#### 2.13.5 决策三：auto NumLevels = 层间几何一致性

先有上限：`maxLevels=floor(log2 maxExtent)`、
`autoLevels = maxLevels<=3 ? 1 : maxLevels−2`，再与用户 `NumLevels` 取小
（[L3575-L3581](../../src/matching/shapeMatch.cpp#L3575-L3581)）。

判据在 `estimateHalconLevelsImage`
（[L3319-L3452](../../src/matching/shapeMatch.cpp#L3319-L3452)，对应
`IPEstimateShapeModelLevels` 0x23F3C80【反编译】）：

```text
① 有缩放范围时：图像按原始 sRow/sCol 缩放，Contrast/min_size 按
   min(sRow,sCol) 归一（s>1 → Contrast/s 且等效尺度 1；0.6<s<0.7 线性映射）   [L3327-L3344]
② 建金字塔，层数 N = floor(log2(min(W,H))) − 1                                [L3353-L3355]
③ 逐层**不钳位**提取 thin（min_size 每层右移一位、最外一圈 clip）              [L3367-L3382]
   某层区域像素 < 4 → usable = 该层索引，停止                                 [L3386-L3391]
④ L0 区域做二阶矩 → 等效椭圆半轴 Ra,Rb，Rgeo = √(π·Ra·Rb)                      [L3396-L3432]
⑤ 对 L=1..usable−1：粗层掩膜像素中心上采样回 L0 → 倒角距离变换
   → 在 L0 区域全部像素上取平均 meanDt；
   meanDt / Rgeo > 0.1 → return L                                              [L3434-L3449]
⑥ 全部通过 → return usable
```

`meanDt/Rgeo` 是**粗层轮廓相对 L0 轮廓的相对位置偏差**；0.1 的含义是
“粗层把边缘挪走超过 10% 的几何半径就不再用这一层”。所以层数由
「细节能在几层内保住」决定，与模板尺寸/面积/半径都不是单调关系。
实测 8/8 与 HALCON 一致（合成十字 5、cap 6、wire 4、brake 5…）。

之后还有一次非 HALCON 的截断：顶层点数 `<8` 就砍掉该层
（[L3869-L3874](../../src/matching/shapeMatch.cpp#L3869-L3874)，HALCON 阈值是 4）。

#### 2.13.6 为什么第一遍必须不钳位（wire 实测）

`create_shape_model(wire, NumLevels=1, MinContrast=0)`，L0：

| 量 | 不钳位（low=0） | 钳位（low=1） |
|---|---:|---:|
| NMS 后像素 | 16985 | 675 |
| 细化后像素 | 1513 | 654 |
| auto stride | **2** | 1 |
| 模型点数 | 436（= HALCON） | 与 HALCON 不符 |

一旦第一遍用钳位版，连锁后果是：`thinArea` 变小 → stride 选错；`R_l` 变小 →
步长变大；`meanDt/Rgeo` 判据抖动 → 层数变化。早期实现就是“下限夹到 1”的版本，
wire 得到 stride 1 / min_size 5（HALCON 是 2 / 4 / 436 点，
[L3678-L3682](../../src/matching/shapeMatch.cpp#L3678-L3682)）。

反向也不成立：钳位版换成不钳位版，会把 1.6 万平坦像素带进模型点
（[L3764-L3766](../../src/matching/shapeMatch.cpp#L3764-L3766)）。

顺带说明：auto `min_size` 的估计（[L3712-L3731](../../src/matching/shapeMatch.cpp#L3712-L3731)）
同样用不钳位版且 `minSize=0`，因为它的输入必须是“未过滤的细化区域”。

#### 2.13.7 代价与可优化点

- 每层 2 次提取；L0 在 `minSize<0 && Contrast='auto'` 时还有 1 次预提取，共 3 次。
- 第一遍会把 XLD 链分解、junction 检测、逐点亚像素、链抽样与 LCG 置换
  （[L2990-L3054](../../src/matching/shapeMatch.cpp#L2990-L3054)）全算一遍，结果写进
  `scratchPts` 后丢弃——**这部分是纯浪费**，可加一个“只要 thin/area”的轻量开关。
- 当 `ep.low>0 && ep.high>=ep.low`（显式 Contrast 或 auto 估出的正常阈值）时，
  钳位是 no-op：两遍的 `edge/thin` 逐像素相同，差异只剩 stride，此时双遍提取
  是**纯 2× 开销**。

#### 2.13.8 常见误区

1. 粗层步长不是“L0 × 2^l”递推来的，而是每层用各自的 `R_l` 代公式（尺度轴已逐层独立，
   角度轴的模型网格暂仍按 2× 递推）。
2. π/16 不是模型步长上限，只是自检视图偏移的放大上限。
3. 半径用**区域像素**，不是模型点，也不是外接矩形。
4. 面积与 `stride` 无关，第一遍的 stride 值不影响任何决策。
5. `thinArea` 是 min_size 过滤**之前**的面积。
6. 两遍不是“一遍粗一遍精”，同一层两遍的图和阈值只有钳位这一处差别。

---

## 3. 查找模板

> 逐阶段展开（含伪代码、每个窗口/阈值/配额规则和代码行号）见
> [FINDSHAPEMODEL_ALGORITHM.md](FINDSHAPEMODEL_ALGORITHM.md)。本节只保留索引。

入口：`findShapeModelImpl`（[L6426-L7969](../../src/matching/shapeMatch.cpp#L6426-L7969)），
公开包装见 [L7973-L8021](../../src/matching/shapeMatch.cpp#L7973-L8021)。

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

### 4.5 最低层、两级亚像素与轮廓点

> 先澄清分工：**两级亚像素都在 find 里**；`contourPoints` 是**建模时**由
> 2.7 生成的点表，find 只是把它变换到候选位姿上使用。

1. 最低层整视角打分：`scoreViewScalar` 打分、`finalizeScore` 归一，
   `score < MinScore` 直接丢弃（[L7620-L7626](../../src/matching/shapeMatch.cpp#L7620-L7626)）。

2. **第一级亚像素：分数面二次拟合**（`fitQuadraticND`
   [L5998-L6082](../../src/matching/shapeMatch.cpp#L5998-L6082)，
   调用块 [L7637-L7786](../../src/matching/shapeMatch.cpp#L7637-L7786)）：
   - 采样维度 = 位置 3×3（步长固定 `lsqStep=1`）+ 启用轴（角度、行尺度、
     列尺度）各 3 档，共 9/27/81/243 个离散分数（`dims=2..5`）；
   - 样本用 `scoreRow8(..., target=-1)` 批量打分（不早停），**不引入任何
     新的图像信息**；
   - `fitQuadraticND` 解二次曲面；非正定、非有限或 `|Δ|>0.501` 时退回
     逐轴抛物线 `parabPeak`（[L7711-L7738](../../src/matching/shapeMatch.cpp#L7711-L7738)、
     [L5895](../../src/matching/shapeMatch.cpp#L5895)）；
   - 输出 `nr/nc/na/nsr/nsc`（[L7750-L7769](../../src/matching/shapeMatch.cpp#L7750-L7769)），
     角度按该层 `angleStep`、尺度按该层 `scaleStep` 换算，并 clamp 回模型范围；
   - **不修改分数**：`out.score = c.score`（[L7783](../../src/matching/shapeMatch.cpp#L7783)）。
     HALCON 的 `IPFitShapeModelLeastSquares` 只更新位姿字段；`cap_s090`
     golden score 与离散候选分数逐位相同【探针】。

3. 位姿升采样：`×2^lowest0` 回到原图坐标
   （[L7807-L7817](../../src/matching/shapeMatch.cpp#L7807-L7817)）。

4. **第二级亚像素：轮廓点 → 图像边缘的稳健 LSQ**（
   `stage2Refine` [L5389-L5610](../../src/matching/shapeMatch.cpp#L5389-L5610)，
   调用块 [L7819-L7875](../../src/matching/shapeMatch.cpp#L7819-L7875)）：
   - 仅在 `SubPixel=least_squares` 时执行（[L7824](../../src/matching/shapeMatch.cpp#L7824)）；
   - 输入是 `model.levels[0].contourPoints`（≥6 点；旧模型没有该表时退回
     评分点，精度约差 0.03px，[L7838-L7840](../../src/matching/shapeMatch.cpp#L7838-L7840)）
     ＋**全分辨率**灰度图；
   - 未知量个数由模型范围决定：2（仅平移）/3（+角度或尺度）/4（角度+尺度）
     /5（aniso）（[L7830-L7834](../../src/matching/shapeMatch.cpp#L7830-L7834)）；
   - 用候选位姿把每个轮廓点变换到搜索图
     （`row = p.row−0.5 + cosθ·sr·x − sinθ·sc·y`，
     [L5414-L5417](../../src/matching/shapeMatch.cpp#L5414-L5417)）；沿法向
     ±1px 找局部极大，再用 Sobel 二阶差分求亚像素，`|Δrow|,|Δcol| ≤ 0.8`
     才接受（[L5310](../../src/matching/shapeMatch.cpp#L5310)）；
   - `|r| ≤ 2.965204430954·median(|r|)` 稳健剔除
     （[L5453-L5462](../../src/matching/shapeMatch.cpp#L5453-L5462)）；
   - 解 2/3/4/5 元正规方程（`solveSmall`
     [L5021](../../src/matching/shapeMatch.cpp#L5021)），增量限幅：平移 3px、
     角度 3·step、尺度 3·step（[L5545-L5547](../../src/matching/shapeMatch.cpp#L5545-L5547)）；
   - 候选位姿落在模型角度/尺度/aniso 范围**端点**时整段跳过
     （[L7847-L7870](../../src/matching/shapeMatch.cpp#L7847-L7870)，否则 LSQ
     会把它推出范围）；
   - **同样不改分数**：只更新位姿。这一级才是 HALCON 最终报告位姿的来源。

| | 第一级：分数面二次拟合 | 第二级：轮廓点 → 边缘 LSQ |
|---|---|---|
| 触发档位 | `SubPixel != none` | 仅 `leastSquares`（`least_squares` / `_high` / `_very_high` / `_<n>`） |
| 输入 | 该层离散网格上的分数（9/27/81/243 个） | `contourPoints` + 全分辨率灰度 |
| 分辨率 | 最低可用层 `lowest0` | 原图 `pyr[0]` |
| 输出 | 连续位姿（分数面内插） | 连续位姿（几何对齐） |
| 是否改分数 | ❌ | ❌ |
| 是否用轮廓点 | ❌ | ✅（只用 L0 的 `contourPoints`） |

**分工**：第一级只消除“分数网格量化”，第二级才把模型边缘和图像边缘真正
对齐；第二级依赖第一级给出的初值（否则 ±1px 搜索窗容易找错边缘）。
`SubPixel=none/false` 两级都不做；`interpolation`/`true` 只做第一级；
`least_squares` 及带精度后缀的档位两级都做（scaled/aniso 的第二级仍在闭环，
见 8 章）。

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
| 阈值/NMS | [L2361](../../src/matching/shapeMatch.cpp#L2361) |
| 细化/滞后/段过滤 | [L2648](../../src/matching/shapeMatch.cpp#L2648)、[L2667](../../src/matching/shapeMatch.cpp#L2667)、[L2767](../../src/matching/shapeMatch.cpp#L2767) |
| XLD 预处理/轮廓点/评分点/提取主链 | [2703-2856](shapeMatch.cpp#L2703-L2856)、[2857-3120](shapeMatch.cpp#L2857-L3120) |
| 距离变换 helpers | [3624-3664](shapeMatch.cpp#L3624-L3664) |
| auto levels | [3666-3805](shapeMatch.cpp#L3666-L3805) |
| 每层半径 `computeLevelRadii` | [L3460-L3505](../../src/matching/shapeMatch.cpp#L3460-L3505) |
| 模型创建主流程 | [3854-4819](shapeMatch.cpp#L3854-L4819)、逐层顺序见 2.12 |
| auto 步长与 0.85 自检 | [L3936-L4366](../../src/matching/shapeMatch.cpp#L3936-L4366) |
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
