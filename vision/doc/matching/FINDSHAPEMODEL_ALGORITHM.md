# find_shape_model 算法详细流程（HALCON 20.11 复刻）

- 最后更新：2026-11-17
- 代码：`vision/src/matching/shapeMatch.cpp` / `shapeMatch.h`
  （文内行号均指 `vision/src/matching/shapeMatch.cpp`，链接前缀 `../../src/matching/`）
- 范围：只讲**查找侧** `find_shape_model` / `find_scaled_shape_model` /
  `find_aniso_shape_model`（含平面可变形匹配用的 `FindAnisoShapeModelCoarse`
  顶层候选接口）。建模侧见 [SHAPEMATCH_ALGORITHM.md](SHAPEMATCH_ALGORITHM.md)。
- 目标：按“输入 → 预处理 → 网格/视角 → 顶层扫描 → 候选 NMS → 逐层细化 →
  最低层打分 → 两级亚像素 → 最终配额/NMS → 输出”的顺序，把
  `findShapeModelImpl` 的**实际代码路径**逐段说明，并给出公式、阈值、
  候选管理规则和坐标层级变化。
- 证据等级沿用仓库约定：`【反编译】`= 反编译伪代码/汇编，`【探针】`=
  运行时钩内部函数 dump，`【A/B】`= 回归套件开关实验。代码注释里标了对应
  RVA / 反编译行号；本文只做流程归纳，不重复完整证据链。

---

## 0. 全流程总览

公开入口都只是转发到同一个实现：

```
FindShapeModel            ─┐
FindScaledShapeModel       ├─> findShapeModelImpl(...)
FindAnisoShapeModel        │      anisoRequest = false / true
FindAnisoShapeModelCoarse  ┘      coarseOnly = true（只返回顶层候选）
```

`findShapeModelImpl` 的完整阶段（[L6744-L8221](../../src/matching/shapeMatch.cpp#L6744-L8221)）：

```
find_shape_model
├─ A. 参数校验 + 请求范围 ∩ 模型范围                  L6766-6803
├─ B. 灰度化 + 搜索图金字塔 floor(w/2^l)              L6785、L6626-6742
├─ C. 每层角度/行尺度/列尺度网格 + 查询角度索引       L6820-6953
├─ D. 每层 padded Sobel 梯度（pad=16）                L6970-6985
├─ E. 视角（view）按需生成/缓存                       L6987-7062
├─ F. 顶层：角度×尺度 全区域扫描 + 3×3 局部极大       L7072-7221
├─ G. 顶层候选 NMS（1.5px / ±1 网格 / 可选全局上限）  L7242-7403
├─ H. 逐层细化（BCC40 best-first，top-1 → lowest0）   L7441-7817
├─ I. 最低层：整视角打分 + MinScore 门槛              L7821-7881
├─ J. 第一级亚像素：分数面 3^k 二次 LSQ               L7892-8040
├─ K. 坐标升采样到 level 0（×2^lowest0）              L8060-8071
├─ L. 第二级亚像素：边缘搜索 + 稳健刚体 LSQ           L8073-8129
├─ M. 最终层 NumMatches 配额（可选空间桶合并）        L8131-8160
└─ N. 结果 NMS（旋转矩形重叠）+ NumMatches + 输出     L8162-8220
```

各阶段的数据形态：

| 阶段 | 坐标系 | 主要数据 | 输出 |
|---|---|---|---|
| A | 原图 | 请求角度/尺度、模型范围 | 有效范围、`useLevels`、`lowest0` |
| B | 原图 + 每层 1/2^l | `pyr[l]`、`gxP[l]/gyP[l]`（含 padding） | 搜索金字塔 |
| C | 模型网格 | `AxisGrid ag/sg/cg`、`angleQuery[l]` | 每层离散索引区间 |
| D | 每层 | `SearchPyramid`（灰度/梯度/步长/尺寸） | 可打分平面 |
| E | 每层 | `View`：整数偏移 + 单位方向 | `(j,js,jc)` 视角 |
| F | 顶层 | `scoreMap`（float，无效=-1） | `Pose{row,col,angle,scaleR,scaleC,score,j,js,jc}` |
| G | 顶层 | 候选表（分数降序） | 去重后的 `coarse` |
| H | 逐层下降 | 每候选一个 `Pose` | 最低层离散位姿 |
| I/J | lowest0 | 3^k 分数样本 | 连续位姿（分数仍是离散分数） |
| K | level 0 | 位姿坐标 ×2^lowest0 | 全分辨率位姿 |
| L | level 0 | `contourPoints` + 全分辨率灰度 | 亚像素位姿（分数不变） |
| M/N | level 0 | 配额后的位姿表 | `std::vector<Match>` |

坐标层级的变化只有两处：

1. 细化每下降一层，父位姿坐标 `×2`（`rr0=lround(row*2)`、`cc0=lround(col*2)`，
   [L7496-L7497](../../src/matching/shapeMatch.cpp#L7496-L7497)）；
2. 最低层完成后统一 `row/col *= 2^lowest0` 回到原图
   （[L8063-L8071](../../src/matching/shapeMatch.cpp#L8063-L8071)）。

角度和尺度不随层缩放（每层的 `angleStep/scaleStep` 已在建模时翻倍记录）。

---

## 1. 接口、参数与范围求交

### 1.1 公开接口

| 函数 | 请求尺度 | 说明 |
|---|---|---|
| `FindShapeModel` | 行=列=1 | 普通模型，无尺度搜索 |
| `FindScaledShapeModel` | `[scaleMin, scaleMax]`，行=列 | 各向同性缩放 |
| `FindAnisoShapeModel` | 行/列各自范围 | aniso 模型必须用这个入口 |
| `FindAnisoShapeModelCoarse` | 行/列各自范围 | `coarseOnly=true`，只返回顶层候选，供平面可变形匹配逐层跟踪 |

对应代码 [L8225-L8273](../../src/matching/shapeMatch.cpp#L8225-L8273)。

默认参数（`shapeMatch.h`）：`numMatches=1`、`maxOverlap=0.5`、
`subPixel="least_squares"`、`numLevels=0`（用模型全部层）、
`greediness=0.9`、`lowestLevel=0`（用 `model.lowestLevel`）。

### 1.2 参数语义

| 参数 | 实际作用 | 代码 |
|---|---|---|
| `angleStart/angleExtent` | 弧度；`angleExtent<0` 取绝对值；只用来算每层角度索引区间，实际视角角度恒为模型网格 `start + step*idx` | [L6807-L6808](../../src/matching/shapeMatch.cpp#L6807-L6808)、L6839-6953 |
| `minScore` | 0~1；最低层最终门槛，也是逐层阈值基值 | [L7880](../../src/matching/shapeMatch.cpp#L7880) |
| `numMatches` | `>0`：每层分数带配额 + 结果截断；`<=0`：不截断（仍做 NMS） | [L5115-L5146](../../src/matching/shapeMatch.cpp#L5115-L5146)、L8135 |
| `maxOverlap` | 0~1；`>=1` 关闭结果级重叠抑制 | [L8182-L8192](../../src/matching/shapeMatch.cpp#L8182-L8192) |
| `subPixel` | 字符串，可逗号组合；决定是否做分数面 LSQ 和第二阶段边缘 LSQ | [L138-L231](../../src/matching/shapeMatch.cpp#L138-L231) |
| `numLevels` | 实际使用层数；`0`=模型全部；再按搜索图 8×8 下限截断 | [L6788-L6795](../../src/matching/shapeMatch.cpp#L6788-L6795) |
| `greediness` | 0~1；顶层早停阈值和逐层阈值 `(0.9+0.1·G)^l`；细化阶段强制用 0 | [L7080-L7082](../../src/matching/shapeMatch.cpp#L7080-L7082)、L7560-7570 |
| `lowestLevel` | 1-based 最低层；`0`=`model.lowestLevel`（默认 1） | [L6797-L6803](../../src/matching/shapeMatch.cpp#L6797-L6803) |

### 1.3 请求范围与模型范围求交

```cpp
effScaleLo = max(reqScaleMin, model.scaleMin)
effScaleHi = min(reqScaleMax, model.scaleMax)
if (effScaleLo > effScaleHi + 1e-12 || effScaleLo <= 0) return {};
```

aniso 再对列尺度做同样求交（[L6774-L6783](../../src/matching/shapeMatch.cpp#L6774-L6783)）。
请求范围只用于**索引区间**，不会改变模型网格值；某层网格的 `start` 恒为
`model.scaleMin` / `model.anisoMin` / `model.angleStart`。

如果模型是 aniso 模型但调用了非 aniso 接口，直接抛异常
（[L6761-L6764](../../src/matching/shapeMatch.cpp#L6761-L6764)）。

### 1.4 `SubPixel` 解析

`parseSubPixel`（[L146-L231](../../src/matching/shapeMatch.cpp#L146-L231)）返回：

| 字符串 | `enabled` | `leastSquares` | `accuracy` |
|---|---|---|---|
| `none` / `false` | false | false | 1 |
| `interpolation` / `true` | true | false | 1 |
| `least_squares` | true | true | 1 |
| `least_squares_high` | true | true | 2 |
| `least_squares_very_high` | true | true | 3 |
| `least_squares_<N>` | true | true | N（1..100） |
| `max_deformation <D>` | true（若还没给模式） | true | 1 |

当前 `findShapeModelImpl` 的实际路径：

- `enabled` → 做第一级分数面 LSQ；
- `leastSquares` → 再做第二级 `stage2Refine`；
- `accuracy` / `maxDeformation` 只被解析并保存，**本实现的 find 路径没有使用**
  （`stage2Refine` 固定执行一遍，形变加权只存在于未被 find 调用的
  `refinePose` ICP 里）。这是与 HALCON 参数语义的已知差异，输出不受
  `least_squares_high` 等后缀影响。

非法字符串直接抛 `std::invalid_argument`。

---

## 2. 预处理：灰度、层数、金字塔、梯度

### 2.1 灰度化

`toGray`（[L339-L364](../../src/matching/shapeMatch.cpp#L339-L364)）：

- 单通道直接使用；
- 3/4 通道按 HALCON `Rgb1ToGray` 的定点公式
  `(9797·R + 19234·G + 3735·B + 0x4000) >> 15`
  （[L332](../../src/matching/shapeMatch.cpp#L332)）；
- 非 `CV_8U` 先 `convertTo(CV_8U)`。

### 2.2 使用层数

```cpp
useLevels = (numLevels > 0) ? numLevels : model.levels.size();
useLevels = min(useLevels, model.levels.size());   // 不能超过模型层数
useLevels = max(useLevels, 1);
while (useLevels > 1 &&
       ((gray.cols >> (useLevels-1)) < 8 || (gray.rows >> (useLevels-1)) < 8))
    --useLevels;                                    // 高层退化为 <8px 就截断
```

`top = useLevels - 1`；`lowest0 = max(0, lowestLevel-1)`，并钳到 `<= top`
（[L6788-L6803](../../src/matching/shapeMatch.cpp#L6788-L6803)）。

### 2.3 搜索图金字塔

`buildPyramid`（[L470-L477](../../src/matching/shapeMatch.cpp#L470-L477)）逐层调用
`reduceHalfHalcon`（[L438](../../src/matching/shapeMatch.cpp#L438)）：

```
pyr[l+1](r,c) = (pyr[l](2r,2c) + pyr[l](2r,2c+1)
               + pyr[l](2r+1,2c) + pyr[l](2r+1,2c+1) + 2) >> 2
尺寸 = floor(w/2) × floor(h/2)
```

与模型侧同一降采样，保证层间坐标比例稳定。

### 2.4 梯度平面

`buildSearchPyramid`（[L6626-L6742](../../src/matching/shapeMatch.cpp#L6626-L6742)）
对每层 `pyr[l]` 调 `sobelPadded(pyr[l], 16, gx, gy)`
（[L951-L1024](../../src/matching/shapeMatch.cpp#L951-L1024)）：

- 整数 Sobel 后 `>>2`，与建模侧/`Contrast` 的灰度刻度一致；
- `gx = ∂I/∂col`（左右差分），`gy = ∂I/∂row`（上下差分）；
- 梯度平面尺寸 `(rows+2·pad) × (cols+2·pad)`，`pad=16`；
- 原图内部逐行求导，左右 padding 复制最外侧内点，上下 padding 整段
  `memcpy` 复制边缘行（replicate，不是补 0）；
- 打分时访问 `(row+pad, col+pad)`。

`pad=16` 是固定值：有效位置已按“模型完整在图像内”收紧，打分核最多只会
读到图像外几像素（细化窗口 ±4 / 8-lane 余量）。

梯度平面用 `thread_local` 缓存复用（[L6664-L6693](../../src/matching/shapeMatch.cpp#L6664-L6693)），
避免连续查找时反复分配 50–70MB。

### 2.5 有效位置范围

当前实现**不**用 `rLo/rHi/cLo/cHi`（`buildSearchPyramid` 里算了但主流程
没读），实际扫描范围按**每个视角自己的整数偏移包围盒**算：

```
顶层：  vRlo = max(0, -view.minR)          vRhi = min(rows-1, rows-1-view.maxR)
        vClo = max(0, -view.minC)          vChi = min(cols-1, cols-1-view.maxC)
细化/最低层：rLoC = -view.minR              rHiC = rows-1-view.maxR
             cLoC = -view.minC              cHiC = cols-1-view.maxC
```

对应 [L7130-L7135](../../src/matching/shapeMatch.cpp#L7130-L7135)、
[L7527-L7532](../../src/matching/shapeMatch.cpp#L7527-L7532)。
语义是 HALCON 默认 `border_shape_models=false`：模型必须完整落在图像内，
部分出界的位姿不搜索。用视角偏移包围盒（而不是未旋转的模型点包围盒）
可以保证旋转/缩放后的小目标也能靠近边界。

---

## 3. 每层网格与视角（view）

### 3.1 三层网格

对 `l = 0 .. useLevels-1` 建三个轴网格（[L6820-L6953](../../src/matching/shapeMatch.cpp#L6820-L6953)）：

| 轴 | `start` | `n` | `step` | `lo/hi` |
|---|---|---|---|---|
| 角度 `ag[l]` | `model.angleStart` | `lv.numAngle` | `lv.angleStep` | 由查询角度算索引列表 |
| 行尺度 `sg[l]` | `model.scaleMin` | `lv.numScale` | `lv.scaleStep` | 请求范围最近索引 |
| 列尺度 `cg[l]` | `model.anisoMin` | `lv.numAniso` | `lv.anisoStep` | aniso 才有，否则 n=1 |

尺度索引区间：

```
lo = clamp(floor((effScaleLo - start) / step + 0.5), 0, n-1)
hi = clamp(floor((effScaleHi - start) / step + 0.5), 0, n-1)
if (hi < lo) swap(lo, hi)
```

对应 [L6846-L6873](../../src/matching/shapeMatch.cpp#L6846-L6873)。
`n<=1 || step<=0` 时恒为 `0..0`。

网格取值为：

```
value(i) = start + step * i       // n<=1 时返回 start
indexOf(v) = clamp(lround((v-start)/step), 0, n-1)
```

（[L3579-L3597](../../src/matching/shapeMatch.cpp#L3579-L3597)）。

### 3.2 查询角度 → 该层索引列表

`angleQuery[l]` 是顶层扫描和细化实际遍历的角度索引
（[L6882-L6952](../../src/matching/shapeMatch.cpp#L6882-L6952)）：

1. **单视图层**（`n<=1 || step<=1e-12`）：
   只要请求区间（按 2π 平移 k=-1..1）与模型角度范围有交集，就返回 `[0]`；
   `angleExtent<=1e-12` 时无条件返回 `[0]`。
   这样窄角度请求不会因为粗层退化成单视图而粗搜为空。
2. **整圈模型 + 请求≥整圈**：返回 `0..n-1`。
3. **整圈模型 + 请求<整圈**：
   `j0 = wrap(angleStart)`，`span = floor(angleExtent/step + 0.5)`；
   返回 `j0, j0+1, ..., j0+span`（对 `n` 取模）；`span>=n` 退化为全部。
4. **非整圈模型**：
   把请求区间平移 `k·2π`（k=-1..1）后与 `[start, start+(n-1)step]` 求交，
   每段算索引区间，合并去重。

整圈判据：`model.angleExtent >= kTwoPiFloat - 1e-12`
（`kTwoPiFloat = 6.283185187970297`，即 float 化的 2π）。

### 3.3 视角（view）的生成

一个视角 = 某组离散 `(angle, scaleR, scaleC)` 下，模型点变换到搜索图后的
**整数偏移 + 单位方向**。`makeView`
（[L5225-L5286](../../src/matching/shapeMatch.cpp#L5225-L5286)）：

```
先缩放: sr0 = scaleR * p.row
        sc0 = scaleC * p.col
再旋转: offR = -sinθ·sc0 + cosθ·sr0
        offC =  cosθ·sc0 + sinθ·sr0
整数偏移: iR = floor(offR), iC = floor(offC)
```

法向：

- 各向同性：`dR = -sinθ·dCol + cosθ·dRow`，
  `dC = cosθ·dCol + sinθ·dRow`；
- aniso：先按 `A^{-T}` 变换 `(dRow/scaleR, dCol/scaleC)`，再旋转并重新归一化
  （[L5242-L5256](../../src/matching/shapeMatch.cpp#L5242-L5256)）。

细节：

- 偏移取整照 HALCON 打分核的 `cvtss2si(x-0.5)`，两轴 **floor**；
- 每个 `KPoint` 16B：`{int iR, int iC, float dR, float dC}`；
- 点表尾部补 0 到 8 的倍数，AVX2 一次处理 8 lane；
- 同时记录实际整数偏移包围盒 `minR/maxR/minC/maxC`，用于算有效原点范围。

视角**按需生成并缓存**：

```
views[l][(j,js,jc)]，viewBuilt[l][idx] 原子标记
读路径无锁（acquire），首次构建加锁（mutex）
```

对应 [L6987-L7062](../../src/matching/shapeMatch.cpp#L6987-L7062)。
顶层会一次性 `ensureViews` 所有查询组合；细化只预建种子 ±1 的视角，
BCC40 扩张走到窗口外时再现场构建。

### 3.4 Metric 与 MinContrast

```
mode = ignore_local_polarity  -> kLocal
     | ignore_global_polarity -> kGlobal
     | 其它（use_polarity）    -> kSigned

minContrast2 = model.minContrastUsed²；<=0 时取 1e-6
```

（[L7064-L7070](../../src/matching/shapeMatch.cpp#L7064-L7070)）。

---

## 4. 顶层全区域扫描

### 4.1 顶层阈值

```cpp
levelThreshBase = 0.9 + 0.1 * greediness;
coarseThresh = minScore * pow(levelThreshBase, model.levels.size() - 1);
```

对应 [L7080-L7082](../../src/matching/shapeMatch.cpp#L7080-L7082)。

注意指数用的是**模型总层数-1**，不是本次 `useLevels-1`：这样截断层数的
查找不会比 HALCON 更宽松。逐层细化用的是实际层号 `l`：
`s_l = minScore · base^l`（[L7451-L7452](../../src/matching/shapeMatch.cpp#L7451-L7452)）。

`coarseOnly` 接口另有保守阈值
（[L7083-L7089](../../src/matching/shapeMatch.cpp#L7083-L7089)）：

```
base = 0.9 + 0.1*minScore
coarseThresh = minScore * base^(top-lowest0)
coarseThresh = clamp(coarseThresh, 0.30, minScore)
```

### 4.2 扫描顺序与位置范围

对顶层每个查询角度 `j ∈ angleQuery[top]` × 行尺度 `js ∈ [lo,hi]` ×
列尺度 `jc ∈ [lo,hi]`（`coarseOnly` 时尺度步长 2）：

1. 取视角 `views[top][(j,js,jc)]`；
2. 按视角整数偏移包围盒算有效原点范围（见 2.5）；
3. 行从 `vRlo` 到 `vRhi`，列分两段（[L7136-L7160](../../src/matching/shapeMatch.cpp#L7136-L7160)）：
   - 每 8 列调用 `scoreRow8`（AVX2，8 个候选列并行）；
   - 尾部不足 8 列用 `scoreViewScalar`，再 `finalizeScore`；
4. 把分数写进当前视角的 `scoreMap`（`cv::Mat1f`，初值 -1）。

`scoreRow8` 的 `target=coarseThresh`、`greediness=用户值`，即顶层启用早停。

### 4.3 3×3 局部极大

对同一视角再次并行扫 `scoreMap`（[L7162-L7220](../../src/matching/shapeMatch.cpp#L7162-L7220)）：

```
if (s < coarseThresh) 跳过
把窗口外的邻居当作 -1（vClo/vChi/vRlo/vRhi 边界，且上一视角残留无效）
若 s >= 8 个邻居 -> 产生候选
```

平手条件用 `>=`，因此平台上的多个点都可能成为候选（后续 NMS 去重）。

候选 `Pose` 字段：

```
row, col          当前层整数像素（顶层）
angle             ag[top].value(j)
scaleR/scaleC     scaleAt/colAt
j/js/jc           顶层网格索引
score             scoreMap 中的值
```

`coarseOnly` 在顶层 NMS 后直接返回（见 5.3）。

---

## 5. 顶层候选 NMS

### 5.1 排序

`std::sort(coarse)`；`Pose::operator<` 是“分数降序，再按 row/col/j/scaleR/scaleC
升序打破平局”（[L4929-L4942](../../src/matching/shapeMatch.cpp#L4929-L4942)），
保证多线程合并后结果可复现。

### 5.2 1.5px / ±1 网格去重

逐个候选（分数从高到低），与已保留候选比较
（[L7242-L7385](../../src/matching/shapeMatch.cpp#L7242-L7385)）：

| 维度 | 判同条件 |
|---|---|
| 位置 | `abs(Δrow)<=1 && abs(Δcol)<=1`（1.5px 容差量化后的整数比较） |
| 角度 | 网格索引差 `<=1`；整圈模型取环形最小差 |
| 行尺度 | 索引差 `<=1`（`n>1 && step>0` 时） |
| 列尺度 | aniso 时索引差 `<=1` |
| 各向同性模型的列尺度 | 要求尺度索引完全相等（等价于各向同性语义） |

实现用“单元 + 精确像素桶”的扁平网格：

- 单元边长 `2^shift` 像素（自动增大以防 8M 桶以上）；
- 每个单元内按 `side²` 个整数像素位置分桶；
- 链上只剩同一像素附近的候选，判定全是整数比较；
- 判定重复就丢弃，否则插入网格和 `keep`。

### 5.3 全局候选上限（默认关闭）

```cpp
posN = countCells(keep, 5.0);
// 默认 capOn=false -> effCap = keep.size()，等于不截断
// SBM_TOP_CAP=1 时：
candBoost = clamp(scaleCombosTop, 1, 4);
floorCand = (ptsL0 <= 600) ? 800 : 128;
candCap   = ((numMatches>0) ? max(floorCand, numMatches*8) : 4000) * candBoost;
effCap    = min(candCap, max(64, posN*12) * clamp(scaleCombosTop,1,3));
coarse = pickByPosition(keep, effCap, 4.0);
```

`pickByPosition`（[L4999-L5108](../../src/matching/shapeMatch.cpp#L4999-L5108)）按
4px 空间桶轮转发名额：先给每个位置最高分假设，再发第二高，避免宽角度下
少数目标吃光名额。

HALCON 本身没有这个全局上限；探针实测顶层 append 8764、细化 6589，
所以默认不截断，只保留 1.5px 去重。`SBM_TOP_CAP=1` 仅用于 A/B。

### 5.4 `coarseOnly` 返回

顶层 NMS 后直接按分数降序转成 `Match`，`maxCoarse>0` 时截断
（[L7417-L7439](../../src/matching/shapeMatch.cpp#L7417-L7439)）。
该接口只给平面可变形匹配用，不是 HALCON 公开算子。

---

## 6. 逐层细化（BCC40 best-first）

从 `l = top-1` 下降到 `lowest0`（包含 `lowest0`）。每一层的任务：
给每个父候选在“位置窗口 × 角度 ±1 × 尺度 ±1”里找到该层最优的离散位姿，
分数不够就淘汰。

### 6.1 每层准备

```cpp
if (halconQuota) sort(coarse);          // 按分数降序处理，配额顺序依赖它
refineTarget = minScore * pow(0.9+0.1*greediness, l);
```

（[L7445-L7452](../../src/matching/shapeMatch.cpp#L7445-L7452)）。

然后为所有父候选预建种子视角（[L7456-L7488](../../src/matching/shapeMatch.cpp#L7456-L7488)）：

```
j0  = ag[l].indexOf(c.angle)
js0 = sg[l].indexOf(c.scaleR)
jc0 = cg[l].indexOf(c.scaleC)（aniso）

角度: j0-1 .. j0+1（整圈回绕，非整圈越界跳过）
行尺度: js0-1 .. js0+1（n>1 才有 ±1）
列尺度: jc0-1 .. jc0+1（aniso 且 n>1）
```

### 6.2 位置窗口与打分

父位姿升采样到本层：

```cpp
rr0 = lround(c.row * 2.0);
cc0 = lround(c.col * 2.0);
```

（[L7496-L7497](../../src/matching/shapeMatch.cpp#L7496-L7497)）。

对每个 `(j,js,jc)` 调用 `evalTuple`（[L7516-L7605](../../src/matching/shapeMatch.cpp#L7516-L7605)）：

- 取视角；`n==0` 或该视角有效原点范围为空 → `score=-1`；
- 位置窗口：行 `rr0-2 .. rr0+2`；列默认 `cc0-4 .. cc0+4`；
  - 反编译 BCC40 的 ROI 是 `[2r-2,2r+2]²`，但探针实测打分核输出会超出 ROI
    （L0 列偏移 [-4,+1]，L3→L2 列偏移 [-4,+6]、行 [-2,+2]）；
  - 默认对称 ±4；`SBM_REFINE_WIN=n` 可改对称 ±n，`SBM_REFINE_WIN=46`
    复现旧的 `[-4,+6]`（[L7536-L7545](../../src/matching/shapeMatch.cpp#L7536-L7545)）；
- 每行用 `scoreRow8` 一次算 8 列，多出的列再开第二组 8 lane；
- 早停参数：`target=refineTarget`、`greediness=0`；
  `g=0` 时阈值退化为保守下界，只剪掉确定到不了 `minScore` 的候选，
  避免“粗层低分、细层反超”的真候选被启发式剪掉；
- 只保留窗口内、且在视角有效范围内的最大分数位置。

`evalTuple` 输出 `TupScore{j,js,jc,row,col,score}`，`score<0` 表示无效视角。

### 6.3 种子与 best-first 扩张

种子（顺序与 HALCON 一致：aniso 外 → 行尺度 → 角度内，
[L7629-L7635](../../src/matching/shapeMatch.cpp#L7629-L7635)）：

```
for dc in [-1,0,1] (仅 aniso)
  for ds in [-1,0,1] (n>1)
    for da in [-1,0,1]:
        addNeighbor(j0+da, js0+ds, jc0+dc)
```

`addNeighbor` 负责越界检查、整圈角度回绕、去重（线性查 `scored`），
未打分就 `evalTuple` 并追加。

扩张循环（[L7648-L7685](../../src/matching/shapeMatch.cpp#L7648-L7685)）：

```
loop:
  bi = 当前 scored 中分数最高的索引
       - 平手：后打分者胜（>=，对齐反编译 `if (v202 >= v98)`）
       - 默认 bfMode=2：score<0 的无效视角不参与“夺冠”
  if 没有有效项: break
  cur = scored[bi]
  before = scored.size()
  把 cur 的 26 邻域 (da,ds,dc) ∈ {-1,0,1}³ \ {0} 中未打分的补进来
  if scored.size() == before: break     // 最优项的 26 邻域都打过分了
```

因此最终角度/尺度可以漂移到 ±1 种子窗口之外（反编译 LABEL_70/LABEL_95
往返语义）。

### 6.4 选最优与淘汰

```cpp
best.score = -1;
for (t : scored)
    if (t.score >= 0 && t.score >= best.score)   // 平手后打分者胜
        best = t;
if (best.score <= refineTarget) best.score = -1; // 不写入候选表，也不再细化
next[ci] = best;
```

（[L7686-L7705](../../src/matching/shapeMatch.cpp#L7686-L7705)）。
`best` 的角度/尺度取该层网格值，位置取窗口内最优整数像素。

### 6.5 候选表管理

#### 默认路径：HALCON 逐层配额

`sbmHalconQuota()` 默认 true（`SBM_HALCON_QUOTA=0` 可关）。中间层
（`l > lowest0`）保留存活候选，按 `NumMatches` 做分数带配额
（[L7719-L7763](../../src/matching/shapeMatch.cpp#L7719-L7763)）：

```
cands = 按父候选处理顺序（ci 顺序）收集 best.score>=0 的记录
if (l > lowest0) applyHalconLevelQuota(cands, l, numMatches)
coarse = cands
if (coarse.empty()) return {}
```

`applyHalconLevelQuota`（[L5115-L5146](../../src/matching/shapeMatch.cpp#L5115-L5146)）
逐条插入分数降序块：

- 完全相同位姿（`j/js/jc + round(row/col)` 相同）直接跳过；
- 插入后若块大小 > `NumMatches`：
  - `cut = block[NumMatches-1].score × (l>1 ? 0.8 : 0.9)`；
  - 只保留 `score >= cut` 的记录（名单可以超过 `NumMatches` 条）；
- 保持粗候选处理顺序做增量插入，不按细化后分数重排（HALCON 的增量配额
  有滞后性，先入的低分记录会在 cutoff 抬高后仍被保留）。

最后一层 `l == lowest0` 这里不做配额，留给最终阶段统一处理。

#### 兼容路径：位置去重 + 预算

`SBM_HALCON_QUOTA=0` 时走旧逻辑
（[L7764-L7817](../../src/matching/shapeMatch.cpp#L7764-L7817)）：

1. `sort(next)`（分数降序）；
2. 去掉 `score<0`；
3. 与已保留项比较，位置 `|Δrow|,|Δcol|<=2` 且角度 `<=1.5·angleStep`、
   行尺度 `<=1.5·scaleStep`、aniso 列尺度 `<=1.5·anisoStep` 的判重；
4. 预算：

```
floorRefine = (ptsL0<=600) ? 600 : (angleExtent>π ? 64 : 16)
refineCap   = ((numMatches>0) ? max(floorRefine, numMatches*4) : 3000)
              * clamp(scaleCombosL, 1, 4)
effCap      = min(refineCap, max(16, countCells(keep,4)*6)
                            * clamp(scaleCombosL,1,3))
coarse      = pickByPosition(keep, effCap, 4.0)
```

`ptsL0 = model.levels[lowest0].points.size()`。

---

## 7. 最低层整视角打分 + 第一级亚像素

细化结束后，`coarse` 里的位姿已经在 `lowest0` 层坐标。对每个候选
（[L7821-L8043](../../src/matching/shapeMatch.cpp#L7821-L8043)）：

### 7.1 整视角打分

```cpp
rr = lround(c.row); cc = lround(c.col);
v0 = views[lowest0][(c.j, c.js, c.jc)];
sum = scoreViewScalar(v0, gx, gy, stride, rr+pad, cc+pad, minContrast2, mode);
c.score = finalizeScore(sum, v0.n, mode);
if (c.score < minScore) 丢弃;
```

同时算出该视角的有效原点范围 `rLoF/rHiF/cLoF/cHiF`，供 LSQ 采样和更新使用。

### 7.2 哪些轴参与 LSQ

```cpp
hasA = ag[lowest0].n > 1 && (fullCircle || (0 < c.j < n-1))
hasS = sg[lowest0].n > 1 && 0 < c.js < n-1
hasC = useAniso && cg[lowest0].n > 1 && 0 < c.jc < n-1
```

边界索引对应的轴不参与（`nA/nS/nC = 1`），避免 LSQ 把位姿推出合法范围。
各轴采样数：`nA = hasA ? 3 : 1`，`nS/nC` 同理。

### 7.3 采样：3×3 位置 × 3 × 3 × 3

`dims = 2 + hasA + hasS + hasC`（2~5 维），`total = 9·nA·nS·nC`。

样本索引（dim0 变化最快）：

```
idx = ix + 3*iy
if (hasA) idx += 9*ia
if (hasS) idx += 27*isr
if (hasC) idx += 81*isc
```

即维度顺序 `[Δcol, Δrow, Δangle, ΔscaleRow, ΔscaleCol]`。

- 位置采样间距固定 1px（`lsqStep=1`）；
- 角度/尺度采样是**网格索引 ±1**，值由该层 `value(idx)` 给出；
- 采样值用 `scoreRow8(target=-1)`，不做早停；
- `samples` 预填 `c.score`，越界/空视角的样本保持中心分数
  （[L7901](../../src/matching/shapeMatch.cpp#L7901)）；
- `dims=2` 时只有 9 个样本（仅位置），`dims=5` 时 243 个。

### 7.4 二次曲面拟合

`fitQuadraticND`（[L6345-L6429](../../src/matching/shapeMatch.cpp#L6345-L6429)）：

- 基函数 `{1, x_i, x_i²-2/3, x_i·x_j}` 在全因子网格 `{-1,0,1}^n` 上正交；
- 系数直接求和：
  `b_i = Σ x_i f / (2·3^{n-1})`
  `c_i = Σ (x_i²-2/3) f / ((2/3)·3^{n-1})`
  `d_ij = Σ x_i x_j f / (4·3^{n-2})`
- `H_ii = 2c_i`、`H_ij = d_ij`，解 `H·Δ = -b`；
- 用 LDL^T 检查正定，再 `solveSmall`；
- 任一 `|Δ_i| > 0.501` 或非有限值 → 返回 false。

失败时逐轴抛物线兜底 `parabPeak`（[L6242-L6249](../../src/matching/shapeMatch.cpp#L6242-L6249)）：

```
t = 0.5·(a-c)/(a-2b+c)，|t|<=0.5 才接受，否则 0
```

### 7.5 位姿更新

```cpp
dx = delta[0]; dy = delta[1];       // Δcol / Δrow
da = hasA ? delta[2] : 0;
dsr= hasS ? delta[3] : 0;
dsc= hasC ? delta[4] : 0;

nr = c.row + dy * 1;
nc = c.col + dx * 1;
na = c.angle + da * ag[lowest0].step;   // 整圈模型绕回 [start, start+2π)；
                                        // 非整圈时边界轴 hasA=false，da 恒为 0
nsr= c.scaleR + dsr * (sg.n>1 ? sg.step : 0);
nsc= useAniso ? c.scaleC + dsc * (cg.step) : nsr;

nsr = clamp(nsr, model.scaleMin, model.scaleMax);
nsc = useAniso ? clamp(nsc, model.anisoMin, model.anisoMax) : nsr;

if (nr in [rLoF,rHiF] && nc in [cLoF,cHiF]) {
    out = {nr, nc, na, nsr, nsc};
    out.score = c.score;                 // 关键：不重新打分
    out.lsqTrust = ok || lsqMoved;
}
```

（[L7994-L8039](../../src/matching/shapeMatch.cpp#L7994-L8039)）。

关键语义：

- 第一级 LSQ **只更新连续位姿，不修改分数**。输出分数仍是 `lowest0` 层
  离散网格点的 `scoreViewScalar` 分数（HALCON 的
  `IPFitShapeModelLeastSquares` 同样只传位姿字段；探针验证 golden score
  与离散候选分数逐位相同）。
- `nr/nc` 必须仍在视角有效范围内，否则保留原离散位姿。
- `lsqTrust` 供旧的 ICP 路径判断，本 find 路径后续不读它。

最后：`out.score >= minScore` 才写入 `finalPoses[ci]`，然后 erase 掉无效项。

---

## 8. 坐标升采样与第二级亚像素（stage 2）

### 8.1 升采样到 level 0

```cpp
levelFactor = 1 << lowest0;
if (lowest0 > 0)
    for (Pose& p : finalPoses) { p.row *= levelFactor; p.col *= levelFactor; }
```

（[L8060-L8071](../../src/matching/shapeMatch.cpp#L8060-L8071)）。
角度和尺度不乘。

### 8.2 是否执行 stage 2

条件（[L8078-L8095](../../src/matching/shapeMatch.cpp#L8078-L8095)）：

- `doSubpixel && subSpec.leastSquares`；
- `model.levels[0].contourPoints.size() >= 6` 时用 `contourPoints`，
  否则退回 `levels[0].points`；
- 未知量模式由模型范围决定（`kVarEps = 2^-23`）：

```
angleVar = |model.angleExtent| > kVarEps
scaleVar = |model.scaleMax - model.scaleMin| > kVarEps
anisoVar = |model.anisoMax - model.anisoMin| > kVarEps

非 aniso 模型:
  scaleVar ? (angleVar ? 4 : 0) : (angleVar ? 3 : 2)

aniso 模型:
  angleVar && scaleVar && anisoVar ? 5 : 0
```

| mode | 未知量 |
|---|---|
| 2 | `(row, col)` |
| 3 | `(row, col, angle)` |
| 4 | `(row, col, uniform scale, angle)` |
| 5 | `(row, col, angle, scaleRow, scaleCol)` |
| 0 | 不做（当前未复刻的分支：固定角度+尺度变化、aniso 只变部分轴等） |

### 8.3 边界早停

HALCON `sub_1823C2820` 入口在候选位姿正好落在范围边界时不做第二级
（否则 LSQ 会把它推到范围外）。比较是逐 double 相等
（[L8114-L8124](../../src/matching/shapeMatch.cpp#L8114-L8124)）：

```
atAngle = angleVar && !fullCircle &&
          (angle == model.angleStart || angle == model.angleStart+model.angleExtent)
atScale = scaleVar && (scaleR == model.scaleMin || scaleR == model.scaleMax)
atAniso = aniso 范围有效 && (scaleC == model.anisoMin || scaleC == model.anisoMax)
```

任一为真就跳过该候选的 stage 2，保留第一级结果。

`fullCircle` 判据：`model.angleExtent >= 6.283185187970297`。

### 8.4 单点边缘搜索

`stage2Refine`（[L5736-L5957](../../src/matching/shapeMatch.cpp#L5736-L5957)）
对每个候选位姿执行一次“边缘搜索 + 稳健 LSQ”。辅助函数：

- `s2Classify`（[L5599-L5612](../../src/matching/shapeMatch.cpp#L5599-L5612)）：
  把法向分到 4 个方向类（前两个方向是 ±法向）；
- `s2Correction`（[L5622-L5660](../../src/matching/shapeMatch.cpp#L5622-L5660)）：
  Sobel 二阶差分求亚像素修正，`|Δrow|,|Δcol|<=0.8` 才接受；
- `s2FindEdge`（[L5663-L5727](../../src/matching/shapeMatch.cpp#L5663-L5727)）：
  fast 局部极大 + slow 3 点窗回退。

对每个模型点：

```
x = scaleR * p.row
y = scaleC * p.col
row_img = p.row_pose - 0.5 + cosθ·x - sinθ·y
col_img = p.col_pose - 0.5 + sinθ·x + cosθ·y
```

（[L5759-L5764](../../src/matching/shapeMatch.cpp#L5759-L5764)；`-0.5` 是像素中心
约定，与建模侧 `+0.5` 配套。）

法向：

- `mode>=4`：`normalize(R(θ)·diag(1/sr,1/sc)·n_model)`；
- 其它：`R(θ)·n_model`。

边缘搜索：

1. `ri/ci = nearbyint(row/col)`，离边界 <2px 直接失败；
2. 按 `s2Classify` 取该方向的 12 个候选方向；
3. **fast**：当前幅值 `>= thr` 且不小于沿 ±法向两个邻居的幅值 →
   `s2Correction` 成功则用修正点，失败则该点直接放弃（不进入 slow）；
4. **slow**：先查 ±法向（k=0,1），没有再查另外 4 个方向（k=2..5）；
   每个候选在 3 点窗内做局部极大 + 亚像素修正，取
   `(edge - model)·n` 最小者；
5. 残差 `r = (edge_row-row)·nx + (edge_col-col)·ny`。

`thr = lround(model.minContrastUsed)`（[L8097](../../src/matching/shapeMatch.cpp#L8097)）。

### 8.5 稳健剔除

若找到的点数 `<6` 直接返回；否则（[L5800-L5809](../../src/matching/shapeMatch.cpp#L5800-L5809)）：

```
cutoff = 2.965204430954 * median(|r|)
只保留 |r| <= cutoff 的点
```

`median` 用 `nth_element` 取第 `n/2` 个（上中位数）。
注意 4/5 元模式的剔除残差仍用“图像法向”的 `r`；5 元的模型系残差只用于
正规方程。

### 8.6 正规方程与更新

按 mode 组装 `A·x = b`（`used >= 6` 才继续）
（[L5811-L5890](../../src/matching/shapeMatch.cpp#L5811-L5890)）：

- **mode 2**：`J = (nx, ny)`，`b -= r·J`，`A += J·Jᵀ`；
- **mode 3**：`J = (nx, ny, -Acol·nx + Arow·ny)`，
  额外二阶项 `A[2][2] += r·(-Acol·ny - Arow·nx)`；
- **mode 4**：代码注释按 HALCON 的 M 行序记作 `[row, col, scale, angle]`，
  `J = (nx, ny, nx·Arow+ny·Acol, Arow·ny-Acol·nx)`；解出的
  `(1+x[2], x[3])` 实际是相似变换参数，再转成 `phi/S`（见 8.6 末）；
- **mode 5**：模型系逆变换参数化，`J` 为 5 维（代码
  [L5858-L5879](../../src/matching/shapeMatch.cpp#L5858-L5879)），
  直接解位姿增量。

其中 `Arow = edge_row - pose.row`、`Acol = edge_col - pose.col`，
`nx, ny` 是图像系法向。

解出 `x` 后按 mode 更新，并检查限幅
（[L5892-L5956](../../src/matching/shapeMatch.cpp#L5892-L5956)）：

| 量 | 限制 |
|---|---|
| 平移 | `abs(dRow) <= 3 && abs(dCol) <= 3` |
| 角度增量 | `<= 3·angleStep`（level 0） |
| 尺度增量 | `<= 3·scaleStep` |
| aniso 增量 | `<= 3·anisoStep` |

各 mode 的参数化：

- mode 2：`row += -x[0]`，`col += -x[1]`；
- mode 3：`delta = x[2]`、`h=-delta`，
  `dRow = -(cos h·x[0] - sin h·x[1])`，`dCol = -(sin h·x[0] + cos h·x[1])`，
  `angle -= delta`；
- mode 4：`phi = -atan2(x[3], 1+x[2])`、`S = |(1+x[2], x[3])|`、
  `k = 1/S - 1`，平移按 `phi` 旋转再乘 `C=-1-k`，
  `angle += phi`、`scaleR/scaleC += k`；
- mode 5：解就是 `[dRow,dCol,dAngle,dScaleRow,dScaleCol]`，直接相加。

stage 2 **不修改 score**：最终分数仍是 `lowest0` 层离散分数。

---

## 9. 最终阶段：配额、结果 NMS、输出

### 9.1 最终层配额

```cpp
if (halconQuota && numMatches > 0) {
    // 默认：只做 L0 分数带配额
    applyHalconLevelQuota(finalPoses, 0, numMatches);
    // 可选：SBM_FINAL_MERGE=1 时先做空间桶合并再配额
}
```

（[L8131-L8160](../../src/matching/shapeMatch.cpp#L8131-L8160)）。

`level=0` 时配额系数 `fac=0.9`（因为 `level>1` 才用 0.8）。
`NumMatches=0` 时 HALCON 关闭整个候选管理，直接返回所有过阈值候选，
因此这里也必须挂在 `numMatches>0` 下。

`SBM_FINAL_MERGE=1` 的桶合并：

- 单元尺寸取模型在 `top-1` 层点表包围盒 `cellH/cellW`
  （`halconMergeCell`，[L5152-L5171](../../src/matching/shapeMatch.cpp#L5152-L5171)）；
- 同桶 3×3 邻域且 `|Δrow|<=cellH && |Δcol|<=cellW` 只保留最高分
  （`halconFinalBucketMerge`，[L5173-L5206](../../src/matching/shapeMatch.cpp#L5173-L5206)）。

默认关闭：反编译里没有“同桶位姿合并”的直接证据，且对大模板会把真实
多实例合并成一个；重叠交给结果级 NMS。

### 9.2 结果 NMS

```cpp
sort(finalPoses);                    // 分数降序
mrect = modelRect(model);            // 用 levels[0].points 的最小外接旋转矩形
for (p : finalPoses) {
    if (numMatches>0 && outPoses.size()>=numMatches) break;
    if (maxOverlap<1.0 && 任一已接受 q 满足 rectOverlapRatio(mrect,p,q)>maxOverlap)
        continue;
    outPoses.push_back(p);
}
```

（[L8162-L8195](../../src/matching/shapeMatch.cpp#L8162-L8195)）。

- `modelRect`（[L6503-L6533](../../src/matching/shapeMatch.cpp#L6503-L6533)）：
  把点表当成 `(x=col, y=row)` 调 `cv::minAreaRect`，保存模型帧四角；
  少于 3 个点时退回 AABB。
- `rectCorners`：四角先按 `(scaleR, scaleC)` 缩放，再按位姿角度旋转、平移；
- `rectOverlapRatio`（[L6563](../../src/matching/shapeMatch.cpp#L6563)）：
  凸多边形交集面积 / `min(areaA, areaB)`，即 HALCON `MaxOverlap` 语义。
- 结果按分数降序贪心接受，已接受结果参与后续比较。

### 9.3 输出

`Pose` 转 `Match`（[L8197-L8210](../../src/matching/shapeMatch.cpp#L8197-L8210)）：

```cpp
m.row=p.row; m.col=p.col; m.angle=p.angle; m.score=p.score;
m.scaleRow=p.scaleR; m.scaleCol=p.scaleC; m.scale=p.scaleR;
```

`scale` 是各向同性尺度（等于行尺度）；aniso 模型请读 `scaleRow/scaleCol`。

`SBM_DEBUG` 时最后打印各阶段耗时（pyr/grad/top/nms/refine/sub/nms2/total）。

---

## 10. 打分公式与数值细节

### 10.1 单点贡献

设搜索图梯度 `g = (gRow, gCol) = (∂I/∂row, ∂I/∂col)`，
模型点单位方向 `d = (dRow, dCol)`：

```
if (|g|² > MinContrast²)
    cos = (dRow·gRow + dCol·gCol) / |g|
else
    cos = 0
```

代码里的 `gx` 数组是 `∂I/∂col`、`gy` 是 `∂I/∂row`，因此
`dot = dR*gy + dC*gx`（[L5991](../../src/matching/shapeMatch.cpp#L5991)）。

### 10.2 整视角分数

```
sum = Σ_i cos_i
score = sum / n                     // n = 视角真实点数，不是有效点数
use_polarity:             max(0, score)
ignore_global_polarity:   |score|
ignore_local_polarity:    Σ|cos_i| / n
最后 clamp 到 <= 1
```

对应 `scoreViewScalar`/`finalizeScore`
（[L5961-L5998](../../src/matching/shapeMatch.cpp#L5961-L5998)）。

注意：

- 梯度幅值低于 `MinContrast` 的点贡献 0，但**分母仍是 `n`**（遮挡/弱边缘
  会拉低分数，这是 HALCON 语义）；
- `MinContrast` 用建模时实际值 `model.minContrastUsed`；为 0 时阈值取
  `1e-6` 防止除零；
- 打分核只做整数偏移单像素取值，没有插值（与 HALCON 16B 视图记录一致）。

### 10.3 早停（`scoreRow8`）

每处理 8 个模型点检查一次（[L6033-L6120](../../src/matching/shapeMatch.cpp#L6033-L6120)）：

```
g' = min(greediness, 0.99999988)
e  = (1 - g'·target) / (1 - g')
k  = min(i+8, n)
thr = min(k·target, k·e + (target-1)·n)
```

- `target<0` 表示批量打分、不早停（细化窗口、LSQ 采样用）；
- 全局极性模式下部分和可能变号，`fabs` 后的前缀不再是严格下界，
  所以用 `|sum| + (n-k)` 作上界；
- 早停是**组级**的：某个 lane 中途低于阈值不会单独淘汰，只要同组还有
  lane 存活就继续累加；8 个 lane 全低于阈值才整组返回 `-1`。

`rsqrtps` 未做 Newton 精化；FMA 编译期开启。A/B 显示 FMA 与 mul+add
对结果无影响（差 ≤1e-10）。

---

## 11. 端到端伪代码

```text
find_shape_model(image, model, angleStart, angleExtent, reqScale..., minScore,
                 numMatches, maxOverlap, subPixel, numLevels, greediness, lowestLevel):

  # A
  if model empty / image empty: throw
  if model.anisoEnabled && 非 aniso 入口: throw
  effScale = [max(reqLo,model.scaleMin), min(reqHi,model.scaleMax)]
  if empty: return []
  gray = toGray(image)
  useLevels = clamp(numLevels?:all, 1, len(model.levels))
  while useLevels>1 && (w>>(useLevels-1))<8 || (h>>(useLevels-1))<8: --useLevels
  lowest0 = clamp((lowestLevel?:model.lowestLevel)-1, 0, top)

  # B
  pyr = 2x2 mean pyramid(gray, useLevels)
  for l in 0..useLevels-1:
      gx[l],gy[l] = paddedSobel(pyr[l], pad=16)

  # C
  for l in 0..useLevels-1:
      ag/sg/cg = model level grids
      ag.lo/hi from request ∩ model (scale rounds to nearest, angle may wrap 2π)
      angleQuery[l] = list of angle indices

  # D/E
  views  = lazy cache[level][j,js,jc]   # integer offsets + unit normals
  mode, minContrast2 = metric/model

  # F
  coarse = []
  for j in angleQuery[top]:
    for js in sg[top].lo..hi:
      for jc in cg[top].lo..hi:
        view = viewAt(top,j,js,jc)
        valid origin range = [-view.minR, rows-1-view.maxR] x [...]
        for r in range: for c in range (8 at a time):
            scoreMap[r,c] = score(view, r,c)   # early stop at coarseThresh
        for each scoreMap local 3x3 maximum >= coarseThresh:
            coarse += Pose(r,c, ag.value(j), sg.value(js), cg.value(jc),
                           score, j,js,jc)

  # G
  sort coarse by score desc
  keep = greedySuppress(coarse, pos ±1px, angle idx ±1, scale idx ±1)
  if SBM_TOP_CAP: keep = pickByPosition(keep, effCap, cell=4)
  if coarseOnly: return keep

  # H
  for l = top-1 down to lowest0:
      target = minScore * (0.9+0.1*greediness)^l
      sort coarse if halconQuota
      prebuild seed views ±1
      for each parent c (parallel):
          rr0 = round(c.row*2); cc0 = round(c.col*2)
          scored = all tuples in (angle±1, scale±1, aniso±1)
                   each scored over rows ±2, cols ±4 with g=0
          best-first expand 26-neighborhood until best's neighbors all scored
          best = highest valid tuple; if best.score <= target: discard
      if halconQuota:
          cands = surviving in parent order
          if l > lowest0: levelQuota(cands, 0.8/0.9 band)
          coarse = cands; if empty return []
      else:
          dedupe/cap/pickByPosition
  if coarse empty: return []

  # I/J
  for each c in coarse (parallel):
      score = fullViewScore(lowest0, c); if score < minScore: discard
      if subpixel && n_lowest>=6:
          sample 3x3 positions × (3 angle) × (3 scaleR) × (3 scaleC)
          delta = fitQuadraticND(samples) else per-axis parabola
          update row/col/angle/scale continuously; keep discrete score
  keep valid

  # K
  for p in final: p.row *= 2^lowest0; p.col *= 2^lowest0

  # L
  if subpixel && least_squares:
      mode = 2/3/4/5 from model variation
      for each p (parallel):
          skip if pose exactly on angle/scale boundary
          stage2: for each contour point ->
              locate edge along normal (fast/slow + subpixel correction)
              robust reject |r| > 2.965204430954*median(|r|)
              solve mode-sized normal equations, limit step, update pose
  # M
  if halconQuota && numMatches>0: final level quota (0.9 band)
  # N
  sort by score desc
  greedy accept while overlap <= maxOverlap and count < numMatches
  return Match{row,col,angle,score,scale,scaleRow,scaleCol}
```

---

## 12. 复杂度与性能要点

| 阶段 | 规模 | 优化 |
|---|---|---|
| 顶层扫描 | `#views × 有效行 × 有效列 × 模型点数` | AVX2 8 列并行；组级早停；按视角包围盒收紧位置 |
| 顶层 NMS | 候选数 × 邻域链 | 扁平网格 + 精确像素桶，全整数比较 |
| 逐层细化 | 候选数 × 视角三元组数 × 25 位置 × 点数 | 种子 ±1 预建视角；best-first 只扩张必要的三元组；并行候选 |
| 最低层 LSQ | 候选数 × 3^dims × 点数 | 8-lane 批量打分；正交基直接求和，无需构造伪逆 |
| stage 2 | 候选数 × 轮廓点数 | 全分辨率局部边缘搜索；6 点以下/奇异直接返回 |

内存：

- 每层梯度平面 `(H+32)×(W+32)×4×2` 字节，`thread_local` 复用；
- 视角 `KPoint` 16B/点，按需构建；
- `scoreMap` 只有顶层一张 `rows×cols` float；
- 候选 NMS 网格按候选包围盒分配，不建全图哈希。

线程：

- `omp_set_dynamic(0)` 关闭动态线程调整，保证同输入结果可复现
  （[L100-L107](../../src/matching/shapeMatch.cpp#L100-L107)）；
- 顶层按行并行；细化按候选 `schedule(dynamic,4)`；
- 每线程候选 vector 合并后再全局排序。

---

## 13. 调试/研究开关

| 开关 | 默认 | 作用 |
|---|---|---|
| `SBM_DEBUG=1` | 关 | 打印层数、网格、候选数、每层细化统计、耗时 |
| `SBM_HALCON_QUOTA=0` | 开 | 回退到旧的 `pickByPosition` + 结果 NMS 路径 |
| `SBM_TOP_CAP=1` | 关 | 恢复顶层全局候选上限（小模型 800 / 大模型 128） |
| `SBM_TOP_NO_ANGDEDUP=1` | 关 | 顶层 NMS 只在同一角度索引时去重（A/B） |
| `SBM_REFINE_WIN=n` | 0（±4） | 细化列窗口对称 ±n；`46` 复现旧的 `[-4,+6]` |
| `SBM_BF_STRICT=0/1/2` | 2 | best-first 平手/无效项规则（0 旧行为，1 严格 `>`，2 默认） |
| `SBM_FINAL_MERGE=1` | 关 | 最终层空间桶合并 |
| `SBM_DUMP=<path>` | — | 导出最终位姿（row col angle_deg score scaleR scaleC） |
| `SBM_DUMP_CANDS=<prefix>` | — | 导出每层配额后的候选表 `<prefix>_L<l>.txt` |
| `SBM_LSQ_TRACE` | 关 | 打印高分候选的第一级 LSQ 增量 |
| `SBM_NO_REDUCE_SIMD` | 关 | 金字塔降采样走标量路径（建模/查找共用） |

`SBM_ICP_FAIL_ONLY` 只出现在 `Pose` 注释里，当前 find 路径没有读取。

---

## 14. 与 HALCON 的对应与已知差异

已对齐的关键语义：

- 逐层阈值 `MinScore·(0.9+0.1·Greediness)^l`；
- 顶层 3×3 局部极大 + 跨角度/尺度 ±1 去重；
- BCC40 的 ±1 种子 + 26 邻域 best-first 扩张，以及“只有 `best > s_l` 才
  继续向下细化”；
- 中间层 `NumMatches` 分数带 0.8/0.9 配额和“保持处理顺序”的增量插入；
- 第一级分数面 LSQ 只更新位姿、不重打分；
- 第二级 `least_squares` 的边缘搜索、亚像素修正、稳健剔除和 2/3/4/5 元
  正规方程；
- 结果 NMS 用最小外接旋转矩形交集 / min(面积)。

已知差异/限制：

1. `SubPixel` 的 `least_squares_high/very_high/_N` 在本 find 路径与
   `least_squares` 等效；`accuracy`、`max_deformation` 未参与第二阶段。
2. 第二级的固定角度/固定列等分支（`s2Mode=0`）未复刻，遇到时保留第一级结果。
3. 最终层空间桶合并默认关闭（`SBM_FINAL_MERGE=1` 仅用于 A/B）；默认只做
   L0 分数带配额，多实例重叠交给结果 NMS。
4. 顶层全局候选上限默认关闭（HALCON 没有），宽角度/大图时候选数可能很大，
   但避免了“少数目标吃光名额”。
5. 模型必须完整落在图像内（`border_shape_models=false`）；不支持部分出界位姿。
6. 视角偏移/参考点的取整是与 HALCON 像素中心约定配套的；单独修改
   `makeView` 的 floor 或 stage 2 的 `-0.5` 会破坏自检/合成真值。
7. 分数始终是金字塔最低层的离散分数；亚像素只改位姿，不改分数。
8. 不支持 deformation 参数（`max_deformation` 只解析，不进入 stage 2）。

更完整的逐项证据、回归基线和剩余差距见：

- [SHAPEMATCH_ALGORITHM.md](SHAPEMATCH_ALGORITHM.md)（create + find 总览）
- [HALCON_CANDIDATES_NMS.md](HALCON_CANDIDATES_NMS.md)（候选/配额/NMS）
- [HALCON_GAP_AND_SPEEDUP.md](HALCON_GAP_AND_SPEEDUP.md)（反编译与探针记录）
- [HALCON_VS_OURS.md](HALCON_VS_OURS.md)（逐阶段对照）

---

## 15. 代码地图

| 功能 | 位置 |
|---|---|
| `SubPixel` 解析 | [L138-L231](../../src/matching/shapeMatch.cpp#L138-L231) |
| 灰度化 | [L339-L364](../../src/matching/shapeMatch.cpp#L339-L364) |
| 2×2 金字塔 | [L438-L477](../../src/matching/shapeMatch.cpp#L438-L477) |
| padded Sobel | [L951-L1024](../../src/matching/shapeMatch.cpp#L951-L1024) |
| 网格取值/索引 | [L3579-L3597](../../src/matching/shapeMatch.cpp#L3579-L3597) |
| `Pose` 与排序 | [L4914-L4943](../../src/matching/shapeMatch.cpp#L4914-L4943) |
| `countCells` / `pickByPosition` | [L4949-L5108](../../src/matching/shapeMatch.cpp#L4949-L5108) |
| HALCON 逐层配额 | [L5115-L5146](../../src/matching/shapeMatch.cpp#L5115-L5146) |
| 最终桶合并（可选） | [L5152-L5206](../../src/matching/shapeMatch.cpp#L5152-L5206) |
| `KPoint` / `View` / `makeView` | [L5210-L5286](../../src/matching/shapeMatch.cpp#L5210-L5286) |
| `fitQuadraticND` | [L6345-L6429](../../src/matching/shapeMatch.cpp#L6345-L6429) |
| `parabPeak` | [L6242-L6249](../../src/matching/shapeMatch.cpp#L6242-L6249) |
| `modelRect` / `rectOverlapRatio` | [L6503-L6579](../../src/matching/shapeMatch.cpp#L6503-L6579) |
| `AxisGrid` / `SearchPyramid` | [L6603-L6624](../../src/matching/shapeMatch.cpp#L6603-L6624) |
| `buildSearchPyramid` | [L6626-L6742](../../src/matching/shapeMatch.cpp#L6626-L6742) |
| 查找主流程 | [L6744-L8221](../../src/matching/shapeMatch.cpp#L6744-L8221) |
| 范围求交/层数 | [L6766-L6803](../../src/matching/shapeMatch.cpp#L6766-L6803) |
| 每层网格/角度索引 | [L6820-L6953](../../src/matching/shapeMatch.cpp#L6820-L6953) |
| 视角缓存 | [L6987-L7062](../../src/matching/shapeMatch.cpp#L6987-L7062) |
| 顶层扫描/局部极大 | [L7072-L7221](../../src/matching/shapeMatch.cpp#L7072-L7221) |
| 顶层候选 NMS | [L7242-L7403](../../src/matching/shapeMatch.cpp#L7242-L7403) |
| `coarseOnly` 返回 | [L7417-L7439](../../src/matching/shapeMatch.cpp#L7417-L7439) |
| 逐层细化主循环 | [L7441-L7817](../../src/matching/shapeMatch.cpp#L7441-L7817) |
| 位置窗口打分 | [L7516-L7605](../../src/matching/shapeMatch.cpp#L7516-L7605) |
| 种子 + best-first | [L7629-L7685](../../src/matching/shapeMatch.cpp#L7629-L7685) |
| 最低层打分 + LSQ1 | [L7821-L8043](../../src/matching/shapeMatch.cpp#L7821-L8043) |
| 坐标升采样 | [L8060-L8071](../../src/matching/shapeMatch.cpp#L8060-L8071) |
| stage 2 模式/边界早停 | [L8073-L8129](../../src/matching/shapeMatch.cpp#L8073-L8129) |
| `s2FindEdge` / `s2Correction` | [L5622-L5727](../../src/matching/shapeMatch.cpp#L5622-L5727) |
| `stage2Refine` | [L5736-L5957](../../src/matching/shapeMatch.cpp#L5736-L5957) |
| 打分核 | [L5961-L6120](../../src/matching/shapeMatch.cpp#L5961-L6120) |
| 最终配额/NMS/输出 | [L8131-L8221](../../src/matching/shapeMatch.cpp#L8131-L8221) |
| 公开包装 | [L8225-L8273](../../src/matching/shapeMatch.cpp#L8225-L8273) |
