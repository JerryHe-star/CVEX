# HALCON 候选管理与结果 NMS：反编译 + 探针 + 本实现对照

> 日期：2026-11-08
> 范围：`find_shape_model` 的候选表、逐层候选、细化候选、结果级 NMS
> （MaxOverlap）与输出排序/截断。
> HALCON 版本：20.11 x64（`halcon.dll`，RVA 相对模块基址）。
> 证据等级：**【反编译】**伪代码/汇编、**【探针】**运行时 hook、**【A/B】**回归。

本文研究的是两个不同层面的 NMS：

- **建模侧 NMS**：梯度幅值图上的 4 方向局部极大（`IPB3SobelXYNMS`），
  已在 `HALCON_VS_OURS.md` §3.2 说明，本文不重复。
- **结果级 NMS**：对已找到的匹配实例做旋转矩形重叠抑制
  （`IPRemoveOverlappingMatches`，0x23B8080），即 `MaxOverlap` 的语义。

---

## 0. 结论速览

1. HALCON 的候选表**不是“每个搜索层各自全图扫描”**（2026-11-08 实测更正）：
   - **顶层** T（= 使用的层数 − 1）：SIMD 打分核对每个 (angle, scale, aniso)
     视图做全图打分，局部极大（同一视图内 append 点无 4 邻接，实测）中
     分数 ≥ s_T 的点经 `sub_182393F60` append 进共享 `HMatchInfoList`
     （136B/条）；
   - **细化级联** T→T−1→…→0：每个候选在 5×5 位置窗 + 角度/尺度 ±1 档上
     重打分，best 分数 > s_l 时把细化后的候选写入表（走
     `sub_182390660` 拷贝入口）；只有存活候选继续往下一层。
   因此 append 计数逐层递减（cap：L4 339 → L3 4 → L2 1 → L1 1 → L0 1；
   rings：L3 3809 → L2 3265 → L1 12 → L0 12）。
2. **逐层阈值已闭环**：`s_l = MinScore · (0.9 + 0.1·Greediness)^l`，
   `l` 为 0-based 金字塔层号。探针直接抓到细化调用的阈值
   0.2910897 (=0.3·0.99³)、0.29403 (=0.3·0.99²)、0.297 (=0.3·0.99¹)、
   0.3 (=0.3·0.99⁰)；顶层 append 的最小分数与 s_T 相差 < 1e-4。
3. 逐候选细化会构造角度/尺度/各向异性 ±1 档的组合（≤27 个 48B 视图；
   旧文中“100 视图”是单次细化的数组上限，不是每个候选都跑满 100）。
   最终再对存活候选调用 `IPFitShapeModelLeastSquares` 做位姿 LSQ。
4. 结果 NMS 是**条件执行**的：多模型/多角度段/不同层号等条件满足才调用
   `IPRemoveOverlappingMatches`；单模型单段且候选同层的简单搜索在我们的
   探针中一次都没调用。`MaxOverlap` 在这些路径上主要由候选生成/细化的
   局部极大与阈值承担。
5. 本实现的候选管理是另一套策略：顶层 ScoreMap → 3×3 局部极大 →
   跨角度/尺度贪心去重 → 按位置轮转配额 → 逐层细化 → 贪心结果 NMS。
   语义接近；已确认的硬差异是**逐层阈值公式**（旧实现把 Greediness 写成
   MinScore，且下限钳到 0.30）与**缺少逐层分数淘汰**。

---

## 1. 证据与定位

| 功能 | 函数 / RVA | 反编译位置 |
|---|---|---|
| 主匹配 + 候选整理 + 细化编排 | `IPMatchShapeSimilarity` / 0x23B0F60 | `IPMatchShape.c:12700+` |
| 结果 NMS | `IPRemoveOverlappingMatches` / 0x23B8080 | `IPMatchShape.c:15492-16316` |
| 候选表创建/追加/排序/释放 | `HMatchInfoList.c` 系列 | 0x2390360/0x2390460/0x23904C0/0x2393F60/0x2398240 |
| 细化候选线程驱动 | `IPMatchShapeRefineGroups` / 0x23BB1A0 | `IPMatchShape.c:17588-18365` |
| 批量细化（写表 0x2393F60） | `IPMatchShapeRefineCandidates` / 0x23BE640 | `IPMatchShape.c:19725+` |
| 单候选细化（阈值 a6 = s_l） | `sub_1823BCC40` / 0x23BCC40 | `IPMatchShape.c:18589-19725` |
| 候选拷贝入口 | `sub_182390660` / 0x2390660 | `HMatchInfoList.c:147+` |
| 位姿 LSQ | `IPFitShapeModelLeastSquares` / 0x23D92C0 | — |
| 输出多键排序 | `sub_1823A1640` / 0x23A1640 | `IPMatchShape.c:416-462` |
| 候选表多键排序 | `sub_182397600` / 0x2397600 | `HMatchInfoList.c:6258+` |
| 运行时探针 | `candidate_nms_probe.cpp` | `rea/_work/noise_probe/` |

---

## 2. 候选记录与候选表

### 2.1 `HMatchInfo`：136 字节

由追加函数 `sub_182393F60`（0x2393F60）的写入序列确认：

```c
typedef struct HMatchInfo {      // 136 bytes
    uint16_t level;              // +0    金字塔层
    int32_t  field4;             // +4    初始 -1（状态/已细化标记）
    int32_t  field8;             // +8    kernel 传入的扫描/视图 int
    double   row;                // +16
    double   col;                // +24
    double   angle;              // +32
    double   scale;              // +40   行向尺度
    double   aniso;              // +48   列向尺度
    double   score;              // +56
    double   field64;            // +64   初始 -1.0（多键排序第一键）
    int32_t  field72;            // +72   kernel 传 0
    int32_t  modelIndex;         // +76
    float    rect[5];            // +80   中心 r/c、phi、半长、半宽
    float    aabb[4];            // +100  初值 FLT_MAX；rmin,cmin,rmax,cmax
    void    *hashPrev;           // +120  空间哈希前驱
    void    *hashNext;           // +128  空间哈希后继
} HMatchInfo;
```

**证据**：`sub_182393F60` 的写偏移；`sub_182397600` 比较器（+0 层号、
+56 score、+16 row、+24 col、+32 angle）；NMS 的 AABB 缓存使用
+100..+112。

### 2.2 `HMatchInfoList`

```c
typedef struct HMatchInfoList {
    HMatchInfo *data;       // +0   136B 连续数组
    void      **index;      // +8   指针数组
    void       *aux;        // +16  24B 辅助块（起始/当前/结束指针）
    int         field24;    // +24  初始 1
    int         count;      // +28
    int         capacity;   // +32
    ...
} HMatchInfoList;
```

- 主匹配表的初始容量是 **5000**（`IPMatchShape.c:13157`）。
- 追加时 `count >= capacity`：容量 `<5000` 时 `+5000`，否则翻倍
  （`sub_182393F60`，`HMatchInfoList.c`）。
- `sub_182398240` 建立 index 指针数组（8B/条）和 24B 辅助块；
  `sub_182390540` 释放。

### 2.3 空间哈希

`sub_182390360` 初始化网格，`sub_182390460` 插入：

```
bucket = floor(col / cellW) + nx * floor(row / cellH)
```

- 网格头：`+0` 桶数组、`+8` nx、`+12` ny、`+16/+24` 单元尺寸。
- 单元尺寸取**当前层所有模型包围盒宽/高的最大值**
  （`IPMatchShape.c:13226-13255`），保证一个模型实例至少覆盖一个单元。
- 桶内是双向链：记录 `+120` 前驱、`+128` 后继；新记录插在桶头。
- 用途：在候选去重/邻域查询/NMS 时只访问相邻桶，避免全表 O(n²)。

---

## 3. 候选生命周期

### 3.1 生成：SIMD 打分核直接 append

调用链（已确证）：

```
IPMatchShapeSimilarity (0x23B0F60)
  └─ IPMatchShapeRunPipeline (0x23B9900)        线程池
       └─ IPMatchShapeThreadBody (0x23A48A0)
            ├─ IPMatchShapeScoreCore (0x23A4F60) / 点变换核
            └─ IPMatchShapeRLKernelDispatch (0x23FFD80)
                 └─ SSE/AVX RL 核（0x2400560 / 0x24022240 / ...）
                      └─ sub_182393F60(...)  ← 追加 136B 候选
```

RL 核的追加点（如 0x2400560 内 `IPMatchShape.c:53260`）对结果 RL 的
每个游程逐列：

```c
for each run (row, cb..ce):
    for col = cb..ce:
        sub_182393F60(list, level, row, col, angle, scale, aniso, score,
                      rect[5], modelIndex, ...);
```

- `score` = 全局 float 分数图的值乘以系数；该分数图已经过阈值/局部极大
  筛选（结果 RL 只包含通过阈值的点）。
- 同一层、同一视图的所有通过点都会成为候选，**没有在 append 处做
  每层数量上限**；上限来自结果 RL 的稀疏性和阈值。
- RL 核还会按行抽样：`k` 取 2 的幂，使扫描行数约 600
  （`v145 = 600 / (levelIndex * const)`，`IPMatchShape.c:53185-53198`）。
  这影响候选密度，但不改变打分公式。

### 3.2 逐层候选分布：细化级联，不是逐层独立扫描

**2026-11-08 探针更正**：旧文（本文件上一版）根据 append 计数推断
“SIMD 核在每个搜索层独立生成候选”，这是错误的。新增两个钩子后可以
看到完整轨迹：

- `0x23BCC40`（单候选细化，BCC40）：参数 6 = 本目标层的分数阈值；
- `0x2390660`（`sub_182390660`，候选拷贝入口）：细化结果写入候选表的
  第二个入口；旧探针只钩了 `0x2393F60`，所以漏掉了 L2 以下的细化候选。

**cap_s090（create_scaled 0.8–1.2，minScore 0.3，NumMatches 1，5 层）**
的完整计数：

```
append(0x2393F60):  L4=339, L3=4（L3 的 4 条来自 0x23BE007）
copy  (0x2390660):  L3=4, L2=1, L1=1, L0=1（0x23BBEB5）
refine(0x23BCC40):  339 次 thr=0.2910897 (=0.3·0.99³)
                    1 次  thr=0.2940300 (=0.3·0.99²)
                    1 次  thr=0.2970000 (=0.3·0.99¹)
                    1 次  thr=0.3000000 (=0.3·0.99⁰)
```

> L3=4 在两个入口都出现：BE640 先把细化结果写入临时表，BB1A0 随后
> 通过 0x2390660 把存活记录拷入主表；同一批记录经过两个入口各计一次。
> 统计逐层候选数时应取 `max(append, copy)`，不能相加。

候选轨迹（copy 记录，坐标为各层局部坐标）：

| 层 | row | col | angle | scale | score |
|---:|---:|---:|---:|---:|---:|
| 3 | 63 | 77 | 0 | 0.9333 | 0.6253（重复 3 条） |
| 2 | 125 | 154 | 0 | — | 0.6085 |
| 1 | 252 | 308 | 0 | — | 0.5217 |
| 0 | 503.401 | 617.112 | 0 | — | 0.9213 |

最终 HALCON 输出 `(503.456, 617.049, score 0.9213)`，即 L0 记录经 LSQ
后的结果。**L3 候选是从 L4 候选细化出来的**（来源见下），不是 L3
独立全图扫描的产物。

**NumLevels 扫描**（cap_s090 scaled，只改 find 的 NumLevels）：

| NumLevels | 顶层 append | 细化 append/copy | 最终结果 |
|---:|---|---|---|
| 1 | L0=32 | — | 503.456,617.049 |
| 2 | L1=11 | L0=10 | 同上 |
| 3 | L2=4 | L1=4 | 同上 |
| 4 | L3=14 | L2=4 | 同上 |
| 5 | L4=339 | L3=4 → L2=1 → L1=1 → L0=1 | 同上 |

规律：搜索顶层 = NumLevels−1；细化从顶层下一层开始，逐层到 L0；
每层只对“存活”的候选继续细化。

**逐层阈值（实测闭环）**：

```
s_l = MinScore · (0.9 + 0.1·Greediness)^l        // l = 0-based 层号
```

- 顶层 append 由每模型 `NumLevels-1` 计算（作业记录 +112，
  `sub_1823BF480(x,y,a19-1)`）；全层搜索时等于 `s_top`。
- 细化目标层 l 用 `s_l` 直接比较细化后的 best 分数
  （BCC40 的 `if (best <= a6) 不写入`）。
- 三个模型的顶层 append 最小分数与公式对照（误差 < 1e-4）：

| 模型 | 层数 | 公式 s_top | 实测最小 append 分数 |
|---|---:|---:|---:|
| rings (model1) | 4 | 0.3·0.99³ = 0.291090 | 0.291092 |
| cap scaled | 5 | 0.3·0.99⁴ = 0.288179 | 0.288250 |
| cap plain | 6 | 0.3·0.99⁵ = 0.285297 | 0.285324 |

**cap_s090 的失败点更正**：

- HALCON 的 L4 候选 `(30,38,angle=0,scale=0.8,score=0.4916)` 细化后得到
  L3 `(63,77,angle=0,scale=0.9333,score=0.6253)`；位置映射为
  `2×(30,38)=(60,76)`，落在 5×5 窗 `±2` 的边缘/角上（+3,+1 的偏移），
  说明窗口中心/坐标映射还带 1px 级偏移（⚠️ 见 §8）。
- 我们的同视图候选是 `(32,40,angle=0,scale=0.8,score=0.477)`；映射到
  L3 的窗覆盖 `col 78..82`，而真峰在 `col=77`，差 1 列，于是
  `refine L3 -> 0`。
- 更根本的是**分数面不同**：同一 L4 视图（angle=0, scale=0.8）下，
  HALCON 的局部极大是 `(30,38) 0.4916、 (32,42) 0.4197、
  (48,13) 0.3088、 (50,34/39/42)`；我们是
  `(32,25) 0.3473、 (32,34) 0.3556、 (32,38) 0.3574、 (32,40) 0.4767`。
  两边网格完全相同（nA=54/step=0.116355、nS=2/step=0.4），
  差异来自模型点集/打分归一化，而不是候选管理。
  因此 cap_s090 不是“逐层独立候选”能修好的问题。

**rings（360°，minScore 0.3，NumMatches 10，4 层）**：

```
append: L3=3809（顶层）→ L2=3265
copy:   L2=3265 → L1=12 → L0=12
refine: 3809 次 thr=0.3·0.99²（L3→L2）
        12 次  thr=0.3·0.99¹（L2→L1）
        12 次  thr=0.3·0.99⁰（L1→L0）
```

3809→3265→12→12 说明：细化候选按层**先写表、再按分数筛掉**；
同一目标位置会被大量粗层候选重复命中（L2 的 3265 条里只有 880 个
不同的 (row,col,angle,scale)），之后才在下一层收敛到 12 条。

**brake bike 01（360°，minScore 0.3，NumMatches 3，scaled 0.3–0.5，
3 层）——最极端的层间收敛**：

```
append: L2=79902（顶层，s=0.3·0.99²=0.29403）
        L1=35339
        L0=58
copy:   L1=35339, L0=58
refine: 79902 次 thr=0.3·0.99¹（L2→L1）
        58 次    thr=0.3·0.99⁰（L1→L0）
```

顶层 8 万条候选里，35,339 条过 L1 阈值；但进入 L0 细化的只有 **58 条**。
说明层间还有一个**强去重/选择**步骤（空间哈希 + 下一层收敛），
不是单纯的逐层阈值。该模板是刹车盘中央轮毂的局部弧边，整盘上存在
大量近简并的弧对齐位置，因此候选极多、最终排序对分数面极敏感。

### 3.3 细化调用结构

`IPMatchShapeSimilarity` 的层循环（`IPMatchShape.c:13700-14200`）：

1. 候选表按层号分组；从顶层开始，逐层处理。
2. 组内候选逐条进入 `IPMatchShapeRefineCandidates`（0x23BE640）或
   `IPMatchShapeRefineGroups`（0x23BB1A0）→ `0x23BC6E0` → `0x23BCC40`；
   BCC40 对每个候选：
   - 位置：上一层候选坐标 ×2 的 5×5 窗口（`±2`，坐标映射见 §8）；
   - 角度/尺度/各向异性：各 ±1 档（模型该层的网格步长）；
   - 用细化打分分发器 `sub_182415BA0`（21 个 SIMD 实现）重打分；
   - best score > s_l 时把新候选写入表（`0x2390660` 或 `0x2393F60`），
     否则丢弃该候选。
3. 下一层只处理上一层的存活候选；全部层完成后对最低层存活候选调用
   `IPFitShapeModelLeastSquares`（0x23D92C0），再做结果 NMS/排序/截断。

> 旧文“每候选最多 100 个 48B 视图”指的是一次细化调用的视图数组上限
> （`HXAllocLocal(4800)`=100×48B），不是每个候选都跑满 100 个。
> 实测细化组合是角度/尺度 ±1 档（≤27）。

---

## 4. 结果级 NMS（MaxOverlap）

### 4.1 入口与参数

```c
IPRemoveOverlappingMatches(
    hproc, HMatchInfoList *list, double *maxOverlapPerModel,
    int numModels, int *levelOfModel, int numGroups, char crossModelFlag)
```

证据：3 个直接调用点
`IPMatchShape.c:14375 / 15017 / 15386`；`a7=0` 为组内、`1` 为跨模型。

### 4.2 算法

1. 只保留 `level == levelOfModel[model]` 的记录。
2. 若记录 AABB（+100..+112）仍是 `FLT_MAX`，用 `rect[5]` 四角计算并缓存
   `rmin/cmin/rmax/cmax`。
3. 每个模型组按 score 降序排序（`HQSort` + 升序比较器，从尾部反向读）。
4. 贪心：
   ```
   for i in 高分到低分:
       if suppressed[i]: continue
       for j in i 之后:
           if AABB 两轴都相交 (跨层时乘 2^(层差)):
               ratio = HRectangleOverlap(rect_i, rect_j)
               if ratio > MaxOverlap[model]:
                   suppressed[低分者] = 1
   ```
5. 压缩结果表，更新 count。

实现细节见 `rea/_work/halcon_decomp/final/source/hlib/matching/MatchResultNMS.analysis.md`。

### 4.3 调用条件（2026-11-08 修正）

`sub_1823B8080` 不是每次 find 都执行：

| 调用点 | 进入条件 |
|---|---|
| 14375 | `!v744` 且循环里 `v337=1`（有候选的层号 != 目标层，或模型标志触发） |
| 15017 | `v746`（`a37 > 1` 的分支） |
| 15386 | `a35 > 1`（多模型）且前两条候选层号不同，且 `MaxOverlap[0] < 1` |

参数映射（由 `IPFindShapeModel` 的调用点核对）：

- `a35` = 本次 find 的模型数。普通 `find_shape_model` 单模型调用传 **1**，
  因此在 15386 处直接跳过最终跨模型 NMS。
- `a37` = `IPFindShapeModel` 的第 25 参；普通 find 调用传 **1**，
  所以 `v746 = a37 > 1` 为假，15017 也不进入。
- `a38` = MaxOverlap 数组；`a39` = IPFindShapeModel 的第 27 参
  （普通 find 传 1）。

因此在**单模型、候选同层**的普通搜索中，三个结果 NMS 调用点都可能
不进入；`MaxOverlap` 的效果由候选局部极大/细化阈值承担。
运行时探针在 cap/rings 的单模型搜索中确实捕获到 **0 次** NMS 调用
（append 正常计数）。多模型用例未触发是因为候选层号相同；要进入
15386 需要多模型且候选跨层。入口级 hook 仍是最终确认手段。

### 4.4 输出排序与截断

- `HQSort(list, count, 136, sub_1823A15D0)`：按 score 排序；
- `count = min(NumMatches, count)`；
- `HQSort(list, count, 136, sub_1823A1640)`：多键（+64、score、row、col、
  angle）稳定排序后输出。

> `HRectangleOverlap` 是 0x24AFDC0 的 CPU 分派包装，实际实现有 AVX/SSE
> 两份；重叠比定义（交集/较小面积 vs IoU）尚未用运行时输入闭环。

---

## 5. 本实现的候选管理

### 5.1 数据结构

- [Pose](shapeMatch.cpp#L3584-L3613)：row/col/angle/score/角度网格索引/
  行尺度/列尺度/尺度网格索引/lsqTrust。
- 排序：score 降序 → row → col → 角度索引 → scaleR → scaleC。

### 5.2 候选生成

- 顶层（最粗搜索层）一次性生成所有 `(angle, scaleR, scaleC)` 视图；
- 每个视图逐行算 ScoreMap，然后 3×3 局部极大 + 阈值
  （[shapeMatch.cpp:5028-5155](shapeMatch.cpp#L5028-L5155)）；
- 顶层阈值 = `MinScore·(0.9+0.1·Greediness)^(NumLevels−1)`
  （[shapeMatch.cpp:5036-5038](shapeMatch.cpp#L5036-L5038)）；
- 候选数在源头没有硬上限（ScoreMap 局部极大数决定）。

### 5.3 跨角度/尺度去重与配额

- 先按 score 排序，用 0.5px 网格 + 邻域检查去掉“同位置、同角度、
  同尺度”的重复（[shapeMatch.cpp:5176-5236](shapeMatch.cpp#L5176-L5236)）；
- 再用 `countCells` 统计不同位置数，计算 `effCap`
  （`max(64, posN*12) * min(3, scaleCombos)`，并受 candCap 限制）；
- `pickByPosition` 按“位置轮转”发名额，保证多目标不被少数目标吃光
  （[shapeMatch.cpp:3636-3683](shapeMatch.cpp#L3636-L3683)）；
- 细化阶段同样有 `refineCap = max(16, posN*6)*min(3, scaleCombos)`
  （[shapeMatch.cpp:5436-5440](shapeMatch.cpp#L5436-L5440)）。

### 5.4 细化

- 每个候选向下一层映射（`row*2/col*2` 的 5×5 窗），角度 ±1 档、
  尺度 ±1 档（组合 27 个），用 `scoreRow8` 重打分；
- 目标层阈值 = `MinScore·(0.9+0.1·Greediness)^l`
  （[shapeMatch.cpp:5290-5291](shapeMatch.cpp#L5290-L5291)），
  best ≤ s_l 的候选不再向下传递
  （[shapeMatch.cpp:5400](shapeMatch.cpp#L5400)）；
- 最低层做二次曲面 LSQ；**LSQ 位姿 + 该层离散候选分数**（2026-11-08 起，
  HALCON 的 +56 分数不随 LSQ 改变）；
- 没有 HALCON 的候选表/空间哈希，也没有“下一层收敛”的显式去重。

### 5.5 结果 NMS

[shapeMatch.cpp:5709-5742](shapeMatch.cpp#L5709-L5742)：

- 按 score 降序贪心；
- 对已接受结果两两比较：先 AABB 预筛，再用凸多边形裁剪算
  `交集面积 / 较小面积`（[rectOverlapRatio](shapeMatch.cpp#L4671-L4699)）；
- 超过 `maxOverlap` 丢弃；
- 一轮完成，没有 HALCON 的“组内 + 跨模型”两轮，也没有跨层缩放。

---

## 6. 差异对照

| 维度 | HALCON | 本实现 | 影响 / 风险 |
|---|---|---|---|
| 候选来源 | 顶层全图扫描 + 逐层细化级联；两层都用分数阈值筛 | 顶层 ScoreMap 局部极大 + 逐层细化（保留全部近似解） | 已对齐：逐层阈值改为 `MinScore·(0.9+0.1·G)^l` 并按层淘汰 |
| 顶层阈值 | `MinScore·(0.9+0.1·G)^(NumLevels_model−1)` | 同左（2026-11-08 起） | 原先用 MinScore 当 G 且钳到 0.30，是主要语义差异 |
| 逐层阈值 | 细化到层 l 用 `MinScore·(0.9+0.1·G)^l`，best 不达标即淘汰 | 同左（2026-11-08 起） | 原先不淘汰，候选数在高分噪声下膨胀 |
| 候选容量 | 5000 起，+5000/翻倍；无每层硬上限 | 无硬上限，但用 floorCand/posN 配额截断 | 配额仍是经验值；A/B 见 §7 |
| 去重 | 空间哈希（单元=模型 bbox，双向链）+ 下一层收敛 | 0.5px 网格 + 位置轮转 | 语义相近，HALCON 的单元更大、按 bbox |
| 细化组合 | 位置 5×5 + 角度/尺度/各向异性 ±1 档（≤27） | 同左 | 基本一致；窗口中心 ±1px 偏移未闭环（§8） |
| 位姿 LSQ | 存活候选做 LU 分解/回代；分数不变 | 二次曲面 LSQ；LSQ 位姿 + 离散分数 | 一致（2026-11-08） |
| 结果 NMS | 条件执行、组内+跨模型两轮、AABB 预筛、旋转矩形 | 每 find 都执行、一轮、AABB+凸多边形 | 单模型路径我们更严格；多模型路径可能不同 |
| 输出排序 | score 排序→NumMatches 截断→多键稳定排序 | score 排序→贪心 NMS→NumMatches | 输出稳定性接近 |

---

## 7. 已完成与后续工作

### 已完成（2026-11-08）

1. **逐层阈值对齐**：`shapeMatch.cpp` 顶层阈值改为
   `MinScore·(0.9+0.1·Greediness)^(NumLevels−1)`，细化目标层用
   `MinScore·(0.9+0.1·Greediness)^l`，并淘汰 best ≤ s_l 的候选。
   四关：selftest PASS；ground truth 5/5；221 recall 64.71%、
   matched 352、accurate 198、mean pos 1.19px 不变，
   precision 53.17→52.85%；find 7046ms（重复 8308ms，环境噪声，
   基准 7210ms）；逐案 33 reg / 45 imp（1105 bigModel1 matched+15、
   bigModel2 matched+30）。默认保留该语义。
2. **候选计数**：`SBM_DEBUG` 输出顶层 `coarse raw/after NMS`、每层
   `refine Lx -> n`、`[dbg] cand cap ...`，可与本文件 §3.2 对照。
3. **NMS 分支**：`a35/a37` 映射已确认，普通单模型 find 三处调用点
   都可能不进入；探针 0 次调用。
4. **候选配额 A/B**：`floorCand` 128→5000 得 recall 65.44%、
   accurate 200、find 10607ms（+47%），cap_s090 不变；
   默认保持 128/800（见 §7 旧记录，未随本轮改变）。
5. **LSQ 分数语义对齐**：HALCON 的 LSQ 只更新位姿、不改记录 +56；
   实现改为“LSQ 位姿 + 该层离散候选分数”，删除连续重打分。
   221：accurate 198→200、mean dscore 0.0203→0.0032、
   brake bike matched 4→6；matched 352→350、mean pos 1.19→1.22px。

### P1（未做）

6. **结果 NMS 语义对齐**：把 `rectOverlapRatio` 与
   `HRectangleOverlap` 用合成矩形做 oracle 对比（交集/较小面积 vs IoU）。
7. **粒度更细的候选去重**：HALCON 用空间哈希 + 下一层收敛
   （rings 3265→12、brake 35,339→58）；我们的 `pickByPosition`
   配额仍是经验值。可先复刻空间哈希的单元/邻居规则，再做对照。
8. **视图构造/坐标约定（当前主要缺口）**：brake bike 是近简并模板，
   同姿势的分数差 0.01–0.05 且随角度变号。默认路径**不预生成视图**
   （`byte_183CAD600=0`，create 只生成 9 个基准视图、LSQ 校正为 0），
   搜索按需构造；查找侧取整已反编译为 `cvtps_epi32(rotated−0.5)`
   （两轴 floor，`IPMatchShape.c:5437/5725`）。我们当前行列取整不一致
   （行 round、列 floor）且模型点帧差 δ_l=1−0.5/2^l；δ_l+两轴 floor 的
   A/B 因 selftest 角度项失败未采用。下一步闭环这个组合。

### P2（暂缓）

9. **原“逐层独立候选生成”已撤销**：§3.2 证明 HALCON 不是逐层独立
   扫描；cap_s090 的差异来自 L4 分数面（模型点集/归一化），
   不是候选来源层。只有在模型/打分面对齐后再评估该用例。

---

## 8. 未决项

1. `HRectangleOverlap` 的精确重叠定义尚未用运行时输入闭环；
2. NMS 三个调用点的 `v744/v746/a37/a35` 语义只到“条件分支”级；
3. 细化窗口的坐标映射存在 ±1px 偏移：
   rings L3→L2 的细化位置与 `2×round(源/2)` 距离 0 占 92%（2991/3265），
   距离 1 占 8%；cap L4 (30,38)→L3 (63,77) 需要 (3,1) 的偏移。
   5×5 窗的中心是 `2r` 还是 `2r+1`、或先做 LSQ 再映射，尚未闭环；
4. 候选表空间哈希在“下一层收敛”中的精确去重规则未闭环：
   rings 3265 条 L2 → 12 条进入 L1；brake bike 01 35,339 条 L1 →
   58 条进入 L0。这是当前与 HALCON 差距最大的一处候选管理语义；
5. cap_s090 与 brake bike 的分数面差异来自**视图构造/坐标约定**：
   默认路径不预生成视图（`byte_183CAD600=0`），搜索按需旋转；查找侧
   取整已反编译为两轴 `cvtps_epi32(rotated−0.5)`（floor）。我们当前
   行 round/列 floor，且模型点帧差 δ_l=1−0.5/2^l；完整帧对齐 A/B 因
   selftest 角度项失败未采用。同姿势分数差 0.01–0.05 仍随角度变号
   （bike06：HALCON H1 0.7181 vs 我们 0.6708；HALCON 的我们位姿
   0.6759 vs 我们 0.707–0.720）。注入 HALCON 点表只 +0.013、位姿不变。
   已在 `HALCON_VS_OURS.md` §4.3/§7 记录；
6. LSQ 的输出分数语义已闭环：HALCON 记录 +56 不随 LSQ 改变，输出分数
   就是最细层离散候选分数（cap_s090 `0.921259` 与 golden 完全相等）。

---

## 9. NumMatches 逐层配额与最终层空间合并（2026-11-08 闭环）

### 9.1 现象：结果数量强依赖 NumMatches

同一模型/图像/参数（test_scaled model1 vs rings_and_nuts，MinScore=0.3、
Greediness=0.9、4 层、最小对比度 0）：

| NumMatches | HALCON 返回 | L2→L1 细化调用 | L1→L0 细化调用 |
|---|---|---|---|
| 1–5 | 1 | 6 | 6 |
| 10 | 4 | 22 | 18 |
| 20 | 14 | 121 | 56 |
| 50 | 15 | 177 | 84 |
| 100 | 21 | 218 | 139 |
| 200 | 26 | 304 | 187 |
| 0（全部） | 27 | 314 | 190 |

n=10 与 n=100 的**顶层扫描和 L3→L2 结果完全相同**（append 982、copy 748），
差异从 L2→L1 开始。HALCON 文档对此有明确说明：

> "When tracking the matches through the image pyramid, on each level, some
> less promising matches are rejected based on NumMatches. Thus, it is possible
> that some matches are rejected that would have had a higher score on the
> lowest pyramid level."
> —— `doc/html/reference/operators/find_shape_model.html`

### 9.2 逐层配额（反编译 `sub_1823906A0`，RVA 0x23906A0）

候选表 `HMatchInfoList` 保持按 **(level, score 降序)** 排序（copy 入口先用
二分查找定位插入位置）。每次插入一条细化候选后：

1. 若该层块（level==a3）的记录数 > NumMatches（a13），取块内第
   NumMatches 名的分数，乘以系数 `sub_1823A1580`：
   `level > 1 ? 0.8 : 0.9`，得到 cutoff；
2. 从第 NumMatches 名之后找第一条分数 < cutoff 的记录，截断该位置之后的
   所有记录（块内降序，等价于只保留分数 ≥ cutoff 的记录）；
3. 完全相同位姿的记录（5 个位姿字段与分数差均 < 2^-23 = `qword_18377C1B0`）
   直接跳过，不插入。

配额数组 `v750[model]` 的运行时值就是 NumMatches（钩子
`IPMatchShapeSimilarity` 的 a36）：n=10/100 分别读到 `[10]`/`[100]`；
细化函数 a7 在各层也恒为 10。

### 9.3 数值验证

把 copy 钩子抓到的全部 L2/L1 候选按合并顺序喂给上述规则（有序插入 +
精确位姿去重 + 配额截断）：

| 层 | 系数 | n=10 模拟/实测 | n=100 模拟/实测 |
|---|---|---|---|
| L2 | 0.8 | **22 / 22** | **218 / 218** |
| L1 | 0.9 | **18 / 18** | **139 / 139** |

三层全部精确一致，规则闭环。

### 9.4 最终层（level 0）的空间合并

中间层的块可以有多条同位置/不同角度的记录（L2 块 22 条聚成 A/B 两个
位置簇）；到 L0 阶段，记录同时被链入**空间哈希**：

- 桶单元：`cellH/cellW` = 模型在该层的包围盒 `(row2-row1+1,
  col2-col1+1)`。运行时观测 model1 的逐层单元为 L0=63、L1=33、L2=17，
  model2 的 L2=27；列表结构里的实际除数（+0x38/+0x40）在 4 层模型上是
  **17**（首次建哈希时的层），3 层模型上按层切换（33/63）。
- 合并规则：新记录落入某桶时，检查该桶及邻域；同桶邻域已有记录则
  **保留分数更高者**（trace 中 B 簇 0.3887 被 0.4232 替换，其余低分
  候选不再增长）。**桶索引只是哈希搜索范围，判同还需要位置距离判据**：
  |Δrow| ≤ cellH 且 |Δcol| ≤ cellW（2026-11-09 由 test/1109 剃刀用例补上，
  见 §9.6 第 6 条；只按 3×3 桶邻接会把间距 48px 的相邻目标误合并）。
- 效果：model1 n=10：17 条 L0 候选 → **4 条**（正好是 golden 的 4 条，
  位置簇 A/B/C/D 各留最高分）；n=100：91 条 → 21 条（用 cell=17 + 3×3
  邻域贪心模拟得 20，边界差 1 条）；model2：16 条 → 2 条（cell=27，
  与 golden 2 条一致）。

### 9.5 rings_and_nuts 的完整解释

n=10：顶层 982 → 配额后 L2 22 → L1 18 → L0 17 → 空间合并 4 = golden；
n=100：982 → 218 → 139 → 91 → 21 = golden；n=0：无配额 → L0 190 → 27。
我们此前的 10 条输出里，8 条 extra 全部出现在 HALCON 的 n=100 结果中
（位置差 1–3px、角度差 2–4°、分数差 0.01–0.03），打分面一致，差异只在
搜索预算。

### 9.6 对实现的含义

1. 细化级联每层都要按 NumMatches 做分数带配额（0.8/0.9），不能只在
   最终截断 NumMatches；n 越小，候选被剪得越狠（n=1 时每层只剩 1 条
   附近的带）。
2. 最终层用空间桶邻域合并（保最高分），而不是最终做矩形 NMS；
   单模型路径 HALCON 根本不调用 `IPRemoveOverlappingMatches`（探针
   0 次）。
3. `NumMatches=0` 关闭**整个候选管理**（HALCON `if (a13 > 0)` 守卫），
   返回全部过阈值候选——**包括最终桶合并也要跳过**。
   实测（2026-11-08，Dst10/Src10，HALCON 原始参数
   `create_shape_model('auto',-3.14,6.28,...)` +
   `find_shape_model(...,0.5,0,0.5,'least_squares',0,0.9,...)`）：
   n=0 时 HALCON 161 条，我们此前桶合并后 159；把桶合并也挂到
   `numMatches>0` 后两边都是 161。n=200 全圆两边都是 154。
   （另：n=200 + 窄角度窗 -30..+30（extent 60） 仍有 148 vs 152 的差，见 §9.6 末尾。）
4. 本实现 2026-11-08 起默认启用（`SBM_HALCON_QUOTA=0` 回退）：
   `applyHalconLevelQuota` + `halconFinalBucketMerge`（shapeMatch.cpp）。
   221 A/B：extra 316→194、precision 52.55%→64.21%、matched 350→348、
   accurate 200→201、0 error；1105（n=200）两项均改善。rings model1
   仍差（10→1，golden 4）：我们的顶层候选在对称位置有 12 个不同 L2
   角度（HALCON 6 个），分数带把弱簇剪掉——待顶层候选角度收敛对齐。
5. 未闭环（2026-11-08 记录）：**窄角度窗 + NumMatches=200** 时
   Dst10/Src10（-30..60°）我们 148、HALCON 152；同一请求改成全圆
   (-3.14..6.28) 两边都是 154，n=0 两边都是 161。逐阶段 dump 显示
   5 条缺失都有顶层候选：4 条在 L1 被配额带剪掉（带底 = 第 200 名
   0.939×0.9 = 0.846，这 4 条 L1 分数刚好在带外），1 条被最终
   3×3 桶合并吃掉（cell=22.45px、与 43px 外的邻居落进相邻桶）。
   HALCON 的 152 里保留了 42.25px 间距的成对环，说明它的合并/带宽
   判据与我们的近似实现仍有差异；需要重新抓该场景的 HALCON 候选流
   才能继续对齐（不能靠调参数猜）。
6. 最终层合并的位置判据（2026-11-09，test/1109 剃刀）：
   `razors_model2.png`（21×49）→ `razors2.png`（480×640），MinScore 0.9、
   全圆：HALCON n=0/50/200 都是 **24** 条；我们（只按 3×3 桶邻接）n>0
   只有 **14** 条，n=0 为 24。原因：合并单元 = top-1 层包围盒
   18.65×36.44，物体列间距 48px，相邻桶被当成同一目标。
   加上 |Δrow|≤cellH ∧ |Δcol|≤cellW 后 n=0/50/200 全部 **24 = HALCON**；
   221 全量 unchanged matched 349、accurate 202→203、extra 174→173、
   precision 66.73→66.86%，0 error。代价：Src10 全圆 n=200 154→157
   （HALCON 154；多出的 3 条是位置 >1 个单元外的孤立候选）。
   附带的两个问题已闭环（2026-11-09 第二十九轮）：
   - 角度抖动 ±3.5° 的根因是 auto AngleStep/第 0 层角度网格（HALCON 的
     `create_shape_model(-3.14,6.28)` 归一成 `start=-π,extent=2π,step=2π/70`，
     网格含 0°/±180°；旧实现网格落成 -182.5°+k×5.29°）。复刻
     `DiscretizeRange` 的对齐/近整圈提升 + R² 改用区域像素后，与 HALCON
     配对 24/24 的 |Δangle| mean 2.40→0.62°、max 5.57→2.85°，
     n=0/50/200 仍都是 24。详见 HALCON_GAP_AND_SPEEDUP 第二十九轮。
   - auto NumLevels 现在也是 3（与 HALCON 一致，此前我们算 2）。
