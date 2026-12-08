# HALCON 20.11 逆向与复刻：心得、踩坑与注意事项

本文记录在这台机器上从 `halcon.dll` 反编译、运行时探针到算法复刻的
可复用经验。重点不是“介绍算法”，而是**怎样避免把猜测写进实现**，
以及哪些坑已经踩过、下次怎么绕开。

配套材料：

- 方法论与资产索引：`D:\Repos\ThirdParty\rea\.claude\skills\halcon-reverse-engineering\SKILL.md`
- 当前实现：`vision/src/matching/shapeMatch.cpp`、`nccMatch.cpp`
- 当前算法文档：`vision/doc/matching/SHAPEMATCH_ALGORITHM.md`、
  `NCCMATCH_ALGORITHM.md`、`HANDOVER.md`
- 注意：旧的根目录 `matching/` 已迁入 `vision/`，本文路径一律以
  `vision/` 为准。

---

## 0. 一句话原则

**没有反编译或运行时证据的参数、取整、坐标约定，一律不许写进默认路径。**
“看起来更合理”“指标变好了”都不算证据。

判断标准只有四档，结论必须标出属于哪一档：

| 等级 | 含义 | 例子 |
|---|---|---|
| 【反编译】 | 直接读到伪代码/汇编/常量 | `(a+b+c+d+2)>>2` 金字塔 |
| 【探针】 | 钩住内部函数，dump 输入/输出逐位比对 | `wire L0 777` 点表 |
| 【Oracle】 | 用 HALCON 公开算子做参考 | `skeleton`、`estimate_noise`、`gen_contours_skeleton_xld` |
| 【A/B】 | 回归套件切换实现对比 | 221 套件、1105 |

合成真值优先于回归分数：221 的指标是相对 HALCON golden 的，坐标系差
0.5px 完全可能“指标变好但采样变错”。

---

## 1. 定位算子：不要从导出表猜

### 1.1 导出函数不是算子

`halcon.dll` 导出的 3977 个符号都是内部 C 函数；算子函数体不按名字导出。
可靠路径是**运行时算子表**：

- 知识表指针：`*(base + 0x3CAD660)`，条目 `0x128` 字节；
  `+0x10` 是算子名，`+0x18` 是 `CIP*` 名；条目数在
  `*(base + 0x3CACCB4)`。
- 函数指针表：`*(base + 0x3CAD668)`，步长 16。
- 分派点：`CCallHProc @ 0x6e9140`；按名字查条目：
  `HFindProcNumber @ 0x29fe800`。

用 `hc_scan.py proctable <pid> <base> <算子名…>` 附着活进程最省事。

### 1.2 `.pdata` 的函数大小不可信

ICF（identical COMDAT folding）会把不同函数折叠到同一地址，`.pdata`
里的 size 可能严重偏小。典型：`find_shape_model` 报 `0x62a`，实际约
`0x19c0`。**必须递归下降或让 IDA 重新界定边界**，不要用 pdata size 切代码。

### 1.3 wrapper 与实现分离

`CIP*.c` 通常只做参数解析/校验/类型分发，真正算法在 `IP*.c`（如
`IPMatchShape.c`、`IPSBMMetrics.c`、`CIPNoise.c` 的核心子函数）。
读调用链时要继续往下走一层，否则会把 wrapper 的默认值当成算法语义。

### 1.4 先查索引，不要整文件读

```bash
cd D:/Repos/ThirdParty/rea/_work/halcon_decomp/final
bash tools/lookup.sh func IPEstimateNoise
bash tools/lookup.sh rva  0x23d7100
bash tools/lookup.sh str  MinContrast
bash tools/lookup.sh file matching/IPMatchShape.c
```

`index_lines.tsv` 有 33k 条 RVA→文件:行号，先用它缩小范围。

---

## 2. 读反编译：伪代码会骗人，汇编不会

### 2.1 常见的反编译失真

- **SIMD 语义丢失**：`vcvtdq2ps`、`vrsqrtps`、`vpmaddubsw`、`vcvttsd2si`
  这类指令在伪代码里常变成普通表达式。涉及取整、近似倒数、饱和时，
  必须看汇编。
- **未精化 `rsqrtps`**：HALCON 的 AVX2/SSE-p 路径用未精化近似
  （误差约 1e-3 量级），SSE-s 路径才做 Newton 迭代。用“更精确”的实现
  替换会改变候选排序。
- **`cvtss2si` / `vcvttsd2si` 混淆**：一个是按当前舍入模式，一个是截断。
  看到 `-0.5`、`+0.5` 时先把坐标约定钉死，再决定 round/floor/trunc。
- **`positive sp value` / `JUMPOUT`**：IDA 对栈帧或间接跳转判断失败时，
  参数名和局部变量会错位，不能按伪代码签名直接写探针。
- **32 位移位按 `count & 31` 截断**：`1 << (L + 31)` 实际是
  `2^(L-1)`，不是“标记位”。金字塔像素中心放大
  `r*2^L + 2^(L-1)` 就是这么来的。

### 2.2 用文件行号做锚点

反编译函数头通常带 `RVA / size / conf`，函数体里还有原始源码行号
（`HXAllocTmp(..., 477)`）。把 RVA + 文件:行号一起记进文档，
比只写“某函数里”可复核得多。

---

## 3. 运行时探针：一次只 dump 一个中间量

### 3.1 钩调用点

- 5 字节 `E8 rel32`；目标超过 int32 时，在调用点附近 64KB 内找可执行页，
  写入 `mov rax, hook; jmp rax` 的 trampoline。
- 钩函数入口时，原型必须与真实 ABI 一致；**不要用一个 10 参数原型去钩
  所有调用点**，不同调用者的参数个数/类型不同，会在别的 caller 上崩。
- 只钩目标调用点（例如 NCC pattern 生成的两条 CPU 变体），不要全量钩
  `IPBImageTransform` 这种多调用者函数。

### 3.2 顺序：先调用原函数，再 dump

最常见的“dump 全是 0”原因：在调用原函数之前就记录了输出缓冲区。
正确顺序是 `rc = orig(...)` → dump 输出 → 返回 `rc`。

### 3.3 RL 区域与 HImage

- HALCON region 常见是 6 字节游程 `{int16 row, int16 colBegin, int16 colEnd}`；
  `+4` 是 run 数，`+280` 是 runs 指针。
- HImage 构造顺序是 `HImage(Type, Width, Height)`，不是
  `(Width, Height, Type)`。
- PNG alpha 会作为 image domain；`read_image` 后的 domain 不是整幅矩形。
  比较区域时要先确认是 image domain 还是 image rectangle。

### 3.4 多线程日志会交错

OpenMP 并行区内直接 `fprintf(stderr)`，不同线程的行会互相穿插。
不要按相邻行配对 `[win]` / `[out]`；要么加线程号，要么串行 dump。

### 3.5 探针必须环境变量门控

默认不改变结果；交付前删除临时探针。研究开关（如
`SBM_NO_REDUCE_SIMD`）可以保留，但要在文档里注明用途和默认值。

---

## 4. 数值与坐标：0.5px 是最贵的坑

### 4.1 像素中心与原点

- 像素中心的 `+0.5` 约定必须和目标函数一致；不同上下文可能用
  `(w-1)/2`（HALCON 的 shape model origin）或 `w/2`。
- 金字塔层原点：`(center + 0.5) / 2^l - 0.5`，不是 `center / 2^l`。
  两者差 `0.5(1 - 2^-l)`（L1 0.25px、L2 0.375px），会压低粗层自匹配
  分数，导致高 MinScore 漏检。
- 亚像素模型点：`pos = row + 0.5 - gr*t`（减号，`|t|<=1.5`）；
  方向与位置必须一起切换，只改一个会得到 1px 级偏差。

### 4.2 整数运算不要“优化”

- 灰度化：`(9797R + 19234G + 3735B + 0x4000) >> 15`。
- 金字塔：`(a+b+c+d+2) >> 2`，尺寸 `floor(w/2) × floor(h/2)`；
  奇数行/列直接丢弃。**不能用 `cv::pyrDown`，也不能用
  `cv::resize(INTER_AREA)` 替换**：后者的浮点加权和奇数尺寸缩放
  都不与 HALCON 逐位等价。
- Sobel：整数和再 `>>2`（1/4 归一化），Contrast/MinContrast 因此直接
  是灰度刻度。用浮点 Sobel 会让阈值差 4 倍。
- 取整：HALCON 常见 `(int)(v + 0.5)`（非负域半上舍入）；负数域有些地方
  是远离零。看到 `-0.5` 时先确认域。

### 4.3 坐标轴与矩阵

- HALCON 内部很多地方是 `(row, col)`，公开算子/矩阵常是 `(x, y)`；
  画图/写文件时容易转错。
- `IPBImageTransform` 的 6 个 double 仿射按 `[s,0,tr | 0,s,tc]` 排列，
  行用第 3 个系数、列用第 6 个；公开算子返回的矩阵指针指向 domain 原点，
  要按 `buffer + (r0, c0)` 对齐。
- 角度符号：HALCON 正角与图像坐标的对应关系要跟旋转矩阵一起钉死；
  1105 的 0°/180° 对称会让“角度差 178°”看起来像 bug，实际是配对歧义。

### 4.4 距离变换

OpenCV 的 `distanceTransform(..., DIST_L2, 3)` 是 chamfer 近似
（权重约 0.955 / 1.3696），不一定与 HALCON 的 DT 逐位一致。
当前实现保持 OpenCV 数值，**未校准**；用“更精确的欧氏 DT”替换前
必须先做探针。

---

## 5. 图像算子专项结论（已确认）

### 5.1 `estimate_noise`

`estimate_noise(Image : : Method, Percent : Sigma)`：

- 方法编号【反编译】：`'foerstner'=0`、`'immerkaer'=1`、
  `'least_squares'=2`、`'mean'=3`；非法方法 → 1301。
- Percent：文档默认 **20**；包装实际校验 **`1 < Percent <= 50`**
  （否则 1302）。注意文档写 `0 < Percent <= 50`，反编译是 `>1.0`。
- mode 0/1 **完全不读 Percent**；mode 2/3 才用它选“最均匀的 Percent%
  像素”（IPEdges → HPercentRange → 阈值区域；least_squares 做 3×3
  平面拟合残差，mean 做均值滤波差分）。
- 均匀区域不足/不收敛 → 3175。
- 我们的 `vision/src/matching/shapeMatch.h` 暴露
  `NoiseMethod/NoiseStatus/NoiseEstimate/EstimateNoise`，四种 mode 全部
  实现。512² 真实图上 `foerstner`/`immerkaer` 与 HALCON **逐值**；
  `least_squares`/`mean` 的 σ 仍偏高 7.4%/10.6%（残差在选区之后的
  统计步骤，见 todo §G.32）。
- **选区幅值的 oracle 必须取对调用**【探针 2026-12-06】：
  `CIPNoise.c sub_181119480` 用的是
  `IPEdges(ctx, img, region, filter=2, type=1, alpha=0.5, xflag=0,
  low=-1, high=-1, a10=1, a11=0, amp, dir, 0)`，且 amp 平面由
  `HTmpImage(..., 1 /*byte*/, ...)` 建为 byte 图。
  `type` 选输出平面类型（**1 = byte，2 = float32**）、`a10` 选幅值
  修正表（**0 = 3143 项毫弧度 sec 表，1 = IPCDCorrection 的 91 项整度
  表**，45°=4/3）。两表互差 +3.07%（sec 更高）。
  - `type=2 a10=0` 与 `deriche2Amplitude(..., internalByteCorrect=true,
    cdByteTable=false)` **bit-exact**（262143/262144）；
  - `type=1 a10=1` 与 `cdByteTable=true` 四舍五入后 94.95%，**P20 分位
    完全相同**——这就是 `estimate_noise` 真正走的那条。
  - 教训：只改 `a10`、把 `type` 固定 2，会量到 float 链路，从而得出
    “我们低 3%”的**错误**结论（曾在 §G.31 记录，已被 §G.32 推翻）。

### 5.2 MinContrast 的钳位

`IPEstimateNoise` 只负责 σ；auto MinContrast 是
`round(2.5 · max(σ, 1))`。**钳位条件**（`IPFinishShapeModelSub.clean.c`
的 `EstimateMinContrast`，IPMatchShape.c:35972 之后）：

```c
if (contrastGiven || minContrastAuto)
    minContrast = min(minContrast, contrastLow);
```

即：显式 Contrast + 显式 MinContrast **也会钳**；只有
`Contrast='auto'` 且 MinContrast 为字面值时不钳。
另一个坑：HALCON 的 MinContrast **实数 0.0 会被当作 `'auto'`**，
字面零必须传整数 0。

### 5.3 auto Contrast 不是分位数/Otsu

HALCON 的 `Contrast='auto'` 是“阈值稳定性扫描 + 碎片度”，不是
P90/Otsu。用全局分位数会修好一个模板、弄坏另一个（实测 bigModel2
偏低 9 倍、case2 偏高 6 倍）。空候选兜底走 `HRLU2Grey` 的**梯度幅值**
(mean, dev)，候选 `= (int)(1.6·dev + 1.0)`，不是灰度均值。

### 5.4 XLD 链与点表

- Oracle：`gen_contours_skeleton_xld(Skeleton, 1, 'filter')` 与
  `create_shape_model` 的模型点表逐点一致（wire 777、合成圆 832、
  pcb_focus 3256）。
- 追踪前有两步预处理：填补“上下左右四邻域全前景”的孔洞；按行优先
  删除 8 连通冗余像素。不能跳过。
- junction 用 6 个 3×3 模板 ×4 旋转；方向顺序是顺时针
  `NW,N,NE,E,SE,S,SW,W`；外层是线性游标，不是每轮从头找端点。
- 无分叉闭环在末尾**重复一次起点**；junction 的出现次数等于其 8 邻域
  度数。
- 采样后的点表会被 LCG 随机置换；置换语义是**写槽位**
  `out[perm[k]] = emitted[k]`，直接交换点数组得到的是逆置换。
- 我们的实现与 HALCON 的点表对拍以 `vision/src/matching/shapeMatch.cpp`
  为准，历史差异见 `vision/doc/matching/HANDOVER.md`。

### 5.5 0.85 自检

- 作用：对每层在名义位姿 ±半步生成视图，重走
  Sobel→阈值/NMS→细化→滞后，取同像素单位梯度的带符号 cos 均值；
  任一层任一方向 `< 0.85` → 该轴 auto 步长数组**所有层 ×0.5**。
- 域语义是决定性的：阈值域 `erode(V,3) ∩ R_t`；Sobel 域
  `erode(V,3) ∩ dilate(R_t, 2r+1)`；norm 图只在 Sobel 域内计算，
  NMS 把域外当 0。按“中心在源内”判有效会丢掉最外一圈。
- 评分平面的有效域是 `erode(V_center, 3)`，不按 alpha 域裁剪。
- 视图插值核：`n = max(1, min(10, (int)(norm + 0.995)))`；n>1 时在目标
  像素内取 `(i+0.5)/n - 0.5` 的 n×n 子样本，每个子样本双线性后**各自
  取整**，最后整数平均。任何轻微缩小（1/s ≥ 1.005）都会触发 n=2。

### 5.6 查找侧

- 层网格 = 模型网格 + `IPComputeLevelRanges` 求交；单视图层（`n=1`）
  的索引区间 clamp 到 `[0,0]`，不能要求请求 extent=0。
- 顶层候选：HALCON 没有“顶层候选上限”；用 `SBM_TOP_CAP=1` 才恢复旧的
  截断。重复候选容差约 `1.19e-6`，配额裁剪是 `0.9/0.8`。
- 粗层分数差 1e-3 就可能翻转近并列峰，这是 1105 剩余 missing 的主因；
  不要用“扩大窗口/加 bin”掩盖。
- `MinScore`、`NumMatches` 在核心调用里的参数位置已用探针确认
  （RVA 0x2335D52：`a13[0]=NumMatches`、`a11[0]=MinScore`），不要按
  公开算子参数顺序猜。

### 5.7 NCC 专项（`nccMatch.cpp` 对齐时踩过的）

- 金字塔同样是 2×2 均值、`floor` 尺寸，不能用 `cv::pyrDown`。
- auto 层数 `floor(log2(min(w,h))) - 2`；auto 角度步长
  `2 / hypot(w/2, (h-1)/2)`，再按 π/16 封顶、π/720 兜底；整圈
  `n = round(2π/step)` 且对齐 0°。
- pattern 旋转用 `IPBImageTransform`：矩阵按 `(row,col)` 排列，双线性
  采样值取 `(int)(v + 0.5)`，有效源域 `[-0.5, W-0.5]²`。按此复刻后
  合成 pattern 与 HALCON 的平均差 0.0075、最大 1（灰度）。
- pattern 画布：`P = ceil(maxScale · R_corner) + 2`（`R_corner` 为模板
  角点半径），或者按 `IPImageMinFormat` 的“4 个变换角点取最大、半值
  远离零舍入、无 min shift”再加 3。恒等变换在源尺寸
  87×86/43×43/21×21/10×10 下的平移分别是 20/11/7/5。
- 不要用“内存占用”猜实现：HALCON 的 Dst6 模型约 696MB（≈1B/px）。
  我们试过 int16 系数（内存翻倍到 1210MB），结果没有改善，最终回到
  int8（K=127，`vpmovsxbw`）。系数的 A/B 基合成/逐层画布仍是未闭环项，
  不要用“更高精度”掩盖。
- 候选插入表的重复容差约 `1.19e-6`；每层按 `NumMatches` 软裁剪的系数是
  顶层 0.9、其余层 0.8。`MinScore`/`NumMatches` 的真实参数位置必须用
  探针确认，不能照公开算子参数顺序猜。
- case2 60° 的弱第三匹配仍缺失，根因在 pattern 域/系数合成与粗层近并列
  峰，不在分数公式。

### 5.8 对称与配对歧义

1105 的 0°/180° 对称模板会出现“角度差 178°”的配对；先按 180° 模
折算再判断误差，否则会把正确匹配记成错误。反过来，模折算也可能掩盖
真实的 180° 配对错误，报告里要同时给 raw 和 mod-sym 两组数字。

---

### 5.9 `lines_gauss` 的分类图（a4）是链化的输入

链条：导数平面 → NMS/脊线 → **分类图 a4** → 链化（`sub_1810CD600`）→ XLD。
调 `lines_gauss` 时 `sub_1810CD600` 会被**并行调用 16 次**，每次收到**整幅**
`a4`（不是分区子图），`a3` 参数是本次分区的计数。

- `a4` 的语义【探针 2026-12-06】：`a4 = 支持集 ∧ (response > low)`，
  取值 `response > high ? 2 : 1`；种子 = `a4 == 2`。
  在 512² 真实图上用 34163 个非零点验证：cls=1 的响应上限 8.0000、
  cls=2 的下限 8.0004，按响应排序只翻转 1 次（边界浮点）、**0 违例**。
- 所以 `low`/`high` 直接决定支持集与种子，**必须先让 a4 与 HALCON 逐像素
  一致**，再去调链化；否则链数/点数的差异会被误判成 walk 的问题。
- 用 `probe_lwalk_img.exe <image> [prefix]`（hook `+0x10CD600`）dump
  `a4/a5/a6..a9`；库内用 `HV_LINES_DUMPMAP=<prefix>` 导出本实现的
  `a4/a5/keep/nms/ridge/ptx/pty/det` 对拍。
- **不要假设 NMS 是离散 3×3 局部极大**：在真实图上 `s >= max8` 只剩
  3193 个点（响应场太平缓），而 HALCON 的支持集是 34163。离散 NMS、
  滞后连通、Hessian 行列式符号三个候选都已被实测排除（todo §G.33）。

## 6. 工程与验证

### 6.1 四关

行为改动必须按顺序通过：

1. `matchTest --selftest`
2. 合成真值（已知 angle/scale/pose）
3. 221 回归套件
4. 1105 实拍对照

少一关都不能改默认。重构（纯搬移）也要跑 221 逐案例 A/B，确认
`status/matched/accurate/mean_pos_err/...` 全同。

### 6.2 线程数

OpenMP 动态线程数会改变求和顺序/候选顺序。回归固定
`OMP_NUM_THREADS`，并且 `omp_set_dynamic(0)`。如果发现结果对线程数
敏感，先查浮点累加/候选平手，而不是改算法。

### 6.3 构建

- 构建脚本用纯 ASCII；GBK 控制台会截断 UTF-8 中文，`cmd //c` 下相对
  路径还可能找不到脚本，**用绝对路径**。
- `%VSWHERE%` 含 `(x86)` 会破坏 for 块；用延迟展开或绝对路径。
- 不要用 `tail -1` 判断构建成功；编译失败也可能只剩一行。检查 exit code
  和产物时间戳。
- `MatchTool` 在 `build-mfc` 里是独立工程 `match_tool.vcxproj`，没有
  `.sln` 目标；直接 MSBuild 该 vcxproj。

### 6.4 大改代码时的自保

本轮拆分 `findShapeModelImpl` 时踩过一次：脚本先用“复制出来的代码块”
做替换，结果用于定位的结束标记在副本里已被改写，第二次替换把原函数
前缀整段吞掉。教训：

1. 大段搬移前先复制一份 `.bak`（仓库外）。
2. 替换脚本用**不会出现在被搬移代码里的唯一标记**，或按行号区间操作。
3. 每次只做一个逻辑搬移，立刻构建 + selftest + 221 逐案例 diff。
4. 若误删，先找备份：编辑器历史、`%TEMP%`、构建目录旁的 `.bak`；
   这次靠 `%TEMP%\shapeMatch.cpp.bak`（旧版本）恢复了未被后续改动触及
   的前缀，并用 221 逐案例 diff 证明恢复等价。

### 6.5 文档

- 历史日志与当前实现要分开标注，避免后来者把已删除的 int16/ICP 实验
  当现状。
- 行号链接在重构后会全部漂移；改代码后要么批量更新，要么用“函数名 +
  符号”描述，行号只做辅助。
- 交付前删除临时探针；保留的研究开关写明默认值和用途。

---

## 7. 速查表

| 项 | 结论 | 证据 |
|---|---|---|
| 灰度化 | `(9797R+19234G+3735B+0x4000)>>15` | 反编译 |
| 金字塔 | `(a+b+c+d+2)>>2`，`floor` 尺寸 | 探针 35 调用点 |
| Sobel | 整数和 `>>2` | 反编译 |
| auto MinContrast | `round(2.5·max(σ,1))`，钳位条件见 5.2 | 反编译 + 25/25 |
| auto Contrast | 稳定性扫描，非 P90/Otsu | 反编译 + 25/25 |
| 角度步长 | `acos(1 - 2/R²)`，逐层独立 | 反编译 + 探针 |
| 均匀尺度步长 | `2/R` | 反编译 |
| aniso 步长 | `√2 / R_row`、`√2 / R_col` | 反编译 |
| 模型点 | `row+0.5-gr·t`，`|t|<=1.5` | 探针逐点 |
| 距离变换 | OpenCV `DIST_L2,3` 近似，未校准 | 现状 |
| 错误码 | 1301 方法非法；1302 Percent 非法；3175 噪声估计失败 | 反编译 + 文档 |

---

## 8. 提交前检查清单

- [ ] 每个结论都标了证据等级，没有“经验值”进默认路径。
- [ ] 取整/坐标/阈值先在最小探针里逐位确认。
- [ ] 探针环境变量门控，交付前删除临时文件。
- [ ] `--selftest`、合成真值、221、1105 四关全过。
- [ ] 重构做了逐案例 A/B，指标全同。
- [ ] 回归固定线程数；没有依赖动态调度。
- [ ] 文档区分“当前实现”和“历史实验”，行号链接有效。
- [ ] 没有把 `cv::pyrDown`、`INTER_AREA`、浮点 Sobel、精化 `rsqrtps`
      之类的“更精确实现”偷偷替换 HALCON 语义。
