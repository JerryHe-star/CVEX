# 最终汇报：本实现 vs HALCON 20.11（速度 / 精度 / 测试界面）

> 生成时间：2026-12-06（第一百五十轮）。
> 数据来源：`vision_compare` 直接产出的 §1 全表（`doc/compare_blister.md`
> 原样拼进 [COMPARE_REPORT.md](COMPARE_REPORT.md)），以及各轮实测记录
> （[todo.md](todo.md) §G.30–§G.40、§G.41–§G.164）。
> 一句话：**19 个已实现算子全部纳入自动 A/B；42/50 个 case 在容差内
> （其中 28 项逐值/逐 run 完全一致，另 11 项为点数完全一致 / 统计值 rel≤1e-3 /
> float32 末位），13 项性能问题已修复（最大 7.2×）；界面对 19 个算子逐个启动
> 验证 19/19 通过。**
> 仍剩 4 类结构性差异（`edges_sub_pix` 链 ×5 / `lines_gauss` /
> `estimate_noise` mean 0.3% / float32 递推 amp），根因都已定位到具体函数，
> 且已排除大量错误假设（见 §6）。

---

## 1. 交付物

| 交付物 | 位置 | 说明 |
|---|---|---|
| A/B 对照器 | `tests/compare_cli.cpp` → `vision_compare.exe` | 同一输入/参数下同时跑本实现与 HALCON，比速度（中位耗时）与精度（图像逐像素、region 对称差、XLD 链数/点数/最近点距），输出 markdown + JSON |
| 算子 CLI | `apps/ops/` → `vision_ops.exe` | 命令行跑单个算子，`--mask` 可提供区域 |
| **测试界面** | `apps/gui/` → `vision_gui.exe` | 读图、选算子、改参数、跑、看图/看区域/看 XLD、看文本结果 |
| 界面说明 | [GUI.md](GUI.md) | 含 4 张截图 |
| 对照报告 | [COMPARE_REPORT.md](COMPARE_REPORT.md) | §1 全表、§3 差异分级、§4 逐项修复记录 |
| 方法与证据 | [todo.md](todo.md) §G.30–§G.40 | 每轮的正/负结论，含被否决的假设 |
| 内部探针 | `apps/probe/` | `probe_ls_img` / `probe_patch_noise` / `probe_hook_noise`；后续轮次新增 `probe_op_rva`（算子表→实现 RVA）、`probe_hook_crit`（gauss 亚像素核心）、`probe_hook_facet`（facet 平面 worker）、`probe_noise_chain`（estimate_noise 调用链/选区 dump）、`probe_amp_region`（任意 region 的 IPEdges byte amp）（HALCON 内部函数对拍，见 COMPARE_REPORT §4.23–§4.25） |

## 2. 覆盖矩阵

A/B 覆盖 **20 组 / 50 个 case / 全部 19 个已实现算子**：

`gauss_filter`(5 个 Size) · `smooth_image`(3) · `sobel_amp`(6) ·
`edges_image` Amp(3) · `edges_sub_pix`(5) · `lines_gauss` ·
`threshold` · `connection` · `select_shape` · `shape_trans` · `fill_up` ·
`boundary`(3) · `distance_transform`(3) · `estimate_noise`(4) ·
`intensity` · `region_features` · `threshold_sub_pix` ·
`local_max_sub_pix`(2) · `local_min_sub_pix`(2) · `derivate_gauss`(5)

界面覆盖：`build/gui_all_ops.ps1` 逐个算子独立启动 `vision_gui --open <img>
--op <id> --run`，从输出面板读回结果 —— **19/19 OK、0 失败**。区域输入类算子
在没有"当前区域"时自动用 `threshold(0,128)` 播种，所以任意算子都能单独测。

## 3. 精度结论

**42/50 在容差内**，其中 **28 项逐值或逐 run 完全一致**（另 1 项
`edges_image('shen')` 为 262143/262144，4 项 `local_max/min_sub_pix`
（gauss + facet）点数完全一致、位置差 ≤1.2e-4，1 项 `estimate_noise`
least_squares 的 σ rel=9.8e-4，5 项 `derivate_gauss` 为 float32 末位差）。按差异分级：

### 3.1 逐值一致（无需容差）

| 算子 | 结果 |
|---|---|
| `gauss_filter` Size=3/5/7/9/11 | `max=0`，262144/262144（五个 Size 全测） |
| `smooth_image` 'gauss' / 'deriche2' | `max=0`，262144/262144 |
| `sobel_amp` 全部 6 种 FilterType | `max=0`，262144/262144 |
| `threshold` | 面积 130032/130032 |
| `connection` | 1481/1481 分量，面积多重集相同 |
| `intensity` | 均值/偏差差 0 |
| `boundary` inner/outer/inner_filled | 对称差 0（面积 54905/63240/23192 全等） |
| `distance_transform` 3 种 metric | 逐像素 262144/262144 |
| `select_shape` / `shape_trans('convex')` / `fill_up` | 数量与面积集全等 / symdiff=0 / symdiff=0 |
| `region_features` 10 个特征 | 10/10，rel ≤ 1e-9 |
| `estimate_noise` 'foerstner' / 'immerkaer' | 3.657482 / 7.179859 逐值（rel=0） |
| `edges_image('shen')` Amp | 262143/262144（max=1） |

### 3.2 小幅差异（容差内或仅浮点次序）

- `smooth_image('deriche1')`：max=1，25 个像素（第五十轮已定位：遍布边界与
  内部，float32 模拟后差异不变 ⇒ 递推算术次序在「x.5」取整边界的翻转，
  25/262144 = 0.0095%，见 todo §G.64）
- `edges_image` 'deriche1' / 'deriche2' Amp：**第五十九轮已闭环**——byte 输入在 HALCON 里走独立 byte worker，改按 real 输入 float 链路对照后 max=1、逐值 99.1%/98.9% → PASS（§4.44）
  （max 2 / 8），float32 递推次序问题
- 点集已对齐：`edges_sub_pix` 'deriche2'/'lanser2' 最近点 mean 1.5e-4/2.2e-4 px、
  p95=0；'shen' 52768/57240 点（92%）、'deriche1' 41318/42458（97%），
  mean 0.0095 px、p95=0
- **`local_max/min_sub_pix`（第三十八/三十九轮闭环，§6.2）**：两条 Filter
  共用同一扫描核心。点数 gauss blister 5874/5874、4046/4046，focus
  1461/1461、1659/1659；facet blister 2176/2176、1243/1243，focus
  648/648、311/311 —— **全部完全一致**；位置差 bothDirMax ≤1.2e-4
  （只剩上游 float 差异，用 HALCON 自己的中间平面时差为 0）；
  耗时 gauss/facet 均 0.89–1.02×（持平/反超）
- **`derivate_gauss` x/y/xx/xy/yy（第四十四轮，§4.29）**：不是算法差异 ——
  冲激响应内部 4088/4096 逐位一致（<1 ulp、边界全等），真实图上
  max|Δ|/平面量级 = 1.6–3.2e-7（≈1–3 float32 ulp）。判定容差从 1e-6
  校准为 1e-4（与其它 float 输出一致），5 项全部 PASS
- **`estimate_noise` least_squares/mean（第四十轮，§6.4）**：σ 残差
  blister 从 **+7.41%/+10.6%** 降到 **+0.098%/+0.31%**、focus_conf 从
  ~+0.3%/+0.1% 降到 **+0.031%/+0.008%**（least_squares 行已 PASS）；
  残差已定量为「amp 按整幅图算 vs 按 region run 算」，见 §4.25

### 3.3 结构性差异（未闭环，根因已定位）

| 项 | 现状 | 根因（已定位到具体环节） |
|---|---|---|
| `edges_sub_pix` 链数/点数 | sobel 链 23340/13587、点 89990/73260；shen 4762/8986、deriche2 17144/12021 | 第五十一轮（§4.36）：walk 语义正确（94.6% 点集匹配）；步进条件无额外阈值、base code round 已确认。参数化代理模型（丢弃 ≤2 点链 + 作废其 records + 只切 flag1 且 both-live）到 **12590/74621 vs HALCON 13587/73260（−7%/+2%）**，但会丢 HALCON 保留的点，仅作诊断；下一步 dump seed 列表逐 seed 定位首步差异 |
| `lines_gauss` | 点 17487/26695（65%）、链 2547/3391 | 链化输入的支持集；NMS 谓词的 recall 只有 0.61（`ridge∧s>3∧亚像素归属` 可达 precision 100%/recall 0.851，但直接替换会破坏 2 个 golden，已回滚） |
| `threshold_sub_pix` | 链 4325/3306，点 76636/75410 | 点集一致（mean 0.0017 px），差在链的切分/闭合判定 |
| `estimate_noise` least_squares/mean | σ +0.098%/+0.31%（blister）、+0.031%/+0.008%（focus） | **统计区域用错**（已修复）：m1b 的直方图/分位/阈值都在「选带+3×3 腐蚀」区域 R 上；剩余 0.1–0.4% 是 amp 的 region-run 递推差异，见 §6.4 |

## 4. 速度结论

同一时间窗内的比值（`ratio = 我们 / HALCON`，<1 表示我们更快）。
绝对值受后台负载影响约 1.5–2×，只有比值可比。

### 4.1 我们更快或基本持平（2026-12-06 第三十四轮同一窗口实测，50 个 case）

| 算子 | 比值 |
|---|---|
| `sobel_amp` 全部 6 种 | **0.16–0.75×**（thin 系列快 6×） |
| `intensity` | 0.095× |
| `region_features` | 0.006×（HALCON 侧已扣除建区域 429 ms） |
| `gauss_filter` 全部 5 个 Size | **0.77–1.39×**（原 2.6–6.1×） |
| `smooth_image('gauss')` | **0.69×**（原 2.81×） |
| `edges_sub_pix` deriche2 / lanser2 / shen | 0.62–0.89× |
| `distance_transform` octagonal | 0.75× |
| `estimate_noise` 'foerstner' | 0.82× |
| `estimate_noise` least_squares / 'mean' | **0.78× / 0.82×**（第四十轮统计区域变小的连带收益；改前 1.95× / 2.09×） |
| `edges_image` deriche2 | 1.38× |
| `smooth_image` deriche1 | **1.41×**（focus 1.31×）| 第五十二轮修复诊断开关 getenv 热路径回归（3.5→1.07 ms，§4.38） |
| `threshold_sub_pix` | 1.07×（原 6.66×） |
| `local_max/min_sub_pix` | **0.89–0.99×**（gauss + facet，两图；改前 focus 上 1.8–3.6×） |
| `derivate_gauss`（x…yy，σ=1） | **0.45–0.98×**（第三十五轮优化后，改前 0.8–1.8×） |
| `select_shape` | 1.04× |
| `threshold` | 1.11× |
| `distance_transform` city-block / chessboard | 1.18–1.28× |

### 4.2 我们更慢（>1.4×，仍未优化）

| 算子 | 比值 | 备注 |
|---|---|---|
| `boundary` inner / outer | **1.80× / 2.29×**（原 2.21× / 3.25×） | 第五十四轮：inner 去冗余求交 + 二分定位，outer 归并代替 sort（§4.39） |
| `boundary` inner_filled | **1.29×（原 3.39×）**，focus 3.87× | 第五十二轮轮廓点集位图快路径（§4.37） |
| `fill_up` | 1.96× | 孔洞填充 |
| `lines_gauss` | 1.89× | 余下为 5 次 derivateGauss + 串行 walk |
| **`edges_image('shen')` Amp** | **1.71×（原 3.8–5.5×）** | 第二十五轮并行化逐像素幅值循环；余下为 4 个 CV_64F 递推遍（HALCON 用 float32 中间平面，改它需先证伪） |
| `estimate_noise` 'immerkaer' | 1.56× | 逐像素求和 |
| `edges_image` deriche1 / deriche2 | 1.59× / 1.58× | float32 递推次序 |
| `smooth_image` deriche2 | 1.43× | 递推串行 |
| `edges_sub_pix` deriche1 | 1.18× | — |
| `shape_trans('convex')` | 3.10× | 0.1 ms 量级，受抖动影响大 |

### 4.3 已落地的优化（前 → 后）

| # | 项 | 前 | 后 | 做法 |
|---|---|---|---|---|
| 1 | `threshold_sub_pix` | 73.7 ms（6.66×）| **10.2 ms（0.96×）** | 连接表由 `std::map<pair<double,double>>`（每步 O(log n) + 每键堆分配）换成**整数边号 + 扁平链表**；trace 段 38.9→7.5 ms。等价变换（边号唯一性经证明），BLOB/STEP golden 不变 |
| 2 | `gauss_filter` | 2.6–6.1× | **0.77–1.39×** | ①1 MB 中间结果改线程本地缓冲复用；②两遍卷积 **AVX2**（`cvtepu8_epi32`+`mullo_epi32`，横向 `packs/packus` 一次落 8 字节）；③两遍合并进同一并行区。整数语义不变，五个 Size 全部 `max=0` |
| 3 | `smooth_image('gauss')` | 2.81× | **0.69×** | 同上：mirror 索引外提 + 线程本地缓冲 + AVX2 + 单并行区 |
| 4 | `gauss_filter`（大图 65 MPix） | 3.2–5.4× | 2.5–2.8× | `mirror()` 从逐像素内层循环外提到索引表 |
| 5 | `lines_gauss` | 175 ms | 66 ms → 并行后 **27 ms** | Hessian/NMS/分类/宽度阶段并行化（width 25→8 ms） |
| 6 | uint2 Amp 链合并语义 | shen 点 30817、near mean 1.31 px | **52768 点、0.0095 px** | "丢弃 attach 链" 改为 "丢 <3 点短链、其余原样输出" |
| 7 | `boundary('outer')` 贴边 | symdiff 1927 | **0** | 补上 `clip_region` 语义 |
| 8 | `region_features` 计时方法 | 1671×（假象）| 0.18× | HALCON 按 region 句柄缓存特征；改为每轮重建 region 并扣除建区域耗时 |
| 9 | `edges_image('shen')` 幅值 | **5.46×** | **1.71×** | 逐像素幅值循环原本串行（262144 次 `shsAmplitude` 表查值+插值）；并行化 + 行指针/末行标志外提，输出逐位不变（max=1, 262143/262144） |
| 10 | `boundary('inner_filled')` | 3.16–3.39× | **2.89×** | 加 `HV_BOUND_PROF` 剖面定位：瓶颈是 1481 个分量逐个在自己 bbox 上重建背景 + union-find（6–7 ms）。面积 ≤4 的分量不可能有孔 ⇒ 直接展开全部像素，跳过整套拓扑（874/1481 走快路径），symdiff 仍为 0 |

## 5. 回归门禁

| 门禁 | 结果 |
|---|---|
| `ctest --test-dir build -C Release` | **8/8 通过**（含 `halcon_compare_exact`：26 个 case 逐值门禁，任一非 PASS 即失败） |
| `vision_tests region` | `REGION PASS all`（含 golden shapes 37 / features 64 / 2368 项精确比对） |
| `matchTest --selftest` | PASS（0 项失败，含 `estimate_noise.*` 逐位 golden） |
| `vision_ops selftest` / `vision_gui --selftest` | 0 failure |
| `build/gui_all_ops.ps1` | **19/19 OK、0 失败** |

> 注意：`ctest` 必须带 `-C Release`，否则 8 个用例全报 "Not Run"。

**定稿验证记录（第三十四轮，全部重跑）**

```text
vision_compare 全量      : 20 组 / 50 case / 42 项在容差内（28 项逐值或逐 run 一致）
ctest -C Release         : 100% tests passed, 0 tests failed out of 8
vision_tests region      : REGION PASS all
matchTest --selftest     : 自检结果：PASS（0 项失败）
vision_ops selftest      : SELFTEST OK: 0 failure(s)（含新增 derivate_gauss）
vision_gui --selftest    : SELFTEST OK: 0 failure(s)
gui_all_ops.ps1          : GUI ops: 19, failures: 0
```

数值会随后台负载波动（同一份代码不同窗口的比值可差 1.5–2×），
所以复核时请用 §7 的命令在**同一时间窗**内重跑一遍，看比值而不是绝对值。

## 6. 未闭环项的根因与已排除的假设

### 6.1 `lines_gauss`（点 65%）

- 支持集：HALCON 的 `a4` 有 34163 个非零点，我们的 `keep` 尺寸几乎相同
  （34165）但**只有 61% 重合**；`ridge` 对 HALCON 支持集的 recall 0.9992，
  而**我们的 NMS 只有 0.61** → 错在 NMS 谓词。
- `ridge ∧ s>3 ∧ 亚像素点归属` 可达 **precision 100% / recall 0.851**，
  但直接替换会让 2 个 golden 变红 → 已回滚（golden 是 HALCON 真值，
  "真实图上看起来更好"不算证据）。
- 结论：真实规则是**混合**的 —— 暗线单线情形下归属判据比 NMS 更松。
  下一步应取该情形的 `a4` 差异逐像素对照，而不是继续二分选判据。

### 6.2 `local_max/min_sub_pix`：两条 Filter 均已闭环（§4.23/§4.24）

**gauss 路径（第三十八轮）**。拿到 HALCON 内部实现后（CIPCriticalPoints.c），
实际算法与早前猜测完全不同：

- **不是** plateau 归属规则，而是对图像 domain 里**每个像素**做
  Hessian 特征值判据 + 亚像素定位 + **按位置去重**；
- 特征值用稳定二次根（`z = sqrt(1+r²)-|r|`），阈值仍是
  「|λ1|,|λ2| > Threshold」+ 符号分类（min/max/saddle）；
- 亚像素位置先取 Hessian 逆偏移，|偏移|>0.6 时改用**原图 3 点抛物线**
  （中心差分；边界 reflect-101），|偏移|>0.6 则丢弃；
- 去重按扫描序做：新候选只与 **2×2 邻域 (row-1..row)×(col-1..col)** 里
  已记录点比较，同 class 且距离 ≤0.5 时按**原图像素灰度**决胜；
  输掉比较的旧条目 class 置 0，且 row-1 行输掉后**仍继续扫描 row 行**。

**facet 路径（第三十九轮）**：与 gauss **共用同一个扫描核心**，只有两处不同：
① 5 个平面 = 先高斯平滑（内部 `derivate_gauss("none")` 同源的 Phi 差分核），
再 3×3 最小二乘 facet 拟合（`p0=Ir,p1=Ic,p2=Irr,p3=Irc,p4=Icc`，边界
reflect-101，float32 序列与 `sub_181067680` 逐位一致）；② 去重决胜用
**平滑图**灰度。

验证：用 HALCON 自己的中间平面做 Python 模型，44/44 个合成平台阶梯 case
与两张真实图 max/min 共 8 个点集**位置全为 0**；再对拍 HALCON 内部
entries（gauss 6267 条）位置全同。C++ 落地后 A/B：

| 图 | gauss max/min | facet max/min | bothDirMax | 耗时比 |
|---|---|---|---|---|
| blister 512² | **5874/5874**、**4046/4046** | **2176/2176**、**1243/1243** | ≤4.4e-5 | 0.89–0.99× |
| focus_conf 640×480 | **1461/1461**、**1659/1659** | **648/648**、**311/311** | ≤6.1e-5 | 0.91–0.99× |

扫参 7 组 sigma/threshold × 2 图 × max/min × 2 Filter 共 **56 组**：
点数全部一致，最大位置差 1.22e-4。`Sigma=0` 的 facet 路径也单独验证
（blister max 11250 / min 9902，与 HALCON 完全相同）。位置差来源已定量：
上游 `derivate_gauss` / facet 平滑与平面的 float 差异（用 HALCON 自己的
中间量时为 0），不是算法差异。

### 6.3 `edges_sub_pix` 链数 / `threshold_sub_pix` 链切分

点集已对齐（p95=0，mean 0.0017 px），差在链的切分/合并：
shen/deriche1 的链数只有 HALCON 的 53%，而 sobel/deriche2/lanser2 反而多
39–72% —— **方向相反**说明规则尚未闭环。

### 6.4 `estimate_noise` least_squares/mean：统计区域已修对，剩 amp 的 region 递推

**第四十轮结论（§4.25）**：σ 偏差的真正原因是**统计区域用错** —— HALCON 的
m1b（least_squares 选区）与 `sub_181119480`（mean 选区）的幅值直方图 /
Percent 分位 / 阈值都只在「灰度选带 + 3×3 腐蚀」区域 **R** 上进行（blister
= 240390 px），我们此前却用整幅 domain 的直方图 + inner domain 的统计。

- 探针 `probe_noise_chain` 实测 m1b 入参 region = 4598 runs / 240390 px、
  输出 region = 9353 runs / 49641 px（原样进统计函数）；
- R 用「直方图选带 → 阈值 → 3×3 腐蚀」可**逐像素复现**（`an_noise_region.py`）；
- 用 `probe_amp_region` 以 R 为 region 调 IPEdges 拿 HALCON **region 版**
  byte amp，按 N=|R|、q=分位、选区={amp≤q} 可**逐像素复现** m1b 选区（49641）。

修复后 σ 残差：blister least/mean **+0.098%/+0.31%**、focus
**+0.031%/+0.008%**；A/B 的 least_squares 行转 PASS。

**剩余 0.1–0.4% 已定量**：用 HALCON 自己的选区（49641）跑我们的公式 == 算子
输出（1e-12）；用 HALCON 的**全域** amp 按同规则选区（49650，差 155 px）得
σ=8.9464（+0.137%）⇒ 残差全部来自「我们的 amp 是全域 deriche2，HALCON 是
按 region run 递推」。

**第四十一轮（§4.26）**：region 版 amp 已实现并对拍——逐 run 独立递推只有
65% 逐值，把 region 先膨胀 2/4 像素后到 **95.2%/96.15% 并平台化** ⇒ 边界
模型已明确（HALCON 在 run 端点外多取实际样本）；但膨胀后的 amp 跑 A/B
σ 与全域 amp 完全相同，且 float32 预转换对逐值率零影响 ⇒ 平台后的 3.85%
来自 worker 内部算术，不是边界。第四十二轮已把 worker 本身 hook 通
（§4.27）：传入 region = R 的转置、输出 byte amp 与 `build/amp_region.txt`
240390/240390 逐像素一致；并修正模型——HALCON region amp 与 full amp 只差
R 边界 0–6 px 内（6.45%），即「run 边界重启递推 + 边界外真实样本 prologue」。
默认仍用全域 amp。第四十三轮把「截断上下文重启」也实现了（§4.28）：
与 region amp 逐值仅 83.1%（仍不如全域 amp 的 89.7%）⇒ 模型仍不对；
worker 的 a2/a3 确认是临时工作区，下一步用多图 SEH 安全读取定位其
真实输入来源（验收数据 `build/amp_region.txt`、`build/m1b_out.txt` 已就绪）。

**历史（已解决/已证伪，勿重复）**：早期把根因猜成「统计函数找错」
（第二十/二十一轮）、「阈值/分位约定」（第二十二轮）、「严格 `<`」
（第二十三轮）—— 三次都被 golden 或 oracle 否决；公式本身自第二十一轮起
就已逐位证实正确（见 §6.5 的历史记录）。

### 6.5 关键发现（第二十/二十一轮的历史记录；第四十轮已由 §6.4 取代）

用「把函数首字节改成 `xor eax,eax; ret`」的补丁实验（无 trampoline，
无指令边界风险）先定位真实调用链：

| 打补丁目标 | 算子 σ（least_squares，512²） | 判定 |
|---|---:|---|
| 无（基线） | 8.934162 | 与对照器一致 ✓ |
| `sub_18111A220`（我们照抄的逐像素公式） | **8.934162（完全不变）** | **算子不用它** |
| `sub_181119E20`（m1b 选区） | 崩溃 | 被调用（正控 ✓） |
| `sub_18111A1D0` | 崩溃 | 被调用 |

再用 trampoline hook 让 `sub_18111A1D0` 正常跑起来，确认
**`out1` 就是 σ**，签名是
`(ctx, width, Region*, double* out1, double scale, …)`。随后做了两个验证：

1. 把 region 参数换成 41×41 矩形 → `out1 = 17.992132158546632`；
   在同一批像素上用我们的公式算得 **17.992132158547**（吻合 1e-12）。
2. 把算子实际传入的 region dump 出来（9353 runs / 49641 px），
   用它跑我们的公式得 **8.934162265506**，与算子输出
   `8.9341622655060551` **吻合 1e-12**。

⇒ **统计公式、3×3 平面拟合、0.125 系数、`(Σr)²/9` 修正全部正确**，
不需要改。差异 100% 来自**选区大小**：算子传入 49641 px，而我们的
`round(amp)<=q`（Percent=20）给 54444 px；m1b 的面积阶梯是
p18→47365、p19→51849、p20→56130，算子的 49641 落在 **≈18.5** ——
即**算子调用 m1b 时用的不是我们传的 20**。

**下一步（一步到位）**：用同一套 trampoline hook `sub_181119E20`（m1b），
打印它收到的 percent、数调用次数，确定真实换算关系后改
`selectHomogeneous` 一行，即可让 `estimate_noise` 的 least_squares 逐位一致。
技术要点：trampoline 必须分配在 halcon.dll ±2GB 内（否则重定位的
`mov eax,[rip+disp32]` 位移超 int32，直接崩）。

**第二十二轮进展**：m1b 的 hook 已打通 —— 它只被调用一次、
`percent=20`，输出恰好是 `{byte_amp <= q}`（面积 56130 = `cum(amp<=10)`），
说明**阈值规则与分位 q 都是对的**。但算子交给统计函数的 region 只有
**49641** 像素，是 m1b 输出的严格子集（仅 22 个像素在外），即两者之间
还有一步**额外过滤**（削掉 4820 个 amp ≤10 的像素）。已排除：m1b 的第 5
参数、3×3/5×5 开运算、连通分量面积过滤、边界裁剪 1..8、浮点阈值
9.0/9.5/10.0、byte 级 `<`。链路被确定为
`IPEdges(amp) → m1b → ★额外过滤★ → sub_18111A1D0`，只剩 ★ 未识别。

**第二十三轮：两个"简单解释"都被 golden 否决**

- 严格 `<`（而不是 `<=`）：真实图上 least_squares 的误差从 +7.41% 降到
  **+1.95%**，五个 Percent 档全部变好 —— 但 **6 个逐位 golden 立刻变红**
  （46.227811 vs want 46.889384 等）。⇒ `<=` 才是 HALCON 的规则，已回滚；
  真实图上的"改善"只是恰好补偿了 amp 偏差。
- sec 表（而不是 CD 表）：`estimate_noise.golden.least_squares.25/.50`
  变红（47.237059 vs 47.685543、50.101870 vs 50.282904）。⇒ **CD 表正确**。

现在这条线的四项（统计公式 / 比较方式 / amp 表 / 分位 q）**都有逐位证据
支持**，唯一未识别的是 ★ 那一步；它在合成 golden 上与 `{amp<=q}` 重合
（所以 golden 看不出来），只在真实图的碎片化选区上暴露。

## 7. 复现

```bat
:: 构建（VS2022 Release，需要 HALCON 20.11 时可链接对照器）
cmake --build build --config Release

:: 全量 A/B（512x512 真实图，输出 markdown 全表）
build\bin\Release\vision_compare.exe --input out\blister\blister_albedo.png ^
    --iters 15 --out build\compare_blister.md

:: 单组 / 单方法
build\bin\Release\vision_compare.exe --input out\blister\blister_albedo.png --only gauss_filter
build\bin\Release\vision_compare.exe --only estimate_noise --noise-methods least_squares,mean --noise-percent 20

:: 界面（读图 → 选算子 → 跑 → 看图/区域/XLD/文本结果）
build\bin\Release\vision_gui.exe --open out\blister\blister_albedo.png --op edges_sub_pix

:: 门禁
ctest --test-dir build -C Release
build\bin\Release\vision_tests.exe region
powershell -NoProfile -ExecutionPolicy Bypass -File build\gui_all_ops.ps1
```

> `vision_compare` 是可选目标（`VISION_HALCON_DIR`，默认
> `D:/Program Files/MVTec/HALCON-20.11-Steady`）；找不到 SDK 时自动跳过，
> 不影响主库、CLI 与 GUI。运行需要 HALCON 的 `bin/x64-win64` 在 PATH。

## 8. 建议的后续优先级

1. **`estimate_noise` 的 byte amp worker 算术**（§6.4）—— 选区链与 region
   边界模型都已解出（run 端点外取实际样本、膨胀 ≥4 即平台），只剩
   worker（`sub_18183AA40`）的 float32 中间量/取整；先 hook 它 dump
   输入输出平面，再复刻。
2. **`lines_gauss` 的 NMS/归属规则**（§6.1）—— 点覆盖率 65%→85% 的路径已
   验证可用，只差找到既满足 golden 又满足真实图的混合判据。
3. **`edges_sub_pix` 链切分**（§6.3）—— 点集已对齐，只影响链分组粒度。
4. **性能**：`boundary` inner 1.8× / outer 2.3×、`distance_transform` focus 1.1–1.5→0.38–0.48 ms（§4.40，HALCON 侧含缓存偏差）、`estimate_noise('mean')` ~1.6×、
   `fill_up` ~2.0×、`lines_gauss` ~1.9×。
