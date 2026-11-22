# Shape Model auto-Contrast 原语：模块化与性能优化（暂缓执行）

> 状态：计划，未执行。2026-11-18。
> 前置：先完成 `doc/shapemodel_ops_plan.md` 的 A 阶段公开算子复刻与 B 阶段对照；
> 本文档可能根据对照结论修订（见该文档 §C）。

## Context

`doc/todo.md:1` 记录了本任务：`acEstimate / acGaussSmooth / acGradients / acNms /
acDilate3` 性能低，且怀疑应放到其他模块供复用。

已确认的事实：

- 这些 `ac*` 全部是 [shapeMatch.cpp](../../src/matching/shapeMatch.cpp) 匿名命名空间内的
  标量自由函数（namespace 从 100 行开始，到 4914 行结束），**只在模板创建阶段**
  被 `acEstimate`（1782-2352）调用；唯一入口是 `createShapeModelImpl` 的
  `Contrast='auto'` 分支（[shapeMatch.cpp:4126-4127](../../src/matching/shapeMatch.cpp#L4126-L4127)）。
- **运行期 find 路径完全不用它们**。find 用的是同文件的 `sobelBoth`
  （994-1039，AVX2 + OpenMP）、`edgeMaskQuantized`（2360-2517，AVX2）、
  `thinHysteresis`（2666）等，已经是优化过的实现。
- 因此本任务的收益在**建模耗时、内存峰值、代码可维护性**，不会改变 find 延迟。
- 数值约束：所有中间量与 `low/high/candidate` 必须逐值一致。

目标：在不改变 HALCON 对齐结果的前提下，把 3 个通用原语提升为 `hv::` 公共 API，
把 auto-Contrast 私有流程拆出 `shapeMatch.cpp`，并行化阈值求值，去掉重复实现，
并建立可独立运行的逐值回归测试。

---

## 一、复用结论（先回答"能不能调用现有代码"）

| 现有实现 | 能否直接替换 | 原因 / 处理 |
|---|---|---|
| `hv::gaussFilter`（[gauss_filter.cpp:44](../../src/filter/gauss_filter.cpp#L44)） | **不能** | 核不同（`[53,153,53]/256` vs Q16 `[15808,33920,15808]/2^16`）、舍入不同、输出 byte vs CV_32S。新增 `hv::gaussSmoothQ16`，保留 `gaussFilter` 不动。 |
| `derivateGauss`（deriv_core） | **不能** | float 输出、高斯导数而非平滑，语义/数值契约都不同。 |
| `sobelBoth` / `gradients`（888-1039） | **部分** | 数学核相同，但 float 输出、clamp 边界、float 幅值。可共享标量/AVX2 的 gx/gy 算术，不能替换整个函数。 |
| `edgeMaskQuantized`（2360） | **不能** | 消费 float 梯度，对角量化用 `0.70710678f`，而 `acNms` 用整数 `724/1024`，且附带滞后 + MinContrast。合并会破坏逐值一致。 |
| `cv::dilate` | **可以** | 输入严格 0/1 时 max 即 OR；`BORDER_CONSTANT 0` 与当前 crop 完全等价，输出逐字节相同。 |
| `match::regionMorph::Thinning` | **已经复用** | `acThinMask` 只是包装；与 `thinMaskDispatch` 完全重复，合并为一个 `thinMaskHalcon`。 |
| `cv::connectedComponentsWithStats` | **可以** | `acFragmentation` 的 DFS 标号可用 8 连通 CCL 替代；ncomp/area 完全一致（见 §四）。 |
| `acHysteresis` vs `thinHysteresis` | **不能合并** | 前者是"组件内任一像素 ≥ high 则整组件保留"，后者是"强种子沿 thin 且 ≥ low 生长"，语义不同。 |

结论：**不是把所有 ac* 都搬走**，而是拆成两层——
通用图像原语下沉 `vision_core/filter`，HALCON auto-Contrast 专有流程留在
`vision_matching` 但独立成文件。

---

## 二、目标结构

### 2.1 新增 `src/filter/edge_ops.h/.cpp`（编入 vision_core）

```cpp
namespace hv {

// HALCON IPGauss 的 Q16 定点平滑：核 [15808, 33920, 15808] / 2^16，
// 两遍可分离，一次舍入 ((Σ K·I) + 2^31) >> 32，镜像 reflect-101 边界。
// src: CV_8U；dst: CV_32S，同尺寸。
void gaussSmoothQ16(const cv::Mat& src, cv::Mat& dst);

// HALCON 整数 3×3 Sobel：sum >> 2（算术右移），
// mag = (int)floor(sqrt((double)gx*gx + (double)gy*gy))；
// 最外一圈输出恒 0（HALCON 只写有效区域）。
// src: CV_8U 或 CV_32S；gRow/gCol/mag: CV_32S。
void sobelGradientsInt(const cv::Mat& src, cv::Mat& gRow, cv::Mat& gCol, cv::Mat& mag);

// HALCON 4 方向量化 NMS：方向取 |gx|、|gy|、√½|gx±gy| 最大者，
// 沿该方向比较 ±1 邻居，>= 保留平台；thr==0 时平坦像素也进入候选；
// 最外一圈恒 0。gRow/gCol/mag: CV_32S；mask: CV_8U 0/1。
void nmsQuantizedInt(const cv::Mat& gRow, const cv::Mat& gCol,
                     const cv::Mat& mag, int thr, cv::Mat& mask);

} // namespace hv
```

实现要点：

- `gaussSmoothQ16`：横向缓冲从 `int64` 降为 `int32`（上界 255×65536 =
  16,711,680 < 2^31），纵向仍用 int64；两遍 OpenMP 按行；用统一的
  `reflect101Index(i, n)` 处理 `n==1/2` 的极小图越界。
- `sobelGradientsInt`：只计算内部 `r=1..rows-2, c=1..cols-2`，最外圈直接置 0
  （与原实现"先算边界再清零"逐值等价）；CV_8U 走 16 位 AVX2 路径，
  CV_32S 走 32 位 AVX2 路径；`>>2` 用算术移位；幅值用
  `cvtepi32_pd → mul_pd → sqrt_pd → floor_pd → cvttpd_epi32`，与
  `(int)floor(sqrt(double))` 逐位一致（`sqrt` 是 IEEE 正确舍入）。
- `nmsQuantizedInt`：**去掉冗余的 `tv()` 阈值化**（证明见 §四）；内部按行
  OpenMP，检测到 `omp_in_parallel()` 时退化为串行，避免嵌套线程；
  AVX2 用 `abs_epi32 / mullo_epi32(724) / max_epi32 / cmpgt / blend`，
  输出用与 `edgeMaskQuantized` 相同的 8 位展开表。

### 2.2 新增 `src/matching/matchInternal.h` + `autoContrast.cpp`

`matchInternal.h`：

```cpp
namespace match { namespace shapeMatch {

bool sbmDebug();                       // 从 shapeMatch.cpp:116 移入

struct HalconAutoContrast {
    double low = 0, high = 0;
    int candidate = 0;
    bool ok = false;
};

HalconAutoContrast estimateAutoContrast(const cv::Mat& gray, int minContrast,
                                        const cv::Mat& domain);

// 供 auto-Contrast 与 extractEdgesHalcon 共用
void thinMaskHalcon(const cv::Mat& src, cv::Mat& dst);

}}
```

`autoContrast.cpp` 收纳（从 shapeMatch.cpp 原样迁移，随后逐步优化）：
`acSmoothVec`、`acExtrema`、`acClampInt`、`acSelectCandidates`、
`acBuildCandidates`、`acFragmentation`、`acHysteresis`、`acSymDiffScore`、
`acThinMask`（改名 `thinMaskHalcon`）、`acEstimate`（改名 `estimateAutoContrast`）、
`sbmDebug`。`kAcUnset` 一起迁移。

`shapeMatch.cpp` 删除上述代码及 `thinMaskDispatch`（改用 `thinMaskHalcon`），
调用点改为 `estimateAutoContrast(...)`，其余 find 路径不动。

### 2.3 CMake

- `src/CMakeLists.txt`：`vision_core` 源列表加 `filter/edge_ops.cpp`。
- `src/matching/CMakeLists.txt`：`vision_matching` 源列表加 `autoContrast.cpp`。
- `tests/CMakeLists.txt`：加 `tests/edge_ops_test.cpp`；`test_main.cpp` 增加
  `edge` 子命令。
- 顶层 `CMakeLists.txt`：CTest 增加 `edge_ops_selftest`、`matching_selftest`、
  `auto_contrast_selftest`。

---

## 三、分阶段实施

### 阶段 0：冻结基线与测试（先做）

1. 在 `matchTest` 增加 `--ac-selftest` 与 `--ac-emit <file>`：对固定合成图
   （circle / rect / cross / 噪声 / 渐变 / 常量图失败）调用
   `CreateShapeModel`（`contrastAuto=true`），读取
   `ShapeModel::contrastLowUsed/HighUsed/minSizeUsed/minContrastUsed`
   （[shapeMatch.h:164-167](../../src/matching/shapeMatch.h#L164-L167)）。
2. 用当前实现生成 `tests/data/auto_contrast_golden.txt`（内容为
   图像配方、MinContrast、candidate/low/high/ok）。这是**重构回归锁**；
   与 HALCON 的正确性由已有 25 模板 oracle（`doc/matching/HANDOVER.md:194`）
   和 221 套件保证。
3. 在 `estimateAutoContrast` 内加 `SBM_DEBUG` 分段计时
   （gauss / rawSobel / smoothSobel / fcurve / select / stability / high / refine / total），
   只打印不改变结果。
4. 记录基线：
   - `matchTest --selftest`、`vision_tests region`、`ctest` 全绿；
   - `SBM_DEBUG=1 matchTest ...` 的 `candidate/low/high` 与分段耗时；
   - 外部 221 套件与 25 模板 oracle。

**验收**：基线全部通过，golden 文件入库。

### 阶段 1：拆分文件（纯搬运，不改算法）

- 新建 `matchInternal.h` / `autoContrast.cpp`，按 §2.2 迁移。
- `acThinMask` 与 `thinMaskDispatch` 合并为 `thinMaskHalcon`。
- `shapeMatch.cpp` 删除 ac 区（保留 `EdgeParams`、`edgeMaskQuantized` 等
  find 路径代码）。
- CMake 接入。

**验收**：编译；`--ac-selftest` 与基线逐值一致；`SBM_DEBUG` 日志逐行 diff；
`matchTest --selftest`、`vision_tests region`、`ctest` 全绿。

**风险**：低。注意 `sbmDebug` 与 `kOmpDynamicOff` 的静态初始化，
跨 TU 无顺序依赖（都在 main 前完成）。

### 阶段 2：Q16 高斯原语

- 实现 `hv::gaussSmoothQ16`，替换 `acGaussSmooth`。
- 横向 int32 + 纵向 int64 + 两遍 OpenMP；统一 reflect-101 下标；极小图保护。
- `edge_ops_test.cpp` 增加标量参考实现，测试 CV_8U 随机图、常量、冲激、
  `1×N`、`N×1`、`2×2`，逐像素比较 CV_32S。

**验收**：参考测试全过；`--ac-selftest` 逐值不变。

**预期**：高斯本身 2-4×（OpenMP），内存降一半（横向缓冲 int64→int32）。

### 阶段 3：整数 Sobel + 量化 NMS 原语

- 实现 `hv::sobelGradientsInt` / `hv::nmsQuantizedInt`，替换
  `acGradients` / `acNms`。
- Sobel：只算内部 + 最外圈置 0；CV_8U 16 位 AVX2、CV_32S 32 位 AVX2；
  double sqrt 精确幅值；OpenMP 按行。
- NMS：去掉 `tv()`；AVX2 方向判定与邻居 blend；OpenMP 按行；
  `omp_in_parallel()` 时串行。
- `edge_ops_test.cpp` 增加：
  - Sobel 标量参考，随机 CV_8U/CV_32S、边界尺寸；
  - NMS 带 `tv` 的标量参考，随机 `gx,gy ∈ [-255,255]`，
    阈值 `{0,1,2,17,128,255,360}`，逐字节比较掩膜。

**验收**：参考测试全过；`--ac-selftest` 逐值不变；
`SBM_DUMP_ACF` 的 PGM 与基线逐像素一致。

**预期**：Sobel 4-8×；NMS 3-6×（原语层面）。

### 阶段 4：F 曲线按阈值分块并行

- 先生成采样下标序列 `i = 0,2,4,...`（`i*scale <= maxS && i <= 255`）。
- 以块大小 `K` 并行求值（NMS → clip domain → count → thin → fragmentation），
  结果写入块内数组；**串行**按原顺序扫描，遇到第一个空区域立即截断，
  之前的非空项按原顺序 push 到 `cts/cfs/cas/cns`，`lastEven` 取最后 push 的 `i`。
- `K` 自适应：`min(线程数, 8)`，再按内存预算
  `128MB / (每阈值约 4N 字节)` 收紧；小 ROI 或 `SBM_DEBUG` / `SBM_DUMP_ACF`
  时 `K=1`（保证日志/dump 顺序）。
- 每个 worker 槽位复用 NMS/thin/D/labels 缓冲（`AcWorker`）。

**为什么逐值一致**：求值是纯函数；并行只影响"何时算"，不影响"算什么"；
所有 break / push / lastEven 都在串行扫描阶段按原顺序执行；多算的尾部项被丢弃。

**验收**：`--ac-selftest` 全过；`OMP_NUM_THREADS=1/2/8/16` 结果一致；
`SBM_DEBUG` 串行日志与并行结果一致。

**预期**：acEstimate 最大单项，通常 2-4×（8 核）。

### 阶段 5：dilate / CCL / 计数 / 缓存与内存

- `acDilate3` → `cv::dilate(candReg, candDil, getStructuringElement(MORPH_RECT,{3,3}),
  Point(-1,-1), 1, BORDER_CONSTANT, Scalar(0))`。
- `acFragmentation` 的 DFS → `cv::connectedComponentsWithStats(D, labels, stats,
  centroids, 8, CV_32S, cv::CCL_SAUF)`；`ncomp = N-1`；
  `L += floor(pow(area,1.25)+0.5)`。
- `acSymDiffScore`：`candDil` 的 `countNonZero` 预计算一次；对称差用
  `bitwise_xor + countNonZero`（或 AVX2 字节比较 + popcnt），不再分配临时 Mat。
- 缓存：
  - 删除扫描阶段的 `regCache`（每个 t 只访问一次，缓存只增内存）；
    只保留显式 `lowReg` 与细化阶段必要的少量按值结果。
  - 直方图回退 `areaCache` 改为 `std::vector<int>(256, -1)`。
  - `hArea/hF` 用实际阈值上界定长，修复 `low > 255` 时的潜在越界。
- 内存：删除 `grayI`（Sobel 直接吃 CV_8U）；`sm`、平滑梯度、候选掩膜在
  不再需要时 `release()`；横向缓冲已是 int32。

**验收**：`edge_ops_test.cpp` 增加
- 旧 `acDilate3` 参考 vs `cv::dilate`（随机 0/1 掩膜、`1×N`）；
- 旧 DFS 参考 vs CCL（含对角连通、空掩膜），比较 ncomp / L / F 位模式。

`--ac-selftest` 逐值不变；大模板内存峰值记录。

**预期**：再快 1.2-2×；内存峰值显著下降。

### 阶段 6：稳定性 / 高阈值 / 细化扫描块并行

统一模式：**块内并行求值，块外串行应用原状态机**。

- 稳定性扫描：块内并行算 `scoreAt(t)`，串行应用 `best/bestT`、0.9 早停、
  `scores` 写入；第二趟 ±2 精化相同；0.99 回溯与下扫保持串行。
- 高阈值扫描：块内并行算 `hystAt(t)=(area,F)`，串行应用 `area0/runMinF/lastT`、
  `hArea/hF` 写入、1.08/0.95 早停；回退与复验同样处理。
- 低阈值细化：块内并行算 `regionAt(t)` 的 thin 与 `hysteresis+F`，
  串行应用 `fminC/lowOut` 与 1.1 早停。

**为什么逐值一致**：`scoreAt/hystAt/refinedF` 均为纯函数；所有比较、更新、
早停都在串行阶段按原顺序执行；块预计算不写任何共享状态。

**验收**：`SBM_DEBUG=1` 的每个 t 的 score/F 日志与基线逐行 diff；
`OMP_NUM_THREADS` 1/2/8/16 一致；221 套件逐案例 A/B 相同。

**风险**：中。状态机分支多，必须逐行对照旧代码；建议每个扫描单独提交。

### 阶段 7：文档与收尾

- `doc/todo.md`：第 1 条标记完成，列出新 API、测试命令、前后耗时。
- `doc/matching/todo.md`：第 6 条标注 auto-Contrast 已抽出，create/find 其余待拆。
- `README.md`：目录树、Filters 算子表、测试子命令、CTest 数量。
- `doc/matching/HANDOVER.md` / `HALCON_GAP_AND_SPEEDUP.md`：
  记录建模耗时前后对比、原语 A/B、find 未变的证据。
- `doc/matching/SHAPEMATCH_ALGORITHM.md`：更新 acEstimate 源码位置与阶段图。

### 暂不做（记录为后续）

- **domain boundingRect 裁剪**：收益仅在 `params.roi` 远小于模板图时明显；
  当前典型用法是模板图本身已裁好，收益接近 0，而边界等价性风险高。
- 把梯度平面压成 CV_16S/CV_16U。
- `createShapeModelImpl` / `findShapeModelImpl` 的进一步拆分（另立任务）。

---

## 四、关键等价性证明（实现时写进注释）

### 4.1 `tv()` 可删除

进入邻居比较的像素满足 `v = mag[c] >= thr`（否则已 `continue`）。
`tv(x) = x >= thr ? x : 0`：

- 若邻居 `x >= thr`：`tv(x) = x`，比较不变。
- 若邻居 `x < thr`：`tv(x)=0`，且 `0 <= v` 恒真；改用 `x` 后
  `x < thr <= v`，`x <= v` 也恒真。两侧结果相同。
- `thr <= 0`（含 0）时，`mag = floor(sqrt(...)) >= 0 >= thr`，`tv` 是恒等。

因此删除 `tv`、只保留 `if (mag[c] < thr) continue;` 逐像素等价。

### 4.2 NMS 方向判定

```text
base   = 1024 * max(|gx|, |gy|)
dplus  = 724 * |gx + gy|
dminus = 724 * |gx - gy|
v29    = max(base, dplus)
dir = 1 if dplus > base
dir = 3 if dminus > v29        // 覆盖 dir=1
dir = 2 if dir==0 && |gy| > |gx|
```

等价布尔形式：`m1 = dplus>base`，`m3 = dminus>max(base,dplus)`，
`m2 = !m1 && !m3 && |gy|>|gx|`，否则 `m0`。SIMD 用这套掩码做 blend。

### 4.3 高斯横向 int32 不溢出

`k0*left + k1*mid + k0*right <= (15808+33920+15808)*255 = 65536*255 =
16,711,680 < 2^31`。纵向三项各 `<= 15808*16,711,680 ≈ 2.64e11`，
合计 `< 3.1e11 < 2^63`。

### 4.4 `cv::dilate` 等价

输入严格 0/1。3×3 max 在 0/1 上就是布尔 OR；`BORDER_CONSTANT` 值为 0 时，
图外邻居不改变 max；与当前"越界跳过"的 crop 语义逐字节相同。

### 4.5 CCL 等价

`D` 只在 `r=1..rows-2, c=1..cols-2` 置 1，8 连通标号与 DFS 相同；
`ncomp = maxLabel`，每个分量的 `stats.area` 与 DFS 计数相同。
`L` 的每项是整数值 double，部分和远小于 2^53，求和顺序（CCL 标签顺序）
不影响位模式；`F = ncomp / L` 因此逐位一致。

### 4.6 块并行的顺序语义

每个求值函数只读输入；并行块不写 `scores/hArea/hF/lowOut/high/best`；
串行阶段按原顺序执行所有 break、比较和写入。因此结果与串行实现逐位相同。

---

## 五、测试与验收

### 5.1 新增测试

- `vision_tests edge --selftest`（`tests/edge_ops_test.cpp`）：
  - `gaussSmoothQ16` vs 标量参考（随机/极小图）；
  - `sobelGradientsInt` vs 标量参考（CV_8U / CV_32S，随机尺寸与边界）；
  - `nmsQuantizedInt` vs 带 `tv` 的标量参考（阈值 0 与正阈值）。
- `matchTest --ac-selftest`：固定合成图的
  `candidate/low/high/minSize/minContrast` 与
  `tests/data/auto_contrast_golden.txt` 精确比较。
- `matchTest --ac-emit <file>`：更新 golden（人工审查后入库）。
- `matchTest --ac-image <path>`：打印真实图的 `candidate/low/high`，
  便于与 25 模板 oracle 对照。

### 5.2 每次提交必跑

```bat
cmake --build build --config Release
build\bin\Release\vision_tests.exe region
build\bin\Release\vision_tests.exe edge --selftest
build\bin\Release\matchTest.exe --selftest
build\bin\Release\matchTest.exe --ac-selftest
ctest --test-dir build -C Release --output-on-failure
```

### 5.3 涉及建模行为的阶段（2/4/5/6）额外跑

- 外部 221 套件：`python tools/halcon_ref/compare_all.py --all`
  （基线：cases 221，ok/warn/fail 169/20/32，matched 463，accurate 425，
  见 `doc/matching/HANDOVER.md:345-346`）。
- 25 模板 auto-Contrast oracle：要求 25/25 逐值一致
  （`doc/matching/HANDOVER.md:194`）。
- `SBM_DEBUG=1` 的每阈值 score/F 日志与改动前逐行 diff。
- `OMP_NUM_THREADS=1/2/8/16` 结果一致。

### 5.4 find 不受影响的证据

本任务不改 find 路径；每个阶段用 Dst10/Src10 的 find 时间做 A/B，
只允许噪声范围内波动。若 `edgeMaskQuantized`/`sobelBoth` 被任何"去重"
触及，必须单独提交并证明 Dst10 无回退，否则回滚。

---

## 六、风险与回滚

| 风险 | 等级 | 缓解 |
|---|---|---|
| 并行化改变数值 | 中 | 块内只求值、块外串行应用；golden + 多线程数 A/B |
| NMS 去 `tv` 有隐藏语义 | 低 | 已给出逐像素证明；测试用带 `tv` 的标量参考全量对拍 |
| SIMD 幅值/移位不一致 | 中 | 全部输出与标量参考逐位比较；不用整数近似 sqrt |
| `cv::dilate` 输入非 0/1 | 低 | 生产者只有 `thinMaskHalcon`；测试覆盖随机 0/1 与 `1×N` |
| CCL 改变 F 的末位 | 低 | ncomp/L/F 位模式对拍；若不一致保留 DFS |
| 嵌套 OpenMP 过订阅 | 中 | 原语检测 `omp_in_parallel()`；`SBM_DEBUG` 强制串行 |
| 拆分文件后静态初始化顺序 | 低 | `sbmDebug`/`omp_set_dynamic` 在各自 TU 内初始化，main 前完成 |

回滚策略：阶段 1-3 是纯搬运/替换，按文件回滚；阶段 4/6 的并行化各用
一个提交，保留 `kAcSerial` 内部开关（默认关闭，仅调试用），出问题即回退到串行。

---

## 七、实施顺序（收益 / 风险 / 工作量）

| 顺序 | 阶段 | 收益 | 风险 | 工作量 |
|---|---|---|---|---|
| 1 | 0 基线 + golden | 建立证据链 | 低 | 0.5-1 天 |
| 2 | 1 拆分 autoContrast + 合并 thin | 可维护性，后续前提 | 低 | 1 天 |
| 3 | 2 Q16 高斯原语 | 2-4× 高斯，内存减半 | 低 | 0.5-1 天 |
| 4 | 3 Sobel + NMS 原语 | 4-8× / 3-6× | 中 | 1-1.5 天 |
| 5 | 4 F 曲线块并行 | acEstimate 2-4× | 中 | 1-2 天 |
| 6 | 5 dilate/CCL/计数/内存 | 1.2-2×，内存有界 | 低-中 | 0.5-1 天 |
| 7 | 6 扫描块并行 | 剩余扫描 1.5-3× | 中 | 1-2 天 |
| 8 | 7 文档 | — | 低 | 0.5 天 |

**建议先完成 1-4**（低风险、收益确定），再决定是否继续 5-6。

---

## 八、关键文件

- `src/filter/edge_ops.h/.cpp`（新建，`hv::gaussSmoothQ16` /
  `sobelGradientsInt` / `nmsQuantizedInt`）
- `src/matching/matchInternal.h`、`src/matching/autoContrast.cpp`
  （新建，auto-Contrast 全流程）
- `src/matching/shapeMatch.cpp`（删除 ac 区；调用点 4126-4127；
  合并 `thinMaskDispatch` 2647-2655）
- `src/matching/shapeMatch.h`（不改公共 API）
- `src/CMakeLists.txt`、`src/matching/CMakeLists.txt`（接入新源文件）
- `tests/edge_ops_test.cpp`（新建）、`tests/test_main.cpp`（`edge` 子命令）
- `tests/matching/matchTest.cpp`（`--ac-selftest` / `--ac-emit` / `--ac-image`）
- `tests/CMakeLists.txt`、顶层 `CMakeLists.txt`（CTest 注册）
- `tests/data/auto_contrast_golden.txt`（新建回归锁）
- 文档：`doc/todo.md`、`doc/matching/todo.md`、`README.md`、
  `doc/matching/HANDOVER.md`、`doc/matching/HALCON_GAP_AND_SPEEDUP.md`、
  `doc/matching/SHAPEMATCH_ALGORITHM.md`
