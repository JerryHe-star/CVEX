# Shape Model 公开算子先行复刻与内部对照计划

> 状态：A1/A3 已完成；A2 的 gauss/deriche1、A4 的 sobel/shen（阶跃）已完成；
> deriche2 与 lines_gauss 的线模型仍未闭环。2026-11-18。
> 关联：`doc/todo.md`、`doc/matching/PLAN_AC_PRIMITIVES.md`（内部优化计划，暂缓）。

## 2026-11-18 实施结果（覆盖本计划 A 阶段）

| 项 | 状态 | 实现 / 证据 |
|---|---|---|
| A1 gauss_filter 3/5/7/9/11 | **完成** | `src/filter/gauss_filter.cpp`：0.25 量化核（和 256）、两遍不取整、最后一次 `(s+2^19)>>20`、reflect-101。256×256 随机图 + 多尺寸冲激 + 常量图 0 误差。 |
| A2 smooth_image gauss | **完成** | `src/filter/smooth_image.cpp`：`info_smooth` 的 1/1024 整数核（标准 Alpha 查表），两遍整数累加。SMOOTH2 golden 通过。 |
| A2 smooth_image deriche1 | **完成（除边界级个别像素）** | `(1+α|d|)e^{-α|d|}` 前后向递推 + reflect-101 填充；9×9 冲激/常量逐值通过，64×64 随机图 0-10 个边界像素差。 |
| A2 smooth_image deriche2 | **未闭环** | 2D 可分离核已确认，但边界/递推未定；调用明确抛 `invalid_argument`。 |
| A3 genContoursSkeletonXld | **完成** | `src/region/contour_skeleton.*`；大 T/小 T、ops4 SKEL、Length 过滤通过；建模链已改调公开 API，`matchTest --selftest` 通过。 |
| A4 edges_sub_pix 全部 filter | **大部分完成** | `src/filter/edges_sub_pix.cpp`：滤波 → 沿梯度 NMS → 滞后 → 链化 → 抛物线亚像素 → 对角步插中点。阶跃 8 种 filter 均 12 点、col≈5.5（sobel/shen/mshen 逐点一致，其余 <5e-3 px）；高斯斑 shen 1 条 21 点闭合链，12 个 NMS 唯一像素与 HALCON 完全一致，循环对齐最大误差 < 0.16 px。canny/deriche/lanser 为近似滤波。剩余：高斯斑 sobel 的 20 条碎片链（当前 1 链 21 点）。附带把建模链的 `edgeMaskQuantized` 抽到 `src/filter/edge_mask_quantized.*`，`shapeMatch.cpp` 改为 `hv::` 调用。 |
| A5 estimate_noise least_squares/mean | **近似完成** | `shapeMatch.cpp` 的 `selectHomogeneous/leastSquaresSigma/meanSigma`；按 CIPNoise.c 的梯度百分位选区：least_squares 3×3 平面拟合残差（探针误差 <2%），mean 选区腐蚀+均值滤波（Percent=10 接近，25/50 仍有偏差）。不再返回 `UnsupportedMethod`。 |
| 额外：threshold_sub_pix | **完成** | `src/region/threshold_sub_pix.*`；阶跃 12 点、BLOB 25 点闭合轮廓逐点一致。 |
| 额外：local_max/min_sub_pix | **完成（容差）** | `src/region/local_extrema.*`；整数极值 + 平台合并 + facet/gauss 二次拟合。BLOB 位置差 facet < 1e-2 px、gauss < 2e-3 px。 |
| 额外：lines_gauss | **大部分完成** | `src/filter/lines_gauss.cpp`：Hessian 特征值脊线 + NMS + bar-shaped 四次多项式宽度判据 + 滞后 + 链化。阶跃 0 条（HALCON 0）；高斯斑 10 链/42 点 vs HALCON 44 点，44/44 在 0.5px 内。剩余：parabolic/gaussian 模型、宽度属性输出、链分组近似。 |

测试入口：`vision_tests region`（golden 在 `tests/data/subpix_golden.txt`、
`tests/data/gauss_random_golden.txt`）；`matchTest --selftest` 验证建模链替换。

## 0. 为什么要先做这一轮

`acEstimate / acGaussSmooth / acGradients / acNms / acDilate3` 这些函数是
HALCON shape model 建模链的内部实现，目前没有公开 HALCON 算子可直接对照。
在优化或重构它们之前，先把 **HALCON 已公开、且语义相近的算子**逐值复刻出来，
建立"公共基准"，才能回答两个问题：

1. 内部函数是不是就是在复刻某个公开算子？如果是，可以直接复用公开实现。
2. 如果不是，差异在哪里？保留内部实现，并把差异写成证据。

顺序：**A 公开算子复刻 → B 内部/公开对照 → C 按结论更新并执行内部优化**。
每一轮只做一件事，每步都要有 golden 或 A-B 证据，不用"看起来更合理"替代
HALCON 语义。

数值约束：所有算子按 HALCON 20.11 逐值/逐点对齐；中间量与最终结果都要能
逐像素/逐点比较。证据等级沿用仓库约定：【反编译】/【探针】/【golden】/【A-B】。

---

## A. 公开算子复刻

### A1. `gauss_filter` Size 9/11 边界分支（收尾）

**现状**（`doc/halcon_filters_golden.md` §3.2）

- 实现：`src/filter/gauss_filter.{h,cpp}`，只支持 3/5/7。
- 核已由 17×17 冲激拟合：
  - 9：`[9,15,30,44,50,44,30,15,9]`（和 246），四舍五入；
  - 11：`[7,12,20,29,36,40,36,29,20,12,7]`（和 248），四舍五入。
- 放回 9×9 冲激后：Size 9 有 **20/81** 格差异，Size 11 有 **4/81** 格差异，
  全部在边界 → 只剩边界规则未定。
- golden：`tests/data/filters_golden.txt` 的 `GAUSSFILTER 9/11` 段。
- 测试目前主动跳过 9/11：`tests/region_test.cpp:1776`。

**工作**

1. 读 HALCON 20.11 反编译树 `CIPGauss.c` 的边界分支，确认 9/11 的
   实际复制规则（mirror-101 / mirror-100 / clamp / 按核大小的分段规则）。
   外部路径见 `doc/halcon_edges_noise_dist_skeleton_trans.md` 的复现命令。
2. 把 9/11 核加入 `src/filter/gauss_filter.cpp:22-26` 的 `kKernels`，
   确认两遍舍入标志（当前假设两遍都四舍五入）。
3. 若边界规则随核大小变化，在 `mirror()` 外增加按 Size 的分支，不要改
   3/5/7 的已有路径。
4. 扩展 `gaussFilterGoldenTest` 接受 9/11（`tests/region_test.cpp:1776`），
   保留 3/5/7 的 81/81。
5. 额外用 17×17 冲激回归一次（核不触边），确认核本身没变。

**验收**

- `vision_tests region` 中 `gauss_filter.k9` / `k11` 81/81 PASS；
- 3/5/7 仍 81/81；
- 4/15/17 仍按 3022 抛错。

**风险**：低。边界规则可能依赖图像尺寸；用 9×9 + 17×17 双测试覆盖。

**文件**：`src/filter/gauss_filter.{h,cpp}`、`tests/region_test.cpp`；
golden 只读。

---

### A2. `smooth_image`（gauss / deriche1 / deriche2）

**现状**（`doc/halcon_filters_golden.md` §1、§3.3）

- 未实现。
- 真实签名：`smooth_image(Image, ImageSmooth, Mode, Sigma)`。
- 20.11 只接受 `gauss` / `deriche1` / `deriche2`；
  `mean` / `lanser1` / `lanser2` / `median` → **1301**；`Sigma=0` → **1201**。
- golden 已备：`tests/data/filters_golden.txt` 的 `SMOOTH2` 段，
  9×9 冲激、`sigma=1.5`、byte：
  - `gauss`：5×5 支撑，中心 19；
  - `deriche1`：5×5 支撑，中心 35，边界已出现非零；
  - `deriche2`：3×3 十字，中心 136。
- 注意 deriche 递归滤波对边界截断非常敏感：`edges_sub_pix` 探针里
  `deriche2` 在理想阶跃上得到 15.501241 而不是 15.5
  （`doc/halcon_edges_noise_dist_skeleton_trans.md` §4.2），说明边界条件
  必须逐位对齐，不能只对齐内部公式。

**工作**

1. 新建 `src/filter/smooth_image.h/.cpp`：
   ```cpp
   namespace hv {
   // HALCON smooth_image：Mode ∈ {"gauss","deriche1","deriche2"}，
   // Sigma > 0。当前只实现 byte 输入/输出（golden 口径）。
   Image smoothImage(const Image& src, const std::string& mode, double sigma);
   }
   ```
2. `gauss`：从反编译（`CIPSmooth.c` / `CIPGauss.c`）取 sigma → 核的
   生成规则、定点/浮点舍入、边界复制规则；先对齐 `sigma=1.5`。
3. `deriche1` / `deriche2`：取递归系数（alpha 相关）与左右/上下边界的
   初始化/截断规则；分别对齐 SMOOTH2 的 81 格。
4. 错误码：Mode 非法 → 1301；Sigma=0 → 1201；非 byte 输入先抛
   `invalid_argument` 并注明"未验证"，不要给猜测实现。
5. 在 `tests/region_test.cpp` 增加 SMOOTH2 段解析，按
   `gauss/deriche1/deriche2` 三组对拍。
6. 用 HALCON 探针补几个 sigma（例如 0.5 / 1.0 / 2.0 / 3.0）再扩 golden；
   在补到 golden 之前，不对外宣称支持任意 sigma。

**验收**

- SMOOTH2 三组 81/81；
- 非法 Mode / Sigma=0 的错误码正确；
- 新增 sigma 的探针 golden 全过（若有条件跑 HALCON 探针）。

**风险**：中。deriche 的递归边界容易差 1 LSB；先做内部公式，再用 9×9
冲激逐步定位边界项，不要整体重写。

**文件**：新建 `src/filter/smooth_image.{h,cpp}`；`src/CMakeLists.txt`；
`tests/region_test.cpp`；golden 只读。

---

### A3. `gen_contours_skeleton_xld`（把已验证的内联链走法公开）

**现状**（`doc/halcon_edges_noise_dist_skeleton_trans.md` §3）

- 建模链里已经复刻过，且用 HALCON 的 `gen_contours_skeleton_xld`
  在 pcb_focus / 合成圆 / 直线 / 十字上逐点对拍：
  L0 114 条链逐点顺序全等。
- 代码位置：
  - 预处理 `preprocessXldSkeleton`：`src/matching/shapeMatch.cpp:2797`
    （文档旧行号 2703）；
  - junction 模板：`src/matching/shapeMatch.cpp:3112-3141`；
  - 链走法：`src/matching/shapeMatch.cpp:3110-3310` 起。
- 目前只产出 `std::vector<std::vector<cv::Point>>`，没有
  `hv::Region` / `hv::XldCont` 接口。
- 参数语义【反编译 + 探针】：
  - `Length` 必须 `> 0`，否则 1302；
  - `Mode` 20.11 只接受 `'filter'`，`'nofilter'`/`'no_filter'` 都返回 1302；
  - `Length` 是每条输出轮廓的最少点数（严格小于则丢弃），不是总长度；
  - 分叉点重复包含在每条分支里；分支顺序 = 分支起点的扫描序。
- golden：`tests/data/ops4_golden.txt` 的 `SKEL` 段（3 条链 / 32 点，
  `len=2/5/8`）；T 形骨架的 `Length` 过滤语义见文档 §3.2。

**工作**

1. 新建 `src/region/contour_skeleton.h/.cpp`：
   ```cpp
   namespace hv {
   // HALCON gen_contours_skeleton_xld(Skeleton, Contours, Length, Mode)。
   // skeleton：1 像素宽区域；输出 XLD 的 x=col、y=row。
   // Length > 0；Mode 只接受 "filter"。
   std::vector<XldCont> genContoursSkeletonXld(const Region& skeleton,
                                               int length,
                                               const std::string& mode = "filter");
   }
   ```
2. 把 `preprocessXldSkeleton`、junction 模板、链走法**原样**迁移；
   不修改走法规则（包括"棒棒糖环"防御和并列方向取索引大者的规则），
   只把输入从 `cv::Mat` 换成 `Region::toMask` / 游程遍历，输出从
   `cv::Point(row,col)` 换成 `XldCont(x=col,y=row)`。
3. 参数校验与 `Length` 过滤放在公开入口；分叉重复点语义按文档 §3.2。
4. 测试：
   - 新增 `vision_tests region` 的 `SKEL` 段或独立 `xld` 子命令，
     读 `ops4_golden.txt` 的 `SKEL`；
   - 增加 T 形骨架合成用例：`len=1` → 3 条（6/4/5 点），
     `len=5` → 2 条（4 点的下臂被过滤）；
   - 比较轮廓数、点数、首点/末点、点序。
5. 通过后，把 `extractEdgesHalcon`（`shapeMatch.cpp:3026` 之后）的内联
   链走法替换为 `hv::genContoursSkeletonXld`；保持 `thin` 不被就地修改
   （公开 API 内部复制并预处理）。
6. 替换后跑 `matchTest --selftest` 与 221 套件，要求逐案例结果不变。

**验收**

- SKEL golden 完全一致；
- T 形 `Length` 过滤表一致；
- 替换建模链后 221 套件 A/B 0 差异。

**风险**：低-中。迁移代码本身已验证；主要风险是坐标约定（row/col 与
x/y）和 `thin` 就地修改的生命周期。用点序 golden 锁住。

**文件**：新建 `src/region/contour_skeleton.{h,cpp}`；
`src/CMakeLists.txt`；`src/matching/shapeMatch.cpp`；
`tests/region_test.cpp` 或新 `tests/xld_test.cpp`。

---

### A4. `edges_sub_pix`（先做 sobel / shen）

**现状**（`doc/halcon_edges_noise_dist_skeleton_trans.md` §4）

- 未实现。
- Filter 文法【反编译 + 探针】：
  ```text
  [ m ] <deriche1|deriche2|lanser1|lanser2|shen|canny|sobel> [ _junctions ]
  ```
  `foerstner` / 空串 → 1301。
- 工作函数是 `sub_180EB5320`（RVA `0x0EB5320`，size `0x3240`，
  `CIPEdgeSub.c:21284`），内部是"按 filter 选核 → 整幅滤波 → NMS →
  Low/High 滞后 → 亚像素插值 → 链化"的单体实现，没有可复用的公开子算子。
- 亚像素语义【探针】：竖直阶跃 50→200，边界在 col 15|16 之间，
  canny/deriche1/lanser1/lanser2/sobel/shen/mshen 都得到 **15.500000**；
  deriche2 得到 15.501241（边界递归导致）。
- 轮廓起点在 `row=31`（最后一行），走向由下往上，点序必须一致。
- golden：`tests/data/ops4_golden.txt` 的 `EDGES` 段：
  `sobel contours=41 points=431`、`shen contours=25 points=390`，
  还有 canny/deriche/lanser/mshen/junctions 的对照项。
- 文档明确建议：先做 `sobel/shen`（3×3/5×5，容易对齐），
  再做 Deriche/Lanser 递归（注意边界截断）。

**工作**

1. 新建 `src/filter/edges_sub_pix.h/.cpp`：
   ```cpp
   namespace hv {
   // HALCON edges_sub_pix(Image : Edges : Filter, Alpha, Low, High)。
   // 先支持 "sobel"/"shen"；其余 filter 返回未实现（不猜）。
   std::vector<XldCont> edgesSubPix(const Image& src, const std::string& filter,
                                    double alpha, int low, int high);
   }
   ```
2. 先实现完整文法解析（`m` 前缀、`_junctions` 后缀），使非法输入返回
   1301；未实现的合法 filter 返回"未实现"状态，不要 fallback 到 sobel。
3. 从 `sub_180EB5320` / `CIPEdgeSub.c` 读 sobel 3×3、shen 5×5 的核构造，
   以及 `Alpha` 对这两个 filter 是否参与（探针 alpha=1）。
4. NMS：确认是 4 方向量化还是 8 邻域比较；确认幅值是否 `floor`/uint16
   截断；确认最外圈行为。
5. 滞后：`Low/High` 的种子与生长规则；与 `edgeMaskQuantized` 的
   `low/high/minMag` 语义逐条对照，但不要假定相同。
6. 亚像素：在 NMS 保留点上沿梯度方向做抛物线/线性插值，目标是竖直阶跃
   **15.5**；点序与起点按 golden。
7. 链化：优先复用 A3 的骨架链走法；若 `edges_sub_pix` 的链化规则不同，
   以 golden 的首点/点序为准。
8. 测试：读 `EDGES sobel` / `EDGES shen` 段，比较轮廓数、总点数、
   每条链的首点/中点/末点；再加竖直阶跃 15.5 用例。

**验收**

- `EDGES sobel` / `EDGES shen` 的 contours/points 与 golden 完全一致；
- 竖直阶跃亚像素位置 15.500000；
- 点序与起点一致。

**风险**：高。`sub_180EB5320` 有 1283 行伪代码，7 种 filter 的核与边界
规则都要逐行确认。建议在 A1-A3 完成后做；如果 sobel/shen 无法在合理
时间内逐行闭环，先交付"参数解析 + 明确未实现"，不要给猜测版本。

**文件**：新建 `src/filter/edges_sub_pix.{h,cpp}`；`src/CMakeLists.txt`；
测试文件；golden 只读。

---

### A5. `estimate_noise` 的 least_squares / mean（补齐两支）

**现状**（`doc/halcon_edges_noise_dist_skeleton_trans.md` §5.3）

- `foerstner` / `immerkaer` 已与 HALCON 逐位一致；
- `least_squares` / `mean` 当前在
  `src/matching/shapeMatch.cpp:8614-8655` 直接返回
  `NoiseStatus::UnsupportedMethod`；
- golden 已备：`tests/data/ops4_golden.txt:303-314`，
  4 种方法 × Percent 10/25/50，其中 least_squares 25/50 与 mean 50
  随 Percent 变化，是核对 `Percent` 语义的关键。
- 公开 API 已存在：`match::shapeMatch::EstimateNoise`，但没有 `hv::` 版本。

**工作**

1. 从 `IPEstimateNoise` / `sub_181114CA0` 读 least_squares / mean 两支的
   公式与 `Percent` 的使用方式（重点：为什么 least_squares 在 25→50 变化，
   mean 在 50 才变化）。
2. 在 `EstimateNoise` 中实现两支，保持 `Percent` 校验
   `1 < Percent <= 50`（1302）。
3. 用 NOISE golden 12 行对拍；再补几个 Percent 值（若有探针）。
4. 后续可把 `EstimateNoise` 抽成 `hv::estimateNoise(Image, Method, Percent)`
   放进 `src/filter/`，与 HALCON 公开算子同名同参；本轮先不强制搬迁。

**验收**

- NOISE 12 行全部一致；
- 非法 Method / Percent 的错误码不变。

**风险**：低-中。公式未展开，但 golden 完整，容易逐值定位。

**文件**：`src/matching/shapeMatch.cpp:8614-8655`；测试文件。

---

### A6. 其他候选（本轮不做，记录）

- `binomial_filter` 矩形掩膜（如 5×3）：HALCON 合法，当前抛
  `invalid_argument`；与 shape model 无关，暂不做。
- `gen_contour_region_xld`、`threshold`、`connection`、`select_shape`、
  `distance_transform`：已实现并有 golden。
- `binomial_filter`/`gauss_filter` 的非 byte 类型：golden 只有 byte，
  不做未经验证的类型扩展。

---

## B. 内部 / 公开对照实验

目的：用 A 阶段复刻的公开算子，逐项判断 shape model 内部函数是否
"就是"某个公开算子。对照结果写入 `doc/matching/OPS_COMPARE.md`。

### B1. 高斯：`acGaussSmooth` vs `gauss_filter` / `smooth_image`

- 同一张 CV_8U 输入（冲激、阶跃、随机图）：
  - `acGaussSmooth(gray)`（Q16，输出 CV_32S）
  - `hv::gaussFilter(img, 3/5/7/9/11)`（byte 输出）
  - `hv::smoothImage(img, "gauss", sigma)`（sigma 网格 0.5..4）
- 比较方式：把 `acGaussSmooth` 的输出按 HALCON 的量化/舍入转回 byte
  再逐像素比较；同时比较未量化的 int 值，报告最大绝对差。
- 预期假设（待验证）：Q16 核 `[15808,33920,15808]` 的 3 点比值对应
  σ≈2.66，而 `gauss_filter(3)` 的核对应 σ≈1.17；两者**很可能不等价**。
  若确实不等价，保留 `acGaussSmooth`，并在文档里记录"不是公开
  `gauss_filter`/`smooth_image` 的等价实现"。
- 若恰好等价于某个 `smooth_image(gauss, σ)`：删除 `acGaussSmooth`，
  改调公开实现（后续优化计划相应简化）。

### B2. 梯度 + NMS：`acGradients` / `acNms` vs `edges_sub_pix`

- `edges_sub_pix` 不暴露中间梯度/NMS 平面，因此分两层：
  1. 若 HALCON 探针能 dump 中间量（阈值/NMS 掩膜），逐像素比较；
  2. 否则比较最终轮廓：在模板图上用与建模一致的 Low/High 调
     `edges_sub_pix('sobel')` / `('shen')`，与
     `extractEdgesHalcon` 的链数/点数/点序比较。
- 预期假设（待验证）：`acNms` 是 4 方向整数量化 NMS，
  `edges_sub_pix` 的 NMS 可能是 8 邻域/浮点规则；很可能**不等价**。
  不等价就保留 `acNms`，并说明"公开算子不能替代内部 HALCON 私有 NMS"。

### B3. 细化 + 链化：`thinMaskHalcon` vs `gen_contours_skeleton_xld`

- 输入同一 region：
  - 内部：`thinMaskHalcon`（IPThinning）→ 链走法；
  - 公开：`hv::genContoursSkeletonXld(skeleton, length, "filter")`。
- 比较：链数、点数、首末点、点序；重点确认公开算子内部是否包含
  同样的填孔/冗余点删除预处理。
- 预期：A3 的迁移来源就是已验证的内联实现，**应当完全一致**；
  若不一致，说明公开算子的预处理/分叉规则与建模链有差异，必须记录下来。

### B4. `extractEdgesHalcon` vs `edges_sub_pix('canny', 1, 20, 40)`

- 直接回答 `doc/matching/todo.md:4`：
  "extractEdgesHalcon 是不是对应 halcon 的 edges_sub_pix(...,'canny',1,20,40)，
  为什么要两次"。
- 对同一模板图，跑内部 `extractEdgesHalcon` 与
  `edges_sub_pix('canny', alpha=1, low=20, high=40)`，比较：
  - 调用一次 vs 内部两次的链数/点数；
  - 点序、亚像素位置；
  - 阈值 `low/high` 的实际语义是否相同。
- 结论写入文档；不要在未对齐前替换建模链。

### B5. auto Contrast：已有 oracle，不重复

- `acEstimate` 的 `low/high` 已由 25 模板 oracle 验证 25/25 逐值一致
  （`doc/matching/HANDOVER.md:194`），本阶段只做回归，不重新推导。

### B6. 对照报告格式

`doc/matching/OPS_COMPARE.md` 每行一项：

| 内部函数 | 公开算子 | 输入 | 是否逐值一致 | 最大差 | 结论 |
|---|---|---|---|---|---|
| `acGaussSmooth` | `gauss_filter(k)` / `smooth_image("gauss",σ)` | ... | 是/否 | ... | 替换/保留 |
| `acGradients`+`acNms` | `edges_sub_pix("sobel"/"shen")` | ... | 是/否 | ... | 替换/保留 |
| `thinMaskHalcon`+链走法 | `genContoursSkeletonXld` | ... | 是/否 | ... | 替换/保留 |

决策规则：
- **逐值一致** → 删除内部实现，改调公开 API；
- **同一算法但不逐值一致** → 保留内部实现，公开算子只作为对照/测试；
- **公开算子缺功能** → 扩展公开算子，不允许在内部再分叉一份。

---

## C. 对照之后更新内部优化计划

`doc/matching/PLAN_AC_PRIMITIVES.md` 是暂缓执行的内部优化/重构计划。
B 阶段完成后，按对照结论修订它：

1. 若 `acGaussSmooth` 等价于某个公开算子 → 删除它，原语下沉计划里
   不再新增 `gaussSmoothQ16`；
2. 若 `acGradients`/`acNms` 与 `edges_sub_pix` 不等价 → 保留
   `sobelGradientsInt` / `nmsQuantizedInt` 的独立实现，并在注释里
   写明"不得用 edges_sub_pix 替代"的理由；
3. A3 的 `genContoursSkeletonXld` 已经完成了原计划中"XLD 链抽离"的一部分，
   原计划阶段 1 的范围相应缩小；
4. 之后才执行原计划的并行化、缓存有界化、内存优化等步骤。

---

## D. 实施顺序与工作量

| 顺序 | 项目 | 收益 | 风险 | 工作量 |
|---|---|---|---|---|
| 1 | A1 gauss_filter 9/11 | 补齐公开算子，3/5/7 不动 | 低 | 0.5 天 |
| 2 | A3 gen_contours_skeleton_xld | 已验证代码公开化，减少 shapeMatch.cpp | 低-中 | 1-1.5 天 |
| 3 | A5 estimate_noise 两支 | 补齐公开算子 | 低-中 | 0.5-1 天 |
| 4 | A2 smooth_image | 新公开算子，为 B1 提供对照 | 中 | 1-2 天 |
| 5 | A4 edges_sub_pix sobel/shen | 新公开算子，为 B2/B4 提供对照 | 高 | 2-4 天 |
| 6 | B1-B4 对照实验 | 决定内部函数是否可替换 | 低 | 1 天 |
| 7 | C 更新内部优化计划 | 减少后续返工 | 低 | 0.5 天 |

建议顺序：**A1 → A3 → A5 → A2 → A4 → B → C**。
A3 先做是因为代码已验证、风险最低，且能立即减少 `shapeMatch.cpp` 的
体积；A4 工作量最大，放在公开算子阶段的最后。

---

## E. 验收命令

```bat
cmake --build build --config Release
build\bin\Release\vision_tests.exe region
build\bin\Release\matchTest.exe --selftest
ctest --test-dir build -C Release --output-on-failure
```

涉及建模链替换（A3 第 5 步）时额外跑：

- 221 套件：`python tools/halcon_ref/compare_all.py --all`
  （基线见 `doc/matching/HANDOVER.md:345-346`）；
- 25 模板 auto-Contrast oracle：要求仍为 25/25；
- `SBM_DEBUG=1` 的 candidate/low/high 与替换前一致。

需要新增 golden 时，按 `doc/halcon_edges_noise_dist_skeleton_trans.md` §7
在外部 HALCON 探针目录重新生成，只把结果复制到
`tests/data/`，不在本仓库链接 HALCON。
