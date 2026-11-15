# HALCON 20.11 形状匹配复刻 —— 交接文档

最后更新：2026-11-15（第五十六轮之后）
适用对象：接手本项目的下一位 AI / 工程师

---

## 0. 一页速览

- **目标**：让 `matching/shapeMatch.cpp` 在 `create_*_shape_model` / `find_*_shape_model`
  上与 HALCON 20.11 **逐像素/逐点/逐分数**一致；每个行为都有反编译或探针证据。
- **当前基线（默认参数，干净构建）**：
  - `matchTest --selftest`：**PASS**
  - 合成真值：**5/5**
  - 221 套件：ok/warn/fail **146/27/48**、error 0；matched **423**、accurate **378**、
    recall **77.76%**、precision **79.51%**、mean pos **0.31px**、angle **1.44°**
  - 1105 bigModel1：**50=50**、37 位置对、角度中位数 **0.000°**、p90 0.309°、
    ≤0.25° 33/37
  - 三套自检审计：scaled **25/25**、aniso **25/25**、角度 **27/27**
- **建模侧评分点表已与 HALCON 对齐**：wire L0 **436/436** 点全部 <8.2e-6px
  （173 点 bit 级相等）、L1 220/220 <4.1e-6px。
- **当前唯一主要缺口**：**find 侧粗候选语义**（同位置多角度假设的 NMS +
  逐层角度映射），见 §6.1。它使 wire 00 丢了 HALCON 的最高分实例。
- **仓库状态**：大量未提交改动（含未跟踪但必需的 `vision/` 目录），**未提交 commit**；
  只有用户明确要求时才提交。

---

## 1. 硬性规则（每次任务都必须遵守）

1. 永远用中文回复用户；最终代码总结先列所有修改文件，再按文件列功能 + 可点击行号。
2. **不许猜参数**。默认值、阈值、取整、坐标约定、步长必须查反编译或用探针实测；
   禁止用分位数/Otsu/固定 stride/经验窗口替代 HALCON 语义。
3. 每个结论标证据等级：`【反编译】`/`【探针】`/`【Oracle】`/`【A/B】`。
4. 行为改动必须过**四关**（顺序固定）：
   `matchTest --selftest` → 合成真值 `verify_ground_truth.py` → 221 套件 →
   1105 对照。少一关都不能改默认。
5. **合成真值优先于 221 指标**：221 的指标可被 0.5px 平移“刷高”。
6. 探针必须环境变量门控、默认不影响结果；**交付前删除临时探针/开关**。
7. 不允许用“扩大窗口 / 候选 bin 加尺度 / 全局启发式”修单个案例；
   修一个坏一个。先定位到具体语义，再全量回归。
8. 保持 HALCON 的数值行为（整数 `>>2`、未精化 rsqrtps、分母恒为 n 等），
   不要用“更精确”的实现替换。
9. commit / push 只在用户明确要求时做。

---

## 2. 资产地图

| 用途 | 路径 |
|---|---|
| 形状匹配实现（create/find） | `D:\Repos\ThirdParty\shape_based_matching\matching\shapeMatch.cpp` |
| 形变匹配 / NCC | `matching\planarDeformMatch.cpp`、`matching\nccMatch.cpp` |
| 区域形态学（IPThinning 等） | `vision\src\morphology\regionMorphology.cpp`（**未跟踪目录，必需**） |
| matchTest CLI | `matching\matchTest.cpp`（含 `--dump-level0`、`SBM_DUMP_LEVELS`） |
| HALCON 安装（探针编译/运行） | `D:\Program Files\MVTec\HALCON-20.11-Steady` |
| 未加壳 halcon.dll 样本 | `D:\Repos\ThirdParty\rea\test2\halcon.dll` |
| IDA 库 | `D:\Repos\ThirdParty\rea\_work\halcon.dll.i64` |
| 反编译树 | `D:\Repos\ThirdParty\rea\_work\halcon_decomp\final` |
| 反编译索引/查找 | 同目录 `INDEX.md`、`index_lines.tsv`、`tools\lookup.sh rva\|func\|str\|op <key>` |
| 已整理的创建侧语义 | `source\hlib\matching\IPFinishShapeModelSub.clean.c/.analysis.md` |
| 流水线/候选/NMS 文档 | `source\hlib\matching\ShapeMatching.pipeline.md`、`matching\HALCON_CANDIDATES_NMS.md` |
| golden 结果 | `tools\halcon_ref\golden_halcon_20_11_all.json`（221 案例） |
| 221 套件 | `tools\halcon_ref\compare_all.py` + `cases_all.py` |
| 1105 对照 | `rea\_work\model_cmp\cmp_1105.py` |
| matchTest 构建脚本 | `rea\_work\noise_probe\build_matchtest_tmp.bat`（**必须绝对路径调用**） |
| 旧探针 | `rea\_work\noise_probe\*`（`dump_pyramid`、`dump_model_points`、`dump_auto_steps`、`candidate_nms_probe`、`ac_probe`…） |
| 建模链探针 | `rea\_work\m12_probe\probe_*`（见 §7） |
| 项目 skill（先读） | `D:\Repos\ThirdParty\rea\.claude\skills\halcon-reverse-engineering\SKILL.md` |
| 轮次记录 | `matching\HALCON_GAP_AND_SPEEDUP.md`（每轮证据/数字，第 54–56 轮最关键） |
| 对照总览 | `matching\HALCON_VS_OURS.md`、`matching\README.md` |

### 测试数据（wire 等）

- wire 原图：`test\铁丝图片\*.bmp`（11 张 5472×3648）。**HALCON/OpenCV 的 ANSI
  接口打不开中文路径**，`tools\halcon_ref\cases_all.py` 会按 0.25× 派生到
  `build\halcon_cases\wire_ascii\wire_00.png … wire_10.png`（1368×912），
  模板 = 第一张降采样图裁 `[325:425, 387:574]` → `wire_single.png`（187×100）。
- 221 套件的 golden 口径：`Contrast='auto'`、`MinContrast=0`（字面值）、
  `NumLevels='auto'`，除非案例的 `extra_args` 另有指定。

---

## 3. 快速上手（命令）

工作目录统一用 `D:\Repos\ThirdParty\shape_based_matching`。

```bash
# 构建（必须用绝对路径；相对路径在 cmd //c 下会找不到脚本）
cmd //c "D:\Repos\ThirdParty\rea\_work\noise_probe\build_matchtest_tmp.bat"

# 四关
./build/Release/matchTest.exe --selftest
python tools/halcon_ref/verify_ground_truth.py
python tools/halcon_ref/compare_all.py --all
python "D:/Repos/ThirdParty/rea/_work/model_cmp/cmp_1105.py" test/1105/bigModel1.png --auto-halcon

# 三套 0.85 自检审计（用 dump_auto_steps.exe，MinContrast=auto 口径的 oracle）
python "D:/Repos/ThirdParty/rea/_work/m12_probe/axis_selfcheck_audit.py" scaled
python "D:/Repos/ThirdParty/rea/_work/m12_probe/axis_selfcheck_audit.py" aniso
python "D:/Repos/ThirdParty/rea/_work/m12_probe/angle_selfcheck_audit.py"
```

单案例（wire 00，360°）：

```bash
./build/Release/matchTest.exe build/halcon_cases/wire_ascii/wire_single.png \
  build/halcon_cases/wire_ascii/wire_00.png --angle-start 0 --angle-extent 360 \
  --min-score 0.3 --num-matches 10 --min-contrast 0
```

点表对拍：

```bash
# 本实现（环境变量门控，已内置在 matchTest）
SBM_DUMP_LEVELS="D:/.../our" ./build/Release/matchTest.exe <tpl> <img> ...
#   输出 our_L0.txt …（每行 row col dRow dCol；相对参考点、已 +0.5）
# HALCON：_work/noise_probe 的 dump_model_points.exe（钩 0x23D7100 的 out40）
#   产物示例：_work/m12_probe/wire_pts/halcondata_L0_1.txt
```

探针编译模板（HALCON C++ 探针）：

```bat
call "D:\Program Files\Microsoft Visual Studio\18\Professional\VC\Auxiliary\Build\vcvars64.bat"
cd /d "%~dp0"
cl /nologo /EHsc /MD /O2 /utf-8 /I"D:\Program Files\MVTec\HALCON-20.11-Steady\include" ^
   /I"D:\Program Files\MVTec\HALCON-20.11-Steady\include\halconcpp" probe.cpp ^
   /Fe:probe.exe /link /LIBPATH:"D:\Program Files\MVTec\HALCON-20.11-Steady\lib\x64-win64" ^
   halconcpp.lib halcon.lib
```

PE 备忘：样本 `test2\halcon.dll` 的 `.text` 文件偏移 = RVA − 0xC00
（例：RVA 0x23D802A → 文件 0x23D742A，已用 capstone 验证）。

---

## 4. 当前实现状态

### 4.1 已逐位/逐区域对齐（按证据强度）

**建模侧（create）**

- 灰度化 `(9797R+19234G+3735B+0x4000)>>15`、金字塔 `(a+b+c+d+2)>>2`/floor：
  35 个调用点 0 差异。
- auto Contrast（`sub_1823EDC80`）：25/25 模板逐值一致；F 曲线、候选生成、
  直方图回退、HRLU2Grey 兜底均已复刻。
- NMS、双阈值段滞后、`IPThinning`（regionMorphology）、XLD 链生成
  （含 HXLDGenCont 两步预处理 / junction / 方向评分）、链采样、LCG 写槽置换：
  `gen_contours_skeleton_xld('filter')` 逐点一致。
- **本轮（第 56 轮）**：`sub_1823D7100` 的**阈值钳位**（low 0→1、high≥low）
  + 第一段过滤（NMS 区按 high/min_size，供 a16 表）+ 第二段过滤（细化区，
  供 XLD/评分表）。wire 点表 L0 436/436 <8.2e-6px、L1 220/220 <4.1e-6px。
- **评分点位置约定（a15）**：`pos = row+0.5 − gr·t`（`|t|≤1.5`，减号），
  与 `sub_1823D9000` 的精确式一起切，缺一不可。
- auto min_size（3% 面积分位，下限 4，逐层 `>>level`）、auto NumLevels
  （IPEstimateShapeModelLevels 距离变换判据）、auto 步长（L0 面积半径
  `acos(1-2/R²)` + 2× 递推 + 整圈量化；0.85 自检整轴减半）。
- 0.85 自检：角度/scale/aniso 三轴默认启用；视图分数与 HALCON 栈帧数组
  逐位相同（cap L4 四值 0.979719/0.977264/0.938662/0.865407）。

**查找侧（find）**

- 层网格 = 模型网格 + `IPComputeLevelRanges` 求交（全圆仅 0 语义 → 索引
  clamp）；实际视角值 = `start + idx*step`。
- 顶层全视角 ScoreMap + 3×3 局部极大；逐层 5×5 位置 + 角度/尺度 ±1；
  每层 NumMatches 分数带配额（0.8/0.9）；最终层空间桶合并；结果级旋转矩形 NMS。
- 亚像素：二次曲面 LSQ（2–5 元）+ 逐轴抛物线兜底；输出与 HALCON 1105 对照
  中位数 0.000°。
- 1105 bigModel1 50=50、37 位置对、≤0.25° 33/37。

### 4.2 未闭环项（按优先级）

1. **find 侧粗候选语义（最高优先级，见 §6.1）**：同位置多角度保留 + 逐层
   角度映射。当前 wire 00 因此丢 H1（0.9813）。
2. 点表残余：wire L2 103/103 中 7 点差 ~1.1px、L3 42 vs 43（6 点 ~1.3px）。
   优先用 `SBM_DUMP_LEVELS` + `dump_model_points` 定位到具体像素/链。
3. `test_scale cap_s090` / `cap_s090_r25`：0 匹配（宽尺度范围）。
4. `U.png` L0：junction 起点分支导致 emitted 链序整体逆序。
5. `pcb L1`：junction 链分组 10/108 组不一致；`pcb L0` 细化掩膜差异。
6. `1105 bigModel2`（37 matched / 33 accurate / 22 extra）、`src_dst Dst10/Dst11`
   的 180° 旋转对称歧义、`brake bike 04/06/07/10` 0 matched（遮挡/尺度）。
7. 无提交的历史改动较多（见 §8）。

---

## 5. 经验与坑（最重要的一节）

### 5.1 HALCON 语义类

- **阈值 0 有两套语义，不能统一**：
  - `sub_1823D7100`（模型点提取）入口把 `a8=0` 钳到 **1**、`a9` 钳到 ≥low
    （IPMatchShape.c:31547-31558）。按 0 走会让平坦像素（norm=0）通过 NMS。
  - auto Contrast 的 F 曲线（`sub_1823F1AE0`，t=0,2,4…）**允许 t=0**；
    IPThresholdToRL/自检视图区域也按 0 语义。
  - 落地时必须“两遍提取”：不钳位一遍供参数估计链，钳位一遍供评分点/轮廓表。
- **同名“模型点”有三张表**：scoring（a15，XLD 链 + stride）、contour（a16，
  细化前 NMS 区 + 0.8 过滤）、XLD 属性表。混用会得出“差 0.7px”的假结论。
- **a15 位置约定**：`row+0.5−gr·t`（减号）且 `|t|≤1.5`；写 out40 时统一 +0.5。
  只换精确公式、不换位置约定会退化（L0 逐位点 355→4）。
- **min_size/high 要过滤两次**：第一次在 NMS 区（供 a16/contour 表，wire=675px），
  第二次在细化区（供 XLD/评分表，wire=654px）。只做一次会产生“过滤了但不是
  同一张表”的错位。
- **auto 参数口径**：`MinContrast=0` 是**字面零**；`'auto'` 才走 IPEstimateNoise。
  `dump_auto_steps.exe` 固定用 MinContrast=auto 创建模型，**不能**拿来当
  golden（MinContrast=0）的 angleStepOut oracle；后者要用 `probe_levelreg`
  （`IPCheckShapeModelParams` 0x23E4620 钩子）。
- **angleStepOut ≠ 查找网格步长**：`dump_auto_steps` 的逐层 `acos` 值只用于
  0.85 自检的减半判定；模型/查找视角网格实测是 **L0 步长的 2× 递推 + 整圈
  量化**（wire：2π/606、2π/303、2π/152、2π/76，candidates.csv 可证）。
  不要贸然切“逐层 acos”网格（selftest 圆会偏 46°）。
- **自检视图区域** = `IPThresholdToRL`（`sub_1823E6500`）的细化区域
  （wire L0=1513），不是提取函数的 654；`levelThin` 用前者的语义。
- **HALCON 索引 1 基**：`select_obj`/`copy_obj`/`GetShapeModelContours` 的
  Level；`HImage(Type, Width, Height)` 的构造顺序。
- **金字塔/Sobel/NMS 细节**：2×2 均值 `(a+b+c+d+2)>>2`、floor 尺寸；
  Sobel 先 `>>2`；NMS 邻域比较读 norm 图（域外=0）；幅值比较用 uint16 截断。

### 5.2 探针 / 反编译类

- **全局函数钩子会混入其他调用者**（第五十五轮的最大教训）：钩 `IPThinning`
  的入口会把 auto Contrast 的 F 扫描、自检视图全部记录进来；当时因此把
  auto Contrast 的 16296→1174 误当成模型提取区域。**必须用调用点钩子**
  （如 `sub_1823D7100` 内 0x23D7CB2）或按调用序号/栈回溯归属。
- 反向确认：想验证“某函数第 N 次调用属于谁”，同时钩入口 + 内部调用点，
  用一个 thread_local 的 `extId` 打标签（`probe_xldin` 的做法）。
- **钩子签名不确定时只读参数、不要回写/解引用**：`HXLDGenCont` 的 HookGen
  曾按错误签名解引用把进程打崩，导致后续 dump 全缺。
- 读调用者栈变量：`char* fr = (char*)_AddressOfReturnAddress() + 8;`（call
  前 RSP），再用汇编确认的栈偏移（本轮 `lo=[fr+0x200]`、`hi=[fr+0x208]`、
  `min_size=[fr+0x458]`、`v173=[fr+0x2f8]`、`v158=[fr+0x230]`、`v170=[fr+0x2b0]`）。
- **PE RVA→文件偏移**：`test2/halcon.dll` 的 `.text` = RVA − 0xC00；不要
  直接拿 RVA 当文件偏移（会反汇编错位）。
- `.pdata` 的 size 不可信（ICF 折叠）；函数边界用递归下降/IDA。
- 反编译变量名/栈槽**不一一对应**：如 `sub_1823D7100` 里 decompiler 的
  `v168` 是第一个输出图像、`&v174` 是第三个；关键路径（阈值、NMS、过滤、
  XLD 输入）必须用汇编核对实参（0x23d74db-0x23d7511、0x23d7cc0-0x23d7f8f）。
- dump RL 区域：`+4`=run 数、`+280`=runs 指针、run=3×int16 `(row,cb,ce)`；
  图像数据指针 = 句柄+8。
- 探针写文件：多线程共享 `FILE*` 会交错/截断；把行收进内存，结束后单次写。
  不要用 `static` 索引变量（多模型/多线程会冻结）。
- `compare_all.py` 会继承环境变量：跑基线前确认没有残留 `SBM_*` 开关，
  否则数字不可比。

### 5.3 构建 / 环境类

- `matchTest` 构建 bat **必须绝对路径**调用（相对路径在 `cmd //c` 下报
  “不是内部或外部命令”）。
- Windows 头文件的 `max/min` 宏会破坏 `std::max`：包含 `HalconCpp.h` 前
  `#define NOMINMAX`。
- 中文路径（`test\铁丝图片`）HALCON/OpenCV ANSI 接口打不开 → 用 ASCII 派生图；
  构建 bat 用纯 ASCII；GBK 控制台的报错是乱码，看日志时注意。
- 源文件用 UTF-8；Python 读写带中文的源文件要显式 `encoding='utf-8'`
  （Windows 默认 GBK 会 `UnicodeDecodeError`）。
- `python -I` 会破坏 `PYTHONPATH`，跑 `verify_ground_truth.py` 不要加 `-I`。
- HALCON C++ 探针的包含/库路径用 `D:\Program Files\MVTec\HALCON-20.11-Steady`
  （不是仓库内 reference 目录）。

### 5.4 流程类

- **先确定“哪张表/哪个函数”，再对公式**。同名概念在不同函数里语义不同
  （见 5.1 的三张表、两套 0）。
- **A/B 必须全量回归**：本轮 find 侧两个研究开关让 wire 00 的前三匹配与
  golden 完全一致，但 221 回退到 ok 119 / matched 399 → 不能切默认。
- **单案例修复不算修复**；以四关数字为准，并在 GAP 文档里记录“未切默认”的
  原因与证据。
- 行为改动不要顺手改别的（视图偏移取整、候选 bin 维度等），另开一轮闭环。

---

## 6. 后面要做的东西（按优先级）

### 6.1 find 侧粗候选语义（最高优先级）

**现象**：点表修正后 wire 00 丢 H1（golden 259.817,670.473,4.307°,0.9813）。
我们输出 259.274,669.834,5.706°,0.548；angle 0–10° 窄搜时同一实例可达
0.9502（位置正确），说明点表与打分没问题，是候选细化路径没到正确角度。

**已有证据**：

- `candidates.csv`（HALCON 候选 dump）：
  - 同位置保留多个角度：`(63,85)` 的 j=75/j=1/j=0 同时存在；
    `(32,83)` 的 0°/4.737°/5.95° 同时存在。
  - H1 的路径：L3 4.737° → L2 7.105° → L1 3.564° → L0 4.295°（LSQ）。
  - H2 的路径：L3 0° → L2 0°（环绕）→ L1 358.8° → L0 359.17°。
- 反编译：`sub_1823BF4E0`（RVA 0x23BF4E0）把候选角度映射到该层网格再 ±1；
  全圆用环形回绕；映射用的是**候选记录里的角度**，且该角度在逐层细化中
  不随选中视角更新（H1 的 4.737° 在 L2/L1/L0 都被用来取 j0）。
- A/B（开关已移除）：`SBM_FIND_COARSE_ANGLE`（用粗候选角度映射）+
  `SBM_COARSE_ANGLE_DEDUP`（去重只按同角度索引）一起开：
  wire 00 前三匹配与 golden 完全一致（0.9813/0.9505/0.9331），
  但 221：ok 119、matched 399、extra 143（明显回退）。

**下一步**：

1. 反编译细化三函数 `0x23BCC40 / 0x23BB1A0 / 0x23BE640` 的候选记录布局与
   循环边界；确认粗候选 NMS 的角度维到底比较什么（可能是同一 j、也可能是
   角度距离容差，而不是我们现在的 `dj<=1`）。
2. 确认 `sub_1823BF4E0` 的第三个参数（角度）在逐层传递中的确切来源
   （记录字段偏移）；用探针 dump 细化入口的 (candidate row/col/angle, level)。
3. 用 `candidate_nms_probe` 对 wire 00 录一份“每层候选 + 配额后” oracle，
   逐条比对我们的粗候选/配额/细化。
4. 只在两项都闭环后切默认，按四关验收；目标是 wire 00 同时命中
   H1/H2/H3 且 221 不退化。

### 6.2 点表残余（L2/L3）

wire L2 7 点差 ~1.1px、L3 6 点差 ~1.3px。用 `SBM_DUMP_LEVELS` 与
`dump_model_points` 输出逐点对比，定位到链/像素；重点查粗层的 min_size
过滤、链采样补充点、junction 重复点。

### 6.3 其余未闭环

- `cap_s090`/`cap_s090_r25`：宽尺度范围 0 匹配（先查顶层网格与候选预算，
  不要加经验窗口）。
- `U.png` L0 junction 起点分支（链序逆序）：对照 `sub_182CE8A30` 的
  首步评分。
- `pcb L1` junction 链分组（10/108）与 `pcb L0` 细化掩膜差异。
- 1105 bigModel2 / Dst10/11 / brake bike：先分清是“没找到”还是“配错”。

---

## 7. 探针与数据索引

| 探针 | 作用 |
|---|---|
| `m12_probe/probe_xldin` | 第 56 轮核心：钩 `sub_1823D7100` 入口 + 内部 `IPThinning`(0x23D7CB2)/字节图 NMS(0x23D8DA3)/`HXLDGenBin`(0x23D7FCB)，dump 阈值区域/NMS/细化/过滤/XLD 区域与栈变量 |
| `m12_probe/probe_subpix` | 钩 `sub_1823D9000`/`sub_1823D7100`/`IPThinning`/`HXLDGenBin`/`HXLDGenCont`，逐像素 (x,y,gr,gc,t) 与区域 |
| `m12_probe/probe_skeleton` | `gen_contours_skeleton_xld('filter')` oracle（Mode 取值 `filter/generalize1/generalize2`） |
| `m12_probe/probe_levelreg` | `IPThresholdToRL` + `IPCheckShapeModelParams`：逐层区域/半径/angleStepOut |
| `m12_probe/probe_selfcheck` | 0.85 自检视图分数 oracle（栈帧数组） |
| `noise_probe/dump_auto_steps` | 每层半径/angleStepOut（**MinContrast=auto 口径**） |
| `noise_probe/dump_model_points` | 钩 0x23D7100 的 out40 点表 |
| `noise_probe/candidate_nms_probe` | HALCON 逐层候选/配额记录（`candidates.csv`） |

本轮数据：`rea\_work\m12_probe\round56\`（点表 dump、候选调试、221 日志、
审计日志）、`rea\_work\m12_probe\wire_pts\`（HALCON out40 点表
`halcondata_L*_*.txt`）、`rea\_work\m12_probe\cand_wire\`（候选 CSV）。

---

## 8. 仓库状态与提交

- 当前工作树有大量未提交改动（多轮成果）；`git status` 会看到
  `matching/shapeMatch.cpp`、文档、`CMakeLists.txt`、`matching/matchTest.cpp`
  修改，`matching/regionMorphology.*` 删除。
- **`vision/` 目录是未跟踪但必需的**（形态学代码已移到这里，CMakeLists 已指向
  `vision/src/morphology/regionMorphology.cpp`）。不要把 `vision/` 当临时产物
  清掉；若用户要求提交，应连同它一起纳入。
- 未做 commit（按规则：只在用户明确要求时提交）。

---

## 9. 交接检查清单

- [ ] 已读 SKILL.md 与本文件；理解“不许猜参数/四关/中文回复”。
- [ ] 能构建 `matchTest`（绝对路径脚本）并跑通 selftest。
- [ ] 知道当前基线数字（§0）与唯一主要缺口（§6.1）。
- [ ] 知道 `vision/` 未跟踪但必需。
- [ ] 会用 `SBM_DUMP_LEVELS` + `dump_model_points` 对点表。
- [ ] 会用 `probe_xldin`/`probe_subpix` 的调用点钩子思路（不要用全局函数钩子
      直接归因）。
- [ ] 改行为前先写可证伪假设 + 探针；改完跑四关并记录数字。
