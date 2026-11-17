> **本目录的位置**：`vision/doc/matching/`。
> 这里的文件是仓库根目录 `matching/` 下同名文档的副本（2026-11-17 整理，
> 原目录未改动）；源码在 `vision/src/matching/`、对照程序在
> `vision/tests/matching/`，文内源码链接已改成 `../../src/matching/...` 前缀。

# HALCON 20.11 形状匹配复刻 —— 交接文档

最后更新：2026-11-15（第五十八轮之后；数字已在本机重新构建后逐项复跑验证）
适用对象：接手本项目的下一位 AI / 工程师

---

## 0. 一页速览

- **目标**：让 `matching/shapeMatch.cpp` 在 `create_*_shape_model` / `find_*_shape_model`
  上与 HALCON 20.11 **逐像素/逐点/逐分数**一致；每个行为都有反编译或探针证据。
- **当前基线（默认参数，干净构建；2026-11-15 第六十一轮后逐项复跑确认）**：
  - `matchTest --selftest`：**PASS**
  - 合成真值：**5/5**
  - 221 套件：ok/warn/fail **168/22/31**、error 0；matched **464**、accurate **426**、
    recall **85.29%**、precision **86.57%**、mean pos **0.23px**、angle **0.41°**、
    dscore **-0.0003**；find 总 **6.8–7.4s**（HALCON 6873ms，≈**1.0–1.08×**）
  - 1105 bigModel1：**50=50**、**46 位置对**、mod-sym 角差 ≤0.25° **44/46**
  - 三套自检审计：scaled **25/25**、aniso **25/25**、角度 **27/27**
  - wire 全部 11 例 **ok**（8–10ms/例）；`cap_s090`/`cap_s090_r25` 从 0 匹配 → **OK**
- **建模侧评分点表已与 HALCON 对齐**：wire L0 **436/436** 点全部 <8.2e-6px
  （173 点 bit 级相等）、L1 220/220 <4.1e-6px。
- **第五十七轮已闭环 §6.1 主缺口**：细化改为 HALCON BCC40 的 best-first
  flood-fill（±1 种子 + 26 邻域扩张），并把细化位置窗口从 ±2 修正为
  **行 ±2 / 列 [-4,+6]**（探针实测核输出范围，见 §6.1）。wire 00 找回
  H1（0.981297 vs golden 0.981299962）且 11 个 wire 全部 ok；
  221 ok 146→**159**、matched 423→**439**、accurate 378→**402**。
- **第五十八轮的两个默认变更（已过四关）**：
  1. **细化 best-first 的平手规则修复**：保留反编译的 `>=`，但无效视角
     （本实现的 score=-1 哨兵）不再参与“最优”比较——旧实现会让 -1 反复
     夺冠、26 邻域一路扩张到网格边界（bike 例平均 69.6 个三元组 vs
     HALCON 10.2）。修复后平均 11.5（HALCON 10.2），refine 快 4 倍。
  2. **去掉顶层候选上限 `candCap`**（HALCON 没有该上限；探针实测 bigModel1
     顶层 append 8764、细化 6589）。旧上限把候选砍到 1600。
  - 效果：matched 439→**451**、accurate 402→**414**、recall 80.70→**82.90%**、
    precision 81.60→**84.77%**、pos 0.28→**0.25px**、angle 1.38→**0.41°**；
    1105 位置对 35→**42**；**find 总耗时 6125→6949ms（HALCON 6873ms，1.01×）**。
  - 研究开关（默认关，A/B 用）：`SBM_TOP_CAP=1` 恢复旧上限；
    `SBM_BF_STRICT=0|1` 复现旧平手行为；`SBM_TOP_NO_ANGDEDUP`（顶层保留
    同位置相邻角度，ok 163 / angle 0.06° / 65ms）；`SBM_FINAL_MERGE=1`
    恢复旧的最终桶合并。
- **第五十九–六十一轮的三项默认变更（已过四关）**：
  1. **细化列窗口 ±4 对称**（第五十九轮）：`[2c-4, 2c+6]` → `[2c-4, 2c+4]`。
     说明：探针的窗口 RL 在多线程下可能与 `[out]` 行**交错**，pcb 单线程
     样本显示真实窗口是 **5×5（±2）**；±4 是粗层候选位置漂移的补偿，
     修复上游后应回到 ±2（见 GAP 第五十九轮更正）。
  2. **最终层桶合并默认关闭**（第六十轮）：按模型包围盒做距离合并会把
    大模板（bike 单元 222px）的真实实例合并成 1 个；反编译无“同桶位姿
     合并”证据。现在只做 L0 分数带配额 + 结果级 NMS。
  3. **尺度离散“半值向上”**（第六十一轮）：`discretizeRange` 改为
     `floor(range/step + 0.5 + 1e-7) + 1`。HALCON 的 cap L3 格点为
     0.8/0.9333/1.0667/1.2（ratio≈2.5），brake bike L2 为 0.4333；旧
     `lround` 把 ratio=2.4999… 舍成 3 个点，coarse 尺度网格整体错位。
  - 效果：matched 451→**464**、accurate 414→**426**、recall 82.90→
    **85.29%**、precision 84.77→**86.57%**、find 总 6949→7407ms（1.08×）；
    1105 位置对 42→**46**；`cap_s090` 两例从 0 匹配→OK。
- **仓库状态（已变化，务必先看）**：第五十六轮及以前的成果已由另一位 AI
  提交（HEAD = `b7e66fa`「视觉优化」，2026-11-15 09:38）；**第五十七轮
  （BCC40 细化 + 位置窗口）仍在工作区未提交**。`vision/` 已纳入 git（但仍
  有未跟踪的新文件，见 §8）。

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

候选表对拍（每层配额后的 row/col/angle/score/scaleR/scaleC）：

```bash
SBM_DUMP_CANDS="D:/.../our" ./build/Release/matchTest.exe <tpl> <img> ...
#   输出 our_L0.txt …；HALCON 侧用 candidate_nms_probe 的 copy_candidates.csv /
#   links.csv（含 plvl/prow/pcol、clevel/crow/ccol/cangle/cscore）。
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
- 顶层全视角 ScoreMap + 3×3 局部极大；逐层细化 = **HALCON BCC40 的
  best-first flood-fill**（±1 种子 27 元组 + 26 邻域扩张，`>=` 取优；
  `viewAt` 惰性建视图），位置窗口 **行 ±2 / 列 [-4,+6]**（探针实测核输出
  范围，见 §6.1）；每层 NumMatches 分数带配额（0.8/0.9）；最终层空间桶
  合并；结果级旋转矩形 NMS。
- 亚像素：二次曲面 LSQ（2–5 元）+ 逐轴抛物线兜底；随后 full-res 边沿搜索 +
  稳健 LSQ（stage2Refine，2–5 元）。
- 1105 bigModel1 50=50、35 位置对（mod-sym ≤0.25° 35/35，max 0.123°）。

### 4.2 未闭环项（按优先级）

1. **候选管理（配额/桶合并）仍是近似**：221 matched **451** vs HALCON 544
   （missing 93、extra 81）；`applyHalconLevelQuota` / `halconFinalBucketMerge`
   的具体判据仍有两处未逐位闭死（配额块的插入/裁切顺序、最终桶合并的判同）。
2. **顶层候选质量**：同类位置的粗层分数与 HALCON 差 ≤±0.08，弱候选集合
   受影响；与第 1 项共同决定 93 个 missing。
3. 点表残余：wire L2 103/103 中 7 点差 ~1.1px、L3 42 vs 43（6 点 ~1.3px）。
   优先用 `SBM_DUMP_LEVELS` + `dump_model_points` 定位到具体像素/链。
4. `test_scale cap_s090` / `cap_s090_r25`：0 匹配（宽尺度范围）。
5. `U.png` L0：junction 起点分支导致 emitted 链序整体逆序。
6. `pcb L1`：junction 链分组 10/108 组不一致；`pcb L0` 细化掩膜差异。
7. 剩余 fail（221，第五十八轮默认实测，ok 161 / warn 26 / fail 34）：
   - `brake bike`：多数仍 0 命中（遮挡/尺度/弱纹理，单例 400–650ms，
     HALCON 同一例 577ms）。
   - `src_dst`：Dst2/Dst4/Dst6/Dst10/Dst11（Dst10 是 180° 对称配对造成的
     指标歧义，先分清“没找到”还是“配错”）。
   - `1105`：bigModel1 53/80（位置对 **42**/50）、bigModel2 38/54。
   - `pcb_focus`：仍有多例位置差 2–3.8px。
8. 第五十七/五十八轮未提交（见 §8）。

### 4.3 NCC（`nccMatch.cpp`）候选语义（2026-11-15，第六十五轮）

- **探针**：`_work/ncc_halcon_probe` —— 钩搜索核调用点 RVA `0x2335D52`
  （22 参数全整数）与候选表插入 `sub_1823984E0`（扫描 .text 全部 E8 调用点；
  a5..a8 是 4 个 double 按值栈传，a16..a20 走 XMM）。日志给出每层候选的
  row/col/angle/score、`a11=NumMatches`、`a13[0]=NumMatches`。
- **实测语义**：搜索从最粗层开始，候选先细化到下一层，再按该层分数插入
  容量=NumMatches 的名单；超出时保留前 N，并保留后面 ≥0.9×（第 1 层）/
  ≥0.8×（更深层）第 N 名分数的条目（名单可超过 N）；完全相同的候选合并。
  `create_ncc_model` 用 `IPCreatePyramid`（2×2 均值），不是 `cv::pyrDown`。
- **auto 角度步长**：`step = 2/R`，`R = hypot(w/2,(h-1)/2)`（参照
  shapeMatch 的 HALCON 公式）；用 create 的 step 反推 R，case2/nut/gear/
  Dst5 = 103.945/60.81/83.45/112.43 全部吻合，修改后四个模板的
  `angle_step` 与 HALCON 完全一致。
- **已实现**：2×2 金字塔、上式 auto 步长、粗层阈值 `MinScore·0.9^top`、
  每层细化后软容量裁剪、候选合并、顶层按每个 pattern 的 mask 选路径；
  删除了 best−0.35 过滤与每位置轮转配额（`pickCands`）。
- **对照**（MinScore=0.5）：case2 360° 2/2、螺母 1/1、齿轮 1/1、Dst5 N=200
  2/2、Dst6 5/5；case2 60° **2/3**（缺 0.60 弱匹配）。selftest PASS；
  `compare_with_halcon.py` 20/21（唯一超差：螺母 1.21° 六角对称平台）。
- **创建侧探针（`_work/ncc_pattern_probe`）**：钩 NCC 两条 CPU 变体
  （`sub_18232DF20`/`sub_182331000`）的变换调用点后跑 `create_ncc_model`
  （nut 4 层 360°）：**3 次**调用，矩阵全是 `diag(2^l)`（2/4/8），源
  43×43/21×21/10×10 → 目标 86×86/84×84/80×80，是**层上采样到全分辨率**，
  没有旋转矩阵。240B 记录里是 int16 系数基（+40/+48、+80/+88、+96/+104），
  运行期由 `sub_182322D60`/`sub_182322E72` 合成 `out[i]=A[i]+k·B[i]`
  （相邻角度线性组合、整圈回绕）。结论：角度 pattern 是**系数级合成**，
  图像变换只用于层上采样；我们“每角度旋转图像”的建模是近似。
- **旋转 pattern 精确变换（2026-11-15 校准）**：从 `sub_18232B6E0`/
  `sub_18232CAA0` 的字节调用点 dump 每个角度 pattern，确认 6-double 矩阵
  按 **(row,col)** 顺序解释、双线性 `(int)(v+0.5)`、源坐标在
  `[-0.5,W-0.5]²` 内才写出，即可逐像素复现（nut：平均差 0.0075、最大 1、
  非零像素数全等）。已实现为 `SBM_NCC_HALCON_WARP=1`（默认关）。
- **A/B**：只换 warp → 螺母 0.99999/0.013px，但 Dst5 第二匹配丢失、wrap
  selftest 失败；再加有效域 mask → Dst5 第二匹配 0.27px/0.4°（最好）、
  螺母不变，但 case2 360° 锁到 90° 并列峰（0.9098 vs 0.9103）。
  剩余差异 ~5e-4，瓶颈是 **int8 系数精度**（HALCON 记录是 int16）。
- **int16 系数实验（2026-11-16，已回退）**：`CV_16S/K=32767/V6` 只让
  主分数从 0.9999969 到 1.0，位姿与所有用例结果不变；HALCON Dst6 模型
  实测 **~696MB**（≈1 B/像素），int16 版 1210MB → 恢复 **int8/V5**
  （Dst6 617MB，V6 文件仍可读）。剩余差异在 pattern 域/系数合成，
  不是量化精度。
- **画布公式（已逐值验证）**：每个 pattern 构造 3 个矩阵（该角与前后
  相邻角；边界 pattern 的相邻角恰为 ±半步长），画布 =
  `max(IPImageMinFormat(M)) + 3`（RVA 0x1594560；源图四角仿射，
  `row'=m0r+m1c+m2`、`col'=m3r+m4c+m5`，取四角坐标最大值、从 0 起、
  远离零 +0.5 取整）。矩阵 = 绕 `(W/2,H/2)` 旋转 + 平移 **+20**。
  nut L0（86×87）实测画布 0°/±0.94°/2°/4°/6°/8°/10° =
  111×111 / 110×111 / 112×113 / 113×114 / 115×116 / 116×117 / 117×118。
- **边距随层变化（实测）**：identity 平移 L0/L1/L2/L3 =
  **20/11/7/5**（源 87×86/43×43/21×21/10×10）；固定 +20 会让粗层
  pattern 大于顶层搜索图（case2 L4 0 匹配），必须按层拟合。
- **居中大画布实验（`SBM_NCC_PAD_CANVAS=1`，默认关）**：
  P=ceil(hypot(W,H))+4、源居中、有效域 mask。Dst5 第二匹配
  **0.27px/0.4°**（最接近 HALCON），但齿轮 360° 锁 45°、螺母主分数
  0.9955、case2 主分数 0.9986、wrap selftest 失败 2 项。画布不是唯一
  差异，pattern 系数归一化/基合成仍未对齐；实验路径保留开关。
- **未闭环**：case2 60° 的 0.60 候选在粗层被主目标相邻角度响应挤出。
  下一步：复刻“按层边距的画布 + int16 A/B 系数基 + 查找侧 k 插值”，
  不再继续调图像旋转本身。

### 4.4 2026-11-17 结构重构与 `estimate_noise` 接口

**行为不变的重构（已用 221 套件逐案例 A/B，全部指标相同）**

- 噪声：`estimateNoiseHalcon` 拆成 `buildNoiseContext`（直方图选带 +
  3×3 腐蚀，[shapeMatch.cpp:570-639](shapeMatch.cpp#L570-L639)）、
  `immerkaerNoise`（[641-660](shapeMatch.cpp#L641-L660)）、
  `foerstnerNoise`（[662-731](shapeMatch.cpp#L662-L731)）；内部组合保持
  “Foerstner 优先，失败/σ0==0 用 Immerkær”不变。25 模板 auto MinContrast
  仍 25/25 逐值一致。
- 公开 API `EstimateNoise(image, method, percent)`（[8425-8465](shapeMatch.cpp#L8425-L8465)，
  声明在 `shapeMatch.h`）。Percent 语义【文档 + 反编译】：默认 20，
  包装校验 `1 < Percent <= 50`（1302）；mode 0/1 不读 Percent，mode 2/3
  用它选最均匀的 Percent% 像素。当前只交付 mode 0/1（25 模板 <1e-4）；
  `'least_squares'`/`'mean'` 返回 `UnsupportedMethod`，不输出未验证数值。
- 距离变换抽成 `upsampleLevelMaskCenters` / `buildLevelDistanceMap` /
  `meanDistanceAt`（[3624-3664](shapeMatch.cpp#L3624-L3664)）。OpenCV
  `DIST_L2,3` 仍是近似 chamfer，权重未与 HALCON 逐位校准（保持现状数值）。
- 建模边缘链抽成 `preprocessXldSkeleton` / `emitContourPoints` /
  `scorePointAt`（[2703-2856](shapeMatch.cpp#L2703-L2856)）；
  `extractEdgesHalcon` 仍是内部建模链，**不是** `edges_sub_pix`。
- 创建侧 `computeLevelRadii`（[3807-3852](shapeMatch.cpp#L3807-L3852)）；
  查找侧 `buildSearchPyramid`（[6626-6742](shapeMatch.cpp#L6626-L6742)）。
  `createShapeModelImpl` / `findShapeModelImpl` 的完整状态机拆分**未做**：
  跨段局部变量 40+，整体搬迁风险高于收益；后续若做，先引入
  `CreateState/FindState` 并保证 221 逐案例 A/B 为 0 差异。
- 删除死代码：`extractEdges`、`gradientSubpixel`、`thinEdgeMask`
  （全仓库无调用点，构建 + selftest 验证）。
- `reduceHalfHalcon` SIMD 化为逐位精确路径（见 4.1 金字塔条），
  `SBM_NO_REDUCE_SIMD=1` 仅供 A/B。

**语义修正（有反编译证据）**

- MinContrast 钳位：`if (contrastGiven || minContrastAuto) minContrast =
  min(minContrast, contrastLow)`（`IPFinishShapeModelSub.clean.c`
  EstimateMinContrast；IPMatchShape.c:35972 之后）。旧实现只在 auto 分支
  钳位，已修正（[4043-4053](shapeMatch.cpp#L4043-L4053)）；auto 时原
  `ep.low*0.25` 兜底不可达，已删除。221 逐案例结果不变（现有案例没有
  命中该组合）。

**当前回归基线（2026-11-17，`run_suite_auto.py`）**：cases 221，
ok/warn/fail **169/20/32**，matched **463**，accurate **425**，
recall 85.11%、precision 87.36%、meanpos 0.23px。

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
- **PowerShell 调原生 exe 时空串参数会被丢掉**（`""` 不占位 → argv 左移，
  实测让 HALCON 探针的 mode/mc 错位、min_contrast 从 0 变成 auto）；
  要传空语义时用 `"none"` 之类的显式字符串。
- **缓存区陷阱**：本轮用“钩层内 LSQ（`sub_1823D92C0`）的输入位姿”拿到了
  核的真实输出位置（`SBM_TRACE_LSQ` → lsq.csv 的 in_*/out_* 位姿），
  这比猜测 ROI 边界可靠；`links.csv` 另加 `arow/acol`（append 的 a13/a14）。
- `compare_all.py` 会继承环境变量：跑基线前确认没有残留 `SBM_*` 开关，
  否则数字不可比。
- **HALCON 的 `MinContrast` 实数 0.0 会被当作 `'auto'`**（bigModel1 实测
  `HTuple(0.0)` → 模型里存 6；`HTuple(0)` 整数 → 字面 0，golden 用的就是
  整数）。写探针时一定要按整数传参，否则 dump 与 golden 口径不一致
  （`candidate_nms_probe` 已按此修正）。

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
- **A/B 必须全量回归**：第五十六轮的 find 侧两个研究开关（粗候选角度映射 +
  去重口径）让 wire 00 的前三匹配与 golden 完全一致，但 221 回退到 ok 119 /
  matched 399 → 当时不切默认；第五十七轮用“BCC40 flood-fill + 位置窗口”的
  正确语义拿到了同样效果且全量提升（ok 159 / matched 439）——说明
  “单案例对了”不等于语义对了，要看它是否同时解释全量。
- **单案例修复不算修复**；以四关数字为准，并在 GAP 文档里记录“未切默认”的
  原因与证据。
- 行为改动不要顺手改别的（视图偏移取整、候选 bin 维度等），另开一轮闭环。

---

## 6. 后面要做的东西（按优先级）

**第 58–61 轮结论（2026-11-15，五项已切默认）**：

- **58 轮**：① best-first 的“最优”不再让无效视角哨兵（score=-1）参与平手
  比较（旧实现 -1 反复夺冠、扩张到网格边界：bike 平均 69.6 个三元组 vs
  HALCON 10.2）；② 去掉顶层候选上限 `candCap`（HALCON 没有；实测顶层
  append 8764、细化 6589）。
- **59 轮**：细化列窗口改 **±4 对称**（旧 [-4,+6] 右偏）。注意真实窗口按
  pcb 单线程样本是 **5×5（±2）**，±4 是粗层位置漂移的补偿。
- **60 轮**：**最终层桶合并默认关闭**（大模板单元 222px 会把真实实例合并
  成 1 个；反编译无“同桶位姿合并”证据）。
- **61 轮**：**尺度离散半值向上**（cap L3 格点 0.8/0.9333/1.0667/1.2、
  bike L2 0.4333；旧 lround 把 ratio=2.4999… 舍成 3 点）。
- **当前基线**：221 ok/warn/fail **168/22/31**、matched **464**、
  accurate **426**、recall **85.29%**、precision **86.57%**、pos **0.23px**、
  angle 0.41°、find 总 **7407ms**（1.08×）；1105 位置对 **46**；
  wire 11/11 ok；`cap_s090` 两例 OK；三套审计 25/25、25/25、27/27。
- **剩余缺口的根因（已确认）**：**粗层分数差 ~1e-3 级**导致“近并列峰”
  翻转 argmax——pcb 002 的 L4→L3 窗口里我们 (29,48)=0.70810、
  HALCON (29,46)=0.707334，两者相差 7e-4，级联因此漂移 11px；1105 的
  0°/180° 对称峰、wafer 的重复 die 同理。FMA 假说已 A/B 排除（差异 ≤1e-10）。
- **下一步（第六十二轮已把根因下移到建模侧点表）**：① pcb 类模板的
  **链采样/链分组**：`dump_model_points` 对比 pcb_focus 逐层点数为
  HALCON **934/485/247/116/37/21** vs 我们 **934/489/248/116/40/21**
  （L1 +4、L2 +1、L4 +3；L4 的 37 个 HALCON 点全在我们 40 个里，L1 仅
  ~83% 位置一致 → 采样相位/顺序不同，与 junction 链分组/U.png 链序同源）。
  点表差 1e-3 级分数，正是近并列峰翻转的来源。② 点表对齐后，把细化窗口
  从 ±4 补偿回 **±2**。③ pcb_focus extent-0 与 1105 近并列峰会随之改善。
- **六十二轮的探针记录**：`SBM_TRACE_SCOREAT`（复制窗口 RL 改 1×1 调用
  内核）返回 -2，说明 RL 内部还有未解的字段/坐标；`SBM_TRACE_VIEW=uniq`
  可 dump 每个视图的点数与窗口，是发现点表差异的关键工具。
- **六十三/六十四轮（重要修正）**：① 链走法“全零兜底”能修好 pcb L4
  （40→37=HALCON）但破坏 wire L2/L3，221 略降 → 已回退；② **“copy 入口
  空间去重”假设被推翻**：探针 `SBM_MAXOVERLAP` 扫描显示 HALCON 的
  bigModel1 输出 0.5→80、**0.99→200（顶满 NumMatches）**、0.1→52
  ⇒ 它的 L0 候选 ≥200 条，80 是结果 NMS 的产物；我们 446→75 结构相同。
  ③ copy 入口 a2 就是 `HMatchInfoList`（+0 data/+8 index/+28 count/
  +32 capacity；另有 per-thread 临时表 capacity 312、主表 5000），
  没有额外的空间去重。④ 结果 NMS 的矩形已按反编译改成
  **cv::minAreaRect 最小外接旋转矩形**（221 全量 A/B 中性，保留）。
  ⇒ 剩余 80 missing 的主因回到**候选位姿精度**（pcb 类点表残余、
  1105 周期近并列）与**分数并列时的 NMS 排序**，下一步优先对齐 pcb 点表。
- **不要**用扩大窗口/加 bin 维度的经验手段解决。

### 6.1 find 侧粗候选语义（第五十七轮已闭环，保留证据）

**结论**：BCC40 的细化不是固定 ±1 窗口，而是 **best-first flood-fill**：

- 先按 (aniso 外 → scale 中 → angle 内) 建中心 ±1 的 27 个三元组并打分；
  之后反复以当前最优为中心补打分 26 邻域中尚未打分的元组，直到“最优元组的
  26 邻域全部已打分”为止（反编译 IPMatchShape.c:19080-19670 的
  LABEL_70/LABEL_95 往返）。最优更新用 `>=`（后出现者胜）。
- 位置窗口：ROI 为 `[round(2*row)-2, +2] × [round(2*col)-2, +2]`，但核输出
  可超出 ROI，实际按 **行 ±2 / 列 [-4,+6]** 扫（证据见下方“位置窗口”）；
  元组角度/尺度值 = `idx*step+start`。
- 级联：550 L3 → 131 L2 写入 → 配额块 11 条 → 11 L1 → 11 L0；BCC40 调用数
  572 = 550+11+11，每个父候选只细化一次（links.csv 153 行）。
- 探针实测父角 idx 6 → 子 idx 3（walk 可漂出 ±1）；4 个不同 L3 父候选收敛到
  同一 L2 子 (64,167,0.124010,0.641547)。
- 实现：`shapeMatch.cpp` 细化循环已按此重写，并加 `viewAt` 惰性建视图。

**位置窗口（第五十七轮修正）**【反编译+探针】：

- 反编译 ROI 是 `[round(2*row)-2, +2] × [round(2*col)-2, +2]`（xmm11=2.0
  常量 @0x377c578，HRLRectangle1 实参确认），但**打分核返回的位置可以超出
  ROI**：钩住层内 LSQ（`sub_1823D92C0`，仅目标层 0 + a12 时执行）的输入
  位姿，L0 的 11 次真实核输出列偏移 ∈ [-4,+1]、行偏移 ∈ [0,+2]；L3→L2 的
  131 条细化记录（核输出）列偏移 ∈ [-4,+6]、行偏移 ∈ [-2,+2]（高分的
  0.932 子候选 (93,171) 来自父 (46,83)，列偏移 +5）。
- 实现按核的真实输出范围取 **行 ±2 / 列 [-4,+6]**（两个 8-lane 组）。
  只扫 ±2 时 wire 00 的 0.7538 弱实例会落到 (358,892)，正确核位置是
  (358,890)（父 (179,447) 的 2 倍为 894，列偏移 -4）。
- A/B【A/B】：±2 → wire 00/03/04 warn、01/06/10 fail；[-4,+6] → **11 个
  wire 全部 ok**（10/10 matched+accurate），221 ok 153→159、
  matched 445→439、accurate 404→402、dscore -0.0027→-0.0001。
  说明窗口修正与候选管理（配额/合并）各有取舍：宽窗口暴露了重复候选处理
  的差异（见下）。

**+v23/+v88 视图偏移**【探针】：BCC40 写记录时 `crow/ccol`（记录 +16/+24）
= 核返回位置，另一组坐标 `v23+crow / v88+ccol`（append 的 a13/a14，存
+80/+84 float）；links.csv 有 `arow/acol` 列。两套坐标各自按层 2 倍递推，
最终输出用 +16/+24 链。

**剩余差异（下一优先级）**：

1. **候选管理（配额/桶合并）**：221 matched 439 vs HALCON 544、extra 99；
   1105 位置对仅 35（宽窗口下重复候选增多）；pcb_focus 7 FAIL + 9 例
   位置差 2.1–3.8px。下一步比对 HALCON 的 `sub_1823906A0` 配额块插入/合并
   与最终层桶合并的精确判据。落点：`shapeMatch.cpp` 的
   `applyHalconLevelQuota`（约 5063 行，调用点 7504/7894）与
   `halconFinalBucketMerge`（约 5121 行，调用点 7893）——两者目前都是近似。
   验收口径：wire 11 例保持全 ok、pcb_focus 位置差回落到 ≤1px 的例数增加、
   1105 位置对 ≥37、221 matched 不下降且 extra 明显减少。
2. 顶层候选 661 vs 550：逐 (row,col,angle) 分数差最大 ±0.08（L0/L1 分数
   完全一致），说明粗层打分/极大判据仍有差异；弱候选集合受其影响。
   可选验证：HALCON L3 扫描核 `sub_182415BA0` 变体与 pruned-lane 的分数语义。
3. **性能**：flood-fill + 宽窗口使 221 find 均值 20.62→27.71ms。语义闭环后
   再考虑（候选去重顺序、view 缓存命中率、scoreRow8 的 lane 掩码），
   不要提前用抽稀换速度。

**历史证据（已并入上面结论，勿再重复推导）**：

- `candidates.csv`：同位置保留多个角度（`(63,85)` j=75/1/0、`(32,83)`
  0°/4.737°/5.95°）；H1 路径 L3 4.737° → L2 7.105° → L1 3.564° → L0 4.295°。
- `sub_1823BF4E0`：`round((angle-start)/step)`，整圈 wrap 到 [start,end]，
  `idx==nAngle→0`；层记录 88B：+24 nAngle、+28 nScale、+32 nAniso、
  +40 angleStep、+48 scaleStep、+56 anisoStep。
- 旧 A/B（开关已移除）：`SBM_FIND_COARSE_ANGLE`+`SBM_COARSE_ANGLE_DEDUP`
  同开可使 wire 00 前三匹配正确，但 221 回退（ok 119、extra 143）。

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
| `noise_probe/candidate_nms_probe` | HALCON 逐层候选/配额记录（`candidates.csv`）；`SBM_TRACE_LINK`→links.csv（含 arow/acol）、`SBM_TRACE_BF4E0`→bf4e0.csv、**`SBM_TRACE_LSQ`→lsq.csv（层内边沿 LSQ 的输入/输出位姿）** |

算法总览：`matching/SHAPEMATCH_ALGORITHM.md`（建模 → 查找 → 细化 → 亚像素 →
NMS 的策略、公式、代码位置与调试开关，2026-11-15）；
`matching/NCCMATCH_ALGORITHM.md`（nccMatch：金字塔/角度表、pattern 生成、
粗搜、细化、子像素、NMS，2026-11-16）。

本轮数据：`rea\_work\m12_probe\round56\`（点表 dump、候选调试、221 日志、
审计日志）、`rea\_work\m12_probe\wire_pts\`（HALCON out40 点表
`halcondata_L*_*.txt`）、`rea\_work\m12_probe\cand_wire\`（候选 CSV）、
`rea\_work\m12_probe\cand_wire2\`（links/bf4e0/lsq/refine_calls CSV）。

---

## 8. 仓库状态与提交

- 最近提交（HEAD）：`b7e66fa`「视觉优化」（2026-11-15 09:38），已包含第五十六轮
  及以前全部成果；`vision/` 已纳入 git（形态学代码在
  `vision/src/morphology/regionMorphology.cpp`，CMakeLists 已指向）。
- **第五十七 + 五十八轮仍在工作区未提交**：改动集中在
  `matching/shapeMatch.cpp`（`viewAt` 惰性建视图、flood-fill 细化循环、
  行 ±2 / 列 [-4,+6] 窗口；第五十八轮新增三个**研究开关**：
  `SBM_TOP_CAP`（旧的顶层上限，现在默认关）、`SBM_BF_STRICT`、
  `SBM_TOP_NO_ANGDEDUP`、`SBM_NO_FINAL_MERGE`，
  默认全部关闭、行为不变；**性能工作完成后应删掉或转正**）、
  `matching/*.md`，以及 `vision/` 下另一位 AI 的区域算子工作
  （`boundary/contour/fill_up/skeleton/threshold` 等未跟踪文件与测试）。
- 按规则：**只在用户明确要求时提交**。若要求提交，需把 `vision/src/region/*`
  的新文件与 `vision/tests/*` 一并 `git add`（否则构建/测试缺文件），
  并确认 `git status` 里没有遗留的探针产物。
- 提交前建议：先跑四关留档（§3 的命令），把结果写进提交说明或 GAP 文档。

---

## 9. 交接检查清单

- [ ] 已读 SKILL.md 与本文件；理解“不许猜参数/四关/中文回复”。
- [ ] 能构建 `matchTest`（绝对路径脚本）并跑通 selftest。
- [ ] 知道当前基线数字（§0）与下一优先级（§6 顶部“第 58 轮建议”）。
- [ ] 知道第五十七轮尚未提交、`vision/` 已入库（§8）。
- [ ] 会用 `SBM_DUMP_LEVELS` + `dump_model_points` 对点表。
- [ ] 会用 `probe_xldin`/`probe_subpix` 的调用点钩子思路（不要用全局函数钩子
      直接归因）。
- [ ] 改行为前先写可证伪假设 + 探针；改完跑四关并记录数字。
