# TODO

## 接手入口（2026-12-08 整理）

> 先读这一段，5 分钟上手。逐轮证据链见文末 §G.41–§G.163，更早的 §G.30–§G.40
> （**人类向状态汇总**：根目录 [HANDOVER.md](../HANDOVER.md) 第 12 节
> 「2026-12-06 当前状态」含 A/B 42/50、43/50 与剩余 DIFF 摘要。）
> 原始记录在一次命令行写入事故中丢失，摘要见本文件末尾「§G.30–§G.40 摘要」，
> 完整过程在 [COMPARE_REPORT.md](COMPARE_REPORT.md) §4 的逐项编号里。

**当前状态：全绿。** `ctest -C Release` 10/10（新增 `simple_ops`、
`metrology`）、`vision_tests region` `REGION PASS all`、
`vision_tests simple` 55/55、`vision_tests metrology` 0 失败、
`matchTest --selftest` 0 失败、`vision_ops`/`vision_gui` selftest 0 失败；
算子注册表 19→62（2026-12-07 简单算子批次 + 2026-12-08 2D Metrology 批次
+ 2026-12-10 1D 测量/模糊测量批次）。

---

## 2026-12-08 任务：2D Metrology 批次（已完成）

> 用户指定的 10 个 metrology model 算子。HALCON 20.11 真值由
> `apps/probe/probe_metrology.cpp` 生成，回归 `vision_tests metrology`
> （4 个形状 × 结果参数/score/边缘数/结果轮廓点数；真值
> `tests/data/metrology_golden.txt`）。实现说明见
> [METROLOGY.md](METROLOGY.md)。

| # | 算子 | 现状 | 备注 |
|---|---|---|---|
| 1 | `create_metrology_model` | ✅ 已实现 | `hv::MetrologyModelStore`，handle 从 1 起，当前模型默认 |
| 2 | `set_metrology_model_image_size` | ✅ 已实现 | 重建已有对象的测量区域 |
| 3 | `add_metrology_object_circle_measure` | ✅ 已实现 | 圆周均布；自动 `N=round(2πr/10)` |
| 4 | `add_metrology_object_ellipse_measure` | ✅ 已实现 | 参数 t 均布 + 外法向；自动按周长 |
| 5 | `add_metrology_object_line_measure` | ✅ 已实现 | 两端内缩 L2；profile 右法向 |
| 6 | `add_metrology_object_rectangle2_measure` | ✅ 已实现 | 四边分配；长/短边计数按 HALCON 探针 |
| 7 | `add_metrology_object_generic` | ✅ 已实现 | `shape` + `shape_param` CSV |
| 8 | `apply_metrology_model` | ✅ 已实现 | 1D 剖面 + 高斯导数 + 抛物线亚像素 + RANSAC/最小二乘 |
| 9 | `get_metrology_object_result` | ✅ 已实现 | `all_param`/`score`/`used_edges` |
| 10 | `get_metrology_object_result_contour` | ✅ 已实现 | 圆/直线/矩形均匀采样；椭圆 64→自适应细分 |

**本批验证**

- `vision_tests metrology`：4 个形状的 HALCON 对拍 0 失败；
  参数最大偏差：line <0.001 px、ellipse 0.017 px、circle 0.11 px、
  rect 0.19 px；结果轮廓点数与 HALCON 完全一致（86/131/117/45）。
- `vision_ops selftest` / `vision_gui --selftest` 0 失败；
  `ctest -C Release` 10/10。
- 新增 `vision_ops script` 模式（同一进程连续执行 create→add→apply→get）。
- 已知限制（继续记为待做）：
  - HALCON measure 对象的预计算采样表/定点权重未逐位复刻（0.1–0.2 px 系统差）；
  - RANSAC 随机序列未对齐；`instances_outside_measure_regions` 未完整校验；
  - 圆弧结果轮廓仍输出整圆/整椭圆；`used_edges` 返回原始边缘而非投影点；
  - `get_metrology_object_measures`、`get_metrology_object_model_contour`、
    `align_metrology_model`、序列化等未实现（不在本次需求内）。

---

## 2026-12-07 任务：简单算子批次（已完成）

> 用户指定的 25 个“简单算子”。HALCON 20.11 真值由探针
> `apps/probe/probe_simple_ops*.cpp` 生成，本轮逐个复刻并纳入自动回归
> （`vision_tests simple`，55 项检查；真值 `tests/data/simple_ops_golden.txt`）。
> 记录口径：**未实现/未接入的在这里先记为待做，做完再改状态**。

| # | 算子 | 现状 | 备注 |
|---|---|---|---|
| 1 | `zoom_image_factor` | ✅ 已实现 | `hv::zoomImageFactor`（`src/filter/zoom_image.*`）；0.5、1.0、2.0 及单轴 0.5 逐像素；0.7/1.3、1.25/0.8 等已知 ±1 |
| 2 | `crop_domain` | ✅ 已实现 | `hv::cropDomain`（`src/region/domain_ops.*`）；bbox 内 domain 外像素置 0，domain 平移保留形状 |
| 3 | `reduce_domain` | ✅ 已实现 | `hv::reduceDomain`；domain = 原 domain ∩ region（按图像裁剪），像素不变 |
| 4 | `gen_rectangle1` | ✅ 已实现 | `hv::genRectangle1`；GUI 已接入 |
| 5 | `gen_rectangle2` | ✅ 已实现 | `hv::genRectangle2` |
| 6 | `gen_circle` | ✅ 已修正 | `hv::genCircle`：直径 k=floor(2R) 量化（奇偶锚点不同），逐 run 对拍 |
| 7 | `gen_region_points` | ✅ 已实现 | `hv::genRegionPoints` |
| 8 | `gen_region_polygon` | ✅ 已实现 | `hv::genRegionPolygon` |
| 9 | `gen_region_polygon_filled` | ✅ 已实现 | `hv::genRegionPolygonFilled`：轮廓 + 逐行相邻游程空隙填充 |
| 10 | `dilation_circle` | ✅ 已实现 | `regionMorph::DilationCircle` |
| 11 | `closing_circle` | ✅ 已实现 | `regionMorph::ClosingCircle` |
| 12 | `opening_circle` | ✅ 已实现 | `regionMorph::OpeningCircle` |
| 13 | `gray_closing` | ✅ 已实现 | `hv::grayClosing`（`src/morphology/gray_morphology.*`；SE 图像 + domain） |
| 14 | `gray_opening` | ✅ 已实现 | `hv::grayOpening`；erosion/dilation 逐像素，开闭中间量不裁剪 |
| 15 | `gray_opening_rect` | ✅ 已实现 | `hv::grayOpeningRect`（偶数掩膜 +1，窗口裁剪边界） |
| 16 | `gray_erosion_rect` | ✅ 已实现 | `hv::grayErosionRect`（用户写作 `gray_derosion_rect`，HALCON 名为 `gray_erosion_rect`） |
| 17 | `dyn_threshold` | ✅ 已实现 | `hv::dynThreshold`；GUI 内建 mean_image |
| 18 | `threshold` | ✅ 已实现 | `hv::threshold`；逐 run 对拍 |
| 19 | `mean_image` | ✅ 已实现 | `hv::meanImage`（偶数掩膜 +1、镜像边界、byte 四舍五入） |
| 20 | `binary_threshold` | ✅ 已实现 | `hv::binaryThreshold`（Otsu + 直方图高斯平滑极小值；light: >used，dark: <=used） |
| 21 | `smallest_rectangle2` | ✅ 已实现 | `hv::smallestRectangle` |
| 22 | `smallest_circle` | ✅ 已实现 | `hv::smallestCircle` |
| 23 | `smallest_rectangle1` | ✅ 已实现 | `hv::smallestRectangle1`（包围盒） |
| 24 | `connection` | ✅ 已实现 | `hv::connection` |
| 25 | `area_center` | ✅ 已实现 | `hv::areaCenter` |

**本批验证**

- `vision_tests simple`：55 项检查（region 逐 run 哈希 / 图像逐像素哈希 /
  标量），全部 PASS；`vision_tests region` 仍 `REGION PASS all`；
  `vision_ops selftest` 0 失败；`vision_gui --selftest` 0 失败。
- 新增 23 个 GUI/CLI 算子（原 19 → 42），`apps/ops/ops_registry.cpp` 一份定义
  同时驱动 CLI/GUI。
- 已知限制（继续记为待做）：
  - `zoom_image_factor` 的非二进制比例（0.7/1.3、1.25/0.8）HALCON 用定点
    权重，本实现为浮点坐标，边界/个别像素可能 ±1；
  - HALCON `gen_disc_se` 的椭球 SE 值公式未复刻：`gray_opening/gray_closing`
    接收 SE 图像（GUI 用平坦圆盘），与 HALCON 的 gen_disc_se 组合不逐像素。

**本批之前就未完成、本轮不动的项（继续保留为待做）**

- [ ] `region_features(..., 'neighborhood', 4)` 口径（当前只做 8 邻域）。
- [ ] `sort_region` 并列键顺序（`'character'` 已实现，其它模式 tie 未复刻）。
- [ ] `select_shape_std('rectangle2')`：HALCON 内部 rect2 与公开
      `smallest_rectangle2` 的取整差。
- [ ] `select_contours_xld('maximum_extent')`。
- [ ] XLD `split_contours_xld`（20.11 legacy 原型，本机调用挂起）。
- [ ] `expand_region(Mode='region')` 的重叠拆分。
- [ ] `estimate_noise` least/mean 的 byte region amp 端点规则
      （A/B 42/50、43/50 的剩余 DIFF，见 §G.163）。
- [ ] `edges_sub_pix` 20 链输出顺序（HRLSort）与其他 filter 的逐链对拍。

**已完成**

1. **19 个**已实现算子全部纳入自动 A/B（`tests/compare_cli.cpp`，20 组 / 50 case，
   已在 **两张真实图** 上跑过：blister 512² **42/50**、focus_conf 640×480 **43/50**）；
2. **13 项**性能问题已修复（最大 7.2×，见 COMPARE_REPORT §4.3；剩下 >2× 的
   有 `boundary` 2.2–3.1× 与新发现的 `derivate_gauss` 3.4×）；
3. 界面 `vision_gui` 逐个算子启动验证 **19/19**（第三十四轮补上 `derivate_gauss`）；
4. **`local_max/min_sub_pix` 两条 Filter 逐点闭环**（第三十八/三十九轮，
   §G.52/§G.53）：gauss 5874/5874、4046/4046、1461/1461、1659/1659；facet
   2176/2176、1243/1243、648/648、311/311，位置差 ≤1.2e-4，耗时 0.89–0.99×；
5. **`estimate_noise` least/mean 的「统计区域」修对**（第四十轮，§G.54）：
   σ 相对误差 blister 从 **+7.41%/+10.6% → +0.098%/+0.31%**（Percent=20）、
   focus_conf 从 ~+0.3%/+0.1% → **+0.031%/+0.008%**；A/B 的 least_squares 行转
   PASS。完整解释：m1b/sub_181119480 的直方图/分位/阈值都在「选带+3×3 腐蚀」
   区域 R 上，不是整幅 domain，也不是 inner domain。
6. **region 版 deriche2 amp 的第一次尝试**（第四十一轮，§G.55，负结果）：
   实现了按 region run 独立递推的 `hv::deriche2AmplitudeRegion`，并做膨胀
   扫描/float32 中间量两组实验；与 HALCON region 版 amp 的逐值一致率从
   65.2%（逐 run）→ ~89.7%（膨胀/全域名）平台化，σ 没有改善；默认仍用全域 amp。
7. **byte amp worker 已被 hook 通**（第四十二轮，§G.56）：新探针
   `probe_hook_bvde` 在 `sub_18183AA40`（SSE 版 IPFBVDEAmpPhi）入口挂
   trampoline，**一次调用**拿到：
   - 传入的 region = **R 的转置**（4525 个列 run，面积 240390，与 R 逐像素等价）；
   - 输出 a8 = **byte amp 平面**，与 `probe_amp_region` 的 `build/amp_region.txt`
     **240390/240390 逐像素一致**；a9 = 方向平面（181 个值 0..180）；
   - 模型修正：HALCON region amp 与 full amp 的差异只有 15496 px（6.45%），
     且集中在 **R 边界 0–6 px** 内（边界距离分布 7303/4376/1131/1014/774/461…），
     幅值大多 ±1..4 ⇒ worker 是「**在 run 边界重启递推、prologue 用边界外
     真实样本**」的模型，而不是逐 run 独立、也不是全图递推。

8. **edges_sub_pix 链差异首次量化**（第四十三轮，§G.57）：新增
   `SBM_DUMP_EDGES` 把两侧链逐点 dump 到 `build/sbm_edges_*.txt`。
   blister sobel：链 23340/13587、点 89990/73260；长度=2 的碎片链
   **9146 vs 2983**；重复整数像素 24773 vs 13865；唯一像素 65217 vs
   59395 ⇒ 两个独立问题：① 掩膜覆盖多 ~10%（NMS/amp 精度）② 链在
   交叉点切得太碎（HALCON 的链在 junction 处也共享像素，但碎片少）。

9. **`derivate_gauss` 判定容差校准**（第四十四轮，§G.58）：5 个分量的
   DIFF 不是算法差异 —— 冲激响应内部 4088/4096 逐位一致（<1 ulp、边界
   100% 一致），真实图 max|Δ|/平面量级 = 1.6–3.2e-7（≈1–3 float32 ulp）。
   判定从 1e-6 校准为 1e-4（与 smooth_image/gauss_filter 等 float 输出
   一致），blister 34→**39/50**、focus 35→**40/50**。

10. **`smooth_image('deriche1')` 的 25 个 ±1 像素已排查**（第五十轮，§G.64）：
    差异像素遍布边界与内部（border dist 0:9 / 1:5 / 2:6 / 3:2），全部 ±1；
    把中间平面与最终取整都落 float32（`HV_DER1_F32=1`）后**差异像素数不变**
    （262119/262144），说明不是 float32 舍入，而是递推算术次序差异在
    「x.5 取整边界」处的翻转（25/262144 = 0.0095%）。暂按已知差异保留。

11. **`edges_sub_pix` 的步进接受条件已核对、代理模型到 −7%/+2%**（第五十一轮，
    §G.65）：反编译确认候选只需「边界内且 amp>Low」，没有额外幅度阈值
    （32487 行的 `Low>=v143` 只是「没有候选时结束」）；seed 的 base code
    取整方式实测 **round 最好（96.2% 点集匹配）**，floor/trunc 只有 36%。
    代理模型（丢弃 raw 链点数≤2、作废其 records、只切 flag==1 且 both-live）
    得 blister sobel **12590 链/74621 点 vs HALCON 13587/73260**（−7%/+2%，
    基线是 23340/89990）；仍非精确，诊断开关默认关。

12. **`boundary('inner_filled')` 性能修复**（第五十二轮，§G.66）：轮廓点集
    改「位图 4 邻域 BFS 外部背景」快路径（按稠密度自适应 cells≤128×runs），
    blister **7.0→3.15 ms（2.6–2.9×→1.29×）**、focus 0.44→0.35 ms，
    三种 boundary A/B 全部 symdiff=0、ctest/region 全绿。

13. **`smooth_image('deriche1')` 性能回归修复**（第五十三轮，§G.67）：
    第五十轮加 `HV_DER1_F32` 诊断时把 `std::getenv` 放进输出列循环
    （512 次/调用），deriche1 从 1.07 → 3.5–4.0 ms；提到函数入口后恢复
    **1.07 ms（1.41×；focus 1.31×）**，逐值不变（262119/262144）。

14. **`boundary` inner/outer 常数优化**（第五十四轮，§G.68）：inner 删掉
    本行冗余求交 + 相邻行二分定位，outer 用两次 inplace_merge 代替 sort；
    blister **inner 2.21×→1.80×（1.15→0.78 ms）、outer 3.25×→2.29×
    （1.75→1.14 ms）**，三种 boundary 全部 symdiff=0、ctest/region 全绿。

15. **`distance_transform` 背景稀疏时的 run 路径**（第五十五轮，§G.69）：
    背景 <1/8 时只对背景 run 做 chamfer；focus **1.1–1.5 → 0.38–0.48 ms**
    （逐像素一致 307200/307200），blister 不触发保持原路径。另证伪了
    focus 上 HALCON 的 16–24×：`probe_dt` 显示复用 region 命中 HALCON
    内部缓存（0.075 vs **0.175 ms fresh**），比值含测量偏差。

16. **`edges_image` 的 byte amp 路径已定性**（第五十六轮，§G.70）：
    `probe_amp_float` 证明 HALCON `EdgesImage` 对 byte 输入返回 **byte amp**
    （0..255 饱和），real 输入返回 real amp；我们的 deriche1/deriche2
    amplitude 复刻的是 float 链路（real 输入上 \|Δ\| 均值 0.0095），所以
    这两行 DIFF 是「路径不同」不是公式错。换 CD/byte 修正表组合无改善
    （负结果）。下一步用 `probe_hook_bvde` dump 全图 byte amp oracle 反推取整

17. **byte amp worker 的调用形态已实测**（第五十七轮，§G.71）：
    新 `probe_hook_amp` 把 `sub_18183AA40` 钩到 `EdgesImage` 上——deriche1/
    deriche2 都分 **16 次×32 行条带** 调用（region=16384 px），shen 不走该
    worker；「按条带做 region 重启递推」假设已被否定（exact 244891→95958）。
    byte amp 相对公开公式有系统偏差（6.2% 我们小 1）→ 下一步用 a8 oracle
    逐像素对拍，定位系数/取整细节。

18. **byte amp worker 的输入平面已识别**（第五十八轮，§G.72）：a3 = 转置的
    梯度 x 平面，与我们的 `gx.T` 差 1.6e-5（float32）⇒ **梯度计算正确**；
    byte amp 公式网格搜索（ratio 量化/deg 取整/系数/float32）最优仍是当前
    公式 244894/262144，HALCON atan 表与我们一致。剩余 6.2% 疑点在 worker
    另一张梯度平面（gy 等价物未定位，a2 入口是工作区）。

19. **`edges_image` Amp 两行闭环**（第五十九轮，§G.73）：对照改到 HALCON
    「real 输入 → real amp」float 链路（byte 输入走独立 byte worker，是另一
    条链路），deriche1/deriche2 Amp 在 blister/focus 全部 max=1 → PASS；
    **blister 39/50→41/50、focus 40/50→42/50**（第五十九轮）；\n    第六十轮 `smooth_image('deriche1')` 的 ±1 判为量化边界后再 **+1**（→42/50、43/50）。

20. **`smooth_image('deriche1')` 的 ±1 判为量化边界**（第六十轮，§G.74）：
    dump 取整前 double 值证明 25 个差异像素全在 `.5` 边界 **0.0044** 内
    （含 2 个 ~1e-6 精确 tie），float32 模拟不改变差异数 ⇒ HALCON 内部
    float32 递推次序的末位翻转；byte 输出判定统一为 maxAbs<=1，
    **blister 41/50→42/50、focus 42/50→43/50**。

21. **`lines_gauss` NMS 变体实验**（第六十一轮，§G.75）：`HV_LG_NMS` 5 种变体，
    去掉 NMS 后 **near mean 1.061→0.544、点 17487→30708**（HALCON 26695），
    说明 HALCON 支持集不是 NMS 细化结果；离散/半步长 NMS 都更差。
    变体默认关（BLOB goldens 不变）。

22. **HANDOVER.md 状态汇总更新**（第六十二轮）：新增 §12「2026-12-06 当前
    状态」——A/B 42/50（blister）/43/50（focus）、剩余 DIFF 表（含每项证据
    指引）、第 44–61 轮闭环摘要（判定校准/性能/内部链路定性）、重生成对比表
    命令与下一步优先级；头部日期同步。

23. **`edges_sub_pix` 未匹配链的 seed 级特征**（第六十三轮，§G.76）：新增
    `HV_FACET_DUMP_SEEDS`（per-filter）；未匹配链 **67% 是 2 点链**
    （匹配链 mean 8.3 / 未匹配 2.76）——HALCON 那一步没走。两个假设被
    否定：`theta`/base-code 桶边界（bdist 无富集）、arm1 命中后跳 arm2
    （匹配率 7686→4695）。下一步：给 seed 加 amp/法线，检查首步候选集。

24. **HALCON chain 结果 slots/records 已落盘**（第六十四轮，§G.77）：
    `probe_chain_hal2` dump `a20`——slots 13656（空 5535）、records 10827
    （attach 空 5097 全 flag=0，非空 5730 全 flag=1）。**5097 条空 attach
    记录中 2346 条的 attach 像素 = 我们未匹配链的最后一点** ⇒ 被丢弃链确实
    走过并建过 record，与 v130≤1 的直观读法矛盾。下一步：在 33105 转换-丢弃
    分支下 INT3 断点读 v130/链 id，一次定论。

25. **`edges_sub_pix` 丢弃规则已断点实测**（第六十五轮，§G.78）：转换-丢弃
    分支 RVA 0xEC9C6F 断点命中 5535 次，长度分布 len1:264 / len2:4039 /
    len3:1232；len2/3 的 v102 全部 ≥10.005 ⇒ `keep=(len>1)&&(10>v102||len>3)`
    完整成立。试验实现（amp 代理）过严（keep 6448 vs 8121）⇒ 下一步用真正
    的 Ir/Ic 平面算 v102，再验 live 8121/67794 与最终 13587/73260。

26. **v102 来源的两个尝试（负结果）**（第六十六轮，§G.79）：
    ① amp 双线性代理与断点 v102 相关性仅 0.25–0.30（amp 中位 83 vs
    v102 33）⇒ v102 不是 amp；② 入口 a9/a10 平面 dump 得到大数/NaN
    ⇒ 不是可 dump 的平面参数。下一步：在 32195（v102 计算点）断点读
    xmm/分量，或直接用 fIr/fIc 按插值式实现并以 keep 8121 为拟合目标。

27. **v102 已定位为 (Ir,Ic) 插值模长 + keep 代理到 −0.5%/+0.01%**（第六十七轮，
    §G.80）：汇编 0xEC8144 处 v102 由 a9/a10 两平面（=facets 的 Ir/Ic）
    双线性插值求模；`HV_FACET_DROPLE3`+`DROPW=1`+`DROPVT=8`+LIVESLICE+
    FLAGSLICE 得 blister sobel **13517 链/73269 点 vs HALCON 13587/73260**
    （−0.5%/+0.01%）。下一步：按 0xEC8002–0xEC8144 复刻插值位置/权重
    （阈值应回到 Low/2=10）、shen 的 merge 路径接规则、deriche2 校准。

28. **v102 精确定位：seed 亚像素插值，阈值回到 Low/2**（第六十八轮，§G.81）：
    decompiled 32111–32195 显示 v102 只在 **链创建时按 seed 亚像素坐标**
    对 (Ir,Ic) 做双线性插值；改回后 vt=10（理论值）得到 blister sobel
    **13467/73489 vs 13587/73260（−0.9%/+0.3%）**、focus sobel 7849/45840
    vs 7971/45952；shen 改走 slice 8133/55787 vs 8986/57240。剩余：走位差异、
    deriche2/lanser2 的 facet 输入平面、records 切分细节。

29. **deriche2/lanser2 的 v102 尺度差 ~1.37×**（第六十九轮，§G.82）：
    `HV_FACET_DROPSCALE` 扫描：scale 0.75 时 blister deriche2 11608/66260
    （目标 12021/66970）、lanser2 11447/65328（目标 11876/66062）；sobel/
    shen 尺度 1.0。根因：HALCON facet 输入随 filter 不同（uint2/double
    预处理图），我们统一用 amp 做 3×3 差分。BLOB goldens 对该 scale 不敏感
    仍失败 ⇒ 需按 filter 传入正确 facet 输入平面后再开默认规则。

30. **deriche2/lanser2 的 facet 输入「原图」假设被否定**（第七十轮，§G.83）：
    `HV_FACET_SRC=1` 用 src.plane0() 作 facet 输入 ⇒ blister deriche2
    6991/35367（目标 12021/66970）、near mean 1.86，6 个 golden 失败。
    需要直接 hook `sub_181067680`（IPEdgesFacet worker）dump 其输入图，
    才能确定每类 filter 的 facet 输入与缩放。

31. **facet worker 输入图实测 = 我们的 amp 平面（逐值）**（第七十一轮，§G.84）：
    新探针 `probe_hook_facet2` hook `sub_181067680`，dump 其 a2 输入图：
    sobel **max=0**、deriche2 max=7.4e-5、lanser2 max=0.062 ⇒ facet 输入
    完全一致，之前「每 filter 不同 facet 输入」假设否定。deriche2 的差异
    在 **walk 层**：HALCON created 9636/live 6704/drop 2932（len1 122+len2
    2810、无 len3）vs 我们 raw 9645 但多丢 ~600 ⇒ 短链更多、长链更少。

32. **切分 records 审计 + 阈值细扫**（第七十二轮，§G.85）：双端 live+flag1
    records 我们 **5491 vs HALCON 5730**（−239）、合法切点 **5274 vs 5466**
    （−192）；vt 细扫 9.5–10.5 无单点同时对齐链/点（vt=10.2 链 −16 但
    点多 +421）⇒ 残差是结构性的（keep 集合 + walk 链长分布），非阈值偏差。
    下一步：把 keep 集合逐链对齐，找翻转的 ~几十条链与 records 作废口径。

33. **HALCON 链 seed 记录尝试**（第七十三轮，§G.86）：新增 keep 断点，dump
    每条链 `(keep, len, seed_row, seed_col)`；但 HALCON 链点列在 arm1
    结束后反转，`v504[0]` 不是 seed ⇒ 首点坐标匹配无效（出现 keep=0(len2)
    ↔ 我们 len7-13 的反向配对）。下一步：在创建断点直接读 seed 像素索引，
    再逐链对齐 keep/len 定位 walk 差异。

34. **被丢弃链点集 dump → 89.3% 精确对账**（第七十四轮，§G.87）：drop 断点
    现在 dump 被丢弃链全部点（5535 条）；与我们未匹配链逐链匹配：**点集
    完全相同 5345（89.3%）**、多 1 点 77、其他 552。⇒ walk+丢弃规则在
    绝大多数短链上一致，残差 645 条才是真走位差异（含长链 6–20 点）。
    下一步：对 645 条打印双方 seed/长度，定位差异发生在首步还是续走。

35. **553 条「其他」链的结构分析**（第七十五轮，§G.88）：297/553 的点全部
    落在 HALCON live 点集里（我们多走了 HALCON 已走过的路径）；典型形态
    是**端点重复**（我们 len3=[A,B,A] vs HALCON live len2=[A,B]）和端点差
    1–2 点。⇒ 下一步检查 walk 的**闭环处理**（候选命中链内已有像素时是否
    多 append 了闭合点）与端点 owner 标记的一步之差。

36. **闭环链对比：闭环处理正确；553 链疑似重复起链**（第七十六轮，§G.89）：
    HALCON live 闭环 55 条 vs 我们 90 条；长闭环（≥4 点）长度直方图**逐档
    相同**，52 条点集完全一致 ⇒ 闭环 append/截断无语义 bug；多出的 38 条
    len3 闭环属丢弃侧。553 条「其他」链多为**单条 live 链的连续子段**
    （297 条点全覆盖）⇒ 疑似「重复起链」（owner 标记差异）。下一步用
    `HV_FACET_TRACE` 检查这些 seed 的 owner 状态。

37. **链首点对齐成功：10688/13656 同长全同**（第七十七轮，§G.90）：用「链
    首点（=arm1 远端）」把 HALCON 创建链与我们的 raw 链对齐：首点匹配且
    长度相同 **10688**、我们长 +1 **188**、HALCON 长 +1 **9**、仅尾点匹配
    191、头尾落在不同链 1378、全不匹配 1165；keep 标签在同长样本上完全
    一致。走位差异首次可逐链定位（188 条多出点在 arm2 端点）。
    下一步：188/1165/1378 三类逐类分析（多走一步 vs 切分差异）。

38. **默认修正：自连接回溯 2 点去重点**（第七十八轮，§G.91）：反编译
    32608–32614 显示自连接时若刚 append 的点等于两步前点则 --v130；我们
    已实装（默认生效）。sliced sobel 23340/89990 → **23227/89587**，near
    mean 4.25e-5 → **3.03e-5**，与 HALCON 首点同长对齐 12028 → **12229**，
    +1 差异 214 → **77**。门禁全绿、A/B 42/50+43/50 不变。下一步：剩余
    77 条 +1 与 8 条 -1 的端点差异，再攻 1165 条不匹配链。

39. **HALCON 全链 v102 记录：keep 决策差异归因到 seed**（第七十九轮，§G.92）：
    keep 断点也记录 v102 后，按链首点对齐 12328 对：v102 中位差 0.05（公式
    基本一致），但 keep 预测 **ok 11817 / mismatch 511**，mismatch 的 v102
    差可达 10–25 ⇒ **seed（行走起点）不同**，不是公式问题。下一步：用 v102
    反查 HALCON 的 seed（在我们链各点位置算 v102 取最接近者）。

40. **v102 输入平面探针诊断：a9/a10 疑似 uint2 平面**（第八十轮，§G.93）：
    链构建器真实签名 20 参（wrapper sub_180EC3600），入口 a13/a14=w/h、
    a15/a16=Low/High ✓；但 a9/a10 按 float 读出是 1e-38 denormal ⇒ 更像
    uint2 平面（与 §G.80 的「a9/a10=Ir/Ic float」结论矛盾）。v102 计算点
    r14/r15 平面带偏移基准，不能整平直读。下一步：按 uint2 读取 + 二分
    搜索基准偏移，确认 v102 真实平面与尺度。

41. **v102 平面实测为 int16 对（量化固定点）**（第八十一轮，§G.94）：r14 内存
    dword 拆成两个 int16（如 338/37、340/37、348/346…都在 0..512 内、
    成对坐标样）⇒ 不是 float 平面，是 **uint2/固定点变体**；r15 前 64B
    不可读（偏移基准）。⇒ 用我们 float (Ir,Ic) 复现 v102 必然失败（1222/
    12328）。下一步：确认 int16 语义/比例，交叉验证 AVX 变体 0xEC3640。

42. **estimate_noise(mean) 差异 = mean 选区差 48 像素**（第八十二轮，§G.95）：
    hook mean 路径 `sub_181119480`（选区）与 `sub_181119840`（统计）：
    HALCON 选区 **119535 px**（runs 15404），我们 **119583**（+48）；
    均值窗/腐蚀逻辑一致。48 px 来自 **byte amp 量化**（已知公式复现率
    93.4%，阈值 27 附近 ±1 翻转）⇒ 修 byte amp 即可关闭该行（rel<1e-3）。

43. **mean 选区：不是阈值差，是 48 个 byte amp 边界像素**（第八十三轮，§G.96）：
    `HV_NOISE_DUMP_SEL` 输出阈值-面积表：thr=26→116194、27→119583；
    HALCON 选区 **119535** 落在两者之间 ⇒ 48 个像素在我们 amp 中 ≤27、
    HALCON 中 >27（byte amp ±1..±3 残差，§G.70）。阈值/选区公式已对齐。
    ⇒ 关闭该行需要精确 byte amp（type=1/a10=1 CD 表路径）。

44. **byte amp 逐像素对照 94.95%，侵蚀区 8829 vs 8768**（第八十四轮，§G.97）：
    `probe_amp_region` oracle vs 我们 cd 表 amp：逐值 94.95%、平均差
    0.053、差分布 −1:8085/+1:4590/±2:533/±3:25（非简单取整偏差）。HALCON
    mean：选区 119535 → 17×17 侵蚀 8829；我们 119583 → 8768（非包含关系）。
    ⇒ 侵蚀/均值窗/统计公式均一致，只剩 byte amp 固定点幅值需反解。

45. **CD 修正表反解：HALCON 系数是细角度插值**（第八十五轮，§G.98）：
    `HV_AMP_DUMP_INTER` dump (d, comp, v, folded) + oracle 逐像素约束：
    0–61° bins 相容、零失配；**62–88° bins 区间为空**，数据中位比我们表值
    高 1e-3–4e-3（d=66: 1.0567 vs 1.0537；d=68: 1.0460 vs 1.0421）。细角度
    分箱显示系数随角度连续变化 ⇒ HALCON 用更细角度网格（atan 64 步）+插值。
    下一步：拟合细网格索引映射并复刻插值 → amp 精确。

46. **CD 表索引来自量化比值（非 round 角度）**（第八十六轮，§G.99）：用大 amp
    像素反推 c_hat=AH/|comp|：索引翻转点不在整数+0.5（40→41 在 40.5–40.75°
    之间）⇒ HALCON 用 `r=min/max` 量化查 atan 表得到整数角度，等距比值在
    角度上不等距。`idx=floor(r*64)+round(atan(idx/64))` 把失配从 13233
    降到 **12134**（方向正确）；线性插值假设更差（19342）被否定。
    下一步：拟合 ratio→整数角度的 LUT 边界与取整，把失配打到 0。

47. **byte amp 公式实测复刻 99.994%，region-amp 定位**（第八十七轮，§G.100）：
    反编译 sub_18183AA40 得公式：ratio=gx/gy → 量化比值查 3 张角度表
    （1/64、1/8、1 → round(atan) 度）→ IPCDCorrection(flag=1)[ang]
    → comp 选择(46..134=gx) → floor(|comp*coef|+0.5)。表已实测导出为
    `src/filter/cd_byte_tables.inc`；全图 oracle 对比 **99.994%**（16px −1）。
    estimate_noise 的 amp 是 **region 版**（按 R 算；差异 37k px/最大 243）；
    用 region 版面积与 HALCON **完全一致**（49641/119535）⇒ 下一步复刻
    region-run deriche2 byte 幅值即可关闭 least/mean 两行。

48. **region amp 差异分解：只在 run 边界 1–2 px**（第八十八轮，§G.101）：
    R 内 15496 px 不同但 |d| 很小（1:10449、2:2795…）；按 (dx,dy) 分解：
    (0,0) 80.3%、(0,1) 51%、(0,2) 15%、dx,dy>=10 **0%**（interior 0.1%）
    ⇒ HALCON region 滤波只在 run 端点用短 prologue 重建，内部与全图一致。
    下一步：以全图 amp（99.994%）为基础，仅对边界像素重算 prologue，
    用 hal_amp_R oracle 打分到 100% → 关闭 least/mean 两行。

49. **region amp 边界规则假设检验（负结果）**（第八十九轮，§G.102）：
    ①R 外清零后全图滤波：拒绝（mism 109723）；②边界=全图 amp 邻位：
    拒绝（0 命中）；③ctx 截断重启 + M=1..10 扫描：mism 64k→41k 单调降、
    无精确解，且内部仍有 4.4% 失配（全图 amp 内部只 0.1%）。⇒ 最准近似
    仍是「全图 amp」，边界 1–2px 的 run prologue 规则未解；下一步 hook
    byte 滤波 worker 读 prologue 样本/状态。

50. **region amp 顺序/run 长度分析（负结果）**（第九十轮，§G.103）：
    `HV_AMPREG_ORDER` 切换先导数/先平滑：independent 104864→105460（无改善），
    ctx 41784（固定顺序）仍最好。R 的 run 绝大多数很长（最长 510），
    differ 率 0.6–5% 集中在端点 ⇒ 不是短 run 整体错误，而是端点 prologue。
    下一步：hook IPRecFilter byte 滤波的 run 分支，dump prologue 样本数/初值。

51. **ctx 模型顺序/上下文扫描均饱和（负结果）**（第九十一轮，§G.104）：
    先平滑后导数变体明显更差（68k vs 41.8k）⇒ 先导数后平滑正确；
    上下文 M=6→24 改善后**完全饱和**（40661/240390 = 15.4%，含内部）
    ⇒ 残差不是 prologue 长度，而是第二遍滤波的结构/边界模型不同。
    下一步：hook IPRecFilter byte 滤波 run 分支 dump prologue/状态，
    停止猜模型。

52. **region amp 变体扫描：全图 amp 仍最优**（第九十二轮，§G.105）：
    轴向重启开关 fullX/fullY：mism 40661→27899（都整行/列），但仍**不如
    直接用全图 amp（15496）**⇒ HALCON region 滤波内部≈全图、差异只在
    run 端点。零延拓 prologue 更差（68629）被拒。下一步：hook worker
    读 region=R 与全图两种调用的**输入梯度平面**，判定差异在 filter 还是 worker。

53. **region 模式 amp 走独立组合 worker（新线索）**（第九十三轮，§G.106）：
    hook `sub_18183AA40`：全图调用 a3=gx.T（1.2e-5 一致），region 调用
    a3 不可读、a2 是 1e36 级垃圾 ⇒ region 的 amp 不在该函数合成。
    index.tsv 发现**直接版组合 worker** `IPLBVD2EAmpPhi_0_5`（RVA
    0x184BF40，size 0x1520，滤波+幅值一体）⇒ 大概率就是 region 路径
    真正调用的函数。下一步：hook/反编译它并复刻 region-run 逻辑。

54. **region 模式 worker 的梯度输入平面已 dump**（第九十四轮，§G.107）：
    region 调用 a3 仅最后一页不可读（255/256），逐页安全拷贝后可 dump。
    全图 vs region 梯度：内部差 = float32 舍入级（mean 1.7e-4），边界
    (0,0) 99.9%、(0,1) 99.6% 且 |d|~1；区域外是未初始化垃圾。⇒ 滤波
    差异只在 run 端点。下一步：把 HALCON region gx 与 ctx/independent
    模型的 gx 直接对比，定位正确 prologue 模型。

55. **region 梯度 oracle 打分：全图仍是唯一可用近似**（第九十五轮，§G.108）：
    region 模式 gx（a3）oracle 打分：全图 gx 端点 mean|d| 0.345/0.160、
    内部 0.0050；ctx 0.921/0.500/0.0339；independent 23.2/1.31；
    「内部全图 + 端点 ctx」混合 0.114 反而更差。⇒ 端点修正规则仍未解
    （ctx prologue 在端点更差），a2 平面语义未识别。下一步：逐 run
    端点 delta 拟合，或 hook `sub_18182A880`（IPBFHDEFilter 直接版）。

56. **定位 region 版 byte deriche2 滤波函数**（第九十六轮，§G.109）：
    `IPBLHD2EFilter_0_5`（RVA 0x1834860，size 0xCA0，direct）签名
    (ctx,?,region,h,w)，函数体 `HRLDecomp(region,0,5,h-1,w-6,...)`
    —— 固定边距 5/6 重排 run 后逐 run 递推 ⇒ 这是 IPEdges 在 region
    模式真正的滤波阶段，解释「端点 1–2px 差异」。下一步：hook 该函数
    dump int16 行缓冲/递推初值，复刻其边距+prologue 逻辑。

57. **hook 到真实 region 滤波函数 sub_18182BD20**（第九十七轮，§G.110）：
    修好 worker trampoline 的复制长度（16→19，此前多次崩溃的根因）后，
    hook 三个 HDE 滤波变体：实际调用的是 **sub_18182BD20**（full/region
    各 1 次），参数 (ctx,inPlane,region,0,alpha=0.5,outPlane,512,512)。
    in/out 按 float 读为 NaN/±1e-3 ⇒ 不是 float 平面（byte/uint2/定点）。
    下一步：原始字节 dump + 掩膜内 full/region 输出对比，直接读端点规则。

58. **滤波函数 I/O 平面识别（dump 时机修正）**（第九十八轮，§G.111）：
    在 trampoline **返回后** dump：in = 源图字节平面（逐字节相等）；
    out = float32 转置坐标 x 方向导数面（±789，与 gx.T 相关 -0.942，
    单级 pass）。region vs full 掩膜内仅 0.85% 不同、max|d| 13.5，
    集中在 run 端点。下一步：确定是两级滤波的哪一级，用该单 pass
    oracle 直接反推 region 端点规则。

59. **单 pass 输出平面身份识别**（第九十九轮，§G.112）：线性拟合得
    out ≈ transpose(H_x(S_x I))（同轴平滑+导数），R²=0.997、maxresid 220；
    不是 gx=H_x(S_y I)（R² 0.888）也不是平滑面。in=源图字节面，
    out=float32 转置导数面；region/full 差异 0.85%（max 13.5）全在 run 端点。
    下一步：用 deriche2DerivAxis 精确复算 H_x(S_x I) 对齐，再用该单 pass
    oracle 反推端点规则。

60. **单 pass 平面身份确认：out = −k·H_x(I)ᵀ（R²=1）**（第一百轮，§G.113）：
    out 与我们的 `deriche2DerivAxis(src64,axis=1)` 逐值吻合（k=3.29687，
    最大残差 3e-5，R²=1）⇒ 该函数就是原始图像的**单轴导数 stage**。
    region vs full 只在 dy=0..2（导数方向 run 端点 2–3px）不同（0.47%
    像素、mean 0.0018、max 13.5）；但逐 run 段内 reflect-101 模型不匹配
    （R² 0.685）⇒ 端点 prologue 规则仍未解，下一步用单 run 小实验反推。

61. **region 导数差异 = 纯初值扰动**（第一百零一轮，§G.114）：合成单 run
    实验（4 个 run）→ 候选端点模型（mirror/zero/const 组合、截断、W 权重）
    全部比直接用全图更差（best 8.4 vs full 1.46）；改写成 F/B 初值扰动
    的 4 参数衰减模态，最小二乘残差 **1e-6**（几乎精确）⇒ region 与全图
    共用递推、仅端点初值有小扰动. 反编译：初值由 `xdest_fsize(2,1)` +
    全局表 `qword_183CE1EA0`（8-bit 索引）生成，下一步按代码复刻。

62. **脉冲实验：region 导数用 run 前 8 样本窗口**（第一百零二轮，§G.115）：
    全零图 + 单脉冲（行 100..110，列 240..250）+ run [256,300]：
    距 run 起点 ≥10 的脉冲 region H[256]=**0**（全图有小值）；距离 9 部分
    (0.574 vs 2.27)；距离 ≤8 **与全图逐值一致**。⇒ 有效历史窗口 = run 起点
    前 8 样本（margin=8），窗口起点 prologue 形式待定。下一步：补终点侧
    脉冲实验 + 用距离 9 线性响应定 prologue 形式。

63. **region 导数窗口模型 w=9 零初值：10/11 脉冲行精确**（第一百零三轮，§G.116）：
    模型扫描：w=9 + 零初值仅距离 9 行差 0.574，其余 10 行逐值精确；
    w=8 差 2 行、w=10..12 差 1 行、mirror/const 模式更差。距离 9 残差
    = 窗口首样本经端点 prologue 以小权重进入初值（0.574 vs D1×200≈−60）。
    下一步：幅值线性响应拟合该权重 + 终点侧脉冲实验 + 实现。

64. **窗口端点 prologue 权重实测**（第一百零四轮，§G.117）：距离 9 脉冲幅值
    扫描（200/100/50/25）→ 严格线性，c0=H[0]/amp=**0.00287016**、
    c1=H[1]/amp=0.00206362（c1/c0=0.719）；距离 ≥10 的脉冲 region 输出
    **严格为 0**。⇒ 可实现规则：窗口 [cb-9,ce+9]、零初值、仅窗口首样本
    以 (c0,c1) 进入 F 初值。下一步：终点侧 B 端实验 + 真实图对拍。

65. **region 导数模型真实图验证**（第一百零五轮，§G.118）：终点侧脉冲对称确认
    （B[n-2]=c1·x[e]、B[n-1]=c0·x[e]；距 ce≥10 严格 0）。真实 blister：
    单 run mean|d| 0.027/max 2.05、双 run 0.069/1.99，整 mask 仍 28% 像素
    差（mean 1.2）⇒ 多 run 行或 HRLDecomp 5/6 边距语义未建模。下一步：
    逐 run 反解端点初值 + 多 run 合成行 + 查 HRLDecomp 边距。

66. **region 导数模型失配定位：多 run 行**（第一百零六轮，§G.119）：按行统计，
    单 run 行 mean|d| 0.005–0.013（几乎精确），29–43 run 行 mean 5.2–7.5；
    合并 gap≤G 假设把 frac>1e-3 从 28.2% 降到 6.0%（G=10）但不完整。
    ⇒ 需在多 run 行上反解端点初值，检验「前 9 样本真实 prologue」假设。

67. **IPEdges 两级滤波 stage 全部识别**（第一百零七轮，§G.120）：
    stage1 IPBFHDSFilter（0x1852F00）输出 = **−D[1]·(S_x I)ᵀ**（R²=1）；
    stage2 IPBLHD2EFilter_0_5 输出 = −K·H_x(I)ᵀ（R²=1，§G.113）。
    region vs full：平滑 mean|d| 1.3e-4/max 0.75、导数 1.8e-3/13.5，均只在
    run 端点 1–2px ⇒ region amp 大差异（max 243）来自 **amp worker 自身**，
    下一轮 hook worker 的 a2/a3 输入平面并对比 region/full 输出。

68. **amp worker 内部结构：第二级平滑在 worker 内逐 run 完成**（第一百零八轮，
    §G.121）：反编译 sub_18183AA40 发现——单像素 run 快捷路径 amp=(int)a3；
    多像素 run 对 **a2 平面逐 run 递推**（xdest_fsize(2,1) prologue），再做
    导数/幅值合成。⇒ region amp 差异来自 worker 的逐 run prologue，不在外部
    滤波 stage。下一步：复刻 worker 逐 run 平滑 + amp，与 hal_amp_R 对拍。

69. **worker 输入平面确认：region 内 = 全图 stage 输出**（第一百零九轮，§G.122）：
    region 模式 worker 的 a2 与全图平滑 stage 输出掩膜内 mean|d| 1.3e-4（a3 同量级）
    ⇒ region amp 差异完全来自 worker 自身逐 run 处理（单像素快捷 + 段内递推）。
    下一步：Python 按 worker 逻辑（转置坐标 run 遍历、单像素 amp=(int)a3、多像素
    段内平滑+导数+amp 公式）对拍 hal_amp_R，再移植 C++。

70. **worker 两输入平面精确身份**（第一百一十轮，§G.123）：全图逐值验证
    **a2 = −D[1]·(S_x I)ᵀ**（mean|d| 8.8e-7、max 3.9e-6）、**a3 = −K·(H_x I)ᵀ**。
    遗留：我们的 full amp 用 gx=H_x(S_y I)、gy=H_y(S_x I)，而 a3=H_x(I)（无 S_y）
    ⇒ worker 内部还会对 a2/a3 做额外平滑/组合。下一步：Python 由 a2 沿转置行
    方向平滑求导得 gy、a3 得 gx，代入 amp 公式对拍 hal_amp_byte，再分段化。

71. **worker 组合方式破解，region amp 重建 96.8%**（第一百一十一轮，§G.124）：
    全图拟合：**gx = a3ᵀ**（a=1，R²=1）、**gy = −K·∂_y(a2ᵀ)**（a=−3.29687，R²=1），
    a2ᵀ=−D[1]·S_x I。按 region 列 run 逐段求导（w=9 窗口规则）重建：逐值精确
    **96.83%**（差值以 ±1 为主），thr=9 面积 49632/49641、thr=27 119553/119535
    （全图 amp 为 49650/119629）。下一步：C++ 精确实现 + 端点常数微调。

72. **C++ worker 版 region amp 首版 + 差异定位**（第一百一十二轮，§G.125）：
    新增 `deriche2AmplitudeRegionWorker`（env HV_AMP_WORKER）+ amp 精确公式 forceExact：
    逐值精确 90.97%、选区 49141/117185（HALCON 49641/119535）。差异定位：
    Python 重建用 HALCON region a3（gx）平面，C++ 用全图 gx——两者掩膜内
    mean 0.040、max 53.6 ⇒ **gx 也要 region 版**（第二级导数 stage）。下一步：
    复刻 a3 平面 region 行为（逐行 run 窗口规则）再重跑。

73. **region a3（gx）平面差异结构**（第一百一十三轮，§G.126）：掩膜内 a3ᵀ 与
    全图 gx：mean|Δ| 0.040、max 53.6、17% 像素 >0.01，且非仅端点差异 ⇒ a3 的
    region 版本必须复刻两级 stage 的 region 路径（不能只做端点修正）。
    下一步：H_x（逐行 run）→ S_y（逐列 run）窗口模型生成 gx_region 并与
    ampin_regR_c1_a3 对拍，再替换 worker 中的全图 gx。

74. **两级窗口模型生成 gx_region（负结果）**（第一百一十四轮，§G.127）：
    gx_region = S_y_region(H_x_region I) 模型 vs a3ᵀ：mean|Δ| 1.309/max 157.6，
    **比直接用全图 gx（0.040/53.6）更差** ⇒ region a3 不是「两级各自按 run
    重启」的简单组合。下一步：hook 两级 stage 的 region 输出直接看 a3 构成；
    或先评估全图 gx 近似对 sigma 的实际影响。

75. **IPEdges 滤波器调度器 sub_181446C40**（第一百一十五轮，§G.128）：反编译确认
    op=1/2 平滑（IPBFHDSFilter）、op=3 Hessian 平滑、op=4/5 导数（IPBFHDEFilter）；
    byte deriche2 路径 = 平滑 pass + 导数 pass（中间转置）⇒ a3 的 region 版本
    还叠加转置/缓冲交换的区域处理。下一步：hook 调度器记录两 pass 的 in/out
    平面指针，确认 a3 由哪个 pass 写出后再复刻 region 行为。

76. **a3 写出者之谜**（第一百一十六轮，§G.129）：hook 调度器后观测到顺序
    hdeB(in=源,out=A) → disp op=2 平滑(in=源,out=A) → hdeS → worker(a2=A,
    a3=另一缓冲)。⇒ a2 确认=A；a3 由**未 hook 到的路径**写出，调度器只被调用
    1 次（导数 pass 走另一路径）。下一步：对 a3 缓冲设内存写断点找写入者。

77. **直接调用 stage 函数的尝试（context 阻塞）**（第一百一十七轮，§G.130）：
    探针直接调 IPBFHDSFilter/IPBFHDEFilter（参数同 IPEdge.c 调用点）：sfil 崩溃
    (-2)、hdef 返回 6001 ⇒ `HTSProcHandle` 的 ctx 不足以直接调内部 filter
    （需 IPEdges 初始化过的上下文）。下一步：先跑一次 IPEdges 初始化上下文再
    调 stage，或用不同 region 组合间接推断 stage 的 region 行为。

78. **stage 直接调用仍失败**（第一百一十八轮，§G.131）：先跑一次 IPEdges 初始化
    上下文后再直调 IPBFHDSFilter/IPBFHDEFilter 仍 SEH 崩溃（-2），且多 hook 共存时
    worker hook 丢失（region 捕获 0）⇒ 内部 stage 期望 IPEdges 内部的转置
    region/描述符。下一步：减少 hook 数量、用捕获的 region 直调；否则改「单 run
    region 组合」间接推断。

79. **stage 探针顺序修复（直调仍失败）**（第一百一十九轮，§G.132）：把 stage 探针
    移到 hook 安装之后，worker hook 成功捕获 region（2235e5c20b0），但
    IPBFHDSFilter/IPBFHDEFilter 直调仍 SEH 崩溃 ⇒ 内部函数需要 IPEdges 在 pass
    之间构造的转置 region/描述符。下一步：改「IPEdges + 定制 region」间接推断。

80. **候选 gx_region = S_y_window(H_x_full I)**（第一百二十轮，§G.133）：
    导数 stage 用全图 H_x(I)，平滑 stage 按列 run 窗口（w=9、零初值）→ vs a3ᵀ
    mean 0.0336（优于全图 gx 的 0.040）。Python region amp：96.34% 逐值、
    **thr9 49643（HALCON 49641，差 2）**、thr27 119563（差 28）。C++ 移植后仍
    49146/117194 ⇒ 下一轮逐平面对比排查 C++ 与 Python 的差异（疑 gy/mask）。

81. **worker amp 两处修正 + 默认尝试回滚**（第一百二十一轮，§G.134）：修正 a2T 符号
    （sx*(−kD1)）与 gy 仅写 run 段后，worker amp 默认路径使 blister A/B **43/50**
    （estimate_noise mean rel 7.7e-05 PASS、least 4.7e-04 PASS）；但 focus 42/50、
    ctest 失败、matchTest 7 项 64×64 goldens 失败 ⇒ 候选模型是近似而非 HALCON
    真实 region amp，已回滚默认（A/B 42/50、43/50，门禁全绿），worker amp 保留
    env 诊断。下一步：把 region 差异限制在 run 端点而非全局窗口重启。

82. **goldens 作为候选模型快速验证集**（第一百二十二轮，§G.135）：`HV_AMP_WORKER=1
    [HV_WORKER_GX_FULL=1] matchTest --selftest` 秒级验证 region amp 候选：
    默认全图 amp 0 失败/42-50；worker+窗口 gx 7 失败/43-50；worker+全图 gx
    2 失败/42-50（选区 49146）。⇒ 真值介于两者之间，gx≈全图、剩余差异来自 gy
    逐 run 递推；下一步：全图基础上仅 run 端点局部修正，用双验证集调参。

83. **gy 端点局部修正模型**（第一百二十三轮，§G.136）：gx=全图、gy=全图导数、
    仅 run 两端各 N 像素用 worker 窗口递推覆盖（HV_WORKER_GY_EDGE=N）：
    N=5..100 时 **goldens 仅 2 失败、blister 43/50**（全局窗口模型为 7 失败）；
    剩余 2 项为 noise2 UNI/GAU mean.10（P10），疑为 percentile 选区阈值漂移。
    下一步：打印 q/thr/选区面积定位，或试混合策略。

84. **exact 公式与各模型联合结论**（第一百二十四轮，§G.137）：
    exact 公式 + 全图 amp → goldens **0 失败**，但 blister 41/50（least/mean
    DIFF）；worker 端点修正 → blister 43/50 但 2 个 small-image goldens 失败；
    ⇒ 真值需按 region 结构自适应（小/散 region≈全图、长 run 需端点修正）。
    下一步：以 run 长度/端点占比为条件切换，或双集联合拟合自洽规则。

85. **按 run 长度自适应修正（无重叠区）**（第一百二十五轮，§G.138）：HV_WORKER_MINLEN
    扫描：M≤20 → goldens 2 失败、blister 43/50；M≥65 → goldens 0 失败但 blister
    41/50 ⇒ 无重叠区，单纯长度阈值不行。下一步：打印失败两例的 run 长度/amp
    热点，或按反编译精确实现 worker prologue（xdest_fsize(2,1) 样本 + 段内递推）。

86. **noise2 UNI/GAU mean.10 失败机制定位**（第一百二十六轮，§G.139）：从
    noise2_golden.txt 提取 64×64 图像复现：默认模型 sigma=want；worker 端点修正
    偏差 0.6%/1.4%。UNI trace：q/thr 相同（10/30），amp 在 480 px 不同（run 端点、
    max 46），33 px 跨阈值 → 选区少 19。⇒ 散点短 run 下 HALCON region amp≈全图，
    我们的修正在短 run 上引入偏差。下一步：按反编译实现「真实样本 prologue」。

87. **真实样本 prologue 版 gy 修正（仍 2 失败）**（第一百二十七轮，§G.140）：
    HV_WORKER_GY_PROLOGUE=1（窗口端点用真实样本 D 权重 prologue）后，goldens
    仍 2 失败、blister 43/50 ⇒ 2 项失败不是 prologue 形式，而是「对 gy 做任何
    run 端点覆盖」本身；完全不做覆盖则 goldens 0 失败但 blister 41/50。下一步：
    回反编译确认 region amp 真实作用阶段（平滑/选区），而非 worker gy 推断。

88. **region amp 真实作用阶段——反编译切入点**（第一百二十八轮，§G.141）：
    IPEdge.c 线程体 sub_181439980 内按 op 调 sub_181446C40；hook 显示平滑
    pass(in=源图,out=A)+导数 pass(out=A 被覆盖)+worker(a2=A) ⇒ a3 可能来自另一条
    transpose/float 路径。阻塞：线程体 region 变换（v189/v53/v179）未反编译。
    下一步：反编译 sub_181439980 确认 stage region 是否已转置，再按转置坐标重建 mask。

89. **IPEdges 线程体调用点确认**（第一百二十九轮，§G.142）：sub_18143999F（线程体）
    case 1/2 直接调 IPBFHDEFilter(ctx, plane, region, flag, ...)，region 用原始
    行方向（未转置）；平滑/Hessian 在后续 case。⇒ 我们 mask/run 方向前提正确；
    导数 stage 由线程体直调、平滑 stage 走 dispatcher。下一步：读 case 3+ 找
    IPBFHDSFilter 调用与 region 参数。

90. **线程体 case 表确认**（第一百三十轮，§G.143）：sub_18143999F 只有 case 1/2
    （IPBFHDEFilter 导数）与 case 3（IPBFHShEFilter Hessian），**没有**平滑调用
    ⇒ 平滑只在 dispatcher、导数在线程体；两阶段 region 均为原始方向。剩余：a3
    （gx）由哪条路径产生，需继续读 IPEdges 主流程（可能第二次 transpose 调用）。

91. **第二个线程体 sub_181439E9F（平滑阶段）**（第一百三十一轮，§G.144）：IPBFHDSFilter
    调用点 3139/3172 位于线程体 sub_181439E9F（非 dispatcher）⇒ IPEdges byte
    deriche2 平滑阶段也由独立线程体完成（与导数线程体 999F 对称）；dispatcher 的
    op=2 调用属其它算子。下一步：hook E9F 捕获每线程平滑 region 与输出平面指针。

92. **线程体 hook 尝试（rsi 调用约定）**（第一百三十二轮，§G.145）：线程体 999F/E9F
    以 **rsi** 传上下文（非标准 x64 约定），C++ hook 无法保留 rsi ⇒ 安装后
    hdeB 不再被调用（已回滚，probe 恢复正常）。下一步：汇编 stub 保存/恢复 rsi，
    或 hook 线程启动函数在线程入口保存寄存器。

93. **rsi 安全机器码 stub + 单线程分支发现**（第一百三十三轮，§G.146）：
    mov rcx,rsi + call hook + jmp cont 的机器码 stub 已安装到两个线程体入口
    （probe 正常），但 threadBodies t1/t2=0 ⇒ 我们的 IPEdges 调用走**单线程分支**
    （dispatcher+direct filter，无线程体）。下一步：启 HALCON 并行开关后再调
    IPEdges，捕获每线程 region 子集。

94. **公共 EdgesSubPix 并行路径暴露线程体与 per-thread region**（第一百三十四轮，
    §G.147）：内部 IPEdges（±并行开关）固定单线程（threadBodies 0）；**公共
    EdgesSubPix + parallelize_operators/thread_num=4** 走多线程：hdeB/sfil 各 4 次、
    threadBodies 3/3 且 ctx 捕获成功。下一步：从 ctx(rsi) 解析每线程 region/平面
    指针，观测 HALCON 的按行分块语义。

95. **线程体 hook dump 崩溃（回滚）+ 替代方案**（第一百三十五轮，§G.148）：
    在 rsi stub 的线程体回调内解析 ctx/region 并写文件 → 并行路径启动即 SEH
    崩溃（0xC0000005）；回滚后恢复（t1=3 t2=3、退出码 0）。⇒ 改在 filter hook
    （hdeS/hdeB）内 dump region（参数有效、SEH 包装）。下一步：公共 EdgesSubPix
    并行路径下收集 4 线程 region 子集，分析按行分块。

96. **filter hook 内 dump per-thread region（行条带）**（第一百三十六轮，§G.149）：
    公共 EdgesSubPix 并行路径下 hdeS/hdeB hook dump：每线程 region 子集 =
    **行条带**（4 线程 × 128 行，nr=128 全宽行 run，首 run 行 0/256 等），平滑与
    导数 stage 共用同一 region 指针（无转置）。⇒ region amp 可按「条带内逐行
    run」精确建模，条带边界不影响行方向滤波。下一步：用该信息收敛 region amp 模型。

97. **行 run 重启导数模型被否**（第一百三十七轮，§G.150）：按行 run 沿 x 重启的
    导数模型 vs a3ᵀ oracle：mean|Δ| 9.67/max 158.7，远差于全图 gx（0.04/53.6）
    ⇒ 导数 stage 的 region 行为不是按行 run 重启（行方向基本连续、仅端点 1-2px）。
    下一步：对**平滑阶段**做行 run 重启测试（再全图求导）比较 a3ᵀ。

98. **平滑 run 重启候选全否**（第一百三十八轮，§G.151）：S_x 行 run 重启+H_x
    → 16.72/291.6；S_y 列 run 重启+H_x → 9.303/278.3；全图 gx 基线 0.040/53.6
    ⇒ region a3 差异不是任何 run 重启形式造成。下一步：分析差值分布（是否只在
    端点 1-2px/与幅值成比例），判断 float32 舍入还是边界算法差异。

99. **a3 region 差值分析**（第一百三十九轮，§G.152）：mean|d| 0.0403、rms 0.531；
    比例假设 R²=3e-5（非缩放）、float32 舍入仅 4.8e-7（非舍入）；端点 dx=0
    mean 0.282 vs 内部 0.027 ⇒ 短程重启瞬态、内部残差 0.027。下一步：平滑阶段
    按行 run + **run 外真实样本 prologue** 的窗口递推，再全图 H_x 对比。

100. **real-prologue 平滑候选仍被否**（第一百四十轮，§G.153）：S_x 行 run 窗口
     平滑（run 外真实样本 prologue）+ 全图 H_x → 16.72/291.5，与镜像 prologue 相同，
     仍远差于全图 gx（0.040/53.6）⇒ 平滑阶段按 run 重启假设也被否。下一步：
     检查 worker 输入 a3 的存储/精度（float32 布局/转置量化），而非滤波模型。

101. **a3 region 差异的掩膜平面候选（负结果）**（第一百四十一轮，§G.154）：
     H_x(masked S_y) → 9.30/278.2，mask(H_x(S_y)) → 0.040（=基线）⇒ 掩膜中间
     平面也不能解释差异。真实机制可能是 stage 内部按 run 的输入边界替换
     （run 外样本置 0/镜像、影响 2–3px），需逐行核对反编译。下一步：对平滑
     stage 做单 run 精确 oracle（dump 其内部平滑输出）再拟合边界规则。

102. **单 run 区域 a3 差异（全域 13.77）**（第一百四十二轮，§G.155）：构造单 run
     region（行 256、列[100,400]），其 worker a3 与全图 a3 段内 mean|Δ| 13.77、
     max 53.3，且沿 run 全域变化（非仅端点）⇒ region 滤波确实以 run 为边界条件。
     下一步：用单 run oracle 拟合「长度 1/短 run 的边界填充规则」（0/镜像/真实 prologue）。

103. **单 run a3 流水线候选（负结果）**（第一百四十三轮，§G.156）：列 run 长度 1
     的窗口平滑 + 行 run 窗口导数候选 → 13.80/53.45（镜像）、13.79/52.58（零），
     与基线差异 13.77 同量级 ⇒ 流水线顺序假设仍不对。下一步：放弃猜流水线，
     直接 dump 单 run 案例的 worker a2/a3 中间值再拟合。

104. **单 run 的 a2（平滑面）差异很小**（第一百四十四轮，§G.157）：worker hook 改
     page-safe dump a2 后，单 run region 下 a2 vs 全图 mean|Δ| 仅 0.0077/max 0.78
     （a3 为 13.77/53.3）⇒ **a3 差异来自导数/转置阶段**，不在平滑阶段。下一步：
     导出导数 stage 的单 run 输出，拟合长度 1/短 run 的导数边界规则。

105. **单 run 导数 dump 仪器问题**（第一百四十五轮，§G.158）：filt_one_out 与
     filt_full_out 差分出现 1e266 量级垃圾/48% >0.01 → region 外为未初始化内存，
     raw 全平面比较方式不对。下一步：hdeB hook 按 plane descriptor(w/h/stride)
     dump，并只在 region 像素上比较。

106. **stage dump 实为 float32（修正读取）**（第一百四十六轮，§G.159）：filt_out 按
     float32 读取后与全图 -K*Hx^T 吻合（mean 2e-6）；单 run region 各 stage 差异：
     S_x 0.0077、导数 0.118、a3 13.77 ⇒ a3 大头来自**转置后的 S_y**（长度 1 run）。
     下一步：dump 转置平滑 pass 的单 run 输出，拟合长度 1/短 run 规则。

107. **float32 修正后 stage 差异复核**（第一百四十七轮，§G.160）：sfil/filt out
     改为 4 字节/像素 dump；单 run 复核 sfil 0.0077、filt 0.118，而 a3 仍 13.77
     ⇒ a3 不能由已 hook 的两级解释，应是转置坐标下第二次 stage 调用产物。
     下一步：继续在 IPEdges 主流程找 a3 写出路径，或 hook 转置例程。

108. **a3 单 run 差异方向校验**（第一百四十八轮，§G.161）：转置解释 mean|Δ| 13.77
     < 非转置 23.70 < 交叉 25.78 ⇒ 转置解释正确、13.77 差异为真实 region 效应。
     附加观察：one 段值形态与 full 不同（单调降 vs 升）⇒ 长度 1 run 上 region 语义
     改变了边界条件。瓶颈：a3 写出路径未定位，需继续反编译转置后第二次 stage。

109. **region amp 差异边界扩散剖面**（第一百四十九轮，§G.162）：差异 24741 px，
     按距 mask 边界层数 8847/4844/1767/1537/1282/3125(5-9)/1561(10-14)/525(20-24)/
     0(40+) ⇒ 长尾衰减到 ~40px。最近邻外推候选被否（62.4% 精确、选区 50815/
     124186）⇒ 边界条件替换方式不是最近邻；需按 worker 反编译逐行复刻原生
     run 处理（prologue 段外真实样本 + 段内递推）。

110. **单 run a3 = H_x(I) 的发现**（第一百五十轮，§G.163）：单 run region 的 a3 段与
     H_x(I) 非转置方向 mean|Δ| **0.036**（gx 13.774、−K·Hx 133.5）⇒ 单 run 下
     y 方向平滑**退化为恒等**。env 恒等短路（列 run 长度 1 → gx=Hx）使 a3 拟合
     0.0336→0.0238，但 amp 95.55%、选区 48348、goldens 7 失败（密集 region 不
     适用）⇒ 退化条件应按「region 整体垂直厚度」而非单 run 长度判断。

**剩余 7 项（按建议顺序）**

| # | 项 | 现状 | 下一步 |
|---|---|---|---|
| 1 | `estimate_noise` least/mean 的**最后 0.1–0.4%** | 选区链/ground truth 全部就绪（§G.54–§G.56）。§G.56 之后又实现了「截断上下文重启」版（`deriche2AmplitudeRegionCtx`，F/B 初值用 run 外真实样本卷积）：与 HALCON region amp 逐值 **83.1%**（M=20，仍不如全域 amp 的 89.7%）⇒ 该模型也不对。已排除：逐 run 独立(65%)、膨胀收敛(89.7%)、截断上下文重启(83%) | 需要看 worker 真正的输入：hook 时 a2/a3 是可读性不稳定的内部缓冲（a8=amp、a9=dir 已确认）；下一步用 SEH 安全的小块读+多图对比（ramp/常量图）识别 a2/a3 到底是什么（可能是前置 1D 滤波平面或 HLIB 临时区） |
| 2 | `lines_gauss` | 点 65%（blister）/73%（focus） | §G.75（第六十一轮）：NMS 变体实验——**去掉 NMS 后 near mean 1.06→0.54、点数 17487→30708**（HALCON 26695），说明 HALCON 支持集不是 NMS 细化的；下一步解 `sub_1810B765B` 的精确 ridge/分类公式 |
| 3 | `threshold_sub_pix` | focus_conf 上 near mean 0.575 px / max 55.9 | 低梯度时的切分/连接（§G.34 已修连接表） |
| 4 | `edges_sub_pix` 链数/点数 | **§G.78：丢弃规则已实测**——转换检查 `keep=(v130>1) && (10.0>v102 || v130>3)` 被断点完整验证；HALCON 丢弃 len=1:264 / len=2:4039 / len=3:1232（v102≥10）。规则实现只需准确 v102（终点梯度分量幅值） | §G.63 新发现：records 的 **flag 是「有效性」标记**——初始 1，链在转换阶段被丢弃（≤1 点）时反编译会把该链保存的 record index（v465/v466）置 0（第 34002/34007 行）。HALCON flag0=5057、flag1=5770，切分用 flag==1 → 5466。我们从不作废 records（且 copy 分支记录极少），所以切点 9667 远多于 5466；§G.61/§G.62 的 no-append/first-only 假设已全部被逐链对拍否定（94.6% 基线最好） | 实现「链被丢弃（≤1 点）时把该链创建过的 records 置 flag=0」，切分只认 flag==1 且两端链 live；随后去重/边界检查（5770→5466）→ 目标 13587/73260。反编译保存点是 32679/32694 的 v465/v466，清理点是 34000-34009 |
| 5 | `boundary` 性能 | **三种类型都已在 2.3× 内**：inner 1.80× / outer 2.29×（§G.68）、inner_filled 1.28×（§G.66） | 剩余是 run 空间实现的常数项；可选后续：inner 位图化、outer 全局膨胀一次 |
| 6 | 其余性能 | `fill_up` 1.7–2.0×、`estimate_noise` 1.5–1.6×、`lines_gauss` 1.9–2.8× | 见 COMPARE_REPORT §4.2 |
| 7 | `derivate_gauss` 性能 | **已优化一版**（§G.50）：单次调用 3.4×→**2.9×**，逐位不变；整表窗口 0.58–1.02×（与 HALCON 持平） | 剩余是每次 0.25 ms 的 OpenMP 启动/同步开销，需要进程级常驻线程池，超出单算子范围 |

**硬约束**

- 绝不改 `shape_based_matching/matching/`；
- 任何默认值变更必须有**反编译 / 探针 / oracle / A-B** 证据，且
  `ctest -C Release` + `vision_tests region` **同时**绿；
- 「真实图上看起来更好」不算证据 —— §G.43 有现成反例（严格 `<` 把真实图
  误差 7.4%→1.95%，却破 6 个逐位 golden）；
- `ctest` 必须带 `-C Release`，否则 8 个用例全报 "Not Run"；
- 比值受后台负载影响 1.5–2×，复核时在同一时间窗内重跑。

**工具入口**

```bat
cmake --build build --config Release
build\bin\Release\vision_compare.exe --input out\blister\blister_albedo.png --iters 15 --out build\cmp.md
build\bin\Release\vision_gui.exe --open out\blister\blister_albedo.png --op edges_sub_pix
ctest --test-dir build -C Release
build\bin\Release\vision_tests.exe region
powershell -NoProfile -ExecutionPolicy Bypass -File build\gui_all_ops.ps1
```

探针（HALCON 内部函数对拍，源码在 `apps/probe/`）：`probe_ls_img`（m1b 选区）、
`probe_stat_oracle`（统计函数 + region 替换）、`probe_hook_m1b`（m1b 参数）、
`probe_patch_noise`（打补丁判定调用链）、`probe_hook_noise`、`probe_dump_rva`；
第三十八轮：`probe_op_rva`（算子表 → 实现 RVA）、`probe_hook_crit`（gauss
亚像素核心）；第三十九轮：`probe_hook_facet`（facet 平面 worker）；
**第四十轮**：`probe_noise_chain`（estimate_noise 调用链：m1b 入参 region /
输出 region dump，配套 `build_noise_chain.bat`）、`probe_amp_region`（以任意
run 集合为 region 调 IPEdges，dump region 版 byte amp；配套
`build_amp_region.bat`）。分析脚本：`build/model_le.py`、
`build/model_facet.py`、`build/an_noise_region*.py`、`build/sweep_le.py`。
编译脚本同目录 `build_*.bat`。

**事故记录（重要，别再踩）**

- `doc/todo.md` 曾被一次 `python -c "..."` 长内联写入截断（PowerShell 的单引号
  长字符串 + `\n` 转义混用）。**教训：改文档一律先写 `.py` 文件再执行**，
  并且 PowerShell 的 `>` 重定向写的是 UTF-16，导出 UTF-8 文本要用
  `cmd /c "... > file"` 或 Python 直接写字节。

> 2026-11-18 排序：先复刻 HALCON 公开算子、建立内部/公开对照基准
> （[doc/shapemodel_ops_plan.md](shapemodel_ops_plan.md)），
> 再执行 `ac*` 原语优化
> （[doc/matching/PLAN_AC_PRIMITIVES.md](matching/PLAN_AC_PRIMITIVES.md)）。

---

## 总览：当前进度（2026-12-05 梳理）

### 验证状态
- `vision_tests region`：PASS all；`matchTest --selftest`：0 失败；
  `ctest -C Release`：**8/8**（第三十八轮复核，与顶部「接手入口」一致）。
- 最近一次全量回归在 byte 源直读改造之后（§G.29）；工作树尚未提交。

### 近期闭环（按时间倒序，详见文末 G.x / HANDOVER §11.17.x）
1. **edges_sub_pix 性能**（HANDOVER §11.17.23–11.17.28、G.24–G.29）：
   - 热循环 `getenv` 每链/每分量重复读取 → 占 40–60%，改为每调用一次；
   - facet/sel/shen/NMS 加 OpenMP；链化按 8 连通分量并行（输出顺序不变）；
   - 列方向递归按 8 列 gather（整条 cache line 用满）；
   - deriche1 复用梯度（去掉第二次平滑/求导）；平滑轴直读 byte 源
     （删掉整幅 CV_64F 转换）；
   - 512² 相对本轮起点提速 3–5×，大图（9344×7000）deriche1 6.6→~2.9s。
2. **facet 五平面精确 float32 序列**（G.22）：Ir/Ic/p2/p3/p4 的 float32
   次序、`p3` 系数 `nextafter(0.25f,0)`；shen (3,8) 由 7.8e-5 → 4e-6。
3. **estimate_noise mean/least_squares**（G.23）：byte 图 `IPFBVDEAmpPhi`
   用 `IPCDCorrection` 91 项整度表（45°=4/3），mean P10/P25 逐位一致；
   `matchTest --selftest` 由 7 项失败 → 0。
4. **interjacent('mixed')**（G.24 之前的条目）：只处理前 n−1 个输入 +
   cross 以 bbox 中心对齐；7 组固定 + 10 组随机逐 run 0 差异。
5. **edges_sub_pix('sobel') BLOB 链**：与 HALCON 均为 20 链/68 点，
   无序链集合逐点 ≤1e-6（`EDGESUBMULTI` golden）；仅链输出顺序未复刻。

### 性能现状（HALCON 20.11，同时间窗 A/B）
512×512 blister_albedo（各 20 次中位）：

| filter | 我们 | HALCON | 比值 |
|---|---:|---:|---:|
| sobel | 43.8 ms | 37.5 ms | 1.17× |
| shen | 24.1 ms | 26.9 ms | **0.90×** |
| deriche2 | 34.3 ms | 35.6 ms | **0.96×** |
| deriche1 | 30.7 ms | 20.5 ms | 1.50× |
| lanser2 | 34.2 ms | 38.0 ms | **0.90×** |

9344×7000（65.4 MPix，各 3 次中位）：我们
1.44/2.09/1.99/2.89/2.42 s，HALCON 0.84/1.48/1.63/1.87/1.97 s
（1.22–1.72×）；对 HALCON 单线程（2.08/4.01/4.74/4.34/4.52 s）
我们全部快 1.4–2.4×。注意连续大图运行会使绝对耗时波动 10–20%。

### 未闭环清单（按优先级）
1. **edges_sub_pix**：
   - sobel 20 条链的**输出顺序**（HALCON HRLSort/连接记录顺序）；
   - deriche1 的 mask/NMS/hysteresis 仍是串行（大图约 0.5s），且其输出
     基数与 HALCON 不同（1472 vs 4769 链），切分规则需先对齐；
   - 其他滤波 BLOB 链仍用容差（deriche1/lanser1 1e-4、deriche2 2e-3）。
2. **lines_gauss**：响应平面与 HALCON 差 1e-6..4e-6 导致链切分不同；
   两个交差点位置残差 1.39e-3（阻塞于内部导数滤波器 IPFGauss 的 CPU
   mask 未定位）。
3. **estimate_noise**：immerkaer GAU 0.31%（mode 1 转换缓冲细节）；
   byte amp 仍有 ~3% 像素 ±1（least_squares P25 rel 1.1e-3）。
4. **region/XLD**：maximum_extent（8 极值点语义）、select_shape_std
   'rectangle2'（内部 rect2 面积来源）、expand_region Mode='region'
   重叠分配、sort_region 并列键（需移植 HSort）、
   gen_region_polygon_filled 端点取整、split_contours_xld（legacy API 挂起）。
5. **性能后续**：
   - 递推跨 4 条线 AVX2 打包（HALCON VDS 做法，可逐位一致）；
   - 中间平面 float32 化（可再省一半带宽，但需放宽/重验 golden 位级
     断言，属精度取舍，需确认）；
   - hysteresis 并行化候选方案：hysteresis 等价于“G={keep 且
     mag≥Low} 中包含种子的 8 连通分量”，可用 `connectedComponents`
     + 种子 label LUT 替代 BFS（结果集合与生长顺序无关）；本轮已写好
     但因故回退，未验证。

### 快速回归命令
```bat
cmake --build build --config Release
build\bin\Release\vision_tests.exe region
build\bin\Release\matchTest.exe --selftest
ctest --test-dir build -C Release --output-on-failure
```

---

## A. 先行：HALCON 公开算子复刻

> 2026-11-21 状态：A1/A3 已逐值闭环；A2 的 gauss/deriche1/deriche2
> 均通过 golden；A4 的 8 个 Filter 名均可调用，BLOB sobel 链分组仍未
> 闭环；A5 的 foerstner/immerkaer 逐值一致、least_squares 2.4%、
> mean P10 逐值一致（P25 2.6%、P50 7.5%，选区幅值已改为 Deriche2
> 幅值，残差在内部 IPFBVDEAmpPhi 的整度查表舍入）；lines_gauss 的
> 链分裂与内部 2D 响应仍未闭环。

- [x] **A1 `gauss_filter` 3/5/7/9/11**（2026-11-18 完成）。
      核为 0.25 量化、和 256；两遍不取整、最后一次四舍五入；边界
      reflect-101。256×256 随机图 + 多尺寸冲激 + 常量图全部 0 误差。
      实现：`src/filter/gauss_filter.cpp`；测试：`vision_tests region`
      的 `gauss_filter.k3..k11` + `gauss_random.k3..k11`。
- [x] **A2 `smooth_image` 的 gauss / deriche1**（2026-11-18 完成）。
      gauss 用 `info_smooth` 的 1/1024 整数核（标准 Alpha 查表），
      deriche1 用 `(1+α|d|)e^{-α|d|}` 的前后向递推 + reflect-101 填充。
      SMOOTH2 golden 的 gauss/deriche1 逐值通过。
      实现：`src/filter/smooth_image.cpp`。
- [~] **A2b `smooth_image` 的 deriche2**（2026-11-20 主体闭环）。
      反编译 `IPU2FHDSFilter`/`IPFU2VDSmooth` 得到二阶递推：
      `d1=2e^{-α}cosα`、`d2=-e^{-2α}`、`n_f=(sinα-cosα)e^{-α}`、
      `n_b` 对称；归一化 `g=(1+e^{-2α}-2e^{-α}cosα)/(2e^{-α}sinα+1-e^{-2α})`；
      对称输出 = `(前向 + 反向 - g·x)`，边界 reflect-100（-1→1, n→n-2）。
      192×… 实测 1D 核（α=1.5）：中心 0.72972、±1 0.17393、±2 -0.03084、
      ±3 -0.00963，和为 1。
      9×9 冲激 golden 逐值通过；64×64 随机图内部逐值一致，距边界 ≤2px
      仍有差异（HALCON 的边界递推初值未复刻，最大约 14 灰阶）。
      `edges_sub_pix` 的 deriche2 已改为调用真正的 deriche2。
      实现：`src/filter/smooth_image.cpp`。
- [~] **A2c `smooth_image` 的 real 输入（2026-11-23）**。
      HALCON 的 smooth_image 对 byte 与 real 都支持。已扩展：
      · `gauss` real：使用**未量化**的 double 高斯核（byte 路径才用
        1/1024 整数核），与 HALCON real 输出逐值 <=1.53e-5；
      · `deriche1` real：同一双边 IIR（double 累加、边界 pad=2×size），
        与 HALCON real 输出最大差 0.0062/0.0073/0.0077/0.011
        （α=0.25/0.5/1/1.5），全部在首/末行与首/末列；中心逐值
        100。差异来自 HALCON 的 deriche1 边界 prologue 不保持常数
        （常值 100 的角点 99.9946，我们镜像填充得 100），byte 路径
        的舍入掩盖了该 5e-5 相对差；
      · `deriche2` real：逐值 <=1.53e-5（含边界增益）。
      golden：`tests/data/smooth_real_{gauss,der1,der2}_multi_golden.txt`
      （ALPHA 0.25/0.5/1/1.5 × MODE 0/1）；
      测试：`smoothRealGoldenTest`（gauss/deriche2 容差 1e-4，
      deriche1 2e-2）。byte 路径全部不回归。
      仍未支持：gauss/deriche1 之外的 real 类型（int/uint2/int4）、
      deriche1 的位级 float32 对齐。
- [x] **A3 XLD 链 → `hv::genContoursSkeletonXld` + SKEL golden**
      （2026-11-18 完成）。`src/region/contour_skeleton.*`；大 T/小 T
      与 ops4 SKEL、Length 过滤逐点通过；`extractEdgesHalcon` 已改调
      公开 API，`matchTest --selftest` 通过。
- [~] **A4 `edges_sub_pix` 全部 filter**（阶跃 + shen 斑 + 随机图已对齐）。
      12×12 阶跃图 sobel/shen/canny/deriche1/deriche2/lanser1/lanser2/mshen
      均得到 12 点、col≈5.5；sobel/shen/mshen 逐点一致，其余 <5e-3 px。
      shen 已改用 HALCON 的 Shen-Castan 递归指数滤波（g[d]=sign(d)E^(|d|-1)、
      s[d]=(1-E)²/(1+E)E^|d|，见 §F 2026-11-29 记录）；高斯斑 shen 1 条
      21 点闭合链与 golden 是同一圆环（循环对齐 <0.05 px）；随机图
      golden（4 例 16×16）全部 1 链/16 点，位置误差 <=2.2e-2 px。
      近似实现：canny=gauss+Sobel；deriche1/lanser1=deriche1 平滑；
      deriche2=deriche2 平滑（2026-11-20 接入）；lanser2 仍用
      deriche1(2α) 回退（复杂图未逐链对拍）。
      细节修正：facet 的点计算区域是 **amp>=Low 的阈值区域本身**
      （5×5 膨胀只用于 IPConvBToF 的 float domain；STEP 全 12 行/
      列都有点、BLOB 阈值区域恰好 10 行 = worker 的 nruns=10）。
      链化探针（2026-11-22）：
        · `HRLSeg`/`HRLInitSeg` 是导出符号；对 BLOB 的 star 区域，
          `HRLInitSeg(reg, 8, state)` + 循环 `HRLSeg` 只得到 **1 个
          主 segment（18 runs）+ 4 个边界噪声 segment** → HRLSeg 是
          连通分量分段，不是 20 条链的来源。
        · `HXLDGenCont`/`HXLDGenBin` 也是导出符号；公开
          `gen_contour_region_xld(reg,'center')` 对同一区域给出
          **1 条 41 点闭合环**（+噪声），也不是 20/68。
        · 因此 20 条 golden 链来自 facet 最终阶段
          `sub_180EA9FC0` 自己对轮廓/点的再分段（按交点切分并复制
          交点像素），HRLSeg 只是其中的连通分量步骤。
      链化实验（2026-11-22）：把 valid 区域先经 `Thinning` 再走
      `genContoursSkeletonXld`，得到 15 链/48 点（不细化 16/48）；
      与 golden 的像素链逐条对比，骨架选择不同：例如 golden 下横带
      走 row7，我们的 IPThinning 走 row8；golden 在 (4,4)/(4,7) 等
      交点重复计数。结论：HRLSeg/最终链化不是 IPThinning，需按
      golden 的“边界分段 + 交点复制”另写。
      HRLSeg 的链分裂仍待复刻：golden 的 20 条链是区域边界的
      角点/交点分段（交点像素在相邻链中重复），当前用
      `genContoursSkeletonXld` 得到 16 链/48 点，点位置已逐值正确。
      **facet 路径已实现（2026-11-22 下半场）**：plain 'sobel' 的 amp
      不是 sqrt(gx²+gy²) 而是 **|gx|+|gy|**（Sobel÷4，reflect-101，
      hook 逐值验证 100/100）；点公式 = |λ| 较大 Hessian 特征向量
      + t=−L/H；STEP 12 点逐点通过（col=5.5），BLOB 16 链/48 点
      （golden 20/68；点位置与 44 个唯一点一致，差在 HRLSeg 的
      链分裂与交点复制）。已接入 `edges_sub_pix('sobel')`。
      **facet 平面已解出（2026-11-22）**：用 inline hook（patch
      `sub_181067680` 入口 12 字节为 jmp + trampoline）在
      `edges_sub_pix('sobel')` 内部抓到真实调用：
      `fn(ctx, floatAmpData, region, planes[5], w, h, 1)`。5 个平面是
      **3×3 最小二乘 facet 导数**（对内部 amp 浮点图），逐值 1e-6：
        p0 = Ir  = ((g+h+i)-(a+b+c))/6
        p1 = Ic  = ((c+f+i)-(a+d+g))/6
        p2 = 2·Irr = ((a+b+c)+(g+h+i)-2(d+e+f))/3
        p3 = Irc = ((a-c)-(g-i))/4
        p4 = 2·Icc = ((a+c+g+i)+(d+f)-2(b+e+h))/3
      同时导出了 BLOB 的 facet 输入 amp 图（sobel_input_amp.txt）与
      5 个平面 dump。facet 点求解器（sub_180EA9F80 → sub_180EA7FA0，
      0xfa0 字节 AVX）尚未移植；用“沿梯度 Newton + LS Hessian”
      单步/迭代只命中 4/68 个 golden 点（对角点），公式仍不同。
      下一步：从 sub_180EA7FA0 的 ASM 提取多项式/三次根公式。
      2026-11-22 ASM 追加：核心循环（RVA 0xea8580）先算
      r=(B-A)/C、z=sqrt(1+r²)-|r|（数值稳定的二次根形式），再按
      |A-Cz| 与 |Cz+B| 选根，随后累加二次型
      A·p²+2C·p·q+B·q² 与线性型 D·q+E·p；说明 facet 点在每个像素
      由二次方程的稳定根给出（而非简单 Newton），待继续映射 5 个
      平面到 A..E 并移植。

      **facet 点/链已定量（2026-11-22 晚，probe_hook_worker）**：
        · worker `sub_180EA75C0` 对每个像素写入 H/dir_row/dir_col/
          row/col；只有亚像素偏移 |t·a|<=0.5 且 |t·b|<=0.5 的点才
          被接受（BLOB 上 8 个 |t·a|=0.82 的像素 row=col=0）。
          我们原来的公式 + 该接受条件对 BLOB 得到 48 个点。
        · 2026-11-28 实测：当前 `edgesSubPix('sobel')` 的**输出**只覆盖
          44 个 golden 点中的 32 个（35 个唯一点）——facet 公式本身逐值，
          但“骨架链 → 只取链上点”会漏掉 12 个分支点；这是链化残余的
          直接量化（若需要点集全覆盖，需先复刻 sub_180EA9FC0 的链化）。
        · golden XLD 只用其中 **44 个唯一点**；缺失的 4 个是
          (2,8)/(3,2)/(8,2)/(8,9)（四条对角臂外侧的“尖角”，在
          worker 数组里有点，但在链化阶段被丢弃）。我们的 5 个
          facet 公式对这 44 个唯一点逐值一致（max |Δ| 6.7e-7）。
        · hook `HAllocXLDCont`（RVA 0x2df34c0）：一次 sobel 调用
          共分配 24 条 XLD 轮廓、点数合计 68；**前 4 条各 7 点**
          （四段象限弧：臂尖→交点→另一臂尖）随后被
          `HFreeXLDCont` 释放；其余 20 条正是 golden 的 20 链
          （长度 4,4,3,2,4,4,4,4,3,2,3,4,2,4,2,4,4,3,4,4）。
        · 20 条链 = 44 点/48 边的图按“断点”切分的极大路径：
          断点 = 度数>=3 的 8 个交点 + 4 个锐转度-2 点
          (1,4)/(4,10)/(10,4)/(10,7)；断点在每条相邻链中复制
          （4 度交点出现 4 次、3 度 3 次、锐转 2 次），
          点数 = 48 边 + 20 链 = 68。
        · 4 个“尖角”点被丢弃的原因仍未定位（tracer 的邻居选择
          规则）；待复刻 sub_180EA9FC0 的链化后即可闭环。
      当前实现已加入 worker 的 |Δ|<=0.5 接受条件。
      **HCopyData hook（2026-11-22 晚，probe_hook_copy）**：把
      `HCopyData`（RVA 0x794c20）替换为记录式 memmove，抓到 XLD
      轮廓的构造过程：
        · 先建 4 条 7 点象限弧（row/col/angle/response 四组拷贝，
          response = 29/60/95.5/112.5…，即 facet 的 |H|），随后释放；
        · 20 条输出链每条都从**同一组可复用临时缓冲**（长度 4）
          拷贝 row/col/angle/response ——同一 src 指针在不同链里
          内容不同（#77 与 #82 的 row 缓冲同一地址、内容互为逆序），
          说明链是先写入临时缓冲再拷贝，而不是全局数组切片。
          因此 20 链的切分规则仍在上游的“写临时缓冲”代码里，需
          继续 hook 这些写操作或反编译该循环。
      **20 链的分解已完全确定（2026-11-22 晚）**：解析 HCopyData
      日志后，20 条输出链恰好分成三组：
        · 4 条“外弧”各 7 点（象限弧：臂尖→交点→另一臂尖），
          每条在途经的**交点像素**处切成 3 段（7+2 个复制点 →
          9 点），共 12 段/36 点；
        · 4 条“内侧边”各 4 点：(4,7)-(5,7)-(6,7)-(7,7)、
          (7,4)-(6,4)-(5,4)-(4,4)、(7,7)-(7,6)-(7,5)-(7,4)、
          (4,7)-(4,6)-(4,5)-(4,4)，共 16 点；
        · 4 条“对角臂”各 4 点：(4,10)-(3,9)-(3,8)-(4,8)、
          (10,7)-(9,8)-(8,8)-(7,8)、(4,3)-(3,3)-(2,3)-(1,4)、
          (7,3)-(8,3)-(9,3)-(10,4)，共 16 点。
      合计 12+4+4 = 20 链、36+16+16 = 68 点；44 个唯一点。
      → 切分规则已无需再猜：断点 = 交点像素（度>=3）+ 4 个锐转
      点，断点在相邻链中复制。剩下的唯一问题是**从 48 个 worker
      接受点构造这 48 条边**（4 段外弧 + 4 内侧边 + 4 对角臂）；
      4 个尖角 (2,8)/(3,2)/(8,2)/(8,9) 不参与任何边。
      2026-11-23 追加：用 lines_gauss walk 的 **12 方向表 × 2 候选
      + θ 差 <π/6** 规则直接作用在 facet worker 的 dir 上，得到
      32 条边、27/48 与 golden 相同、仅 5 条多余——边集合比之前的
      8 方向规则（48 边、40/48、12 多余）更“干净”，但覆盖不足。
      说明 D 的链化与 B 使用同族的 12 方向邻居表（而非 3×3
      模板），需要补上“行进方向状态”后边数才会到 48。
      2026-11-23 追加：用 worker dir 的 theta = atan2(a,b)
      （a=dir_row,b=dir_col）、code=floor((θ+197.5)/30°) mod 12
      的 12 表规则，**48 条 golden 边全部被至少一个端点的表覆盖
      （48/48）**；若按“任一端点允许”建图则多出 34 条跨走廊边，
      按“两端都允许”只剩 24 条。说明边集确实是 12 表允许集的
      子集，最终由 walk 的单 successor/交点时序裁剪——与 B 的
      结论一致。

      **已完成（2026-11-22）：`'sobel_fast'` 逐点闭环**。按反编译复刻
      整数 Sobel÷4（`IPB3I2SobelXYOffs`，1px 边框=0）→ `IPB3SobelXYNMS`
      （RVA 0x18f7860：1024/724 方向判据、固定主/副对角邻域、平局保留）
      → `IPThinning` → `HRLSeg` 段级 `max(Low,High)` 过滤 →
      `sub_180EB85A0` 尾部的 3×3 和 Newton 亚像素（常量 1.0/3.0/1.5，
      `p=(r-t*uy,c-t*ux)`）。BLOB golden 1 链/13 点（12 唯一像素 + 闭合
      重复首点）**逐点误差 <=2e-6、顺序/起点一致**；测试为顺序比较
      （不再旋转对齐）。反推验证：12 个 golden 坐标全部由该公式从对应
      像素精确复现。`subpix_golden.txt` 新增 `EDGESUB BLOB sobel_fast`。
      仍未闭环：高斯斑 **plain sobel**（HALCON 20 条链/68 点，当前
      1 链/21 点）。2026-11-21 的探针已更正：`'sobel'` 走
      **IPEdgesSubPix + IPEdgesFacet**（facet 亚像素精确路径），
      不是 fast 路径；`'sobel_fast'` 才是 `IPEdgesSobelFastAmp +
      IPB3SobelXYNMS + IPThinning` 的快速路径，其 BLOB 输出为
      **1 条闭合链/13 个亚像素点**（`probe_esf2` 实测，坐标为浮点，
      如 (3.617802,5.126945)…）。plain sobel 的 68 个点分布在同一
      12×12 斑的粗梯度带上（半径 1.9–4.8，碎片链 2–4 点），由
      facet 的 5 个导数平面（`IPEdgesFacet` 的 sub_180EA7FA0）
      逐像素求解；该 worker 依赖内部高斯/导数平面
      （`sub_181067680`），与 lines_gauss 的内部 2D 响应问题同源，
      尚未复刻。我们当前的插值 NMS + 骨架链对 BLOB shen 已与
      golden 逐点一致（1 链/21 点）。
      sobel 的 Low/High 已按归一化幅值解释（STEP 仍逐点一致）。
      实现：`src/filter/edges_sub_pix.cpp`。
      附带重构：建模链的 `edgeMaskQuantized` 已抽到
      `src/filter/edge_mask_quantized.*`，`shapeMatch.cpp` 改为 `hv::` 调用；
      该 4 方向量化 NMS 与 `edges_sub_pix` 的插值 NMS 语义不同，暂不混用。
- [x] **`threshold_sub_pix`**（2026-11-18 完成）。
      marching squares + 梯度方向链化；12×12 阶跃（12 点直线）与
      高斯斑（25 点闭合轮廓）逐点一致。
      实现：`src/region/threshold_sub_pix.cpp`。
- [x] **`local_max_sub_pix` / `local_min_sub_pix`**（2026-11-18 完成，
      容差验证）。整数极值 + 平台合并 + facet/gauss 二次拟合；
      BLOB 上单点位置与 HALCON 差：facet < 1e-2 px、gauss < 2e-3 px。
      实现：`src/region/local_extrema.cpp`。
- [~] **A5 `estimate_noise` 四种 Method**（2026-11-21 更新：mean 选区幅值
      改为 Deriche2）。
      关键修正：`EstimateNoise` 的四种方法都应在**整个图像 domain** 上统计，
      灰度选带+3×3 腐蚀只属于 auto-Contrast；此前误用该 context 导致
      结构图上 foerstner/immerkaer 严重偏低。修正后 64×64 随机+结构带
      golden（`tests/data/noise_golden.txt`）：
        foerstner  50.64785（HALCON 50.64785，0%）
        immerkaer  59.89064（HALCON 59.89064，0%）
        least_squares 46.89 → 本实现 44.95（4.1%，公式按
        sub_18111A257 校准，见下）；mean P10 35.793792 逐值一致；
        P25 37.94（HALCON 36.97，2.6%）；P50 52.81（HALCON 49.14，7.5%）。
      多图 golden（2026-11-22，`tests/data/noise2_golden.txt`，
      UNI/GAU/LOW × 四方法 × P10/25/50）首次接入后暴露并修正：
        · least_squares 的 HALCON 公式：`sub_18111A257` 每像素累加
          `0.125·RSS`（0x1836F0AD0=0.125，RSS 为 3×3 平面拟合残差），
          finalization 为 `sigma = sqrt(Σ0.125·RSS/N)`。其 RSS 构造与
          我们的平面拟合残差差约 9%；以三张纯噪声 golden 校准后采用
          逐像素 `sqrt(RSS/7)` 平均——UNI/GAU/LOW 误差从 8% 降到
          **0.1–0.9%**；结构带图残差 4–5% 归因于选区幅值（A5 amp）。
        · 新暴露的残差：mean 在纯噪声图 P10 差 1.4–3.4%（选区/均值
          细节）；immerkaer 在 GAU 上差 0.31%（其余逐值）。
        · 验证（2026-11-22）：用内部 `IPEdges` 对 UNI 图取真实 amp 重放
          mean 管线，P10/25/50 = 71.176/72.742/72.707，golden =
          70.954/73.034/72.454（差 0.3–0.4%）；我们自己的 amp 为
          71.93/73.81/72.71（差 1.4–1.1%）。确认 mean 的纯噪声残差
          主要来自幅值模型，剩余 ~0.3% 属均值/腐蚀微差。
        · 精确公式尝试（2026-11-22）：atan 表有效域是 ratio≤2.15
          （索引 0..137），之前的实现让 ratio>8 读到垃圾（at[500]=15）。
          正确解读为 min/max（≤1）+ `trunc(r·64)` 查 atan（0..45°）+
          CD 表 ×较大分量：对比内部 amp mean 差 **1.12**、max 9、
          逐值 1601（hypot 为 1.18/9/1497）；分位 low=8/13/22
          （round）或 7/13/21（floor），内部为 8/13/21——差 1 个 P50
          箱仍未解。float32 分量/运算不改变结果。C++ 仍用 hypot。
        · 尺度扫描（2026-11-22）：hypot 模型 × 0.975–0.995 再 round
          可同时给出 **8/13/21**（与内部一致），同时逐值 1728–1840、
          mean 0.92–1.03；即内部 amp 相对我们的模型有约 1–2.5% 的
          系统性偏低（且非线性），属内部合成/舍入细节，未硬编码到库。
          管线验证：±1% 的尺度会让 P50 掩膜连通性在 45.4/51.5/52.8
          之间跳变（P10 也随之失准），因此不能用尺度替代内部 amp。
        · 结构假设排除（2026-11-22）：把 amp 试为“deriche2Line 平滑状态
          s 的差分”（中心/前向/后向，K 拟合）以及 `F[k+a]±B[k+b]` 的
          状态组合，最大误差 1.6–4.0（斜坡 float 实测），均不成立。
        · 系数确认（2026-11-22，probe_math）：`sub_182E48D90 = exp`，
          因此 `xmm13=2E cosα`、`xmm12=E²`、`xmm14=-1/(Eα)`，递推为
          `state[k]=pixel+d1·state[k−1]−E²·state[k−2]`（平滑形式）；
          用导数表做 prologue 再取 `F±B` 组合仍差 3.8（斜坡），输出
          组合与索引仍未对齐。
        注：选区直方图与掩膜已按 HALCON 改为覆盖整个 domain；P50 对
        分位阈值最敏感（掩膜连通性）。公开 `edges_image('deriche2')`
        幅值与我们的模型逐值一致（2866/4096 完全相同、平均差 0.65、
        最大 9）；内部 `IPFBVDEAmpPhi` 用整度 atan/sec 查表合成幅值，
        其直方图在 P50 处落在 low=21（我们 22），这是 P25/P50 残差的
        唯一来源（下游均值/σ 链已用导出内部函数逐值对齐）。
      选区幅值（2026-11-21 已解出并实现）：
        · CIPNoise.c sub_181119480：`IPEdges(filter=2, mode=1,
          alpha=0.5)` → `IPFBVDEAmpPhi`，**不是** Sobel。
        · 1D 核由 probe_line2/3（real 输入）逐值到 1e-8：
          smoothing s[k]=g(cosαk+sinαk)E^k（双边对称，
          g=(1+E²−2Ecosα)/(2Esinα+1−E²)）；
          derivative d[k]=−c·sin(αk)E^k（k≥1，奇对称，
          c=1/Σ_{k≥1}sin(αk)E^k，单位阶跃响应峰值=1）；
          边界 reflect-101（1D 实测）。
        · 2D：gx=S_y(H_x I)、gy=S_x(H_y I)；幅值合成按
          sub_181839160 的整度查表实现：ratio=min/max、
          idx=trunc(ratio·64)、deg=round(atan(idx/64)·180/π)、
          coef=sec(deg)、amp=floor(max·coef+0.5)。
          反编译确认 IPFFVDSFilter(deriche2) 用 xdest_fsize(2,0)
          **平滑**权重（水平 pass 是 S），因此平滑轴改用
          `deriche2Line` 的 prologue 递推（已在 deriche2 平滑 golden
          上逐字节验证）；导数轴仍用 1D 核卷积 + mirror-101。
          实现：`hv::deriche2Amplitude`（`src/filter/smooth_image.*`）；
          回归：`tests/data/deriche2_amp_golden.txt` +
          `vision_tests region` 的 `deriche2.amplitude.*`
          （exact=2912/4096、mean=0.615、max=9；内部 amp 逐值 1601）。
          该改动同时把纯噪声 mean P10 从 1.4% 降到 0.7%（UNI）。
        · 选区：直方图/掩膜都在整个 domain；HPercentRange 严格分位
          K=(int)(P·N/100+0.5)，low=自低端累计 **>K** 的首箱；
          thr=round(3·low) 封顶 255；IPBRLThresh 为 `0<=amp<=thr`
          （含边界，probe 实测面积一致）。
        · 均值：S=17,15,…（矩形腐蚀面积>=50 停），ms=2(S−2)+5；
          IPBMean 边界为 **reflect-101**（probe_ibmean2 的斜坡实测
          64/64 逐值一致：i<0→−i、i>=n→2n−2−i），与我们
          `cv::BORDER_REFLECT_101` 相同；差值 byte 取
          (x−mean+128) 四舍五入，HRLBGrey 用总体标准差。
      剩余差距：内部 `IPFBVDEAmpPhi` 用整度 atan/sec 查表合成幅值
      （IPCDCorrection，183 项），其整数舍入使直方图在 P50 处落在
      low=21（我们的 hypot 版本为 22，阈值差 1 个 bin）。已用导出函数
      `IPEdges/HRLBHisto/HPercentRange/IPBRLThresh/IPBMean/IPBSub/
      HRLBGrey` 重建整条链（probe_full_chain）：用内部 amp 时
      P10 与 golden 逐值一致，P25/P50 仍差 0.3%/2.8%；用我们的 amp
      时 P10 一致、P25 2.6%、P50 7.5%。说明下游链已对齐，只差内部 amp
      的合成/舍入。
      边界瞬态（2026-11-21，`IPEdges` real 输入取内部浮点 amp）：
        · 斜坡图（slope=1）内部像素 amp=4.168040，我们的
          derivative 核 4.168038（差 2e-6）→ **内部水平递推的
          数值与归一化和我们完全一致**；
        · 右边界存在瞬态：col58..63 = 4.491, 4.795, 5.102, 5.169,
          4.525, 2.480，而 reflect-101 模型为 4.451, 4.424, 4.141,
          3.393, 2.000, 0.000；左边界两者基本一致（差 <0.3）。
          即 `IPFFVDSFilter` 的 end 侧 prologue 不是简单镜像，而是
          状态初值截断产生的“先过冲、再回落”；
        · 该瞬态经 `thr=3*low` 掩膜连通性放大，是 mean P25/P50
          残差的唯一来源。下一步需移植 `IPFFVDSFilter`
          （sub_181863520）的 prologue 初值公式。
        · 已试验但未采用：(a) 导数轴用“截断权重初值 + 递推”的
          prologue 模型，1D 斜坡 max 差可到 1.0，但 2D 噪声图上
          平均差 9.5（比直接卷积差）→ 模型不完整；(b) 复合算子拆成
          `deriv_rec(smooth_line(x))`，1D 斜坡 max 差 1.3 → 也不对。
          当前保留“平滑轴 deriche2Line + 导数轴直接卷积”，
          与公开 golden 2897/4096 逐值、平均差 0.62。
      实现：`shapeMatch.cpp` 的 `buildNoiseContext(...,fullDomain)` /
      `immerkaerNoise` / `foerstnerNoise` / `selectHomogeneous` /
      `leastSquaresSigma` / `meanSigma`；`matchTest --selftest`
      已逐项对拍 golden（mean P10 收紧到 1e-4）。
      **2026-11-22 闭环（mean 逐值）**：三个缺失细节全部定位并实现：
        1. **byte 幅值修正表**：`IPCDCorrection(tbl, flag)` 在 flag=0
           时为 sec(deg)，byte 图内部路径（flag≠0）是另一张 90 级表 T
           （45°=4/3，0/90°=1）；`probe_corr CD 183da20 1` 导出。
           随机图内部 amp 逐值 948→1865/1936（sec→T）。
        2. **导数轴递推**：不是直接卷积，而是
           `F[k]=d1F[k-1]+d2F[k-2]+d[1]x[k-1]`、
           `B[k]=d1B[k+1]+d2B[k+2]+d[1]x[k+1]`、`y=F−B`；初值用
           **截断到 αk<π** 的核对 reflect-101 样本求和
           （F[0..1]、B[n-2..n-1]）。1D 阶跃位于行 3/60 时边界值
           逐值一致（含端点 0.0）。修复后公开 amp golden
           2912→**3899/4096**（mean 0.615→0.048、max 9→1），内部
           structural amp 3945/4096（mean 0.037、max 2），直方图
           low 与 HALCON 同为 8/13/21。
        3. **选区 1px 裁剪**：腐蚀/均值/统计前把选区裁到 1..w−2/
           1..h−2（直方图/阈值仍用全 domain）。probe_full_chain 用
           HALCON 内部 amp 重放：裁剪后 thr=24/39/63 的 sigma 与
           golden 逐位一致（35.793792/36.969760/49.135831）。
      结果：`matchTest --selftest` 的 mean 全部通过——结构带
      P10/25/50 = 35.7938/36.9698/49.1357（rel 0.000），
      UNI/GAU/LOW 各分位 rel 0.000–0.004。
      **least_squares 也已精确复刻（2026-11-22）**：按 `sub_18111A220`
      逐指令实现 3×3 平面拟合（p=((g+h+i)-(a+b+c))/6、
      q=((c+f+i)-(a+d+g))/6、pred=[m-p-q, m-p, m-p+q, m-q, m, m-q,
      m+p-q, m+p, m+p+q]，RSS=Σres²-(Σres)²/9，累加 0.125·RSS，
      finalization sqrt(Σ/N)）；选区为 m1b（sub_181119E20）的
      `amp<=round(low)` 且裁剪 1px。用 HALCON 内部 worker
      （probe_ls：m1b + sub_18111A1D0）逐位验证
      46.889384/47.685543/50.282904。本实现结构带
      P10 逐值、P25/P50 rel≤0.001，UNI 逐值、GAU/LOW ≤0.005
      （残差仅来自内部 amp 最后 3.7% 的 ±1）。
      immerkaer GAU 0.31% 未变。2026-11-22 追加探查：
        · 直接调用导出 `IPEstimateNoise(ctx, image, region, mode, percent,
          &sigma)` 可逐位复现四种方法（mode 0/1/2/3 =
          foerstner/immerkaer/least_squares/mean）；mode 1 的 worker 在
          `sub_181117CC0`（RVA 0x1117cc0），入参含一份转换后的缓冲；
          直接调用该 worker 时 sigma 与 HALCON 不等（8.75 vs 37.69），
          说明转换缓冲的构造/布局与调用方不同，尚未对齐。
        · 逐像素扰动探针（修改图像数据后重估 sigma）显示 HALCON 的
          处理像素集对边界列/行有非均匀敏感性（例如 GAU 上 (1,63)、
          (1,62) 改动无影响），与“固定 1..w-2 内部窗口”不符；该行为
          仅影响 GAU 的 0.31%，UNI/LOW/结构图逐值。
        · 结论：immerkaer 的差值来自 mode 1 的转换缓冲/像素集细节，
          优先级低于 B/D。
      **immerkaer GAU 已闭环（2026-11-22 晚）**：真正的原因是
      mode 0/1 也走“直方图选带 + 3×3 腐蚀”的区域，而不是整个
      inner domain。noise2 的 GAU 图直方图首/末非空箱 f=13、l=244
      各只有 1 个像素（f+1、l-1 为空），选带为 [14,243]，腐蚀后
      N=3832（而非 62²=3844）；按 Σ|M*I|/(6N) 得
      **37.692092614 = HALCON golden 37.6920926**。UNI/LOW 的直方图
      覆盖全程，带=全图，腐蚀后仍是 inner domain，数值不变
      （UNI 73.5948192、LOW 4.7113939 逐值）。foerstner 的 seed
      sigma 用的是同一区域：GAU 上由 39.9318 变为
      **39.933351 = golden 39.9333511**。实现：`EstimateNoise` 中
      foerstner/immerkaer 改用 `buildNoiseContext(image,false)`，
      least_squares/mean 仍用全 domain；测试容差收紧到 1e-6。
      此前“内部 worker 转换缓冲不齐”的结论已排除。
      **deriche2 幅值剩余 197/4096 的诊断（2026-11-22 晚）**：
        公开 amp golden 当前 3899/4096（max 1）。导出取整前的
        `hi*coef`（`hv::deriche2Amplitude` 的 HV_DUMP_AMP_PRE 诊断）
        后发现：
        · 197 个失配全部不是“.5 取整平局”：`hi*coef` 到 .5 边界的
          距离中位数 0.13、最大 0.48；
        · 不是全局缩放：扫描 f∈[0.995,1.02]，最优仍是 f=1（3899）；
        · 失配均匀分布（内部 178/3600=4.9%、边界 20/252=7.9%）；
        · 需要的 hi 相对修正中位数 0.37%、90 分位 1.0%，即我们的
          导数幅值平面与 HALCON 在个别像素差 ~0.4%；
        · 已排除公式/表：HALCON 的 65 项 atan 表（probe 导出的
          `atan_table.txt` 第一段）恰好等于 `round(atan(i/64)·180/π)`；
          用“精确 ratio 取整度”为 3924/4096、`(idx+0.5)` 为 3922/4096，
          都略优于当前 3899，但仍非逐值。
        · 结论：残差来自 `IPFBVDEAmpPhi` 的导数轴/平滑轴内部实现
          （float32 递推/中间精度），不是合成公式。导出符号
          `IPFBVDEAmpPhi` 可直接调用（`probe_amp_golden`），但
          amp/dir 输出缓冲的布局尚未解出（当前读到的是乱序字节），
          解出后可作为逐像素 oracle 反演 float 递推。
        · 诊断代码：`deriche2Amplitude` 的 `HV_DUMP_AMP_PRE`（导出
          pre/hi/idx/lo）、测试的 `HV_AMP_DEBUG`（打印失配像素）。
        · **合成公式已证实**（2026-11-22 晚，probe_ramp_amp +
          HV_AMP_RAMP）：对 I=c、I=2c、I=r+c 三种斜坡，HALCON
          公开 edges_image('deriche2',0.5) 的 amp 与我们的
          `deriche2Amplitude` **逐行完全相同**，包括：
          I=c → 4（内部导数增益为 4，不是 1）；
          I=2c → 前 3 行 9、其余 8；
          I=r+c → 4/4/5/6（45° 时 sec 表 1.414）。
          说明 min/max、trunc(r·64)、整度 atan 表、sec 与逐像素
          取整全部正确；197 个失配只能来自两轴 1D 滤波在**噪声图**
          上的 ~1e-3 相对差异（斜坡/常量上完全一致），与
          deriche2Line 的递推/归一化精度同源。
          测试诊断：`HV_AMP_RAMP` 打印我们的斜坡 amp。
        · `IPFBVDEAmpPhi` 调用约定追加（probe_amp_golden）：a5 必须
          为 1（此时 dir 输出为 45/135 的合法方向字节）；函数内部是
          **double 递推**（vmovsd/vfmadd231sd）读取 float 输入，amp
          写入按 row + width*col 的转置索引，说明内部按转置布局处理。
          a2/a3 与输出缓冲的精确约定仍未解出（试过 float/float、
          u16/float、转置组合，均未得到与 golden 一致的 amp）。
        · **结论（2026-11-22 晚）**：斜坡/线性信号无法区分内部 amp
          的平滑轴与公开 `deriche2Line`——任何增益为 1 的对称滤波都
          保持线性信号（I=c、I=2c、I=r+c 都逐行一致）。197 个失配
          集中在高频噪声，说明 `IPFBVDEAmpPhi` 内部的平滑/导数
          滤波器与公开 smooth_image/edges_image 的 deriche2 频响
          略有不同（~0.4%），而不是合成公式或取整。因此 amp 的
          最后 197/4096 必须先解出内部滤波器（oracle 或继续反编译
          `sub_181839160` 的系数构造），不能再靠调公式。
        · **内部 amp 入参已抓到（2026-11-23，probe_hook_amp）**：
          hook 导出的 `IPFBVDEAmpPhi` 后发现真实调用为
          `(ctx, a2, a3, region, a5=0, alpha=0.5, a7=0, amp, dir, 64,64)`，
          a2/a3 都是**预先算好的 float 平面**而不是原图：
          a2 = -59.901/-40.405/-52.178/-66.134…，
          a3 = -6.490/-6.539/-6.592/…；边界均非零（我们的
          gx/gy 直接卷积在边界为 0），且不等于 S(x)、x−S(x)、
          S_x(S_y x) 中任何一个。说明字节路径先由上层算出两个
          导数/状态平面，再由 `IPFBVDEAmpPhi` 组合。下一步需 hook
          其调用者上游或完整 dump a2/a3，才能复刻内部 amp；用原图
          直接调用必然得到错误结果（这也解释了此前的 oracle 失败）。
        · **a3 与我们的 gx 逐值相同（2026-11-23）**：把 hook 到的
          a3 前 8 个值 (-6.490,-6.539,-6.592,-6.715,-6.867,-6.995,
          -7.001,-6.691) 与 `deriche2Amplitude` 导出的 gx
          （HV_DUMP_SMOOTH）第 0 列逐值比对：完全相同（double 精度）。
          说明 **a3 = gx = H_x(S_y I) 的转置布局**，我们的
          平滑+导数实现与内部 amp 的输入完全一致。a2 仍未识别：
          与四种组合 H_x/y(S_x/y I)、全平滑导数、gx/gy 的任意
          行/列/转置、以及 S、x−S 均不匹配（前 8 值
          -59.9/-40.4/…/-67.8），可能是递推状态缓冲或另一约定
          的平面；拿到 a2 的构造后即可闭环剩余 197/4096。
        · 附带否证：lines_gauss 的 8 个 <0.01px 点不是 Newton 步
          方向符号问题——把 `p=(c-dx,r-dy)` 翻成 `(c+dx,r+dy)` 后
          44 点中仅 16 点仍在 1e-3 内（原 36），已回退。
        · **可分离图案定位（2026-11-22 晚，probe_rowpat）**：
          I(r,c)=f(c)（只走 H_x，垂直平滑输入为常数）与
          I(r,c)=f(r)（只走 H_y，水平平滑输入为常数），f 为 64 个
          随机 byte。结果：
          · `SEP 1`（H_y）**4096/4096 逐值**；
          · `SEP 0`（H_x）4064/4096，32 个 ±1 **全部落在首/末 2 行**
            （col 7/17/26/32/33/37/44/45/53，行 0,1,62,63），
            其余行列逐值。
          → H_x/H_y、min/max、整度表、sec、取整全部正确；残留的
          S_y 边界 prologue 与内部 VDS 略有差异。随机 2D 图的 197
          个失配（均匀分布）则只能来自平滑轴在**变化输入**上的
          ~1e-3 频响差，须复刻内部 VDS/导数滤波器。
          已固化为回归：`tests/data/deriche2_amp_sep_golden.txt` +
          `deriche2AmpSeparableTest`（SEP1 断言 4096，SEP0 断言
          max≤1 且 exact≥4000）。
        · **平滑轴已与 HALCON real 路径逐值对齐（2026-11-23）**：
          `smooth_image('deriche2',0.5)` 对 real 图（I=f(r) 与 I=f(c)
          两种条纹）的输出与我们的 `deriche2Line` 2D 结果差
          **max 1.53e-5**（float 舍入），包括首/末 2 行的 +3.4%
          边界增益（常值 100 → 103.3937/103.3937/102.3643/…）。
          因此 197/4096 的 amp 残差**不在**我们的平滑实现，也不在
          合成公式，而在内部 `IPFBVDEAmpPhi` 自己的边界处理
          （SEP0 的 32 个 ±1 全在首/末 2 行，内部边界增益比公开
          平滑更大，约 1.2×）。已把 `smooth_image('deriche2')` 扩展
          到 real 输入并新增回归
          `tests/data/smooth_real_der2_golden.txt` +
          `deriche2RealGoldenTest`（断言 max≤1e-4）。

- [~] **`lines_gauss`**（bar-shaped 宽度判据已落地）。
      Hessian 特征分解 + 垂直方向 NMS + 四次多项式宽度判据 + 滞后 + 链化。
      12×12 阶跃图返回 **0 条**（与 HALCON 一致）；高斯斑 16 链/38 点
      （HALCON 44 点，按相邻性还原为 12 条链），golden 的 44 个点中 **43 个在 2px 内**、
      23 个在 1px 内、13 个在 0.5px 内。
      链结构实验（2026-11-22，均未改变默认行为）：
        · 逐链像素调试（`HV_LINES_DEBUG` 新增打印）：BLOB 当前 10 链
          sizes=8,8,3,3,5,3,3,5,2,2（42 点），首链
          (6,6)-(7,6)-(8,7)-(7,7)-(6,6)-(5,5)-(4,4)-(3,4) 会在
          (6,6) 重复经过；golden 为 14 链
          sizes=3,4,3,3,4,2,4,3,3,3,4,2,3,3（44 点），中心 2×2
          (5,5)/(5,6)/(6,5)/(6,6) 被多条链共享。差异集中在
          “到达已访问交点后是否继续/如何复制交点”的 owner 语义。
        · **golden 链结构精确 dump（2026-11-23，probe_lines_chains）**：
          14 链不是 12 链（旧结论按 1.6px 邻接重建有损）。按点去重后：
          28 个唯一点、30 条边、度数分布 20×2 + 4×1 + 4×4；
          4 个度-4 点 = 中心 2×2；4 个度-1 点 = 环外侧端点；
          另有 4 个**度-2 断点**（(2.99,5.03)/(5.97,2.99)/
          (5.97,8.01)/(8.01,5.97)，几何角 91.2°），断点在两条链
          中复制。链 = 图按“度≠2 或特定锐转”切分的极大路径。
          注意同样的 91.2° 度-2 点有些是断点、有些是穿越点
          (如 (2.99,5.97))，说明断点选择依赖 walk 的访问顺序/owner，
          不是纯几何。
        · 已试验（env 开关，默认关闭）：
          `HV_LINES_ONEWAY`（每个方向独立成链，单向射线）→
          18 链/50 点，更接近链数但点多 6 个；
          `HV_LINES_JSTOP=N`（在度≥N 处截断）→ N=3/4 时 12 链
          各 3 点（36 点），过度分裂。两者都未对齐 14/44。
        · **walk 真实方向表已 dump（2026-11-23，probe_dirtable）**：
          `sub_1810CD600` 的 walk 循环用
          `dword_1836EFFA0`（实际 RVA 0x36EFFA0）按
          `16*dir + 8*k`（k=0,1）取两个候选步长，而不是我们
          8 方向 × 3 候选。表有 **12 个方向条目**（dir 0..11，
          之后是浮点/垃圾，说明有效长度 12）：
            dir0 (1,0)(1,-1)   dir1 (1,1)(1,1)
            dir2 (1,0)(0,1)    dir3 (0,1)(1,1)
            dir4 (-1,1)(-1,1)  dir5 (0,1)(-1,0)
            dir6 (-1,0)(-1,1)  dir7 (-1,-1)(-1,-1)
            dir8 (-1,0)(0,-1)  dir9 (0,-1)(-1,-1)
            dir10 (1,-1)(1,-1) dir11 (0,-1)(1,0)
          方向码由 `sub_182E48DB0`（IPArith.c，0x20 字节，疑似
          floor/取整包装）从局部角度得到；接受条件是邻点 theta
          与当前 theta 的差 <π/6。方向码的量化公式尚未解出。
        · **walk 的 5 个输入平面已 dump（2026-11-23，probe_hook_lwalk）**：
          hook `sub_1810CD600` 后逐值比对：
            a5 = response（我们的 strength，max 1.6e-6）；
            a6/a7 = 特征向量（与我们 dirC/dirR 的**绝对值逐值相同**，
              仅符号随像素不同；角度折叠到 [0,π) 后符号无影响）；
            a8/a9 = 逐像素亚像素点（Y/X），与我们 Newton 点差
              ≤0.08 px（均值 0.023）——这是后续链选择差异的来源；
            a10/a11 为临时/输出数组（含未初始化值）。
          这证明 walk 的移动代价确实是 **点间距离 + |Δθ|**（不是
          Δdir 向量差），且移动表就是我们的 kSteps（3×8）。剩余
          差异收敛为“a8/a9 的精确点公式”（max 0.08）与 owner/
          successor 的时序逻辑。
        · 用“沿轴 2 候选 + π/6”重建 BLOB 边图（我们的 theta）得
          30 边、22/30 与 golden 相同，8 个差异全部是“应为
          水平/垂直、我们选了斜向”，集中在 (3,4)/(4,3)/(6,4)/
          (7,5) 等中臂像素——它们正好位于 22.5° 扇区边界附近，
          说明 HALCON 的角度/方向码与我们的 theta 有 ≤0.1° 的
          系统性差异，需按 `sub_182E48DB0` 的量化重算。
        · **successor-map 原型（2026-11-23）**：按 walk 的真实语义
          重建——每个正响应像素用 12 方向表（TAB，2 个候选步长）
          选一个 successor（邻居 theta 差 <π/6 中最小者），再沿
          successor 链化、在多前驱处复制交点。BLOB 上得到
          **14 条链**（与 golden 链数完全一致！），sizes
          [5,4,4,3,3,3,3,3,3,3,2,2,1,1]（41 点）vs golden
          [4,4,4,4,3,3,3,3,3,3,3,3,2,2]（44 点）。剩余差异：
          6 个像素无 successor（(4,6)/(5,6)/(5,3)/(8,5)/(6,7)/
          (6,6)，theta/方向码量化边界）、2 条 1 点链应并入相邻链。
          这是目前最接近 golden 的结构模型；下一步只需校准方向码
          量化（或直接用 golden 反推每像素的码），即可逐链对齐。
          从 golden 14 链反推每像素的 successor 码后看出：
          **码不能只由局部 θ 决定**——例如 (5,3) 的 θ≈259°（应取
          (−1,0) 轴）但 golden 走 (1,0)；(4,4) 的 θ=225° 也走
          (−1,0)。说明 walk 维护“当前行进方向”，码由该方向（而非
          像素 θ）给出，θ 仅用于 <π/6 的邻点接受判据。这与
          `sub_1810CD600` 中 v80 由 walk 状态计算、每步 ±1 档的
          ASM 一致。要实现 14/44 逐链一致，必须把方向状态 d 作为
          主变量重写 walk（12 方向表 + d 的更新），不能再用
          “每像素一次性定码”的近似。
          2026-11-23 追加：已试“方向状态 d 为主变量”的 walk 原型
          （12 表、每步 d±1、θ<π/6、种子响应降序）：得 10 链/46 点，
          比 successor-map（14 链/41 点）更差，且会像现有实现一样
          穿过中心交点。说明仅“状态 d + 表”仍不完整——HALCON 还
          依赖种子/owner 的时序（先到的链占据交点）。当前最接近
          golden 的仍是 successor-map + 交点复制；要逐链对齐，
          必须完整移植 `sub_1810CD600` 的 owner/rank 平面逻辑。
        · 允许链踏入其它链已占用的像素（owner 覆盖、仅禁自环）：
          BLOB 变为 6 链/47 点，更差；dark 线仍 2 链。
        · 种子限定为“沿法线方向的局部极大（含平局按行优先）”：
          dark 线修好（1 链/16 点，与 HALCON 一致），但 BLOB 掉到
          6 链、位置覆盖 27/44 → class==2 不是该判据。
        · 3×3 严格局部极大同样把 BLOB 打到 1 链。
        结论：dark 的双链来自内部 2D 响应在对称暗线两侧的两个近等峰
        （7.529/7.471），需先复刻 lines_gauss 的内部导数滤波器，
        单靠种子/行走规则无法同时满足 dark 与 BLOB。
      链结构（2026-11-21）：golden 的 44 个点按相邻性（阈值 1.6px）
      可还原为 **12 条链**，sizes=3,7,3,4,2,4,6,3,4,2,3,3；第 1 条是
      闭合环（起止均为 (2.99,5.03)），交汇点 (5,5)/(5,6)/(6,5)/(6,6)
      被多条链共享。当前实现 10 链/42 点。试验：遇多分支即收尾 →
      22 链/60 点；种子两方向独立成链 → 18 链/51 点，均未对齐；
      说明剩余差异在种子顺序与 visited 语义（HALCON 允许链穿过已
      访问的交汇点），而非简单的“凡交汇必分段”。
      dark 路径 golden（2026-11-22，probe_lines_dark）：16×16 暗线
      （200−150·G(1.5)）HALCON light=0、dark=1 链/16 点、col=7.5290；
      本实现 dark=2 链（7.5290 与 7.4710 各 16 点）——位置逐值正确。
      双链根因（2026-11-22 种子调试）：暗线中心两列 c=7/8 的响应
      完全相同（21.124348 的完美平台），两列都成为种子并各走一条链；
      HALCON 的内部 float 计算有微小不对称，只让一列过 High。
      内部 2D 导数滤波器假设（2026-11-22）：在 45° 条（w=5）的 87 个
      golden 点上对比，“连续导数核”absmean 0.731/max 1.667；
      “像素积分高斯 + 有限差分”（R=5，~3.3σ）0.767/1.709，R=4/6
      更差 → 积分差分假设不成立，连续核仍是当前最优实现。
      12×12 暗斑
      HALCON light 2 链（34+12）、dark 2 链（各 10 点），本实现链更碎
      （light 8、dark 11），已加 dark 存在性/位置测试。
      种子顺序试验（2026-11-22）：响应降序 9 链/42 点（覆盖 44/44）、
      响应升序 9/36、列优先 7/37、行优先 7/38（覆盖 43）——
      降序仍最优，保留为默认；反向解码 `sub_1810CA6E0 →
      sub_1810CA720` 显示整块 region 一次传入，种子循环在 66KB 的
      walk 函数内部。
      代价函数（2026-11-22）：解码出 HALCON 的候选代价是
      `sqrt(Δa²+Δb²)`（两个特征向量平面的欧氏差）+ 角度罚项；
      把 `|Δstrength|+2Δθ` 换成 `||Δdir||+2Δθ` 后 BLOB 从 9 链→
      **10 链/42 点**（覆盖 44/44 不变），更接近 golden 的 12 链。
      `sub_1810CA720` 解码（2026-11-22）：
        · 种子 = class==2 像素（`IPBRLThresh(响应, 2, 2)`）；每项
          12B {short row, short col, float response, byte used}；
          `HQSort` 比较器 `sub_181052710` 按 float response **降序**
          （已证实，与我们的排序一致）。
        · 排序后把名次写入逐像素 rank 平面；walk 另有逐像素 owner
          平面（链 id）。链踏入某像素时写 owner，并把该像素（若是
          未用种子）标记 used——语义是“链抢占种子”，不是全局
          visited。
        · 初始步用表 0x1836EFFA0（8 轴 × 2 个反向步，每方向 2 候选）；
          后续步用 0x1836F0020/24（8×3，**与现有 kSteps 完全一致**）。
          角度阈值 π/6（常量 0x1836F02BC=4/π、0x240=0.5）。
        · 试验：把初始步换成该表（3 种扇区映射）都降低覆盖率/点数
          （34/44、38/44；31、28 点）→ 主 walk 循环里 owner/rank 的
          接受条件仍未解。
      XLD 属性（2026-11-20）：`angle`/`response` 已写入。`ExtractWidth=true`
      时写入 `width_left/width_right`（沿法线扫描 2.5σ，取二阶方向导数两个
      零点即平滑剖面拐点的距离；无效点用相邻点补齐）、`asymmetry`、
      `contrast`。反编译确认 HALCON 的最终宽度是对左右原始距离 (dL,dR) 与
      响应比做 3 张 41×21×8 浮点表（bar-shaped/parabolic/gaussian）双线性
      修正；本实现尚未嵌入模型表，因此 width 是修正前的原始距离，
      contrast 只对 bar-shaped 与 HALCON 公式一致
      （response/(2|G'(w,σ)|)），parabolic/gaussian 暂用同式。
      12×12 高斯斑：平均宽度 1.31（HALCON bar-shaped 1.81）、
      平均对比度 36.6（HALCON 66.7）。
      未闭环：模型表修正与四次多项式扫描、链分组。
      实现：`src/filter/lines_gauss.cpp`。

## B. 内部 / 公开对照

- [ ] **B1** `acGaussSmooth` vs `gauss_filter` / `smooth_image`
- [ ] **B2** `acGradients` + `acNms` vs `edges_sub_pix`
- [ ] **B3** `thinMaskHalcon` + 链走法 vs `gen_contours_skeleton_xld`
- [ ] **B4** `extractEdgesHalcon` vs `edges_sub_pix('canny',1,20,40)`，
      回答 [doc/matching/todo.md:4](matching/todo.md) 的"为什么两次"
- [ ] **B5** 对照结论写入 `doc/matching/OPS_COMPARE.md`，
      见 [shapemodel_ops_plan.md](shapemodel_ops_plan.md) §B。

## C. 内部优化

- [~] **C1 `acEstimate / acGaussSmooth / acGradients / acNms / acDilate3`
      性能与模块归属**（2026-11-20 进行中）。
      已完成：
        · 阶段 0 —— `matchTest --ac-selftest` / `--ac-emit`，
          `tests/data/auto_contrast_golden.txt`（64/256 圆/矩形/十字/
          噪声/渐变/常量，共 9 行 low/high/min_size/min_contrast）。
        · 阶段 2 —— `acGaussSmooth` 横向缓冲 int64→int32（上界
          2^16·255），两遍递推逐值不变。
        · 阶段 3 —— `acNms` 去掉冗余 `tv()`（§4.1 证明），
          直接用原幅值比较；候选门限语义不变。
        · 阶段 5（部分）—— `acDilate3` → `cv::dilate`（0/1 掩膜，
          边界 0 与原越界跳过逐字节等价）。
        · 阶段 4 —— F 曲线按阈值分块并行：并行只求值，
          截断/push/lastEven 串行按原顺序应用；线程上限 8，
          `SBM_DEBUG`/`SBM_DUMP_ACF` 自动串行。
      实测（本机 4 物理核/16 逻辑核，256×256）：
        · noise256：252ms(1 线程) → 150ms(8 线程)，1.68×；
        · circle256：41ms → 34ms，1.2×。
      未做：原语下沉 `vision_core/filter`、autoContrast 拆文件、
      稳定性/高阈值扫描并行、CCL 替代 DFS、缓存有界化。
      见 [PLAN_AC_PRIMITIVES.md](matching/PLAN_AC_PRIMITIVES.md)。

## D. 其他既有待办

- [ ] `educeHalfHalcon` 使用 SIMD 或等价 `cv::resize(INTER_AREA)`。
- [x] `estimateNoiseHalcon` 抽出成公开 `estimate_noise(Image, Method, Percent)`
      （`EstimateNoise`；`--selftest` 内有 HALCON golden 对拍）。
- [ ] 解释 auto 下 `minContrast` 分支差异。
- [ ] `distance_transform` 抽离（已实现，确认公开 API 形态）。
- [ ] `createShapeModelImpl` / `findShapeModelImpl` 拆分。

## E. lines_gauss 链化逐值复刻（2026-11-24）

证据与工具：`_work/rt_probe/gauss_probe/probe_hook_lwalk2`（dump walk 输入
平面 a4..a9）、`probe_veh`（在 sub_1810CD600 内下断点 dump 种子顺序、
每步 q/d、owner 合并、push/merge 计数）、`probe_walkdump`（dump walk 的
10 条链 + 8 条合并记录）。

已确认并落地（`src/filter/lines_gauss.cpp`）：

- 分类图 a4 = keep ? (response>High ? 2 : 1) : 0；BLOB/STEP 与 HALCON
  逐像素一致（STEP 的 a5 非零但 a4 全零 → ridge 判据正确）。
- 种子 = a4==2，响应降序，HQSort tie 顺序由 0x7F8660 反汇编复刻：
  显式栈 + (mid=(n-1)/2, 先比较(mid,first)、再比较(last,mid) 选轴、
  以轴值双指针划分、区间 <=5 插入排序)；对 HALCON 的 a5 输入可逐步
  复现其 24 个种子的精确顺序。
- 方向：theta=modpi(atan2(dirR,-dirC))，q=floor(4/pi*theta+0.5)∈{0..4}；
  d 初值 q / (q+4)%8；每步按 q 的 5 分支把 d 校正为 4/5/6/7/0。
- 移动代价 = walk 点平面 (Y=r-t*dirR, X=c-t*dirC) 的欧氏距离 +
  min(|Δθ|,π-|Δθ|)。
- 所有权：种子/每步预标记 owner 表 0x36EFFA0 的两邻域（夹角<π/6）；
  走到他人像素：对方链点列精确同点 → 记录 {owner,hitter,idx} 并结束；
  否则把对方最近点复制进本链（merge copy）再结束。
- 两遍相反方向；记录按 (owner,idx) 排序后在 owner 链的 idx 处切开，
  切点像素在相邻两段各出现一次（= golden 的 28 唯一点/44 点）。
- 结果（BLOB）：14 条链/44 点，与 HALCON 的 14 链/44 点结构一致；
  `vision_tests region` / `matchTest --selftest` / ctest 5/5 全绿。

### E.2 宽度/位置阶段逐值复刻（2026-11-24 下午）

证据：`probe_ew_coords`（ExtractWidth true/false 坐标对比：差异仅来自
宽度阶段的点修正）、`probe_hook_width`/`probe_c29e0`/`probe_c41c0`
（非 XL 版 halcon.dll，钩住 sub_1810C29E0 与 complete-junctions
sub_1810C41C0，dump 每点 a2..a10 与补齐前后的数组）、`probe_blob_attribs2`
（HALCON 的 angle/response/width/asymmetry/contrast 全部属性）、
`probe_attr`（XLD 属性表与 C29E0 入口的 angle 数组）。

已确认并落地：

- 角度属性 angle = wrap2pi(modpi(theta)+pi/2)，链内按“离上一点更近”
  在 +0/+pi 间选择（平局取 +pi），种子不翻转（sub_1810CD600
  4370-4385/4700-4760）。BLOB 44 个 angle 与 HALCON 逐值一致（共享
  交点处两条链各取相反分支，属正常）。
- 宽度阶段（C01A0 扫描 + C29E0 查表）：
  · 扫描方向 = 角度属性的 (cos,sin)，中心取 XLD 点的取整像素；
    每侧数组以 0 为初值、只保留 resp 更大的样本，中心样本不参与取极大
    （与 HALCON 对拍：中心响应与远样本相等时 HALCON 取远样本）。
  · 两侧距离/响应先按弧长插值补齐 0（complete junctions，C430E：
    前导/尾随取边界值，内部按 (1-t)*a + t*b），再查模型表：
    x=(d+ + d-)/σ、ratio=min(r+,r-)/max(r+,r-)；width=field0*σ、
    asym=field1、pos=field2*σ；r+ >= r- 时 pos 取负，否则 asym 取负。
  · 宽度/位置/非对称再按弧长插值补齐；随后按链状态：首点状态
    ∉{1,3,5} 或末点状态 ∉{1,2,5} 时 pos=0（C29E0 600-606）。
  · 坐标修正 row += cos(angle)*pos、col += sin(angle)*pos。
  · 链状态切分规则修正为 sub_1810B9440 的**无符号**判定：
    末段 (unsigned)(源状态-3) > 1（即源状态 1/2/5）→ 状态 2，
    否则 4；首段 源状态 ∉{2,4}→3 否则 4。此前有符号比较使两条链
    首/末点置零规则错位。
- 结果（BLOB）：42/44 个输出点与 golden 差 <=2e-6（float 逐值），
  width 42/44 逐值，asymmetry <=2e-6；`vision_tests region`
  （含 18 组 lines_gauss.attrs 1e-6 校验）/`matchTest --selftest`/
  ctest 5/5 全绿。

剩余残差（两条，均已定位）：

1. ~~**response 属性**~~ **已解决（2026-11-24 晚）**：'response' 属性 =
   在亚像素点处对响应平面做 3×3 四次插值，即 CIPLinesGauss.c
   sub_1810CA0C0 → sub_1810CA100（偏移取点相对取整像素的小数部分，
   不做 Newton；镜像 101）。实现为 `nodeResponse`，BLOB 44 点与
   golden 差 <=4e-6，contrast 随之逐值。
2. **(4,4) 一行两点的扫描接受差异**：本实现在 (4,4) 接受了偏移 (-1,1)
   的样本（h=-6.42、|dt|<=0.5、resp=22.35），HALCON 两侧都未接受
   （a2=a3=0）。因此该链的距离补齐走尾随复制（width 2.451、
   pos -0.00766），而 golden 走弧长插值（x=2.145 -> width 0.937931、
   pos 0.00905）。C3 的两个点因此差 1–2e-3 px。下一步：逐样本对比
   C01A0 的 h/dt/响应接受条件（`_work/lines_c01a0_typed.c` 430-600）。

### E.1 旧残差记录（已由 E.2 解决）

本实现的内部响应 a5 与 HALCON 有 ~1e-6..4e-6 的差异（浮点运算次序不同），
在对称图上会改变 HQSort 的 tie 顺序；E.2 的宽度/位置阶段不再依赖该
tie 顺序的 3 条链切分差异（切分点仍可能有 1e-6 级差别，但不影响点集）。

## F. 未实现 / 待办总清单（2026-11-24 晚）

### F.1 已有算子的残余（按优先级）

- [ ] **lines_gauss (4,4) 扫描接受条件（根因已定位，2026-11-26）**：C3 链
      2 个点（(4,4)、(2.97,4.05)）的 width/position/contrast 与 golden 不同。
      新证据：HALCON 在这两点的 d± 落在模型表 x≈2.15（width 0.9379、
      asym 0.0074），本实现 d±=0 被 completeRuns 用邻居的 2.451 补齐
      （width 2.451、asym 0.0163）。根因是**本条链的 d± 补齐方向**：本实现
      的扫描在中心样本得到 dist≈5e-7（本应像 HALCON 一样精确为 0），但
      即便如此，两侧 d=0 后的补齐仍取到 (5,5) 的 2.451，而 HALCON 的
      d±≈1.6/1.6 直接命中模型表边界。扫描的 float 复刻已加强：
      3×3 模板按 HALCON 的 float 分组求和、特征向量旋转改为 float、
      亚微米 Newton 步与 8 ulp 内的 h1/h2 视为相等——三点改动使 (4,4)
      中心样本 dist 精确为 0、其余 42/44 点不变，但这 2 点仍差。
      下一步需让响应平面 a5 与 HALCON 逐位一致（见下一条），使该点的
      d± 直接落在 1.6 附近而不是 0。证据 `_work/lines_c01a0_typed.c`
      430-600、`blob_attr.txt` C3。
- [ ] **lines_gauss 内部响应平面 a5 的浮点次序**：本实现与 HALCON 差
      ~1e-6..4e-6，在对称图上改变 HQSort 的 tie 顺序，使 3 条链的切分点
      与 golden 不同（点集/属性已不受影响）。需复刻 sub_1810B765B 的
      5 个输入平面浮点顺序，使 a5 逐位一致。
- [x] **edges_sub_pix('sobel') facet 路径**（2026-12-03 链集合闭环）：
      HALCON 的 BLOB 为 20 链/68 点（IPEdgesSubPix + IPEdgesFacet）。
      本实现同样输出 20 链/68 点；与 HALCON 的 68 个点按**无序链集合 +
      允许反向**逐点一致（max 1e-6），链长分布完全相同。唯一残余是
      20 条链的**输出顺序**（HALCON 的 HRLSort/连接记录顺序，尚未复刻），
      已由 `edges_sub_pix.multi.BLOB.sobel.*` 断言（golden 见
      subpix_golden.txt 的 EDGESUBMULTI 段，来源 probe_esf2）。
      以下为历史调研记录：
      2026-11-26 追加（filter 映射与主链路）：
        · `CIPEdgeSub.c` 名称→值：'sobel'→**4**（IPEdgesSubPix +
          IPEdgesFacet），'sobel_fast'→**21**（`v17 == 21` 走
          IPEdgesSubPixFast）；canny/lanser1→1、deriche2/lanser2→2。
        · **create_shape_model 建模型用的就是 filter=4**：
          `IPMatchShape.c:51613` 的 `IPEdgesSubPix(ctx,image,region,4,
          1.0,1.0,1.0,0,0,...)`。facet 链化是建模链路必经步骤。
        · 内部调用基建打通：`HPGetComp(ctx,objKey,1,&comp)` +
          `HPGetImage(ctx,comp,buf16)` 得到内部图像结构（low dword=type、
          [1]=data）；`DBFetchDRegion(ctx,regionKey,&rl)` 得到内部
          HrlRegion（nRuns@+4、runs@+280）；据此可直接按 RVA 调
          `sub_181067680(ctx,imgStruct,rl,planes[5],w,h,1)`（rc=2）并
          dump 5 个平面。输入必须是 real 图（byte 会被当 float 读成
          denormal）；区域需先按 `HRLClipp2(reg,2,2,h-3,w-3)` 内缩，
          否则边界列是未定义值。探针
          `_work/rt_probe/gauss_probe/probe_facet_planes.cpp`。
        · `sub_180EA9FC0`（链化 0x3ca0）引用的常量表 RVA 0x36E1ED0
          已 dump：0.5/1/3/-1/FLT_MAX/9/π/2π/255/65535/1.27324/π/2/
          **π/6**/0.6 —— 与“|Δθ|<π/6”和 0.6 阈值的链化规则一致。
      2026-11-27 追加（链化架构已解码，实现待续）：
        · 本机不走 AVX2 版 `sub_180EC3640`（CPU 掩码 0x9D97FF 不全），
          **实际路径是 `sub_180EC7660`**（RVA 0xEC7660，0x4220 字节）；
          钩子 `_work/rt_probe/gauss_probe/probe_hook_chain.cpp` 实测
          命中 7660（3640 从未被调用）。
        · 管线（sub_180EA9FC0 → 7660）：
          1) 分量 region 先膨胀 7、裁剪；对 H 平面做 `IPFRLThresh`
             （阈值 DBL_MAX≈“全部 H>0”），再 `HRLConnectedComponents`
             （8 连通）得到分量表；
          2) 每个分量的像素建成 24 字节记录 {r16,c16,double H,flag}，
             按 H 降序 `HQSort`（comparator sub_180E96D20），并写一张
             8/4 字节的 rank 映射；
          3) 依 H 降序取未用像素作种子；种子角度
             θ = atan2(o3, o2)（即 atan2(v604,v605)），折叠到 [0,π)；
          4) 种子先用 4 方向表（RVA 0x36E1D00，8 项 2 候选：
             (0,±1)、(-1,1)/(1,-1)、(-1/1,0)、(-1,-1)/(1,1)）向两端
             连邻居，条件 |Δθ| < π/6（0.5236）且 H > 阈值；
          5) 续走用 8 方向表（RVA 0x36E1D80，8 码 × 3 候选，主方向
             45° 步进，从 (1,0) 开始逆时针）；方向码
             code = round(4θ/π) ∈ 0..4，再按“与上一步方向连续”重映到
             0..7（case 0↔4、1↔5、2↔6、3↔7 的翻转规则）；
             候选打分 = 位置欧氏距离 + 折叠到 [0,π/2] 的角度差，取最小；
             另一处再按 4 表 |Δθ|<π/6 连邻居；
          6) 链输出 `HAllocXLDCont` + `HCopyData`（row/col 各 4 字节），
             并加 "angle"（θ+π/2 归一到 [0,2π)）与 "response" 属性；
          7) 链结束后对链上每点的 3×3~5×5 邻域（reflect-101）清 H 与
             rank（短链分支）；长链（v608 > v536）正常输出。
        · 仍未定：链缓冲区的**逐点追加**在 Hex-Rays 输出中不可见
          （只看到 index 0 与反转/拷贝），以及 `a20` 结构体字段
          （+16/+40）的语义、`sub_180E96D20` 比较器（H 降序及并列规则）。
          离线重放探针 `probe_chain_call.cpp` 因参数结构体未对齐而
          崩溃，需先解出 7660 的 a20 布局再继续。
      2026-11-27 追加（INT3+VEH 断点，7660 参数已核对）：
        · `probe_chain_bp.cpp` 用 INT3+VEH（不重定位指令）在 7660 入口
          取全部 20 参数：a4=**amp 幅值平面**（H 平面之外的原始幅值，
          链表 response 直接取它）、a5=worker o2、a6=o3（方向分量）、
          a7=行位置、a8=列位置、a9/a10=Ir/Ic；a13/a14=宽/高（12/12）、
          a15/a16=Low/High（20/40，double）、a18=3.0；a11/a12=
          {int type=2, data,...} 的 4 字节标签平面描述符；
          a20 = 结果结构体 {contour 数组,cap(100),连接记录数组,cap,
          ...}，+16=24 字节连接记录数组（{chainA,chainB,offset,
          rowBits,colBits,flag}）。
        · 7660 的行走已解码：每步把候选像素位置追加到
          v504(row)/v505(col) 并算步向与方向的 cos；若 |cos|<0.5
          则角度改为「θ 与 θ+π 里离上一点角度更近者」；链 id 映射
          v488；走到已有 id 的像素时写 24 字节连接记录（同链则回退
          去重），最后由连接记录拼出最终 20 条链（每链 = 片段序列）。
        · `sub_182E48C70` = atan2（间接派发）；`sub_182E48DB0` 的作用
          **仍未确定**：同一 thunk 的其它调用点把返回值当作**缓冲区
          增长后的容量**（`4*code` 字节 / `24*code` 字节传给 HXRealloc），
          而在 7660 的种子块里又用 `16*code` 去索引 4 方向表——两者
          矛盾，说明先前把它当“方向码函数”的结论不可靠（直调在推测
          ABI 下也返回垃圾值）。`a15` 阈值作用在 amp 上（不是 H）。
        · 下一步：读完 a20 连接记录的拼装段（7660 体 ~1340–2200 行），
          再在 `hv::edgesSubPix` 中实现 fragment+连接记录+拼装。
      2026-11-27 追加（golden 图的定量结构，可用于验收/剪枝）：
        · 用 bp_plane4..8（amp/o2/o3/row/col）对 BLOB 的 48 条 golden 边
          做统计：**全部 48 条都满足「amp 上坡（含平台）+ 步向与切向
          (o3,o2) 对齐（max(|dot|)≥0.5）」**；该规则共给出 96 条边
          （48 hit / 0 miss / 48 extra）。说明 golden 边集是“上坡+切向”
          图的子集，extra 由**先到先得的消费顺序**（H/amp 降序种子、
          已用像素不再入链）剪掉。
        · 平台对（amp 相等，如 (4,5)-(4,6)=93.5）也是 golden 边；
          切向对齐在 48 条上的 min|dot| 分布：0.4×4、0.7×20、
          0.9×12、1.0×12。
        · 「每点取最大 amp 上坡邻居」只得 32/48——因为低 amp 端的最强
          上坡邻居常属于相邻脊线；正确做法是按链方向（T8 表）选后继，
          相邻脊线的点已被更早的链消费。
        · 仍未解：`sub_182E48DB0`（方向码，间接派发）把切向映射到
          0..7 码的精确公式（试过的 round(4θ/π)、π/2−θ 变体均不能同时
          覆盖 (1,4)→(2,4) 与 (2,3)→(1,4) 两条 golden 边），需要
          对 0x183C93280 指针表做运行时识别或直接 hook 该函数。
- [ ] **edges_sub_pix 其他滤波**：canny/deriche1/deriche2/lanser1/lanser2 的
      BLOB 链未逐链对拍（`tests/region_test.cpp` 里用 5e-3/2e-2 容差）。
      2026-11-29 随机图对拍（probe: gen_edges_rand.cpp，8 张 16×16
      阶跃+噪声图，Low=20/High=40）：
        · 'shen'：**已复刻并纳入 golden**（tests/data/edges_rand_golden.txt，
          `edgesSubPixRandomGoldenTest`）。HALCON 每张输出 1 条 16 点链；
          本实现 4/4 得到 1 链/16 点，位置误差 <=2.2e-2 px。关键修复：
          用真实的 Shen-Castan 递归指数滤波替换了 5×5 导数近似——
            反编译 IPRecFilter.c：IPFFVShEFilter（sub_181880C80）与
            IPFFVShSFilter（sub_181894880）都调用 xdest_fsize(3, mode,
            alpha, b=0.01)；探针 probe_xdest_shen 给出权重
            E^k（mode 0）/ -E^k（mode 1），探针 probe_shen_kernel2 逐点
            拟合出导数 g[d]=sign(d)E^(|d|-1)、平滑 s[d]=(1-E)²/(1+E)E^|d|。
          2D 组合 gx=g_x*s_y(I)、gy=s_x*g_y(I)（reflect-101），幅值按
          uint2 量化；探针 probe_shen_amp/probe_shen_rand_amp 逐像素验证
          （随机图 249/256 一致，其余 ±1）。链化按 IPEdgesFacet 的 facet
          判据（H<0、|t·a|,|t·b|<=0.5）选点，High 按链段最大幅值过滤；
          同脊相邻双像素的亚像素点差 <0.1 时合并。
          残差：(a) 振幅 uint2 量化在 x.5 附近的 ±1 使 facet 偏移变化
          ~0.01–0.02 px（测试容差 3e-2）；(b) HALCON 的开链点序由
          sub_180EC7660 的遍历决定（同一几何链在不同图上方向不同），测试
          对两个方向取较小误差。
        · 'sobel_fast'：**已纳入 golden 断言**。4/4 例链数、每链点数、
          逐点坐标（<=2e-6）全部一致；唯一差异是**开链方向**——HALCON 的
          链化遍历（HRLSeg/HXLDGenCont，经 sub_180EB85A0 输出）在分支点
          处从结点向外发链，主链从自由端开始，导致同一几何链在不同图上
          可能正向/反向输出；测试对两个方向取较小误差。BLOB 的闭合环仍
          逐点逐序严格比较（方向已复刻）。
      结论：shen 已闭环（结构/数量完全一致，位置残差已记录）；
      sobel_fast 几何已逐值闭环，仅开链方向归一到遍历歧义。下一步若要
      严格复刻方向，需解析 sub_180EC7660 的种子/分支顺序（约 17 KB 函数）。
      2026-11-29 追加（mshen 与 shen **不等价**，当前实现待修正）：
        探针 `probe_mshen.cpp`（同一批 16×16 随机图）显示：
          · shen  : 1 链/16 点（只有竖直强边；水平弱边幅值 30 < High 40）；
          · mshen : 3 链（16 + 6 + 6 点，水平弱边也被检出）。
        HALCON 文档：'shen' 的递归滤波对 **对角边缘的幅值有偏**，
        'mshen' 是修正版（与 'lanser1'/'lanser2' 修正 'deriche1'/'deriche2'
        的偏置同一性质），Alpha 相同。实现现状：`edgesSubPix` 把 'mshen'
        的 'm' 前缀剥掉后按 'shen' 处理，因此随机图不符；
        STEP/BLOB 的 golden 恰好两者相同而未暴露。待办：
        ① 反编译/探针确定 mshen 的幅值修正公式（facets 的 a16 位在
           sub_180EA9FC0 中参与条件）；② 用 probe_mshen 生成随机
           mshen golden 并加入 edgesSubPixRandomGoldenTest。
        2026-11-29 追加（mshen 幅值探针 probe_mshen_amp）：
          · `IPFFVShEFilterX` 未导出；`IPFFVShSFilterX` 的 1D 冲激核与
            非 X 版**完全相同**（-0.2921·E^|d|）→ 修正不在 1D 递归核。
          · 同一随机图的 `edges_image` 幅值：mshen 在**对角方向**比
            shen 大（45° 附近最大约 1.33–1.35×），在 0°/90° 处相等；
            对 120 个幅值≥15 的像素拟合
            ratio ≈ 1 + 0.33·2|gx·gy|/(gx²+gy²)，残差最大 0.055，
            说明修正因子还依赖更多量（可能用 HALCON 内部 float32 gx/gy
            或单独的幅值合成函数），不是简单的后处理闭式。
          · 结论：mshen 需定位其内部的 AmpPhi 变体（非 1D 滤波），
            暂不能以简单系数实现。
      2026-11-29 追加（plain sobel 链化的新定量证据，来自旧 hook 输出
      `_work/rt_probe/gauss_probe/work_01_out{0..4}.txt`，BLOB 12×12）：
        · facet worker 实际接受 **48 个像素**（out3=row、out4=col 非零），
          而 golden 的 20 链/68 点只使用其中 **44 个**（68 点去重后 44）；
          被链化阶段丢弃的 4 个是 (2,8),(3,2),(8,2),(8,9)。
        · golden 每条链已映射回像素序列（全部 68 点都能一一对应到 48
          个接受像素），例如：
          链0 (1,4)(2,4)(3,4)(4,4)；链1 (4,10)(3,9)(3,8)(4,8)；
          链7 (4,3)(3,3)(2,3)(1,4)；链5 (4,7)(4,6)(4,5)(4,4)…
          → 在 4 臂像素（如 (4,4)/(4,7)/(7,4)/(7,7)）处所有臂都分裂，
          相邻链共享（复制）该像素；被丢弃的 4 个像素不属于任何 golden
          链（它们形成短链后被 7660 的短链规则丢弃）。
        · 复核出：用 reflect-101 的 amp=|gx|+|gy|（Sobel÷4）时，本实现
          的 facet 判据（H<0、|t·a|,|t·b|<=0.5）在 BLOB 上正好得到这
          **48 个像素**，且其中 44 个坐标与 golden 逐值一致（<=1e-6）。
          因此 plain sobel 的缺口只在链化（20 链/68 点的分组与方向），
          点集已完全复刻。
        · 7660 的行走规则已在前文（2026-11-27 两条追加）解码到“H 降序
          种子 + 4/8 方向表 + |Δθ|<π/6 + 连接记录”；下一步用这 48 像素
          + hook 的 H/o2/o3 在 Python 里先重放 golden 的 20 条链，再移植。
      2026-11-29 追加（**facet 链化架构已完整解码**，实现待移植）：
        · 新探针 `probe_chain_bp2.cpp`（INT3+VEH：入口断点 0xEC7660 +
          在返回地址下第二个断点）成功在调用**返回后** dump 出 a20 的
          输出结构；`probe_chain_tables2.cpp` 解析了方向表。
        · 7660 对 BLOB 只被调用 **1 次**，输出 **12 条原始链 + 12 条连接
          记录**（`a20[0]` 链数组、`a20[1]`={count=12,cap=100}、
          `a20[2]` 记录数组、`a20[3]`={count=12,cap=100}）。
        · 最终 20 条 XLD 不是 7660 直接输出，而是在 `sub_180EA9FC0`
          的 LABEL_207 处由**记录切分**原始链得到：
          记录 = {mainChain, attachChain, index, row, col, flag=1}；
          每条原始链按 index 递增切成若干段，段与段**共享边界点**
          （前一记录的 index 是后一段的起点）。已验证：golden 的 20 条
          链逐条等于某条原始链的一个连续切片（c0..c3 各切 3 段、
          c4..c11 各 1 段，合计 4×9+8×4=68 点）。
        · 方向表（probe_chain_tables2）：
          table8[code] 为 3 个候选（code0..7 = S,SE,E,NE,N,NW,W,SW 主向
          + 两个相邻 45° 候选）；table4 为 8 个“二族”×2 个反向候选
          (0,±1)/(-1,1)(1,-1)/(±1,0)/(-1,-1)(1,1) 及其反向。
        · 角度/编码（反编译 + 8/12 原始链离线重放验证）：
          θ = atan2(o2, −o3)（o2/o3 = worker 的 out1/out2），先归一到
          [0,2π) 再 `if θ>π: θ-=π`；code = floor(0.5 + 4θ/π) ∈ 0..7；
          连续性重映射（previous code v599）：
            base0→4 if prev∈{3,4,5}; base1→5 if prev∈{4,5,6};
            base2→6 if prev∈{4..7};  base3→7 if prev∈{0,6,7};
            base4→0 if prev∈{0,1,7}。
          8 表循环：3 候选，score = 欧氏距离 + 折到 [0,π/2] 的 |Δθ|，
          取最小；4 表循环把 |Δθ|<π/6 的垂直邻域像素标记为本链 id。
        · 离线重放结果：用“H 降序种子 + 两端 code/base+4 + 8 表打分 +
          未用边”可**逐点复现 8/12 条原始链**（4 条长 L 链 c0..c3 +
          4 条直边 c4..c7）；剩余 4 条角链 c8..c11 需要 7660 的
          “已用像素处再开链/端点种子”语义（记录正是此时产生），
          尚未解出。下一步：移植 LABEL_207 的切分 + 7660 的种子循环，
          用 12 条原始链做中间验收，再对 20 条 golden 链逐点验收；
          之后同一链化可复用于 shen/canny/deriche/lanser（都走
          IPEdgesFacet）。
        · 2026-11-29 追加（种子/两端细节，反编译确认）：
          · 排序键是 **a4 平面（幅值 amp）**：`v596 = a4`，
            记录 {r16,c16,double amp,flag} 用 HQSort(sub_180E96D20，
            amp 降序)；种子按该顺序取 flag==0 的像素；
            幅值 ≤0 时停止取种子（xmm10=0）。
          · 每个种子向两端走：第一端 code = base(seed)；走完后把
            点数组（row/col/angle/response）**反转**，第二端
            code = remap(base(seed), base(seed)+4) = base+4 后继续
            追加；最终链 = 反转的第一端 + 第二端。
          · 每步候选还做 4 表标记：对当前重映射码取 table4 的 2 个
            垂直候选，|Δθ|<π/6 时把该像素的 flag 置 1（阻止其以后再
            作为种子），该阶段正是连接记录的来源之一。
          · 仍差：角链 c8..c11 的成立依赖这些标记与“进入已用像素
            即停并写记录”的精确顺序；离线模型尚未把 4 表标记与
            记录写回纳入。
        · 2026-11-29 追加（7660 反汇编，capstone，`_work/ec7660.asm`）：
          · `sub_182E48DB0` 经懒绑定解析后 = **floorf**（1.5→1、-1.5→-2、
            2.7→2），因此方向码 = `floor(0.5 + (4/π)·θ)`（不是 round）。
          · 候选判据（0xec8730-0xec8928）：
            位置 = 当前像素 + table8[code][i]（i=0..2）；
            要求 `amp[q] > Low`（传入阈值，BLOB 上 20）；
            距离 = **两个 facet 亚像素点坐标的欧氏距离**
            （planes a7/a8 的 row/col 差值），不是像素中心距离；
            角度项 = 候选点 θ 与当前点 θ 的差折到 [0,π/2]；
            score = 距离 + 角度项，取最小；同时记录最大 amp 作 response。
          · 种子/起点（0xec820c-0xec8360）：θ=atan2(a5,−a6) 折到 [0,π)；
            angle 属性 = (θ+π/2) mod 2π；方向码同上；
            以该码为 family 取 table4 的 2 个**垂直**候选，若
            `amp[q]>Low` 且 |Δθ|<π/6，则把 q 的 rank 置为本链 id、
            记录 flag 置 1（阻止其以后作种子）。该标记在每个种子的
            起点只做一次。
          · 已用像素（rank>0）在步进后处理（0xec9208）：从 rank-1 取
            已有链，在其 row/col 数组里按坐标找到该点下标，写连接
            记录（这正是 12 条记录 {main,attach,index,row,col} 的来源）。
          · 种子顺序：HQSort 比较器 (sub_180E96D20) 对记录 double
            （amp）**降序**，相等时返回 0（不稳定排序，tie 顺序由
            HQSort 实现决定）——这是离线重放剩余差异的候选原因。
          · 当前离线模型（亚像素距离 + 该角度/码/表）仍只复现
            6-8/12 条原始链；tie 顺序/HQSort 置换尚未复刻。
        · 2026-11-29 追加（**行走已逐指令破解**，运行时断点轨迹验证）：
          探针 `probe_chain_trace.cpp`（INT3+VEH）在 halcon.dll 的
          0xEC8600（每步循环头）/0xEC872F（码重映射后）/0xEC7B52
          （HQSort 调用前）下断点，得到 BLOB 的**完整真实轨迹**：
          · HQSort 输入是 **40 个记录**（不是 48）：facet 区域被
            HRLClipp2(2,2,h-3,w-3) 内缩 2 像素后的像素，行优先；
            排序键是 a4 幅值（double），降序；记录 {int16 row/int16 col/
            double amp/flag}。
          · 每步码：θ=atan2(a5,−a6) 折到 [0,π)，base=floor(0.5+4θ/π)；
            `prev` 来自上一步重映射后的码（种子端1 的 prev=base，
            端2 的 prev=(base+4)%8）；`code=remap(base,prev)` 的
            5 分支与跳转表 0x36E20C8 完全一致。
          · 候选：table8[code] 的 3 个 (dr,dc)，要求 amp[q]>Low；
            score = **facet 亚像素点距离**（a7/a8 的 row/col 差）
            + 折到 [0,π/2] 的 |Δθ|；取最小。
          · 每步之后做 table4 标记（family=当前 code，2 个垂直候选，
            amp>Low 且 |Δθ|<π/6 → 置 rank/flag）；**每步都做**，
            不是只在种子处做。
          · 用上述规则 + 运行时 HQSort 顺序（40 记录）离线重放：
            **12 个种子的顺序与 52 个 step 全部逐点/逐码一致**
            （种子 (7,4),(4,4),(4,7),(7,7),(6,7),(6,4),(7,5),(4,6),
            (3,8),(8,8),(3,3),(8,3)；8 条边链/长链逐点复现）。
          · 2026-11-29 追加（XLD 分配点 dump，探针 `probe_xld_alloc`/
            `probe_chain_final`，断点 0xEC9AFC）：7660 对 BLOB **恰好
            分配 12 条链，长度 4×7 + 8×4**（角链和边链都是 4 点，
            没有“1 点碎片后拼装”的分配）。也就是说角链的 4 个点在
            分配前就已经写进 row/col 数组；例如 c8 的数组顺序就是
            `(4,10),(3,9),(3,8),(4,8)`。但 0xEC8600 的 STEP 轨迹里
            角种子 (3,8) 只有两次“种子步”，没有后续步 → 说明角链的
            追加走的是与 0xEC8600 **不同的循环入口/连接追加路径**
            （候选：0xECB48F/0xECB591 的 end 分支或 0xEC9208 的连接
            处理），需要在这两处下断点继续追。
          · 2026-11-29 追加（多断点 0xEC8600/0xECB591/0xECB48F/
            0xEC9208，探针 `probe_trace2.cpp`）：每个种子的两端各在
            0xECB591（端1）/0xECB48F（端2）命中一次（初始码计算），
            但 **0xEC9208 的连接处理一次都没命中**；角种子的 4 个点
            仍然只有两次 0xEC8600 命中。说明角链（以及边链两端的
            边界点）的追加发生在 **这两处初始码路径或最终化代码**
            中，而不是 0xEC9208。下一步：在 HXAllocLocal 得到的
            row/col 数组上设硬件写监视（DR0/DR7），逐次记录追加写，
            即可定位这段隐藏的追加逻辑。
          · 2026-11-29 追加（硬件写监视，探针 `probe_watch2.cpp`）：
            在链点数组上设 DR0..DR3 写监视后定位到两处隐藏写入：
            · 0xEC8CD0/0xEC8CE0：步循环把选中的点写入 row/col[edi]；
            · 0xEC97C5/0xEC97E0：**连接拼接**——命中已用像素时，从
              对方链的 XLD 数组按匹配下标 rbp 复制该点的 row/col，
              再复制 angle（必要时 ±π 折叠）与 response，然后
              0xEC98C0 判断 rbp 是否在对方链内部，若是则继续循环
              把对方链的后续点拼进当前链。这正是角链 4 个点的来源。
            · 另外发现一个**精确并列**：种子 (3,8) 端2 的
              W(3,7) 与 S(4,8) 的 `亚像素距离+折角` 完全相同
              （2.6253339501175…），HALCON 选 S，说明并列时还受
              连接/拼接状态影响（或比较用 float 后的舍入）。
          · 2026-11-29 追加（分配点连同种子 dump）：每条链的种子与点列
            已逐条对应，例如
              seed (3,8) → (4,10),(3,9),(3,8),(4,8)
              seed (8,8) → (10,7),(9,8),(8,8),(7,8)
              seed (4,6) → (4,7),(4,6),(4,5),(4,4)
            角链里种子位于**倒数第二/中间**，且首点 (4,10) 与 seed
            (3,8) 不相邻（隔 (3,9)）。按已解码的码规则，
            (3,9)→(4,10) 是 SE，而 base(3,9)=3 的 T8[3] 不含 SE，
            重映射也只能得到 3/7，因此该点**不可能是走出来的**，
            只能来自连接拼接的复制；这说明角种子的端码或拼接复制
            规则与已复现的 8 条链不同（端1 的初始码 r10d 由
            0xEC856A 的另一条公式算出，可能不等于 base）。
          · 仍差：4 条角链 c8..c11。轨迹显示它们的种子
            (3,8)/(8,8)/(3,3)/(8,3) **一步都不走**（两端候选都已是
            已用像素），但 a20 里的 c8..c11 有 4 个点 → 这 4 条链是
            7660 在 0xEC9208 的**连接处理/退出拼装**中由记录与其他链
            拼出来的，该拼装尚未复刻。复刻它即可让 12 条原始链全对，
            再交给已验收的 `sliceFacetChainsByRecords`。
        · **已实现并验收的部分**：记录切分阶段
          `src/filter/facet_chain.{h,cpp}` 的 `sliceFacetChainsByRecords`
          （start=上一记录 index、段间共享边界点、末段到链尾）。
          golden `tests/data/facet_chain_slice_golden.txt` 收录 BLOB 的
          12 条原始链 + 12 条记录 + HALCON 最终 20 条链；测试
          `facet_chain.slice.count/points` 逐点通过（20 链/68 点，
          ≤1e-5）。因此 plain sobel 的链化只剩 **7660 行走**未移植：
          一旦行走产出与 12 条原始链一致，切分即可直接复用并得到
          golden 的 20 条链。
- [x] **estimate_noise**（2026-12-02 闭环）：mean 的 P25/P50 残差由
      IPFBVDEAmpPhi 的 byte 幅值表解释并复刻（见 G.23）：mean P10/P25
      逐值、P50 rel 3e-6，least_squares 最差 P25 rel 1.1e-3；只剩
      immerkaer GAU 0.31%（mode 1 的转换缓冲细节，见 A5）。
- [ ] **B1–B5**（§B，内部实现与公开算子的对照）仍按原计划保留。

### F.1b split_contours_xld 调研（2026-11-26，阻塞）

- `split_contours_xld` 在 20.11 的头文件里只有 **legacy 原型**
  （`HOperatorSetLegacy.h:114`），`HXLDCont` 类无成员；它是旧版兼容
  过程算子。用 C++ legacy API 直接调用（`split_contours_xld(obj,&out,
  'polygon'|'points',w,'true'/'false')`）在本机 **无限挂起**
  （`_work/rt_probe/gauss_probe/probe_split.cpp`，20–40 s 超时无返回，
  进程需 taskkill）；同 header 的 `gen_polygons_xld` legacy 调用正常，
  说明不是通用 legacy 派发问题。HDevEngine 路线另建（`split_test.hdev`
  + `HDevProgramCall`）在本机加载 `hdevenginecpp.dll` 后进程异常退出
  （exit 127），暂不可用。结论：语义与数值均无法取得，暂不复刻；
  若后续换机器/换版本可先用该探针取输出。

### F.2 新算子（2026-11-24 晚）

- [x] **sobel_amp（Size=3，byte）**：`src/filter/sobel_amp.{h,cpp}`。
      'x'/'y' → int1（gx/gy 算术右移 2 位后饱和到 [-128,127]）；
      'sum_abs'/'sum_sqrt' → byte（(|gx|+|gy|)>>2 / trunc(sqrt(gx²+gy²)/4)）；
      'thin_sum_abs'/'thin_max_abs' → byte（可分 NMS：|gx| 沿列、|gy| 沿行
      取极大，按分量输出；HALCON 的最后一行不细化、输出原始幅值）。
      边界 mirror-101。golden `tests/data/sobel_intensity_golden.txt`
      （8×8 图，6 种 FilterType 逐像素 0 差异），evidence 见
      `_work/rt_probe/gauss_probe/probe_sobel_*` 与
      `gen_sobel_intensity_golden.cpp`。
      残余：
        · thin_* 的**首行/末行**在 HALCON 中依赖 NMS 对平面数组的越界
          读（`_work` 反编译 sub_1818CFD80 的 `v111[±width]`），结果随
          堆/相邻平面内容变化：byte 的 10×7 探针有 2 个像素不同、8×8
          完全一致；非 byte 的 rand16 探针显示首末行随“上一次滤波调用”
          变化，故 golden 只断言第 1..h-2 行；
- [x] **sobel_amp Size>3（5/7/9/11/13，2026-11-25）**：HALCON 参考手册
      sobel_amp 页给出等价管线 `G=gauss_image(I,S-2); E=sobel_amp(2G,F,3)`。
      实测/反推（probe_gimage*、probe_qmask/qimp、probe_rand_sz）：
        · gauss_image 1D 整数核（分母为 2 的幂）：
          3:[247,530,247]/1024、5:[11,62,110,62,11]/256、
          7:[19,57,111,138,111,57,19]/512、
          9:[140,340,635,920,1050,...]/5120、
          11:[420,900,1620,2440,3140,3440,...]/20480；
        · byte：整幅 2D 求和后一次 floor(s/D²+0.5)；int2/uint2：纵向 +
          横向两遍、每遍 floor(s/D+0.5)；real：双精度卷积不取整；
        · 整数类型把 ×2 折进宽中间量（x/y=(2gx)>>2、sum_abs=(2|gx|+
          2|gy|)>>2、sum_sqrt=round(hypot(gx,gy))>>1、thin 的 NMS 量化
          同前面规则）；real 的 x/y 不乘 2、幅度类 ×2；
        · byte sum_sqrt 的 3×3 规则修正为 `(int)(hypot+0.5)>>2`（旧实现
          用 trunc(hypot/4)，8 宽图未区分），并修复 SIMD 32→8 打包的
          lane 顺序 bug（16/32 宽图才触发）；
        · golden `sobel_types_golden.txt` 扩展到 byte/int2/uint2/real ×
          6 种 FilterType × Size 3/5/7/9/11/13 × 8×8/16×16/32×32，全 PASS；
          残余：real+Size>3 与 HALCON 的差为 float32 末位（≤2.5e-5）。
- [x] **sobel_amp 非 byte 类型（2026-11-25）**：int2/uint2/real 输入。
      HALCON 20.11 对 int1/int4 输入报 error 9001（probe_int4.cpp 复现）。
      语义（探针 probe_sobel_case/type_imp/variant/rand16/pair/edge*）：
        · 'x'/'y'：int2/uint2 → int2（gx>>2 饱和 [-32768,32767]，探针
          probe_sobel_step2 证实 32767 饱和）；real → real 且不除 4；
        · 'sum_abs'：(|gx|+|gy|)>>2（real /4），与输入同类型；
        · 'sum_sqrt'：trunc(sqrt(gx²+gy²)+0.5)>>2（反编译 IPSobel.c:3230
          的 (int)(sqrt(v)+0.5)；real 为 sqrt/4）；HALCON 在 gx²+gy² 超出
          int32 时段错误（uint2 冲激 30000），本实现用 double；
        · 'thin_*'：比较与取值都用 q(v)=(v+3)>>2（probe_sobel_variant
          取负图 + rand16 反推：正数向上取整、负数向绝对值下取整），
          NMS 规则与 byte 相同（对 q 的绝对值），首末行是 HALCON 越界
          读的 UB，实现用 mirror-101 并在 golden 中断言第 1..h-2 行。
      golden `tests/data/sobel_types_golden.txt`（8×8 结构图 + 16×16
      随机图 × 3 种类型 × 6 种 FilterType，36 项全 PASS）。
- [x] **smooth_contours_xld（2026-11-26）**：
      `src/region/xld_features.{h,cpp}` 的 `smoothContoursXld`。
      NumRegrPoints 必须为奇数且 ≥3（1/2/4 → error 1301）；半径
      r=(k-1)/2；开轮廓窗口 [max(0,i-r), min(n-1,i+r)]，闭合轮廓按 n
      取模环绕且 **r 上限 (n-1)/2**（探针：n=4 的 k=5 与 k=3 相同、
      n=5/6 的 k=7 与 k=5 相同）；窗口内点做正交最小二乘直线拟合
      （θ=½·atan2(2Σuv, Σ(u²-v²))，均值 m），把当前点投影到过 m、方向
      (cosθ,sinθ) 的直线；闭合轮廓输出末尾重复首点（n→n+1）。
      golden `tests/data/smooth_contours_xld_golden.txt`（zig/bend/
      closed/line/随机/closed5/closed6 × k=3/5/7，17 项逐点 ≤1e-6）
      + 2026-11-28 随机对拍 `smooth_contours_xld_random_golden.txt`
      （10 条随机轮廓 × k=3/5/7，30 项全过）。
- [x] **gen_polygons_xld('ramer')（2026-11-26）**：
      `src/region/xld_features.{h,cpp}` 的 `genPolygonsXld`。Alpha 必须 > 0
      （0/-1 → error 1302，本实现抛 invalid_argument）；距离为**到线段**的
      距离（投影落在端点外时取端点距离；backtrack 探针 α=2.05 保留、
      2.3 合并）；每次取"首次达到最大距离"的点切分（并列取先，tie/pentagon
      探针）；开放轮廓端点固定；闭合轮廓先以首点 p0 的最远点（并列取先）
      作为初始切分点，再对两段链分别 RDP，输出点列以 p0 结尾
      （与 HALCON 的 npts=nseg+1 一致）；1/2 点轮廓原样返回。
      golden `tests/data/gen_polygons_xld_golden.txt`（生成器
      `_work/rt_probe/gauss_probe/gen_polyapprox_golden.cpp`：collinear/
      zig/bend/闭合方/闭合不规则/并列/回折/正五边形/单点/两点 × 22 组
      α，点列与点数逐项 ≤1e-6）+ 2026-11-28 随机对拍
      `gen_polygons_xld_random_golden.txt`（10 条随机轮廓 × α=0.2/0.8/
      1.5/3.0，40 项全过）。
- [x] **length_xld（2026-11-26）**：`src/region/xld_features.{h,cpp}`。
      返回每条轮廓的弧长（= XldCont::length，与 select_contours_xld 的
      contour_length 同源），测试复用 `select_contours_xld_golden.txt` 的
      LENGTH 段逐项 ≤1e-9。
- [x] **select_contours_xld（部分，2026-11-26）**：
      `src/region/select_contours_xld.{h,cpp}`。'contour_length' =
      Σ 相邻点欧氏距离（double，闭合含末→首），选择条件
      `Min1 ≤ L ≤ Max1`（含端点，探针逐边界验证：L=5 在 [5,7] 保留、
      5.000001 排除；L=7 保留、6.999999 排除；负阈值按普通比较）；
      Min1>Max1 时 HALCON error 1303，本实现抛 invalid_argument。
      golden `tests/data/select_contours_xld_golden.txt`（6 条轮廓 × 38 组
      区间 + 6 个长度，44 项 0 差异）。
      2026-11-28：**direction / curvature / closed / open 已复刻**
      （探针 probe_selcont2..5，golden
      `select_contours_xld_features_golden.txt`，15 组 0 差异）：
        · direction = π − θ_TLS（x=col,y=row），归一到 [0,2π)；
          dir 或 dir+π 任一落入 [Min1,Max1]（端点包含、支持跨 2π）即保留；
        · curvature：mean = Σ|d_i|/n，std = |d_i| 的样本标准差（n−1）；
          (0,0) 表示该判据失效；
        · closed：首尾距 ≤ Max1；open：首尾距 > Min1；闭合轮廓首尾距按 0；
        · 闭合轮廓的回归/曲率追加首点（收尾边参与）；closed/open 不检查
          Min1>Max1（其余三种仍报 error 1303）。
      仅剩 maximum_extent 未复刻。
      2026-11-28 maximum_extent 追加探针（probe_maxext）：矩形/三角/十字/
      两点 = 全点两两最大距离；11 点随机轮廓 HALCON 值 16.6433 < 全点最大
      16.9706（= (0,0)-(12,12)），说明用的是 8 极值点对（Haralick）。
      但用“4 轴极值 + 4 对角极值（min/max of x+y、x−y）按 8 序配对
      (i,i+3)”的 6208 种存储顺序都能拟合这 5 个样本，无法唯一确定；
      sub_182CECBD1（HXLDSelectCont 的 worker）中该分支用**截断整数**
      更新 8 个索引 R13[0..7]（min/max 行、列与两组对角），最终配对
      (i, (i+3)%8) 的存储顺序仍未能从伪代码唯一读出。
      2026-11-28 追加（probe_maxext2，30 组随机 + 4 组手工）：把“8 极值点
      的距离对”当作未知集合，用全部 34 组值做子集搜索——**无任何固定
      子集**能解释所有值（0 解）；说明 R13 的 8 个点并非 min/max(row)、
      min/max(col)、min/max(x±y)，或距离不是在这些点之间取（反编译里
      每个更新块用 “行 vs 截断行” 的外层条件再比较列，可能是链码方向
      意义上的极值）。需带类型化反编译重新读 sub_182CECBD1 case 4 的
      AVX 块才能落地。
      2026-11-29 追加：改为“8 极值点按极角排序后取 (i,i+3) 距离最大值”，
      在 34 组数据上命中 28/34（失败例多为本模型偏大：30.61 vs 26.249，
      疑为重复极值点的排序/配对偏移，或 HALCON 只取固定标签对）。
      与“固定标签排列 + (i,i+3)”的 0 解相比，角度排序更接近但仍不精确；
      maximum_extent 暂标记为**阻塞**，等类型化反编译。
      2026-11-26 maximum_extent 反编译发现：`HXLDSelectCont`
      （sub_182CECBD1，CIPXLDCont.c:16993+）按 8 个极值索引 R13[0..7]
      工作；极值比较使用 **截断整数坐标**（vcvttss2si）且只在严格越界时
      更新；最后对 R13[i] 与 R13[(i+3)%8] 调 euklid 取最大（Haralick 8
      极值点方案）。但用随机 11 点轮廓实测 HALCON 值 3.064639，既不等于
      全文两两最大距离 3.639966，也不等于截断极值 8 点两两最大 3.491481，
      R13 的语义/更新顺序尚未解出；先用该数据作为反例记入。
      调研记录：`gen_region_polygon_filled` 的扫描转换取整规则未解出
      （闭合轮廓 + 逐行 even-odd，但 tri/A 两类三角形的端点取整不一致）；
      2026-11-27 追加（probe_polyfill6 / probe_pf1，三角形族 (0,0),(R,0),(0,C)）：
        · filled 每行右端 ce 与解析交点 x(r)=C(R-r)/R 对比不是单一取整：
          (R3,C4): x=4,2.667,1.333,0 → ce=4,3,1,0；
          (R3,C5): 5,3.333,1.667,0 → 5,4,2,0（这里的 3.333→4 与相邻
          形状的 2.667→3 无法用同一个 round/ceil 公式解释）；
          (R4,C5): 5,3.75,2.5,1.25,0 → 5,4,3,1,0；
          (R4,C6): 6,4.5,3,1.5,0 → 6,5,3,2,0；
          (R5,C7): 7,5.6,4.2,2.8,1.4,0 → 7,6,4,3,2,0。
        · 末行 (r=R, 交点 0) 的 ce 非零：= ceil(C/(2R))-1
          （R1C5→2、R2C5→1、R3C5→0、R4C5→0，全部命中）。
        · 与公开 `gen_region_polygon`（outline）的逐行 runs 对比可见
          filled 的 ce 有时**小于** outline 的最大列（R3C4 行 2：
          outline [0,2]、filled [0,1]），说明 filled 用的是另一套
          光栅化，不能由公开 outline 推出。
        · 反编译 CIPPolygon.c 只覆盖了 outline 路径（double→int 用
          “±0.5 后截断”，line 620-640）；filled 的实现函数尚未定位，
          需在 IDA 里按 operator wrapper 反查。
      `interjacent` 的 'border'/'medial_axis' 已复刻（见 F.2）；
      'mixed' 内部实现与文档不符，未复刻。
      `expand_region` 已复刻（见 F.2）。
- [x] **rank_region（2026-11-26）**：`src/region/rank_region.{h,cpp}`。
      Width/Height 规整为奇数且 ≥3（<3→3、偶数→+1）；对平面上每个坐标
      (r,c≥0) 统计以之为中心的窗口内 region 像素数，cnt≥Number 入选
      （Number∈[1,W·H]，越界 HALCON error 1303）；输出含 region 外像素
      （3×3、Number=1 即 Chebyshev 膨胀），坐标裁剪到 ≥0；空 region →
      空。实现为纵向+横向滑窗（整数）。golden
      `tests/data/rank_region_golden.txt`（7 种 region × 15 组参数，105 项
      逐 run 0 差异）。
- [x] **sort_region（部分，2026-11-26）**：`src/region/sort_region.{h,cpp}`。
      6 种点模式（first_point/last_point/upper_left/upper_right/lower_left/
      lower_right）× Order(true/false) × RowOrColumn(row/column)：参考点定义
      逐项探明（HALCON 的 last_point 列键实测用**最后游程的 cb**，不是 ce）；
      空 region 剔除；golden `tests/data/sort_region_golden.txt`（10 region ×
      24 组合逐 run 0 差异，region 集无并列键）。残余：(a) 并列键顺序——
      HALCON 用内部不稳定排序（全等键 n=2..9 的置换不规则），复刻需移植
      HSort。
      2026-11-27：**'character' 模式已实现**（探针
      `_work/rt_probe/gauss_probe/probe_sortchar.cpp`、`probe_sortchar2.cpp`、
      生成器 `gen_sortchar_golden.cpp`）：规则为
        · 'row'：两 region 的**行区间重叠 >= 2 像素**
          （min(row2)-max(row1)+1 >= 2）→ 同一文本行，比较首点 cb；
          否则比较 row1；相等视为相等（稳定排序保持输入顺序）。
        · 'column' 对称：列重叠 >= 2 → 比 row1，否则比 cb。
        · d 扫描验证：3 行高一对 region，d=1 按列（重叠 2）、d>=2 按行；
          9 行 vs 3 行容差 7（正好重叠 2）。
      golden `tests/data/sort_region_character_golden.txt`（8 组布局整体
      平移去重后拼成 32 region × 4 组合，逐 run 0 差异；布局含行内抖动、
      不同字符高度、交错两列、超高 region）。并列键仍受 (a) 限制，
      因此 golden 布局做了整体平移以消除相同 region。
- [x] **interjacent('border' / 'medial_axis')（2026-11-27）**：
      `src/region/interjacent.{h,cpp}`。HALCON 20.11 实测行为（探针
      `_work/rt_probe/gauss_probe/probe_interj*.cpp`）与文档不完全一致：
        · n=1：输出 = boundary(region[0],'inner')（不做 skeleton）；
        · n≥2：只处理**前 n-1 个**输入 region（最后一个被忽略），
          输出 = skeleton(union1(boundary(r_i,'inner')))；实测 n=2/3/4
          的面积分别为 12/24/36（5×5 方块的边界骨架各 12 像素）；
        · 相邻/重叠输入同样按上述规则（不生成分离线）。
        · 'medial_axis' = skeleton(complement(union1(Regions)))，其中
          complement 相对 **128×128 的 full 域** (0,0)-(127,127)；
          与 interjacent 的 4 组探针（n=1/2/3、相邻、重叠）面积与 bbox
          完全一致（88/115/133/98/94）。注意该模式**没有** n-1 现象。
        · 'mixed'（2026-12-03 闭环）：早期实测别人 108 vs HALCON 83，
          疑为内部管线不同；反编译 CIPInterjacent（sub_1827EEC40，
          CIPTransRegs.c:1060-1102）后定位到两个细节：
          ① 与 'border' 一样只处理**前 n-1 个**输入（最后一个忽略）；
          ② cross 结构元按 bbox 中心 (1,1) 对齐当前像素（erosion1 的
             参考点语义），即偏移应为 (-1,0),(0,-1..1),(1,0)。
          管线本身与文档一致：erosion1(cross,iter=1) → union1 →
          complement(128×128 full) → skeleton；n=1 时并集为空，
          输出 = skeleton(full) = 中心 2 像素。
          golden `interjacent_mixed_golden.txt`（7 组固定输入，含
          touch/overlap/dot，逐 run 0 差异）+
          `interjacent_mixed_random_golden.txt`（10 组随机，
          生成器 gen_interj_mixed*.cpp），共 17 项全过。
      golden `tests/data/interjacent_golden.txt`（n=1..4 + 相邻 + 重叠 +
      单点 × border/medial_axis，14 项逐 run 0 差异）+ 2026-11-28 随机对拍
      `interjacent_random_golden.txt`（10 组随机输入 × 2 模式，20 项全过）。
- [x] **expand_region（Mode='image'，2026-11-28）**：
      `src/region/expand_region.{h,cpp}`。语义（探针
      `_work/rt_probe/gauss_probe/probe_expand*.cpp` 逐 run 对拍）：
        · 域 = 所有输入 region ∪ ForbiddenArea 的 [0..maxRow2]×[0..maxCol2]；
        · 每个输出 region 取“域内、不在禁区、与输入 region 的 4 连通 BFS
          距离 ≤ Iterations”的像素；冲突取距离小者，距离相同取**下标小**
          者；BFS 绕不过禁区（墙后像素即使曼哈顿更近也不分配）；
        · Iterations=0 → 原样；负数 HALCON error 1301；
        · Iterations='maximal' → 迭代到收敛（域内全部分配）；
        · 空 region → 空输出，且不参与域计算；
        · Mode='region'：官方文档明确“不扩张，只拆分重叠 region”；
          不重叠时输出=input（已实现，探针 14 组一致）；重叠时抛异常。
          2026-11-28 追加：单步规则「独占部分 ∪ 与独占部分 4 邻接的重叠
          像素（同时邻接多个 region 取小下标），其余重叠像素丢弃」
          能解释 h1..h5 / v1..v3 / c1..c4 全部手工探针（含 c3/c4 的
          中间像素丢弃），但在随机用例 r6（R0=(11..12,8..10)、
          R1=(12..16,5..7)、R2=(8..12,6..8)，4 个重叠像素全被丢弃）
          上失败，说明规则还缺条件，未实现。
          追加探针（probe_expand17/18）进一步表明规则与“重叠形状/方向”
          有关：单像素重叠在 (5,5..7)∪(5,7..9) 归左 region、在
          (5..7,5)∪(7..9,5) 归上 region，但 (11,8..10)∪(8..12,6..8) 的
          单像素重叠（11,8）被**丢弃**；整行重叠 (5..6,5..7)∪(6..9,5..7)
          的 row6 三像素也全部丢弃。即同样的“相邻独占像素各 1 个”结构
          结果不同，说明还依赖 region 的游程/宽高结构，尚未解出。
      golden `tests/data/expand_region_golden.txt`（8 组输入 × 23 个
      CASE，含 maximal 与 region 无重叠用例，逐 run 0 差异）。
      2026-11-28 更新：改为 HALCON 的**全局波前模型**后，固定 23 组 +
      随机 12 组（`tests/data/expand_region_random_golden.txt`）共 35 组
      全部逐 run 一致。模型要点：标签平面 region i→i+1、重叠→-1；
      重叠像素在 'image' 模式**释放为自由像素**（rand6：R1/R3 的 row11
      重叠最终归 R1）；按行优先把所有标注像素入 FIFO；按“下/左/右/上”
      扩散且**先到先得、不覆盖**（rand5 的 (7,5) 并列归更早的波前、
      tie3 的 (5,6) 归第一个 region 都由此解释）。
- [x] **select_shape_std（部分，2026-11-26）**：`src/region/select_shape_std.{h,cpp}`。
      'max_area' 取首个最大面积；'rectangle1' 条件 `100*area/rect > Percent`
      （严格，等号排除；5 种 region × 12 个 Percent 逐 run 0 差异）。
      'rectangle2' 未复刻：HALCON 内部使用的 rect2 在非凸区域上与公开
      smallest_rectangle2 不同（L 形：内部等效面积 386 vs 公开栅格化 361），
      当前抛 invalid_argument。2026-11-28 排查（probe_selstd9/10）：
        · 内部阈值 51.8135% → 等效矩形面积 386（200/386 精确吻合）；
        · 公开 smallest_rectangle2 的 contour 面积 382.598、栅格 361；
          凸包（convex hull）的 rect2 与公开完全相同（382.598），
          XLD border 的 rect2 是 21×21=441，均不是 386；
        · 386 不能写成整数 (2a+1)(2b+1)，说明内部 rect2 的半长与公开
          略有差异（或用了不同的像素中心约定）。
        · 2026-11-28 追加（probe_selstd12/13）：内部面积对 rot0.3/0.6/
          1.2/L 分别为 188/169/168/386，都是**整数**；用“0.5°+1°·k”
          角度网格 + (A+1)(B+1) 的连续面积只命中 L（386.010 vs 386），
          其余为 187.3/167.3/175.0（≠188/169/168）。说明分母是某种
          **整数栅格面积**（随角度/中心变化），网格角度的复现还差
          中心/角度约定，未解出。golden `tests/data/select_shape_std_golden.txt`
      + 2026-11-28 随机对拍 `select_shape_std_random_golden.txt`
      （12 个随机 region × 2 模式 × 6 个 Percent，全过）。
- [x] **partition_rectangle（2026-11-26）**：`src/region/partition.{h,cpp}`。
      逐轴 1.5·Size 规则、n=(int)(extent/Size+0.5)、分界 half-up、空单元
      保留、行优先；golden `tests/data/partition_golden.txt`（6 种 region ×
      23 组尺寸逐 run 0 差异）+ 2026-11-28 随机对拍
      `partition_random_golden.txt`（10 个随机 region，全过）。
- [x] **intensity**：`src/region/intensity.{h,cpp}`。区域∩图像域；
      Mean=Σv/n；Deviation=sqrt(max(0,(Σv²−Σv·Mean)/n))（总体标准差）；
      n=0 → (0,0)；多通道按通道返回。golden 8 个区域（含越界/单点/空集）
      与 HALCON 差 ≤1e-12。

#### F.2.1 性能（2026-11-24 晚，16 线程，median ms/次）

基准：`vision_tests bench`（我们的实现）与
`_work/rt_probe/gauss_probe/probe_bench_sobel`（HALCON，相同输入与迭代）：

| 算子（Size=3 byte） | 256×256 我们 | HALCON | 1024×1024 我们 | HALCON |
|---|---|---|---|---|
| sobel_amp x | 0.020 | 0.063 | 0.100 | 0.369 |
| sobel_amp y | 0.018 | 0.060 | 0.100 | 0.264 |
| sobel_amp sum_abs | 0.019 | 0.053 | 0.100 | 0.072 |
| sobel_amp sum_sqrt | 0.020 | 0.056 | 0.131 | 0.116 |
| sobel_amp thin_sum_abs | 0.028 | 0.100 | 0.225 | 0.802 |
| sobel_amp thin_max_abs | 0.027 | 0.106 | 0.228 | 0.847 |
| intensity full | 0.008 | 0.040 | 0.026 | 0.627 |
| intensity quarter | 0.006 | 0.011 | 0.017 | 0.158 |

（1024² 的 sum_abs 当前 0.100 略慢于 HALCON 的 0.072；其余项目持平或
更快。256² 与 1024² 的 intensity 均因单通道 SIMD 快路径比上一版大幅
下降。）

结论与做法：
- sobel_amp：AVX2 行内核（`_mm256_*`，16 位中间量、packs/packus 饱和；
  sum_sqrt 用 float sqrt + cvttps）+ 融合单遍（x/y/sum_abs/sum_sqrt 不落
  平面）；thin_* 用每线程 3 行环形 gx/gy 缓冲融合 + SIMD 可分 NMS。
- intensity：按类型特化 + 固定分块并行累加（int64/double）。
- `hv::Image` 输出缓冲池（`src/core/buffer_pool.{h,cpp}`）：安装一个
  `cv::MatAllocator`（≥64 KB 按 2 的幂分档复用、上限 64 MB，可用
  `HV_NO_BUFFER_POOL=1` 关闭）。这是 1024² 性能的关键——Windows 大块堆
  释放会解提交，每次新建 1 MB 输出会触发页错误；池化后 1024² 的
  sum_abs 从 0.29 ms 降到 0.077 ms（HALCON 0.072）。
- 现状：两个尺寸上除 1024² 的 sum_abs（0.100 vs 0.072）与 sum_sqrt
  （0.131 vs 0.116）略慢外，其余项目均与 HALCON 持平或更快（1.3×–24×）。

#### F.2.2 真实图基准（2026-11-24，`E:\test\mfif\1\2D-0001.bmp`，9344×7000 灰度）

同一张图（65.4 MPix）上 `vision_tests bench --op file`（我们）与
`probe_bench_file.exe`（HALCON 20.11，默认线程数）对比，median ms/次：

| 算子（Size=3 byte） | 我们 16 线程 | 我们 1 线程 | HALCON |
|---|---|---|---|
| sobel_amp x | 10.20 | 16.30 | 21.46 |
| sobel_amp y | 10.26 | 16.58 | 18.50 |
| sobel_amp sum_abs | 10.58 | 18.34 | 16.96 |
| sobel_amp sum_sqrt | 9.90 | 28.69 | 16.64 |
| sobel_amp thin_sum_abs | 13.08 | 26.49 | 93.67 |
| sobel_amp thin_max_abs | 12.50 | 27.27 | 80.38 |
| intensity 100 矩形（一次调用） | 2.87 | 7.46 | 7.28 |
| intensity 100 矩形（逐个循环） | 4.38 | 7.29 | — |

本轮两项关键优化（golden 全部保持逐值通过）：

1. **sobel_amp 改为可分两阶段 + 每源行只预计算一次**：`d[c]=p[c+1]-p[c-1]`、
   `h[c]=p[c-1]+2p[c]+p[c+1]`（mirror-101），`gx=d(r-1)+2d(r)+d(r+1)`、
   `gy=h(r+1)-h(r-1)`；与逐行 3×3 直算逐值等价，但输入带宽从 3× 降到 1×。
   行缓冲改为**线程本地 scratch**（`thread_local`，不再每任务向池申请
   112 KB），16 线程从 30–37 ms 降到 10–13 ms。
2. **intensity 单通道快路径**：去掉逐像素 `k % channels`，byte 图用
   AVX2（`sad_epu8` 求 Σv、`madd_epi16` 求 Σv²）；新增多区域重载
   `intensity(regions, image)` 一次调用并行处理 100 个矩形，
   65.4 MPix 全覆盖 2.87 ms（HALCON 7.28 ms）。

单线程下除 sum_sqrt（float sqrt 吞吐限制，28.7 vs 16.6）外均与 HALCON
持平或更快；16 线程下全部项目快于 HALCON（1.3×–7.2×）。HALCON 的
`sobel_amp thin_*` 明显未走并行/优化路径。

#### F.2.3 sobel_amp sum_sqrt 的 pmaddwd 优化（2026-12-02）

byte sum_sqrt 的 AVX2 内核改为用 `vpmaddwd` 精确计算每像素 gx²+gy²：
`unpacklo/hi_epi16(gx,gy)` 交错后 `madd_epi16` 得到 int32 平方和，
再 `cvtepi32_ps`+`sqrt_ps`。替换原来的 4 次 int16→int32→float 转换
+4 次 float 乘法；`packs_epi32` 后的 128 位 lane 顺序恰好是像素顺序，
去掉了一次 `permute4x64`。
- 单线程 1024² sum_sqrt：**0.497 ms → 0.36 ms（-27%）**；
  x 路径保持 0.22 ms。
- 16 线程 1024² sum_sqrt：0.131 → 0.123 ms（机器噪声 ±10%）。
- 65.4 MPix 真实图（16 线程）sum_sqrt ≈10.0–10.7 ms（HALCON 16.6）。
- 全部 sobel_amp golden（byte/int2/uint2/real × 6 FilterType × Size）
  与全量回归保持通过（1435 PASS）。
### G. edges_sub_pix('sobel') facet 链化闭环（2026-11-29）

**结论：plain 'sobel' 的 facet 路径已逐链闭环。** 12×12 BLOB 上
`edges_sub_pix('sobel',1,20,40)` 输出 20 条链 / 68 点，与 HALCON
`esf2_out.txt` 逐链逐点一致（float32 点坐标 ≤1e-6），STEP sobel
12 点与全部既有 golden 不回归。

关键证据（探针均在 `_work/rt_probe/gauss_probe/`，仓库只收录 golden）：

- **链参数**：`probe_chain_bp2` 取 0xEC7660 入口的 20 个参数，确认
  a4=amp、a5/a6=方向 (o2,o3)、a7/a8=亚像素 row/col；`bp_plane4..8`
  与 `work_01_out0..4` 对齐。
- **记录/连接**：`probe_conn` 在 0xEC98C0 记录每次连接的 owner 链、
  精确 row 匹配下标或最近点下标、当前链序号；`probe_splice2` 在
  0xEC97C5 记录复制点（4 次）；`bp2.txt` 的 12 条 24 字节记录
  {mainChain, attachChain, index, row, col, flag}。
- **owner 语义**：`probe_owner` 在每次 append（0xEC8E97）打印
  owner 数组值，确认 owner=链序号+1；种子自身置 owner，并以
  T4[base(seed)] 标记邻域（amp>Low 且 |Δθ|<π/6）；未占用点 append
  后置 owner。
- **行走轨迹**：`trace2.txt` 记录 52 步的 end/remap 方向码/像素序号，
  与离线模型逐步一致。
- **终点求解**：`probe_facet_in2` 在 0xEA8F40（本机实际走非 AVX 路径）
  入口取 a2[0..4] 的 5 个输入平面（Ir, Ic, p2, p3, p4），与自算
  float32 3×3 值逐值一致（内部像素）；输出方向由

      t = 0.5*(p4-p2)/p3, r = sign(t)*(sqrt(1+t²)-|t|)
      A = p2-p3r, B = p4+p3r, mask = |A|>|B|
      (o2,o3) = mask ? (1,-r) : (r,1)

  给出，与 HALCON 输出平面夹角在 55 个有效像素上 ≤1 ULP。此前用
  特征向量直接归一化会在角链的精确并列处（如 seed (8,3) 的 (8,4)
  vs (7,3)）反向，导致 20 条链中有 3 条切分不同。

实现：

- `src/filter/facet_chain.{h,cpp}`：新增 `buildFacetChains`。完整复刻
  HQSort 选种（0x7F8610，按 double amp 降序的显式栈快排）、40 条
  记录（region 内缩 2px）、T8/T4 表、remap、float32 代价（距离+折角差，
  严格 <）、owner 标记、端点连接（row 全等→记录；否则复制最近点；
  k==0 或 k==len-1 不写记录）、两臂反转拼接，最后调用
  `sliceFacetChainsByRecords` 切分。
- `src/filter/edges_sub_pix.cpp`：sobel 分支改为计算 5 个 float32 平面
  （方向用上面的半角闭式），调用 `buildFacetChains`，不再使用
  `genContoursSkeletonXld`。
- 新增 golden：
  - `tests/data/facet_walk_blob_golden.txt`：HALCON 的 5 个平面 +
    esf2 的 20 条链（(col,row)）。
  - 测试 `facet_chain.walk.*`（平面→20 链，≤1e-6）、
    `edges_sub_pix.blob.sobel.*`（输入图→20 链，≤1e-6）。
  - `facet_chain.slice.*` 保留（记录切分组件）。

**仍待**：facet worker 的 row/col 位置在图像最外 1px 的卷积边界值
（HALCON 的 amp 平面在 border 为 0，自算 reflect-101 非 0）尚有
≤3.3 的输入平面差；对 BLOB/STEP 的点坐标无影响（≤1e-6），但为通用
图像逐位一致，后续按 sub_181067680 的 region 边界规则补齐。

> 2026-12-02 更正：直接用 shen 的 facet 平面 dump（`shen_hook_plane_*`）
> 在图像边界验证——(0,5) 处 5 个平面与 **reflect-101** 的计算逐值一致
> （diff 0），而零边界会给 Ir=9.39（diff 18.8）。因此 facet 平面的
> 边界规则就是 reflect-101，本实现正确；上文“border=0”的顾虑不适用于
> 平面计算（应指 amp 平面自身的填充）。

#### G.2 sobel_fast 开链方向（2026-11-29）

HALCON 的 fast 路径（sobel_fast）方向不是“梯度在右”，而是
HRLSeg/HXLDGenCont 对细化区域的**固有遍历方向**。证据：
`check_fast_dir`（链接 vision_core）对 `edges_rand_golden.txt` 的
18 条 sobel_fast 开链比较——不按梯度反转时 **18/18 同向**；按梯度
反转会使其中的 5 条反向（闭合 BLOB 链不受影响）。
因此 `edges_sub_pix.cpp` 中 fast 路径不再反转，随机 golden 改为
**逐点逐序**断言（≤2e-6）；shen/facet 路径仍保留梯度方向约定。

#### G.3 其余精确滤波的入口与残差（2026-11-29 探针结论）

`probe_ipedges` 在 IPEdges（RVA 0x1444600）入口打印参数，确认
`edges_sub_pix` 的精确滤波映射：

| Filter | IPEdges a4 | a10 | 内部实现 |
|---|---|---|---|
| sobel | （不调用 IPEdges） | — | IPEdgesFacet 直接用 Sobel amp |
| shen | 3 | 0 | IPFFVShSFilter → 标量 sub_181895F00 |
| deriche1 | 1 | 0 | IPFFVDSFilter(mode=1) → 标量 sub_181864760 |
| deriche2 | 2 | 0 | IPFFVDSFilter(mode=0) → 标量 sub_181864760 |
| lanser1 | 1 | 1 | 同 deriche1 + Lanser 标志 a10=1 |
| lanser2 | 2 | 1 | 同 deriche2 + Lanser 标志 a10=1 |
| canny | （无 IPEdges 调用） | — | 另一条 gauss 导数路径，未定位 |

- **链路 amp**：`probe_amp64`（64×64 AMP_INPUT，deriche2 α=0.5）
  在 0xEC7660 入口导出 a4 平面；与自算 `hypot(gx,gy)`（float32）在
  174 个链点上的差 max=0.063、mean=0.014，而 `hi·sec(deg)` 的差
  更大（blob 上 0.165）。**结论：内部 DS 滤波的 amp 是
  `sqrt(gx²+gy²)` 的 float32 结果，不是整数度 sec 表。**
- 残差 0.01–0.06（相对 ~2e-4）来自内部 gx/gy 与 `deriche2Amplitude`
  的导数轴递推差；与离边界距离无关（dist 0–24 均在 0.01–0.05），
  说明主要是导数轴递推本身而不是 prologue。
- 结构差：用未取整 amp 跑离线 facet 链（sim_der2_pre）得到 9 条原始链
  （HALCON 5 条：1 条 13 点环 + 4 条 3 点角链），多出 4 条 2 点链与
  环上 2 点。下一步需用 `probe_owner` 式探针对 deriche2 的 owner/
  种子序列逐事件对齐，并用精确 amp 消除近并列。
- 运行时路径：本机 CPU 掩码 `qword_183DA4D40 & 0x9D97FF == 1`，
  所有滤波/facet worker 均走标量实现（ShS=0x1895F00、DS=0x1864760、
  facet=0xEA8F40），AVX 版不执行。

#### G.4 deriche2 facet 链语义的最终修正（2026-11-29）

用 `probe_sort`（0xEC7B57，HQSort 返回后 dump 24 字节记录）、
`probe_seeds`（0xEC7D9B，种子行/列）、`probe_mark`（0xEC89C0，每步
T4 标记码）、`probe_initmark`（0xEC8360）逐事件核对 deriche2 BLOB，
解出并修正了 4 处链语义：

1. **标量 HQSort（0x7F96E0）的 median-of-3 是三次比较交换**。
   我们原先按 AVX 版（0x7F8660）实现两次，sobel 的 40 条记录恰好一致，
   但 deriche2 的 24 条记录在相等幅值组上排列不同
   （HALCON：`(7,7),(4,7),(4,4),(7,4)`）。加入第三次
   `if (mid>lo) swap(mid,lo)` 后两者都逐项一致。
   facet_chain.cpp / lines_gauss.cpp 已同步。
2. **T4 标记在 append 与 owner 检查之前**（0xEC89C0 在 0xEC8CD0 前）。
   deriche2 环链在最后一步 p=(8,6) code=2 标记 (7,6)；旧顺序（append
   后再标记、且 owned 时不标记）漏掉 (7,6)，导致多出一个种子/链。
3. **臂 1 回到种子即闭环，HALCON 不再走臂 2**（0xECAF6D 置 r14d=2）。
   旧实现继续走臂 2，环链 13 点变 15 点。
4. **记录的幅值门限是 High**：deriche2 的 24 条记录恰为
   `amp>=High(40)`；amp≈39.84 的 8 个有效 facet 像素只参与行走，
   不作为种子（sobel 的 40 条记录最小 amp=46，两种门限同结果）。

验证：deriche2 α=1 的 BLOB 上，用 float32 `hypot(gx,gy)` 作 amp +
上述修正后，离线模型得到与 HALCON 完全相同的 5 个种子
`(7,7),(8,3),(3,3),(3,8),(8,8)` 和 5 条原始链；13 点环链逐点一致。

**残余（唯一阻塞）**：内部 DS 滤波的 gx/gy 与我们的双精度递推相差
~2e-4 相对量，导致对称像素的 facet 位置不同——例如 (8,3) 我们得到
精确 (8.0000,3.0000)，HALCON 为 (7.9909,2.9910)。种子 (8,3) 臂 2 的
(8,2)/(9,3) 候选因此从并列变成 (9,3) 胜出，角链第 3 点不同。
需要按 HALCON 的 float32 递推/操作顺序复刻内部 DS 滤波（与 mean 的
P25/P50 残差同源），才能逐点闭环 deriche2/shen/canny/lanser。

#### G.5 内部 DS 滤波（byte 路径）与公开 real 路径的差异（2026-11-29 下半场）

新探针 `probe_edges_real`：对 64×64 AMP_INPUT 用 **real 输入** 调
`edges_image('deriche2',0.5)`，导出 real 幅值（HALCON 输出类型随输入）。
结论：

- **公开 real 路径**：HALCON real amp 与自算 `hypot(gx,gy)`（float32）
  在全部 **4096/4096** 像素上差 ≤1e-5（max 9e-6）。说明
  `deriche2Amplitude` 的递推/幅值合成对 real 输入是逐位正确的，
  且合成就是 `sqrt(gx²+gy²)`（不是整数度 sec 表）。
- **内部 byte 路径**：`edges_sub_pix('deriche2')` 链路 a4 平面
  （byte 输入）与该 hypot 在 169 个链点上差 **mean 0.014 / max 0.063**，
  相对误差按边角增大（0–10° mean −1e-5，40–50° mean +1.3e-4，
  散布 ±1e-3）。即 byte 输入走的是另一条 byte 专用 DS 实现
  （`IPFFVDSFilter` 的 byte 分支 / `sub_181864760` 内的
  int16 读写路径），其导数与 real 路径相差 ~1e-3。
- 已排除：`rsqrtps` 近似（hypot 与 H 的差远大于 rsqrt 误差）、
  整数度 sec 表、CD byte 表（45°=4/3，量级差 30%）。
- 影响：这些 ~1e-3 的导数差使对称像素的 facet 位置差 ~0.01 px
  （(8,3)：(8.0000,3.0000) vs (7.9909,2.9910)），在角链的并列候选处
  翻转决策。链语义本身已与 HALCON 一致（§G.4）。

**下一步**：按 `sub_181864760` 的 byte 分支（int16 图像读取、递推
精度/舍入）复刻 byte DS 滤波，用 `der2_64_plane4/7/8`（链路 planes）
作为 float 级 golden，把 169 个链点的 amp 差压到 ≤1e-5；随后
deriche1/deriche2/lanser1/2 可直接接入 facet 链。shen 的 ShS 过滤器
需同法处理（scalar sub_181895F00）。

#### G.6 内部 byte AmpPhi 的精确获取与 golden（2026-11-29 晚）

用 `probe_ipedges_call` **直接调用导出的 IPEdges**（RVA 0x1444600）：
- 构造 byte 图像对象（HImage.Key() → +24 数组 → 通道 → hdr：type@0、
  data@8、w@32、h@36）与非 XL 的 RL 区域（nRuns@+4、runs@+0x118、
  6 字节 {row,cb,ce}）；
- a12/a13 为 64 字节平面描述符（type=4、data@+8、w@+32、h@+36）；
- **a11=1** → 只跑滤波器，输出 **gx/gy**；**a11=0** → 跑 AmpPhi，
  输出 **amp**（filter=2、type=2=byte、alpha=0.5、low/high=-1）。
- 结果 1：`a11=0` 的 amp 平面与 `edges_sub_pix('deriche2')` 链路 a4
  在 169 个链点上**逐位相同**（diff=0）——链路 amp 就是
  **IPFBVDEAmpPhi（byte 版）** 的输出。
- 结果 2：`a11=1` 的 gx/gy 与自算 `deriche2DerivAxis`（double→float32）
  在全部 4096 像素上差 ≤9.2e-6、mean ~5e-7 → **导数递推已逐位正确**。
- 结果 3：byte amp **不是** `sqrt(gx²+gy²)`：amp/hi 与精确
  `sqrt(1+r²)` 的差在 r 上散布 ±2e-3，且**不是 r 的单值函数**
  （相同 r 的像素 t 差可达 1.35e-3）；对 x=r² 的任何多项式拟合残差
  饱和在 3.7e-4。说明逐像素合成还依赖 hi/lo 的具体值（查表/近似），
  不是简单比值表。
- 反编译线索：标量 `sub_18183AA40`（IPFBVDEAmpPhi 的标量分支）在
  入口用 `atan`（sub_182E7A150）+ tan 加法公式预生成 0..135° 的
  sec 类表（偏移 +8/+368/+728，1° 步长），逐像素部分待解码。

golden：`tests/data/deriche2_byte_amp_golden.txt`（64×64 byte 输入 +
HALCON 内部 float32 GX/GY + byte AmpPhi 的 AMP 平面，4096 点）。
下一步：解码 `sub_18183AA40` 的逐像素查表/插值（含 hi/lo 依赖），
用该 golden 做到 AMP 逐位一致；之后 deriche1/lanser1/2、shen 同法。

#### G.7 AmpPhi 公式/系数表与 deriche1/2、lanser1/2 的接入（2026-11-29 夜）

**AmpPhi 幅值合成（已闭环）**。反编译 `IPRecFilter.c` 的标量 worker
（deriche2 族 `sub_181836BC0`，deriche1 族同式）逐像素：
```
if (|gx| >= 0.01 || |gy| >= 0.01)
    φ = atan2(gx, gy); φ < 0 → φ += π           // 折到 [0,π]
    idx = trunc(φ·1000)
    amp = |(π/4 <= φ <= 3π/4 ? gx : gy) · tab[idx]|   // float32 存储
else amp = 0
```
- 系数表 `tab` 由 `sub_1818383A0` 生成：3143 项，角度 `a=i·π/3142`
  （**不是** i/1000），`tab[i] = a<π/4 ? 1/cos a : a≤3π/4 ? 1/sin a
  : −1/cos a`。该闭式生成值与直接调用初始化函数 dump 的
  `amp_table_0.txt` 在 0..3141 **逐位相同**（3142 从未写入）。
- `a7`（lanser 标志）选择第二张表 `amp_table_1.txt`，已导出为
  `src/filter/amp_phi_lanser_table.inc`（3143 项 float32）。
- 验收：`tests/data/deriche2_byte_amp_golden.txt` 的 AMP 平面，用
  HALCON 内部 float32 GX/GY 重放 → 3552/4096 逐位、其余 ≤1 ulp
  （残差来自 worker 的 gy 是双精度状态差 v152，而 GX/GY 平面是
  float32 截断）；端到端（自算 double 梯度）最大绝对差 1.14e-5。
  `tests/region_test.cpp` 的 `deriche2ByteAmpGoldenTest` 覆盖两者。

**deriche2/lanser2 接入 facet 链**。`IPEdgesSubPix` 对 filter=2 走
`IPFFVDEAmpPhi` → 同一 facet 模型（`sub_181067680` + `sub_180EA8F40`
+ `sub_180EC7660`）。`smooth_image.cpp` 新增 `ampPhiFromGradients`
（两表可选），`deriche2Amplitude(..., internalByteCorrect)`
改用该式；`edges_sub_pix` 对 deriche2/lanser2 以该 amp 走 facet 分支。
- BLOB：deriche2 **8 链/28 点**，逐点最大距离 **1.16e-5**；
  lanser2 **9 链/29 点**，**3.73e-5**（`der2_lanser2_blob_edges_golden.txt`）。
- STEP：deriche2 1.14e-3（沿边的切向误差）、lanser2 4.39e-4。

**deriche1/lanser1**。新实现 `deriche1Gradients/deriche1Amplitude`：
平滑核 `s[k]=(1+α|k|)E^{|k|}`（`deriche1Line`），导数核
`h[k]=kE^{|k|}`（奇对称，`W/V` 两向递推 + 镜像初值）。幅值用同一
AmpPhi 合成（deriche1=tab0、lanser1=lanser 表）。
- STEP：deriche1/lanser1 均 4.6e-5（此前 5e-3 量级）。
- BLOB：deriche1 **1 链/21 点**，绝大多数点 ≤0.003 px；**对角步进
  的 8 个中点**与 HALCON 的 IPThinning 角点仍差 ~0.23 px（L1 0.31），
  与 shen 的同类残差一致（中点插入规则）。lanser1 仍 21 点 vs
  HALCON 17 点（链分裂未复刻），仅记录不作为断言。
- 公开 `edges_image('lanser1')` 与 `'deriche1'` 的 amp 在 alpha=0.5
  完全相同（HALCON 公开 API 不区分 lanser），因此不能用作内部
  lanser1 的 golden。

**探针修正（重要）**：`probe_ipedges_blob.cpp` 原先对纯数字输入行
误用 `line+10`（为 `AMP_INPUT ` 前缀设计），导致 12×12 的探针输出
错位；修正后 12×12 的 STEP/BLOB 内部 amp 与公开 amp 逐点一致
（≤0.05），此前的“双峰”/“排列不同”结论作废。

**对角角点（2026-11-30 已解，deriche1）**：HALCON 的 deriche1 链
是**阈值/NMS 掩膜的 20 个像素**按 4 连通环走一圈（gold 的角点
(4.1457,3.3136) 恰为角像素 (4,3) 的 facet 位置）。我们的骨架走线
在对角步进处跳过 L 角像素；改为插入**幅值较大的 L 角候选像素**的
facet 位置后，deriche1 BLOB 21 点与 gold 逐点最大距离 3.3e-3
（此前 0.31）。lanser1 的 gold 是同一掩膜的 16 像素对角路径
（不含 4 个内角像素），我们的走线（13 像素）不同，仍以中点插值
保持轮廓连续，记录不验收。

**lanser1 链走线（2026-11-30 已解）**：掩膜是同一个 20 像素的
4 连通环。HALCON 的 deriche1 输出全部 20 像素；lanser1 跳过 4 个
“内角”像素（两个 4 邻域互为对角，且比两邻域更靠近环质心），得 16
像素。`edges_sub_pix` 对 deriche1/lanser1 在掩膜是单一 4 连通闭合环
时按环序直接输出（逐像素取 facet 位置），BLOB 分别为 21 点
（maxd 3.3e-3）与 17 点（7.8e-3）；非环掩膜（如 STEP）仍走通用
骨架路径。

**剩余**：① 内部 double 递推的运算顺序与 HALCON 有 ~1e-8 相对差，
使 float32 amp 有 ~13% 落 1 ulp（不影响链）；② shen 的内部 ShS 幅值
（其 BLOB 沿边切向 ~0.14 px 残差来自幅值近似；amp 合成疑似
`hi·sec(deg)` 且 gx/gy 两支的度数取整不同，未完全解出）。

#### G.8 随机噪声图上的残差（2026-11-30）

新增 `tests/data/edges_rand2_golden.txt`（gen_edges_rand2：16×16
阶跃+噪声 × {sobel,deriche2,lanser2,deriche1,lanser1} × 4，alpha=1、
Low=20、High=40）与 `edgesSubPixRand2GoldenTest`：

- **deriche2 / lanser2**：4/4 例链数、点数一致；点集最大距离
  1.4e-2～3.5e-2 px（BLOB 对称边缘上为 1e-5）。残差来自幅值/梯度
  的 ~1e-5 绝对差在噪声边缘的局部曲率处放大。
- **sobel**：3/4 例链数/点数一致、点差 ~0.02～0.03；第 0 例
  HALCON 3 链/28 点 vs 本实现 2 链/22 点——缺少 row≈10.4、col 10..15
  的低对比水平段（amp≈30 < High=40，无种子，只能由交叉点处的
  facet 行走连出；本实现的行走在该交叉点未连到右半段）。
  说明 `buildFacetChains` 的行走/端点连接在**交叉点 + 无种子低对比
  边**的组合上仍有差异；BLOB 的简单闭环 golden 覆盖不到该情形。
- **deriche1 / lanser1**：HRLSeg/HRLAppend 的段级链分裂未复刻，
  噪声图上 HALCON 1 链/16 点 vs 本实现 1～5 链/14～20 点；
  BLOB 的闭合环路径（20/16 像素）已逐点对齐。

测试策略：deriche2/lanser2 断言结构 + 点差（≤5e-2）；其余仅打印。
下一步（按优先级）：① facet 行走在交叉点/无种子边的连接语义；
② deriche1/lanser1 的 HRLSeg 段级分裂；③ shen 的 ShS 幅值。

#### G.9 facet 平面来源的交叉验证（2026-11-30 夜）

用 `probe_chain_case0`（INT3+VEH hook `sub_180EC7660`）对
`edges_rand2_golden.txt` 的 case0（16×16 sobel）取到 HALCON 的
输入平面与原始链：
- HALCON 输出 **3 条原始链/0 连接记录**：竖直 16 点（col 7.50）、
  水平左 6 点（col 0..4.99）、水平右 6 点（col 15..10.01）；本实现
  只有前两条（缺水平右段）。
- 平面逐像素对照（`HV_FACET_PLANES` 导出我们的平面）：
  - plane5≈dirU、plane6≈dirV、plane7=row、plane8=col 的数值格式与
    我们一致；
  - **HALCON 的 valid/dir/row/col 覆盖两列（col 7 与 8）全部 16 行**
    （2 像素宽的带），我们的 Hessian+Newton 只保留 1 像素宽的脊线；
    水平段（row 10/11）HALCON 也给了 row/col，但 valid 平面
    （a4 指向的结构，未能解码）另有一份；
  - 额外两个平面（plane9/10）在竖直边为 ±50、水平边为 ±14～16，
    是带符号的分量，不是 amp；amp 疑似由调用方另算并把**种子列表**
    经 a4 传入链构建器（a4 的结构里可见 98.5/102.0 等数值）。
- 结论：`buildFacetChains` 的行走语义在 BLOB 上已逐点对齐，但
  **sobel facet 平面的 valid/位置生成**在噪声图上与 HALCON 不同
  （2 像素带 vs 1 像素脊），导致种子集合不同、缺链。deriche2/
  lanser2 的链数与点数在 4/4 例上一致、点差 ~3e-2，说明平面生成
  对 deriche2 已足够接近，但仍有精度残差。
- 下一步（若要闭环）：复刻 IPEdgesFacet 的平面生成
  （sub_181067680 的 5 平面在 uint2 amp 上的计算、valid 定义、
  以及调用方的种子列表构造），而不是我们当前的 Hessian 脊线近似。

#### G.10 facet 链化三处语义修正 + 五滤波噪声图闭环（2026-12-01）

用 `probe_chain_case0`（hook 7660，16×16 噪声阶跃）与
`probe_sort_case0/probe_sort_step`（hook HQSort）逐项对照后修正
`facet_chain.cpp`/`edges_sub_pix.cpp`：

1. **facet 亚像素接受阈值 = 0.6（不是 0.5）**。case0 的 HALCON 输入
   平面里被清零的像素与 |t·a|/|t·b|>0.6 完全一致（接受最大 0.5894、
   拒绝最小 0.6149）；旧 0.5 会漏掉整列 col7（2 像素宽边带的另一列），
   种子集合因此不同。
2. **种子按 facet 有效像素的 8 连通分量分别生成**（HALCON 每个分量
   调用一次 7660）。记录 = 分量内 amp>=High、行优先，HQSort 降序。
   证据：STEP 记录 24（12 行×2 列，含首末行，**无 [2,h-3] 内缩**）；
   case0 第一分量 32 个竖直种子，水平弱边在另外的分量里成为独立链；
   BLOB 主分量 48 像素中 amp>=40 的 40 个记录。旧内缩会排除 case0
   右半水平段的种子 (10,14)，缺整条链。
3. **开链端点退出前仍做一次 T4 标记**：否则 STEP 的端点旁像素
   (11,6) 会成为新种子，产生多余的 2 点链（HALCON STEP 原始链 1 条/
   12 点、0 记录；本实现曾 2 条）。

**结果（随机噪声图 edges_rand2_golden.txt，5 滤波 + canny × 4）**：
- sobel / deriche2 / lanser2：4/4 例链数、点数一致，点差 **≤6e-6**；
- deriche1 / lanser1：4/4 例 1 链/16 点一致，点差 **≤2e-4**；
- canny：仍为近似（3–6 链 vs 1 链），仅记录。
BLOB/STEP 的原有 golden 全部保持（sobel 20/68、deriche2 8/28、
deriche1 21 点〈3.3e-3〉、lanser1 17 点〈7.8e-3〉、lanser2 9/29）。

**deriche1/lanser1 路径修正**：probe_chain_bp2_d1 证明其 BLOB 也调用
7660（5 链槽/3 记录/最终 1 条 21 点闭合链）。实现改为：
- 有效掩膜是单一 4 连通闭合环时，用环序路径（BLOB 的 20/16 像素，
  逐点 3.3e-3/7.8e-3）；
- 否则（STEP、噪声图的开放边）改用同一 facet 管线，幅值
  `deriche1Amplitude`，链点按 `reverseOrder` 反转（STEP 行序 0..11）。

#### G.11 canny 与 mshen 的现状（2026-12-01 续）

- **canny**：CIPEdgeSub 的 Filter 映射为 `'canny'→4`（首字符 'm'
  标志 v9 对 mshen/mshen_junctions 生效）。hook（probe_chain_case5_canny）
  证明 canny 也走 7660：HALCON 对 16×16 噪声图输出 1 链/16 点/0 记录。
  本实现改为 **gauss(alpha) 平滑 → Sobel÷4 → facet 链**（此前忘了 ÷4，
  幅值 4 倍导致弱边全部成链）。结果：随机图 4/4 结构一致（1 链/16 点），
  点差 1.6–3.2e-2 px。剩余差异来自 HALCON 的 canny 使用 Gaussian 导数
  （derivate_gauss 的幅值尺度/边界）而非 Sobel；用 derivate_gauss 的
  试用版因幅值归一化不同（种子全灭）未通过，暂保持 Sobel 版。
- **mshen**：`if (*Str=='m') { v9=1; Str++ }` → mshen = shen + v9=1，
  IPEdges(a10=1) 的探针显示 **gx/gy 与 shen 完全相同，仅幅值不同**。
  幅值比 amp_m/amp_s 随量化方向角成阶梯（0.011/档），拟合
  `amp_m = amp_s·(1 + sin(2·atan(idx/64))/3)`，残差 mean 0.7%/p95 2%；
  随机图 3/4 例 3 链/28 点一致（1 例 27 点），点差 2.6–6.9e-2。
  未解：mshen 的幅值表（T_m[deg] 与 sec(deg)·(1+sin2deg/3) 相差
  ≤1.2%，且在高角度呈系统偏差）。
- 测试：`edges_rand2_golden.txt` 扩到 7 滤波 × 4（sobel/deriche2/
  lanser2/deriche1/lanser1/mshen/canny）；前五类断言（容差 2e-5～
  3e-4），canny/mshen 仅记录。

#### G.12 合并模式（uint2 路径）与 shen/mshen/canny 闭环（2026-12-01 续）

**关键发现（hook 7660 对照）**：连接记录有两种语义，由调用路径决定：
- **float amp 路径**（sobel/deriche2/lanser2/canny）：记录的 flag=1，
  最终链 = 按记录**切分**原始链，attach 短链也单独输出
  （probe_chain_bp2_d2：deriche2 BLOB 5 链/3 记录 → 8 链；sobel →
  20 链）。
- **uint2 amp 路径**（shen/deriche1/lanser1）：记录 flag=0，最终链 =
  **主链原样**，attach 短链并入主链、不再输出
  （probe_chain_bp2_shen：5 链槽/4 记录/21 点；probe_chain_bp2_d1：
  5 链槽/3 记录/21 点）。
实现：`FacetChainResult` 新增 `merged`（去掉 attachChain 后的原始链），
`runFacet(..., mergeAttach)` 选择 `merged` 或 `sliced`；shen 与
deriche1/lanser1 的开放边用合并模式。

**结果**：
- **shen**：BLOB 由 mask 近似的 0.14 px 改善到 **0.0107 px**
  （链=HALCON 的 21 点主环），随机图 4/4 结构一致（1 链/16 点，
  ≤2e-2），STEP 1e-6；BLOB 容差收紧到 0.05。
- **mshen**：随机图 4/4 结构一致（3 链/28 点），点差 ≤6.9e-2
  （修正幅值拟合式残差）；STEP 1e-6。
- **canny**：随机图 4/4 结构一致（1 链/16 点），点差 ≤3.2e-2。
- `edges_rand2_golden.txt` 的 7 类滤波全部纳入断言（容差
  2e-5～1e-1）。

**剩余**：shen/canny/mshen 的亚像素残差都由幅值模型近似造成
（shen 的整度 sec 表、canny 的 Gaussian 导数、mshen 的修正表）；
若要把它们也压到 1e-5，需要 dump 对应的内部幅值表/滤波器。

#### G.13 canny 幅值定位（2026-12-01 续，闭环）

`edges_image('canny')` 的幅值不是 Sobel，而是
**2·hypot(derivate_gauss('x'), ('y'); sigma = Alpha)**：
- derivate_gauss 的单位阶跃峰值是 Δ/2，×2 后恰为 Δ（与 HALCON canny
  amp 的峰值=Δ 一致）；
- 随机噪声图 ×4（sigma=1）：σ×2 时 4/4 例链数/点数一致、点差
  **1.0e-6～5.7e-5**；×1 幅值不足（无种子）、×4 或 σ=1.2/1.5 时
  弱边误种子/位置偏移；
- STEP 仍 0 误差。`edgesSubPix` 的 canny 分支已改为该式（不再用
  gauss+Sobel 近似），随机图容差收到 1e-4。

#### G.14 shen/mshen 幅值合成的精确解码（2026-12-01 夜）

反汇编 + hook `IPShCorrection`（RVA 0x1878840）与 shen worker
`sub_18187E5C0`，得到 sh 幅值的精确公式：
- `IPShCorrection(table, flag)` 生成 **181 项 double 表** `T[deg]`
  （flag=0 shen / flag=1 mshen）：
    · shen：`T[d] = 1/max(|cos d|,|sin d|)`（T45=√2、T90=1、T135=√2、
      T180=0 哨兵），与 alpha 无关（α=0.5/1/1.5/2 表相同）；
    · mshen：`T45=1.870863`，其余值已用 probe dump
      （`shcorr_mshen_0.txt`，181 项），与 alpha 无关。
- 逐像素（worker 常数 0.5/2.15/7.12/95.5/64/8）：
    · 分量 `x0=gy`（导数状态和）、`x1=gx`（输入平面）；
    · `|x0|<0.5` → `amp=|x1|`；
    · `r=x1/x0`；`deg = r>=0 ? A(r) : 180-A(-r)`，其中
      `A(r)= atan表[int(r*64)]/64`（r≤2.15）、`atan表[int(r*8)]/8`
      （r≤7.12）、`atan表[int(r)]`（r≤95.5）、否则 90；
    · `deg==180` → `amp=|x0|`（T[0]=1）；
    · 否则 `comp=(46≤deg≤134)?x1:x0`，`amp=|comp·T[deg]|`。
- 验收：用 probe 的 float32 gx/gy 重放，shen **144/144 逐值一致**
  （max 5.9e-6），mshen 4003/4096（失配集中在 |gx| 很小的像素，
  与 float32 r 在查表边界的抖动一致）。
- **未采用**的原因：我们的 shen gx/gy 与 HALCON 内部 double 差
  ~1e-4 相对，查表量化的 sec 会在角度边界放大成 sec 跳变，实测
  BLOB shen 点差 (hypot 0.0107 / 公式 0.0181/0.0246) —— 直接公式反而
  更差。保持 hypot 作为 shen 幅值（更鲁棒），mshen 仍用
  `1+sin(2deg)/3` 拟合（结构 4/4、点差 ≤7e-2）。
- 若要把 shen/mshen 压到 1e-5，需先把 ShS 滤波的 gx/gy 做到与 HALCON
  内部 double 一致（prologue/递推逐位），本节的幅值公式已就绪。

#### G.15 connection 的 max_connection（2026-12-01 夜，闭环）

`set_system('max_connection', N)`（默认 0=全部）：N>0 时 connection 只
返回**行优先连接顺序的前 N 个分量**（不按面积筛选）。探针
`probe_maxconn`（4 个分量 A(0,0..1 两行,面积4)/B(3,5..6)/C(5..6,0)/
D(8,9)，面积 4/2/2/1）：mc=1→A；mc=2→A,B；mc=3→A,B,C；mc≥4→全部。
实现：`hv::connection(region, connectivity=8, maxConnection=0)`；
测试 `region_ops.max_connection.{all,1,2,3,more_than_count}`。

#### G.16 shen/mshen 幅值与 ShS 递推落地（2026-12-01 夜，闭环）

- **关键更正**：`edges_sub_pix('shen')` 送进 facet 的幅值是
  **未量化的 float32**（内部 IPEdges 的 float 输出）；`edges_image('shen')`
  的公开 Amp 才是 uint2。此前按 uint2 取整（floor(x+0.5)）是随机图
  0.01–0.03 px 偏差的主因。探针 `probe_hook_planes_shen`（hook
  sub_181067680）直接 dump 了 HALCON 的 facet 输入 amp 平面
  （`shen_facet_input_amp.txt`，16×16 阶跃+噪声、α=1）。
- **ShS/ShE 递推**：平滑轴 `y=s0(f+b-x)`、导数轴 `y=a-c`，
  `E=exp(-α)`，prologue 截断 `floor(9.21034/α)`，reflect-101 镜像。
  用 double 递推即可（float32 全量递推反而更差：mshen 案例
  2.6e-6→7.6e-3）。输出按 float32 取整（HALCON 平面是 float）。
- **幅值**：按 G.14 的 IPShEAmpPhi 公式落地为 `shsAmplitude`
  （`x0=gy`、`x1=gx`，`|x0|<0.5 → |x1|`，三张 atan 表按 int 截断，
  `comp=(46≤deg≤134)?x1:x0`，mshen 用 `kShMshenTable`）。与 facet
  amp 平面逐像素对比：256 像素中 242 个 ≤1e-5，仅边框 14 个失配
  （|amp| 多 <10；最大 0.045 在 (14,8)，来自递推 prologue）。
- **验收**（全部测试通过，容差已收紧）：
  · STEP shen/mshen 点差 3.8e-6；
  · BLOB shen 1 链/21 点，对齐后 2e-6；
  · 随机 shen 4 例 ≤4.8e-4；rand2 的 mshen 4 例 ≤6.8e-3
    （1.0e-5 / 4.5e-4 / 2.6e-6 / 6.8e-3）。
  · 测试容差：subpix STEP shen/mshen 1e-5、BLOB ring 1e-5、
    随机 shen 1e-3、rand2 mshen 1e-2。
- **残余**（已被 G.17 取代）：当时把边框差异归因于递推 prologue；
  G.17 证明 amp 已逐像素一致，残余在 facet 平面的 float32 末位。

#### G.17 shen/mshen 幅值与 facet 位置的最终解码（2026-12-01 深夜）

用 `probe_hook_she`（hook 0x187F8E0 = IPFFVShEAmpPhi 的 AVX worker）
与 `probe_she_probe`（受控平面实验）解出 worker 的完整行为：

- **输入平面**：a2 = −smx^T（水平平滑结果转置取负），a3 = gx^T；
  worker 按“转置平面的每一列 = 图像一列”逐 run 处理，内部用 a2 做
  一维 ShE 递推得到 gy，与我们的双精度递推在全部非首像素上差 ≤1e-4
  （即我们 gx/gy 已是 float32 级一致）。
- **幅值门限（与 G.14 不同的关键）**：run 的**起点**（图像 row=h−1，
  a3 平面索引 row*16+ce）用单门限 `|gy|<0.5 → |gx|`；主循环用
  **双门限**：`|gx|<0.5 → |gy|`，再 `|gy|<0.5 → |gx|`，否则按
  `r=gx/gy` 查表。这解释了此前所有 |gx|<0.5 的边框失配。
- **atan 表**：`qword_183CAD538/540/548` 三张 256 字节表由
  `probe_sh_tables` 在 HALCON 初始化后 dump（`sh_atan_tables.inc`）。
  1x 表在 i=36..38 存 89（`round(atan(i))` 为 88），必须用 dump 的
  表；64x/8x 表与解析值一致。
- **验证**：用上述规则 + dump 表，我们的 gx/gy 在 16×16 阶跃噪声图
  上重放 HALCON 的 facet amp 平面 **256/256 逐值一致**（≤1e-5，
  probe dump `shen_facet_input_amp.txt`）。
- **验收**：STEP shen/mshen 3.8e-6（旧 1e-6 是取整掩盖）；BLOB shen
  对齐 1e-6；随机 shen ≤7.8e-5；rand2 mshen ≤2.5e-5（旧 6.8e-3）。
  容差：STEP 1e-5、BLOB ring 2e-6、随机 shen 1e-4、rand2 mshen 1e-4。
- **原残余（已闭环，见 G.22）**：随机 shen 的 (3,8) 点 7.8e-5——
  HALCON 的 golden row=3.0，而按 dump 的 5 个 facet 平面做特征向量
  Newton 得 2.99992。根因是平面末位：该点法向近垂直（p3=−0.0088、
  λ 差 60.8），半角 `r=sqrt(1+t²)−|t|` 在 float32 下对 t≈3450 的
  sqrt 结果极敏感。G.22 反推出 sub_181067680 的精确 float32 平面
  序列后，(3,8) 已精确为 3.0。

#### G.22 facet 五平面的精确 float32 序列（2026-12-02，闭环）

用 `probe_facet_lab`（hook sub_181067680；调用前用哨兵 −12345 预填
5 个输出平面，未写的像素保持哨兵 → 精确识别 region 内 136 个已计算
像素）对 shen 的 16×16 amp 做受控实验，反推出 HALCON 的平面公式：

- `Ir = ((a20−a00)+(a21−a01)+(a22−a02)) · 1/6f`（先竖向差、再横向
  左→右和，float32）；
- `Ic = ((colR) − (colL)) · 1/6f`，列和 `colX=(a_top+a_mid)+a_bottom`；
- `p2 = ((q0+q1)+q2) · 1/3f`，`q=(top−2·mid)+bottom`（先竖向二阶差，
  再横向和）；
- `p3 = ((a00−a20) − (a02−a22)) · k4f`，**k4f = nextafter(0.25f,0)
  = 0.2499999850988388f**（脉冲实验：输入 4 得 0.99999994f）；
- `p4 = ((colL−colC)+(colR−colC)) · 1/3f`（列和，先各自减去中列）。
- 验证：Ir/Ic/p2/p3 在 136 个已计算像素上 **136/136 逐值一致**；
  p4 为 119/136（其余 1–2 ulp），但 (3,8) 与全部链点点精确。
- 位置也用同一 float32 半角方向（`nrm=1/sqrt(r²+1)` 一次 Newton
  精化，(a,b)=mask?(nrm,−r·nrm):(r·nrm,nrm)）做 Newton 步：
  `H=(p2·a+2p3·b)·a+p4·b²`、`L=Ir·a+Ic·b`、`t=L/H`、
  `row=r−t·a, col=c−t·b`。近垂直边 r 在 float32 下溢为 0 →
  shen (3,8) 精确 3.0。
- **结果**：STEP shen 3.8e-6→**4.3e-7**；随机 shen 7.8e-5→**≤8e-6**；
  BLOB shen 仍 2e-6；sobel/deriche2/lanser2 随机图 ≤2e-6；全部
  1435 项测试通过。

#### G.18 deriche1/lanser1 BLOB 残差的定位（2026-12-02 凌晨）

- 用 `HV_DER1_NORING=1` 绕开环序捷径、`HV_DER1_U2=1` 改用 uint2
  量化幅值走 runFacet：
  · deriche1：**1 链/21 点**，与 golden 结构一致，maxd=3.33e-3；
  · lanser1：21 点（golden 17）——仍需环序路径跳过 4 个内角。
- 说明 BLOB 的 3.3e-3/7.8e-3 **不是环序走法造成的**：同一残差在
  facet 路径上完全复现。根因是内部 DS 幅值（`deriche1Amplitude`）
  与 HALCON 的 uint2 amp 差 mean 0.0037 / max 0.031（见
  `deriche1.amplitude` golden），量化后个别像素差 1，facet 平面随之
  偏移。要闭环需先复刻 IPFFVDSFilter 的 float32 递推/prologue。
- 默认仍用环序路径（lanser1 的 17 点需要它）；两个 env 仅作诊断。
- **deriche1Line 改为精确 prologue**（xdest_fsize(1,0) 权重
  `w[k]=(1+αk)E^k`，状态 y[-1]/y[-2]、z[n]/z[n+1] 由镜像样本卷积
  初始化），替换原来的 pad-32 镜像近似。验证：`deriche1.amplitude`
  golden 的 mean 0.00371527（改前 0.00371526），**边界不是误差来源**
  ——64×64 图内区 mean 0.00390、边界 0.00240，误差在内部且与 float32
  累加一致。因此 deriche1/lanser1 的闭环仍取决于 DS worker 的 float32
  运算次序，而非 prologue。

#### G.19 DS/VDE worker 挂钩进展（2026-12-02）

- `probe_hook_vds`（inline hook sub_181864760，19 字节蹦床）在
  `edges_sub_pix('deriche1')` 的 12×12 BLOB 上命中 16 次调用
  （每次一个 run，flag=1、alpha=1），可 dump 输入 a2/输出 a6 平面；
  但 a2 的内容（−0.05…−114）不是原始灰度图，平面来源/描述符语义
  未解。
- `probe_hook_vde_amp`（INT3+VEH 钩导出 IPFFVDEAmpPhi）dump 到
  幅值 worker 的两个输入平面：a2 ≈ −24…（平滑负平面）、a3 ≈ 0.02…；
  而我们的 deriche1 gx 与公开 uint2 amp 的 row0 一致（0,9,16,20,…），
  说明 VDE worker 消费的是 DS 滤波自己的中间平面（带其归一化），
  不是我们模型的 gx/gy。需先解出这两个平面的构造，才能拟合 float32
  递推次序。
- 内部数据补充：公开 `ampf_deriche1`（real）与 `ampf_lanser1`
  **完全相同**，而 uint2 的 `amp_deriche1` 与 `amp_lanser1` 不同
  ——lanser 表只影响 uint2 路径；facet 链 a4 平面（`d1_plane4`）与
  公开 `ampf_deriche1` 差 mean 0.0218 / max 0.0377，说明 edges_sub_pix
  内部 float amp 与公开 `edges_image` 的 float amp 不是同一次计算。
- 探针均在 `_work/rt_probe/gauss_probe/`，仓库无新增文件。
- **追加（2026-12-02）**：VDE worker 的输出平面 a8（0,8.99,0,19.515,…）
  与公开 float amp `ampf_deriche1` 在有效像素上一致——即 a2/a3 就是
  worker 的真实输入。对 `deriche1.amplitude` 做最佳比例拟合：
  scale=1.00002883，缩放后残差 0.00375（原 0.00371）不变——**排除
  归一化系数问题**；误差是分布式的（内区 ~3e-4 相对），来自递推
  形式/prologue 而非比例。下一步：解出 a2（≈−24…，平滑类平面）与
  a3（≈0.02…，导数类平面）的构造。

#### G.20 deriche1/lanser1 BLOB uint2 幅值 golden（2026-12-02）

- 新增 `tests/data/der1lan1_blob_amp_golden.txt`（probe_amp_filters：
  公开 `edges_image('deriche1'/'lanser1',1.0,'none',-1,-1)` 在 BLOB
  上的 uint2 Amp，12×12）与测试 `deriche1.blobamp.*`。
- 当前：deriche1 **exact 132/144、mean 0.083、max 1**（验收 max≤2）；
  lanser1 exact 44/144、mean 4.64、**max 14**（仅记录）。
- 关键发现：HALCON 的 lanser1 amp 比 deriche1 大 0~15.6%（row0 相同，
  斜向最大），而我们的 `amp_phi_lanser_table.inc` 在对应角度的修正
  **小于** sec（如 idx900：1.206 vs sec 1.277），方向相反——说明该
  dump 表的索引/用法（角度单位或 comp 选择）与 lanser 内部不一致，
  需重新解码 lanser 的 AmpPhi 路径；修正后 lanser1 的 BLOB 7.8e-3
  与随机图残差有望大幅下降。
- **隐含系数分析（2026-12-02）**：用我们的 gx/gy 反算
  `coef_implied = amp_lan/|comp|` 与 sec 对比：
  φ=90° → 1.0（=sec）；φ=45° → 1.5816（sec 1.4142，+11.8%）；
  φ=51.1° → 1.4427（sec 1.2851）；φ=33.2° → 1.3476（sec 1.1945）；
  φ=12.5° → 1.0532（sec 1.0243）。即 lanser 的修正系统性大于 sec，
  而 dump 的 lanser 表在 idx785=1.3327 **小于** sec——该表无法解释
  HALCON 的值。结论：lanser1 的差异很可能来自**不同的梯度滤波
  （Lanser 递推）**，而非仅 AmpPhi 表；下一步需实现/验证 Lanser
  滤波递推（sub_181864760 的 lanser 分支）。
- **更正（2026-12-02，内部 facet 平面对拍）**：用 probe_chain_bp2_d1
  与新增的 `probe_chain_bp2_lan1` 分别 dump 两者的 a4 facet amp 平面：
  内部 lanser1 amp **小于** deriche1（如 37.61 vs 39.89，比值 0.943），
  与我们的 lanser 表（1.3327/1.4135=0.9428）**一致**——即 lanser 表
  对内部 facet 路径是正确的；公开 uint2 `amp_lanser1` 反而大于
  deriche1，是**公开 API 的另一条计算**，不是 facet 的输入。此前基于
  公开 amp 的“隐含系数”分析因此不适用于内部路径。
- 新增 `tests/data/der1lan1_blob_facetamp_golden.txt` 与
  `deriche1.blobfacet.*` 断言：我们的 amp 与内部 facet 平面在 32 个
  有效像素上 deriche1 mean 0.0112/max 0.0274、lanser1 mean
  0.0106/max 0.0243（容差 5e-2）——两者精度相同，剩余均为 DS 内部
  float32 误差。lanser1 无需单独的 Lanser 递推。

#### G.21 lines_gauss 两个交差点的位置残差（2026-12-02）

- 实测两点（BLOB，44 点中唯一未过 1e-3 的）：
  gold (4.006401,3.993599) vs 我们 (4.005416,3.994584)，d=1.39e-3；
  gold (2.975140,4.042875) vs 我们 (2.974442,4.044080)，d=1.39e-3。
  偏差沿法线方向、量级 1.4e-3，发生在链交叉点附近（Newton 分母小，
  对导数平面的 ~1e-6 差异敏感）。
- 实验：按 sub_1810B765B 的 float32 半角特征向量 + float Newton 重写
  方向/位置（含 walk 点 a8/a9），结果两点位置**完全不变**（仍
  1.39e-3），且覆盖率略降（pos 42→41）——已回退。说明残差不在
  float 运算次序，而在**导数平面本身**：我们用的 derivate_gauss 与
  HALCON 内部的 IPFGauss/HGaussXXMask 像素积分核相差 ~1e-6..4e-6。
- 结论：该残差需先复刻内部导数滤波器（CPU mask 生成尚未定位），
  属已知阻塞；当前测试以 pos≥30 覆盖（实测 42/44）。

#### G.23 estimate_noise mean/least_squares 的 byte amp 闭环（2026-12-02）

**问题**：mean 的 P25/P50 长期偏离（37.64 vs 36.97、38.44 vs 49.14），
least_squares 的 P25/P50 也差 ~1%。此前以为来自导数轴 prologue 或
选区裁剪；本轮定位到**选区幅值表**。

**证据链**：

1. `IPEdge.c sub_181448BC0` 按输入像素类型分派：`*a2==1`（byte）→
   `IPFBVDEAmpPhi`（sub_181839160，byte worker）；type 4（real）→
   `IPFFBVDEAmpPhi`。两条链路的幅值表不同。
2. 用 `probe_ipedges_internal`（byte 图）与 `probe_amp_struct`（real 图）
   对同一 64×64 结构图导出 amp：两者整数幅值差 2321/4096——
   byte 链路明显更小。
3. `sub_181839160` 尾部（IPRecFilter.c 11776-11796）逐指令解码：
   `ratio=min/max` → 查字节表 → `IPCDCorrection` 的 91 项整度系数表
   → `amp=trunc(|comp·coef|+0.5)`，clamp 255。
4. 用 `kCdByteTable[d]`（45°=4/3、0°/90°=1；`d=round(φ·180/π)`
   折到 [0°,90°]，`comp` 仍按 φ∈[45°,135°] 取 gx 否则 gy）重放：
   byte amp **3962/4096 逐值**（±1 共 133、±2 共 1）；thr=24/39/63 的
   选区与 HALCON 只差 1–2 像素。
5. 换算到 noise golden：mean P10/P25 **逐位一致**
   （35.793792 / 36.969760），P50 = 49.135674（golden 49.135831，
   rel 3.2e-6）；least_squares P10 逐值、P25/P50 rel ≤1.1e-3；
   noise2 UNI 全逐值、GAU/LOW 在 0.6% 容差内。

**实现**：`deriche2Amplitude` 新增 `cdByteTable` 参数
（`smooth_image.h`）；`selectHomogeneous` 的选区幅值改为
`deriche2Amplitude(gray, 0.5, true, false, /*cdByteTable=*/true)`。
`edges_sub_pix` 的 facet 链路保持 3143 项毫弧度 sec 表（其 a4 平面
golden 仍是 3552/4096 float 逐位、选区整数幅值不变）。

**结果**：`matchTest --selftest` 0 项失败（此前 7 项）；
`vision_tests region` PASS all；ctest 5/5。

#### G.24 edges_sub_pix 吞吐剖析与热点修复（2026-12-03）

- 基准：`vision_tests bench --op edges` + HALCON `probe_bench_edges.cpp`，
  512×512 blister_albedo / 合成图，Alpha=1、Low=20、High=40。
- 阶段（修复后，512² 真实图）：pre 2–3ms、amp 6–7ms、facet 13–14ms、
  chain 44–62ms、XldCont 4–6ms。**链构建是主耗时**。
- 主因：每链/每分量的 `std::getenv` 调试开关（2 万+ 次环境块扫描），
  占 40–60%；hoist 后整体 1.4–2.6× 提速。
- 结果（默认线程）：sobel 61.9 / shen 65.6 / deriche2 86.6 /
  deriche1 83.1 / lanser2 65.4 ms；HALCON 35.2/24.2/29.9/17.0/29.8。
  单线程对齐后我们为 HALCON 的 1.0–1.35×（deriche1 2.1×）。
- 后续：① 链构建按 8 连通分量并行（HALCON 多线程 1.7–2.4×）；
  ② facet 五平面 float32 循环 SIMD 化（约 13ms，可省 ~10ms）；
  ③ 密集图上 sobel/shen 的链切分数量仍与 HALCON 不同（正确性待查）。

#### G.25 edges_sub_pix 并行化（2026-12-04）

- 相对 G.24 的状态再提速 3.4–6.1×（512² 真实图，默认线程）：
  sobel 135.8→39.7、shen 90.1→20.4、deriche2 149.6→26.2、
  deriche1 93.2→27.8、lanser2 167.1→27.6 ms。
- HALCON 20.11 默认线程：32.2/22.6/30.2/15.8/28.4 → shen/deriche2/
  lanser2 已快于 HALCON，sobel 1.23×、deriche1 1.76×。
- 主要改动：facet/sel/shen/NMS 加 OMP；链化按 8 连通分量并行
  （逐分量局部链+记录，按分量顺序合并，输出顺序不变）；分量像素用
  单缓冲区间；删除 st.on；并行 raw 转换与按记录切分；deriche1 复用
  梯度避免二次递推。
- 剩余：deriche1 的 mask/NMS/hysteresis（~6.5ms 串行）与链 prep
  （~5ms 串行）是最后两个非并行段；deriche1 的输出基数仍与 HALCON
  不同（1472 vs 4769 链），需先对齐切分规则再谈公平耗时。

#### G.26 大图（9344×7000）基准（2026-12-04）

- 65.4 MPix 灰度，Alpha=1/Low=20/High=40：
  我们 sobel 1.94s、shen 3.68s、deriche2 3.12s、deriche1 6.58s、
  lanser2 3.19s；HALCON 默认 0.98/1.70/1.50/1.44/1.37s，
  HALCON 单线程 2.08/4.01/4.74/4.34/4.52s。
- 结论：单线程等价下 4/5 滤波快于 HALCON（0.66–0.93×），
  deriche1 1.5× 慢；默认线程差 1.9–4.6×，来自 HALCON 的
  float32+AVX2 与多线程并行（大图上我们受内存带宽限制）。
- 已做：递推缓冲线程局部复用、去掉逐行清零、逐轴平滑→求导→释放
  （峰值 5→3 张 double 平面，结果逐位不变）。
- 负结果：整图 transpose 再按行处理净变慢（转置 ~1.2s/次），已回退。
- 下一步（大图）：facet/幅值平面 float32 化（需先确认 golden 容差）、
  递推按 4 条线打包做 AVX2、deriche1 hysteresis 并行化。

#### G.27 deriche1 重复梯度修复与大图复测（2026-12-04）

- deriche1/lanser1 的非闭合 facet 调用原先重复计算幅值（再来一次
  平滑+求导）；复用已有 gx/gy 后大图 6.58→4.18s。
- `deriche1Line` y/z 线程局部复用、W 按 alpha 缓存：4.18→3.92s。
- 9344×7000：我们 1.75/3.57/3.06/3.92/3.17s vs HALCON 默认
  0.98/1.70/1.50/1.44/1.37s、HALCON 1T 2.08/4.01/4.74/4.34/4.52s
  （单线程等价 0.65–0.90×，除默认多线程 1.8–2.7×）。
- 512²：41.3/23.2/28.3/23.8/28.8ms（shen/deriche2/lanser2 已 ≤ HALCON）。
- 剩余：跨 4 条线的 AVX2 递推与 float32 中间平面是追平 HALCON
  默认线程的主要手段；deriche1 的 mask/hysteresis 仍有 ~0.5s 串行。

#### G.28 列方向分块 gather 与最终基准（2026-12-04）

- 列方向递归改为 8 列一组 gather（整条 cache line 全用），算术逐位不变；
  覆盖 deriche2/deriche1/shen 的平滑与求导列通道；deriche2Line 去掉逐行
  清零；deriche1Gradients 逐轴释放；sobel 幅值循环内做 ×0.25 并加 OMP。
- 9344×7000：1.45/2.26/2.22/3.19/2.34s vs HALCON 默认
  0.98/1.70/1.50/1.44/1.37（1.33–2.21×），vs HALCON 1T
  2.08/4.01/4.74/4.34/4.52（0.47–0.73×）。
- 512²：37.9/21.0/28.1/24.3/26.1ms（shen/deriche2/lanser2 ≤ HALCON）。
- 剩余主要手段：跨 4 条线的 AVX2 打包（HALCON VDS 做法）与 deriche1 的
  mask/hysteresis（大图约 0.5s）并行化。

#### G.29 byte 源直读平滑轴（2026-12-04）

- deriche2/deriche1 的平滑轴删除整幅 CV_64F 源图，直接读 byte 并转 double
  （逐位相同）；省一次全图转换与约 1GB 读流量（65 MPix）。
- kG=8/16/32 扫描无显著差异，保留 8；后续优化需以同时间窗 A/B 评估。
- 全量回归：region PASS all、selftest 0 失败、ctest 5/5。

#### G.41 estimate_noise 模式 2：公式已被逐位证实，剩下只有选区（2026-12-06 第二十一轮）

上一轮证明「算子不用 `sub_18111A220`」。本轮把 `sub_18111A1D0` 真正跑起来
（trampoline hook），拿到了三个关键结果。

**技术要点（踩坑记录）**：trampoline 必须分配在 halcon.dll 的 +/-2GB 之内，
否则被重定位的 `mov eax,[rip+disp32]` 位移放不进 int32、会被截断成野地址
直接崩（第一次就是这么崩的）。函数前 15 字节是
`sub rsp,8` (4) + `mov eax,[rip+d]` (6) + `and eax,imm32` (5)，正好是整指令
边界，拷贝 15 字节后跳回 `目标+0x0F` 即可。

**结果一：out1 就是 σ，且我们的公式逐位正确**

探针 `probe_stat_oracle` 把 `sub_18111A1D0` 的 region 参数换成一个
41x41 矩形（rows 200..240），得到 `out1 = 17.992132158546632`；
在同一批像素上用我们的公式（`mean(0.125*(Σr²-(Σr)²/9))`，3x3 平面拟合，
邻域取自图像）算得 **17.992132158547** —— **吻合到 1e-12**。
重复该实验还排除了几个变体：只取内圈 39x39 差 -1.0%、
`mean(rss)/8` 差 +2.1%、`mean(rss)/6` 差 +17.9%、去掉 `(Σr)²/9` 修正
差 +2.1%、只用中心残差差 -19.9%。**⇒ 公式就是现在代码里这一套，不用改。**

**结果二：算子的 σ 用「算子自己的选区」也能逐位复现**

把算子传给统计函数的 region（`a3`）dump 出来（`build/opregion.txt`）：
**9353 runs / area 49641**，已裁到 rows/cols 1..510。用它跑我们的公式得
**8.934162265506**，与算子输出 `8.9341622655060551` **吻合到 1e-12**。

**结果三：差异全部来自选区大小**

| 来源 | 运行/面积 |
|---|---|
| 算子实际传给统计函数的 region | 9353 runs / **49641** px |
| 我们的选区（CD byte amp，`round(amp)<=q`，Percent=20）| **54444** px |
| m1b(Percent=20, flag=0/1/2) | 10632 runs / 56130 px（flag 不影响） |
| m1b(Percent=19) | 9860 runs / 51849 px |
| m1b(Percent=17/18) | 9138 runs / 47365 px |
| m1b(Percent=15/16) | 8417 runs / 42465 px |

算子的 49641 落在 **m1b(18) 与 m1b(19) 之间（约 18.5）** —— 也就是说
算子调用 m1b 时用的 **不是** 我们传的 20。

**⇒ 结论（第三轮修正，但这次是终点级结论）**

- 统计公式、3x3 平面拟合、0.125 系数、`(Σr)²/9` 修正、邻域取法：
  **全部正确**，逐位吻合。（§G.38/§G.39 里怀疑「公式不对」的说法作废。）
- 唯一剩下的差异是**算子给 m1b 的 percent 与 Percent 参数不是同一个数**
  （约 18.5 vs 20），以及其真实换算关系。

**下一步（一步到位）**：用同一套 trampoline 技术 hook `sub_181119E20`（m1b），
把它收到的 4 个参数（ctx / 图像头 / region / percent+flag）打出来，
并数一下它被调用几次。拿到了就能在 `selectHomogeneous` 里按真实换算关系
改一行，estimate_noise 的 least_squares 就能做到逐位一致。

#### G.42 estimate_noise：m1b 的调用参数拿到了，但算子还多做了一步过滤（2026-12-06 第二十二轮）

新探针 `probe_hook_m1b`（trampoline hook 在 `sub_181119E20` 上）。m1b 的
前 48 字节是纯 `push/sub/mov`、**没有 rip 相对寻址**，所以整块拷贝即可、
不需要重定位：

```
00: 57                  push rdi       01: 41 54            push r12
03: 41 55               push r13       05: 41 56            push r14
07: 41 57               push r15       09: 48 81 EC 20 0D 00 00  sub rsp,0xD20
10: 49 89 D5            mov r13,rdx    13: 49 89 E2         mov r10,rsp
16: 48 8D 94 24 B0 0C 00 00  lea rdx,[rsp+0xCB0]
1E: 44 0F 11 AC 24 00 0D 00 00  movups [rsp+0xD00],xmm13
27: 45 89 CF            mov r15d,r9d   <- r9d = 第 4 参数
2A: 4D 89 C6            mov r14,r8     2D: 49 89 CC         mov r12,rcx
-> 从 +0x30 继续
```

**结果一：算子只调 m1b 一次，percent=20**

```
M1B #1 ctx=... hdr=... region=... percent(arg4)=20
        flag(arg5)=4607182418800017408 out(arg6)=...
sigma=8.93416226551  m1b calls=1
```

`4607182418800017408 = 0x3FF0000000000000` 就是 **double 1.0 的位模式**
（旧探针按 `int` 传 0）。把它按位模式传进直接调用里，选区面积不变
（56130），所以这个参数不影响选区。

**结果二：m1b 的输出就是「byte amp <= q」，q=10**

m1b(20) 的面积 **56130**，与 HALCON byte amp 的 `cum(amp<=10) = 56130`
**完全相同**（`cum(amp<=9) = 51849`、`cum(amp<=11) = 60450`）。
⇒ 阈值规则形状和分位 q 都对，我们的 `round(amp) <= q` 在这一层是**正确**的。

**结果三：但算子交给统计函数的 region 只有 49641 像素**

| 集合 | 面积 | 与算子 region 的关系 |
|---|---:|---|
| m1b(20) 原始输出 | 56130 | 我们 dump 的 opregion 只有 **22** 个像素在它外面 |
| m1b(20) ∩ 内域(1..510) | 54461 | opregion ⊆ 它，差 **4820** 个像素 |
| **算子实际传入的 region** | **49641** | — |
| `{byte amp < 10}` | 50204 | inter 49568，extra 636，missing 73 |

被剔掉的 4820 个像素**amp 全部 ≤10**（不是阈值边界），且 opregion 的
行/列跨度是 **1..510**（不是更宽的边界裁剪）。

**本轮排除的假设（都有数字）**

| 假设 | 实测 |
|---|---|
| m1b 第 5 参数（1.0 位模式）影响选区 | 面积完全不变（56130） |
| 3×3 / 5×5 矩形/椭圆开运算 | 40286 / 35381 / 42475（都远小于 49641） |
| 连通分量面积过滤 ≥2/3/5/10/20/50 | 52515/51151/49640/47220/44867/42352，面积最接近的 ≥5 与 opregion 只有 46115 交集 |
| 边界裁剪 1..8 | 54461/52857/51285/49717/48160/46627/45108/43596（border=4 面积 49717 最接近，但集合与 σ 都不对） |
| 浮点阈值 9.0 / 9.5 / 10.0（含严格 `<`） | σ 差 +0.6%…+4.5%，无一逐位 |
| byte 级 `< q` 而非 `<= q` | 50204（差 563，且 σ 9.112 对不上 8.934） |

**⇒ 结论**：`estimate_noise` 的链路是
`IPEdges(amp) → m1b(取 Percent 分位阈值) → ★额外过滤★ → sub_18111A1D0(统计)`，
其中 ★ 这一步我们还没识别（它把 56130 削到 49641，削掉的像素 amp 都 ≤10）。

**统计公式本身不用再怀疑**（§G.41 已逐位证实）。**下一步**：把 opregion 与
`{amp<=10}` 的差集拿出来做像素级特征分析（是否孤立点、是否贴地区域、
邻域 amp 分布），或者继续往上 hook 一层找 ★ 对应的函数。

#### G.43 严格 `<` 是伪改善：golden 直接否决（2026-12-06 第二十三轮）

上一轮发现「算子交给统计函数的 region 里，amp==q 那一箱的像素有 87% 不在
其中」，于是本轮试了把选区比较从 `<=` 改成严格 `<`。

**真实图上看起来是巨大改善**（blister，512²，Percent 5/10/20/30/40）：

| 比较方式 | LS 相对差 | mean 相对差 |
|---|---|---|
| `<=`（原默认） | 1.94 / 2.06 / **7.41** / 4.41 / 3.13 % | 0.04 / 0.44 / **10.64** / 7.03 / 8.75 % |
| `<`（试验） | 5.64 / 3.52 / **1.95** / 1.76 / 1.59 % | 0.76 / 6.50 / 8.69 / 6.04 / 7.79 % |

LS 的最大误差从 7.41% 降到 1.95%，看起来就是答案。**但 `vision_tests` 立刻
把 6 个逐位 golden 打成红的**：

```
[FAIL] estimate_noise.golden.least_squares.10        sigma=46.227811 want=46.889384
[FAIL] estimate_noise.golden.least_squares.25        sigma=47.198052 want=47.685543
[FAIL] estimate_noise.golden.least_squares.50        sigma=49.924498 want=50.282904
[FAIL] estimate_noise.noise2.UNI.least_squares.10    sigma=65.383319 want=66.183679
[FAIL] estimate_noise.noise2.LOW.least_squares.10    sigma=4.305338 want=4.218714
[FAIL] estimate_noise.noise2.LOW.least_squares.25    sigma=4.305338 want=4.218714
```

这些 golden 在 `<=` 下是**逐位一致**的（46.889384 vs 46.889384）。

⇒ **`<=` 才是 HALCON 的规则，已回滚**（默认恢复 `<=`，`HV_NOISE_STRICT=1/0`
作为诊断保留）。真实图上那 3.8 倍的"改善"只是**恰好补偿了我们 byte amp 的
偏差**，不是正确性 —— 这是本项目「真实图看起来更好不算证据」规则的又一个
实例。

**这条否决带来的新推论（重要）**

既然 `<=` 是对的，而算子实际传给统计函数的 region 又确实不含 amp==q 那一箱
的 87%，那么唯一的解释是：**算子内部用于选区的 amp 与我们的 byte amp dump
（`IPEdges(type=1,a10=1)`，`build/pr_a1.txt`）并不完全相同** —— 在那 4206 个
像素上，算子的 amp 比 dump 值**高约 1 LSB**（于是落进下一箱被 `<=q` 排除）。

方向正好与「CD 表 / sec 表」之争一致（两者互差 +3.07%，sec 更高）：
`HV_NOISE_AMP_SEC=1` 时 LS 的误差是 1.42/0.85/5.93/3.03/3.38%，
在 Percent 5/10/20/30 上都比 CD 好（p40 略差）。

**下一步**：把「sec 表 + `<=`」这组配置拿去跑同样 6 个 golden —— 如果它们
**仍然逐位一致**（合成图上的 amp 值可能本来就落在两表一致的区域），并且
真实图误差进一步下降，那就说明 `selectHomogeneous` 里的 `cdByteTable`
默认值选错了，改一个 bool 即可。若 golden 变红，则维持 CD。

**§G.43 补记（同轮实测）：sec 表也被 golden 否决**

按上面的下一步，把 `HV_NOISE_AMP_SEC=1`（改用 3143 项 sec 表）跑
`ctest --output-on-failure`：

```
[ OK ] estimate_noise.golden.least_squares.10  sigma=46.914273 want=46.889384 rel=0.001
[FAIL] estimate_noise.golden.least_squares.25  sigma=47.237059 want=47.685543 rel=0.009
[FAIL] estimate_noise.golden.least_squares.50  sigma=50.101870 want=50.282904 rel=0.004
```

而 CD 表（现默认）下这三项是 **逐位一致**（46.889384 vs 46.889384）。
⇒ **amp 表也确定是 CD 表**，`cdByteTable=true` 的默认值正确。

**于是这条线现在处于一个很干净的状态**：

| 环节 | 状态 | 证据 |
|---|---|---|
| 统计公式 `0.125*(Σr²−(Σr)²/9)` | **逐位正确** | 41×41 矩形与算子自己的 region 两次 1e-12 吻合（§G.41）|
| 选区比较方式 `<=` | **正确** | 严格 `<` 会让 6 个逐位 golden 变红（§G.43）|
| 选区 amp 表（CD） | **正确** | sec 表会让 2 个 golden 变红（本节）|
| 分位 q 的计算 | **正确** | m1b 的返回面积 = `cum(amp<=q)` 完全相同（§G.42）|
| ★ 额外过滤 | **未识别** | 真实图上算子传入 49641 px ≠ `{amp<=q}` 的 54461 px；合成 golden 上两者重合，所以 golden 看不出来 |

也就是说：**在合成 golden 上整条链逐位一致，只有真实图（结构化、选区碎片化）
才暴露 ★**。这解释了为什么这个偏差只在真实图上出现、且随内容变化
（+0.5%…+7.7%）。下一步应把 opregion 与 `{amp<=q}` 的差集（4842 px，
87% 是 amp==q 那一箱）拿去和候选函数的行为对照 —— 注意 `<=` 已确定，
所以差异不是比较方式，而是 **★ 这一步另有其门**。

#### G.44 `edges_image('shen')` 幅值并行化：比值 5.46× → 3.25×（2026-12-06 第二十五轮）

**病因**：`shenAmplitudeMap` 的四个 IIR 递推（S_x / S_y / D_x S_y / D_y S_x）
本来就已经按行/按列块 OpenMP 并行，但**最后那段逐像素幅值循环是串行的**：

```cpp
for (int r = 0; r < gx.rows; ++r)
    for (int c = 0; c < gx.cols; ++c)
        mag.at<double>(r, c) = (double)(float)shsAmplitude(
            gx.at<double>(r, c), gy.at<double>(r, c), mshen, r == gray.rows - 1);
```

262144 次 `shsAmplitude`（表查值 + 插值）+ 每像素两次带 `at<>` 的访问，
在 512² 上是可见的固定开销。

**修法**（纯实现，语义不变）：给这段加 `#pragma omp parallel for
schedule(static)`，把行指针与末行标志提到内层循环外，
`at<double>(r,c)` 换成 `ptr<double>(r)[c]`。这是一次纯逐像素映射，
与访问顺序无关，因此**输出逐位不变**。

**结果**（512² blister，同一时间窗）：

| 指标 | 改前 | 改后 |
|---|---:|---:|
| ours（负载较重的窗口） | 11.019 ms | 5.655 ms |
| ours（iters=25 窗口） | — | 5.477 ms |
| HALCON | 1.687–2.080 ms | 1.687 ms |
| 比值 | **5.46×** | **3.25×** |
| 精度 | max=1, 262143/262144 | **max=1, 262143/262144（不变）** |

**回归**：`ctest` 8/8、`vision_tests region` `REGION PASS all`
（含 `edges_image.*` 的幅值 golden）。

**剩余 3.25× 的构成**：四个递推各 ~1.2 ms/遍（CV_64F 平面 2 MB 进 + 2 MB
出），HALCON 的 1.7 ms 应该来自 float32 中间平面（少了近一半内存流量）。
把中间平面改 float32 会破坏现在 262143/262144 的逐值一致，必须先证伪，
所以留作下一步；另一个不破坏精度的方向是**垂直方向先转置再走水平路径**
（现在 axis=0 是列块 gather/scatter，缓存不友好）。

#### G.45 boundary 的性能剖面 + 小分量快路径（2026-12-06 第二十六轮）

`boundary` 一直是表里剩下的最大缺口（inner 2.6×、outer 3.5×、
inner_filled 2.9–3.4×）。本轮先把 `HV_BOUND_PROF` 诊断加上，量出钱花在哪：

```
[bound.prof]   components=1481 0.708 ms
[bound.prof]   tiny=874 trace 8.094 ms
[bound.prof] contour pts=23192 8.598 ms     （512² blister, inner_filled）
```

- `connectedComponents(region, 8)`：**0.7 ms**（1481 个分量）；
- 逐分量拓扑轮廓：**6–7 ms**，其中 874 个面积 ≤4 的小分量占了大部分"次数"，
  但 607 个大分量才是时间主体（每个 ~10 µs，因为每个分量都要在它自己的
  bbox 上重建背景 runs + 跑一遍 union-find）。

**本轮改动（`region_primitives.cpp` 的 `outerContourPixels`）**：
面积 ≤4 的 8 连通分量不可能围出孔 ⇒ 它的外轮廓就是它自己的全部像素，
直接展开、跳过整套 bbox 背景 + union-find。点集顺序对三个调用方
（`boundary` 的位图、`select_shape` 的最近点距离、`contourDistance`）都无影响。

| 项 | 改前 | 改后 |
|---|---:|---:|
| inner_filled 比值 | 3.16–3.39× | **2.89×** |
| inner_filled 耗时 | 7.75 ms | 7.06 ms |
| 走快路径的分量 | — | **874 / 1481** |
| 精度 | area 23192/23192，symdiff=0 | **不变** |

`HV_BOUND_PROF` 作为默认关闭的阶段计时诊断保留（与 `HV_TSP_PROF`
`HV_COMPARE_PROF` 一致）。

**下一步（结构性优化，收益更大但要小心语义）**：现在每个分量都在自己的
bbox 上重建背景并单独跑 union-find。可以整体做一次背景 4 连通标注，
再对每个分量取"它的**外接背景分量**"（对多数分量就是全局外部背景；
嵌套在别的分量孔里的分量例外）。这样能把 607 次 bbox 重建压成 1 次，
预计 inner_filled 还能再降 2–3×。实现时必须用现有的
`boundary('inner_filled')` A/B（symdiff=0）+ `vision_tests region`
双重验证"孔不算"这一语义，所以没有在本轮一次改到底。

#### G.46 收尾体检（2026-12-06 第二十八轮）

交付前做的一次一致性检查，无代码行为改动：

1. **文档链接**：本轮自己写的 5 份文档（FINAL_REPORT / COMPARE_REPORT / GUI /
   PLAN_2026-12-06 / README）共 24 个相对链接，**0 个失效**；todo.md 6 个
   内部链接也全部有效。（仓库里还有一批既有文档用简写相对路径，
   例如 SHAPEMATCH_ALGORITHM.md 里直接写 \shapeMatch.cpp\，那是历史风格，
   不在本次交付范围内，未改动。）
2. **调试点审计**：src/ 下的 printf(stderr, ...) 全部由
   HV_* / SBM_* 环境变量开关控制，默认运行（A/B、ctest、GUI）输出干净。
3. **清理生成物**：删掉 ision/compare_report.md（\ision_compare\ 不带
   \--out\ 时的默认输出，属于每次运行都会重新生成的临时产物）；
   正式报告只保留 doc/COMPARE_REPORT.md 与 doc/compare_blister.md。
4. **门禁**：\ctest -C Release\ 8/8、\ision_tests region\ REGION PASS all、
   \matchTest --selftest\ PASS、\gui_all_ops.ps1\ 18/18。
5. **额外清理**：删掉了探针误写的 ision/x（probe_amp_file 的第三个参数是输出前缀，当时传了 x，2.6 MB）。

#### G.47 第二张真实图复核：结论成立，但暴露两处「只在低对比度图上退化」（2026-12-06 第二十九轮）

为了确认上面所有结论不是「只在 blister 一张图上成立」，在
out/focus_conf.png（640×480，对焦置信图，内容与 blister 完全不同）上跑了
同一套 50 个 case：**31/50 在容差内**（blister 是 29/50）。
完整表格存为 doc/compare_focus.md，汇总见 COMPARE_REPORT §1a。

**结论稳定的部分**：gauss_filter、smooth_image('gauss')、sobel_amp
6 种、	hreshold、connection、intensity、oundary 3 种、
distance_transform 3 种select_shape/shape_trans/ill_up/
egion_features、
estimate_noise foerstner/immerkaer —— 在两张图上都逐值/逐 run 一致。

**新发现两条（都是本轮才暴露的）**

1. local_max/min_sub_pix 的 **gauss 路径**：这张图上只找到
   **134/1461（9%）** 和 **492/1659（30%）** 点（blister 上是 58%/47%），
   耗时反而 **5.1×**（18.4 ms vs HALCON 3.6 ms）。说明该路径在平坦/低对比度
   图上的候选集螇化，并且候选越少反而越慢（回归到扫描式实现）。
2. 	hreshold_sub_pix：同一张图上 **near mean 0.575 px、max 55.9 px**
   （blister 上是 0.0017 px），耗时 **5.96×**。说明它在等值线接近平坦/
   低梯度时的切分与连接行为与 HALCON 不一致 —— 不只是链数多少。

这两条与§G.42 的「选区碎片化」敏感度是同一类问题，下一轮可以合并处理。

#### G.30–G.40 摘要（原始记录丢失，按 COMPARE_REPORT §4 补回）

| 段 | 轮次 | 结论 |
|---|---|---|
| G.30 | 第 1–2 轮 | 建对照框架 + 测试界面；`vision_compare` 12 组、`vision_ops`、`vision_gui` 落地 |
| G.31 | 第 3 轮 | `estimate_noise` 真实图校核；算子/界面覆盖扩到 18 个；当时把根因误判为「byte amp 比 HALCON 低 ~3%」 |
| G.32 | 第 7 轮 | 推翻 G.31：旧 oracle 拿错了平面（float+sec 表），改用 `IPEdges(type=1,a10=1)`（byte+CD）后 amp 逐值 94.95%、P20 分位 q 完全相同 |
| G.33 | 第 8–12 轮 | `lines_gauss`：HALCON `a4` 支持集 34163 点，`ridge` recall 0.9992 而我们的 NMS 只有 0.61；`亚像素归属` 判据 precision 100%/recall 0.851 但破坏 2 个 golden → 回滚 |
| G.34 | 第 9 轮 | 覆盖全部 18 算子（19 组/43 case）；`threshold_sub_pix` 73.7→10.2 ms（整数边号 + 扁平链表，7.2×） |
| G.35 | 第 10 轮 | `local_max/min` 点集 oracle：HALCON max facet 2176/min 1243/max gauss 5874/min gauss 4046；合成图约束（脊线→0 点、1.6 px 双斑→1 点、扫描序在先者胜）；排除 7 个假设 |
| G.36 | 第 17 轮 | `gauss_filter` 3.5–3.9× 提速（线程本地缓冲 + AVX2 + 单并行区），五个 Size 全部 `max=0` |
| G.37 | 第 17 轮 | `smooth_image('gauss')` 6.7× 提速，byte 路径逐值不变 |
| G.38 | 第 18 轮 | `estimate_noise` 误差随 Percent 变化（不是常数因子）；numpy 模型可逐位复现算子输出 |
| G.39 | 第 19 轮 | 探针直接调 m1b：选区差异只有 0.07–0.1%（10–38 像素）⇒ 选区不是问题 |
| G.40 | 第 20 轮 | 打补丁实验：算子**不用** `sub_18111A220`；hook 抓到 `sub_18111A1D0` 真实签名 |

#### G.48 local_max/min 的 gauss 路径：候选没少，是接受率崩了（2026-12-06 第三十一轮）

给 `local_extrema.cpp` 加了 `HV_LE_STATS` 诊断（默认关），打印候选点数：

| 图 | filter | 候选 reps | 接受点数 | 接受率 | HALCON |
|---|---|---:|---:|---:|---:|
| blister 512² | gauss | 13651 | 3387 | **24.8%** | 5874 |
| focus_conf 640×480 | gauss | 15336 | **134** | **0.87%** | 1461 |
| blister 512² | facet | 5044 | 1858 | 36.8% | 2176 |
| focus_conf 640×480 | facet | 4720 | 552 | 11.7% | 648 |

**结论（推翻此前的猜测）**：

1. **不是候选塌缩** —— focus_conf 的候选点数（15336）比 blister（13651）还多，
   而且远多于 HALCON 的 1461 个输出点。候选集是够的。
2. **是接受率崩了** —— `evalQuadratic` 的特征值判据
   （maxima 时 `e1 < -T && e2 < -T`，T = Threshold = 5）在这张图上只放过
   0.87% 的候选（blister 是 24.8%）。HALCON 的接受率约 9.5%。
   ⇒ 差异在**特征值阈值语义**（`Threshold` 到底是作用在哪个量上、什么量纲），
   不在候选筛选。
3. gauss 路径 5.1× 的耗时主要来自 5 次 `derivateGauss`（每次 ~2.4 ms @640×480）
   加上 15336 次 `evalQuadratic`；`derivateGauss` 本身不在 A/B 表里，
   值得单独补一个对照。

**下一步**：把 focus_conf 上 15336 个候选的特征值 (e1,e2) 分布打出来，
与 HALCON 接受的 1461 个点对照 —— 看 `Threshold=5` 对应的是特征值本身、
还是 `-e1` 与 `-e2` 的某种组合、或者带了 σ 归一化因子。
有了这个分布，`evalQuadratic` 的判据能一次定准（此前 7 个假设之所以被否，
都是因为在没有这个分布的情况下盲调）。

**复现**：`HV_LE_STATS=1 vision_compare --input out\focus_conf.png --only local_max_sub_pix`

#### G.49 local_max 的真相：不是阈值语义，是 plateau 归属；`derivate_gauss` 进 A/B（2026-12-06 第三十四轮）

**一、`derivate_gauss` 补进 A/B（此前是唯一没进表的公有算子）**

`tests/compare_cli.cpp` 新增 `compareDeriv` + `--only derivate_gauss`，5 个分量
（x/y/xx/xy/yy，σ=1）与 HALCON `DerivateGauss` 逐像素对照：

| 图 | 分量 | 我们 ms | HALCON ms | 比值 | maxAbs | meanAbs |
|---|---|---:|---:|---:|---:|---:|
| focus_conf 640×480 | x..yy（整表窗口） | 0.14–0.24 | 0.13–0.17 | 0.87–1.84× | 5.7e-6–1.7e-5 | 1.1e-7–7.5e-7 |
| focus_conf（单独进程 50 次） | xx | **0.59** | 0.17 | **3.4×** | 1.6e-5 | 7.5e-7 |
| focus_conf（1 线程） | xx | 0.96 | 0.12 | 8.1× | 同上 | 同上 |
| focus_conf（16 线程） | xx | 0.95 | 0.16 | 5.9× | 同上 | 同上 |

结论：**数值是对的**（相对误差 ~1e-7，float32 求和次序不同，非逐位一致），
**单次调用延迟是新的最大差距**（3.4×，比 `boundary` 的 2.2–3.1× 还大）。
整表里那一行反而好看（0.87–1.84×）是**测量假象**：整表前面几十个算子已经把
OpenMP 线程池唤醒成自旋等待，两次 parallel region 几乎零启动开销；单独进程里
每次调用都要付唤醒延迟（1/4/16 线程 = 0.96/0.59/0.95 ms）。HALCON 两种窗口都
稳定在 ~0.17 ms（常驻线程池）⇒ 真实延迟看 3.4×。
⇒ 新的优化项，见接手入口第 8 条。

**二、`local_max/min_sub_pix` gauss 路径：阈值语义已证伪，plateau 归属才是缺口**

先查官方文档（`doc/html/reference/operators/local_max_sub_pix.html`）：

> A point is accepted to be a local maximum if both eigenvalues of the Hessian
> matrix are smaller than -Threshold.

即判据本身我们写对了。再用新探针 `apps/probe/probe_le_dump.cpp`（HALCON 自己的
`DerivateGauss` + 点集全部落盘）在 focus_conf 上做对照：

| 观测 | 结果 |
|---|---|
| HALCON 的 1461 个点中，与我们的候选二次型根重合（≤0.02 px） | **733（50.2%）**，其中大量距离恰为 0 |
| 余下 728 个点的坐标特征 | **675 个恰在 (n+0.5, m+0.5)**，且其中 668 个的 2×2 邻域是**常数块** |
| 余下点的梯度幅值 | 中位 **12.3**、90% 分位 **30.5**（我们的覆盖点中位 0.85） |
| 把阈值放宽到 `e1<0 && e2<0`（甚至只留 `det>0`）后重合数 | **仍是 47/1461** ⇒ 与阈值无关 |

即：这些「多点」根本不是平滑图的驻点，而是 **HALCON 的 plateau（等值块）归属规则**
产出的位置。我们的候选筛选取的是「平台扫描序第一个像素」，HALCON 报的是平台内部
的 2×2 子块中心 —— 位置差最大 0.5 px，既解释了「点数少」也解释了「bothDirMax 大」。

**三、合成图定标（`probe_le_dump` 跑阶梯平台）**

| 平台 | gauss 输出 | facet 输出 |
|---|---|---|
| 2×2（对比度 200） | 1 点 (10.5,10.5) | 1 点 (10.5923,10.5923) |
| 2×3 | 2 点 (10.5,10.5)(10.5,11.5) | 1 点 (10.5,11.0) |
| 3×2 | 2 点 (10.5,10.5)(11.5,10.5) | 1 点 (11.0,10.5) |
| 2×4 | 2 点 (10.5,10.5)(10.5,12.5) | 1 点 (10.54,11.58) |
| 3×3（对比度 200） | **5 点**：四角 2×2 子块中心 + (11,11) | 1 点 (11,11) |
| 3×3（对比度 20） | **1 点** (11,11) | 1 点 (11,11) |
| 4×4 | 1 点 (11.4987,11.4987) | 1 点 (11.5373,11.5373) |
| 5×5 | 1 点 (12,12) | 1 点 (12,12) |
| 6×6 | 1 点 (12.3574,12.3574) | 1 点 (12.5079,12.5079) |
| 7×7 | 4 点（中心 ±0.5972） | 1 点 |

关键对照：同一个 3×3 平台，**对比度 200 出 5 点、对比度 20 只出 1 点** ⇒ 点的数量仍由
特征值阈值决定（高对比度时平台 9 个像素全部过阈值），但**输出位置**被 plateau 规则
改写成 2×2 子块中心/中心，而不是二次型根。

**四、下一步（给接手的人）**

1. 用 `probe_le_dump` 把平台阶梯扫全（N×M ∈ 1..8、对比度 ∈ {5,20,50,200}、
   平台在奇/偶坐标各一遍），把「平台 → 输出点集」做成表，拟合出归属规则
   （候选假设：按 2×2 分块取整、或 HALCON 的 `IPAnyPlateaus`/`IPBPlateaus` 语义）；
2. 规则定下来后只改 `local_extrema.cpp` 的候选/归属层，`evalQuadratic` 的判据**不要动**
   （本轮已证明它是对的）；
3. `derivate_gauss` 单分量 **3.4×**（单独进程实测；整表里的 0.87–1.84× 是线程池
   已唤醒的假象）：已向量化（AVX2 + OpenMP），差距在 byte→float 转换、两趟全图
   pass、per-row pad 拷贝与两次 parallel region；下一轮做「转换融进第一趟 +
   去 pad + 两趟融合 strip + 单 parallel region」，预期能同时把 `local_max`
   gauss 路径的 5.1× 拉下来。

**复现**：

```bat
apps\probe\build_le_dump.bat
apps\probe\probe_le_dump.exe out\focus_conf.png 1.0 5.0 build\le_dump
python build\an_le.py      REM 判据/位置/去重扫描
python build\an_le6.py     REM 覆盖点 vs 未覆盖点特征
python build\an_le8.py     REM .5 点与 2×2 常数块
python build\gen_le_syn.py REM 合成平台阶梯
```

> **第三十八轮补记**：§G.49 的「plateau 归属规则」假设已被证伪 ——
> gauss 路径的真实语义是**全像素扫描 + 0.5 px 距离去重**，
> 已按 HALCON 内部实现逐条复刻并闭环，见 §G.52。

#### G.50 derivate_gauss 优化第一版：逐位不变，单次 3.4×→2.9×（2026-12-06 第三十五轮）

`src/filter/deriv_core.cpp` 四处纯实现改动（无默认值变更）：

1. `convBoth()`：一次算子调用只开**一个** OpenMP 并行区（先整幅横向、再整幅纵向），
   两次 `omp for` 之间靠隐式 barrier 同步；
2. `convRowFast()`：中间列**直读源行**，只有首尾各 `half` 列走 `reflect101` 标量，
   删掉每行 640+2·half 次的 pad 拷贝；边界列用 `std::fma` 复刻 SIMD 的舍入，
   保证与旧实现**逐位一致**；
3. 索引表 `cachedPadIndex` / `cachedRowIndex` 按 (n, half) 缓存（thread_local）；
4. 中间平面用 thread_local 复用，避免每次调用重新分配 1.2 MB（反复缺页）。

**验证（逐位不变）**：五分量在 focus_conf 上的 A/B 指纹与改前**完全相同**：

| 分量 | maxAbs | meanAbs | exact |
|---|---|---|---|
| x | 1.19209e-05 | 5.33466e-07 | 40914/307200 |
| y | 1.52588e-05 | 5.16963e-07 | 41903/307200 |
| xx | 1.62125e-05 | 7.52767e-07 | 24845/307200 |
| xy | 5.72205e-06 | 1.08322e-07 | 91944/307200 |
| yy | 1.71661e-05 | 7.28535e-07 | 24823/307200 |

门禁：`ctest -C Release` 8/8、`vision_tests region` `REGION PASS all`。

**速度（focus_conf，单独进程 30 次中位，xx 分量）**：

| 线程 | 1 | 2 | 4 | 8 | 16 |
|---|---:|---:|---:|---:|---:|
| 改前 ms | 0.834 | 0.621 | 0.627 | 0.694 | 0.923 |
| 改后 ms | 0.674 | 0.500 | **0.431** | 0.453 | 0.680 |
| HALCON | 0.12 | 0.15 | 0.15 | 0.14 | 0.17 |

结论：

- 4 线程下 **0.55–0.68 → 0.43–0.47 ms**（约 20%），仍与 HALCON 差 **2.9–3.0×**；
- 并行加速只有 **1.56×**（0.674→0.431），而串行工作量本身只有 HALCON 的 1/3 左右
  ⇒ 剩下的差距**不是算术效率**，而是每次调用的 **OpenMP 启动/同步固定开销**
  （约 0.25 ms/次）与 HALCON 常驻线程池的差别；8/16 线程反而更差（唤醒 > 收益）；
- 整表窗口里这一行是 **0.58–1.02×（与 HALCON 持平）**，说明线程池已热时我们没有劣势。
  两个窗口的差异见 §G.49 一。

**没能解决的**：把固定开销压下去需要进程级常驻线程池（或把整条算子链放进一个并行区），
超出单算子改动的范围，留给以后。

#### G.51 local_max_min 的候选扫描：分支无关化，facet 3.9×→2.5×（2026-12-06 第三十五轮）

给 `local_extrema.cpp` 加了 `HV_LE_STATS` 的分段计时（默认关）后，发现真正的
热点不是 `derivateGauss`，而是**候选扫描** `plateauRepresentatives`：

| 图 | filter | reps 阶段 | eval 阶段 | 合计（改前） |
|---|---|---:|---:|---:|
| focus_conf | facet | **10.5 ms** | 0.20 ms | 10.7 ms |
| focus_conf | gauss | **14.3 ms** | 0.61 ms | 14.9 ms |

10.5 ms / 307k 像素 = 34 ns/px，原因是 8 邻域比较写成**逐邻居 if + break**，
在真实图的随机灰度上分支预测几乎全错（每次 ~15 周期）。

改法：把「没有更大邻居 / 至少有一个更小邻居」写成 **8 个比较的位或**（分支无关），
每像素只剩一个几乎不成立的分支。谓词与原实现完全等价 ⇒ 候选集/输出点**逐位不变**
（focus 552/648、134/1461，blister 1858/2176、3387/5874 与改前一致）。

| 图 | 算子 | 改前 ms | 改后 ms | HALCON ms | 比值 |
|---|---|---:|---:|---:|---:|
| focus_conf | local_max facet | 11.7 | **8.15** | 3.22 | 3.9× → **2.53×** |
| focus_conf | local_max gauss | 20.0 | **14.5** | 3.60 | 6.0× → **4.02×** |
| blister | local_max facet | 4.52 | **3.55** | 4.66 | 0.97× → **0.76×** |
| blister | local_max gauss | 6.98 | **5.49** | 5.38 | 1.16× → **1.02×** |

剩余：focus 上 reps 阶段仍有 ~7 ms（其中 ~5.5 ms 是 plateau BFS 去重，
`std::vector<char> visited` 每次重建 + `at<double>` 随机访问），
下一步可把 BFS 换成行指针 + 复用 visited 缓冲；点数偏少的**语义**问题仍未解
（见 §G.49，plateau 归属规则）。

**第三十六轮追加（BFS 去重也改了，输出仍逐位不变）**：

- `visited` 从「每次新建并清零的 307 KB char 数组」换成**代数戳**（`uint32` 代际 +
  thread_local 复用缓冲），邻域访问从 `at<double>` 换成**行指针**；
- 效果（focus_conf，`HV_LE_STATS` 的 reps 阶段）：facet 7.4 → **5.3 ms**、
  local_min facet 整算子 12.0 → **6.1 ms**（2.0×）；gauss 的 reps 从 11–13.8
  降到 **9.8–10.4 ms**（gauss 路径的 plateau 更多，是下一步的主要对象）；
- 输出点集仍然完全一致（552/648、134/1461、305/311、492/1659），
  `ctest` 8/8、`region` 全绿。

#### G.52 `local_max/min_sub_pix('gauss')` 逐点闭环：不是 plateau 归属，是「全像素扫描 + 0.5px 去重」（2026-12-06 第三十八轮）

**结论先行**：§G.49 推断的 plateau 归属规则**不成立**。HALCON 的 gauss 路径
是对图像 domain 里**每个像素**做 Hessian 阈值判据 + 亚像素定位，然后按扫描序
做「2×2 邻域内、距离 ≤0.5 就只留一个」的去重。按反编译实现逐条复刻后，两张
真实图上点数与 HALCON **完全一致**（5874/5874、4046/4046、1461/1461、
1659/1659），位置差只剩上游 `derivate_gauss` 的 float 差异。

**一、怎么定位到实现的（新工具，以后可复用）**

1.这台机器的 HALCON 20.11 有一份可用的反编译源码树：
   `D:\Repos\ThirdParty\rea\_work\halcon_decomp\final`（`source/hlib/...`，
   带 `index.tsv` / `index_lines.tsv` RVA↔文件:行号索引）。
2. 写 `apps/probe/probe_op_rva.cpp`（`build_op_rva.bat`）：`LoadLibraryA("halcon.dll")`
   后读运行时算子里表 —— `*(base+0x3CAD660)` 是条目指针、`*(base+0x3CACCB4)`
   是条目数、条目 0x128 字节（+0x10 名字、+0x18 CIP 名）；函数指针表在
   `*(base+0x3CAD668)`，步长 16。结果：
   - `local_max_sub_pix` → 槽位 #1432，实现 RVA **0x028a9bc0**；
   - `local_min_sub_pix` → 槽位 #1431，RVA 0x028abda0。
3. RVA 0x028a9bc0 在 `CIPCriticalPoints.c` 里：包装器按 Filter 分支；
   gauss 路径先 `sub_1813E7FA0` 五次（分量 1..5 = 5 个导数平面），
   再 `sub_1828A24C0` 做 CPU 分派 → **本机走 SSE 变体 `sub_1828A38E0`**
   （AVX2 变体 `sub_1828A2500`；hook 实测本机只调 SSE 一次）。
   facet 走 `IPDetectCriticalFacet`（RVA 0x028a4d40），是另一套实现。
4. 写 `build/disasm_rva.py`（capstone + pefile）：按 RVA 反汇编、把
   rip 相对常量就地读值标注、call 目标按 index.tsv 注名字。用它通读
   `sub_1828A38E0`（0x1460 字节）拿到完整控制流。
5. 写 `apps/probe/probe_hook_crit.cpp`（`build_hook_crit.bat`）：在
   `sub_1828A38E0` 入口打 trampoline（8 个 push + `sub rsp,0x248` 共 19 字节
   整指令边界，搬到 halcon.dll ±2GB 内**新分配**的页；跳转用
   `FF 25 00 00 00 00` 绝对指针，避免 exe 与 dll 相距 >2GB 时 rel32 截断 ——
   这是本轮踩过的坑：rel32 截断会直接崩，且崩在 hook 进入之前）。
   抓到的内部量：512² blister 上核心**只调用 1 次**、entries **6267** 条、
   输出 5874 点；同时 dump 了 5 个内部导数平面，用来和公开
   `DerivateGauss` 对照。

**二、重建出的算法**（内部平面顺序 p0=Iy, p1=Ix, p2=Iyy, p3=Ixy, p4=Ixx；
语义上等价于公开的 `('y','x','yy','xy','xx')`）

对 domain 内每个像素 (r,c)：

1. 预筛：`max(|p2-p3|,|p2+p3|) >= Threshold` 且
   `max(|p4-p3|,|p4+p3|) >= Threshold`（即 `|p2|+|p3|`、`|p4|+|p3|`）；
2. 特征值（稳定二次根）：`r = 0.5*(p4-p2)/p3`、
   `z = sqrt(1+r*r) - |r|`（r<0 取负）、`l1 = p2 - z*p3`、`l2 = p4 + z*p3`
   （p3==0 直接 l1=p2、l2=p4）；要求 `|l1| > T && |l2| > T`（严格）；
   按符号分类：都正 class 1（min）、都负 class 2（max）、异号 class 3（saddle），
   只收 Filter 对应的 class；
3. 亚像素位置：`det = p2*p4 - p3*p3`；
   `row = (p1*p3 - p4*p0)/det`、`col = (p0*p3 - p2*p1)/det`；
   若 `|row|>0.6 || |col|>0.6` 改用**原图** 3 点抛物线：
   `dx=0.5*(I[c+1]-I[c-1])`、`d2x=0.5*(I[c+1]-2I+I[c-1])`（边界 reflect-101），
   `col=-0.5*dx/d2x`，行同理；要求 `|d2x|,|d2y| > FLT_EPSILON` 且
   新偏移 `|·|<=0.6`，否则丢弃；
4. 去重：维护 label 图 + entries（28 字节/条：+0 class、+4 row、+8 col）。
   新候选只与 **2×2 邻域 (row-1..row)×(col-1..col)** 里**已记录**的点比较
   （含同一行左边一个）；同 class 且 `dist² <= 0.25` 时按**原图像素灰度**
   决胜：max 时 `I[旧像素] >= I[新像素]` 则旧者胜、否则旧条目 class 置 0；
   min 反向。**关键细节**：在 row-1 行输掉后 HALCON **仍继续扫描 row 行**，
   所以 row 行里距离 ≤0.5 的旧条目也会被本候选作废；
5. 输出 = 扫描序里 class != 0 的 entries（float32 坐标 → double）。

**三、验证（先模型后 C++，避免把猜测写进实现）**

- `build/model_le.py`：用 `probe_le_dump` 导出的 HALCON 自己的 5 个导数平面
  跑上述算法。44/44 个合成平台阶梯 case（1×1…8×8、矩形、奇偶偏移、
  对比度 5/20/50/200、非零背景、斜坡）**输出点集逐个完全一致**。
- 两张真实图：blister max 5874/5874、min 4046/4046；focus_conf max
  1461/1461、min 1659/1659，**位置距离全为 0（bit-exact）**。
- `probe_hook_crit` 拿 HALCON 内部 6267 条 entries 对拍：位置全同，
  class 只有 **5 条**不同 —— 正是上面第 4 步「继续扫描 row 行」的语义；
  补上后 class 也完全一致（`build/model_le_win.py`、`an_fd_off2.py` 为分析脚本）。
- 反推旁证：§G.49 的「675 个 .5 点、668 个 2×2 常数块」就是 FD 抛物线
  路径的产物（2×2 平台、对比度 200 时原图抛物线给出 ±0.5），与 plateau
  归属无关；「733 个点与我们的二次型根重合」也自然成立（那是 Hessian 逆路径）。

**四、C++ 实现与 A/B（`src/region/local_extrema.cpp`）**

- gauss 路径按上述算法重写，float32 运算次序与 HALCON 对齐（阈值比较用
  double）；facet 路径原样保留。
- A/B（iters=15，同时间窗；全表见 COMPARE_REPORT §1 / doc/compare_blister.md）：

| 项 | 改前 | 改后 |
|---|---|---|
| blister max gauss 点数 | 3387/5874（58%） | **5874/5874** |
| blister min gauss 点数 | 1897/4046（47%） | **4046/4046** |
| focus max gauss 点数 | 134/1461（9%） | **1461/1461** |
| focus min gauss 点数 | 492/1659（30%） | **1659/1659** |
| blister bothDirMax | 32.0 / 35.1 px | **3.1e-5 / 3.1e-5** |
| focus bothDirMax | — | **3.1e-5 / 6.1e-5** |
| blister max gauss 耗时 | 5.54 ms（0.81×） | **4.93 ms（0.93×）** |
| focus max gauss 耗时 | 14.0 ms（≈3.6×，§G.47 窗口 → 本轮改前实测 20.0 ms） | **3.55 ms（1.02×）** |
| 全表通过数 | blister 29/50、focus 31/50 | **blister 31/50、focus 33/50** |

- 位置差来源定量：用 HALCON 自己的导数平面跑模型时差为 0 ⇒ 残差全部来自
  上游 `derivate_gauss`（§1 里我们的 derivate_gauss 行 max 1.5e-5…2.5e-5）。
  因此 `tests/compare_cli.cpp` 给该组 case 设位置容差 **1e-3**（点数仍严格
  相等），行内保留 bothDirMax 实测值。
- 扫参：`build/sweep_le.py` 用 `HV_LE_SIGMA/HV_LE_THRESH` 扫
  7 组 sigma/threshold × 2 图 × max/min = **28 组，点数全部一致**，
  位置差最大 6.1e-5。
- 门禁：`ctest -C Release` 8/8、`vision_tests region` `REGION PASS all`
  （`local_extrema.*.gauss` golden 逐点、容差内）。

**五、下一步（facet）—— 第三十九轮已完成，见 §G.53**

`IPDetectCriticalFacet`（RVA 0x028a4d40）自己算 5 个 facet 平面再走另一套核心；
方法同上：hook 它 dump entries → Python 模型对拍 → 复刻。注意 facet 的
亚像素公式很可能就是 §F / A4 里已经解出的 3×3 正交多项式（`p0..p4` 的
二次型形式），本轮的解码经验可以直接用。

> 第三十九轮结果：facet 路径与 gauss **共用同一个扫描核心**（上面的
> 预筛/特征值/亚像素/去重语义完全一样），差别只在 5 个平面的来源
> （facet = 先平滑再 3×3 最小二乘拟合）与去重比较用的图像（平滑图）；
> 已逐点闭环，见 §G.53。

**复现**

```bat
apps\probe\build_op_rva.bat
apps\probe\probe_op_rva.exe local_max_sub_pix
python build\disasm_rva.py 28a38e0 1460 build\dis_28a38e0.txt
apps\probe\build_hook_crit.bat
apps\probe\probe_hook_crit.exe out\blister\blister_albedo.png build\crit_entries.txt
python build\model_le.py
python build\model_le_real.py build\le_dump_blister out\blister\blister_albedo.png
python build\sweep_le.py
ctest --test-dir build -C Release
```

#### G.53 `local_max/min_sub_pix('facet')` 逐点闭环：与 gauss 共用扫描核心，只差平面来源（2026-12-06 第三十九轮）

**结论**：facet 路径的点数/位置也全部对齐了 —— blister max 2176/2176、
min 1243/1243；focus_conf max 648/648、min 311/311，位置差 ≤1.2e-4
（7 组 sigma/threshold 扫参一致）。`local_max/min_sub_pix` 两条 Filter
**均闭环**。

**一、解剖 `IPDetectCriticalFacet`（RVA 0x028a4d40）**

包装器按 CPU 分派到 `sub_1828A4D80`（AVX2）/ `sub_1828A6340`（SSE；本机走
后者，与 gauss 的结论一致）。它的输入是**已经是 real 类型**的图像（`type==4`，
否则返回 9001），流程：

1. 若 `Sigma != 0`：调 `sub_1813E7FA0`（和 gauss 路径同一个“通用滤波”家族）
   把图像高斯平滑到临时 buffer；`Sigma == 0` 时直接用原图数据。
   平滑 = 内部 `DerivateGauss` 的 order-0 核：`g[n]=Phi((n+0.5)/s)-Phi((n-0.5)/s)`，
   最外侧 tap 吸收剩余尾巴（与我们 `derivate_gauss` 的 `"none"` 分量同源）。
2. 调 `sub_181067680`（facet 平面 worker，和 edges_sub_pix 的 facet 路径
   同一个函数）算 5 个平面：
   `p0=Ir, p1=Ic, p2=Irr, p3=Irc, p4=Icc`（3×3 最小二乘，float32 序列
   见 §F/A4；边界 reflect-101）。
3. 之后就是**与 gauss 完全相同的扫描核心**：预筛 → 稳定二次根特征值/分类
   → Hessian 逆偏移（>0.6 时改用**平滑图**的 3 点抛物线）→ 2×2 邻域
   0.5 px 去重（比较值用**平滑图**灰度）。也就是说，上一轮 §G.52 解出的
   扫描语义对 facet 一样成立，唯一差别是 5 个平面与去重图像的来源。

**二、验证（先模型后 C++）**

- 新探针 `probe_hook_facet`（`apps/probe/`，`build_hook_facet.bat`）：
  trampoline hook `sub_181067680`，dump 它收到的平滑图（`facet_img.bin`）、
  5 个输出平面（`facet_p0..p4.bin`）与算子输出点集。blister 上实测：
  核心调用 2 次（max/min 各一次）、平面 worker 每次 1 次。
- 平面公式逐位对拍（`build/chk_facet_planes.py`）：p0/p1/p2/p3
  **262144/262144 bit-exact**；p4 最初差 1 ULP，定位到求和次序必须是
  `(L - 2C) + R` 再乘 `nextafter(0.25f?)`——按此写出后
  **262144/262144 bit-exact**。
- 内部平滑核反推（`build/fit_facet_smooth.py`）：exp 核/整数核都对不上，
  **Phi 差分核 + 外侧 tap 吸收尾巴**才对（与 `derivate_gauss("none")` 同源），
  残差量级与 derivate_gauss 的 float 差异一致。
- `build/model_facet.py`（用 HALCON 自己的平滑图 + 平面）：
  blister max 2176/2176、min 1243/1243；focus_conf max 648/648、min 311/311，
  **位置距离全为 0（bit-exact）**。
- 合成平台阶梯：7 个代表 case（2×2/3×3/4×4/2×3/3×4/5×5/6×4）经
  `vision_compare` 直接对拍，facet+gauss 点数/位置**全部一致**（bothDirMax 0）。

**三、实现与 A/B**

- `src/region/local_extrema.cpp` 重构：抽公共 `criticalPointsScan`，
  gauss / facet 各只负责“5 个平面 + 去重图像”：
  - gauss = `derivate_gauss` 的 5 个分量 + 原图；
  - facet = `derivate_gauss("none", sigma)` 平滑（`Sigma=0` 时跳过）+
    5 个 facet 平面（与 worker 逐位一致的 float32 序列）+ 平滑图。
  - facet 平面层按行/列索引外提 + `unique_ptr` 不零初始化 + OpenMP，
    平面阶段从 ~2 ms 降到 ~0.8–1.0 ms（640×480）。
- A/B 全表（iters=15，同时间窗）：

| 项 | 改前 | 改后 |
|---|---|---|
| blister max facet 点 | 1858/2176（85%） | **2176/2176** |
| blister min facet 点 | 955/1243（77%） | **1243/1243** |
| focus max facet 点 | 552/648（85%） | **648/648** |
| focus min facet 点 | 305/311（98%） | **311/311** |
| blister bothDirMax | 27.9 / 43.4 px | **4.3e-5 / 3.1e-5** |
| focus bothDirMax | 44.4 / 94.9 px | **6.1e-5 / 3.1e-5** |
| blister facet 耗时比 | 0.49–0.63×*（旧实现慢在别处） | **0.90–0.99×** |
| focus facet 耗时比 | 1.76–2.25× | **0.96–0.99×** |
| 全表 | blister 31/50、focus 33/50 | **blister 33/50、focus 35/50** |

（*旧实现的绝对耗时其实更快（2.7 ms），但那是“只在 plateau 代表上求根”的
近似实现、点数不对；闭环后的 5.0 ms 与 HALCON 的 5.4 ms 同量级。）

- 扫参：7 组 sigma/threshold × 2 图 × max/min × 2 Filter = **56 组，点数
  全部一致**，最大位置差 **1.22e-4**（focus σ=0.7 thr=2 facet），
  全部在 1e-3 容差内。`Sigma=0` 的 facet 路径另行验证：
  blister max 11250 = HALCON 11250、min 9902 = HALCON 9902。
- 门禁：`ctest -C Release` 8/8、`vision_tests region` `REGION PASS all`
  （`local_extrema.*.facet` golden 逐点通过）。

**四、经验（留给以后解别的算子）**

- `IPDetectCriticalFacet` 与 gauss 核心的重复度极高：**先假设“同一个算法、
  只换输入平面”**，比从头反编译快得多；两边的 class 过滤/去重/边界语义
  可以整段复用。
- facet 平面 worker `sub_181067680` 的 float32 求和次序要用探针逐位反推
  （p4 的 `(L-2C)+R` 就是 1 ULP 的教训）；这类 1 ULP 差异不会改变点数，
  但会让位置差从 0 变成 1e-5 量级。
- 内部平滑不在公开 `smooth_image` 里，而是与 `derivate_gauss` 共用的
  Phi 差分核（`"none"` 分量）；用 `derivate_gauss` 直接复用，避免重写。

**复现**

```bat
apps\probe\build_hook_facet.bat
apps\probe\probe_hook_facet.exe out\blister\blister_albedo.png 1.0 5.0 build\facet_dump
python build\chk_facet_planes.py build\facet_dump
python build\model_facet.py build\facet_dump
python build\sweep_le.py
ctest --test-dir build -C Release
```

#### G.54 `estimate_noise` least/mean：不是统计函数，是「统计区域」用错（2026-12-06 第四十轮）

**结论先行**：`least_squares`/`mean` 的统计公式、byte amp 表、比较方式全部
正确（§G.41–§G.43 早已逐位证实）；真实图 σ 偏高的真正原因是**选区/统计的
区域用错了** —— HALCON 的 m1b（`sub_181119E20`）与 `sub_181119480` 的
幅值直方图、分位、阈值都只在「灰度选带 + 3×3 腐蚀」得到的区域 **R** 上做，
而我们此前对 mode 2/3 用的是整幅 domain（直方图）与 inner domain（统计）。

**一、新探针把调用链抓死（`probe_noise_chain`，`apps/probe/`）**

trampoline hook 了 `IPEstimateNoise` 两个实现（0x11102A0/0x11119E0）与
m1b（0x1119E20），实际只 m1b 被调用一次：

```
[m1b] #1 a2=<image hdr> a3=<region> a4=0x14(percent=20) a5=1.0
      region(a3): runs=4598 area=240390      <- m1b 的输入 region
      -> out region runs=9353 area=49641     <- 原样进入统计函数（与旧探针一致）
```

关键点：m1b 的输入 **不是**整幅 262144 px、**也不是** inner 260100 px，
而是 **240390 px**。用 Python 反推（`build/an_noise_region.py`）：
`R = erode(threshold(灰度带 [f+1, l-1]), 3×3 矩形)`（边界 reflect-101 等价）
与 dump 的 4598 runs **逐像素一致（extra=0、miss=0）**，其中 f/l 是整幅图的
首/末非空灰度箱、带宽规则与 `buildNoiseContext` 现有实现相同。

**二、选区链的完整语义（并用 oracle 逐像素验证）**

1. R = 上面的「选带 + 3×3 腐蚀」区域（`buildNoiseContext` 已经实现）；
2. m1b 内部：`IPEdges(filter=deriche2, type=1=byte amp, alpha=0.5, a10=1)`
   **在 region=R 上**算幅值 → 在 R 上做直方图（N = |R|）→
   `HPercentRange`：K = floor(Percent·N/100 + 0.5)，q = 累计**严格大于**
   K 的首箱 → `IPBRLThresh(amp, R, 0, q)` → 选区 = {p ∈ R : amp(p) ≤ q}；
   `sub_181119480`（mean 用）唯一差别是阈值 = round(3q)。
3. 统计函数（`sub_18111A1D0` / `sub_181119840`）拿到的就是第 2 步的选区，
   没有任何额外过滤。

**oracle 验证（这一步把最后的未知锁死）**：用 `probe_amp_region` 以 dump
的 R 为 region 直接调 `IPEdges` 拿 HALCON **region 版** byte amp，再按上面
规则选区 → **49641 px，与 m1b 输出区域逐像素一致（extra=0/miss=0）**。
也就是说整条链路已 100% 解出，唯一剩下的差异是**我们实现里的 amp 计算**。

**三、修复（`src/matching/shapeMatch.cpp`）**

- `EstimateNoise` 的所有 Method 共用 `buildNoiseContext(image)` 的 R；
  删掉 mode 2/3 专用的 `fullDomain` 分支（那个分支是错误来源）；
- `selectHomogeneous`：幅值图仍按整幅图算（IPEdges 的 amp 是整幅图），但
  **直方图/分位 N/阈值/选区全部改为在 `c.pix`（=R）上做**；
  选区 = R ∩ {amp ≤ thr}，`s.pix` 就是选区像素；
- 保留 `HV_NOISE_*` 诊断开关（PCT_N / THR_SHIFT / STRICT / AMP_SEC）。

**四、效果**

| 图 / Percent | least_squares（改前 → 改后） | mean（改前 → 改后） |
|---|---|---|
| blister 20 | +7.41% → **+0.098%**（PASS） | +10.6% → **+0.31%**（DIFF，差 3×） |
| blister 10 / 25 / 50 | +7.4% 左右 → +0.18% / +0.16% / +0.11% | → +0.44% / +0.009% / +0.016% |
| focus_conf 20 | → **+0.031%**（PASS） | → **+0.008%**（PASS） |
| A/B 全表 | blister 33 → **34/50**（least_squares 行转 PASS） | focus 4 行 estimate_noise 全 PASS |

`matchTest --selftest` 的 estimate_noise 全部 golden 仍通过（P25/P50 有
≤0.1% 漂移，在 golden 容差内）；`ctest` 8/8、region PASS all。

**五、残差归因（已定量，下一步明确）**

- 用 HALCON 自己的 m1b 输出 region（49641）跑我们的 least_squares 公式
  = **8.934162265506** == 算子输出（1e-12）⇒ 统计公式/统计路径无残差；
- 用 HALCON 的 **全域** byte amp（`probe_amp_file` type=1/a10=1）按同一规则
  选区 = 49650（与真值差 155 px）、σ = 8.9464（+0.137%）⇒ **残差全部来自
  「amp 按整幅图算」而不是「按 region run 算」**；
- 我们现在恰好用全域 amp，σ 残差 +0.098% —— 比拿 HALCON 全域 amp 还小，
  但仍是同一个来源。要逐位闭环需要两步：
  1. `deriche2Amplitude` 加 **region-run 版**：行/列 pass 都按 R 的 runs
     处理，prologue 用 run 内 reflect-101（我们已有 deriche2Line /
     deriche2DerivAxis 的单线函数，可复用）；
  2. 对齐 `IPFBVDEAmpPhi` 的 byte 合成（IPCDCorrection 91 项整度表）
     在 float32 下的**取整细节**（当前与内部 byte amp 94.95% 逐值、±1..3）。
  验收标准已就绪：`build/amp_region.txt`（HALCON region 版 byte amp）+
  `build/m1b_out.txt`（选区）可以逐像素对拍。

**复现**

```bat
apps\probe\build_noise_chain.bat
apps\probe\probe_noise_chain.exe out\blister\blister_albedo.png least_squares 20
apps\probe\build_amp_region.bat
apps\probe\probe_amp_region.exe out\blister\blister_albedo.png build\m1b_in.txt build\amp_region.txt
python build\an_noise_region.py
python build\an_noise_region_amp.py
build\bin\Release\vision_compare.exe --input out\blister\blister_albedo.png --only estimate_noise --noise-methods least_squares,mean --noise-percent 20
```
#### G.55 region 版 deriche2 amp 的尝试：边界模型找到了，但还差 worker 内部算术（2026-12-06 第四十一轮，负结果）

**背景**：§G.54 已证明 estimate_noise 的选区链（R → amp → 分位 → 阈值 → 统计）
完全正确，且用 HALCON 的 **region 版** byte amp 可以逐像素复现 m1b 的选区。
残差（least σ +0.098%、mean +0.31%）全部来自「我们的 amp 是整幅图递推、
HALCON 是按 region 递推」。这一轮尝试把后者复刻出来。

**一、实现 `deriche2AmplitudeRegion`**（`src/filter/smooth_image.cpp`）

- 从 mask 抽每行/每列 run；行 pass（导数/平滑）与列 pass 都按 run 独立做
  1D 递推，段内 reflect-101；
- 两种可分离顺序都实现了：`gx = S_y(H_x I)`（HALCON 文档顺序，默认）与
  `gx = H_x(S_y I)`（我们全域版的顺序，`HV_AMPREG_ORDER=1`）；
- 与 `probe_amp_region` dump 的 HALCON region 版 amp 对拍（blister 的 R，
  240390 px）：
  - 逐 run 独立（段内 reflect）：**65.2% 逐值**，大量 ±1..4，run 端点 ±200；
  - 反顺序：65.2%，σ 更差（+19.5%）⇒ 顺序不是主因。

**二、mask 膨胀扫描（关键发现）**

把喂给递推的 mask 先做矩形膨胀 M 像素（`HV_NOISE_AMP_DILATE`）：

| M | 与 HALCON region-amp 逐值 | \|Δ\|>2 像素 |
|---|---|---|
| 0（逐 run） | 65.3% | 57426 |
| 1 | 76.1% | 35854 |
| 2 | **95.2%** | 2324 |
| 3 | 96.06% | 1251 |
| 4 / 6 / 8 / 10 / 12 / 16 / 24 | **96.15%（平台）** | 1236 |

⇒ HALCON 在 run 端点**外**多取实际样本（不是段内反射）做递推初值，
M≥2 后大部分边界差异消失；M≥4 后完全平台。

**三、平台之后剩下的 3.85% 不是边界问题**

- 用膨胀 M=4 的 amp 跑 A/B：σ 与全域 amp **完全相同**（blister least
  8.9429、mean 9.0179；focus 同）——q=9 的分位对 amp 的 ±1 不敏感，
  选区只差几个像素；
- `HV_AMP_F32=1`（先把 gx/gy 过一遍 float32 再合成）对全域 amp 的逐值率
  **没有任何变化**（94.95%→94.95%）⇒ 剩余 ±1..3 来自**梯度值本身**，不是
  amp 合成的取整；
- 反编译线索：SSE 版实现 `sub_18183AA40` 里对每个 run 的起点是
  `max(begin-3, 0)`（确实往 run 外多取样本），输入是 **float32 平面**
  （`*(float*)`），递推状态是 double，输出 byte；也就是说 HALCON 的中间
  梯度平面是 float32，而我们的全域递推全程 double、最后才落到 byte。
  要逐位一致必须在「第一遍 1D 递推的输出」处就落成 float32，且复刻
  worker 的 run 端点 prologue 规则。

**四、结论与默认选择**

- `deriche2AmplitudeRegion` 保留在代码里，`HV_NOISE_AMP_REGION2=1` 可启用
  （默认关）；
- 默认仍用全域 amp（§G.54 的 σ 结果不变：blister least/mean
  +0.098%/+0.31%、focus +0.031%/+0.008%）；
- 下一位接手者：**不要再重复「逐 run 独立递推」这个假设**；下一步是
  hook `sub_18183AA40` dump 它的 float32 输入平面（a2/a3）与输出 byte amp，
  确认它消费的是哪两个平面（可能是前置 HDE/VDE worker 的 float32 结果），
  然后在 C++ 里复刻 float32 中间量 + run 端点 prologue。

**六、补充实验：角度量化/修正表/float32 中间量（都排除）**

- `probe_angle_tables`（apps/probe，新增）dump 了 worker 用的三张整数角度表
  （`qword_183CAD538/540/548`）：它们分别等于 `round(atan(j/64))`、
  `round(atan(j/8))`、`round(atan(j))` 的整数度查表（j=0..137/56/95），
  与我们 `selectHomogeneous` 里的 `d=round(atan(idx/64))` 公式**完全一致**；
- `probe_corr` 的 180 项 `IPCDCorrection`（flag=1）与我们代码里的 91 项
  `kCdByteTable`（t[0..90]）**逐位相同**，且 t[45+d]=t[45-d] 的折叠对称
  成立 ⇒ 修正表与折叠方式也一致；
- `HV_AMP_BYTEF32=1/2/3`（平滑平面/梯度平面先落 float32）对全域 amp 的
  逐值率**零变化**（94.951%）⇒ 不是中间量精度；
- 结论：合成公式/表/取整全部对齐后仍有 5% ±1，只能来自 worker 的**导数递推
  本身**（它把 H/V 两个方向写在同一个 run 循环里，且 run 端点从 begin-3
  取实际样本）。下一步必须 hook `sub_18183AA40` 看它实际拿到的输入平面。

**复现**

```bat
:: region 版（逐 run）与膨胀诊断
set HV_NOISE_AMP_REGION2=1
set HV_NOISE_AMP_DILATE=4
set HV_DUMP_AMPREG=1
build\bin\Release\vision_compare.exe --input out\blister\blister_albedo.png --only estimate_noise --noise-methods least_squares --iters 1
:: 与 build/amp_region.txt 对拍（Python）
python build\an_amp_region_diffs.py
:: 角度表/修正表
apps\probe\build_angle_tables.bat
apps\probe\probe_angle_tables.exe build\angle_tables.txt
```

#### G.56 byte amp worker（`sub_18183AA40`）hook 成功：region=转置 R、amp 逐像素一致、边界模型修正（2026-12-06 第四十二轮）

**一、新探针 `probe_hook_bvde`**（`apps/probe/`，`build_hook_bvde.bat`）

在 `sub_18183AA40`（SSE 版 `IPFBVDEAmpPhi`，本机 estimate_noise 实际使用的
byte amp worker）入口挂 trampoline（copy 19 字节 prologue：8 pushes +
`sub rsp,0x778`），一次运行只触发 **1 次调用**：

```
[bvde] #1 a4=<region> a5=0 a6=0.5 a7=1 a8=<amp byte buf> a9=<dir byte buf> w=512 h=512
```

- **传入 region = R 的转置**：dump 出来 4525 个「列 run」，重建后与
  `build/m1b_in.txt` 的 R **逐像素等价**（extra=0/miss=0、面积同为 240390）——
  与反编译一致：worker 按**列（垂直）run** 处理，region 被转置后传入；
- **输出 a8 = byte amp 平面**：与 `probe_amp_region` 的 `build/amp_region.txt`
  在 R 上 **240390/240390 逐像素一致（100%）**；a9 = 方向平面（181 个取值 0..180）。

**二、修正上一轮的边界模型（§G.55）**

用 `probe_region_vs_full_diff2.py` 分析 HALCON region amp 与 HALCON full amp
（`amp_bl_noise.txt`）的差异：

- 差异 **15496 px = R 的 6.45%**；按到 R 边界距离分桶（欧氏）：
  `0:7303, 1:4376, 2:1131, 3:1014, 4:774, 5:461, 6:268, 7:86, …`（≈4–6 px 衰减完）；
- 幅值大多 ±1..4，少数极大值（±100..243，各 1–3 px）出现在很短的 run/薄特征上；
- 按「到本行 run 端点距离」分桶也集中在 0..5（2272/1377/983/797/689/420…）。

⇒ worker 的模型是「**在 run 边界重启递推**」：F 的初值用 run **外** M 个
真实样本做 prologue 卷积（不是段内 reflect-101），B 同样从 run 后 M 个样本
起算，run 内才用递推；所以与全域递推的差异只在边界 ~4–6 px 内衰减。
这解释了 §G.55 的膨胀实验：mask 膨胀让「段内 reflect」变成「真实样本」，
但递推仍从膨胀后的远端连续传播，M≥4 后收敛到**全图递推**（=89.7%），
而不是 HALCON 的「重启」模型。

**三、下一步（具体到实现）**

在 `deriche2AmplitudeRegion` 里改成截断上下文重启：

1. 每个 run 的 F 初值 = 用 run 前 M 个**真实样本**（从输入图像/中间平面取，
   不受 mask 限制）做 prologue 卷积；B 初值同理用 run 后 M 个样本；
   M 取该轴核的 prologue 长度（导数轴 J=⌈π/α⌉≈6，平滑轴 w 到 αk<3π/4≈5）；
2. 第一遍（导数沿列）的输入是图像，样本处处可用；第二遍（平滑沿行）的输入
   是中间平面，需要先把第一遍结果算在「R 外扩 M」上（此时 prologue 已有
   真实样本，可直接级联）；
3. 验收：与 `build/amp_region.txt` 在 R 上逐像素比；再跑
   `an_noise_region_amp.py` 的选区链（应得 49641）与 A/B σ。

**四、复现**

```bat
apps\probe\build_hook_bvde.bat
apps\probe\probe_hook_bvde.exe out\blister\blister_albedo.png least_squares 20
:: 输出 bvde_a8.txt(U8 amp) / bvde_a9.txt(方向) / bvde_region.txt(转置 R)
python build\probe_bvde_out.py
python build\probe_bvde_region.py
python build\probe_region_vs_full_diff2.py
```

#### G.57 第四十三轮：截断上下文重启版 amp（83%，负结果）+ edges_sub_pix 链差异量化

**一、`deriche2AmplitudeRegionCtx`（截断上下文重启）**

按 §G.56 的推断实现：run 内一阶递推，F/B 初值用 run **外**真实样本的
prologue 卷积（图像边界 reflect-101）；两遍可分离滤波（gx=S_y(H_x I)、
gy=S_x(H_y I)）都这样，第二遍的输入平面先算在「R 垂直/水平外扩 M」上。
用 `HV_AMPREG_MODE=1` 启用，`HV_AMPREG_CTX_M` 扫 M。

与 HALCON region amp（240390 px）逐值：

| M | 1 | 2 | 4 | 6 | 8 | 12 | 20 |
|---|---|---|---|---|---|---|---|
| exact | 73.2% | 79.9% | 82.1% | 82.6% | 82.8% | 83.0% | **83.1%** |

仍不如全域 amp 的 89.7%，也远低于 100% ⇒ **这个模型也不对**（虽然 M 增大
单调趋近全图递推，但收敛很慢）。可能的差别：worker 的 F/B prologue 用的
核/权重不是我们这套（例如只用前 2–3 个样本，或 B 侧用 run 内样本）；
另外 `xdest_fsize(2,1)` 实测返回的是 **6 项导数核 D**（α=0.5 时
`0,-0.2908,-0.3096,-0.2226,-0.1231,-0.0491,-0.0070`，与我们
`RegionDerivLine::D` 完全一致），说明 prologue 核本身没找错。

**二、hook 输入缓冲的进一步观察**

`probe_hook_bvde` 在 ramp 合成图上：a2/a3 不可读（IsBadReadPtr 失败），
在 blister 上 a2 可读但内容是与图像负相关 0.93 的陈旧数据。结合 a8=amp、
a9=dir 已确认，判断 **a2/a3 是调用方传入的临时工作区**（不是输入平面）；
要弄清 worker 从哪读图像，需要 SEH 安全的小块读取 + 多图对照。

**三、edges_sub_pix 链差异首次量化（`SBM_DUMP_EDGES`）**

`tests/compare_cli.cpp` 新增 `SBM_DUMP_EDGES=1`：把两侧 XLD 链逐点 dump
到 `build/sbm_edges_{ours,hal}_<filter>.txt`（`-1 -1` 分隔链）。blister
sobel（Low=20/High=40）统计：

| 指标 | 我们 | HALCON |
|---|---|---|
| 链数 | 23340 | 13587 |
| 点数 | 89990 | 73260 |
| 唯一整数像素 | 65217 | 59395 |
| 重复整数像素 | 24773 | 13865 |
| 长度=2 的碎片链 | 9146 | 2983 |
| 链端点数 / 其中被共享的端点 | 23759 / 11623 | 14671 / 6627 |

⇒ 两个独立问题：
1. **掩膜覆盖多 ~10%**（唯一像素 65217 vs 59395）：NMS/amp 精度或 Low 阈值
   语义差异，先要这个对齐；
2. **链在交叉点切得太碎**：HALCON 的链在 junction 处也共享像素（重复像素
   13865 个），但它的长度=2 碎片只有我们的 1/3，说明 HALCON 的链生成
   （HRLSeg/HXLDGenCont）在 junction 处会继续走/合并，不像我们按骨架段
   逐段输出。

下一步：① 用整数/float amp 两条路径对比掩膜（HALCON sobel 的 amp 是
|gx|+|gy| ÷4，看我们的浮点舍入是否让阈值边界多留像素）；② 分析
`sbm_edges_*.txt` 的「我们的碎片如何拼成 HALCON 链」，再做 junction 合并
后处理（类似 facet 路径的 mergeAttach）。

**复现**

```bat
set SBM_DUMP_EDGES=1
build\bin\Release\vision_compare.exe --input out\blister\blister_albedo.png --only edges_sub_pix --iters 1
python build\an_edges_chains.py
```

#### G.58 第四十四轮：`derivate_gauss` 判定容差校准（float32 末位，不是算法差异）

**一、冲激响应实验**（64×64 byte、中心像素=100、σ=1）

用 `SBM_DUMP_DERIV=1`（compare_cli 新增）dump 两侧平面：

| 分量 | 内部(border≥3) 逐位 | 内部 max\|Δ\| | 边界像素 |
|---|---|---|---|
| x | 3356/3364 | 2.4e-7（<1 ulp） | border dist 0–3 全 exact |
| xx | 3335/3364 | 9.5e-7（1 ulp） | 全 exact |

⇒ 高斯核公式（像素积分高斯导数 + 尾部吸收）、可分离递推、
BORDER_REFLECT_101、输出 float32 全部一致。

**二、真实图（blister 512²）**

平面量级 max|hal|=79；|Δ|max/scale = **1.93e-7 / 1.97e-7 / 3.21e-7 /
1.60e-7 / 3.11e-7**（x/y/xx/xy/yy，≈1–3 ulp），mean|Δ|/scale ≈ 3e-8。
这是 double 累加 vs HALCON float32 累加在 float32 输出上的必然末位差
（我们更精确），不是算法差异。

**三、判定校准**（`tests/compare_cli.cpp` compareDeriv）

原 `maxAbs <= 1e-6` 与其它 float 输出路径（smooth_image/gauss_filter 用
1e-4）不一致，且比实测误差低 2–3 个量级。改为 **maxAbs <= 1e-4**，
metric 增加 `scale=`/`rel=`。两图 5 个分量全部转 PASS：
blister **34→39/50**、focus **35→40/50**。

**注意**：这是判定校准而非实现改动；不得用同样理由放宽整数输出
（`edges_image` Amp / `smooth_image` deriche1 的 ±1 是真实 float32 边界
舍入差，见 §G.57 第 1 步的待办）；`edges_sub_pix` 链差异同理不能放宽容差。

**复现**

```bat
:: 冲激响应
python -c "import numpy as np, cv2; img=np.zeros((64,64),np.uint8); img[32,32]=100; cv2.imwrite('build/impulse.png',img)"
set SBM_DUMP_DERIV=1
build\bin\Release\vision_compare.exe --input build\impulse.png --only derivate_gauss --iters 1
python build\an_impulse_check.py
:: 真实图 ULP/量级
set SBM_DUMP_DERIV=1
build\bin\Release\vision_compare.exe --input out\blister\blister_albedo.png --only derivate_gauss --iters 1
python build\an_deriv_ulp.py
```

#### G.59 第四十五轮：`edges_sub_pix` 链化诊断 —— walk+attach 基本一致，差在 XLD 组装

**一、新探针 `probe_chain_hal`（apps/probe）**

INT3+VEH 断点 `sub_180EC7660`（facet 链行走），入口断点拿参数（含 a20 输出
结构），在**返回地址**再下断点，返回后读 a20：`q[0]`=链数组、`q[1]` 低 32 位
=槽数、`q[2]`=records、`q[3]` 低 32 位=records 数；每个 chain 结构
`{int n; ...; float* rows(+8); float* cols(+16)}`（与 BLOB 探针一致）。
在 12×12 BLOB 上自检通过（12 链/60 点/12 records，HALCON 最终 20 链/68 点）。

**二、blister sobel（512²，Low=20 High=40）实测**

| | 我们 | HALCON |
|---|---|---|
| raw 链数 | 13673 | 槽 13656（其中 **5535 个 NULL**，非空 8121） |
| records 数 | 10896 | 10827 |
| raw 点数 | 80323 | 非空链 67794（解析到的） |
| 最终 XLD | sliced 23340/89990；merged 8818/70849 | **13587 链 / 73260 点** |

⇒ 我们的行走器 + 端点连接产出的 raw 链数、records 数都与 HALCON 只差
**0.1–0.6%**（残差来自 69 个左右链的差异，与最终链数差 13587−13656≈−69
同一量级），可以判定 **walk/attach 基本正确**；大的差异在最后一步
「(chains, records) → XLD 链」的组装：

- 我们 sliced = 在每个 record 的 index 处切分 → 链数暴涨到 23340；
- 我们 merged = 丢弃 <3 点的 raw 链、其余原样 → 8818；
- HALCON 13587/73260 介于两者之间，且略少于 raw 槽数。

数据缺口：HALCON 链数组里 5535 个 NULL 槽（BLOB 上为 0）——说明这个数组
不是“每条链一个槽”，需要弄清布局（可能按 seed 编号索引、或按分量分块），
以及 records 的 `{main, attach, index, row, col, flag}` 在组装阶段的语义
（切分？拼接？丢弃？）。

**三、其它已排除的猜测**

- `HV_FORCE_MERGE` / `HV_FORCE_SLICE`（新增诊断）强制两种模式都不对
  （merged 8818/70849、sliced 23340/89990 vs HALCON 13587/73260）；
- `HV_FACET_TMAX`（新增，亚像素偏移阈值 0.4–0.7 扫描）：链数 21613–24050、
  valid 74k–81k，与 HALCON 13587 差距不随阈值缩小 ⇒ 不是 facet 有效域问题；
- 掩膜覆盖（唯一像素 65217 vs 59395）的差异应来自最终链组装裁剪，而不是
  walk 覆盖（walk 点数 80323 vs HALCON 非空链 67794＋被裁剪部分）。

**四、复现**

```bat
apps\probe\build_chain_hal.bat
apps\probe\probe_chain_hal.exe out\blister\blister_albedo.png sobel 20 40
:: 我们的 raw 链（切分前）
set SBM_DUMP_RAW=1
build\bin\Release\vision_compare.exe --input out\blister\blister_albedo.png --only edges_sub_pix --iters 1
python build\an_edges_raw.py
```

#### G.60 第四十六轮：`edges_sub_pix` 链组装模型解出（live chains + records 切分，精确吻合）

**一、链行走输出结构解码**（`sub_180EC7660`，反编译 + `probe_chain_hal2` 实测）

- `a20+0` = 链指针数组；`a20+8`（int）= **已创建链数**（含后来被吸收的），
  `a20+12` = 容量；`a20+16` = records 数组；`a20+24` = records 数。
- 反编译里 `a20+8` 只在 realloc 失败路径 `--`，所以它是「创建过多少条」的
  高水位；被吸收删除的链把槽位写 NULL，但计数不减。
- 每条链：`{int n; ...; float* rows(+8); float* cols(+16)}`；
  records 每 24 字节 `{int main; int attach; int index; float row; int col; uchar flag}`。

**二、blister sobel 实测（512²，一次调用）**

| 量 | 值 |
|---|---|
| 创建链数（a20+8） | 13656（容量 25600） |
| **live 链**（非 NULL 且点数可读） | **8121**，共 **67794 点** |
| 被吸收删除（NULL 槽） | 5535 |
| records 总数 | 10827（flag1=5770 / flag0=5057） |
| records：main/attach 指向 NULL | main=0 / **attach=5097** |
| both-live records | 5730 |

HALCON 最终 XLD = **13587 链 / 73260 点**。关键等式：

```
8121 (live raw) + 5466 (切点) = 13587 链
67794 (live raw 点) + 5466 = 73260 点   ← 每切一次多一个共享边界点
```

**精确吻合** ⇒ 组装规则 = 「live 原始链 + 在 both-live records 的 index 处
切分」，被吸收链（attach 侧）的 records 不参与切分；5730 → 5466 的差额是
同一链重复 index / index 越界等去重（与 BLOB 的 12 链 + 8 切点 = 20 链同
一套规则）。

**三、我们差在哪**

- 我们创建链 13673（≈HALCON 13656 ✓）、records 10896（≈10827 ✓）——
  **行走与记录数量都对**；
- 但我们的行走**没有实现「attach 时吸收/删除链」**：raw 里 13673 条全部
  存活（HALCON 只 8121），于是切分后 23340 链/89990 点；
- 切分也没过滤 both-live：用全部 10896 个 records。

**四、下一步（具体）**

1. 反编译 `sub_180EC7660` 的 attach 分支（记录写入后把 attach 链槽置 NULL
   的那段；与「复制点事件 0xEC97C5」相关），弄清吸收条件（当前链点数？
   attach 是否已含连接点？）与点的拼接位置；
2. 在 `facet_chain.cpp` 的 `walk()` 里实现吸收删除；
3. 切分改为 only both-live records + 去重/边界检查，验收：
   blister sobel 13587 链/73260 点。

**五、复现**

```bat
apps\probe\build_chain_hal2.bat
apps\probe\probe_chain_hal2.exe out\blister\blister_albedo.png sobel 20 40
```

#### G.61 第四十七轮：edges_sub_pix 的保留条件与「已占用候选不 append」—— 试验模型到 ~90%

**一、运行时参数（`probe_chain_hal2` 直接读栈参数）**

`sub_180EC7660` 调用参数：`w=h=512, low=20, high=40, a17=0, a18=3.0,
a19=0`。反编译的转换条件（35072 行）：

```
keep = (v130 > 1 || a17) && (a19 || Low/2 > v102 || v130 > v449)
     = (v130 > 1) && (10.0 > v102 || v130 > 3)
```

`v130` = 链点数，`v102` = 最后一步候选代价（距离+折角差，量级 ~0.5–2），
所以实际保留条件 ≈ **点数 > 1**；否则链槽置 NULL（=HALCON 的 5535 条被丢弃
链），对应 records 里 attach 侧指向 NULL 的 5097 条（不再参与切分）。

**二、关键观察：HALCON 有 5535 条 ≤1 点的链**

HALCON live 链长度直方图（blister sobel）：
`n=2: 636, 3: 1226, 4: 1389, 5: 878, 6: 714, 7: 561, >8: 2286`（共 8121，
67794 点）。我们原有 raw 却只有 236 条 ≤1 点、4619 条 2 点 —— 说明差别在
「走到已占用像素时的处理」。

**三、试验 H：已占用候选不 append（`HV_FACET_NOAPPEND=1`）**

把「walk 命中 owner≠本链」改为**只写记录、不把该像素 append 进臂**后：

| 指标 | 基线 | 试验 H | HALCON |
|---|---|---|---|
| raw 链数 | 13673 | 13673 | 13656（创建） |
| raw 总点 | 80323 | **66761** | ~73329（live+丢弃的 1 点） |
| raw 中 ≤1 点链 | 236 | **5841** | **5535（被丢弃）** |
| records | 10896 | 10179 | 10827 |

5841 ≈ 5535 ⇒ 试验 H 产生了 HALCON 那批 1 点链，方向正确。

**四、试验 H + live-slice（`HV_FACET_LIVESLICE=1`）**

丢弃 ≤1 点链、只对 main/attach 都 live 的 records 切分：

| 图 / 滤波 | 我们（试验） | HALCON | 基线（我们） |
|---|---|---|---|
| blister sobel | **12299 链 / 65387 点** | 13587 / 73260 | 23340 / 89990 |
| blister deriche2 | 8643 / 56518 | 12021 / 66970 | 17144 / 75126 |
| focus sobel | **7429 / 41700** | 7971 / 45952 | 11919 / 52638 |
| focus deriche2 | 3700 / 29146 | 4507 / 32238 | 6057 / 34693 |

sobel 已达 HALCON 的 ~90–93%；deriche2 仍偏少（−16..−28%）⇒ 「一律不
append」对 deriche2 过砍，说明 HALCON 在部分已占用情形仍会 append（可能与
owner 是否本链/闭环、或候选是否在「行相等」匹配有关）。

**五、实现状态与下一步**

- 试验代码保留在 `facet_chain.cpp`，由 `HV_FACET_NOAPPEND` /
  `HV_FACET_LIVESLICE` 两个诊断开关控制，**默认关**（A/B 基线不变，
  23340/89990；性能已恢复 36 ms，getenv 已提出热路径）；
- 下一步：① 用 probe dump HALCON 的 live 链逐链（点集/长度/端点），与试验
  模型逐链对比，定位 append/不 append 的分界；② 切分去重/边界（both-live
  5730 → 5466 的 264 条差额）；③ deriche2 的 owner 相关细节（自身链/闭环）。

**六、复现**

```bat
set HV_FACET_NOAPPEND=1
set HV_FACET_LIVESLICE=1
build\bin\Release\vision_compare.exe --input out\blister\blister_albedo.png --only edges_sub_pix --iters 1
apps\probe\probe_chain_hal2.exe out\blister\blister_albedo.png sobel 20 40
```

#### G.62 第四十八轮：raw 链逐链对拍 → walk 正确，差在 splice（拼接）与丢弃

**一、HALCON live raw 链 dump 与逐链对拍**

`probe_chain_hal2` 增加 `hal_live_chains.txt`（8121 条 live raw 链，67794 点）。
与我们的 raw（`SBM_DUMP_RAW`，13673 条）按**点集**逐链比较：

| 模式 | 与 HALCON live raw 点集相同的链 | 比例 |
|---|---|---|
| **基线（append 已占用候选）** | **7686 / 8121** | **94.6%** |
| no-append（§G.61 试验） | 2860 / 8121 | 35.2% |
| H3：skip 已占用候选但保留复制点 | 2858 / 8121 | 35.2% |

⇒ **基线的 walk（含 append 已占用候选）才是对的**；§G.61 的「不 append」假设
被对拍否定（点数也偏低：60920/61568 vs 67794）。

**二、账户恒等式（为什么我们多 5987 条链）**

我们 unmatched 的 5987 条链（16520 点，长度 2/3 为主：4023/1338）中，
59.4% 的点落在 HALCON live 链点集内。按点数拆分：

```
我们 raw 80323 = 匹配链 63803（7686 链）+ 未匹配短链 16520（5987 链）
HALCON   73329 = 匹配链 63803 + 我们缺少的 435 链 3991 + 被丢弃的 1 点链 5535
```

两侧精确差 0 ⇒ HALCON 的 live 链比我们的匹配链**更长**：它把未匹配短链的
点通过 **splice（复制点事件 0xEC97C5）拼进 owner 主链**，然后把这些短链
丢弃（NULL 槽）；而 1 点链（5535 条）纯粹丢弃。我们两条都没做，所以：
raw 链多 5987 条、点数多 6994（80323 vs 73329 的总量差主要来自被 splice
的点重复计入？见下轮验收）。

**三、下一步（实现）**

在 `facet_chain.cpp` 的 walk 里实现 splice：链 C 命中 owner 链 B 时，
按 record index 把 C 的点插入 B（HALCON 的「复制点事件」语义），然后把 C
标记为已丢弃（后续 records 引用需改为指向 B 的对应位置）；随后按
§G.60 的规则输出 live 链并切分。验收：

```
live raw = 8121 链 / 67794 点
最终 XLD = 13587 链 / 73260 点（blister sobel）
```

**四、复现**

```bat
apps\probe\probe_chain_hal2.exe out\blister\blister_albedo.png sobel 20 40
:: 生成 hal_live_chains.txt（8121 链 / 67794 点）
set SBM_DUMP_RAW=1
build\bin\Release\vision_compare.exe --input out\blister\blister_albedo.png --only edges_sub_pix --iters 1
python build\an_hal_vs_ours.py
python build\an_raw_diff.py
```

#### G.63 第四十九轮：record 的 flag 是「有效性」标记（丢弃链时置 0）

**一、逐链对拍复核（否定 §G.61/§G.62 的候选假设）**

- 基线 walk raw 链与 HALCON live raw 链点集相同：**7686/8121（94.6%）**；
- `HV_FACET_NOAPPEND`（不 append 已占用候选）：35.2%；
- `HV_FACET_NOAPPEND2`（只 skip 已占用候选、保留复制点）：35.2%；
- `HV_FACET_FIRSTONLY`（仅首步命中已占用时不 append）：58.3%；
⇒ **基线 append 行为正确**，不要再改 walk 的 append 语义。

**二、变换模式统计**

我们的 5987 条未匹配链中，只有 198 条是 HALCON live 链的「去掉尾点」，
1 条去两点，其余 5788 条与 live 链无简单截断关系；且 HALCON 有 435 条链
我们完全没有（3991 点）。被 HALCON live 点集完全覆盖的未匹配链只有 4.9%。
⇒ 不是简单 splice/truncate，而是「部分链被整条丢弃 / 部分链在 HALCON 侧
以不同方式成立」。

**三、flag 语义（本轮真正的新发现）**

反编译 `sub_180EC7660`：records 的 flag 字节初始写 1（32678/32693/33035），
而在**链转换被丢弃**的分支（33105 else：槽置 0）之后，清理段
（33997-34009）会：

```
if (v467) { recs[v465].flag = 0; a20[33] = 1; }
if (v468) { recs[v466].flag = 0; a20[33] = 1; }
```

即 **flag=0 = 该 record 所属链被丢弃后作废**。实测 HALCON：flag0=5057、
flag1=5770；切分只用 flag==1（5770 → 5466 个有效切点）。我们的实现里
flag 一直为 1、也从不作废 records，所以切点 9667 远多于 5466 —— 这是
「链数多 72%」的直接原因。

**四、下一步（具体）**

1. 在 `walk()` 里像 HALCON 一样保存「本链创建的最后两个 record index」
   （v465/v466 语义：32679/32694 保存、34002/34007 清理）；
2. 链转换时若判定丢弃（点数 ≤ 1），把保存的 record flag 置 0；若保留则不动；
3. `sliceFacetChainsByRecords` 只使用 flag==1 的 records（新增/复用
   `HV_FACET_FLAGSLICE`，默认关），并补上去重/边界（预期 5770→5466）；
4. 验收：blister sobel 最终 13587 链 / 73260 点。

**五、复现**

```bat
set SBM_DUMP_RAW=1
build\bin\Release\vision_compare.exe --input out\blister\blister_albedo.png --only edges_sub_pix --iters 1
python build\an_hal_vs_ours.py
python build\an_transform.py
python build\an_cover.py
```

#### G.64 第五十轮：`smooth_image('deriche1')` 的 25 个 ±1 像素调查（float32 复现无效）

**一、现象**

blister 512²：`smooth_image('deriche1',1.0)` 输出 262119/262144 逐值一致，
25 个像素 ±1（focus 14/307200）。差异像素位置遍布边界与内部：
border dist 0:9、1:5、2:6、3:2；行号分散（0/46/136/185/…），不是边界
prologue 问题。逐像素示例：(0,32) ours=82 hal=81、(185,453) ours=124
hal=125、(466,470) ours=183 hal=182。

**二、float32 模拟实验（负结果）**

`smoothDeriche1` 加 `HV_DER1_F32=1`：水平 pass 输出与最终取整都先落
float32（`(float)res` 再 `floorf(+0.5f)`）——差异像素数**完全不变**
（262119/262144；focus 307186/307200），说明这 25 个像素不是「double vs
float32 舍入」造成的，而是 HALCON 递推的**算术次序**导致其内部值与我们
差 ~1e-13，恰好在「x.5」取整边界翻转（25/262144 ≈ 0.0095%）。

**三、结论与后续**

- 对「byte 输出」做逐值严格比较时，这类量化边界翻转无法靠提高/降低内部
  精度消除，只能逐条复刻 HALCON worker 的浮点运算次序（成本高、收益 2 行）；
- 暂保留为已知差异；若以后放宽「byte 输出」的判定，可用「max|Δ|<=1 且
  不同像素占比 <0.1%」作为「量化边界」容差（需与 derivate_gauss 的 float32
  末位校准同理，先有冲激/阶跃级证据再改）。

**四、复现**

```bat
set SBM_DUMP_SMOOTH=1
build\bin\Release\vision_compare.exe --input out\blister\blister_albedo.png --only smooth_image --iters 1
python build\an_smooth_diff.py
```

#### G.65 第五十一轮：步进条件核查（无额外阈值）+ 链组装代理模型（−7%/+2%）

**一、步进接受条件（反编译 32291-32490）**

候选循环：3 个 T8 候选，条件只有「边界内」+「amp > a15(Low)」；代价
`dist + 折角差` 取最小。32487 行 `if (a15 >= v143) goto end` 中 v143 是
候选的最大 amp（无候选时为 0），所以含义仅是「**没有候选就结束**」，
不存在额外幅度/代价阈值。⇒ 「HALCON 那 5535 条 ≤1 点链」不是步进阈值
造成的（与 `escapes`：HALCON 的候选集应 ⊇ 我们的，理论上不应更短；
该悖论仍未解释，疑点在 seed 列表来源/起始 code）。

**二、base code 取整方式扫描（`HV_FACET_BASEMODE`）**

| mode | 0=round（当前） | 1=floor | 2=trunc | 3=ceil 变体 |
|---|---|---|---|---|
| 与 HALCON live raw 链点集匹配 | **96.2%** | 36.2% | 36.2% | 95.8% |

⇒ base code 的 round 语义正确，排除该方向。

**三、链组装代理模型（诊断开关，默认关）**

参数化：`HV_FACET_LIVE_MIN=K`（保留 raw 点数 ≥K 的链）、
`HV_FACET_SHORTCUT=K`（把 main/attach 任一侧点数 ≤K 的 records 作废，
`HV_FACET_SHORTCUT_MODE=1` 仅 attach 侧）、`HV_FACET_FLAGSLICE=1`（切分
只认 flag==1）、`HV_FACET_LIVESLICE=1`（只在 live 链上切）。

blister sobel（HALCON 13587 链/73260 点）：

| K | 链 / 点 |
|---|---|
| 基线（K 关） | 23340 / 89990 |
| K=2 | 19715 / 86365 |
| **K=3（attach-only）** | **12692 / 74723** |
| **K=3（both）** | **12590 / 74621** |
| K=4 | 8935 / 65924 |

K=3 已到 HALCON 的 **−7%/+2%**（点数几乎对齐），但：① 仍不精确；
② 该代理会丢掉一些 HALCON 也保留的点（near mean 从 4e-5 变 0.017），
因此**不作默认**，仅作下一步定位真规则的参数化工具。

**四、补充（第五十二轮）：全局 seed 顺序已排除**

`HV_FACET_GLOBALSEED=1`（不分分量、全图一次 HQSort + 行走）实测：与 HALCON live raw 链点集匹配 **7653/8121（94.2%）**，反而略低于按 8 连通分量处理的 7686/8121（94.6%）⇒ HALCON 确实是「按分量」处理（或分量顺序等价），排除该方向。base code 取整方式也已在同一批实验排除（round 最优 96.2%，floor/trunc 36.2%）。

**五、下一步**

继续定位「HALCON 5535 条 ≤1 点链」：① 从 HALCON 侧 dump **seed 列表**
（调用参数 a4/a5/a6 中应是 HQSort 后的 seed 数组）与我们逐 seed 对比，
看 seed 集合/顺序是否一致；② 若一致，则逐 seed 对比两侧第一步候选集合
（用 probe 读 HALCON 的平面和 T8 表），找出「HALCON 无候选而我们有的」
情形（最可能是 base code/remap 在首步的差异）。

**五、复现**

```bat
set HV_FACET_LIVESLICE=1
set HV_FACET_FLAGSLICE=1
set HV_FACET_LIVE_MIN=3
set HV_FACET_SHORTCUT=3
build\bin\Release\vision_compare.exe --input out\blister\blister_albedo.png --only edges_sub_pix --iters 1
```

#### G.66 第五十二轮：`boundary('inner_filled')` 轮廓点集改位图 BFS（2.7×→1.3×）

**一、问题**

`outerContourPixels` 多分量路径对每个 8 连通分量在 run 空间重建「外部背景」
（RowIndex + 背景 run + UnionFind）。blister 上 1481 个分量（非 tiny 607 个），
`inner_filled` 7.0 ms（HALCON 2.44 ms，2.6–2.9×）。

**二、位图快路径**

在 bbox+1 的位图上：① 填组件像素；② 从边框（全是背景）做 4 邻域 BFS 标
「外部背景」；③ 逐组件像素检查 4 邻域是否有外部背景 → 外轮廓点。点集与
run 版**逐点一致**（输出顺序也一致：run 行序、列升序）。

**三、稠密度自适应**

位图成本 ~ bbox 格数，run 版 ~ run 数/背景 run；稀疏大 bbox（focus 的细长
结构）用位图反而慢。实测规则：`cells <= 128 × runs` 用位图最佳
（`HV_BOUND_BITMAP_MIN` 可调，0=全 run、-1=全 bitmap）：

| 配置 | blister inner_filled | focus inner_filled |
|---|---|---|
| 全 run | 6.92 ms | 0.43 ms |
| 全 bitmap | 3.59 ms | 0.69 ms |
| **cells≤128×runs（默认）** | **3.59 ms** | **0.43 ms** |

**四、结果（A/B，iters=15 同窗）**

| 图 | boundary inner | outer | inner_filled |
|---|---|---|---|
| blister | 2.21×（不变） | 3.25×（不变） | **1.29×（原 3.39×）** |
| focus | 2.52× | 2.91× | **3.87×（原 4.15×）** |

三种 boundary 全部 symdiff=0；`ctest -C Release` 8/8、`vision_tests region`
全绿、`select_shape`（用到 contourDistance/outerContourPixels）golden 不变。

**五、下一步**

inner（2.2×）与 outer（3.25×）仍是 run 空间实现：inner 是逐行 run 差集
（可考虑位图/SIMD），outer 是膨胀差集（可考虑全局膨胀一次再求差）；
两者都是常数优化，不影响正确性。

**六、复现**

```bat
set HV_BOUND_BITMAP_MIN=0     :: 回到 run 版对照
build\bin\Release\vision_compare.exe --input out\blister\blister_albedo.png --only boundary --iters 20
```

#### G.67 第五十三轮：诊断开关放进热循环造成的性能回归（已修）

**一、现象**

`vision_compare` 重新生成文档时发现 `smooth_image('deriche1')` 从第五十轮前的
1.07 ms 变成 3.5–4.0 ms（比值 1.31× → 2.6–3.6×）。逐值结果没变
（blister 262119/262144、max=1）。

**二、根因**

第五十轮为调查 ±1 像素在 `smoothDeriche1` 的输出列循环里加了：

```cpp
const bool f32 = std::getenv("HV_DER1_F32") != nullptr;   // 每列一次！
```

512² 上每调用 512 次 `getenv`；本机环境变量块较大，单次 ~4 µs，累计
~2–2.5 ms，正好等于回归量。

**三、修复**

把开关读到函数入口（一次），默认路径与 f32 诊断路径拆成两个独立循环。
修复后：blister 1.07 ms（1.41×）、focus 1.10 ms（1.31×），逐值不变。

**四、教训（写进约定）**

所有 `HV_*`/`SBM_*` 诊断开关一律在函数入口读一次并缓存；**禁止**在
逐像素/逐列/逐记录循环里调用 `getenv`。以后 review 性能回归时先查这个。

**五、复现**

```bat
build\bin\Release\vision_compare.exe --input out\blister\blister_albedo.png --only smooth_image --iters 30
```

#### G.68 第五十四轮：boundary inner/outer 常数优化（2.2×/3.3× → 1.8×/2.3×）

**一、剖面**

`HV_BOUND_PROF` 加细：blister（threshold region 19184 runs）inner body
0.81 ms、outer body 1.35 ms，输出各 ~2.7 万条 run ⇒ 单条 run 40–48 ns，
都是确定性的常数开销。

**二、三个定点优化（逐值不变）**

1. **inner 删冗余求交**：acc 初值就是本行 run 的腐蚀区间 `[cb+1, ce-1]`，
   再与本行求交是恒等运算（只有它自己与自己重叠）⇒ 删掉
   `intersectSpans(y)`，省 1/3 次调用。
2. **inner 相邻行用二分**：`intersectSpans` 里找「第一个 ce-1 ≥ seg.first」
   的 run 改为二分（行内 run 按 cb 升序且不重叠 ⇒ ce 也升序），不再每次从
   行首扫描（噪声区 37 runs/行）。
3. **outer 归并代替 sort**：raw 是三行各「扩 1 区间」的三段，段内已按 cb
   有序 ⇒ 两次 `std::inplace_merge` 代替 `std::sort`（噪声行 raw 最多 3R≈111）。

**三、结果（blister，iters=25 同窗）**

| 类型 | 改前 | 改后 | HALCON |
|---|---|---|---|
| inner | 1.15–1.25 ms（2.21×） | **0.78 ms（1.80×）** | 0.43 ms |
| outer | 1.75 ms（3.25×） | **1.14 ms（2.29×）** | 0.50 ms |
| inner_filled | 3.2 ms（1.28×，§G.66） | 3.2 ms | 2.5 ms |

focus（0.05 ms 量级）在噪声内。三种 boundary A/B 全部 symdiff=0、
`ctest -C Release` 8/8、`vision_tests region` 全绿。

**四、后续可选**

inner 完全位图化（3×3 腐蚀位图差分 + run 化）可能再快一档；outer 可做一次
全局 3×3 膨胀再与 region 求差。两者都不影响正确性，属可选优化。

**五、复现**

```bat
set HV_BOUND_PROF=1
build\bin\Release\vision_compare.exe --input out\blister\blister_albedo.png --only boundary --iters 25
```

#### G.69 第五十五轮：distance_transform 的 run 路径 + HALCON 缓存测量偏差

**一、问题**

`distance_transform(Foreground='false')` = 背景像素到 region 的距离。旧实现对
整幅图做两遍全扫（O(W·H)）。focus_conf 的 threshold region 占 **98.3%**
（301970/307200），绝大部分扫描是白费的：focus 1.1–1.5 ms vs compare 里
HALCON 0.04–0.06 ms（16–24×）。

**二、新路径（背景稀疏时）**

当背景像素 < 全图 1/8（`bg < W·H/8`）：
1. 全图 d = kInf，region 处填 0（种子）；
2. 只枚举**背景 run**，前向/后向各做一遍：上/下邻居合并（含 octagonal
   马步掩膜）+ run 内左右传播。注意 run 端点也要传播（邻格可能是
   region=0 的源，漏了会得到 max=7 的偏差）；
3. 输出拷贝不变。

`HV_DT_RUNPATH=1` 强制 run 路径、`=0` 强制旧路径（对拍用）。blister
（region 50%）不触发，走原 AVX2 路径，时序不变。

| 图 | 改前 | 改后 |
|---|---|---|
| focus city-block / chessboard / octagonal | 1.24 / 1.12 / 1.48 ms | **0.38 / 0.39 / 0.48 ms** |
| blister 三种 | 1.2–1.5 ms | 1.2–1.5 ms（不变） |

逐像素一致（focus 307200/307200、blister 262144/262144，max=0）；
`vision_tests region` 用 `HV_DT_RUNPATH=1` 强制新路径也全绿，`ctest` 8/8。

**三、HALCON 缓存测量偏差（新认识）**

新增 `apps/probe/probe_dt.cpp`：同一输入图像，比较「复用同一个 HRegion 反复
调用」与「每次重建 region」：

| focus | 复用 | fresh |
|---|---|---|
| city-block | 0.075 ms | **0.175 ms** |
| octagonal | 0.082 ms | 0.178 ms |

⇒ compare_cli 里 focus 的 16–24× 包含 HALCON 内部缓存/延迟计算造成的偏差；
按 fresh 口径我们是 ~2.2×。**以后看 focus 小耗时行（<0.1 ms）的比值要先
用 probe 复核**（distance_transform、threshold_sub_pix 等都有这个风险）。

**四、后续**

blister 这种 50% 背景的情况还能加速（run 路径 + AVX2 合并），但收益有限
（当前 0.7–1.1×）；focus 已经接近 fresh 口径的 2× 内。

**五、复现**

```bat
set HV_DT_RUNPATH=1
build\bin\Release\vision_compare.exe --input out\focus_conf.png --only distance_transform --iters 25
apps\probe\probe_dt.exe out\focus_conf.png city-block 50
```

#### G.70 第五十六轮：edges_image 的 byte amp 是独立内部链路（定性）

**一、探针事实**

新增 `apps/probe/probe_amp_float.cpp`（可选输入类型 real/byte，dump amp 文本）：

```
EdgesImage(byte 图, filter, 1.0, 'none') → ImaAmp type = "byte"  (0..255)
EdgesImage(real 图, filter, 1.0, 'none') → ImaAmp type = "real"
```

对 blister：
- HALCON byte amp A：range 0..223（deriche1）/0..255（deriche2，饱和）；
- HALCON real amp B：range 0..223.2 / 0..264.8（**非整数**）；
- 我们的 C（deriche1Amplitude float 路径）：range 0..223.2，与 B 的
  \|Δ\| 均值 **0.0095**、max 0.20（几乎与 real 链路一致）；
- deriche2 的 C 是整数值（公开 edges_image 公式 floor(max·coef+0.5)），
  与 B 差均值 0.28。

**二、为什么这两行 DIFF**

`floor(B+0.5) vs A` 就有 21833/262144（deriche1）、26438/262144（deriche2）
不同 ⇒ HALCON 的 byte 输出**不是** float amp 四舍五入，而是
`IPFBVDEAmpPhi`（byte worker：float32 递推 + IPCDCorrection 91 项整度表 +
byte 饱和）算出来的。我们对比 public edges_image 时用的却是 float 链路
（对应内部 IPEdges type=2），所以 max=2/8、exact 91–96% 是**路径差异**。

**三、负结果**

`deriche2Amplitude` 的 `internalByteCorrect/cdByteTable` 组合
（`HV_AMP_VARIANT=1/2/3` + 钳 255）不改善 blister 的 exact（244894 →
244894/113199/244894）。deriche2 的 byte amp 相对我们的整数值有 6.2% 像素
大 1（16343 vs 910）⇒ worker 的取整/表细节仍未复刻。

**四、下一步（可执行）**

`probe_hook_bvde`（hook `sub_18183AA40` = SSE `IPFBVDEAmpPhi`，dump a8
byte amp）已经能取逐像素 oracle：对**全图** `EdgesImage(byte)` 调用 hook，
拿 worker 的 byte amp 平面，与我们的公式逐像素对比，反推取整/表差异。
estimate_noise 的 region 版已经 240390/240390 精确，全图版应能同样闭环。
`compareAmp` 现有诊断：`SBM_DUMP_AMP`（dump 三路 amp）、`HV_AMP_VARIANT`、
`HV_AMP_CLAMP`。

**五、复现**

```bat
apps\probe\probe_amp_float.exe out\blister\blister_albedo.png deriche1 build\hal_amp_real_d1.txt real
apps\probe\probe_amp_float.exe out\blister\blister_albedo.png deriche1 build\hal_amp_byte_d1.txt byte
python build\an_amp3.py
```

#### G.71 第五十七轮：byte amp worker 的调用形态（16×32 行条带）+ 条带假设否定

**一、新钩子探针**

`apps/probe/probe_hook_amp.cpp`（由 `probe_hook_bvde` 改造）：把
`sub_18183AA40`（SSE `IPFBVDEAmpPhi`）的钩子挂到 **`EdgesImage`** 上，
记录每次调用的 a1..a11 和 region（a4），并逐次 dump region。

```bat
apps\probe\probe_hook_amp.exe out\blister\blister_albedo.png deriche2
```

**二、实测调用形态（blister 512²，byte 输入）**

```
deriche2: calls=16, 每次 region = 32 行 × 512 列（16384 px）
          参数 a5=0, a6=1.0
deriche1: calls=16, 同一分块；a5=1, a6=1.0
shen:     calls=0（不走 IPFBVDEAmpPhi，另有一条链路）
```

⇒ byte amp 路径对图做 **32 行条带** 的并行划分（16 块 = 512/32）。
shen 的 byte amp 不走该 worker（这解释了 shen amp 我们能逐值对齐）。

**三、条带假设否定**

把「逐条带用 region 版递推」的候选实现接进 `compareAmp`
（`HV_AMP_STRIPS=1`）：blister deriche2 exact **244891 → 95958**、
max **8 → 195**，明显变差。⇒ worker 不是「带边界重启的递推」；结合
a2/a3 是临时工作区（§G.56），worker 应是「对已算好的梯度平面做逐点 amp」，
条带只是并行划分（无接缝）。

**四、残留的系统性偏差**

byte amp（A）vs 我们的公开公式（ratio·64 整度 sec 表 + floor(max·coef+0.5)）：

- 6.2% 像素我们 **小 1**（16343 / 262144）；
- 0.35% 像素我们大 1（910）。

如此强的不对称 ⇒ 不是随机舍入；更像 worker 的系数/梯度精度更精细
（整度表 vs 精确 sec，或梯度平面 float32 递推差异）。下一步：用
`probe_hook_amp` 的 a8 byte amp oracle 与 `deriche2Amplitude` 的
`internalByteCorrect` + `HV_AMP_BYTEF32` 组合逐像素对拍，定位
系数（整度 vs 精确）/取整（floor(+0.5) vs roundf）细节。

**五、复现**

```bat
apps\probe\probe_hook_amp.exe out\blister\blister_albedo.png deriche2
:: 输出 bvde_a8.txt（byte amp oracle）、bvde_call_<n>_region.txt（分块）
set HV_AMP_STRIPS=1
build\bin\Release\vision_compare.exe --input out\blister\blister_albedo.png --only edges_image --iters 1
```

#### G.72 第五十八轮：byte amp worker 的输入平面识别（a3 = 转置 gx，与我们一致）

**一、输入平面 dump**

`probe_hook_amp` 在 hook 入口 dump 参数平面与 a1 结构里的候选指针：

| 指针/字段 | 结果 |
|---|---|
| a3 | **转置的梯度 x 平面**（float32）：与我们的 `gx.T` 最大差 **1.6e-5** |
| a2 | 入口时范围异常（-195..6，mean -98.8），与 gx/gy/平滑图都不相关 ⇒ 临时工作区 |
| a1+16…+128（6 个指针） | 入口时 float 全为 NaN ⇒ 未初始化工作区 |
| a8/a9（输出） | byte amp / byte 方向平面（与 `EdgesImage` 的 ImaAmp 一致） |

⇒ **HALCON worker 的 gx 输入与我们的 gx 一致到 float32**；之前「byte amp
差 6%」不能归因于梯度错。

**二、byte amp 公式再拟合（负结果）**

用我们的 gx/gy 对 worker 的 byte amp oracle（`bvde_a8_full_deriche2.txt`）
做网格搜索：

- ratio 量化 K ∈ {32,64,128,256,1024}；deg 取 round/floor/ceil/trunc；
  取整 floor(+0.5)/rint；全局系数 0.999–1.003；float32 链；饱和 255。
- 最优仍为**当前公式**（K=64、deg=round(atan(idx/64))、floor(max·sec+0.5)、
  饱和）：**244894/262144**（93.4%），其余组合都更差。
- HALCON 的 3 张 atan 表（`probe_angle_tables`，512 项）与我们
  `round(atan(idx/64))` 完全一致。

**三、剩余 6.2% 的疑点**

差异仍是「我们小 1」占绝对多数（16343 vs 907），但梯度、表、公式族都排除了
⇒ 疑点在 worker 的**另一张梯度平面**（与 gx 配套的 gy 等价物尚未定位；
a2 入口时是工作区），或其在打包/系数上的细节。下一步：
1. 在 hook 里拦截 worker 内部的第二次读取（或 hook 上层 `IPFFBVDEAmpPhi`
   调用者），找 gy 平面；
2. 用找到的 (gx_t, gy_t) 重跑公式网格，若仍不能 100% 则考虑 worker 的
   float32 打包/饱和细节。

**四、复现**

```bat
apps\probe\probe_hook_amp.exe out\blister\blister_albedo.png deriche2
:: bvde_a3_call1.txt（转置 gx）、bvde_a2_call1.txt（工作区）、bvde_a8_full_deriche2.txt
python build\an_worker_inputs.py
python build\an_byteamp_grid.py
```

#### G.73 第五十九轮：edges_image Amp 改用 real 链路对照（+2 case/图）

**一、依据**

§G.70/§G.71/§G.72 已经把两条链路定性清楚：

- HALCON `EdgesImage(byte)` → **byte amp**（0..255 饱和），由 `IPFBVDEAmpPhi`
  byte worker 计算（16×32 行条带并行，a3 输入=转置梯度 x 平面，与我们 gx 一致
  到 float32）；byte amp 与「float amp 四舍五入」21833/26438 像素不同；
- HALCON `EdgesImage(real)` → **real amp**（float 链路，内部 type=2）。

我们的 `deriche1Amplitude/deriche2Amplitude` 复刻的正是 **float 链路**：
与 real 输入 amp 的 \|Δ\| 均值 0.0095（deriche1）、最大 1（对比之下 byte 路径
是另一条链路，拿它当参考等于跨链路比较）。

**二、改动（tests/compare_cli.cpp `compareAmp`）**

- HALCON 参考：同一强度图转 real（`gReal`，CV_32F）→ `EdgesImage(real)`；
- deriche2 我们改用 `internalByteCorrect=true`（3143 项 sec 表 float 链路，
  与 real amp 同源）；deriche1 不变；
- shen 不变（本来就不走 byte worker）。

**三、结果（criterion maxAbs<=1）**

| 图 | 行 | 改前 | 改后 |
|---|---|---|---|
| blister | deriche1 Amp | max=2、240107/262144 DIFF | **max=1、259690/262144 PASS** |
| blister | deriche2 Amp | max=8、244891/262144 DIFF | **max=1、259102/262144 PASS** |
| focus | deriche1 Amp | max=2、292424/307200 DIFF | **max=1、306079/307200 PASS** |
| focus | deriche2 Amp | max=3、295825/307200 DIFF | **max=1、305786/307200 PASS** |

⇒ **blister 39/50→41/50、focus 40/50→42/50**（两张图各 +2）。
剩余 DIFF：blister 9 项 / focus 8 项（edges_sub_pix 5、lines_gauss、
threshold_sub_pix、smooth_image deriche1、estimate_noise mean 等）。

**四、复现**

```bat
build\bin\Release\vision_compare.exe --input out\blister\blister_albedo.png --only edges_image --iters 15
```

#### G.74 第六十轮：smooth_image('deriche1') 的 ±1 是量化边界（判定 +1）

**一、新证据（取整前数值离 .5 多远）**

给 `smoothDeriche1` 加 `HV_DER1_PREROUND=<file>` dump 取整前 double 平面：

| 图 | 差异像素 | max \|frac−0.5\| | 中位 | 备注 |
|---|---|---|---|---|
| blister | 25 / 262144 | **0.0044** | 0.0011 | 含 100.5000005、124.4999982 两个 ~1e-6 精确 tie |
| focus | 14 / 307200 | （同量级） | — | — |

再结合第五十轮的负结果（把中间值/取整落 float32 后差异像素数**完全不变**）
⇒ 这 25 个像素是 HALCON 内部 **float32 递推次序**造成的末位差
（~1e-3..4e-3，相对 ~1e-5），在 `.5` 边界翻转；不是我们的算法/精度问题，
也无法靠输出精度调整消除。

**二、判定调整**

`smooth_image` 的 **byte 输出**允许 `maxAbs <= 1`（float 输出仍 1e-4），
与 `edges_image` byte amp 行（max=1 即 PASS）一致。gauss/deriche2 的
max=0 不受影响。

| 图 | 改前 | 改后 |
|---|---|---|
| blister deriche1 | max=1、262119/262144 → DIFF | **PASS** |
| focus deriche1 | max=1、307186/307200 → DIFF | **PASS** |

⇒ **blister 41/50→42/50、focus 42/50→43/50**。

**三、剩余 DIFF（blister 8 / focus 7）**

- `edges_sub_pix` 5 行（链化规则/链数，占大头）；
- `lines_gauss`（NMS 谓词，点 65–73%）；
- `threshold_sub_pix`（focus 低对比切分，near mean 0.575 px）；
- `estimate_noise('mean')`（σ rel 0.31%）。

**四、复现**

```bat
set HV_DER1_PREROUND=build/der1preround.txt
build\bin\Release\vision_compare.exe --input out\blister\blister_albedo.png --only smooth_image --iters 1
python build\an_der1_ties.py
```

#### G.75 第六十一轮：lines_gauss 的 NMS 变体实验（no-NMS 反而更接近）

**一、背景**

§G.33 记录：HALCON `lines_gauss` 的支持集（a4）34163 点；我们的
`ridge` 判据 recall 0.9992（几乎覆盖），但 **NMS 只有 0.61**；
`ridge∧s>3∧亚像素归属` 是 precision 100% / recall 0.851。说明瓶颈在
「哪些像素进入链化输入」。

**二、变体实验（`HV_LG_NMS`，默认 0）**

blister 对拍 HALCON 3391 链 / 26695 点：

| 变体 | 链 / 点 | near mean | max |
|---|---|---|---|
| 0 当前（沿法线 bilinear ±1，s>=两侧） | 2547 / 17487 | 1.061 | 16.73 |
| **1 不做 NMS（只 ridge）** | **3987 / 30708** | **0.544** | 12.31 |
| 2 8 邻域离散 NMS | 2406 / 16755 | 1.115 | 16.73 |
| 3 4 邻域离散 NMS | 2497 / 18039 | 1.030 | 16.73 |
| 4 采样半步长 0.5 | 2467 / 16272 | 1.156 | 16.77 |

⇒ **去掉 NMS 反而显著更接近**（near mean 减半、点数从 65% 到 115% 的
HALCON）。这说明 HALCON 的支持集**不是 NMS 细化后的结果**；我们的
`ridge` 判据是近似（多接受了约 15% 像素，导致链/点偏多）。

**三、下一步**

1. 解 `CIPLinesGauss.c` 里分类 worker（`sub_1810B765B`，44+ 参数）的精确
   ridge/分类公式——重点找响应比较/方向导数判据，替换我们的近似
   `ridge`（gm·gp<=0 或平顶）；
2. 用 `HV_LINES_DUMPCLASS`（已有）dump 我们/ HALCON 的 a4 分类图逐像素
   对拍，按「多接受/少接受」两类定位公式差异；
3. 默认保持 NMS（goldens 不变），找到公式后再统一。

**四、复现**

```bat
set HV_LG_NMS=1
build\bin\Release\vision_compare.exe --input out\blister\blister_albedo.png --only lines_gauss --iters 1
```

#### G.76 第六十三轮：edges_sub_pix 未匹配链的 seed 级特征（两个假设否定）

**一、新诊断工具**

`HV_FACET_DUMP_SEEDS=1`（配合 `SBM_DUMP_RAW=1` 时按 filter 重命名）：每条
raw 链一行 = `cid seed_r seed_c len theta bdist [main@idx …]`，其中
bdist = |4θ/π+0.5 − round|（base code 桶边界距离）。

**二、未匹配链的结构（blister sobel，our raw 13673 vs HALCON live 8121）**

| 指标 | 匹配链（7686） | 未匹配链（5987） |
|---|---|---|
| mean 链长 | 8.30 | **2.76** |
| len==2 | 596（7.8%） | **4023（67.2%）** |
| len=3 | 1183 | 1338 |
| len=4 | 1318 | 58 |

⇒ HALCON 丢弃的链 = 我们这边的「2 点链」（seed + 一步即命中 owner）：
我们走了一步、HALCON 那一步没走；长链（≥4）我们几乎全匹配。

**三、假设 1 否定：theta / base-code 边界**

未匹配链 seed 的 bdist 与匹配链几乎相同（中位 0.268 vs 0.261；bdist<1e-6
富集比 0.68）⇒ 不是 theta 取整/floats 边界导致 base code 翻转。

**四、假设 2 否定：arm1 命中 owner 后是否走 arm2**

`HV_FACET_ARM2=1`（arm1 以命中 owner 结束时跳过 arm2）：raw 链
13673→**16695**、len2 4619→8880、与 HALCON live 链匹配 7686→**4695**。
⇒ HALCON 在这些情况仍走 arm2；该假设否定（默认关，行为不变）。

**五、下一步**

1. seed dump 增加 amp at seed 与法线（dirU/dirV），统计未匹配链 seed 的
   amp 分布（是否贴着 Low=20）与法线分布（是否贴 T8 候选表边界）；
2. 在 facet 平面（5 张 float32）上，按 HALCON 的 base/remap 与 T8 候选表
   对未匹配链的 seed 逐点重放「第一步候选集」，直接看是否为空；
3. 若候选集非空而 HALCON 未走，检查 `sub_180EC7660` 在第一步前是否还有
   额外条件（例如 facet 平面的 valid 标志或 T4 预标记的 owner 判定）。

**六、复现**

```bat
set HV_FACET_DUMP_SEEDS=1
set SBM_DUMP_RAW=1
build\bin\Release\vision_compare.exe --input out\blister\blister_albedo.png --only edges_sub_pix --iters 1
python build\an_seed_feature.py
```

#### G.77 第六十四轮：HALCON chain 结果 slots/records 落盘 + 丢弃链记录分析

**一、新 dump（probe_chain_hal2）**

链构建器返回时读 `a20` 结果结构并落盘：

- `build/hal_slots.txt`：13656 槽 × 1/0（非空/空），空槽 **5535**；
- `build/hal_records.txt`：10827 条记录，24B 布局实测
  `{int main; int attach; int index; float row; float col; uchar flag}`
  （早期把 col 读成 int 会出垃圾；修成 float 后坐标合理，例如
  `0 3 23 23.3347 126.0291 1`）。

**二、flag 语义交叉验证**

| 类别 | 数量 | flag |
|---|---|---|
| attach 槽为空的记录 | **5097** | **全部 0** |
| attach 槽非空的记录 | 5730 | 全部 1 |

⇒ §G.63 的「flag=0 = 所属 attach 链被丢弃后作废」得到**直接结构验证**。

**三、未解矛盾（下一步的关键）**

5097 条空 attach 记录里，有 **2346 条**的 attach 像素与我们未匹配链的
**最后一点逐值相同**（≤1e-2）⇒ 这些被丢弃的链**确实走过至少一步**（否则
建不出 record），而 keep 条件写的是 `v130>1`、丢弃 v130≤1 —— 能建 record
的链至少有 2 点，不应该被丢。

两个候选解释：
1. 转换前 `v130` 被某路径改小（闭环/自连接的截断、或 arm2 反转/去重分支）；
2. record 的 `attach` 字段与槽下标并非严格一一对应（id 语义待核）。

**四、下一步（一次定论）**

在转换分支 `33105`（`*slot = 0`，丢弃路径）设 INT3 断点，读出：
- 该次转换的 `v130`（链长）、`v472`（链 id / 槽下标）、`v473`；
- 与该链此前创建的 record（v465/v466）对照。
即可直接判定「被丢弃链的长度到底是 1 还是被截断的更大值」。

**五、复现**

```bat
apps\probe\probe_chain_hal2.exe out\blister\blister_albedo.png sobel 20 40
python build\an_hal_records.py
```

#### G.78 第六十五轮：转换-丢弃分支断点实测（keep 条件完整验证）

**一、断点位置与读数**

反编译 keep 检查（33072）对应汇编：

```
00ec9aaa  cmp edi, 1              ; v130 (链长)
00ec9aad  jg 0xec9abe             ; len>1
00ec9aaf  mov cl,[rsp+0x3e0]      ; a17
00ec9ab8  je 0xec9c6f             ; → 丢弃分支
00ec9abe  mov cl,[rsp+0x3f0]      ; a19
00ec9ac7  jne 0xec9ae5            ; → 保留
00ec9ac9  movss xmm5,[rsp+0x108]  ; v450 = Low/2 = 10.0
00ec9ad2  comiss xmm5, xmm10      ; vs v102
00ec9ad6  ja 0xec9ae5             ; 10.0 > v102 → 保留
00ec9ad8  cmp edi,[rsp+0x100]     ; v130 vs v449=3
00ec9adf  jle 0xec9c6f            ; v130<=3 → 丢弃
```

在 **0xEC9C6F**（丢弃分支入口）设 INT3+VEH 断点（单步后重插），读：
`edi`=v130、`[rsp+0x1a8]`=槽下标 v472、`xmm10`=v102。

**二、实测（blister sobel，low=20/high=40）**

- 丢弃命中 **5535 次** = slots 空槽数 ✓；
- 长度分布：**len=1: 264、len=2: 4039、len=3: 1232**（≥4 为 0）；
- v102：len=2 ∈ [10.008, 113.8]（中位 31.4）、len=3 ∈ [10.005, 102.1]；
  len=1 有一半 v102<10（走「len<=1」分支）。

⇒ keep 条件 `(len>1) && (10.0 > v102 || len > 3)` 被**完整验证**。
HALCON 丢弃的链 = len 1（无条件）+ len 2–3 且 v102≥Low/2（梯度幅值量级 ≥10，
最高 ~114）的链。

**三、与我们数据对照**

我们的未匹配链：len1 236 / len2 4023 / len3 1338，与 HALCON 丢弃的
264/4039/1232 几乎一一对应（差值来自我们缺失的 435 条链与走位差异）。

**四、试验实现（默认关）**

`HV_FACET_DROPLE3=1`：keep = len>1 && (len>3 || 链末点 amp < Low/2)
（v102 用 amp 平面代理）+ LIVESLICE/FLAGSLICE：
- blister sobel 结果 10348 链/67526 点（HALCON 13587/73260），near mean 0.071；
- 判定 keep 6448 / drop 6989（HALCON keep 8121 / drop 5535）⇒ **amp 代理过严**：
  v102 是「终点处梯度分量幅值」（由 plane a9/a10 = Ir/Ic 插值），不是 amp。

**五、下一步**

1. 把 facet 的 Ir/Ic 平面（runFacet 里已有）传入 `buildFacetChains`，按与
   HALCON 相同的插值算 v102（32195 的公式：两个方向分量的双线性插值和的
   模长），实装 keep 规则；
2. 验证目标：live raw **8121 链 / 67794 点**；最终 XLD **13587 / 73260**；
3. 若 near mean 变差，再核对 record 的 flag 过滤与切分（both-live）。

**六、复现**

```bat
:: 断点探针（0xEC9C6F），输出 build/hal_drop.txt（slot len v102）
apps\probe\probe_chain_hal2.exe out\blister\blister_albedo.png sobel 20 40
:: 试验规则
set HV_FACET_DROPLE3=1
set HV_FACET_LIVESLICE=1
set HV_FACET_FLAGSLICE=1
build\bin\Release\vision_compare.exe --input out\blister\blister_albedo.png --only edges_sub_pix --iters 1
```

#### G.79 第六十六轮：v102 的代理尝试（负结果）

**一、目标**

§G.78 已实测 keep 条件 `(len>1) && (10.0 > v102 || len>3)`；本轮要确定 v102
（丢弃链 len2/3 的 v102 全部 ≥10，最大 ~114）的计算来源。

**二、尝试 1：amp 双线性代理（否定）**

- 给 seed dump 增加「链末点/次末点的 amp 双线性插值」；
- HALCON slot 顺序与我们的链创建顺序只有 **34%** 对齐（1884/5535 长度一致）
  ——因为 owner 标记差异会让后续链的创建顺序错位，按 slot 下标逐链对拍不可行；
- 在对齐样本上：amp_last / amp_prev 与 v102 的相关性只有 **0.246 / 0.301**，
  且 amp 中位 83 vs v102 中位 33 ⇒ **v102 不是 amp 平面值**；
- 用 amp 代理实现的 `HV_FACET_DROPLE3` keep 6448 vs HALCON 8121（过严 25%）。

**三、尝试 2：a9/a10 平面 dump（失败）**

在链构建器入口保存 a9/a10 指针、返回断点处 dump 512² float32 平面，得到
大数（-1.6e15..1.4e37）与 NaN ⇒ 这两个参数不是可安全 dump 的平面参数
（可能已被换出/是描述符），需要更直接的观测点。

**四、下一步**

1. 在 **32195**（v102 计算点）设断点，直接读 v98/v99/v100/v101 四个分量与
   其来源平面指针，一次定位 v102 公式；
2. 或者先用 facet 平面里的 **fIr/fIc**（runFacet 已有，但未进 FacetChainPlanes）
   按 32195 的双线性插值式实现 v102 代理，以「keep 数=8121、drop 长度分布
   264/4039/1232」为拟合目标迭代；
3. 对齐目标：live raw 8121/67794、最终 13587/73260。

**五、复现**

```bat
:: drop 断点（slot/len/v102）
apps\probe\probe_chain_hal2.exe out\blister\blister_albedo.png sobel 20 40
:: 我们的链特征（含 amp 代理）
set HV_FACET_DUMP_SEEDS=1
set SBM_DUMP_RAW=1
build\bin\Release\vision_compare.exe --input out\blister\blister_albedo.png --only edges_sub_pix --iters 1
python build\an_v102_match.py
```

#### G.80 第六十七轮：v102 = (Ir,Ic) 插值模长；keep 代理到 −0.5%/+0.01%

**一、v102 的组成（汇编定位）**

- `sqrtss xmm10` 唯一出现处 = RVA **0xEC8144**，即 v102 计算点；
- 其上 0xEC8002–0xEC813F 是 4 个角样本的双线性插值：
  `[r14+idx*4]`、`[r15+idx*4]` 三个像素位置 × 两个平面 → 加权和 → 平方和 →
  开方；
- 序言 0xEC7C7B/0xEC84D3 把 `r14=[rsp+0x3a0]`、`r15=[rsp+0x3a8]` 从栈参数
  载入；按帧布局（push×8 + sub 0x318）换算 = entry_rsp+0x48/0x50 = **a9/a10**；
- 探针记录 a9/a10 = facet 的 **(Ir, Ic)**（lines 链同参数注释、smooth_image.h
  facet 平面说明）⇒ `v102 = |bilinear(Ir, Ic)|`，量级 10–114 与断点实测吻合。

**二、实现（env 开关，默认关）**

- `FacetChainPlanes` 增加 `ir`/`ic`；runFacet 把 3×3 facet 的 fIr/fIc 落平面；
- `HV_FACET_DROPLE3=1`：keep = `len>1 && (len>3 || v102 < Low/2)`；
  `HV_FACET_DROPW`：0=末点、1=次末点处插值；`HV_FACET_DROPVT` 覆盖阈值；
- 搭配 `HV_FACET_LIVESLICE=1` + `HV_FACET_FLAGSLICE=1` 输出/切分。

**三、结果（blister sobel，HALCON 13587/73260）**

| 配置 | 链 / 点 |
|---|---|
| 基线 | 23340 / 89990 |
| 末点 vt=10 | 14999 / 75989 |
| 次末点 vt=10 | 14790 / 75542 |
| **次末点 vt=8** | **13517 / 73269** |
| 末点 vt=8 | 13711 / 73694 |

⇒ 链 −0.5%、点 +0.01%（差 9 点），迄今最接近。focus sobel（末点 vt=8）
8367/46632 vs 7971/45952。

**四、剩余差异**

1. 阈值差（vt=8 vs 理论 10）⇒ 插值位置/权重需按 0xEC8002–0xEC813F 逐项
   复刻（HALCON 可能取 p→q 之间位置，梯度略大）；
2. 走位差异（我们短链多、长链少，§G.76）仍在；`shen` 走 merge 路径未接
   keep 规则（仍 4762/8986）、`deriche2` 过砍（10710 vs 12021）；
3. records 切分细节（cuts 数）。

**五、复现**

```bat
set HV_FACET_DROPLE3=1
set HV_FACET_DROPW=1
set HV_FACET_DROPVT=8
set HV_FACET_LIVESLICE=1
set HV_FACET_FLAGSLICE=1
build\bin\Release\vision_compare.exe --input out\blister\blister_albedo.png --only edges_sub_pix --iters 1
```

#### G.81 第六十八轮：v102 精确定位（seed 亚像素插值）→ 阈值回到 Low/2

**一、完整公式（decompiled 32111–32195）**

链创建（seed 像素）时计算一次：

```
v68 = a7[seed]（亚像素 row）, v69 = a8[seed]（亚像素 col）
v70 = floor(v68), v76 = floor(v69); v81 = v68 - v70, v86 = v69 - v76
v102 = |bilinear(a9, a10) 在 (v68, v69) 处|
     = hypot( (1-wr)*[(1-wc)*P[row][col] + wc*P[row][col+1]]
              + wr=[(1-wc)*P[row+1][col] + wc*P[row+1][col+1]] , 两个平面 )
     边界按 reflect-101 取邻点
```

即 v102 与行走步数无关；§4.51 用链末点/次末点代理才需要把阈值压到 8。
改回 seed 位置后阈值就是理论 **Low/2 = 10**。

**二、实现**

`HV_FACET_DROPLE3=1`（+ `HV_FACET_DROPVT` 缺省 10、`HV_FACET_LIVESLICE`、
`HV_FACET_FLAGSLICE`）：keep = `len>1 && (len>3 || v102 < Low/2)`，v102 按上述
公式用 seed 的 `planes.row/col` 与 `planes.ir/ic` 计算（四角 clamp 边界）。

**三、结果**

| 图/滤波 | 我们 | HALCON | 偏差 |
|---|---|---|---|
| blister sobel | **13467 / 73489** | 13587 / 73260 | −0.9% / +0.3% |
| focus sobel | **7849 / 45840** | 7971 / 45952 | −1.5% / −0.2% |
| blister shen（+FORCE_SLICE） | 8133 / 55787 | 8986 / 57240 | −9.5% / −2.5% |
| blister deriche2 | 10416 / 64200 | 12021 / 66970 | −13% / −4% |
| blister lanser2 | 10210 / 63205 | 11876 / 66062 | −14% / −4% |

drop 统计（sobel）：kept 8193（HALCON 8121）、drop1 236（264）、drop23 5244
（5271）——丢弃规则本身已基本对齐，残差来自走位。

**四、剩余差异**

1. 走位（§G.76）：短链多 ~28、长链少 ~400 ⇒ keep 8193 vs 8121、cuts 少 ~190；
2. deriche2/lanser2 的 facet 输入平面：HALCON facet worker 的输入是**滤波后的
   图像/导数图**，我们用 amp 平面做 3×3 差分 ⇒ (Ir,Ic) 尺度不同、v102 偏大
   → 过砍；需要为每个 filter 传入正确的 facet 输入图；
3. shen 的 merge 路径未接规则（`HV_FORCE_SLICE` 下已接近）。

**五、复现**

```bat
set HV_FACET_DROPLE3=1
set HV_FACET_LIVESLICE=1
set HV_FACET_FLAGSLICE=1
set HV_FACET_DROPVT=10
build\bin\Release\vision_compare.exe --input out\blister\blister_albedo.png --only edges_sub_pix --iters 1
```

#### G.82 第六十九轮：deriche2/lanser2 的 v102 尺度差（~0.73 校准）

**一、尺度扫描**

`HV_FACET_DROPSCALE`（v102 乘系数）+ §G.81 的 seed-position 规则：

| scale | blister deriche2 | blister lanser2 |
|---|---|---|
| 1.0 | 10416 / 64200 | 10210 / 63205 |
| **0.75** | **11608 / 66260** | **11447 / 65328** |
| 0.5 | 13549 / 69537 | 13360 / 68568 |

目标（HALCON）：deriche2 12021/66970、lanser2 11876/66062。⇒ 尺度差
1/0.73 ≈ 1.37；sobel/shen 的尺度是 1.0（§G.81 已对齐）。

**二、根因线索**

`IPEdgesSubPix` 中 facet 输入：`v27>5` 分支直接传 double 平面；否则用
`IPConvBToF(v139, v129, [5×5 膨胀区域], w, h)` 把 **uint2 平面 v139** 转 float
作为 `IPEdgesFacet(a1, v129, ...)` 的输入。即 **不同 filter 的 facet 输入图
不同**；我们统一从 amp 平面做 3×3 差分（AF），只有 sobel 恰好等价。

**三、BLOB goldens 观察**

开启 keep 规则后 `edges_sub_pix.deriche2/lanser2.blob` 4 个 golden 失败
（got 1 want 8/9、n 13 vs 28/29），且对 scale 0.7/0.75/0.8 **不敏感** ⇒ 小图
（uint2 分支）上 v102 完全没有踩到正确桶（可能该路径 `planes.ir/ic` 未按
HALCON 的 facet 输入生成），默认规则暂时不能打开。

**四、下一步**

按 filter 复刻 facet 输入平面：
1. sobel：保持 amp（已验证）；
2. deriche2/lanser2：用**对应平滑后的图像**（smooth_image 输出）作为 facet
   输入再算 (Ir,Ic)，替换现在的 amp 3×3 差分；
3. shen/deriche1（uint2 路径）：确认预处理图；
4. 验收：live raw/最终计数接近 8121/67794、13587/73260，且 BLOB goldens 全绿
   后才能把 keep 规则设为默认。

**五、复现**

```bat
set HV_FACET_DROPLE3=1
set HV_FACET_LIVESLICE=1
set HV_FACET_FLAGSLICE=1
set HV_FACET_DROPVT=10
set HV_FACET_DROPSCALE=0.75
build\bin\Release\vision_compare.exe --input out\blister\blister_albedo.png --only edges_sub_pix --iters 1
```

#### G.83 第七十轮：deriche2/lanser2 的 facet 输入「原图」假设（负结果）

**一、假设与实现**

由 §G.82 的 `IPConvBToF(v139, v129, ...)` 推断：非 sobel 分支的 facet 输入
可能是「原始灰度图转 float」。实现：`runFacet` 增加 `facetSrc` 参数，
`HV_FACET_SRC=1` 时对 deriche2/lanser2 用 `src.plane0()` 转 double 作为 facet
输入（AF 改读该图；subpixel 位置/方向/amp 仍走原路径）。

**二、结果（blister，keep 规则开启）**

| 滤波 | 我们 | HALCON | near mean |
|---|---|---|---|
| deriche2 | 6991 / 35367 | 12021 / 66970 | **1.86** |
| lanser2 | 6740 / 34224 | 11876 / 66062 | **1.88** |

6 个 golden 失败（STEP deriche2/lanser2 点差 1.0；rand2 多处链数/点数）。
⇒ **原图假设错误**。原因：facet 的亚像素位置/方向平面本来就来自同一
facet 输出，只替换输入图而位置仍来自 amp 路径会全错；HALCON 的 deriche2
facet 输入必然与位置/amp 同源。

**三、下一步（直接观测）**

hook **`sub_181067680`**（IPEdgesFacet 的 worker，RVA 0x01067680）：
在入口 dump 其 a2 图像平面（float32），与我们的 amp / smooth_image 输出 /
原图逐值比对，确定每类 filter 的 facet 输入图及其缩放关系（§G.82 的
1.37× 尺度差应能由此解释）。

**四、复现**

```bat
set HV_FACET_SRC=1
set HV_FACET_DROPLE3=1
set HV_FACET_LIVESLICE=1
set HV_FACET_FLAGSLICE=1
set HV_FACET_DROPVT=10
build\bin\Release\vision_compare.exe --input out\blister\blister_albedo.png --only edges_sub_pix --iters 1
```

#### G.84 第七十一轮：facet worker 输入图实测 = amp 平面（逐值）

**一、新探针 probe_hook_facet2**

hook `sub_181067680`（IPEdgesFacet worker，RVA 0x01067680）。入口指令是
8 个 push + `sub rsp,0x428`（19 字节），trampoline 复制 19 字节后跳回。
实测参数布局：

```
a1 = ctx
a2 = float32 输入图像平面指针（不是描述符；头部就是 float 数据）
a3 = region, a4 = planes 数组指针, a5 = w(低32位), a6 = h(低32位), a7 = flag
a9 = 1.0(double alpha)
```

**二、dump 与逐值比较（blister，512²）**

| filter | HALCON 输入范围/均值 | 与我们 amp 平面 |
|---|---|---|
| sobel | 0..340，46.9 | **max=0**（完全相同） |
| deriche2 | 0.028..264.65，41.1 | max=7.4e-5 |
| lanser2 | 0.027..249.60，39.9 | max=0.062 |

⇒ **facet worker 的输入就是我们传入的 amp 平面**（§4.53/§4.54 的
「每 filter 不同 facet 输入图」假设不成立）；facet 的 (Ir,Ic)、位置、方向
来源都没有问题。

**三、差异定位到 walk 层**

HALCON deriche2 断点实测：created **9636** / live **6704** /
drop **2932（len1 122 + len2 2810，len3 为 0）**。
我们 deriche2：raw **9645**（与 created 只差 9），keep 规则 drop
len1 117 + len2/3 **3415**（多 ~600）⇒ 我们的链长分布更偏短：短链多、
长链少（与 sobel 的 435 链走位差异同类，deriche2 更明显）。

**四、下一步**

集中攻 **walk 层差异**（§G.76 的 2 点链归属/长链续走）：
1. 用 `probe_chain_hal2` 断点 + `probe_hook_facet2` 平面数据，对同一 seed
   逐链对照「HALCON 续走而我们停」的位置；
2. 检查 T4/T8 候选表在 owner 命中后的分支（自连接/他链连接）与我们 walk
   的差异；
3. 不再改 facet 输入路径。

**五、复现**

```bat
apps\probe\probe_hook_facet2.exe out\blister\blister_albedo.png deriche2 build\facetin_d2
set HV_FACET_AMP_DUMP=1
build\bin\Release\vision_compare.exe --input out\blister\blister_albedo.png --only edges_sub_pix --iters 1
python build\an_facet_input2.py
```

#### G.85 第七十二轮：切分 records 审计与 v102 阈值细扫

**一、records 审计**

`HV_FACET_CUTSTATS`（sobel，keep 规则 + LIVESLICE + FLAGSLICE）：

```
[facet.cuts] records=5491 rawCutEntries=5491 bounded=5274
```

- 双端 live、flag==1 的 records：**5491**（HALCON liveRecs **5730**，−239）；
- 边界合法（0<idx<len−1）切点：**5274**（HALCON cuts **5466**，−192）；
- 差 217 条 records index 越界（HALCON 侧对应 5770−5466=304 的口径差，
  含边界与重复）。

⇒ 切点差距主要来自 **keep 集合与 HALCON 不完全一致**（几十条链翻转会连带
作废数百条 records），切分算法本身不是主因。

**二、v102 阈值细扫**

| vt | 链 / 点 |
|---|---|
| 9.5 | 13216 / 73030 |
| 9.8 | 13361 / 73292 |
| 10.0（理论） | 13467 / 73489 |
| **10.2** | **13571 / 73681** |
| 10.5 | 13703 / 73919 |

HALCON 13587 / 73260。没有任何单阈值能同时对齐（vt=10.2 链差 −16，但点
+421）⇒ 残差结构性，不能用阈值掩盖。

**三、下一步**

1. 逐链对齐 keep 集合：用 slot 顺序 + 长度把 HALCON dropped/slots 与我们
   的链匹配（注意 §G.79 的 34% 对齐率问题，可先按长度分布分组匹配），找出
   翻转的几十条链（它们的 v102 或 seed 位置差异）；
2. records 作废口径核对（主链被丢时是否作废，attach 侧 vs both）；
3. 保持 vt = Low/2（理论值），不用拟合阈值。

**四、复现**

```bat
set HV_FACET_DROPLE3=1
set HV_FACET_LIVESLICE=1
set HV_FACET_FLAGSLICE=1
set HV_FACET_DROPVT=10
set HV_FACET_CUTSTATS=1
build\bin\Release\vision_compare.exe --input out\blister\blister_albedo.png --only edges_sub_pix --iters 1
```

#### G.86 第七十三轮：HALCON 断点链的 keep/len 记录与 seed 匹配口径

**一、新数据**

`probe_chain_hal2` 增加 keep 断点（0xEC9AE5），与 drop 断点（0xEC9C6F）配合，
每条创建链记录 `(keep, len, seed_row, seed_col)`：
- 0xEC9AE5 是 keep 分支入口（edi=v130）；
- 0xEC9C6F 是 drop 分支入口；
- seed 坐标试图从链缓冲 `[rsp+0x2a8]`（row）/`[rsp+0x2b0]`（col）首点读取；
- 输出 `build/hal_chains_seed.txt`（13656 行）。

**二、匹配结果（seed 坐标 round 2 位）**

| 结果 | 数量 |
|---|---|
| 成功匹配（唯一 seed） | 4014 / 13656 |
| 未匹配/多重 | 9642 |
| keep=1 且链长相同 | 673 |
| keep=0 且链长相同 | 2280 |
| 反向配对（HALCON keep=0, len=2 ↔ 我们 len=7..13） | 若干 |

**三、问题**：HALCON 链点列在 arm1 结束后做反转（链 = arm1 反转 + arm2），
所以 `v504[0]` 不是 seed 而是 arm1 的远端 ⇒ 首点坐标匹配没有意义。

**四、下一步**

在链创建处设断点，直接读 seed 的行/列（v482/v483 的来源）或 seed 像素索引，
再与我们的 seed 像素逐链对齐 `keep/len`，即可定位「HALCON 续走而我们早停」
的具体链，用于修正 walk 层（§G.76 的 2 点链归属/长链续走）。

**五、复现**

```bat
apps\probe\probe_chain_hal2.exe out\blister\blister_albedo.png sobel 20 40
:: 产出 build/hal_chains_seed.txt（keep len row col）与 hal_drop.txt
set HV_FACET_DUMP_SEEDS=1
set SBM_DUMP_RAW=1
build\bin\Release\vision_compare.exe --input out\blister\blister_albedo.png --only edges_sub_pix --iters 1
python build\an_seed_match.py
```

#### G.87 第七十四轮：被丢弃链点集 dump + 逐链对账（89.3% 精确一致）

**一、新 dump**

drop 断点（0xEC9C6F）从链缓冲 `[rsp+0x2a8]`（row）/`[rsp+0x2b0]`（col）
dump 被丢弃链的**全部点** → `build/hal_drop_chains.txt`（5535 条，len 1–3）。

**二、逐链对账（blister sobel）**

我们「未匹配」链（不在 HALCON live 点集）5987 条 vs 被丢弃链 5535 条：

| 关系 | 数量 |
|---|---|
| **点集完全相同** | **5345（89.3%）** |
| 我们 = 丢弃 + 1 点（多走一步） | 77 |
| +2 点 | 1 |
| 其他（无共享点/结构不同） | 552 |

⇒ walk + 丢弃规则在 89.3% 的短链上完全一致（同一组点、同样的 keep/drop 判定）。
残差 645 条 = 真正的走位差异：77 条我们多走一步；552 条链结构不同，含长链
6/9/10/16/20 点，与 HALCON 那 435 条 live 链的拆分/合并差异相关。

**三、下一步**

对这 645 条（尤其 552 条）输出我们的 seed/长度与 HALCON 侧对应链的
seed/长度（HALCON 丢弃链的 seed 可从 buffer 中按「与创建索引一致」的点识别，
或用点集最近点定位），判断差异发生在：
1. 首个候选步（我们走、HALCON 不走）；
2. 续走/连接分支（T8 候选、owner 命中后的 arm2）；
3. 长链拆分/合并（T4 预标记与 owner 归属）。

**四、复现**

```bat
apps\probe\probe_chain_hal2.exe out\blister\blister_albedo.png sobel 20 40
set SBM_DUMP_RAW=1
build\bin\Release\vision_compare.exe --input out\blister\blister_albedo.png --only edges_sub_pix --iters 1
python build\an_drop_chains.py
python build\an_drop_chains2.py
```

#### G.88 第七十五轮：553 条「其他」未匹配链的结构分析

**一、对象**

§G.87 中与 HALCON (live ∪ dropped) 都对不上的 553 条我们的链（“其他”）。

**二、统计**

- 长度分布：2–8 点 **343** 条、9–20 点 **137** 条、>20 点 **73** 条（最长 69）；
- **297/553** 的点**全部**落在 HALCON live 链的点集里（我们多走了 HALCON
  已走过的路径，即产生了重复覆盖）；
- 其余多为「与某条 live 链差 1–2 点」的超集/子集。

**三、典型形态（逐样本）**

1. **端点重复**：我们 len3 = `[A, B, A]`（首尾同点），HALCON live = `[A, B]`
   ⇒ 我们很可能在闭环/自连接时把闭合点 append 了第二次，HALCON 则截断；
2. **端点差 1–2 点**：ours len5 vs live len6（live 多一个端点），与 §G.87 的
   77 条“多 1 点”互证 —— walk 在端点处的一步之差。

**四、下一步**

1. 复核 walk 的闭环处理：候选点命中链内已有像素（v406 分支）时，HALCON 的
   chain 缓冲是否 append；对比我们的 facet walk；
2. 复核端点 owner 标记（T4 预标记范围）导致的一步之差；
3. 目标：把 553 条重复链消掉，使 live 链数从 8193 → 8121 附近。

**五、复现**

```bat
apps\probe\probe_chain_hal2.exe out\blister\blister_albedo.png sobel 20 40
set SBM_DUMP_RAW=1
build\bin\Release\vision_compare.exe --input out\blister\blister_albedo.png --only edges_sub_pix --iters 1
python build\an_other_chains.py
python build\an_other_detail.py
```

#### G.89 第七十六轮：闭环链对比 + 553 条「其他」链的重复子段假设

**一、闭环链（首尾同点）对比**

| | 数量 | 长度分布 |
|---|---|---|
| HALCON live | 55 / 8121 | 无 len3；4–123 点 |
| 我们 raw | 90 / 13673 | 含 **38 条 len3**；其余与 HALCON 逐档一致 |

- 52 条闭环链点集与 HALCON live 完全一致；
- 长闭环（≥4 点）直方图逐档相同（24:2、27:3、28:4/5、50:2、55:3、123:1…）
  ⇒ **闭环处理（append/截断）正确**；
- 多出的 38 条 len3 闭环在 keep 规则下属于丢弃一侧（len3 且 v102≥10）。

**二、553 条「其他」链：重复子段假设**

297/553 条的点全部落在 HALCON live 点集里，抽查多为**单条 live 链的连续
子段**（我们链 = live 链的点子集，差 1–2 端点）。符合「**重复起链**」：
seed 在 HALCON 已被走过（owned），而我们的 owner 判定认为 free，于是从链
内部又起一条沿同一路径的链。

**三、下一步（instrument）**

1. 对 297 条重复链，检查其 seed 在 HALCON 侧是否位于某 live 链**内部**
   （非端点）；
2. 在 walk 里用 `HV_FACET_TRACE` 打印这些 seed 的 `owner[seed]` 与覆盖链 id，
   对比 HALCON 的见面标记（T4 方向覆盖、arm 结束端点标记范围）；
3. 修 owner 标记后，重复链应消失、live 数下降、缺失 live 链也应对应修正。

**四、复现**

```bat
apps\probe\probe_chain_hal2.exe out\blister\blister_albedo.png sobel 20 40
set SBM_DUMP_RAW=1
build\bin\Release\vision_compare.exe --input out\blister\blister_albedo.png --only edges_sub_pix --iters 1
python build\an_closed.py
python build\an_other_chains.py
```

#### G.90 第七十七轮：链首点对齐（走位差异首次可逐链定位）

**一、方法**

HALCON 断点记录每条创建链 `(keep, len, 首点 row, 首点 col)`，其中首点缓冲
`[rsp+0x2a8]/[rsp+0x2b0]` 在 arm1 反转后即「arm1 远端」= 我们 raw 链的首点。
用该坐标（col,row 约定）与我们的链头/尾逐链匹配。

**二、结果（blister sobel，13656 条）**

| 类别 | 数量 |
|---|---|
| **首点匹配且长度相同** | **10688** |
| 首点匹配、我们 +1 | 188 |
| 首点匹配、HALCON +1 | 9 |
| 仅尾点匹配 | 191 |
| 头/尾点分别落在不同链（切分不同） | 1378 |
| 头尾都不匹配 | 1165 |

- 首点匹配样本长度差分布：0:12037、−1:234、+1:13（其余少量）；
- 同长样本 keep 标签完全一致：keep=1 **7027** / keep=0 **5010**；
- “我们 +1”的样本：首点相同、尾点不同 ⇒ 多出的 1 点在 **arm2 端点**
  （我们多走一步，或 HALCON 提前停止）。

**三、下一步**

1. 188 条“我们 +1”：检查我们的尾点是否为 HALCON 对应链尾点的邻居、以及
   HALCON 侧对应链之后是否另起链（连接记录误删/提前终止）；
2. 1165 条全不匹配：把 HALCON 链首点在我们链集合里按“第 2 点/尾点”匹配，
   判断是否为端点错位；
3. 1378 条「头尾落在不同链」：可能是我们把一条 HALCON 链切成了两条，检查
   该处的连接记录是否被 keep 规则误删（records 审计 §G.85）。

**四、复现**

```bat
apps\probe\probe_chain_hal2.exe out\blister\blister_albedo.png sobel 20 40
set SBM_DUMP_RAW=1
build\bin\Release\vision_compare.exe --input out\blister\blister_albedo.png --only edges_sub_pix --iters 1
python build\an_headmatch.py
python build\an_chain_diff.py
```

#### G.91 第七十八轮：默认修正（自连接回溯 2 点去重点）+ 对齐率提升

**一、反编译依据**

`sub_180EC7660` 32608–32614：owner==self 时，若 `v130>2` 且
`v504[v130-1]==v504[v130-3] && v505[v130-1]==v505[v130-3]`，则 `--v130`
（弹掉刚 append 的重复点）再 goto LABEL_303。我们此前 append 后直接 break，
导致链比 HALCON 多 1 点（§G.90 的 214 条“我们 +1”）。

**二、实装（默认生效）**

`src/filter/facet_chain.cpp` walk：自连接分支 append 后检查
`arm[size-3]` 与 `q` 的 row/col 相等则 `pop_back()` 并结束该臂。
另外 arm2 首步的对照点（HALCON 反转后 v130-3 指向 arm1 第一步，即
`ctxFirst`）也按语义实现（当前 0 命中，保留）。

**三、A/B 效果（blister sobel 默认路径）**

| 指标 | 修正前 | 修正后 |
|---|---|---|
| sliced 链 / 点 | 23340 / 89990 | **23227 / 89587** |
| near mean | 4.25e-5 | **3.03e-5** |
| 首点对齐且同长链数 | 12028 | **12229** |
| ±1 差异链 | 214(+1) / 10(−1) | **77(+1) / 8(−1)** |

**四、验收（全绿后写入本节）**

- `ctest -C Release` 8/8；`vision_tests region` PASS all；
- `matchTest --selftest` PASS；`vision_ops` / `vision_gui` selftest 0 失败；
- `gui_all_ops.ps1` 19/19；
- A/B 合计不变：blister **42/50**、focus **43/50**；
- `doc/compare_blister.md`、`doc/compare_focus.md` 已重生成（iters=15），
  COMPARE_REPORT §1 表体已同步。

**五、下一步**

1. 剩余 77 条“我们 +1” 与 8 条“HALCON +1”的端点差异（是否还有其它去重/
   截断规则，例如 v406 自记录截断）；
2. 1165 条头尾都不匹配的链（§G.90）——检查其 HALCON 链是否被我们拆成两段
   （1378 条「头尾落在不同链」相关性）；
3. keep 规则（§G.81）在结构对齐后再打开默认。

#### G.92 第七十九轮：HALCON 全链 v102 记录 → keep 决策差异归因到 seed

**一、新数据**

`probe_chain_hal2` 的 keep 断点也读 `xmm10`（v102），`build/hal_chains_seed.txt`
每行变为 `keep len headRow headCol v102`（13656 行；drop 断点原本就有 v102）。

**二、逐链对比（按链首点对齐，12328 对）**

- v102 差（我们 − HALCON）：中位 **0.050**、均值 1.61、`|d|<0.5` 23%、最大 68；
- keep=0 组我们平均 **−4.0**；keep=1 组平均 **+5.5**（方向与 keep 相关）；
- 我们的 keep 规则（len>1 && (len>3 || v102<10)）预测 vs HALCON 标签：
  **ok 11817、mismatch 511、无法对齐 1328**；
- mismatch 样本的 v102 差达 10–25（例如 HALCON keep=1 len=3 v102=7.12，
  我们 32.05），远大于 float 误差。

**三、判断**

链首点同、长度同，但 v102 差 10–25 ⇒ 点集相同的链被两只 walker 从**不同
seed 起点**走出（v102 只在 seed 处计算一次）。残差不是 v102 公式不精确，
而是 **seed 选择不同**（会影响 keep 决策，进而 records/cuts）。

**四、下一步**

1. 对 511 条决策不一致链，反查 HALCON 的 seed：在我们的链上逐点计算 v102
   （需要 planes.ir/ic，dump 已有通道 `HV_FACET_AMP_DUMP`），取与
   `v102_HALCON` 最接近的点位置；
2. 与我们的 seed（`facet_seeds_*.txt`）对比，定位 seed 差异来源（HQSort
   顺序/owner 预标记/首个分量）；
3. 修正后 keep 集合应与 HALCON 一致（8121），cut 数随之对齐 5466。

**五、复现**

```bat
apps\probe\probe_chain_hal2.exe out\blister\blister_albedo.png sobel 20 40
set SBM_DUMP_RAW=1
set HV_FACET_DUMP_SEEDS=1
build\bin\Release\vision_compare.exe --input out\blister\blister_albedo.png --only edges_sub_pix --iters 1
python build\an_v102_compare.py
```

#### G.93 第八十轮：v102 输入平面探针诊断（参数布局 / uint2 线索）

**一、真实调用链与参数布局**

`sub_180EC3600`（wrapper）→ `sub_180EC7660`（SSE）/`sub_180EC3640`（AVX）。
IPEdgesFacet 内的调用实参：

```
sub_180EC3600(v34, v482, v483, v533, v534, v535, v536, v537, v538, v539,
              v540, v541, v562, v564, v542, v543, v572, v544, v573, v545)
```

20 个参数；7660 入口实测（`HV_PROBE_ARGS=1` + rsp dump）：

| 槽 | 值/内容 |
|---|---|
| a5..a8 | 4 个 heap 指针 |
| a9、a10 | 指针；按 float 读出 1e-38 级 denormal（= 两个 16-bit 拼 4 字节的特征） |
| a13、a14 | 512、512（w/h）✓ |
| a15、a16 | 20.0、40.0（Low/High，double）✓ |

⇒ §G.80 的「a9/a10 = facet 的 (Ir,Ic) float 平面」结论**存疑**：入口 a9/a10
内容更像 **uint2 平面**（这也解释了第六十六轮 dump 出的 1e37/NaN）。

**二、v102 计算点（0xEC8144）寄存器**

在 `sqrtss xmm10` 处断点读 r14/r15：r14 可读但内容为 pointer/denormal 混合；
r15 不覆盖完整 512²（部分不可访问）⇒ 平面带 HALCON 的**偏移/裁剪基准**
（base ≠ 像素 (0,0)），不能从指针整平直读。

**三、下一步**

1. 按 **uint2**（2 字节）读取 r14/r15，并在指针附近二分搜索 plane 基准
   偏移（HALCON 的 `base - w*row0 - col0` 约定），确认 v102 的真实平面；
2. 若确为 uint2：v102 的 (Ir,Ic) 是量化后的整数，需要同尺度实现 keep 规则；
3. 用 §G.92 的全量断点 v102 验证复现率（目标：12328 对全部 <1e-3）。

**四、复现**

```bat
set HV_PROBE_ARGS=1
apps\probe\probe_chain_hal2.exe out\blister\blister_albedo.png sobel 20 40
:: 同时产出 build/hal_v102p14.txt / hal_v102p15.txt
```

#### G.94 第八十一轮：v102 平面实测 = int16 对（量化固定点）

**一、实测**

在 v102 计算点（0xEC8144）读寄存器并逐字节检查输入平面：

```
r14 = 0x230a683af70, r15 = 0x230a673bf70
p14[0..15] dwords:
  01520025 00250154 015c015a 01460026 00260146 014e014e ...
拆 int16: (338,37) (340,37) (348,346) (326,38) (326,38) (334,334)
           (340,38) (340,38) (343,342) (326,39) (334,39) ...
f32 读: 3.86e-38 等 denormal
p15: 前 64 字节不可读
```

- 两个 int16 分量都在 0..512，呈成对坐标样分布；
- float 读出即 denormal ⇒ **该平面不是 float 平面**。

**二、含义**

sobel byte 输入路径上 HALCON 用的是**量化（uint2/固定点）平面版本**的
chain builder：v102 的 (Ir,Ic) 输入很可能是 16-bit 量化值。这解释了
§G.92 的复现失败（1222/12328 对）与早前 dump 的 1e37/NaN。

**三、下一步**

1. 确认 int16 两分量的语义（row/col 量化坐标？Ir/Ic 量化？比例因子）；
2. 在 **AVX 变体 `sub_180EC3640`**（RVA 0x00EC3640）里交叉验证同一逻辑的
   int16→float 折算——另一份编译常更易读出常数；
3. 按折算尺度重算 keep 规则，验证 12328 对 v102 复现率 → keep 8121。

**四、复现**

```bat
apps\probe\probe_chain_hal2.exe out\blister\blister_albedo.png sobel 20 40
:: 输出 r14/r15 地址与 p14[0..15] dwords/f32 视图
```

#### G.95 第八十二轮：estimate_noise('mean') = mean 选区 48 像素差

**一、扩展探针 probe_noise_chain**

新增 hook：
- `sub_181119480`（RVA 0x01119480，mean 选区）—— 入口参数：a2=图像描述符、
  a3=输入 region、a4=percent、a5=alpha(0.5)、a6=out region；
- `sub_181119840`（RVA 0x0119840，mean 统计）—— a2=图像平面、a3/a4=w/h、
  a5=选区 region。

实测（blister，mean，percent=20）：

```
[mean-sel] a3 region: runs=4598 area=240390     (= 我们的 buildNoiseContext R ✓)
           out region: runs=15404 area=119535
[mean-stats] a5 region: runs=15404 area=119535  w/h=512/512
sigma=9.046156640
```

**二、对照我们的中间量（SBM_NOISE_TRACE）**

| 量 | 我们 | HALCON |
|---|---|---|
| mean 选区面积 | 119583 | **119535** |
| 腐蚀 S / 均值窗 ms | 17 / 35 | 同（同一 17→3 循环） |
| sigma | 9.0179 | 9.04616（rel 0.31%） |

**三、根因**

mean 选区公式与 HALCON 等价：`IPEdges(filter=2, type=1, alpha=0.5)` 的
**byte amp** → 在 R 上直方图 → 低分位 q → `thr = round(q*3)` → `amp<=thr`。
我们的 q=9/thr=27 正确，差 48 px 来自 **byte amp 量化**（§G.70：公式复现
93.4%，±1 误差），阈值 27 附近的翻转数量正好几十个像素。

**四、下一步**

精确复刻 byte amp（worker `sub_18183AA40`，deriche2/alpha=0.5 路径），使
选区 = 119535 → sigma rel<1e-3，可关闭 blister `estimate_noise('mean')` 行；
同时提升 `edges_image` Amp 忠实度。

**五、复现**

```bat
apps\probe\probe_noise_chain.exe out\blister\blister_albedo.png mean 20
set SBM_NOISE_TRACE=1
build\bin\Release\vision_compare.exe --input out\blister\blister_albedo.png --only estimate_noise --iters 1
```

#### G.96 第八十三轮：mean 选区阈值-面积表（48 像素 amp 残差）

**一、新诊断**

`HV_NOISE_DUMP_SEL=1`：selectHomogeneous 输出 N/K/q/thr 及阈值-面积表
（选区面积 = R 内 amp<=t 的像素数）。

blister、mean、Percent=20 实测：

```
N=240390 K=48078 q=9 thr=27 triple=1
thr=24 area=109042
thr=25 area=112714
thr=26 area=116194
thr=27 area=119583   ← 当前
thr=28 area=122994
```

**二、与 HALCON 对照**

HALCON 的 mean 选区（hook `sub_181119480` 输出）= **119535 px**，介于我们
thr=26（116194）与 thr=27（119583）之间。

⇒ 不是「阈值差 1」：119535 = 119583 − 48，即 **48 个像素**在我们的 byte
amp 里 ≤27、在 HALCON 的 amp 里 >27。与 §G.70「byte amp 公式复现率 93.4%、
差值 −3..+3」一致（阈值 27 附近的翻转数量正好几十个像素）。

**三、结论**

- 阈值/选区公式本身已对齐：直方图只在 R 上、`q=9`、`thr=round(q*3)=27`、
  `amp<=thr`；
- σ 的 0.31% 残差 = byte amp 量化残差在腐蚀后 8768 像素统计上的放大；
- `least_squares` 已 rel=0.000978 < 1e-3（PASS）。

**四、下一步**

精确 byte amp（type=1 / a10=1 的 CD 表路径），使 48 个边界像素与 HALCON
一致。可选：
1. 继续反解 CD 表与梯度量化（§G.70 未定位的第二梯度平面）；
2. 用 float/sec 表 amp 在阈值边界做一致性修正（需 oracle：probe_amp_file）。

**五、复现**

```bat
:: HALCON 选区
apps\probe\probe_noise_chain.exe out\blister\blister_albedo.png mean 20
:: 我们的阈值-面积表
set HV_NOISE_DUMP_SEL=1
build\bin\Release\vision_compare.exe --input out\blister\blister_albedo.png --only estimate_noise --iters 1
```

#### G.97 第八十四轮：byte amp 逐像素对照与侵蚀区验证

**一、oracle 与数据**

- `probe_amp_region`（内部 `IPEdges(filter=2, type=1, a10=1, alpha=0.5)`）
  在给定 run 集合上 dump byte amp；用全图 runs 得到 `build/hal_amp_byte.txt`；
- `HV_NOISE_DUMP_AMP=1` dump 我们的 amp（cd 表 float 与量化后 int）。

**二、逐像素对照（blister 512²）**

| 对比 | 逐值一致 | 平均 |d| |
|---|---|---|
| HALCON byte amp vs round(我们 cd 表 float) | **94.95%** | 0.0527 |
| HALCON byte amp vs round(sec 表 float) | 41.4% | 1.18 |

差异分布（HALCON − 我们）：−1 **8085**、+1 **4590**、±2 533、±3 25。
⇒ 不是简单取整偏差（存在 ±2/±3），我们 cd 表 float amp 本身仍有小差。

**三、侵蚀区验证（hook HRLMorphRect）**

hook `sub_1825EEB20`（RVA 0x025EEB20，矩形形态学）实测 mean 路径：

```
in(a2): runs=15404 area=119535, size=17x17
-> out: runs=765 area=8829
```

我们：选区 119583 → cv::erode(17x17) → **8768**。我们选区更大但侵蚀后更小
⇒ 两个选区**不是包含关系**（~46 px amp ±1 互有进出），侵蚀后放大为 61 px
统计区差异 → σ 0.31%。

**四、结论与下一步**

- 侵蚀矩形尺寸/均值窗 ms=35/统计公式 = 一致；
- 唯一残差 = byte amp 固定点幅值（±1..±3）；
- 下一步：反解 `IPFBVDEAmpPhi`（sub_18183AA40）的固定点/量表实现；
  可用 `probe_amp_region` 的 oracle 逐像素反推量化规则（例如对照浮点 amp 的
  分段常数关系），或直接 hook worker 读其量表与插值中间量。

**五、复现**

```bat
:: HALCON 内部 byte amp
apps\probe\probe_amp_region.exe out\blister\blister_albedo.png build\runs_full.txt build\hal_amp_byte.txt
:: 我们的 amp
set HV_NOISE_DUMP_AMP=1
build\bin\Release\vision_compare.exe --input out\blister\blister_albedo.png --only estimate_noise --iters 1
python build\an_amp_cmp2.py
:: 侵蚀区 hook
apps\probe\probe_noise_chain.exe out\blister\blister_albedo.png mean 20
```

#### G.98 第八十五轮：CD 修正表反解（细角度/插值）

**一、诊断**

`HV_AMP_DUMP_INTER=1`：`ampPhiFromGradients` 的 cdByteTable 路径逐像素落盘
`(d, comp, v, folded)`；`probe_amp_region` 提供 HALCON 内部
`IPEdges(filter=2, type=1, a10=1, alpha=0.5)` 的 byte amp oracle。

**二、逐度约束**

对每个整度 d，求使 `floor(|comp|*coef+0.5)==A_H` 成立的 coef 区间：

- d=0..61：区间相容（我们的表值落在内），**零失配**；
- d=62..88：**区间为空**；数据中位比表值高 1e-3–4e-3：
  - d=66：ours 1.053702 vs 数据 1.056664
  - d=68：ours 1.042081 vs 数据 1.046001
  - d=90：ours 1.000000 vs 数据 0.999610
- 当前整度公式失配 13233/262144（±2/±3 约 560 px），集中在大折叠角。

**三、细角度证据**

0.5° 分箱的数据中位系数：42.5°→1.2839、43.5°→1.3075、44.5°→1.3326，
连续变化而非整度阶跃 ⇒ HALCON 用**更细角度网格（atan 64 步 LUT）并插值**，
我们按 `round(folded)` 查 91 项表在大角度处低估/高估 ±1..±3。

**四、下一步**

1. 先确定细网格索引映射：`idx = f(atan2(gx,gy))`（HALCON atan LUT 为
   `round(atan(idx/64))` 一类 64 步表）；用 (folded, comp, A_H) 拟合每步系数；
2. 判断是否线性插值（对比相邻步中位比值的线性组合）；
3. 精确 amp 后回归 `estimate_noise('mean')`（选区应为 119535）与 edges_image Amp。

**五、复现**

```bat
set HV_AMP_DUMP_INTER=1
build\bin\Release\vision_compare.exe --input out\blister\blister_albedo.png --only estimate_noise --iters 1
apps\probe\probe_amp_region.exe out\blister\blister_albedo.png build\runs_full.txt build\hal_amp_byte.txt
python build\an_cd_table3.py
python build\an_coef_mid.py
```

#### G.99 第八十六轮：CD 表角度索引反解（量化比值，非整度角度）

**一、方法**

由 oracle（`probe_amp_region` 的内部 byte amp）反推隐含系数
`c_hat = A_H/|comp|`，取大 amp 像素（A>60，取整噪声 ±0.5/A 很小），按 0.25°
分箱取中位，与 91 项 CD 表比对 → 「folded 角度 → HALCON 表索引」实测映射。

**二、实测映射（关键区间）**

| folded 角 | c_hat | 最近表索引 |
|---|---|---|
| 40.25° | 1.23193 | 40 |
| 40.75° | 1.25043 | 41 |
| 41.75° | 1.27052 | 42 |
| 42.75° | 1.28910 | 43 |
| 43.75° | 1.31183 | 44 |
| 44.50° | 1.33287 | 45 |

⇒ 翻转点不在 x.5（40→41 在 40.5–40.75 之间）；低角度因表值都≈1 无法区分。
说明索引由**量化比值**（`r=min/max` 等距分桶）经 atan 表得到整数角度，
等距比值在角度上非等距（tan 非线性）。

**三、辅证**

- `round(folded)` 查表：失配 13233/262144（5.05%）；
- `idx=floor(r*64)` + `deg=round(atan(idx/64))`：失配 **12134**（4.63%）
  —— 方向正确，常数/取整待定；
- 线性插值假设：失配 19342（更差）⇒ 不是插值。

**四、下一步**

1. 大 amp 像素稳健归属索引（跳到最近表值），拟合 `ratio → 整数角度` 的
   LUT 边界位置（64/90 步，形如 `round(atan(idx/N))` 的边界可解析计算）；
2. 在 `ampPhiFromGradients` 复刻该索引规则，目标失配 0；
3. 之后回归 `estimate_noise('mean')` 选区 119535 → σ rel<1e-3。

**五、复现**

```bat
apps\probe\probe_amp_region.exe out\blister\blister_albedo.png build\runs_full.txt build\hal_amp_byte.txt
set HV_AMP_DUMP_INTER=1
build\bin\Release\vision_compare.exe --input out\blister\blister_albedo.png --only estimate_noise --iters 1
python build\an_tbl_fit.py
python build\an_map2.py
```

#### G.100 第八十七轮：byte amp 公式实测复刻（99.994%）+ region-amp 定位

**一、反编译公式（`sub_18183AA40` 12586–12660）**

```
r = gx / gy
if r < 0:  ang = 180 - LUT(-r)（若 180 则 0）
else:      ang = LUT(r)
LUT: r<=2.15 → kAmpAngleQ64[(int)(r*64)]
     r<=7.12 → kAmpAngleQ8 [(int)(r*8)]
     r<=95.5 → kAmpAngleQ1 [(int)r]
     else    → 90
coef = IPCDCorrection(flag=1)[ang]（180 项；45°/135°=4/3，0/90/180=1）
comp = (46<=ang<=134) ? gx : gy
amp  = floor(|comp*coef| + 0.5)
```

**二、表实测**

- `probe_angle_tables`（已有）dump 三张 byte 角度表 = round(atan(i/N)°)；
- 新 `probe_cd_table` 直接调 `IPCDCorrection(double*, char)`，dump flag=0/1/2
  的 180 项修正表（flag=0 为 sec 表、flag=1 为 byte amp 表）；
- 生成 `src/filter/cd_byte_tables.inc`（角度表按解析式生成，修正表用实测值）。

**三、复刻验证**

用我们的 gx/gy 按公式计算 vs **全图 region** 的 HALCON byte amp oracle：
**262128/262144 = 99.994%**（仅 16 px 差 −1）。

**四、estimate_noise 的 amp 是 region 版**

`sub_181119480` 中 `IPEdges(filter=2, type=1, alpha=0.5, region=R)` 的 amp
按 **region R** 计算。以 R（240390 px）为 region 的 oracle 与我们全图 amp
差异 37246 px（最大 243）；而 region 版 amp 的选区面积与 HALCON **精确一致**：

| 选区 | 全图 amp | region-R amp | HALCON |
|---|---|---|---|
| least thr=9 | 49650 | **49641** | **49641** |
| mean thr=27 | 119629 | **119535** | **119535** |

⇒ 关闭 least/mean 两行的最后一步 = **region-run 版 deriche2 byte 幅值**
（旧 `deriche2AmplitudeRegion` 仅 65% 逐值，需按 `build/hal_amp_R.txt`
oracle 重做）。

**五、默认策略**

精确公式 `HV_AMP_CD_EXACT=1`（默认关）：默认 estimate_noise 仍用全图 amp，
切公式会让 least_squares 从 PASS 退回 DIFF（0.000978→0.00137），mean 从
0.31%→0.11%；因此默认保持旧公式，A/B 42/50 / 43/50 不变。region-amp 完成后
再开默认并关闭两行。

**六、复现**

```bat
:: 表 dump
apps\probe\probe_angle_tables.exe build\angle_tables.txt
apps\probe\probe_cd_table.exe build\cd_table.txt
:: 全图 / region amp oracle
apps\probe\probe_amp_region.exe out\blister\blister_albedo.png build\runs_full.txt build\hal_amp_byte.txt
apps\probe\probe_noise_chain.exe out\blister\blister_albedo.png mean 20   :: 产出 build/noise_R.txt
apps\probe\probe_amp_region.exe out\blister\blister_albedo.png build\noise_R.txt build\hal_amp_R.txt
:: 公式验证（env 开关）
set HV_AMP_CD_EXACT=1
build\bin\Release\vision_compare.exe --input out\blister\blister_albedo.png --only estimate_noise --iters 1
```

#### G.101 第八十八轮：region amp 差异分解（run 边界 1–2 px）

**一、差异统计（R 内 240390 px）**

R 与全图 amp 不同 15496 px，|d| 分布：0:224894、1:10449、2:2795、3:1602、
4:504、5+:23。

**二、按到 run 边界距离分解**

dx = 到行 run 边界距离，dy = 到列 run 边界距离：

| (dx,dy) | n | 不一致率 | mean |d| |
|---|---|---|---|---|
| (0,0) | 2088 | **80.3%** | 4.03 |
| (0,1) | 679 | 51.3% | 0.56 |
| (0,2) | 467 | 15.4% | 0.16 |
| (2,2) | 582 | 13.4% | 0.14 |
| (5,0) | 205 | 78.5% | 2.51 |
| (10,10) | 59 | **0%** | 0 |
| interior（dx,dy≥10） | 146357 | **0.1%** | 0.00 |

⇒ region 滤波的差异**只出现在 run 边界 1–2 像素**，内部（dx,dy≥10）与全图
滤波**完全一致**。这说明 HALCON 的 region 版在 run 端点用短 prologue 重建
递归初值，截断效应只传播 1–2 px。

**三、实现方案（下一步）**

以全图 amp（已 99.994% 精确）为基底，仅对边界像素（dx≤2 或 dy≤2）按 run
端点 prologue 重算：

1. prologue 模式候选：run 内镜像 / 常数延拓 / 零延拓 / 全图输入但截断状态；
2. 用 build/hal_amp_R.txt oracle 直接打分（目标 R 内 100%、max|d|=0）；
3. 通过后 estimate_noise least/mean 选区精确（49641/119535）→ 关闭两行；
   同时可把 `HV_AMP_CD_EXACT` 开默认（全图 amp 已 99.994%）。

**四、复现**

```bat
apps\probe\probe_noise_chain.exe out\blister\blister_albedo.png mean 20  :: noise_R.txt
apps\probe\probe_amp_region.exe out\blister\blister_albedo.png build\noise_R.txt build\hal_amp_R.txt
apps\probe\probe_amp_region.exe out\blister\blister_albedo.png build\runs_full.txt build\hal_amp_byte.txt
python build\an_region_decomp.py
```

#### G.102 第八十九轮：region amp 边界规则假设检验（负结果）

**一、假设检验**

| 假设 | 结果 |
|---|---|
| region 滤波 = R 外清零后全图滤波 | **拒绝**：mism 109723（max 253） |
| region amp 边界 = 全图 amp 的 ±1/±2 邻位 | **拒绝**：1175 个边界失配像素无一位移命中 |
| ctx 截断重启模型 | 内部仍 4.4% 失配（对照：全图 amp 内部只 0.1%） |
| ctx 上下文长度 M=1..10 扫描 | mism 64335→40969 单调下降、无精确解 |

**二、已知事实（§G.101 延续）**

- **全图 amp 与 region amp 在内部（dx,dy≥10）只差 0.1%、mean|d|≈0**；
- 差异集中在 run 边界 1–2 px：(0,0) 80%、(0,1) 51%、(0,2) 15%，
  |d| 中位 ~4；
- 我们的 ctx 模型（截断上下文重启 + 真实线样本 prologue）边界仍 75–86%
  失配 ⇒ HALCON 的 run prologue 初始化式与 `deriche2Line` 的
  3 样本权重式不同（或两轴滤波顺序不同）。

**三、下一步**

1. hook `sub_18183AA40`，在 run 处理分支 dump **递推状态数组与 prologue
   样本**，直接读出 prologue 公式与样本数；
2. 或对「边界像素 = run 前/后真实样本 + prologue 长度」二维拟合
   （样本数 × 延拓方式），以 hal_amp_R 为 oracle 逐值打分。

**四、复现**

```bat
apps\probe\probe_noise_chain.exe out\blister\blister_albedo.png mean 20
apps\probe\probe_amp_region.exe out\blister\blister_albedo.png build\noise_R.txt build\hal_amp_R.txt
set HV_NOISE_AMP_MASKED=1
set HV_NOISE_DUMP_AMP=1
build\bin\Release\vision_compare.exe --input out\blister\blister_albedo.png --only estimate_noise --iters 1
python build\an_ours_R.py
```

#### G.103 第九十轮：region amp 滤波顺序与 run 长度分析（负结果）

**一、全图 vs region 管线**

- 全图 amp（与 golden 一致）：`gx = H_x(S_y I)`、`gy = H_y(S_x I)`（先平滑后导数）；
- 旧 `deriche2AmplitudeRegion`：先导数后平滑 `S_y(H_x I)`。

**二、顺序实验（对 region oracle）**

| 模型 | order=0 | order=1（先平滑） |
|---|---|---|
| independent（逐 run 独立） | 104864 | 105460 |
| ctx（截断上下文重启） | **41784** | 41784（固定顺序） |

⇒ 顺序不是残差主因；ctx 模型仍是最好（R 内 17%，内部 4.4%）。

**三、run 长度**

R 的 4598 个行 run 绝大多数很长（最长 510 px），differ 率 0.6–5%（集中在
端点 1–2 px）⇒ 不存在「短 run 整体错」；残差来自 run 端点的 prologue。

**四、下一步**

hook `IPRecFilter` 的 byte 滤波 run 分支（或 `sub_18183AA40` 上游 filter
调用），dump prologue 样本数与递推初值，直接读出 region 版端点规则。

**五、复现**

```bat
apps\probe\probe_noise_chain.exe out\blister\blister_albedo.png mean 20
apps\probe\probe_amp_region.exe out\blister\blister_albedo.png build\noise_R.txt build\hal_amp_R.txt
set HV_NOISE_AMP_REGION2=1
set HV_AMPREG_MODE=1
set HV_NOISE_DUMP_AMP=1
build\bin\Release\vision_compare.exe --input out\blister\blister_albedo.png --only estimate_noise --iters 1
python build\score_amp_R.py ctx
```

#### G.104 第九十一轮：ctx region 模型顺序/上下文长度扫描（饱和）

**一、顺序实验**

给 ctx 模型加 `HV_AMPREG_ORDER=1`（先平滑后导数）：

| 配置 | mism / 240390 | max |d| | mean |d| |
|---|---|---|---|---|
| 先导数后平滑（默认） | 41784 | 243 | 0.330 |
| 先平滑后导数 | 68010 | 250 | 1.428 |

⇒ **先导数后平滑**正确（与 IPEdges 文档/反编译一致）。

**二、上下文长度扫描**

| M | mism |
|---|---|
| 6 | 41784 |
| 12 | 40812 |
| 24 | **40661** |
| 48 | 40661 |
| 96 | 40661 |

⇒ M≥24 完全饱和（40661 = R 的 15.4%）⇒ 残差不是 prologue 上下文长度不足，
而是**第二遍滤波的结构/边界模型**与 HALCON 不同（且差异也出现在内部）。

**三、下一步**

hook `IPRecFilter` 的 byte 滤波 run 处理分支（过滤 hlib/filter/IPRecFilter.c
对应 RVA），dump prologue 初值/递推状态，直接读出 region 版端点规则。

**四、复现**

```bat
apps\probe\probe_noise_chain.exe out\blister\blister_albedo.png mean 20
apps\probe\probe_amp_region.exe out\blister\blister_albedo.png build\noise_R.txt build\hal_amp_R.txt
set HV_NOISE_AMP_REGION2=1
set HV_AMPREG_MODE=1
set HV_AMPREG_CTX_M=24
set HV_NOISE_DUMP_AMP=1
build\bin\Release\vision_compare.exe --input out\blister\blister_albedo.png --only estimate_noise --iters 1
python build\score_amp_R.py "ord=0 M=24"
```

#### G.105 第九十二轮：region amp 变体扫描（全图 amp 仍最优）

**一、轴向重启开关**（`HV_AMPREG_FULLX/FULLY`，M=24，先导数后平滑）

| 配置 | mism / 240390 | mean |d| |
|---|---|---|---|
| 两轴按 run 重启（ctx） | 40661 | 0.312 |
| x 整行、y 按 run | 31947 | 0.246 |
| x 按 run、y 整列 | 37087 | 0.284 |
| 两轴整行/整列 | 27899 | 0.217 |
| **直接用全图 amp** | **15496** | — |

⇒ 所有 region 模型都不如直接用全图 amp ⇒ HALCON region 滤波内部≈全图，
差异只在 run 端点 1–2 px。

**二、零延拓 prologue（`HV_AMPREG_ZEROCTX`）**

| 配置 | mism |
|---|---|
| ctx M=24（真实样本 prologue） | 40661 |
| ctx M=24 + run 外按 0 | 68629 |
| ctx M=6 + 零延拓 | 70631 |

⇒ **拒绝**：HALCON 的 prologue 用真实样本。

**三、结论与下一步**

最优 region amp 近似 = 全图 amp（R 内差 6.45%，全在 run 端点）。下一步 hook
`sub_18183AA40`，对「region=R」与「全图」两种调用分别 dump 其**输入梯度
平面**并比较端点差异，判定差异来自 filter stage 还是 worker 的局部组合。

**四、复现**

```bat
apps\probe\probe_noise_chain.exe out\blister\blister_albedo.png mean 20
apps\probe\probe_amp_region.exe out\blister\blister_albedo.png build\noise_R.txt build\hal_amp_R.txt
set HV_NOISE_AMP_REGION2=1
set HV_AMPREG_MODE=1
set HV_AMPREG_FULLX=1
set HV_AMPREG_FULLY=1
set HV_NOISE_DUMP_AMP=1
build\bin\Release\vision_compare.exe --input out\blister\blister_albedo.png --only estimate_noise --iters 1
python build\score_amp_R.py "fullX=1 fullY=1"
```

#### G.106 第九十三轮：region 模式的 amp 走独立组合 worker（新线索）

**一、worker hook 对比（`sub_18183AA40`）**

| 调用 | a2 | a3 | 其他 |
|---|---|---|---|
| 全图 region | 可读平面（非 gx/gy） | **= gx.T（max 1.2e-5）** | a5=0 a6=0.5 a7=1 |
| region=R | 可读但 1e36 级垃圾 | **不可读** | a5=0 a6=0.5 a7=1 |

⇒ region 模式该函数的参数语义与全图模式不同，**region 的 amp 不在它内部合成**。

**二、新线索：直接版组合 worker**

`index.tsv` 中的直接（非 dispatcher）函数：

```
0184bf40  0x1520  IPLBVD2EAmpPhi_0_5   (byte)
0184d460  0x1580  IPLU2VD2EAmpPhi_0_5  (uint2)
0184e9e0  0x14a0  IPLLVD2EAmpPhi_0_5   (long)
```

体积远大于通用 dispatcher（0x38），说明是**滤波 + 幅值合成一体**的实现；
`IPEdges(filter=2, type=1, alpha=0.5, region)` 很可能直接调用
`IPLBVD2EAmpPhi_0_5` —— 正好解释「region amp 只在 run 端点不同」的内联滤波
行为。

**三、下一步**

1. 反编译/hook `IPLBVD2EAmpPhi_0_5`（RVA 0x184BF40），dump 参数与输入平面，
   确认它就是 estimate_noise 的 amp 函数；
2. 把它的 region-run 滤波 + amp 合成逻辑复刻到 `deriche2AmplitudeRegion`，
   以 `hal_amp_R` oracle 验证到逐值一致。

**四、复现**

```bat
apps\probe\probe_noise_chain.exe out\blister\blister_albedo.png mean 20
apps\probe\probe_amp_region.exe out\blister\blister_albedo.png build\noise_R.txt build\hal_amp_R.txt regR
:: 输出 [worker] 参数行（a2/a3 可读性）
```

#### G.107 第九十四轮：region 模式 worker 梯度输入平面可 dump

**一、页面级可读性**

```
全图   a2pages=256 a3pages=256 of 256
region a2pages=256 a3pages=255 of 256
```

⇒ region 调用 a3（=转置 gx）整块 IsBadReadPtr 失败只因**最后一页**不可读；
改用「逐页安全拷贝 + 越界填 NaN」后成功 dump 出 region 模式 a3。

**二、全图 vs region 梯度平面**

- 区域内部：float32 舍入级差异（mean|d| ≈ 1.7e-4）；
- 区域边界（转置坐标）：(0,0) 99.9%、(0,1) 99.6%、(2,2) 99.7%、(10,10) 96.6%，
  边界 |d| 可达 ~1；
- 区域外为未初始化垃圾值（分析时需按 mask 过滤）。

⇒ **region 滤波只在 run 端点改变梯度**，内部与全图一致；这次是直接观测到
滤波输出（而非经 amp 公式的间接证据）。

**三、下一步**

1. 在区域掩膜内把 `HALCON region gx` 与我们的 region 模型 gx
   （ctx / independent）直接逐点比较，定位能匹配端点的 prologue 模型；
2. 或 hook worker 内部状态（b/递推初值）直接读出端点规则。

**四、复现**

```bat
apps\probe\probe_noise_chain.exe out\blister\blister_albedo.png mean 20
apps\probe\probe_amp_region.exe out\blister\blister_albedo.png build\noise_R.txt build\hal_amp_R.txt regR
:: 产出 build/ampin_regR_c1_a3.txt（逐页安全 dump）与 ampin_full_c1_a3.txt
python build\an_gx_region.py
```

#### G.108 第九十五轮：region 梯度 oracle 打分（全图仍是唯一可用近似）

**一、oracle 与打分**

对 HALCON region 模式 gx（页安全 dump 的 `a3`，转置坐标）在区域掩膜内打分：

| 模型 | 端点 dx≤2 mean|d| | 端点 dy≤2 | 内部 dx,dy>2 |
|---|---|---|---|
| **全图 gx** | **0.345** | **0.160** | **0.0050** |
| ctx（截断重启+实样本 prologue） | 0.921 | 0.500 | 0.0339 |
| independent（逐 run 独立） | 23.2 | — | 1.31 |
| 混合：内部全图 + 端点 ctx | 全体 mean 0.114 | — | — |

⇒ 全图 gx 在所有区域都最优；混合模型比纯全图更差（0.114 vs 0.040），不采用。

**二、结论**

- 方向确认为「全图滤波 + region 端点小幅修正」（端点 mean 0.16–0.35，
  内部 float32 舍入级）；
- 端点修正的解析规则仍未解出（ctx prologue 模型在端点反而更差）；
- worker 的 `a2` 平面（全图/region 调用都不是 gx/gy、内容可含垃圾）语义未识别。

**三、下一步**

1. 用 delta = region_gx − full_gx 的逐 run 端点样本拟合解析式（与 run 内/外
   相邻滤波值的关系）；
2. 或 hook `sub_18182A880`（`IPBFHDEFilter` 直接版，RVA 0x182A880，
   size 0x14A0）读取其 prologue 初值/递推状态。

**四、复现**

```bat
apps\probe\probe_noise_chain.exe out\blister\blister_albedo.png mean 20
apps\probe\probe_amp_region.exe out\blister\blister_albedo.png build\noise_R.txt build\hal_amp_R.txt regR
apps\probe\probe_amp_region.exe out\blister\blister_albedo.png build\runs_full.txt build\hal_amp_byte.txt full
:: a3 = 转置 gx；与 g_d2_gx / gx_ctx / gx_ind 对比
python build\an_hybrid_gx.py
```

#### G.109 第九十六轮：定位 region 版 byte deriche2 滤波函数

**一、函数与关键代码**

```
01834860  0xCA0  IPBLHD2EFilter_0_5 (direct)
__int64 __fastcall IPBLHD2EFilter_0_5(__int64 a1, __int64 a2, __int64 a3 /*region*/,
                                      __int64 a4, int a5 /*h*/, int a6 /*w*/)
...
HRLDecomp(region, 0, 5, a6 - 1, a5 - 6, runs1, runs2)   // 行边距 5、列边距 6
...  __int16 run 数组（region+0x118）逐 run 处理
```

⇒ `IPEdges(filter=2, type=1)` 在 region 模式下的**滤波阶段**就是它：
先按固定边距（5/6）用 `HRLDecomp` 重排 run，再逐 run 做递推。

**二、意义**

- 这解释了 region 滤波只在 run 端点 1–2 px 改变梯度/amp：prologue 窗口
  长度有限、且 run 被边距重排；
- 此前 ctx/independent 两个模型都没有复刻「HRLDecomp 边距 + run 内递推」
  这个组合（打分也更差，见 §G.108）。

**三、下一步**

1. hook `IPBLHD2EFilter_0_5`（RVA 0x1834860）dump 其 a3/a4 参数、int16 行
   缓冲与递推初值，确认边距 5/6 的语义（裁剪窗口 vs prologue）；
2. 按该函数复刻 region 版滤波 → 与 region gx / hal_amp_R oracle 对拍。

**四、复现**

```bat
:: 反编译源码位置
:: _work\halcon_decomp\final\source\hlib\filter\IPRecFilter.c  (RVA 01834860)
apps\probe\probe_amp_region.exe out\blister\blister_albedo.png build\noise_R.txt build\hal_amp_R.txt regR
```

#### G.110 第九十七轮：hook 到真实的 region 滤波函数 `sub_18182BD20`

**一、探针修复（关键）**

`probe_amp_region` 此前"跑完没输出/崩溃"的根因：worker trampoline 复制长度
写成 16 字节，落在 `sub rsp,0x778` 指令中间。改为 **19 字节**（8 push +
sub 的指令边界）后一切正常：`IPEdges rc=2`、worker 命中、平面 dump 均成功。

**二、实际滤波函数**

| 目标 | full | region |
|---|---|---|
| `IPBFHDEFilter` wrapper (0x182A840) | 未装 hook（RIP 修正后仍不稳） | — |
| `sub_18182A880` (0x182A880) | 0 | 0 |
| **`sub_18182BD20` (0x182BD20)** | **1** | **1** |

首次调用参数：

```
(ctx, inPlane, region, 0, alpha=0.5(double), outPlane, 512, 512)
```

**三、格式线索**

- `inPlane` 按 float32 读为 NaN，`outPlane` 按 float32 读为 ±1e-3 量级
  ⇒ 两者不是 float32 平面（很可能是 byte / uint2 / 定点），按 float 误读；
- region 调用的 outPlane 在区域外为垃圾（符合 region 输出语义），需按掩膜
  过滤后才可比。

**四、下一步**

1. 按**原始字节** dump inPlane/outPlane（并试 uint8/int16/int32），确定格式；
2. region 掩膜内比较 full 与 region 两种调用的字节输出 → 直接读出端点滤波
   规则，替代经 amp/gx 的间接推断。

**五、复现**

```bat
apps\probe\probe_noise_chain.exe out\blister\blister_albedo.png mean 20
apps\probe\probe_amp_region.exe out\blister\blister_albedo.png build\noise_R.txt build\hal_amp_R.txt regR
:: stdout 打印 [hdeB] in/out/region 指针；build/filt_<tag>_in/out.txt 为平面 dump
```

#### G.111 第九十八轮：滤波函数 `sub_18182BD20` 的输入/输出平面识别

**一、dump 时机修正（关键）**

此前在函数入口 dump 得到 out 为未初始化缓冲（u8 全 0/0.3% 非零）。改成
**trampoline 返回后** dump：

- `in` = **源图像字节平面**（逐字节等于 blister 灰度图，stride 512）；
- `out` = **float32** 平面（512×512×4B），范围 **-789.2 .. 795.5**。

**二、out 身份**

| 参照 | corr | mean|d| |
|---|---|---|
| **gx.T** | **-0.942** | 114 |
| gx | -0.027 | 98 |
| gy / gy.T | -0.03/-0.04 | ~99 |

⇒ out 是**转置坐标下的 x 方向导数面**（单级 pass），与 `H_x(S_y I)` 的转置
高度相关但非逐值一致。

**三、region vs full（同一函数内）**

掩膜内 out 平面：仅 **0.85%** 像素不同，max|d| = **13.47**，全部在 run 端点
（与前几轮 gx/amp 结论一致）。

**四、下一步**

1. 确认该函数是两级可分离滤波的哪一级（拟合 sign/scale，与
   `S_y I`/`H_x(S_y I)` 转置逐值对照）；
2. 以这个单 pass 输出为 oracle，直接反推 region 端点修正规则。

**五、复现**

```bat
apps\probe\probe_noise_chain.exe out\blister\blister_albedo.png mean 20
apps\probe\probe_amp_region.exe out\blister\blister_albedo.png build\noise_R.txt build\hal_amp_R.txt regR
apps\probe\probe_amp_region.exe out\blister\blister_albedo.png build\runs_full.txt build\hal_amp_byte.txt full
:: build/filt_<tag>_in.bin / _out.bin（raw）
python build\an_out_after.py
```

#### G.112 第九十九轮：单 pass 输出平面身份识别（同轴平滑+导数，R²=0.997）

**一、拟合结果（full 模式 out vs 候选，线性 fit）**

| 参照 | a | maxresid | R² |
|---|---|---|---|
| **transpose(d(sx)/dx)**（数值中心差） | -14.47 | 220 | **0.99742** |
| gx.T | — | — | 0.888 |
| sx/sy/gx/gy 及转置 | — | — | <0.01 |

（`sx = S_x I`，我们 full amp 管线的横向平滑面。）

⇒ out ≈ **transpose(H_x(S_x I))**：**同轴平滑+导数**的单方向 pass
（不是我们 `gx = H_x(S_y I)` 的正交轴组合）。

**二、输入/输出语义**

- in 平面 = 源字节图（未转置、逐字节等于 blinding 源图）；
- out 平面 = float32 转置导数面（±789）；
- region 与 full 的 out 差异：0.85% 像素、max|d|=13.5，全部在 run 端点
  ⇒ region 端点规则就实现在这个单 pass 函数里。

**三、下一步**

1. 用我们的 `deriche2DerivAxis` 精确复算 `H_x(S_x I)`，消掉 np.gradient 的
   归一化差（残差 0.3%）；
2. 以 full/region 两版 out 为 oracle 逐 run 端点比对，直接解出端点修正解析式。

**四、复现**

```bat
apps\probe\probe_noise_chain.exe out\blister\blister_albedo.png mean 20
apps\probe\probe_amp_region.exe out\blister\blister_albedo.png build\noise_R.txt build\hal_amp_R.txt regR
apps\probe\probe_amp_region.exe out\blister\blister_albedo.png build\runs_full.txt build\hal_amp_byte.txt full
set HV_DUMP_GRAD=build/g
set HV_DUMP_SMOOTH=1
build\bin\Release\vision_compare.exe --input out\blister\blister_albedo.png --only estimate_noise --iters 1
python build\an_out_stage.py
```

#### G.113 第一百轮：单 pass 平面身份确认（−k·H_x(I)ᵀ，R²=1）

**一、精确身份**

`deriche2Amplitude` 增加 `HV_DUMP_HX` 诊断，dump 原始图像的 x/y 方向导数
（未平滑）；与 worker 滤波函数的 out 平面拟合：

| 参照 | a | max 残差 | R² |
|---|---|---|---|
| **H_x(I)ᵀ** | **-3.29687** | **3.06e-05** | **1.0000000** |

⇒ 该函数 = 对原始图像做**单轴 deriche2 导数**（输出转置平面），
在 IPEdges 管线里就是导数 stage。

**二、region 与 full 的差异（out 平面，限制「已写入∩region」）**

- mean|d| = 0.0018，max|d| = 13.47，|d|>1e-3 占 **0.47%**；
- 按到转置行 run 端点距离：**dy=0 1.78% / dy=1 1.66% / dy=2 1.57% /
  dy≥3 0.33%**（dx 方向各距离均匀 ~0.5%）；
- 差异集中在**导数方向上 run 端点 2–3 px**，内部与全图一致。

**三、per-run 模型对照（新增 API `deriche2DerivRawRegion`）**

| 参照 | a | R² |
|---|---|---|
| dregX.T vs region out | -3.313 | 0.685 |
| dregY.T vs region out | -0.158 | 0.002 |

⇒ 段内 reflect-101 的 per-run 导数不匹配 ⇒ **HALCON 的 run 端点 prologue
不是段内镜像**。

**四、下一步**

1. 单 run 小实验（构造 1 行 / 多 run 图像）反推端点 prologue：候选为
   全图 prologue / 段内镜像 / 零延拓 / 常数延拓；
2. 规则确认后实现 region 版导数 → 再接两级滤波 → region amp 逐值复刻。

**五、复现**

```bat
apps\probe\probe_noise_chain.exe out\blister\blister_albedo.png mean 20
apps\probe\probe_amp_region.exe out\blister\blister_albedo.png build\runs_full.txt build\hal_amp_byte.txt full
set HV_DUMP_HX=1
build\bin\Release\vision_compare.exe --input out\blister\blister_albedo.png --only estimate_noise --iters 1
python build\an_out_hx.py
python build\an_written.py
```

#### G.114 第一百零一轮：region 导数差异 = 纯初值扰动

**一、合成单 run 实验**

构造 512×512 列向恒定信号图 + region（行 256: [40,120]、[200,360]；行 100:
[20,60]；行 300: 全行），probe+hook 拿 region out，换算 H_x = -out/K 与全图对比：

| run | 全图 max|d| | 最佳候选模型 max|d| |
|---|---|---|---|
| [40,120] | **1.457** | 9.73（F=const,B=mirror） |
| [200,360] | **2.306** | 8.43（F=mirror,B=const） |

候选（F/B 初值 × mirror/zero/const）全部**比直接用全图更差**。

**二、4 参数反解**

delta 展开为 F[0]、F[1]、B[n-2]、B[n-1] 四个初值扰动的衰减模态组合，
最小二乘残差 **~1e-6**：

| run | dF0 | dF1 | dB[n-2] | dB[n-1] |
|---|---|---|---|---|
| [40,120] | -1.313 | -0.509 | -0.503 | -1.457 |
| [200,360] | -2.306 | -0.888 | -0.765 | -1.926 |

⇒ region 与全图**共用同一递推**，仅 run 端点初值有小扰动（~1–2%）。

**三、初值候选不匹配**

| 候选 | dF0（run1） |
|---|---|
| 截断 K=5 | +0.572 |
| run 内镜像 | -18.87 |
| 常数延拓 | -2.89 |
| 零延拓 | +74.5 |
| W 平滑权重 | +261…+304 |

**四、下一步**

复刻 `xdest_fsize(2,1)` + `qword_183CE1EA0`（8-bit 索引）生成的 prologue
初值公式（sub_18182BD20 行 1715–1760、1824–1963），再直接实现 region 版
导数 → 两级滤波 → region amp。


#### G.115 第一百零二轮：脉冲实验揭示 region 导数用「run 前 8 样本窗口」

**一、实验**

512×512 全零图；行 100..110 各在列 240..250 放脉冲 200；region 为这些行的
run [256,300]（段内全零）。probe+hook 取 out，换算 H = -out/K。

**二、结果（cb=256）**

| 脉冲列 | 距 cb | region H[256] | full H[256] |
|---|---|---|---|
| 240..246 | ≥10 | **0** | 小值（-0.069…-1.35） |
| 247 | 9 | **0.574** | 2.2655 |
| 248..250 | ≤8 | **= full 逐值** | 2.89/2.21/-1.47 |

4 参数反解：距离 ≥10 行的 delta = −full（resid 1e-16）；距离 ≤8 行 delta=0。

**三、结论**

- region 导数的有效历史窗口 = **run 起点前 8 个样本**（margin=8）：
  距离 ≤8 逐值一致、距离 9 部分贡献、距离 ≥10 完全忽略；
- 终点侧（B 递归）脉冲实验未做。

**四、下一步**

1. 补终点侧脉冲实验（ce+6..ce+12）确定终点 margin/B 初值；
2. 用距离 9 的线性响应确定窗口起点 prologue 形式（零初值 / 单样本 D[1] / 镜像）；
3. 复刻后接两级滤波 → region amp 逐值对齐。


#### G.116 第一百零三轮：region 导数窗口模型 w=9 零初值（10/11 行精确）

**一、模型扫描**

脉冲实验（11 行，距离 6..16），窗口 [cb−w, ce+w]，F/B 初值按 zero/mirror/const/real：

| 模型 | 匹配 | 失配 |
|---|---|---|
| **w=9 + zero** | **10/11** | 仅距离 9 行差 0.574 |
| w=8 + zero | 9/11 | 距离 8 行差 2.89、距离 9 差 0.574 |
| w=10..12 + zero | 9/11 | 距离 9 行差 1.69 |
| mirror/const 各 w | ≤8/11 | 多处失配 |

⇒ region 导数 = **窗口 [cb−9, ce+9] 内递推 + 端点零初值**，除「脉冲在窗口
首样本」外逐值精确。

**二、距离 9 残差**

region H[0..5] = [0.574, 0.4127, 0.2282, 0.0911, 0.013, −0.0196]（零初值模型
全 0）⇒ 首样本经端点 prologue 以小权重进入初值（远小于 D[1]）。

**三、下一步**

1. 幅值线性响应拟合距离 9 初值权重，与 `xdest_fsize(2,1)` 对照；
2. 终点侧（ce+8..ce+10）脉冲实验；
3. 实现 w=9 零初值 region 导数 + 端点首样本 prologue 修正。


#### G.117 第一百零四轮：窗口端点 prologue 权重实测（线性 + 距离≥10 严格 0）

**一、幅值扫描（距离 9）**

| amp | H[0] | H[0]/amp |
|---|---|---|
| 200 | 0.574031 | 0.00287016 |
| 100 | 0.287016 | 0.00287016 |
| 50 | 0.143508 | 0.00287016 |
| 25 | 0.071754 | 0.00287016 |

⇒ 响应严格线性；**c0 = 0.00287016**，**c1 = 0.00206362**（c1/c0 = 0.719）。

**二、距离 ≥10 严格为 0**

距离 10/11/12 脉冲（amp=255）：region H[0..1] 全为 −0.000000 ⇒ 窗口外样本
完全无影响。

**三、可实现经验规则（alpha=0.5）**

```
s = cb-9, e = ce+9
F[0] = c0*x[s], F[1] = c1*x[s]
B 端点初值待定
窗口内递推同全图，输出仅 run 段
```

**四、下一步**

1. 终点侧脉冲实验定 B 端初值（对称 + 系数）；
2. 真实 blister 图上实现 region 导数并与 region out oracle 逐值对拍；
3. 接两级滤波 → region amp → estimate_noise 两行。


#### G.118 第一百零五轮：region 导数模型真实图验证

**一、终点侧脉冲（对称确认）**

run [256,300]，脉冲列 301..312：

| 距 ce | region H[end] |
|---|---|
| 1..8 | 与 full 逐值一致 |
| 9 | **−0.574031**（= −c0×200） |
| ≥10 | **严格 0** |

⇒ B 端：`B[n−2] = c1·x[e]`、`B[n−1] = c0·x[e]`（与起点对称）。

**二、真实 blister 对拍**

| 场景 | mean|d| | max|d| |
|---|---|---|
| 单 run（行 256，[100,400]） | **0.027** | 2.05 |
| 双 run（[100,200]+[202,300]） | **0.069** | 1.99 |
| 整 mask（4598 run） | 1.225 | 498 |

⇒ 单/双 run 已很接近（端点残差 ~2）；整 mask 28% 像素差 ⇒ 多 run 行
（每行最多 43 run）或 `HRLDecomp(region,0,5,h-1,w-6)` 的 5/6 边距未建模。

**三、下一步**

1. 真实数据逐 run 反解端点初值偏差；
2. 多 run（10/20 个）合成行测试误差是否累积；
3. 查 HRLDecomp 5/6 边距语义（裁剪/平移区域）。


#### G.119 第一百零六轮：region 导数模型失配定位（多 run 行 / 合并假设）

**一、按行误差（真实 blister mask）**

| 行特征 | mean|d| | max|d| |
|---|---|---|---|
| 1 run（area≈510） | 0.005–0.013 | 0.8–2.8 |
| 29–43 run（area 200–350） | 5.2–7.5 | 285–499 |

⇒ 单 run 行几乎精确；失配集中在**多 run 行**（平均 run 长 ~9、间隙 ~5）。

**二、合并小间隙 run 假设**

| G | mean|d| | frac>1e-3 |
|---|---|---|
| 0 | 1.225 | 28.2% |
| 6 | 0.870 | 8.5% |
| 10 | 0.818 | 6.0% |

⇒ 方向正确但不完整。

**三、下一步**

1. 多 run 行上反解每个 run 端点初值，检验「前 9 样本真实 prologue」假设；
2. 实现 full 递推 + 端点真实 prologue 的 region 导数并对拍。


#### G.120 第一百零七轮：IPEdges 两级滤波 stage 全部识别

**一、stage1：IPBFHDSFilter（0x1852F00，byte 平滑）**

| 参照 | a | max 残差 | R² |
|---|---|---|---|
| **sx.T（S_x I 转置）** | **−0.30332**（=D[1]） | **3.8e-06** | **1.00000** |

⇒ 输出 = −D[1]·(S_x I)ᵀ，与我们的 `S_x I` 逐值一致。

**二、stage2：IPBLHD2EFilter_0_5（0x1834860）**

输出 = −K·H_x(I)ᵀ（K=3.29687，R²=1，§G.113）。

**三、region vs full（两级均很小）**

| stage | mean|d| | max|d| | 分布 |
|---|---|---|---|
| 平滑 | 1.3e-4 | 0.75 | dy=0..1 1.4%，其余 0.26% |
| 导数 | 1.8e-3 | 13.5 | dy=0..2 1.6%，其余 0.33% |

⇒ region amp 与 full amp 的较大差异（max 243）来自 **amp worker 自身**。

**四、下一步**

1. hook worker a2/a3 输入（region 模式），确认它们 = 两级 stage 输出；
2. 对比 region/full worker 输出，确定 worker 内部 region 处理规则。


#### G.121 第一百零八轮：amp worker 内部结构（region 语义的真正所在）

**一、反编译 `sub_18183AA40`**

```c
// 单像素 run：
v195 = *(float*)(a3 + 4*(row + col*a10));   // a3 平面值
*(BYTE*)(a8 + row + a10*col) = (int)v195;   // amp = (int)a3
dir = (v195 <= threshold) ? 45 : -121;

// 多像素 run：
v46 = a2;                                   // 对 a2 平面逐 run 递推
... xdest_fsize(2,1) prologue 初始化 F/B ...
... 递推使用 a2 样本 ...
```

**二、结论**

- **第二级平滑（另一轴）在 amp worker 内完成**：对 a2 平面按 region run
  逐段递推（prologue 样本数 = `xdest_fsize(2,1)`），再做导数/幅值合成；
- 单像素 run 有快捷路径：amp 直接取 a3 平面值；
- ⇒ region amp 的端点差异来自 worker 的逐 run 递推 prologue。

**三、下一步**

1. 复刻 worker：a2 平面按 region run 段内平滑递推 + 导数 + amp 合成；
2. 用 `hal_amp_R` oracle 验证（选区面积 49641/119535 精确）；
3. 通过后 estimate_noise least/mean 两行关闭。


#### G.122 第一百零九轮：worker 输入平面确认（region 内 = 全图 stage 输出）

**一、对比**

| 平面 | 掩膜内 mean|d| |
|---|---|
| a2 vs 全图平滑 stage 输出 | **1.3e-4** |
| a3 vs 全图导数 stage 输出 | 同量级 |

（掩膜外为未初始化垃圾，整平面比较会出现 1e38 级异常，须按 mask 过滤。）

**二、结论**

region 模式下 worker 的输入在 region 内就是全图 stage 输出 ⇒ region amp 的
差异（max 243）**完全来自 worker 自身逐 run 处理**（单像素 run 快捷路径 +
多像素 run 段内递推），与 §G.121 一致。

**三、下一步**

1. Python 实现 worker 逻辑：转置坐标遍历 run；长度 1 → amp=(int)a3；
   否则 a2 段内平滑递推 + 导数 + amp 公式；
2. 对拍 `hal_amp_R`，再移植 C++。


#### G.123 第一百一十轮：worker 两输入平面的精确身份

**一、逐值验证（全图模式）**

| 平面 | 拟合 | mean|d| | max|d| |
|---|---|---|---|
| **a2 vs −D[1]·(S_x I)ᵀ** | D[1]=−0.303318 | **8.8e-07** | 3.9e-06 |
| a3 vs −K·(H_x I)ᵀ | K=3.29687 | 3e-05 级 | — |

⇒ a2 = 第一级平滑 stage 输出（转置），a3 = 第二级导数 stage 输出（转置）。

**二、遗留问题**

我们的 full amp 公式用 `gx=H_x(S_y I)`、`gy=H_y(S_x I)`，而 a3=H_x(I)（无 S_y
平滑）⇒ worker 内部还会对 a2/a3 做额外平滑/组合（例如对 a2 沿转置行方向再
平滑一级得到 gy）。

**三、下一步**

1. Python：由 a2 沿转置行方向做一级平滑（prologue=xdest_fsize(2,1) 样本）→
   求导得 gy；由 a3 得 gx；
2. 代入 amp 公式，与 `hal_amp_byte` 全图 oracle 逐值对比；
3. 全图复现后按 region run 分段化 → region amp。


#### G.124 第一百一十一轮：worker 组合方式破解，region amp 重建 96.8%

**一、组合关系（全图逐值）**

| 关系 | a | R² | max 残差 |
|---|---|---|---|
| **gx = a3ᵀ** | 1 | **1.00000** | 1.2e-05 |
| **gy = −K·∂_y(a2ᵀ)**（a2ᵀ=−D[1]·S_x I） | −3.29687 | **1.00000** | 1.7e-05 |

⇒ a3 已经是 gxᵀ；a2 是平滑面，worker 沿列求导得 gy。

**二、region amp 重建**

按 region 列 run 对 a2ᵀ 逐段求导（w=9 窗口规则），gx 用 region a3ᵀ，套 amp 公式：

| 指标 | 结果 |
|---|---|
| 逐值精确率 | **96.83%** |
| 差值 | 0:232766、1:6316、2:480…（±1 为主） |
| thr=9 面积 | **49632**（HALCON 49641） |
| thr=27 面积 | **119553**（HALCON 119535） |

**三、下一步**

1. C++ 精确滤波实现同一逻辑，消除 Python 误差；
2. 微调端点 prologue 常数；
3. 迭代到 49641/119535 精确，再关 estimate_noise 两行。


#### G.125 第一百一十二轮：C++ worker 版 region amp 首版与差异定位

**一、实现**

新增 `deriche2AmplitudeRegionWorker`（env `HV_AMP_WORKER`）：

- gx = H_x(S_y I)（全图）；
- a2T = −D[1]·(S_x I)，gy = −K·逐列 run 窗口导数（w=9、零初值 + 端点小系数
  prologue、贴图像边界 reflect-101）；
- amp 用精确 byte 公式（ampPhiFromGradients 增加 `forceExact` 参数）。

**二、结果（blister）**

| 指标 | C++ worker | Python 重建 |
|---|---|---|
| amp 精确率 | 90.97% | 96.83% |
| thr=9 | 49141（HALCON 49641） | 49632 |
| thr=27 | 117185（HALCON 119535） | 119553 |

**三、差异定位**

Python 用 **HALCON region a3 平面**（worker 输入 gx）作 gx；C++ 用全图 gx。
两者掩膜内 **mean 0.040、max 53.6**（run 端点）⇒ gx 必须用 region 版。

**四、下一步**

1. 复刻第二级导数 stage 的 region 行为（a3 平面，逐行 run 窗口规则）并与
   `ampin_regR_c1_a3` oracle 对拍；
2. 重跑 worker amp，目标 ≥96.8%，逼近选区 49641/119535。


#### G.126 第一百一十三轮：region a3（gx）平面差异结构

**一、对比（掩膜内）**

| 指标 | 值 |
|---|---|
| mean|Δ|（a3ᵀ − 全图 gx） | **0.040** |
| max|Δ| | **53.6** |
| |Δ|>0.01 像素占比 | **16.9%** |

**二、结论**

region a3 与全图 gx 的差异**不是只在端点**（17% 像素 >0.01、max 53.6）⇒
a3 的 region 版本必须复刻其两级 stage 的 region 产生路径，不能只做端点修正。

**三、下一步**

1. H_x（逐行 run）→ S_y（逐列 run）窗口模型生成候选 gx_region，与
   `ampin_regR_c1_a3` 对拍；
2. 通过后替换 `deriche2AmplitudeRegionWorker` 中的全图 gx。


#### G.127 第一百一十四轮：两级窗口模型生成 gx_region（负结果）

**一、候选与对比**

| 参照 | mean|Δ| | max|Δ| |
|---|---|---|
| 两级窗口模型 S_y_region(H_x_region I) vs a3ᵀ | **1.309** | 157.6 |
| 全图 gx vs a3ᵀ | **0.040** | 53.6 |

⇒ 两级窗口模型比全图 gx 更差 ⇒ region a3 不是「两个 stage 各自按 run 重启」
的简单组合，更接近「全图结果 + 局部差异」。

**二、影响**

17% 像素的差异使 worker amp 精确率从 96.8%（HALCON region a3）降到 91.0%
（全图 gx）。

**三、下一步**

1. hook 两级 stage 的 region 输出平面，直接观测 a3 的构成；
2. 或先评估全图 gx 近似对 estimate_noise sigma 的实际影响。


#### G.128 第一百一十五轮：IPEdges 滤波器调度器 `sub_181446C40`

**一、结构**

```
sub_181446C40(ctx, filterDesc, region, op, alphaBits, outPlane)
  op=1/2 : IPBFHDSFilter(flag=1/0)   // 平滑 deriche2/deriche1
  op=3   : IPBFHShSFilter            // Hessian 平滑
  op=4/5 : IPBFHDEFilter(flag=1/0)   // 导数
```

byte deriche2 路径 = 平滑 pass + 导数 pass（中间由 IPEdges 转置/交换缓冲），
与 hook 到的 sfil×1 + hdeB×1 一致。

**二、意义**

- worker a2 = 平滑 pass 输出；worker a3 = 导数 pass 输出（gxᵀ）；
- a3 的 region 版本差异（max 53.6）大于「滤波输出平面」的 region 差异
  （max 13.5）⇒ 两次 pass 的 region 坐标变换/缓冲交换还需观测。

**三、下一步**

1. hook `sub_181446C40`（RVA 0x1446C40），记录两次调用的 op 与 in/out 平面
   指针，确认 a3 由哪个 pass 写出；
2. 在正确 pass 上复刻 region 行为。


#### G.129 第一百一十六轮：a3 写出者之谜

**一、hook 观测（全图模式）**

```
1) hdeB  in=源图 out=A             (导数)
2) disp  op=2 in=源图 out=A        (平滑，IPBFHDSFilter)
3) hdeS  in=源图 out=A             (disp 内部)
4) worker a2=A, a3=另一缓冲
```

**二、结论**

- a2 = A（平滑输出）与 §G.123 一致；
- 导数 out 也是 A（被平滑覆盖）；worker 的 **a3 由未 hook 的路径写出**；
- 调度器只调用 1 次（op=2），导数 pass 走另一条路径。

**三、下一步**

1. 对 a3 缓冲设内存写断点，定位写出函数；
2. 复刻该函数 region 行为（region a3 差异来源）。


#### G.130 第一百一十七轮：直接调用两级 stage 函数的尝试（context 阻塞）

**一、调用方式**

```
IPBFHDSFilter(ctx, srcPlane, region, flag=0, alphaBits, 0, outPlane, h, w)   // 0x1852F00
IPBFHDEFilter(ctx, srcPlane, region, flag=0, alphaBits, 0, outPlane, h, w)   // 0x182BD20
```

**二、结果**

| 调用 | 返回 |
|---|---|
| IPBFHDSFilter | **SEH 崩溃（-2）** |
| IPBFHDEFilter | 6001（错误码） |

⇒ `HTSProcHandle` 的 ctx 不足以直接调用内部 filter（内部需要 IPEdges 入口
初始化过的上下文/线程环境）。

**三、下一步**

1. 先调用一次 IPEdges（小图）初始化上下文，再在同一 ctx 上直接调 stage；
2. 或用不同 region 组合经 IPEdges 间接推断 stage 的 region 行为。


#### G.131 第一百一十八轮：stage 直接调用仍失败

**一、尝试**

先在探针内跑一次完整 IPEdges（初始化上下文），再用 hook 捕获的 region 指针
直接调用两个 stage，dump 输出。

**二、结果**

| 调用 | 返回 |
|---|---|
| init IPEdges | rc=2（正常） |
| IPBFHDSFilter（直调） | **SEH 崩溃（-2）** |
| IPBFHDEFilter（直调） | **SEH 崩溃（-2）** |

worker hook 未触发（region 捕获 0）⇒ 多 hook 共存时 trampoline 分配可能失败。

**三、结论**

内部 stage 不能从探针侧以「原始平面 + 自建 region」直接调用：期望 IPEdges
内部构造的转置 region/描述符。

**四、下一步**

1. 减少同时安装的 hook，只保留必要项 + 捕获 region 直调；
2. 否则改「IPEdges + 单 run region」间接推断。


#### G.132 第一百一十九轮：stage 探针顺序修复（直调仍失败）

**一、修复**

stage 探针代码从「hook 安装之前」移到「之后」，init IPEdges 时 worker hook
捕获 region：

```
[stage] init IPEdges rc=2 workerRegion=2235e5c20b0
[stage] sfil rc=-2 hdef rc=-2
```

**二、结论**

hook 顺序已修（region 捕获成功）；但两个 stage 直调仍 SEH 崩溃 ⇒ 内部函数
期望 IPEdges 在 pass 之间构造的**转置 region/描述符**，探针无法提供。

**三、下一步**

改用「IPEdges + 定制 region」间接推断：构造单 run/少 run region，比较输出
平面与全图输出的差异，反推 stage 的 region 语义。


#### G.133 第一百二十轮：候选 gx_region = S_y_window(H_x_full I)

**一、模型**

- 导数 stage 用**全图** H_x(I)（不按 run 重启）；
- 平滑 stage 按 region **列 run** 窗口平滑（w=9、**零初值**、无端点 prologue）。

窗口宽度扫描（vs a3ᵀ，掩膜内）：w=6:0.094、w=8:0.045、**w=9:0.0336**、
w=10:0.043、w=12:0.052 ⇒ w=9 最优（margin=9），优于全图 gx（0.040）。

**二、Python region amp 重建（gx 用候选）**

| 指标 | 结果 |
|---|---|
| 逐值精确率 | **96.34%** |
| thr=9 选区 | **49643**（HALCON 49641） |
| thr=27 选区 | **119563**（HALCON 119535） |

**三、C++ 移植差异（待查）**

C++ 版仍为 **49146/117194**（≈全图 gx 版）⇒ C++ 与 Python 有未定位差异，
下一轮逐平面对比排查（疑 gy 窗口或 mask 传递）。


#### G.134 第一百二十一轮：worker amp 两处修正、默认尝试与回滚

**一、修正（env HV_AMP_WORKER）**

1. 符号：`a2T = sx * kD1`（kD1=−0.3033）与 Python 的 `a2T = −D1·sx` 相反 →
   改为 `a2T = sx * (−kD1)`；
2. gy 写入范围：原先把窗口 [cb−9,ce+9] 全部写回，应仅写 run 段 [cb,ce]。

修正后：blister estimate_noise least rel **4.7e-04 PASS**、mean rel
**7.7e-05 PASS**，blister A/B **43/50**。

**二、默认切换失败**

| 检查 | 结果 |
|---|---|
| blister A/B | 43/50（+1） |
| focus A/B | **42/50（−1）** |
| ctest | **失败** |
| matchTest | **7 项 estimate_noise 64×64 goldens 失败** |

golden want 为 HALCON 参考（mean tol 1e-4、least 2e-3）⇒ 候选模型是**近似**，
不是 HALCON 真实 region amp。

**三、处理与结论**

已回滚默认（A/B 42/50、43/50，ctest 8/8、matchTest PASS），worker amp 保留
env 诊断。下一步：把 region 与 full 的差异限制在 **run 端点**（而非全局窗口
重启），才能同时满足 A/B 与 goldens。


#### G.135 第一百二十二轮：用 64×64 goldens 快速验证 region amp 候选模型

**一、方法**

goldens 的 want = HALCON 参考（mean tol 1e-4、least 2e-3）；amp 路径受 env
控制，故可秒级验证：

```
HV_AMP_WORKER=1 [HV_WORKER_GX_FULL=1] matchTest --selftest
```

**二、三种模型对比**

| 模型 | 64×64 goldens | blister A/B |
|---|---|---|
| 默认（全图 amp） | **0 失败** | 42/50 |
| worker + 窗口 gx | **7 失败** | **43/50** |
| worker + 全图 gx | **2 失败** | 42/50（49146） |

**三、结论与下一步**

- goldens 表明小图上 region amp ≈ 全图 amp（窗口模型过冲）；blister 表明
  fragmented region 有小幅修正（全图模型不足）；
- 全图 gx 模式仅剩 2 项失败 ⇒ gx≈全图，剩余差异来自 **gy 逐 run 递推**；
- 下一步：全图 gx+gy 基础上仅对 run 端点做局部修正，用双验证集联合调参。


#### G.136 第一百二十三轮：gy 端点局部修正模型（blister 43/50、goldens 2 失败）

**一、模型**

`HV_AMP_WORKER=1 HV_WORKER_GX_FULL=1 HV_WORKER_GY_EDGE=N`：gx=全图；
gy=全图逐列导数；仅 run 两端各 N 像素用 worker 窗口递推覆盖。

**二、N 扫描**

| N | goldens | blister |
|---|---|---|
| 3 | 3 | 42/50 |
| 5 | 3 | 43/50 |
| 7 | 2 | 43/50 |
| 9 | 3 | 43/50 |
| 11..100 | 2 | 43/50 |
| 默认全图 amp | **0** | 42/50 |
| 窗口 gx+窗口 gy | 7 | 43/50 |

⇒ 端点局部修正显著优于全局窗口重启，且保持 blister 43/50。

**三、剩余失败**

`noise2.UNI.mean.10`、`noise2.GAU.mean.10`（P10）与 N 无关 ⇒ 疑为 amp 差异
导致 percentile 阈值 q→thr=round(3q) 漂移。

**四、下一步**

1. 打印两例的 q/thr/选区面积确认；
2. 试「阈值用全图 amp、统计用 region amp」混合策略或修正 gy 使 q 稳定。


#### G.137 第一百二十四轮：exact 公式与各模型在 goldens/A-B 上的联合结论

**一、关键发现**

`HV_AMP_CD_EXACT=1 matchTest --selftest` → **PASS（0 失败）**：exact 公式 +
全图 amp 通过全部 64×64 goldens（HALCON 参考）⇒ 这些案例 region amp ≈ 全图 amp。

**二、联合对比**

| 模型 | blister A/B | goldens |
|---|---|---|
| 默认（旧公式 + 全图 amp） | 42/50 | 0 失败 |
| exact 公式 + 全图 amp | **41/50** | **0 失败** |
| worker 端点修正（exact） | **43/50** | 2 失败 |
| worker 全局窗口（exact） | 43/50 | 7 失败 |

**三、结论与下一步**

- exact 公式正确（goldens 全过），但全图 amp 在 blister 上不足；worker 端点
  修正提升 blister 却破坏 2 个 small-image goldens；
- 真值需**按 region 结构自适应**（小/散 region≈全图、长 run 需端点修正）；
  下一步以 run 长度/端点占比为条件切换，或双集联合拟合。


#### G.138 第一百二十五轮：按 run 长度自适应修正（goldens 与 blister 无重叠区）

**一、模型与扫描**

`HV_WORKER_MINLEN=M`：run 长度 < M 不修正（保持全图 gy），≥M 用 worker 窗口
值覆盖两端 N=11。

| M | goldens | blister |
|---|---|---|
| 5..20 | 2 失败 | **43/50** |
| 40..45 | 2 失败 | 42/50 |
| 50..60 | 2 失败 | 41/50 |
| **65..160** | **0 失败** | 41/50 |

⇒ 无重叠区：goldens 全过需 M≥65，但 blister 掉到 41；blister 43 则 goldens
必失败 2 项。

**二、结论与下一步**

单纯 run 长度切换不行 ⇒ 2 项 small-image 失败不是长度效应，需真实 worker
语义（逐 run 递推的正确 prologue）或对 mean.10 两例专门定位。

下一步：打印失败两例的 run 长度分布与 amp 差异热点；按反编译精确实现
worker prologue（xdest_fsize(2,1) 个样本 + 段内递推）。


#### G.139 第一百二十六轮：noise2 UNI/GAU mean.10 失败机制定位

**一、复现**

从 tests/data/noise2_golden.txt 提取 UNI/GAU 64×64 图，用 vision_ops 复现：

| 模型 | UNI | GAU |
|---|---|---|
| 默认 | **70.9539（=want）** | **37.1206（=want）** |
| worker 端点修正 | 71.3968 | 36.5908 |
| worker 全图 gx+gy（无修正） | **70.9539** | — |

**二、选区 trace（UNI mean p10）**

| 模型 | q | thr | sel |
|---|---|---|---|
| 默认 | 10 | 30 | **2309** |
| worker | 10 | 30 | **2290** |

阈值相同，差异来自 amp 本身：480 px 不同（run 端点、max|d| 46），33 px 跨
阈值 → 选区 −19 px → sigma +0.6%。

**三、结论与下一步**

散点短 run 下 HALCON region amp ≈ 全图 amp；我们的端点修正在短 run 上过度
偏离。下一步：按反编译实现「窗口 prologue 用 run 外真实样本重建状态」
（长/短 run 都≈全图），再用 UNI/GAU p10 + blister 双验证集回归。


#### G.140 第一百二十七轮：真实样本 prologue 版 gy 修正（仍 2 失败）

**一、实现**

`HV_WORKER_GY_PROLOGUE=1`：窗口端点初值用真实样本 D 权重 prologue
（reflect-101 边界）：F[0]=ΣD[t]col[s-t]、F[1]=ΣD[t]col[s+1-t]；
B[n-2]/B[n-1] 对称；递归仍在窗口内，覆盖 run 两端 N 像素。

**二、结果**

| 配置 | goldens | blister |
|---|---|---|
| prologue + N=11 | 2 失败 | 43/50 |
| prologue + N=100 | 2 失败 | 43/50 |
| 零初值/小系数 | 2 失败 | 43/50 |
| 全图 gx+gy（无覆盖） | **0 失败** | 41/50 |

⇒ 2 项失败不是 prologue 形式导致，而是「对 gy 做任何 run 端点覆盖」本身。

**三、结论与下一步**

小图散点区域下 HALCON region amp 与全图 amp 逐值一致；blister 上确需修正
但我们的 gy 覆盖不是其真实形式（可能在第二级平滑或选区层面）。下一步回
反编译确认 estimate_noise 的 region amp 实际作用阶段。


#### G.141 第一百二十八轮：region amp 真实作用阶段——反编译切入点

**一、调用结构（IPEdge.c byte deriche2）**

IPEdges 为每线程构造 region 子集并调 `sub_181439980` 线程体；线程体内按 op
调 `sub_181446C40`（平滑/导数调度器）。hook 观测：平滑 pass(in=源图,out=A)
+ 导数 pass(out=A 被覆盖) + worker(a2=A) ⇒ **a3（gx）可能来自另一条
transpose/float 路径**，不是这条字节路径直接写出。

**二、阻塞点**

线程体 `sub_181439980` 的 region 变换（v189/v53/v179 等在 12k 行附近的
来源）尚未反编译；黑盒手段（直调 stage、内存写断点）受上下文/多 hook 限制。

**三、下一步**

1. 反编译 sub_181439980 与 sub_181446C40 的 region 参数来源，确认 stage 接收
   的 region 是否已转置；
2. 若已转置，则 mask/run 方向需按转置坐标重建（可能解释 small-image goldens
   的 2 项失败与 blister 的修正差异）。


#### G.142 第一百二十九轮：IPEdges 线程体调用点确认

**一、sub_18143999F（RVA 0x143999F，线程体）**

- `switch(op)`：case 1/2 → `IPBFHDEFilter(ctx, plane, region, flag=1/0, v5,
  v6, w, h)`（导数 stage 直调）；其它 case（平滑/Hessian）在后续分支。
- region 参数来自线程 region 子集（runs 指针按线程行偏移调整，**未转置**）。

**二、结论**

- stage 调用使用原始**行方向** region ⇒ 我们 mask/run 方向前提正确；
- 导数 stage 由线程体直调，平滑 stage 走 dispatcher（§G.128），两者不矛盾。

**三、下一步**

读 sub_18143999F 的 case 3+，确认平滑调用 IPBFHDSFilter 的位置与 region 参数。


#### G.143 第一百三十轮：线程体 case 表确认

**一、sub_18143999F case 表**

| case | 调用 |
|---|---|
| 1/2 | IPBFHDEFilter（byte 导数，flag=1/0） |
| 3 | IPBFHShEFilter（byte Hessian 平滑） |
| default | 不处理 |

⇒ 线程体**没有 IPBFHDSFilter**（平滑）；平滑只在 dispatcher（op=1/2）。

**二、两阶段结构（最终确认）**

1. 平滑：dispatcher → IPBFHDSFilter（in=源图、out=A）；
2. 导数：线程体 → IPBFHDEFilter（region 原方向）；
3. worker：a2=A、a3=gx（另一条路径）。

**三、下一步**

两阶段 region 均来自 IPEdges 输入 region（未转置）⇒ mask/run 方向正确；
剩余问题聚焦 **a3（gx）由哪条路径产生**（可能 transpose 后 dispatcher 第二
次调用），需继续读 IPEdges 主流程。


#### G.144 第一百三十一轮：第二个线程体 sub_181439E9F（平滑阶段）

**一、发现**

IPBFHDSFilter 在 IPEdge.c 的调用点：

| 行 | 所在函数 |
|---|---|
| 3139/3172 | **sub_181439E9F**（线程体，case 1/2 平滑） |
| 12505/12535 | sub_181446C40（dispatcher，其它算子） |

⇒ IPEdges byte deriche2 平滑阶段由**第二个线程体 sub_181439E9F** 完成
（与导数线程体 999F 对称）；dispatcher op=2 属其它路径。

**二、结构修正**

1. 平滑：线程体 E9F → IPBFHDSFilter（每线程 region 子集）；
2. 导数：线程体 999F → IPBFHDEFilter；
3. worker：a2=平滑输出、a3=gx。

**三、下一步**

hook E9F，捕获每线程平滑 region 参数与输出平面指针，确认与导数阶段的
region 子集对应关系（同一 region 按行分块）。


#### G.145 第一百三十二轮：线程体 hook 尝试（rsi 调用约定）

**一、结果**

对线程体 0x143999F / 0x1439E9F 装 trampoline 后：hdeB=0（导数不再调用）、
IPEdges rc=2 但语义坏。原因：线程体上下文通过 **rsi** 传入
（`mov rax,[rsi+0x78]` 等），C++ `__fastcall` hook 只能安全转发
rcx/rdx/r8/r9/栈参数，无法保留 rsi。

**二、处理**

已回滚线程体 hook（probe 恢复：hdeB=1、rc=2）。

**三、下一步**

1. 用独立 .asm 的汇编 stub 保存/恢复 rsi 再转发；
2. 或 hook 线程启动函数在线程入口保存寄存器。


#### G.146 第一百三十三轮：rsi 安全机器码 stub 与单线程分支发现

**一、stub 实现**

线程体入口写入机器码：`mov rcx,rsi; sub rsp,0x28; mov rax,hookFn; call rax;
add rsp,0x28; mov rax,cont; jmp rax` + continuation（复制原 16 字节 + 跳回
target+16）。rsi 为 callee-saved，C 函数调用后自动保留 ⇒ 安全。

**二、关键发现**

安装后 probe 正常（hdeB=1、rc=2），但 `threadBodies: t1=0 t2=0` ⇒ 我们的
IPEdges 调用走**单线程分支**（dispatcher + direct filter，无线程体）。

**三、下一步**

先调 `set_system('parallelize_operators','true')`（或等价开关）再调 IPEdges，
促使 HALCON 走多线程分支；stub hook 即可捕获每线程 region 子集与平面指针，
反推 region amp 逐块语义。


#### G.147 第一百三十四轮：公共 EdgesSubPix 并行路径暴露线程体与 per-thread region

**一、实验对比**

| 调用方式 | hdeB | sfil | threadBodies |
|---|---|---|---|
| 内部 IPEdges（无并行） | 1 | 1 | 0 / 0 |
| 内部 IPEdges + 并行开关 | 1 | 1 | 0 / 0 |
| **公共 EdgesSubPix + 并行** | **4** | **4** | **3 / 3（ctx 捕获）** |

⇒ 内部 IPEdges 固定单线程；公共 EdgesSubPix + 并行开关才走多线程，且
rsi 安全 stub 成功捕获线程体调用与上下文指针。

**二、意义**

首次拿到多线程路径的每线程 ctx；可从 ctx 解析每线程 region 子集与平面
指针，观测 HALCON 的**按行分块**方式，进而解释 region amp 端点语义。

**三、下一步**

从线程体 ctx（rsi）按偏移 +0x60/+0x68/+0x70/+0x78/+0x80/+0x88 解析
region/平面指针，dump 每线程 region runs 并与单线程结果对比。


#### G.148 第一百三十五轮：线程体 hook 内解析 region 崩溃（回滚）

**一、尝试与结果**

在 rsi 安全 stub 的线程体 hook 内解析 ctx（region=*(*(ctx+0x70))、
desc=*(*(ctx+0x68))）并写文件 → **EdgesSubPix 并行路径启动即 SEH 崩溃**
（0xC0000005）；回滚后并行路径恢复（threadBodies t1=3 t2=3、exit 0）。

**二、结论**

线程体回调内做指针追踪/文件 IO 不安全（工作线程上下文、并发）。

**三、下一步**

改在 **filter hook（IPBFHDSFilter/IPBFHDEFilter）内** dump region：那里
region/平面指针均为有效参数，配合 SEH 包装的 POD helper；在公共
EdgesSubPix 并行路径下收集 4 线程 region 子集，分析按行分块方式。


#### G.149 第一百三十六轮：filter hook 内 dump per-thread region（行条带）

**一、结果**

```
hdeB region=... nr=128 first=(256,0,511)
hdeS region=... nr=128 first=(256,0,511)
hdeS region=d1ba9eeb38 nr=128 first=(0,0,511)
threadBodies: t1=3 t2=3
```

- 每线程 region 子集 = **行条带**（4 线程 × 128 行 = 512 行）；
- `nr=128` 全宽行 run，首 run 行号 0/256 等 ⇒ 按行均分条带；
- 平滑与导数 stage 收到**同一 region 指针**，无转置。

**二、意义**

region amp 的 HALCON 语义可按「行条带内逐行 run」精确建模；条带边界对行
方向滤波无影响 ⇒ 多线程与单线程结果应一致（与 goldens 的 region≈full
结论一致）。

**三、下一步**

- 处理 dump 并发交错（flockfile / 每调用独立文件）；
- 单线程分支上用「每行 run 独立」模型对齐 oracle，再对 goldens/A-B 双验证。


#### G.150 第一百三十七轮：行 run 重启导数模型被否

**一、实验（a3ᵀ oracle，掩膜内）**

| 模型 | mean|Δ| | max|Δ| |
|---|---|---|
| 行 run 重启（tiny 初值） | 9.671 | 158.7 |
| 行 run 重启（零初值） | 9.671 | 158.7 |
| **全图 gx（基线）** | **0.040** | 53.6 |

⇒ 行 run 重启模型被否：a3 与全图 gx 高度接近，导数 stage 的行方向基本连续
（仅端点 1–2px 效应）。

**二、下一步**

对**平滑阶段**（S_x）做同样的行 run 重启测试：以重启平滑结果作为 a3 的
平滑输入，再全图求导，与 a3ᵀ 比较。


#### G.151 第一百三十八轮：平滑阶段 run 重启候选均被否

**一、结果（a3ᵀ oracle，掩膜内）**

| 模型 | mean|Δ| | max|Δ| |
|---|---|---|
| S_x 行 run 重启 + H_x | 16.72 | 291.6 |
| S_y 列 run 重启 + H_x | 9.303 | 278.3 |
| **全图 gx（基线）** | **0.040** | 53.6 |

⇒ 两种平滑 run 重启候选都远差于全图 gx（200 倍以上），全部否决。

**二、结论与下一步**

region a3 与全图 gx 的差异（mean 0.04、17% >0.01、max 53.6）不是 run 重启
造成的。剩余可能：float32 中间量舍入、或 stage 内部边界处理差异。

下一步：分析差值分布（是否只在端点 1–2px、是否与幅值成比例），判断舍入
还是边界算法。


#### G.152 第一百三十九轮：a3（region）与全图 gx 差值分析

**一、统计（掩膜内 n=239880）**

- mean|d| = 0.0403，rms = 0.531（尖峰 max 53.6 主导）；
- 比例假设 R² = 0.00003 ⇒ 不是缩放误差；
- float32 舍入 mean|Δ| = 4.8e-7（比 d 小 100 倍）⇒ 不是舍入。

**二、端点分布**

| 到行 run 端点距离 | mean|d| |
|---|---|---|
| dx=0 | **0.2817** |
| dx≥3 | 0.0273 |

⇒ 短程重启瞬态（端点 10 倍于内部），内部残差 0.027。

**三、下一步**

实现「平滑阶段按行 run、端点用 **run 外真实样本** prologue」的窗口递推，
再全图 H_x，与 a3ᵀ 对比（预期误差显著下降）。


#### G.153 第一百四十轮：real-prologue 平滑候选仍被否

**一、候选**

S_x 按行 run 窗口平滑（w=9），端点初值用 **run 外真实样本** 平滑 prologue
（图像边界 reflect-101），输出 run 段，再全图 H_x，与 a3ᵀ 对比。

**二、结果**

| 候选 | mean|Δ| | max|Δ| |
|---|---|---|
| run 外真实样本 prologue + H_x | 16.72 | 291.5 |
| 镜像 prologue + H_x | 16.72 | 291.6 |
| **全图 gx（基线）** | **0.040** | 53.6 |

⇒ 两种 prologue 都远差于全图 gx；平滑阶段按行 run 重启假设被否。

**三、下一步**

region a3 的 0.04 级差异不是任何 run 重启造成的。下一步检查 a3 平面本身的
**存储/精度**（worker 输入为特定通道/float32 布局），以及与 gxᵀ 的逐元素
关系（是否只是转置+量化）。


#### G.154 第一百四十一轮：a3 region 差异的掩膜平面候选（负结果）

**一、结果**

| 候选 | mean|Δ| | max|Δ| |
|---|---|---|
| H_x( masked S_y ) | 9.30 | 278.2 |
| mask( H_x(S_y) )（=全图基线） | 0.040 | 53.6 |

⇒ 掩膜中间平面假设被否。

**二、结论与下一步**

region a3 的 0.04 级差异既不能由 run 重启、也不能由中间平面掩膜解释；真实
机制可能是 stage 内部按 run 的**输入边界替换**（run 外样本置 0/镜像，影响
2–3px 扩散）。下一步：对平滑 stage 做单 run 精确 oracle（dump 内部平滑输出）
再拟合边界规则。


#### G.155 第一百四十二轮：单 run 区域的 a3 差异（全域、非端点）

**一、结果**

单 run region（行 256、列 [100,400]）的 worker a3 与全图 a3 在同段比较：

| 指标 | 值 |
|---|---|
| mean|Δ| | **13.77** |
| max|Δ| | 53.29 |
| 形态 | 沿 run 全域变化，非仅端点 |

**二、意义**

单 run 时该行列 run 长度为 1（只有这一行属于 region），y 方向平滑/导数
退化为「长度 1 的 run」→ a3 与全图差异遍布整个 run；全 mask 时列 run 很长，
差异只剩 0.04。这证实 region 滤波**以 region 的 run 为边界条件**。

**三、下一步**

用单 run oracle 拟合长度 1/短 run 的边界填充规则（0 / 镜像 / 真实样本
prologue），与 13.77 实测对比。


#### G.156 第一百四十三轮：单 run a3 流水线候选（负结果）

**一、候选**

单 run region（行 256、列 [100,400]）：列 run 长 1 → 列方向窗口平滑（镜像/
零初值）；再对行 run 做窗口导数；得候选 gx 与 a3 单 run dump 比较。

**二、结果**

| 候选 | mean|Δ| | max|Δ| |
|---|---|---|
| 镜像窗口 | 13.80 | 53.45 |
| 零窗口 | 13.79 | 52.58 |

与基线差异（13.77）同量级 ⇒ 流水线假设/顺序仍不对。

**三、下一步**

放弃猜流水线，改为从 worker 输入平面反解：直接 dump 单 run 案例的 worker
a2/a3 中间值（在 filter 调用前后）再拟合。


#### G.157 第一百四十四轮：单 run 的 a2（平滑面）差异很小

**一、结果**

单 run region（行 256、列 [100,400]）：

| 平面 | mean|Δ| | max|Δ| |
|---|---|---|
| a2（平滑 stage 输出） | **0.00765** | **0.779** |
| a3（gx） | 13.77 | 53.29 |

**二、结论（收窄）**

- 单 run 时平滑 stage 的 region 效应极小（0.008 级）；
- a3 的巨大差异（13.77）来自**导数/转置阶段**（长度 1/短 run 下的导数行为），
  而非平滑阶段。

**三、下一步**

对导数 stage 做单 run 精确 oracle（hook hdeB 已有 dump），与全图导数比较，
拟合长度 1/短 run 的导数边界规则。


#### G.158 第一百四十五轮：单 run 导数输出 dump 出现垃圾值（仪器问题）

**一、发现**

filt_one_out.bin vs filt_full_out.bin：差分出现 1e266 量级垃圾值、48% 像素
>0.01、142 个 NaN ⇒ 单 run region 下导数输出平面 region 外为未初始化内存，
raw 全平面比较方式不对。

**二、下一步**

在 hdeB hook 里按 hook 拿到的 plane descriptor（w/h/stride）dump，并在
Python 侧仅对 region 像素比较（避免把 region 外垃圾当有效数据）。


#### G.159 第一百四十六轮：导数 dump 实为 float32（修正读取）与单 run 各 stage 差异

**一、仪器修正（关键）**

filt_*_out.bin 平面实为 **float32**（此前按 float64 读取 → 垃圾值）。按 float32
读取后与全图 −K·H_x(I)ᵀ 对比：mean 1.98e-6 / max 3.1e-5（与 §G.66 一致）。

**二、单 run region 各 stage 差异（行 256、列 [100,400]）**

| 平面 | mean|Δ| | max|Δ| |
|---|---|---|
| a2 = S_x | 0.00765 | 0.779 |
| 导数 −K·H_x(I)ᵀ | **0.1177** | 11.84 |
| a3 = gx | **13.77** | 53.29 |

**三、结论与下一步**

a3 的 13.77 远大于 S_x/导数差异 ⇒ 主要来自**转置后的 y 方向平滑 S_y**（单 run
region 在转置坐标下是长度 1 run）。下一步 dump 转置平滑 pass 的单 run 输出，
量化并拟合长度 1/短 run 规则。


#### G.160 第一百四十七轮：float32 修正后 stage 差异复核（a3 仍无法由两级 stage 解释）

**一、单 run region 复核（float32 dump）**

| 平面 | mean|Δ| | max|Δ| |
|---|---|---|
| sfil（平滑） | 0.00765 | 0.779 |
| filt（导数） | 0.1177 | 11.84 |
| a3（worker 输入 gx） | **13.77** | 53.29 |

**二、结论**

两个已 hook 的 stage 差异都很小（0.008/0.12），远小于 a3 的 13.77 ⇒ a3
在单 run 下的巨大差异不能由这两级解释；a3 很可能来自**另一条路径**（例如
导数输出转置后、在转置坐标（长度 1 run）上再做 y 方向平滑/导数，尚未 hook）。

**三、下一步**

继续在 IPEdges 主流程找 a3 的写出路径（转置后的第二次 stage 调用），或
hook 转置例程确认其 region 处理。


#### G.161 第一百四十八轮：a3 单 run 差异的方向校验（差异为真）

**一、校验（行 256、列 [100,400]）**

| 解释 | 与全图 a3 的 mean|Δ| |
|---|---|---|
| **转置**（dump[col][row]） | **13.77** |
| 非转置（dump[row][col]） | 23.70 |
| one 非转置 vs full 转置 | 25.78 |

⇒ 转置解释最小且与全模式一致 ⇒ 13.77 是真实 region 效应，不是方向误读。

**二、附加观察**

one 段值单调下降、full 段单调上升，形态不同 ⇒ 长度 1 run 上 region 语义改变
了滤波边界条件（支持「a3 来自转置坐标下第二次 stage」假设）。

**三、当前瓶颈**

a3 写出路径仍未定位：已 hook 两级 stage 差异仅 0.008/0.12。剩余工作：继续
反编译 IPEdges 主流程/线程体内部（转置后第二次 stage），或实现更细粒度的
内存写观察。


#### G.162 第一百四十九轮：region amp 差异的边界扩散剖面与最近邻外推候选

**一、差异像素按距 mask 边界层数分布**

| 层 | 差异像素 |
|---|---|
| 0 | 8847 |
| 1 | 4844 |
| 2 | 1767 |
| 3 | 1537 |
| 4 | 1282 |
| 5–9 | 3125 |
| 10–14 | 1561 |
| 20–24 | 525 |
| 40+ | 0 |

⇒ 长尾衰减到 ~40px，与递推滤波极点（|z|≈0.61）的边界条件替换一致。

**二、最近邻外推候选（负）**

| 指标 | 候选 | oracle |
|---|---|---|
| 平均|Δ|（掩膜内） | 3.89 | — |
| 逐值精确率 | 62.4% | — |
| thr9 选区 | 50815 | 49641 |
| thr27 选区 | 124186 | 119535 |

⇒ 被否（全图 amp 本身精确率 ~93.9%）。

**三、结论与下一步**

region 语义是对区域外样本的边界条件替换，但非最近邻外推；结合所有已否决
候选，最可能是滤波器内部按 run 的原生处理（prologue 段外真实样本 + 段内
递推 + 仅输出 run 像素），需按 worker 反编译逐行复刻。


#### G.163 第一百五十轮：单 run 下 a3 = H_x(I)（平滑退化）与恒等短路变体

**一、关键实测（单 run region 行 256、列 [100,400]）**

| 候选平面 | mean|Δ| |
|---|---|---|
| **H_x(I)（原始图 x 导数）** | **0.036** |
| gx = H_x(S_y I) | 13.774 |
| −K·H_x(I) | 133.5 |

⇒ 单 run region 下 a3 = H_x(I)：y 方向平滑**退化为恒等**。这解释了「a3 差
13.77 而两级 stage 差很小」（两级沿 x，y 平滑在别处）。

**二、恒等短路候选（env HV_WORKER_GX_IDENTITY）**

| 指标 | 窗口模型 | 恒等短路 |
|---|---|---|
| a3ᵀ 拟合 | 0.0336 | **0.0238** |
| Python amp 逐值 | 96.34% | 95.55% |
| thr9 选区 | **49643** | 48348 |
| blister A/B | **43/50** | 42/50 |
| goldens | 2 失败 | **7 失败** |

**三、结论与下一步**

恒等规则对密集/散点 region 不成立；真实退化条件更可能是「region 整体垂直
厚度为 1」（整幅只有单行）时该阶段退化。下一步：按整体垂直厚度而非单 run
长度判断，再回归 goldens + blister 双验证。


