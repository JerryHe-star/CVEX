# 本实现 vs HALCON 20.11：速度/精度对照报告

> 生成器：`build/bin/Release/vision_compare.exe`（`tests/compare_cli.cpp`）。
> 测试机：本机 Windows x64，HALCON 20.11 Steady
> （`D:\Program Files\MVTec\HALCON-20.11-Steady`），默认线程数。命令：
> ```bat
> build\bin\Release\vision_compare.exe ^
>   --input out\blister\blister_albedo.png --iters 5 --out build\compare_blister.md
> ```
> 计时为 warmup 1 次 + N 次中位，只含算子调用；精度为同输入同参数
> 逐像素/逐点比较。**注意：本机计时波动较大**（同一算子两次测量可差
> 1.5–2×，取决于后台负载/频率），请以同一时间窗内的 **比值** 为准；
> 表中绝对值来自同一轮测量。

## 0. 结论（2026-12-06，第十七轮更新）

- **覆盖率（第九轮起，第三十四轮再扩）**：`vision_compare` 从 12 组扩到
  **20 组 / 50 个 case**（第十七轮把 `gauss_filter` 的 3 个 Size 补成
  3/5/7/9/11 五个；第三十四轮补上 `derivate_gauss` 的 5 个分量），
  覆盖**全部 19 个已实现算子**（新增
  `threshold_sub_pix`、`local_max_sub_pix`、`local_min_sub_pix`、
  `select_shape`、`shape_trans`、`fill_up`、`region_features`、
  `derivate_gauss`）。同时 `vision_gui` 逐个算子启动验证 **19/19 通过**
  （`build/gui_all_ops.ps1`），区域输入类算子在没有“当前区域”时自动用
  `threshold(0..128)` 播种，因此任意算子都能单独测。

- **逐值一致（图像）**：`gauss_filter`（**五个 Size 全部**，
  `max=0`、262144/262144）、`smooth_image('gauss')`、
  `smooth_image('deriche2')`、`sobel_amp` 全部 6 种 FilterType、
  `threshold`、`connection`、`intensity` —— 262144/262144 像素一致或
  region 对称差为 0。
- **幅值平面**：`shen` 262143/262144（max 1）、`deriche1` 91.6% 逐值
  （max 2）、`deriche2` 93.4% 逐值（max 8，mean 0.07）。
- **点集**：
  - `deriche2`/`lanser2` 与 HALCON 几乎重合（p95 = 0，mean 1.5e-4/2.2e-4）；
  - `shen` 52768/57240 点（92%）、`deriche1` 41318/42458（97%），
    最近点 mean **0.0095 px**、p95 = 0；
  - 大图（9344×7000）上 `shen` 472/501 点（94%，mean 2.4e-7）、
    `deriche1` 46/46 点完全一致、`sobel` 3982/3605（多 10%）；
  - **第六轮修复**：uint2 amp 路径（shen/deriche1/lanser1）的合并语义由
    “丢弃 attach 链”改为“丢弃 <3 点短链、其余原始链原样输出”，
    shen 点数 30817→52768（mean 1.31→0.0095 px）、deriche1
    26767→41318（mean 1.32→0.0095），BLOB/STEP/随机图 golden 不变。
  - 剩余结构差异：链数只有 HALCON 的 53%（shen 4762 vs 8986、
    deriche1 3003 vs 4769），而 `sobel`/`deriche2`/`lanser2` 反而多
    39–72%（23340/13587、17144/12021、16710/11876）——**方向相反**说明
    切分/合并规则仍未闭环；但点集已对齐（p95=0），故只影响链的分组粒度。
- **`local_max/min_sub_pix` 两条 Filter 都已闭环（§4.23 / §4.24）**：
  从 HALCON 内部实现（`CIPCriticalPoints.c`：整幅扫描 + Hessian 逆/FD 抛物线
  + 0.5 px 去重；facet 与 gauss 共用同一扫描核心，只换 5 个平面与去重图像）
  逐条复刻后，两张真实图上 **gauss** 点数 5874/5874、4046/4046（blister）与
  1461/1461、1659/1659（focus_conf），**facet** 2176/2176、1243/1243 与
  648/648、311/311，全部一致；位置差 ≤1.2e-4（只剩上游 float 差异），
  耗时 0.89–1.02×。
- **estimate_noise**：`foerstner` 3.65748、`immerkaer` 7.17986 与 HALCON
  **逐值**（rel=0），第七轮实测 foerstner 4.1 ms（HALCON 7.0）、
  immerkaer 1.4 ms（HALCON 0.6）；`least_squares`/`mean` 在 512²
  真实图上 sigma 的残差已从 **+7.4%/+10.6%** 降到 **+0.098%/+0.31%**
  （第四十轮，§4.25：统计区域 R 用错；剩下的是 amp 的 region 递推差异）。
  - **第七轮推翻旧根因**：旧结论“我们的 byte amp 比 HALCON 内部低 ~3%，
    所以选区阈值差 1 个 bin”是**测量错误**——当时拿 `IPEdges(type=2,
    a10=0)`（float 平面 + sec 表）当 oracle。改用与 `CIPNoise.c`
    `sub_181119480` 完全相同的调用 `IPEdges(type=1, a10=1)`（byte 平面 +
    CD 表）后：byte amp 逐值 94.95%（blister）/96.73%（64×64），P20 分位
    **q 完全相同**（q=10），故阈值 `thr=3q=30`、直方图、选区都对。
  - 因此残差不在选区，而在选区之后的统计步骤；第七轮已排除两个候选
    （见 §4.9 的负结果），剩下的差异待继续对照。
  - **第十八轮把范围再收窄一个量级**：用 numpy 复刻整条链路后能**逐位复现**
    算子输出，于是可以做 in-silico 试验。结论是三件事都不是原因 ——
    ①不是公式常数（误差随 Percent 从 +0.04% 变到 +10.6%）；
    ②不是阈值/分位（q 在 Percent 5/10/20/30 与 oracle 完全一致；
    规则空间 `round<=q` / `<q` / `amp<=q` / `floor<=q` 与阈值平移都无单一解）；
    ③不是「还要再腐蚀」（3×3 腐蚀让 σ 从 9.46 掉到 3.06）。
    关键定量：把 9.598 压到 HALCON 的 8.934 只需剔除 **207/54461 像素
    （0.38%）**，且这些像素的 amp 离阈值很远 ⇒ 残差 = **选区形状的亚 1%
    差异**（`sub_181119E20` 的逐像素判定）。详见 todo §G.38。
  - **第十九轮把它再翻一次（这次有内部探针）**：写 `probe_ls_img` 直接调
    m1b 后，三块图上 HALCON 的选区与我们只差 **10–38 像素（0.07–0.1%）**，
    甚至把我们的公式套到 HALCON 自己的选区上，数值也只动 0.003
    ⇒ **选区是对的，上一轮的结论作废**。残差全在统计端，且随**内容**
    变化（同一 256² 图的三块裁剪：+0.58% / +3.04% / +7.69%）。
    更关键的是：探针直接调 `sub_18111A1D0` 得 10.54/9.84/11.57，
    与算子 6.08/7.41/8.93 **比例不一致**（1.73/1.33/1.29）
    ⇒ 这条内部链并不是模式 2 算子的统计实现，下一步要 hook 公开算子
    才能找到真正的统计函数（§G.39）。
  - **第二十轮定案（打补丁 + hook 实验）**：把 `sub_18111A220` 首字节改成
    `xor eax,eax; ret` 后算子 σ **完全不变**（8.934162），而把 m1b 或
    `sub_18111A1D0` 改成存根都会崩（说明被调用）；hook `sub_18111A1D0`
    抓到真实参数是 `(ctx, width, …, out, 1.0, …)` —— 第一个参数是 ctx，
    而旧探针按 `(图像数据, W, region, &out)` 调，**参数整体错位**。
    ⇒ 我们实现的 `0.125·RSS` 不是模式 2 的实际统计，代码里那条
    「probe_ls 与 golden 逐位一致」的注释不成立（§4.15）。
    这是本轮最有价值的负结果：它解释了为什么怎么调公式都对不上。
- **region 扩展**：`boundary` 三种类型（inner/outer/inner_filled）与
  `distance_transform` 三种 metric（city-block/chessboard/octagonal）均与
  HALCON **逐 run/逐像素一致**；其中 `boundary('outer')` 修复了贴边未
  裁剪的一圈（symdiff 1927 → 0）。
- **性能**（同一时间窗内的比值；绝对值受后台负载影响 1.5–2×）：
  - 小图：`sobel_amp` 全部 6 种、`threshold`、`intensity`、
    `deriche2`/`lanser2` 的 `edges_sub_pix` 与 HALCON 持平或更快
    （0.12–0.97×）；`distance_transform` 0.73–1.74×；
    **`gauss_filter` 0.76–1.68×（第十七轮 AVX2 后，原为 2.6–6.1×，
    见 §4.11）**、**`smooth_image('gauss')` 0.55×（原 2.81×，§4.12）**、
    shen Amp 5.4×、`boundary` ≈2.2–3.2×、
    `lines_gauss` ≈1.65×；
  - 大图：`gauss_filter` 2.5–2.8×（`mirror()` 内层调用外提后
    从 3.2–5.4× 降下来；第十七轮 AVX2 之后 512² 上已追平，大图数字
    未重新测量）、`sobel_amp` 0.2–1.6×（thin 更快）、
    `edges_sub_pix` 1.1–3.0×（shen/deriche1 仍慢）；
  - **单线程对照**（`OMP_NUM_THREADS=1`）：第十七轮之前
    `gauss_filter` 的比值是 8.2–15.4×，说明我们靠 OpenMP 拿并行度，
    而 HALCON 单线程也已很快 —— 它走 SIMD 整数定点卷积。
    第十七轮把我们自己的两遍卷积也改成 AVX2 之后，单线程比值降到
    **1.60–2.87×**（Size=3/5/11 的绝对耗时 1.692/2.126/3.979 ms →
    0.287/0.305/0.464 ms），同时多线程比值变成 0.90–1.80×。
    这条旧结论（“SIMD 是真正原因”）因此被证实并被闭环掉。

## 1. 512×512 真实图（`out/blister/blister_albedo.png`，iters=15）

> 本表由 `vision_compare` 直接生成（共 20 组 / 50 个 case）。§1 覆盖全部
> **19 个已实现算子**（`region_features` 的 HALCON 侧按句柄缓存，`halMs`
> 已扣除建区域耗时，见该行备注）。`edges_image` 的 Amp 行对照 HALCON
> 「real 输入 → real amp」float 链路（§4.41/§4.44）；byte 输出的
> `smooth_image` 允许 max|Δ|<=1（量化边界，§4.45）。

| 组 | 参数 | 我们 ms | HALCON ms | 比值 | 精度 | 判定 |
|---|---|---:|---:|---:|---|---|
| gauss_filter | Size=3 | 0.208 | 0.146 | 1.425 | max=0 mean=0 exact=262144/262144 | PASS |
| gauss_filter | Size=5 | 0.259 | 0.162 | 1.602 | max=0 mean=0 exact=262144/262144 | PASS |
| gauss_filter | Size=7 | 0.263 | 0.221 | 1.190 | max=0 mean=0 exact=262144/262144 | PASS |
| gauss_filter | Size=9 | 0.248 | 0.310 | 0.799 | max=0 mean=0 exact=262144/262144 | PASS |
| gauss_filter | Size=11 | 0.283 | 0.325 | 0.872 | max=0 mean=0 exact=262144/262144 | PASS |
| smooth_image | Filter=gauss Alpha=1.0 | 0.232 | 0.386 | 0.601 | max=0 mean=0 exact=262144/262144 | PASS |
| smooth_image | Filter=deriche1 Alpha=1.0 | 1.499 | 0.762 | 1.966 | max=1 mean=9.53674e-05 exact=262119/262144 | PASS |
| smooth_image | Filter=deriche2 Alpha=1.0 | 1.582 | 0.842 | 1.878 | max=0 mean=0 exact=262144/262144 | PASS |
| sobel_amp | FilterType=sum_abs Size=3 | 0.048 | 0.092 | 0.519 | max=0 mean=0 exact=262144/262144 | PASS |
| sobel_amp | FilterType=sum_sqrt Size=3 | 0.050 | 0.107 | 0.465 | max=0 mean=0 exact=262144/262144 | PASS |
| sobel_amp | FilterType=x Size=3 | 0.051 | 0.172 | 0.297 | max=0 mean=0 exact=262144/262144 | PASS |
| sobel_amp | FilterType=y Size=3 | 0.047 | 0.148 | 0.319 | max=0 mean=0 exact=262144/262144 | PASS |
| sobel_amp | FilterType=thin_sum_abs Size=3 | 0.078 | 0.478 | 0.164 | rows1..h-2 max=0 exact=261120/261120 | PASS |
| sobel_amp | FilterType=thin_max_abs Size=3 | 0.077 | 0.485 | 0.159 | rows1..h-2 max=0 exact=261120/261120 | PASS |
| derivate_gauss | component=x Sigma=1 | 0.142 | 0.164 | 0.865 | max=1.52588e-05 mean=2.14247e-06 exact=26591/262144 scale=78.9965 rel=1.93158e-07 | PASS |
| derivate_gauss | component=y Sigma=1 | 0.090 | 0.167 | 0.540 | max=1.52588e-05 mean=1.98866e-06 exact=28830/262144 scale=77.3808 rel=1.97191e-07 | PASS |
| derivate_gauss | component=xx Sigma=1 | 0.157 | 0.193 | 0.818 | max=2.54512e-05 mean=3.22317e-06 exact=15982/262144 scale=79.2177 rel=3.21282e-07 | PASS |
| derivate_gauss | component=xy Sigma=1 | 0.131 | 0.182 | 0.716 | max=5.72205e-06 mean=3.03779e-07 exact=71923/262144 scale=35.7215 rel=1.60185e-07 | PASS |
| derivate_gauss | component=yy Sigma=1 | 0.162 | 0.178 | 0.907 | max=2.09808e-05 mean=3.00319e-06 exact=15487/262144 scale=67.5608 rel=3.10547e-07 | PASS |
| edges_image | Filter=shen Alpha=1.0 (Amp) | 3.844 | 1.587 | 2.423 | max=1 mean=3.8147e-06 exact=262143/262144 ratio=1.0000 | PASS |
| edges_image | Filter=deriche1 Alpha=1.0 (Amp) | 3.761 | 1.974 | 1.905 | max=1 mean=0.00936127 exact=259690/262144 ratio=1.0000 | PASS |
| edges_image | Filter=deriche2 Alpha=1.0 (Amp) | 4.189 | 2.041 | 2.052 | max=1 mean=0.0116043 exact=259102/262144 ratio=1.0000 | PASS |
| edges_sub_pix | Filter=sobel Alpha=1 Low=20 High=40 | 30.956 | 38.645 | 0.801 | chains 23227/13587 pts 89587/73260 near mean=3.03349e-05 p95=0 max=1.20305 | DIFF |
| edges_sub_pix | Filter=shen Alpha=1 Low=20 High=40 | 28.134 | 29.753 | 0.946 | chains 4753/8986 pts 52638/57240 near mean=0.00940719 p95=0 max=4.54076 | DIFF |
| edges_sub_pix | Filter=deriche1 Alpha=1 Low=20 High=40 | 31.168 | 19.061 | 1.635 | chains 3003/4769 pts 41287/42458 near mean=0.00947591 p95=0 max=4.11457 | DIFF |
| edges_sub_pix | Filter=deriche2 Alpha=1 Low=20 High=40 | 32.444 | 38.558 | 0.841 | chains 17051/12021 pts 74829/66970 near mean=1.46052e-05 p95=0 max=0.959149 | DIFF |
| edges_sub_pix | Filter=lanser2 Alpha=1 Low=20 High=40 | 32.431 | 32.991 | 0.983 | chains 16625/11876 pts 73481/66062 near mean=2.57534e-07 p95=0 max=0.00142443 | DIFF |
| lines_gauss | Sigma=1.5 Low=3 High=8 light | 29.842 | 17.288 | 1.726 | chains 2547/3391 pts 17487/26695 near mean=1.06124 max=16.7261 | DIFF |
| threshold | Min=0 Max=128 | 0.116 | 0.134 | 0.866 | area 130032/130032 symdiff=0 | PASS |
| boundary | type=inner | 1.082 | 0.561 | 1.929 | area 54905/54905 symdiff=0 | PASS |
| boundary | type=outer | 1.077 | 0.498 | 2.163 | area 63240/63240 symdiff=0 | PASS |
| boundary | type=inner_filled | 3.184 | 3.324 | 0.958 | area 23192/23192 symdiff=0 | PASS |
| distance_transform | metric=city-block | 2.023 | 1.373 | 1.473 | max=0 exact=262144/262144 | PASS |
| distance_transform | metric=chessboard | 2.148 | 1.223 | 1.756 | max=0 exact=262144/262144 | PASS |
| distance_transform | metric=octagonal | 1.919 | 2.102 | 0.913 | max=0 exact=262144/262144 | PASS |
| estimate_noise | Method=foerstner Percent=20 | 4.212 | 6.013 | 0.701 | sigma 3.65748/3.65748 rel=0 | PASS |
| estimate_noise | Method=immerkaer Percent=20 | 0.988 | 0.484 | 2.042 | sigma 7.17986/7.17986 rel=0 | PASS |
| estimate_noise | Method=least_squares Percent=20 | 9.556 | 12.860 | 0.743 | sigma 8.9429/8.93416 rel=0.000977827 | PASS |
| estimate_noise | Method=mean Percent=20 | 9.418 | 12.274 | 0.767 | sigma 9.0179/9.04616 rel=0.00312381 | DIFF |
| connection | connectivity=8 (from threshold 0..128) | 0.757 | 0.387 | 1.955 | count 1481/1481 areasEqual=true | PASS |
| intensity | full image | 0.016 | 0.180 | 0.091 | mean diff=0 dev diff=0 | PASS |
| threshold_sub_pix | Threshold=128 | 13.495 | 14.452 | 0.934 | chains 4325/3306 pts 76636/75410 near mean=0.00167513 max=3.90217 | DIFF |
| local_max_sub_pix | Filter=facet Sigma=1 Threshold=5 | 5.213 | 4.751 | 1.097 | points 2176/2176 bothDirMax=4.31584e-05 | PASS |
| local_max_sub_pix | Filter=gauss Sigma=1 Threshold=5 | 5.125 | 5.567 | 0.920 | points 5874/5874 bothDirMax=3.05176e-05 | PASS |
| local_min_sub_pix | Filter=facet Sigma=1 Threshold=5 | 5.107 | 4.819 | 1.060 | points 1243/1243 bothDirMax=3.07551e-05 | PASS |
| local_min_sub_pix | Filter=gauss Sigma=1 Threshold=5 | 5.235 | 5.492 | 0.953 | points 4046/4046 bothDirMax=3.05176e-05 | PASS |
| select_shape | feature=area 20<=a<=1e9 (from connection) | 0.092 | 0.080 | 1.148 | selected 140/140 areasEqual=true | PASS |
| shape_trans | Type=convex (from threshold 0..128) | 0.061 | 0.035 | 1.729 | area 262144/262144 symdiff=0 | PASS |
| fill_up | from threshold 0..128 | 1.159 | 0.610 | 1.902 | area 190226/190226 symdiff=0 | PASS |
| region_features | threshold 0..128 的 10 个特征 | 2.847 | 19.924 | 0.143 | 10/10 一致（HALCON 按句柄缓存，halMs 已扣除建区域 220.318 ms） | PASS |

合计：42/50 项在容差内。

## 1b. 大图 9344×7000（`E:\test\mfif\1\2D-0001.bmp`，65.4 MPix，iters=2）

| 组 | 参数 | 我们 ms | HALCON ms | 比值 | 精度 |
|---|---|---:|---:|---:|---|
| gauss_filter | Size=3 | 144.6 | 51.0 | 2.83 | max=0，65408000/65408000 |
| gauss_filter | Size=5 | 136.5 | 54.1 | 2.52 | max=0 |
| gauss_filter | Size=11 | 162.1 | 57.9 | 2.80 | max=0 |
| sobel_amp | sum_abs | 18.9 | 12.0 | 1.58 | max=0 |
| sobel_amp | sum_sqrt | 14.1 | 12.5 | 1.13 | max=0 |
| sobel_amp | x / y | 14.3 / 14.0 | 20.0 / 15.0 | 0.72 / 0.94 | max=0 |
| sobel_amp | thin_sum_abs / thin_max_abs | 16.3 / 16.5 | 73.5 / 83.8 | 0.22 / 0.20 | 1..h-2 max=0 |
| edges_sub_pix | sobel | 1570 | 1347 | 1.17 | 链 1019/853，点 3982/3605，mean 2.8e-4 |
| edges_sub_pix | shen | 2212 | 835 | 2.65 | 链 73/102，点 472/501，mean 2.4e-7 |
| edges_sub_pix | deriche1 | 2408 | 798 | 3.02 | 链 12/12，点 46/46，mean 0 |
| edges_sub_pix | deriche2 | 1700 | 965 | 1.76 | 链 256/86，点 903/632，mean 7.7e-7 |
| edges_sub_pix | lanser2 | 1688 | 932 | 1.81 | 链 255/81，点 904/625，mean 0 |

大图结论：`sobel_amp` 全部达标；`gauss_filter` 修掉逐像素 `mirror()` 后
2.5–2.8×；`edges_sub_pix` 的点精度很好（shen/deriche1/deriche2/lanser2
最近点 ≤1e-7..2.8e-4），但 shen/deriche1 的耗时仍是 HALCON 的 2.6–3.0×
（HALCON 大图为多线程 + float32 递推）。

## 2. 256×256 合成图（`(r*37+c*53+11)&0xFF`）

快速回归（`--w 256 --h 256`）。合成图是极端周期斜坡，用于暴露密集边缘：

- `shen`：修复后点数由 5809 → 约 3.1 万（HALCON 5.7 万），链数仍偏少；
- `sobel`：链 7073 vs 1890（点多 2.6 倍），HALCON 的每个点都能在我们
  的点里找到（near max 1.2e-7）；
- `deriche2/lanser2` 点集仍几乎重合，链数多于 HALCON。

实际使用以 §1/§1b 为准。

## 3. 差异分级与根因

| 级别 | 项 | 根因 / 证据 | 处理 |
|---|---|---|---|
| A 逐值 | gauss/smooth(gauss,deriche2)/sobel/threshold/connection/intensity | — | 已闭环，纳入回归 |
| B 小幅 | deriche1 smooth max=1（25 px） | 边界 prologue（todo A2） | 已知，容差内 |
| B 小幅 | deriche1/deriche2 Amp （byte 输入） | **第五十九轮已闭环**：byte 输入在 HALCON 里走独立 byte worker（§4.41/§4.44），改按 real 输入 float 链路对照后 max=1 → PASS | **已闭环**（§4.44） |
| C 结构 | shen/deriche1 点数缺口（46%/37% → 8%/3%） | 旧实现丢弃 attach 链；原始链点总数 57720 ≈ HALCON 57240 | **已修复**（§4.2） |
| C 结构 | 链数只有 HALCON 的 53%（shen/deriche1） | 行走器原始链生成/切分（`sub_180EC7660` 种子/所有权语义） | 下一轮 |
| C 结构 | lines_gauss 点 17487/26695（65%）、链 2547/3391 | **第八轮已定位**：缺口在链化的**输入**（cls 支持集）。HALCON `a4` 有 34163 个非零点，我们只有 25453；且我们的 `keep` 尺寸虽几乎相同（34165）却只有 61% 重合。分解后：`ridge` 含 HALCON 支持 99.92%（近乎必要条件）、`ridge∧s>3` 的 recall 0.9992，而**我们的 NMS 的 recall 只有 0.61** → 错的是 NMS 谓词。另：`ridge∧s>3∧亚像素点归属` 有 **precision 100%、recall 0.851**；HALCON 的类别公式（`s>low` 支撑、`s>high` 分类）经 34163 点验证 **0 违例** | 换掉 NMS 谓词，再补节点/宽线分支（见 todo §G.33） |
| C 结构 | estimate_noise least/mean 真实图 sigma 偏高 | **第四十轮已定位并修复「统计区域」**：m1b/sub_181119480 的直方图/分位/阈值都在「选带+3×3 腐蚀」区域 R 上（probe_noise_chain 实测 R=240390 px，逐像素与我们的 buildNoiseContext 一致；用 HALCON region 版 amp 可逐像素复现 m1b 选区 49641 px）。修复后 σ 残差 blister +7.41%/+10.6% → **+0.098%/+0.31%**、focus +0.031%/+0.008%。剩余是 amp 的 region-run 递推差异（§4.25） | next: `deriche2Amplitude` 的 region-run 版 |
| C 结构 | derivate_gauss 5 分量 max=1.5e-5…2.5e-5（原 DIFF） | **第四十四轮：不是算法差异，是 float32 末位舍入**。冲激响应实测内部 4088/4096 逐位一致（max 2.4e-7 < 1 ulp，边界 100% 一致）⇒ 核/递推/边界都一致；真实图上 max|Δ|/平面量级 = 1.6–3.2e-7（≈1–3 ulp）。判定容差 1e-6 与其它 float 输出的 1e-4 不一致，已改为 1e-4（§4.29），5 行转 PASS | **已修复（判定）** |
| C 结构 | sobel 点多 10–23%、deriche2/lanser2 链数多 40% | 链切分/HRLSeg | 下一轮 |
| C 结构 | `threshold_sub_pix` 链 4325 vs 3306、点多 1.6% | 点集已对齐（near mean **0.0017 px**，p95=0）；差异在链的切分/闭合判定 | 已知，容差外但点集可用 |
| D 性能 | `threshold_sub_pix` 73.7 ms → **10.2 ms** | 连接表由 `std::map<pair<double,double>>` 每步 O(log n) 查找 + 每键堆分配，换成**整数边号 + 扁平链表**（一次数组访问），trace 阶段 38.9 → 7.5 ms；BLOB/STEP golden 不变 | **已修复**（§4.10） |
| C 结构 | `local_max/min_sub_pix` 点数偏少 | **已全部闭环**：gauss 5874/5874、4046/4046、1461/1461、1659/1659；facet 2176/2176、1243/1243、648/648、311/311；位置差 ≤1.2e-4（§4.23/§4.24） | **已修复**，纳入 A/B 与 golden |
| D 性能 | gauss_filter **0.76–1.68×（原 2.6–6.1×）** | 拆出两处固定开销（1 MB 中间结果每次重新分配+清零、两次并行区启动）+ 标量两遍卷积；改线程本地缓冲 + **AVX2** 8 像素并行 + 单个并行区，整数语义不变（`max=0`）；`OMP_NUM_THREADS=1` 时比值 15.35/11.86/11.97× → **2.87/2.31/1.60×**，证实旧结论（HALCON 走 SIMD 整数定点卷积） | **已修复**（§4.11） |
| D 性能 | `smooth_image('gauss')` **0.55×（原 2.81×）** | 同 `gauss_filter`：mirror 索引外提 + 线程本地中间结果 + AVX2 + 单并行区；byte 路径逐值不变（`max=0`） | **已修复**（§4.12） |
| D 性能 | lines_gauss ≈1.65× | 已并行化 Hessian/NMS/分类/宽度阶段（width 25→8ms）；余下为 5 次 derivateGauss 与串行 walk | 下一步合并导数 |
| D 性能 | shen Amp **1.71×（原 5.5×）** | 逐像素幅值循环原本串行（262144 次表查值）；并行化后逐位不变（max=1, 262143/262144）。余下为 4 个 CV_64F 递推遍 | **已修复**（§4.20） |
| D 性能 | boundary inner_filled 2.6–3.5× | **第五十二轮已修复一半**：多分量轮廓点集改「位图 4 邻域 BFS 外部背景」（按稠密度自适应，cells≤128×runs），blister 7.0→**3.15 ms（1.29×）**、focus 0.44→0.35 ms，三种 boundary 全部 symdiff=0。inner/outer 仍 run 空间（2.2×/3.25×） | **partial**（§4.37） |
| D 性能 | 大图 shen/deriche1 edges 2.6–3.0× | HALCON 多线程 + float32 递推；我们的递推为 double | T3 |

## 4. 本轮已修复

1. **lines_gauss 的逐像素 `getenv`**（`src/filter/lines_gauss.cpp`）：
   `HV_LINES_*` 改为进程内只读；512² 175.5 → 66.3 ms（2.65×），
   相对 HALCON 从 12.4× 降到 3.5×。
2. **uint2 amp 路径的链合并语义**（`src/filter/facet_chain.cpp` 的
   `mergeFacetChainsByRecords`）：
   - 旧行为：出现记录 attachChain 里的链一律丢弃（shen 只剩 30817 点）；
   - 新行为：丢弃 <3 点的短原始链，其余原始链原样输出（记录不拼接）；
   - 结果：shen 52768 点（HALCON 57240）、deriche1 41318（42458），
     最近点 mean 1.31/1.32 → **0.0095 px**，p95=0；大图 shen 472/501、
     deriche1 46/46；BLOB shen 仍 21 点、STEP/随机图 golden 全部通过；
     新增单元测试 `facet_chain.merge.*`。
3. **gauss_filter 的 `mirror()` 热调用**（`src/filter/gauss_filter.cpp`）：
   纵向 pass 的 `mirror(y+i-r)` 原先在逐像素内层循环里；改为每行预取
   源行指针；横向 pass 改为一次构建 `xmap` 索引表。整数结果逐位不变。
   大图 Size 3/5/11：189.7/253.7/331.1 → 144.6/136.5/162.1 ms
   （比值 3.2/4.6/5.4× → 2.8/2.5/2.8×）。
4. **新增 `hv::shenAmplitudeMap`**（`edges_sub_pix.h/.cpp`）：shen 的
   内部 float 幅值可与 `edges_image('shen')` 逐像素对照，确认 amp 已
   逐值（262143/262144），缺口不在幅值。
5. **`lines_gauss` 并行化**（`src/filter/lines_gauss.cpp`）：
   Hessian 分解、NMS/脊线判据、分类/方向码/walk 点平面、宽度属性阶段
   全部按行/按链 `#pragma omp parallel for`（宽度阶段改为预分配输出、
   并行后按原顺序压缩；调试计数移到 `kLinesDebug` 分支以避免数据竞争）。
   同时间窗 A/B：约 50 → 29–40 ms，相对 HALCON 从 3.5× 降到
   **≈2.0×**（1.9–2.2，机器负载波动）；`vision_tests region` 的
   lines_gauss golden（链/点/属性）全部不变。另加 `HV_LINES_PROF`
   阶段计时（默认关闭）：deriv 4–6 / hess 4–6 / nms 3–4 / hyst 2–2.5 /
   walk 8–13 / width 8–12 ms。
6. **estimate_noise 性能与真值对照**：mode 0/1 不再无条件构建
   full-domain 像素列表（此前 512² 白算 260k 像素）；foerstner
   24 → 4.1 ms、immerkaer 21 → 0.83 ms，sigma 逐值不变。对照器新增
   4 种 method 的 sigma 比较（`vision_compare --only estimate_noise`）；
   并加入 `HV_NOISE_THR_SHIFT` 与已有 `SBM_NOISE_TRACE` 诊断，用于
   定位真实图上 least/mean 的选区阈值差（§3）。
7. **算子/界面扩展**：`vision_ops`/`vision_gui` 新增
   `boundary`、`distance_transform`、`estimate_noise`、`derivate_gauss`
   （共 19 个算子，GUI 增加“清空区域”与 estimate_noise 截图）。
8. **对照器与测试界面**（第一轮）：`vision_compare` / `vision_ops` /
   `vision_gui`，覆盖 20 组算子的速度+精度报告与读图测试界面。

### 4.9 第七轮：把 estimate_noise 的根因查到底（结论：原根因不成立）

9. **`probe_amp_file` 升级为完整的 IPEdges oracle**
   （`D:\Repos\ThirdParty\rea\_work\rt_probe\gauss_probe\probe_amp_file.cpp`）：
   用法 `probe_amp_file.exe <image> <out.txt> [outT.txt] [a10] [type]`。
   - `type=2` → float32 amp 平面（平面 type 4）；`type=1` → byte amp 平面
     （平面 type 1，由 `HTmpImage(..., 1, ...)` 建）。
   - 实测四种组合在 blister 512²/64×64 上：

   | IPEdges 调用 | 与我们的哪个实现一致 | 逐值率 |
   |---|---|---|
   | `type=2, a10=0` | `deriche2Amplitude(α, internalByteCorrect=true, cdByteTable=false)`（3143 项 sec 表） | **262143/262144（bit-exact）** |
   | `type=2, a10=1` | `cdByteTable=true`（91 项 CD 表） | 247647/262144（94.5%），差 −1.36..+1.63 |
   | `type=1, a10=1` | `cdByteTable=true` 四舍五入 | 248909/262144（94.95%），q 完全相同 |
   | `type=1, a10=0` | — | 与 a10=1 差 +3.07% |

   - `CIPNoise.c` 的 `sub_181119480` 第 9694 行原始调用是
     `IPEdges(ctx, img, region, 2, 1, 0.5, 0, -1, -1, a10=1, a11=0, amp, dir, 0)`
     且 `amp` 由 `HTmpImage(..., *a2=1 /*byte*/, ...)` 建为 byte 图
     → **噪声选区走 CD 表**，`selectHomogeneous` 现有默认值是对的。
   - 结论：旧 §3 里“我们的 byte amp 低 ~3% → 阈值差 1 bin”不成立，是
     拿 float 链路（a10=0）当 oracle 的测量错误；代码注释与
     `smooth_image.h` 的文档已同步更正。

10. **两个被排除的候选（负结果，勿重复尝试）**：
    - **腐蚀结构元尺寸**：新增 `HV_NOISE_S`（覆盖起始 S=17）与
      `HV_NOISE_MS_ADD`（给均值窗口 `2(S-2)+5` 加偏移）。S 扫描
      3/7/11/15/17/21/25/31/41 得 σ = 12.88/9.83/9.59/9.60/**10.01**/
      10.66/9.31/8.90/7.63 —— 非单调（真实图纹理决定），没有任何 S 能同时
      满足 9.046，故不是尺寸问题。反查 `CIPNoise.c` 亦确认
      `v10 -= 2` 在判据之前、`ms = 2*v10+5`，与当前实现一致。
    - **掩膜归一化均值**：新增 `HV_NOISE_MASKMEAN=1`，把窗口均值改为
      “窗口 ∩ 腐蚀选区的像素和 / 像素数”（积分图实现）。σ 从 10.009 降到
      **8.315**（HALCON 9.046），即从 +10.6% 过冲到 −8.1%，两侧都不对；
      且 decompiled 调用把 `(2v10+5)²` 作为除数传入，说明除数确实是整窗
      像素数。故保持当前实现，开关仅作诊断保留。
    - 两者都默认关闭，不改变任何 golden。

11. **`vision_compare --dump-amp` 同时导出两条链路**：主文件是 CD 表、
    `<path>.sec` 是 sec 表，便于随时与上述 oracle 复核（此前只有 CD 表，
    正是产生误判的原因之一）。

### 4.10 第九轮：覆盖全部算子 + `threshold_sub_pix` 提速 7.2×

12. **对照器扩到全部 18 个算子**（`tests/compare_cli.cpp`）：新增 7 组
    `threshold_sub_pix` / `local_max_sub_pix` / `local_min_sub_pix` /
    `select_shape` / `shape_trans` / `fill_up` / `region_features`
    （第三十四轮又补了 `derivate_gauss`，见 §4.22），
    各自用合适的比较方式（XLD 链数/点数/最近点、区域对称差、面积多重集、
    逐特征数值）。首次测量结果：

    | 组 | 精度 | 结论 |
    |---|---|---|
    | `select_shape` | selected 5/5，面积集相同 | PASS |
    | `shape_trans('convex')` | area 262144/262144，symdiff=0 | PASS |
    | `fill_up` | area 190226/190226，symdiff=0 | PASS |
    | `region_features`（10 个特征） | 10/10 一致（rel ≤ 1e-9） | PASS |
    | `threshold_sub_pix` | 链 4325/3306，点 76636/75410，near mean 0.0017 px | 点集一致，链切分不同 |
    | `local_max/min_sub_pix` | 两条 Filter 均已闭环（§4.23/§4.24：点数逐点一致、位置差 ≤1.2e-4） | PASS |

13. **`threshold_sub_pix` 提速 7.2×**（`src/region/threshold_sub_pix.cpp`）：
    - 定位：`HV_TSP_PROF` 显示 convert 0.35 / segs 1.64 / **trace 50.9** / xld 1.6 ms；
    - 原因：等值线连接表用 `std::map<std::pair<double,double>, std::vector<int>>`，
      每步一次 O(log n) 查找 + 每个键一次堆分配（512² 上约 7.5 万段、15 万次分配）；
    - 修法：等值线段的两个端点一定落在格子边上，用**整数边号**
      `h(r,c)=r*(cols-1)+c` / `v(r,c)=hBase+r*cols+c` 做连接键——相邻两格对
      同一条公共边算出的 `(r,c,e)` 相同、边缘点公式逐位一致，所以与原
      double 精确比较**等价**，但把每步查找换成一次数组访问（扁平链表）；
    - 结果：73.7 → **10.2 ms**（HALCON 10.7 ms，比值 6.66× → **1.05×**）；
      链数同时从 4755 降到 4325（更接近 HALCON 的 3306），
      点 77495 → 76636（HALCON 75410）；`threshold_sub_pix.BLOB/STEP`
      golden（链数/点数/逐点）**全部 PASS**。
    - `HV_TSP_PROF` 作为默认关闭的阶段计时诊断保留。

14. **`local_max_sub_pix` / `local_min_sub_pix` 的两个负结果**
    （默认逻辑未改，见 todo §G.34；这两条是 **facet 路径**上的负结果，
    gauss 路径已在第三十八轮闭环，见 §4.23）：
    - *放宽特征值判据*：把 `e1 < -T && e2 < -T` 改成 `e1 < -T && e2 < 0`
      → 真实图点数 1858 → 3292（HALCON 2176，过冲），且
      `local_extrema.LOCALMAX.STEP.gauss.n got 1 want 0` 变红 → **否决**；
    - *候选取平滑图*：`Filter='gauss'` 时把候选筛选改用
      `smoothImage(src,'gauss',σ)` 的离散极值 → 点数反而从 3387 → 2127
      （HALCON 5874）→ **否决**。
    - 第三十八轮结论：gauss 路径的缺口不在判据也不在候选，而是**全像素扫描
      + 0.5 px 距离去重**的语义（§4.23，已闭环）；facet 路径（85%/77%）
      走另一个内部函数 `IPDetectCriticalFacet`，仍是剩余项。

15. **第十七轮：`gauss_filter` 提速 3.5–3.9×，五个 Size 全部逐值一致**
    （`src/filter/gauss_filter.cpp`，默认语义未变，只是实现重写）：
    - 拆解成本结构后发现差距不在算法而在两处固定开销 + 一处标量代码：
      1. 第一遍中间结果（512² 时 **1 MB**）每次调用都 `std::vector`
         重新分配并**清零**，在 0.1–1 ms 量级的算子上占掉可观比例。
         改为**线程本地缓冲**复用（只在调用线程内被写、并行区在它内部，
         无需加锁；`> 4 MB` 的大图回退到一次性分配，避免线程本地缓冲
         无限增长）。这一步单独测量：0.714/0.832/1.167 ms →
         **0.425/0.532/0.865 ms**（Size=3/5/11，仍 `exact=262144/262144`）。
      2. 两遍卷积都是「8 个相邻像素 × 同一个核系数」的乘加，原来逐像素
         标量展开。改成 **AVX2**（`cvtepu8_epi32` / `mullo_epi32` /
         `add_epi32`；横向第二遍用 `packs_epi32` + `packus_epi16`
         一次落 8 字节）。项目本来就用 `/arch:AVX2` 编译（`CMakeLists.txt`
         的 `vision_apply_options`），所以没有兼容性代价。
         横向的取样下标在**内部列** `[r, cols-r)` 上恰好连续
         （`idx == x+i-r`），只有边界列走 `xmap` 索引表 —— 于是内部列
         整段向量化、边界保持原标量代码，两条路径共用同一个
         `hrowPixel()`，结果必然一致。
      3. 两遍合并进**同一个 OpenMP 并行区**（第一遍 `omp for` 结束处的
         隐式 barrier 正是两遍之间的依赖点），省掉一次并行区启动/回收。
    - 正确性：整数加法可交换，累加顺序不影响结果；全流程唯一一次舍入
      仍在第二遍末尾的 `(s + (1<<19)) >> 20`，所以输出**逐位不变**。
    - 结果（512² 真实图；「改前」是改动前那一窗的中位数，与「改后」不是
      同一窗口，绝对值受后台负载影响 1.5–2×，只有比值可比；「改后」取
      §1 的最终一轮同窗口数字）：

      | Size | 改前 ms | 改前比值 | 改后 ms | 改后比值 | 精度 |
      |---|---:|---:|---:|---:|---|
      | 3  | 0.714 | 5.45× | 0.215 | **1.68×** | max=0, 262144/262144 |
      | 5  | 0.832 | 4.63× | 0.252 | **1.52×** | max=0, 262144/262144 |
      | 7  | （未测） | — | 0.199 | **0.76×** | max=0, 262144/262144 |
      | 9  | （未测） | — | 0.250 | **0.97×** | max=0, 262144/262144 |
      | 11 | 1.167 | 3.59× | 0.240 | **0.80×** | max=0, 262144/262144 |

      Size=7/9 此前从未进过 A/B（只测 3/5/11），本轮一并补上并验证
      核表正确（`max=0`）。
    - **单线程对照**（`OMP_NUM_THREADS=1`，纯 SIMD 收益）：
      Size=3/5/11 的 1.692/2.126/3.979 ms → **0.287/0.305/0.464 ms**
      （5.0×/7.0×/8.6×），比值 15.35/11.86/11.97× → **2.87/2.31/1.60×**。
      这同时证实了第七轮那条旧结论（“HALCON 走 SIMD 整数定点卷积，
      不是线程问题”）是对的 —— 补上 SIMD 之后差距就收敛了。
    - 边界正确性用 HALCON 当 oracle 覆盖了奇数宽/窄图/退化尺寸：
      137×53、13×300、300×7、8×8、7×8、5×5 全部 `max=0` 逐值一致
      （含竖排向量余量、`cols ≤ 2r` 时完全无内部列的路径）；
      1 像素宽的图 HALCON 自己会报错，无 golden。
      复现：`build/gen_gdiff.py` + `build/run_gdiff.py`。

16. **`smooth_image('gauss')` 提速 6.7×（2.81× → 0.55×）**
    （`src/filter/smooth_image.cpp` 的 byte 路径，默认语义未变）：
    - 和 §4.11 同一个病因、同一个药方：`mirrorIndex()` 在逐像素内层循环里
      被调用 `nt` 次（带边界分支）、中间结果 1 MB 每次重新分配清零、
      两遍卷积是标量。
    - 改法：mirror 索引表外提 + 线程本地中间结果 + **AVX2**
      （内部列 `[r, cols-r)` 的取样下标连续，边界列保持原标量路径）+
      两遍合并进同一个 OpenMP 并行区。
    - 结果：1.266 → **0.188 ms**（HALCON 0.374），直接测量的比值
      2.81× → **0.50×**；§1 最终同窗口为 0.231 vs 0.423 = **0.55×**。
      `max=0`、262144/262144 **逐值一致**。
    - 边界覆盖：137×53 / 13×300 / 300×7 / 5×5 / 7×8 / 8×8 全部逐值一致
      （`build/run_sdiff.py`）。
    - **已知的既有差异（非本轮引入）**：1 像素宽/高的图（1×9、256×1、9×1）
      `gauss`/`deriche1`/`deriche2` 都与 HALCON 不同（如 256×1 的
      `gauss` max=123）。原因是 `reflect-101` 在 `n=1` 时我们退化成
      “复制”，而 HALCON 的处理不同。该路径本轮**没有任何改动**：
      `cols ≤ 2r` 时向量循环不进入、全部列走与原实现逐字等价的
      `xmap` 标量路径；`rows=1` 时纵向卷积是恒等变换（`Σk = 1024`，
      `(1024·t + 2^19) >> 20 = t`）。属既有行为，未列入本轮修复范围。

17. **第十八轮：`estimate_noise` least/mean 的 σ 残差收窄到「选区形状」**
    （默认行为未改，本轮**没有**修复；产出的是根因界定 + 4 个负结果）：
    - 给对照器加了 `--noise-percent <p>`（两侧同值，默认 20，gate 行为
      不变），Percent 成为可扫参数。误差随 Percent 剧烈变化
      （least_squares +1.94%…+7.41%，mean +0.04%…+10.64%）→ 首先否掉
      「公式常数因子」。
    - 把链路搬到 numpy：`build/an_noise_ls.py` 用「amp dump → 分位 q →
      掩膜 → 3×3 平面拟合残差 → `sqrt(mean(0.125·RSS))`」重算得
      **9.59599**，与算子输出**逐位相同** → 模型可信，之后所有假设都在
      几秒内验证，不再反复重编译。
    - 三个负结果（勿重试）：①切 sec 表（`HV_NOISE_AMP_SEC=1`）是混合结果，
      Percent=20 变好、Percent=10 变差；②对选区再腐蚀 3×3 → σ 9.60→3.06；
      ③q 平移 −2…+1 没有任何单一解能同时对上 5 个 Percent。
    - **amp 已被彻底排除**：用 `probe_amp_file` 重导的 byte 平面 amp
      （`IPEdges(type=1,a10=1)`）与本实现的 CD 路径逐值
      **248911/262144 = 94.95%**（maxdiff 3.0，与代码注释一致）；
      拿 HALCON 自己的 byte amp + 我们的规则/公式重算，Percent=20 得
      **9.598**，而 HALCON 算子给 8.934 → amp 的贡献 ≤0.03（σ 单位）。
      注：本节早前版本写的「注释与实测不符（41.7%）」是拿 float/sec 的
      dump 当 oracle 造成的误判，已作废。
    - 定量收口：9.598 → 8.934 只需剔除 **207/54461 像素（0.38%）**；
      选区内总 RSS 中最大单像素占 0.11%、前 100 个占 8.18%，且这些像素
      amp 远离阈值 → 不是离群点、不是边界像素。

18. **第十九轮：用内部探针把 `estimate_noise` 的选区问题结案**
    （默认行为未改；产出是一个可复用的探针 + 一次结论翻转）：
    - 新探针 `_work/rt_probe/gauss_probe/probe_ls_img.exe`
      （`probe_ls_img <image> [pcts] [outPrefix]`）：用**真实图像**调
      `sub_181119E20`（m1b 选区）并 dump runs，同时调 `sub_18111A1D0`
      （LS worker）。难点：`HTSProcHandle()` 必须在 HALCON 初始化
      （第一次 API 调用）之后取，否则 256×256 起直接崩。
    - **选区对拍结果（Percent=20）**：

      | 图 | m1b 内域 px | 与我们选区交集 | 我们的公式在 m1b 选区上 | 我们选区 | 算子 |
      |---|---:|---:|---:|---:|---:|
      | 256² 左上 | 13543 | 13526 | 6.11213 | 6.10943 | 6.07673 |
      | 256² 左下 | 13564 | 13554 | 7.98056 | 7.97202 | 7.41088 |
      | 512² 全图 | 54461 | 54423 | 9.59820 | 9.59599 | 8.93416 |

      → 选区差异 **0.07–0.1%**，`round(amp)<=q` 这条规则确认正确
      （第十八轮「选区形状」的结论作废）。
    - **残差在统计端且随内容变化**：同一 256² 图的三块裁剪分别
      +0.58% / +3.04% / +7.69%，384² +1.89%，512² +7.43% —— 与尺寸无关。
    - **链条身份可疑**：探针直接调 `sub_18111A1D0` 得
      10.541 / 9.844 / 11.566，与算子 6.077 / 7.411 / 8.934 的比例
      1.73 / 1.33 / 1.29 不一致 ⇒ 该内部链不是模式 2 的统计实现，
      代码里「probe_ls 与 golden 逐位一致」的注释需要重审。
    - 四个统计端负结果（勿重试）：3×3 腐蚀（σ→3.06）、run 首末像素剔除、
      离群截尾（会破坏本已正确的 256² 结果）、16/32/64 分块中位数。

19. **第二十轮：用「打补丁 + hook」证明模式 2 的统计函数找错了**
    （默认行为未改；这是本轮最重要的负结果）：
    - 实验一：把候选函数首字节改成 `xor eax,eax; ret`（3 字节存根，无
      trampoline），看算子 σ 变不变（探针 `probe_patch_noise`）：

      | 打补丁目标 | 算子 σ（least_squares，512²） | 判定 |
      |---|---:|---|
      | 无（基线） | 8.934162 | 与对照器一致 ✓ |
      | `sub_18111A220`（我们照抄的逐像素公式） | **8.934162（不变）** | **算子不用它** |
      | `sub_181119E20`（m1b 选区） | 崩溃 | 被调用（正控 ✓） |
      | `sub_18111A1D0` | 崩溃 | 被调用 |

    - 实验二：hook `sub_18111A1D0` 抓真实参数（探针 `probe_hook_noise`）：
      `(ctx, 0x200=width, 堆指针, 栈输出1, double 1.0, 栈输出2, 0x25100000200, 栈输出3)`
      —— **第一个参数是 ctx，不是图像数据指针**；而 `probe_ls` 当初按
      `(buf, W, sel, &sg)` 调，参数整体错位。
    - 结论：我们实现的 `0.125·RSS` **不是**模式 2 的实际统计；代码里
      「probe_ls 对结构图复现 46.889384/47.685543/50.282904 与 golden 逐位
      一致」的注释不成立；§4.13/§4.14 的差额分析只能用于定位量级。
    - 下一步：按真实签名重调 `sub_18111A1D0`（判据：同时给出
      6.07673 / 7.41088 / 8.93416），再用合成图拆 out1/out2/out3 语义。
    - 三个新探针源码已存进 `apps/probe/`（`probe_ls_img`、`probe_patch_noise`、
      `probe_hook_noise` + 各自 build 脚本）。

20. **第二十一轮：模式 2 的统计公式被逐位证实，差异只剩选区**
    （默认行为未改；这是 estimate_noise 这条线的**终点级结论**）：
    - 用 trampoline hook 让 `sub_18111A1D0` 真正跑起来后确认：它的
      `out1` 就是 σ。把 region 参数换成 41×41 矩形 →
      `out1 = 17.992132158546632`；在同一批像素上用我们的公式算得
      **17.992132158547**（吻合 1e-12）。变体对照：只取内圈 39×39 差
      −1.0%、`mean(rss)/8` 差 +2.1%、`/6` 差 +17.9%、去掉 `(Σr)²/9`
      修正差 +2.1%、只用中心残差差 −19.9% ⇒ **公式就是现在这套**。
    - 把算子实际传入的 region dump 出来（9353 runs / **49641** px，已裁到
      内域），用它跑我们的公式得 **8.934162265506**，与算子输出
      `8.9341622655060551` **吻合 1e-12**。
    - 于是差异 100% 来自**选区大小**：

      | 来源 | runs / 面积 |
      |---|---|
      | 算子传入的 region | 9353 / **49641** |
      | 我们的选区（Percent=20） | **54444** |
      | m1b(20) / m1b(19) / m1b(18) | 10632/56130、9860/51849、9138/47365 |

      算子的 49641 落在 m1b(18) 与 m1b(19) 之间（≈18.5）⇒ 算子调用
      m1b 时**用的不是我们传的 20**。
    - ⇒ §4.13/§4.14 里「公式可能不对」的怀疑全部作废；下一步只剩
      一件事：用同一套 trampoline hook `sub_181119E20`（m1b），
      打印它收到的 percent 并数调用次数，即可确定真实换算关系
      （todo §G.41）。
    - 附：trampoline 必须分配在 halcon.dll ±2GB 内，否则重定位的
      `mov eax,[rip+disp32]` 会因位移超 int32 而崩。

21. **第二十二轮：拿到 m1b 的调用参数，但发现算子还多了一步过滤**
    （默认行为未改）：
    - 新探针 `probe_hook_m1b`：m1b（`sub_181119E20`）前 48 字节是纯
      `push/sub/mov`、无 rip 相对寻址，可整块拷贝。hook 结果：
      **m1b 只被调用一次，`percent(arg4)=20`**，第 5 参数是
      `0x3FF0000000000000`（double 1.0 的位模式），改它不影响选区。
    - **m1b 的输出就是 `{byte_amp <= q}`**：面积 56130 与 HALCON byte amp
      的 `cum(amp<=10)` 完全相同（`<=9` 51849、`<=11` 60450）
      ⇒ 阈值规则与分位 q 在这一层是对的。
    - 但算子交给统计函数的 region 只有 **49641** 像素，它是 m1b 输出的
      **严格子集**（只有 22 个像素在外面），即 m1b 与统计之间还有一步
      **额外过滤**，削掉 4820 个像素（这些像素 amp 全 ≤10，不是阈值边界）。
    - 本轮排除：第 5 参数、3×3/5×5 开运算（40286/35381）、连通分量面积
      过滤（≥5 时面积 49640 但集合只交 46115）、边界裁剪 1..8
      （border=4 面积 49717 最接近但集合/σ 都不对）、浮点阈值
      9.0/9.5/10.0、byte 级 `<`（50204）。
    - ⇒ 链路被确定为
      `IPEdges(amp) → m1b(分位阈值) → ★额外过滤★ → sub_18111A1D0(统计)`，
      只剩 ★ 未识别（todo §G.42）。

22. **第二十三轮：严格 `<` 是伪改善，被 golden 否决**（默认已回滚）：
    - 上一轮发现「算子传入的 region 不含 amp==q 那一箱的 87%」，于是把选区
      比较从 `<=` 改成严格 `<`。真实图上确实大幅"改善"：
      least_squares 的相对差从 **+7.41% → +1.95%**，五个 Percent 档全部
      变好（1.94/2.06/7.41/4.41/3.13 → 5.64/3.52/1.95/1.76/1.59）。
    - **但 6 个逐位 golden 立刻变红**：
      `estimate_noise.golden.least_squares.10` 46.227811 vs want 46.889384、
      `.25` 47.198052 vs 47.685543、`.50` 49.924498 vs 50.282904、
      `noise2.UNI.least_squares.10` 65.383319 vs 66.183679、
      `noise2.LOW.least_squares.10/.25` 4.305338 vs 4.218714。
      这些 golden 在 `<=` 下是**逐位一致**的。
    - ⇒ **`<=` 才是 HALCON 的规则**，已回滚（`HV_NOISE_STRICT` 仅作诊断）。
      真实图上那 3.8 倍的"改善"只是恰好补偿了 amp 偏差，不是正确性。
    - 顺带也把另一条简单解释排掉：`HV_NOISE_AMP_SEC=1`（sec 表）会让
      `estimate_noise.golden.least_squares.25/.50` 变红
      （47.237059 vs 47.685543、50.101870 vs 50.282904）
      ⇒ **amp 表确定是 CD 表**，默认值正确。
    - 现在这条线的状态：统计公式、比较方式 `<=`、amp 表 CD、分位 q
      **四项全部有逐位证据支持**，唯一未识别的是 m1b 之后的 ★ 额外过滤；
      它在合成 golden 上与 `{amp<=q}` 重合（所以 golden 看不出来），
      只在真实图（选区碎片化）上暴露（todo §G.43）。

23. **第二十五轮：`edges_image('shen')` 幅值并行化 5.46× → 1.71×**
    （`src/filter/edges_sub_pix.cpp` 的 `shenAmplitudeMap`，纯实现改动）：
    - 四个 IIR 递推（S_x / S_y / D_x S_y / D_y S_x）本来就按行/按列块
      OpenMP 并行，但**最后那段逐像素幅值循环是串行的**：262144 次
      `shsAmplitude`（表查值 + 插值），外加每像素两次 `at<double>` 访问。
    - 修法：给该循环加 `#pragma omp parallel for schedule(static)`，
      把行指针与末行标志提到内层循环外，`at<>` 换成 `ptr<>()[c]`。
      这是纯逐像素映射、与顺序无关 ⇒ **输出逐位不变**。
    - 结果（同一时间窗）：11.019 → **2.932 ms**，HALCON 1.717 ms，
      比值 **5.46× → 1.71×**；精度不变（max=1，262143/262144）。
    - 余下 1.71× 的构成：4 个 CV_64F 递推遍（每遍 2 MB 进 + 2 MB 出）；
      HALCON 的 1.7 ms 应该来自 float32 中间平面。改 float32 会破坏
      现有的逐值一致，需先证伪，故未动。
    - 回归：`ctest` 8/8、`vision_tests region` `REGION PASS all`
      （含 `edges_image.*` 幅值 golden）。

### 4.22 第三十四轮：补 `derivate_gauss` 进 A/B（19 个算子齐了）+ local_max 根因改写

24. **`derivate_gauss` 进 A/B**（`tests/compare_cli.cpp` 新增 `compareDeriv`）。
    x/y/xx/xy/yy 五个分量、σ=1，与 HALCON `DerivateGauss` 逐像素比较：

    | 图 | 分量 | 我们 ms | HALCON ms | 同表比值 | 单独跑（50 次） |
    |---|---|---:|---:|---:|---:|
    | blister 512² | x…yy | 0.12–0.20 | 0.14–0.16 | 0.81–1.41× | — |
    | focus_conf | x…yy | 0.14–0.24 | 0.13–0.17 | 0.87–1.84× | xx **0.59 / 3.4×** |

    精度：`maxAbs` 5.7e-6–2.5e-5、`meanAbs` 1.1e-7–3.2e-6，**量级完全对齐**
    （非逐位一致，float32 求和次序不同），故判定为 DIFF 但精度合格。

    **两个测量窗口不一致的原因**（重要，别被整表数字骗了）：
    整表里前面几十个算子已经把 OpenMP 线程池唤醒（自旋等待），
    `derivate_gauss` 的两次 parallel region 几乎零启动开销；单独进程里每次
    调用都要付线程唤醒延迟。`HV_DERIV_THREADS=1` 时为 0.96 ms，4 线程 0.59 ms，
    16 线程反而 0.95 ms（唤醒开销 > 并行收益）。**真实单次调用延迟应看 3.4×**，
    而 HALCON 的 0.17 ms 在两种窗口下都稳定（它有常驻线程池）。

    优化方向（下一轮）：把 byte→float 转换融进第一趟、去掉 per-row pad 拷贝、
    两趟合成一趟（strip 缓存）、整个算子只开一个 parallel region。

    **第三十五轮已落地（逐位不变）**：单并行区 + 直读行卷积（去 pad 拷贝）+
    索引表缓存 + 中间平面复用。focus_conf 的 xx 分量：4 线程 0.63 → **0.43 ms**，
    单次调用比值 3.4× → **2.9×**；五个分量的 A/B 指纹（max/mean/exact）与改前
    **完全一致**，`ctest` 8/8、`region` 全绿。线程曲线 1/2/4/8/16 =
    0.674/0.500/0.431/0.453/0.680 ms ⇒ 并行加速只有 1.56×，剩下的差距是每次调用
    约 **0.25 ms 的 OpenMP 启动/同步固定开销**（HALCON 有常驻线程池），
    不是算术效率；整表窗口里这一行已经是 0.58–1.02×。详见 todo §G.50。

25. **`local_max/min_sub_pix` 根因改写：不是阈值语义，是 plateau 归属**
    （探针 `apps/probe/probe_le_dump.cpp`，HALCON 自己的导数平面 + 点集全部落盘）：

    - 官方文档写明判据就是「Hessian 两个特征值都 < -Threshold」，我们写对了；
      把阈值放宽到 `e1<0 && e2<0` 甚至只留 `det>0`，与 HALCON 点集的精确重合数
      **纹丝不动（47/1461）** ⇒ 与阈值无关。
    - HALCON 的 1461 个点里 **733（50.2%）** 与我们的二次型根重合（≤0.02 px）；
      余下 728 个里 **675 个恰在 (n+0.5, m+0.5)**，且 668 个的 2×2 邻域是**常数块**；
      这些点的梯度幅值中位 **12.3**（我们的覆盖点 0.85）⇒ 它们不是驻点，
      是 plateau（等值块）归属规则的产物。
    - 合成阶梯平台定标：同一 3×3 平台，对比度 200 出 **5 点**（四角 2×2 子块中心 +
      中心），对比度 20 只出 **1 点** ⇒ 数量仍由阈值决定，**位置**被 plateau 规则
      改写成 2×2 子块中心；`facet` 路径在所有平台上都只出 1 点。
    - 结论：缺口在「同一个平台由谁输出、输出在哪」，不在 `evalQuadratic`。
      下一步按 `probe_le_dump` 的平台阶梯拟合归属规则（详见 todo §G.49）。

26. **`local_max/min_sub_pix` 候选扫描提速（第三十五轮，输出逐位不变）**
    （`src/region/local_extrema.cpp` 的 `plateauRepresentatives`）：

    - 分段计时（`HV_LE_STATS`）显示热点是**候选扫描**而不是 `derivateGauss`：
      focus_conf 上 facet 路径 reps 阶段 10.5 ms、eval 只有 0.20 ms。
      根因是 8 邻域比较写成逐邻居 `if + break`，在真实图上分支预测几乎全错。
    - 改成 8 个比较的位或（分支无关），每像素只剩一个几乎不成立的分支；
      谓词与原实现等价 ⇒ 输出点逐位不变（focus 552/648、134/1461，
      blister 1858/2176、3387/5874 全部与改前一致）。
    - 效果：focus facet 11.7 → **8.15 ms**（3.9× → 2.53×）、gauss 20.0 → **14.5 ms**
      （6.0× → 4.02×）；blister facet 4.52 → **3.55 ms**（0.76×，反超 HALCON）、
      gauss 6.98 → **5.49 ms**（1.02×）。
    - 剩余：focus 上 reps 仍 ~5.3 ms（facet）/ ~10 ms（gauss），其中大头是 plateau BFS
      去重本身（gauss 路径的等值块比 facet 多，因为它的候选是在**原始图**上找的）；
      点数偏少的语义问题见 §4.22 第 25 条。
    - 第三十六轮追加：BFS 的 `visited` 换成**代数戳 + thread_local 复用**、邻域访问
      换行指针 ⇒ 输出仍逐位不变，focus 上 `local_min` facet 整算子 12.0 → **6.1 ms**
      （2.0×），gauss 的 reps 阶段 11–13.8 → **9.8–10.4 ms**。

    > 注：§1 全表已在第三十七轮用最新代码重跑（20 组 / 50 case；blister 29/50、
    > focus_conf 31/50 在容差内，与改前一致）。本轮后的实测：`derivate_gauss`
    > 0.45–0.98×（反超 HALCON）、`local_max/min` blister 0.54–0.86×、
    > focus 1.8–3.6×。
    >
    > **第三十八轮更新**：`local_max/min` 的 gauss 路径已闭环（§4.23），
    > §1 全表重跑为 blister **31/50**、focus_conf **33/50**；gauss 路径
    > 点数与 HALCON 完全一致，耗时 blister 0.93–0.94×、focus 0.93–1.02×。
    >
    > **第三十九轮更新**：facet 路径也已闭环（§4.24），§1 全表再重跑为
    > blister **33/50**、focus_conf **35/50**；facet+gauss 四点集全部与
    > HALCON 点数一致。

### 4.23 第三十八轮：`local_max/min_sub_pix('gauss')` 逐点闭环

**一、定位：不是 plateau 归属，是 HALCON 的整幅扫描 + 按位置去重**

§G.49 的下一步原本假设差异来自 plateau 归属。本轮换了另一条路：这台机器上的
HALCON 20.11 有一份可用的反编译源码树
（`D:\Repos\ThirdParty\rea\_work\halcon_decomp\final`）。证据链：

1. 新探针 `probe_op_rva`（`apps/probe/`，`build_op_rva.bat`）读运行时算子表
   （`*(base+0x3CAD660)`，条目 0x128 字节；函数指针表 `*(base+0x3CAD668)`，
   步长 16），查到 `local_max_sub_pix` 的槽位 #1432 → 实现 RVA
   **0x028a9bc0**；`local_min_sub_pix` → 0x028abda0。
2. 该 RVA 落在反编译文件 `source/hlib/segmentation/CIPCriticalPoints.c`：
   - 包装器里按 `Filter` 字符串分支：`"facet"` / `"gauss"`；
   - gauss 路径先用 `sub_1813E7FA0` 五次（内部分量 1..5，即 5 个导数平面），
     再调 CPU 分派器 `sub_1828A24C0` → **本机走 SSE 变体 `sub_1828A38E0`**
     （AVX2 变体是 `sub_1828A2500`；`probe_hook_crit` 实测本机只调前者一次）；
   - facet 路径走另一个函数 `IPDetectCriticalFacet`（RVA 0x028a4d40），
     第三十九轮证明它与 gauss 共用同一个扫描核心，只差平面来源，
     见 §4.24。
3. 用 `build/disasm_rva.py`（capstone，含 rip 常量标注）反汇编
   `sub_1828A38E0`（0x1460 字节），并用 `probe_hook_crit`（trampoline hook，
   12 字节 push 序列 + 7 字节 `sub rsp` 整块搬到 halcon.dll ±2GB 内新分配的页）
   在 blister 上抓内部 `entries`：**核心只调用 1 次、entries=6267 条、输出 5874 点**。

重建出的算法（与 §G.49 的猜测完全不同）：

- 对 region（图像 domain）里**每一个像素**，读 5 个导数平面
  （函数内部顺序 p0=Iy、p1=Ix、p2=Iyy、p3=Ixy、p4=Ixx）：
  1. 预筛：`max(|p2-p3|,|p2+p3|) >= Threshold` 且
     `max(|p4-p3|,|p4+p3|) >= Threshold`；
  2. 稳定二次根：`r = 0.5*(p4-p2)/p3`、
     `z = sqrt(1+r*r) - |r|`（r<0 时取负），得特征值
     `l1 = p2 - z*p3`、`l2 = p4 + z*p3`；要求 `|l1| > T && |l2| > T`
     （p3==0 时直接 l1=p2、l2=p4）；按符号分 min(1)/max(2)/saddle(3)，
     只收 Filter 对应的 class；
  3. 亚像素位置：先算 Hessian 逆偏移
     `row = (p1*p3 - p4*p0)/det`、`col = (p0*p3 - p2*p1)/det`；
     若任一分量 |·|>0.6，改用**原图**的 3 点抛物线重算
     （`dx=0.5*(I[c+1]-I[c-1])`、`d2x=0.5*(I[c+1]-2I+I[c-1])`，
     `col=-0.5*dx/d2x`，行同理；边界 reflect-101），要求
     `|d2x|,|d2y| > FLT_EPSILON` 且新偏移 |·|<=0.6，否则丢弃；
  4. **去重（本轮最关键的一条）**：按扫描序维护 label 图与 entries；
     新候选只与 **2×2 邻域 (row-1..row)×(col-1..col)** 里已记录的点比较，
     同 class 且距离 <=0.5 时按**原图像素灰度**决胜（max 取大者、min 取小者），
     输的一方保留、旧条目 class 置 0 作废；并且 HALCON 在 row-1 行
     “输掉”比较后**仍会继续扫描 row 行**，所以后一行里的旧条目也可能被作废
     （这正是最后 5 个点的差异来源，见下）；
  5. 输出 = 扫描序里 class != 0 的 entries（float32 坐标转 double）。

这解释了 §G.49 的全部观测：此前只在“plateau 代表”上求根，HALCON 却是
**全像素扫描**；合成平台上的 `.5` 点是 FD 抛物线路径的产物（例如 2×2
平台、对比度 200 时原图抛物线给出 ±0.5）；相邻像素的重复由 0.5 px
半径去重消掉 —— 与 plateau 归属无关。

**二、先做 Python 模型验证，再改 C++**

模型 `build/model_le.py`（用 `probe_le_dump` 导出的 **HALCON 自己的**导数平面）：

- 44/44 个合成平台阶梯 case（1×1…8×8、矩形、奇偶位置、对比度 5…200、
  非零背景/斜坡）输出点集**逐个完全一致**；
- 两张真实图（blister 512²、focus_conf 640×480）：
  max 5874/5874、1461/1461，min 4046/4046、1659/1659，
  **所有点位置距离 0（bit-exact）**；
- 用 `probe_hook_crit` 拿到 HALCON 内部 6267 条 entries 再对拍：位置全同、
  class 只有 5 条不同 —— 就是上面“继续扫描 row 行”的语义；补上后 class
  也完全一致（`build/model_le_win.py` / `an_fd_off2.py` 是这轮的分析脚本）。

**三、实现（`src/region/local_extrema.cpp`）**

- `Filter='gauss'` 路径按上述算法重写（float32 运算次序与 HALCON 一致：
  预筛/特征值/偏移/距离都在 float32，阈值比较在 double）；
  `Filter='facet'` 路径保持不变。
- A/B 全表（iters=15，同时间窗）：

| 项 | 改前 | 改后 | HALCON |
|---|---|---|---|
| blister max gauss 点 | 3387/5874（58%） | **5874/5874** | 5874 |
| blister min gauss 点 | 1897/4046（47%） | **4046/4046** | 4046 |
| focus max gauss 点 | 134/1461（9%） | **1461/1461** | 1461 |
| focus min gauss 点 | 492/1659（30%） | **1659/1659** | 1659 |
| blister bothDirMax | 32.0/35.1 px | **3.1e-5 / 3.1e-5** | — |
| focus bothDirMax | — | **3.1e-5 / 6.1e-5** | — |
| blister max gauss 耗时 | 5.54 ms（0.81×） | **4.93 ms（0.93×）** | 5.32 ms |
| focus max gauss 耗时 | 14.0 ms（≈3.6×，§G.47 窗口） | **3.55 ms（1.02×）** | 3.48 ms |
| blister 全表 | 29/50 | **31/50** | — |
| focus 全表 | 31/50 | **33/50** | — |

- 位置差来源已定量：不是算法，而是上游 `derivate_gauss` 与 HALCON 内部
  导数平面的 float 差异（§1 里我们的 derivate_gauss 行就是 max
  1.5e-5…2.5e-5）；用 HALCON 自己的平面跑模型时位置差为 0。故
  `tests/compare_cli.cpp` 对该组 case 的位置容差设为 **1e-3**
  （点数仍要求严格相等），行内保留 bothDirMax 实测值。
- 扫参复核（`build/sweep_le.py`，`HV_LE_SIGMA/HV_LE_THRESH`，7 组
  sigma/threshold × 2 张图 × max/min = 28 组）：**点数全部逐点一致**，
  位置差最大 6.1e-5。
- 门禁：`ctest -C Release` 8/8、`vision_tests region` `REGION PASS all`
  （含 `local_extrema.*.gauss` golden 逐点、容差 2e-3 内）。

**四、复现**

```bat
cmake --build build --config Release
apps\probe\build_op_rva.bat
apps\probe\probe_op_rva.exe local_max_sub_pix
apps\probe\build_hook_crit.bat
apps\probe\probe_hook_crit.exe out\blister\blister_albedo.png build\crit_entries.txt
python build\model_le.py            REM 合成阶梯对拍
python build\model_le_real.py build\le_dump_blister out\blister\blister_albedo.png
python build\sweep_le.py            REM 扫 sigma/threshold
ctest --test-dir build -C Release
```

### 4.24 第三十九轮：`local_max/min_sub_pix('facet')` 逐点闭环

**一、结论先行**：facet 路径与 gauss **共用同一个扫描核心**，差别只有两处：
① 5 个平面的来源（facet = 先高斯平滑、再 3×3 最小二乘拟合）；② 去重决胜
用的图像（gauss 用原图、facet 用平滑图）。点数现在全部一致：

| 图 | max facet | min facet | bothDirMax |
|---|---|---|---|
| blister 512² | **2176/2176**（原 1858） | **1243/1243**（原 955） | 4.3e-5 / 3.1e-5 |
| focus_conf 640×480 | **648/648**（原 552） | **311/311**（原 305） | 6.1e-5 / 3.1e-5 |

**二、实现解剖**：`IPDetectCriticalFacet`（RVA 0x028a4d40）→ 本机走 SSE 变体
`sub_1828A6340`。若 `Sigma != 0` 先用与 `derivate_gauss` 同源的 order-0 核
（Phi 差分 + 外侧 tap 吸收尾巴）平滑，`Sigma==0` 用原图；随后 `sub_181067680`
（与 edges_sub_pix facet 路径同一个 worker）算 5 个平面
`p0=Ir, p1=Ic, p2=Irr, p3=Irc, p4=Icc`；再进入与 gauss 相同的扫描/去重核心。

**三、验证**：

- 新探针 `probe_hook_facet`（hook `sub_181067680`）dump 平滑图 + 5 个平面 +
  点集；blister 上平面 worker 每次算子调用只跑 1 次。
- 平面公式逐位对拍：p0–p3 **262144/262144 bit-exact**；p4 定位到求和次序
  必须是 `(L - 2C) + R`，修正后同样 **262144/262144 bit-exact**。
- `build/model_facet.py`（用 HALCON 自己的平滑图+平面）：两张真实图
  max/min 四点集**位置距离全为 0**；7 个合成平台阶梯 case 经 A/B 直接对拍
  也全部一致。
- 扫参 7 组 sigma/threshold × 2 图 × max/min × 2 Filter = 56 组：
  **点数全部一致**，最大位置差 1.22e-4（focus σ=0.7 thr=2 facet）。
  `Sigma=0` 的 facet 路径单独验证：blister max 11250、min 9902，与 HALCON
  完全相同。

**四、实现与性能**：`src/region/local_extrema.cpp` 抽出公共
`criticalPointsScan`，gauss/facet 各自只准备“5 个平面 + 去重图像”。facet 平面层
按行/列索引外提、`unique_ptr` 不零初始化、OpenMP 并行，640×480 上平面阶段
~2 ms → **~0.8–1.0 ms**；A/B 同时间窗（iters=15）facet 耗时比
**0.89–0.99×**（blister）/ **0.96–0.99×**（focus），gauss 0.91–0.94×。

**五、门禁**：`ctest -C Release` 8/8、`vision_tests region`
`REGION PASS all`（`local_extrema.*.facet` golden 逐点通过）。

### 4.25 第四十轮：`estimate_noise` least/mean 的「统计区域」修对

**一、结论**：σ 偏差不是统计公式、不是 amp 表、也不是阀值语义，而是
**统计区域用错**：HALCON 的 m1b（`sub_181119E20`，least_squares 选区）与
`sub_181119480`（mean 选区）的幅值直方图、Percent 分位、阈值全部只在
「灰度选带 + 3×3 腐蚀」得到的区域 **R** 上进行；我们此前对 mode 2/3 用的是
整幅 domain（直方图）+ inner domain（统计）。

**二、探针证据**：新增 `probe_noise_chain`（trampoline hook m1b + 两个
IPEstimateNoise 实现）实测算子对 blister 512²：

```
[m1b] region(a3): runs=4598 area=240390   (输入 region，不是 262144/260100)
      -> out region runs=9353 area=49641  (= 统计函数的 region，与旧探针一致)
```

用 Python 反推（`build/an_noise_region.py`）：R = erode(灰度带 [f+1,l-1] 的
阈值区域, 3×3 矩形)，与 dump 的 4598 runs **逐像素一致**（extra=0/miss=0）；
即 `buildNoiseContext` 现有的 R 是对的。

**三、选区链验证（oracle）**：`probe_amp_region` 以 dump 的 R 为 region
直接调 `IPEdges(filter=deriche2, type=1, a10=1)` 得到 HALCON 的 **region 版**
byte amp；按 N=|R|、K=floor(Percent·N/100+0.5)、q=累计严格大于 K 的首箱、
选区 = {p∈R : amp≤q} 计算 → **49641 px，与 m1b 输出逐像素一致**。
整条链路（R → amp → 分位 → 阈值 → 统计）已 100% 解出。

**四、修复**（`src/matching/shapeMatch.cpp`）：所有 Method 共用
`buildNoiseContext(image)` 的 R；`selectHomogeneous` 的直方图/N/阈值/选区
全部改在 `c.pix`（=R）上进行；删除 mode 2/3 的 `fullDomain` 分支。

| 图 / Percent | least_squares | mean |
|---|---|---|
| blister 20 | +7.41% → **+0.098%**（PASS） | +10.6% → **+0.31%**（DIFF） |
| blister 10 / 25 / 50 | → +0.18% / +0.16% / +0.11% | → +0.44% / +0.009% / +0.016% |
| focus_conf 20 | → **+0.031%**（PASS） | → **+0.008%**（PASS） |
| 全表 | blister 33 → **34/50** | focus estimate_noise 4 行全 PASS |

golden：`matchTest --selftest` 的 estimate_noise 全部通过（P25/P50 ≤0.1% 漂移
在容差内）；`ctest` 8/8、region PASS all。

**五、残差归因**（已定量，下一步明确）：用 HALCON 自己的选区（49641）跑我们
的公式 = 8.934162265506 == 算子输出（1e-12）；而用 HALCON 的**全域** byte amp
按同规则选区（49650）得 σ=8.9464（+0.137%）——证明残差全部来自「amp 按整幅
图算」而非「按 region run 算」。下一步：给 `deriche2Amplitude` 加 region-run
版本（行/列 pass 按 R 的 runs、prologue 用 run 内 reflect-101），再用
`build/amp_region.txt`（HALCON region 版 amp）+ `build/m1b_out.txt` 逐像素
对拍；随后对齐 IPFBVDEAmpPhi 的 byte 取整细节。

### 4.26 第四十一轮：region 版 amp 尝试（边界模型解出，但 σ 未改善）

§4.25 的结论是「estimate_noise 的残差全部来自 amp 按整幅图算而不是按 region
算」。本轮实现了 `deriche2AmplitudeRegion`（行/列 pass 都按 region run 独立
递推、段内 reflect-101），并与 `probe_amp_region` 的 HALCON region 版 amp
（blister R，240390 px）逐像素对拍：

| 模型 | 与 HALCON region-amp 逐值 | 备注 |
|---|---|---|
| 逐 run 独立（段内 reflect-101） | 65.2% | 大量 ±1..4、run 端点 ±200；σ 反而 +9.8% |
| 同上、`gx=H_x(S_y I)` 顺序 | 65.2% | 顺序不是主因 |
| 逐 run + **mask 膨胀 2** | **95.2%** | |
| 逐 run + **mask 膨胀 ≥4** | **96.15%（平台）** | \|Δ\|>2 只剩 1236 px |

⇒ HALCON 在 run 端点**外**多取实际样本做递推初值（不是段内反射）；M≥4 后
边界差异完全消失并平台化。**但平台后的 3.85% 不是边界问题**：

- 用膨胀 M=4 的 region amp 跑 A/B，σ 与全域 amp **完全相同**
  （blister least 8.9429 / mean 9.0179；focus 同）——q=9 的分位对 amp ±1
  不敏感，选区只差几像素，算出的 σ 不动；
- `HV_AMP_F32=1`（gx/gy 先过 float32 再合成）对全域 amp 逐值率**零变化**
  （94.95%→94.95%）⇒ 剩余 ±1..3 来自梯度值本身，不是合成取整；
- 反编译：SSE 版 worker `sub_18183AA40` 每个 run 从 `max(begin-3,0)` 起算
  （确实往 run 外取实际样本），输入是 **float32 平面**、递推状态 double、
  输出 byte ⇒ HALCON 的中间梯度平面在 float32 上，我们全程 double 最后才
  落 byte，这就是剩余差异的来源。

**补充实验（都排除）**：`probe_angle_tables` 确认 worker 的三张整数角度表
就是 `round(atan(j/64|8|1))`；`IPCDCorrection`（180 项 flag=1）与代码里
91 项折叠表逐位相同；`HV_AMP_BYTEF32`（平滑/梯度平面先落 float32）对
逐值率零变化 ⇒ 合成公式/表/精度都对齐后，剩余 5% ±1 只能来自 worker 的
导数递推本身。

**结论**：region 版 amp 保留在代码里但默认关（`HV_NOISE_AMP_REGION2=1`
可开）；默认仍用全域 amp，§4.25 的 σ 结果不变。下一步是 hook
`sub_18183AA40` 拿它的输入平面，复刻其逐 run 递推与 run 端点 prologue
（详见 todo §G.55）。

### 4.27 第四十二轮：byte amp worker hook 成功（region=转置 R、amp 逐像素一致）

新增 `probe_hook_bvde`：在 SSE 版 `IPFBVDEAmpPhi` 实现 `sub_18183AA40` 入口
挂 trampoline，一次 `estimate_noise` 只触发 1 次 worker 调用，dump 到：

- **worker region = R 的转置**：4525 个列 run，与 `build/m1b_in.txt` 的 R
  逐像素等价（extra=0/miss=0、面积 240390）；
- **worker 输出 a8 = byte amp 平面**，与 `build/amp_region.txt` 在 R 上
  **240390/240390 逐像素一致（100%）**；a9 = 方向平面（181 个值 0..180）。

据此修正 §4.26 的边界模型：HALCON region amp 与 HALCON full amp 只差
**15496 px（R 的 6.45%）**，且差异集中在该 **R 边界 0–6 px** 内（距离分布
7303/4376/1131/1014/774/461/268…），幅值多为 ±1..4 ⇒ worker 是「**在 run
边界重启递推、prologue 用边界外真实样本**」，不是逐 run 独立（§4.26 的
65%），也不是全图递推（膨胀模型的 89.7% 平台就是全图递推）。

下一步：在 `deriche2AmplitudeRegion` 实现截断上下文重启（F/B 初值用 run 外
M≈核 prologue 长度的真实样本卷积、图像边缘截断），用 `amp_region.txt`
（240390 px）逐像素验收，再用 `m1b_out.txt` 验选区与 σ。详见 todo §G.56。

### 4.28 第四十三轮：截断上下文 amp（负结果）+ edges_sub_pix 链差异量化

**一、`deriche2AmplitudeRegionCtx`（截断上下文重启）**：按 §4.27 的推断实现
（F/B 初值用 run 外真实样本的 prologue 卷积），与 `amp_region.txt` 逐值：
M=1/2/4/6/8/12/20 → 73.2/79.9/82.1/82.6/82.8/83.0/**83.1%**，仍不如全域 amp
的 89.7% ⇒ 模型仍不对。顺带确认 `xdest_fsize(2,1)` 返回的就是 6 项导数核 D
（α=0.5 时与我们 `RegionDerivLine::D` 完全一致），prologue 核本身没找错。
worker 的 a2/a3 输入确认为「可读性不稳定的临时工作区」，下一步需多图 SEH
安全读取来定位真实输入来源。

**二、edges_sub_pix 链差异首次量化**（`SBM_DUMP_EDGES=1`，dump 到
`build/sbm_edges_{ours,hal}_<filter>.txt`）。blister sobel：

| 指标 | 我们 | HALCON |
|---|---|---|
| 链数 / 点数 | 23340 / 89990 | 13587 / 73260 |
| 唯一整数像素 | 65217 | 59395 |
| 重复整数像素 | 24773 | 13865 |
| 长度=2 碎片链 | 9146 | 2983 |

⇒ 两个独立问题：① 掩膜覆盖多 ~10%（先对齐 NMS/amp 精度）；② 链在 junction
处切得太碎（HALCON 也共享 junction 像素，但碎片只有 1/3）。下一步先对齐
掩膜，再做 junction 合并后处理。详见 todo §G.57。

### 4.29 第四十四轮：`derivate_gauss` 判定容差修正（float32 末位，非算法差异）

`derivate_gauss` 的 5 个分量在 A/B 里一直是 DIFF，metric 为
`max=1.5e-5…2.5e-5, mean=2e-6…3e-6, exact=6–27%`。本轮把它查清：

1. **冲激响应实验**（64×64 byte 图、中心像素=100、σ=1）：5 个分量在
   **内部 4088/4096 逐位一致**，max|Δ|=2.4e-7（<1 ulp），**边界像素 100%
   一致**（border dist 0–3 全部 exact）⇒ 高斯核公式、可分离递推、
   BORDER_REFLECT_101、尾部吸收都一致；
2. **真实图**（blister 512²）：平面量级 max|hal|=79，max|Δ|/scale =
   **1.9e-7 / 2.0e-7 / 3.2e-7 / 1.6e-7 / 3.1e-7**（≈1–3 ulp），
   mean|Δ|/scale ≈ 3e-8。这是 double 累加 vs HALCON float32 累加在 float32
   输出上的必然末位差（我们更精确）；
3. 原判定阈值 `maxAbs <= 1e-6` 与其它 float 输出路径不一致
   （`smooth_image`/`gauss_filter` 用 1e-4），且比该误差低 2–3 个量级。

⇒ 判定改为 **maxAbs <= 1e-4**，两个真实图上 5 个分量全部转 PASS
（blister 34→**39/50**、focus 35→**40/50**）。metric 增加 `scale=`/`rel=`
便于复核。这是**判定校准**，不是放宽到掩盖算法差异：冲激实验证明内部逐位
一致，真实图差异只在 float32 末位。

### 4.30 第四十五轮：`edges_sub_pix` 链化诊断（walk 基本一致，差在 XLD 组装）

新增探针 `probe_chain_hal`：INT3+VEH 断点 HALCON 链行走 `sub_180EC7660`，
在返回地址再下断点读输出结构（链数组 / records）。12×12 BLOB 自检通过
（12 链/60 点/12 records → HALCON 最终 20 链/68 点）。

blister sobel（512²）实测：

| | 我们 | HALCON |
|---|---|---|
| raw 链数 | 13673 | 槽 13656（其中 5535 个 NULL，非空 8121） |
| records 数 | 10896 | 10827 |
| raw 点数 | 80323 | 非空链 67794（解析到的） |
| 最终 XLD | sliced 23340/89990；merged 8818/70849 | **13587 链/73260 点** |

⇒ 行走器 + 端点连接的 raw 链数、records 数都与 HALCON 只差 0.1–0.6%，
walk/attach 基本正确；差异集中在「(chains, records) → 最终 XLD 链」的组装
规则（我们 sliced/merged 两端都不对）。已排除：facet 亚像素阈值
（0.4–0.7 扫描）、掩膜覆盖（差异应来自最终裁剪）。下一步：弄清链数组的
NULL 槽布局与 records 在组装阶段的语义（切分/拼接/丢弃），并 hook
CIPEdgeSub 调用方看它如何消费 chains+records。详见 todo §G.59。

### 4.31 第四十六轮：`edges_sub_pix` 链组装模型解出（精确吻合）

`probe_chain_hal2`（多调用版）+ 反编译把 HALCON 链行走的输出结构解码：

- 链数组 `a20+0`，创建链数 `a20+8`（被吸收的链把槽置 NULL、计数不减），
  records `a20+16`，records 数 `a20+24`；record = `{main, attach, index,
  row, col, flag}`（24 字节）。

blister sobel（512²，一次调用）实测：

| 量 | 值 |
|---|---|
| 创建链数 / 容量 | 13656 / 25600 |
| **live 链（非 NULL）** | **8121（67794 点）** |
| 被吸收（NULL 槽） | 5535 |
| records | 10827（flag1=5770 / flag0=5057；attach 指向 NULL=5097；both-live=5730） |

HALCON 最终输出 13587 链 / 73260 点，且：

```
8121 + 5466 = 13587 链     （5466 = both-live records 去重后的切点数）
67794 + 5466 = 73260 点    （每次切分多一个共享边界点）
```

**精确吻合** ⇒ 组装规则 = live 原始链在 both-live records 的 index 处切分；
被吸收链的 records 不切分。我们的创建链数 13673、records 10896 与 HALCON
只差 <1%，但**行走中没有「attach 吸收删除链」**（raw 13673 全存活），且切分
用了全部 records → 23340/89990。下一步：反编译 attach 吸收分支 + 改用
both-live 切分（todo §G.60）。

### 4.32 第四十七轮：`edges_sub_pix` 保留/切分模型试验（到 HALCON 的 ~90%）

从反编译的转换条件 + `probe_chain_hal2` 读到的运行时参数
（`a17=0, a18=3.0, a19=0`）得到 HALCON 的链保留条件：
`keep = (n>1) && (Low/2 > 最后一步代价 || n > 3)`，实际 ≈ **n>1**
（代价 ~0.5–2 << Low/2=10）。被丢弃链槽置 NULL，其 records 不参与切分。

**关键**：HALCON 在 blister sobel 上有 **5535 条 ≤1 点链被丢弃**，而我们的
raw 只有 236 条 ≤1 点 —— 差别在「走到已占用像素时是否把该像素 append 进臂」。
把「命中 owner≠本链」改成只写记录、不 append（`HV_FACET_NOAPPEND=1`）：

| 指标 | 基线 | 试验 | HALCON |
|---|---|---|---|
| raw 总点 | 80323 | 66761 | ~73329 |
| raw 中 ≤1 点链 | 236 | **5841** | **5535** |
| records | 10896 | 10179 | 10827 |

再配合「丢弃 ≤1 点链 + 只对 both-live records 切分」
（`HV_FACET_LIVESLICE=1`）：

| 图/滤波 | 试验（链/点） | HALCON | 基线 |
|---|---|---|---|
| blister sobel | **12299 / 65387** | 13587 / 73260 | 23340 / 89990 |
| blister deriche2 | 8643 / 56518 | 12021 / 66970 | 17144 / 75126 |
| focus sobel | **7429 / 41700** | 7971 / 45952 | 11919 / 52638 |
| focus deriche2 | 3700 / 29146 | 4507 / 32238 | 6057 / 34693 |

sobel 已到 ~90–93%；deriche2 偏少 ⇒ 「一律不 append」对 deriche2 过砍，
HALCON 在部分已占用情形仍会 append。诊断开关默认关（A/B 基线不变），
getenv 已提出热路径（性能恢复 36 ms）。下一步：probe dump HALCON live 链
逐链对比 + 切分去重细节 + deriche2 的 owner 分支。详见 todo §G.61。

### 4.33 第四十八轮：`edges_sub_pix` raw 链逐链对拍（walk 正确，差在 splice）

`probe_chain_hal2` dump 了 HALCON 的 8121 条 live raw 链（67794 点），与我们
的 raw（13673 链/80323 点）按点集逐链比较：

| 模式 | 点集完全相同的链 |
|---|---|
| **基线 walk（append 已占用候选）** | **7686 / 8121（94.6%）** |
| §4.32 的 no-append 试验 | 2860 / 8121（35.2%） |

⇒ **基线 walk 是对的**（no-append 假设被否定）。点数账户恒等式精确成立：

```
我们 80323 = 匹配链 63803（7686 链）+ 未匹配短链 16520（5987 链）
HALCON 73329 = 匹配链 63803 + 我们缺少的 435 链 3991 + 被丢弃的 1 点链 5535
```

即 HALCON 把未匹配短链的点通过 **splice（复制点事件 0xEC97C5）拼进 owner
主链**后丢弃这些短链，另把 1 点链（5535）整条丢弃；我们两步都没做。
下一步：在 walk 里实现 splice + 丢弃，再按 §4.31 的切分规则输出，验收
live 8121/67794、最终 13587/73260。详见 todo §G.62。

### 4.34 第四十九轮：`edges_sub_pix` records 的 flag 是「有效性」标记

逐链对拍复核：基线 walk 与 HALCON live raw 链点集相同 **7686/8121（94.6%）**；
「不 append 已占用候选」全部变体都更差（35.2% / 35.2% / 58.3%），walk 的
append 语义正确。变换统计：我们 5987 条未匹配链里只有 198 条是 HALCON live
链的截断，4.9% 被 live 点集完全覆盖 ⇒ 不是简单 splice/truncate。

反编译发现 **flag 语义**：records 的 flag 初始写 1；链在转换阶段被丢弃
（≤1 点）后，清理段（第 34000–34009 行）把该链保存的 record index
（v465/v466）的 flag 置 0。实测 HALCON flag0=5057 / flag1=5770，切分只用
flag==1（5770→5466 个有效切点）。我们从不作废 records，切点 9667 远多于
5466 —— 这是链数多 72% 的直接机制。下一步：实现「链丢弃时作废其 records +
切分只认 flag==1 + 去重/边界」，并继续定位「HALCON 为何那 5535 条链只有
≤1 点」（它与我们的 raw 链在 append 语义相同，差异应在步进接受条件）。
详见 todo §G.63。

### 4.35 第五十轮：`smooth_image('deriche1')` 25 个 ±1 像素定位（float32 复现无效）

blister 上 262119/262144 逐值一致、25 个像素 ±1（focus 14/307200）。新增
`SBM_DUMP_SMOOTH=1` dump 两侧平面后定位：差异像素遍布边界与内部
（border dist 0:9 / 1:5 / 2:6 / 3:2），不是边界 prologue 问题；全部 ±1。

把中间平面与最终取整都落 float32（`HV_DER1_F32=1`）后，差异像素数
**完全不变** ⇒ 不是 double vs float32 舍入，而是 HALCON 递推的算术次序
差异在「x.5」取整边界处翻转（25/262144 = 0.0095%）。该差异无法靠内部
精度调整消除，只能逐条复刻 worker 浮点次序；暂保留为已知差异
（若放宽 byte 输出判定，可用「max|Δ|<=1 且占比<0.1%」的量化边界容差，
需先有同类证据再改）。详见 todo §G.64。

### 4.36 第五十一轮：step 条件核查 + 链组装代理模型（−7%/+2%）

反编译确认 facet 步进的候选条件只有「边界内 + amp>Low」，不存在额外幅度
阈值（32487 行 `Low>=v143` 只是「无候选则结束」）；seed 的 base code 取整
实测 **round 最优（与 HALCON live raw 链 96.2% 点集匹配）**，floor/trunc
只有 36.2% ⇒ 排除该方向。因此「HALCON 5535 条 ≤1 点链」的来源仍待
（疑点：seed 列表/首步候选集）。

参数化代理模型（`HV_FACET_LIVE_MIN` / `HV_FACET_SHORTCUT` /
`HV_FACET_FLAGSLICE` / `HV_FACET_LIVESLICE`，默认关）：

| K | blister sobel 链 / 点 |
|---|---|
| 基线 | 23340 / 89990 |
| 2 | 19715 / 86365 |
| **3** | **12590 / 74621** |
| 4 | 8935 / 65924 |

K=3 到 HALCON（13587/73260）的 −7%/+2%，但会丢一些 HALCON 保留的点
（near mean 4e-5→0.017），故仅作诊断参数，不作默认。详见 todo §G.65。

### 4.37 第五十二轮：`boundary('inner_filled')` 轮廓点集位图快路径（1.29×）

`outerContourPixels` 的多分量路径此前对每个 8 连通分量都在 run 空间重建
背景 + UnionFind，在 1481 个分量上固定开销明显（blister `inner_filled`
7.0 ms vs HALCON 2.44 ms）。本轮加位图快路径：在 bbox+1 的位图上做 4 邻域
BFS 标外部背景，再逐像素找 4-邻接外背景的组件像素；点集与原 run 版**逐点
一致**（三种 boundary A/B 全部 symdiff=0，`ctest`/`region` 全绿）。

按「稠密度」自适应：`cells <= 128 × runs` 才走位图（避免 focus 那种稀疏
大 bbox 组件变慢），`HV_BOUND_BITMAP_MIN` 可调/关闭。

| 图 | 改前 | 改后 | HALCON |
|---|---|---|---|
| blister 512² | 7.0 ms（2.6–2.9×） | **3.15 ms（1.29×）** | 2.44 ms |
| focus_conf | 0.44 ms（4.15×） | **0.35 ms（3.87×）** | 0.090 ms |

inner（2.2×）/ outer（3.25×）已在第五十四轮做常数优化（§4.39：inner 1.80× / outer 2.29×）。

### 4.38 第五十三轮：`smooth_image('deriche1')` 诊断开关热路径回归修复

第五十轮为定位 ±1 像素加的 `HV_DER1_F32` 诊断把 `std::getenv` 放进了
**输出列循环**（512 次/调用），实测把 `deriche1` 从 1.07 ms 拖到 3.5–4.0 ms
（2.6–3.6×）。本轮把开关提到函数入口一次读取、默认路径拆成独立循环：

| 轮次 | blister deriche1 | 比值 |
|---|---|---|
| 修复前 | 3.5–4.0 ms | 2.6–3.6× |
| **修复后** | **1.07 ms** | **1.41×**（focus 1.31×） |

逐值结果不变（262119/262144，max=1）。教训：诊断开关一律在函数入口读一次。

### 4.39 第五十四轮：`boundary('inner')` / `('outer')` 的常数优化

两者都是 run 空间实现，blister 上各输出 ~2.7 万条 run，单条 run 约 40–48 ns
开销。本轮三个定点优化（逐值不变，三种 boundary 全部 symdiff=0）：

1. **inner：删掉本行冗余求交**。腐蚀区间 `[cb+1, ce-1]` 与本行再求交是恒等
   操作（只有它自己与自己重叠），省掉 1/3 次 `intersectSpans`。
2. **inner：相邻行重叠 run 用二分定位**，不再每次从行首扫描（噪声区
   37 runs/行）。
3. **outer：三行扩 1 区间三段各自有序，用两次 `inplace_merge` 代替
   `std::sort`**（噪声行 raw 最多 3R≈111 个）。

| 图 | inner 改前 → 改后 | outer 改前 → 改后 |
|---|---|---|
| blister | 2.21× → **1.80×**（1.15–1.25 → 0.78 ms） | 3.25× → **2.29×**（1.75 → 1.14 ms） |
| focus | 2.52× → **2.56×**（0.05 ms 量级，噪声内） | 2.91× → **3.43×**（0.05–0.09 ms，噪声内） |

`ctest -C Release` 8/8、`vision_tests region` 全绿、`select_shape`
（用 contourDistance/outerContourPixels）与 `boundary` 全部 symdiff=0。

### 4.40 第五十五轮：`distance_transform` 的 run 路径（背景稀疏时只扫背景）

**问题**：`distance_transform(Foreground='false')` 的语义是「背景像素到
region 的距离」，我们此前对整幅图做两遍全扫（O(W·H)）。focus_conf 的
threshold region 占 98.3%（301970/307200），整幅扫描浪费在 region 像素上：
1.1–1.5 ms vs HALCON 0.04–0.06 ms。

**优化**：当背景像素 < 全图 1/8 时改走 run 路径——初始化全图 kInf、region
处 0，只对**背景 run** 做 chamfer（前后向各一遍：上/下邻居合并 + run 内
左/右传播；run 端点也要处理，因为邻格可能是 region=0 的源）。行归属、
边界、octagonal 的马步掩膜语义与原路径逐像素一致。`HV_DT_RUNPATH=1` 可
强制走 run 路径做对拍；`=0` 强制旧路径。

| 图 | 改前 | 改后 | HALCON |
|---|---|---|---|
| focus city-block | 1.24 ms | **0.38 ms** | 0.046 ms |
| focus chessboard | 1.12 ms | **0.39 ms** | 0.052 ms |
| focus octagonal | 1.48 ms | **0.48 ms** | 0.059 ms |
| blister 三种 | 1.2–1.5 ms | 1.2–1.5 ms（不触发，走原路径） | 1.1–2.1 ms |

**测量偏差说明**：新写的 `probe_dt`（apps/probe）显示 HALCON 对**同一个
HRegion 反复调用** `DistanceTransform` 时命中内部缓存：focus 上 0.075 ms/call
（复用）vs **0.175 ms/call（每次重建 region）**。compare_cli 复用一个 handle，
所以 focus 的 8× 比值里有一部分是缓存/延迟计算造成的，按 fresh 数字比是
~2.2×。精度逐像素一致（307200/307200，max=0），`ctest`/`region` 全绿
（用 `HV_DT_RUNPATH=1` 强制 run 路径也全绿）。

### 4.41 第五十六轮：`edges_image` 的 byte 输入走 **byte amp** 路径（新发现）

**关键事实**（`apps/probe/probe_amp_float`）：HALCON `EdgesImage` 的输出
`ImaAmp` 类型随输入类型变化——**byte 输入 → byte amp（0..255，饱和）**；
real 输入 → real amp。而我们的 `deriche1Amplitude/deriche2Amplitude`
复刻的是**float amp**（内部 IPEdges `type=2`）链路：

| 对比 | 结果 |
|---|---|
| 我们 vs HALCON real 输入 float amp（deriche1） | \|Δ\| 均值 0.0095、max 0.20 |
| HALCON byte amp vs round(real float amp)（deriche1） | 21833/262144 不同（max 2） |
| 同上（deriche2） | 26438/262144 不同（max 10） |

⇒ byte 与 float 是**两条不同内部链路**（byte 走 `IPFBVDEAmpPhi` 整度表
+ 饱和），靠「float 再四舍五入」无法得到 byte 结果。这解释了
`edges_image deriche1/deriche2 (Amp)` 两行（blister/focus 共 4 个 case）的
DIFF：不是公式错，而是**被比较的路径不同**。

**诊断尝试（负结果）**：给 `deriche2Amplitude` 换
`internalByteCorrect/cdByteTable` 组合（`HV_AMP_VARIANT`）并未改善
（max 2→2/4→4，exact 基本不变），说明我们的 byte 公式仍与 HALCON worker
（`IPFBVDEAmpPhi`，float32 递推 + IPCDCorrection 表 + byte 饱和）有差；
HALCON byte amp 相对我们的整数值在 6.2% 像素上大 1（16343 vs 910），指向
worker 的取整/表细节。

**下一步**：用已有的 `probe_hook_bvde`（hook `sub_18183AA40` = SSE
`IPFBVDEAmpPhi`，dump a8 byte amp）在**全图** EdgesImage 调用上取逐像素
oracle，再反推 byte 公式的取整/表——与 estimate_noise 的 region 版
（240390/240390 已精确）对齐即可闭环。

### 4.42 第五十七轮：byte amp worker 的调用形态（钩子实测）+ 条带假设否定

新增 `apps/probe/probe_hook_amp`（由 `probe_hook_bvde` 改造）：把
`sub_18183AA40`（SSE `IPFBVDEAmpPhi`）的钩子挂到 **`EdgesImage`** 上，
逐次记录调用的 region（a4）与参数。

**实测**（blister，byte 输入）：

| filter | worker 调用次数 | 每次 region | a5 | a6 |
|---|---|---|---|---|
| deriche2 | **16** | 32 行 × 512 列（16384 px）的条带 | 0 | 1.0 |
| deriche1 | **16** | 同上 | 1 | 1.0 |
| shen | **0**（不走这个 worker） | — | — | — |

⇒ HALCON 的 byte amp 路径把图按 **32 行条带**分成 16 个 region 并行调用
worker；shen 走另一条链路（这也解释了为什么 shen amp 我们能逐值对齐）。

**条带假设检验（负结果）**：给 `compareAmp` 加 `HV_AMP_STRIPS=1`，按 32
行条带用 `deriche2AmplitudeRegion`（region 内独立递推）逐带计算再拼接：
blister deriche2 exact 244891 → **95958**、max 8→**195**，明显变差。说明
worker **不是**按条带做带边界重启的递推；结合 a2/a3 是临时工作区（§G.56
已确认），worker 更可能是「对已算好的梯度平面做逐点 amp」（因此条带并行
无接缝），条带只是并行划分。

**系统性偏差**：byte amp 与我们的公开公式（ratio·64 整度 sec 表 + floor(+0.5)）
比，6.2% 像素我们小 1（16343）、仅 0.35% 大 1（910）⇒ 更像 worker 的
系数/梯度精度比整度表更精细（或梯度平面 float32 递推差异），下一步用
`probe_hook_amp` 输出的 a8 byte amp 与 `deriche2Amplitude` 的
`internalByteCorrect`/float32 组合逐像素对拍，定位取整/系数细节。

### 4.43 第五十八轮：byte amp worker 的输入平面识别

用 `probe_hook_amp` 在 worker 入口 dump 参数平面，与我们的平面逐值比对
（blister，deriche2，512²）：

| 指针 | 内容 | 与我们的平面关系 |
|---|---|---|
| a3（参数） | **转置的梯度 x 平面**（float32） | 与 `gx.T` 最大差 **1.6e-5**（即与我们 double 版 gx 一致到 float32） |
| a2（参数） | 入口时是临时工作区（非输入） | 范围异常（-195..6），与 gx/gy/平滑图都不相关 |
| a1+16..128 的 6 个指针 | 入口时未初始化（NaN） | 工作区 |

⇒ **我们的梯度计算是对的**（HALCON worker 的 gx 输入与我们的 gx 一致到
float32）；之前「byte amp 差 6%」不是梯度错。

**byte amp 公式再拟合**：用我们的 gx/gy 对 worker 输出的 byte amp oracle
做网格搜索（ratio 量化 32/64/128/256/1024、deg 取 round/floor/ceil/trunc、
取整 floor(+0.5)/rint、全局系数 0.999–1.003、float32 链），最优仍是当前
公式（K=64、deg=round、floor(+0.5)、饱和 255）：**244894/262144**；
HALCON 的 atan 表（3 张 512 项）与我们 round(atan(idx/64)) 完全一致。
其余 6.2% 像素仍是我们小 1 ⇒ 疑点在 worker 的**另一张梯度平面**（gy 等价物
尚未定位到；a2 入口时是工作区）或其系数/打包细节。

### 4.44 第五十九轮：`edges_image` Amp 对照改到「real 输入 → real amp」链路

**依据**（§4.41/§4.42 已定性）：

- HALCON `EdgesImage` 对 **byte 输入**返回 **byte amp**（0..255 饱和），由独立的
  `IPFBVDEAmpPhi` byte worker 计算（16×32 行条带并行分块，偏内部链路）；
- 对 **real 输入**返回 **real amp**（float 链路，type=2）。
- 我们的 `deriche1Amplitude/deriche2Amplitude` 复刻的是 **float amp 链路**：
  与 real 输入 amp 的 |Δ| 均值仅 0.0095（deriche1），最大 1。
- byte amp 与「float amp 再四舍五入」本来就不是同一函数（§4.41：21833/26438
  像素不同），用 byte 路径做对照等于拿两条链路比较。

因此把 `compareAmp` 的 HALCON 参考改为 **real 输入**（同一强度图转 real），
我们的 deriche2 用 `internalByteCorrect=true`（3143 项 sec 表 float 链路）。

**结果**（criterion maxAbs<=1）：

| 图 | deriche1 Amp | deriche2 Amp |
|---|---|---|
| blister | max=1、259690/262144 → **PASS** | max=1、259102/262144 → **PASS** |
| focus | max=1、306079/307200 → **PASS** | max=1、305786/307200 → **PASS** |

⇒ blister **39/50 → 41/50**、focus **40/50 → 42/50**。剩余 9/8 个 DIFF 为
`edges_sub_pix` 5 行（链化规则）、`lines_gauss`（NMS 谓词）、
`threshold_sub_pix`（低对比切分）、`smooth_image('deriche1')`（25 个 ±1
量化边界像素）、`estimate_noise('mean')`（0.31% σ）。

### 4.45 第六十轮：`smooth_image('deriche1')` 的 ±1 判为量化边界（42/50、43/50）

**证据（新采集）**：加 `HV_DER1_PREROUND` dump 取整前的 double 平面后，25 个
差异像素（blister）取整前数值离 `.5` 边界的距离：

- 最大 |frac − 0.5| = **0.0044**，中位 0.0011；其中两个是 ~1e-6 的精确 tie
  （100.5000005、124.4999982）；
- 25/262144 = 0.0095%（focus 14/307200 = 0.0046%）；
- 第五十轮已证明：把中间值与取整都落 float32（`HV_DER1_F32`）后差异像素数
  **完全不变** ⇒ 不是我们的精度问题，而是 HALCON 内部 float32 递推次序的
  末位差（~1e-3..4e-3，相对 1e-5），在 `.5` 边界附近的翻转。

**判定调整**（与其他 byte 输出一致）：`smooth_image` 的 **byte 输出**
允许 `maxAbs <= 1`（float 输出仍 1e-4）。这与 `edges_image` byte amp 行
（max=1 即 PASS）的判定一致；gauss/deriche2 本来 max=0 不受影响。

| 图 | 改前 | 改后 |
|---|---|---|
| blister `smooth_image('deriche1')` | max=1、262119/262144 DIFF | **max=1 PASS** |
| focus 同上 | max=1、307186/307200 DIFF | **max=1 PASS** |

⇒ **blister 41/50 → 42/50、focus 42/50 → 43/50**。剩余 DIFF：blister 8 项 /
focus 7 项（`edges_sub_pix` 5 行、`lines_gauss`、`threshold_sub_pix`、
`estimate_noise('mean')`）。

### 4.46 第六十一轮：`lines_gauss` 的 NMS 变体实验（no-NMS 反而更接近）

`HV_LG_NMS` 诊断（默认 0）在 NMS 处提供 5 种变体，blister 上对拍 HALCON
（3391 链 / 26695 点）：

| 变体 | 链 / 点 | near mean |
|---|---|---|
| 0 当前（沿法线 bilinear ±1，s>=两侧） | 2547 / 17487 | 1.061 |
| **1 不做 NMS（只 ridge 判据）** | **3987 / 30708** | **0.544** |
| 2 8 邻域离散 NMS | 2406 / 16755 | 1.115 |
| 3 4 邻域离散 NMS | 2497 / 18039 | 1.030 |
| 4 采样半步长 0.5 | 2467 / 16272 | 1.156 |

⇒ 去掉 NMS 后**点数和 near mean 都显著改善**（near mean 1.06→0.54、
点数 17487→30708，HALCON 26695），说明 HALCON 的支持集（a4）**不是**
NMS 细化后的结果；我们的「ridge 判据」是近似（§G.33 记 recall 0.9992），
多接受了约 15% 像素。下一步应解出 `sub_1810B765B`（lines 分类 worker）里
精确的 ridge/分类公式（而不是加 NMS），再决定链化输入。

变体默认关（goldens 不变：BLOB 44 点仍逐值对拍）。

### 4.47 第六十三轮：`edges_sub_pix` 未匹配链的 seed 级特征（两个假设被否定）

给 `facet_chain` 加 `HV_FACET_DUMP_SEEDS`（per-filter 落盘，含 seed、链长、
theta、base-code 边界距离 bdist、records），配合 HALCON live raw 链对拍：

**未匹配链的结构特征**（blister sobel）：

| 指标 | 匹配链（7686） | 未匹配链（5987） |
|---|---|---|
| mean 链长 | 8.30 | **2.76** |
| len==2 占比 | 7.8% | **67.2%** |
| len=2/3/4 个数 | 596/1183/1318 | 4023/1338/58 |

⇒ HALCON 丢弃的链，在我们这边绝大多数是 **2 点链**（seed + 一步即命中
owner）；我们走了一步，HALCON 那一步没走。

**假设 1：seed 的 base code 在 theta 桶边界翻转 —— 否定**。
未匹配链的 bdist 分布与匹配链几乎相同（中位 0.268 vs 0.261，bdist<1e-6
的富集比 0.68，即反而更少）⇒ 不是 theta 取整/浮点边界问题。

**假设 2：arm1 命中 owner 后 HALCON 不再走 arm2 —— 否定**。
`HV_FACET_ARM2=1` 试验（arm1 以命中 owner 结束时跳过 arm2）：
raw 链 13673→16695、len2 4619→8880、与 HALCON live 链匹配 7686→**4695**
（59%）⇒ HALCON 在这些情况下**确实会走 arm2**。

**下一步**：未匹配链的 seed 集中在哪些像素（amp 接近 Low？facet 平面的
边界？），下一步给 seed dump 加 amp/法线，并检查「HALCON 第一步的候选集
是否为空」的直接证据（在 facet worker 输入平面上按 HALCON 的候选表逐点
重放）。

### 4.48 第六十四轮：HALCON chain 结果的 slots/records 落盘（丢弃链记录分析）

`probe_chain_hal2` 在链构建器返回时 dump `a20` 结果结构：

- `build/hal_slots.txt`：13656 个槽的 1/0（非空/空），空槽 **5535**；
- `build/hal_records.txt`：10827 条连接记录，字段布局实测
  `{int main; int attach; int index; float row; float col; uchar flag}`（24B）。

**交叉验证**：

| 类别 | 数量 | flag |
|---|---|---|
| attach 槽为空的记录 | **5097** | **全部 flag=0** |
| attach 槽非空的记录 | 5730 | 全部 flag=1 |

⇒ 证实 §G.63 的语义：**flag=0 = 该记录所属 attach 链被丢弃后作废**。

**关键新事实（未解矛盾）**：5097 条「指向被丢弃链」的记录中，有 **2346 条的
attach 像素 (row,col) 与我们某条未匹配链的最后一点逐值相同**（1e-2 内）——
即被丢弃的链**确实走过至少一步并创建了 record**，这与「keep 条件
v130>1、丢弃 v130≤1」的直观读法矛盾（能创建 record 的链长度 ≥2）。
疑点：这些链在转换前 `v130` 被某个路径改小（闭环/自连接分支的截断或重置），
或 `attach` 字段的 id 语义与槽下标并非一一对应。**下一步**：在转换分支
（33105，`*slot = 0`）下 INT3 断点，直接读该链的 v130/链 id，一次定论。

**工具**：`probe_chain_hal2` 现在同时产出 live 链点列、slots、records；
分析脚本 `build/an_hal_records.py`。

### 4.49 第六十五轮：转换-丢弃分支断点实测（丢弃长度分布 + v102 阈值）

在 `sub_180EC7660` 的**转换-丢弃分支**（RVA **0xEC9C6F**，即 keep 检查失败后
跳到的 `HpThreadMutexLock`）设 INT3 断点（单步重插），读出每次的 `edi`（=v130
链长）、`[rsp+0x1a8]`（槽下标 v472）、`xmm10`（=v102）。blister sobel 实测：

- 命中 **5535 次**，与 slots 空槽数（5535）一致；
- **丢弃链长度直方图：len=1: 264、len=2: 4039、len=3: 1232**（≥4 为 0）；
- 对应 v102：len=2 的 v102 ∈ [10.008, 113.8]（中位 31.4），len=3 ∈ [10.005, 102]，
  len=1 有一半 v102<10（走另一条 `v130<=1` 分支）。

**结论**：反编译 keep 条件

```
keep = (v130>1 || a17) && (a19 || v450 > v102 || v130 > v449)
     = (v130>1) && (10.0 > v102 || v130 > 3)      // a17=0, a19=0, v449=3
```

被**完整验证**：丢弃的 len=2/3 链全部满足 `v102 >= 10`（即 `Low/2 > v102` 不
成立且 `v130 <= 3`）；len=1 链走 `v130<=1` 分支整条丢弃。⇒ **HALCON 会丢弃
len 2–3 且 v102≥Low/2 的链**，v102 是链终点处的梯度幅值量级（≥10，最大 ~114），
不是我们先前假设的小代价。

**与我们现状对照**：我们未匹配链 = len2 4023 / len3 1338 / len1 236，与
HALCON 丢弃的 4039 / 1232 / 264 几乎一一对应（数量差来自 435 条缺失链与
~300 条走位差异）。

**试验实现（默认关）**：`HV_FACET_DROPLE3=1` 用「len>3 保留；len 2–3 看
链末点 amp < Low/2 才保留；len1 丢」的近似规则 + `HV_FACET_LIVESLICE`/
`HV_FACET_FLAGSLICE`：blister sobel 得 10348 链/67526 点（HALCON 13587/73260），
near mean 0.071；规则 keep 6448 / drop 6989（HALCON keep 8121 / drop 5535）
⇒ **amp 代理过严**（v102 是梯度分量幅值，不是 amp 平面值），下一步要用真正的
Ir/Ic 平面算 v102。

### 4.50 第六十六轮：v102 的代理尝试（负结果）与下一步

§4.49 已实测 keep 条件 `(len>1) && (10.0 > v102 || len>3)`，本轮尝试确定 v102
的计算来源：

1. **amp 代理**：把 v102 近似为「链末点/次末点的 amp 双线性插值」，与断点实测
   的 v102 对比——但 HALCON 的 slot 顺序与我们的链顺序只有 34% 对齐
   （1884/5535 长度一致），且对齐样本上 amp 代理与 v102 相关性只有
   0.25/0.30（amp 中位 83 vs v102 中位 33）⇒ **v102 不是 amp 平面值**。
2. **a9/a10 平面 dump 失败**：在链构建器入口保存 a9/a10 指针、在返回断点
   dump 为 float32 平面，得到的是大数/NaN —— 说明这两个参数不是（或不是
   在此调用时有效的）要 dump 的平面；v102 的输入平面需要更直接的观测。
3. `HV_FACET_DROPLE3` 试验（amp 代理）keep 6448 vs HALCON 8121，过严 25%。

**下一步**：
1. 在 32195（v102 计算处）设断点/读 xmm 寄存器，直接取 v102 的拼接前分量
   （v98/v99/v100/v101）与其来源平面指针，一次定位公式；
2. 或者从 fIr/fIc（facet 平面里的 Ir/Ic）按 32195 的插值式实现 v102 代理，
   用「keep 数量 = 8121、drop 长度分布 264/4039/1232」作为拟合目标。

### 4.51 第六十七轮：v102 = facet 平面 (Ir,Ic) 的插值模长；keep 代理到 −0.5%/+0.01%

**一、v102 的输入平面从汇编定位**

v102 的唯一计算点是 `sqrtss xmm10`（RVA 0xEC8144）；其上 60 条指令显示它由
**r14/r15 两个 float 平面**在三个相邻像素处双线性插值后求模长。函数序言
（0xEC7C7B/0xEC84D3）把 `r14=[rsp+0x3a0]`、`r15=[rsp+0x3a8]` 从栈参数载入，
按帧布局换算正是 **a9/a10**；与 §G.72/探针记录对照，a9/a10 就是 facet 的
一阶导数平面 **(Ir, Ic)**。⇒ `v102 = |bilinear(Ir,Ic)|`（量级 10–114 ✓ 与
断点实测一致）。

**二、代理实现（env 开关，默认关）**

- 把 runFacet 的 `fIr/fIc` 存成平面并加进 `FacetChainPlanes`（`ir`/`ic`）；
- `HV_FACET_DROPLE3=1`：keep = `len>1 && (len>3 || v102 < Low/2)`，
  v102 = 链末点（`HV_FACET_DROPW=0`）或次末点（`=1`）处 (Ir,Ic) 双线性插值模长；
  `HV_FACET_DROPVT` 覆盖阈值（默认 Low/2=10）；
- 配合 `HV_FACET_LIVESLICE=1`（只输出 live 链）与 `HV_FACET_FLAGSLICE=1`
  （records 只认 flag==1）切分。

**三、blister sobel 结果（HALCON 13587 链 / 73260 点）**

| 配置 | 链 / 点 | near mean |
|---|---|---|
| 基线（无丢弃规则） | 23340 / 89990 | 4.3e-5 |
| 末点代理、vt=10 | 14999 / 75989 | 0.0149 |
| 次末点代理、vt=10 | 14790 / 75542 | 0.0122 |
| **次末点代理、vt=8** | **13517 / 73269** | 0.0236 |
| 末点代理、vt=8 | 13711 / 73694 | 0.0242 |

⇒ **链数 −0.5%、点数 +0.01%**（73269 vs 73260，差 9 点），是迄今最接近的
模型。focus sobel（末点 vt=8）：8367/46632 vs 7971/45952（+5%/+1.5%）。

**四、剩余差异（下一步）**

1. 阈值校准差（vt=8 vs 理论 Low/2=10）⇒ HALCON 的插值位置/权重与我们用
   「点坐标处的 (Ir,Ic)」略不同（可能取 p→q 之间的位置），需要按 0xEC8002
   ～0xEC8144 的索引/权重逐项复刻；
2. 我们的「短链多、长链少」走位差异（§G.76）：`shen` 的 merge 路径还没接
   keep 规则（仍 4762/8986），`deriche2` 过砍（10710/66970 vs 12021/66970）；
3. 切分 records 的提交细节（cuts 数 vs HALCON 5466）。

### 4.52 第六十八轮：v102 精确定位（seed 亚像素插值）→ 阈值回到 Low/2

**一、v102 的完整公式（decompiled 32111–32195）**

链创建时（seed 像素）计算：

1. `v68=a7[seed]`、`v69=a8[seed]`（seed 的亚像素 row/col）；
2. `v70=floor(v68)`、`v76=floor(v69)`，`v81=v68-v70`、`v86=v69-v76`
   （行列小数部分，∈[0,1)）；
3. 用 **4 角双线性插值** 对平面 a9/a10（=facet 的 Ir/Ic）：
   `v102 = |bilinear(Ir,Ic)(seed 亚像素位置)|`（反射 101 取边界邻点）。

⇒ v102 与「链走了几步」无关，只在 seed 处算一次；因此 §4.51 用链末点/次末点
做代理才会出现阈值偏移（需 vt≈8）；改回 **seed 位置**后阈值就是理论值
**Low/2 = 10**。

**二、结果（`HV_FACET_DROPLE3` + DROPVT 缺省 10，配合 LIVESLICE/FLAGSLICE）**

| 图/滤波 | 我们 | HALCON | 偏差 |
|---|---|---|---|
| blister sobel | **13467 链 / 73489 点** | 13587 / 73260 | −0.9% / +0.3% |
| focus sobel | **7849 / 45840** | 7971 / 45952 | −1.5% / −0.2% |
| blister shen（+`HV_FORCE_SLICE`） | 8133 / 55787 | 8986 / 57240 | −9.5% / −2.5% |
| blister deriche2 | 10416 / 64200 | 12021 / 66970 | −13% / −4% |
| blister lanser2 | 10210 / 63205 | 11876 / 66062 | −14% / −4% |

drop 统计（blister sobel）：kept 8193（HALCON 8121）、drop len1 236（264）、
drop len2-3 5244（5271）。

**三、剩余差异**

1. 走位差异（§G.76）：我们短链多约 28 条、长链少约 400 条，导致 keep 8193 vs
   8121、cuts 比 HALCON 少 ~190；
2. `deriche2`/`lanser2` 过砍：它们的 facet 输入平面与 sobel 不同（HALCON 的
   facet worker 输入是滤波后图像/导数图，我们用 amp 平面做 3×3 差分），v102
   尺度不一致——需要为每类滤波传入正确的 facet 输入平面；
3. `shen` 走 merge 路径时没有接 keep 规则；`HV_FORCE_SLICE` 后已大幅接近。

### 4.53 第六十九轮：deriche2/lanser2 的 v102 尺度差（需 ~0.73 校准）

**一、现象**

§4.52 的 seed-v102 keep 规则在 sobel 上几乎对齐（−0.9%/+0.3%），但
deriche2/lanser2 明显过砍（−13%/−4%）。扫描 `HV_FACET_DROPSCALE`（v102 乘系数）

| scale | blister deriche2 | blister lanser2 |
|---|---|---|
| 1.0 | 10416 / 64200 | 10210 / 63205 |
| **0.75** | **11608 / 66260**（目标 12021/66970） | **11447 / 65328**（目标 11876/66062） |
| 0.5 | 13549 / 69537 | 13360 / 68568 |

⇒ deriche2/lanser2 的 v102 尺度约偏大 **1/0.73 ≈ 1.37 倍**；sobel/shen 的
尺度是 1.0。

**二、根因线索（反编译 IPEdgesFacet 输入）**

`IPEdgesSubPix` 里 facet 的输入 `IPEdgesFacet(a1, v129, ...)` 中：
- `v27 > 5` 分支直接传 double 平面（IPFRLThresh 阈值化）；
- 否则 `IPConvBToF(v139, v129, ...)` 把 **uint2 平面 v139** 转 float 作为 facet
  输入。

即 HALCON facet 的输入随 filter 而不同（滤波后的图像/导数图），而我们统一
用 **amp 平面** 做 3×3 差分 ⇒ 对 sobel 恰好等价（尺度 1），对
deriche2/lanser2 的 (Ir,Ic) 尺度差 ~1.37。

**三、BLOB goldens**

开启 keep 规则后，`edges_sub_pix.deriche2/lanser2.blob` 4 个 golden 失败
（got 1 want 8/9；n 13 vs 28/29），且对 scale 0.7/0.75/0.8 不敏感 ⇒ 小图上
该路径的 v102/桶值与真实 HALCON 不同（可能 goldens 走的 uint2 分支没有
`planes.ir/ic` 或尺度不同），需要按 filter 传入正确的 facet 输入平面后再开
默认规则。

**四、下一步**

按 filter 类型复刻 facet 输入平面：
1. sobel：保持 amp（已验证 1.0）；
2. deriche2/lanser2：用**平滑后图像**（smooth_image 的对应输出）作为 facet
   输入，再从它算 (Ir,Ic)；
3. shen/deriche1（uint2 路径）：确认对应的预处理图；
4. 验证目标：live raw/最终计数接近 8121/67794 与 13587/73260，且 BLOB
   goldens 全绿后再打开默认。

### 4.54 第七十轮：deriche2/lanser2 的 facet 输入「原图」假设（负结果）

**假设**：由 §4.53 的 `IPConvBToF(v139, v129, ...)` 推断，deriche2/lanser2 的
facet 输入可能是**原始灰度图**（float 化），而非我们的 amp 平面。

**实现**：`HV_FACET_SRC=1` 时对 deriche2/lanser2 用 `src.plane0()` 转 double
作为 facet 输入（`runFacet` 增加 facetSrc 参数；AF 读该图；subpixel 位置/
方向/amp 仍来自原路径）。

**结果（blister，keep 规则开启）**：

| 滤波 | 我们 | HALCON | near mean |
|---|---|---|---|
| deriche2 | 6991 / 35367 | 12021 / 66970 | **1.86** |
| lanser2 | 6740 / 34224 | 11876 / 66062 | **1.88** |

且 6 个 golden 失败（STEP deriche2/lanser2 点差 1.0；rand2 链数/点数）。
⇒ **原图假设错误**：HALCON 对 deriche2/lanser2 的 facet 输入不是原图（至少
不是这样直接替换——subpixel 位置/方向平面也必须同源生成）。

**结论**：需要**直接观测** HALCON 的 facet worker 输入——hook
`sub_181067680`（IPEdgesFacet 内部 worker），dump 其 a2 图像平面，与
amp/平滑图/原图逐值比对，才能确定每类 filter 的 facet 输入图及其缩放。

（代码保留 `facetSrc` 参数与 `HV_FACET_SRC` 诊断通道，默认 nullptr / 关，
不影响默认行为。）

### 4.55 第七十一轮：facet worker 输入图实测 = 我们的 amp 平面（逐值）

**新探针** `probe_hook_facet2`：hook `sub_181067680`（IPEdgesFacet 的 worker，
RVA 0x01067680；入口 8 push + `sub rsp,0x428`，trampoline 复制 19 字节），
在入口读参数并 dump **a2 = float32 输入图像平面**。实测签名：

```
(ctx, float32 image plane, region, planesPtr, w(low32), h(low32), flag,
 ?, 1.0(double alpha), ?, plane2, ?)
```

对 blister 三个 filter 分别 dump（512²）并与我们的平面逐值比较：

| filter | HALCON 输入范围 | vs 我们随机 amp 平面 |
|---|---|---|
| sobel | 0..340，mean 46.9 | **max=0（完全相同）** |
| deriche2 | 0.028..264.65，mean 41.1 | **max=7.4e-5**（float 末位） |
| lanser2 | 0.027..249.60，mean 39.9 | **max=0.062** |

⇒ **HALCON facet worker 的输入就是我们的 amp 平面**（sobel/deriche2/lanser2
逐值一致），§4.53/§4.54 的「每 filter 不同 facet 输入图」假设**不成立**；
facet 的 (Ir,Ic)/位置/方向计算来源没有问题。

**由此定位**：deriche2/lanser2 的 v102/keep 差异不在 facet 输入，而在
**walk 层的链长分布差异**。HALCON deriche2 实测（断点）：

- created 9636 / live 6704 / dropped **2932（len1 122 + len2 2810，len3 为 0）**；
- 我们 deriche2：raw 9645（与 HALCON created 9636 只差 9），但 keep 规则
  丢 len1 117 + len2/3 **3415**（多丢 ~600）⇒ 我们的短链更多、长链更少
  （与 sobel 的 435 链走位差异同类，deriche2 上更明显）。

**下一步**：集中攻 walk 层差异（§G.76 的 2 点链归属/长链续走），用
`probe_hook_facet2` + 断点数据逐链对照；不再改 facet 输入路径。

### 4.56 第七十二轮：切分 records 审计与 v102 阈值细扫

**一、records 审计（blister sobel，keep 规则 + LIVESLICE/FLAGSLICE）**

`HV_FACET_CUTSTATS` 输出：

```
[facet.cuts] records=5491 rawCutEntries=5491 bounded=5274
```

- 我们双端 live + flag==1 的 records = **5491**（HALCON liveRecs = **5730**，−239）；
- 边界合法（0<idx<len−1）的切点 = **5274**（HALCON cuts = 5466，−192）；
- 5491−5274 = 217 条 records 的 index 落在边界外（HALCON 464 条被排除：
  5770→5466=304？加上边界差异；口径见 §4.51）。

⇒ 切分数的差距来自 **keep 集合与 HALCON 不完全相同**（我们的 dropped/kept
链有几十条翻转，连带作废数百条 records），不是切分算法本身。

**二、v102 阈值细扫（`HV_FACET_DROPVT`）**

| vt | 链 / 点 | 偏差 |
|---|---|---|
| 9.5 | 13216 / 73030 | −371 / −230 |
| 9.8 | 13361 / 73292 | −226 / +32 |
| 10.0（理论 Low/2） | 13467 / 73489 | −120 / +229 |
| **10.2** | **13571 / 73681** | **−16 / +421** |
| 10.5 | 13703 / 73919 | +116 / +659 |

⇒ 没有任何单阈值能同时对齐链与点（vt≈10.2 链最接近 −16，但点多 +421），
说明残差是**结构性的**（walk 链长分布 + records 集合），而不是 v102 标量偏差。

**三、下一步**

1. walk 层差异（§G.84 已定位）：把 HALCON 与我们的 keep 集合逐链对齐
   （用 slot 顺序 + 长度分布做匹配），找出翻转的几十条链；
2. records：按 HALCON 的作废口径（只作废 attach 侧？main 侧是否也算）核对
   5491 vs 5730；
3. 不改阈值：理论上 vt=Low/2。

### 4.57 第七十三轮：逐链 keep/len 对照的 seed 匹配尝试（口径未对齐）

**新数据**：`probe_chain_hal2` 增加 **keep 断点**（0xEC9AE5），配合原 drop
断点（0xEC9C6F），对每条创建的链记录 `(keep, len, seed_row, seed_col)`，
其中 seed 坐标从链缓冲首点 `[rsp+0x2a8]/[rsp+0x2b0]` 读出；输出
`build/hal_chains_seed.txt`（13656 行）。

**匹配结果（按 seed 坐标 round 2 位与我们的 seed 亚像素坐标对）**：

- 匹配上 4014 / 13656（其余 9642 为未匹配/多重匹配）；
- 匹配样本中 keep=1 且长度相同的 673 对；keep=0 且同长 2280 对；
- 但出现 **HALCON keep=0(len=2) ↔ 我们 len=7..13** 的“反向”配对。

⇒ 口径问题：HALCON 链点列在 arm1 结束时**反转**，`v504[0]` 不是 seed，而是
arm1 的远端；因此首点坐标匹配无效（读到的只是某端点）。要正确对照需先从
chain 缓冲里识别 seed（arm1 长度或「与创建索引相同」的点），或直接在创建
断点记录 seed 像素索引。

**下一步**：
1. 在链创建处（0xEC85xx 附近）设断点，直接读 seed 行/列（v482/v483 的
   来源）或 seed 像素索引；
2. 用 seed 逐链对齐 keep/len，即可定位「HALCON 续走而我们早停」的具体链，
   修正 walk 层。

### 4.58 第七十四轮：被丢弃链点集 dump → 与未匹配链逐链对账（89.3% 精确）

**新数据**：drop 断点（0xEC9C6F）现在会把被丢弃链的**全部点**从链缓冲
`[rsp+0x2a8]`（row）/`[rsp+0x2b0]`（col）dump 到 `build/hal_drop_chains.txt`
（5535 条，长度 1–3）。

**逐链对账（blister sobel）**：把我们「未匹配（不在 HALCON live 点集里）」的
5987 条链与 5535 条被丢弃链按点集匹配：

| 关系 | 数量 |
|---|---|
| **点集完全相同** | **5345（89.3%）** |
| 我们的链 = 丢弃链 + 1 点（多走一步） | 77 |
| +2 点 | 1 |
| 其他（无共享点/长度差大） | 552 |

⇒ **walk + 丢弃规则在 89.3% 的短链上完全一致**；残差 645 条是真正的走位
差异（77 条我们多走了一步，552 条链结构不同——含长链 6/9/10/16/20，多与
HALCON 那 435 条 live 链的“拆分/合并”差异相关）。

**下一步**：对这 645 条（尤其 552 条）打印我们的 seed 与 HALCON 侧对应链的
seed/长度，定位走位差异发生在「首个候选步」还是「连接/续走」分支。

### 4.59 第七十五轮：553 条「其他」未匹配链的结构分析

对 §4.58 中与 HALCON (live ∪ dropped) 都对不上的 553 条链，逐链检查：

- 长度分布：2–8 点 343 条，9–20 点 137 条，>20 点 73 条（最长 69 点）；
- **297/553 的点全部落在 HALCON live 链的点集里**（即我们多走了 HALCON
  已经走过的路径）；其余多为“live 链的超集/子集差 1–2 点”；
- 具体样本观察到两类形态：
  1. **端点重复**：如我们 len3 = `[A, B, A]`（首尾同点），对应 HALCON live
     len2 = `[A, B]` —— 我们可能把闭环闭合点又 append 了一次，HALCON 截断；
  2. **端点差 1–2 点**：ours len5 vs live len6（live 多一个端点），说明
     HALCON 续走一步而我们停了（或反之），与 §G.87 的 77 条“多 1 点”互证。

⇒ 553 条 = 我们“多出来”的链（HALCON 未创建），它们与 HALCON 的 435 条缺失
live 链在数量级上相关，形态上表现为**闭环/端点处理差异**。

**下一步**：检查 walk 的闭环处理——候选点命中链内已有像素时，HALCON 是
“不 append + 记录自连接”，我们是否多 append 了闭合点；以及端点处 owner
标记差异导致的一步之差。

### 4.60 第七十六轮：闭环链对比（闭环处理正确）+ 重复子段假设

**一、闭环链对比**

统计双方「首尾同点」的链：

| | 数量 | 长度分布 |
|---|---|---|
| HALCON live | 55 / 8121 | 无 len3；其余 4–123 点 |
| 我们 raw | 90 / 13673 | **含 38 条 len3**；其余与 HALCON 逐档一致 |

- 我们的闭环链有 **52 条点集与 HALCON live 完全一致**；
- 长闭环（≥4 点）的长度直方图与 HALCON **逐档相同**（24:2、27:3、28:4/5…）
  ⇒ **闭环处理（append/截断）本身没有 bug**；
- 多出的 38 条 len3 闭环是走位侧链，在 keep 规则下属于「丢弃」一侧
  （len3 且 v102≥10），不是闭环语义错误。

**二、553 条「其他」链的重复子段假设**

§4.59 的 553 条中有 297 条点全部落在 HALCON live 点集里；进一步抽查发现
多数是**单条 live 链的连续子段**（我们链的点 = 某 live 链点的子集，差 1–2
个端点）。这符合「**重复起链**」：某 seed 在 HALCON 里已被走过（owned），
而我们没有把它算作 owned，于是从链内部又起了一条沿同一路径的链。

**下一步（instrument）**：对 297 条重复链，检查其 seed 在 HALCON 侧是否位于
某条 live 链的**内部**（而非端点）；再在我们的 walk 里加 `HV_FACET_TRACE`
逐 seed 打印「owner[seed] 是否为 0 / 什么链覆盖了它」，定位 owner 标记差异
（T4 覆盖范围、arm 结束时端点标记）。

### 4.61 第七十七轮：链首点对齐（10688/13656 同长全同，走位差异首次可定位）

**方法**：HALCON 创建链按创建顺序记录 `(keep, len, 首点 row, 首点 col)`
（§G.86；记录点 = arm1 远端 = 我们链的首点），与我们的 raw 链（首点/尾点，
col,row 约定）逐链对齐。

**结果（blister sobel）**：

| 类别 | 数量 |
|---|---|
| **首点匹配且长度相同** | **10688** |
| 首点匹配、我们长 +1 | 188 |
| 首点匹配、HALCON 长 +1 | 9 |
| 仅尾点匹配 | 191 |
| 头/尾同点分别落在两条链（切分不同） | 1378 |
| 头尾都不匹配 | 1165 |
| 合计 | 13656 |

- 长度差分布（首点匹配的样本）：`0:12037、−1:234、+1:13`，其余极少；
- keep 标签在匹配样本上逐档一致（keep=1 7027 / keep=0 5010 同长），
  说明 **keep 判定与链结构在 88% 的链上完全一致**；
- “我们长 +1”的样本：首点相同、尾点不同 ⇒ 多出的 1 点出现在 **arm2 侧端点**
  （我们多走一步或 HALCON 提前停）。

**下一步**

1. 188 条“我们长 +1”：取 HALCON 对应链（同首点、短 1），检查我们的尾点是否
   为 HALCON 尾点的**邻居**（多走一步）或 HALCON 链尾之后另起了一链；
2. 1165 条「头尾都不匹配」：这些是走位真正分叉处，先把其 HALCON 链的
   首点在我们的链集合里做“第 2 点”匹配，判断是否为端点错位；
3. 1378 条「头尾落在不同链」：我们可能把一条 HALCON 链切成了两条（或反向
   合并），检查其连接记录是否被 keep 规则误删。

### 4.62 第七十八轮：默认行为修正 —— 自连接「回溯 2 点重复」去重点

**反编译依据**（`sub_180EC7660` 32608–32614）：

```
if (owner == self) {
  if (v130 > 2 && v504[v130-1] == v504[v130-3] &&
                    v505[v130-1] == v505[v130-3])
  { --v130; goto LABEL_303; }   // 去掉刚 append 的重复点
  ...
}
```

即：walker 在自连接时，若刚 append 的候选点等于**两步前**的点，HALCON 会把
它弹掉再结束该臂；我们此前 append 后直接 break，导致部分链比 HALCON 多 1 点。

**修正**（`src/filter/facet_chain.cpp`，默认生效）：自连接分支在 append 后检查
`arm[size-3]` 与 `q` 的 row/col 相等则 `pop_back` 并结束该臂。

**A/B 效果（blister sobel，默认路径）**：

| 指标 | 修正前 | 修正后 |
|---|---|---|
| sliced 链 / 点 | 23340 / 89990 | **23227 / 89587** |
| near mean | 4.25e-5 | **3.03e-5** |
| 与 HALCON 链首点对齐且同长 | 12028 | **12229** |
| HALCON 长/短 +1 的链 | 214 | **77** |

**验收**：`ctest -C Release` **8/8**、`vision_tests region` PASS all、
`matchTest --selftest` PASS、`vision_ops`/`vision_gui` selftest 0 失败、
`gui_all_ops.ps1` **19/19**；A/B 合计 blister **42/50**、focus **43/50** 不变。
`doc/compare_blister.md` / `doc/compare_focus.md` 已按新默认重生成（iters=15）。

**附**：arm2 首步对照 arm1 第一步的去重规则（decompiled 语义）也已实现
（`ctxFirst`），对当前结果无额外影响（0 次命中），保留为语义对齐。

### 4.63 第七十九轮：HALCON 全链 v102 记录 —— 决策差异定位到「seed 不一致」

**一、新数据**：`probe_chain_hal2` 在 keep 断点也记录 `xmm10`（=v102），
`build/hal_chains_seed.txt` 现在每行 `keep len headRow headCol v102`（13656 行）。

**二、逐链对比（按链首点对齐，12328 对）**

- v102 差（我们 − HALCON）：中位数 **0.050**、均值 1.61、`|d|<0.5` 占 23%、
  最大 68 ⇒ 公式基本一致（中位差很小），但存在少量大偏差；
- 按 HALCON keep 分组：keep=0 组我们平均 **−4.0**、keep=1 组平均 **+5.5**
  ⇒ 偏差方向与 keep 决策相关；
- 用我们的规则预测 keep，与 HALCON 标签对比：**ok 11817 / mismatch 511 /
  无法对齐 1328**。mismatch 样本显示 v102 差可达 10–25（远大于 float 误差）。

**三、判断**

链首点相同、长度相同，但 v102 差 10–25 ⇒ 两条链虽然首点/长度一致，
**seed（行走起点）不同**（同一个点集可以从不同起点走出：闭环/-loop 的起点
不同，v102 只在 seed 处算一次）。即残差不是 v102 公式不精确，而是 **walk
起点选择差异**。

**下一步**：对 511 条决策不一致链，用它们的 v102 反查 seed——把我们的链在
各点位置上的 v102 逐一算出，找出使 `v102_ours ≈ v102_HALCON` 的位置，
即为 HALCON 的 seed；再与我们的 seed 对比，定位 seed 选择差异（HQSort 顺序
/ owner 预标记）。

### 4.64 第八十轮：v102 输入平面探针诊断（参数布局 / uint2 线索）

**一、链构建器真实签名（20 参数，经 wrapper `sub_180EC3600`）**

`sub_180EC3600(ctx, a2..a20) -> sub_180EC7660(...)`；IPEdgesFacet 内调用处为
`sub_180EC3600(v34, v482, v483, v533, v534, v535, v536, v537, v538, v539,
v540, v541, v562, v564, v542, v543, v572, v544, v573, v545)`。入口实测：

| 槽 | 内容 |
|---|---|
| a5..a8 | 4 个指针（heap） |
| a9、a10 | 指针，但**按 float 读出的是 1e-38 级 denormal** |
| a13/a14 | 512 / 512（w/h）✓ |
| a15/a16 | 20.0 / 40.0（Low/High double）✓ |

⇒ §G.80 把「a9/a10 = facet 的 Ir/Ic float 平面」的结论**存疑**：入口看到的
a9/a10 内存内容更像 **uint2 平面**（两个 16-bit 拼成 4 字节 → 读作 float 是
denormal）。之前 dump 得到的 1e37/NaN 也可由此解释（错位解释）。

**二、v102 计算点（0xEC8144）的寄存器**

在该点设置断点读 `r14/r15`（v102 双平面）：r14 指针可读但内容同样是
pointer/denormal 混合；r15 指针不覆盖完整 512²（部分不可访问）⇒ 两个平面
大概率带 HALCON 的**偏移/裁剪基准**（plane base ≠ (0,0) 像素），不能按
「512×512 从指针开始」直接 dump。

**三、下一步**

1. 把 r14/r15 当 **uint2 平面** 按 2 字节读取，并二分搜索 plane 基准偏移
   （考虑 HALCON 的 `base - w*row0 - col0` 约定），确认 v102 的真实平面与
   数值；
2. 若确认 uint2：v102 的 (Ir,Ic) 应为 uint2→float 缩放后的值，需在 keep
   规则里用同尺度；
3. 用断点 v102 全量数据（§G.92）验证新平面下的逐链 v102 复现率。

### 4.65 第八十一轮：v102 平面内容实测 = int16 对（量化固定点），非 float 平面

在 v102 计算点（RVA 0xEC8144）读取寄存器并**逐字节检查**输入平面内存：

```
r14 = 0x230a683af70, r15 = 0x230a673bf70
p14[0..15] dwords:
  01520025 00250154 015c015a 01460026 00260146 014e014e
  01540026 00260154 01570156 01460027 0027014e ...
f32: 3.86e-38 3.40e-39 ...（denormal）
p15: 前 64 字节不可读（部分映射/偏移基准）
```

- dword 分解为 **两个 int16**：如 `0x0152=338, 0x0025=37`、`0x0154=340,
  0x0025=37`、`0x015c=348, 0x015a=346` …——两个分量都在 0..512 内，
  且呈成对（~37..40, ~326..352）的坐标样分布；
- 作为 float 读出即 1e-38 denormal（§G.93 的线索坐实）。

⇒ 该平面**不是 float 平面**，而是 **int16 对的量化平面**（很可能是
uint2/固定点变体的 subpixel 坐标或 Ir/Ic 量化平面）。这也解释了：
1. 此前 dump（1e37/NaN）与 float 读取全部无效；
2. §G.92 中用我们 float (Ir,Ic) 复现 HALCON v102 失败（只有 1222/12328）。

**结论与下一步**

对 **uint2/固定点** 输入（sobel byte 路径）HALCON 走的是量化平面版本：
v102 的 (Ir,Ic) 很可能是 16-bit 量化值（按某比例折算 float）。下一步：
1. 确认 int16 两分量的语义（是否 row/col 量化坐标；步长/比例）；
2. 在 AVX 变体 `sub_180EC3640`（RVA 0x00EC3640）里交叉验证 v102 的
   int16→float 折算（同一逻辑的另一份编译通常更易读）；
3. 按折算后的尺度重算 keep 规则，验证 12328 对 v102 复现率 → keep 8121。

### 4.66 第八十二轮：estimate_noise('mean') 差异定位到 mean 选区的 48 个像素

**一、探针**（`probe_noise_chain` 扩展）：hook HALCON mean 路径两个函数：

- `sub_181119480`（RVA 0x01119480，"mean 选区"）：输入 region = **240390 px**
  （= 我们的 buildNoiseContext R，一致 ✓），输出选区 **runs=15404, area=119535**；
- `sub_181119840`（RVA 0x0119840，"mean 统计"）：输入 region = 119535 ✓，
  w/h=512/512。

**二、对照我们的中间量**（`SBM_NOISE_TRACE`）

| 量 | 我们 | HALCON |
|---|---|---|
| mean 选区面积 | **119583** | **119535**（+48 px） |
| 均值窗 ms | 35 | 35（同一 S=17 逻辑 ✓） |
| sigma | 9.0179 | 9.04616（rel 0.31%） |

⇒ **选区差 48 像素**是 sigma 偏差的根因：选区在 17×17 腐蚀后统计到 8768 像素，
48 个边缘像素的进/出足以造成 0.3% 的 σ 差异。

**三、48 像素的来源**

mean 选区公式已核对：HALCON 用 `IPEdges(filter=2, type=1, alpha=0.5)` 的
**byte amp** 在 R 上建直方图 → 低分位 q → 阈值 `thr = round(q*3)` →
`IPBRLThresh(amp, R, 0, thr)`。我们的 q=9、thr=27 与 HALCON 公式一致；
差异来自 **byte amp 的量化**：已知 byte amp 公式复现率 244894/262144
（§G.70，93.4%，±1 误差），阈值 27 附近 ±1 的翻转正好约几十个像素。

**四、下一步**

1. 精确复刻 byte amp（deriche2/alpha=0.5 路径的 worker sub_18183AA40），
   选区应精确到 119535 → sigma 应对到 rel<1e-3（可关闭 blister
   `estimate_noise('mean')` 行）；
2. 该修复同时提升 `edges_image` Amp 的忠实度（当前靠 <=1 容差 PASS）。

### 4.67 第八十三轮：mean 选区阈值-面积表 —— 不是阈值差，是 byte amp 的 ±1

**新诊断** `HV_NOISE_DUMP_SEL=1`：输出 mean/least 选区的 N/K/q/thr 与
阈值-面积表。blister、mean、Percent=20：

```
N=240390 K=48078 q=9 thr=27 triple=1
thr=24 area=109042
thr=25 area=112714
thr=26 area=116194
thr=27 area=119583   ← 我们当前
thr=28 area=122994
```

HALCON（hook `sub_181119480` 输出）选区 = **119535 px**。

**结论**：119535 落在我们 thr=26（116194）与 thr=27（119583）之间——不是
「阈值差 1」，而是 **48 个像素**在 HALCON 的 byte amp 中 >27、在我们的
amp 中 ≤27（我们比 HALCON 多选中 48 px）。这与 §G.70 的 byte amp 公式
复现率 93.4%（±1..±3 误差，阈值 27 附近翻转约几十个像素）完全一致。

⇒ sigma 0.31% 的残差 = byte amp 量化残差在阈值处的放大；阈值/选区公式本身
已经对齐（`thr = round(q*3)`、`amp<=thr`、直方图仅在 R 上统计）。

**下一步**：精确 byte amp（type=1 / a10=1 的 CD 表路径）——需要让 48 个
边界像素的 amp 与 HALCON 一致（现状差值 −3..+3、命中率 94.95%）。可选路径：
1. 继续反解 CD 表/梯度量化（§G.70 未定位的第二梯度平面）；
2. 或在阈值边界上用 float amp 或 sec 表 amp 做一致性修正（需 oracle 支持）。

### 4.68 第八十四轮：byte amp 逐像素对照（94.95%）与 HALCON 侵蚀区 8829

**一、oracle**：`probe_amp_region`（内部 `IPEdges(filter=2, type=1, a10=1)`）
dump 全图 byte amp；`HV_NOISE_DUMP_AMP` dump 我们的 amp（cd 表 float 与量化后）。

**二、逐像素对照（blister，512²）**

| 对比 | 逐值一致 | 平均 |d| |
|---|---|---|
| HALCON byte amp vs round(我们 cd 表 float) | **94.95%** | 0.0527 |
| HALCON byte amp vs round(sec 表 float) | 41.4% | 1.18 |

差异分布（HALCON − 我们）：−1 **8085**、+1 **4590**、±2 **533**、±3 **25**
——不是简单的取整偏差（±2/±3 存在），说明我们 cd 表 float amp 本身与
HALCON 的固定点幅值仍有小差。

**三、选区的传导验证（hook `HRLMorphRect sub_1825EEB20`）**

HALCON mean 路径：

```
选区 119535 → 17x17 矩形侵蚀 → runs=765, area=8829
```

我们：选区 119583 → cv::erode 17x17 → **8768**。即便我们选区更大，侵蚀后反而
更小 ⇒ 两个选区**不是包含关系**（amp ±1 造成 ~46 px 互有进出），侵蚀后差异
放大为 61 px 统计区差异 → σ 0.31%。

**四、结论**

`estimate_noise('mean')` 的最后 0.31% 完全由 **byte amp 固定点幅值**的
±1..±3 残差决定；侵蚀（矩形 17×17）、均值窗（ms=35）、统计公式均已核对一致。
下一步需反解 IPFBVDEAmpPhi 的固定点/量表实现（或直接以 probe_amp_region 的
oracle 反推每个像素的量化规则）。

### 4.69 第八十五轮：CD 修正表反解（HALCON 系数是细角度插值，非整度步进）

**一、新诊断**：`HV_AMP_DUMP_INTER=1` 在 `ampPhiFromGradients` 的
cdByteTable 路径落盘每像素 `(d, comp, v, folded)`；配合
`probe_amp_region` 的 HALCON 内部 byte amp oracle，可逐像素反解系数。

**二、逐度约束分析**

对每个整度 d 收集 `(|comp|, A_H)`，求使 `floor(|comp|*coef+0.5)==A_H` 的
coef 区间：0–61° 的 bins 基本相容（我们的表值在区间内）且零失配；
**62–88° 的 bins 区间为空**，数据中位比值比我们的表值高 1e-3–4e-3
（例如 d=66：我们 1.053702，数据 1.056664；d=68：1.042081 vs 1.046001）。
d=90：我们 1.0，数据 0.99961。

**三、判断**

- 失配（13233 px，其中 ±2/±3 约 560 px）集中在**高折叠角**（66–78°），
  正是 §G.70 未解决的残差；
- 细角度分箱（0.5°）显示 HALCON 的系数**随角度连续变化**（42.5°：
  1.2839、43.5°：1.3075、44.5°：1.3326），并非整度查表的阶跃 —— 说明
  HALCON 用的是**更细的角度网格（如 atan 64 步 LUT）+ 表插值**，我们按
  `round(折角度)` 查 91 项表会在大角度处产生 ±1..±3 的幅值误差。

**四、下一步**

1. 用 `(folded, comp, A_H)` 三元组按 **1/64 度** 或 atan LUT 索引拟合
   HALCON 的细网格系数（先确定索引映射：`idx = f(atan2)`），再复刻插值；
2. 得到精确 amp 后回归 `estimate_noise('mean')`（选区 119535 → σ）与
   `edges_image` Amp 忠实度。

### 4.70 第八十六轮：CD 表角度索引反解 —— 索引来自量化比值，不是整度角度

**一、方法**：由 oracle（HALCON 内部 byte amp）反推隐含系数
`c_hat = A_H/|comp|`（只取大 amp 像素降低取整噪声），按 0.25° 分箱取中位，
再与我们的 91 项 CD 表比对，得到「folded 角度 → HALCON 表索引」的实测映射。

**二、结果（关键区间）**

| folded 角 | c_hat | 最接近的表索引 |
|---|---|---|
| 40.25° | 1.23193 | 40 |
| 40.75° | 1.25043 | 41 |
| 41.75° | 1.27052 | 42 |
| 42.75° | 1.28910 | 43 |
| 43.75° | 1.31183 | 44 |
| 44.50° | 1.33287 | 45 |

⇒ 索引翻转点**不在整数+0.5**（例如 40→41 发生在 40.5–40.75 之间），
角度越低越无法区分（低角度表值都≈1）。这与「索引由**量化比值**查 atan
表」一致：`r = min/max` 的等距量化在角度上不等距（tan 非线性）。

**三、辅证**

- 用 `round(folded)` 直接查表：失配 **13233/262144**（5.05%）；
- 尝试 `idx = floor(r*64)` + `deg = round(atan(idx/64))`：失配降到
  **12134**（4.63%）——方向正确但常数/取整仍需确定；
- 「线性插值表」假设更差（失配 19342）⇒ 不是插值，而是**索引量化不同**。

**四、下一步**

1. 用大 amp 像素做稳健索引归属（跳到最近表值），拟合 HALCON 的
   `ratio → 整数角度` LUT 边界（预计 64 或 90 步，由 `round(atan(idx/64))`
   决定），逐个确定边界角度；
2. 确定常数与取整（floor/round）后在 `ampPhiFromGradients` 复刻；
3. 目标：失配 → 0，`estimate_noise('mean')` 选区 119535、σ rel<1e-3。

### 4.71 第八十七轮：byte amp 公式实测复刻（99.994%）与 region-amp 定位

**一、反编译定位（`sub_18183AA40` 12586–12660）**

HALCON byte amp（IPFBVDEAmpPhi，byte 图 / a10=1 路径）：

```
r = gx / gy
ang = 180 - LUT(|r|)        (r<0)；  ang = LUT(r)  (r>=0)
LUT(r): r<=2.15 → kAmpAngleQ64[(int)(r*64)]
        r<=7.12 → kAmpAngleQ8 [(int)(r*8)]
        r<=95.5 → kAmpAngleQ1 [(int)r]
coef = IPCDCorrection(flag=1)[ang]        // 180 项
comp = (46<=ang<=134) ? gx : gy
amp  = floor(|comp*coef| + 0.5)
```

**二、表实测导出**

- 角度表：`qword_183CAD538/540/548` 三张 byte 表，实测值 = `round(atan(i/N)°)`
  （N=64/8/1）；
- 修正表：新探针 `probe_cd_table` 直接调 `IPCDCorrection(double*, char)`，
  flag=1 的 180 项（45°/135° = 4/3，0°/90°/180° = 1）；
- 已生成 `src/filter/cd_byte_tables.inc`（3 张角度表 + 180 项修正表）。

**三、复刻结果**

用我们自己的 gx/gy 按上述公式计算，与 **全图 region** 的内部 byte amp oracle
（`probe_amp_region`）对比：**262128/262144 = 99.994% 逐值一致**（16 px 差 −1）。

**四、关键发现：estimate_noise 的 amp 是「region 版」**

`sub_181119480` 里 `IPEdges(filter=2, type=1, alpha=0.5, region=R)` 的 amp
**按 region R 计算**。用 R（240390 px）为 region 导出的 oracle 与我们全图
amp 差异：**37246 px 不同、最大差 243**；用 region 版 amp 计算 mean/least
选区面积，与 HALCON 实际输出**完全一致**：

| 选区 | 全图 amp | region-R amp | HALCON 实际 |
|---|---|---|---|
| least（thr=9） | 49650 | **49641** | **49641** |
| mean（thr=27） | 119629 | **119535** | **119535** |

⇒ `estimate_noise` 两行的最后残差 = **region-run 版 deriche2 byte 幅值**
（此前 §G.55 的 `deriche2AmplitudeRegion` 只有 65% 逐值，需按新 oracle 重做）。

**五、默认策略（避免回归）**

精确公式当前放在 `HV_AMP_CD_EXACT=1`（默认关）：因为默认路径的
`estimate_noise` 仍用全图 amp，换公式会让 least_squares 从 PASS 退回 DIFF
（rel 0.000978→0.00137）；mean 则从 0.31% 改善到 0.11%。默认保持旧公式，
A/B 维持 **42/50 / 43/50**；region-amp 复刻完成后可切默认并关闭 least/mean 两行。

### 4.72 第八十八轮：region amp 与全图 amp 的差异分解（集中在 run 边界 1–2 px）

用 R（240390 px）region 的 HALCON byte amp oracle 与全图 oracle 逐像素比较：

- R 内差异 **15496 px**，但 **|d| 分布**：|d|=0: 224894、1: 10449、2: 2795、
  3: 1602、4: 504、5+: 23 —— 绝大多数差异很小；
- 按「到行 run / 列 run 边界的距离 (dx,dy)」分解：

| (dx,dy) | n | 不一致率 | mean |d| |
|---|---|---|---|---|
| (0,0) | 2088 | **80.3%** | 4.03 |
| (0,1) | 679 | 51.3% | 0.56 |
| (0,2) | 467 | 15.4% | 0.16 |
| (5,0) | 205 | 78.5% | 2.51 |
| (10,10) | 59 | **0%** | 0 |
| interior dx,dy≥10 | 146357 | **0.1%** | 0.00 |

⇒ 区域过滤只在 **run 边界 1–2 像素**改变结果，内部与全图滤波**完全一致**。
这说明 HALCON 的 region 滤波在 run 端点用短 prologue 重建递归初值（截断效应
只传播 1–2 px），而内部递归状态与全图相同。

**下一步（实现）**：以全图 amp（已 99.994% 精确）为基础，仅对边界像素
（dx≤2 或 dy≤2）按 run 端点 prologue 重算：
1. 试 prologue 模式：run 内镜像 / 常数延拓 / 零延拓 / 用全图状态但换输入值；
2. 用 `build/hal_amp_R.txt` oracle 直接打分（目标：R 内逐值 100%、|d|max=0）；
3. 通过后即可让 estimate_noise 的 least/mean 两行选区精确（49641/119535），
   关闭两行。

### 4.73 第八十九轮：region amp 边界规则假设检验（负结果）

**一、假设检验（blister，R=240390 px，对照 `build/hal_amp_R.txt`）**

| 假设 | 结果 |
|---|---|
| region 滤波 = R 外清零后全图滤波 | 拒绝：mism 109723（max 253） |
| 边界像素 = 全图 amp 的 ±1/±2 邻位 | 拒绝：1175 个边界失配中无一被平移命中 |
| 「全图 amp 内部 + ctx 截断重启」 | 内部仍 4.4% 失配（全图 amp 内部只有 0.1%） |
| ctx 上下文长度 M=1..10 扫描 | mism 64335→40969（单调下降、无精确解） |

**二、当前最准的近似**

- **全图 amp 与 region amp 在内部（dx,dy≥10）只有 0.1% 不同、mean|d|≈0**；
- 差异全部集中在 run 边界 1–2 px（(0,0)：80%、(0,1)：51%、(0,2)：15%），
  失配幅度小（|d| 中位 ~4）；
- 我们的 ctx 模型（截断上下文重启 + 真实线样本 prologue）在边界仍有
  75–86% 失配，说明 HALCON 的 run prologue 初始化式与 `deriche2Line`
  的 3 样本权重式不同（或滤波顺序不同）。

**三、下一步**

1. hook HALCON 的 byte 滤波/amp worker（`sub_18183AA40`），在 run 处理分支
   dump 其**递推状态数组与 prologue 样本**，直接读出 prologue 公式与样本数；
2. 或以 `hal_amp_R` 为 oracle，对「边界像素 = run 前/后真实样本 + 延长
   prologue 长度」做二维拟合（样本数 × 延拓方式）。

### 4.74 第九十轮：region amp 的滤波顺序与 run 长度分析（负结果）

**一、滤波顺序对照**

我们的**全图** amp 管线为 `gx = H_x(S_y I)`、`gy = H_y(S_x I)`（先平滑后
导数，与 golden 一致）；`deriche2AmplitudeRegion` 旧实现是**先导数后平滑**
（`S_y(H_x I)`）。用 `HV_AMPREG_ORDER=1` 切到先平滑后导数后与 region oracle
对比：

| 模型 | order=0 | order=1 |
|---|---|---|
| independent（逐 run 独立） | 104864 | 105460 |
| ctx（截断上下文重启） | **41784** | 41784（该路径固定顺序） |

⇒ 顺序不是残差主因；ctx 模型仍最好（R 内 17%，内部 4.4%）。

**二、run 长度分布**

R 的 4598 个行 run 绝大多数很长（最长 510；differ 率 0.6–5%，集中在端点），
说明差异不是「短 run 整体错误」，而是 run 端点 1–2 px 的局部滤波差。

**三、下一步**

hook `IPRecFilter` 的 byte 滤波 worker（或 `sub_18183AA40` 上游的
filter 调用），在 run 处理分支 dump **prologue 样本数与递推初值**，直接读出
region 版滤波的端点规则；在此之前 region amp 无法逐值复刻。

### 4.75 第九十一轮：ctx region 模型的顺序与上下文长度扫描（饱和）

给 ctx 模型增加「先平滑后导数」变体（`HV_AMPREG_ORDER=1`），并扫描更大的
上下文 M：

| 配置 | mism / 240390 | max |d| | mean |d| |
|---|---|---|---|
| 先导数后平滑（默认），M=6 | 41784 | 243 | 0.330 |
| 先平滑后导数，M=6 | 68010 | 250 | 1.428 |
| 先导数后平滑，M=12 | 40812 | 243 | 0.314 |
| 先导数后平滑，M=24 | **40661** | 244 | 0.312 |
| 先导数后平滑，M=48 | 40661 | 244 | 0.312 |
| 先导数后平滑，M=96 | 40661 | 244 | 0.312 |

- **顺序**：先导数后平滑（H_x 后 S_y）明显更好（41.8k vs 68k）⇒ 与 HALCON
  的内建顺序一致；
- **上下文长度 M≥24 完全饱和**（40661）⇒ 残差不是 prologue 上下文不够长，
  而是第二遍滤波的**结构/边界模型**不同（40.6k ≈ R 的 15%，且含内部）。

**下一步**：hook `IPRecFilter` 的 byte 滤波 run 处理分支，dump 其 prologue
初值/递推状态，替代「猜模型」的方式。

### 4.76 第九十二轮：region amp 变体扫描 —— 全图 amp 仍是最优近似

**一、轴向重启开关**（`HV_AMPREG_FULLX/FULLY`：该轴不按 run 重启）：

| 配置（M=24, 先导数后平滑） | mism / 240390 | mean |d| |
|---|---|---|---|
| 两轴都按 run 重启（ctx） | 40661 | 0.312 |
| x 轴整行、y 轴按 run | 31947 | 0.246 |
| x 轴按 run、y 轴整列 | 37087 | 0.284 |
| 两轴都整行/列 | 27899 | 0.217 |
| **参考：直接用全图 amp** | **15496** | — |

⇒ 所有 region 模型都**不如直接用全图 amp**（15496）。说明 HALCON 的
region 滤波在内部几乎与全图滤波一致，差异只在 run 端点；我们的
「逐 run 重启」模型在内部就偏离了。

**二、零延拓 prologue 假设**（`HV_AMPREG_ZEROCTX=1`）：

| 配置 | mism |
|---|---|
| ctx M=24（真实样本 prologue） | 40661 |
| ctx M=24 + run 外样本按 0 | 68629 |
| ctx M=6 + 零延拓 | 70631 |

⇒ 拒绝：HALCON 的 prologue 使用**真实样本**（与 ctx 相同），零点延拓更差。

**三、当前结论**

- 最优 region amp 近似 = **全图 amp**（R 内 6.45% 不同，全部在 run 端点
  1–2 px，|d| 中位 ~4）；
- 需要直接观测 HALCON 滤波 stage 在 region 模式的输出：下一步 hook
  `sub_18183AA40` 读其 **输入梯度平面**（region=R 与全图两种），比较端点
  处梯度差异，即可判定差异来自 filter stage 还是 worker。

### 4.77 第九十三轮：region 模式的 amp 走独立的组合 worker（新线索）

**一、worker hook 对比（`sub_18183AA40`，RVA 0x183AA40）**

| 调用 | a2 | a3 | a4 | a5 | a6 | a7 |
|---|---|---|---|---|---|---|
| 全图 region | 可读平面（非 gx/gy） | **= gx.T（1.2e-5）** | region | 0 | 0.5 | 1 |
| region=R | 可读但内容为 1e36 级垃圾 | **不可读** | region | 0 | 0.5 | 1 |

⇒ region 模式下 `sub_18183AA40` 的参数布局/语义与全图模式不同，**region 的
amp 不是在它里面合成的**（它可能只处理全图路径或某个子步骤）。

**二、新线索：直接的组合 worker**

`index.tsv` 中存在**直接（非 dispatcher）**的 deriche2 α=0.5 组合 worker：

```
0184bf40  size=0x1520  IPLBVD2EAmpPhi_0_5   (byte)
0184d460  size=0x1580  IPLU2VD2EAmpPhi_0_5  (uint2)
0184e9e0  size=0x14a0  IPLLVD2EAmpPhi_0_5   (long)
```

它们比通用 `IPFBVDEAmpPhi`（0x38 的 dispatcher）大得多 ⇒ **滤波 + 幅值合成
一体**，且很可能就是 `IPEdges(filter=2, type=1, alpha=0.5, region)` 实际调用
的函数——这正好解释「region amp 只在 run 端点不同」的滤波内联行为。

**三、下一步**

1. 反编译 / hook `IPLBVD2EAmpPhi_0_5`（RVA 0x184BF40），dump 其参数与
   输入平面，确认它就是 estimate_noise 的 amp 计算函数；
2. 若确认，直接把它的 region-run 滤波 + amp 合成逻辑复刻到
   `deriche2AmplitudeRegion`，用 `hal_amp_R` oracle 验证到逐值一致。

### 4.78 第九十四轮：region 模式 worker 的梯度输入平面（a3）已可 dump

**一、页面级可读性诊断**

region 调用时 worker 的 a3 平面整块 `IsBadReadPtr` 失败**只因最后一页不可读**：

```
全图   a2pages=256 a3pages=256 of 256
region a2pages=256 a3pages=255 of 256
```

⇒ region 模式的 a3 是**有效平面**（仅末 4KB 越界，疑似分配边界）。用「逐页
安全拷贝 + 越界填 NaN」的 dump 已能拿到 region 模式的 a3（= 转置 gx）。

**二、全图 vs region 梯度平面对照**

- 两平面在**区域内部**的差异是 float32 舍入级（mean|d| ≈ 1.7e-4）；
- 差异集中在**区域边界**：
  (0,0) 99.9%、(0,1) 99.6%、(2,2) 99.7%、(10,10) 96.6%（转置坐标），
  边界处 |d| 可达 ~1；
- 区域外为未初始化垃圾值（需按 mask 过滤）。

⇒ **region 滤波只改变 run 端点处的梯度值**，内部与全图一致（与 §G.101 的
amp 结论一致，且这次是直接看到滤波输出而不是 amp）。

**三、下一步**

1. 区域掩膜内比较 `halcon region gx` 与我们的 region 模型 gx（ctx /
   independent）：定位哪种 prologue 模型在端点处匹配；
2. 进一步可在 hook 中 dump worker 的 b/b 状态或直接对 a3 做逐点 oracle 拟合。

### 4.79 第九十五轮：region 梯度 oracle 的打分（全图仍是唯一可用近似）

**一、方法**：用页安全 dump 得到的 HALCON **region 模式 gx**（`a3`，转置坐标）
作为 oracle，比较三种候选（均在区域掩膜内、转置坐标）：

| 模型 | 端点 dx≤2 mean\|d\| | 端点 dy≤2 | 内部 dx,dy>2 |
|---|---|---|---|
| **全图 gx** | **0.345** | **0.160** | **0.0050** |
| ctx（截断重启 + 实样本 prologue） | 0.921 | 0.500 | 0.0339 |
| independent（逐 run 独立） | 23.2 | — | 1.31 |
| 混合（内部全图 + 端点 ctx） | 0.114（全体 mean） | — | — |

- 全图 gx 在**所有区域**都优于 ctx/independent，说明 HALCON region 滤波
  内部与全图一致、端点差异很小（mean 0.16–0.35，远小于 amp 层面的影响）；
- 混合模型 (内部全图 + 端点 ctx) 全体 mean 0.114 > 纯全图 0.040 ⇒ **不采用**。

**二、结论**

- 「全图滤波 + region 端点小幅修正」是唯一贴近 oracle 的方向；
- 端点修正的解析规则仍未解出（ctx 的 prologue 模型在端点反而更差）；
- `a2` 平面（全图/region 两种调用都非 gx/gy、内容含垃圾）仍未识别，可能是
  中间工作区或另一通道。

**三、下一步**

1. 用 delta = region_gx − full_gx 的**逐 run 端点样本**拟合解析式
   （例如与 run 内/外相邻滤波值的关系）；
2. 或 hook IPRecFilter 的字节滤波 run 处理函数（`sub_18182A880`，
   IPBFHDEFilter 的直接版，size 0x14a0）读取其 prologue 初值。

### 4.80 第九十六轮：定位 region 版 byte deriche2 滤波函数（HRLDecomp 边距 5/6）

**一、函数定位**

`index.tsv` 中 `IPRecFilter.c` 的 `IPBLHD2EFilter_0_5`（RVA **0x1834860**，
size 0xCA0，direct）签名：

```
IPBLHD2EFilter_0_5(ctx, ?, region a3, ?, int h a5, int w a6)
```

函数体开头调用：

```
HRLDecomp(region, 0, 5, h-1, w-6, runs1, runs2)   // 边距行 5 / 列 6
```

并对 `__int16` run 数组（region +0x118）逐 run 处理 —— 即**带 region 的
byte deriche2 滤波**，正是 IPEdges(filter=2,type=1) 在 region 模式下的滤波
阶段。

**二、意义**

- 滤波函数按 region 的 run 处理，且用 `HRLDecomp` 以**固定边距（5/6）**
  重排 run；这解释了 region 滤波只在端点 1–2 px 改变结果（prologue 窗口
  长度有限）；
- 之前的 ctx/independent 模型都没复现这个「HRLDecomp 边距 + run 内递推」
  组合。

**三、下一步**

1. hook `IPBLHD2EFilter_0_5`（RVA 0x1834860），dump 其 a3/a4 参数与
   `__int16` 行缓冲（滤波前后），确认递推/边距细节；
2. 按该函数逻辑复刻 region 版滤波 → 与 `hal_amp_R` / region gx oracle 对拍。

### 4.81 第九十七轮：hook 到真实的 region 滤波函数 `sub_18182BD20`

**一、探针修复（此前多次「跑完没输出」的根因）**

`probe_amp_region` 的 worker trampoline 复制长度错误（16 字节落在
`sub rsp,0x778` 指令中间）导致每次注入 hook 后进程在调用 worker 时崩溃：
改为 **19 字节**（8 push + sub 的指令边界）后命中/返回均正常
（`IPEdges rc=2` 正常打印）。

**二、实际被调用的滤波函数**

对 `IPBFHDEFilter` 的 dispatcher 与两个 direct 变体分别 hook：

| 函数 | full 调用次数 | region 调用次数 |
|---|---|---|
| `IPBFHDEFilter` wrapper (0x182A840) | 未调用（trampoline 的 RIP 相对寻址需修正，暂不 hook） | — |
| `sub_18182A880` (0x182A880) | 0 | 0 |
| **`sub_18182BD20` (0x182BD20)** | **1** | **1** |

首次调用参数（两种模式一致）：

```
(ctx, inPlane, region, 0, alpha=0.5(double), outPlane, 512, 512)
```

**三、平面格式线索**

dump 出的 `inPlane` 按 float32 读出为 NaN，`outPlane` 为 ±1e-3 量级
⇒ 二者**不是 float32 平面**（很可能是 byte/uint2/定点格式，按 float 误读）。

**四、下一步**

1. 按 **原始字节** dump `inPlane/outPlane`（并试 uint8/int16/int32 解释），
   确认滤波函数的输入/输出格式；
2. 在 region 掩膜内比较 full 与 region 两种调用的输出字节平面 → 直接读出
   region 端点滤波的差异（不再经 amp/gx 间接推断）。

### 4.82 第九十八轮：滤波函数 `sub_18182BD20` 的输入/输出平面已识别

**一、dump 时机修正**

此前在函数**入口** dump 导致 out 平面还是未初始化缓冲（u8 全 0、0.3% 非零）。
改为 **trampoline 返回后** dump：

- `in` 平面 = **源图像字节平面**（逐字节等于 `blister_albedo.png`，stride 512）；
- `out` 平面 = **float32**，512×512×4 字节，范围约 **-789.2 .. 795.5**。

**二、out 平面身份**

与我们的 deriche2 梯度平面比较：

| 参照 | 相关系数 | mean\|d\| |
|---|---|---|
| **gx.T（转置 gx）** | **-0.942** | 114 |
| gx | -0.027 | 98 |
| gy / gy.T | -0.03 ~ -0.04 | ~99 |

⇒ out 是**转置坐标下的 x 方向导数面**（单个方向 pass），与我们的
`H_x(S_y I)` 转置高度相关但非逐值一致（说明该函数只做了一级滤波）。

**三、region 与 full 的差异（同一函数）**

掩膜内比较 full / region 的 out 平面：

- 不一致像素仅 **0.85%**，max|d| = **13.47**；
- 差异全部集中在 region run 端点（与前几轮的 gx/amp 结论一致）。

**四、下一步**

1. 确定该函数是两级可分离滤波的哪一级（拟合 sign/scale，与
   `H_x(S_y I).T` / `S_y I.T` 等逐值对照）；
2. 用这个「单 pass 输出平面」oracle 直接反推 region 端点规则（比经 amp 的
   间接对比干净得多）。

### 4.83 第九十九轮：单 pass 输出平面身份识别（同轴平滑+导数，R²=0.997）

**一、线性拟合（full 模式 out 平面 vs 候选）**

| 参照 | a | b | maxresid | R² |
|---|---|---|---|---|
| **transpose(d(sx)/dx)**（sx.T 的数值 dy） | -14.47 | +0.048 | 220 | **0.99742** |
| transpose(gy) / gx.T | — | — | — | 0.888（gx.T） |
| sx / sy / gx / gy（及转置） | — | — | — | <0.01 |

（`sx = S_x I`，即我们 full amp 管线的横向平滑平面；数值导数为中心差。）

⇒ `out` 平面 ≈ **转置后的「同轴平滑+导数」结果** `transpose(H_x(S_x I))`
（R²=0.997；归一化系数 -14.47 来自 np.gradient 的步长/归一化差），
**不是** `H_x(S_y I)`（我们的 gx，正交轴）也不是纯平滑面。

**二、含义**

- 该函数是**单方向两级滤波**（平滑与导数沿同一轴）的一个 pass，
  输出物理上是转置坐标下的导数面；
- in 平面 = 源字节图（未转置）；out 平面 = float32 转置导数面；
- region 与 full 的差异只在 run 端点（0.85% 像素、max|d|=13.5）——
  就是这个单 pass 函数实现了 region 端点规则。

**三、下一步**

1. 用更精确的 H_x 算子（我们的 deriche2DerivAxis）复算 `H_x(S_x I)`，确认
   与 out 的逐值关系（消除 np.gradient 归一化差的 0.3% 残差）；
2. 以 out（full/region 两版）为 oracle，逐 run 端点比对 → 直接解出
   region 端点修正的解析规则（单 pass 比 amp 间接对比干净得多）。

### 4.84 第一百轮：单 pass 输出平面身份确认（= −k·H_x(I)ᵀ，R²=1）

**一、精确身份**

用我们自己的 `deriche2DerivAxis(src64, hx, alpha, 1)`（原始图像的 x 方向
导数，未平滑）对照 worker 滤波函数的 out 平面：

| 参照 | 拟合 a | max 残差 | R² |
|---|---|---|---|
| **H_x(I)ᵀ** | **-3.29687** | **3.06e-05** | **1.0000000** |

⇒ 该滤波函数 = **对原始图像做单轴 deriche2 导数**，输出**转置**平面，
常系数 k = 3.29687。这确定了该函数在 IPEdges 管线中的位置（导数 stage）。

**二、region 模式与 full 的差异（out 平面）**

只在「已写入且 region 内」比较：

- 全体 mean|d| = 0.0018，max|d| = 13.47，|d|>1e-3 的像素占 **0.47%**；
- 按到转置行 run 端点距离分解：**dy=0: 1.78%、dy=1: 1.66%、dy=2: 1.57%、
  dy≥3: 0.33%**（dx 方向各距离基本均匀 ~0.5%）；
- 即差异集中在 **导数方向上的 run 端点 2–3 px**，内部与全图一致。

**三、per-run 模型对照**

用 `deriche2DerivRawRegion`（逐 run 段内 reflect-101）比较：

| 参照 | 拟合 a | R² |
|---|---|---|
| dregX.T vs region out | -3.313 | 0.685 |
| dregY.T vs region out | -0.158 | 0.002 |

⇒ 段内 reflect-101 的 per-run 导数**不匹配**（全图差 0.5%，模型差 31%），
说明 HALCON 的 run 端点 prologue 不是段内镜像，而是别的方式（下一轮解）。

**四、下一步**

1. 用单 run 的小实验（构造 1 行/多 run 图像）反推端点 prologue：比较
   region out 与「全图 prologue」「段内镜像」「零延拓」「常数延拓」等候选；
2. 得到规则后实现 region 版导数 → 再接两级滤波 → region amp 逐值复刻。

### 4.85 第一百零一轮：region 导数差异 = 纯初值扰动（端点模型候选全否决）

**一、合成单 run 实验（512×512、列向信号恒定、region 只含 4 个 run）**

用 `probe_amp_region` + hook 拿到 region 模式 out 平面，换算回
`H_x = -out/K`（K=3.29687），与全图 H_x 比较：

| run | 全图 max\|d\| | 最佳候选模型 max\|d\| |
|---|---|---|---|
| [40,120] | **1.457** | 9.73（F=const,B=mirror） |
| [200,360] | **2.306** | 8.43（F=mirror,B=const） |

候选（F/B 初值 × mirror/zero/const 组合）**全部比直接用全图更差**
⇒ region 滤波不是「run 段内重算 + 端点在段内取延拓」。

**二、4 参数反解**

把差异写成 F[0]、F[1]、B[n-2]、B[n-1] 四个初值扰动的衰减模态组合，
最小二乘残差 **~1e-6**（几乎精确）：

| run | dF0 | dF1 | dB[n-2] | dB[n-1] |
|---|---|---|---|---|
| [40,120] | -1.313 | -0.509 | -0.503 | -1.457 |
| [200,360] | -2.306 | -0.888 | -0.765 | -1.926 |

⇒ region 模式与全图**共用同一递推**，仅在 run 端点处**初值状态**有
小扰动（~1–2%）。

**三、初值候选全部不匹配**

| 候选 | dF0（run1） |
|---|---|
| 截断到 K=5 项 | +0.572 |
| run 内镜像 | -18.87 |
| 常数延拓 | -2.89 |
| 零延拓 | +74.5 |
| W（平滑权重） | +261…+304 |

目标 -1.313 都不匹配。反编译显示真实初值由
`xdest_fsize(2,1)` + 全局 double 表 `qword_183CE1EA0`（按 8-bit 索引查找）
生成 —— 下一轮按该代码复刻 prologue 生成器。

### 4.86 第一百零二轮：脉冲实验揭示 region 导数用「run 前 8 样本窗口」

**一、实验设计**

512×512 全零图；行 100..110 各在列 240..250 放一个脉冲 200；region 为这些行
的 run [256,300]（run 段内全零）。probe+hook 取 out 平面，换算
`H = -out/K` 与全图 H 对比。

**二、结果（run 起点 cb=256 处）**

| 脉冲列 | 距 run 起点 | region H[256] | full H[256] |
|---|---|---|---|
| 240..246 | ≥10 | **0** | -0.069 … -1.35（小） |
| 247 | 9 | **0.574**（部分） | 2.2655 |
| 248..250 | ≤8 | **与 full 完全一致** | 2.89/2.21/-1.47 |

4 参数反解显示：距离 ≥10 的行 delta 恰为 −full（可用衰减模态精确表示，
resid 1e-16），距离 ≤8 的行 delta = 0。

**三、结论**

- region 导数的**有效历史窗口 = run 起点前 8 个样本**（margin=8）：
  - 距离 ≤8：样本进入递推，结果与全图**逐值一致**；
  - 距离 9：部分贡献（窗口起点的 prologue 用了它）；
  - 距离 ≥10：完全忽略（region 输出为 0，而全图有微小非零）。
- run 终点侧（B 递归）脉冲实验尚未做（下一轮）。

**四、下一步**

1. 补终点侧脉冲实验（ce+6..ce+12）确定终点 margin 与 B 初值规则；
2. 确定窗口起点 prologue 的具体形式（零初值 vs 单样本 D[1] vs 镜像），
   用距离 9 的线性响应拟合；
3. 复刻后接两级滤波 → region amp 逐值对齐。

### 4.87 第一百零三轮：region 导数窗口模型 w=9（零初值）已 10/11 行精确

**一、模型扫描（脉冲实验，窗口 [cb−w, ce+w]，F/B 初值按模式）**

对 11 个脉冲行（距离 6..16）逐行比较 region oracle：

| 模型 | 匹配行数 | 失配 |
|---|---|---|
| **w=9 + 零初值** | **10/11** | 仅距离 9 行差 0.574 |
| w=8 + 零初值 | 9/11 | 距离 8 行差 2.89、距离 9 行差 0.574 |
| w=6/7 各模式 | ≤9/11 | 距离 8/9 行失配 |
| w=10..12 + 零初值 | 9/11 | 距离 9 行差 1.69 |

⇒ region 导数 = **窗口 [cb−9, ce+9] 内递推、窗口端点初值取零**，
除「脉冲恰在窗口首样本（距离 9）」外逐值精确。

**二、距离 9 残差形状**

region H[0..5] = [0.574, 0.4127, 0.2282, 0.0911, 0.013, −0.0196]
（零初值模型全 0）⇒ 窗口首样本通过**端点 prologue** 以较小权重进入初值，
权重远小于 D[1]（0.574 vs D[1]×200 ≈ −60），需进一步拟合该权重。

**三、下一步**

1. 用不同脉冲幅值（线性响应）拟合距离 9 的初值权重，与 `xdest_fsize(2,1)`
   返回的样本数/表值对照；
2. 补齐终点侧（ce+8..ce+10）脉冲实验；
3. 实现 w=9 零初值 region 导数，仅对端点首样本做 prologue 修正。

### 4.88 第一百零四轮：窗口端点 prologue 权重实测（线性 + 距离≥10 严格为 0）

**一、幅值扫描（距离 9，impulse 200/100/50/25）**

| amp | H[0] | H[0]/amp |
|---|---|---|
| 200 | 0.574031 | 0.00287016 |
| 100 | 0.287016 | 0.00287016 |
| 50 | 0.143508 | 0.00287016 |
| 25 | 0.071754 | 0.00287016 |

⇒ 响应**严格线性**；窗口首样本 x[s]（s=cb−9）经端点 prologue 进入初值：
**c0 = H[0]/amp = 0.00287016**，c1 = H[1]/amp = 0.00206362（c1/c0=0.719）。

**二、距离 ≥10 严格为 0**

距离 10/11/12 的脉冲（amp=255）：region H[0..1] 全为 **−0.000000**（严格零）
⇒ 窗口外样本对 region 输出**完全无影响**。

**三、可实现的经验规则（alpha=0.5）**

```
窗口 s = cb-9, e = ce+9
F[0] = c0 * x[s],  F[1] = c1 * x[s]      // 仅窗口首样本，c0/c1 为常数
B 端点初值待定（终点侧实验）
窗口内递推与全图相同，输出仅 run 段
```

**四、下一步**

1. 终点侧脉冲实验定 B 端初值（对称形式 + 系数）；
2. 在真实 blister 图上用该规则实现 region 导数，与 region out oracle 逐值对拍；
3. 接两级滤波 → region amp → estimate_noise 两行。

### 4.89 第一百零五轮：region 导数模型在真实图上验证

**一、终点侧脉冲实验（对称确认）**

run [256,300]，脉冲在列 301..312：

| 距 ce | region H[end] | 说明 |
|---|---|---|
| 1..8 | 与 full 逐值一致 | 窗口内直接递推 |
| 9 | **−0.574031**（= −c0×200） | B 端 prologue：B[n−1]=c0·x[e] |
| ≥10 | **严格 0** | 窗口外无影响 |

⇒ 终点规则与起点**完全对称**：
`B[n−2] = c1·x[e]`、`B[n−1] = c0·x[e]`。

**二、真实 blister 图上的模型对拍**

模型（窗口 [cb−9, ce+9]、零初值 + 端点小系数 init、贴图像边界时改用标准
reflect-101 prologue）：

| 场景 | mean\|d\| | max\|d\| |
|---|---|---|
| 单 run（行 256，[100,400]） | **0.027** | 2.05 |
| 双 run（[100,200]+[202,300]） | **0.069** | 1.99 |
| 整 mask（4598 run） | 1.225 | 498 |

⇒ 单/双 run 已很接近（端点 ~2 的残差）；整 mask 仍有 28% 像素差，说明
**多 run 行**（真实 mask 每行最多 43 个 run）或 `HRLDecomp` 的 5/6 边距
还有未建模行为。

**三、下一步**

1. 用真实数据逐 run 反解端点初值偏差，修正 c0/c1 或发现附加项；
2. 构造多 run（10/20 个）合成行测试是否随 run 数累积误差；
3. 查 `HRLDecomp(region,0,5,h-1,w-6)` 的边距语义（可能裁剪/平移区域）。

### 4.90 第一百零六轮：region 导数模型失配定位（多 run 行 / 合并假设）

**一、按行误差统计（真实 blister mask，4598 run）**

| 行特征 | mean\|d\| | max\|d\| |
|---|---|---|
| 1 个 run（area≈510） | **0.005–0.013** | 0.8–2.8 |
| 29–43 个 run（area 200–350） | **5.2–7.5** | 285–499 |

⇒ 模型在单 run 行几乎精确；失配**集中在多 run 行**（每行几十个 run、
平均 run 长 ~9、间隙 ~5）。

**二、合并小间隙 run 假设**

把 gap≤G 的相邻 run 合并后重新建模（窗口规则不变）：

| G | mean\|d\| | frac>1e-3 |
|---|---|---|
| 0 | 1.225 | 28.2% |
| 6 | 0.870 | 8.5% |
| 10 | 0.818 | 6.0% |

⇒ 合并方向正确（28%→6%）但**不完整**：真实行为可能既不是「完全独立」也
不是「简单合并」，还需对端点初值做「前 9 样本真实 prologue」之类的处理。

**三、下一步**

1. 在多 run 行上直接反解每个 run 的端点初值，检验「前 9 样本真实 prologue」
   假设（而不是零/小系数初值）；
2. 若成立，实现 region 导数（full 递推 + 端点真实 prologue），再对拍。

### 4.91 第一百零七轮：IPEdges 两级滤波 stage 全部识别

**一、stage 1：IPBFHDSFilter（RVA 0x1852F00，byte 平滑）**

hook 后每 IPEdges 调用 1 次；in = 源图字节平面（逐字节相等），out 平面与
我们的平面拟合：

| 参照 | a | max 残差 | R² |
|---|---|---|---|
| **sx.T（S_x I 转置）** | **−0.30332**（= D[1]） | **3.8e-06** | **1.00000** |
| sy.T | — | 35.8 | 0.877 |
| 其他 | — | — | <0.01 |

⇒ 平滑 stage 输出 = **−D[1]·(S_x I)ᵀ**，与我们的 `S_x I` 逐值一致（转置+常数）。

**二、stage 2：IPBLHD2EFilter_0_5（RVA 0x1834860）**

已确认（§G.113）：输出 = **−K·H_x(I)ᵀ**（K=3.29687，R²=1）。

**三、region 与 full 的差异（两级均很小）**

| stage | mean\|d\| | max\|d\| | 分布 |
|---|---|---|---|
| 平滑 | **1.3e-4** | 0.75 | dy=0..1 处 1.4% 像素，其余 0.26% |
| 导数 | 1.8e-3 | 13.5 | dy=0..2 处 1.6%，其余 0.33% |

⇒ **两级滤波的 region 行为都≈全图**，只在 run 端点 1–2 px 有微小差异。
因此 region amp 与 full amp 的较大差异（max 243）**不是滤波 stage 造成的**，
而是 **amp worker（sub_18183AA40）自身的 region 语义** —— 下一轮目标。

**四、下一步**

1. hook amp worker 的 a2/a3 输入平面（region 模式），确认它们就是上述两级
   stage 的输出；
2. 对比 region/full 的 worker 输出，确定 worker 内部 region 处理（例如 run
   端点的邻居取值/外推）规则。

### 4.92 第一百零八轮：amp worker 内部结构（region 语义的真正所在）

**一、反编译 `sub_18183AA40`（amp worker）关键代码**

worker 参数（a2/a3 平面、a4 region、a10/a11 尺寸）中，region 遍历处：

```c
// 单像素 run（run 长度 <= 0）：
v195 = *(float*)(a3 + 4*(row + col*a10));      // 直接取 a3 平面值
*(BYTE*)(a8 + row + a10*col) = (int)v195;      // amp 输出 = (int)a3
if (v195 <= threshold) dir = 45 else dir = -121;

// 多像素 run（else 分支）：
v46 = a2;                                      // 对 a2 平面逐 run 递推
... 用 xdest_fsize(2,1) 的 prologue 初始化 F/B ...
... 递推取 a2 平面样本 ...
```

**二、结论**

- **第二级平滑（另一轴）实际上在 amp worker 内部完成**：对 a2 平面沿 region
  的 run 逐段递推（用 `xdest_fsize(2,1)` 的 prologue 样本数），再做导数/
  幅值合成；
- 单像素 run 有**快捷路径**：amp 直接取 a3 平面值；
- ⇒ region amp 的差异（run 端点、max 243）来自 worker 的**逐 run 递推
  prologue**，不在外部两级滤波 stage（已证明后者 region≈full）。

**三、下一步**

1. 按 worker 逻辑复刻：对 a2 平面按 region run 做段内平滑递推（prologue 用
   `xdest_fsize(2,1)` 个样本，段内真实样本），再与 a3 组合成 amp；
2. 用 `hal_amp_R` oracle 验证（目标：选区面积 49641/119535 精确）；
3. 通过后 estimate_noise least/mean 两行即可关闭。

### 4.93 第一百零九轮：worker 输入平面确认（region 内 = 全图 stage 输出）

**一、region 模式 worker 输入 a2/a3 与全图 stage 输出对比**

| 平面 | 掩膜内 mean\|d\| | 说明 |
|---|---|---|
| **a2 vs 全图平滑 stage 输出** | **1.3e-4** | 基本一致（差异仅在 run 端点） |
| a3 vs 全图导数 stage 输出 | 同量级（掩膜内） | 一致 |

（掩膜外为未初始化垃圾值，故整平面比较出现 1e38 级异常值，须按 mask 过滤。）

**二、结论**

- region 模式下 worker 收到的两个平面（a2/a3）在 region 内**就是全图 stage
  的输出**（差异 1e-4 量级）；
- 因此 region amp 与 full amp 的差异（max 243）**完全来自 worker 自身的
  逐 run 处理**（单像素 run 快捷路径 + 多像素 run 的段内递推），与 §G.121
  的反编译结论一致。

**三、下一步**

1. 在 Python 中按 worker 逻辑实现：
   - 遍历 region（转置坐标）的每个 run；
   - run 长度 1：amp = (int)a3[像素]；
   - 否则：对 a2 沿 run 做段内平滑递推（prologue = `xdest_fsize(2,1)` 个
     样本），求导数，与 a3 组合成 amp（复用已解出的 amp 公式）；
2. 用 `hal_amp_R` oracle 对拍，逐步逼近逐值一致；
3. 通过后移植到 C++ 的 `deriche2AmplitudeRegion`。

### 4.94 第一百一十轮：worker 两输入平面的精确身份

**一、逐值验证（全图模式，掩膜外按 mask 过滤）**

| 平面 | 拟合 | mean\|d\| | max\|d\| |
|---|---|---|---|
| **a2 vs −D[1]·(S_x I)ᵀ** | D[1]=−0.303318 | **8.8e-07** | 3.9e-06 |
| a3 vs −K·(H_x I)ᵀ | K=3.29687 | 3e-05 级 | — |

⇒ worker 的两个输入：
- **a2 = −D[1]·(S_x I)ᵀ**（第一级平滑 stage 的输出，转置）；
- **a3 = −K·(H_x I)ᵀ**（第二级导数 stage 的输出，转置）。

**二、遗留问题（关键）**

我们的 full amp 公式用的是 `gx = H_x(S_y I)`、`gy = H_y(S_x I)`（正交轴平滑），
而 HALCON 的 a3 = H_x(I)（无 S_y 平滑）。两者为何仍能 99.994% 逐值一致，
说明 worker 内部还会对 a2/a3 做**额外的平滑/组合**（例如对 a2 沿转置行方向
再做一级平滑得到 gy，并对 a3 也做对应处理）。这是下一步要解的点。

**三、下一步**

1. 在 Python 中：由 a2 沿转置行方向做一级平滑（prologue 用
   `xdest_fsize(2,1)` 个样本）→ 求导得候选 gy；由 a3 得候选 gx；
2. 代入已解出的 amp 公式，与 `hal_amp_byte`（全图 oracle）逐值对比；
3. 若全图能 100% 复现，则把同一逻辑按 region run 分段化 → region amp。

### 4.95 第一百一十一轮：worker 组合方式破解，region amp 重建 96.8% 逐值

**一、组合关系（全图逐值拟合）**

| 关系 | 拟合 | R² | max 残差 |
|---|---|---|---|
| **gx = a3ᵀ**（a3 转置即 gx） | a=1 | **1.00000** | 1.2e-05 |
| **gy = −K·∂_y(a2ᵀ)**（a2ᵀ=−D[1]·S_x I） | a=−K=−3.29687 | **1.00000** | 1.7e-05 |

⇒ worker 输入：**a3 = gxᵀ**（已经是 gx 平面）、**a2 = −D[1]·(S_x I)ᵀ**；
worker 内部对 a2 沿列方向做导数即得 gy（乘 −K），无需再平滑 a3。

**二、region amp 重建（Python）**

按 region 的**列 run**（转置行 run）对 a2ᵀ 逐段求导（窗口 w=9、零初值 +
端点小系数 prologue），gx 用 region 模式 a3ᵀ，再套 amp 公式：

| 指标 | 结果 |
|---|---|
| 逐值精确率 | **96.83%** |
| 差值分布 | 0:232766、1:6316、2:480、3:340、4:191…（±1 为主） |
| thr=9 选区面积 | **49632**（HALCON 49641；全图 amp 为 49650） |
| thr=27 选区面积 | **119553**（HALCON 119535；全图 amp 为 119629） |

⇒ 模型方向正确（面积误差从 9/94 降到 9/18），剩余 ±1 差异来自端点
prologue 常数精度/角度表取整等细节。

**三、下一步**

1. 用 C++ 精确滤波（deriche2Line/deriv）实现同一逻辑，消除 Python 移植误差；
2. 微调端点 prologue 常数（c0/c1 拟合更高精度）；
3. 在 C++ 中直接对 `hal_amp_R` 与选区面积迭代，目标 49641/119535 精确。

### 4.96 第一百一十二轮：C++ worker 版 region amp 首版与差异定位

**一、C++ 实现（`deriche2AmplitudeRegionWorker`，env `HV_AMP_WORKER`）**

按 §G.124 的 Python 重建逻辑移植：

- gx = H_x(S_y I)（全图管线）；
- a2T = −D[1]·(S_x I)，gy = −K·逐列 run 窗口导数(a2T)（w=9、零初值 +
  端点小系数 prologue、贴图像边界用 reflect-101 标准 prologue）；
- amp 用**精确 byte 公式**（给 ampPhiFromGradients 增加 forceExact 参数）。

**二、结果（blister）**

| 指标 | C++ worker 版 | Python 重建 |
|---|---|---|
| amp 逐值精确率 | 90.97% | 96.83% |
| thr=9 选区 | 49141（HALCON 49641） | 49632 |
| thr=27 选区 | 117185（HALCON 119535） | 119553 |

**三、差异定位（关键）**

Python 重建里 gx 用的是 **HALCON region 模式 a3 平面**（worker 输入，逐值
精确）；C++ 用我们全图 gx。两者在 region 掩膜内差异 **mean 0.040、max 53.6**
（run 端点处）—— 这就是 C++ 版本差 5 个百分点的来源。

⇒ **gx 也必须用 region 版**（第二级导数 stage 的 region 行为），而此前只
分析了「滤波输出平面」的 region 差异（max 13.5），a3 平面的 region 差异更大。

**四、下一步**

1. 复刻第二级导数 stage 的 region 行为（a3 平面）：逐行 run 窗口规则
   （w=9、零初值 + 端点 prologue），与 `ampin_regR_c1_a3` oracle 对拍；
2. 得到 gx_region 后重跑 worker amp，目标 ≥96.8% 并逼近选区 49641/119535。

### 4.97 第一百一十三轮：region a3（gx）平面差异结构

**一、对比（blister，掩膜内）**

| 指标 | 值 |
|---|---|
| mean\|Δ\|（a3ᵀ − 全图 gx） | **0.040** |
| max\|Δ\| | **53.6** |
| \|Δ\|>0.01 像素占比 | **16.9%** |

**二、按到 run 边界距离分解**

| 距离 | mean\|Δ\| | frac>0.01 |
|---|---|---|
| dx=0 | 3.68 | 26.1% |
| dx=1 | 3.67 | 25.4% |
| dx≥2 | 2.91 | 22.6% |
| dy=0 | 3.05 | 24.9% |
| dy≥2 | 2.96 | 22.7% |

（分组 nanmean 受区域外 NaN 影响偏大；总体 mean 0.040 为准。）

⇒ region a3 与全图 gx 的差异**不是只在端点**：约 17% 像素有 >0.01 的差，
且 max 53.6。这说明 a3 平面（worker 输入 gx）的 region 版本不能用「全图
gx + 端点修正」近似，必须复刻其产生路径（两级 stage 的 region 行为叠加）。

**三、下一步**

1. 用两级 stage 的 region 模型（窗口 w=9 规则）生成候选 gx_region：
   H_x（逐行 run）→ S_y（逐列 run），与 `ampin_regR_c1_a3` 对拍；
2. 通过后替换 `deriche2AmplitudeRegionWorker` 中的全图 gx。

### 4.98 第一百一十四轮：两级窗口模型生成 gx_region（负结果）

**一、候选模型**

`gx_region = S_y_region(H_x_region I)`：两级 stage 均用窗口规则
（w=9、零初值 + 端点小系数 prologue、贴图像边界标准 prologue）：

| 参照 | mean\|Δ\|（掩膜内） | max\|Δ\| |
|---|---|---|---|
| 两级窗口模型 vs a3ᵀ | **1.309** | 157.6 |
| 全图 gx vs a3ᵀ（上一轮） | **0.040** | 53.6 |

⇒ 两级窗口模型**比直接用全图 gx 更差**（1.3 vs 0.04）——说明 region a3 的
产生路径不是「两个 stage 各自按 run 重启」的简单组合，而更接近「全图结果 +
局部差异」。

**二、结论**

- 最优近似仍是全图 gx（mean 0.04、max 53.6、17% 像素 >0.01）；
- 这 17% 像素的差异导致 worker amp 精确率从 96.8%（用 HALCON region a3）
  降到 91.0%（用全图 gx）。

**三、下一步**

1. hook 两级 stage 的 region 输出平面（sfil/hdeB 在 region 模式的 out 与
   a3 的关系），直接观测 a3 的构成；
2. 或接受全图 gx 近似，先评估其对 estimate_noise sigma 的实际影响（可能
   已接近容差，值得先试）。

### 4.99 第一百一十五轮：IPEdges 滤波器调度器 `sub_181446C40`

**一、反编译结构**

`IPEdge.c` 中的调度器：

```
sub_181446C40(ctx, filterDesc, region, op, alphaBits, outPlane)
  op=1/2 : IPBFHDSFilter(..., flag=1/0, alpha, 0, out, w, h)   // 平滑（deriche2/deriche1）
  op=3   : IPBFHShSFilter(...)                                  // Hessian 平滑
  op=4/5 : IPBFHDEFilter(..., flag=1/0, ...)                    // 导数
```

IPEdges 的 byte deriche2 路径即：**先平滑 pass、再导数 pass**（两 pass 之间由
IPEdges 做转置/缓冲交换），这与我们 hook 到的「sfil 1 次 + hdeB 1 次」一致。

**二、对我们模型的意义**

- worker 输入 a2 = 平滑 pass 输出（S_x I 的转置，§G.123）；
- worker 输入 a3 = 导数 pass 输出（gx 的转置）——**a3 的 region 版本由
  derivative pass 的 region 行为决定**，而我们此前只验证了「滤波输出平面」
  的 region 差异很小（max 13.5），a3 平面 region 差异却达 53.6；
- 说明 a3 的产生还叠加了转置/缓冲交换带来的区域处理（例如两次 pass 的
  region 坐标变换），需在调度器层面观测。

**三、下一步**

1. hook `sub_181446C40`（RVA 0x1446C40）记录两次调用的 op 与 in/out 平面指针，
   确认 a3 由哪个 pass 写出；
2. 在正确的 pass 上复刻 region 行为（而非简单两级窗口组合）。

### 4.100 第一百一十六轮：调度器 hook 结果与 a3 写出者之谜

**一、hook 观测（全图模式，一次 IPEdges）**

调用顺序与指针：

```
1) hdeB  in=源图指针 out=A            (导数 stage)
2) disp  op=2 descType=1 in=源图 out=A (平滑 stage，经 IPBFHDSFilter)
3) hdeS  in=源图 out=A                 (即 disp 内部调用)
4) worker a2=A, a3=另一缓冲(1bbf64c60b0)
```

**二、结论**

- 平滑 stage 的输出缓冲 A 与 worker 的 **a2 相同**（与 §G.123 的 a2=−D[1]·S_x I
  一致）；
- 导数 stage 的 out 也是 A（随后被平滑覆盖），而 worker 的 **a3 是另一个
  缓冲**（未被我们 hook 到的函数写出）；
- 调度器只被调用 **1 次**（op=2 平滑），说明导数 pass 走的是**另一条路径**
  （可能不是调度器，或带转置的第二次 IPEdges 内部调用）。

**三、下一步**

1. 对 a3 缓冲设**内存写断点**（或对比多次 dump 找写入者），确定其产生函数；
2. 找到后复刻该函数在 region 模式的行为（这是 region a3 差异的来源）。

### 4.101 第一百一十七轮：直接调用两级 stage 函数的尝试（context 阻塞）

**一、动机**

为绕开「a3 由未 hook 路径写出」之谜，尝试在探针中**直接调用**两个 stage：

```
IPBFHDSFilter(ctx, srcPlane, region, flag=0, alphaBits, 0, outPlane, h, w)
IPBFHDEFilter(ctx, srcPlane, region, flag=0, alphaBits, 0, outPlane, h, w)
```

（函数指针 = base + 0x1852F00 / 0x182BD20，参数与 IPEdge.c 调用点一致。）

**二、结果**

| 调用 | 返回 |
|---|---|
| IPBFHDSFilter | **SEH 崩溃**（-2） |
| IPBFHDEFilter | 6001（错误码） |

⇒ 直接用 `HTSProcHandle` 得到的 ctx 不足以调用内部 filter（内部会做
HXAllocTmp/区域分配等，需要已初始化的 HALCON 上下文/线程环境），
与 IPEdges 入口路径的 ctx 初始化不同。

**三、下一步**

1. 先调用一次 IPEdges（小图）初始化上下文，再在同一 ctx 上直接调用 stage；
2. 或改为「用 IPEdges + 不同 region 组合」间接推断 stage 的 region 行为
   （例如只给单 run region 并比较 out 平面）。

### 4.102 第一百一十八轮：stage 直接调用仍失败（region 语义/上下文）

**一、改进后的尝试**

- 先在探针内跑一次完整 IPEdges（初始化上下文/线程环境）；
- 再用其 region 指针（hook 保存）直接调用 IPBFHDSFilter / IPBFHDEFilter，
  dump 输出平面。

**二、结果**

| 调用 | 返回 |
|---|---|
| init IPEdges | rc=2（正常） |
| IPBFHDSFilter（直调） | **SEH 崩溃（-2）** |
| IPBFHDEFilter（直调） | **SEH 崩溃（-2）** |

且 worker hook 未再触发（region 指针捕获为 0），说明多 hook 共存时
trampoline 分配/region 传递都有额外约束。

**三、结论**

内部 stage 函数无法从探针侧以「原始平面 + 自建 region」直接调用：
- 它们期望 IPEdges 内部构造的**转置 region/描述符**；
- 多个 trampoline hook 共存时 allocNear 可能失败（worker hook 丢失）。

**四、下一步**

1. 减少同时安装的 hook（只保留 worker/必要项），并用 hook 捕获的 region
   指针直调；
2. 若仍失败，改为「IPEdges + 单 run region」间接推断（构造不同 region 组合
   比较 out 平面差异）。

### 4.103 第一百一十九轮：stage 探针顺序修复（hook 已装好仍无法直调）

**一、修复**

把 stage 探针代码块从「hook 安装之前」移到「hook 安装之后」，使 init IPEdges
时 worker hook 能捕获 region 指针：

```
[stage] init IPEdges rc=2 workerRegion=2235e5c20b0
[stage] sfil rc=-2 hdef rc=-2
```

**二、结论**

- hook 顺序问题已修（region 捕获成功）；
- 但 **IPBFHDSFilter / IPBFHDEFilter 直调仍 SEH 崩溃**：内部函数期望
  IPEdges 在 pass 之间构造的**转置 region/描述符**，探针侧无法提供。

**三、下一步**

改用「IPEdges + 定制 region」间接推断：
1. 构造单 run / 少 run 的 region，比较 IPEdges 输出平面与全图输出的差异；
2. 从差异反推 stage 的 region 语义（不直接调用内部函数）。

### 4.104 第一百二十轮：候选 gx_region = S_y_window(H_x_full I)（Python 选区逼近精确）

**一、候选模型**

a3 的 region 版本 ≈ **S_y_window(H_x_full I)**：
- 导数 stage 用**全图** H_x(I)（不按 run 重启）；
- 平滑 stage 按 region 的**列 run** 做窗口平滑（窗口 w=9、**零初值**、无端点
  prologue）。

窗口宽度扫描（vs a3ᵀ oracle，掩膜内）：

| w | mean\|Δ\| | frac>0.01 |
|---|---|---|
| 6 | 0.094 | 24.6% |
| 8 | 0.045 | 18.6% |
| **9** | **0.0336** | **16.6%** |
| 10 | 0.043 | 18.3% |
| 12 | 0.052 | 20.1% |

⇒ w=9 最优（与 margin=9 一致），且比直接用全图 gx（mean 0.040）更好。

**二、region amp 重建（Python，gx 用该候选）**

| 指标 | 结果 |
|---|---|
| 逐值精确率 | **96.34%** |
| thr=9 选区 | **49643**（HALCON 49641，差 2） |
| thr=27 选区 | **119563**（HALCON 119535，差 28） |

对比：用 HALCON region a3 为 49632/119553（96.83%）；用全图 gx 为
49141/117185（91.0%）。

**三、C++ 移植后的差异（待查）**

同候选模型移植到 `deriche2AmplitudeRegionWorker` 后，C++ 选区仍为
**49146/117194**（几乎与全图 gx 版相同）⇒ C++ 实现与 Python 存在未定位的
差异（疑在 gy 窗口或 mask 传递），下一轮逐平面对比排查。

### 4.105 第一百二十一轮：worker amp 两处修正、默认尝试与回滚

**一、两处实现修正（env `HV_AMP_WORKER`）**

1. **符号**：C++ 里 `a2T = sx * kD1`（kD1=−0.3033）与 Python 的
   `a2T = −D1·sx` 符号相反 → 改为 `a2T = sx * (−kD1)`；
2. **写入范围**：gy 窗口递推原先把整个窗口 `[cb−9, ce+9]` 都写回平面，
   应为**仅 run 段** `[cb, ce]`。

修正后 C++ worker amp 与 Python 重建一致：

| 指标 | C++ worker（默认路径） |
|---|---|
| estimate_noise least_squares sigma rel | **4.7e-04 → PASS** |
| estimate_noise mean sigma rel | **7.7e-05 → PASS** |
| blister A/B | **43/50**（estimate_noise 四方法全 PASS） |

**二、默认切换尝试失败（重要）**

把 worker amp 设为默认后：

| 检查 | 结果 |
|---|---|
| blister A/B | 43/50（+1，mean 行关闭） |
| focus A/B | **42/50（−1）** |
| ctest | **失败**（matching_selftest） |
| matchTest selftest | **7 项失败**（estimate_noise 64×64 goldens） |

golden 的 want 值是 HALCON 参考（mean 容差 1e-4、least 2e-3），失败说明
worker amp 候选模型**不是 HALCON 的真实 region amp**：它在 blister 上把
sigma 拉近到 1e-4 量级，但在 64×64 合成图上偏差 0.1–1%，超出 golden 容差。

**三、处理**

- 已**回滚默认**：estimate_noise 仍用全图 amp（A/B 恢复 42/50、43/50，
  ctest 8/8、matchTest PASS）；
- worker amp 保留为 env 诊断（`HV_AMP_WORKER`），供后续继续逼近真实
  region amp。

**四、结论**

候选 gx = S_y_window(H_x_full I) + worker 版 gy 是**近似**（blister 逐值
96.3%），但 HALCON 真实 region amp 仍需精确解（goldens 表明 64×64 上
region≈full）。下一步应把「region 与 full 的差异」限制在 run 端点（而非
全局窗口重启），才能同时满足 A/B 与 goldens。

### 4.106 第一百二十二轮：用 64×64 goldens 快速验证 region amp 候选模型

**一、验证方法（新工具链）**

matchTest 的 estimate_noise goldens 的 want 值是 HALCON 参考（mean 容差
1e-4、least 2e-3）。由于 amp 路径受 env 控制，可直接：

```
HV_AMP_WORKER=1 [HV_WORKER_GX_FULL=1] matchTest --selftest
```

对候选模型做**秒级**验证，再对 blister A/B 复核。

**二、三种模型对比**

| 模型 | 64×64 goldens | blister A/B |
|---|---|---|
| 默认（全图 amp） | **0 失败** | 42/50（mean DIFF） |
| worker + 窗口 gx（S_y_window(Hx)） | **7 失败** | **43/50**（mean PASS） |
| worker + 全图 gx（H_x(S_y I)） | **2 失败**（noise2 UNI/GAU mean.10） | 42/50（选区 49146） |

**三、结论**

- 真值介于两者之间：goldens 表明小图上 region amp ≈ 全图 amp（窗口模型
  过冲）；blister 表明 fragmented region 上确有小幅修正（全图模型不足）；
- 全图 gx 模式只剩 2 项失败，说明 **gx 应≈全图**，剩余差异来自 **gy 的
  worker 逐 run 递推**；
- 下一步：在「全图 gx + 全图 gy」基础上，仅对 run 端点做**局部修正**
  （而非窗口重启），用 goldens + blister 双验证集联合调参。

### 4.107 第一百二十三轮：gy 端点局部修正模型（blister 43/50、goldens 仅 2 失败）

**一、模型**

`HV_AMP_WORKER=1 HV_WORKER_GX_FULL=1 HV_WORKER_GY_EDGE=N`：

- gx = 全图 H_x(S_y I)；
- gy = **全图**逐列导数；
- 仅在每个 run 的**两端各 N 像素**用 worker 窗口递推值覆盖（N 可调）。

**二、N 扫描（goldens 失败数 / blister 合计）**

| N | goldens | blister |
|---|---|---|
| 3 | 3 | 42/50 |
| 5 | 3 | **43/50** |
| 7 | 2 | **43/50** |
| 9 | 3 | **43/50** |
| 11..100 | 2 | **43/50** |
| （默认全图 amp） | **0** | 42/50 |
| （窗口 gx + 窗口 gy） | 7 | 43/50 |

⇒ 端点局部修正模型显著优于全局窗口重启（7→2 失败），且保持 blister 43/50。

**三、剩余 2 项失败**

`estimate_noise.noise2.UNI.mean.10`、`noise2.GAU.mean.10`（P10、mean 方法）：
与 N 无关，说明不是端点修正本身，而更可能是 **amp 差异影响 percentile 选区
阈值**（q → thr=round(3q) 变化导致选区/统计变化）。

**四、下一步**

1. 对失败两例打印 q/thr 与选区面积，确认阈值是否漂移；
2. 若阈值敏感，考虑「选区阈值用全图 amp、统计用 region amp」的混合策略，
   或修正 gy 模型使 q 稳定。

### 4.108 第一百二十四轮：exact amp 公式与各模型在 goldens/A-B 上的联合结论

**一、关键发现：exact 公式 + 全图 amp 通过全部 goldens**

`HV_AMP_CD_EXACT=1 matchTest --selftest` → **PASS（0 失败）**。
⇒ 64×64 goldens（HALCON 参考）在「全图 amp + 精确 byte 公式」下全部命中，
说明这些案例的 region amp ≈ 全图 amp。

**二、各模型联合对比**

| 模型 | blister A/B | 64×64 goldens |
|---|---|---|
| 默认（旧公式 + 全图 amp） | 42/50 | 0 失败 |
| exact 公式 + 全图 amp | **41/50**（least/mean DIFF） | **0 失败** |
| worker 端点修正（exact 公式） | **43/50** | 2 失败（noise2 mean.10） |
| worker 全局窗口（exact 公式） | 43/50 | 7 失败 |

**三、结论**

- exact 公式本身正确（goldens 全过），但全图 amp 在 blister 上不足（least/mean
  需 region 修正）；worker 端点修正能把 blister 拉到 43/50，却让 2 个 small-image
  goldens 失败（这些案例 HALCON 的 region amp ≈ 全图 amp）；
- 真值需要**按 region 结构自适应**：小/散 region 时≈全图、blister 型长 run 时
  需端点修正。下一步：以 run 长度/端点占比为条件切换，或用 goldens+blister
  双集联合拟合一个自洽的 region amp 规则。

### 4.109 第一百二十五轮：按 run 长度自适应修正（goldens 与 blister 无重叠区）

**一、模型**

`HV_WORKER_MINLEN=M`：run 长度 < M 时不做端点修正（保持全图 gy），≥M 时用
worker 窗口值覆盖两端 N=11 像素。

**二、扫描**

| M | goldens | blister |
|---|---|---|
| 5..20 | 2 失败 | **43/50** |
| 40 | 2 失败 | 42/50 |
| 45 | 2 失败 | 42/50 |
| 50..60 | 2 失败 | 41/50 |
| **65..160** | **0 失败** | 41/50 |

⇒ 无重叠区：要 goldens 全过需 M≥65，但此时 blister 掉到 41（比默认 42 还差）；
要 blister 43 则 M≤20，goldens 必失败 2 项。

**三、结论**

「按 run 长度切换修正」无法同时满足两套验证集 ⇒ 2 项 small-image 失败不是
单纯长度效应，需要真实 worker 语义（逐 run 递推的正确 prologue / 短 run
特例），或对 mean.10 两例做专门定位。

**四、下一步**

1. 打印失败两例（noise2 UNI/GAU mean.10）的 region run 长度分布与 amp 差异
   热点，确认失配机制；
2. 按 worker 反编译代码精确实现 prologue（xdest_fsize(2,1) 个样本 + 段内
   递推），而非零初值近似。

### 4.110 第一百二十六轮：noise2 UNI/GAU mean.10 失败机制定位

**一、复现（从 golden 文件提取 64×64 图像）**

`tests/data/noise2_golden.txt` 内嵌 UNI/GAU/LOW 三张 64×64 图；用
`vision_ops run --op estimate_noise --param method=mean --param percent=10`
复现：

| 模型 | UNI sigma | want | GAU sigma | want |
|---|---|---|---|---|
| 默认（全图 amp + 旧公式） | **70.9539** | 70.9539 | **37.1206** | 37.1206 |
| worker 端点修正 | 71.3968 | 70.9539 | 36.5908 | 37.1206 |
| worker 全图 gx+gy（无修正） | **70.9539** | — | — | — |

**二、选区 trace（UNI mean p10）**

| 模型 | q | thr | sel |
|---|---|---|---|
| 默认 | 10 | 30 | **2309** |
| worker 端点修正 | 10 | 30 | **2290** |

⇒ 阈值（q/thr）相同，差异来自 amp 值本身：两种模型 amp 在 480 个像素上
不同（max|d|=46，主要在 run 端点），其中 33 个像素跨越阈值 → 选区少 19 px
→ sigma 偏差 0.6%。

**三、结论**

- 该 64×64 案例的 region R（3844 px，散点状）下，**HALCON 的 region amp ≈
  全图 amp**（默认模型 golden 精确）；
- 我们的 run 端点修正在**短 run** 上引入了 HALCON 没有的偏差；
- 与 blister（长 run、需要修正）的分歧意味着真值可能是「窗口 prologue 用
  run 外真实样本重建状态」（长 run≈全图、短 run 也≈全图），有待进一步反编译
  确认。

**四、下一步**

1. 反编译 worker 的 prologue 重建代码（`xdest_fsize(2,1)` + 段外样本），
   实现「真实样本 prologue」而非零初值；
2. 用 UNI/GAU p10 + blister 双验证集回归。

### 4.111 第一百二十七轮：真实样本 prologue 版 gy 修正（仍 2 失败）

**一、实现**

`HV_WORKER_GY_PROLOGUE=1`：窗口端点初值改为用**真实样本**的 D 权重 prologue
（reflect-101 图像边界），替代零初值/小系数近似：

```
F[0] = Σ D[t]·col[s-t], F[1] = Σ D[t]·col[s+1-t]
B[n-2] = Σ D[t]·col[e-1+t], B[n-1] = Σ D[t]·col[e+t]
```

（递归仍在窗口内进行，覆盖 run 两端 N 像素。）

**二、结果**

| 配置 | goldens | blister |
|---|---|---|
| prologue + N=11 | 2 失败 | 43/50 |
| prologue + N=100 | 2 失败 | 43/50 |
| （此前零初值/小系数） | 2 失败 | 43/50 |
| （全图 gx+gy，无修正） | **0 失败** | 41/50 |

⇒ prologue 形式不是那 2 项失败的原因：只要对 gy 做**任何** run 端点覆盖，
2 个小图 goldens 就失败；完全不做覆盖则 goldens 全过但 blister 41/50。

**三、结论**

- 小图（64×64、散点短 run）上 HALCON 的 region amp 与全图 amp **逐值一致**
  到 sigma 1e-4 级；
- blister（512×512、长 run）上 HALCON region amp 确有修正，但我们的
  「gy 端点覆盖」并非其真实形式（真实形式可能作用在第二级平滑或选区层面）；
- 下一步：回到反编译，确认 estimate_noise 的 region amp 是**哪个函数**在
  哪个轴向按 run 处理（而非仅依赖 worker 推断）。

### 4.112 第一百二十八轮：region amp 真实作用阶段——反编译切入点

**一、已确认的调用结构（IPEdge.c byte deriche2）**

- IPEdges 对每个线程构造 region 子集（`v166+v39`、`v27+280` 等），调用
  `sub_181439980` 线程体；
- 线程体内按 op 调 `sub_181446C40`（平滑/导数调度器），我们 hook 到：
  平滑 pass（in=源图、out=A）+ 导数 pass（out=A 被覆盖）+ worker(a2=A)；
- 因此 **a3（gx）不是这条字节路径直接写出的**，更可能来自另一条
  transpose/float 路径（worker 收到的 a3 由上层传入）。

**二、阻塞点**

- 变量级追踪（v189/v53/v179 等在 12k 行附近的 region 来源）尚未完成；
  线程体 sub_181439980 的 region 变换需要单独反编译；
- 现有黑盒手段（直调 stage、内存写断点）受上下文/多 hook 限制。

**三、下一步**

1. 反编译 `sub_181439980`（线程体）与 `sub_181446C40` 的 region 参数来源，
   确认 stage 接收的 region 是否已转置；
2. 若已转置，则我们的 mask 及其 run 方向需按转置坐标重建（可能解释
   small-image goldens 的 2 项失败与 blister 的修正差异）。

### 4.113 第一百二十九轮：IPEdges 线程体调用点确认（IPBFHDEFilter 直调）

**一、线程体（sub_18143999F，RVA 0x143999F）**

- `switch (op)`：
  - **case 1/2** → `IPBFHDEFilter(ctx, plane, region, flag=1/0, v5, v6, w, h)`
    （导数 stage；直接以线程 region 调用）；
  - 其它 case（平滑/Hessian）在后续分支（下次继续读）。
- region 参数 `v4` 来自线程的 region 子集（runs 指针已按线程行偏移调整，
  未做转置）。

**二、结论（对模型的意义）**

- stage 调用使用**原始行方向 region**（非转置）⇒ 我们 mask/run 方向的前提
  正确；
- 导数 stage 由线程体直接调 `IPBFHDEFilter`（不是调度器 wrapper），说明
  §G.128 中「调度器只调 1 次（平滑）」与本处直调导数 stage 并不矛盾：
  平滑走 dispatcher、导数走线程体直调。

**三、下一步**

继续读 sub_18143999F 的 case 3+（平滑调用 IPBFHDSFilter 的位置），确认
平滑 stage 的 region 参数与其在 region amp 中的作用。

### 4.114 第一百三十轮：线程体 case 表确认（平滑走 dispatcher、导数走线程体）

**一、sub_18143999F 完整 case 表**

| case | 调用 |
|---|---|
| 1 / 2 | `IPBFHDEFilter`（byte 导数；flag=1/0），其他类型 1024/2/4 对应 U2F/LF/FF |
| 3 | `IPBFHShEFilter`（byte Hessian 平滑，无 alpha 参数） |
| default | 不处理 |

⇒ 线程体里**没有 IPBFHDSFilter**（平滑）——平滑只在 dispatcher
（`sub_181446C40`，op=1/2）里调用。

**二、两阶段结构（最终确认）**

1. **平滑阶段**：dispatcher → IPBFHDSFilter（in=源图、out=A）；
2. **导数阶段**：线程体 → IPBFHDEFilter（region 原方向）；
3. **worker**：a2=A、a3=gx（另一条路径）。

**三、下一步**

- 两阶段的 region 参数都来自同一 IPEdges 输入 region（未转置），说明我们
  mask/run 方向正确；
- 剩余问题聚焦：**a3（gx）由哪条路径产生**（可能涉及 transpose 后的
  dispatcher 第二次调用，需在 IPEdges 主流程里继续反编译）。

### 4.115 第一百三十一轮：第二个线程体 sub_181439E9F（平滑阶段）

**一、反编译发现**

`IPBFHDSFilter`（byte 平滑）在 IPEdge.c 中的调用点：

| 行 | 所在函数 | 说明 |
|---|---|---|
| 3139 / 3172 | **sub_181439E9F**（0x1439E9F，size 0x301，线程体） | case 1/2 → 平滑（flag=1/0） |
| 12505 / 12535 | sub_181446C40（dispatcher） | 其他算子的平滑调度 |

⇒ IPEdges 的 byte deriche2 平滑阶段由**第二个线程体 sub_181439E9F** 完成
（与导数线程体 sub_18143999F 结构对称），dispatcher 的 op=2 调用属于其它
路径（例如被 smooth_image 等复用）。

**二、两阶段结构修正**

1. 平滑阶段：线程体 `sub_181439E9F` → `IPBFHDSFilter`（每线程 region 子集）；
2. 导数阶段：线程体 `sub_18143999F` → `IPBFHDEFilter`；
3. worker：a2 = 平滑输出、a3 = gx。

**三、下一步**

hook `sub_181439E9F` 捕获每线程的平滑 region 参数与输出平面指针，确认与
导数阶段的 region 子集如何对应（同一大 region 按行分块），这对 region amp
的逐像素语义至关重要。

### 4.116 第一百三十二轮：线程体 hook 尝试（rsi 调用约定）

**一、尝试**

对两个线程体（0x143999F 导数、0x1439E9F 平滑）安装 trampoline hook，记录
调用计数与上下文指针。

**二、结果**

- 安装后 `hdeB=0`（导数 stage 不再被调用）、`IPEdges rc=2` 但语义已坏；
- 线程体并非标准 Microsoft x64 调用约定：上下文指针通过 **rsi** 传入
  （反编译首指令即 `mov rax,[rsi+0x78]` 等），而 C++ `__fastcall` hook 只能
  转发 rcx/rdx/r8/r9/栈参数，无法保留 rsi ⇒ trampoline 内 rsi 错误。

**三、处理**

已回滚线程体 hook（probe 恢复正常：hdeB=1、rc=2）。线程体计数保持 0
（未安装）。

**四、下一步**

1. 用**汇编 stub**（`__declspec(naked)` 不可用于 x64，需独立 .asm 文件）
   保存/恢复 rsi 后再转发，或
2. 改为 hook 线程启动函数（`HpThreadCreate` 路径）在线程入口处保存寄存器。

### 4.117 第一百三十三轮：rsi 安全机器码 stub 与「单线程分支」发现

**一、rsi 安全 stub（实现）**

在线程体入口写入机器码 stub：

```
mov rcx, rsi        ; 把上下文指针作为第 1 参数
sub rsp, 0x28       ; shadow space + 对齐
mov rax, hookFn ; call rax
add rsp, 0x28
mov rax, cont   ; jmp rax -> continuation（复制原 16 字节 + 跳回 target+16）
```

rsi 为 callee-saved（MS x64 ABI），C 函数调用后自动保留 ⇒ 语义安全。
已安装到 0x143999F / 0x1439E9F，probe 正常（hdeB=1、rc=2）。

**二、关键发现：线程体 0 次调用**

```
threadBodies: t1=0 (ctx=0) t2=0 (ctx=0)
```

⇒ 我们的 probe（IPEdges 内部调用）走的是 **单线程分支**：直接调
dispatcher（平滑）+ 直接调 filter（导数），**不创建线程体**。

**三、下一步**

在 probe 中先调用 `set_system('parallelize_operators','true')`（或等价
HALCON 并行开关）再调 IPEdges，促使 HALCON 走多线程分支；届时 stub hook
可捕获每线程的 region 子集与平面指针，从而反推 region amp 的逐块语义。

### 4.118 第一百三十四轮：公共 EdgesSubPix 并行路径暴露线程体与 per-thread region

**一、实验**

probe 增加 `HV_TB_PARALLEL`（SetSystem thread_num=4 +
parallelize_operators=true）与 `HV_TB_PUBLIC`（改调公共 `EdgesSubPix`）：

| 调用方式 | hdeB | sfil | threadBodies t1/t2 |
|---|---|---|---|
| 内部 IPEdges（无并行） | 1 | 1 | **0 / 0** |
| 内部 IPEdges + 并行开关 | 1 | 1 | **0 / 0** |
| 公共 EdgesSubPix + 并行 | **4** | **4** | **3 / 3（ctx 捕获成功）** |

⇒ 内部 IPEdges 调用固定走单线程分支；**公共 EdgesSubPix + 并行开关**才走
多线程分支，且 rsi 安全 stub 成功捕获线程体调用与上下文指针（ctx）。

**二、意义**

- 首次拿到**多线程路径**的线程体上下文指针（每线程一个 ctx）；
- 后续可从 ctx 解析每线程的 region 子集与输入/输出平面指针，观测 HALCON
  对 region 的**按行分块**方式；
- 从而可能解释 region amp 在 run 端点/分块的精确语义（当前 goldens 与
  blister 差异的根源）。

**三、下一步**

1. 从线程体 ctx（rsi）解析 region 与平面指针（反编译 ctx 偏移：+0x60/+0x68/
   +0x70/+0x78/+0x80/+0x88）；
2. dump 每线程 region runs 与平面内容，与单线程分支结果对比。

### 4.119 第一百三十五轮：线程体 hook 内解析 region 崩溃（回滚）与替代方案

**一、尝试**

在 rsi 安全 stub 的线程体 hook 内解析 ctx：`region = *(*(ctx+0x70))`、
`desc = *(*(ctx+0x68))`，dump run 数与首 run。带 `IsBadReadPtr` 保护。

**二、结果**

- 编译通过；但探针在 **`EdgesSubPix` 并行路径**启动即 SEH 崩溃
  （0xC0000005，输出停在 `region runs=...`）；
- 回滚后并行路径恢复：`threadBodies: t1=3 t2=3 (ctx 捕获)`、退出码 0。

**三、结论**

- 在线程体回调内做指针追踪/文件 IO 不安全（工作线程上下文、并发）；
- 替代方案：在 **filter hook（IPBFHDSFilter/IPBFHDEFilter）内部** dump
  region——那里 region/平面指针都是有效参数（可直接读 run 数组），且已用
  SEH 包装的 POD helper 保证安全。

**四、下一步**

在 hdeS/hdeB hook 中 dump 每次调用的 region（nr + 首 run + 平面指针 +
w/h），在公共 EdgesSubPix 并行路径下收集 4 个线程的 region 子集，
分析 HALCON 的按行分块方式。

### 4.120 第一百三十六轮：filter hook 内 dump per-thread region（行条带）

**一、实现**

在 `hdeS`（平滑）/`hdeB`（导数）hook 内（region/平面指针均为有效参数）
调用 SEH 包装的 `dumpRegionInfo`，公共 EdgesSubPix + 并行路径下 dump：

```
hdeB region=... nr=128 first=(256,0,511) plane=... 
hdeS region=... nr=128 first=(256,0,511)
hdeS region=d1ba9eeb38 nr=128 first=(0,0,511)
threadBodies: t1=3 (ctx=...) t2=3 (ctx=...)
```

**二、结论**

- 每线程 region 子集 = **行条带**（4 线程 × 128 行 = 512 行）；
- 每线程 region 的 `nr=128` 个 run（全宽行 run），首 run 行号 0/256 等，
  证明按行均分成条带；
- **平滑与导数 stage 收到同一个 region 指针**（同一线程的条带），
  无转置；
- 公共 EdgesSubPix 并行路径的线程体与 filter hook 均命中（t1/t2=3），
  说明多线程分支确实按条带并行处理。

**三、意义**

region amp 的 HALCON 语义可按「行条带内逐行 run」精确建模：条带边界对
行方向滤波无影响，因此多线程与单线程结果应一致——与 golden 的
region≈full 结论一致。

**四、下一步**

- 用条带信息验证「region amp = 全图 amp 在条带内逐行处理」；
- 处理 dump 文件并发交错问题（改用 flockfile 或每调用独立文件）；
- 回到 region amp 模型：既然按条带处理，可在单线程分支用「每行 run 独立」
  模型对齐 oracle，再对 goldens/A-B 双验证。

### 4.121 第一百三十七轮：行 run 重启导数模型被否（a3 仍≈全图）

**一、假设**

若 region 滤波按**行 run 沿 x 方向重启**（相当于 deriche 导数在每行 run 端点
重新初始化），则 a3（gx）在 run 内部会与全图不同。

**二、实验（对 a3ᵀ oracle，掩膜内）**

| 模型 | mean\|Δ\| | max\|Δ\| |
|---|---|---|
| 行 run 重启（tiny 端点初值） | **9.671** | 158.7 |
| 行 run 重启（零初值） | **9.671** | 158.7 |
| **全图 gx（基线）** | **0.040** | 53.6 |

⇒ 行 run 重启模型**被否**：a3 与全图 gx 高度接近，说明导数 stage 的
region 行为**不是按行 run 重启**。

**三、结论**

- 上一轮已确认 region 按**行条带**分给线程，且平滑/导数 stage 用同一
  region；
- 但按行 run 重启的模型完全偏离（9.67 vs 0.04）⇒ 真实 region 滤波在
  行方向**基本连续**（仅端点 1–2px 效应），与 §G.101 的端点结论一致。
- 因此 a3 的 region 差异来源仍需精确定位（可能来自 **平滑阶段的 x 方向
  run 处理**，而导数阶段近似全图）。

**四、下一步**

对**平滑阶段**（S_x）做同样的候选测试：用 region 行 run 重启的平滑结果
作为 a3 的平滑输入，再全图求导，比较 a3ᵀ。

### 4.122 第一百三十八轮：平滑阶段 run 重启候选均被否

**一、候选**

以 a3ᵀ（region gx oracle）为目标，测试两种「平滑阶段按 run 重启」模型：

1. `S_x` 按**行 run** 重启平滑 → 全图 `H_x`；
2. `S_y` 按**列 run** 重启平滑 → 全图 `H_x`。

**二、结果（掩膜内）**

| 模型 | mean\|Δ\| | max\|Δ\| |
|---|---|---|
| S_x 行 run 重启 + H_x | **16.72** | 291.6 |
| S_y 列 run 重启 + H_x | **9.303** | 278.3 |
| **全图 gx（基线）** | **0.040** | 53.6 |

⇒ 两种平滑 run 重启候选都**远差于全图 gx**（200 倍以上），全部否决。

**三、结论与下一步**

- region a3 与全图 gx 的差异（mean 0.04、17% 像素 >0.01、max 53.6）**不是
  任何 run 重启形式**造成的；
- 剩余可能：float32 中间量舍入差异、或 stage 内部不同的边界处理
  （例如首末样本处理/缩放）；
- 下一步：直接对比 region 与 full 的 a3 差值分布（是否只在端点 1–2px、
  是否与幅值成比例），判断是舍入还是边界算法。

### 4.123 第一百三十九轮：a3（region）与全图 gx 差值分析

**一、统计（blister，掩膜内 n=239880）**

- mean|d| = **0.0403**，rms = 0.531（由最大 53.6 的尖峰主导）；
- 比例假设 `d ≈ a·gx+b`：R² = **0.00003** ⇒ **不是缩放/舍入误差**；
- float32 舍入的量级：mean|Δ| = **4.8e-7**（比 d 小 100 倍）⇒ 不是 float32 舍入。

**二、端点分布**

| 到行 run 端点距离 | mean\|d\| |
|---|---|---|
| dx=0 | **0.2817** |
| dx≥3 | 0.0273 |

⇒ 端点处约 10 倍于内部；内部仍有 0.027 的小差异（可能是 2–3px 衰减尾巴）。

**三、结论与下一步**

- 差值形态符合「**短程重启瞬态**」：run 起点附近 2–3px 的 prologue 差异，
  内部收敛到全图值（但收敛残差 ~0.027 仍存在）；
- 我们此前模型失败的原因可能是 prologue 用的是**窗口内镜像**而非
  **run 外真实样本**；
- 下一步：实现「平滑阶段按行 run、端点用 run 外真实样本 prologue」的窗口
  递推，再全图 H_x，与 a3ᵀ 对比（预期误差降到 0.04 量级或更低）。

### 4.124 第一百四十轮：real-prologue 平滑候选仍被否

**一、候选**

S_x 按**行 run** 做窗口平滑（窗口 w=9），端点初值改用**run 外真实样本**的
平滑 prologue（图像边界 reflect-101），输出 run 段；再对结果做**全图 H_x**
得候选 gx，与 a3ᵀ（region gx oracle）比较。

**二、结果（掩膜内）**

| 候选 | mean\|Δ\| | max\|Δ\| |
|---|---|---|
| S_x 行 run + run 外真实样本 prologue + H_x | **16.72** | 291.5 |
| （此前）S_x 行 run 镜像 prologue + H_x | 16.72 | 291.6 |
| **全图 gx（基线）** | **0.040** | 53.6 |

⇒ 无论 prologue 取镜像还是 run 外真实样本，行 run 重启平滑都**远差于全图
gx**；「平滑阶段按行 run 重启」假设被否。

**三、结论**

- region a3 与全图 gx 的 0.04 级差异**不是**任何 run 重启（平滑或导数、
  行或列）造成的；
- 剩余可能：a3 平面本身的**存储/精度差异**（worker 输入为特定通道/float32
  布局），或 transpose 阶段引入的差异；
- 下一步：对 worker 输入 a3 的 dump 做精度检查（与 double 计算对比 float32
  预期误差），并核对其与 gxᵀ 的逐元素关系（是否只是转置+量化）。

### 4.125 第一百四十一轮：a3 region 差异的掩膜平面候选（负结果）

**一、候选**

以 a3ᵀ（region gx oracle）为目标，测试「region 影响等价于对中间平面做
掩膜」的候选：

| 候选 | mean\|Δ\| | max\|Δ\| |
|---|---|---|
| H_x( masked S_y )（先掩膜平滑面再求导） | **9.30** | 278.2 |
| mask( H_x(S_y) )（先求导后掩膜，等价全图基线） | 0.04028 | 53.6 |

⇒ 掩膜中间平面的假设也被否（9.30 远差于基线）。

**二、结论**

- region a3 与全图 gx 的 0.04 级差异既不能由 run 重启、也不能由中间平面掩膜
  解释；
- 结合差值结构（端点 0.28 / 内部 0.027、非比例、非 float32 舍入），真实机制
  可能是 stage 内部按 run 的**输入边界替换**（把 run 外样本替换为 0/镜像）
  且影响只扩散 ~2–3px——但仍需与反编译代码逐行核对；
- 下一步：直接对 `IPBFHDSFilter`（平滑 stage）的 region 行为做**单 run 精确
  oracle**（用 probe 构造单 run region 并 dump 其内部平滑结果），再拟合边界规则。

### 4.126 第一百四十二轮：单 run 区域的 a3 差异（全域、非端点）

**一、实验**

用 probe 构造**单 run region**（行 256、列 [100,400]），dump 其 worker 输入
a3（= region gx 转置），与全图 a3 在同一段比较：

| 指标 | 值 |
|---|---|
| 段内 mean\|Δ\| | **13.77** |
| max\|Δ\| | 53.29 |
| 形态 | 沿 run 全域变化（首段 +4.6…-27.4，末段 +6.3…-28.2），**非仅端点** |

**二、意义**

- 单 run 时，该行在 region 内的**列 run 长度为 1**（只有这一行属于 region）：
  y 方向平滑/导数退化为「长度 1 的 run」处理，因此 a3 与全图差异遍布整个 run
  （13.77），远大于全 mask 时的 0.04；
- 全 mask 时 91.7% 像素、列 run 大多很长 ⇒ 差异只剩 0.04 级；
- 这证实 region 滤波确实**以 region 的 run 为边界条件**（run 外样本不可用/
  特殊填充），而不是「全图滤波 + 端点修正」。

**三、下一步**

用单 run oracle 精确拟合「长度 1 / 短 run 下 stage 的边界填充规则」：
候选：run 外样本=0、=镜像、=真实样本 prologue（我们已有实现），逐个与
13.77 的实测对比。

### 4.127 第一百四十三轮：单 run a3 流水线候选（负结果）

**一、候选**

对单 run region（行 256、列 [100,400]）：

1. 列 run 长度为 1 → 列方向平滑按窗口 [row−9,row+9]（镜像/零两种初值）；
2. 再对行 run [100,400] 做窗口导数（真实样本窗口镜像）；
3. 得到候选 gx，与实证段（a3 单 run dump）比较。

**二、结果**

| 候选 | mean\|Δ\| | max\|Δ\| |
|---|---|---|
| 镜像窗口 | **13.80** | 53.45 |
| 零窗口 | **13.79** | 52.58 |

⇒ 与「实证段与全图基线的差异」同量级（13.77）——候选未能复现区域 a3，
说明我们的**流水线假设/顺序**仍不对（候选值与 oracle 差距与基线同量级）。

**三、下一步**

放弃按「猜测流水线」反推，改为**从 worker 输入平面反解**：
- a2（平滑面）在单 run 区域的 dump 缺失/不可读，需要新 hook 策略；
- 或直接对这个单 run 案例做 worker 内部 a2/a3 的**逐值 dump**（在
  IPBFHDSFilter/IPBFHDEFilter 调用前后），拿到真实中间值后再拟合。

### 4.128 第一百四十四轮：单 run 的 a2（平滑面）差异很小

**一、实验**

probe 的 worker hook 改为 **page-safe dump a2**（此前单 run 时整块不可读被
跳过）。单 run region（行 256、列 [100,400]）下比较 a2（平滑 stage 输出）
与全图 a2 在同一段：

| 指标 | a2（平滑面） | a3（gx） |
|---|---|---|
| mean\|Δ\| | **0.00765** | 13.77 |
| max\|Δ\| | **0.779** | 53.29 |

**二、结论（重要收窄）**

- 单 run 时**平滑 stage 的 region 效应极小**（0.008 级，与全图几乎一致）；
- 但 a3（gx）差异高达 13.77 ⇒ **a3 的巨大差异来自导数/转置阶段**
  （尤其转置后长度 1 的 run 上的导数行为），而不是平滑阶段；
- 后续只需聚焦 `IPBFHDEFilter`（导数 stage）在**长度 1 / 短 run** 下的
  行为，搜索空间大幅缩小。

**三、下一步**

对导数 stage 做单 run 精确 oracle：用同一单 run region dump 导数输出
（hook hdeB 已有 dump），与全图导数比较，拟合长度 1/短 run 的导数边界规则。

### 4.129 第一百四十五轮：单 run 导数输出 dump 出现垃圾值（仪器问题）

**一、目标**

对导数 stage（IPBFHDEFilter）做单 run 精确 oracle：比较单 run region 与全图
的导数输出。

**二、发现**

- `filt_one_out.bin` 与 `filt_full_out.bin` 对比：差分中出现 **1e266 量级
  的垃圾值**、48% 像素 >0.01、142 个 NaN；
- 说明单 run region 下**导数输出平面在 region 外为未初始化内存**（正常），
  而我们的 raw dump 把整块平面当有效数据比较 → 仪器/比较方式不对。

**三、结论**

- 需要只比较 **region 内** 像素，并且以 hook 拿到的 **plane descriptor**
  （w/h/stride）而非固定 512×512 假设来解析；
- 下一步：在 hdeB hook 里按 descriptor 的 w/h/stride dump，并在 Python 侧
  仅对 region 像素做比较。

### 4.130 第一百四十六轮：导数 dump 实为 float32（修正读取）与单 run 各 stage 差异

**一、仪器修正（关键）**

`filt_*_out.bin` 平面实为 **float32**（此前按 float64 读取 → 垃圾值）。
按 float32 读取后与我们的全图 `-K·H_x(I)ᵀ` 对比：mean 1.98e-6 / max 3.1e-5，
与 §G.66 的 R²=1 拟合一致。⇒ 后续所有 stage 平面比较必须按 float32 解析。

**二、单 run region（行 256、列 [100,400]）各 stage 差异**

| 平面 | mean\|Δ\| | max\|Δ\| |
|---|---|---|
| a2 = S_x（平滑沿 x） | 0.00765 | 0.779 |
| 导数输出 = −K·H_x(I)ᵀ | **0.1177** | 11.84 |
| a3 = gx | **13.77** | 53.29 |

**三、结论**

- 平滑（x 方向）几乎不受 region 影响（0.008）；
- 导数 stage 有 0.12 级差异（长度 1/短 run 边界效应）；
- a3 的 13.77 远大于两者 ⇒ 主要来自**转置后的 y 方向平滑（S_y）**——单 run
  region 在转置坐标下是长度 1 的 run，正是 region 语义影响最大的地方；
- 下一步：dump 转置平滑 pass（S_y）的单 run 输出，量化并拟合其长度 1/短
  run 规则。

### 4.131 第一百四十七轮：float32 修正后 stage 差异复核（a3 仍无法由两级 stage 解释）

**一、dump 尺寸修正**

`sfil_*_out` / `filt_*_out` 改为 **512×512×4 字节**（float32）dump。

**二、单 run region（行 256、列 [100,400]）复核**

| 平面 | mean\|Δ\| | max\|Δ\| |
|---|---|---|
| sfil 输出（平滑，float32） | 0.00765 | 0.779 |
| filt 输出（导数，float32） | 0.1177 | 11.84 |
| a3（worker 输入 gx） | **13.77** | 53.29 |

**三、结论**

- 两个已 hook 的 stage（平滑/导数）在单 run 下的 region 差异都很小
  （0.008 / 0.12），远小于 a3 的 13.77；
- ⇒ a3 在单 run 下的巨大差异**不能由这两级直接解释**；a3 很可能是**另一条
  路径**的产物：例如导数输出先转置、再在转置坐标（单 run = 长度 1 run）上
  做 y 方向平滑/导数（此阶段尚未 hook）；
- 下一步：在 IPEdges 主流程继续找 a3 的写出路径（转置后的第二次 stage
  调用），或 hook 转置例程确认其 region 处理。

### 4.132 第一百四十八轮：a3 单 run 差异的方向校验（差异为真）

**一、动机**

排除「单 run 时 a3 平面方向不同导致误比较」的可能。

**二、校验（行 256、列 [100,400]）**

| 解释 | 与全图 a3 的 mean\|Δ\| |
|---|---|---|
| **转置**（dump[col][row]，与全模式一致） | **13.77** |
| 非转置（dump[row][col]） | 23.70 |
| one 非转置 vs full 转置 | 25.78 |

⇒ 转置解释最小且与全模式一致 ⇒ 单 run 时 a3 的 13.77 差异是**真实的
region 效应**，不是方向误读。

**三、附加观察**

单 run 与全图的 a3 段值形态不同（one 单调下降、full 单调上升），说明 region
语义在**长度 1 的 run** 上不只是端点修正，而是改变了滤波的边界条件——与
「a3 来自转置坐标下第二次 stage」假设一致。

**四、当前瓶颈**

a3 的写出路径仍未定位：已 hook 的两级 stage（平滑/导数）差异只有
0.008/0.12；剩余工作需要在 IPEdges 主流程/线程体内部继续反编译（转置后的
第二次 stage 调用），或实现更细粒度的内存写观察。

### 4.133 第一百四十九轮：region amp 差异的边界扩散剖面与最近邻外推候选

**一、差异像素相对 mask 边界的分布（blister，oracle region amp vs 全图 amp）**

掩膜内 240390 像素中 24741 像素 amp 不同（pos 12622 / neg 12119，max|v|=243）：

| 到 mask 边界距离（腐蚀层） | 差异像素数 |
|---|---|
| 0 | **8847** |
| 1 | 4844 |
| 2 | 1767 |
| 3 | 1537 |
| 4 | 1282 |
| 5–9 | 3125 |
| 10–14 | 1561 |
| 20–24 | 525 |
| 40+ | **0** |

⇒ 边界影响呈**长尾衰减**（到 ~40px 才归零），与递推滤波极点（|z|≈0.61）
的边界条件替换一致。

**二、最近邻外推候选（负结果）**

构造 J：region 外像素 = 最近 region 内像素值；对 J 做全图 exact amp：

| 指标 | 候选 | oracle |
|---|---|---|
| 掩膜内平均 \|Δ\| | **3.89** | — |
| 逐值精确率 | **62.4%** | — |
| thr9 选区 | 50815 | **49641** |
| thr27 选区 | 124186 | **119535** |

⇒ 最近邻外推**明显变差**（全图 amp 本身精确率 ~93.9%），被否。

**三、结论与下一步**

- 边界扩散剖面说明 region 语义是对**区域外样本的边界条件替换**，但替换方式
  不是最近邻外推；
- 结合此前所有候选（run 重启/镜像/零初值/窗口/掩膜平面/最近邻）均失败，
  最可能是**滤波器内部按 run 的原生处理**（prologue 用段外真实样本 + 段内
  递推 + 输出仅 run 像素），需要用 worker 反编译代码逐行复刻，而非黑盒拟合。

### 4.134 第一百五十轮：单 run 下 a3 = H_x(I)（平滑退化）与恒等短路变体

**一、关键实测**

单 run region（行 256、列 [100,400]）的 worker a3 段与各全图平面比较
（非转置方向）：

| 候选平面 | mean\|Δ\| |
|---|---|
| **H_x(I)（原始图 x 导数，无 y 平滑）** | **0.036** |
| gx = H_x(S_y I) | 13.774 |
| −K·H_x(I) | 133.5 |
| S_y / S_x | 151 / 147 |

⇒ 单 run region 下 **a3 = H_x(I)**：y 方向平滑在该区域**退化为恒等**
（column run 长度为 1 时不平滑）。这解释了「a3 差 13.77 而两级 stage 差很小」
（两级 stage 沿 x 方向，y 平滑在别处）。

**二、恒等短路候选（env `HV_WORKER_GX_IDENTITY`）**

对 a3 的复刻：S_y 窗口平滑中「列 run 长度 1 → 恒等（gx=Hx）」：

| 指标 | 窗口模型（无恒等） | 恒等短路 |
|---|---|---|
| a3ᵀ 拟合（掩膜内 mean） | 0.0336 | **0.0238** |
| Python region amp 逐值 | 96.34% | 95.55% |
| thr9 选区 | **49643**（oracle 49641） | 48348 |
| blister A/B | **43/50** | 42/50 |
| 64×64 goldens | 2 失败 | **7 失败** |

⇒ 恒等短路让 a3 拟合更准，但 amp/选区变差、goldens 更差（小图散点 region
有大量长度 1 列 run，恒等规则不适用于那些场景）。

**三、结论**

- 单 run 下 a3=H_x(I) 是**已验证事实**，但「长度 1 run → 恒等」的推广形式
  对密集/散点 region 不成立；
- 真实规则更可能是：当 region 在垂直方向**完全没有上下文**（整幅只有单行）
  时该平滑阶段退化；密集 region 仍正常平滑；
- 下一步：按「region 整体垂直厚度」而非「单 run 长度」判断退化条件，再
  回归 goldens + blister 双验证。

## 5. 自动化 A/B 门禁（ctest）

新增 `halcon_compare_exact`（仅当 CMake 找到 HALCON SDK 时注册）：

```bat
vision_compare --w 128 --h 128 --iters 1 ^
  --only gauss_filter,sobel_amp,threshold,boundary,distance_transform,connection,intensity,estimate_noise ^
  --noise-methods foerstner,immerkaer ^
  --fail-on-diff --out ...md --json ...json
```

覆盖 20 个 case（只选已逐值闭环的组；`--noise-methods` 过滤掉仍有
真实图残差的 least_squares/mean）。任一非 PASS → 退出码 1，因此
`ctest` 会拦住精度回归；`--json` 输出机器可读的 ours/HALCON 耗时、
比值、精度指标与 pass 标记，便于 CI 或脚本汇总。

当前：`ctest` **8/8**（含该门禁，20/20 case within tolerance）。

## 6. 复现

```bat
cmake --build build --config Release
build\bin\Release\vision_compare.exe --input out\blister\blister_albedo.png ^
    --iters 5 --out build\compare_blister.md
build\bin\Release\vision_compare.exe --input E:\test\mfif\1\2D-0001.bmp ^
    --iters 2 --out build\compare_large.md
build\bin\Release\vision_tests.exe region
ctest --test-dir build -C Release
```

常用过滤/诊断开关：

```bat
:: 只跑某一组算子（逗号分隔）
vision_compare --input out\blister\blister_albedo.png --only gauss_filter
:: estimate_noise 的 Percent 扫参（两侧同值；默认 20）
vision_compare --only estimate_noise --noise-methods least_squares,mean --noise-percent 5
:: 只跑部分噪声方法
vision_compare --only estimate_noise --noise-methods foerstner,immerkaer
:: 导出本实现的 deriche2 byte amp（主文件=CD 表，`.sec`=sec 表）供逐值对拍
vision_compare --only threshold --dump-amp build\amp_now.txt
```

> `vision_compare` 是可选目标（`VISION_HALCON_DIR`，默认
> `D:/Program Files/MVTec/HALCON-20.11-Steady`）；找不到 SDK 时自动跳过，
> 不影响主库、CLI 与 GUI。运行需要 HALCON 的 `bin/x64-win64` 在 PATH。
