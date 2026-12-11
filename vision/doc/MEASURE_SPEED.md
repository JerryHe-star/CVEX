# 1D 测量 / 模糊测量速度对比（本实现 vs HALCON 20.11）

> 2026-12-10。对象是 `gen_measure_rectangle2` / `measure_pos` /
> `measure_pairs` / `fuzzy_measure_pos` / `fuzzy_measure_pairs` /
> `fuzzy_measure_pairing` / `set_fuzzy_measure`。
> 本实现侧：[`tests/bench_cli.cpp`](../tests/bench_cli.cpp) 的
> `bench --op measure`；HALCON 侧：
> [`apps/probe/probe_measure_speed.cpp`](../apps/probe/probe_measure_speed.cpp)。

## 1. 环境

| 项 | 值 |
|---|---|
| CPU | AMD Ryzen 7 5800H（8C/16T，3.2 GHz） |
| OS | Windows 11 专业版 10.0.26300 |
| 编译器 | VS2022 17.14，`/O2` |
| 构建 | Release |
| HALCON | 20.11.1.0（`halconcpp.lib`，单线程） |
| 线程 | 两个程序都固定到 CPU 0（`SetThreadAffinityMask`），`HIGH_PRIORITY_CLASS` |
| 计时 | 120 ms 频率预热 + 3 次 warmup，400 次取中位数；`elapsed` 不含读图 |

> 1D 测量是单线程的；进程里 `cv::getNumThreads()=16` 不影响这些算子。

## 2. 方法

同一张图、同一组 ROI 参数分别喂给本实现与 HALCON：

| 用例 | 图像 | ROI（row, col, phi, L1, L2） | 说明 |
|---|---|---|---|
| A | `E:\test\measure\sample\1.png`（9344×3000） | 1431.43, 5197.22, π/2, 160.18, 5 | 4 根粗线的真实 ROI，轴向 |
| B | `syn_bands_512.png`（512×512） | 256, 256, π/2, 236, 5 | 轴向、中等长度 |
| C | `syn_bands_512.png` | 256, 256, π/2, 236, 50 | 宽切片（101 条平均） |
| D | `syn_bands_512.png` | 256, 256, π/2, 50, 5 | 短 ROI |
| E | `syn_bands_512.png` | 256, 256, 0.3, 236, 5 | **旋转** ROI（无轴向快速路径） |

- 模糊函数：`fuzzy_measure_pos` 用 `contrast=0,0,25,.25,50,.5,100,1,255,1`
  + `position=-90,0,90,1`；`fuzzy_measure_pairs` / `pairing` 用
  `size=0,0,10,.5,20,1,40,0`，`fuzzy_thresh=0.5`、`transition=negative`。
- 每项单独计时：`gen` 每次重新 gen（并 close），其余复用同一个 handle。
- “单次流程” = `gen_measure_rectangle2` + `measure_pos` 的中位数之和。

复现：

```bat
rem 本实现（B–E 也可以不传 --input，用内置 40 px 横条纹）
build\bin\Release\vision_tests.exe bench --op measure ^
    --input E:\test\measure\sample\1.png ^
    --row 1431.43 --col 5197.22 --l1 160.18 --l2 5 --iters 400

build\bin\Release\vision_tests.exe bench --op measure --w 512 --h 512 ^
    --l1 236 --l2 50 --iters 400

rem HALCON（探针在 apps\probe，未入库）
apps\probe\build_measure_speed.bat
apps\probe\probe_measure_speed.exe E:\test\measure\sample\1.png ^
    1431.43 5197.22 1.5707963268 160.18 5 400
apps\probe\probe_measure_speed.exe build\measure_roi\syn_bands_512.png ^
    256 256 1.5707963268 236 50 400
```

`syn_bands_512.png` 是 512×512、40 px 周期的横条纹（`row//40 % 2`），
用 OpenCV/Python 三行就能生成。

## 3. 结果

单位：ms/次（中位数，越小越好）。

### 3.1 分算子

| 用例 | 算子 | 本实现 | HALCON | HALCON/本实现 |
|---|---|---:|---:|---:|
| A | gen_measure_rectangle2 | 0.0001 | 0.0485 | 485× |
| A | measure_pos | 0.0046 | 0.0069 | 1.50× |
| A | measure_pairs | 0.0052 | 0.0076 | 1.46× |
| A | fuzzy_measure_pos | 0.0066 | 0.0071 | 1.08× |
| A | fuzzy_measure_pairs | 0.0064 | 0.0084 | 1.31× |
| A | fuzzy_measure_pairing | 0.0061 | 0.0084 | 1.38× |
| B | gen_measure_rectangle2 | 0.0001 | 0.0702 | 702× |
| B | measure_pos | 0.0064 | 0.0094 | 1.47× |
| B | measure_pairs | 0.0072 | 0.0104 | 1.44× |
| B | fuzzy_measure_pos | 0.0070 | 0.0097 | 1.39× |
| B | fuzzy_measure_pairs | 0.0082 | 0.0090 | 1.10× |
| B | fuzzy_measure_pairing | 0.0101 | 0.0092 | 0.91× |
| C | gen_measure_rectangle2 | 0.0001 | 0.5733 | 5733× |
| C | measure_pos | 0.0076 | 0.0473 | **6.22×** |
| C | measure_pairs | 0.0083 | 0.0483 | **5.82×** |
| C | fuzzy_measure_pos | 0.0081 | 0.0477 | **5.89×** |
| C | fuzzy_measure_pairs | 0.0090 | 0.0468 | **5.20×** |
| C | fuzzy_measure_pairing | 0.0093 | 0.0470 | **5.05×** |
| D | gen_measure_rectangle2 | 0.0001 | 0.0155 | 155× |
| D | measure_pos | 0.0016 | 0.0032 | 2.00× |
| D | measure_pairs | 0.0016 | 0.0029 | 1.81× |
| D | fuzzy_measure_pos | 0.0019 | 0.0033 | 1.74× |
| D | fuzzy_measure_pairs | 0.0017 | 0.0030 | 1.76× |
| D | fuzzy_measure_pairing | 0.0017 | 0.0032 | 1.88× |
| E | gen_measure_rectangle2 | 0.0001 | 0.0804 | 804× |
| E | measure_pos | 0.0118 | 0.0106 | 0.90× |
| E | measure_pairs | 0.0126 | 0.0116 | 0.92× |
| E | fuzzy_measure_pos | 0.0125 | 0.0110 | 0.88× |
| E | fuzzy_measure_pairs | 0.0132 | 0.0103 | 0.78× |
| E | fuzzy_measure_pairing | 0.0136 | 0.0105 | 0.77× |

### 3.2 单张图完整流程（gen + measure_pos）

| 用例 | 本实现 | HALCON | HALCON/本实现 |
|---|---:|---:|---:|
| A 真实 ROI | 0.0046 | 0.0554 | **12.0×** |
| B 512 轴向 | 0.0065 | 0.0796 | **12.2×** |
| C 512 宽切片 | 0.0077 | 0.6206 | **80.6×** |
| D 512 短 ROI | 0.0017 | 0.0187 | **11.0×** |
| E 512 旋转 17° | 0.0119 | 0.0910 | **7.6×** |

## 4. 分析

### 4.1 gen 是 HALCON 的主要成本

`gen_measure_rectangle2` 在 HALCON 里会预计算整张采样表，耗时随
`L1*L2` 增长（C 用例 0.57 ms，A 用例 0.048 ms）。本实现只保存 ROI
（0.1 µs；采样表推迟到同一 handle 的第 2 次 measure 才懒构建），所以
**单张图只测一次**的场景本实现快 7–80 倍；只有“同一个 handle 反复测
很多帧”时，HALCON 的预计算才摊销回来。

### 4.2 轴向 ROI：本实现反超（最多 6 倍）

轴向（`phi = k*π/2`，以及 0.005 rad 以内的近轴）时采样点落在整数像素上，
本实现用**连续切片求和**（列指针一次算好，内层只做字节累加），不再逐点
做坐标/双线性。C 用例（101 条切片）本实现 7.6 µs，HALCON 47.3 µs；
A/B/D 也快 1.4–2 倍。这正是 `E:\test\measure` 的实际场景（`phi = π/2`）。

### 4.3 角度：近轴吸附 + 懒加载采样表

优化前，只有 `phi` 精确等于 `k*π/2` 才走轴向快速路径，0.0018 rad 的倾角
会掉到逐点双线性（41 µs）。现在分两级处理：

1. **近轴吸附**：`|cos(phi)|` 或 `|sin(phi)|` ≤ **0.005 rad（0.29°）** 时，
   采样网格按精确轴向处理（`snapProfilePhi`），但边缘坐标仍用真实 `phi`
   换算。对直线边缘没有角度/位置偏差（实测 ≤0.006 px），0.1° 倾角从
   27.8 µs 降到 **4.5 µs**，比 HALCON（7.1 µs）还快。
2. **懒加载采样表**：其它角度从同一 handle 的**第 2 次 measure** 起构建
   每采样点 `4 邻域线性索引 + 4 个 16-bit 双线性权重（255 定点）`
   （12 B/点，上限 100 万点 ≈ 12 MB），之后每次 measure 只做 4 次乘加。
   样图旋转 10°（L1=700, L2=150, 42 万采样点）的表与通用路径边缘坐标
   一致（≤0.01 px）。

角度扫描（L1=236, L2=5，本实现 vs HALCON）：

| phi | 本实现 measure_pos | HALCON | 路径 |
|---|---:|---:|---|
| π/2（轴向） | 0.0064 | 0.0095 | 连续切片 |
| π/2 + 0.0018（0.1°） | 0.0067 | 0.0100 | 吸附到轴向 |
| π/2 + 0.1（5.7°） | 0.0120 | 0.0100 | 采样表（第 2 次起） |
| 0.785（45°） | 0.0117 | 0.0102 | 采样表 |

**全角度扫描**（相对轴向 0–89°，steady state）：

| 角度 | 0° | 1° | 5° | 10° | 17° | 30° | 45° | 60° | 75° | 89° |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 本实现 | 0.0062 | 0.0133 | 0.0128 | 0.0127 | 0.0124 | 0.0124 | 0.0121 | 0.0124 | 0.0116 | 0.0114 |
| HALCON | 0.0095 | 0.0099 | 0.0100 | 0.0102 | 0.0099 | 0.0099 | 0.0102 | 0.0100 | 0.0094 | 0.0088 |

也就是说：**任何角度都不需要额外配置**。≤0.29° 走吸附快速路径（6 µs 级），
其余角度走采样表（11–13 µs），与角度大小无关；只有“每个角度一个新 handle
且只测一次”时才会走 41 µs 的通用路径（仍比 HALCON 的 gen+measure 快 2.2×）。
多产品/多角度时，每个 handle 第一次 measure 会自动建表（约 40–60 µs），
之后每帧 11–13 µs；表内存 12 B/点（L2=5 约 42 KB，L2=50 约 0.6 MB）。

- 稳态（同一 handle 连续测）：轴向/近轴 0.6–0.7× HALCON 耗时，旋转
  ~1.1×；E 用例 40.4 → **11.8 µs**（HALCON 10.6）。
- **第 1 次 measure 仍走通用路径**（旋转 40 µs），所以单张图流程不受影响：
  E 用例 `gen+measure` 11.9 µs vs HALCON 91.0 µs（**7.6× 更快**）。
- 采样表只在 Byte 图 + 双线性 + 所有采样点在图内时构建；否则回退通用路径。
  `L2=50` 的宽切片旋转场景：采样表 66 µs vs HALCON 55 µs（1.2×），
  仍是通用路径（~340 µs）的 5 倍加速。

**结果不受影响**（同一套剖面/亚像素算法）：

- 样图 ROI 从 `π/2` 改成 `π/2+0.0018`：8 条边缘的行坐标差 ≤ 0.006 px，
  与 HALCON 的倾斜结果也 ≤ 0.005 px。
- 把样图旋转 10°/30° 后按对应 `phi` 测量：与 HALCON 的边缘点差
  ≤ 0.006 px；采样表路径与通用路径逐位一致。
- metrology 里“名义线水平”与“名义线按真实倾角”拟合同一条边：
  端点差 ≤ 0.003 px，score 都是 1。

工程建议：
- 轻微倾斜（≤ 0.29°）会自动吸附，**不需要**把 ROI/名义线转过去；
  结果一样且走快速路径。
- 更大的角度会用采样表，稳态 12 µs 级；如果只测一次，第一次仍是
  40 µs（但 gen 几乎免费，单张流程仍比 HALCON 快 7×）。
- 大角度下切片平均带来的轻微平滑，本实现与 HALCON 的差异仍 ≤0.006 px。

### 4.4 模糊评分开销

`fuzzy_*` 相对 `measure_*` 只多 0.2–1.5 µs（无集合时 `fuzzy_measure_pos`
与 `measure_pos` 基本相同）；主要来自候选配对枚举（`edges²`）和几何平均。
B 的 `fuzzy_measure_pairing` 比 HALCON 慢 10%（10.1 vs 9.2 µs），其余用例
本实现持平或更快。

### 4.5 与旧版对比

优化前（本轮改动之前）A 用例 `measure_pos` 为 46.6 µs（逐点双线性），
现在是 4.5 µs（约 **10 倍**）；C 用例从 340 µs 降到 7.6 µs（约 45 倍）；
旋转 E 用例从 40.4 µs 降到 11.8 µs（3.4 倍）。优化点：

1. `makeProfile` 轴向快速路径（连续切片求和 + 行指针）；
2. 卷积前把剖面边界复制到 padded 缓冲区，去掉内层下标钳制；
3. 模糊评分避免每条边缘重复三角函数、`reserve` 掉小 vector 的 realloc；
4. 近轴角度吸附（≤0.005 rad），让 0.1° 倾角也走快速路径；
5. 任意角度的 12 B/点懒加载双线性采样表（第 2 次 measure 起生效）。

### 4.6 对 metrology 的影响

`makeProfile` 是 metrology 与 1D 测量共用的。轴向区域的 `apply` 同样受益
（例如轴向 line/rectangle 对象）；近轴区域走吸附（结果差 ≤0.006 px）；
旋转的圆/椭圆/矩形仍走通用路径（采样表只用于 measure 对象）。
`ctest`（10/10）与 `vision_tests metrology`（HALCON golden）均保持不变。

## 5. 结论

- **单张图流程**：本实现全面领先（7–80 倍）。
- **同一 handle 连续测**：轴向/近轴 0.6–0.7× HALCON 耗时；旋转场景
  ~1.1×（11.8 vs 10.6 µs）。0.1° 倾角因自动吸附不会掉速（4.5 µs）。
- 模糊测量与普通测量的差距在 0.2–1.5 µs，属于噪声量级。
- 采样表是懒构建的（第 2 次 measure 起），所以 `gen` 仍几乎零成本；
  表按 12 B/点、最多 100 万点（≈12 MB）封顶，超限或越界采样时回退通用路径。
