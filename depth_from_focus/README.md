# depth_from_focus C++ 复刻（HALCON 20.11）

对 HALCON 20.11 `depth_from_focus` 的独立 C++ 复刻。算法依据
`D:\Repos\ThirdParty\rea\_work\halcon_decomp\final\source\hlib\3d_reconstruction\CIPDFF.c`
反编译代码，并用真实 HALCON 20.11 做逐像素对照。

## 构建 / 运行

```bat
build.bat
run_example.bat
```

依赖：Visual Studio 2022、OpenCV 4.13（路径同 `photometric_stereo/build.bat`）。
`build.bat` 会构建 `build\Release\dff_tools.exe` 并复制 OpenCV DLL。

命令行：

```bat
build\Release\dff_tools.exe ^
  --images focus_01.png focus_02.png ... focus_10.png ^
  --filter highpass|bandpass|highpass_compass [W H] ^
  [--mask W H] [--interp] ^
  --selection local|next_maximum ^
  --depth-out depth.bin --conf-out conf.bin ^
  [--depth-png depth.png] [--conf-png conf.png] ^
  [--select-out sel.bin] [--select-png sel.png] ^
  [--index-file idx.raw] ^
  [--repeat N] [--threads N]
```

- 输入图像必须是 **byte 单通道**，按聚焦层顺序传入；通道顺序就是 HALCON 的
  `MultiFocusImage` 通道顺序（通道优先，planar）。
- `--mask W H`：聚焦响应图的可选均值平滑；偶数会自动加 1 变奇数，与 HALCON 一致。
- `--filter highpass 15 15`（或 `--filter highpass,15,15`）等价于 HALCON 的
  `Filter = ['highpass', 15, 15]`，也等价于 `--mask 15 15`。
- `--interp`：使用 HALCON 20.11 内部的亚层插值，输出 `CV_32F` 深度；
  **不能与 `next_maximum` 组合**（HALCON 会报 #1302）。
- 输出 PSR1：`"PSR1" + int32 W,H,C + float32`；深度普通模式为层索引，
  `--interp` 为浮点层坐标；置信度为 byte。
- `--select-out/--select-png`：用非插值的深度图做 `select_grayvalues_from_channels`，
  输出全聚焦图（同一盆地/像素取深度对应的那一层）。
- `--index-file RAW.bin`：只做选择；RAW 是 `W*H` 字节的索引图，输出由
  `--select-out/--select-png` 指定。

## 复刻的算法

### 1. 聚焦度量（int16，逐层）

所有 3x3 滤波使用 **BORDER_REFLECT_101**：
`i<0 -> -i`，`i>=n -> 2n-i-2`。

`highpass`（`IPBI2LaplaceAbs`）：

```text
10  22  10
22 -128 22
10  22  10
```

输出为**未归一化的绝对值**（不除以 32）：

```text
resp = |22*(N+S+E+W) + 10*(NE+NW+SE+SW) - 128*C|
```

因此中心冲激响应是 `128*255 = 32640`，置信度右移 6 位后饱和到 255。

`bandpass`（`sub_1818BE800`，`IPSobel` 内部路径）：

```text
gx = (UR + 2R + DR) - (UL + 2L + DL)
gy = (DL + 2D + DR) - (UL + 2U + UR)
resp = (|gx| + |gy|) / 2        // 整数除法，向下取整
```

注意：这与公开 `sobel_amp(..., 'sum_abs', 3)` 的 byte 输出不同。后者在对 byte
输入时输出 int1 并饱和到 127；`depth_from_focus` 内部走 int16，不饱和，且除以 2。
置信度右移 3 位。

`highpass_compass`（`sub_18053F6C0`）：

```text
resp = |2C - L - R| + |2C - U - D|
     + |2C - UL - DR| + |2C - UR - DL|
```

即水平、垂直、两条对角线的二阶差分绝对值之和。置信度右移 4 位。

### 2. 可选均值平滑

`Filter` 带两个整数时，对响应图做 `IPI2Mean`：

- 窗口偶数自动加 1；
- 边界同样是 reflect101；
- 结果是 `(sum + area/2) / area` 的整数除法（四舍五入），不是简单截断；
- 输入/输出都是 int16，先滤波后平滑，不去噪原图。

实现是**列块流式**的可分离均值：每个线程负责一段输出列，自己走完全部行和
层；纵向用“横向盒和行”的环形缓冲做滚动求和，每像素 O(1)、与核高无关，
整个调用没有 barrier、也没有全图中间缓冲（只有输入层和 `best/bestK` 走
DRAM）。横向对 `hx <= 15` 用 8 像素一组 AVX2 移位求和，更大的核用标量滑动
窗口。除法：`area <= 255` 用 float（分子 < 2^24，精确），`area <= 65535`
用 double（分子 < 2^31 < 2^53，精确），两者都与整数截断逐位一致；再大的
窗口回退到 int64 标量路径。

### 3. 层选择与置信度

`local`：逐像素在所有层中取最大响应；严格 `>`，并列时取较小层号。

```text
conf = min(255, maxResp >> shift)
```

`shift`：highpass=6、bandpass=3、compass=4。

实现上是**流式**的：不保存 N 层响应图，只保留 `best`、层号图和一行响应。
无均值平滑时整个栈在**一个 OpenMP 并行区**里按行处理：每个线程负责一组
输出行，对该行依次遍历所有层（3x3 AVX2 滤波 → 立刻与 `best/bestK` 比较 →
写 depth/confidence）。行是线程私有的，层号顺序天然保持，没有 barrier，
内存从 `O(N·WH)` 降到 `O(WH)`。

> OpenMP 线程组大小必须保持一致：MSVC 运行时在 `num_threads` 变化时会重建
> 线程组，实测 10/8 交替会让 640x480x10 的单次调用从 5 ms 退化到 24 ms。
> 因此同一次调用里滤波、均值、argmax 都用同一个 `threads`。

另有按线程缓存的暂存平面（对齐 HALCON 的 per-thread 内存池，单平面缓存上限
32 MB）：多 MB 的 `cv::Mat` 释放后 Windows 会交还页面，下一次调用重新缺页，
640x480 的 mask 路径每次调用约 300 次缺页，代价超过滤波本身。

### 4. next_maximum

1. 先做 `local`，得到逐像素深度/置信度；
2. `terrain = 255 - confidence`（高置信度是低洼盆地）；
3. 在 terrain 上做 4 邻域沉浸式分水岭：256 级桶排序（计数排序成连续数组）、
   候选像素队列、等距前沿相撞处标记 watershed。边界一圈先标为 EXCLUDED；
   队列里只可能是内部像素，`p±1 / p±W` 的回绕一定落在 EXCLUDED 边界上，
   因此热循环里没有 `%W`，也没有边界判断；
4. `IPI4ExpandWatersheds` 用**零像素队列**驱动：每轮只检查仍是 0 的像素，
   取光栅序最靠前的正标签邻居（与 HALCON 全图扫描的语义完全一致），复杂度
   从 O(WH × 最大半径) 降到 O(零像素数 × 轮数)；
5. 每个盆地统计最大置信度和对应深度；
6. 盆地内所有像素写该最大值/深度。

### 5. 亚层插值

普通模式输出 byte 层号；`interpolation` 输出 float 层坐标。实现用峰值附近
三点做二次拟合：

```text
d = -0.5 * b / a        // 拟合 y = a*x^2 + b*x + c
```

峰值在图像/层边缘时会向内扩展到 3 个点；拟合退化或顶点越界时回退到峰值层号。
HALCON 20.11 的内部插值范围选择没有公开文档，复刻结果在部分像素上会有
少量差异（见下）。

### 6. select_grayvalues_from_channels（配套算子）

按 HALCON 反编译实现（`CSIPSelectPixel` → `sub_180532E5C`）：

```text
out(p) = channels[min(index(p), N-1)](p)
```

- 输入是平面多通道栈（N 张 CV_8U），索引图是 byte；
- 索引 `>= N` 时取最后一层（与 HALCON 一致；实测 10 层 + 索引 200 → 第 9 层）；
- 逐像素就是“换通道基址 + 同一线性偏移”，没有坐标重算。HALCON 的多通道图是
  平面指针数组，`channels_to_image` 因此是零拷贝（实测多通道图的通道指针与
  输入单通道图逐位相同）。

实现（`selectGrayvaluesFromChannels`）做了两点优化，结果与 HALCON 逐位一致：

1. 256 项通道基址表把 clamp 折进查表，热循环里没有比较分支；
2. 深度图这类区域一致的索引按“常量行程”处理：8 字节步进找行程边界，长行程
   用 `memcpy`；稀疏索引自动退回 32 像素一批的 gather。OpenMP 按行并行。

实测（`compare/compare_select_with_halcon.py`，同一个原始索引文件喂给两边，
逐像素 0% 差异）：

| 用例 | 索引 | HALCON | 本实现 | 比值 |
|---|---|---:|---:|---:|
| 640x480 x 10 | tiles | 0.204 ms | 0.049 ms | 0.24 |
| 65 MP x 10 | tiles | 32.6 ms | 14.9 ms | 0.46 |
| 65 MP x 10 | bands | 31.3 ms | 13.8 ms | 0.44 |
| 65 MP x 10 | 随机 | 65.3 ms | 44.7 ms | 0.68 |
| 65 MP x 10 | DFF 深度图 | 60.5 ms | 43.7 ms | 0.72 |

说明：耗时主要由索引的空间结构决定。区域一致时每个通道平面只读被选中的
cache line，65 MP 也只需要 30～60 ms；随机索引下每个平面都被稀疏访问，
两边都退化到 65 ms 量级。

## 与 `shapeMatch.cpp` 的 Sobel 关系

`matching/shapeMatch.cpp` 的 `sobelRow`/`sobelBoth` 使用的 3x3 核与这里完全相同：

```text
gx = (UR + 2R + DR) - (UL + 2L + DL)
gy = (DL + 2D + DR) - (UL + 2U + UR)
```

但 `depth_from_focus` 不能直接复用它的输出，因为：

| 项目 | shapeMatch.cpp | HALCON depth_from_focus |
|---|---|---|
| 边界 | `BORDER_REPLICATE`（clamp） | `BORDER_REFLECT_101` |
| 输出类型 | float | int16 |
| 幅值 | `sqrt(gx²+gy²)` 或 `|gx|+|gy|` | `(|gx|+|gy|)/2` |
| 用途 | 形状匹配梯度方向 | 聚焦响应 |

因此这里只复用了它的核算术；边界、类型和缩放按 `CIPDFF.c` 重写。若后续要
合并代码，可以把 `sobelRow` 的 SIMD 主体抽成带 border 策略的模板。

## 与真实 HALCON 20.11 对照

```bash
python compare/compare_dff_with_halcon.py
```

### 640x480 x 10 层（`dff/focus_01..10.png`）

两者交替运行、各取 2 次最小值（每次进程内 `--repeat 10`；机器共享，绝对值会波动）：

| 用例 | depth 不同像素 | conf 不同像素 | conf 最大差 | HALCON | 本实现 | 比值 |
|---|---:|---:|---:|---:|---:|---:|
| highpass / local | 0% | 0% | 0 | 0.534 ms | 0.425 ms | 0.80 |
| bandpass / local | 0% | 0% | 0 | 0.477 ms | 0.480 ms | 1.01 |
| highpass / local / 7x7 | 0% | 0% | 0 | 1.408 ms | 1.313 ms | 0.93 |
| highpass / local / 15x15 | 0% | 0% | 0 | 2.334 ms | 2.298 ms | 0.98 |
| highpass / local / 55x55 | 0% | 0% | 0 | 2.449 ms | 2.711 ms | 1.11 |
| highpass_compass / local | 0% | 0.001% | 34 | 1.403 ms | 0.345 ms | 0.25 |
| highpass / next_maximum | 14.4% | 18.2% | 217 | 16.99 ms | 15.85 ms | 0.93 |

### 9344x7000（65 MP，`img/2`）

`img/2` 共 100 层（每层 65 MB）；受内存限制取前 10 层，next_maximum 取 5 层。
local/bandpass/compass/mask 每次进程内 `--repeat 2` 后交替取最小值，
next_maximum 为单次运行（每次约 5 秒）。

| 用例 | 层数 | depth 不同像素 | conf 不同像素 | HALCON | 本实现 | 比值 |
|---|---:|---:|---:|---:|---:|---:|
| highpass / local | 10 | 0% | 0% | 318.3 ms | 110.0 ms | 0.35 |
| bandpass / local | 10 | 0% | 0% | 261.4 ms | 102.3 ms | 0.39 |
| highpass_compass / local | 10 | 0% | 0% | 376.7 ms | 95.7 ms | 0.25 |
| highpass / local / 7x7 | 10 | 0% | 0% | 533.0 ms | 512.9 ms | 0.96 |
| highpass / local / 15x15 | 10 | 0% | 0% | 518.9 ms | 475.4 ms | 0.92 |
| highpass / local / 31x31 | 10 | 0% | 0% | 550.4 ms | 514.7 ms | 0.94 |
| highpass / local / 55x55 | 10 | 0% | 0% | 563.2 ms | 496.6 ms | 0.88 |
| bandpass / local / 15x15 | 10 | 0% | 0% | 522.8 ms | 454.6 ms | 0.87 |
| bandpass / local / 55x55 | 10 | 0% | 0% | 566.0 ms | 506.0 ms | 0.89 |
| highpass / next_maximum | 5 | 17.3% | 15.9% | 5776 ms | 4377 ms | 0.76 |

结论：

- **highpass/bandpass 的 local 路径逐像素完全一致**（包括边界和均值平滑）；
- `highpass_compass` 只在最外一圈的少量像素上与 HALCON 不同（conf 最大差
  34/4），内部/主体完全一致；
- 65 MP 上 local/bandpass/compass 比 HALCON 快 2.5～4 倍，均值平滑基本持平；
- `next_maximum` 的分水岭盆地边界/平台 tie 与 HALCON 不完全一致，约
  14～17% 的深度像素落在不同盆地；这是目前最大的已知差异，速度持平或略快；
- 插值路径是 HALCON 20.11 的内部扩展（官方文档未列），复刻采用峰值三点
  拟合，部分像素会回退到层号，未达到逐位一致。

## 已知限制

- 仅支持完整矩形 domain；HALCON 对 reduced domain 会先做 domain 扩展
  （`sub_1825ED380` + `HRLClipp2`），本实现暂未覆盖。
- `next_maximum` 未逐行复刻 `IPBWatersheds` 的距离队列，平台/等距前沿的
  分水岭线可能不同（depth 约 14～17% 不同）。
- `interpolation` 不能与 `next_maximum` 组合（HALCON 同样报错）。
- 层数 >255 时深度按 byte 饱和到 255（与 HALCON 文档一致）。
- 3x3 滤波的 AVX2 主体每个 16 像素块做 9 次 16 字节加载（三行各 ×
  `x-1/x/x+1`）。理论上可用 `alignr` 把每行压到 1 次加载，但每行仍需 3 次
  8→16 位扩展，uop 数不变而端口 5 压力更大；实测瓶颈不在加载端口，而在
  行两端的标量像素——现在用一块重叠的 16 像素向量收尾，每行只剩最外两个
  像素走标量。
- 均值路径按列块流式处理；每块左右各多算 `hx+1` 列（滤波需要），块数
  越多重复计算越多。8 块时额外计算约 `14*(hx+1)` 列，通常 < 5%；小图 +
  大核时占比更高（640 宽、55×55 约多算 35%），这也是小图 55×55 略慢的原因。
- 暂存平面按线程缓存（单平面 >32 MB 的调用结束时释放），同一线程反复调用
  不会重复缺页；换线程或换尺寸会重新分配。
- 插值路径仍需保存 N 层响应（层主序连续缓冲），大层数时内存 O(N·WH)。

## HALCON 内部实现记录（配套算子）

反编译分析文档（含 RVA/行号、算法伪代码与性能对照）：

- `channels_to_image`：零拷贝，HALCON 多通道图是平面指针数组 ——
  [_work/.../CIPComp.channels_to_image.analysis.md](../../rea/_work/halcon_decomp/final/source/hlib/image/CIPComp.channels_to_image.analysis.md)
- `select_grayvalues_from_channels`：标量 gather + 索引钳位 + 行程 domain，
  含与本实现的逐位对照和性能模型 ——
  [_work/.../CIPDFF.select_grayvalues_from_channels.analysis.md](../../rea/_work/halcon_decomp/final/source/hlib/3d_reconstruction/CIPDFF.select_grayvalues_from_channels.analysis.md)
- `median_image`：3×3/5×5 专用 SIMD 核 + 滑窗直方图通用路径；与 OpenCV 的
  单线程/多线程对比，以及“保持算法不变、按行条带并行”的配方（逐位一致） ——
  [_work/.../CIPConvRank.median_image.analysis.md](../../rea/_work/halcon_decomp/final/source/hlib/filter/CIPConvRank.median_image.analysis.md)

## 文件

- `src/dff_core.{h,cpp}`：滤波、均值、argmax、分水岭、插值。
- `src/dff_main.cpp`：命令行与 PSR1/PNG 输出。
- `compare/compare_dff_with_halcon.py`：与真实 HALCON 的对照脚本。
- `compare/compare_select_with_halcon.py`：select_grayvalues_from_channels 的对照脚本。
- HALCON 参考程序：
  `D:\Repos\ThirdParty\rea\_work\photometric_stereo\halcon_ref\halcon_dff_ref.cpp`
  （`build_dff_ref.bat` 构建）。
