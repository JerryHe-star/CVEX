# 第二批 18 算子速度对比（本库 vs HALCON 20.11）

> 2026-12-13。探针 `apps/probe/probe_batch2_speed.cpp`，
> 同进程、同一输入、HALCON `thread_num=1`，**进程绑定单核**
> （`SetProcessAffinityMask`，HALCON/OpenCV 工作线程也受限）；
> 预热 2 次，取 13 次中位数。图像 1024×1024，阈值区域面积 268 920，
> XLD 为 200 条椭圆轮廓（每条约 300 点）。HImage/HObject 构造、
> Region/Contour 转换均在计时外。比值 = 本库 / HALCON，>1 更慢。
> 单核共享机器绝对值有 ±20% 波动，以同一轮内的比值为准。

## 结果

| 算子 | HALCON (ms) | 本库 (ms) | 比值 |
|---|---:|---:|---:|
| median_image circle r=2 | 10.150 | 0.976 | 0.10× |
| median_image square r=2 | 0.877 | 0.698 | 0.80× |
| laplace abs 3 n_4 | 0.204 | 0.200 | 0.98× |
| diff_of_gauss 3/1.6 | 21.678 | 12.684 | 0.59× |
| edges_image canny nms | 29.493 | 25.216 | 0.85× |
| points_foerstner | 32.191 | 16.731 | 0.52× |
| erosion1 7×7 | 0.332 | 0.456 | 1.38× |
| dilation1 7×7 | 0.322 | 0.586 | 1.82× |
| opening 7×7 | 0.620 | 0.836 | 1.35× |
| closing 7×7 | 0.679 | 0.926 | 1.36× |
| hit_or_miss 5×5 | 0.301 | 0.966 | 3.21× |
| auto_threshold sigma=2 | 3.244 | 7.838 | 2.42× |
| fast_threshold 128/255 | 0.212 | 0.511 | 2.41× |
| hysteresis 30/60/10 | 4.219 | 6.842 | 1.62× |
| area_center_xld 200 | 0.180 | 0.075 | 0.42× |
| length_xld 200 | 0.050 | 0.092 | 1.86× |
| orientation_xld 200 | 0.450 | 0.210 | 0.47× |
| smallest_rectangle2_xld 200 | 4.808 | 8.756 | 1.82× |
| select_shape_xld area | 0.099 | 0.204 | 2.07× |

## 优化记录（原始 → 现在）

| 算子 | 原始 | 现在 | 措施 |
|---|---:|---:|---|
| median circle | 102.5 / 6.87× | 0.976 / 0.10× | circle r=2 改 21 点哨兵 AVX2 网络（原 SSE2 13 点掩膜不准）；r=1 用 5 点十字 AVX2；r≥3 滑窗直方图 |
| median square | 90.4 / 112.9× | 0.698 / 0.80× | 反汇编复刻 HALCON `IPBMedian5x5AVX2`（25 点）；r=1 用 19 比较器 AVX2；r≥3 滑窗直方图；条带边框 |
| laplace | 17.7 / 86.2× | 0.20 / 0.88× | byte+n4 走 SSE2 单遍（16 像素/块），直接 abs+pack |
| fast_threshold | 7.58 / 33.9× | 0.60 / 2.16× | 阈值区域 + 8 连通分量，只保留接触采样行的分量 |
| hysteresis | 44.3 / 9.86× | 8.13 / 1.45× | 3×3 区域膨胀 + 与 Low 区域求交，迭代 MaxLength 次 |
| auto_threshold | 31.7 / 8.76× | 9.27 / 2.48× | 每段 `cv::inRange` + `Region::fromMask` |
| length_xld | 0.175 / 3.57× | 0.092 / 1.87× | 直接遍历 `xData()/yData()` |
| select_shape_xld | 9.54 / 92× | 0.192 / 1.90× | 只计算请求的特征 |

## 结论

- 18 个算子全部在 HALCON 的 **0.10–3.21×**。
- 比 HALCON 快：`median_image circle`（0.10×）、`median_image square`
  （0.80×）、`laplace`（0.98×）、`area_center_xld`（0.42×）、
  `orientation_xld`（0.47×），以及三个近似滤波（DoG/edges_image/Foerstner）。
- 仍 >3×：`hit_or_miss`（3.21×）。
  - **HALCON 用的是 AVX2，不是 AVX-512**：本机 Ryzen 7 5800H 仅支持
    AVX2；反编译 `IPBMedian5x5` 显示运行时按 CPU 分派到
    `IPBMedian5x5AVX2` / `IPBMedian5x5SSE2`。
  - `median_image` 全掩膜/半径已对齐：square r=2 按 `IPBMedian5x5AVX2`
    （RVA 0x17CC980）逐条复刻（25 装入、174 条 `vpminub/vpmaxub`
    = 87 组比较器、32 像素/块）；circle r=2 用 21 点哨兵变体
    （4 个角替换为 2×00 + 2×FF），比 HALCON 的标量 `IPRank` 快 10× 以上；
    r=1 用 19/7 组比较器 AVX2；r≥3 用滑窗直方图。详见
    `doc/MEDIAN_AVX2.md`。
  - `hit_or_miss` 绝对耗时 0.97 ms。
- `diff_of_gauss` / `edges_image` / `points_foerstner` 是近似实现，
  速度不作为精确对拍结论。

## 复现

```bat
cmd /c apps\probe\build_batch2_speed.bat
set PATH=D:\Program Files\MVTec\HALCON-20.11-Steady\bin\x64-win64;...
apps\probe\probe_batch2_speed.exe 13

:: median 全掩膜/半径的正确性 + 分档计时（条带/直方图/哨兵网络）
cmd /c apps\probe\build_median_cases.bat
apps\probe\probe_median_cases.exe 5

:: square r=2 AVX2 内核的逐位对拍 + 分尺寸计时
cmd /c apps\probe\build_median_avx2.bat
apps\probe\probe_median_avx2.exe 15 1024 1024
```
