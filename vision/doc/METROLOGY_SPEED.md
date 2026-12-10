# 2D Metrology 速度对比（本实现 vs HALCON 20.11）

> 2026-12-08。对象是刚实现的 10 个 metrology model 算子。
> 测试脚本：[`tests/bench_cli.cpp`](../tests/bench_cli.cpp) 的
> `bench --op metrology`；HALCON 侧：
> [`apps/probe/probe_metrology_speed.cpp`](../apps/probe/probe_metrology_speed.cpp)。

## 1. 环境

| 项 | 值 |
|---|---|
| CPU | AMD Ryzen 7 5800H（8C/16T，3.2 GHz） |
| OS | Windows 11 专业版 10.0.26300 |
| 编译器 | VS2022 17.14，`/O2 /arch:AVX2` |
| 构建 | Release |
| HALCON | 20.11.1.0（`halconcpp.lib`，单线程） |
| 线程 | 两个程序都固定到 CPU 0（`SetThreadAffinityMask`） |

## 2. 方法

- 使用同一组 128×128 抗锯齿测试图（`tests/data/metrology/*.png`）。
- 每个形状单独建模型、单独 apply；参数与回归测试完全一致：

| 形状 | 测量区域数 | MeasureLength1 | MeasureLength2 | Sigma | Threshold |
|---|---:|---:|---:|---:|---:|
| circle | 12 / 100 | 10 | 3 | 1 | 30 |
| rectangle2 | 16 / 100 | 8 | 3 | 1 | 30 |
| ellipse | 16 / 100 | 5 | 3 | 1 | 30 |
| line | 12 / 100 | 10 | 3 | 1 | 30 |

- 每个阶段单独计时：
  - `create+add`：create_model + set_image_size + add_object（不含 clear）；
  - `apply`：`apply_metrology_model`；
  - `result`：`get_metrology_object_result(all_param)`；
  - `contour`：`get_metrology_object_result_contour(resolution=1.5)`。
- 每个进程内先 warmup 5 次，再跑 500 次（N=12/16）或 200 次（N=100），
  取中位数；整个进程重复 5 次，再取中位数。
- “full”= 四阶段中位数之和，代表单对象完整流程。

复现命令：

```bat
rem 本实现（N=12/16 用默认每形状数量）
build\bin\Release\vision_tests.exe bench --op metrology --iters 500
rem 本实现 N=100
build\bin\Release\vision_tests.exe bench --op metrology --iters 200 --measures 100

rem HALCON（每个形状一条命令）
apps\probe\build_metrology_speed.bat
apps\probe\probe_metrology_speed.exe tests\data\metrology\circle.png ^
    circle 64.3 63.6 20.4 12 10 3 1 30 500
```

## 3. 结果（N=12/16，默认规模）

单位：ms/次。

| 形状 | 阶段 | 本实现 | HALCON | HALCON/本实现 |
|---|---|---:|---:|---:|
| circle | create+add | 0.0010 | 0.0115 | 11.5× |
| | apply | 0.0230 | 0.0436 | 1.90× |
| | result | <0.0005 | 0.0007 | — |
| | contour | 0.0030 | 0.0013 | 0.43× |
| | **full** | **0.0270** | **0.0571** | **2.11×** |
| rect | create+add | 0.0010 | 0.0128 | 12.8× |
| | apply | 0.0260 | 0.0135 | 0.52× |
| | result | <0.0005 | 0.0008 | — |
| | contour | 0.0030 | 0.0014 | 0.47× |
| | **full** | **0.0300** | **0.0285** | **0.95×** |
| ellipse | create+add | 0.0010 | 0.0375 | 37.5× |
| | apply | 0.0190 | 1.3039 | 68.6× |
| | result | <0.0005 | 0.0008 | — |
| | contour | 0.0090 | 0.0081 | 0.90× |
| | **full** | **0.0290** | **1.3503** | **46.6×** |
| line | create+add | 0.0010 | 0.0113 | 11.3× |
| | apply | 0.0220 | 0.0099 | 0.45× |
| | result | <0.0005 | 0.0008 | — |
| | contour | 0.0010 | 0.0008 | 0.80× |
| | **full** | **0.0240** | **0.0228** | **0.95×** |

## 4. 结果（N=100，大模型）

| 形状 | 阶段 | 本实现 | HALCON | HALCON/本实现 |
|---|---|---:|---:|---:|
| circle | create+add | 0.0030 | 0.0882 | 29.4× |
| | apply | 0.1600 | 0.1188 | 0.74× |
| | contour | 0.0030 | 0.0013 | 0.43× |
| | **full** | **0.1660** | **0.2090** | **1.26×** |
| rect | create+add | 0.0040 | 0.0697 | 17.4× |
| | apply | 0.1380 | 0.0765 | 0.55× |
| | contour | 0.0030 | 0.0015 | 0.50× |
| | **full** | **0.1450** | **0.1485** | **1.02×** |
| ellipse | create+add | 0.0050 | 0.1035 | 20.7× |
| | apply | 0.1000 | 5.5403 | 55.4× |
| | contour | 0.0080 | 0.0081 | 1.01× |
| | **full** | **0.1130** | **5.6528** | **50.0×** |
| line | create+add | 0.0020 | 0.0915 | 45.8× |
| | apply | 0.1570 | 0.0788 | 0.50× |
| | contour | 0.0010 | 0.0009 | 0.90× |
| | **full** | **0.1600** | **0.1722** | **1.08×** |

## 5. 分析

1. **模型构建（create+add）本实现快 11–46×。**
   HALCON 每次 create 都要分配/初始化 handle 数据库对象，add 还要预计算
   measure 表；本实现只是 `std::vector` + 几何参数，所以固定开销极低。
   对“每次新建模型”的批处理场景，本实现优势明显。

2. **简单形状的 apply：除 circle 小模型外，HALCON 的 1D measure 提取更快
   1.3–2.2×。**
   HALCON 在 add 阶段预计算采样坐标/插值权重，运行时用高度优化（含 SIMD）
   的 profile 生成；本实现每次 apply 现场计算坐标并用标量双线性采样，
   单测量区域约 1.5–2.0 µs，HALCON 约 0.8–1.2 µs。
   本实现的固定开销更低，所以 circle 在 N=12 时反而更快（0.023 vs
   0.044 ms）；N=100 时 HALCON 的每区域吞吐优势体现出来（0.119 vs
   0.160 ms）。

3. **椭圆：本实现快 50× 左右。**
   HALCON 的椭圆拟合走 RANSAC（5 点最小样本 + 迭代），在干净图像上仍需
   1.3 ms（N=16）/5.5 ms（N=100）；本实现先用全部点做确定性二次曲线拟合，
   score 达到 `min_score` 就直接采用，apply 只需 0.019–0.100 ms。
   这是**算法取舍**：干净/完整椭圆极快，强遮挡/多实例场景的鲁棒性不如
   HALCON 的完整 RANSAC。

4. **result 查询两边都在 1 µs 量级。**
   本实现的 result 是读缓存 vector，通常 <0.5 µs；HALCON 约 0.7–1.0 µs。

5. **结果轮廓：本实现 circle/rect 慢约 2×。**
   本实现每次调用重新分配/生成点列；HALCON 的结果轮廓生成更轻。
   椭圆（自适应 117 点）和 line 两边接近；这部分通常只调用一次，影响小。

6. **完整流程（full）**：
   - circle、ellipse：本实现明显更快（2.1×、46×）；
   - rect、line：默认规模与 HALCON 基本持平（本实现慢约 5%），N=100 时
     本实现略快（1.02×–1.08×）；
   - N=100 时四种形状 full 都不慢于 HALCON（1.02×–50×）。

## 6. 结论与后续

- 对“建模型 + 跑一次 + 取结果”的典型调用，circle/ellipse 场景本实现
  明显更快（2.1×、46×），rect/line 基本持平；单看 apply 阶段，简单形状
  除 circle 小模型外约慢 1.3–2.2×。
- 若后续要继续压缩简单形状 apply：
  1. 在 add 阶段预计算每个测量区域的采样坐标/插值权重（HALCON 的做法）；
  2. profile 生成改 float/SIMD，批量处理多个测量区域；
  3. 复用 profile/响应/内点 vector，避免每次 apply 分配。
- 若更看重强遮挡/多实例鲁棒性，可把椭圆/圆/矩形的 RANSAC 做成可选
  （`max_num_iterations` 控制），在“快速确定性拟合”和“完整 RANSAC”之间切换。

> 注：以上是单机单次测量结果，CPU 频率/后台负载会带来 ±10% 波动；
> HALCON 结果受版本、license 与内部线程设置影响。对比的是**默认行为**，
> 不是逐位等价实现的上限。
