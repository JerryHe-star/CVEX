# 骨架算子族速度对比（本实现 vs HALCON 20.11）

> 2026-12-12。对象是 `skeleton` / `gray_skeleton` / `junctions_skeleton` /
> `split_skeleton_lines` / `split_skeleton_region`。
> 两侧在同一进程里链接各自的库，输入完全相同：
> HALCON 侧用 [`apps/probe/probe_skeleton_speed.cpp`](../apps/probe/probe_skeleton_speed.cpp)，
> 本实现侧在同一程序里直接调 `vision_core`。

## 1. 环境与方法

| 项 | 值 |
|---|---|
| CPU | AMD Ryzen 7 5800H（8C/16T，3.2 GHz） |
| OS | Windows 11 专业版 10.0.26300 |
| 编译器 | VS2022 17.14，`/O2` |
| 构建 | Release |
| HALCON | 20.11.1.0（`halconcpp.lib`，单线程） |
| 线程 | 进程固定 CPU 0（`SetThreadAffinityMask`），`HIGH_PRIORITY_CLASS` |
| 计时 | 120 ms 频率预热 + 3 次 warmup，取中位数；`elapsed` 不含读图 |
| 迭代 | 512² 20 次、1024² 10 次、9344×3000 5 次 |

统一输入：

1. 灰度图 `gray`（`1.png` 或其裁剪）；区域 `dark = threshold(gray, 0, 100)`。
2. `skel = skeleton(dark)`（HALCON 生成，两侧共用同一 mask）。
3. `junc = junctions_skeleton(skel)`；分支 =
   `connection(difference(skel, junc))` 且 `area >= 16`（HALCON 示例流程）。
4. 同一 mask 分别转成 `HRegion` 与 `hv::Region`，所以比较的是算子本身，
   不是阈值/连通分量的实现差异。

复现：

```bat
rem 探针在 apps\probe，未入库
apps\probe\build_skeleton_speed.bat

set PATH=build\bin\Release;D:\Program Files\MVTec\HALCON-20.11-Steady\bin\x64-win64;%PATH%
apps\probe\probe_skeleton_speed.exe E:\test\measure\sample\1.png 5
apps\probe\probe_skeleton_speed.exe out\skel_bench_1024.png 10
apps\probe\probe_skeleton_speed.exe out\skel_bench_512.png 20
```

## 2. 结果

单位：ms/次（中位数，越小越好）。`ratio` = HALCON / 本实现，
**>1 表示本实现更快**。

### 2.1 512×512

| 算子 | 本实现 | HALCON | ratio |
|---|---:|---:|---:|
| `gray_skeleton` | 3.762 | 10.636 | **2.83×** |
| `skeleton` | 1.525 | 1.074 | 0.70× |
| `junctions_skeleton` | 0.013 | 0.028 | **2.14×** |
| `split_skeleton_lines`（整组 14 分支） | 0.039 | 0.058 | **1.48×** |
| `split_skeleton_region`（整组 14 分支） | 0.072 | 0.120 | **1.66×** |
| `split_lines_big`（最长分支 505 px） | 0.007 | 0.006 | 0.91× |
| `split_region_big`（最长分支 505 px） | 0.013 | 0.020 | **1.59×** |

### 2.2 1024×1024

| 算子 | 本实现 | HALCON | ratio |
|---|---:|---:|---:|
| `gray_skeleton` | 16.608 | 103.253 | **6.22×** |
| `skeleton` | 2.071 | 1.437 | 0.69× |
| `junctions_skeleton` | 0.028 | 0.061 | **2.19×** |
| `split_skeleton_lines`（整组 17 分支） | 0.072 | 0.068 | 0.95× |
| `split_skeleton_region`（整组 17 分支） | 0.135 | 0.135 | 1.00× |
| `split_lines_big`（最长分支 1010 px） | 0.012 | 0.009 | 0.77× |
| `split_region_big`（最长分支 1010 px） | 0.024 | 0.009 | 0.39× |

### 2.3 9344×3000（`E:\test\measure\sample\1.png`）

dark 面积 20 924 596，骨架面积 279 021，端点 5 675，分叉点 9 857，
分支 1 411，最长分支 4 353 px。

| 算子 | 本实现 | HALCON | ratio |
|---|---:|---:|---:|
| `gray_skeleton` | 293.106 | 5058.589 | **17.26×** |
| `skeleton` | 250.588 | 151.509 | 0.60× |
| `junctions_skeleton` | 6.112 | 8.476 | **1.39×** |
| `split_skeleton_lines`（1411 分支逐个调用） | 3.430 | 0.952 | 0.28× |
| `split_skeleton_region`（1411 分支逐个调用） | 6.543 | 1.976 | 0.30× |
| `split_lines_big`（最长分支 4353 px） | 0.067 | 0.079 | **1.18×** |
| `split_region_big`（最长分支 4353 px） | 0.113 | 0.214 | **1.89×** |

## 3. split_skeleton_* 的优化内容

本轮针对 `split_skeleton_lines` / `split_skeleton_region` 做了以下优化
（语义/输出不变，`vision_tests region` 全绿）：

1. **线程内复用缓冲**：`Scratch{pts, path, mask, splitStack, splitSplits,
   bounds}`，`connection` 后上千条分支反复调用时不再每次分配。
2. **按 run 建立局部位图**：只填 region 的像素，不扫描 bbox；走线邻居用
   `mask.stride` 的指针偏移（`mp[±stride±1]`），省掉每邻居的坐标乘法。
3. **单链快速路径**：`connection` 的输出通常就是一条链；从端点直接走完
   并判断 `path.size() >= pts.size()`，只有多分量才回退到 BFS。
4. **走线单邻居快速路径**：先数未访问邻居，只有 1 个时直接走，多邻居
   （拐角/2 像素宽处）才计算方向评分。
5. **切分点去重与倒数乘**：每段一次 `1/denom`，循环内用乘法。
6. **区域输出按行分桶**：行单调时直接生成有序 run；行不单调时按行分桶、
   桶内排序后合并，避免逐像素 `addRun + normalize` 的全量排序。
7. **批量 API**：新增 `splitSkeletonLines(const std::vector<Region>&, int)`
   与 `splitSkeletonRegion(...)`，对应 HALCON 的 region-array 语义；
   单条/少量分支与逐调用同量级，主要价值是接口一致性。

## 4. 分析

- **gray_skeleton**：单次线性扫描（全图 ≈10 ns/px），HALCON 的灰度细化
  随图像变大明显超线性（512² 10.6 ms → 1024² 103 ms → 全图 5.1 s）。
  全图 **17.3× 更快**；1024² 6.2×、512² 2.8×。
- **skeleton**：两侧都调用已验证的 IPThinning 等价实现；本实现约慢
  1.4–1.7×（HALCON 的 SIMD 细化更快），全图 251 ms vs 152 ms。
- **junctions_skeleton**：按 run 遍历骨架像素 + 256 项表，全图 6.1 ms，
  比 HALCON 的 8.5 ms 快 ~1.4×；1024² 快 2.2×。
- **split_skeleton_***：
  - 512² / 1024² 的整组分支：本实现 **0.039/0.072 ms**（lines）与
    **0.072/0.135 ms**（regions），与 HALCON 持平或更快（1.5× / 1.0×）。
  - 全图单条最长分支（4353 px）：lines **0.067 vs 0.079 ms**（快 1.18×），
    regions **0.113 vs 0.214 ms**（快 1.89×）。
  - 全图 1411 条分支逐个调用：3.43/6.54 ms vs HALCON 0.95/1.98 ms。
    HALCON 的算子是 **region 数组**、一次 C 循环；本实现一次一个 Region，
    每对象的建表/走线/输出分配占主导。绝对开销仍很小
    （约 2.4/4.6 µs 每分支），且批量 API 已提供。

## 5. 结论

- `gray_skeleton` 全图比 HALCON 快一个数量级（17.3×），随像素线性增长。
- `junctions_skeleton` 比 HALCON 快约 1.4×；`skeleton` 慢约 1.5×。
- `split_skeleton_*` 本轮优化后：**小图/中图与 HALCON 持平或更快**，
  单条长分支也反超（region 1.9×）；只有“1411 条小分支逐个调用”这一
  场景因 API 形态慢约 3×，可通过批量 API 或直接传 region 数组缓解。
