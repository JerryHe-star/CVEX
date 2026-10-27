# photometric_stereo / derivate_gauss / derivate_vector_field C++ 复刻（HALCON 20.11）

对 HALCON 20.11 `photometric_stereo` 及其配套的 `derivate_gauss`、
`derivate_vector_field` 的独立 C++ 复刻实现。
算法按反编译代码与真实 HALCON 冲激响应标定；OpenCV 仅用于图像 I/O 与
（可选回退的）DCT/DFT，FFTW3f 用于高性能 DCT/DFT（与 HALCON 同后端）。

反编译逐行分析见：
`D:\Repos\ThirdParty\rea\_work\halcon_decomp\final\source\hlib\3d_reconstruction\CIPShapeFrom.photometric_stereo.analysis.md`。

## 依赖

- Visual Studio 2022（MSVC v143，x64）
- OpenCV 4.13 C++（路径写死在 `build.bat`：
  `D:/Repos/Projects/CVEX/ThirdParty/opencv/opencv-4.13.0/build`）
- FFTW3f（默认启用；路径 `D:/ProgramData/Anaconda3/Library`，含 `fftw3f.lib/dll`）
  - FFTW 为 GPL 许可；如需避免，可 `-DPS_USE_FFTW=OFF` 回退到 OpenCV 的 DCT/DFT
    （精度相同，Poisson 会慢约 2 倍）
- OpenMP（MSVC `/openmp`）

## 构建 / 运行

```bat
build.bat
run_example.bat
```

`build.bat` 会配置 CMake、编译 Release，并把 `opencv_world4130.dll`、
`fftw3f.dll` 复制到 exe 旁边。

命令行：

```bat
build\Release\photometric_stereo.exe ^
  --images img1.png img2.png img3.png img4.png ^
  --slants 41.4 42.6 41.7 40.9 ^
  --tilts 6.1 95.0 -176.1 -86.8 ^
  --result all --method poisson ^
  --fftw-plan estimate ^
  --out out\blister --prefix blister
```

- `--result`：`all` / `height_field` / `gradient` / `normalized_gradient` / `albedo`
- `--method`：`poisson` / `fft_cyclic` / `rft_cyclic` / `fft_mirrored` / `rft_mirrored`
- `--domain`：`same,row,col,radius` 或 `distinct,row,col,radius`
  （像素中心按 HALCON 的 `(r+0.5,c+0.5)` 约定）
- `--fftw-plan`：`estimate`（默认，启动快）/ `measure` / `patient`
  （一次性计划搜索，之后同尺寸调用快一个数量级，类似 HALCON 的 `optimize_*`）
- `--threads N`、`--repeat N`、`--preview`
- 输出：`*_height.bin`、`*_grad0.bin`（Row）、`*_grad1.bin`（Col）、`*_albedo.bin`，
  格式与 `halcon_ref` 相同（`PSR1` + int32 W,H,C + float32）

## 复刻的算法要点

- 光照矩阵 `L[i] = (sinθcosφ, sinθsinφ, cosθ)`；
- `cv::SVD` 求伪逆 `M = V·diag(scale/S)·Uᵀ`，一次性预计算；
- `albedo = ||x||`，`Row = +x1/x2`，`Col = -x0/x2`；
- `||x|| < 1e-7` 全零；`|x2|/||x|| ≤ cos75°` 梯度置零；
- 全图 / 相同 domain / 逐像素子集三种模式；
- 高度积分：Poisson（FFTW `REDFT10/REDFT01` + Neumann 特征值 + `1/(4WH)`）、
  FFT/RFT cyclic（整数频率 `u²+v²` + `(W+H)/4π`）、
  mirrored（纯偶镜像 + 左上裁剪）；
- Poisson + height 时，普通梯度输出的最后一行/列会被清零（与 HALCON 一致）；
  normalized 输出从 x 重算，不受影响；
- 高度始终用未归一化梯度积分。

## 与真实 HALCON 20.11 对照

```bash
python compare/compare_with_halcon.py
```

需要 `halcon_ref.exe`（默认指向
`D:\Repos\ThirdParty\rea\_work\photometric_stereo\halcon_ref\halcon_ref.exe`）。
本机实测（默认 `--fftw-plan estimate`，warm 最后一次）：

| 用例 | height max | grad Row/Col max | albedo max | HALCON | C++ |
|---|---|---|---|---|---|
| blister poisson | 2.9e-5 | 1.2e-7 | 0 | 4.5 ms | 5.9 ms |
| blister fft_cyclic | 2.4e-3 | 1.2e-7 | 0 | 41.1 ms | 14.0 ms |
| blister rft_cyclic | 3.6e-3 | 1.2e-7 | 0 | 7.0 ms | 13.3 ms |
| blister fft_mirrored | 2.7e-5 | 1.2e-7 | 0 | 52.9 ms | 58.4 ms |
| blister rft_mirrored | 2.1e-4 | 1.2e-7 | 0 | 24.7 ms | 48.3 ms |
| blister same-domain | 1.2e-5 | 1.8e-7 | — | 6.7 ms | 12.4 ms |
| blister distinct-domain | 1.7e-5 | 1.8e-7 | — | 10.8 ms | 10.7 ms |
| flooring poisson | 1.9e-5 | 3e-8 | 0 | 24.7 ms | 26.6 ms |
| flooring fft_cyclic | 6.9e-4 | 3e-8 | 0 | 97.6 ms | 60.4 ms |
| flooring fft_mirrored | 2.7e-5 | 3e-8 | 0 | 324.1 ms | 229.4 ms |
| braille poisson | 6.1e-5 | 1.2e-7 | 1.2e-7 | 755 ms | 499 ms |
| embossed 5 幅 poisson | 1.9e-5 | 3e-8 | 0 | 479 ms | 547 ms |

精度：gradient/albedo 已达 float32 舍入级（`1e-7` 以下），高度差来自
DCT/FFT 的 float32 求和顺序。

### 关于 `--fftw-plan measure`

HALCON 默认的 FFTW plan 是 `FFTW_ESTIMATE | FFTW_NO_SIMD`，在
1126=2×563、1200=2⁴×3×5² 这类尺寸上非常慢；它需要先调用
`optimize_fft_speed` / `optimize_speed` 做一次性搜索。
本实现提供同样机制：

| 用例 | 默认 estimate | `--fftw-plan measure` | HALCON 优化后 |
|---|---|---|---|
| blister poisson | 5.4–5.9 ms | 6.7 ms（计划 ~1.4 s） | 8.4 ms |
| braille poisson | 499–528 ms | **19.3 ms**（计划 ~12.8 s） | 24–26 ms |
| embossed 5 幅 poisson | 547 ms | **13.6 ms**（计划 ~4.6 s） | 15–17 ms |

即：默认模式与 HALCON 默认同量级；`measure` 模式与 HALCON `optimize_*` 后
同量级甚至略快，但都要付一次性计划搜索成本。

## derivate_gauss / derivate_vector_field 复刻

新增 `deriv_tools.exe`，与 `photometric_stereo.exe` 一起由 `build.bat` 构建。

### 算法要点

两者共用同一套 **像素积分高斯导数** 可分离卷积核：

- 平滑核 `g[n] = Φ((n+0.5)/σ) - Φ((n-0.5)/σ)`，最外侧 tap 吸收
  `[N-0.5, +∞)` 的剩余尾巴：
  `g[±N] = 1 - Φ((N-0.5)/σ)`；
- 一/二/三阶导核分别是 `g` 对 x 的连续导数（差分包络），
  例如 `h[n] = [φ((n+0.5)/σ)-φ((n-0.5)/σ)]/σ`；
- 支撑随阶数增大：`none ≈ ceil(3.1σ)`、`x ≈ 3.46σ`、`xx ≈ 3.83σ`、
  `xxx ≈ 4.19σ`；
- 边界为 `BORDER_REFLECT_101`（不重复边缘像素），float 累加、float 输出；
- 水平方向先按 reflect101 扩成 padded buffer，再用 AVX2 一次算 8 个像素；
  垂直方向直接按行索引向量化。

`derivate_vector_field` 设 `p=Col`、`q=Row`、`x=列`、`y=行`：

- `curl = q_x - p_y`
- `divergence = p_x + q_y`
- `mean_curvature = ((1+q²)p_x - pq(p_y+q_x) + (1+p²)q_y) / (2(1+p²+q²)^{3/2})`
- `gauss_curvature = (p_x q_y - p_y q_x) / (1+p²+q²)²`

`derivate_gauss` 支持 HALCON 的全部主要 component，包括一至三阶偏导、
`gradient/gradient_dir`、`laplace/det`、Hessian 特征值/特征向量、
`mean/gauss/main1/main2_curvature`、`area`、以及
`kitchen_rosenfeld/zuniga_haralick/2nd_ddg/de_saint_venant`。
`gradient_dir` 采用 HALCON 的 `atan2(fx, fy)`；`eigenvec_dir` 取绝对值更大的
特征值，角度为 `π - atan2(λ-fxx, fxy)` 并归一化到 `[0, π)`。

### 用法

```bat
rem derivate_gauss：图像 -> 平均曲率
build\Release\deriv_tools.exe dg ^
  --image blister_back_01.png --sigma 1.0 ^
  --component mean_curvature --out out\blister\mean_curv.bin

rem derivate_vector_field：photometric_stereo 的 Row/Col 梯度 -> 高斯曲率
build\Release\deriv_tools.exe dvf ^
  --row-bin out\blister\blister_grad0.bin ^
  --col-bin out\blister\blister_grad1.bin ^
  --sigma 1.0 --component gauss_curvature ^
  --out out\blister\gauss_curv.bin
```

- `dg` 支持 `--image` 或 `--synth delta|ramp|quad|const|random --size N`
  （`quad` 可用 `--quad a b c` 指定系数）；
- `dvf` 支持 `--row-bin/--col-bin`（PSR1）、`--row-image/--col-image`，
  或 `--synth linear|quad|shear|sphere`；
- `--sigma S [S2]`：第一个是列方向（x），第二个是行方向（y）；
- `--repeat N`、`--threads N`；
- 输出 PSR1（`"PSR1" + int32 W,H,C + float32`）。

### 与真实 HALCON 20.11 对照

```bash
python compare/compare_deriv_with_halcon.py
```

需要 `halcon_deriv_ref.exe`（默认为
`D:\Repos\ThirdParty\rea\_work\photometric_stereo\halcon_ref\halcon_deriv_ref.exe`）。
本机 CPU 为 AMD Ryzen 7 5800H（Zen 3，8C/16T）：有 AVX2/FMA3，
**没有 AVX512**。因此 HALCON 在这台机器上也走 AVX2 路径，两者是同一
指令集层级。

512×512 blister 图（HALCON 多次取最小；本实现小图默认 4 线程）：

| 用例 | 最大误差 | 平均误差 | HALCON | 本实现 | 倍率 |
|---|---|---|---|---|---|
| dg none, σ=1 | 6.1e-5 | 2.6e-6 | 1.16 ms | 0.83 ms | 0.72× |
| dg x, σ=1 | 1.5e-5 | 7.8e-7 | 1.24 ms | 0.89 ms | 0.71× |
| dg mean_curvature, σ=1 | 5.3e-5 | 1.7e-7 | 4.78 ms | 4.79 ms | 1.00× |
| dg none, σ=5 | — | — | 1.65 ms | 1.57 ms | 0.95× |
| dg x, σ=5 | — | — | 1.71 ms | 1.62 ms | 0.95× |
| dg mean_curvature, σ=5 | — | — | 8.41 ms | 8.04 ms | 0.96× |
| dvf curl（真实梯度场） | 1.5e-7 | 1.4e-8 | 1.17 ms | 1.04 ms | 0.89× |
| dvf mean_curvature（真实梯度场） | 1.2e-7 | 5.7e-9 | 1.78 ms | 2.87 ms | 1.61× |
| dvf gauss_curvature（真实梯度场） | 8.9e-8 | 9.3e-10 | 1.52 ms | 2.84 ms | 1.87× |

大图 8192×8192（约 67 MP，float 输出；16 GB 内存）：

| 用例 | HALCON | 本实现 | 倍率 |
|---|---|---|---|
| dg none | 91 ms | 108 ms | 1.18× |
| dg x | 94 ms | 117 ms | 1.24× |
| dvf curl | 239–266 ms | 334–358 ms | ≈1.4× |
| dvf mean_curvature | 481–486 ms | 764 ms | ≈1.6× |
| dvf gauss_curvature | 478–535 ms | 807 ms | ≈1.7× |
| dg mean_curvature | **#6001 Not enough memory** | 约 1.2–1.5 s | — |

- 大图耗时受 CPU 降频/内存带宽影响波动较大，表中取多次测量的代表值；
- HALCON 20.11 在 16 GB 机器上跑 8192² 的 `derivate_gauss mean_curvature`
  会直接报 `HALCON error #6001: Not enough memory available`；本实现可以完成。

复现：`python compare/benchmark_deriv_vs_halcon.py`。
可分离滤波是内存带宽受限的：小图默认 `min(核数, 4)`，≥32 MP 默认
`min(核数, 8)`；需要时可 `--threads N` 覆盖（线程过多反而更慢）。

合成冲激/二次曲面上的 pure derivative 与 HALCON 差异为 float32 舍入级
（δ 冲激响应逐位相同）；真实图像上 derived component 的大值像素相对误差
约 `1e-4`，来自 float 求和顺序与梯度除法放大。

### 已知限制

- `eigenvec_dir` 在 Hessian 近退化（`|λ1|≈|λ2|`）处对舍入敏感，
  与 HALCON 的角度差可达 `1e-3` rad。
- `derivate_vector_field` 目前比 HALCON 慢约 1.4–1.9×。本机两者都只能用
  AVX2（CPU 无 AVX512），差距来自 HALCON 对两通道/多趟滤波的调度与缓存
  优化，而不是指令集层级；仍为同一数量级。
- 多通道 `derivate_gauss` 逐通道处理并保持通道数；CLI 的 PSR1 对照目前
  输出单通道。

## 已知差异 / 限制

- FFTW 的 r2r DCT 计划在不同尺寸上的最优策略差异很大；`estimate` 在
  非 2 的幂尺寸上会慢，建议对这些尺寸用 `--fftw-plan measure` 并复用进程
  （或把结果缓存到长期进程）。
- `fft_mirrored/rft_mirrored` 使用复数 FFT（2W×2H），未做 r2c 优化；
  比 HALCON 的 rft 路径慢约 1.1–2×。
- 浮点求和顺序与 HALCON 不同，数值差在 `1e-7`（gradient/albedo）到
  `1e-3`（fft_cyclic 高度）之间。
