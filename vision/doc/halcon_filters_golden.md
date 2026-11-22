# HALCON 20.11：binomial_filter / gauss_filter / smooth_image / dyn_threshold

> 证据等级：【探针】= 本机 HALCON 20.11 XL 实测，工具
> `rea/_work/rt_probe/probe_filters.cpp`（`build_probe_filters.bat`）。
> golden：`rea/_work/rt_probe/filters_golden.txt`，副本在
> `tests/data/filters_golden.txt`。

## 1. 参数与错误码【探针】

| 算子 | 参数 | 合法值 / 错误 |
|---|---|---|
| `binomial_filter` | `MaskWidth`, `MaskHeight` | 奇数；偶数 → **1301**（4×4 实测） |
| `gauss_filter` | `Size` | 3/5/7/9/**11**；4 → **3022**，15/17 → **3022**（上限 11） |
| `smooth_image` | 模式 / σ | 实际签名是 **`(Image, ImageSmooth, Mode, Sigma)`**（文档顺序反了）；`gauss`/`deriche1`/`deriche2` 可用，`mean`/`lanser1`/`lanser2`/`median` → **1301**；σ=0 → **1201** |
| `dyn_threshold` | `Offset`, `LightDark` | `light`/`dark`/`equal`/`not_equal`；其他 → **1302**；第二个输入给 region → **9003**；两图尺寸不同 → **1201** |
| `gen_contour_region_xld` | `Mode` | **已实现**（`center` / `border` / `border_holes`，见 `src/region/contour.*`） |

## 2. dyn_threshold 语义【探针 + 回归】

`Image` 与 `ImageMean` 逐像素比较（12×6 图，mean 与 image 差 −3..+3）：

| LightDark | 判据 |
|---|---|
| `light` | `Image - Mean >= Offset` |
| `dark` | `Image - Mean <= -Offset` |
| `equal` | `|Image - Mean| <= Offset` |
| `not_equal` | `|Image - Mean| > Offset` |

注意 **`>=`/`<=`** 不是严格不等：Offset=0 时 `diff==0` 的像素同时属于
`light` 和 `dark`（探针直接观测到两幅 region 在该像素上重叠）。
已实现：`src/region/dyn_threshold.*`，golden 12 组 + 2 条错误路径全过。

## 3. 卷积核的整数细节

### 3.1 binomial_filter：已闭环并实现

反编译（`CIPBinomial.c:1906` 等）给出基本运算：

```c
tmp[y][x] = I[y-1][x] + 2*I[y][x] + I[y+1][x];              // 纵向，不取整
out[y][x] = (tmp[y][x-1] + 2*tmp[y][x] + tmp[y][x+1] + 8) >> 4;   // 横向，一次取整
```

即 **(k−1)/2 遍 3×3 平滑**，边界 **镜像（reflect-101）**。
用 9×9 冲激响应验证：k=3/5/7/9/11/15 全部 81/81 与 HALCON 相同
（`_work/rt_probe/fit_binom8.py`）。
实现：`src/filter/binomial_filter.{h,cpp}`（byte，正方形掩膜）；
golden 回归 6 组 + 1 条错误路径。

矩形掩膜（如 5×3）的 pass 组合尚未验证，当前抛 `invalid_argument`。

### 3.2 gauss_filter：Size 3/5/7 已实现，9/11 核已知、边界规则未定

冲激回归（`_work/rt_probe/fit_gauss2.py`、`fit_gauss_big.py`）：

| Size | 核（和） | 舍入 | 9×9 冲激验证 |
|---|---|---|---|
| 3 | `[53,153,53]`（259） | 两遍截断 | **81/81** |
| 5 | `[20,61,92,61,20]`（254） | 四舍五入 | **81/81** |
| 7 | `[14,28,52,63,52,28,14]`（251） | 四舍五入 | **81/81** |
| 9 | `[9,15,30,44,50,44,30,15,9]`（246） | 四舍五入 | 20/81 差（边界） |
| 11 | `[7,12,20,29,36,40,36,29,20,12,7]`（248） | 四舍五入 | **4/81 差**（边界） |

Size 9/11 的核是用 **17×17 冲激**（核不触边）拟合的，自身 0 误差；放回 9×9
冲激后出现 20/4 个边界格差异 → 剩下的只是边界复制规则（mirror 与
mirror-100 都不完全对），读 `CIPGauss.c` 的边界分支即可收尾。

实现：`src/filter/gauss_filter.{h,cpp}`（byte；Size 3/5/7）。

### 3.3 smooth_image：未实现

`smooth_image` 的 `gauss/deriche1/deriche2` 冲激响应已 dump
（`filters_golden.txt` 的 `SMOOTH2` 段），可作实现后的 golden。
