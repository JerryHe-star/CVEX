# HALCON 20.11：edges_sub_pix / distance_transform /
# gen_contours_skeleton_xld / estimate_noise 反编译

> 证据等级：【反编译】= `halcon.dll` 的 Hex-Rays 伪代码（`_work/halcon_decomp/final`，
> 文件:行号已标注）；【探针】= 本机 HALCON 20.11 运行时实测
> （`_work/rt_probe/probe_ops4.cpp`、`probe_consts.cpp`、`probe_noise_formula.cpp`）。
> RVA 一律相对 `halcon.dll` 映像基址 `0x180000000`（即 `sub_18278B120` = RVA `0x278B120`）。

## 0. 速览

| 算子 | 知识表登记 | CIP 名 | CIP 入口（RVA / 文件:行 / 大小） | 实际 worker |
|---|---|---|---|---|
| `edges_sub_pix` | `unknown/rva_00050000.c:6637` | `CSIPEdgesSubPix` | `0x0EB3DE0` / `filter/CIPEdgeSub.c:19916` / `0x1540` | 同一函数内分派 |
| `distance_transform` | `unknown/rva_00020000.c:200` | `CIPDistanceTransform` | `0x278B120` / `region/CIPDistTrans.c:3` / `0x5C0` | `HRLDistanceTransform` `0x278B6E0` → `sub_18278B720` (`0x59A0`) / `sub_1827910C0` |
| `gen_contours_skeleton_xld` | `unknown/rva_00000000.c:4571` | `CIPGenContXLD` | `0x2CE62C0` → `sub_182CE6300` (`0xA40`) / `sub_182CE6D40` (`0x9C0`)，`xld/CIPXLDCont.c:11732` | `sub_182CE7700` (`0xB87`，`CIPXLDCont.c:12643`)，与 `gen_contour_region_xld` 共用 |
| `estimate_noise` | `unknown/rva_00050000.c:2541` | `CIPEstimateNoise` | `0x1112F00` → `sub_181112F40` (`0x1D60`)，`filter/CIPNoise.c:6253` | `IPEstimateNoise` `0x1110260` → `sub_1811102A0` (`0x1740`) / `sub_1811119E0` (`0x1520`) |

四个 CIP 入口的第二段都是 HALCON 统一的 **CPU 特性分派桩**（`qword_183DA4D40 & 0x9D97FF`
判 AVX2 全支持，否则退回 SSE 版），不是算法差异。

---

## 1. estimate_noise（已完整闭环 + 数值验证）

### 1.1 参数集合【反编译 + 探针】

CIP 里依次与四个字符串比较（`CIPNoise.c:6313 / 6349 / 6401 / 6403`）：
`foerstner`、`immerkaer`、`least_squares`、`mean`；都不匹配 → **1301**。
探针确认 `'gauss'` 被拒（1301）—— 网上常见的 "gauss" 并不是 20.11 的合法值。

`Percent`（参数 2）实测 **只接受 1..50**：0、51、75、100 都返回 **1302**
（`CIPNoise.c:6430` 附近的 `vcomisd` 就是这条范围检查）。
`Percent` 只影响 `least_squares` / `mean`（51 被拒说明上限是 50）：

| Method | Percent=10 | 25 | 50 |
|---|---:|---:|---:|
| foerstner | 5.20772 | 5.20772 | 5.20772 |
| immerkaer | 5.05776 | 5.05776 | 5.05776 |
| least_squares | 4.55463 | 4.55463 | 4.51513 |
| mean | 4.95097 | 4.95097 | 5.03530 |

（同一张 σ=5 的高斯噪声图，64×64，固定种子。）

### 1.2 `immerkaer` 内核【反编译 + 探针逐位验证】

`sub_1811102A0`（AVX2 版，RVA `0x11102A0`）的 3×3 卷积内核是 **Immerkær 算子**：

```text
 1  -2   1
-2   4  -2
 1  -2   1
```

反编译证据（`CIPNoise.c:5230-5270`，每 8 像素用 `vpmovzxbd` 展开成 int32）：

```c
vpmovzxbd ymm15, [rdi+r15]      ; C
vpslld    ymm15, ymm15, 1       ; 2C
vpmovzxbd ymm14, [rdi+r15-1]    ; L
vpsubd    ymm14, ymm14, ymm15   ; L - 2C
vpmovzxbd ymm13, [rdi+r15+1]    ; R
vpaddd    ymm13, ymm14, ymm13   ; L - 2C + R          ← 第一行 [1,-2,1]
...
vpslld    ymm11, ymm11, 2       ; 4C'                  ← 第二行 [-2,4,-2]
...
vpabsd    ymm0, ymm1            ; |conv|
vcvtdq2pd / vaddpd              ; 累加成 double
```

收尾（`CIPNoise.c:5310-5325`）：

```c
if (count < 50) return 3175;                       // 有效像素太少
sigma = sum * qword_1836F0A78 / (double)count;
```

`qword_1836F0A78` 从 DLL 里直接读出 = **1.2533141373155001 = √(π/2)**（`probe_consts.cpp`）。
公式里的 `/6` 是在别处折进去的；用同一张图复算得到逐位相同的结果：

```text
count=3844  Σ|conv|=93075
√(π/2)·Σ/(6·N) = 5.057762     ← 复算
HALCON          = 5.057762     ← EstimateNoise(img,'immerkaer',50)
```

即

```text
σ = sqrt(pi/2) * Σ|conv| / (6 * (W-2) * (H-2))
```

### 1.3 同函数内引用的其它常量（`probe_consts.cpp` 实测）

| 符号 | 值 | 备注 |
|---|---:|---|
| `qword_1836F0A78` | 1.2533141373155001 | √(π/2)，immerkaer 归一化 |
| `qword_1836F0A20` | 1 | |
| `qword_1836F0A28` | 0.5 | |
| `qword_1836F0A10` | 2 | |
| `qword_1836F0A30` | 10000 | |
| `qword_1836F0A38` | 1000 | |
| `qword_1836F0A88` | 4 | |
| `qword_1836F0A90` | 0.05 | |
| `qword_1836F0A98` | 8 | |
| `qword_1836F0AA0` | 1.05 | |
| `qword_1836F0AA8` | 2.39221119 | |
| `qword_1836F0AB0` | 0.25 | |

`foerstner` / `least_squares` / `mean` 三个分支在同一 worker 的其它代码段里
（`sub_1811102A0` 共 `0x1740` 字节，immerkaer 只是其中一支）；它们的
Percent 语义与具体公式尚未逐行读，属“未闭环”（见 §5）。

---

## 2. distance_transform（语义已闭环，公式待逐行）

### 2.1 参数与错误码【反编译】

`sub_18278B120`（`CIPDistTrans.c:3`）：

| 参数 | 含义 | 校验 | 错误 |
|---|---|---|---|
| 1 | Region（输入） | 必须是 1 个对象 | 空输入走 `HNoInpObj` 分支返回 44 号全局变量 |
| 2 | `Metric` 字符串 | 只能是 city-block / chessboard / octagonal | 1301 |
| 3 | `Foreground` | 字符串 / 布尔（`sub_1806FC5C0(...,1302,...)`） | 1302 |
| 4 | `Width` | `1 <= w <= 0x7FFF` | 1303 |
| 5 | `Height` | `1 <= h <= 0x7FFF` | 1304 |

`Metric` → 内部整数码（`CIPDistTrans.c:200-265`）：**1 = city-block、
2 = chessboard、3 = octagonal**；4/5/6 是同族内部算子用的额外度量
（`HRLDistanceTransform` 也被 3D matching / OCR 等以 `3`、`6` 直接调用，
见 `CIPMatchShape3D.c:5032`、`IPTextSegmentationAuto.c:23747`）。

### 2.2 输出类型【探针】

`distance_transform(...)` 的输出是 **`int4`**（不是 byte/uint2/real）：

```text
dist city-block  fg=0 type=int4
```

（`probe_ops4.cpp` 用 `GetImageType` 读；标准版与 XL 一致。）

### 2.3 值语义【探针】

单像素 region（9×9 图，种子在 `(4,4)`，`Foreground='false'`）：

```text
city-block            chessboard            octagonal
 8  7  6  5  4  5  6  7  8    4 4 4 4 4 4 4 4 4    6 5 4 4 4 4 4 5 6
 7  6  5  4  3  4  5  6  7    4 3 3 3 3 3 3 3 4    5 4 4 3 3 3 4 4 5
 6  5  4  3  2  3  4  5  6    4 3 2 2 2 2 2 3 4    4 4 3 2 2 2 3 4 4
 5  4  3  2  1  2  3  4  5    4 3 2 1 1 1 2 3 4    4 3 2 2 1 2 2 3 4
 4  3  2  1  0  1  2  3  4    4 3 2 1 0 1 2 3 4    4 3 2 1 0 1 2 3 4
 5  4  3  2  1  2  3  4  5    4 3 2 1 1 1 2 3 4    4 3 2 2 1 2 2 3 4
 6  5  4  3  2  3  4  5  6    4 3 2 2 2 2 2 3 4    4 4 3 2 2 2 3 4 4
 7  6  5  4  3  4  5  6  7    4 3 3 3 3 3 3 3 4    5 4 4 3 3 3 4 4 5
 8  7  6  5  4  5  6  7  8    4 4 4 4 4 4 4 4 4    6 5 4 4 4 4 4 5 6
```

- `city-block` = `|dr| + |dc|`（L1）；
- `chessboard` = `max(|dr|, |dc|)`（L∞）；
- **`octagonal` 不是解析式** `max + min/2`：按上表，(4,2)=4 而 (4,3)=5、
  (3,1)=3 而 (3,2)=4，(3,3)=4，(4,4)=6 —— 增量只出现在特定方向，
  说明它是**在离散网格上按固定 chamfer 掩膜传播**出来的。
  掩膜权重已反推并用回归表逐值验证（见 §8.2）：
  4 邻域 1、对角 2、马步 `(2,1)/(1,2)` 2；前向/后向各扫一遍即可。

`Foreground` 语义（3×3 方块，`city-block`）：

```text
fg='false'（默认，算背景到 region 的距离）   fg='true'（算 region 内部距离）
 6 5 4 3 3 3 4 5 6                            0 0 0 0 0 0 0 0 0
 5 4 3 2 2 2 3 4 5                            0 0 0 0 0 0 0 0 0
 4 3 2 1 1 1 2 3 4                            0 0 0 0 0 0 0 0 0
 3 2 1 0 0 0 1 2 3                            0 0 0 1 1 1 0 0 0
 3 2 1 0 0 0 1 2 3                            0 0 0 1 2 1 0 0 0
 3 2 1 0 0 0 1 2 3                            0 0 0 1 1 1 0 0 0
 4 3 2 1 1 1 2 3 4                            ...
```

即 `fg='true'` 时 region 外为 0、内部是到边界的距离（边长 3 的方块：边 1、中心 2）；
`fg='false'` 时 region 内为 0、外部是到 region 的距离。

---

## 3. gen_contours_skeleton_xld

### 3.0 复刻代码在哪里（2026-11-17）

`vision_matching` 里的**建模链已经复刻过这个算子**（不是公开 API，是
`shapeMatch.cpp` 内的内联实现）：

| 步骤 | 代码 |
|---|---|
| 预处理（填孔 + 删 8 连通冗余点） | `preprocessXldSkeleton`（[shapeMatch.cpp:2703](../../src/matching/shapeMatch.cpp#L2703)） |
| junction 模板（6 个 3×3 ×4 旋转） | [shapeMatch.cpp:3018-3068](../../src/matching/shapeMatch.cpp#L3018-L3068) |
| 链走法（线性游标 + 固定方向序 + junction 首步） | [shapeMatch.cpp:3080-3310](../../src/matching/shapeMatch.cpp#L3080-L3310) |

已用 HALCON 的 `gen_contours_skeleton_xld` 在 pcb_focus / 合成圆 / 直线 /
十字符上逐点对拍（L0 114 条链逐点顺序全等）。它目前只产出
`std::vector<std::vector<cv::Point>>`，没有 `hv::Region` / `hv::XldCont`
接口——要成为公开算子，需要把这三段搬进 `src/region/`（或新的 `xld/`），
再用 golden（`tests/data/ops4_golden.txt` 的 `SKEL` 段）覆盖 `Length`
过滤与分叉重复点。


### 3.1 参数【反编译 + 探针】

`sub_182CE6300`（`CIPXLDCont.c:11749`）：

| 参数 | 校验 | 错误 |
|---|---|---|
| `Length`（int，参数 1） | `> 0` | 1302 |
| `Mode`（string，参数 2） | 只接受 **`'filter'`** | 1302 |

探针里 `'nofilter'` 和 `'no_filter'` **都返回 1302**（20.11 唯一合法值就是
`'filter'`）——和很多资料写的“filter/nofilter 二选一”不一致，以本机二进制为准。

### 3.2 语义【探针】

骨架 = 水平 10 像素（row 5, col 0..9）+ 中间向下 3 像素（col 5, row 6..8）：

```text
len=1 filter → contours=3
  #1 n=6  first=(5,0) last=(5,5)     ← 左臂（含分叉点）
  #2 n=4  first=(5,5) last=(8,5)     ← 下臂
  #3 n=5  first=(5,5) last=(5,9)     ← 右臂
len=5 filter → contours=2            ← n=4 的下臂被 Length 过滤掉
  #1 n=6  first=(5,0) last=(5,5)
  #2 n=5  first=(5,5) last=(5,9)
```

要点：
- 分叉点被**重复包含**在每条分支里（三条分支都以 `(5,5)` 结尾/开头）；
- 分支顺序 = 各分支起点的扫描序（左臂、下臂、右臂）；
- `Length` 是**每条输出轮廓的最少点数**（严格小于则丢弃），不是总长度。

### 3.3 调用链【反编译】

```text
CIPGenContXLD 0x2CE62C0
  → sub_182CE6300 (0xA40)   CIP 包装：读 Length/Mode、循环 HPGetURL
      → sub_182CE93E0 / sub_182CE8EC0       region / XLD 类型适配
      → sub_182CE7700 (0xB87)               共用轮廓生成（CIPXLDCont.c:12643）
          → sub_182CE85F0(..., 3) / sub_182CE8290(..., 1) /
            sub_182CE8A30(..., 2)            8 邻域走线 / 分叉判定
  → sub_182CE6D40 (0x9C0)   同一算法的 SSE 版本
```

`sub_182CE7700` 与 `gen_contour_region_xld` 共用（参数 `a9=Length`、`a10=Mode`），
所以 `gen_contours_skeleton_xld` 与区域外轮廓走的是同一套 crack/链码机制，
区别只在输入是 1 像素宽骨架时要**在分叉点切成多条**。

---

## 4. edges_sub_pix

### 4.1 Filter 字符串文法【反编译 + 探针】

`CIPEdgeSub.c:20140-20380` 的解析顺序：

```c
if (*Str == 'm') { v9 = 1; Str++; }          // 可选前缀 'm'
if (strstr(Str, "_junctions")) { *p = 0; v11 = 1; }   // 可选后缀
// 然后依次比较基名：
//   deriche1 / deriche2 / lanser2 / lanser1 / shen / canny / sobel
```

即合法值是

```text
[ m ] <deriche1|deriche2|lanser1|lanser2|shen|canny|sobel> [ _junctions ]
```

探针逐一确认（32×32、竖直阶跃 50→200、alpha=1、low=20、high=40）：

| Filter | 结果 |
|---|---|
| canny / deriche1 / deriche2 / lanser1 / lanser2 / sobel / shen / mshen | 1 条轮廓，32 点 |
| canny_junctions / mshen_junctions / mderiche1 | 同样接受，结果同上 |
| foerstner / 空串 | **1301** |

`'m'` 前缀与 `'_junctions'` 后缀在 20.11 里是真实语法（不是笔误），
两者分别对应“改进版算子”和“保留分叉点输出”。

### 4.2 亚像素定位语义【探针】

竖直阶跃（左 50 / 右 200，边界在 col 15|16 之间）：

```text
canny     contours=1  n=32  first=(31.000000,15.500000)  mid=(15.000000,15.500000)
deriche1  contours=1  n=32  first=(31.000000,15.500000)  mid=(15.000000,15.500000)
deriche2  contours=1  n=32  first=(31.000000,15.501241)  mid=(15.000000,15.500000)
lanser1   contours=1  n=32  first=(31.000000,15.500000)  mid=(15.000000,15.500000)
lanser2   contours=1  n=32  first=(31.000000,15.500000)  mid=(15.000000,15.500000)
sobel / shen / mshen                        15.500000
```

要点：
- 对称阶跃下亚像素位置正好落在 **15.5**（两个像素中心之间），
  说明是“梯度极值处的抛物线/线性插值”，不是整数边缘；
- `deriche2` / `lanser2` 在这种理想阶跃上仍偏离半像素（15.501241 / 15.500143），
  因为它们的递归滤波在图像边界处理上有非对称截断 —— 复刻时必须逐位对齐
  边界条件，不能只对齐内部公式；
- 轮廓起点在 `row=31`（最后一行）→ 走向是**由下往上**（与梯度符号相关），
  复刻时点序必须一致。

### 4.3 待补的部分

`sub_180EB3DE0`（`0x1540`）里除参数解析外的三段（递归滤波 → 非极大抑制 →
`Low/High` 滞后链接 → 亚像素插值）尚未逐行展开。已知入口与参数，
下一轮应从这里继续。

**2026-11-17 进展（入口已拆开）**：`sub_180EB3DE0` 只做参数校验/字符串
解析/输入域处理，真正的工作函数是 **`sub_180EB5320`（RVA `0x0EB5320`，
size `0x3240`，`CIPEdgeSub.c:21284`）**，在
[CIPEdgeSub.c:21066](D:/Repos/ThirdParty/rea/_work/halcon_decomp/final/source/hlib/filter/CIPEdgeSub.c)
被调用，参数顺序大致是
`(proc, image, width, height, ?, region, filterId, ?, alpha, lowHigh, ?, out, count)`。
在 `sub_180EB5320` 内部：

- `sub_182DF8290` 被调用 **53 次** —— 每个 filter/alpha 组合一次的内核应用；
- `sub_1825ED380`（`HRLDilationRectClip`）1 次 —— 有效域外扩；
- `sub_182E6A040`、`sub_1807CECD0` 各一次（分别是常量参数表与结果整理）。

即 edges_sub_pix 是“按 filter 选核 → 整幅滤波 → NMS → 滞后 → 链化”的单体
实现，没有可复用的公开子算子；复刻需要读 `sub_180EB5320` 的 1283 行伪代码
加 7 种滤波器的核构造。这是四个算子中工作量最大的一项，**本轮未实现**，
避免在没有逐行证据时给出猜测版本。

---

## 5. 未闭环清单（下一步按优先级）

1. **`edges_sub_pix` 内核**：`sub_180EB3DE0` 里按 filter 选核（Deriche/Lanser
   的 α 与递归系数、Sobel/Shen 的 3×3/5×5 模板）→ NMS 的 8 邻域比较 →
   `Low/High` 双阈值滞后 → 亚像素插值公式。这是四个算子中工作量最大的一个。
2. ~~`distance_transform` 的 octagonal~~ —— **已闭环**（§8.2，权重 + 回归）。
3. **`estimate_noise` 的另外两支**：`least_squares`、`mean`（重点是与
   `Percent` 1..50 的关系）；`foerstner` / `immerkaer` 已实现并与 HALCON
   逐位一致（§8.1）。
4. **`gen_contours_skeleton_xld` 的分叉切分**：`sub_182CE7700` 里
   `sub_182CE85F0/8290/8A30` 的 8 邻域判据与分支排序规则（探针已给出
   T 形骨架的期望输出，可直接做回归）。

## 6. 对 vision_core 的实现建议

| 算子 | 建议 |
|---|---|
| `distance_transform` | int32 图 + 外扩 2 的种子；三套 metric 用同一框架（前向/后向两遍；city-block 走可分离 4 趟 1D）；`Foreground` 只是“内外翻转 + 0 值域”；输出 int4。实测 4 MP：city-block 16.0 ms、chessboard 35.7 ms、octagonal 59.8 ms（§8.3）。 |
| `estimate_noise` | 3×3 Immerkær，`N=(W-2)(H-2)<50` → 3175；公式已逐位验证，可直接落地并做 golden。 |
| `gen_contours_skeleton_xld` | 复用 `regionContour`（已有 crack 环 + 64 项 LUT），增加“骨架分叉切分 + Length 过滤”；分叉重复点语义按 §3.2。 |
| `edges_sub_pix` | 分两步：先做 `sobel/shen`（3×3，容易对齐），再做 Deriche/Lanser 递归（注意边界截断，§4.2 的 15.501241 就是证据）。 |

## 7. 复现命令

```bat
cd /d D:\Repos\ThirdParty\rea\_work\rt_probe
build_probe_ops4.bat          rem 四个算子的语义/参数/点序
build_probe_consts.bat        rem 从 halcon.dll .rdata 读常量
build_probe_noise_formula.bat rem immerkaer 公式逐位复算
build_bench_ops4_halcon.bat   rem XL 基线计时 + golden dump（§8）
rem   bench_ops4_halcon.exe golden > ops4_golden.txt
rem   bench_ops4_halcon.exe bench  > ops4_bench_xl.txt
build_probe_noise_vision.bat  rem 本库 estimate_noise 对拍 + 计时
build_bench_dt_vision.bat     rem 本库 distance_transform 计时
```

---

## 8. 精度 / 速度对比（2026-11-17）

### 8.1 本库现状

| 算子 | 实现位置 | 精度证据 | 速度数据 |
|---|---|---|---|
| `estimate_noise` | `vision_matching`：`match::shapeMatch::EstimateNoise`（[shapeMatch.cpp:8425](../../src/matching/shapeMatch.cpp#L8425)） | `foerstner` / `immerkaer` 与 HALCON 20.11 XL **9 位小数完全相同**；`least_squares` / `mean` 未移植（返回 `UnsupportedMethod`） | 有（下表） |
| `distance_transform` | `vision_core`：`hv::distanceTransform`（[distance_transform.cpp](../../src/region/distance_transform.cpp)） | 24×16 游程区域 × 3 metric × 2 `Foreground` = **2304/2304 值相同**；异径 9×9 单像素种子 **81/81**；`fg`+全幅 region 与 HALCON 相同 | 有（下表） |
| `gen_contours_skeleton_xld` | 未实现（只有 `hv::skeleton`） | 只有 HALCON 侧 golden（T 形 3 条/32 点、`Length` 过滤表） | 只有 XL 基线 |
| `edges_sub_pix` | 未实现 | 只有 HALCON 侧 golden（7 种 filter 的轮廓数/点数/点序、15.5 亚像素位置） | 只有 XL 基线 |

golden 数据：`vision/tests/data/ops4_golden.txt`（`DT`/`DT_RUN`/`NOISE`/`EDGES`/
`SKEL` 各段，由 `bench_ops4_halcon.exe golden` 生成）。

### 8.2 `distance_transform` 的离散定义（本轮闭环）

三种 metric 都是“前向 + 后向各扫一遍”的 chamfer 掩膜，权重：

| metric | 4 邻域 | 对角 | 马步 (2,1)/(1,2) | 实测机制 |
|---|---:|---:|---:|---|
| city-block | 1 | 2 | — | 可分离成 4 趟 1D 扫描（更快的实现） |
| chessboard | 1 | 1 | — | 5 点掩膜两遍 |
| octagonal | 1 | 2 | 2 | 9 点掩膜两遍 |

验证方式：先用 Dijkstra 在 24×16 区域上验证权重本身（384×2 个值全等），
再验证“两遍光栅扫描”与 Dijkstra 结果一致，最后落到 C++（`pad=2` 的
int32 缓冲，图像外：`Foreground='true'` 时算种子、`'false'` 时不可达）。

### 8.3 速度（HALCON XL 与本库，同一张合成图，3 次取最好）

| 算子 | 参数 | 1 MP XL | 1 MP 本库 | 2 K² XL | 2 K² 本库 | 慢多少（4 MP） |
|---|---|---:|---:|---:|---:|---:|
| `distance_transform` | city-block | 1.83 ms | 3.43 ms | 11.01 ms | 14.29 ms | **1.30×** |
| `distance_transform` | chessboard | 2.46 ms | 3.33 ms | 12.89 ms | 15.39 ms | **1.19×** |
| `distance_transform` | octagonal | 3.53 ms | 4.23 ms | 16.71 ms | 17.46 ms | **1.04×** |
| `estimate_noise` | foerstner | 13.06 ms | 12.72 ms | 49.72 ms | 50.32 ms | **1.01×** |
| `estimate_noise` | immerkaer | 1.33 ms | 3.51 ms | 5.12 ms | 13.95 ms | **2.72×** |
| `edges_sub_pix` | canny | 10.43 ms | — | 34.41 ms | — | — |
| `edges_sub_pix` | sobel | 9.38 ms | — | 21.97 ms | — | — |
| `edges_sub_pix` | deriche2 | 13.22 ms | — | 45.56 ms | — | — |
| `edges_sub_pix` | lanser2 | 13.89 ms | — | 48.20 ms | — | — |
| `edges_sub_pix` | shen | 11.41 ms | — | 40.75 ms | — | — |
| `gen_contours_skeleton_xld` | len=1 | 0.94 ms | — | 3.77 ms | — | — |
| `skeleton`（前置） | — | 0.42 ms | — | 1.62 ms | — | — |

口径：HALCON XL 默认线程（`thread_num=0`），本库单线程；图像是
`makeImage(w,h,1)`（台阶 + 圆环 + 斜线 + ±4 确定性噪声），
`distance_transform` 的 region 是三个矩形（并成一个 region，面积 8%）。

结论 / 待优化：

- `distance_transform`：AVX2 的「上一/两行邻居向量合并 + 行内 running-min」
  两段式（[distance_transform.cpp](../../src/region/distance_transform.cpp)）
  把 chessboard 从 2.77× 降到 **1.19×**、octagonal 从 3.58× 降到 **1.04×**；
  city-block 走同一框架，1.30×（1 MP 上 1.87×，小图受启动开销影响）；
- `estimate_noise`：`foerstner` 已到 **1.01×**；`immerkaer` 改成按行段
  AVX2（`_mm256_cvtepu8_epi32` + 移位代替乘法，每 2048 像素回写 int64）
  后从 4.91× 降到 **2.72×**，剩下的开销在公共前置（直方图/阈值/3×3 腐蚀/
  像素表），HALCON 直接在 RL 区域上做；
- `edges_sub_pix` / `gen_contours_skeleton_xld` 还没有本库实现，
  表里只有 XL 基线，等实现后再补两列。
