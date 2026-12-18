# median_image r=1/2：HALCON `IPBMedian5x5AVX2` 指令级复刻与全掩膜完善

> 2026-12-15。内核 `src/filter/median25_avx2.inc`（由脚本生成）、
> 调用方 `src/filter/image_filters2.cpp`。本机 Ryzen 7 5800H（Zen 3，
> 仅 AVX2，无 AVX-512）；HALCON 20.11 `thread_num=1`、进程绑单核。
> 探针：`apps/probe/probe_median_cases.cpp`（通用对拍/计时）、
> `probe_median_mask.cpp`（circle 掩膜反推）、`probe_median_avx2.cpp`。

## 1. 结论

- 反汇编 HALCON 20.11 的 `IPBMedian5x5AVX2`，按原指令顺序重建 25 输入
  无符号字节中值网络：每 32 像素一块、25 次 32 B 装入、
  **174 条 `vpminub/vpmaxub`（87 组比较器）**、1 次 32 B 写出。
- 同一网络生成 **circle r=2** 变体：5×5 去掉 4 个角，4 个角用
  2 个 `0x00` + 2 个 `0xFF` 哨兵，网络的第 13 个值即 21 点中值。
- 另加 AVX2 小块内核：square r=1（3×3，19 组比较器）、
  circle r=1（5 点十字，7 组比较器），均 32 像素/块。
- byte r≥3 用 256 桶滑窗直方图 + 中值桶指针增量移动（HALCON `IPRank`
  思路），任意 square/circle 半径 O(窗口行数)/像素。
- 更正 HALCON circle 掩膜（探针 `probe_median_mask` 反推）：
  `r=1` 为 `dx²+dy² <= 1`（十字 5 点）；`r>=2` 为 `dx²+dy² <= r²+r`
  （等价于 HALCON `GenCircle(r,r,r+0.5)`，点数 21/37/69/97），
  不是 `dx²+dy² <= r²`。
- 尺寸校验与 HALCON `#1302` 一致（`W,H >= 2r+1`）；输入验证、
  byte 132 组 mask/radius/size/margin、宽度扫描 1188 组（W=3..70）、
  int2/uint2 对拍全部 **0 差**。
- 修复 int2 负值中值被 `+0.5` 后向零截断抬 1 的问题（直接还原整数）。

## 2. HALCON 的分派与内核

`CIPConvRank.c` 中 `median_image`（RVA 0xE78440）的分派
（`IPConvRank.c:13747`）：

| 条件 | 实现 |
|---|---|
| `radius == 1` | `IPBMedian3x3`（按 MaskType 支持 3×3 与 5 点十字；AVX2/SSE2 分派） |
| 非方窗（含 circle r>=2） | `IPRank`（滑窗直方图，O(r)/像素，标量） |
| `radius == 2` 且 square | `IPBMedian5x5`：宽 ≥ 36 且 AVX2 → `IPBMedian5x5AVX2`（RVA 0x17CC980，0x9A0 B）；宽 ≥ 20 → SSE2；否则标量 |
| 其余 square r>=3 | `IPRank`（滑窗直方图） |

AVX2 内核主循环 `0x1817CCB40–0x1817CD07C`：

- 入口算出 5 个行指针（关键，决定 circle 掩膜的行顺序）：
  `rdi = base - 2*stride`、`r12 = base - stride`、`r14 = base`、
  `r15 = base + stride`、`rbx = base + 2*stride`，即
  row0..row4 = `dy -2..+2`；
- 25 个 `(dy,dx)` 未对齐 32 B 装入；
- 全部用 `vpminub/vpmaxub`（无符号字节）构成 87 组比较器网络；
- 中间结果溢出到 `[r13+0x320 .. 0x5E0]` 的 23 个 32 B 栈槽，
  绕开 16 个 YMM 寄存器限制；依赖深度 25 级；
- 每次迭代 `add rdx, 0x20`，即 **32 个输出像素**。

`HRLCircle` 的行宽/掩膜可通过 HALCON 结果反推（`probe_median_mask`）：
对 33×29 随机图，候选 `dx²+dy² <= r²` 在 r≥2 时约 40% 像素不同，
而 `r==1 ? d²<=1 : d²<=r²+r` 在 r=1..8 全部 0 差；与
`GenCircle(r,r,r+0.5)` 的面积 5/21/37/69/97 一致。

## 3. 复刻方法（可重复）

1. `tools/disasm_median5x5.py`：用 `pefile` 把 RVA 映射到文件偏移，
   `capstone` 反汇编 0x9A0 字节，输出
   `tools/median5x5_avx2.disasm.txt`（435 条指令）。
2. `tools/gen_median25.py`：
   - 只取主循环 `0x1817CCB40–0x1817CD07C`；
   - 把 `ymm0..15`、`[r13+off]` 与 5 个行基址（按上面入口代码映射到
     `dy -2..+2`）解析成 SSA；
   - 识别 25 个互不相同的 `(row, col)` 装入与 23 个溢出槽；
   - square：300 组随机 5×5 窗口验证网络输出 == `sorted[12]`；
   - circle r=2：4 个角替换为 2×`0x00` + 2×`0xFF`，5000 组随机窗口验证
     输出 == 21 个真实值排序后的 `sorted[10]`；
   - 按原指令顺序生成 `static __forceinline` 函数
     `median25x32` 与 `medianCircle2x32`，每个 199 个 SSA 临时量，写入
     `src/filter/median25_avx2.inc`。

生成文件头部的注释即来源说明；**不要手改 .inc**，改脚本后重跑。
生成器打印：
`loads: 25 slots: 23 ops: 226 minmax: 174 stores: 23`、
`critical path: 25 levels`。
本仓库 `.gitignore` 忽略 `tools/` 与 `apps/probe/*`，脚本/探针为本地
分析工具；构建只依赖生成物 `src/filter/median25_avx2.inc`。

内核统计（每 32 像素）：

| 项目 | square r=2 (`median25x32`) | circle r=2 (`medianCircle2x32`) |
|---|---:|---:|
| 32 B 未对齐装入 | 25 | 21 |
| 32 B 常量（哨兵） | 0 | 4（2×00 + 2×FF） |
| min/max | 174（87 组） | 174（87 组） |
| 32 B 写出 | 1 | 1 |
| 溢出槽（HALCON asm） | 23 | 23（同一调度） |
| 依赖深度 | 25 级 | 25 级 |

handwritten 小块内核（均在 `image_filters2.cpp`，AVX2）：

| 内核 | 掩膜 | 比较器数 |
|---|---|---:|
| `median9x32` | square r=1（3×3） | 19（与 OpenCV 3×3 同网络） |
| `median5x32` | circle r=1（5 点十字） | 7 |

## 4. 边框与调度

HALCON 对 square r=2 的边框另走标量；本实现所有像素都经过同一块内核：

- 内部块起点 `s = 0, 32, 64, ...`；窗口列范围完全在行内时直接读源行；
- 首/末块（及宽度非 32 倍数时的 1 个重叠补齐块）构造 5×36 B 条带：
  `strip[0..35]` 覆盖源列 `s-2..s+33`，仅越界列用 `Margin` 映射；
- 顶/底 2 行：先把 5 个源行按 `Margin` 映射成行指针，再走同一块循环；
- `W < 32`：小块内核写 32 B 到栈临时区，再拷回 `W` 字节；
- r=1 内核只使用 5 行中的 `rows[1..3]`（`dy -1,0,+1`），块调度复用；
- byte r≥3 与 circle r≥3：由掩膜 offsets 按行归并成连续 span（每行
  `[lo,hi]`），对每行初始化一次直方图，随后每列每 span 移出左端、
  移入右端，并增量修正中值桶指针；`Margin` 语义与 `marginIndex` 一致。

## 5. 正确性

`apps/probe/probe_median_cases.cpp`（同进程调用 HALCON）：

```text
== accept rule (HALCON vs library) ==
accept mismatches: 0
== byte parity ==
byte cases: 132, mismatching: 0
== byte width sweep (W=3..70, H=13, r=1..3) ==
width sweep cases: 1188, mismatching: 0
== int2/uint2 parity ==
int2/uint2 mismatching cases: 0
== timing 1024x1024 (single core) ==
1024x1024 parity: 24 cases, mismatching: 0
```

- 接受规则覆盖 13 种尺寸 × square/circle × r=1..3；
- byte parity 覆盖 9×9、9×3、17×13、33×17、64×64、130×5，
  square/circle r=1..5，三种 Margin；
- 宽度扫描覆盖条带/块边长边界（3..70）；
- 1024×1024 覆盖 8 组 mask/radius × 三种 Margin，逐位 0 差；
- int2（含负值）与 uint2 覆盖 33×17、r=1..3、三种 Margin。

单元测试 `vision_tests region`：

```text
PASS filter.median
PASS filter.median.circle.random
PASS filter.median.square.random
PASS filter.median.avx2.small     # r=1/2, 8 种尺寸 × 2 掩膜 × 3 Margin
PASS filter.median.histogram      # r=3/4/5
PASS filter.median.sizecheck      # 尺寸 < 2r+1 抛异常
PASS filter.median.int2.negative  # int2 负值
PASS filter.median.uint2
```

## 6. 单核速度（1024×1024，mirrored）

计时：预热 2 次，取 7 次中位数；HALCON 输出图与本库返回图均在计时内。
共享机器绝对值有 ±20% 波动，以同轮比值为准。

| case | HALCON (ms) | 本库 (ms) | 比值 |
|---|---:|---:|---:|
| square r=1 | 0.137 | 0.133 | **0.97×** |
| square r=2 | 0.998 | 0.714 | **0.71×** |
| square r=3 | 23.865 | 25.410 | 1.06× |
| square r=5 | 30.277 | 31.592 | 1.04× |
| circle r=1 | 0.174 | 0.078 | **0.45×** |
| circle r=2 | 21.062 | 0.727 | **0.03×** |
| circle r=3 | 24.066 | 25.651 | 1.07× |
| circle r=5 | 29.483 | 31.875 | 1.08× |

- circle r=2 快 10–30 倍：HALCON 对 circle 走标量 `IPRank`（耗时随图像
  内容/中值指针移动而变，`BATCH2_SPEED.md` 同尺寸另一张图为 10.15 vs
  0.976 ms = 0.10×，本表为 21.06 vs 0.727 ms = 0.03×），本实现用 21 点
  哨兵网络，与 square r=2 同网络同吞吐；旧 SSE2 13 点路径（掩膜本身
  不准确）已删除。
- r=1 两个掩膜都是 AVX2 32 像素/块，快于 HALCON 的 SSE/AVX2 小块核。
- r≥3 直方图与 HALCON `IPRank` 同量级（1.05–1.14×）。

## 7. 复现

```bat
call apps\probe\build_median_cases.bat
set PATH=D:\Program Files\MVTec\HALCON-20.11-Steady\bin\x64-win64;...
apps\probe\probe_median_cases.exe 5
```

重新生成内核：

```bat
python tools\disasm_median5x5.py
python tools\gen_median25.py
```

## 8. 备注

- 仅 AVX2；本机不支持 AVX-512，代码/文档均不依赖 AVX-512。
- 工程全局 `/arch:AVX2`；若未启用，byte 的 r=1/2 退回滑窗直方图
  （结果相同，速度不同）。
- 非 byte（uint2/int2/real）仍是逐像素参考路径（float 精确表示整数，
  输出直接还原整数）；速度不在本批目标内。
- 尺寸 < `2r+1` 与 HALCON 一样抛异常（此前会按 Margin 计算，已对齐）。
