# Filters/Arithmetic（22 个，2026-12-18）

本批把 HALCON 20.11 Filters/Arithmetic 的 22 个缺失算子全部实现并接入
`vision_ops`/GUI（分类“算术”）。实现：`src/filter/image_arithmetic.h/.cpp`。

## 第 1 组：15 个（无 Mult/Add）

`abs_image`、`invert_image`、`sqrt_image`、`min_image`、`max_image`、
`exp_image`、`log_image`、`pow_image`、`sin_image`、`cos_image`、
`tan_image`、`asin_image`、`acos_image`、`atan_image`、`atan2_image`。

语义与类型（HALCON probe_arith_ops 逐值确认）：

- `abs_image`：byte/uint2/real 同类型；`int1` 输出 byte（`abs(-128)=128`）；
  int2/int4 同类型并按位宽回绕（`abs(INT_MIN)=INT_MIN`）。
- `invert_image`：byte `255-g`、uint2 `65535-g`；有符号类型取负回绕；real 取负。
- `sqrt_image`：同类型；有符号负数→0；整数用 `floor(sqrt(g))`；real 负数→0。
- `min_image`/`max_image`：两图同类型/同尺寸逐像素比较。
- `exp_image`/`log_image`：接受 6 种数值类型，输出 real；`base` 支持 `'e'` 或数字
  （须 >0 且 !=1）；log 对 `g<=0` 输出 0；exp 溢出夹到 FLT_MAX。
- `pow_image`：输出 real；NaN→0，溢出→±FLT_MAX。
- `sin/cos/tan`：HALCON 只接受 real（以及 direction/cyclic），本实现接收 real；
  `asin/acos/atan` 只接收 real；asin/acos 超域→0。
- `atan2_image`：HALCON 允许 int1/int2/int4/real（同类型）并输出 real；
  byte/uint2 报 wrong gray value type，本实现同样拒绝。
- Direction/Cyclic 的算术支持暂未实现。

## 第 2 组：7 个（Mult/Add）

`add_image`、`sub_image`、`mult_image`、`div_image`、`abs_diff_image`、
`scale_image`、`gamma_image`。

公式与类型：

- `add_image`/`sub_image`/`mult_image`/`div_image`：
  `g' = (g1 op g2) * Mult + Add`；`div_image` 除数为 0 时结果直接为 0
  （不应用 Mult/Add，HALCON 探针一致）；byte/uint2 等整数类型按类型范围裁剪。
  - 同类型：byte/int1/int2/uint2/int4/real 均可。
  - `add_image` 额外支持 HALCON 的混合类型（双方向）：
    byte+int2→int2、byte+uint2→uint2、byte+int4→int4、int2+int4→int4、
    uint2+int4→int4；其他混合组合拒绝。
  - `sub/mult/div` 只接受同类型。
- `abs_diff_image`：`g' = |g1-g2| * Mult`，同类型。
- `scale_image`：`g' = g * Mult + Add`，同类型。
- `gamma_image`：byte/uint2/real，输出同类型。
  - 广义 gamma 编码：`x = g/m`；`x > t` 时 `y = (1+o)*x^Gamma - o`，
    否则 `y = s*x`，其中 `s = ((1+o)*t^Gamma - o)/t`（在阈值处连续，
    依据 sRGB/HDTV 示例反推并用 probe 验证；`m=MaxGray, o=Offset, t=Threshold`）；
    输出 `y*m`。
  - 解码是上式逆变换；输入 g<0（real）按 HALCON 输出 0。
  - byte/uint2 输出按 round-half-up 裁剪；real 不按类型最大值裁剪（可超过 MaxGray）。
  - 默认参数与 HALCON 相同：Gamma=0.416666666667、Offset=0.055、
    Threshold=0.0031308、MaxGray=255、Encode=true。

### 整数舍入说明（重要）

HALCON 对非 byte 整数类型使用了类型相关的舍入/定点路径，同一组参数下
int1/int2/int4/uint2 的结果并不遵循统一规则。本实现统一采用：

- 中间计算用 double；
- 整数输出用 `floor(x + 0.5)` 后按类型范围裁剪。

用 probe_arith_ops 的 148 条（每种类型 16 个边界值）结果验证：

- byte：逐值一致（0 差异）；
- uint2/int1/int2/int4：探针覆盖范围内最多相差 1 个灰度级；
- real：按相对容差比较，1e-5 内一致。

因此该实现属于“可重复、与 HALCON 最多差 1 灰度”的整数版本，而不是逐位
复刻 HALCON 的内部定点路径；需要逐位一致时应先转换为 byte 或 real。

## HALCON 对拍与测试

- 探针：`apps/probe/probe_arith_ops.cpp`（6 种类型 × 16 个边界值；
  覆盖全部 Arithmetic，另带 `int_zooming`/`mmx_enable` 开关）；
  `probe_arith_check*.cpp` 用于常量对照和舍入规则核对。
- Golden：`tests/data/arith_ops_golden.txt`（148 条，每条 16 值）+
  `tests/data/arith_mix_golden.txt`（8 条 AddImage 混合类型，Mult=1/Add=0）。
- 测试：`tests/image_arithmetic_test.cpp`，命令 `vision_tests arithmetic`：
  - 148 条 ops golden + 8 条混合类型 golden；
  - 整数输出：byte 精确，其他整数 ±1 容差（探针范围内 13 行出现 ±1）；
  - real 输出：`1e-5 * max(1, |want|)` 容差；
  - 另检查类型/尺寸/混合类型/gamma 类型与参数约束。
  - 结果：**148 ops rows（13 rounded-int rows）/ 8 mix rows / 169 checks / 0 failure**。

## 运行

```bat
build\bin\Release\vision_tests.exe arithmetic
build\bin\Release\vision_ops.exe selftest
```

`vision_ops` 参数：

- `add_image`/`sub_image`/`mult_image`/`div_image`：`second_file`、`mult`、`add`；
- `abs_diff_image`：`second_file`、`mult`；
- `scale_image`：`mult`、`add`；
- `gamma_image`：`gamma`、`offset`、`threshold`、`max_gray`、`encode`。

## 验证结果

- `ctest -C Release`：**12/12**。
- `vision_ops selftest`：**178 个已注册算子全部 PASS**。
- 当前缺口：注册 178 / 有实现 178 / 未实现 2038；2D/应用相关 1098。
