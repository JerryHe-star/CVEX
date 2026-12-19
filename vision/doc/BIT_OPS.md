# Filters/Bit 批次（2026-12-18）

2D 核心缺口的第 1 批：HALCON 20.11 `bit_and`、`bit_or`、`bit_xor`、
`bit_not`、`bit_lshift`、`bit_rshift`、`bit_mask`、`bit_slice` 共 8 个新实现。

实现：`src/filter/image_bitwise.h/.cpp`；注册：`apps/ops/ops_registry.cpp`
（分类“位运算”）；测试：`tests/image_bitwise_test.cpp` +
`tests/data/bit_ops_golden.txt`。

## 语义（HALCON 20.11 probe_bit_ops 逐值确认）

支持类型：`byte`、`int1`、`int2`、`uint2`、`int4`；输出类型与输入相同。
`Float`/`Direction`/`Cyclic` 等其它类型拒绝（HALCON 只允许整数像素类型）。

- `bit_and` / `bit_or` / `bit_xor`：两图必须同尺寸、同类型；按 C 的 `& | ^`
  对各自位宽操作。
- `bit_not`：按 C 的 `~` 取反。
- `bit_lshift` / `bit_rshift`：
  - `Shift` 合法范围 `0..bits-1`（bits = 8/16/32），否则 HALCON error 1301；
  - `bit_lshift`：若 `p > max >> shift` 夹到该类型最大值；负值按位宽回绕
    （例如 int2 `-32768 << 1 == 0`、`-2 << 1 == -4`）；
  - `bit_rshift`：有符号类型算术右移，无符号类型逻辑右移。
- `bit_mask`：`p & Mask`（Mask 为 int，低 width 位参与；如 byte `mask=256`
  结果为 0，`mask=-1` 保留原值）。
- `bit_slice`：`Bit` 为 **1-based**，合法 `1..bits`；结果是
  `p & (1 << (Bit-1))`，不归一化成 0/1（例如 byte Bit=8 结果 0/128）。

## HALCON 对拍

`apps/probe/probe_bit_ops.cpp` 在 HALCON 20.11 上对 5 种类型各用 16 个边界
值（含符号边界、溢出、负值、最高位）跑所有 8 个算子，以及 0..32 的移位、
多个 mask、1-based/越界 bit，导出成功结果。脚本 `tools/gen_bit_golden.py`
把成功结果转成 FNV-1a 64 哈希，保存为 164 条 golden
（`tests/data/bit_ops_golden.txt`）。

测试 `vision_tests bitwise` 重建同一输入，覆盖 164 条逐位 golden，并检查
HALCON 同样报 1301 的边界（shift==bits、负 shift、slice=0、slice>bits）、
类型不匹配、尺寸不匹配、Float 类型拒绝：**171 checks，0 failure**。

## 运行

```bat
build\bin\Release\vision_tests.exe bitwise
build\bin\Release\vision_ops.exe run --op bit_and --input img1.png ^
    --param second_file=img2.png --out-dir out\bit_and
```

`vision_ops` 的 bit 二元算子第二幅图用 `second_file`（空 = 当前输入图）；
`bit_lshift`/`bit_rshift` 参数 `shift`，`bit_mask` 参数 `mask`，
`bit_slice` 参数 `bit`。ops CLI 从文件加载的常用类型为 byte/uint2/real，
int1/int2/int4 通过库 API 测试和调用。

## 验证结果

- 构建：vision_tests / vision_ops / vision_gui 通过。
- `ctest -C Release`：**11/11**（新增 `bitwise` 测试）。
- `vision_ops selftest`：**156 个已注册算子全部 PASS**。
- 当前缺口：注册 156 / 有实现 156 / 未实现 2060；2D/应用相关未实现 1120
  （原 1128 - 本批 8）。

下一步继续 Filters/Arithmetic（add/sub/mult/div/abs_diff/scale/gamma/
transcendental 等 22 个）。
