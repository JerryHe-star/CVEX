# 基础图像算子：convert_image_type / crop_rectangle1 / min_max_gray / gray_histo / region_to_bin

> 2026-12-13。HALCON 20.11 对照实现，源码 `src/filter/image_ops.*`，
> 探针 `apps/probe/probe_image_ops.cpp`。

## 1. convert_image_type

`convert_image_type(Image : ImageConverted : Type : )`。

支持源/目标：`byte`、`int1`、`int2`、`uint2`、`int4`、`real`
（`direction` / `cyclic` / `int8` 暂不支持，抛 `std::invalid_argument`）。

HALCON 规则（【探针】确认）：

| 源 → 目标 | 规则 |
|---|---|
| 整数 → 整数 | **饱和**转换（越界钳位）；不四舍五入（本来就是整数） |
| real → 整数 | **四舍五入远离 0**，再饱和到目标范围 |
| 任意 → real | 直接数值转换 |

例：

- `byte 128/200/255 → int1` = `127/127/127`
- `real -1.5/-0.5/0.5/1.5/2.5/127.5/300.7 → byte` = `0/0/1/2/3/128/255`
- `real -300.7 → int4` = `-301`
- `int2 300 → byte` = `255`，`int2 -300 → int1` = `-128`

## 2. crop_rectangle1

`crop_rectangle1(Image : ImagePart : Row1, Column1, Row2, Column2 : )`。

- 输出尺寸 `(Row2-Row1+1) × (Column2-Column1+1)`，保留原类型。
- 要求 `0 <= Row1 <= Row2 < height`、`0 <= Column1 <= Column2 < width`；
  越界/倒置抛 `std::invalid_argument`（HALCON #1301）。
- 不做自动裁剪/补边（与 HALCON 一致）。

## 3. min_max_gray

`min_max_gray(Regions, Image : : Percent : Min, Max, Range)`。

- 统计区域内的灰度直方图；两端各忽略
  `trim = round(area * Percent / 100)` 个像素。
- 剩余像素非空：`Min = 第 trim 个（0 基）`、`Max = 第 n-1-trim 个`。
- 剩余为空（`2*trim >= n`）：取中间两档 `sorted[trim-1]` 与
  `sorted[trim]` 的平均，再四舍五入（HALCON 返回同一值作 Min/Max）。
- 支持 byte/uint2 直方图；其它类型走“收集+排序”（适合小区域）。

验证例：

- 0..99 全图：`Percent=5` → `5/94`，`10` → `10/89`，`20` → `20/79`，
  `50` → `50/50`。
- 区域 (2,3)-(7,8)（36 个值）：`0/5/10/20/50` →
  `23..78 / 25..76 / 27..74 / 34..67 / 51..51`。

## 4. gray_histo

`gray_histo(Regions, Image : : : AbsoluteHisto, RelativeHisto)`。

- byte：256 档；uint2：65536 档；其它类型抛异常。
- `AbsoluteHisto[g]` = 区域内灰度为 g 的像素数；
  `RelativeHisto[g] = AbsoluteHisto[g] / 区域面积`。
- 区域可以是任意形状；只统计区域与图像的交集。

例：图像 `[0,0,1,1,1,2,3,3]` 全图 →
`Absolute = [2,3,1,2,0,...]`，`Relative = [0.25,0.375,0.125,0.25,0,...]`。

## 5. region_to_bin

`region_to_bin(Region : BinImage : ForegroundGray, BackgroundGray,
               Width, Height)`。

- 输出 `Width × Height` 的 byte 图：区域内 `ForegroundGray`，
  区域外 `BackgroundGray`。
- 区域超出画幅的部分直接裁掉（不报错）。
- 灰度值参数按 0..255 钳位后取整。

例：`(1,2)-(2,3)` 的矩形，`ForegroundGray=200, BackgroundGray=10,
Width=6, Height=5` → 只有 (1,2),(1,3),(2,2),(2,3) 为 200。

## 6. 算子与测试

`vision_ops` 注册：`convert_image_type`、`crop_rectangle1`（图像）、
`min_max_gray`、`gray_histo`（特征）、`region_to_bin`（区域生成）。

`vision_tests region` 的 `imageOpsTest()` 覆盖上表全部 golden：

```
PASS img.convert.byte_int1
PASS img.convert.float
PASS img.convert.int2_saturate
PASS img.crop
PASS img.crop.invalid
PASS img.min_max_gray
PASS img.gray_histo
PASS img.region_to_bin
```
