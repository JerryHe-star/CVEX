# info_smooth 批次（2026-12-19，1 个滤镜信息算子）

本批新增 1 个 Filters/Smoothing 算子：

- `info_smooth`

实现：`src/filter/info_smooth.h/.cpp`。

## HALCON 探针确认的语义

探针：`apps/probe/probe_info_smooth.cpp`（及 shen 尺寸补充探针）  
golden：`tests/data/halcon_info_smooth_golden.txt`

- 返回平滑滤波器以“系数下降到最大值5%以下”为界的 1D 响应宽度
  `Size`；
- 支持的 `Filter`：`deriche1`、`deriche2`、`gauss`、`shen`；
- `gauss` 额外返回 `Coeffs`（中心在前的半核整数系数，来自
  HALCON 1/1024 表）：
  - alpha=0.5：Size=3，Coeffs=[806,109]；
  - alpha=1：Size=5，Coeffs=[412,250,56]；
  - alpha=2：Size=9，Coeffs=[210,184,127,68,28]；
  - alpha=5：Size=25，Coeffs=[84,81,76,69,60,50,40,31,23,17,11,7,5]；
- 其它三类滤波器 `Coeffs` 为空；
- 探针 4 种滤波器 × alpha ∈ {0.5,1,2,5} 共16组：
  - deriche1 Size：19/9/5/1；
  - deriche2 Size：9/5/3/1；
  - shen Size：11/5/3/1；
  - 16组 Size/Coeffs 全部一致。

## Ops 参数

- `filter`：`deriche1/deriche2/gauss/shen`（默认 `deriche2`）
- `alpha`（默认0.5）

输入为 `InputKind::Image`，但该算子不依赖图像内容；当前输入图像仅
用于满足通用 Ops 调度。输出文本 `size = ...` 与 `coeffs = [...]`。

## 测试

- 新增 `vision_tests infosmooth`
  （`tests/info_smooth_test.cpp`）：
  - 16 checks，0 failure。
- `ctest -C Release`：**89/89**。
- `vision_ops selftest`：**440 个已注册算子全部 PASS**。

## 限制与未实现

- `gauss` 对非标准 alpha 的半核回退由既有 `smooth_image` 表/公式
  复制；仅对标准 alpha {0.5,1,2,5} 做了探针对拍。
- deriche1/deriche2/shen 使用既有 `smooth_image` 中的表/公式；
  shen 对非标准 alpha 的回退公式由标准值拟合/推断，未单独探针。
- 仅探针 4 个 alpha 与 4 种滤波器；其它 alpha、alpha<=0、极端值
  未逐项验证。
- Ops 输入图像不使用；GUI/CLI 仍需提供图像或占位输入。
- 未实现该算子对多通道/图像数组的广播语义。

## 当前统计

- 注册 440 / 有实现 440 / 未实现 1776；2D/应用相关 836。
