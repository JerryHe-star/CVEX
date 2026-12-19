# histo_to_thresh 批次（2026-12-19，1 个分割辅助算子）

本批新增 1 个 Segmentation/Threshold 算子：

- `histo_to_thresh`

实现：`src/region/binary_threshold.h/.cpp`。

## HALCON 探针确认的语义

探针：

- `apps/probe/probe_histo_to_thresh2.cpp`
- `apps/probe/probe_histo_to_thresh3.cpp`

golden：`tests/data/halcon_histo_to_thresh_golden.txt`

- 输入直方图必须是 **256 个值**（长度不是256时报错）；
- 内部用 Gaussian Sigma 平滑直方图，并提取直方图的局部极小值
  （复用 `gaussSmoothAbsHisto` 与 `minimaOfHistogram`）；
- 输出两个阈值数组：
  - `MinThresh`：`0` + 所有极小值；
  - `MaxThresh`：每个极小值减1，最后补 `255`；
  - 即把灰度域切分成若干段；
- 探针：
  - 双峰 histA（50=100、150=100）：
    - Sigma=0/2 均输出 `MinThresh=[0,100]`、
      `MaxThresh=[99,255]`；
  - 三峰 histB（30=100、100=60、200=100）：
    - Sigma=0/2 均输出 `MinThresh=[0,65,150]`、
      `MaxThresh=[64,149,255]`；
  - 极小值位置由平滑直方图状态机给出（如65/150，不是简单中点）；
- 4 组输出逐项一致。

## Ops 参数

- `histogram`：256 个逗号分隔值；空 = 由当前 byte 图像计算直方图
- `sigma`（默认2.0）

Ops 输入为 `InputKind::Image`：若提供 `histogram`，输入图像不参与
计算；若为空，则用当前图像（必须为 byte）统计直方图。输出为文本
`min_threshold = [...]`、`max_threshold = [...]`，不产生区域/图像。

## 测试

- 新增 `vision_tests histotothresh`
  （`tests/histo_to_thresh_test.cpp`）：
  - 4 checks，0 failure。
- `ctest -C Release`：**86/86**。
- `vision_ops selftest`：**437 个已注册算子全部 PASS**。

## 限制与未实现

- 文档允许绝对/相对（整数/实数）直方图；本实现将每个直方图值
  `llround` 成整数后复用现有整数平滑，相对直方图/小数值未单独探针。
- 仅探针两个简单尖峰直方图与 Sigma=0/2；其它形状、平台、边界
  涨落、Sigma>2 未逐项验证。
- Ops 用当前图像计算直方图时只支持 byte。
- 输出仅为阈值数组文本，不直接生成分割区域。
- 对空直方图、全相等直方图、极值并列等边界未专门探针。

## 当前统计

- 注册 437 / 有实现 437 / 未实现 1779；2D/应用相关 839。
