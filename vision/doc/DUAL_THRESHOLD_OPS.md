# dual_threshold 批次（2026-12-19，1 个图像分割算子）

本批新增 1 个 Segmentation/Threshold 算子：

- `dual_threshold`

实现：`src/region/segmentation_ops.h/.cpp`。

## HALCON 探针确认的语义

探针：

- `apps/probe/probe_dual_threshold.cpp`
- `apps/probe/probe_dual_threshold2.cpp`

golden：`tests/data/halcon_dual_threshold_golden.txt`

### 阈值与连通分量

- 正像素条件：`gray >= Threshold`；
- 负像素条件：`gray <= -Threshold`（仅非 byte 图像；byte 只处理正像素）；
- 对正、负像素分别用 **8 邻域 connection** 拆分连通分量；
- 每个分量独立过滤：
  - `area > MinSize`（严格大于；面积恰好等于 MinSize 被丢弃）；
  - `maxAbsGray >= MinGray`；
- 输出数组元素为通过过滤的连通分量：
  - 正分量在前，负分量在后；
  - 某一符号没有保留分量时不占位；
  - 第 `i` 个输出 region 对应一个独立连通分量，而不是两侧各自的并集。

### 边界探针

- `pos4_min4`（面积4，MinSize4）→ count 0；
- `pos4_min3` → count 1（面积4保留）；
- `pos4_minGray11`（最大灰度10）→ count 0；
- `pos4_minGray10` → count 1；
- `pos4_thr10`（值10，Threshold10，MinGray10）→ count 1；
- `thr2_val2` / `thr2_valm2`（值±2，Threshold2）→ count 1，说明阈值边界是包含的；
- `two_sides`（一个正分量 + 一个负分量）→ count 2，先正后负；
- `two_pos_sep`（两个分离正分量）→ count 2，各自独立输出；
- `byte_pos4` → count 1（byte 跳过负侧）。

参数约束（探针与文档一致）：`MinGray>0`、`1<=Threshold<=MinGray`。
违背时抛 invalid_argument。

## Ops 参数

- `min_size`（默认20）
- `min_gray`（默认5）
- `threshold`（默认2）

输入为 `InputKind::Image`；支持 byte/int1/int2/int4/real。

## 测试

- 新增 `vision_tests dualthreshold`
  （`tests/dual_threshold_test.cpp`）：
  - 12 组用例（主图含正/负多分量 + 大小/灰度/阈值边界 + byte），
    0 failure。
- `ctest -C Release`：**65/65**。
- `vision_ops selftest`：**410 个已注册算子全部 PASS**。

## 限制与未实现

- 固定使用 8 邻域 connection；未暴露 `set_system('neighborhood')`
  的 4 邻域切换。
- 输入图像的 domain 未建模；按整幅图像像素处理。
- 未单独探针空图像、非标准图像类型、极大 MinSize/MinGray 等边界。
- 输出顺序依赖本库 `connection` 的分量顺序；与 HALCON 探针在
  上述矩形/十字分量上逐项一致，但复杂形状的内部顺序未穷举。

## 当前统计

- 注册 410 / 有实现 410 / 未实现 1806；2D/应用相关 866。
