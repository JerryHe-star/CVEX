# monotony 批次（2026-12-19，1 个滤镜算子）

本批新增 1 个 Filters/Misc 算子：

- `monotony`

实现：`src/filter/monotony.h/.cpp`。

## HALCON 探针确认的语义

探针：

- `apps/probe/probe_monotony.cpp`
- `apps/probe/probe_monotony2.cpp`
- `apps/probe/probe_monotony3.cpp`

golden：`tests/data/halcon_monotony_golden.txt`

- 对每个像素统计其 **8 邻域中灰度严格小于当前像素**的个数；
- 严格最大值得到8，最小值/平台得到0；脊或斜坡得到中间值；
- 输出图像类型与输入相同（探针确认 byte→byte、int2→int2）；
- 探针 5×5 灰度值1..25 时，所有内部像素输出4；
- **边界行为**：HALCON 探针观察到边界像素输出未定义/未初始化
  （同一程序不同运行可得到 `208,254,...` 这类 >8 的垃圾值，第一
  次运行恰好为0），而输出 domain 仍是完整5×5；因此 HALCON 边界
  结果不可依赖；
- 实现：
  - 只计算内部像素（`1..H-2 × 1..W-2`），统计8邻域严格较小数；
  - 边界像素固定置0（这是本实现的确定性选择，不声称与 HALCON 的
    未定义边界一致）；
  - 支持 Byte/Int2/UInt2 输入并输出同类型；其它类型抛错；
  - 测试只比较内部3×3区域，避免依赖 HALCON 边界垃圾值。

## Ops 参数

无参数。输入为 `InputKind::Image`；输出同尺寸、同像素类型的
单调性图像。

## 测试

- 新增 `vision_tests monotony`（`tests/monotony_test.cpp`）：
  - 1 check，0 failure。
- `ctest -C Release`：**95/95**。
- `vision_ops selftest`：**449 个已注册算子全部 PASS**。

## 限制与未实现

- HALCON 边界输出未初始化/未定义，本实现统一置0；边界像素不与
  HALCON 对拍。
- 仅用 byte 梯度图验证内部值；int2/uint2 只探针了输出类型，未系统
  对拍内部数值。
- 未单独探针 plateau、严格最大值8、各种边界/空洞/domain 限制下
  的内部计数；仅验证了内部全4的梯度样例。
- 不支持 real/int4 等其它输入类型（文档也只列出 byte/int2/uint2）。
- 多通道/图像数组语义未实现。

## 当前统计

- 注册 449 / 有实现 449 / 未实现 1767；2D/应用相关 827。
