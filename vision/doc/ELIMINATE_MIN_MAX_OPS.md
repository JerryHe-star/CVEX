# eliminate_min_max 批次（2026-12-19，1 个图像滤镜算子）

本批新增 1 个 Filters/Smoothing 算子：

- `eliminate_min_max`

实现：`src/filter/eliminate_min_max.h/.cpp`。

## HALCON 探针确认的语义

探针：

- `apps/probe/probe_eliminate_min_max.cpp`
- `apps/probe/probe_eliminate_min_max2.cpp`
- 补充边界探针：`probe_eliminate_min_max3/4/5/6.cpp`

golden：`tests/data/halcon_eliminate_min_max_golden.txt`

- 输入 byte/uint2；MaskWidth/MaskHeight 为奇数且 ≥3；
- 对每个像素取 N×M 邻域，E 为邻域内**除中心外**的像素集合；
  - 若 `gray >= Gap + max(E)`，判为局部最大值；
  - 若 `gray + Gap <= min(E)`，判为局部最小值；
  - 其他像素保持不变；
- Mode=1（探针行为）：
  - 对局部最大值/最小值，替换为 **max(E)**；
  - 这与文档“局部最大替换为次大局部最大、局部最小替换为次小局部最小”
    的表述不一致；探针中（孤立尖峰/凹坑、相邻尖峰凹坑、非均匀角点）
    均表现为两个方向都取 max(E)；
- Mode=2：
  - 替换为邻域内**含中心像素**的均值，向零截断取整
    （探针 11.667→11、8.889→8、8.555→8）；
- Mode=3（默认，其它值也按 3 处理）：
  - 替换为邻域内**含中心像素**的中值；
- 边界处理：
  - HALCON 文档称边界外像素不参与；
  - 但补充探针表明，Mode=2 的均值与 Mode=3 的中值实际使用
    **reflect-101 镜像补边**（例如角点 25、邻居 12/14/0 时
    Mode3 输出 12；角点 2、邻居 0/0/1 时 Mode3 输出 1）；
  - 极值判定只用邻域 min/max，镜像重复有限邻居不改变 min/max，
    因此与截断邻域等价；
  - 本实现统一对完整 N×M 邻域做 reflect-101 取样。
- 探针图像 1（5×5：角点15、中心25、凹坑0）与图像 2（7×7：
  孤立25与0）的 Mode1/2/3 共 6 组输出逐值一致。

## Ops 参数

- `mask_width`（默认 3）
- `mask_height`（默认 3）
- `gap`（默认 1.0）
- `mode`（默认 3；1/2/3，其它值按 3）

## 测试

- 新增 `vision_tests eliminateminmax`
  （`tests/eliminate_min_max_test.cpp`）：
  - 6 checks，0 failure。
- `ctest -C Release`：**78/78**。
- `vision_ops selftest`：**424 个已注册算子全部 PASS**。

## 限制与未实现

- 仅支持 byte/uint2；仅探针 MaskWidth=MaskHeight=3、Gap=1。
- Mode=1 行为与文档文字不一致，按 HALCON 20.11 探针实现；未穷举
  更多复杂邻域下的 Mode1 行为。
- 文档的“边界外不参与”与 Mode2/3 探针表现（reflect-101 镜像）
  不一致；本实现按探针使用 reflect-101，但未探针其它镜像边界
  语义的细节（如 repeated-edge）。
- 非方形掩膜、多个孔/多连通分量图像、多通道、Gap 非 1、极大/
  非奇数掩膜等未专门探针；非奇数/小于3抛错。
- 性能为朴素 N×M 扫描；大图像/大掩膜未优化。

## 当前统计

- 注册 424 / 有实现 424 / 未实现 1792；2D/应用相关 852。
