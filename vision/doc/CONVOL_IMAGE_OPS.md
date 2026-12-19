# convol_image 批次（2026-12-19，1 个图像滤镜算子）

本批新增 1 个 Filters 算子：

- `convol_image`

实现：`src/filter/convol_image.h/.cpp`。

## HALCON 探针确认的语义

探针：

- `apps/probe/probe_convol_image.cpp`
- `apps/probe/probe_convol_image2.cpp`
- `apps/probe/probe_convol_builtin.cpp`
- `apps/probe/probe_convol_round.cpp`
- `apps/probe/probe_convol_ref.cpp`

golden：`tests/data/halcon_convol_image_golden.txt`

### FilterMask

支持三种输入形式：

1. 内置名：
   - `sobel`：
     `[[-2,-2,0],[-2,0,2],[0,2,2]]`，inverse weight 1；
   - `laplace4`：
     `[[0,-1,0],[-1,4,-1],[0,-1,0]]`，inverse weight 1；
   - `lowpas_3_3`：全 1 的 3×3 核，inverse weight 9；
2. 逗号元组 `[MaskHeight, MaskWidth, InverseWeight, matrix...]`；
   也支持文档中的两向量形式
   `[MaskHeight, MaskWidth, InverseWeight, V1..., V2...]`；
3. 文件路径（文本 `.fil`：首行 `height width`，次行 inverse
   weight，随后 `height*width` 个权重）；无扩展名时尝试 `.fil`。

### 相关与参考点

- 计算的是**相关**（不翻转核）：
  `out(r,c) = Σ image(r + i - refRow, c + j - refCol) * mask[i,j] / invWeight`；
- 参考点 `refRow/refCol` 取所有非零权重掩膜区域的行列坐标均值并四舍五入
  （探针：仅在 `(0,2)` 有非零权重时，5×5 渐变图输出与输入相同）；
- 零权重位置不参与累加。

### 边界处理

- `mirrored`：reflect-101（边界不重复）；
- `continued`：边界值延续；
- `cyclic`：循环；
- 数值常量：边界外取该常量（探针 `margin=0`）；
- 探针 4 种边界模式（`mirrored`、`continued`、`cyclic`、`constant0`）
  均逐像素一致。

### 数值类型与舍入

- 输入/输出类型：byte、int2、uint2、real；
- 除法后：
  - 整数类型使用 `round`（半值远离 0：0.5→1、-0.5→-1、1.5→2），并按
    类型范围裁剪（byte: 0..255，uint2: 0..65535，int2:
    -32768..32767）；
  - real 保持实数结果；
- 探针覆盖正/负半值、byte/int2 输出、内核 inverse weight 16（高斯核）
  以及 5×5 渐变图。

## Ops 参数

- `filter_mask`（默认 `sobel`；内置名、CSV 元组或文件路径）
- `margin`（默认 `mirrored`；`mirrored/continued/cyclic` 或数值常量）

## 测试

- 新增 `vision_tests convolimage`
  （`tests/convol_image_test.cpp`）：
  - 4 种边界 + 2 组 inverse weight + 3 个内置核 + 4 个舍入边界 +
    参考点偏移，共 **14 checks，0 failure**。
- `ctest -C Release`：**67/67**。
- `vision_ops selftest`：**412 个已注册算子全 PASS**。

## 限制与未实现

- 没有实现 HALCON 针对可分离掩膜的 SIMD/缓存优化；结果一致但性能未
  专门对标。
- 两向量形式在 `h=w=2` 时与完整矩阵长度相同（均为 4 个权重），本实现
  按完整矩阵优先；该歧义情况未专门探针。
- 非方形/偶数尺寸掩膜的非零区域中心舍入规则只按文档实现，未单独探针
  所有组合。
- 输入 int1/int4 不支持（文档允许的类型为 byte/int2/uint2/real）。
- 未实现文件加载中的注释、扩展名搜索（除 `.fil`）、错误诊断细节。

## 当前统计

- 注册 412 / 有实现 412 / 未实现 1804；2D/应用相关 864。
