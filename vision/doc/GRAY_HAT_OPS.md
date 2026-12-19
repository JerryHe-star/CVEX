# gray_tophat / gray_bothat 批次（2026-12-19，2 个灰度形态学算子）

本批新增 2 个 Morphology/Gray Values 算子：

- `gray_tophat`
- `gray_bothat`

实现：`src/morphology/gray_morphology.h/.cpp`。

## HALCON 探针确认的语义

探针：`apps/probe/probe_gray_hat.cpp`  
golden：`tests/data/halcon_gray_hat_golden.txt`

- `gray_tophat = Image - gray_opening(Image, SE)`；
- `gray_bothat = gray_closing(Image, SE) - Image`；
- 探针：
  - 输入 5×5 byte 图像（含内部高点 20）；
  - SE 为 `GenImageConst("byte",3,3)` 的全域 3×3 全 0 平结构元；
  - top/bottom 两张输出与 HALCON 逐像素一致；
- 结构元参考点按 SE 图像尺寸 `(height/2, width/2)`，复用库内
  `GraySe` 的 `anchorRow/anchorCol` 和 `grayOpening`/`grayClosing`；
- 本批 probe 中 top hat 把内部高点及边缘差异暴露出来，bottom hat
  填充低值中心，2 组输出一致。

## Ops 参数

- `second_file`：SE 图像路径；空 = 3×3 全 0 byte 平 SE

当前 Ops 层将 SE 图像的整个矩形作为 domain（不支持图像 domain
遮罩），参考点为 `(height/2, width/2)`；若输入图像为 real，SE 会转换
为 real；输入图像仅支持 byte/real（与现有 `gray_opening`/`gray_closing`
的限制一致）。当前 `GraySe` 按 SE 图像像素值参与形态学运算。

## 测试

- 新增 `vision_tests grayhat`
  （`tests/gray_hat_test.cpp`）：
  - 2 checks（top/bottom），0 failure。
- `ctest -C Release`：**79/79**。
- `vision_ops selftest`：**426 个已注册算子全部 PASS**。

## 限制与未实现

- SE 的 domain 目前固定为整幅 SE 图像矩形，不支持 `read_gray_se`
  文件里的任意 domain/非矩形遮罩。
- 不支持 uint2 输入/SE；现有灰度形态学只实现 byte/real。
- Ops 层仅暴露 `second_file` 加载的灰度 SE，未暴露任意区域 SE；
  库函数可通过 `GraySe` 指定 domain/anchor。
- 未单独探针非平坦 SE、real 输入、不同 SE 尺寸/锚点、空 SE、并发/
  边界裁剪等行为。
- 返回值与子图像运算共享现有灰度算术的 clipping 行为，未单独验证
  溢出边界。

## 当前统计

- 注册 426 / 有实现 426 / 未实现 1790；2D/应用相关 850。
