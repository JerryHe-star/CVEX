# expand_domain_gray 批次（2026-12-19，1 个图像 domain 算子）

本批新增 1 个 Filters/Misc 算子：

- `expand_domain_gray`

实现：`src/region/domain_ops.h/.cpp`（新增 `expandDomainGray`）。

## HALCON 探针确认的语义

探针：

- `apps/probe/probe_expand_domain_gray.cpp`（矩形 domain，range=1/2）
- `apps/probe/probe_expand_domain_gray2.cpp`（L 形 domain，range=1）

golden：`tests/data/halcon_expand_domain_gray_golden.txt`

- 将 domain 边界的灰度值向外复制 `ExpansionRange` 像素，并把 domain
  扩大同样范围；
- 探针：
  - 7×7 图像值 `r*7+c`，domain=(2,2)-(4,4)：
    - range=1：domain area=25、bbox=(1,1)-(5,5)，边界值按行/列
      复制（如上方复制16/17/18，下方复制30/31/32）；
    - range=2：domain area=49、bbox=(0,0)-(6,6)，灰度按最近边界
      值复制；
  - 7×7 图像值 `r*10+c`，L 形 domain（row2 cols2..4 + col2
    rows3..4），range=1：area=21、bbox=(1,1)-(5,5)；
    - 输出显示先做**竖直方向**扩张再做水平方向扩张：
      row3 cols3/4 得到上方 row2 的23/24，row3 col1 得到同列边界
      32，row4 col3 得到42；
  - 3 组 domain area/bbox 与7×7灰度值全部一致；
- 实现：
  - 先对 region 做 range 轮竖直（上/下）扩张，再做 range 轮水平
    （左/右）扩张；每轮以扩张前 mask 为源，避免同轮链式传播；
  - 扩张时复制源像素灰度，最终 domain 外像素置0；
  - 返回处理后的图像与扩张后的 Region。

## Ops 参数

- `expansion_range`（默认2）

输入为 `InputKind::ImageAndRegion`：当前 Region 作为输入 domain；
输出图像和扩张后的 domain Region。输出文本包含图像统计、size 与
domain area。

## 测试

- 新增 `vision_tests expanddomaingray`
  （`tests/expand_domain_gray_test.cpp`）：
  - 3 checks，0 failure。
- `ctest -C Release`：**94/94**。
- `vision_ops selftest`：**448 个已注册算子全部 PASS**。

## 限制与未实现

- 仅探针 byte 图像、矩形和 L 形 domain、range=1/2；uint2/int2/
  int4/real、复杂多连通 domain、带孔 domain 未逐项验证。
- 实现支持 Byte/Int1/Int2/UInt2/Int4/Float，但只有 byte 经过探针。
- 竖直/水平扩张顺序与同轮冲突时“上优先、下其次；左优先、右其次”
  的规则由 L 形探针归纳，未覆盖所有 tie 场景。
- domain 外输出置0是依据 HALCON 探针 GetGrayval 结果；HALCON 底层
  非 domain 像素是否保留原值未进一步验证。
- 未实现多通道图像逐通道行为。

## 当前统计

- 注册 448 / 有实现 448 / 未实现 1768；2D/应用相关 828。
