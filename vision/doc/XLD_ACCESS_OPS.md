# get_polygon_xld / get_lines_xld 批次（2026-12-19，2 个 XLD Access 算子）

本批新增 2 个 XLD Access 算子：

- `get_polygon_xld`
- `get_lines_xld`

实现：`src/region/xld_access.h/.cpp`。

## HALCON 探针确认的语义

探针：`apps/probe/probe_get_polygon_xld.cpp`  
golden：`tests/data/halcon_get_polygon_xld_golden.txt`

探针覆盖 10 组：

- `open`：4 点折线；
- `closed`：首末点重复的 5 点闭合折线；
- `diag` / `diag2`：两种对角线方向；
- `left` / `right`：水平向左、向右；
- `downleft`：左下；
- `up` / `down2`：竖直向上、向下；
- `upleft`：左上。

### get_polygon_xld

- 输入 XLD 的逐点坐标原样返回为 `row`、`column`。
- `length[i]` 为点 `i` 到点 `i+1` 的欧氏距离，`i=0..n-2`；
  最后一个点的 `length` 为 0，`phi` 为 0。
- `phi` 约定（探针确认）：
  - `phi = atan2(列差, 行差)`，归一化到 `[0, π)`：
    - 负角加 π；角度 π 归到 0；
  - 竖直向下、向上均得到 0；
  - 水平向左、向右均得到 π/2；
  - 右下方向得到约 1.107，左下约 2.034，左上约 1.107；
- 闭合轮廓若在末尾重复首点，末点仍保留为单独一点，其
  `length/phi` 为 0；首末重复点之间的线段计入倒数第二个点的
  `length/phi`，不额外生成首尾段。
- 输出 length/phi 按 HALCON 探针保留 float 精度（测试容差 1e-5）。

### get_lines_xld

- 每对相邻点产生一条线：`n-1` 条；
- 每条线返回：
  - `beginRow`、`beginCol`、`endRow`、`endCol`
  - `length`
  - `phi`（同上 `[0,π)` 约定）；
- 首末点重复的闭合折线，末尾重复点使最后一条线为
  “倒数第二点 → 重复首点”；不再额外增加隐式闭合线段。
- 点数 <2 时返回空。

## Ops 参数与输出

两个算子均：

- 输入：`InputKind::Contour`
- 无额外参数
- 输出：文本形式的逐点/逐线坐标、长度和方向（不生成新图标对象）

## 测试

- 新增 `vision_tests getpolygonxld`
  （`tests/get_polygon_xld_test.cpp`）：
  - 10 组 ×（polygon + lines）= **20 checks，0 failure**。
- 既有 XLD Access 回归：
  - `vision_tests xldaccess`：20 checks，0 failure；
  - `vision_tests xldcreate`：16 checks，0 failure。
- `ctest -C Release`：**62/62**。
- `vision_ops selftest`：**407 个已注册算子全部 PASS**。

## 限制与未实现

- 输入统一按 XLD 逐点序列解释；`gen_polygons_xld` 生成的多边形
  与普通 XLD 轮廓在库内均为 `XldCont`，未额外区分 HALCON 的
  `HXLDPoly` 对象类型。
- Ops 层以文本输出为主，不生成图元数组；大轮廓文本未做容量限制
  （与其它 access ops 的文本格式一致）。
- `get_parallels_xld` 仍需 XLD parallels 结构，未实现。
- 未覆盖空轮廓、单点轮廓、零长度内部线段等极端输出的
  length/phi 具体值；本实现中 n<2 时 lines 为空、polygon 最后点
  归零。
- 角度按探针的 `[0,π)` 归一化；HALCON 对非典型角度（如重复点、
  精确 π）的边缘约定未单独探针。

## 当前统计

- 注册 407 / 有实现 407 / 未实现 1809；2D/应用相关 869。
