# 骨架算子族：skeleton / gray_skeleton / junctions_skeleton / split_skeleton_*

HALCON 20.11 对照实现。证据等级沿用仓库约定：
**【反编译】** = `halcon.dll` 的 Hex-Rays 伪代码；**【探针】** = 直接调用
HALCON 算子读回结果；**【Oracle】** = 逐像素/逐点 golden。

- 反编译树：`D:\Repos\ThirdParty\rea\_work\halcon_decomp\final\source\hlib\`
- 探针：`apps/probe/probe_skeleton_ops.cpp`（`build_skeleton_ops.bat`）
- 反编译/探针辅助：`apps/probe/analyze_jtable.py`、`analyze_junc.py`、
  `gray_skel_model.py`、`verify_gray_ops.py`
- 实现：`src/region/skeleton.*`、`src/region/skeleton_ops.*`、
  `src/filter/gray_skeleton.*`
- 测试：`vision_tests region` 的 `skeletonOpsTest()`
- 注册表算子（`vision_ops`）：`skeleton`、`gray_skeleton`、
  `junctions_skeleton`、`split_skeleton_lines`、`split_skeleton_region`

---

## 1. skeleton（区域细化）

`skeleton(Region : Skeleton : :)`。直接调用已经逐像素验证过的
`match::regionMorph::Thinning`（`IPThinning`，RVA `0x27DE500`，
`CIPSkel.c`）；本库的 `gen_contours_skeleton_xld` 与形状模型建模链共用同一
实现。空区域/补集返回空区域。

---

## 2. gray_skeleton（灰度细化）

### 2.1 签名与类型

`gray_skeleton(Image : GraySkeleton : :)`，输入/输出都是图像（不是 XLD）；
只接受 `byte` / `uint2`（HALCON 文档一致），其它类型本库抛
`std::invalid_argument`。多通道在 HALCON 中逐通道处理；本库的 `hv::Image`
是单通道，`vision_ops` 只处理当前平面。

### 2.2 算法（【反编译】`CIPGreySkel.c` + 【探针】）

对每个像素 **只做一次** 局部判定，不是迭代到不动点。探针：对 0,20,…,160
的斜坡连续调用两次，第二次会再削一层（输出整体左移一列），因此每次调用
只执行一遍。边界用**镜像**（`-1→0`、`n→n-1` 的反射），不是 0 填充。

对像素 `p`（灰度 `c`），令 8 邻域（顺序 `N,NE,E,SE,S,SW,W,NW`）中
`b[k] = gray(neighbor_k) >= c`。定义四个半平面：

```
upHalf = N && NE && NW && (2 行上)
dnHalf = S && SE && SW && (2 行下)
lfHalf = W && NW && SW && (2 列左)
rtHalf = E && NE && SE && (2 列右)
```

若 `upHalf|dnHalf|lfHalf|rtHalf == 0`，保留。否则要求存在“单坡”：

```
(!W && rtHalf) || (!E && lfHalf) || (!N && dnHalf) || (!S && upHalf)
```

再查 8 项连通性表 `TBL = {0,-2,-2,-1,0,1,1,1}`（`halcon.dll` RVA
`0x36EDC14`，探针 `probe_dump_table` 读回）：

```
sum = TBL[4*E + 2*SE + S] + TBL[4*S + 2*SW + W]
    + TBL[4*N + 2*NE + E] + TBL[4*W + 2*NW + N]
```

`sum < 0` 保留。全部通过时把 `p` 设为 **图像内** 4 邻域的最小值（比 `c`
小才写）。镜像边界只用于邻域比较；最小值不会取到图像外。

### 2.3 与 HALCON 的逐像素对拍

- 探针覆盖：单像素、3×3/5×5 方块、宽 2..7 的竖条、横条、对角 2 px、
  斜坡（9/16）、金字塔、双峰、三角形、台阶、边框、谷、随机 10×10、
  40 张随机 12×12；`uint2` 用例。
- 本库 C++ 实现与探针 golden：**22/22 张 byte 图逐像素差 0**；
  Python 模型在 40 张随机 12×12 上差 0；`uint2` 条带用例通过。
- 用法：`vision_ops run --op gray_skeleton --input x.png`。

---

## 3. junctions_skeleton（端点/分叉点）

`junctions_skeleton(Region : EndPoints, JuncPoints : :)`；输入 region，
输出两个 region。文档示例先 `skeleton` 再调用。

实现是 **3×3 邻域 256 项查表**：对每个前景像素按
`N,NE,E,SE,S,SW,W,NW` 组成 8 位图案，分别查端点表/分叉点表。两张表由
`probe_skeleton_ops jtable` 对 HALCON 逐图案枚举得到（`JT` 行），
存放在 `skeleton_ops.cpp` 的 `kEndLut` / `kJuncLut`（各 32 B）。

验证（【Oracle】）：40 张随机 16×16 区域，`skeleton` 后
- 端点 **543/543**，FP=0；
- 分叉点 **1403/1403**，FP=0。

命名形状（plus/T/L/X/直线/单点）的端点与分叉点均与 HALCON 逐像素一致。
注意端点不只“度=1”：两个相邻邻居（如 N+NE）也会被判为端点，查表已覆盖。

---

## 4. split_skeleton_lines / split_skeleton_region

### 4.1 语义（【反编译】`CIPLabel.c` `HSplitLine` / `HRLToLine.c` + 【探针】）

输入是单像素、无分支的骨架线（region，可多个分量）。先把线走成有序点列
（8 邻域；端点优先，闭环取扫描序首点），再递归切分：

```
split(i,j):
  dx = x[j]-x[i], dy = y[j]-y[i]
  if 端点重合: 在中点切分
  对 k in (i,j):
    t = ((x[k]-x[i])*dx + (y[k]-y[i])*dy) / (dx²+dy²)
    投影 = (x[i] + int(t*dx), y[i] + int(t*dy))     # 截断，与反编译一致
    d = |x[k]-投影x| + |y[k]-投影y|                  # L1，不是垂直距离
  取最大 d 的 k（严格大于，先到先得）
  if d > MaxDistance: split(i,k); 记录 k; split(k,j)
```

`MaxDistance` 按 HALCON 语义取 `>=1`（文档典型范围 1..500）。

- `split_skeleton_lines`：输出每段近似线的起止点（整数行列）。段端点按
  “切分点前一像素作为相邻两段公共端点”输出；对干净 L 形与 HALCON
  完全一致：`(2,2)-(7,2)`、`(7,2)-(8,9)`。
- `split_skeleton_region`：输出每段原始像素。切分点像素不属于任何一段
  （与 HALCON 的 L 形实测一致：corner 被丢掉）；直线不切分时输出原 region。

### 4.2 已知差异

- **线段方向**：`split_skeleton_lines` 的 `Begin*`/`End*` 谁在前取决于
  走线方向。HALCON 对水平线给 `(5,9)→(5,1)`、对 2 像素/行的对角线给
  `(5,9)→(1,1)`，本实现按扫描序端点给相反方向（垂直、45° 对角线、L 形
  一致）。线段坐标本身相同，比较时请按无序端点对。
- **拐点归属**：HALCON 的 region→line 转换（`HRLToLine`）在拐点/2 像素
  宽台阶处会丢掉或前移一个像素。本实现对阶梯形折线
  （`(2,2)-(2,6)-(6,6)-(6,9)`）的第二段端点可能比 HALCON 少 1 像素；
  直线、干净 L 形、圆弧、大阈值不切分等用例一致。
  `split_skeleton_region` 的段像素总数 = 输入像素数 − 切分点数（本实现）。

### 4.3 探针用例

`probe_skeleton_ops split` 输出：直线（水平/垂直/对角 1/对角 2）、L 形、
阶梯、圆弧、S 曲线，`MaxDistance=1/3` 的 lines/region 两种结果。
验证：`vision_tests region` 的 `split.lines.*` / `split.region.*` 与 HALCON
L 形 golden 完全一致。

---

## 5. 注册表 / GUI / 测试

| 算子 | 分类 | 输入 | 参数 | 输出 |
|---|---|---|---|---|
| `skeleton` | 区域 | Region | — | Region |
| `gray_skeleton` | 滤波器 | Image | — | Image |
| `junctions_skeleton` | 区域 | Region | — | Region ×2（端点、分叉点） |
| `split_skeleton_lines` | 区域 | Region | `max_distance`（默认 3） | XLD 线段 + 文本 |
| `split_skeleton_region` | 区域 | Region | `max_distance`（默认 3） | Region 数组 |

`vision_ops selftest` 对 5 个算子均 PASS；`vision_tests region` 覆盖
`gray_skeleton`（5 个 golden）、`junctions_skeleton`（6 组形状）、
`split_skeleton_*`（直线/L/大阈值）。

---

## 6. 性能

见 [SKELETON_SPEED.md](SKELETON_SPEED.md)（同一进程、同一 mask 对比）。
摘要（9344×3000）：

| 算子 | 本实现 | HALCON | 说明 |
|---|---:|---:|---|
| `gray_skeleton` | 293 ms | 5059 ms | **17.3× 更快**；本实现单次线性扫描 |
| `skeleton` | 251 ms | 152 ms | 约 1.5× 慢（IPThinning 标量版） |
| `junctions_skeleton` | 6.1 ms | 8.5 ms | 1.39× 快（按 run 遍历 + 256 项表） |
| `split_lines_big`（4353 px） | 0.067 ms | 0.079 ms | **1.18× 快** |
| `split_region_big`（4353 px） | 0.113 ms | 0.214 ms | **1.89× 快** |

`split_skeleton_*` 在 512²/1024² 的整组分支上与 HALCON 持平或更快；
“1411 条分支逐个调用”时约慢 3×，原因是 HALCON 接受 region 数组、
一次 C 循环完成，而本实现是每 Region 一次调用。已提供
`splitSkeletonLines/splitSkeletonRegion(const std::vector<Region>&, int)`
批量重载（对应 region-array 语义）。
