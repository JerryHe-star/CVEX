# HALCON region_features / shape_trans 反编译
## 特征码表、64 路跳转、形态变换的绘制原语与像素约定

> 目标：`halcon.dll` 20.11（标准版，未加壳，ImageBase `0x180000000`）。
> 证据等级：
> - **【反编译】** Hex-Rays 伪代码 / capstone 反汇编，附 RVA；
> - **【探针】** 用 HALCON 20.11 建对象、调算子，读取返回值/RL；
> - **【Oracle】** 公开算子（`smallest_circle`、`inner_rectangle1`、
>   `gen_circle` 等）对拍；
> - **【推断】** 由字段/控制流推出，未逐条闭环。
>
> 反编译树：`rea/_work/halcon_decomp/final/source/hlib/region/`。
> 本次分析中若干大函数被 Hex-Rays 截断（`.pdata` 只给出第一段），
> 缺失段用 `_work/flow.py` + capstone 递归下降补读，文中标注了
> “反汇编补读”的地址。
> 探针：`rea/_work/rt_probe/region_features_probe.cpp`（输出 `out.txt`）。

---

## 0. 结论速览

1. **算子注册**（知识表，条目 0x128 字节）：
   - `region_features`：条目序号 **1702**，CIP 函数名 `CShapeFeatures`，
     入口 **RVA 0x27D7C40**；知识表名字在 `table+503808`。
   - `shape_trans`：条目序号 **508**，CIP 函数名 `CIPShapeTrans`，
     入口 **RVA 0x27EB560**；知识表名字在 `table+150384`。
2. **region_features 是“名称→64 个特征码”的 if 链 + 64 路跳转表**。
   - 名称匹配在 CIP 包装器 `0x27D7C40`（RVA 之前 0x27D7C40–0x27D914C），
     逐字节比较字符串；前缀组 `rect2_`、`moments_` 用 `strncmp` 先比 6/8 字节。
   - 跳转表在 **RVA 0x378DB68**，64 个 int16 相对偏移，基址 `0x27D92CF`；
     越界（>0x3F）直接跳过该特征。
   - 每个 case 调用一个 `HRL*` 原语，把 double 写进
     `[region-major]` 的输出局部数组，最后 `HPPutPElem(type=2)` 发布。
3. **shape_trans 是字符串 if 链**，20.11 只接受 **9 个值**：
   `inner_center`、`rectangle1`、`outer_circle`、`circle`（`outer_circle`
   的别名）、`inner_circle`、`rectangle2`、`ellipse`、`inner_rectangle1`、
   `convex`。**没有 `inner_rectangle2`**（传它会报 1301）。
4. 每个模式都是“**求几何参数（HRL 原语）→ 用绘制原语生成 region**”：
   `HRLCircle` / `HRLRectangle1` / `HRLRectangle2` / `HRLEllipse` /
   `HRLConvex` / `IPThinning`。结果默认按 `clip_region` 裁到当前图像域。
5. **像素约定**：Region 坐标是整数像素中心；进入圆形/椭圆/旋转矩形
   绘制原语前，中心会 `+0.5` 转成“连续坐标（像素中心=整数+0.5）”。
   圆形/椭圆的包围范围用 `vroundsd`（四舍六入到最近偶数）取整。
6. Oracle 等价关系（已逐项对拍）：
   - `outer_circle` ≡ `gen_circle(SmallestCircle(Region))`
   - `inner_circle` ≡ `gen_circle(InnerCircle(Region))`
   - `rectangle1` ≡ `gen_rectangle1(SmallestRectangle1(Region))`
   - `rectangle2` ≡ `gen_rectangle2(SmallestRectangle2(Region))`
   - `ellipse` ≡ `gen_ellipse(round(AreaCenter), EllipticAxis(Region))`
   - `inner_rectangle1` ≡ `gen_rectangle1(InnerRectangle1(Region))`
   - `convex` ≡ 凸包；`inner_center` ≡ 细化骨架上离质心最近的单个像素。
7. **select_shape_proto** 不是 64 特征筛选，而是 7 个“区域间关系”特征
   （covers / fits / overlaps_abs / overlaps_rel / distance_center /
   distance_contour / distance_dilate）；Pattern 元组先求并，比较是闭区间
   且 NaN 不通过。见 §9。
8. **connection** 是段级扫描线并查集（8 连通默认，4/8 由
   `set_system('neighborhood')` 决定）；**union2 不是逐元素配对**——
   先把 Region2 整体求并，再逐个并入 Region1，输出个数等于 |Region1|。
   见 §10。

---

## 1. 注册与入口

### 1.1 知识表条目

| 算子 | 表内偏移 | 序号 | CIP 名 | 入口 RVA | 证据 |
|---|---:|---:|---|---|---|
| `region_features` | +503808 | 1702 | `CShapeFeatures` | `0x27D7C40` | `unknown/rva_00060000.c:3061`【反编译】 |
| `shape_trans` | +150384 | 508 | `CIPShapeTrans` | `0x27EB560` | `unknown/rva_00020000.c:778`【反编译】 |

- 条目布局：`+0x10` = 算子名，`+0x18` = CIP 名；函数指针表
  `qword_183CAD668 + 16*序号`。校验：`503808 = 1702*0x128 + 0x10`，
  `150384 = 508*0x128 + 0x10`。
- 参数签名串：
  - `region_features`：`"SsFF"`（`table+504152`）；
  - `shape_trans`：`"ssI"`（`table+150728`）。
  与 CIP 内部实际读取的参数槽一致（见下）。

### 1.2 入口分派

`region_features` 的函数表里只有一个入口 `sub_1827D7C40`，它直接调用
`sub_1827D9154`；`shape_trans` 的入口 `sub_1827EB560` 先看 CPU 特性
字 `qword_183DA4D40 & 0x9D97FF`：

```c
// RVA 0x27EB560（CIPThickness.c:2613）【反编译】
if ((cpu & 0x9D97FF) == 0x9D97FF) return sub_1827EB5A0(...); // AVX 路径
if ((cpu & 1) != 0)               return sub_1827EC7A0(...); // SSE 路径
```

两条路径的模式链和调用的 HRL 原语相同，只是内联的 SIMD 内核不同。
下文以 `sub_1827EB5A0`（RVA `0x27EB5A0`）为准。

---

## 2. region_features

### 2.1 调用链

```text
CCallHProc
  └─ CIP 入口 sub_1827D7C40 (RVA 0x27D7C40)
       ├─ HNoInpObj / HPGetPPar(1) / 类型检查（每个元素必须是 string，tag&4）
       ├─ IOSpyCPar(1)                     // 字符串参数落到本地
       ├─ HXAllocTmp(4 * nFeatures)        // 特征码数组 int32[]
       ├─ 名称 if 链：字符串 → 特征码 0..63
       └─ sub_1827D9154 (RVA 0x27D9154)    // 工作函数
            ├─ HAccessGlVar(7)             // 输入对象数 / 全局计数
            ├─ HXAllocLocal(8 * nObj * nFeat) // double 输出缓冲
            ├─ 逐 region：HPGetObj / HPGetFDRL
            │    └─ 逐 feature：64 路跳转表（RVA 0x378DB68）
            │         └─ HRL* 原语 → 写 double
            ├─ HConvertLocalToGlobal
            ├─ HPPutPElem(type=2)          // 发布 double 元组
            └─ HXFreeTmp
```

证据：
- 包装器：`CIPSelectReg.c:3968`（RVA 0x27D7C40）【反编译】；
- 工作函数：`CIPSelectReg.c:4060`（RVA 0x27D9154）【反编译】；
  其后续段 `0x27D91F6–0x27DA6CF` 未被 Hex-Rays 输出，用 capstone
  递归下降补读【反汇编补读】；
- 跳跃表：RVA `0x378DB68`，64×int16【反编译+补读】。

### 2.2 参数与错误码

| 检查 | 失败返回 | 含义 |
|---|---:|---|
| `HNoInpObj` 失败/无对象 | 1401 | 输入对象为空 |
| `Features` 元素不是 string | 1201 | 类型错 |
| `Features` 长度 ≤ 0 | 1401 | 空特征元组 |
| 未知特征名 | **3101** | `Unknown feature`（Oracle 实测） |
| `HAccessGlVar` / 分配失败 | 透传 | — |

`region_features` 允许**重复特征名**；输出按“**每个 region 一段、
段内按请求顺序**”排列（见 §2.4）。

### 2.3 名称 → 特征码（CIP 包装器）

包装器是一棵逐字节比较的 if 链（约 0xE00 字节），不是哈希表。需要注意
两个**前缀组**：

- `rect2_`（`strncmp(..., "rect2_", 6)`，RVA 0x27D87A8）→
  后续比较 `phi` / `len1` / `len2`；
- `moments_`（`strncmp(..., "moments_", 8)`，RVA 0x27D88AA）→
  后续比较 26 个矩特征名。

因此 **`len1`、`m11` 这类裸名不被接受**，必须写 `rect2_len1`、
`moments_m11`（Oracle 实测报 3101）。

**别名**（同一条比较链跳到同一 store）：

| 别名 | 等价 canonical | 证据 |
|---|---|---|
| `line` | `row` | 跳转到 store 1（0x27D7E0B）【反编译】 |
| `line1` | `row1` | 跳转到 store 52（0x27D8139） |
| `line2` | `row2` | 跳转到 store 54（0x27D81CD） |
| `radius` | `outer_radius` | 跳转到 store 20（0x27D9127） |

Oracle：`line=4.21875`（=row）、`line1=0`（=row1）、`line2=10`（=row2）、
`radius=7.57107`（=outer_radius）。

### 2.4 64 个特征码总表

跳跃表在 `0x378DB68`，`target = 0x27D92CF + (int16)table[code]`。
每个 case 的末尾就是下一个特征的循环（`0x27DA695`）。下表“原语”列
是 case 内唯一的 HRL 调用（除 0/1/2 用缓存读取器 `sub_180201C20`）。

| code | canonical name | 原语 / RVA | 说明 |
|---:|---|---|---|
| 0 | `area` | `sub_180201C20` (RVA 0x201C20) | 读 RL 缓存的 area（`+0xB8`） |
| 1 | `row` | 同上 | 缓存质心行（`+0xA8`，double） |
| 2 | `column` | 同上 | 缓存质心列（`+0xB0`，double） |
| 3 | `circularity` | `HRLCircularity` 0x28616A0 | `min(1, area/(π·rmax²))`，见 §2.6 |
| 4 | `compactness` | `HRLCompactness` 0x27FAF00 | `max(1, U²/(4π·area))` |
| 5 | `connect_num` | `HRLNumComponents` 0x2807640 | 连通分量数 |
| 6 | `holes_num` | `HRLNumHoles` 0x2807820 | 孔数 |
| 7 | `contlength` | `HRLContLength` 0x27FABC0 | 轮廓长度 |
| 8 | `convexity` | `HRLConvexity` 0x28630A0 | `min(1, area/area(convex hull))` |
| 9 | `rectangularity` | `HRLRectangularity` 0x2861C40 | 面积 / 最小外接矩形面积 |
| 10 | `max_diameter` | `HRLMaxDist` 0x28501C0 | 区域内最大点对距离 |
| 11 | `anisometry` | `HRLExcentricity` 0x28557D0 输出 1 | `ra/rb` |
| 12 | `bulkiness` | 输出 2 | `π·ra·rb/area` |
| 13 | `struct_factor` | 输出 3 | `anisometry·bulkiness−1` |
| 14 | `ra` | `HRLEllipseAxis` 0x28552A0 输出 1 | 等效椭圆长半轴 |
| 15 | `rb` | 输出 2 | 等效椭圆短半轴 |
| 16 | `phi` | 输出 3 | 等效椭圆角度 |
| 17 | `euler_number` | `HRLEulerNumber` 0x2856D20 | 欧拉数 |
| 18 | `area_holes` | `HRLAreaHoles` 0x27F4CC0 | 孔洞总面积 |
| 19 | `inner_radius` | `HRLInnerCircle` 0x28584E0 | 最大内切圆半径 |
| 20 | `outer_radius` | `HRLSmallestCircle` 0x284F9C0 | 最小外接圆半径 |
| 21 | `moments_m11` | `HRLMoments` 0x2854340 输出 1 | 二阶矩 m11 |
| 22 | `moments_m20` | 输出 2 | m20 |
| 23 | `moments_m02` | 输出 3 | m02 |
| 24 | `moments_ia` | 输出 4 | 主惯性矩 ia |
| 25 | `moments_ib` | 输出 5 | 主惯性矩 ib |
| 26 | `moments_m11_invar` | `HRLNormMoments` 0x2854EC0 输出 1 | m11/area² |
| 27 | `moments_m20_invar` | 输出 2 | m20/area² |
| 28 | `moments_m02_invar` | 输出 3 | m02/area² |
| 29 | `moments_phi1` | `HRL2ndInvar` 0x2854FC0 输出 1 | m20+m02（归一化后） |
| 30 | `moments_phi2` | 输出 2 | (m20−m02)²+4·m11² |
| 31 | `moments_m21` | `HRL3Moments` 0x2851DC0 输出 1 | 三阶矩 |
| 32 | `moments_m12` | 输出 2 | |
| 33 | `moments_m03` | 输出 3 | |
| 34 | `moments_m30` | 输出 4 | |
| 35 | `moments_m21_invar` | `HRL3NormMoments` 0x2852380 输出 1 | 三阶归一化 |
| 36 | `moments_m12_invar` | 输出 2 | |
| 37 | `moments_m03_invar` | 输出 3 | |
| 38 | `moments_m30_invar` | 输出 4 | |
| 39 | `moments_i1` | `HRL23CentralMoments` 0x2852B60 输出 1 | 2/3 阶中心矩不变量 |
| 40 | `moments_i2` | 输出 2 | |
| 41 | `moments_i3` | 输出 3 | |
| 42 | `moments_i4` | 输出 4 | |
| 43 | `moments_psi1` | `HRL23NormCentralMoments` 0x2853680 输出 1 | 归一化版本 |
| 44 | `moments_psi2` | 输出 2 | |
| 45 | `moments_psi3` | 输出 3 | |
| 46 | `moments_psi4` | 输出 4 | |
| 47 | `orientation` | `HRLOrientation` 0x2856300 | 主轴方向 |
| 48 | `dist_mean` | `HRLContDist` 0x2857D60 输出 1 | 轮廓点到中心距离均值 |
| 49 | `dist_deviation` | 输出 2 | 距离标准差 |
| 50 | `roundness` | 输出 3 | 圆度（距离谱） |
| 51 | `num_sides` | 输出 4 | 等效边数 |
| 52 | `row1` | `HRLBorder` 0x27F5380 输出 1 | bbox 上边界 |
| 53 | `column1` | 输出 2 | bbox 左边界 |
| 54 | `row2` | 输出 3 | bbox 下边界 |
| 55 | `column2` | 输出 4 | bbox 右边界 |
| 56 | `width` | 同 `HRLBorder` | `column2−column1+1` |
| 57 | `height` | 同 `HRLBorder` | `row2−row1+1` |
| 58 | `ratio` | 同 `HRLBorder` | **height/width**（`divsd` 顺序见 0x27D9509） |
| 59 | `rect2_phi` | `HRLSmallestRectangle` 0x284E200 输出 3 | 最小外接矩形角度 |
| 60 | `rect2_len1` | 输出 4 | 半边长（HALCON `smallest_rectangle2` 约定） |
| 61 | `rect2_len2` | 输出 5 | 另一半边长 |
| 62 | `inner_width` | `HRLInnerRectangle1` 0x285A700 | `col2−col1+1` |
| 63 | `inner_height` | 同 `HRLInnerRectangle1` | `row2−row1+1` |

> 说明：`HRL*` 中的 `HRL` 系列大多是 0x38 字节的 CPU 分派桩
> （SSE/AVX 两套），上表给的是**桩地址**；真正的数学在分派目标里。
> 0/1/2 的 `sub_180201C20` 是三行读取器：检查 `+0x11 bit7`，命中则
> 直接取 `+0xB8/+0xA8/+0xB0` 的缓存值。

### 2.5 工作函数与输出布局

工作函数（RVA `0x27D9154`）核心循环（capstone 补读）：

```asm
; 0x27D9220 外层：region 序号 rbx（1-based）
;   rsi = (rbx-1) * nFeatures
; 0x27D92A0 内层：feature 序号 rbp
mov   edx, [codeArray + rbp*4]     ; 特征码
cmp   edx, 0x3F
ja    next_feature                  ; 越界直接跳过
lea   r10, [0x180000000]            ; = RIP 对齐后的常量基
movzx eax, word ptr [r10 + rdx*2 + 0x378DB68]
lea   rax, [r10 + rax + 0x27D92CF]
jmp   rax
; 各 case：计算 → movsd [outBuf + rsi*8], xmm0
```

- 输出缓冲大小 = `8 · nObj · nFeat`（`HXAllocLocal`，行 0x383）。
- 写出时 `HPPutPElem(..., type=2)`，即 double 元组。
- **布局是 region-major**：`out[(region-1)*nFeat + feature]`。
  Oracle：2 个 region × `[area,row]` → `121,5,121,105`
  （实测 3 个 region 时 `121,5 / 121,105 / 121,5`）。

### 2.6 关键公式（已按汇编还原并用探针验证）

**(a) area / row / column**：读 RL 缓存。缓存无效时由 `HRLCalcArea`
计算并写回 `+0xB8`（面积，int）、`+0xA8/+0xB0`（质心，double）。

**(b) circularity**（`sub_1828616E0`，RVA 0x28616E0）：

```text
rmax = max over region pixels of ||pixel − centroid||    // 2D 欧氏
if rmax < 0.1:            C = 0
else:                     C = min(1, area / (π · rmax²))
```

- 汇编：0x28617E0 循环取 run 两端点算 `(row−r0)²+(col−c0)²` 的最大值；
  0x28618EF `vsqrtsd`；0x2861901 乘 π（常量 `0x378F368`）；
  0x286191C `vminsd` 与 1.0。
- 若 `proc+0x50` 指向的对象里 `+0x1F88/+0x1F98` 两个 float 不相等
  （推断是行/列像素尺寸，非 1:1 时走各向异性），走 0x2861880 分支，
  先按比例缩放行/列再算距离（见 §5 未闭环 2）。
- Oracle：L 形 area=96、质心 (4.21875,4.21875)，
  最远像素 (0,10)/(10,0) 给出 `rmax²=51.2208`（rmax≈7.157）→
  `96/(π·51.2208)=0.59659`，与 `region_features` 输出一致。

**(c) compactness**（`HRLCompactness`，0x27FAF00）：

```text
U = contlength(region)                    // HContLength 或缓存 +0x30
compactness = max(1.0, U² / (area · 4π))
```

Oracle：L 形 `39.4142² / (96·12.56637) = 1.28773`，与输出一致。

**(d) convexity**（`HRLConvexity`，0x28630A0）：

```text
convexity = min(1.0, area / area(convex_hull(region)))
```

结果缓存到 `RL+56`，并置 `RL+0x11 bit1`。注意 `HRLConvex` 有快速路径：
region 带“凸原始 region”标志（`gen_circle` / `gen_ellipse` /
`gen_rectangle1` / `gen_rectangle2` 创建）时直接返回输入，因此
`gen_circle` 的圆盘 region 的 convexity 是 1.0（本库用
`hv::Region::convexPrimitive()` 复刻该标志）。

**(e) anisometry / bulkiness / struct_factor**（`HRLExcentricity`）：

```text
anisometry   = ra / rb
bulkiness    = π·ra·rb / area
struct_factor= anisometry·bulkiness − 1 = π·ra²/area − 1   (ra ≥ rb)
```

Oracle：L 形 ra=6.95222、rb=4.96996、area=96 →
1.39885 / 1.13072 / 0.581705，三项与 `region_features` 完全一致。

**(f) 矩**：

```text
moments_*_invar = moments_* / area²          // HRLNormMoments
phi1 = m20 + m02                              // 归一化后
phi2 = (m20 − m02)² + 4·m11²                  // 归一化后
```

- `HRL2ndInvar` 0x2855000：`vaddsd`/`vsubsd` 后
  `vfmadd132sd m11², 4.0`（常量 `0x378F118=4.0`）。
- Oracle：L 形 `m20=m02=876.406, m11=−283.594, area=96` →
  `phi1=(876.406·2)/9216=0.190192`，
  `phi2=(4·283.594²)/9216²=0.00378764`，与输出一致。

### 2.7 Oracle 探针（L 形，面积 96）

`region_features` 的完整输出（`rt_probe/out.txt`）：

```text
area 96 | row 4.21875 | column 4.21875
circularity 0.59659 | compactness 1.28773 | contlength 39.4142
convexity 0.90566 | rectangularity 0.68932 | max_diameter 14.1421
ra 6.95222 | rb 4.96996 | phi 0.785398 | anisometry 1.39885
bulkiness 1.13072 | struct_factor 0.581705
inner_radius 3.5 | outer_radius 7.57107
dist_mean 4.43046 | dist_deviation 1.26561 | roundness 0.714339 | num_sides 2.55043
connect_num 1 | holes_num 0 | area_holes 0 | euler_number 1 | orientation 0.785398
row1 0 | column1 0 | row2 10 | column2 10 | width 11 | height 11 | ratio 1
rect2_phi 1.5708 | rect2_len1 5 | rect2_len2 5
inner_width 11 | inner_height 6
moments_m11 −283.594 | moments_m20 876.406 | moments_m02 876.406
moments_ia 1160 | moments_ib 592.812
moments_phi1 0.190192 | moments_phi2 0.00378764
```

错误行为 Oracle：

```text
m11 / m20 / len1 / len2 / phi1 / bogus_feature
    -> HALCON error #3101: Unknown feature
```

---

## 3. shape_trans

### 3.1 入口与参数

CIP 入口 `0x27EB560` → `sub_1827EB5A0`（AVX）/ `sub_1827EC7A0`（SSE）。
公共前置（`CIPThickness.c:2628` 起，RVA 0x27EB5A0）【反编译】：

- 读取 3 个全局变量：`HAccessGlVar(62/63/45)`，分别对应
  **当前图像宽/高/clip 相关标志**（供绘制后的 `HRLClipImsize` 用）；
- `HPGetPPar(1)` 取 `Type`，长度必须为 1，否则返回 **1401**；
- 元素必须是 string，否则跳到 `0x27EC740` 的错误路径
  （按 HALCON 惯例为 **1201**，该块未被 Hex-Rays 输出）；
- `HCheckObjNum(1,1)` 保证至少有一个 region；
- 逐 region（RVA 0x27EB760 `HPGetObj/HPGetFDRL`），对每个 region
  取 `runs` 后进入模式链。

### 3.2 模式链（RVA 0x27EB940 起）

```text
0x27EB940  "inner_center"
0x27EBDE5  "rectangle1"
0x27EBE1E  "outer_circle"
0x27EBE53  "circle"          // 与 outer_circle 同一个处理块
0x27EBF82  "inner_circle"
0x27EC195  "rectangle2"
0x27EC2ED  "ellipse"
0x27EC326  "inner_rectangle1"
0x27EC423  "convex"
0x27EC75A  未知 -> return 0x515 (1301, Wrong value of control parameter)
```

- 比较方式是逐字节 if 链，**没有前缀/哈希**；
- 20.11 **不接受 `inner_rectangle2`**：Oracle 报
  `#1301 Wrong value of control parameter 1`；
- `circle` 是 `outer_circle` 的别名（Oracle 结果逐字段相同）。

### 3.3 各模式的实现

所有模式都先分配输出 RL，再调用绘制原语；绘制完成后走
`0x27EB800`（`HPNewRegion` + 释放临时 RL）。分配容量是保守上界：

| 模式 | 几何参数原语 | 绘制原语 | 分配行数/段数上界 | 代码地址 |
|---|---|---|---|---|
| `inner_center` | 反复 `IPThinning` 得骨架 | 单像素 region | 1 | 0x27EB9E0 |
| `rectangle1` | `HRLBorder` (row1,col1,row2,col2) | `HRLRectangle1` | `row2−row1+1` | 0x27EC0B1 |
| `outer_circle` / `circle` | `HRLSmallestCircle` (row,col,r) | `HRLCircle` | `trunc(2r+5)` | 0x27EBE8C |
| `inner_circle` | `HRLInnerCircle` (row,col,r) | `HRLCircle` | `trunc(2r+5)` | 0x27EBFBB |
| `rectangle2` | `HRLSmallestRectangle` (row,col,phi,len1,len2) | `HRLRectangle2` | `trunc(4(len1+len2)+5)` | 0x27EC1CE |
| `ellipse` | `HRLCalcArea` 质心 + `HRLEllipseAxis` (ra,rb,phi) | `HRLEllipse` | `trunc(4(ra+rb)+5)` | 0x27EC4ED |
| `inner_rectangle1` | `HRLInnerRectangle1` | `HRLRectangle1` | `row2−row1+1` | 0x27EC35F |
| `convex` | `HRLCopy` + `HRLConvex` | 原地凸包 | `2·max(nRuns, height)` | 0x27EC45C |

原语 RVA：

| 原语 | RVA | 备注 |
|---|---:|---|
| `HRLBorder` | 0x27F5380 | 输出 bbox（4 个 int） |
| `HRLRectangle1` | 0x280E240 | (row1,col1,row2,col2,value,outRL) |
| `HRLSmallestCircle` | 0x284F9C0 | 输出 (row,col,radius)，单 run 有闭式 |
| `HRLInnerCircle` | 0x28584E0 | 输出 (row,col,radius) |
| `HRLCircle` | 0x280A3C0 | 按 CPU 标志转 `HRLSCircle`/`HRLSEllipse` |
| `HRLSmallestRectangle` | 0x284E200 | 输出 (row,col,phi,len1,len2) |
| `HRLRectangle2` | 0x2860500 | 旋转矩形栅格化 |
| `HRLCalcArea` | 0x27F2CA0 | 面积 + 质心 |
| `HRLEllipseAxis` | 0x28552A0 | 输出 (ra,rb,phi) |
| `HRLEllipse` | 0x280FC40 | 椭圆栅格化 |
| `HRLInnerRectangle1` | 0x285A700 | 最大内接轴对齐矩形 |
| `HRLConvex` | 0x27FB5C0 | 原地凸包 |
| `HRLCopy` | 0x2808C30 | 复制 RL |
| `IPThinning` | 0x27DE500 | 骨架细化 |
| `HIncrRL` | 0x7949A0 | 细化输出容量不足时增大后重试 |

### 3.4 像素、舍入与裁剪约定

**(a) 中心 +0.5。** Region 坐标是整数像素中心；圆形/椭圆/旋转矩形的
内部几何用“连续坐标”，像素中心 = 整数 + 0.5。因此 `outer_circle`
把 `HRLSmallestCircle` 的 `(row,col)` 加 0.5 后传给 `HRLCircle`
（0x27EBEEF/0x27EBEF4 的 `vaddsd xmm1, 0.5, row`）。

**(b) 圆/椭圆的取整。** `HRLSCircle` 变体（RVA 0x280B206）用
`vroundsd ..., 1`（round-to-nearest-even）把 `center−r`、`center+r`
取整，再写 run。实测：
`GenCircle(5,5,7.57107)` 与 `shape_trans('outer_circle')` 的
area/bbox 完全一致。

**(c) 椭圆中心。** 用**质心**，不是最小外接椭圆中心：
`round(centroid)`（`trunc(x+0.5)`，0x27EC560）作为 `gen_ellipse` 的中心。
L 形质心 4.21875 → 4；`GenEllipse(4,4,phi,ra,rb)` 与
`shape_trans('ellipse')` 面积差 ≤1（探针值为 95 vs 96，来自
`ra/rb/phi` 打印精度）。

**(d) 旋转矩形。** 直接用 `HRLSmallestRectangle` 的中心/角度/半边，
与 `GenRectangle2(row,col,phi,len1,len2)` 逐字段一致。

**(e) 裁剪。** 绘制时 `HRLCircle/HRLRectangle1/...` 会带一个 clip 标志
（来自全局 63）；默认 `clip_region=true` 时结果裁到当前图像域。
探针：`SetSystem("clip_region","false")` 后
`outer_circle` 的 bbox 从 `(0,0)-(12,12)` 变为 **`(-2,-2)-(12,12)`**，
面积 149→177；`ellipse` 也从 `(0,0)-(9,10)` 变为 `(-2,-2)-(9,10)`。
所以复刻时若不做裁剪，边界区域会与 HALCON 不同。

**(f) `inner_center` 的精确语义**（0x27EB9E0–0x27EBD40）：

```text
1. 对输入 region 反复 IPThinning，直到成功；若返回 3501（RL 容量不足），
   HXFreeAllTmp → HIncrRL → 重新分配 → 重试；
2. 若细化结果为空：取输入第一条 run 的起点 (row, cb) 作为单像素输出；
3. 否则：
   a. 用 HRLCalcArea 求输入 region 的质心 (r0,c0)；
   b. r = trunc(r0+0.5), c = trunc(c0+0.5)（≥0 时；<0 时用 −0.5）；
   c. 在细化骨架的所有 run 中找离 (r,c) 最近的像素
      （平方距离严格更小才更新，按 run 顺序取第一个最小值）；
   d. 输出该单个像素。
```

Oracle：11×11 方块 → `(5,5)`；5×5 → `(2,2)`；20×4 →
`(2,9)`（骨架端点被细化内缩，`(2,10)` 不在骨架上，最近的
`(2,9)` 先被遍历到）；L 形 → `(4,3)`。

### 3.5 Oracle 对拍（L 形）

```text
shape_trans('convex')        area=106 bbox=(0,0)-(10,10)
shape_trans('ellipse')       area=96  bbox=(0,0)-(9,10)
shape_trans('inner_center')  area=1   bbox=(4,3)-(4,3)
shape_trans('inner_circle')  area=37  bbox=(0,0)-(6,6)
shape_trans('inner_rectangle1') area=66 bbox=(0,0)-(5,10)
shape_trans('outer_circle')  area=149 bbox=(0,0)-(12,12)
shape_trans('circle')        area=149 bbox=(0,0)-(12,12)   // 别名
shape_trans('rectangle1')    area=121 bbox=(0,0)-(10,10)
shape_trans('rectangle2')    area=121 bbox=(0,0)-(10,10)
shape_trans('inner_rectangle2') -> ERR #1301
```

对应原语：

```text
SmallestCircle(L)       = (5,5,7.57107)     // GenCircle(5,5,7.57107) 与 outer_circle 全等
InnerCircle(L)          = (3,3,3.5)
SmallestRectangle2(L)   = (5,5,1.5708,5,5)  // GenRectangle2 全等
InnerRectangle1(L)      = (0,0)-(5,10)
EllipticAxis(L)         = (6.95222,4.96996,0.785398)
AreaCenter(L)           = (96, 4.21875, 4.21875)  // round → (4,4)
```

带孔矩形（20×20 去掉 8..11 的 4×4）的 Oracle 也在
`rt_probe/out.txt`，可用于回归。

---

## 4. 对 vision 库的启示

1. **region_features 的接口**建议照抄 HALCON：
   `features` 是字符串元组，**允许重复**；输出按 region-major 展平。
   名称表建议用 `std::unordered_map<std::string, int>`，但要保留
   `moments_`/`rect2_` 前缀与 4 个别名（`line/line1/line2/radius`）。
2. **64 个特征码是稳定 ABI**：如果要做 `select_shape`，直接复用同一套
   code，不要重新编号（HALCON 内部两个算子共用编号习惯）。
3. **缓存放 RL 头**：area/质心/contlength/convexity 都在 RL 头里有缓存
   位（`+0x10/+0x11/+0x30/+0x38/+0x56`），复刻时对应 `hv::Region` 的
   `areaCache_/bbox_/rectCache_`，并注意“修改后失效”。
4. **shape_trans 的实现是“几何参数 + 绘制原语”两段式**，不要直接写
   像素循环：
   - 先实现 `smallest_circle`、`inner_circle`、`smallest_rectangle2`、
     `elliptic_axis`、`inner_rectangle1`、`convex_hull`、`thinning`；
   - 再实现 `gen_circle/gen_rectangle1/gen_rectangle2/gen_ellipse` 的
     栅格化（含 `+0.5` 连续坐标、round-nearest-even、clip）。
   这样 `shape_trans` 就是 9 行 switch。
5. **裁剪语义**必须显式建模：HALCON 的 `clip_region` 默认开启，
   结果会裁到当前图像域；`hv::Region` 没有“当前图像域”，
   建议在 API 上显式传 `clip Rect`（默认整幅图），避免复刻时踩坑。
6. **`inner_center` 依赖 `IPThinning`**：它的输出不是“最大内切圆圆心”，
   而是“细化骨架上离质心最近的像素”。如果只想要内切圆，应该用
   `inner_circle`。

---

## 5. 未闭环

1. `region_features` 的 `moments_ia/ib` 与 `moments_i1..i4/psi1..psi4`
   的数学定义只确认了调用原语与归一化方式（`/area²`），未逐项还原
   `HRL23CentralMoments/HRL23NormCentralMoments` 的完整公式。
2. `circularity` 的“非方形像素”分支（`proc+0x50` 的
   `+0x1F88/+0x1F98`）只确认是行/列比例缩放，未用非 1:1 像素探针验证。
3. `HRLBorder` 的 4 个输出顺序（row1,col1,row2,col2）由用例槽位和
   `width/height/ratio` 的算式反推，未逐字段读它的返回结构。
4. `shape_trans` 的 SSE 路径 `sub_1827EC7A0` 只确认与 AVX 路径同构，
   未逐指令对拍。
5. `inner_center` 在“细化结果为空”时取输入第一条 run 的起点，
   该分支只在单像素/退化 region 上触发，未单独构造探针验证。

---

## 6. 实现映射（vision_core）

代码位置：

| 文件 | 内容 |
|---|---|
| `src/region/region_primitives.h/.cpp` | `HRL*` 原语 + `gen_circle/gen_rectangle1/gen_rectangle2/gen_ellipse` + 集合/距离原语 |
| `src/region/region_ops.h/.cpp` | `hv::connection`、`hv::union1`、`hv::union2`（§10） |
| `src/region/region_features.h/.cpp` | 64 个 `hv::regionFeature` |
| `src/region/select_shape.h/.cpp` | `hv::selectShape`（§8） |
| `src/region/select_shape_proto.h/.cpp` | `hv::selectShapeProto`（§9） |
| `src/region/shape_trans.h/.cpp` | 9 种模式的 `hv::shapeTrans` |
| `tests/region_test.cpp` | `vision_tests region`，对拍本文 §2.7 / §3.5 的 Oracle |

原语与 HALCON 的对应：

| HALCON | 本库 | 说明 |
|---|---|---|
| `HRLBorder` | `hv::border` | bbox |
| `HRLSmallestCircle` | `hv::smallestCircle` | 像素中心 MEC + 0.5 |
| `HRLInnerCircle` | `hv::innerCircle` | 整数直径二分 + 数字圆盘 Minkowski 减法（见 §7.5） |
| `HRLSmallestRectangle` | `hv::smallestRectangle` | 旋转卡壳，len 为半边 |
| `HRLInnerRectangle1` | `hv::innerRectangle1` | 最大全 1 矩形 |
| `HRLEllipseAxis` | `hv::ellipseAxis` | 二阶中心矩 |
| `HRLConvex` | `hv::convexHullRegion` | HConvexHull + HRLInterpol 槽填充（§7.6） |
| `IPThinning` | `hv::thinRegion` | 转调已验证的 `regionMorphology::Thinning` |
| `HRLCircle` | `hv::genCircle` | 扫描线 |
| `HRLRectangle1` | `hv::genRectangle1` | 直接由 run 构造 |
| `HRLRectangle2` | `hv::genRectangle2` | 角度归一 + 四角取整 + HRLInterpol 槽填充（§7.7） |
| `HRLEllipse` | `hv::genEllipse` | 二次方程求每行列区间 |
| `HRLConnectedComponents` | `hv::connectedComponents` / `hv::connection` | 段级并查集；4/8 连通（§10.2） |
| `HRLUnion` | `hv::unionRegion` / `hv::union1` | k 路归并 |
| `HRLContLength` | `hv::contLength` | 填孔 + 顶点计数（§7.8） |
| `HRLRegionFits/FitsB` | `coversPercent` / `fitsRegion` | `OpeningSE` / `ErosionSE`（§9.3） |
| `HRLDistance1/2` | `hv::distanceDilate` / `hv::distanceContour` | Chebyshev 闭式 / 外轮廓点集（§9.2） |

用法：

```cpp
#include "shape_trans.h"

hv::Region out = hv::shapeTrans(region, "outer_circle");   // 不裁剪
hv::Region clipped = hv::shapeTrans(region, "ellipse", 128, 128); // clip_region
```

### 6.1 已验证一致

在 L 形（rows 0..5 × cols 0..10 + rows 6..10 × cols 0..5）、
20×10 矩形、2 像素等用例上，与 HALCON 20.11 `clip_region=false`
的输出逐字段一致：

```text
smallest_circle(L)      = (5,5,7.57107)
inner_circle(L)         = (3,3,3.5)
smallest_rectangle2(L)  = (5,5,1.5708,5,5)
elliptic_axis(L)        = (6.95222,4.96996,0.785398)
inner_rectangle1(L)     = (0,0)-(5,10)
shape_trans:
  outer_circle / circle  area=177 bbox=(-2,-2)-(12,12)
  inner_circle           area=37  bbox=(0,0)-(6,6)
  rectangle1/2           area=121 bbox=(0,0)-(10,10)
  inner_rectangle1       area=66  bbox=(0,0)-(5,10)
  convex                 area=106 bbox=(0,0)-(10,10)
  clip(128,128)          area=149 bbox=(0,0)-(12,12)
```

### 6.2 已知差异（有测试兜底，不是“猜”）

1. **`inner_center`**：HALCON 的 `shape_trans` 调 `IPThinning` 时传
   `mode=0`，公开 `skeleton` 算子（本库已验证的 Thinning）在 L 形上
   多保留一个像素，导致最近点从 `(4,3)` 变成 `(4,4)`。差异 1 像素；
   要完全对齐需要单独复刻 `IPThinning(mode=0)`。
2. **`ellipse` 栅格化**：HALCON 用 XLD 轮廓采样后填充，本实现用解析
   二次方程扫描线；L 形上面积 129 vs 121、末行多 1 像素。几何参数
   (`ra/rb/phi/center`) 完全一致。
3. **极小圆**：半径 1.0、圆心在 .5 的退化圆，HALCON 的轮廓采样给出
   2×2，本实现给 2×1；半径 ≥2 的圆逐 run 一致（L 的
   `outer_circle` 177 像素完全一致）。

---

## 7. region_features 实现与 HALCON golden 对拍

### 7.1 API 与名称集合

代码：`src/region/region_features.h/.cpp`。

```cpp
double v = hv::regionFeature(region, "outer_radius");
std::vector<double> vs =
    hv::regionFeatures(region, {"area", "moments_i1", "dist_mean"});
```

- 接受 **64 个 canonical 名 + 4 个别名**：`line`=row、`line1`=row1、
  `line2`=row2、`radius`=outer_radius；与 HALCON 完全一致。
- 裸名 `m11`/`len1` 在 HALCON 里报 3101，本实现抛
  `std::invalid_argument`。
- 输出按请求顺序、允许重复（HALCON 语义）。

### 7.2 各特征的实现公式

| 特征 | 实现 |
|---|---|
| `area/row/column` | RL 游程求和 / 质心 |
| `contlength` | 填孔后按网格顶点计数：2 个边相邻前景像素（直穿）计 1 个轴向步、3 个前景像素（凹角）计 1 个对角步、2 个对角前景像素计 2 个对角步；结果为 `axis + diag·√2`，孤立单像素分量 +1。等价于 HRLToCont 的 crack 环像素链 + HContLength，但不构造位图/轮廓（见 §7.8） |
| `connect_num/holes_num/area_holes/euler_number` | 前景 8 连通、背景 4 连通；`euler = components - holes` |
| `circularity` | `min(1, F/(π·rmax²))`；`rmax` = 中心到区域最远点（凸包顶点）；`rmax<0.1 → 0` |
| `compactness` | `max(1, L²/(4πF))` |
| `convexity` | `F / area(convexHullRegion)` |
| `rectangularity` | 见下 |
| `max_diameter` | 凸包点对最大距离（旋转卡壳的 O(h²) 版） |
| `ra/rb/phi` | 二阶中心矩：`λ1,2=(μ20+μ02)/2 ± √(((μ20−μ02)/2)²+μ11²)`，`ra=2√λ1`、`rb=2√λ2`；`phi=½·atan2(−2μ11, μ02−μ20)`，按 (−π/2,π/2] 归一化 |
| `anisometry/bulkiness/struct_factor` | `ra/rb`、`π·ra·rb/F`、`anisometry·bulkiness−1`（rb=0 时前两项为 0、struct=−1） |
| `inner_radius/outer_radius` | `innerCircle` / `smallestCircle` |
| `moments_m11/m20/m02` | 原始二阶中心矩 |
| `moments_ia/ib` | 二阶矩矩阵（**不除面积**）的特征值 |
| `moments_*_invar` | 二阶 `/F²`；三阶 `/F³` |
| `moments_phi1/phi2` | `(m20+m02)/F²`、`((m20−m02)²+4m11²)/F⁴` |
| `moments_m30/m21/m12/m03` | 原始三阶中心矩 |
| `moments_i1..i4` | 见下 |
| `moments_psi1..i4` | `i1/F⁴`、`i2/F¹⁰`、`i3/F⁷`、`i4/F¹¹` |
| `orientation` | `elliptic_axis` 的 `phi`；若离质心最远的轮廓点在旋转坐标系中 `x'=dx·cosφ−dy·sinφ < 0`，加 π（点/水平/垂直退化线不翻转） |
| `dist_mean/dist_deviation/roundness/num_sides` | 见下 |
| `row1..column2/width/height/ratio` | bbox；`ratio = height/width` |
| `rect2_phi/len1/len2` | `smallestRectangle`（长边为 len1） |
| `inner_width/height` | `innerRectangle1` |

**i1..i4**（与 HALCON `moments_region_central` 完全一致）：

```text
X = m30*m12 - m21²
Y = m21*m03 - m12²
Z = m30*m03 - m21*m12
i1 = m20*m02 - m11²
i2 = Z² - 4·X·Y
i3 = m20·Y - m11·Z + m02·X
i4 = m30²·m02³
     − 6·m30·m21·m11·m02²
     + 6·m30·m12·m02·(2m11² − m20·m02)
     + m30·m03·(6·m20·m11·m02 − 8m11³)
     + 9·m21²·m20·m02²
     − 18·m21·m12·m20·m11·m02
     + 6·m21·m03·m20·(2m11² − m20·m02)
     + 9·m12²·m20²·m02
     − 6·m12·m03·m11·m20²
     + m03²·m20³
```

**rectangularity**（HRLRectangularity：wrapper 0x2861C40，worker 0x2861C80）：

```text
area=0 → 0；area=1 → 1
a = max(0, 0.866·ra − 0.5)，b = max(0, 0.866·rb − 0.5)
ratio = min(ra,rb) / max(ra,rb)

if ratio < 0.95:                       // 普通形状
    rect = HRLRectangle2(centroid, phi, a, b)
    minDiff = area(region ⊕ rect)      // 只评估 phi 一个角度
else:                                  // 近圆（ratio >= 0.95）
    base = phi + π/8，off = π/4
    重复 3 轮：
      off *= 0.5
      在 base±off 各生成一个 rectangle2，取对称差 diff
      minDiff = min(minDiff, diff±)
      if (diff(base+off) >= diff(base−off)) base -= off; else base += off
rectArea = trunc((2a+1)(2b+1))
rectangularity = clamp(1 − minDiff/rectArea, 0, 1)
```

关键点：**普通形状不做角度搜索**（只算 `phi`），只有近圆才做三轮
爬山；早期实现对所有形状都爬山，会在部分区域“搜到比 HALCON 更好”
的矩形而偏大。`HRLRectangle2` 的像素级栅格化见 §7.7。

**roundness**（HRLContDist）：

```text
轮廓像素 = 4 邻域边界（至少一个 4 邻居是背景/外部）
F = 轮廓像素数；p = 原区域质心
对每个轮廓像素 q：
    dx = trunc(p.col − q.col)，dy = trunc(p.row − q.row)   // 向零截断
    d  = √(dx² + dy²)
D = mean(d)；σ = std(d)
roundness = 1 − σ/D（D=0 时 1）
num_sides = 1.4111·(D/σ)^0.4724（σ=0 时 0）
```

### 7.3 golden 对拍结果

数据：`tests/data/region_features_golden.txt`，由
`rea/_work/rt_probe/golden.cpp` 用 HALCON 20.11 生成，包含 37 个区域
（点/线/矩形/圆/带孔/L/三角形/3 像素对角线 + 24 个确定性随机形状）
× 64 特征。

`vision_tests region` 会重建每个区域并逐特征比较：

```text
golden shapes: 37, features/shape: 64, exact(1e-6): 2368/2368
PASS region_features.golden
```

- **2368/2368（100%）** 在 1e-6 内逐值一致：全部矩/不变量、
  area/bbox、椭圆轴、eccentricity、roundness、contlength、拓扑、
  smallest/inner rectangle、inner_radius、convexity、rectangularity。
- convexity 与 rectangularity 的原语（HRLConvex、HRLRectangle2、
  HRLRectangularity）已按反编译逐行复刻，见 §7.6、§7.7；测试不再有
  特征级容差。

### 7.4 已知差异

本组 64 个特征已无已知差异。`shape_trans` 仍有 `ellipse`/极小圆的
栅格化差异（`HRLEllipse` 的 XLD 轮廓采样），见 §6.2；它不影响
`region_features` 的特征值。

### 7.5 inner_circle 的精确复刻与证据

`HRLInnerCircle`（RVA 0x28584E0，size 0x420）不是连续几何算法，而是
**整数直径二分 + 数字圆盘形态学**。反汇编（capstone 递归下降，见
`rea/_work/flow.py`）给出的完整流程：

```text
1. 空 region → (0,0,0)；
2. 单游程 / bbox 高为 1 / 最小弦为 1 → 半径 0.5，圆心 = 首游程首像素；
3. H = min(bbox 高, HRLMinMaxChord 的第二输出（最大弦长）)；
4. lo=1, hi=H，best 圆心 = 首像素；循环：
     mid = (lo+hi)/2
     Disk = HRLCircle(0,0,(mid+1)/2)          // 数字圆盘结构元
     E    = HRLMinkowskiSub2(Region, Disk)    // 反射结构元腐蚀
     E 非空：lo=mid+1；圆心=E 首像素（行优先、同行最左）
     E 为空：若 mid+1<hi，再试直径 mid+2；命中则 k=mid+2 结束
             否则 hi=mid
     hi<=lo 时 k=lo 结束
5. radius = k/2；k 为偶数时圆心 +0.5（数字圆盘圆心在两像素之间）。
```

本实现用 `min(bbox 宽, bbox 高)` 作为第 3 步的等价上界（最大弦长
≤ bbox 宽，二者都不会截掉可行解），其余步骤逐条对应。

关键点（都已用探针确认）：

- **结构元不是 `gen_circle(R)` 的连续圆**，而是形态学
  `CircleStructuringElement(R)`：`k=floor(2R)`，偶数直径的偏移为
  `[-k/2 .. k/2-1]`（圆心在 -0.5），奇数直径 `[-k/2 .. k/2]`。
  因此 `radius=1.0` 的结构元只有一个像素，而 `radius=5` 的是 10×10
  直径的圆盘；这与 `gen_circle(...,1.0)` 的 5 像素十字不同。
- `HRLMinkowskiSub2` 的语义是 **Minkowski subtraction**：按反射结构元
  腐蚀（等价于 `regionMorphology::ErosionCircle` 内部的
  `erodeSE(in, reflectSE(B))`）。偶数直径的 +0.5 圆心偏移正是反射后
  圆盘中心从 -0.5 变到 +0.5 的补偿。
- 圆心取腐蚀结果的**首像素**，而不是候选点搜索或距离场极大值；这决定
  了多解时的排序（行优先、同行最左）。

验证：`rea/_work/rt_probe/inner_probe.cpp` 用 HALCON 20.11 的
`InnerCircle` 对 260 个区域输出 `(row,column,radius)`，覆盖 37 个
golden 区域、1..12 的矩形、圆盘/环/十字/U/棋盘/对角、负坐标平移与
40 个随机形状；本实现 **260/260 逐值完全一致（worst |err| = 0）**，
数据存于 `tests/data/inner_circle_golden.txt`，由
`vision_tests region` 的 `inner_circle.golden` 用例回归。

**性能（2026-11-15）**：一次 `inner_radius` 约 9.6 次腐蚀，每次圆盘
SE 有 ~100 行；原来每个 SE 行都构造一个 `Region`（vector 分配 +
通用 `intersectRegions`）。改成在**三块预分配缓冲**上原地做行腐蚀与
行交后，300 大区域从 **620 → 497 µs**（HALCON XL 445 µs，1.12×）。
同一条 `erodeSE`/`dilateSE` 路径也服务 `erosion_circle` /
`dilation_circle` / `opening_circle` / `closing_circle`，
由 `morph --selftest` 与 135 条 region 用例覆盖。

> 备注：`doc/helper.md` 给出的简化模型用连续半径 `r=k/2` 的
> `dx²+dy²≤r²` 圆盘和“游程起点/中点”候选，能解释 L 形等简单情形，
> 但与 HALCON 的偶数直径圆盘量化、反射腐蚀首像素选择在圆盘/环/随机
> 形状上不一致；以本节的反编译流程为准。

### 7.6 convexity：HRLConvex 的精确复刻

`HRLConvex`（0x27FB5C0）分两步：`HConvexHull`（0x27FBAA0）求顶点，
`sub_1827FB720`（0x27FB720）用 `HRLInterpol` 填充。

**顶点（HConvexHull）**：不是所有像素中心的标准凸包，而是

1. 按行扫描 run，用每行**最左列 cb** 建下凸包；斜率比较用
   `(dy << 15) / dx`（C 整数除法，向零截断）；
2. 追加最后一个 run 的 `(row, ce)`（若与当前末点列不同）；
3. 反向扫描，用每行**最右列 ce** 建上凸包（弹出时不能越过底部点）；
4. 若首末列相同，删除闭合重复点。

**填充（HRLInterpol，0x2866400）**：每条边按 Bresenham 生成“一槽一行”
的像素：

- 行主导（|dc| ≤ dr）：每行一个列；`dc>0` 在 `err>=0` 时步进，
  `dc<0` 在 `err>0` 时步进（严格/非严格差是 HALCON 的取整约定）；
- 列主导（|dc| > dr）：按列生成像素，再按行取最左（a8=0，写 cb）或
  最右（a8=1，写 ce）。

左右两条槽链（下凸包 a8=0、上凸包 a8=1）按行合并；**相邻边共享顶点
槽**：后一条边的首槽覆盖前一条边的末槽（反编译的
`out.nruns += slots - 1`），这决定顶点行最终取哪条边的值。最终
region 为每行 `[cb, ce]`。

另外 `HRLConvex` 对 `nruns<=1` 或带“凸原始 region”标志的输入直接返回
（本库的 `convexPrimitive` 标志见 §7.2(d)）。

验证：`rea/_work/rt_probe/convex_probe2.cpp` 对 260 个区域 dump
`shape_trans('convex')` 的逐 run 输出，本实现 **260/260 逐 run 完全
一致**；数据在 `tests/data/convex_golden.txt`。

`HRLConvexity`（0x28630A0）= `HRLCopy` → `HRLConvex` → 取凸包 region 的
面积 → `min(1, area/hullArea)`（region 对象会缓存 `convexity`，但基准
每轮重建 region，等价于每次重算）。语义本库早已逐 run 一致，2026-11-17
只做常数优化：

- `interpolSlots` 的列主导分支原来为**每条边**分配 `lo`/`hi` 两个
  按行数组（`dr+1` 个 int32）→ 改为流式逐行 min/max 归并，段末
  `emplace_back(row, right?mx:mn)`；`dc<0` 时行号递减，翻转子区间。
- 槽直接写入左/右链（`pop_back()` 覆盖共享顶点后追加），删掉中间
  `slots` 缓冲与 `insert`；`left`/`right` 按 bbox 高 + 2 预留。
- `convexHullVertices` 的 `pr`/`pc`/`out` 三个 vector 合并为一个
  `vector<pair<int32_t,int32_t>>`。
- 输出用 `Region(std::move(runs), assumeNormalized=true)` 构造，
  跳过逐行 `addRun` 的合并判定与缓存失效（左右链行号严格递增）。

**10.4 → 7.1 µs/区域**（HALCON XL 5.6，1.28×）；`convex` golden 260/260、
37 golden 形状 2368/2368 特征仍在 1e-6 内。

### 7.6b roundness / dist_mean / dist_deviation：HRLContDist

`HRLContDist`（0x2857D60）按 CPU 分派到 `sub_182857DA0` / `sub_182858140`。
反编译的算法（`sub_182857DA0`）：

1. `HRLContour2` 把 region 转成**轮廓像素 region**（RL 表示）；
2. 对轮廓 region 的每个 run 的每一列（即每个轮廓像素）：
   `dy = trunc(centroid_row - row)`、`dx = trunc(centroid_col - col)`
   （都是整数），累加 `Σ d`、`Σ d²`，`d = sqrt(dx² + dy²)`；
3. `dist_mean = Σd / F`，`dist_deviation = sqrt(Σd²/F − mean²)`，
   `roundness = 1 − dev/mean`（`num_sides = 1.4111·(mean/dev)^0.4724`）。

关键点：**HALCON 没有用 `hypot`**，而是整数平方和再一次 `sqrtsd`。
本库原来逐像素 `std::hypot`（libm 的防溢出实现，比 `sqrt` 慢一个量级），
且每像素两次 `trunc`。改为：

- 同一行的 `dy` 只算一次；列按区间成批处理（轮廓像素在 run 内成段）；
- 每像素只做一次 `trunc(ac.col − c)` 与一次 `sqrt(dx²+dy²)`，`Σd²`
  直接累加整数平方和（与 HALCON 同构，精度反而更好）；
- 轮廓像素集合的判定不变：游程两端必是边界，中间列仅在“上下邻行
  同时覆盖”时才不是边界。

注意 `trunc(cx − c)` 在跨过 0 时**不是恒定 −1**（`trunc(0.5)=0`、
`trunc(−0.5)=0`），不能简单用整数递减（本轮踩过：1×10 长条的
`dist_mean` 从 2 变 2.4）。

**21.5 → 10.4 µs/区域**（HALCON XL 12.9，**0.81×**）。37 golden 形状
64 特征里 `dist_mean`/`dist_deviation`/`roundness`/`num_sides`
全部进入 1e-6（改前 128 项超差，改用 `sqrt` 后 exact 从 2240/2368
升到 2368/2368）。

### 7.7 rectangularity：HRLRectangle2 与 HRLInterpol 的精确复刻

`HRLRectangularity` 的分支见 §7.2；其中 `HRLRectangle2`
（wrapper 0x2860500，worker 0x2860540）的栅格化规则：

1. 半边长取绝对值；角度归一到 `[0,π)`：`phi<0` 加 π，`phi>π` 减 π；
   `phi>=π/2` 时减 π/2 并**交换两条半边长**；
2. 两条轴（row,col）：`u=(-sinφ, cosφ)`（len1）、`v=(cosφ, sinφ)`
   （len2）；四角 `center ± a·u ± b·v`，坐标用**round-half-away**
   （`std::round`）取整；
3. 四个角按 `C1=(+1,-1), C2=(-1,-1), C3=(-1,+1), C4=(+1,+1)`
   组织；`C1→C2→C3` 用 `HRLInterpol(a8=0)` 写 cb，
   `C1→C4→C3` 用 `a8=1` 写 ce，同样共享顶点槽覆盖；
4. 输出每行 `[cb, ce]`。

> 2026-11-15 性能补充：`smallest_rectangle2` / `max_diameter` 都调用
> `convexHullPoints`。行极值点本身已按 `(row,col)` 有序，因此凸包改用
> “y 主序”单调链、**去掉 `std::sort`**（300 个基准形状顶点集 0 差异）。
> 凸包 17.6 → 5.7 µs，`rect2_len1` 18.4 → 6.6 µs、`max_diameter`
> 17.3 → 5.5 µs。
>
> 2026-11-17 补充：`genRectangle2` 原来每条边经中间 `slots` 向量
> `insert` 进左/右链，再逐行 `addRun` 组装。改成与 `convexHullRegion`
> 相同的写法（`pop_back()` 覆盖共享顶点 + 直接追加、`Region(runs,
> assumeNormalized=true)` 直接构造）。`rectangularity` 每次要调 1–6 次
> `genRectangle2`，**15.6 → 11.0–11.7 µs**（HALCON XL 11.5，1.01×）。
> 也试过把 `hull()` 的 `vector<Pt>(2n)` 换成 `reserve + push_back`
> （省掉 2n 点零初始化），实测反而更慢（`rect2_len1` 6.4 → 6.9 µs，
> 逐元素容量检查 > 顺序零写），已回退。

与旧实现的差别：旧实现用“四角 + 连续扫描线 + 半边长 +0.5”，在旋转
角度（如 11.25°）上与 HALCON 差 1–4 像素；新实现逐位一致。

验证：`rea/_work/rt_probe/rect2_probe.cpp` 用 HALCON 的
`gen_rectangle2` 对 **408 组参数**（结构化网格 + 300 组随机中心/
角度/半边长，含负坐标）dump 逐 run 输出，本实现 **408/408 完全
一致**；数据在 `tests/data/rect2_golden.txt`。`rectangularity`
特征因此达到 37/37 精确（§7.3）。

### 7.8 contlength：从 crack 环到 O(runs) 顶点计数

**HContLength（RVA 0x287DE40）**：默认（全局变量 72 关闭，即非各向异性）
逐对比较相邻轮廓点，若 `row` 相同或 `column` 相同就累加轴向步，否则累加
对角步，最后 `axis + diag·√2`（反编译里是 `vfmadd231sd` 的 FMA）。
单个 point 对（单像素退化轮廓）会因两个坐标都相等而记 1 个轴向步。

**HRLToCont（RVA 0x2DF00A0）的轮廓点集**可以用一句话描述：
沿区域外边界（前景/背景 4 邻接的 crack 环）行走，每条 crack 边取它相邻的
前景像素，连续相同的像素去重。例如 L 形得到
`(0,0),(1,0),(2,1),(2,2),(2,1),(2,0),(1,0),(0,0)`——凹角处像素会重复。
孔的 crack 环不计；多个分量分别走环后求和。

由此可把链长完全转化为**网格顶点计数**。对每个 2×2 像素块的四个角
（tl,tr,bl,br），按前景像素数 n 分类：

| 顶点配置 | 轮廓行为 | 贡献 |
|---|---|---|
| n = 0 / 4 | 不经过 | 0 |
| n = 1（凸角） | 转 90°，前后仍是同一像素 | 0 |
| n = 3（凹角） | 转 90°，前后是两个对角像素 | 1 个对角步 |
| n = 2 且边相邻 | 直穿，前后是同一行/列的相邻像素 | 1 个轴向步 |
| n = 2 且对角 | 轮廓两次经过，前后是这对对角像素 | 2 个对角步 |

于是 `contlength = axis + diag·√2`，只需知道每个顶点周围 4 个像素的
前景/背景状态。孔洞与分量的处理与 HALCON 一致：HALCON 按 **8 连通
分量**分别求外轮廓再求和，所以先按 8 连通拆分（单分量的常见情形用
“每行一个游程且相邻行重叠”的 O(R) 判定直接跳过并查集），每个分量
把自己的背景 4 连通分量（不接触该分量 bbox 外一圈）当作孔填上，再
计数；孤立单像素分量额外 +1（对应 HContLength 的退化两点轮廓）。
嵌套在别的分量孔洞里的孤岛会作为独立分量单独贡献轮廓——例如 7×7 环
（外轮廓 24）+ 孔内单像素孤岛（1）= 25。实现完全不构造位图，也不需要
`findContours`：背景游程 + 并查集 O(R·α)，顶点扫描 O(R)（每对相邻行
只处理游程端点附近 O(1) 段）。

验证：
- 37 个 golden 区域的 `contlength` 全部 1e-6 内一致（§7.3 的 2368 项）；
- `tests/data/ssp_golden.txt` 的 `CONT` 行为 18 个差异很大的形状
  （含孔、多个分量、棋盘、斜链、随机 blob）逐一与 HALCON 20.11
  `Contlength` 对比：**18/18 一致**；
- `tests/data/region_fuzz_golden.txt` 的 `CONT` 行：2000 个固定种子
  随机构型（矩形并集/椭圆/噪声/8 连通游走/棋盘/斜台阶/环/孔内孤岛/
  线段/缺口条带，含负坐标与 ±1200 大坐标），**2000/2000 一致**；
- 额外边界：两个孤立像素 = 2、2×2 方块 + 孤立像素 = 5、1×10 长条 = 18、
  3×3 挖心 = 8、对角两像素 = 2√2、棋盘 = 8√2、7×7 环 + 孔内孤岛 = 25。

**性能（2026-11-17 重写）**：原实现按“每对相邻行的 4×N 个事件列”
`std::sort` + `unique`，再对每个事件做 4 次二分查找；瓶颈是排序与
二分（24.9 µs/区域，占 74%），其次是 `filledRegion`（8.8 µs）。
现在：

- **翻转流**：每个游程只贡献 2 个状态翻转（`cb`→1、`ce+1`→0），两条
  行流归并去重后，在翻转列上做 2×2 顶点判定（`addCorner`）；两翻转
  之间的整段两行状态恒定，按 `列数 × (a≠b)` 一次累加轴向步。
- **无孔免填**：某行出现两段前景是孔的必要条件；每行只有一个游程时
  `filledRegion` 是恒等变换，直接跳过（300 个基准里 101 个走快路）。
- 8 连通分量拆分与孤立像素 +1 的语义完全不变。

结果：**33.7 → 14.7 µs/区域**（HALCON XL 19.3，**0.76×**），300 个
基准形状与改前**逐值 0 差异**，fuzz 2000/2000 仍一致。

---

## 8. select_shape 的复刻

### 8.1 定位与控制流

`select_shape` 在知识表的注册名为 `select_shape`、CIP 包装为
`CSelectShape`，函数入口 **RVA 0x27D49A0**（`sub_1827D49A0`，
size 0x32A0，`region/CIPSelectReg.c:583`）。

```text
select_shape(Regions : : Features, Operation, Min, Max)
  Param 1 = Features（字符串元组）
  Param 2 = Operation（单字符串）
  Param 3 = Min；Param 4 = Max（与 Features 等长）
```

- 名称解析链与 `region_features` **完全一致**：64 个 canonical 名
  （code 0..0x3F）+ 4 个别名 `line`/`line1`/`line2`/`radius`，以及
  `rect2_` / `moments_` 前缀组；裸名（如 `m11`）→ 3101。
- 空 Features → 1401；Min/Max 长度不等于 Features 长度 → 1403/1404；
  Operation 不是 `"and"`/`"or"` → 1302。
- 之后按输入顺序遍历 region 元组：`HPGetFDRL` 取 RL，再逐特征评估。

### 8.2 Min / Max 的精确语义

每个 Min/Max 元素可以是 int、double 或字符串：

```text
Min 字符串只允许 "min"  → minD = -DBL_MAX, minI = INT64_MIN
Max 字符串只允许 "max"  → maxD = +DBL_MAX, maxI = INT64_MAX
其他字符串 → 1303（Min）/ 1304（Max）
```

- **min > max 检查**：用 double 值 `minD > maxD` 判 1304。该检查是
  **惰性**的——只在真正评估到该特征（且该 region 未因前面的特征
  短路）时执行；空输入元组或 and/or 短路时不会报错（探针实测）。
- **整数特征**（`area`、`row1`、`column1`、`row2`、`column2`）：
  HALCON 先把 double 边界转成整数——min 用 **ceil**、max 用 **floor**
  （使整数比较与实数区间等价），再与 int64 特征值作闭区间比较。
- **其余特征**：直接用 double 闭区间；比较写成
  `!(value < min || max < value)`，因此 NaN 会“通过”。
- `euler_number` / `area_holes` 的值先截断到 int32 再转 double
  （反编译里的 `(double)(int)v400`）。
- 空 region 的所有特征值为 0（已用探针逐特征确认，含 row1/column1、
  矩、偏心度、内切圆等）。

### 8.3 选中逻辑

```text
and: 依次评估，所有特征通过 → 选中；遇到第一个失败立即短路
or : 依次评估，任一特征通过 → 选中；遇到第一个通过立即短路
```

选中的 region 按输入顺序原样复制到输出（不做几何变换/裁剪）；
没有选中时输出空元组。空输入元组 → 空输出（且不检查 min>max）。

### 8.4 实现与验证

代码：`src/region/select_shape.h/.cpp`。API：

```cpp
std::vector<hv::Region> hv::selectShape(
    const std::vector<hv::Region>& regions,
    const std::vector<std::string>& features,
    const std::string& operation,          // "and" / "or"
    const std::vector<double>& minValues,  // ±inf 表示 'min' / 'max'
    const std::vector<double>& maxValues);
```

特征值复用 `hv::regionFeature`（64 特征已与 HALCON 1e-6 内一致，
见 §7.3）；整数特征直接用 `areaCenter`/`border` 的 int64 值。

验证：`rea/_work/rt_probe/select_probe.cpp` 对 38 个区域
（§7.3 的 37 个 + 空区域）× **226 组** Features/Operation/Min/Max
调用 HALCON 20.11 `SelectShape`，输出选中的输入下标；本实现
**226/226 完全一致**。数据在 `tests/data/select_shape_golden.txt`
（切分点取相邻特征值间隙的中点，避免 1e-6 级数值差影响“恰好等于
边界”的判定；整数特征的 ceil/floor 与闭区间边界由单元测试单独覆盖）。

---

## 9. select_shape_proto 的复刻

### 9.1 注册与调用链

知识表注册名 `select_shape_proto`、CIP 名 `CIPSelectRegion2`，函数入口
**RVA 0x27DA800**（`sub_1827DA800`）。真正的特征分派在两个等价实现里：

- `sub_1827DAD13`（RVA 0x27DAD13，SSE 版本）；
- `sub_1827DB6B2`（RVA 0x27DB6B2，AVX 版本）。

两者进入前都先 `HPGetURL` 遍历输入 2（Pattern）并 `HRLUnion` 成一个
region——即 **Pattern 是元组时先整体求并**，再逐个与输入 1（Regions）
比较；输出保持 Regions 顺序。

### 9.2 Feature 集合与精确语义

`Feature` 不是 select_shape 的 64 个形状特征，而是 **7 个关系特征**
（HALCON 文档 + 分派字符串）：

| Feature | 计算 | 单位 |
|---|---|---|
| `covers` | `HRLRegionFits`：`area(opening(region, pattern)) / area(region) · 100`；opening 为空 → 0 | % |
| `fits` | `HRLRegionFitsB`：`erosion(region, pattern)` 非空 | 0/1，忽略 Min/Max |
| `overlaps_abs` | `HRLRegionOverlapsAbs`：`area(region ∩ pattern)` | 像素面积 |
| `overlaps_rel` | `HRLRegionOverlapsRel`：`area(region ∩ pattern) / area(region) · 100`；region 为空 → 0 | % |
| `distance_center` | `HRLCalcArea` 两质心的欧氏距离 | 像素 |
| `distance_contour` | `HRLDistance2`：两组外轮廓像素中心的最小欧氏距离 | 像素 |
| `distance_dilate` | `HRLDistance1`：两边同时 3×3 膨胀到相交，`2·iterations-1`；初始相交 → -1 | 像素 |

细节（均由反编译 + 探针确认）：

- **比较是闭区间**：`comisd value,min` / `jb` 失败，`comisd max,value` /
  `jb` 失败；NaN 是无序（CF=1）因此**不通过**——这一点与 select_shape
  相反（select_shape 的 `!(v<min || max<v)` 会让 NaN 通过）。
- `fits` 完全忽略 Min/Max（探针用 `Min=1e9, Max=-1e9` 仍选中）。
- `distance_center` 的 `HRLCalcArea` 返回 `(area,row,col)`，即像素中心
  的质心；没有各向异性缩放时就是普通欧氏距离（全局变量 72 是
  HDevelop 显示用的行列比例，普通程序不会打开）。
- `distance_contour` 用 `HRLDistance2` 的轮廓点集：按 8 连通分量分别取
  外轮廓（孔不计，孤立单像素给出重复的退化点），孔内孤岛也作为独立
  分量参与距离。注意 `distance_rr_min` **算子输出**经过 float 转换
  （`sqrt` 值在 HTuple 里只剩 float 精度），但 select_shape_proto 内部
  比较的是 **double**（探针：`Min=Max=sqrt(74)` 精确选中，
  `float32(sqrt(74))` 反而不选中）。随机 fuzz 按同一口径：在 HALCON
  `get_region_contour` 去重像素集上复算 double `sqrt(minSq)`，再与
  `hv::distanceContour` 对拍；2021 组配对（含自配对）全部一致。
- `distance_dilate` 与 Chebyshev 距离等价：令
  `d = min_{p∈A,q∈B} max(|Δrow|,|Δcol|)`，则 `d=0 → -1`，否则
  `d` 为奇数取 `d`、偶数取 `d-1`（`2·ceil(d/2)-1`）。实现直接用游程
  求 `d`，不再迭代膨胀。
- 距离特征遇到空 region/pattern：HALCON 返回 3111（regions must not be
  empty）；本实现抛 `std::invalid_argument`。
- 未知 Feature：HALCON 返回 1301；本实现抛 `std::invalid_argument`。

### 9.3 Opening / erosion 的精确方向

`HRLRegionFits` 先 `HRLOpening(region, pattern)`。`HRLOpening` 的腐蚀调用
`HRLErosion2`：它把结构元按原点反射后交给 `HRLMinkowskiSub2`；而
`HRLMinkowskiSub2` 自身又按反射语义实现，两次反射抵消，因此
`HRLErosion2(R,P) = { q | q + P ⊆ R }`。随后 `HRLMinkowskiAdd1` 做普通
Minkowski 加法。代码对应 `match::regionMorph::ErosionSE/OpeningSE`
（`src/morphology/regionMorphology.cpp`），结构元坐标先平移到 (0,0)。

### 9.4 验证

探针 `rea/_work/rt_probe/ssp_probe.cpp` 读 `ssp_shapes.txt` 的 18 个形状
（矩形、圆盘、环、L、十字、棋盘、斜链、双分量、随机 blob 等），对
7 个 pattern 元组 × 7 个特征：

- 882 个特征值（`VAL`）与 HALCON oracle 对比：covers 用
  `Opening+AreaCenter`、overlaps 用 `Intersection`、距离用
  `distance_rr_min(_dil)` / `get_region_contour` 复算、fits 用
  `SelectShapeProto` 本身；
- 210 组 (`Feature`, `Min`, `Max`) 的选中下标（`SEL`）与 HALCON 逐下标
  一致。

vision 测试 `select_shape_proto.values` **882/882**、
`select_shape_proto.selection` **210/210**；数据在
`tests/data/ssp_golden.txt`。随机 fuzz 额外覆盖 2000 个构型的外轮廓
像素集（`COUT`，`get_region_contour` 去重后 count + FNV-1a 哈希）与
2021 组 `distance_contour`（`DIST`）：**2000/2000、2021/2021 一致**，
数据在 `tests/data/region_fuzz_golden.txt`，由
`rea/_work/rt_probe/region_fuzz_probe.cpp` 生成。

---

## 10. connection / union1 / union2 的复刻

### 10.1 注册与调用链

| 算子 | 注册名 / CIP | 入口 | 核心 |
|---|---|---|---|
| `connection` | `CChSeg` | RVA 0x27EF940 | `HRLConnectedComponents` RVA 0x27F86A0 |
| `union1` | `CUnion1` | RVA 0x27DCB40 | `HRLUnion` 折叠 |
| `union2` | `CUnion2` | RVA 0x27DD180 | 先并 Region2，再逐个并 Region1 |

### 10.2 connection 的段级并查集

`HRLConnectedComponents(proc, region, out, count, connectivity, local)`：

1. 段数 ≤ 1 或 `HRLIsSureConnected` 为真时直接复制成 1 个 region；
2. 否则调用 `sub_1827F8E80`（RVA 0x27F8E80）做段级并查集：
   - 只比较**相邻行**的游程；
   - 8 连通允许列区间有 1 像素对角容差（`ce + 1 >= cb`）；
     4 连通要求列区间直接相交；
   - 根取最小游程下标（反编译里较小的指针作为根）；
3. 按根重建：每个分量按原顺序复制游程（内容和输入完全一致），
   分量顺序 = **各分量首个游程**的行优先顺序。

`connection` 的连通性来自 `set_system('neighborhood', 4/8)`，默认 8。
本实现 `hv::connection(region, connectivity)` 默认 8，游程内容逐字节
一致（测试 36 组：18 个形状 × {4,8}）。

### 10.3 union1 / union2

- `union1` 是输入元组所有 region 的并集。反汇编 `sub_1827DCB40`
  （RVA 0x27DCB40）表明 HALCON 对 n>2 做**两两配对的锦标赛归并**：
  第一轮把输入两两 `HRLUnion` 到 `ceil(n/2)` 个临时 RL，之后每轮
  继续两两合并，直到 1 个；每个中间 RL 都按两输入游程数之和精确
  分配。本实现采用同样的锦标赛，但用两块扁平 `PackedRun` 缓冲区
  乒乓（`new PackedRun[n]` 不初始化），避免逐次 vector/Region 分配。
- `union2` **不是逐元素配对**：先把 Region2 的所有 region 并成 U2，
  再对 Region1 的每个 region 计算 `union(Region1[i], U2)`；输出个数
  `== |Region1|`，因此不具交换性。Region2 为空时输出 Region1 的副本。
  探针确认了 `(2,2)`、`(2,3)`、`(1,3)` 等 tuple 长度的行为。

验证数据同样在 `tests/data/ssp_golden.txt`：`UNION`（7 组 union1）、
`U2N/U2`（3 组 union2）、`CONNN/CONN`（36 组 connection），本实现
全部逐 run 一致。

### 10.4 为什么 HALCON 的集合算子快

用反汇编、运行时探针和微基准逐项确认的原因（按贡献排序）：

1. **游程宽度不是原因（2026-11-15 用 `halconxl.dll` 证伪）**。标准版
   `get_system('halcon_xl')=false`，游程是 `3×int16`（6 B）；
   `halconxl.dll` 是 `3×int32`（12 B）。用 XL 版跑同一基准，速度与
   标准版基本相同（`get_region_contour` 甚至 22.9 vs 31.5 µs），
   所以“12 B 游程导致我们慢”的旧结论不成立。差别在算法与代码生成。
   XL 的 RL 头部偏移：标准版 count `[rl+4]`/runs `[rl+0x118]`/
   结构 0x120；XL count `[rl+8]`(int64)/runs `[rl+0x130]`/结构 0x138；
   坐标掩码 `0xffff7fff` → `0xbfffffff`。
2. **单遍直接写输出缓冲区，不做排序/规范化**。`HRLMergePacked`
   （RVA 0x286BD00）从两个已排序游程数组按 `(row,cb)` 取下一个，
   能并进当前输出游程就延长，否则写入预分配的 RL；一侧耗尽后用
   紧凑循环批量复制剩余游程。输出天然有序且已合并。
3. **union1 是锦标赛而非 k 路归并**（§10.3）。`HRLUnion`
   （RVA 0x286A020）先按 region 的“形状/矩形”标志分派到
   `sub_18286B820`/`sub_18286B4E0`（矩形参与时更快）或
   `HRLMergePacked`（通用-通用），并在输出容量不足时返回 3497 让
   调用方扩容——内层循环没有边界检查。
4. **connection 的两遍重建**。`HRLConnectedComponents`
   （RVA 0x27F86A0）先为每个游程建 16 字节并查集记录（只比较相邻
   行，8 连通列容差 1），根取最小游程下标；然后**按根统计游程数 →
   每个分量只分配一次 RL → 按原顺序复制游程**。没有中间
   `vector<vector<Run>>` 的增长/搬移。其内部并行路径仅当单个
   region 的游程数 ≥500 时启用（`HGetAndReserveThreads(numRuns/500)`）；
   本基准的区域平均 163 个游程，实测 `thread_num=1` 与默认速度相同，
   所以对比不是多线程导致的。
5. **库内热路径避免每游程的坐标校验**。本库 `Run(int,int,int)`
   会调用 `checkedCoord`（越界抛异常）并检查空段；最初的归并/
   填孔/交集在每输出一个游程时都走这个构造函数，微基准显示这是
   1.2 ms → 0.55 ms 的主要来源。现在归并缓冲区用 POD `PackedRun`
   （只写字段），`unionRegion` 也直接写字段，校验只在
   `Region(std::move(...), false)` 的规范化入口做一次。

**实测**（300 个大 region / 11.1M 像素，本机负载下与 HALCON 交替运行）：

| 操作 | 优化前 | 现在 | HALCON 20.11（XL） |
|---|---:|---:|---:|
| connection（逐 region，8 连通） | 5.3 µs/区域 | **3.2 µs/区域** | 2.2 µs/区域 |
| union1（300 个一起） | 8.7 µs/区域 | **1.19 µs/区域**（2026-11-17：缓冲复用） | 1.0 µs/区域 |
| union2（前后两半） | 10.3 µs/区域 | **2.9–3.3 µs/区域** | 4.7–5.0 µs/区域 |
| intersection / difference | — | **2.2 / 2.6 µs/区域** | 2.7 / 2.9 µs/区域 |
| symm_difference | 10.2 µs/区域 | **6.2 µs/区域**（单遍按行 XOR） | 5.4 µs/区域 |
| contlength（含 fill） | 36 µs/区域 | **14.9 µs/区域** | 19.3 µs/区域 |

微基准（`rea/_work/rt_probe/merge_bench.cpp`）用与 `HRLMergePacked`
相同的 POD 归并处理同样 48 997 个游程的锦标赛：**0.30 ms**，与
HALCON union1 的 0.33 ms 基本一致。这也解释了 `union1` 之前为何停在
0.55 ms——差异就是每次重新分配两块 588 KB 缓冲的缺页（`merge_bench`
的分配在计时之外）。改成按线程复用后实测 **0.357 ms**，与微基准吻合。

补充（2026-11-17）：集合算子还有两处纯浪费被清掉——
`differenceRegionPlain` / `intersectRegionPlain` 末尾的 `normalize()`
（输出本就按 (row,cb) 升序、同行已合并，等于每次多一次 `std::sort`
+ 整表拷贝）；以及 `symm_difference` 的 `(A\B) ∪ (B\A)` 三遍结构，
非补集输入改**单遍按行 XOR**（逐行扫两边边界翻转，在 `a xor b` 的
0→1/1→0 处开合），补集输入仍走原分支以保持 HALCON 的补集公式。
6926 组集合 golden 与 60 对补集结合律仍全部通过。

### 10.5 HALCON XL 对照（halconxl.dll）

本机同时装有 XL 变体（`halconxl.dll` / `halconcppxl.dll` / `halconxl.lib`），
与标准版导出表完全一致（3977 个）。用 `build_bench_halconxl.bat` 直接
链接 `halconcppxl.lib + halconxl.lib` 即可跑同一基准；`xl_probe_xl.exe`
验证 `get_system('halcon_xl') = "true"`。

反汇编 `HRLMergePacked`（标准版 RVA 0x286BD00，XL RVA 0x2807BC0）：

| | 标准版 | XL |
|---|---|---|
| 游程数 | `[rl+4]` int32 | `[rl+8]` int64 |
| 游程数组 | `[rl+0x118]` | `[rl+0x130]` |
| 步长 | `3*n*2`（6 B） | `3*n*4`（12 B） |
| RL 结构 | 0x120 | 0x138 |
| 坐标掩码 | `0xffff7fff` | `0xbfffffff` |

`HRLUnion` 在两版里逐指令相同（仅 call 目标不同）——同一份源码，
只换了游程宽度。**XL 的速度与标准版基本相同，`get_region_contour`
反而更快**（22.9 vs 31.5 µs/区域），所以不能把本库的差距归因到
12 B 游程。

`skeleton` 的差距来源（2026-11-15 复核修正）：`sub_1827DE540` 里的
`vmovdqu ymm1` / `xmm6..xmm15` 只出现在**网格初始化/常量填充**，
细化判定本身是标量分支树；`IPThinning` 入口按 CPU 特性在 3 个实现间
分派。本库按同一数据布局（int32 偏移候选 + 分支树判定）重写后，
差距从 1.9–2.1× 降到 **1.3×**（见 §11.5、§11.7）。

---

## 11. fill_up / fill_up_shape / boundary / skeleton / 集合算子 / threshold

> 证据等级：【反编译】CIP/HRL 伪代码；【探针】`rea/_work/rt_probe/sem_probe.cpp`；
> 【Oracle】HALCON 20.11 真实算子；【A/B】300 区域 ×6926 组 golden
> （`tests/data/region_ops2_golden.txt`）。

### 11.1 注册与入口

| 算子 | 注册名 / CIP | 入口 RVA | 核心 |
|---|---|---|---|
| `intersection` | `intersection` / `CInters` | 0x27DD980 | `HRLInters` 0x286A9E0 |
| `difference` | `difference` / `CDifference` | 0x27DDC20 | `HRLDifference` 0x286A960 |
| `symm_difference` | `symm_difference` / `CSymmDifference` | 0x27DDFA0 | `HRLSymmDifference` 0x286B250 |
| `complement` | `complement` / `CIPCompl` | 0x27DD540 | `HRLComplement` 0x2869870 |
| `fill_up` | `fill_up` / `CFillUp` | 0x27AFBE0 | `HRLFillUp` 0x2806970 |
| `fill_up_shape` | `fill_up_shape` / `CFillUpFeat` | 0x27AFE40 | `HRLFillUpShape` 0x2806D60 |
| `boundary` | `boundary` / `CIPBoundary` | 0x25E6EA0 | `HRLBoundary` 0x25EA9C0 |
| `skeleton` | `skeleton` / `CIPThinning` | 0x27DE240 | `IPThinning` 0x27DE500 |
| `threshold` | `threshold` / `CSIPThreshold` | 0x293C660 | `IPBRLThresh` 0x2997F20 等（按类型分派） |

### 11.2 集合算子与 RL 的“补集标志”

HALCON 的 RL 头 `+0` 字节是**补集标志**：置 1 时 runs 表示“被排除”的像素，
区域本身是无限补集（`HRLComplement` 只翻转该字节）。因此：

```text
intersection:  ~A ∩ ~B = ~(A ∪ B)    ~A ∩ B = B \ A    A ∩ ~B = A \ B
difference:    ~A \ ~B = B \ A       ~A \ B = ~(A ∪ B) A \ ~B = A ∩ B
union:         ~A ∪ ~B = ~(A ∩ B)    ~A ∪ B = ~(A \ B) A ∪ ~B = ~(B \ A)
symm_difference = (A \ B) ∪ (B \ A)（中间结果保留标志）
```

`HRLInters/HRLDifference/HRLUnion/HRLSymmDifference` 都按上述分支调用
`HRLMergePacked`（普通并）、`sub_18286B4E0`（差）和 `sub_18286B820`
（交）三个内核；内核只看 runs，不看标志。`hv::Region` 增加
`isComplement()/setComplement()`；`area()`/`area_center` 对补集返回负面积
（探针：complement(ring5) area = −16）。

元组语义：第二个参数是对象元组时，CIP 先用 `HPGetURL` 把它并成一个 RL，
再逐个与 Region1 的每个对象运算；输出个数恒为 `|Region1|`。空 region
对象等价于空集（`intersection` → 空，`difference/symm` → 原对象）。

### 11.3 fill_up / fill_up_shape

`HRLFillUp`：

1. runs < 4 或已带“填孔缓存”标志 → `HRLCopy`；
2. 取 `HRLBorder` 的 bbox 外扩 1 的矩形，做 `rect \ region`；
3. 对背景做**4 连通**分段（`neighborhood=8` 时；否则 8 连通）；
4. 第一段是接触矩形边框的外部背景，`rect \ 外部背景` 即填掉所有孔。

`HRLFillUpShape` 与上相同，但第一段（外部背景）无条件保留，其余孔按
`Feature` 值决定：值在 `[Min,Max]` 内则填掉，否则保留为背景。等价于
`region ∪ 匹配的孔`。Feature 由 `HFeatureStrToEnum` 转码，CIP 只接受：
`area/compactness/convexity/anisometry/phi/ra/rb/inner_radius/outer_radius`
（其它字符串返回 1301）。Min>Max 时没有任何孔匹配 → 返回原 region。

### 11.4 boundary

`HRLBoundary(proc, region, out, mode, neighborhood)`：

- `mode=1 (inner)`：`Erosion2(region, HRLGolay_H(0))` 后
  `region \ eroded`。`HRLGolay_H(0)` 是 **3×3 全结构元**（探针对 3×3 方块
  给出 8 个边界像素；十字结构元只会给 4 个）。
- `mode=2 (outer)`：`Dilation2(region, HRLGolay_H(0)) \ region`。
- `mode=3 (inner_filled)`：对每个 8 连通分量 `HRLToCont` 取外轮廓点，
  写回 1 像素 run（孔洞不计；孔内孤岛单独取环）。

实现直接融合腐蚀/膨胀与差：inner 对每个 run 求 `A \ erode(A)`，outer 对
每行合并三行扩张区间再扣掉原 region；inner_filled 复用
`outerContourPixels`（已由 §7.8/§9 的 fuzz 验证）。输出按 `(row,cb)`
递增且已合并，因此直接写 `vector<Run>` 后以 `assumeNormalized=true`
构造——省掉逐 run `addRun` 的坐标校验/缓存失效，以及 `normalize()`
对已排序输出的整块排序；三元素排序用手写比较。`inner_filled` 的
轮廓点集不按行有序，改走 bbox 位图 + 整字跳零扫行直接产 run。
2026-11-15 实测 inner 9.3 → 3.1 µs、outer 12.5 → 4.9 µs
（HALCON XL 6.2 / 6.9 µs）。

### 11.5 skeleton

公开 `skeleton` 的 CIP 只是把输入 region 交给 `IPThinning`（RVA 0x27DE500），
与 shape 模型建模链的细化算法完全相同。本库复用
`match::regionMorph::Thinning`（已用公开 skeleton 在 117 组真实 NMS 输入上
逐像素验证），`hv::skeleton` 只做 `hv::Region ↔ regionMorph::Region` 适配。

**性能结构（2026-11-15 按 `sub_1827DE540` 对照）【反编译】**
1. 网格 `(bboxH+2)×(bboxW+2)` 字节，`HClearData` 全量清零（本库
   `vector.assign` 同理）；每段首尾置 1、内部 `HClearData`/`vpbroadcastb`
   置 2 —— 这里的 AVX2 只是**常量填充**，不是判定内核。
2. 初始候选 = 每段 cb、ce + 每个内部列 `up==0 || down==0` 的像素，
   存成 **int32 线性偏移**（`*(int*)(v20 + 4*v62++)`），邻域直接
   `p[±1]/p[±w]`。
3. 主迭代：逐候选跑 `LABEL_48` 的**分支树**判定（多数候选早退）；
   命中者就地压缩进同一偏移数组，然后置 0 并把 4 邻域的 2 提升为 1，
   作为下一轮候选。
4. 收尾：一次 2×2 角点预清理 + 两趟端点清理（`LABEL_183` 等），
   直到无变化。

本库对应实现：候选偏移数组 + 分支树判定（`thinDecideOffBranch`）、
清理两趟 3^8 LUT（`thinCleanup1Pure/2Pure`）、候选由相邻行 run 区间
求交产生（避免 HALCON 的 O(area) 扫描）。实测 357–372 µs/区域
（HALCON XL 272–274，约 1.3×）。

### 11.6 threshold

`CSIPThreshold` 按图像类型分派并**先把 Min/Max 转成该类型的整数**
（C 强制转换，向零截断），然后交给 `IP*RLThresh`：

| 类型 | 转换 | 非法条件（3100） |
|---|---|---|
| byte / direction / cyclic | min=clamp(v,0,2³¹−1), max=clamp(v,−2³¹,255) | min<0、max>255、min>max |
| int1 | min=clamp(v,−128,2³¹−1), max=clamp(v,−2³¹,127) | 越界或 min>max |
| int2 | min=clamp(v,−32768,2³¹−1), max=clamp(v,−2³¹,32767) | 越界或 min>max |
| uint2 | min=clamp(v,0,2³¹−1), max=clamp(v,−2³¹,65535) | 越界或 min>max |
| int4 | 两端 clamp 到 int32 | min>max |
| real / float | 边界转 **float32** 后闭区间比较 | min>max；NaN 边界 → 空 region |

探针示例：byte `[0.5,254.5]` → `[0,254]`（0 选中、255 不选）；
byte `[100.9,100.1]` → `[100,100]`（截断后合法且选中 100）；real
`0.5000000001` 选中 0.5（float32 舍入）。多通道图像**只处理第 0 通道**
（2 通道探针 `[0,50]` 只输出 ch0 命中的列）。图像 domain 用可选
`const Region*` 建模，结果再与 domain 求交。

**byte/int1 的实现算法（2026-11-15 按反编译重写）【反编译】**
`IPBRLThresh`（RVA 0x2997F20）入口按 CPU 特性与 stride 分派：

| 条件 | 实现 | 说明 |
|---|---|---|
| `byte_183CAD641 && stride>=32` | `sub_1829C6C80`（AVX2，内核 `sub_1829C79A0`） | 每 32 像素：`vpmaxub(hi,v)` / `vpminub(lo,v)` / 两次 `vpcmpeqb` / `vpand` / `vpmovmskb` 出 32 位掩码 |
| `byte_183CAD550 && stride>=16` | `sub_1829C2700`（SSE） | 同上，16 像素 |
| 否则 | `sub_182999000` | 4 张 256 项类表 `1/2/4/8` + 4 像素 nibble 的 32 分支 switch（bit4=16 为“跨块未闭合”） |

三者的共同结构：
1. **单遍扫描**，不生成中间 byte 掩膜；
2. 掩码攒成位图（SIMD 版先写进行缓冲 `v205`，标量版直接 switch 写 run）；
3. 用 `bsf`（标量版）或 64 位 `bsf` 两两配对（SIMD 版）产 `(row,cb,ce)`；
4. 输出容量按 **`ceil(width/2)*height`** 一次分配
   （`HXAllocRLNumLocal`，一行最多 ceil(w/2) 条 run），之后只扩不重排；
5. 行尾若仍有未闭合 run，用该行 `ce` 收口。

本库落地为 SSE2 版（`mask16u`/`mask16s`：`min(lo,v)==lo && max(hi,v)==hi`
取 16 位掩码，拼 64 位）+ 每行 64 位位图（2048 宽 256 B，常驻 L1）。

**run 提取（2026-11-17 按 AVX2 内核 `sub_1829C79A0` 的结构重写）**：
反编译里的内层循环是

```c
v72 = ~w;                                  /* 背景掩码 */
LABEL_41:
  bsf(v77, v73);                           /* 起点 */
  *cb = base + v77;
  v72 = v72 >> v77 << v77;                 /* 背景位清到起点之后 */
  if (!v72) { carry = 1; goto 下一字; }     /* 贯穿到字末 */
  bsf(v78, v72);                           /* 终点 */
  v73 = v73 >> v78 << v78;                 /* 前景位清到终点之后 */
  *ce = base + v78 - 1;
  ...
```

即用**前景/背景两个掩码**交替 bsf，而不是“bsf 起点 + 深移位求长度”。
本库改用等价的**翻转位掩码** `t = w ^ (w << 1)`（bit i 表示 w[i]≠w[i-1]）：
每个 run 一次循环迭代、成对取两次最低置位；字首 bit0 只在“跨字延续”
时清掉，上一字的 run 在本字首结束则先落盘。最低置位用 `_tzcnt_u64`
（编码为 `rep bsf`，无 BMI1 的老 CPU 退化为 `bsf`，非零输入结果相同）。
行内先写进 `ceil(w/2)` 大小的本地缓冲（裸指针写，无容量检查），整行
一次 `insert`——对应 HALCON 直接写预分配 RL 指针（`v75 += 6`）。
实测 run 提取从 6.5 ns/run 降到 **4.2 ns/run**（924 507 条 run）。

**踩坑**：
1. 旧写法的 `_BitScanForward64` 对 0 的索引是未定义（MSVC 这里写成 1），
   全 1 的尾段必须显式 `len = 64 - s`，否则会多产一条 run；
2. 新写法“开启”只记 `openCb`、闭合时才 append，**字首闭合那条路径
   必须显式落盘**，否则会改写上一条 run 的 `ce`（65×1 单行用例暴露，
   行内自检 `fused threshold selfcheck bad=0/3584` 抓到）。

int2/uint2/int4/real 仍走 `cv::inRange + Region::fromMask`。

### 11.7 验证与性能

`region_ops2_probe.cpp` 以 `region_fuzz_golden.txt` 的前 300 个随机构型
为输入，记录每个输出的 runs count + FNV-1a 哈希 + area：

- `intersection/difference/symm_difference` 300 对；
- 补集参与的结合律（IC/DC/IDC/SC/ICC/DCC/UC）60 对；
- `fill_up` 300；`fill_up_shape` 9 特征 ×3–6 组范围 ×120 形状 = 4320；
- `boundary` 3 种 ×300；`skeleton` 300；
- `threshold` 6 种单通道类型 + 2 通道 + domain，共 44 组 + 6 组错误分支。

`vision_tests region` 的 `region_ops2.*` 全部通过（6926/6926 输出、
6/6 错误分支；另含 tuple/补集满平面/invalid 参数等 API 断言）。

性能（300 个大 region，best-of-5 × 2–3 轮交替，2026-11-17 复测；
HALCON `thread_num=1`；倍率按 XL）：

| 操作 | 本库 | HALCON 20.11 | 备注 |
|---|---:|---:|---|
| intersection | 2.2 µs/区域 | 2.7 | **0.81×**（去冗余 normalize） |
| difference | 2.6 | 2.9 | **0.88×** |
| symm_difference | 6.2 | 5.4 | **1.15×**（单遍按行 XOR） |
| fill_up | 9.2 | 8.3 | 持平（1.11×） |
| fill_up_shape(area) | 9.5 | 11.4 | 更快（0.83×） |
| boundary inner | 3.1 | 6.0 | **更快（0.51×）** |
| boundary outer | 4.8 | 6.6 | **更快（0.73×）** |
| boundary inner_filled | 112 | 99.5 | 同量级（1.13×） |
| skeleton | 374 | 277 | **1.35×**，int32 偏移候选 + 分支树判定（HALCON 同构） |
| inner_circle（`inner_radius`） | 495 | 451 | **1.10×**，SE 行腐蚀/交复用三块缓冲 |
| contlength | 14.9 | 19.3 | **0.77×**，翻转流 + 无孔免填（§7.8） |
| compactness | 15.2 | 19.8 | **0.77×**，同上 |
| roundness / dist_mean | 10.4 | 12.9 | **0.81×**，去 `hypot` + 列区间累加（§7.6b） |
| convexity | 7.1–7.3 | 5.6 | 1.28×，流式栅格化 + 单 vector 凸包（§7.6） |
| rectangularity | 11.0–11.7 | 11.5 | **1.01×**，genRectangle2 去中间缓冲（§7.7） |
| threshold 4 MP | 3.66–3.72 ms | 3.45–3.48 ms | **1.06×**：翻转位提取 + `tzcnt` + 行缓冲 |

结论：集合/fill/boundary/`get_region_contour`/`threshold`/`rectangularity`
已与 HALCON XL 同量级或更快。`threshold` 从 1.9× 一路降到 **1.06×**
（`IPBRLThresh` 位图结构 → 翻转位提取 + `tzcnt` + 行缓冲）；
`skeleton` 从 3.1× 降到 **1.35×**（int32 偏移候选 + 分支树判定 + run 区间
候选）；`sub_1827DE540` 的 AVX2 只用于网格初始化，判定本身是标量，
因此 skeleton 剩余差距主要在清理趟与每候选约 20 cycle 的标量判定。
`union1` 从 1.9× 降到 **1.19×**：归并内核本来就与 HALCON 持平，
差的是每次重新分配 2×total×12 B 缓冲的缺页（§10.4）。

---

## 12. 区域轮廓 / 生成 / 裁剪

> 证据等级：【反编译】CIP/HRL 伪代码；【探针】`rea/_work/rt_probe/cont_gen_probe.cpp`；
> 【A/B】300 区域轮廓 + 2110 组生成/裁剪 golden
> （`tests/data/region_contour_golden.txt`）。

### 12.1 注册与入口

| 算子 | 注册名 / CIP | 入口 RVA | 核心 |
|---|---|---|---|
| `get_region_contour` | `get_region_contour` / `CFetchContour` | 0x27E2800 | `HRLToCont` 0x2DF00A0 |
| `gen_contour_region_xld` | `CIPGenContRegionXLD` | 0x2D01EA0 | `HRLToCont` |
| `gen_region_points` | `gen_region_points` / `CStoreCoord` | 0x27E5400 | 逐点 run 合并 |
| `gen_region_line` | `gen_region_line` / `CStoreLines` | 0x27C2BE0 | `HRLLine` 0x2867A00 |
| `gen_region_polygon` | `gen_region_polygon` / `CStorePolygon` | 0x27CB540 | `HRLPolygon` 0x2866CC0 |
| `clip_region` | `clip_region` / `CIPClipRegion` | 0x27EAE20 | `HRLClipp` 0x27F6600 |
| `clip_region_rel` | `clip_region_rel` / `CIPClipRelRegion` | 0x27EB1E0 | `HRLRelClipp` 0x27F6320 |

### 12.2 get_region_contour：crack 环 → 像素链

`HRLToCont` 的输出不是边界像素集合，而是**有序像素链**：

1. 按全局 `neighborhood`（默认 8）把 region 拆成 8 连通分量；
2. 每个分量在 bbox 外扩 1 的位图上，从**第一个 run 最右像素的左上角**
   出发向东，沿 crak 环顺时针行走（区域始终在行进方向右侧）；
3. 每经过一条单位 crack 边，记录其右侧前景像素；与上一条边记录相同
   则跳过（连续去重）；
4. 起点规则：`get_region_contour` 的起点是第一条边右侧的像素。
   crack 顶点本身的顺序由“右侧像素必须前景、左侧像素必须背景”唯一
   确定；在**鞍点**（两个对角前景）有两条候选边，取右侧像素不同于
   上一条边的那个（切到对角分量）；
5. 单像素分量的退化轮廓是**两个相同点** `(r,c),(r,c)`；
6. 孔洞不计（`get_region_contour` 只给外轮廓）；孔内孤岛作为独立
   8 连通分量单独给链。

`gen_contour_region_xld('center')` 使用同一条链，坐标换成
`(x=col, y=row)`；单像素分量的 XLD 退化为一个点
`(col-0.5, row-0.5)`（HALCON 20.11 探针行为）。

`'border'` / `'border_holes'` 的 crack 顶点多边形由 `HContourToBorder`
（RVA 0x2D02A20）从同一条像素链转换：

1. 由 `HCCFromCont` 求相邻像素的方向码（0=E,1=NE,2=N,3=NW,4=W,
   5=SW,6=S,7=SE；重复点也记 0）；
2. 对每个链点，用 `(prev,cur)` 查 8×8 偏移表（RVA 0x3C61120，每项
   最多 4 个 `(dRow,dCol)`，单位 0.5）生成 crack 顶点；
3. 首点用链的**最后一条边**作为 prev；末尾重复第一个顶点；
   单像素分量直接输出 1×1 方框的 5 个顶点；
4. `border_holes`：先给外轮廓，再 `fill_up(region) \ region` 得到孔
   区域，按 **8 连通**拆孔并递归生成孔轮廓（孔中岛递归）。

探针验证：300 区域的 `border` 与 `border_holes` 均逐点一致
（`border_table` 表由运行时 dump，见 `contour_border_table.h`）。
`center_holes` 不是合法模式（HALCON 返回 1301）。

验证：300 个区域（含 pixel/线/对角/方块/L/环/棋盘/孔内孤岛/圆/负坐标）
的 `get_region_contour` **18 238 个点逐点一致**，XLD center/border/
border_holes 同样逐点一致。

### 12.3 生成算子

- `gen_region_points`：CIP 用 `(int)(v+0.5)`（C 截断）取整，**不是**
  round-half-away；负数半值 `-25.5 → -25`。逐点生成 1 像素 run，最后
  按行排序并合并相邻/重叠 run。
- `gen_region_line`：端点按 **round-half-away** 取整；同行为一条
  `[min col, max col]` run；否则调用两次 `HRLInterpol`（a8=0/1）得到
  每行左/右槽，合成 `[cb,ce]`。行主导时宽度 1，列主导时宽度可达 2。
  400 组随机端点（含半值/非半值）与 HALCON 逐 run 一致。
- `gen_region_polygon`：每个顶点先 round-half-away；对相邻顶点对调用
  `HRLLine` 后全部求并。**不自动闭合**（首尾重复点由调用方给）。
  150 组 2–8 顶点随机多边形逐 run 一致。

### 12.4 clip_region / clip_region_rel

- `clip_region(Row1,Column1,Row2,Column2)` = `region ∩ 矩形`；
  `Row1>Row2` 或 `Column1>Column2` 直接返回空（不交换端点）。
- `clip_region_rel(Top,Bottom,Left,Right)`：
  `row1+Top .. row2-Bottom`、`col1+Left .. col2-Right`（相对
  **自身 bbox**）；负边距向外扩张，再次与 region 求交。
  300 区域 ×2 组随机边距逐 run 一致（CLIP 300 组也全过）。

### 12.5 性能

300 个大区域，best-of-5 × 3 轮交替（2026-11-15 优化后复测）：

| 操作 | 本库 | HALCON 20.11 | 备注 |
|---|---:|---:|---|
| get_region_contour | 21–26 µs/区域 | 23–37 µs/区域 | **0.6–0.95×（已反超）**，64 项方向 LUT + east/west 整段走 |
| clip_region（半 bbox） | 3.2 µs/区域 | 2.4 µs/区域 | 1.35× |
| gen_region_points/line/polygon | 微秒级 | — | 未单独基准 |

2026-11-15 分三轮优化 `get_region_contour`：
1. “按 bbox 建位图”→“每行 run 下标区间 + 每步只查 A/B/C/D 四个邻域
   像素”，160 → 64–129 µs；
2. 方向判定压成 64 项 LUT（`d` × 4 邻域位），鞍点规则等价化成
   “上一条边右侧像素（E→B、S→D、W→C、N→A）≠ 候选边右侧像素
   （E→A、S→B、W→D、N→C）”；
3. east/west 整段走（一次跨完一段水平裂缝；west 还必须被“本行左侧
   最近前景 + 1”夹住）+ 全部分量直接追加到同一输出 vector 并按 bbox
   周长预分配 → **21–26 µs，已快于 HALCON XL**。

基准集 300 个形状与 HALCON `get_region_contour` 点数/行哈希/列哈希
**301/301 全等**（`bench_cont_probe` vs `bench_cont_vision`，
`diff_cont.py` 输出 `diffs 0`）。

### 12.6 暂未实现

- `gen_region_polygon_filled`（扫描线填充的边界取整规则尚需更多探针）；
- `sort_region`、`rank_region`、`expand_region`、`interjacent`、
  `partition_rectangle`、`select_shape_std`。
