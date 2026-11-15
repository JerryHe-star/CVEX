# vision 项目交接文档（HALCON 20.11 算子复刻）

> 最后更新：2026-11-15
> 代码根目录：`D:\Repos\ThirdParty\shape_based_matching\vision`
> 反编译/探针资产：`D:\Repos\ThirdParty\rea\_work\`
>
> 给下一个接手的人/AI：先读 §1–§3，再按 §8 选任务。所有数值结论都以
> HALCON 20.11 golden 对拍为准，不要凭经验改默认值。

---

## 0. 项目目标与硬性约束

**目标**：把 HALCON 20.11 的 region 算子逐值/逐 run 复刻到一个不链接
HALCON 的 C++ 库 `vision_core` 中，并用真实 HALCON 输出做 golden 对拍。

**硬性约束**：

1. 永远用中文回复用户。
2. **不要修改 `shape_based_matching/matching/`**（用户明确要求“matching 先不动”）。
3. 不许猜参数。默认值、取整、边界、坐标约定必须先查反编译或探针。
4. 保持 HALCON 的数值行为，不做“更精确”的替换。
5. 行为改动必须过 golden：`vision_tests region` + `ctest` 全绿。
6. 代码修改总结按 `CLAUDE.md` 的格式：先列文件，再按文件列功能+可点击行号。

---

## 1. 快速上手

### 1.1 构建

```bat
cmd /c "D:\Repos\ThirdParty\shape_based_matching\vision\build.bat"
```

等价手工命令（VS2022 x64 + OpenCV 4.13）：

```bat
cmake -S . -B build -G "Visual Studio 17 2022" -A x64 ^
      -DOpenCV_DIR="D:/Repos/Projects/CVEX/ThirdParty/opencv/opencv-4.13.0/build"
cmake --build build --config Release --target vision_tests
```

产物：

- `build\lib\Release\vision_core.lib`
- `build\bin\Release\vision_tests.exe`

> Git Bash 里 `cmd //c` 必须给 bat 的**绝对路径**；相对路径偶尔会报
> “不是内部或外部命令”。shell 的 cwd 在多次调用之间可能被重置到
> `D:\Repos\ThirdParty\rea`，命令里最好显式 `cd` 或写绝对路径。

### 1.2 测试

```bat
build\bin\Release\vision_tests.exe region
ctest --test-dir build -C Release
```

`region` 子命令会跑：

- 64 特征 ×37 区域 = **2368/2368**（1e-6）
- `select_shape` 38 区域 ×226 组
- `inner_circle` 260、`convex` 260、`gen_rectangle2` 408
- `select_shape_proto` 882 个值 + 210 组筛选
- `connection` 36 组、`union1` 7 组、`union2` 3 组
- `contlength` 18 个形状 + 若干退化边界

输出末尾应为 `REGION PASS all`。

### 1.3 基准

```bat
cd /d D:\Repos\ThirdParty\rea\_work\rt_probe
bench_vision.exe bench_shapes.txt 5
bench_halcon.exe bench_shapes.txt 5
set HALCON_SINGLE_THREAD=1 && bench_halcon.exe bench_shapes.txt 5
```

- `bench_shapes.txt`：300 个大区域 / 11.1M 像素。
- 小区域集用 `sel_shapes.txt`（38 个形状，SHAPE/RUN 格式）。
- **机器负载会让结果波动 2–4×**。HALCON 和本库要交替跑、取 best-of-5，
  不要拿单次数字下结论。

### 1.4 重新生成 golden

以 `select_shape_proto` / `connection` / `contlength` 为例：

```bat
cd /d D:\Repos\ThirdParty\rea\_work\rt_probe
ssp_probe.exe
copy ssp_golden.txt D:\Repos\ThirdParty\shape_based_matching\vision\tests\data\
```

- `ssp_shapes.txt`：18 个确定性形状（矩形、圆盘、环、L、十字、棋盘、
  斜链、双分量、随机 blob 等）。
- `ssp_golden.txt`：`UNION / CONNN / CONN / U2N / U2 / CONT / VAL / SEL`
  七类记录。
- 探针源码：`rt_probe\ssp_probe.cpp`；构建脚本模式见 `build_ssp.bat`。

---

## 2. 当前完成度（2026-11-15）

| 能力 | 状态 | 验证 |
|---|---|---|
| `region_features` 64 特征 | 完成 | 2368/2368（1e-6） |
| `select_shape` | 完成 | 226/226 组下标 |
| `inner_circle` | 完成 | 260/260 逐值 |
| `convex`（shape_trans） | 完成 | 260/260 逐 run |
| `gen_rectangle2` | 完成 | 408/408 逐 run |
| `shape_trans` 9 模式 | 完成 | Oracle 对拍 + 文档 §3 |
| `select_shape_proto` 7 关系特征 | 完成 | 882/882 值 + 210/210 筛选 |
| `connection` 4/8 | 完成 | 36/36 组逐 run |
| `union1` / `union2` | 完成 | 7/7、3/3 逐 run |
| `contlength`（顶点计数版） | 完成 | 2368 特征值 + 18/18 CONT |
| 形态学 8 算子 + thinning | 完成 | 既有 golden/对拍 |

`ctest`：3/3 通过。

### 2.1 性能现状（300 大区域，best-of-5，与 HALCON 交替）

| 操作 | 现在 | HALCON 20.11 | 备注 |
|---|---:|---:|---|
| 64 特征一次扫描 | 0.32–0.40 s | 3.6–4.1 s | 约 10× 更快 |
| 5 特征一次扫描 | 10–12 ms | 6.6–7.0 ms | 主要受 contlength 影响 |
| contlength | 9.5–11.5 ms | 6.5–8.0 ms | 1.3–1.6× |
| connection（逐区域） | 3.1–3.6 µs/区域 | 2.2–3.3 µs/区域 | 已基本同量级 |
| union1（300 个） | 1.8–2.8 µs/区域 | 1.2–1.8 µs/区域 | 1.2–1.5× |
| union2（前后两半） | 3.5–4.4 µs/区域 | 4.8–6.7 µs/区域 | **本库更快** |
| select_shape_proto covers/fits | 70–78 / 43–51 µs | 54–59 / 41–51 µs | 同量级 |
| select_shape_proto distance_dilate | 17–18 µs | 12–14 µs | 游程 Chebyshev 闭式 |
| 小区域 64 特征 | 24 µs/区域 | 31 µs/区域 | 更快 |

**关键认知**：本机 HALCON 是标准版（`get_system('halcon_xl') = "false"`），
游程是 **6 字节 int16**；本库 `hv::Run` 按 HALCON **XL** 语义是
**12 字节 int32**。所有集合/复制类算子的剩余差距主要来自这里，不是算法。
详见 `doc/halcon_region_features_shape_trans.md` §10.4。

---

## 3. 代码结构地图

```text
vision/
├── src/
│   ├── core/hv_types.h/.cpp        Region（int32 run）、Image、XldCont
│   ├── morphology/
│   │   ├── regionMorphology.*      8 个形态学 + Thinning + 任意 SE
│   │   ├── region_bridge.*         hv::Region <-> regionMorph::Region
│   │   └── morph_core.*            阈值/掩膜/形态学 CLI 分发
│   └── region/
│       ├── region_primitives.*     HRL* 原语、集合运算、contLength、距离
│       ├── region_ops.*            connection / union1 / union2
│       ├── region_features.*       64 特征 + RegionFeatureContext 惰性缓存
│       ├── select_shape.*          select_shape
│       ├── select_shape_proto.*    select_shape_proto 7 关系特征
│       └── shape_trans.*           9 种 shape_trans 模式
├── tests/
│   ├── region_test.cpp             region 子命令全部 golden/边界测试
│   └── data/
│       ├── region_features_golden.txt  2368 个特征值
│       ├── inner_circle_golden.txt
│       ├── convex_golden.txt
│       ├── rect2_golden.txt
│       ├── select_shape_golden.txt
│       ├── ssp_shapes.txt               18 个形状输入
│       └── ssp_golden.txt               connection/union/proto/contlength
├── doc/
│   ├── halcon_region_features_shape_trans.md  ★ 主要证据文档
│   ├── halcon_basic_types.md
│   ├── halcon_architecture.md
│   └── hv_types.md
├── README.md
└── build.bat
```

**先读**：`doc/halcon_region_features_shape_trans.md`
（§7.8 contlength、§9 select_shape_proto、§10 connection/union1/union2、
§10.4 性能差异分析）。

---

## 4. 关键实现与 HALCON 证据（摘要）

### 4.1 Region 表示

- `hv::Run{row, cb, ce}` 是 **int32 三元组（12 B）**，闭区间，按
  `(row,cb)` 升序、同行相邻/重叠已合并。
- `Region` 有惰性 normalize/bbox/area 缓存；`convexPrimitive` 对应
  HALCON 的“凸原始 region”标志。
- 坐标范围 ±2^30（HALCON XL），越界抛异常。

### 4.2 主要 RVA

| 内容 | 位置 |
|---|---|
| `region_features` CIP | RVA 0x27D7C40 |
| `select_shape` CIP | RVA 0x27D49A0 |
| `select_shape_proto` CIP | RVA 0x27DA800 |
| proto 分派（SSE/AVX） | RVA 0x27DAD13 / 0x27DB6B2 |
| `connection` CChSeg | RVA 0x27EF940 |
| `HRLConnectedComponents` | RVA 0x27F86A0 |
| connection 并查集 | RVA 0x27F8E80 |
| `union1` CUnion1 | RVA 0x27DCB40 |
| `union2` CUnion2 | RVA 0x27DD180 |
| `HRLUnion` | RVA 0x286A020 |
| `HRLMergePacked` | RVA 0x286BD00 |
| `HRLRegionFits/FitsB` | RVA 0x2858A60 / 0x2858900 |
| `HRLRegionOverlapsRel/Abs` | RVA 0x2859A40 / 0x2859BC0 |
| `HRLDistance1/2` | RVA 0x2858C80 / 0x28051C0 |
| `HRLToCont` | RVA 0x2DF00A0 |
| `HContLength` | RVA 0x287DE40 |
| `shape_trans` CIP | RVA 0x27EB560 |

反编译树：`rea\_work\halcon_decomp\final\source\hlib\region\`。
查找：`bash tools/lookup.sh func|rva|str|op <key>`。

### 4.3 select_shape_proto（易错点）

- Feature **不是** `select_shape` 的 64 个形状特征，只有 7 个：
  `covers / fits / overlaps_abs / overlaps_rel / distance_center /
  distance_contour / distance_dilate`。
- `Pattern` 是 region 元组，**先整体求并**，再逐个与 `Regions` 比较。
- 闭区间 `min <= value <= max`；**NaN 不通过**（与 select_shape 相反）。
- `fits` 完全忽略 Min/Max。
- `distance_dilate`：`d = min 像素对 Chebyshev 距离`；
  相交→`-1`，否则 `d` 奇数取 `d`、偶数取 `d-1`。
  注意列距是**像素列差**，不是中间背景像素个数（曾因此差 2）。
- `distance_contour`：内部比较的是 **double** `sqrt(minSq)`；
  但公开算子 `distance_rr_min` 的 HTuple 输出会经过 float 转换。
  生成 golden 时必须用 `get_region_contour` 的点集自己复算 double，
  否则边界测试会错（`Min=Max=sqrt(74)` 选中，`float32(sqrt(74))` 不选中）。

### 4.4 contlength（易错点）

HALCON 按 **8 连通分量分别**求外轮廓再求和：

- 孔洞不计；
- 嵌套在别的分量孔洞里的孤岛要单独算（7×7 环 + 孔内单像素 = 25）；
- 孤立单像素分量贡献 1；
- 链长 = 轴向步 + 对角步·√2，可用 2×2 网格顶点计数：
  - 1 个前景像素（凸角）→ 0
  - 3 个前景像素（凹角）→ 1 对角步
  - 2 个边相邻前景 → 1 轴向步
  - 2 个对角前景 → 2 对角步

实现：`region_primitives.cpp` 的 `filledRegion` + `contLengthComponent` +
公开 `contLength`（按分量拆分；单分量有 O(R) 快速判定）。
**不要**用全局填孔替代逐分量处理，否则岛中岛会少算。

### 4.5 connection / union1 / union2

- `connection`：只合并**相邻行**；8 连通列容差 1、4 连通容差 0；
  根取最小游程下标；输出按各分量首个游程的行优先顺序；游程原样复制。
- `union1`：HALCON 是**两两配对的锦标赛**（`ceil(n/2)` 个临时 RL，
  每轮减半），不是 k 路归并。
- `union2`：先并 **全部 Region2** 成一个 U2，再逐个 `union(R1[i], U2)`；
  输出个数 `== |Region1|`，不具交换性。Region2 为空时本库输出
  Region1 的副本（HALCON 默认 `no_object_result` 行为未在本库建模）。

### 4.6 性能经验（重要）

1. **不要在每个输出游程上调用 `Run(int,int,int)`**：
   它会对 row/cb/ce 做越界检查和空段检查。热路径直接写字段，
   或用仅用于临时缓冲的 POD `PackedRun`。这是 union1 从 1.2 ms
   降到 0.55 ms 的主要原因。
2. 归并缓冲区用 `new PackedRun[n]`（POD 默认不初始化），
   不要用 `std::vector<Run>(n)`（会初始化整块内存）。
3. `connection` 用两遍重建：先按根统计游程数、精确 `reserve`，
   再填充；不要用会增长的 `vector<vector<Run>>`。
4. 基准要在 HALCON 与本库之间交替跑；单次数字在负载下不可信。
5. HALCON 标准版是 6 B int16 游程，本库是 12 B int32；比较时要把
   这一点算进去。

---

## 5. 踩过的坑（按血泪程度排序）

1. **HALCON 探针必须 `SetSystem("clip_region","false")`**，
   否则负坐标区域会被裁到 0，所有 golden 都错。
2. **`select_shape_proto` 不是形状特征筛选**。第一版误以为是 64 特征
   的距离版，查文档后才发现只有 7 个关系特征。
3. **`union2` 不是逐元素配对**。先 union 全部 Region2 再逐个合并。
4. **`distance_contour` 的 float/double 精度陷阱**（见 §4.3）。
5. **`distance_dilate` 列距 off-by-one**：`cb - ce` 而不是 `cb - ce - 1`。
6. **contlength 的嵌套分量**：全局填孔会把孔内孤岛吞掉，必须按
   8 连通分量分别处理。
7. **`Run` 构造函数校验**是隐藏性能杀手（见 §4.6）。
8. **HALCON 空 region 探针**：`store_empty_region=true` 下对空 region
   调 `union2` 可能让 HALCON 内部崩溃（0xC0000409）；不要用 HALCON
   验证空 region 的 union2，库内语义按文档自行定义。
9. **HALCON 探针进程缺 DLL**：用 `cl` 编译后直接在 Git Bash 运行可能
   报 exit 127；用绝对路径 + 正确的 cwd，或 Python `subprocess` 看
   真实返回码。
10. **`.pdata` 的 size 不可信**（ICF 折叠）；用 `flow.py`/capstone/IDA
    重新界定函数边界。
11. **`halcon_xl` 是字符串**（`"true"/"false"`），不是整数；`HTuple::L()`
    取它会报错/崩溃。用 `S()`。
12. **HALCON `neighborhood` 是全局参数**（默认 8）。本库的
    `connection` 接受 connectivity 参数；`region_features` 的
    `contlength/connect_num` 固定按 8 连通实现，未建模全局参数。
13. **bench 用错输入文件**：`bench_vision_small.txt` 是输出日志不是
    形状文件；小区域集用 `sel_shapes.txt`。输入为空时 bench 会崩。
14. **`convex` / `gen_rectangle2` 的槽填充**：相邻边共享槽位时后写
    覆盖前写；照抄 HALCON 的 `dst.back() = slots.front()`。
15. **select_shape 与 select_shape_proto 的 Min/Max 语义不同**：
    前者整数特征 ceil/floor、NaN 通过、min>max 惰性报错；后者闭区间、
    NaN 不通过、无 min>max 检查。

---

## 6. 已知差异与限制

1. **表示层**：本库 int32 / HALCON 标准版 int16。XL 语义是本项目的
   设计选择，不要为了跑分改成 int16；如确需提速，应做“坐标全在
   int16 范围内时走 packed 临时缓冲”的**可选快路径**。
2. **contlength** 仍比 HALCON 慢 1.3–1.6×（逐分量 fill + 顶点扫描）。
3. **convexity** 约 1.8×、**roundness/dist_mean** 约 1.5×、
   **select_shape** 小数据约 2×（绝对值 0.4 ms 级）。
4. **union1** 约 1.2–1.5×（int32 游程 + 每 region 的 Region 对象管理）；
   归并内核微基准已与 HALCON 同级（0.30 ms vs 0.33 ms）。
5. **shape_trans**：
   - `inner_center` 在 L 形上与 HALCON 差 1 像素（HALCON 用
     `IPThinning(mode=0)`，本库用的是 `skeleton` 同款 Thinning）；
   - `ellipse` 栅格化：HALCON 走 XLD 采样，本库走解析二次方程，
     L 形面积 129 vs 121（几何参数一致）；
   - 半径 1.0、圆心 .5 的极小圆有 2×2 vs 2×1 的退化差异。
   均记录在 doc §6.2。
6. **空输入/空 region 的全局语义**（`no_object_result`、
   `empty_region_result`、`store_empty_region`）未完整建模；本库
   按各 API 注释返回空/抛异常。
7. **`max_connection`**（connection 的分量数上限）未实现。
8. **`distance_*` 遇到空 region/pattern** 抛 `std::invalid_argument`
   （对应 HALCON 3111）；covers/fits/overlaps 对空输入返回 0/false。

---

## 7. 资产地图

| 资产 | 路径 |
|---|---|
| 本库 | `D:\Repos\ThirdParty\shape_based_matching\vision` |
| HALCON 20.11 | `D:\Program Files\MVTec\HALCON-20.11-Steady` |
| halcon.dll / IDA | `rea\test2\halcon.dll`、`rea\_work\halcon.dll.i64` |
| 反编译树 | `rea\_work\halcon_decomp\final\source\hlib\` |
| 索引 | `rea\_work\halcon_decomp\final\index_lines.tsv`、`INDEX.md` |
| 快速查找 | `rea\_work\halcon_decomp\final\tools\lookup.sh` |
| 探针/基准 | `rea\_work\rt_probe\` |
| 技能说明 | `rea\.claude\skills\halcon-reverse-engineering\SKILL.md` |

常用探针：

- `ssp_probe.exe`：proto/connection/union/contlength golden 生成；
- `cont_probe.exe`：contlength 轮廓与规则；
- `dist_probe.exe`：distance 精度（double vs float）；
- `merge_bench.exe`：归并内核 int32/int16 微基准；
- `lib_union_bench.exe`：库内 union1 vs 本地内核；
- `union_fast_probe.exe`：rect 快速路径；
- `xl_probe.exe`：`get_system('halcon_xl')`；
- `bench_vision.exe` / `bench_halcon.exe`：性能对比。

---

## 8. 后续工作清单（建议顺序）

### P0：收尾/稳态

1. 用干净的机器负载重跑一遍 `bench_vision`/`bench_halcon`，把 README
   §5 的数字固定为“区间 + 测试条件”。
2. 补一个 `contlength` 随机形状 fuzz 测试：随机生成 2000 个区域，
   与 HALCON `Contlength` 逐值比对（防止顶点计数公式在罕见构型出错）。
3. 给 `outerContourPixels`/`distanceContour` 加同样的随机 fuzz
   （HALCON `get_region_contour` 点集或 `distance_rr_min` 值）。

### P1：性能

4. `contlength`：合并“分量拆分 + 填孔 + 顶点扫描”，减少每分量
   Region 构造；目标 < 7 ms（HALCON 同级）。
5. `union1`：评估可选 int16 packed 临时缓冲（仅当所有 row/cb/ce 落在
   int16 范围时启用），把剩余 1.2–1.5× 补上；必须用 882/36/7/3 组
   golden + 随机形状验证。
6. `convexity` / `roundness/dist` / `rect2`：继续按 run/端点优化，
   目标 1.2× 以内。

### P2：功能

7. 若用户需要，补 `intersection`、`difference`、`symm_difference`、
   `complement`、`fill_up`、`max_area` 等集合算子（实现思路已在
   `CIPSet.c`/`HRLUnion`/`HRLMergePacked` 中）。
8. `max_connection`、`neighborhood=4` 对 `region_features` 的影响
   （目前固定 8）。
9. 空输入/空 region 的全局系统参数语义（可选）。

### P3：文档

10. 每次行为改动后同步更新：
    - `doc/halcon_region_features_shape_trans.md` 对应章节；
    - `README.md` 的算子表/测试/性能；
    - 本 `HANDOVER.md` 的“现状”和“后续”。

---

## 9. 交接检查清单

接手后先做：

- [ ] `build.bat` 能构建，`vision_tests region` 输出 `REGION PASS all`
- [ ] `ctest --test-dir build -C Release` 3/3
- [ ] 跑一次 `bench_vision.exe bench_shapes.txt 3` 确认基准可运行
- [ ] 读 `doc/halcon_region_features_shape_trans.md` §7.8/§9/§10
- [ ] 确认 `matching/` 没有被修改
- [ ] 任何新算子先写探针/golden，再写实现，最后跑全量回归

**提交/交付前**：

- [ ] `git diff` 只包含预期文件（本仓库可能不是 git repo，按实际检查）
- [ ] 删除临时日志/损坏的探针文件
- [ ] golden 数据与探针源码保持一致（重新生成后要 copy 到 `tests/data/`）
