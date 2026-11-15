# HALCON 20.11 整体结构清单
## 从内存分配、DB 对象、图标对象、HTuple、HHandle 到算子分派

> 姊妹文档：[`halcon_basic_types.md`](halcon_basic_types.md) 给出了
> HImage / HRegion / HXLDCont 的逐字段布局与探针；本文补全 HALCON
> **整体架构**：还有哪些对象、它们如何被引用/传递/分派。
>
> 证据等级同前：**【反编译】** / **【探针】** / **【Oracle】** /
> **【推断】**。反编译树：`rea/_work/halcon_decomp/final/source/hlib/`。
>
> **范围说明**：本文与 `halcon_basic_types.md` 的逐字段分析针对**标准
> HALCON 20.11**（int16 游程）。本工程 `hv` 库按 **HALCON XL** 建模
> （int32 游程、2^30 上限）；对象记录层不变，只有 RL 布局不同，见
> `halcon_basic_types.md` 附录 A。

---

## 0. 结论速览

HALCON 的内部可以分成 6 层，**所有对外句柄最终都是某一层记录的指针**：

```text
C++ API   HImage / HRegion / HXLDCont / HTuple / HHandle
              │  (Hkey = Hobject = 指针)
C API     Hobject / Hlong / Htuple ──────────────┐
              │                                  │
DB 层     元组(72B) 图像(216B) region(80B) XLD(96B) HTuple(56B)
              │                                  │
过程层     Hproc_handle: 线程上下文 + 参数数组 + DB manager + 内存池
              │
算子层     知识表(名字→CIP*/IP* 函数指针) + CCallHProc 分派
              │
执行层     Scheduler / 线程 / OpenMP / SIMD / 图像缓存
```

一句话：**HALCON 是“句柄即记录指针 + 元组承载图标对象 + HTuple 承载
控制值 + HHandle 承载长期模型 + Hproc 承载一次算子调用的参数与上下文”**
的设计。

---

## 1. 对象类型总表

DB 初始化时按类型建空闲链表，记录大小可直接从分配点读出
【反编译 `DBNew.c:5990-6287`】：

| 记录 | magic | 大小 | 用途 | 详见 |
|---|---|---:|---|---|
| HObject 元组 | `1234567893` | 72 B | domain + 通道数组 | basic_types §1.1 |
| image 通道 | `1234567892` | 216 B | 单通道 dense 像素 + 64B 头 | basic_types §2 |
| region 通道 | `1234567891` | 80 B | RL 指针 | basic_types §3 |
| XLD 对象 | `1234567895..99` | 96 B | contour/polygon/parallel | basic_types §4 |
| HTuple 值对象 | `1234567894` | 56 B | 持久化控制值数组 | 本文 §5.4 |
| HHandle 记录 | 无 magic（类型对象校验） | 48 B | 模型/字典/标定等长期句柄 | 本文 §6 |

> `1234567890 + n` 是 XLD class 的 magic 基址；`1234567893` 是图标
> 元组；`1234567894` 是控制值元组。三者不要混。

---

## 2. DB 对象层（句柄 = 指针）

### 2.0 DB 是什么、不是什么

**DB = HALCON data base（HALCON 内部对象数据库）**，不是 SQL 数据库，
也**不是“图像对象池”**。它是所有句柄可见记录的**注册表 + 分类型对象池
+ 引用计数 + 活跃表/计数 + 类型校验**。

它管理：

- 全部图标对象记录：HObject 元组、image、region、XLD；
- 控制值记录：HTuple；
- 记录之间的共享/复制/释放（refcount）；
- 活跃对象清单、对象计数、创建者/spy 信息；
- DB 开关（`set_system('database','false')`）。

它**不管理**：

- 图像像素 buffer：由 `HXAlloc` / `HAllocImageMatrix` /
  `HAllocImageCached` 分配，image 记录 `+8` 只是指向它；
- region 的 RL：由 `HXAllocRLNum` 单独分配，region 记录 `+8` 指向它；
- XLD 的 x/y/属性：由 `HAllocXLDCont` / `HXAlloc` 单独分配；
- HHandle（形状模型/NCC/字典等）：另有 48 B 的 handle 池，不在 DB。

所以更准确的说法是：**DB 是“句柄记录的对象池/注册表”，图像只是其中
一种记录类型；像素数据另有分配器和缓存。**

证据：

- `HDataBaseSwitch @ 0x702160`：打开时 `byte_183B94460 = 0`；关闭时
  遍历五类活跃表、把每条记录的 DB 标志字节清零、清空活跃表与计数，
  再置 `byte_183B94460 = 1`；
- `HDataBaseState @ 0x7022e0`：返回 `byte_183B94460 == 0`；
- `DBCountImage/Region/Object/XLD/ObjectTuple` 在 DB 关闭时打印
  “functionality is not available while HALCON data base is switched off”。

### 2.1 为什么“句柄就是指针”

所有 `HPGetImage` / `HPGetRL` / `HPGetXLD` / `DBFetch*` 的第一步都是：

```c
if (*(int*)handle == 123456789x) { ... }   // 直接解引用句柄
```

探针也验证 `HObject::Key()` 指向的记录 magic 正确
（`halcon_basic_types.md` §8.2）。因此：

- `HImage` / `HRegion` / `HXLDCont` 的 C++ 对象只保存一个指针；
- `Hobject`（C API）与 `Hkey`（C++）同义；
- 复制句柄 = 增加记录引用计数，不复制数据。

### 2.2 活跃表、free-list 与计数

DB manager（`qword_183CAC560`，每个线程还有 `proc+32)+2816`）按类型
分成 32 B 一块：前面是活跃表根，后面是 free-list 头，最后是计数器。
`HDataBaseSwitch` 关闭 DB 时会遍历这些活跃表并把记录标志清零。

| 类型 | 活跃表根 | free-list head | 记录 DB 标志 | 计数 offset |
|---|---:|---:|---:|---:|
| HTuple | +0 | +8 | +48 | +160 |
| HObject 元组 | +32 | +40 | +64 | +184 |
| region | +64 | +72 | +72（见注） | +176 |
| image | +96 | +104 | +120 | +200 |
| XLD | +128 | +136 | +88 | +192 |

> 注：region 的 manager 偏移 `+72` 与记录内的 DB 标志 `+72` 是两套
> 地址空间，数值相同纯属巧合。
>
> 活跃表通过记录的链表指针串联（tuple/region 用 +48，image 用 +104，
> XLD 用 +64，HTuple 用 +32）。

`DBCountRegion` / `DBCountXLD` / `DBCountImage` 直接读这些计数。
DB 开启时 `DBStore*` 从 free-list 取节点、写 magic/pid/DB 标志、挂入
活跃表并递增计数；`DBDel*` 减引用、归零后摘除活跃表、释放 payload、
记录还回 free-list。DB 关闭（`byte_183B94460 = 1`）时记录仍然分配/
复用，但**不入表、不计数**，`DBCount*` 直接报不可用。

### 2.3 引用计数

- 图标记录：image `+80`、region `+24`、XLD `+40`、元组 `+40`；
- `DBCopyObject` / `DBCopyXLD` / `DBObjectNew*` 做 `lock inc`；
- `DBDel*` 做 `lock dec`，归零调用类型释放函数。

> 这解释了 `Compose3` 三个通道共享同一 image 记录、`ref=4` 的现象。

### 2.4 DB ≠ 图像缓存

| 名称 | 作用 |
|---|---|
| DB image record（216 B） | 图像元数据：类型、宽高、data 指针、时间戳 |
| `HAllocImageCached` / `HFreeImageCached` | **像素 buffer 缓存**，按尺寸复用内存 |
| `HAllocImageMatrix` | 分配像素 buffer |
| `HXAllocRLNum` | 分配 region 的游程数组（标准 6 B / XL 12 B int32） |
| `HAllocXLDCont` | 分配 XLD 的 x/y/属性 |

`HAllocImageCached` 才是真正意义上的“图像 buffer 池”；DB 只是记录池。
复刻时可以把这两层分开：对象记录用 `shared_ptr`/对象池，像素 buffer
用 `cv::Mat`（自带引用计数）或独立缓存。

### 2.5 图像分配的三层复用

HALCON 的“图像对象池”不是单一池，而是三层叠加：

| 层 | 复用对象 | 机制 | 证据 |
|---|---|---|---|
| 1 | image 记录（216 B 元数据） | DB manager 的 free-list（+104） | `DBStoreImage` / `DBDelImage` |
| 2 | 大块像素 buffer（>1 KB） | `HAllocImageCached` / `HFreeImageCached` 的按大小缓存 | `HAlloc.c:19708/19894` |
| 3 | ≤1 KB 小块（含小图、RL 等） | 通用分配器的 per-thread size-class free-list | `HAlloc.c:19755` |

像素缓存的关键语义：

- `HAllocImageMatrix` / `HNewImage` 通过函数指针 `qword_183CACD08` 分配；
  初始化时它指向 `HAllocImageCached`，image 头 `+40` 保存释放回调
  `qword_183CACD10`（= `HFreeImageCached`）。
- 缓存模式由 `dword_183CACD00` 控制：
  - `0`：关闭缓存，直接 `HXAlloc`；
  - `1`：每线程缓存（`proc+32)+2784+128`）；
  - `2`：全局缓存（`xmmword_183CAC6E0` + 互斥锁）。
- 申请大块时按 **1 KB 向上取整**，在按大小排序的空闲块链表里找第一个
  `size >= 请求` 的块；找不到才新分配。释放时按块头记录的大小插回链表。
- 缓存有容量上限：`image_cache_capacity`（cache `+56`），已用量
  `cache +64`；`HSetImageCacheCapacity` / `HGetImageCacheSize` /
  `HClearImageCache` 负责设置、查询、清空，超过容量会释放缓存块。
- `HFreeImage` 只在 image 头 `+48` 表示“拥有像素”时才调用 `+40` 回调；
  外部传入的像素指针不会被释放。

所以准确说法是：**记录池（DB）+ 像素缓存（image cache）+ 通用分配器
小块池** 三层共同减少 malloc/free；DB 负责“对象记录”，image cache
负责“像素 buffer”，两者不是一回事。

### 2.6 会碎片化吗？与系统 malloc/free 的区别

会，但碎片的形态和系统堆不同。

HALCON image cache 的实际行为（反编译 `HAllocImageCached` /
`HFreeImageCached`）：

1. 请求 >1 KB 时按 **1 KB 向上取整**；
2. 在按大小**升序**的空闲块链表里从头部走，找第一个
   `size >= 请求` 的块（smallest-fit），找到就**整块复用**；
3. **不拆分**剩余部分，也**不与相邻块合并**；
4. 释放时按块头记录的原大小插回升序链表；容量检查不通过时直接还给
   通用分配器（具体淘汰顺序尚未完全闭环）；
5. 缓存上限由 `image_cache_capacity` 控制，`HClearImageCache` 可整体清空。

因此会出现：

- **内部碎片**：每次最多浪费 <1 KB 的取整，以及“找到的块比请求大”的
  差额；
- **缓存外部碎片**：不同尺寸的块会同时留在缓存里，但总量受 capacity
  限制；因为不合并，块与块之间不会形成可合并的大空洞；
- **整块借出导致的浪费**：大块被小请求复用时，剩余空间不会拆给其他
  请求，直到整块释放。

与系统 `malloc/free` 的对比：

| 维度 | HALCON image cache | 系统 malloc/free |
|---|---|---|
| 分配粒度 | 按块大小（1 KB 取整），整块复用 | 字节级，size class + split/coalesce |
| 复用策略 | 升序链表的 smallest-fit | tcache/arena + best/first fit |
| 拆分/合并 | 不拆分、不合并 | 会拆分空闲块、合并相邻块 |
| 碎片 | 内部碎片 + 缓存内多尺寸块；总量有上限 | 外部碎片可增长，堆可扩张 |
| 上限 | `image_cache_capacity`，超限释放/清空 | 受进程/系统内存限制 |
| 线程 | 模式 1 每线程；模式 2 全局锁 | tcache/arena 每线程 |
| 目标 | 固定/重复尺寸图像帧的快速复用 | 通用分配 |

结论：

- **固定尺寸图像流**（视频、连续采图）：缓存几乎不产生碎片，命中率高，
  这是 HALCON 这种设计最舒服的场景；
- **尺寸频繁变化**：缓存会积累多尺寸块并做整块借出，浪费会上升，但
  容量上限让它不会无限增长；必要时 `HClearImageCache` 回收；
- 系统 malloc 更通用、会拆分/合并，但每次分配有锁/元数据开销，且外部
  碎片可能随堆增长。

对我们的视觉库：如果帧尺寸固定，做一个按尺寸分档的 buffer ring/cache
即可；尺寸多变时用 2 的幂 size class + 容量上限 + 空闲清空，通常比
“完全复刻 HALCON 的链表”更简单，也更容易控制碎片。

---

## 3. 图标对象层（HObject）

摘要（完整字段见 `halcon_basic_types.md`）：

| 对象 | 表示 | 关键点 |
|---|---|---|
| 元组 | 72 B，magic `1234567893` | `+16` domain region；`+24` 通道数组；`+32` 通道数 |
| image | 216 B，magic `1234567892` | 64 B 头内联在 `+8`；单通道 dense；特殊类型见 §3.2 |
| region | 80 B，magic `1234567891` | `+8` → RL；标准 288 B 头 + 6 B 游程，XL `0x138` 头 + 12 B 游程 |
| XLD | 96 B，magic `class+1234567890` | `+16` → payload；class 5..9 |

### 3.1 三类图标对象的统一视图

```c
HObject (tuple) {
    domain:  HRegion object       // 任意形状
    channels: [image | xld]*      // region 的通道数为 0
}
```

- **HImage**：N 个 image 通道 + 共享 domain；
- **HRegion**：0 个通道 + 一个 domain region（RL 在 domain 里）；
- **HXLDCont**：不是元组，直接是 class 5 的 XLD 对象。

### 3.2 图像类型码（摘要）

| 名字 | 码 | 字节/像素 | 布局 |
|---|---:|---:|---|
| byte / int1 / direction / cyclic | 1 / 32 / 8 / 16 | 1 | 单平面 |
| int2 / uint2 | 512 / 1024 | 2 | 单平面 |
| int4 / float | 2 / 4 | 4 | 单平面 |
| int8 | 4096 | 8 | 单平面 |
| complex | 128 | 8 | 2×float 交错 |
| vector_field | 2048 | 8 | 2 个分离 float 平面 |

完整证据与探针见 `halcon_basic_types.md` §2.3。

---

## 4. 控制值层（HTuple / HctTuple）

HALCON 的控制参数不是 C++ `std::vector`，而是**统一参数元组**。
内部有两套表示：

1. **HctTuple（执行期，48 B）**：算子调用时通过 `HLIGetInputTuple` /
   `HLIGetOutputTuple` 取得；
2. **DB tuple（持久化，56 B）**：`DBStoreTuple` / `DBFetchTuple` 用于
   算子返回后的存储与跨调用保存。

### 4.1 HctTuple（48 B）

反编译依据：`Hctuple.c` 的 `HctCreate`（RVA `0x8118b0`）、
`HctCreateElem`（`0x811820`）、`HctTupleToPar`（`0x83b060`）、
`CORELI.c` 的 `HLIGetTupleLength` / `HLIGetTupleTypeScanElem`。

| 偏移 | 类型 | 字段 | 证据 |
|---:|---|---|---|
| +0 | 16 B | 单元素内联区：`{value(8B), type(4B), pad}`；多元素时是元素类型模板 | HctCreateElem |
| +8 | int32 | **元素类型码**（见 §4.2）；多元素时与 +0 的 type 重叠 | HLICreateElements |
| +16 | int64 | **元素个数** | HLIGetTupleLength |
| +24 | int64 | 附加字段（单元素优化/偏移；未闭环） | HctTupleToPar |
| +32 | int32 | 容量/单元素标志（单元素=1，空=0） | HctCreateElem |
| +40 | ptr | **元素数组指针**；单元素时指向自身（+0） | HLIGetTupleTypeScanElem |

元素布局：

- **同质 tuple（type = 1/2/4/16）**：元素数组是 **8 B/元素** 的值数组；
- **混合 tuple（type = 8, MIXED_PAR）**：元素数组是 **16 B/元素**：
  `+0 value(8B)，+8 type(4B)，+12 padding`；`HLIGetTupleTypeScanElem`
  读取每个元素的 `+8` 类型，若不同则返回 23（mixed）。

### 4.2 参数类型码（与 `HBase.h` 一致）

`HctTupleToPar` 的 switch 与 HALCON C 头文件完全对应【反编译 + 头文件】：

| 值 | 宏 | 含义 | 元素大小 |
|---:|---|---|---:|
| 0 | `UNDEF_PAR` | 空 | — |
| 1 | `LONG_PAR` / `INT_PAR` | Hlong 整数 | 8 B |
| 2 | `FLOAT_PAR` / `DOUBLE_PAR` | double | 8 B |
| 4 | `STRING_PAR` | char* 字符串 | 8 B |
| 8 | `MIXED_PAR` | 混合元素 `Hcpar` | 16 B |
| 16 | `HANDLE_PAR` | Hhandle | 8 B |
| 64 | `POINTER_PAR` | 任意指针（C API 用） | 8 B |
| 128 | `TUPLE_PAR` | 指向 tuple 的指针 | 8 B |

> 注意：这套码与图像类型码（byte=1, int4=2, float=4, …）**不是同一
> 套编号**，不要混用。

### 4.3 DB tuple（56 B）

| 偏移 | 类型 | 字段 |
|---:|---|---|
| +0 | int32 | magic `1234567894` |
| +8 | ptr | 8 B 元素数组（`DBStoreTuple` 拷贝 `8*count`） |
| +16 | int32 | 元素个数 |
| +20 | uint16 | 创建者/线程 id |
| +24/+32 | ptr | DB 链表 |
| +40 | ptr | manager |
| +48 | uint8 | DB 开关标志 |

> DB tuple 的 8 B 元素如何携带类型尚未完全闭环（`DBStoreTuple` 只
> 拷贝值数组，对象本身没有类型字段）；执行期的 `HctTuple` 才是
> 完整类型化表示。若要复刻，建议直接用自己的 `std::variant` 列表，
> 不要复制这套“两套表示”。

---

## 5. HHandle（长期模型句柄，48 B）

HALCON 的形状模型、NCC 模型、标定、DL 模型、字典等不是 HObject，
而是 **HHandle**。它和图标对象共享 `Hlong` 句柄空间，但记录结构不同。

反编译依据：`Hctuple.c` 的 `HAllocHandleRef`（RVA `0x80dc50`）、
`HFreeHandleRef`（`0x80dea0`）、`HGetHandleTypeAndData`
（`0x80e5e0`）、`HHandleCheckType`（`0x80e560`）。

| 偏移 | 类型 | 字段 |
|---:|---|---|
| +0 | ptr | **类型描述对象**（type descriptor） |
| +8 | ptr | 具体数据（模型/字典/…），由类型析构器释放 |
| +16 | int32 | handle 类型 id |
| +20 | uint8 | 标志：bit1=已挂入链表，bit2=空闲 |
| +24 | ptr | 链表 prev |
| +32 | ptr | 链表 next |
| +40 | ptr | 所属 manager/owner |

类型描述对象（+0 指向）至少包含：

- `+40`：析构/释放回调（`HFreeHandleRef` 里 `v5[5]`）；
- `+48/+56`：链表/锁相关字段（`HAllocHandleRef` 里 `a3+48`、`a3+56`）。

`HHandleCheckType(handle, expectedType)` 只比较 `*(void**)handle`
与期望类型对象，不匹配返回 2404（H_ERR_HANDLE_TYPE）。

典型导出类型对象：

```text
HHandleTypeDLClassifierRef / DLDeviceRef / DLLayerRef / DLModelRef
HHandleTypeDictRef ...
```

> `HHandleToLong` 把 handle 打包成 `HANDLE_PAR` 元素，放进 HTuple
> 返回给 C/C++ 层；`HHandleCopy` 对 +16 做原子加。模型句柄的
> 具体数据布局（如 shape model 头）属于算子层，不在本文范围。

---

## 6. 过程与参数层（Hproc_handle）

每次算子调用都有一个 `Hproc_handle`（反编译里的 `a1`）。它不是
“用户对象”，而是**一次调用的上下文**。从 CORE1 / CORELI 可确认：

| 偏移 | 类型 | 字段 | 证据 |
|---:|---|---|---|
| +24 | uint32 | 进程/线程 id（写入各记录的 pid 字段） | 多处 |
| +32 | ptr | **线程上下文**（参数数组、DB manager、内存池都在这里） | CORE1 |
| +72 | ptr | 线程/全局 proc 结构；+48 是标志位（bit6=DB 开） | CORE1 |
| +80 | ptr | IO/全局变量上下文（LUT、spy） | CORE0 |

线程上下文（`proc+32`）的关键偏移：

| 偏移 | 类型 | 字段 |
|---:|---|---|
| +264 + 8·par | ptr | 输入控制 tuple 指针数组（`HLIGetInputTuple` 写入） |
| +424 + 48·par | 48 B | 输入控制 tuple（`HctTuple`） |
| +1392 + 8·par | ptr | 输出对象数组 |
| +1472 + 8·par | int64 | 输出对象个数 |
| +1552 + 8·par | int64 | 输出对象容量 |
| +1632 | ptr | 输出控制 tuple 指针数组 |
| +2784 | ptr | 内存池/分配器链表 |
| +2816 | ptr | **DB manager**（free-list + 计数） |
| +2904 | uint16 | 图像/DB 相关标志（HPGetImage 检查） |

> 输入对象槽由 `CStoreInpKeyPar` 写入（`CORE0.c:1716`），精确偏移
> 尚未逐字段确认；输出对象槽已由 `HLIGetOutputObject` 确认。

参数读取函数就是围绕这些槽位：

- `HPGetImage(a1, par, &imageHeader)` → `DBFetchImage` + 拷贝 64 B 头；
- `HPGetRL(a1, par)` → `DBFetchRegion` + `HRLCopy`；
- `HPGetXLD(a1, par, ...)` → `DBFetchXLD`；
- `HPPutImage` / `HPPutRL` / `HPPutXLD` → 分配记录 + `DBStore*`。

> 这层是 HALCON 的“胶水”：上层 C++ 类把参数按序号塞进 proc，
> 算子只看到 `proc` 和参数下标，不关心 HImage/HRegion 的具体类型。

---

## 7. 算子注册与分派

HALCON 的算子不是按名字导出的，而是**知识表 + 函数指针表**：

| 结构 | 地址 | 说明 |
|---|---|---|
| 知识表 | `*(base+0x3CAD660)` | 每条目 `0x128` B；`+0x10` 算子名；`+0x18` `CIP*` 名 |
| 条目数 | `*(base+0x3CACCB4)` | 3977 级 |
| 函数指针表 | `*(base+0x3CAD668)` | 步长 16（类型信息 + 函数指针） |
| 名字查条目 | `HFindProcNumber @ 0x29fe800` | 按名字/序号 |
| 统一分派 | `CCallHProc @ 0x6e9140` | 根据条目调函数指针 |

调用链：

```text
HImage::FindShapeModel(...)
  → C++ 封装把参数写入 Hproc
  → CCallHProc(proc, procIndex)
  → 函数指针表[procIndex](proc)
  → CIPxxx.c 的 wrapper → IPxxx.c 的核心实现
```

> 算子层文件名 (`CIP*.c` / `IP*.c`) 与知识表的 `CIP*` 字段对应；
> 反编译树按 `hlib/<分类>/` 组织，分类与 HALCON 手册一致。

---

## 8. 内存、线程与调度

### 8.1 分配器

| 函数 | 用途 |
|---|---|
| `HXAlloc(proc, size, &out)` | 全局分配 |
| `HXAllocMemCheck(...)` | 带 trace 的全局分配（`HTraceMemory`） |
| `HXAllocLocal` / `HXAllocTmp` | 局部/临时分配（按 proc 生命周期） |
| `HXFree` / `HXFreeLocal` / `HXFreeTmp` | 对应释放 |
| `HAllocImageCached` / `HFreeImageCached` | 图像缓存池 |
| `HClearImageCache` | 清缓存 |

所有分配最终返回 HALCON 错误码，`2` = `H_MSG_OK`；2xxx/3xxx/4xxx/
5xxx/6xxx/9xxx 为各类错误（参数、内存、对象、句柄等）。

### 8.2 线程与调度

- `HpThreadMutexLock/Unlock`、`HpThreadSleepMutexLock`、
  `HpThreadSpinCountMutex`：细粒度锁；
- `HSchedEnterExclProc` / `HSchedEnterMutualProc` /
  `HSchedEnterNonExclProc`：按算子的并发属性（独占/互斥/非独占）
  进入调度；
- `qword_183CAC560`：无 proc 时的全局 DB manager；每线程另有
  `proc+32)+2816`；
- `HTSProcHandle`：取当前线程的 proc（thread-local）。

### 8.3 SIMD / 并行

- 大量算子有 SSE2/AVX2 版本（如 `HRLSCircle.sse2.c`、
  `IPGrayMorphShapeSIMD.c`、`IPSBMMetrics` 的 AVX2 内核）；
- 分派靠 CPU 特性检测 + 函数指针表；
- OpenMP 用于行列并行，但会改变求和顺序，HALCON 侧用固定策略。

---

## 9. 设计取舍总结

| 设计 | HALCON 选择 | 优点 | 代价 |
|---|---|---|---|
| 句柄 | 记录指针 + 引用计数 | 复制廉价、共享 | 生命周期/锁复杂 |
| 图标对象 | 元组（domain + 通道） | 任意域、通道共享 | 对象多、两层间接 |
| 图像 | 单通道 dense + 类型码 | 线性索引、SIMD | 无 ROI/stride；特殊类型多 |
| Region | 游程 RL + bbox/矩形缓存 | 形态学/集合运算快、省内存 | 随机访问需索引；标准 int16 上限，XL 12 B/段 |
| 控制值 | HctTuple + DB tuple 两套 | 统一参数传递、跨语言 | 两套表示、类型码易混 |
| 长期模型 | HHandle + 类型描述 | 统一句柄空间、可扩展 | 需要类型校验 |
| 算子 | 知识表 + 函数指针 | 动态注册、按分类组织 | 不可按名字直接调用 |
| 内存 | 全局/局部/临时 + 缓存 | 生命周期清晰、复用 | 分配路径多 |

---

## 10. 对 vision 库的映射建议

| HALCON | vision 库建议 | 说明 |
|---|---|---|
| `HObject` 元组 | `hv::ImageTuple { domain, channels }` | `std::shared_ptr` 共享 |
| `HImage` | `hv::Image { PixelType, cv::Mat plane0/1 }` | `cv::Mat` 只做 pixel plane |
| `HRegion` | `hv::Region { vector<Run>, bbox, flags }` | 12 B packed int32 run（XL） |
| `HXLDCont` | `hv::XldCont { vector<float> x,y; attrib }` | SoA |
| `HTuple` | `std::variant`/`std::vector` 或 `hv::Tuple` | 不必复制两套表示 |
| `HHandle` | `std::shared_ptr<ModelBase>` | 类型用虚函数/typeid 校验 |
| `Hproc_handle` | 函数参数 + `Context&` | 不需要显式 proc 记录 |
| DB/free-list | `std::shared_ptr` + 对象池（可选） | 先正确，后优化 |
| 算子表 | 函数注册表/枚举分派 | 可选 |

核心保留：**domain 与像素分离、游程编码（XL 12 B int32）、单通道
dense + 类型码、引用计数共享**；可以简化：**两套 tuple 表示、DB 记录、
Hproc 参数槽**。

---

## 11. 证据与未闭环

已闭环：

- DB 记录大小/magic/free-list/计数（DBNew.c）；
- 图标对象字段（探针 `_work/obj_probe/probe_output.txt`）；
- HctTuple 48 B 与参数类型码（Hctuple.c + HBase.h）；
- HHandle 48 B 与类型校验（Hctuple.c）；
- proc 参数槽（CORE1/CORELI）；
- 算子表/分派（skill 的运行时表结论）。

未闭环：

1. HctTuple `+24` 的确切含义（单元素优化/偏移/临时标志）；
2. DB tuple 8 B 元素的类型编码（对象本身无类型字段）；
3. HHandle 类型描述对象的完整字段（只确认 +40 析构、+48/+56 链表）；
4. Hproc `+80` 之后字段、调度器内部结构；
5. 各算子类（shape model / NCC / calibration）的 handle 数据布局，
   需要按算子单独反编译。

---

## 12. 一句话总结

**HALCON 用“句柄即记录指针”统一了图标对象、控制值和模型句柄；
用元组把 domain 与通道绑在一起；用游程编码把 region 压到最小
（标准版 6 B/段，XL 12 B/段换 2^30 坐标）；
再用 Hproc + 知识表把所有算子做成同一种调用形态。**
复刻时保留前三点，后两点可以用现代 C++ 的 `shared_ptr`、`variant`
和函数注册表替代。
