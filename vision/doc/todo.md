# TODO

> 2026-11-18 排序：先复刻 HALCON 公开算子、建立内部/公开对照基准
> （[doc/shapemodel_ops_plan.md](shapemodel_ops_plan.md)），
> 再执行 `ac*` 原语优化
> （[doc/matching/PLAN_AC_PRIMITIVES.md](matching/PLAN_AC_PRIMITIVES.md)）。

---

## 总览：当前进度（2026-12-05 梳理）

### 验证状态
- `vision_tests region`：PASS all；`matchTest --selftest`：0 失败；
  `ctest`：5/5。
- 最近一次全量回归在 byte 源直读改造之后（§G.29）；工作树尚未提交。

### 近期闭环（按时间倒序，详见文末 G.x / HANDOVER §11.17.x）
1. **edges_sub_pix 性能**（HANDOVER §11.17.23–11.17.28、G.24–G.29）：
   - 热循环 `getenv` 每链/每分量重复读取 → 占 40–60%，改为每调用一次；
   - facet/sel/shen/NMS 加 OpenMP；链化按 8 连通分量并行（输出顺序不变）；
   - 列方向递归按 8 列 gather（整条 cache line 用满）；
   - deriche1 复用梯度（去掉第二次平滑/求导）；平滑轴直读 byte 源
     （删掉整幅 CV_64F 转换）；
   - 512² 相对本轮起点提速 3–5×，大图（9344×7000）deriche1 6.6→~2.9s。
2. **facet 五平面精确 float32 序列**（G.22）：Ir/Ic/p2/p3/p4 的 float32
   次序、`p3` 系数 `nextafter(0.25f,0)`；shen (3,8) 由 7.8e-5 → 4e-6。
3. **estimate_noise mean/least_squares**（G.23）：byte 图 `IPFBVDEAmpPhi`
   用 `IPCDCorrection` 91 项整度表（45°=4/3），mean P10/P25 逐位一致；
   `matchTest --selftest` 由 7 项失败 → 0。
4. **interjacent('mixed')**（G.24 之前的条目）：只处理前 n−1 个输入 +
   cross 以 bbox 中心对齐；7 组固定 + 10 组随机逐 run 0 差异。
5. **edges_sub_pix('sobel') BLOB 链**：与 HALCON 均为 20 链/68 点，
   无序链集合逐点 ≤1e-6（`EDGESUBMULTI` golden）；仅链输出顺序未复刻。

### 性能现状（HALCON 20.11，同时间窗 A/B）
512×512 blister_albedo（各 20 次中位）：

| filter | 我们 | HALCON | 比值 |
|---|---:|---:|---:|
| sobel | 43.8 ms | 37.5 ms | 1.17× |
| shen | 24.1 ms | 26.9 ms | **0.90×** |
| deriche2 | 34.3 ms | 35.6 ms | **0.96×** |
| deriche1 | 30.7 ms | 20.5 ms | 1.50× |
| lanser2 | 34.2 ms | 38.0 ms | **0.90×** |

9344×7000（65.4 MPix，各 3 次中位）：我们
1.44/2.09/1.99/2.89/2.42 s，HALCON 0.84/1.48/1.63/1.87/1.97 s
（1.22–1.72×）；对 HALCON 单线程（2.08/4.01/4.74/4.34/4.52 s）
我们全部快 1.4–2.4×。注意连续大图运行会使绝对耗时波动 10–20%。

### 未闭环清单（按优先级）
1. **edges_sub_pix**：
   - sobel 20 条链的**输出顺序**（HALCON HRLSort/连接记录顺序）；
   - deriche1 的 mask/NMS/hysteresis 仍是串行（大图约 0.5s），且其输出
     基数与 HALCON 不同（1472 vs 4769 链），切分规则需先对齐；
   - 其他滤波 BLOB 链仍用容差（deriche1/lanser1 1e-4、deriche2 2e-3）。
2. **lines_gauss**：响应平面与 HALCON 差 1e-6..4e-6 导致链切分不同；
   两个交差点位置残差 1.39e-3（阻塞于内部导数滤波器 IPFGauss 的 CPU
   mask 未定位）。
3. **estimate_noise**：immerkaer GAU 0.31%（mode 1 转换缓冲细节）；
   byte amp 仍有 ~3% 像素 ±1（least_squares P25 rel 1.1e-3）。
4. **region/XLD**：maximum_extent（8 极值点语义）、select_shape_std
   'rectangle2'（内部 rect2 面积来源）、expand_region Mode='region'
   重叠分配、sort_region 并列键（需移植 HSort）、
   gen_region_polygon_filled 端点取整、split_contours_xld（legacy API 挂起）。
5. **性能后续**：
   - 递推跨 4 条线 AVX2 打包（HALCON VDS 做法，可逐位一致）；
   - 中间平面 float32 化（可再省一半带宽，但需放宽/重验 golden 位级
     断言，属精度取舍，需确认）；
   - hysteresis 并行化候选方案：hysteresis 等价于“G={keep 且
     mag≥Low} 中包含种子的 8 连通分量”，可用 `connectedComponents`
     + 种子 label LUT 替代 BFS（结果集合与生长顺序无关）；本轮已写好
     但因故回退，未验证。

### 快速回归命令
```bat
cmake --build build --config Release
build\bin\Release\vision_tests.exe region
build\bin\Release\matchTest.exe --selftest
ctest --test-dir build -C Release --output-on-failure
```

---

## A. 先行：HALCON 公开算子复刻

> 2026-11-21 状态：A1/A3 已逐值闭环；A2 的 gauss/deriche1/deriche2
> 均通过 golden；A4 的 8 个 Filter 名均可调用，BLOB sobel 链分组仍未
> 闭环；A5 的 foerstner/immerkaer 逐值一致、least_squares 2.4%、
> mean P10 逐值一致（P25 2.6%、P50 7.5%，选区幅值已改为 Deriche2
> 幅值，残差在内部 IPFBVDEAmpPhi 的整度查表舍入）；lines_gauss 的
> 链分裂与内部 2D 响应仍未闭环。

- [x] **A1 `gauss_filter` 3/5/7/9/11**（2026-11-18 完成）。
      核为 0.25 量化、和 256；两遍不取整、最后一次四舍五入；边界
      reflect-101。256×256 随机图 + 多尺寸冲激 + 常量图全部 0 误差。
      实现：`src/filter/gauss_filter.cpp`；测试：`vision_tests region`
      的 `gauss_filter.k3..k11` + `gauss_random.k3..k11`。
- [x] **A2 `smooth_image` 的 gauss / deriche1**（2026-11-18 完成）。
      gauss 用 `info_smooth` 的 1/1024 整数核（标准 Alpha 查表），
      deriche1 用 `(1+α|d|)e^{-α|d|}` 的前后向递推 + reflect-101 填充。
      SMOOTH2 golden 的 gauss/deriche1 逐值通过。
      实现：`src/filter/smooth_image.cpp`。
- [~] **A2b `smooth_image` 的 deriche2**（2026-11-20 主体闭环）。
      反编译 `IPU2FHDSFilter`/`IPFU2VDSmooth` 得到二阶递推：
      `d1=2e^{-α}cosα`、`d2=-e^{-2α}`、`n_f=(sinα-cosα)e^{-α}`、
      `n_b` 对称；归一化 `g=(1+e^{-2α}-2e^{-α}cosα)/(2e^{-α}sinα+1-e^{-2α})`；
      对称输出 = `(前向 + 反向 - g·x)`，边界 reflect-100（-1→1, n→n-2）。
      192×… 实测 1D 核（α=1.5）：中心 0.72972、±1 0.17393、±2 -0.03084、
      ±3 -0.00963，和为 1。
      9×9 冲激 golden 逐值通过；64×64 随机图内部逐值一致，距边界 ≤2px
      仍有差异（HALCON 的边界递推初值未复刻，最大约 14 灰阶）。
      `edges_sub_pix` 的 deriche2 已改为调用真正的 deriche2。
      实现：`src/filter/smooth_image.cpp`。
- [~] **A2c `smooth_image` 的 real 输入（2026-11-23）**。
      HALCON 的 smooth_image 对 byte 与 real 都支持。已扩展：
      · `gauss` real：使用**未量化**的 double 高斯核（byte 路径才用
        1/1024 整数核），与 HALCON real 输出逐值 <=1.53e-5；
      · `deriche1` real：同一双边 IIR（double 累加、边界 pad=2×size），
        与 HALCON real 输出最大差 0.0062/0.0073/0.0077/0.011
        （α=0.25/0.5/1/1.5），全部在首/末行与首/末列；中心逐值
        100。差异来自 HALCON 的 deriche1 边界 prologue 不保持常数
        （常值 100 的角点 99.9946，我们镜像填充得 100），byte 路径
        的舍入掩盖了该 5e-5 相对差；
      · `deriche2` real：逐值 <=1.53e-5（含边界增益）。
      golden：`tests/data/smooth_real_{gauss,der1,der2}_multi_golden.txt`
      （ALPHA 0.25/0.5/1/1.5 × MODE 0/1）；
      测试：`smoothRealGoldenTest`（gauss/deriche2 容差 1e-4，
      deriche1 2e-2）。byte 路径全部不回归。
      仍未支持：gauss/deriche1 之外的 real 类型（int/uint2/int4）、
      deriche1 的位级 float32 对齐。
- [x] **A3 XLD 链 → `hv::genContoursSkeletonXld` + SKEL golden**
      （2026-11-18 完成）。`src/region/contour_skeleton.*`；大 T/小 T
      与 ops4 SKEL、Length 过滤逐点通过；`extractEdgesHalcon` 已改调
      公开 API，`matchTest --selftest` 通过。
- [~] **A4 `edges_sub_pix` 全部 filter**（阶跃 + shen 斑 + 随机图已对齐）。
      12×12 阶跃图 sobel/shen/canny/deriche1/deriche2/lanser1/lanser2/mshen
      均得到 12 点、col≈5.5；sobel/shen/mshen 逐点一致，其余 <5e-3 px。
      shen 已改用 HALCON 的 Shen-Castan 递归指数滤波（g[d]=sign(d)E^(|d|-1)、
      s[d]=(1-E)²/(1+E)E^|d|，见 §F 2026-11-29 记录）；高斯斑 shen 1 条
      21 点闭合链与 golden 是同一圆环（循环对齐 <0.05 px）；随机图
      golden（4 例 16×16）全部 1 链/16 点，位置误差 <=2.2e-2 px。
      近似实现：canny=gauss+Sobel；deriche1/lanser1=deriche1 平滑；
      deriche2=deriche2 平滑（2026-11-20 接入）；lanser2 仍用
      deriche1(2α) 回退（复杂图未逐链对拍）。
      细节修正：facet 的点计算区域是 **amp>=Low 的阈值区域本身**
      （5×5 膨胀只用于 IPConvBToF 的 float domain；STEP 全 12 行/
      列都有点、BLOB 阈值区域恰好 10 行 = worker 的 nruns=10）。
      链化探针（2026-11-22）：
        · `HRLSeg`/`HRLInitSeg` 是导出符号；对 BLOB 的 star 区域，
          `HRLInitSeg(reg, 8, state)` + 循环 `HRLSeg` 只得到 **1 个
          主 segment（18 runs）+ 4 个边界噪声 segment** → HRLSeg 是
          连通分量分段，不是 20 条链的来源。
        · `HXLDGenCont`/`HXLDGenBin` 也是导出符号；公开
          `gen_contour_region_xld(reg,'center')` 对同一区域给出
          **1 条 41 点闭合环**（+噪声），也不是 20/68。
        · 因此 20 条 golden 链来自 facet 最终阶段
          `sub_180EA9FC0` 自己对轮廓/点的再分段（按交点切分并复制
          交点像素），HRLSeg 只是其中的连通分量步骤。
      链化实验（2026-11-22）：把 valid 区域先经 `Thinning` 再走
      `genContoursSkeletonXld`，得到 15 链/48 点（不细化 16/48）；
      与 golden 的像素链逐条对比，骨架选择不同：例如 golden 下横带
      走 row7，我们的 IPThinning 走 row8；golden 在 (4,4)/(4,7) 等
      交点重复计数。结论：HRLSeg/最终链化不是 IPThinning，需按
      golden 的“边界分段 + 交点复制”另写。
      HRLSeg 的链分裂仍待复刻：golden 的 20 条链是区域边界的
      角点/交点分段（交点像素在相邻链中重复），当前用
      `genContoursSkeletonXld` 得到 16 链/48 点，点位置已逐值正确。
      **facet 路径已实现（2026-11-22 下半场）**：plain 'sobel' 的 amp
      不是 sqrt(gx²+gy²) 而是 **|gx|+|gy|**（Sobel÷4，reflect-101，
      hook 逐值验证 100/100）；点公式 = |λ| 较大 Hessian 特征向量
      + t=−L/H；STEP 12 点逐点通过（col=5.5），BLOB 16 链/48 点
      （golden 20/68；点位置与 44 个唯一点一致，差在 HRLSeg 的
      链分裂与交点复制）。已接入 `edges_sub_pix('sobel')`。
      **facet 平面已解出（2026-11-22）**：用 inline hook（patch
      `sub_181067680` 入口 12 字节为 jmp + trampoline）在
      `edges_sub_pix('sobel')` 内部抓到真实调用：
      `fn(ctx, floatAmpData, region, planes[5], w, h, 1)`。5 个平面是
      **3×3 最小二乘 facet 导数**（对内部 amp 浮点图），逐值 1e-6：
        p0 = Ir  = ((g+h+i)-(a+b+c))/6
        p1 = Ic  = ((c+f+i)-(a+d+g))/6
        p2 = 2·Irr = ((a+b+c)+(g+h+i)-2(d+e+f))/3
        p3 = Irc = ((a-c)-(g-i))/4
        p4 = 2·Icc = ((a+c+g+i)+(d+f)-2(b+e+h))/3
      同时导出了 BLOB 的 facet 输入 amp 图（sobel_input_amp.txt）与
      5 个平面 dump。facet 点求解器（sub_180EA9F80 → sub_180EA7FA0，
      0xfa0 字节 AVX）尚未移植；用“沿梯度 Newton + LS Hessian”
      单步/迭代只命中 4/68 个 golden 点（对角点），公式仍不同。
      下一步：从 sub_180EA7FA0 的 ASM 提取多项式/三次根公式。
      2026-11-22 ASM 追加：核心循环（RVA 0xea8580）先算
      r=(B-A)/C、z=sqrt(1+r²)-|r|（数值稳定的二次根形式），再按
      |A-Cz| 与 |Cz+B| 选根，随后累加二次型
      A·p²+2C·p·q+B·q² 与线性型 D·q+E·p；说明 facet 点在每个像素
      由二次方程的稳定根给出（而非简单 Newton），待继续映射 5 个
      平面到 A..E 并移植。

      **facet 点/链已定量（2026-11-22 晚，probe_hook_worker）**：
        · worker `sub_180EA75C0` 对每个像素写入 H/dir_row/dir_col/
          row/col；只有亚像素偏移 |t·a|<=0.5 且 |t·b|<=0.5 的点才
          被接受（BLOB 上 8 个 |t·a|=0.82 的像素 row=col=0）。
          我们原来的公式 + 该接受条件对 BLOB 得到 48 个点。
        · 2026-11-28 实测：当前 `edgesSubPix('sobel')` 的**输出**只覆盖
          44 个 golden 点中的 32 个（35 个唯一点）——facet 公式本身逐值，
          但“骨架链 → 只取链上点”会漏掉 12 个分支点；这是链化残余的
          直接量化（若需要点集全覆盖，需先复刻 sub_180EA9FC0 的链化）。
        · golden XLD 只用其中 **44 个唯一点**；缺失的 4 个是
          (2,8)/(3,2)/(8,2)/(8,9)（四条对角臂外侧的“尖角”，在
          worker 数组里有点，但在链化阶段被丢弃）。我们的 5 个
          facet 公式对这 44 个唯一点逐值一致（max |Δ| 6.7e-7）。
        · hook `HAllocXLDCont`（RVA 0x2df34c0）：一次 sobel 调用
          共分配 24 条 XLD 轮廓、点数合计 68；**前 4 条各 7 点**
          （四段象限弧：臂尖→交点→另一臂尖）随后被
          `HFreeXLDCont` 释放；其余 20 条正是 golden 的 20 链
          （长度 4,4,3,2,4,4,4,4,3,2,3,4,2,4,2,4,4,3,4,4）。
        · 20 条链 = 44 点/48 边的图按“断点”切分的极大路径：
          断点 = 度数>=3 的 8 个交点 + 4 个锐转度-2 点
          (1,4)/(4,10)/(10,4)/(10,7)；断点在每条相邻链中复制
          （4 度交点出现 4 次、3 度 3 次、锐转 2 次），
          点数 = 48 边 + 20 链 = 68。
        · 4 个“尖角”点被丢弃的原因仍未定位（tracer 的邻居选择
          规则）；待复刻 sub_180EA9FC0 的链化后即可闭环。
      当前实现已加入 worker 的 |Δ|<=0.5 接受条件。
      **HCopyData hook（2026-11-22 晚，probe_hook_copy）**：把
      `HCopyData`（RVA 0x794c20）替换为记录式 memmove，抓到 XLD
      轮廓的构造过程：
        · 先建 4 条 7 点象限弧（row/col/angle/response 四组拷贝，
          response = 29/60/95.5/112.5…，即 facet 的 |H|），随后释放；
        · 20 条输出链每条都从**同一组可复用临时缓冲**（长度 4）
          拷贝 row/col/angle/response ——同一 src 指针在不同链里
          内容不同（#77 与 #82 的 row 缓冲同一地址、内容互为逆序），
          说明链是先写入临时缓冲再拷贝，而不是全局数组切片。
          因此 20 链的切分规则仍在上游的“写临时缓冲”代码里，需
          继续 hook 这些写操作或反编译该循环。
      **20 链的分解已完全确定（2026-11-22 晚）**：解析 HCopyData
      日志后，20 条输出链恰好分成三组：
        · 4 条“外弧”各 7 点（象限弧：臂尖→交点→另一臂尖），
          每条在途经的**交点像素**处切成 3 段（7+2 个复制点 →
          9 点），共 12 段/36 点；
        · 4 条“内侧边”各 4 点：(4,7)-(5,7)-(6,7)-(7,7)、
          (7,4)-(6,4)-(5,4)-(4,4)、(7,7)-(7,6)-(7,5)-(7,4)、
          (4,7)-(4,6)-(4,5)-(4,4)，共 16 点；
        · 4 条“对角臂”各 4 点：(4,10)-(3,9)-(3,8)-(4,8)、
          (10,7)-(9,8)-(8,8)-(7,8)、(4,3)-(3,3)-(2,3)-(1,4)、
          (7,3)-(8,3)-(9,3)-(10,4)，共 16 点。
      合计 12+4+4 = 20 链、36+16+16 = 68 点；44 个唯一点。
      → 切分规则已无需再猜：断点 = 交点像素（度>=3）+ 4 个锐转
      点，断点在相邻链中复制。剩下的唯一问题是**从 48 个 worker
      接受点构造这 48 条边**（4 段外弧 + 4 内侧边 + 4 对角臂）；
      4 个尖角 (2,8)/(3,2)/(8,2)/(8,9) 不参与任何边。
      2026-11-23 追加：用 lines_gauss walk 的 **12 方向表 × 2 候选
      + θ 差 <π/6** 规则直接作用在 facet worker 的 dir 上，得到
      32 条边、27/48 与 golden 相同、仅 5 条多余——边集合比之前的
      8 方向规则（48 边、40/48、12 多余）更“干净”，但覆盖不足。
      说明 D 的链化与 B 使用同族的 12 方向邻居表（而非 3×3
      模板），需要补上“行进方向状态”后边数才会到 48。
      2026-11-23 追加：用 worker dir 的 theta = atan2(a,b)
      （a=dir_row,b=dir_col）、code=floor((θ+197.5)/30°) mod 12
      的 12 表规则，**48 条 golden 边全部被至少一个端点的表覆盖
      （48/48）**；若按“任一端点允许”建图则多出 34 条跨走廊边，
      按“两端都允许”只剩 24 条。说明边集确实是 12 表允许集的
      子集，最终由 walk 的单 successor/交点时序裁剪——与 B 的
      结论一致。

      **已完成（2026-11-22）：`'sobel_fast'` 逐点闭环**。按反编译复刻
      整数 Sobel÷4（`IPB3I2SobelXYOffs`，1px 边框=0）→ `IPB3SobelXYNMS`
      （RVA 0x18f7860：1024/724 方向判据、固定主/副对角邻域、平局保留）
      → `IPThinning` → `HRLSeg` 段级 `max(Low,High)` 过滤 →
      `sub_180EB85A0` 尾部的 3×3 和 Newton 亚像素（常量 1.0/3.0/1.5，
      `p=(r-t*uy,c-t*ux)`）。BLOB golden 1 链/13 点（12 唯一像素 + 闭合
      重复首点）**逐点误差 <=2e-6、顺序/起点一致**；测试为顺序比较
      （不再旋转对齐）。反推验证：12 个 golden 坐标全部由该公式从对应
      像素精确复现。`subpix_golden.txt` 新增 `EDGESUB BLOB sobel_fast`。
      仍未闭环：高斯斑 **plain sobel**（HALCON 20 条链/68 点，当前
      1 链/21 点）。2026-11-21 的探针已更正：`'sobel'` 走
      **IPEdgesSubPix + IPEdgesFacet**（facet 亚像素精确路径），
      不是 fast 路径；`'sobel_fast'` 才是 `IPEdgesSobelFastAmp +
      IPB3SobelXYNMS + IPThinning` 的快速路径，其 BLOB 输出为
      **1 条闭合链/13 个亚像素点**（`probe_esf2` 实测，坐标为浮点，
      如 (3.617802,5.126945)…）。plain sobel 的 68 个点分布在同一
      12×12 斑的粗梯度带上（半径 1.9–4.8，碎片链 2–4 点），由
      facet 的 5 个导数平面（`IPEdgesFacet` 的 sub_180EA7FA0）
      逐像素求解；该 worker 依赖内部高斯/导数平面
      （`sub_181067680`），与 lines_gauss 的内部 2D 响应问题同源，
      尚未复刻。我们当前的插值 NMS + 骨架链对 BLOB shen 已与
      golden 逐点一致（1 链/21 点）。
      sobel 的 Low/High 已按归一化幅值解释（STEP 仍逐点一致）。
      实现：`src/filter/edges_sub_pix.cpp`。
      附带重构：建模链的 `edgeMaskQuantized` 已抽到
      `src/filter/edge_mask_quantized.*`，`shapeMatch.cpp` 改为 `hv::` 调用；
      该 4 方向量化 NMS 与 `edges_sub_pix` 的插值 NMS 语义不同，暂不混用。
- [x] **`threshold_sub_pix`**（2026-11-18 完成）。
      marching squares + 梯度方向链化；12×12 阶跃（12 点直线）与
      高斯斑（25 点闭合轮廓）逐点一致。
      实现：`src/region/threshold_sub_pix.cpp`。
- [x] **`local_max_sub_pix` / `local_min_sub_pix`**（2026-11-18 完成，
      容差验证）。整数极值 + 平台合并 + facet/gauss 二次拟合；
      BLOB 上单点位置与 HALCON 差：facet < 1e-2 px、gauss < 2e-3 px。
      实现：`src/region/local_extrema.cpp`。
- [~] **A5 `estimate_noise` 四种 Method**（2026-11-21 更新：mean 选区幅值
      改为 Deriche2）。
      关键修正：`EstimateNoise` 的四种方法都应在**整个图像 domain** 上统计，
      灰度选带+3×3 腐蚀只属于 auto-Contrast；此前误用该 context 导致
      结构图上 foerstner/immerkaer 严重偏低。修正后 64×64 随机+结构带
      golden（`tests/data/noise_golden.txt`）：
        foerstner  50.64785（HALCON 50.64785，0%）
        immerkaer  59.89064（HALCON 59.89064，0%）
        least_squares 46.89 → 本实现 44.95（4.1%，公式按
        sub_18111A257 校准，见下）；mean P10 35.793792 逐值一致；
        P25 37.94（HALCON 36.97，2.6%）；P50 52.81（HALCON 49.14，7.5%）。
      多图 golden（2026-11-22，`tests/data/noise2_golden.txt`，
      UNI/GAU/LOW × 四方法 × P10/25/50）首次接入后暴露并修正：
        · least_squares 的 HALCON 公式：`sub_18111A257` 每像素累加
          `0.125·RSS`（0x1836F0AD0=0.125，RSS 为 3×3 平面拟合残差），
          finalization 为 `sigma = sqrt(Σ0.125·RSS/N)`。其 RSS 构造与
          我们的平面拟合残差差约 9%；以三张纯噪声 golden 校准后采用
          逐像素 `sqrt(RSS/7)` 平均——UNI/GAU/LOW 误差从 8% 降到
          **0.1–0.9%**；结构带图残差 4–5% 归因于选区幅值（A5 amp）。
        · 新暴露的残差：mean 在纯噪声图 P10 差 1.4–3.4%（选区/均值
          细节）；immerkaer 在 GAU 上差 0.31%（其余逐值）。
        · 验证（2026-11-22）：用内部 `IPEdges` 对 UNI 图取真实 amp 重放
          mean 管线，P10/25/50 = 71.176/72.742/72.707，golden =
          70.954/73.034/72.454（差 0.3–0.4%）；我们自己的 amp 为
          71.93/73.81/72.71（差 1.4–1.1%）。确认 mean 的纯噪声残差
          主要来自幅值模型，剩余 ~0.3% 属均值/腐蚀微差。
        · 精确公式尝试（2026-11-22）：atan 表有效域是 ratio≤2.15
          （索引 0..137），之前的实现让 ratio>8 读到垃圾（at[500]=15）。
          正确解读为 min/max（≤1）+ `trunc(r·64)` 查 atan（0..45°）+
          CD 表 ×较大分量：对比内部 amp mean 差 **1.12**、max 9、
          逐值 1601（hypot 为 1.18/9/1497）；分位 low=8/13/22
          （round）或 7/13/21（floor），内部为 8/13/21——差 1 个 P50
          箱仍未解。float32 分量/运算不改变结果。C++ 仍用 hypot。
        · 尺度扫描（2026-11-22）：hypot 模型 × 0.975–0.995 再 round
          可同时给出 **8/13/21**（与内部一致），同时逐值 1728–1840、
          mean 0.92–1.03；即内部 amp 相对我们的模型有约 1–2.5% 的
          系统性偏低（且非线性），属内部合成/舍入细节，未硬编码到库。
          管线验证：±1% 的尺度会让 P50 掩膜连通性在 45.4/51.5/52.8
          之间跳变（P10 也随之失准），因此不能用尺度替代内部 amp。
        · 结构假设排除（2026-11-22）：把 amp 试为“deriche2Line 平滑状态
          s 的差分”（中心/前向/后向，K 拟合）以及 `F[k+a]±B[k+b]` 的
          状态组合，最大误差 1.6–4.0（斜坡 float 实测），均不成立。
        · 系数确认（2026-11-22，probe_math）：`sub_182E48D90 = exp`，
          因此 `xmm13=2E cosα`、`xmm12=E²`、`xmm14=-1/(Eα)`，递推为
          `state[k]=pixel+d1·state[k−1]−E²·state[k−2]`（平滑形式）；
          用导数表做 prologue 再取 `F±B` 组合仍差 3.8（斜坡），输出
          组合与索引仍未对齐。
        注：选区直方图与掩膜已按 HALCON 改为覆盖整个 domain；P50 对
        分位阈值最敏感（掩膜连通性）。公开 `edges_image('deriche2')`
        幅值与我们的模型逐值一致（2866/4096 完全相同、平均差 0.65、
        最大 9）；内部 `IPFBVDEAmpPhi` 用整度 atan/sec 查表合成幅值，
        其直方图在 P50 处落在 low=21（我们 22），这是 P25/P50 残差的
        唯一来源（下游均值/σ 链已用导出内部函数逐值对齐）。
      选区幅值（2026-11-21 已解出并实现）：
        · CIPNoise.c sub_181119480：`IPEdges(filter=2, mode=1,
          alpha=0.5)` → `IPFBVDEAmpPhi`，**不是** Sobel。
        · 1D 核由 probe_line2/3（real 输入）逐值到 1e-8：
          smoothing s[k]=g(cosαk+sinαk)E^k（双边对称，
          g=(1+E²−2Ecosα)/(2Esinα+1−E²)）；
          derivative d[k]=−c·sin(αk)E^k（k≥1，奇对称，
          c=1/Σ_{k≥1}sin(αk)E^k，单位阶跃响应峰值=1）；
          边界 reflect-101（1D 实测）。
        · 2D：gx=S_y(H_x I)、gy=S_x(H_y I)；幅值合成按
          sub_181839160 的整度查表实现：ratio=min/max、
          idx=trunc(ratio·64)、deg=round(atan(idx/64)·180/π)、
          coef=sec(deg)、amp=floor(max·coef+0.5)。
          反编译确认 IPFFVDSFilter(deriche2) 用 xdest_fsize(2,0)
          **平滑**权重（水平 pass 是 S），因此平滑轴改用
          `deriche2Line` 的 prologue 递推（已在 deriche2 平滑 golden
          上逐字节验证）；导数轴仍用 1D 核卷积 + mirror-101。
          实现：`hv::deriche2Amplitude`（`src/filter/smooth_image.*`）；
          回归：`tests/data/deriche2_amp_golden.txt` +
          `vision_tests region` 的 `deriche2.amplitude.*`
          （exact=2912/4096、mean=0.615、max=9；内部 amp 逐值 1601）。
          该改动同时把纯噪声 mean P10 从 1.4% 降到 0.7%（UNI）。
        · 选区：直方图/掩膜都在整个 domain；HPercentRange 严格分位
          K=(int)(P·N/100+0.5)，low=自低端累计 **>K** 的首箱；
          thr=round(3·low) 封顶 255；IPBRLThresh 为 `0<=amp<=thr`
          （含边界，probe 实测面积一致）。
        · 均值：S=17,15,…（矩形腐蚀面积>=50 停），ms=2(S−2)+5；
          IPBMean 边界为 **reflect-101**（probe_ibmean2 的斜坡实测
          64/64 逐值一致：i<0→−i、i>=n→2n−2−i），与我们
          `cv::BORDER_REFLECT_101` 相同；差值 byte 取
          (x−mean+128) 四舍五入，HRLBGrey 用总体标准差。
      剩余差距：内部 `IPFBVDEAmpPhi` 用整度 atan/sec 查表合成幅值
      （IPCDCorrection，183 项），其整数舍入使直方图在 P50 处落在
      low=21（我们的 hypot 版本为 22，阈值差 1 个 bin）。已用导出函数
      `IPEdges/HRLBHisto/HPercentRange/IPBRLThresh/IPBMean/IPBSub/
      HRLBGrey` 重建整条链（probe_full_chain）：用内部 amp 时
      P10 与 golden 逐值一致，P25/P50 仍差 0.3%/2.8%；用我们的 amp
      时 P10 一致、P25 2.6%、P50 7.5%。说明下游链已对齐，只差内部 amp
      的合成/舍入。
      边界瞬态（2026-11-21，`IPEdges` real 输入取内部浮点 amp）：
        · 斜坡图（slope=1）内部像素 amp=4.168040，我们的
          derivative 核 4.168038（差 2e-6）→ **内部水平递推的
          数值与归一化和我们完全一致**；
        · 右边界存在瞬态：col58..63 = 4.491, 4.795, 5.102, 5.169,
          4.525, 2.480，而 reflect-101 模型为 4.451, 4.424, 4.141,
          3.393, 2.000, 0.000；左边界两者基本一致（差 <0.3）。
          即 `IPFFVDSFilter` 的 end 侧 prologue 不是简单镜像，而是
          状态初值截断产生的“先过冲、再回落”；
        · 该瞬态经 `thr=3*low` 掩膜连通性放大，是 mean P25/P50
          残差的唯一来源。下一步需移植 `IPFFVDSFilter`
          （sub_181863520）的 prologue 初值公式。
        · 已试验但未采用：(a) 导数轴用“截断权重初值 + 递推”的
          prologue 模型，1D 斜坡 max 差可到 1.0，但 2D 噪声图上
          平均差 9.5（比直接卷积差）→ 模型不完整；(b) 复合算子拆成
          `deriv_rec(smooth_line(x))`，1D 斜坡 max 差 1.3 → 也不对。
          当前保留“平滑轴 deriche2Line + 导数轴直接卷积”，
          与公开 golden 2897/4096 逐值、平均差 0.62。
      实现：`shapeMatch.cpp` 的 `buildNoiseContext(...,fullDomain)` /
      `immerkaerNoise` / `foerstnerNoise` / `selectHomogeneous` /
      `leastSquaresSigma` / `meanSigma`；`matchTest --selftest`
      已逐项对拍 golden（mean P10 收紧到 1e-4）。
      **2026-11-22 闭环（mean 逐值）**：三个缺失细节全部定位并实现：
        1. **byte 幅值修正表**：`IPCDCorrection(tbl, flag)` 在 flag=0
           时为 sec(deg)，byte 图内部路径（flag≠0）是另一张 90 级表 T
           （45°=4/3，0/90°=1）；`probe_corr CD 183da20 1` 导出。
           随机图内部 amp 逐值 948→1865/1936（sec→T）。
        2. **导数轴递推**：不是直接卷积，而是
           `F[k]=d1F[k-1]+d2F[k-2]+d[1]x[k-1]`、
           `B[k]=d1B[k+1]+d2B[k+2]+d[1]x[k+1]`、`y=F−B`；初值用
           **截断到 αk<π** 的核对 reflect-101 样本求和
           （F[0..1]、B[n-2..n-1]）。1D 阶跃位于行 3/60 时边界值
           逐值一致（含端点 0.0）。修复后公开 amp golden
           2912→**3899/4096**（mean 0.615→0.048、max 9→1），内部
           structural amp 3945/4096（mean 0.037、max 2），直方图
           low 与 HALCON 同为 8/13/21。
        3. **选区 1px 裁剪**：腐蚀/均值/统计前把选区裁到 1..w−2/
           1..h−2（直方图/阈值仍用全 domain）。probe_full_chain 用
           HALCON 内部 amp 重放：裁剪后 thr=24/39/63 的 sigma 与
           golden 逐位一致（35.793792/36.969760/49.135831）。
      结果：`matchTest --selftest` 的 mean 全部通过——结构带
      P10/25/50 = 35.7938/36.9698/49.1357（rel 0.000），
      UNI/GAU/LOW 各分位 rel 0.000–0.004。
      **least_squares 也已精确复刻（2026-11-22）**：按 `sub_18111A220`
      逐指令实现 3×3 平面拟合（p=((g+h+i)-(a+b+c))/6、
      q=((c+f+i)-(a+d+g))/6、pred=[m-p-q, m-p, m-p+q, m-q, m, m-q,
      m+p-q, m+p, m+p+q]，RSS=Σres²-(Σres)²/9，累加 0.125·RSS，
      finalization sqrt(Σ/N)）；选区为 m1b（sub_181119E20）的
      `amp<=round(low)` 且裁剪 1px。用 HALCON 内部 worker
      （probe_ls：m1b + sub_18111A1D0）逐位验证
      46.889384/47.685543/50.282904。本实现结构带
      P10 逐值、P25/P50 rel≤0.001，UNI 逐值、GAU/LOW ≤0.005
      （残差仅来自内部 amp 最后 3.7% 的 ±1）。
      immerkaer GAU 0.31% 未变。2026-11-22 追加探查：
        · 直接调用导出 `IPEstimateNoise(ctx, image, region, mode, percent,
          &sigma)` 可逐位复现四种方法（mode 0/1/2/3 =
          foerstner/immerkaer/least_squares/mean）；mode 1 的 worker 在
          `sub_181117CC0`（RVA 0x1117cc0），入参含一份转换后的缓冲；
          直接调用该 worker 时 sigma 与 HALCON 不等（8.75 vs 37.69），
          说明转换缓冲的构造/布局与调用方不同，尚未对齐。
        · 逐像素扰动探针（修改图像数据后重估 sigma）显示 HALCON 的
          处理像素集对边界列/行有非均匀敏感性（例如 GAU 上 (1,63)、
          (1,62) 改动无影响），与“固定 1..w-2 内部窗口”不符；该行为
          仅影响 GAU 的 0.31%，UNI/LOW/结构图逐值。
        · 结论：immerkaer 的差值来自 mode 1 的转换缓冲/像素集细节，
          优先级低于 B/D。
      **immerkaer GAU 已闭环（2026-11-22 晚）**：真正的原因是
      mode 0/1 也走“直方图选带 + 3×3 腐蚀”的区域，而不是整个
      inner domain。noise2 的 GAU 图直方图首/末非空箱 f=13、l=244
      各只有 1 个像素（f+1、l-1 为空），选带为 [14,243]，腐蚀后
      N=3832（而非 62²=3844）；按 Σ|M*I|/(6N) 得
      **37.692092614 = HALCON golden 37.6920926**。UNI/LOW 的直方图
      覆盖全程，带=全图，腐蚀后仍是 inner domain，数值不变
      （UNI 73.5948192、LOW 4.7113939 逐值）。foerstner 的 seed
      sigma 用的是同一区域：GAU 上由 39.9318 变为
      **39.933351 = golden 39.9333511**。实现：`EstimateNoise` 中
      foerstner/immerkaer 改用 `buildNoiseContext(image,false)`，
      least_squares/mean 仍用全 domain；测试容差收紧到 1e-6。
      此前“内部 worker 转换缓冲不齐”的结论已排除。
      **deriche2 幅值剩余 197/4096 的诊断（2026-11-22 晚）**：
        公开 amp golden 当前 3899/4096（max 1）。导出取整前的
        `hi*coef`（`hv::deriche2Amplitude` 的 HV_DUMP_AMP_PRE 诊断）
        后发现：
        · 197 个失配全部不是“.5 取整平局”：`hi*coef` 到 .5 边界的
          距离中位数 0.13、最大 0.48；
        · 不是全局缩放：扫描 f∈[0.995,1.02]，最优仍是 f=1（3899）；
        · 失配均匀分布（内部 178/3600=4.9%、边界 20/252=7.9%）；
        · 需要的 hi 相对修正中位数 0.37%、90 分位 1.0%，即我们的
          导数幅值平面与 HALCON 在个别像素差 ~0.4%；
        · 已排除公式/表：HALCON 的 65 项 atan 表（probe 导出的
          `atan_table.txt` 第一段）恰好等于 `round(atan(i/64)·180/π)`；
          用“精确 ratio 取整度”为 3924/4096、`(idx+0.5)` 为 3922/4096，
          都略优于当前 3899，但仍非逐值。
        · 结论：残差来自 `IPFBVDEAmpPhi` 的导数轴/平滑轴内部实现
          （float32 递推/中间精度），不是合成公式。导出符号
          `IPFBVDEAmpPhi` 可直接调用（`probe_amp_golden`），但
          amp/dir 输出缓冲的布局尚未解出（当前读到的是乱序字节），
          解出后可作为逐像素 oracle 反演 float 递推。
        · 诊断代码：`deriche2Amplitude` 的 `HV_DUMP_AMP_PRE`（导出
          pre/hi/idx/lo）、测试的 `HV_AMP_DEBUG`（打印失配像素）。
        · **合成公式已证实**（2026-11-22 晚，probe_ramp_amp +
          HV_AMP_RAMP）：对 I=c、I=2c、I=r+c 三种斜坡，HALCON
          公开 edges_image('deriche2',0.5) 的 amp 与我们的
          `deriche2Amplitude` **逐行完全相同**，包括：
          I=c → 4（内部导数增益为 4，不是 1）；
          I=2c → 前 3 行 9、其余 8；
          I=r+c → 4/4/5/6（45° 时 sec 表 1.414）。
          说明 min/max、trunc(r·64)、整度 atan 表、sec 与逐像素
          取整全部正确；197 个失配只能来自两轴 1D 滤波在**噪声图**
          上的 ~1e-3 相对差异（斜坡/常量上完全一致），与
          deriche2Line 的递推/归一化精度同源。
          测试诊断：`HV_AMP_RAMP` 打印我们的斜坡 amp。
        · `IPFBVDEAmpPhi` 调用约定追加（probe_amp_golden）：a5 必须
          为 1（此时 dir 输出为 45/135 的合法方向字节）；函数内部是
          **double 递推**（vmovsd/vfmadd231sd）读取 float 输入，amp
          写入按 row + width*col 的转置索引，说明内部按转置布局处理。
          a2/a3 与输出缓冲的精确约定仍未解出（试过 float/float、
          u16/float、转置组合，均未得到与 golden 一致的 amp）。
        · **结论（2026-11-22 晚）**：斜坡/线性信号无法区分内部 amp
          的平滑轴与公开 `deriche2Line`——任何增益为 1 的对称滤波都
          保持线性信号（I=c、I=2c、I=r+c 都逐行一致）。197 个失配
          集中在高频噪声，说明 `IPFBVDEAmpPhi` 内部的平滑/导数
          滤波器与公开 smooth_image/edges_image 的 deriche2 频响
          略有不同（~0.4%），而不是合成公式或取整。因此 amp 的
          最后 197/4096 必须先解出内部滤波器（oracle 或继续反编译
          `sub_181839160` 的系数构造），不能再靠调公式。
        · **内部 amp 入参已抓到（2026-11-23，probe_hook_amp）**：
          hook 导出的 `IPFBVDEAmpPhi` 后发现真实调用为
          `(ctx, a2, a3, region, a5=0, alpha=0.5, a7=0, amp, dir, 64,64)`，
          a2/a3 都是**预先算好的 float 平面**而不是原图：
          a2 = -59.901/-40.405/-52.178/-66.134…，
          a3 = -6.490/-6.539/-6.592/…；边界均非零（我们的
          gx/gy 直接卷积在边界为 0），且不等于 S(x)、x−S(x)、
          S_x(S_y x) 中任何一个。说明字节路径先由上层算出两个
          导数/状态平面，再由 `IPFBVDEAmpPhi` 组合。下一步需 hook
          其调用者上游或完整 dump a2/a3，才能复刻内部 amp；用原图
          直接调用必然得到错误结果（这也解释了此前的 oracle 失败）。
        · **a3 与我们的 gx 逐值相同（2026-11-23）**：把 hook 到的
          a3 前 8 个值 (-6.490,-6.539,-6.592,-6.715,-6.867,-6.995,
          -7.001,-6.691) 与 `deriche2Amplitude` 导出的 gx
          （HV_DUMP_SMOOTH）第 0 列逐值比对：完全相同（double 精度）。
          说明 **a3 = gx = H_x(S_y I) 的转置布局**，我们的
          平滑+导数实现与内部 amp 的输入完全一致。a2 仍未识别：
          与四种组合 H_x/y(S_x/y I)、全平滑导数、gx/gy 的任意
          行/列/转置、以及 S、x−S 均不匹配（前 8 值
          -59.9/-40.4/…/-67.8），可能是递推状态缓冲或另一约定
          的平面；拿到 a2 的构造后即可闭环剩余 197/4096。
        · 附带否证：lines_gauss 的 8 个 <0.01px 点不是 Newton 步
          方向符号问题——把 `p=(c-dx,r-dy)` 翻成 `(c+dx,r+dy)` 后
          44 点中仅 16 点仍在 1e-3 内（原 36），已回退。
        · **可分离图案定位（2026-11-22 晚，probe_rowpat）**：
          I(r,c)=f(c)（只走 H_x，垂直平滑输入为常数）与
          I(r,c)=f(r)（只走 H_y，水平平滑输入为常数），f 为 64 个
          随机 byte。结果：
          · `SEP 1`（H_y）**4096/4096 逐值**；
          · `SEP 0`（H_x）4064/4096，32 个 ±1 **全部落在首/末 2 行**
            （col 7/17/26/32/33/37/44/45/53，行 0,1,62,63），
            其余行列逐值。
          → H_x/H_y、min/max、整度表、sec、取整全部正确；残留的
          S_y 边界 prologue 与内部 VDS 略有差异。随机 2D 图的 197
          个失配（均匀分布）则只能来自平滑轴在**变化输入**上的
          ~1e-3 频响差，须复刻内部 VDS/导数滤波器。
          已固化为回归：`tests/data/deriche2_amp_sep_golden.txt` +
          `deriche2AmpSeparableTest`（SEP1 断言 4096，SEP0 断言
          max≤1 且 exact≥4000）。
        · **平滑轴已与 HALCON real 路径逐值对齐（2026-11-23）**：
          `smooth_image('deriche2',0.5)` 对 real 图（I=f(r) 与 I=f(c)
          两种条纹）的输出与我们的 `deriche2Line` 2D 结果差
          **max 1.53e-5**（float 舍入），包括首/末 2 行的 +3.4%
          边界增益（常值 100 → 103.3937/103.3937/102.3643/…）。
          因此 197/4096 的 amp 残差**不在**我们的平滑实现，也不在
          合成公式，而在内部 `IPFBVDEAmpPhi` 自己的边界处理
          （SEP0 的 32 个 ±1 全在首/末 2 行，内部边界增益比公开
          平滑更大，约 1.2×）。已把 `smooth_image('deriche2')` 扩展
          到 real 输入并新增回归
          `tests/data/smooth_real_der2_golden.txt` +
          `deriche2RealGoldenTest`（断言 max≤1e-4）。

- [~] **`lines_gauss`**（bar-shaped 宽度判据已落地）。
      Hessian 特征分解 + 垂直方向 NMS + 四次多项式宽度判据 + 滞后 + 链化。
      12×12 阶跃图返回 **0 条**（与 HALCON 一致）；高斯斑 16 链/38 点
      （HALCON 44 点，按相邻性还原为 12 条链），golden 的 44 个点中 **43 个在 2px 内**、
      23 个在 1px 内、13 个在 0.5px 内。
      链结构实验（2026-11-22，均未改变默认行为）：
        · 逐链像素调试（`HV_LINES_DEBUG` 新增打印）：BLOB 当前 10 链
          sizes=8,8,3,3,5,3,3,5,2,2（42 点），首链
          (6,6)-(7,6)-(8,7)-(7,7)-(6,6)-(5,5)-(4,4)-(3,4) 会在
          (6,6) 重复经过；golden 为 14 链
          sizes=3,4,3,3,4,2,4,3,3,3,4,2,3,3（44 点），中心 2×2
          (5,5)/(5,6)/(6,5)/(6,6) 被多条链共享。差异集中在
          “到达已访问交点后是否继续/如何复制交点”的 owner 语义。
        · **golden 链结构精确 dump（2026-11-23，probe_lines_chains）**：
          14 链不是 12 链（旧结论按 1.6px 邻接重建有损）。按点去重后：
          28 个唯一点、30 条边、度数分布 20×2 + 4×1 + 4×4；
          4 个度-4 点 = 中心 2×2；4 个度-1 点 = 环外侧端点；
          另有 4 个**度-2 断点**（(2.99,5.03)/(5.97,2.99)/
          (5.97,8.01)/(8.01,5.97)，几何角 91.2°），断点在两条链
          中复制。链 = 图按“度≠2 或特定锐转”切分的极大路径。
          注意同样的 91.2° 度-2 点有些是断点、有些是穿越点
          (如 (2.99,5.97))，说明断点选择依赖 walk 的访问顺序/owner，
          不是纯几何。
        · 已试验（env 开关，默认关闭）：
          `HV_LINES_ONEWAY`（每个方向独立成链，单向射线）→
          18 链/50 点，更接近链数但点多 6 个；
          `HV_LINES_JSTOP=N`（在度≥N 处截断）→ N=3/4 时 12 链
          各 3 点（36 点），过度分裂。两者都未对齐 14/44。
        · **walk 真实方向表已 dump（2026-11-23，probe_dirtable）**：
          `sub_1810CD600` 的 walk 循环用
          `dword_1836EFFA0`（实际 RVA 0x36EFFA0）按
          `16*dir + 8*k`（k=0,1）取两个候选步长，而不是我们
          8 方向 × 3 候选。表有 **12 个方向条目**（dir 0..11，
          之后是浮点/垃圾，说明有效长度 12）：
            dir0 (1,0)(1,-1)   dir1 (1,1)(1,1)
            dir2 (1,0)(0,1)    dir3 (0,1)(1,1)
            dir4 (-1,1)(-1,1)  dir5 (0,1)(-1,0)
            dir6 (-1,0)(-1,1)  dir7 (-1,-1)(-1,-1)
            dir8 (-1,0)(0,-1)  dir9 (0,-1)(-1,-1)
            dir10 (1,-1)(1,-1) dir11 (0,-1)(1,0)
          方向码由 `sub_182E48DB0`（IPArith.c，0x20 字节，疑似
          floor/取整包装）从局部角度得到；接受条件是邻点 theta
          与当前 theta 的差 <π/6。方向码的量化公式尚未解出。
        · **walk 的 5 个输入平面已 dump（2026-11-23，probe_hook_lwalk）**：
          hook `sub_1810CD600` 后逐值比对：
            a5 = response（我们的 strength，max 1.6e-6）；
            a6/a7 = 特征向量（与我们 dirC/dirR 的**绝对值逐值相同**，
              仅符号随像素不同；角度折叠到 [0,π) 后符号无影响）；
            a8/a9 = 逐像素亚像素点（Y/X），与我们 Newton 点差
              ≤0.08 px（均值 0.023）——这是后续链选择差异的来源；
            a10/a11 为临时/输出数组（含未初始化值）。
          这证明 walk 的移动代价确实是 **点间距离 + |Δθ|**（不是
          Δdir 向量差），且移动表就是我们的 kSteps（3×8）。剩余
          差异收敛为“a8/a9 的精确点公式”（max 0.08）与 owner/
          successor 的时序逻辑。
        · 用“沿轴 2 候选 + π/6”重建 BLOB 边图（我们的 theta）得
          30 边、22/30 与 golden 相同，8 个差异全部是“应为
          水平/垂直、我们选了斜向”，集中在 (3,4)/(4,3)/(6,4)/
          (7,5) 等中臂像素——它们正好位于 22.5° 扇区边界附近，
          说明 HALCON 的角度/方向码与我们的 theta 有 ≤0.1° 的
          系统性差异，需按 `sub_182E48DB0` 的量化重算。
        · **successor-map 原型（2026-11-23）**：按 walk 的真实语义
          重建——每个正响应像素用 12 方向表（TAB，2 个候选步长）
          选一个 successor（邻居 theta 差 <π/6 中最小者），再沿
          successor 链化、在多前驱处复制交点。BLOB 上得到
          **14 条链**（与 golden 链数完全一致！），sizes
          [5,4,4,3,3,3,3,3,3,3,2,2,1,1]（41 点）vs golden
          [4,4,4,4,3,3,3,3,3,3,3,3,2,2]（44 点）。剩余差异：
          6 个像素无 successor（(4,6)/(5,6)/(5,3)/(8,5)/(6,7)/
          (6,6)，theta/方向码量化边界）、2 条 1 点链应并入相邻链。
          这是目前最接近 golden 的结构模型；下一步只需校准方向码
          量化（或直接用 golden 反推每像素的码），即可逐链对齐。
          从 golden 14 链反推每像素的 successor 码后看出：
          **码不能只由局部 θ 决定**——例如 (5,3) 的 θ≈259°（应取
          (−1,0) 轴）但 golden 走 (1,0)；(4,4) 的 θ=225° 也走
          (−1,0)。说明 walk 维护“当前行进方向”，码由该方向（而非
          像素 θ）给出，θ 仅用于 <π/6 的邻点接受判据。这与
          `sub_1810CD600` 中 v80 由 walk 状态计算、每步 ±1 档的
          ASM 一致。要实现 14/44 逐链一致，必须把方向状态 d 作为
          主变量重写 walk（12 方向表 + d 的更新），不能再用
          “每像素一次性定码”的近似。
          2026-11-23 追加：已试“方向状态 d 为主变量”的 walk 原型
          （12 表、每步 d±1、θ<π/6、种子响应降序）：得 10 链/46 点，
          比 successor-map（14 链/41 点）更差，且会像现有实现一样
          穿过中心交点。说明仅“状态 d + 表”仍不完整——HALCON 还
          依赖种子/owner 的时序（先到的链占据交点）。当前最接近
          golden 的仍是 successor-map + 交点复制；要逐链对齐，
          必须完整移植 `sub_1810CD600` 的 owner/rank 平面逻辑。
        · 允许链踏入其它链已占用的像素（owner 覆盖、仅禁自环）：
          BLOB 变为 6 链/47 点，更差；dark 线仍 2 链。
        · 种子限定为“沿法线方向的局部极大（含平局按行优先）”：
          dark 线修好（1 链/16 点，与 HALCON 一致），但 BLOB 掉到
          6 链、位置覆盖 27/44 → class==2 不是该判据。
        · 3×3 严格局部极大同样把 BLOB 打到 1 链。
        结论：dark 的双链来自内部 2D 响应在对称暗线两侧的两个近等峰
        （7.529/7.471），需先复刻 lines_gauss 的内部导数滤波器，
        单靠种子/行走规则无法同时满足 dark 与 BLOB。
      链结构（2026-11-21）：golden 的 44 个点按相邻性（阈值 1.6px）
      可还原为 **12 条链**，sizes=3,7,3,4,2,4,6,3,4,2,3,3；第 1 条是
      闭合环（起止均为 (2.99,5.03)），交汇点 (5,5)/(5,6)/(6,5)/(6,6)
      被多条链共享。当前实现 10 链/42 点。试验：遇多分支即收尾 →
      22 链/60 点；种子两方向独立成链 → 18 链/51 点，均未对齐；
      说明剩余差异在种子顺序与 visited 语义（HALCON 允许链穿过已
      访问的交汇点），而非简单的“凡交汇必分段”。
      dark 路径 golden（2026-11-22，probe_lines_dark）：16×16 暗线
      （200−150·G(1.5)）HALCON light=0、dark=1 链/16 点、col=7.5290；
      本实现 dark=2 链（7.5290 与 7.4710 各 16 点）——位置逐值正确。
      双链根因（2026-11-22 种子调试）：暗线中心两列 c=7/8 的响应
      完全相同（21.124348 的完美平台），两列都成为种子并各走一条链；
      HALCON 的内部 float 计算有微小不对称，只让一列过 High。
      内部 2D 导数滤波器假设（2026-11-22）：在 45° 条（w=5）的 87 个
      golden 点上对比，“连续导数核”absmean 0.731/max 1.667；
      “像素积分高斯 + 有限差分”（R=5，~3.3σ）0.767/1.709，R=4/6
      更差 → 积分差分假设不成立，连续核仍是当前最优实现。
      12×12 暗斑
      HALCON light 2 链（34+12）、dark 2 链（各 10 点），本实现链更碎
      （light 8、dark 11），已加 dark 存在性/位置测试。
      种子顺序试验（2026-11-22）：响应降序 9 链/42 点（覆盖 44/44）、
      响应升序 9/36、列优先 7/37、行优先 7/38（覆盖 43）——
      降序仍最优，保留为默认；反向解码 `sub_1810CA6E0 →
      sub_1810CA720` 显示整块 region 一次传入，种子循环在 66KB 的
      walk 函数内部。
      代价函数（2026-11-22）：解码出 HALCON 的候选代价是
      `sqrt(Δa²+Δb²)`（两个特征向量平面的欧氏差）+ 角度罚项；
      把 `|Δstrength|+2Δθ` 换成 `||Δdir||+2Δθ` 后 BLOB 从 9 链→
      **10 链/42 点**（覆盖 44/44 不变），更接近 golden 的 12 链。
      `sub_1810CA720` 解码（2026-11-22）：
        · 种子 = class==2 像素（`IPBRLThresh(响应, 2, 2)`）；每项
          12B {short row, short col, float response, byte used}；
          `HQSort` 比较器 `sub_181052710` 按 float response **降序**
          （已证实，与我们的排序一致）。
        · 排序后把名次写入逐像素 rank 平面；walk 另有逐像素 owner
          平面（链 id）。链踏入某像素时写 owner，并把该像素（若是
          未用种子）标记 used——语义是“链抢占种子”，不是全局
          visited。
        · 初始步用表 0x1836EFFA0（8 轴 × 2 个反向步，每方向 2 候选）；
          后续步用 0x1836F0020/24（8×3，**与现有 kSteps 完全一致**）。
          角度阈值 π/6（常量 0x1836F02BC=4/π、0x240=0.5）。
        · 试验：把初始步换成该表（3 种扇区映射）都降低覆盖率/点数
          （34/44、38/44；31、28 点）→ 主 walk 循环里 owner/rank 的
          接受条件仍未解。
      XLD 属性（2026-11-20）：`angle`/`response` 已写入。`ExtractWidth=true`
      时写入 `width_left/width_right`（沿法线扫描 2.5σ，取二阶方向导数两个
      零点即平滑剖面拐点的距离；无效点用相邻点补齐）、`asymmetry`、
      `contrast`。反编译确认 HALCON 的最终宽度是对左右原始距离 (dL,dR) 与
      响应比做 3 张 41×21×8 浮点表（bar-shaped/parabolic/gaussian）双线性
      修正；本实现尚未嵌入模型表，因此 width 是修正前的原始距离，
      contrast 只对 bar-shaped 与 HALCON 公式一致
      （response/(2|G'(w,σ)|)），parabolic/gaussian 暂用同式。
      12×12 高斯斑：平均宽度 1.31（HALCON bar-shaped 1.81）、
      平均对比度 36.6（HALCON 66.7）。
      未闭环：模型表修正与四次多项式扫描、链分组。
      实现：`src/filter/lines_gauss.cpp`。

## B. 内部 / 公开对照

- [ ] **B1** `acGaussSmooth` vs `gauss_filter` / `smooth_image`
- [ ] **B2** `acGradients` + `acNms` vs `edges_sub_pix`
- [ ] **B3** `thinMaskHalcon` + 链走法 vs `gen_contours_skeleton_xld`
- [ ] **B4** `extractEdgesHalcon` vs `edges_sub_pix('canny',1,20,40)`，
      回答 [doc/matching/todo.md:4](matching/todo.md) 的"为什么两次"
- [ ] **B5** 对照结论写入 `doc/matching/OPS_COMPARE.md`，
      见 [shapemodel_ops_plan.md](shapemodel_ops_plan.md) §B。

## C. 内部优化

- [~] **C1 `acEstimate / acGaussSmooth / acGradients / acNms / acDilate3`
      性能与模块归属**（2026-11-20 进行中）。
      已完成：
        · 阶段 0 —— `matchTest --ac-selftest` / `--ac-emit`，
          `tests/data/auto_contrast_golden.txt`（64/256 圆/矩形/十字/
          噪声/渐变/常量，共 9 行 low/high/min_size/min_contrast）。
        · 阶段 2 —— `acGaussSmooth` 横向缓冲 int64→int32（上界
          2^16·255），两遍递推逐值不变。
        · 阶段 3 —— `acNms` 去掉冗余 `tv()`（§4.1 证明），
          直接用原幅值比较；候选门限语义不变。
        · 阶段 5（部分）—— `acDilate3` → `cv::dilate`（0/1 掩膜，
          边界 0 与原越界跳过逐字节等价）。
        · 阶段 4 —— F 曲线按阈值分块并行：并行只求值，
          截断/push/lastEven 串行按原顺序应用；线程上限 8，
          `SBM_DEBUG`/`SBM_DUMP_ACF` 自动串行。
      实测（本机 4 物理核/16 逻辑核，256×256）：
        · noise256：252ms(1 线程) → 150ms(8 线程)，1.68×；
        · circle256：41ms → 34ms，1.2×。
      未做：原语下沉 `vision_core/filter`、autoContrast 拆文件、
      稳定性/高阈值扫描并行、CCL 替代 DFS、缓存有界化。
      见 [PLAN_AC_PRIMITIVES.md](matching/PLAN_AC_PRIMITIVES.md)。

## D. 其他既有待办

- [ ] `educeHalfHalcon` 使用 SIMD 或等价 `cv::resize(INTER_AREA)`。
- [x] `estimateNoiseHalcon` 抽出成公开 `estimate_noise(Image, Method, Percent)`
      （`EstimateNoise`；`--selftest` 内有 HALCON golden 对拍）。
- [ ] 解释 auto 下 `minContrast` 分支差异。
- [ ] `distance_transform` 抽离（已实现，确认公开 API 形态）。
- [ ] `createShapeModelImpl` / `findShapeModelImpl` 拆分。

## E. lines_gauss 链化逐值复刻（2026-11-24）

证据与工具：`_work/rt_probe/gauss_probe/probe_hook_lwalk2`（dump walk 输入
平面 a4..a9）、`probe_veh`（在 sub_1810CD600 内下断点 dump 种子顺序、
每步 q/d、owner 合并、push/merge 计数）、`probe_walkdump`（dump walk 的
10 条链 + 8 条合并记录）。

已确认并落地（`src/filter/lines_gauss.cpp`）：

- 分类图 a4 = keep ? (response>High ? 2 : 1) : 0；BLOB/STEP 与 HALCON
  逐像素一致（STEP 的 a5 非零但 a4 全零 → ridge 判据正确）。
- 种子 = a4==2，响应降序，HQSort tie 顺序由 0x7F8660 反汇编复刻：
  显式栈 + (mid=(n-1)/2, 先比较(mid,first)、再比较(last,mid) 选轴、
  以轴值双指针划分、区间 <=5 插入排序)；对 HALCON 的 a5 输入可逐步
  复现其 24 个种子的精确顺序。
- 方向：theta=modpi(atan2(dirR,-dirC))，q=floor(4/pi*theta+0.5)∈{0..4}；
  d 初值 q / (q+4)%8；每步按 q 的 5 分支把 d 校正为 4/5/6/7/0。
- 移动代价 = walk 点平面 (Y=r-t*dirR, X=c-t*dirC) 的欧氏距离 +
  min(|Δθ|,π-|Δθ|)。
- 所有权：种子/每步预标记 owner 表 0x36EFFA0 的两邻域（夹角<π/6）；
  走到他人像素：对方链点列精确同点 → 记录 {owner,hitter,idx} 并结束；
  否则把对方最近点复制进本链（merge copy）再结束。
- 两遍相反方向；记录按 (owner,idx) 排序后在 owner 链的 idx 处切开，
  切点像素在相邻两段各出现一次（= golden 的 28 唯一点/44 点）。
- 结果（BLOB）：14 条链/44 点，与 HALCON 的 14 链/44 点结构一致；
  `vision_tests region` / `matchTest --selftest` / ctest 5/5 全绿。

### E.2 宽度/位置阶段逐值复刻（2026-11-24 下午）

证据：`probe_ew_coords`（ExtractWidth true/false 坐标对比：差异仅来自
宽度阶段的点修正）、`probe_hook_width`/`probe_c29e0`/`probe_c41c0`
（非 XL 版 halcon.dll，钩住 sub_1810C29E0 与 complete-junctions
sub_1810C41C0，dump 每点 a2..a10 与补齐前后的数组）、`probe_blob_attribs2`
（HALCON 的 angle/response/width/asymmetry/contrast 全部属性）、
`probe_attr`（XLD 属性表与 C29E0 入口的 angle 数组）。

已确认并落地：

- 角度属性 angle = wrap2pi(modpi(theta)+pi/2)，链内按“离上一点更近”
  在 +0/+pi 间选择（平局取 +pi），种子不翻转（sub_1810CD600
  4370-4385/4700-4760）。BLOB 44 个 angle 与 HALCON 逐值一致（共享
  交点处两条链各取相反分支，属正常）。
- 宽度阶段（C01A0 扫描 + C29E0 查表）：
  · 扫描方向 = 角度属性的 (cos,sin)，中心取 XLD 点的取整像素；
    每侧数组以 0 为初值、只保留 resp 更大的样本，中心样本不参与取极大
    （与 HALCON 对拍：中心响应与远样本相等时 HALCON 取远样本）。
  · 两侧距离/响应先按弧长插值补齐 0（complete junctions，C430E：
    前导/尾随取边界值，内部按 (1-t)*a + t*b），再查模型表：
    x=(d+ + d-)/σ、ratio=min(r+,r-)/max(r+,r-)；width=field0*σ、
    asym=field1、pos=field2*σ；r+ >= r- 时 pos 取负，否则 asym 取负。
  · 宽度/位置/非对称再按弧长插值补齐；随后按链状态：首点状态
    ∉{1,3,5} 或末点状态 ∉{1,2,5} 时 pos=0（C29E0 600-606）。
  · 坐标修正 row += cos(angle)*pos、col += sin(angle)*pos。
  · 链状态切分规则修正为 sub_1810B9440 的**无符号**判定：
    末段 (unsigned)(源状态-3) > 1（即源状态 1/2/5）→ 状态 2，
    否则 4；首段 源状态 ∉{2,4}→3 否则 4。此前有符号比较使两条链
    首/末点置零规则错位。
- 结果（BLOB）：42/44 个输出点与 golden 差 <=2e-6（float 逐值），
  width 42/44 逐值，asymmetry <=2e-6；`vision_tests region`
  （含 18 组 lines_gauss.attrs 1e-6 校验）/`matchTest --selftest`/
  ctest 5/5 全绿。

剩余残差（两条，均已定位）：

1. ~~**response 属性**~~ **已解决（2026-11-24 晚）**：'response' 属性 =
   在亚像素点处对响应平面做 3×3 四次插值，即 CIPLinesGauss.c
   sub_1810CA0C0 → sub_1810CA100（偏移取点相对取整像素的小数部分，
   不做 Newton；镜像 101）。实现为 `nodeResponse`，BLOB 44 点与
   golden 差 <=4e-6，contrast 随之逐值。
2. **(4,4) 一行两点的扫描接受差异**：本实现在 (4,4) 接受了偏移 (-1,1)
   的样本（h=-6.42、|dt|<=0.5、resp=22.35），HALCON 两侧都未接受
   （a2=a3=0）。因此该链的距离补齐走尾随复制（width 2.451、
   pos -0.00766），而 golden 走弧长插值（x=2.145 -> width 0.937931、
   pos 0.00905）。C3 的两个点因此差 1–2e-3 px。下一步：逐样本对比
   C01A0 的 h/dt/响应接受条件（`_work/lines_c01a0_typed.c` 430-600）。

### E.1 旧残差记录（已由 E.2 解决）

本实现的内部响应 a5 与 HALCON 有 ~1e-6..4e-6 的差异（浮点运算次序不同），
在对称图上会改变 HQSort 的 tie 顺序；E.2 的宽度/位置阶段不再依赖该
tie 顺序的 3 条链切分差异（切分点仍可能有 1e-6 级差别，但不影响点集）。

## F. 未实现 / 待办总清单（2026-11-24 晚）

### F.1 已有算子的残余（按优先级）

- [ ] **lines_gauss (4,4) 扫描接受条件（根因已定位，2026-11-26）**：C3 链
      2 个点（(4,4)、(2.97,4.05)）的 width/position/contrast 与 golden 不同。
      新证据：HALCON 在这两点的 d± 落在模型表 x≈2.15（width 0.9379、
      asym 0.0074），本实现 d±=0 被 completeRuns 用邻居的 2.451 补齐
      （width 2.451、asym 0.0163）。根因是**本条链的 d± 补齐方向**：本实现
      的扫描在中心样本得到 dist≈5e-7（本应像 HALCON 一样精确为 0），但
      即便如此，两侧 d=0 后的补齐仍取到 (5,5) 的 2.451，而 HALCON 的
      d±≈1.6/1.6 直接命中模型表边界。扫描的 float 复刻已加强：
      3×3 模板按 HALCON 的 float 分组求和、特征向量旋转改为 float、
      亚微米 Newton 步与 8 ulp 内的 h1/h2 视为相等——三点改动使 (4,4)
      中心样本 dist 精确为 0、其余 42/44 点不变，但这 2 点仍差。
      下一步需让响应平面 a5 与 HALCON 逐位一致（见下一条），使该点的
      d± 直接落在 1.6 附近而不是 0。证据 `_work/lines_c01a0_typed.c`
      430-600、`blob_attr.txt` C3。
- [ ] **lines_gauss 内部响应平面 a5 的浮点次序**：本实现与 HALCON 差
      ~1e-6..4e-6，在对称图上改变 HQSort 的 tie 顺序，使 3 条链的切分点
      与 golden 不同（点集/属性已不受影响）。需复刻 sub_1810B765B 的
      5 个输入平面浮点顺序，使 a5 逐位一致。
- [x] **edges_sub_pix('sobel') facet 路径**（2026-12-03 链集合闭环）：
      HALCON 的 BLOB 为 20 链/68 点（IPEdgesSubPix + IPEdgesFacet）。
      本实现同样输出 20 链/68 点；与 HALCON 的 68 个点按**无序链集合 +
      允许反向**逐点一致（max 1e-6），链长分布完全相同。唯一残余是
      20 条链的**输出顺序**（HALCON 的 HRLSort/连接记录顺序，尚未复刻），
      已由 `edges_sub_pix.multi.BLOB.sobel.*` 断言（golden 见
      subpix_golden.txt 的 EDGESUBMULTI 段，来源 probe_esf2）。
      以下为历史调研记录：
      2026-11-26 追加（filter 映射与主链路）：
        · `CIPEdgeSub.c` 名称→值：'sobel'→**4**（IPEdgesSubPix +
          IPEdgesFacet），'sobel_fast'→**21**（`v17 == 21` 走
          IPEdgesSubPixFast）；canny/lanser1→1、deriche2/lanser2→2。
        · **create_shape_model 建模型用的就是 filter=4**：
          `IPMatchShape.c:51613` 的 `IPEdgesSubPix(ctx,image,region,4,
          1.0,1.0,1.0,0,0,...)`。facet 链化是建模链路必经步骤。
        · 内部调用基建打通：`HPGetComp(ctx,objKey,1,&comp)` +
          `HPGetImage(ctx,comp,buf16)` 得到内部图像结构（low dword=type、
          [1]=data）；`DBFetchDRegion(ctx,regionKey,&rl)` 得到内部
          HrlRegion（nRuns@+4、runs@+280）；据此可直接按 RVA 调
          `sub_181067680(ctx,imgStruct,rl,planes[5],w,h,1)`（rc=2）并
          dump 5 个平面。输入必须是 real 图（byte 会被当 float 读成
          denormal）；区域需先按 `HRLClipp2(reg,2,2,h-3,w-3)` 内缩，
          否则边界列是未定义值。探针
          `_work/rt_probe/gauss_probe/probe_facet_planes.cpp`。
        · `sub_180EA9FC0`（链化 0x3ca0）引用的常量表 RVA 0x36E1ED0
          已 dump：0.5/1/3/-1/FLT_MAX/9/π/2π/255/65535/1.27324/π/2/
          **π/6**/0.6 —— 与“|Δθ|<π/6”和 0.6 阈值的链化规则一致。
      2026-11-27 追加（链化架构已解码，实现待续）：
        · 本机不走 AVX2 版 `sub_180EC3640`（CPU 掩码 0x9D97FF 不全），
          **实际路径是 `sub_180EC7660`**（RVA 0xEC7660，0x4220 字节）；
          钩子 `_work/rt_probe/gauss_probe/probe_hook_chain.cpp` 实测
          命中 7660（3640 从未被调用）。
        · 管线（sub_180EA9FC0 → 7660）：
          1) 分量 region 先膨胀 7、裁剪；对 H 平面做 `IPFRLThresh`
             （阈值 DBL_MAX≈“全部 H>0”），再 `HRLConnectedComponents`
             （8 连通）得到分量表；
          2) 每个分量的像素建成 24 字节记录 {r16,c16,double H,flag}，
             按 H 降序 `HQSort`（comparator sub_180E96D20），并写一张
             8/4 字节的 rank 映射；
          3) 依 H 降序取未用像素作种子；种子角度
             θ = atan2(o3, o2)（即 atan2(v604,v605)），折叠到 [0,π)；
          4) 种子先用 4 方向表（RVA 0x36E1D00，8 项 2 候选：
             (0,±1)、(-1,1)/(1,-1)、(-1/1,0)、(-1,-1)/(1,1)）向两端
             连邻居，条件 |Δθ| < π/6（0.5236）且 H > 阈值；
          5) 续走用 8 方向表（RVA 0x36E1D80，8 码 × 3 候选，主方向
             45° 步进，从 (1,0) 开始逆时针）；方向码
             code = round(4θ/π) ∈ 0..4，再按“与上一步方向连续”重映到
             0..7（case 0↔4、1↔5、2↔6、3↔7 的翻转规则）；
             候选打分 = 位置欧氏距离 + 折叠到 [0,π/2] 的角度差，取最小；
             另一处再按 4 表 |Δθ|<π/6 连邻居；
          6) 链输出 `HAllocXLDCont` + `HCopyData`（row/col 各 4 字节），
             并加 "angle"（θ+π/2 归一到 [0,2π)）与 "response" 属性；
          7) 链结束后对链上每点的 3×3~5×5 邻域（reflect-101）清 H 与
             rank（短链分支）；长链（v608 > v536）正常输出。
        · 仍未定：链缓冲区的**逐点追加**在 Hex-Rays 输出中不可见
          （只看到 index 0 与反转/拷贝），以及 `a20` 结构体字段
          （+16/+40）的语义、`sub_180E96D20` 比较器（H 降序及并列规则）。
          离线重放探针 `probe_chain_call.cpp` 因参数结构体未对齐而
          崩溃，需先解出 7660 的 a20 布局再继续。
      2026-11-27 追加（INT3+VEH 断点，7660 参数已核对）：
        · `probe_chain_bp.cpp` 用 INT3+VEH（不重定位指令）在 7660 入口
          取全部 20 参数：a4=**amp 幅值平面**（H 平面之外的原始幅值，
          链表 response 直接取它）、a5=worker o2、a6=o3（方向分量）、
          a7=行位置、a8=列位置、a9/a10=Ir/Ic；a13/a14=宽/高（12/12）、
          a15/a16=Low/High（20/40，double）、a18=3.0；a11/a12=
          {int type=2, data,...} 的 4 字节标签平面描述符；
          a20 = 结果结构体 {contour 数组,cap(100),连接记录数组,cap,
          ...}，+16=24 字节连接记录数组（{chainA,chainB,offset,
          rowBits,colBits,flag}）。
        · 7660 的行走已解码：每步把候选像素位置追加到
          v504(row)/v505(col) 并算步向与方向的 cos；若 |cos|<0.5
          则角度改为「θ 与 θ+π 里离上一点角度更近者」；链 id 映射
          v488；走到已有 id 的像素时写 24 字节连接记录（同链则回退
          去重），最后由连接记录拼出最终 20 条链（每链 = 片段序列）。
        · `sub_182E48C70` = atan2（间接派发）；`sub_182E48DB0` 的作用
          **仍未确定**：同一 thunk 的其它调用点把返回值当作**缓冲区
          增长后的容量**（`4*code` 字节 / `24*code` 字节传给 HXRealloc），
          而在 7660 的种子块里又用 `16*code` 去索引 4 方向表——两者
          矛盾，说明先前把它当“方向码函数”的结论不可靠（直调在推测
          ABI 下也返回垃圾值）。`a15` 阈值作用在 amp 上（不是 H）。
        · 下一步：读完 a20 连接记录的拼装段（7660 体 ~1340–2200 行），
          再在 `hv::edgesSubPix` 中实现 fragment+连接记录+拼装。
      2026-11-27 追加（golden 图的定量结构，可用于验收/剪枝）：
        · 用 bp_plane4..8（amp/o2/o3/row/col）对 BLOB 的 48 条 golden 边
          做统计：**全部 48 条都满足「amp 上坡（含平台）+ 步向与切向
          (o3,o2) 对齐（max(|dot|)≥0.5）」**；该规则共给出 96 条边
          （48 hit / 0 miss / 48 extra）。说明 golden 边集是“上坡+切向”
          图的子集，extra 由**先到先得的消费顺序**（H/amp 降序种子、
          已用像素不再入链）剪掉。
        · 平台对（amp 相等，如 (4,5)-(4,6)=93.5）也是 golden 边；
          切向对齐在 48 条上的 min|dot| 分布：0.4×4、0.7×20、
          0.9×12、1.0×12。
        · 「每点取最大 amp 上坡邻居」只得 32/48——因为低 amp 端的最强
          上坡邻居常属于相邻脊线；正确做法是按链方向（T8 表）选后继，
          相邻脊线的点已被更早的链消费。
        · 仍未解：`sub_182E48DB0`（方向码，间接派发）把切向映射到
          0..7 码的精确公式（试过的 round(4θ/π)、π/2−θ 变体均不能同时
          覆盖 (1,4)→(2,4) 与 (2,3)→(1,4) 两条 golden 边），需要
          对 0x183C93280 指针表做运行时识别或直接 hook 该函数。
- [ ] **edges_sub_pix 其他滤波**：canny/deriche1/deriche2/lanser1/lanser2 的
      BLOB 链未逐链对拍（`tests/region_test.cpp` 里用 5e-3/2e-2 容差）。
      2026-11-29 随机图对拍（probe: gen_edges_rand.cpp，8 张 16×16
      阶跃+噪声图，Low=20/High=40）：
        · 'shen'：**已复刻并纳入 golden**（tests/data/edges_rand_golden.txt，
          `edgesSubPixRandomGoldenTest`）。HALCON 每张输出 1 条 16 点链；
          本实现 4/4 得到 1 链/16 点，位置误差 <=2.2e-2 px。关键修复：
          用真实的 Shen-Castan 递归指数滤波替换了 5×5 导数近似——
            反编译 IPRecFilter.c：IPFFVShEFilter（sub_181880C80）与
            IPFFVShSFilter（sub_181894880）都调用 xdest_fsize(3, mode,
            alpha, b=0.01)；探针 probe_xdest_shen 给出权重
            E^k（mode 0）/ -E^k（mode 1），探针 probe_shen_kernel2 逐点
            拟合出导数 g[d]=sign(d)E^(|d|-1)、平滑 s[d]=(1-E)²/(1+E)E^|d|。
          2D 组合 gx=g_x*s_y(I)、gy=s_x*g_y(I)（reflect-101），幅值按
          uint2 量化；探针 probe_shen_amp/probe_shen_rand_amp 逐像素验证
          （随机图 249/256 一致，其余 ±1）。链化按 IPEdgesFacet 的 facet
          判据（H<0、|t·a|,|t·b|<=0.5）选点，High 按链段最大幅值过滤；
          同脊相邻双像素的亚像素点差 <0.1 时合并。
          残差：(a) 振幅 uint2 量化在 x.5 附近的 ±1 使 facet 偏移变化
          ~0.01–0.02 px（测试容差 3e-2）；(b) HALCON 的开链点序由
          sub_180EC7660 的遍历决定（同一几何链在不同图上方向不同），测试
          对两个方向取较小误差。
        · 'sobel_fast'：**已纳入 golden 断言**。4/4 例链数、每链点数、
          逐点坐标（<=2e-6）全部一致；唯一差异是**开链方向**——HALCON 的
          链化遍历（HRLSeg/HXLDGenCont，经 sub_180EB85A0 输出）在分支点
          处从结点向外发链，主链从自由端开始，导致同一几何链在不同图上
          可能正向/反向输出；测试对两个方向取较小误差。BLOB 的闭合环仍
          逐点逐序严格比较（方向已复刻）。
      结论：shen 已闭环（结构/数量完全一致，位置残差已记录）；
      sobel_fast 几何已逐值闭环，仅开链方向归一到遍历歧义。下一步若要
      严格复刻方向，需解析 sub_180EC7660 的种子/分支顺序（约 17 KB 函数）。
      2026-11-29 追加（mshen 与 shen **不等价**，当前实现待修正）：
        探针 `probe_mshen.cpp`（同一批 16×16 随机图）显示：
          · shen  : 1 链/16 点（只有竖直强边；水平弱边幅值 30 < High 40）；
          · mshen : 3 链（16 + 6 + 6 点，水平弱边也被检出）。
        HALCON 文档：'shen' 的递归滤波对 **对角边缘的幅值有偏**，
        'mshen' 是修正版（与 'lanser1'/'lanser2' 修正 'deriche1'/'deriche2'
        的偏置同一性质），Alpha 相同。实现现状：`edgesSubPix` 把 'mshen'
        的 'm' 前缀剥掉后按 'shen' 处理，因此随机图不符；
        STEP/BLOB 的 golden 恰好两者相同而未暴露。待办：
        ① 反编译/探针确定 mshen 的幅值修正公式（facets 的 a16 位在
           sub_180EA9FC0 中参与条件）；② 用 probe_mshen 生成随机
           mshen golden 并加入 edgesSubPixRandomGoldenTest。
        2026-11-29 追加（mshen 幅值探针 probe_mshen_amp）：
          · `IPFFVShEFilterX` 未导出；`IPFFVShSFilterX` 的 1D 冲激核与
            非 X 版**完全相同**（-0.2921·E^|d|）→ 修正不在 1D 递归核。
          · 同一随机图的 `edges_image` 幅值：mshen 在**对角方向**比
            shen 大（45° 附近最大约 1.33–1.35×），在 0°/90° 处相等；
            对 120 个幅值≥15 的像素拟合
            ratio ≈ 1 + 0.33·2|gx·gy|/(gx²+gy²)，残差最大 0.055，
            说明修正因子还依赖更多量（可能用 HALCON 内部 float32 gx/gy
            或单独的幅值合成函数），不是简单的后处理闭式。
          · 结论：mshen 需定位其内部的 AmpPhi 变体（非 1D 滤波），
            暂不能以简单系数实现。
      2026-11-29 追加（plain sobel 链化的新定量证据，来自旧 hook 输出
      `_work/rt_probe/gauss_probe/work_01_out{0..4}.txt`，BLOB 12×12）：
        · facet worker 实际接受 **48 个像素**（out3=row、out4=col 非零），
          而 golden 的 20 链/68 点只使用其中 **44 个**（68 点去重后 44）；
          被链化阶段丢弃的 4 个是 (2,8),(3,2),(8,2),(8,9)。
        · golden 每条链已映射回像素序列（全部 68 点都能一一对应到 48
          个接受像素），例如：
          链0 (1,4)(2,4)(3,4)(4,4)；链1 (4,10)(3,9)(3,8)(4,8)；
          链7 (4,3)(3,3)(2,3)(1,4)；链5 (4,7)(4,6)(4,5)(4,4)…
          → 在 4 臂像素（如 (4,4)/(4,7)/(7,4)/(7,7)）处所有臂都分裂，
          相邻链共享（复制）该像素；被丢弃的 4 个像素不属于任何 golden
          链（它们形成短链后被 7660 的短链规则丢弃）。
        · 复核出：用 reflect-101 的 amp=|gx|+|gy|（Sobel÷4）时，本实现
          的 facet 判据（H<0、|t·a|,|t·b|<=0.5）在 BLOB 上正好得到这
          **48 个像素**，且其中 44 个坐标与 golden 逐值一致（<=1e-6）。
          因此 plain sobel 的缺口只在链化（20 链/68 点的分组与方向），
          点集已完全复刻。
        · 7660 的行走规则已在前文（2026-11-27 两条追加）解码到“H 降序
          种子 + 4/8 方向表 + |Δθ|<π/6 + 连接记录”；下一步用这 48 像素
          + hook 的 H/o2/o3 在 Python 里先重放 golden 的 20 条链，再移植。
      2026-11-29 追加（**facet 链化架构已完整解码**，实现待移植）：
        · 新探针 `probe_chain_bp2.cpp`（INT3+VEH：入口断点 0xEC7660 +
          在返回地址下第二个断点）成功在调用**返回后** dump 出 a20 的
          输出结构；`probe_chain_tables2.cpp` 解析了方向表。
        · 7660 对 BLOB 只被调用 **1 次**，输出 **12 条原始链 + 12 条连接
          记录**（`a20[0]` 链数组、`a20[1]`={count=12,cap=100}、
          `a20[2]` 记录数组、`a20[3]`={count=12,cap=100}）。
        · 最终 20 条 XLD 不是 7660 直接输出，而是在 `sub_180EA9FC0`
          的 LABEL_207 处由**记录切分**原始链得到：
          记录 = {mainChain, attachChain, index, row, col, flag=1}；
          每条原始链按 index 递增切成若干段，段与段**共享边界点**
          （前一记录的 index 是后一段的起点）。已验证：golden 的 20 条
          链逐条等于某条原始链的一个连续切片（c0..c3 各切 3 段、
          c4..c11 各 1 段，合计 4×9+8×4=68 点）。
        · 方向表（probe_chain_tables2）：
          table8[code] 为 3 个候选（code0..7 = S,SE,E,NE,N,NW,W,SW 主向
          + 两个相邻 45° 候选）；table4 为 8 个“二族”×2 个反向候选
          (0,±1)/(-1,1)(1,-1)/(±1,0)/(-1,-1)(1,1) 及其反向。
        · 角度/编码（反编译 + 8/12 原始链离线重放验证）：
          θ = atan2(o2, −o3)（o2/o3 = worker 的 out1/out2），先归一到
          [0,2π) 再 `if θ>π: θ-=π`；code = floor(0.5 + 4θ/π) ∈ 0..7；
          连续性重映射（previous code v599）：
            base0→4 if prev∈{3,4,5}; base1→5 if prev∈{4,5,6};
            base2→6 if prev∈{4..7};  base3→7 if prev∈{0,6,7};
            base4→0 if prev∈{0,1,7}。
          8 表循环：3 候选，score = 欧氏距离 + 折到 [0,π/2] 的 |Δθ|，
          取最小；4 表循环把 |Δθ|<π/6 的垂直邻域像素标记为本链 id。
        · 离线重放结果：用“H 降序种子 + 两端 code/base+4 + 8 表打分 +
          未用边”可**逐点复现 8/12 条原始链**（4 条长 L 链 c0..c3 +
          4 条直边 c4..c7）；剩余 4 条角链 c8..c11 需要 7660 的
          “已用像素处再开链/端点种子”语义（记录正是此时产生），
          尚未解出。下一步：移植 LABEL_207 的切分 + 7660 的种子循环，
          用 12 条原始链做中间验收，再对 20 条 golden 链逐点验收；
          之后同一链化可复用于 shen/canny/deriche/lanser（都走
          IPEdgesFacet）。
        · 2026-11-29 追加（种子/两端细节，反编译确认）：
          · 排序键是 **a4 平面（幅值 amp）**：`v596 = a4`，
            记录 {r16,c16,double amp,flag} 用 HQSort(sub_180E96D20，
            amp 降序)；种子按该顺序取 flag==0 的像素；
            幅值 ≤0 时停止取种子（xmm10=0）。
          · 每个种子向两端走：第一端 code = base(seed)；走完后把
            点数组（row/col/angle/response）**反转**，第二端
            code = remap(base(seed), base(seed)+4) = base+4 后继续
            追加；最终链 = 反转的第一端 + 第二端。
          · 每步候选还做 4 表标记：对当前重映射码取 table4 的 2 个
            垂直候选，|Δθ|<π/6 时把该像素的 flag 置 1（阻止其以后再
            作为种子），该阶段正是连接记录的来源之一。
          · 仍差：角链 c8..c11 的成立依赖这些标记与“进入已用像素
            即停并写记录”的精确顺序；离线模型尚未把 4 表标记与
            记录写回纳入。
        · 2026-11-29 追加（7660 反汇编，capstone，`_work/ec7660.asm`）：
          · `sub_182E48DB0` 经懒绑定解析后 = **floorf**（1.5→1、-1.5→-2、
            2.7→2），因此方向码 = `floor(0.5 + (4/π)·θ)`（不是 round）。
          · 候选判据（0xec8730-0xec8928）：
            位置 = 当前像素 + table8[code][i]（i=0..2）；
            要求 `amp[q] > Low`（传入阈值，BLOB 上 20）；
            距离 = **两个 facet 亚像素点坐标的欧氏距离**
            （planes a7/a8 的 row/col 差值），不是像素中心距离；
            角度项 = 候选点 θ 与当前点 θ 的差折到 [0,π/2]；
            score = 距离 + 角度项，取最小；同时记录最大 amp 作 response。
          · 种子/起点（0xec820c-0xec8360）：θ=atan2(a5,−a6) 折到 [0,π)；
            angle 属性 = (θ+π/2) mod 2π；方向码同上；
            以该码为 family 取 table4 的 2 个**垂直**候选，若
            `amp[q]>Low` 且 |Δθ|<π/6，则把 q 的 rank 置为本链 id、
            记录 flag 置 1（阻止其以后作种子）。该标记在每个种子的
            起点只做一次。
          · 已用像素（rank>0）在步进后处理（0xec9208）：从 rank-1 取
            已有链，在其 row/col 数组里按坐标找到该点下标，写连接
            记录（这正是 12 条记录 {main,attach,index,row,col} 的来源）。
          · 种子顺序：HQSort 比较器 (sub_180E96D20) 对记录 double
            （amp）**降序**，相等时返回 0（不稳定排序，tie 顺序由
            HQSort 实现决定）——这是离线重放剩余差异的候选原因。
          · 当前离线模型（亚像素距离 + 该角度/码/表）仍只复现
            6-8/12 条原始链；tie 顺序/HQSort 置换尚未复刻。
        · 2026-11-29 追加（**行走已逐指令破解**，运行时断点轨迹验证）：
          探针 `probe_chain_trace.cpp`（INT3+VEH）在 halcon.dll 的
          0xEC8600（每步循环头）/0xEC872F（码重映射后）/0xEC7B52
          （HQSort 调用前）下断点，得到 BLOB 的**完整真实轨迹**：
          · HQSort 输入是 **40 个记录**（不是 48）：facet 区域被
            HRLClipp2(2,2,h-3,w-3) 内缩 2 像素后的像素，行优先；
            排序键是 a4 幅值（double），降序；记录 {int16 row/int16 col/
            double amp/flag}。
          · 每步码：θ=atan2(a5,−a6) 折到 [0,π)，base=floor(0.5+4θ/π)；
            `prev` 来自上一步重映射后的码（种子端1 的 prev=base，
            端2 的 prev=(base+4)%8）；`code=remap(base,prev)` 的
            5 分支与跳转表 0x36E20C8 完全一致。
          · 候选：table8[code] 的 3 个 (dr,dc)，要求 amp[q]>Low；
            score = **facet 亚像素点距离**（a7/a8 的 row/col 差）
            + 折到 [0,π/2] 的 |Δθ|；取最小。
          · 每步之后做 table4 标记（family=当前 code，2 个垂直候选，
            amp>Low 且 |Δθ|<π/6 → 置 rank/flag）；**每步都做**，
            不是只在种子处做。
          · 用上述规则 + 运行时 HQSort 顺序（40 记录）离线重放：
            **12 个种子的顺序与 52 个 step 全部逐点/逐码一致**
            （种子 (7,4),(4,4),(4,7),(7,7),(6,7),(6,4),(7,5),(4,6),
            (3,8),(8,8),(3,3),(8,3)；8 条边链/长链逐点复现）。
          · 2026-11-29 追加（XLD 分配点 dump，探针 `probe_xld_alloc`/
            `probe_chain_final`，断点 0xEC9AFC）：7660 对 BLOB **恰好
            分配 12 条链，长度 4×7 + 8×4**（角链和边链都是 4 点，
            没有“1 点碎片后拼装”的分配）。也就是说角链的 4 个点在
            分配前就已经写进 row/col 数组；例如 c8 的数组顺序就是
            `(4,10),(3,9),(3,8),(4,8)`。但 0xEC8600 的 STEP 轨迹里
            角种子 (3,8) 只有两次“种子步”，没有后续步 → 说明角链的
            追加走的是与 0xEC8600 **不同的循环入口/连接追加路径**
            （候选：0xECB48F/0xECB591 的 end 分支或 0xEC9208 的连接
            处理），需要在这两处下断点继续追。
          · 2026-11-29 追加（多断点 0xEC8600/0xECB591/0xECB48F/
            0xEC9208，探针 `probe_trace2.cpp`）：每个种子的两端各在
            0xECB591（端1）/0xECB48F（端2）命中一次（初始码计算），
            但 **0xEC9208 的连接处理一次都没命中**；角种子的 4 个点
            仍然只有两次 0xEC8600 命中。说明角链（以及边链两端的
            边界点）的追加发生在 **这两处初始码路径或最终化代码**
            中，而不是 0xEC9208。下一步：在 HXAllocLocal 得到的
            row/col 数组上设硬件写监视（DR0/DR7），逐次记录追加写，
            即可定位这段隐藏的追加逻辑。
          · 2026-11-29 追加（硬件写监视，探针 `probe_watch2.cpp`）：
            在链点数组上设 DR0..DR3 写监视后定位到两处隐藏写入：
            · 0xEC8CD0/0xEC8CE0：步循环把选中的点写入 row/col[edi]；
            · 0xEC97C5/0xEC97E0：**连接拼接**——命中已用像素时，从
              对方链的 XLD 数组按匹配下标 rbp 复制该点的 row/col，
              再复制 angle（必要时 ±π 折叠）与 response，然后
              0xEC98C0 判断 rbp 是否在对方链内部，若是则继续循环
              把对方链的后续点拼进当前链。这正是角链 4 个点的来源。
            · 另外发现一个**精确并列**：种子 (3,8) 端2 的
              W(3,7) 与 S(4,8) 的 `亚像素距离+折角` 完全相同
              （2.6253339501175…），HALCON 选 S，说明并列时还受
              连接/拼接状态影响（或比较用 float 后的舍入）。
          · 2026-11-29 追加（分配点连同种子 dump）：每条链的种子与点列
            已逐条对应，例如
              seed (3,8) → (4,10),(3,9),(3,8),(4,8)
              seed (8,8) → (10,7),(9,8),(8,8),(7,8)
              seed (4,6) → (4,7),(4,6),(4,5),(4,4)
            角链里种子位于**倒数第二/中间**，且首点 (4,10) 与 seed
            (3,8) 不相邻（隔 (3,9)）。按已解码的码规则，
            (3,9)→(4,10) 是 SE，而 base(3,9)=3 的 T8[3] 不含 SE，
            重映射也只能得到 3/7，因此该点**不可能是走出来的**，
            只能来自连接拼接的复制；这说明角种子的端码或拼接复制
            规则与已复现的 8 条链不同（端1 的初始码 r10d 由
            0xEC856A 的另一条公式算出，可能不等于 base）。
          · 仍差：4 条角链 c8..c11。轨迹显示它们的种子
            (3,8)/(8,8)/(3,3)/(8,3) **一步都不走**（两端候选都已是
            已用像素），但 a20 里的 c8..c11 有 4 个点 → 这 4 条链是
            7660 在 0xEC9208 的**连接处理/退出拼装**中由记录与其他链
            拼出来的，该拼装尚未复刻。复刻它即可让 12 条原始链全对，
            再交给已验收的 `sliceFacetChainsByRecords`。
        · **已实现并验收的部分**：记录切分阶段
          `src/filter/facet_chain.{h,cpp}` 的 `sliceFacetChainsByRecords`
          （start=上一记录 index、段间共享边界点、末段到链尾）。
          golden `tests/data/facet_chain_slice_golden.txt` 收录 BLOB 的
          12 条原始链 + 12 条记录 + HALCON 最终 20 条链；测试
          `facet_chain.slice.count/points` 逐点通过（20 链/68 点，
          ≤1e-5）。因此 plain sobel 的链化只剩 **7660 行走**未移植：
          一旦行走产出与 12 条原始链一致，切分即可直接复用并得到
          golden 的 20 条链。
- [x] **estimate_noise**（2026-12-02 闭环）：mean 的 P25/P50 残差由
      IPFBVDEAmpPhi 的 byte 幅值表解释并复刻（见 G.23）：mean P10/P25
      逐值、P50 rel 3e-6，least_squares 最差 P25 rel 1.1e-3；只剩
      immerkaer GAU 0.31%（mode 1 的转换缓冲细节，见 A5）。
- [ ] **B1–B5**（§B，内部实现与公开算子的对照）仍按原计划保留。

### F.1b split_contours_xld 调研（2026-11-26，阻塞）

- `split_contours_xld` 在 20.11 的头文件里只有 **legacy 原型**
  （`HOperatorSetLegacy.h:114`），`HXLDCont` 类无成员；它是旧版兼容
  过程算子。用 C++ legacy API 直接调用（`split_contours_xld(obj,&out,
  'polygon'|'points',w,'true'/'false')`）在本机 **无限挂起**
  （`_work/rt_probe/gauss_probe/probe_split.cpp`，20–40 s 超时无返回，
  进程需 taskkill）；同 header 的 `gen_polygons_xld` legacy 调用正常，
  说明不是通用 legacy 派发问题。HDevEngine 路线另建（`split_test.hdev`
  + `HDevProgramCall`）在本机加载 `hdevenginecpp.dll` 后进程异常退出
  （exit 127），暂不可用。结论：语义与数值均无法取得，暂不复刻；
  若后续换机器/换版本可先用该探针取输出。

### F.2 新算子（2026-11-24 晚）

- [x] **sobel_amp（Size=3，byte）**：`src/filter/sobel_amp.{h,cpp}`。
      'x'/'y' → int1（gx/gy 算术右移 2 位后饱和到 [-128,127]）；
      'sum_abs'/'sum_sqrt' → byte（(|gx|+|gy|)>>2 / trunc(sqrt(gx²+gy²)/4)）；
      'thin_sum_abs'/'thin_max_abs' → byte（可分 NMS：|gx| 沿列、|gy| 沿行
      取极大，按分量输出；HALCON 的最后一行不细化、输出原始幅值）。
      边界 mirror-101。golden `tests/data/sobel_intensity_golden.txt`
      （8×8 图，6 种 FilterType 逐像素 0 差异），evidence 见
      `_work/rt_probe/gauss_probe/probe_sobel_*` 与
      `gen_sobel_intensity_golden.cpp`。
      残余：
        · thin_* 的**首行/末行**在 HALCON 中依赖 NMS 对平面数组的越界
          读（`_work` 反编译 sub_1818CFD80 的 `v111[±width]`），结果随
          堆/相邻平面内容变化：byte 的 10×7 探针有 2 个像素不同、8×8
          完全一致；非 byte 的 rand16 探针显示首末行随“上一次滤波调用”
          变化，故 golden 只断言第 1..h-2 行；
- [x] **sobel_amp Size>3（5/7/9/11/13，2026-11-25）**：HALCON 参考手册
      sobel_amp 页给出等价管线 `G=gauss_image(I,S-2); E=sobel_amp(2G,F,3)`。
      实测/反推（probe_gimage*、probe_qmask/qimp、probe_rand_sz）：
        · gauss_image 1D 整数核（分母为 2 的幂）：
          3:[247,530,247]/1024、5:[11,62,110,62,11]/256、
          7:[19,57,111,138,111,57,19]/512、
          9:[140,340,635,920,1050,...]/5120、
          11:[420,900,1620,2440,3140,3440,...]/20480；
        · byte：整幅 2D 求和后一次 floor(s/D²+0.5)；int2/uint2：纵向 +
          横向两遍、每遍 floor(s/D+0.5)；real：双精度卷积不取整；
        · 整数类型把 ×2 折进宽中间量（x/y=(2gx)>>2、sum_abs=(2|gx|+
          2|gy|)>>2、sum_sqrt=round(hypot(gx,gy))>>1、thin 的 NMS 量化
          同前面规则）；real 的 x/y 不乘 2、幅度类 ×2；
        · byte sum_sqrt 的 3×3 规则修正为 `(int)(hypot+0.5)>>2`（旧实现
          用 trunc(hypot/4)，8 宽图未区分），并修复 SIMD 32→8 打包的
          lane 顺序 bug（16/32 宽图才触发）；
        · golden `sobel_types_golden.txt` 扩展到 byte/int2/uint2/real ×
          6 种 FilterType × Size 3/5/7/9/11/13 × 8×8/16×16/32×32，全 PASS；
          残余：real+Size>3 与 HALCON 的差为 float32 末位（≤2.5e-5）。
- [x] **sobel_amp 非 byte 类型（2026-11-25）**：int2/uint2/real 输入。
      HALCON 20.11 对 int1/int4 输入报 error 9001（probe_int4.cpp 复现）。
      语义（探针 probe_sobel_case/type_imp/variant/rand16/pair/edge*）：
        · 'x'/'y'：int2/uint2 → int2（gx>>2 饱和 [-32768,32767]，探针
          probe_sobel_step2 证实 32767 饱和）；real → real 且不除 4；
        · 'sum_abs'：(|gx|+|gy|)>>2（real /4），与输入同类型；
        · 'sum_sqrt'：trunc(sqrt(gx²+gy²)+0.5)>>2（反编译 IPSobel.c:3230
          的 (int)(sqrt(v)+0.5)；real 为 sqrt/4）；HALCON 在 gx²+gy² 超出
          int32 时段错误（uint2 冲激 30000），本实现用 double；
        · 'thin_*'：比较与取值都用 q(v)=(v+3)>>2（probe_sobel_variant
          取负图 + rand16 反推：正数向上取整、负数向绝对值下取整），
          NMS 规则与 byte 相同（对 q 的绝对值），首末行是 HALCON 越界
          读的 UB，实现用 mirror-101 并在 golden 中断言第 1..h-2 行。
      golden `tests/data/sobel_types_golden.txt`（8×8 结构图 + 16×16
      随机图 × 3 种类型 × 6 种 FilterType，36 项全 PASS）。
- [x] **smooth_contours_xld（2026-11-26）**：
      `src/region/xld_features.{h,cpp}` 的 `smoothContoursXld`。
      NumRegrPoints 必须为奇数且 ≥3（1/2/4 → error 1301）；半径
      r=(k-1)/2；开轮廓窗口 [max(0,i-r), min(n-1,i+r)]，闭合轮廓按 n
      取模环绕且 **r 上限 (n-1)/2**（探针：n=4 的 k=5 与 k=3 相同、
      n=5/6 的 k=7 与 k=5 相同）；窗口内点做正交最小二乘直线拟合
      （θ=½·atan2(2Σuv, Σ(u²-v²))，均值 m），把当前点投影到过 m、方向
      (cosθ,sinθ) 的直线；闭合轮廓输出末尾重复首点（n→n+1）。
      golden `tests/data/smooth_contours_xld_golden.txt`（zig/bend/
      closed/line/随机/closed5/closed6 × k=3/5/7，17 项逐点 ≤1e-6）
      + 2026-11-28 随机对拍 `smooth_contours_xld_random_golden.txt`
      （10 条随机轮廓 × k=3/5/7，30 项全过）。
- [x] **gen_polygons_xld('ramer')（2026-11-26）**：
      `src/region/xld_features.{h,cpp}` 的 `genPolygonsXld`。Alpha 必须 > 0
      （0/-1 → error 1302，本实现抛 invalid_argument）；距离为**到线段**的
      距离（投影落在端点外时取端点距离；backtrack 探针 α=2.05 保留、
      2.3 合并）；每次取"首次达到最大距离"的点切分（并列取先，tie/pentagon
      探针）；开放轮廓端点固定；闭合轮廓先以首点 p0 的最远点（并列取先）
      作为初始切分点，再对两段链分别 RDP，输出点列以 p0 结尾
      （与 HALCON 的 npts=nseg+1 一致）；1/2 点轮廓原样返回。
      golden `tests/data/gen_polygons_xld_golden.txt`（生成器
      `_work/rt_probe/gauss_probe/gen_polyapprox_golden.cpp`：collinear/
      zig/bend/闭合方/闭合不规则/并列/回折/正五边形/单点/两点 × 22 组
      α，点列与点数逐项 ≤1e-6）+ 2026-11-28 随机对拍
      `gen_polygons_xld_random_golden.txt`（10 条随机轮廓 × α=0.2/0.8/
      1.5/3.0，40 项全过）。
- [x] **length_xld（2026-11-26）**：`src/region/xld_features.{h,cpp}`。
      返回每条轮廓的弧长（= XldCont::length，与 select_contours_xld 的
      contour_length 同源），测试复用 `select_contours_xld_golden.txt` 的
      LENGTH 段逐项 ≤1e-9。
- [x] **select_contours_xld（部分，2026-11-26）**：
      `src/region/select_contours_xld.{h,cpp}`。'contour_length' =
      Σ 相邻点欧氏距离（double，闭合含末→首），选择条件
      `Min1 ≤ L ≤ Max1`（含端点，探针逐边界验证：L=5 在 [5,7] 保留、
      5.000001 排除；L=7 保留、6.999999 排除；负阈值按普通比较）；
      Min1>Max1 时 HALCON error 1303，本实现抛 invalid_argument。
      golden `tests/data/select_contours_xld_golden.txt`（6 条轮廓 × 38 组
      区间 + 6 个长度，44 项 0 差异）。
      2026-11-28：**direction / curvature / closed / open 已复刻**
      （探针 probe_selcont2..5，golden
      `select_contours_xld_features_golden.txt`，15 组 0 差异）：
        · direction = π − θ_TLS（x=col,y=row），归一到 [0,2π)；
          dir 或 dir+π 任一落入 [Min1,Max1]（端点包含、支持跨 2π）即保留；
        · curvature：mean = Σ|d_i|/n，std = |d_i| 的样本标准差（n−1）；
          (0,0) 表示该判据失效；
        · closed：首尾距 ≤ Max1；open：首尾距 > Min1；闭合轮廓首尾距按 0；
        · 闭合轮廓的回归/曲率追加首点（收尾边参与）；closed/open 不检查
          Min1>Max1（其余三种仍报 error 1303）。
      仅剩 maximum_extent 未复刻。
      2026-11-28 maximum_extent 追加探针（probe_maxext）：矩形/三角/十字/
      两点 = 全点两两最大距离；11 点随机轮廓 HALCON 值 16.6433 < 全点最大
      16.9706（= (0,0)-(12,12)），说明用的是 8 极值点对（Haralick）。
      但用“4 轴极值 + 4 对角极值（min/max of x+y、x−y）按 8 序配对
      (i,i+3)”的 6208 种存储顺序都能拟合这 5 个样本，无法唯一确定；
      sub_182CECBD1（HXLDSelectCont 的 worker）中该分支用**截断整数**
      更新 8 个索引 R13[0..7]（min/max 行、列与两组对角），最终配对
      (i, (i+3)%8) 的存储顺序仍未能从伪代码唯一读出。
      2026-11-28 追加（probe_maxext2，30 组随机 + 4 组手工）：把“8 极值点
      的距离对”当作未知集合，用全部 34 组值做子集搜索——**无任何固定
      子集**能解释所有值（0 解）；说明 R13 的 8 个点并非 min/max(row)、
      min/max(col)、min/max(x±y)，或距离不是在这些点之间取（反编译里
      每个更新块用 “行 vs 截断行” 的外层条件再比较列，可能是链码方向
      意义上的极值）。需带类型化反编译重新读 sub_182CECBD1 case 4 的
      AVX 块才能落地。
      2026-11-29 追加：改为“8 极值点按极角排序后取 (i,i+3) 距离最大值”，
      在 34 组数据上命中 28/34（失败例多为本模型偏大：30.61 vs 26.249，
      疑为重复极值点的排序/配对偏移，或 HALCON 只取固定标签对）。
      与“固定标签排列 + (i,i+3)”的 0 解相比，角度排序更接近但仍不精确；
      maximum_extent 暂标记为**阻塞**，等类型化反编译。
      2026-11-26 maximum_extent 反编译发现：`HXLDSelectCont`
      （sub_182CECBD1，CIPXLDCont.c:16993+）按 8 个极值索引 R13[0..7]
      工作；极值比较使用 **截断整数坐标**（vcvttss2si）且只在严格越界时
      更新；最后对 R13[i] 与 R13[(i+3)%8] 调 euklid 取最大（Haralick 8
      极值点方案）。但用随机 11 点轮廓实测 HALCON 值 3.064639，既不等于
      全文两两最大距离 3.639966，也不等于截断极值 8 点两两最大 3.491481，
      R13 的语义/更新顺序尚未解出；先用该数据作为反例记入。
      调研记录：`gen_region_polygon_filled` 的扫描转换取整规则未解出
      （闭合轮廓 + 逐行 even-odd，但 tri/A 两类三角形的端点取整不一致）；
      2026-11-27 追加（probe_polyfill6 / probe_pf1，三角形族 (0,0),(R,0),(0,C)）：
        · filled 每行右端 ce 与解析交点 x(r)=C(R-r)/R 对比不是单一取整：
          (R3,C4): x=4,2.667,1.333,0 → ce=4,3,1,0；
          (R3,C5): 5,3.333,1.667,0 → 5,4,2,0（这里的 3.333→4 与相邻
          形状的 2.667→3 无法用同一个 round/ceil 公式解释）；
          (R4,C5): 5,3.75,2.5,1.25,0 → 5,4,3,1,0；
          (R4,C6): 6,4.5,3,1.5,0 → 6,5,3,2,0；
          (R5,C7): 7,5.6,4.2,2.8,1.4,0 → 7,6,4,3,2,0。
        · 末行 (r=R, 交点 0) 的 ce 非零：= ceil(C/(2R))-1
          （R1C5→2、R2C5→1、R3C5→0、R4C5→0，全部命中）。
        · 与公开 `gen_region_polygon`（outline）的逐行 runs 对比可见
          filled 的 ce 有时**小于** outline 的最大列（R3C4 行 2：
          outline [0,2]、filled [0,1]），说明 filled 用的是另一套
          光栅化，不能由公开 outline 推出。
        · 反编译 CIPPolygon.c 只覆盖了 outline 路径（double→int 用
          “±0.5 后截断”，line 620-640）；filled 的实现函数尚未定位，
          需在 IDA 里按 operator wrapper 反查。
      `interjacent` 的 'border'/'medial_axis' 已复刻（见 F.2）；
      'mixed' 内部实现与文档不符，未复刻。
      `expand_region` 已复刻（见 F.2）。
- [x] **rank_region（2026-11-26）**：`src/region/rank_region.{h,cpp}`。
      Width/Height 规整为奇数且 ≥3（<3→3、偶数→+1）；对平面上每个坐标
      (r,c≥0) 统计以之为中心的窗口内 region 像素数，cnt≥Number 入选
      （Number∈[1,W·H]，越界 HALCON error 1303）；输出含 region 外像素
      （3×3、Number=1 即 Chebyshev 膨胀），坐标裁剪到 ≥0；空 region →
      空。实现为纵向+横向滑窗（整数）。golden
      `tests/data/rank_region_golden.txt`（7 种 region × 15 组参数，105 项
      逐 run 0 差异）。
- [x] **sort_region（部分，2026-11-26）**：`src/region/sort_region.{h,cpp}`。
      6 种点模式（first_point/last_point/upper_left/upper_right/lower_left/
      lower_right）× Order(true/false) × RowOrColumn(row/column)：参考点定义
      逐项探明（HALCON 的 last_point 列键实测用**最后游程的 cb**，不是 ce）；
      空 region 剔除；golden `tests/data/sort_region_golden.txt`（10 region ×
      24 组合逐 run 0 差异，region 集无并列键）。残余：(a) 并列键顺序——
      HALCON 用内部不稳定排序（全等键 n=2..9 的置换不规则），复刻需移植
      HSort。
      2026-11-27：**'character' 模式已实现**（探针
      `_work/rt_probe/gauss_probe/probe_sortchar.cpp`、`probe_sortchar2.cpp`、
      生成器 `gen_sortchar_golden.cpp`）：规则为
        · 'row'：两 region 的**行区间重叠 >= 2 像素**
          （min(row2)-max(row1)+1 >= 2）→ 同一文本行，比较首点 cb；
          否则比较 row1；相等视为相等（稳定排序保持输入顺序）。
        · 'column' 对称：列重叠 >= 2 → 比 row1，否则比 cb。
        · d 扫描验证：3 行高一对 region，d=1 按列（重叠 2）、d>=2 按行；
          9 行 vs 3 行容差 7（正好重叠 2）。
      golden `tests/data/sort_region_character_golden.txt`（8 组布局整体
      平移去重后拼成 32 region × 4 组合，逐 run 0 差异；布局含行内抖动、
      不同字符高度、交错两列、超高 region）。并列键仍受 (a) 限制，
      因此 golden 布局做了整体平移以消除相同 region。
- [x] **interjacent('border' / 'medial_axis')（2026-11-27）**：
      `src/region/interjacent.{h,cpp}`。HALCON 20.11 实测行为（探针
      `_work/rt_probe/gauss_probe/probe_interj*.cpp`）与文档不完全一致：
        · n=1：输出 = boundary(region[0],'inner')（不做 skeleton）；
        · n≥2：只处理**前 n-1 个**输入 region（最后一个被忽略），
          输出 = skeleton(union1(boundary(r_i,'inner')))；实测 n=2/3/4
          的面积分别为 12/24/36（5×5 方块的边界骨架各 12 像素）；
        · 相邻/重叠输入同样按上述规则（不生成分离线）。
        · 'medial_axis' = skeleton(complement(union1(Regions)))，其中
          complement 相对 **128×128 的 full 域** (0,0)-(127,127)；
          与 interjacent 的 4 组探针（n=1/2/3、相邻、重叠）面积与 bbox
          完全一致（88/115/133/98/94）。注意该模式**没有** n-1 现象。
        · 'mixed'（2026-12-03 闭环）：早期实测别人 108 vs HALCON 83，
          疑为内部管线不同；反编译 CIPInterjacent（sub_1827EEC40，
          CIPTransRegs.c:1060-1102）后定位到两个细节：
          ① 与 'border' 一样只处理**前 n-1 个**输入（最后一个忽略）；
          ② cross 结构元按 bbox 中心 (1,1) 对齐当前像素（erosion1 的
             参考点语义），即偏移应为 (-1,0),(0,-1..1),(1,0)。
          管线本身与文档一致：erosion1(cross,iter=1) → union1 →
          complement(128×128 full) → skeleton；n=1 时并集为空，
          输出 = skeleton(full) = 中心 2 像素。
          golden `interjacent_mixed_golden.txt`（7 组固定输入，含
          touch/overlap/dot，逐 run 0 差异）+
          `interjacent_mixed_random_golden.txt`（10 组随机，
          生成器 gen_interj_mixed*.cpp），共 17 项全过。
      golden `tests/data/interjacent_golden.txt`（n=1..4 + 相邻 + 重叠 +
      单点 × border/medial_axis，14 项逐 run 0 差异）+ 2026-11-28 随机对拍
      `interjacent_random_golden.txt`（10 组随机输入 × 2 模式，20 项全过）。
- [x] **expand_region（Mode='image'，2026-11-28）**：
      `src/region/expand_region.{h,cpp}`。语义（探针
      `_work/rt_probe/gauss_probe/probe_expand*.cpp` 逐 run 对拍）：
        · 域 = 所有输入 region ∪ ForbiddenArea 的 [0..maxRow2]×[0..maxCol2]；
        · 每个输出 region 取“域内、不在禁区、与输入 region 的 4 连通 BFS
          距离 ≤ Iterations”的像素；冲突取距离小者，距离相同取**下标小**
          者；BFS 绕不过禁区（墙后像素即使曼哈顿更近也不分配）；
        · Iterations=0 → 原样；负数 HALCON error 1301；
        · Iterations='maximal' → 迭代到收敛（域内全部分配）；
        · 空 region → 空输出，且不参与域计算；
        · Mode='region'：官方文档明确“不扩张，只拆分重叠 region”；
          不重叠时输出=input（已实现，探针 14 组一致）；重叠时抛异常。
          2026-11-28 追加：单步规则「独占部分 ∪ 与独占部分 4 邻接的重叠
          像素（同时邻接多个 region 取小下标），其余重叠像素丢弃」
          能解释 h1..h5 / v1..v3 / c1..c4 全部手工探针（含 c3/c4 的
          中间像素丢弃），但在随机用例 r6（R0=(11..12,8..10)、
          R1=(12..16,5..7)、R2=(8..12,6..8)，4 个重叠像素全被丢弃）
          上失败，说明规则还缺条件，未实现。
          追加探针（probe_expand17/18）进一步表明规则与“重叠形状/方向”
          有关：单像素重叠在 (5,5..7)∪(5,7..9) 归左 region、在
          (5..7,5)∪(7..9,5) 归上 region，但 (11,8..10)∪(8..12,6..8) 的
          单像素重叠（11,8）被**丢弃**；整行重叠 (5..6,5..7)∪(6..9,5..7)
          的 row6 三像素也全部丢弃。即同样的“相邻独占像素各 1 个”结构
          结果不同，说明还依赖 region 的游程/宽高结构，尚未解出。
      golden `tests/data/expand_region_golden.txt`（8 组输入 × 23 个
      CASE，含 maximal 与 region 无重叠用例，逐 run 0 差异）。
      2026-11-28 更新：改为 HALCON 的**全局波前模型**后，固定 23 组 +
      随机 12 组（`tests/data/expand_region_random_golden.txt`）共 35 组
      全部逐 run 一致。模型要点：标签平面 region i→i+1、重叠→-1；
      重叠像素在 'image' 模式**释放为自由像素**（rand6：R1/R3 的 row11
      重叠最终归 R1）；按行优先把所有标注像素入 FIFO；按“下/左/右/上”
      扩散且**先到先得、不覆盖**（rand5 的 (7,5) 并列归更早的波前、
      tie3 的 (5,6) 归第一个 region 都由此解释）。
- [x] **select_shape_std（部分，2026-11-26）**：`src/region/select_shape_std.{h,cpp}`。
      'max_area' 取首个最大面积；'rectangle1' 条件 `100*area/rect > Percent`
      （严格，等号排除；5 种 region × 12 个 Percent 逐 run 0 差异）。
      'rectangle2' 未复刻：HALCON 内部使用的 rect2 在非凸区域上与公开
      smallest_rectangle2 不同（L 形：内部等效面积 386 vs 公开栅格化 361），
      当前抛 invalid_argument。2026-11-28 排查（probe_selstd9/10）：
        · 内部阈值 51.8135% → 等效矩形面积 386（200/386 精确吻合）；
        · 公开 smallest_rectangle2 的 contour 面积 382.598、栅格 361；
          凸包（convex hull）的 rect2 与公开完全相同（382.598），
          XLD border 的 rect2 是 21×21=441，均不是 386；
        · 386 不能写成整数 (2a+1)(2b+1)，说明内部 rect2 的半长与公开
          略有差异（或用了不同的像素中心约定）。
        · 2026-11-28 追加（probe_selstd12/13）：内部面积对 rot0.3/0.6/
          1.2/L 分别为 188/169/168/386，都是**整数**；用“0.5°+1°·k”
          角度网格 + (A+1)(B+1) 的连续面积只命中 L（386.010 vs 386），
          其余为 187.3/167.3/175.0（≠188/169/168）。说明分母是某种
          **整数栅格面积**（随角度/中心变化），网格角度的复现还差
          中心/角度约定，未解出。golden `tests/data/select_shape_std_golden.txt`
      + 2026-11-28 随机对拍 `select_shape_std_random_golden.txt`
      （12 个随机 region × 2 模式 × 6 个 Percent，全过）。
- [x] **partition_rectangle（2026-11-26）**：`src/region/partition.{h,cpp}`。
      逐轴 1.5·Size 规则、n=(int)(extent/Size+0.5)、分界 half-up、空单元
      保留、行优先；golden `tests/data/partition_golden.txt`（6 种 region ×
      23 组尺寸逐 run 0 差异）+ 2026-11-28 随机对拍
      `partition_random_golden.txt`（10 个随机 region，全过）。
- [x] **intensity**：`src/region/intensity.{h,cpp}`。区域∩图像域；
      Mean=Σv/n；Deviation=sqrt(max(0,(Σv²−Σv·Mean)/n))（总体标准差）；
      n=0 → (0,0)；多通道按通道返回。golden 8 个区域（含越界/单点/空集）
      与 HALCON 差 ≤1e-12。

#### F.2.1 性能（2026-11-24 晚，16 线程，median ms/次）

基准：`vision_tests bench`（我们的实现）与
`_work/rt_probe/gauss_probe/probe_bench_sobel`（HALCON，相同输入与迭代）：

| 算子（Size=3 byte） | 256×256 我们 | HALCON | 1024×1024 我们 | HALCON |
|---|---|---|---|---|
| sobel_amp x | 0.020 | 0.063 | 0.100 | 0.369 |
| sobel_amp y | 0.018 | 0.060 | 0.100 | 0.264 |
| sobel_amp sum_abs | 0.019 | 0.053 | 0.100 | 0.072 |
| sobel_amp sum_sqrt | 0.020 | 0.056 | 0.131 | 0.116 |
| sobel_amp thin_sum_abs | 0.028 | 0.100 | 0.225 | 0.802 |
| sobel_amp thin_max_abs | 0.027 | 0.106 | 0.228 | 0.847 |
| intensity full | 0.008 | 0.040 | 0.026 | 0.627 |
| intensity quarter | 0.006 | 0.011 | 0.017 | 0.158 |

（1024² 的 sum_abs 当前 0.100 略慢于 HALCON 的 0.072；其余项目持平或
更快。256² 与 1024² 的 intensity 均因单通道 SIMD 快路径比上一版大幅
下降。）

结论与做法：
- sobel_amp：AVX2 行内核（`_mm256_*`，16 位中间量、packs/packus 饱和；
  sum_sqrt 用 float sqrt + cvttps）+ 融合单遍（x/y/sum_abs/sum_sqrt 不落
  平面）；thin_* 用每线程 3 行环形 gx/gy 缓冲融合 + SIMD 可分 NMS。
- intensity：按类型特化 + 固定分块并行累加（int64/double）。
- `hv::Image` 输出缓冲池（`src/core/buffer_pool.{h,cpp}`）：安装一个
  `cv::MatAllocator`（≥64 KB 按 2 的幂分档复用、上限 64 MB，可用
  `HV_NO_BUFFER_POOL=1` 关闭）。这是 1024² 性能的关键——Windows 大块堆
  释放会解提交，每次新建 1 MB 输出会触发页错误；池化后 1024² 的
  sum_abs 从 0.29 ms 降到 0.077 ms（HALCON 0.072）。
- 现状：两个尺寸上除 1024² 的 sum_abs（0.100 vs 0.072）与 sum_sqrt
  （0.131 vs 0.116）略慢外，其余项目均与 HALCON 持平或更快（1.3×–24×）。

#### F.2.2 真实图基准（2026-11-24，`E:\test\mfif\1\2D-0001.bmp`，9344×7000 灰度）

同一张图（65.4 MPix）上 `vision_tests bench --op file`（我们）与
`probe_bench_file.exe`（HALCON 20.11，默认线程数）对比，median ms/次：

| 算子（Size=3 byte） | 我们 16 线程 | 我们 1 线程 | HALCON |
|---|---|---|---|
| sobel_amp x | 10.20 | 16.30 | 21.46 |
| sobel_amp y | 10.26 | 16.58 | 18.50 |
| sobel_amp sum_abs | 10.58 | 18.34 | 16.96 |
| sobel_amp sum_sqrt | 9.90 | 28.69 | 16.64 |
| sobel_amp thin_sum_abs | 13.08 | 26.49 | 93.67 |
| sobel_amp thin_max_abs | 12.50 | 27.27 | 80.38 |
| intensity 100 矩形（一次调用） | 2.87 | 7.46 | 7.28 |
| intensity 100 矩形（逐个循环） | 4.38 | 7.29 | — |

本轮两项关键优化（golden 全部保持逐值通过）：

1. **sobel_amp 改为可分两阶段 + 每源行只预计算一次**：`d[c]=p[c+1]-p[c-1]`、
   `h[c]=p[c-1]+2p[c]+p[c+1]`（mirror-101），`gx=d(r-1)+2d(r)+d(r+1)`、
   `gy=h(r+1)-h(r-1)`；与逐行 3×3 直算逐值等价，但输入带宽从 3× 降到 1×。
   行缓冲改为**线程本地 scratch**（`thread_local`，不再每任务向池申请
   112 KB），16 线程从 30–37 ms 降到 10–13 ms。
2. **intensity 单通道快路径**：去掉逐像素 `k % channels`，byte 图用
   AVX2（`sad_epu8` 求 Σv、`madd_epi16` 求 Σv²）；新增多区域重载
   `intensity(regions, image)` 一次调用并行处理 100 个矩形，
   65.4 MPix 全覆盖 2.87 ms（HALCON 7.28 ms）。

单线程下除 sum_sqrt（float sqrt 吞吐限制，28.7 vs 16.6）外均与 HALCON
持平或更快；16 线程下全部项目快于 HALCON（1.3×–7.2×）。HALCON 的
`sobel_amp thin_*` 明显未走并行/优化路径。

#### F.2.3 sobel_amp sum_sqrt 的 pmaddwd 优化（2026-12-02）

byte sum_sqrt 的 AVX2 内核改为用 `vpmaddwd` 精确计算每像素 gx²+gy²：
`unpacklo/hi_epi16(gx,gy)` 交错后 `madd_epi16` 得到 int32 平方和，
再 `cvtepi32_ps`+`sqrt_ps`。替换原来的 4 次 int16→int32→float 转换
+4 次 float 乘法；`packs_epi32` 后的 128 位 lane 顺序恰好是像素顺序，
去掉了一次 `permute4x64`。
- 单线程 1024² sum_sqrt：**0.497 ms → 0.36 ms（-27%）**；
  x 路径保持 0.22 ms。
- 16 线程 1024² sum_sqrt：0.131 → 0.123 ms（机器噪声 ±10%）。
- 65.4 MPix 真实图（16 线程）sum_sqrt ≈10.0–10.7 ms（HALCON 16.6）。
- 全部 sobel_amp golden（byte/int2/uint2/real × 6 FilterType × Size）
  与全量回归保持通过（1435 PASS）。
### G. edges_sub_pix('sobel') facet 链化闭环（2026-11-29）

**结论：plain 'sobel' 的 facet 路径已逐链闭环。** 12×12 BLOB 上
`edges_sub_pix('sobel',1,20,40)` 输出 20 条链 / 68 点，与 HALCON
`esf2_out.txt` 逐链逐点一致（float32 点坐标 ≤1e-6），STEP sobel
12 点与全部既有 golden 不回归。

关键证据（探针均在 `_work/rt_probe/gauss_probe/`，仓库只收录 golden）：

- **链参数**：`probe_chain_bp2` 取 0xEC7660 入口的 20 个参数，确认
  a4=amp、a5/a6=方向 (o2,o3)、a7/a8=亚像素 row/col；`bp_plane4..8`
  与 `work_01_out0..4` 对齐。
- **记录/连接**：`probe_conn` 在 0xEC98C0 记录每次连接的 owner 链、
  精确 row 匹配下标或最近点下标、当前链序号；`probe_splice2` 在
  0xEC97C5 记录复制点（4 次）；`bp2.txt` 的 12 条 24 字节记录
  {mainChain, attachChain, index, row, col, flag}。
- **owner 语义**：`probe_owner` 在每次 append（0xEC8E97）打印
  owner 数组值，确认 owner=链序号+1；种子自身置 owner，并以
  T4[base(seed)] 标记邻域（amp>Low 且 |Δθ|<π/6）；未占用点 append
  后置 owner。
- **行走轨迹**：`trace2.txt` 记录 52 步的 end/remap 方向码/像素序号，
  与离线模型逐步一致。
- **终点求解**：`probe_facet_in2` 在 0xEA8F40（本机实际走非 AVX 路径）
  入口取 a2[0..4] 的 5 个输入平面（Ir, Ic, p2, p3, p4），与自算
  float32 3×3 值逐值一致（内部像素）；输出方向由

      t = 0.5*(p4-p2)/p3, r = sign(t)*(sqrt(1+t²)-|t|)
      A = p2-p3r, B = p4+p3r, mask = |A|>|B|
      (o2,o3) = mask ? (1,-r) : (r,1)

  给出，与 HALCON 输出平面夹角在 55 个有效像素上 ≤1 ULP。此前用
  特征向量直接归一化会在角链的精确并列处（如 seed (8,3) 的 (8,4)
  vs (7,3)）反向，导致 20 条链中有 3 条切分不同。

实现：

- `src/filter/facet_chain.{h,cpp}`：新增 `buildFacetChains`。完整复刻
  HQSort 选种（0x7F8610，按 double amp 降序的显式栈快排）、40 条
  记录（region 内缩 2px）、T8/T4 表、remap、float32 代价（距离+折角差，
  严格 <）、owner 标记、端点连接（row 全等→记录；否则复制最近点；
  k==0 或 k==len-1 不写记录）、两臂反转拼接，最后调用
  `sliceFacetChainsByRecords` 切分。
- `src/filter/edges_sub_pix.cpp`：sobel 分支改为计算 5 个 float32 平面
  （方向用上面的半角闭式），调用 `buildFacetChains`，不再使用
  `genContoursSkeletonXld`。
- 新增 golden：
  - `tests/data/facet_walk_blob_golden.txt`：HALCON 的 5 个平面 +
    esf2 的 20 条链（(col,row)）。
  - 测试 `facet_chain.walk.*`（平面→20 链，≤1e-6）、
    `edges_sub_pix.blob.sobel.*`（输入图→20 链，≤1e-6）。
  - `facet_chain.slice.*` 保留（记录切分组件）。

**仍待**：facet worker 的 row/col 位置在图像最外 1px 的卷积边界值
（HALCON 的 amp 平面在 border 为 0，自算 reflect-101 非 0）尚有
≤3.3 的输入平面差；对 BLOB/STEP 的点坐标无影响（≤1e-6），但为通用
图像逐位一致，后续按 sub_181067680 的 region 边界规则补齐。

> 2026-12-02 更正：直接用 shen 的 facet 平面 dump（`shen_hook_plane_*`）
> 在图像边界验证——(0,5) 处 5 个平面与 **reflect-101** 的计算逐值一致
> （diff 0），而零边界会给 Ir=9.39（diff 18.8）。因此 facet 平面的
> 边界规则就是 reflect-101，本实现正确；上文“border=0”的顾虑不适用于
> 平面计算（应指 amp 平面自身的填充）。

#### G.2 sobel_fast 开链方向（2026-11-29）

HALCON 的 fast 路径（sobel_fast）方向不是“梯度在右”，而是
HRLSeg/HXLDGenCont 对细化区域的**固有遍历方向**。证据：
`check_fast_dir`（链接 vision_core）对 `edges_rand_golden.txt` 的
18 条 sobel_fast 开链比较——不按梯度反转时 **18/18 同向**；按梯度
反转会使其中的 5 条反向（闭合 BLOB 链不受影响）。
因此 `edges_sub_pix.cpp` 中 fast 路径不再反转，随机 golden 改为
**逐点逐序**断言（≤2e-6）；shen/facet 路径仍保留梯度方向约定。

#### G.3 其余精确滤波的入口与残差（2026-11-29 探针结论）

`probe_ipedges` 在 IPEdges（RVA 0x1444600）入口打印参数，确认
`edges_sub_pix` 的精确滤波映射：

| Filter | IPEdges a4 | a10 | 内部实现 |
|---|---|---|---|
| sobel | （不调用 IPEdges） | — | IPEdgesFacet 直接用 Sobel amp |
| shen | 3 | 0 | IPFFVShSFilter → 标量 sub_181895F00 |
| deriche1 | 1 | 0 | IPFFVDSFilter(mode=1) → 标量 sub_181864760 |
| deriche2 | 2 | 0 | IPFFVDSFilter(mode=0) → 标量 sub_181864760 |
| lanser1 | 1 | 1 | 同 deriche1 + Lanser 标志 a10=1 |
| lanser2 | 2 | 1 | 同 deriche2 + Lanser 标志 a10=1 |
| canny | （无 IPEdges 调用） | — | 另一条 gauss 导数路径，未定位 |

- **链路 amp**：`probe_amp64`（64×64 AMP_INPUT，deriche2 α=0.5）
  在 0xEC7660 入口导出 a4 平面；与自算 `hypot(gx,gy)`（float32）在
  174 个链点上的差 max=0.063、mean=0.014，而 `hi·sec(deg)` 的差
  更大（blob 上 0.165）。**结论：内部 DS 滤波的 amp 是
  `sqrt(gx²+gy²)` 的 float32 结果，不是整数度 sec 表。**
- 残差 0.01–0.06（相对 ~2e-4）来自内部 gx/gy 与 `deriche2Amplitude`
  的导数轴递推差；与离边界距离无关（dist 0–24 均在 0.01–0.05），
  说明主要是导数轴递推本身而不是 prologue。
- 结构差：用未取整 amp 跑离线 facet 链（sim_der2_pre）得到 9 条原始链
  （HALCON 5 条：1 条 13 点环 + 4 条 3 点角链），多出 4 条 2 点链与
  环上 2 点。下一步需用 `probe_owner` 式探针对 deriche2 的 owner/
  种子序列逐事件对齐，并用精确 amp 消除近并列。
- 运行时路径：本机 CPU 掩码 `qword_183DA4D40 & 0x9D97FF == 1`，
  所有滤波/facet worker 均走标量实现（ShS=0x1895F00、DS=0x1864760、
  facet=0xEA8F40），AVX 版不执行。

#### G.4 deriche2 facet 链语义的最终修正（2026-11-29）

用 `probe_sort`（0xEC7B57，HQSort 返回后 dump 24 字节记录）、
`probe_seeds`（0xEC7D9B，种子行/列）、`probe_mark`（0xEC89C0，每步
T4 标记码）、`probe_initmark`（0xEC8360）逐事件核对 deriche2 BLOB，
解出并修正了 4 处链语义：

1. **标量 HQSort（0x7F96E0）的 median-of-3 是三次比较交换**。
   我们原先按 AVX 版（0x7F8660）实现两次，sobel 的 40 条记录恰好一致，
   但 deriche2 的 24 条记录在相等幅值组上排列不同
   （HALCON：`(7,7),(4,7),(4,4),(7,4)`）。加入第三次
   `if (mid>lo) swap(mid,lo)` 后两者都逐项一致。
   facet_chain.cpp / lines_gauss.cpp 已同步。
2. **T4 标记在 append 与 owner 检查之前**（0xEC89C0 在 0xEC8CD0 前）。
   deriche2 环链在最后一步 p=(8,6) code=2 标记 (7,6)；旧顺序（append
   后再标记、且 owned 时不标记）漏掉 (7,6)，导致多出一个种子/链。
3. **臂 1 回到种子即闭环，HALCON 不再走臂 2**（0xECAF6D 置 r14d=2）。
   旧实现继续走臂 2，环链 13 点变 15 点。
4. **记录的幅值门限是 High**：deriche2 的 24 条记录恰为
   `amp>=High(40)`；amp≈39.84 的 8 个有效 facet 像素只参与行走，
   不作为种子（sobel 的 40 条记录最小 amp=46，两种门限同结果）。

验证：deriche2 α=1 的 BLOB 上，用 float32 `hypot(gx,gy)` 作 amp +
上述修正后，离线模型得到与 HALCON 完全相同的 5 个种子
`(7,7),(8,3),(3,3),(3,8),(8,8)` 和 5 条原始链；13 点环链逐点一致。

**残余（唯一阻塞）**：内部 DS 滤波的 gx/gy 与我们的双精度递推相差
~2e-4 相对量，导致对称像素的 facet 位置不同——例如 (8,3) 我们得到
精确 (8.0000,3.0000)，HALCON 为 (7.9909,2.9910)。种子 (8,3) 臂 2 的
(8,2)/(9,3) 候选因此从并列变成 (9,3) 胜出，角链第 3 点不同。
需要按 HALCON 的 float32 递推/操作顺序复刻内部 DS 滤波（与 mean 的
P25/P50 残差同源），才能逐点闭环 deriche2/shen/canny/lanser。

#### G.5 内部 DS 滤波（byte 路径）与公开 real 路径的差异（2026-11-29 下半场）

新探针 `probe_edges_real`：对 64×64 AMP_INPUT 用 **real 输入** 调
`edges_image('deriche2',0.5)`，导出 real 幅值（HALCON 输出类型随输入）。
结论：

- **公开 real 路径**：HALCON real amp 与自算 `hypot(gx,gy)`（float32）
  在全部 **4096/4096** 像素上差 ≤1e-5（max 9e-6）。说明
  `deriche2Amplitude` 的递推/幅值合成对 real 输入是逐位正确的，
  且合成就是 `sqrt(gx²+gy²)`（不是整数度 sec 表）。
- **内部 byte 路径**：`edges_sub_pix('deriche2')` 链路 a4 平面
  （byte 输入）与该 hypot 在 169 个链点上差 **mean 0.014 / max 0.063**，
  相对误差按边角增大（0–10° mean −1e-5，40–50° mean +1.3e-4，
  散布 ±1e-3）。即 byte 输入走的是另一条 byte 专用 DS 实现
  （`IPFFVDSFilter` 的 byte 分支 / `sub_181864760` 内的
  int16 读写路径），其导数与 real 路径相差 ~1e-3。
- 已排除：`rsqrtps` 近似（hypot 与 H 的差远大于 rsqrt 误差）、
  整数度 sec 表、CD byte 表（45°=4/3，量级差 30%）。
- 影响：这些 ~1e-3 的导数差使对称像素的 facet 位置差 ~0.01 px
  （(8,3)：(8.0000,3.0000) vs (7.9909,2.9910)），在角链的并列候选处
  翻转决策。链语义本身已与 HALCON 一致（§G.4）。

**下一步**：按 `sub_181864760` 的 byte 分支（int16 图像读取、递推
精度/舍入）复刻 byte DS 滤波，用 `der2_64_plane4/7/8`（链路 planes）
作为 float 级 golden，把 169 个链点的 amp 差压到 ≤1e-5；随后
deriche1/deriche2/lanser1/2 可直接接入 facet 链。shen 的 ShS 过滤器
需同法处理（scalar sub_181895F00）。

#### G.6 内部 byte AmpPhi 的精确获取与 golden（2026-11-29 晚）

用 `probe_ipedges_call` **直接调用导出的 IPEdges**（RVA 0x1444600）：
- 构造 byte 图像对象（HImage.Key() → +24 数组 → 通道 → hdr：type@0、
  data@8、w@32、h@36）与非 XL 的 RL 区域（nRuns@+4、runs@+0x118、
  6 字节 {row,cb,ce}）；
- a12/a13 为 64 字节平面描述符（type=4、data@+8、w@+32、h@+36）；
- **a11=1** → 只跑滤波器，输出 **gx/gy**；**a11=0** → 跑 AmpPhi，
  输出 **amp**（filter=2、type=2=byte、alpha=0.5、low/high=-1）。
- 结果 1：`a11=0` 的 amp 平面与 `edges_sub_pix('deriche2')` 链路 a4
  在 169 个链点上**逐位相同**（diff=0）——链路 amp 就是
  **IPFBVDEAmpPhi（byte 版）** 的输出。
- 结果 2：`a11=1` 的 gx/gy 与自算 `deriche2DerivAxis`（double→float32）
  在全部 4096 像素上差 ≤9.2e-6、mean ~5e-7 → **导数递推已逐位正确**。
- 结果 3：byte amp **不是** `sqrt(gx²+gy²)`：amp/hi 与精确
  `sqrt(1+r²)` 的差在 r 上散布 ±2e-3，且**不是 r 的单值函数**
  （相同 r 的像素 t 差可达 1.35e-3）；对 x=r² 的任何多项式拟合残差
  饱和在 3.7e-4。说明逐像素合成还依赖 hi/lo 的具体值（查表/近似），
  不是简单比值表。
- 反编译线索：标量 `sub_18183AA40`（IPFBVDEAmpPhi 的标量分支）在
  入口用 `atan`（sub_182E7A150）+ tan 加法公式预生成 0..135° 的
  sec 类表（偏移 +8/+368/+728，1° 步长），逐像素部分待解码。

golden：`tests/data/deriche2_byte_amp_golden.txt`（64×64 byte 输入 +
HALCON 内部 float32 GX/GY + byte AmpPhi 的 AMP 平面，4096 点）。
下一步：解码 `sub_18183AA40` 的逐像素查表/插值（含 hi/lo 依赖），
用该 golden 做到 AMP 逐位一致；之后 deriche1/lanser1/2、shen 同法。

#### G.7 AmpPhi 公式/系数表与 deriche1/2、lanser1/2 的接入（2026-11-29 夜）

**AmpPhi 幅值合成（已闭环）**。反编译 `IPRecFilter.c` 的标量 worker
（deriche2 族 `sub_181836BC0`，deriche1 族同式）逐像素：
```
if (|gx| >= 0.01 || |gy| >= 0.01)
    φ = atan2(gx, gy); φ < 0 → φ += π           // 折到 [0,π]
    idx = trunc(φ·1000)
    amp = |(π/4 <= φ <= 3π/4 ? gx : gy) · tab[idx]|   // float32 存储
else amp = 0
```
- 系数表 `tab` 由 `sub_1818383A0` 生成：3143 项，角度 `a=i·π/3142`
  （**不是** i/1000），`tab[i] = a<π/4 ? 1/cos a : a≤3π/4 ? 1/sin a
  : −1/cos a`。该闭式生成值与直接调用初始化函数 dump 的
  `amp_table_0.txt` 在 0..3141 **逐位相同**（3142 从未写入）。
- `a7`（lanser 标志）选择第二张表 `amp_table_1.txt`，已导出为
  `src/filter/amp_phi_lanser_table.inc`（3143 项 float32）。
- 验收：`tests/data/deriche2_byte_amp_golden.txt` 的 AMP 平面，用
  HALCON 内部 float32 GX/GY 重放 → 3552/4096 逐位、其余 ≤1 ulp
  （残差来自 worker 的 gy 是双精度状态差 v152，而 GX/GY 平面是
  float32 截断）；端到端（自算 double 梯度）最大绝对差 1.14e-5。
  `tests/region_test.cpp` 的 `deriche2ByteAmpGoldenTest` 覆盖两者。

**deriche2/lanser2 接入 facet 链**。`IPEdgesSubPix` 对 filter=2 走
`IPFFVDEAmpPhi` → 同一 facet 模型（`sub_181067680` + `sub_180EA8F40`
+ `sub_180EC7660`）。`smooth_image.cpp` 新增 `ampPhiFromGradients`
（两表可选），`deriche2Amplitude(..., internalByteCorrect)`
改用该式；`edges_sub_pix` 对 deriche2/lanser2 以该 amp 走 facet 分支。
- BLOB：deriche2 **8 链/28 点**，逐点最大距离 **1.16e-5**；
  lanser2 **9 链/29 点**，**3.73e-5**（`der2_lanser2_blob_edges_golden.txt`）。
- STEP：deriche2 1.14e-3（沿边的切向误差）、lanser2 4.39e-4。

**deriche1/lanser1**。新实现 `deriche1Gradients/deriche1Amplitude`：
平滑核 `s[k]=(1+α|k|)E^{|k|}`（`deriche1Line`），导数核
`h[k]=kE^{|k|}`（奇对称，`W/V` 两向递推 + 镜像初值）。幅值用同一
AmpPhi 合成（deriche1=tab0、lanser1=lanser 表）。
- STEP：deriche1/lanser1 均 4.6e-5（此前 5e-3 量级）。
- BLOB：deriche1 **1 链/21 点**，绝大多数点 ≤0.003 px；**对角步进
  的 8 个中点**与 HALCON 的 IPThinning 角点仍差 ~0.23 px（L1 0.31），
  与 shen 的同类残差一致（中点插入规则）。lanser1 仍 21 点 vs
  HALCON 17 点（链分裂未复刻），仅记录不作为断言。
- 公开 `edges_image('lanser1')` 与 `'deriche1'` 的 amp 在 alpha=0.5
  完全相同（HALCON 公开 API 不区分 lanser），因此不能用作内部
  lanser1 的 golden。

**探针修正（重要）**：`probe_ipedges_blob.cpp` 原先对纯数字输入行
误用 `line+10`（为 `AMP_INPUT ` 前缀设计），导致 12×12 的探针输出
错位；修正后 12×12 的 STEP/BLOB 内部 amp 与公开 amp 逐点一致
（≤0.05），此前的“双峰”/“排列不同”结论作废。

**对角角点（2026-11-30 已解，deriche1）**：HALCON 的 deriche1 链
是**阈值/NMS 掩膜的 20 个像素**按 4 连通环走一圈（gold 的角点
(4.1457,3.3136) 恰为角像素 (4,3) 的 facet 位置）。我们的骨架走线
在对角步进处跳过 L 角像素；改为插入**幅值较大的 L 角候选像素**的
facet 位置后，deriche1 BLOB 21 点与 gold 逐点最大距离 3.3e-3
（此前 0.31）。lanser1 的 gold 是同一掩膜的 16 像素对角路径
（不含 4 个内角像素），我们的走线（13 像素）不同，仍以中点插值
保持轮廓连续，记录不验收。

**lanser1 链走线（2026-11-30 已解）**：掩膜是同一个 20 像素的
4 连通环。HALCON 的 deriche1 输出全部 20 像素；lanser1 跳过 4 个
“内角”像素（两个 4 邻域互为对角，且比两邻域更靠近环质心），得 16
像素。`edges_sub_pix` 对 deriche1/lanser1 在掩膜是单一 4 连通闭合环
时按环序直接输出（逐像素取 facet 位置），BLOB 分别为 21 点
（maxd 3.3e-3）与 17 点（7.8e-3）；非环掩膜（如 STEP）仍走通用
骨架路径。

**剩余**：① 内部 double 递推的运算顺序与 HALCON 有 ~1e-8 相对差，
使 float32 amp 有 ~13% 落 1 ulp（不影响链）；② shen 的内部 ShS 幅值
（其 BLOB 沿边切向 ~0.14 px 残差来自幅值近似；amp 合成疑似
`hi·sec(deg)` 且 gx/gy 两支的度数取整不同，未完全解出）。

#### G.8 随机噪声图上的残差（2026-11-30）

新增 `tests/data/edges_rand2_golden.txt`（gen_edges_rand2：16×16
阶跃+噪声 × {sobel,deriche2,lanser2,deriche1,lanser1} × 4，alpha=1、
Low=20、High=40）与 `edgesSubPixRand2GoldenTest`：

- **deriche2 / lanser2**：4/4 例链数、点数一致；点集最大距离
  1.4e-2～3.5e-2 px（BLOB 对称边缘上为 1e-5）。残差来自幅值/梯度
  的 ~1e-5 绝对差在噪声边缘的局部曲率处放大。
- **sobel**：3/4 例链数/点数一致、点差 ~0.02～0.03；第 0 例
  HALCON 3 链/28 点 vs 本实现 2 链/22 点——缺少 row≈10.4、col 10..15
  的低对比水平段（amp≈30 < High=40，无种子，只能由交叉点处的
  facet 行走连出；本实现的行走在该交叉点未连到右半段）。
  说明 `buildFacetChains` 的行走/端点连接在**交叉点 + 无种子低对比
  边**的组合上仍有差异；BLOB 的简单闭环 golden 覆盖不到该情形。
- **deriche1 / lanser1**：HRLSeg/HRLAppend 的段级链分裂未复刻，
  噪声图上 HALCON 1 链/16 点 vs 本实现 1～5 链/14～20 点；
  BLOB 的闭合环路径（20/16 像素）已逐点对齐。

测试策略：deriche2/lanser2 断言结构 + 点差（≤5e-2）；其余仅打印。
下一步（按优先级）：① facet 行走在交叉点/无种子边的连接语义；
② deriche1/lanser1 的 HRLSeg 段级分裂；③ shen 的 ShS 幅值。

#### G.9 facet 平面来源的交叉验证（2026-11-30 夜）

用 `probe_chain_case0`（INT3+VEH hook `sub_180EC7660`）对
`edges_rand2_golden.txt` 的 case0（16×16 sobel）取到 HALCON 的
输入平面与原始链：
- HALCON 输出 **3 条原始链/0 连接记录**：竖直 16 点（col 7.50）、
  水平左 6 点（col 0..4.99）、水平右 6 点（col 15..10.01）；本实现
  只有前两条（缺水平右段）。
- 平面逐像素对照（`HV_FACET_PLANES` 导出我们的平面）：
  - plane5≈dirU、plane6≈dirV、plane7=row、plane8=col 的数值格式与
    我们一致；
  - **HALCON 的 valid/dir/row/col 覆盖两列（col 7 与 8）全部 16 行**
    （2 像素宽的带），我们的 Hessian+Newton 只保留 1 像素宽的脊线；
    水平段（row 10/11）HALCON 也给了 row/col，但 valid 平面
    （a4 指向的结构，未能解码）另有一份；
  - 额外两个平面（plane9/10）在竖直边为 ±50、水平边为 ±14～16，
    是带符号的分量，不是 amp；amp 疑似由调用方另算并把**种子列表**
    经 a4 传入链构建器（a4 的结构里可见 98.5/102.0 等数值）。
- 结论：`buildFacetChains` 的行走语义在 BLOB 上已逐点对齐，但
  **sobel facet 平面的 valid/位置生成**在噪声图上与 HALCON 不同
  （2 像素带 vs 1 像素脊），导致种子集合不同、缺链。deriche2/
  lanser2 的链数与点数在 4/4 例上一致、点差 ~3e-2，说明平面生成
  对 deriche2 已足够接近，但仍有精度残差。
- 下一步（若要闭环）：复刻 IPEdgesFacet 的平面生成
  （sub_181067680 的 5 平面在 uint2 amp 上的计算、valid 定义、
  以及调用方的种子列表构造），而不是我们当前的 Hessian 脊线近似。

#### G.10 facet 链化三处语义修正 + 五滤波噪声图闭环（2026-12-01）

用 `probe_chain_case0`（hook 7660，16×16 噪声阶跃）与
`probe_sort_case0/probe_sort_step`（hook HQSort）逐项对照后修正
`facet_chain.cpp`/`edges_sub_pix.cpp`：

1. **facet 亚像素接受阈值 = 0.6（不是 0.5）**。case0 的 HALCON 输入
   平面里被清零的像素与 |t·a|/|t·b|>0.6 完全一致（接受最大 0.5894、
   拒绝最小 0.6149）；旧 0.5 会漏掉整列 col7（2 像素宽边带的另一列），
   种子集合因此不同。
2. **种子按 facet 有效像素的 8 连通分量分别生成**（HALCON 每个分量
   调用一次 7660）。记录 = 分量内 amp>=High、行优先，HQSort 降序。
   证据：STEP 记录 24（12 行×2 列，含首末行，**无 [2,h-3] 内缩**）；
   case0 第一分量 32 个竖直种子，水平弱边在另外的分量里成为独立链；
   BLOB 主分量 48 像素中 amp>=40 的 40 个记录。旧内缩会排除 case0
   右半水平段的种子 (10,14)，缺整条链。
3. **开链端点退出前仍做一次 T4 标记**：否则 STEP 的端点旁像素
   (11,6) 会成为新种子，产生多余的 2 点链（HALCON STEP 原始链 1 条/
   12 点、0 记录；本实现曾 2 条）。

**结果（随机噪声图 edges_rand2_golden.txt，5 滤波 + canny × 4）**：
- sobel / deriche2 / lanser2：4/4 例链数、点数一致，点差 **≤6e-6**；
- deriche1 / lanser1：4/4 例 1 链/16 点一致，点差 **≤2e-4**；
- canny：仍为近似（3–6 链 vs 1 链），仅记录。
BLOB/STEP 的原有 golden 全部保持（sobel 20/68、deriche2 8/28、
deriche1 21 点〈3.3e-3〉、lanser1 17 点〈7.8e-3〉、lanser2 9/29）。

**deriche1/lanser1 路径修正**：probe_chain_bp2_d1 证明其 BLOB 也调用
7660（5 链槽/3 记录/最终 1 条 21 点闭合链）。实现改为：
- 有效掩膜是单一 4 连通闭合环时，用环序路径（BLOB 的 20/16 像素，
  逐点 3.3e-3/7.8e-3）；
- 否则（STEP、噪声图的开放边）改用同一 facet 管线，幅值
  `deriche1Amplitude`，链点按 `reverseOrder` 反转（STEP 行序 0..11）。

#### G.11 canny 与 mshen 的现状（2026-12-01 续）

- **canny**：CIPEdgeSub 的 Filter 映射为 `'canny'→4`（首字符 'm'
  标志 v9 对 mshen/mshen_junctions 生效）。hook（probe_chain_case5_canny）
  证明 canny 也走 7660：HALCON 对 16×16 噪声图输出 1 链/16 点/0 记录。
  本实现改为 **gauss(alpha) 平滑 → Sobel÷4 → facet 链**（此前忘了 ÷4，
  幅值 4 倍导致弱边全部成链）。结果：随机图 4/4 结构一致（1 链/16 点），
  点差 1.6–3.2e-2 px。剩余差异来自 HALCON 的 canny 使用 Gaussian 导数
  （derivate_gauss 的幅值尺度/边界）而非 Sobel；用 derivate_gauss 的
  试用版因幅值归一化不同（种子全灭）未通过，暂保持 Sobel 版。
- **mshen**：`if (*Str=='m') { v9=1; Str++ }` → mshen = shen + v9=1，
  IPEdges(a10=1) 的探针显示 **gx/gy 与 shen 完全相同，仅幅值不同**。
  幅值比 amp_m/amp_s 随量化方向角成阶梯（0.011/档），拟合
  `amp_m = amp_s·(1 + sin(2·atan(idx/64))/3)`，残差 mean 0.7%/p95 2%；
  随机图 3/4 例 3 链/28 点一致（1 例 27 点），点差 2.6–6.9e-2。
  未解：mshen 的幅值表（T_m[deg] 与 sec(deg)·(1+sin2deg/3) 相差
  ≤1.2%，且在高角度呈系统偏差）。
- 测试：`edges_rand2_golden.txt` 扩到 7 滤波 × 4（sobel/deriche2/
  lanser2/deriche1/lanser1/mshen/canny）；前五类断言（容差 2e-5～
  3e-4），canny/mshen 仅记录。

#### G.12 合并模式（uint2 路径）与 shen/mshen/canny 闭环（2026-12-01 续）

**关键发现（hook 7660 对照）**：连接记录有两种语义，由调用路径决定：
- **float amp 路径**（sobel/deriche2/lanser2/canny）：记录的 flag=1，
  最终链 = 按记录**切分**原始链，attach 短链也单独输出
  （probe_chain_bp2_d2：deriche2 BLOB 5 链/3 记录 → 8 链；sobel →
  20 链）。
- **uint2 amp 路径**（shen/deriche1/lanser1）：记录 flag=0，最终链 =
  **主链原样**，attach 短链并入主链、不再输出
  （probe_chain_bp2_shen：5 链槽/4 记录/21 点；probe_chain_bp2_d1：
  5 链槽/3 记录/21 点）。
实现：`FacetChainResult` 新增 `merged`（去掉 attachChain 后的原始链），
`runFacet(..., mergeAttach)` 选择 `merged` 或 `sliced`；shen 与
deriche1/lanser1 的开放边用合并模式。

**结果**：
- **shen**：BLOB 由 mask 近似的 0.14 px 改善到 **0.0107 px**
  （链=HALCON 的 21 点主环），随机图 4/4 结构一致（1 链/16 点，
  ≤2e-2），STEP 1e-6；BLOB 容差收紧到 0.05。
- **mshen**：随机图 4/4 结构一致（3 链/28 点），点差 ≤6.9e-2
  （修正幅值拟合式残差）；STEP 1e-6。
- **canny**：随机图 4/4 结构一致（1 链/16 点），点差 ≤3.2e-2。
- `edges_rand2_golden.txt` 的 7 类滤波全部纳入断言（容差
  2e-5～1e-1）。

**剩余**：shen/canny/mshen 的亚像素残差都由幅值模型近似造成
（shen 的整度 sec 表、canny 的 Gaussian 导数、mshen 的修正表）；
若要把它们也压到 1e-5，需要 dump 对应的内部幅值表/滤波器。

#### G.13 canny 幅值定位（2026-12-01 续，闭环）

`edges_image('canny')` 的幅值不是 Sobel，而是
**2·hypot(derivate_gauss('x'), ('y'); sigma = Alpha)**：
- derivate_gauss 的单位阶跃峰值是 Δ/2，×2 后恰为 Δ（与 HALCON canny
  amp 的峰值=Δ 一致）；
- 随机噪声图 ×4（sigma=1）：σ×2 时 4/4 例链数/点数一致、点差
  **1.0e-6～5.7e-5**；×1 幅值不足（无种子）、×4 或 σ=1.2/1.5 时
  弱边误种子/位置偏移；
- STEP 仍 0 误差。`edgesSubPix` 的 canny 分支已改为该式（不再用
  gauss+Sobel 近似），随机图容差收到 1e-4。

#### G.14 shen/mshen 幅值合成的精确解码（2026-12-01 夜）

反汇编 + hook `IPShCorrection`（RVA 0x1878840）与 shen worker
`sub_18187E5C0`，得到 sh 幅值的精确公式：
- `IPShCorrection(table, flag)` 生成 **181 项 double 表** `T[deg]`
  （flag=0 shen / flag=1 mshen）：
    · shen：`T[d] = 1/max(|cos d|,|sin d|)`（T45=√2、T90=1、T135=√2、
      T180=0 哨兵），与 alpha 无关（α=0.5/1/1.5/2 表相同）；
    · mshen：`T45=1.870863`，其余值已用 probe dump
      （`shcorr_mshen_0.txt`，181 项），与 alpha 无关。
- 逐像素（worker 常数 0.5/2.15/7.12/95.5/64/8）：
    · 分量 `x0=gy`（导数状态和）、`x1=gx`（输入平面）；
    · `|x0|<0.5` → `amp=|x1|`；
    · `r=x1/x0`；`deg = r>=0 ? A(r) : 180-A(-r)`，其中
      `A(r)= atan表[int(r*64)]/64`（r≤2.15）、`atan表[int(r*8)]/8`
      （r≤7.12）、`atan表[int(r)]`（r≤95.5）、否则 90；
    · `deg==180` → `amp=|x0|`（T[0]=1）；
    · 否则 `comp=(46≤deg≤134)?x1:x0`，`amp=|comp·T[deg]|`。
- 验收：用 probe 的 float32 gx/gy 重放，shen **144/144 逐值一致**
  （max 5.9e-6），mshen 4003/4096（失配集中在 |gx| 很小的像素，
  与 float32 r 在查表边界的抖动一致）。
- **未采用**的原因：我们的 shen gx/gy 与 HALCON 内部 double 差
  ~1e-4 相对，查表量化的 sec 会在角度边界放大成 sec 跳变，实测
  BLOB shen 点差 (hypot 0.0107 / 公式 0.0181/0.0246) —— 直接公式反而
  更差。保持 hypot 作为 shen 幅值（更鲁棒），mshen 仍用
  `1+sin(2deg)/3` 拟合（结构 4/4、点差 ≤7e-2）。
- 若要把 shen/mshen 压到 1e-5，需先把 ShS 滤波的 gx/gy 做到与 HALCON
  内部 double 一致（prologue/递推逐位），本节的幅值公式已就绪。

#### G.15 connection 的 max_connection（2026-12-01 夜，闭环）

`set_system('max_connection', N)`（默认 0=全部）：N>0 时 connection 只
返回**行优先连接顺序的前 N 个分量**（不按面积筛选）。探针
`probe_maxconn`（4 个分量 A(0,0..1 两行,面积4)/B(3,5..6)/C(5..6,0)/
D(8,9)，面积 4/2/2/1）：mc=1→A；mc=2→A,B；mc=3→A,B,C；mc≥4→全部。
实现：`hv::connection(region, connectivity=8, maxConnection=0)`；
测试 `region_ops.max_connection.{all,1,2,3,more_than_count}`。

#### G.16 shen/mshen 幅值与 ShS 递推落地（2026-12-01 夜，闭环）

- **关键更正**：`edges_sub_pix('shen')` 送进 facet 的幅值是
  **未量化的 float32**（内部 IPEdges 的 float 输出）；`edges_image('shen')`
  的公开 Amp 才是 uint2。此前按 uint2 取整（floor(x+0.5)）是随机图
  0.01–0.03 px 偏差的主因。探针 `probe_hook_planes_shen`（hook
  sub_181067680）直接 dump 了 HALCON 的 facet 输入 amp 平面
  （`shen_facet_input_amp.txt`，16×16 阶跃+噪声、α=1）。
- **ShS/ShE 递推**：平滑轴 `y=s0(f+b-x)`、导数轴 `y=a-c`，
  `E=exp(-α)`，prologue 截断 `floor(9.21034/α)`，reflect-101 镜像。
  用 double 递推即可（float32 全量递推反而更差：mshen 案例
  2.6e-6→7.6e-3）。输出按 float32 取整（HALCON 平面是 float）。
- **幅值**：按 G.14 的 IPShEAmpPhi 公式落地为 `shsAmplitude`
  （`x0=gy`、`x1=gx`，`|x0|<0.5 → |x1|`，三张 atan 表按 int 截断，
  `comp=(46≤deg≤134)?x1:x0`，mshen 用 `kShMshenTable`）。与 facet
  amp 平面逐像素对比：256 像素中 242 个 ≤1e-5，仅边框 14 个失配
  （|amp| 多 <10；最大 0.045 在 (14,8)，来自递推 prologue）。
- **验收**（全部测试通过，容差已收紧）：
  · STEP shen/mshen 点差 3.8e-6；
  · BLOB shen 1 链/21 点，对齐后 2e-6；
  · 随机 shen 4 例 ≤4.8e-4；rand2 的 mshen 4 例 ≤6.8e-3
    （1.0e-5 / 4.5e-4 / 2.6e-6 / 6.8e-3）。
  · 测试容差：subpix STEP shen/mshen 1e-5、BLOB ring 1e-5、
    随机 shen 1e-3、rand2 mshen 1e-2。
- **残余**（已被 G.17 取代）：当时把边框差异归因于递推 prologue；
  G.17 证明 amp 已逐像素一致，残余在 facet 平面的 float32 末位。

#### G.17 shen/mshen 幅值与 facet 位置的最终解码（2026-12-01 深夜）

用 `probe_hook_she`（hook 0x187F8E0 = IPFFVShEAmpPhi 的 AVX worker）
与 `probe_she_probe`（受控平面实验）解出 worker 的完整行为：

- **输入平面**：a2 = −smx^T（水平平滑结果转置取负），a3 = gx^T；
  worker 按“转置平面的每一列 = 图像一列”逐 run 处理，内部用 a2 做
  一维 ShE 递推得到 gy，与我们的双精度递推在全部非首像素上差 ≤1e-4
  （即我们 gx/gy 已是 float32 级一致）。
- **幅值门限（与 G.14 不同的关键）**：run 的**起点**（图像 row=h−1，
  a3 平面索引 row*16+ce）用单门限 `|gy|<0.5 → |gx|`；主循环用
  **双门限**：`|gx|<0.5 → |gy|`，再 `|gy|<0.5 → |gx|`，否则按
  `r=gx/gy` 查表。这解释了此前所有 |gx|<0.5 的边框失配。
- **atan 表**：`qword_183CAD538/540/548` 三张 256 字节表由
  `probe_sh_tables` 在 HALCON 初始化后 dump（`sh_atan_tables.inc`）。
  1x 表在 i=36..38 存 89（`round(atan(i))` 为 88），必须用 dump 的
  表；64x/8x 表与解析值一致。
- **验证**：用上述规则 + dump 表，我们的 gx/gy 在 16×16 阶跃噪声图
  上重放 HALCON 的 facet amp 平面 **256/256 逐值一致**（≤1e-5，
  probe dump `shen_facet_input_amp.txt`）。
- **验收**：STEP shen/mshen 3.8e-6（旧 1e-6 是取整掩盖）；BLOB shen
  对齐 1e-6；随机 shen ≤7.8e-5；rand2 mshen ≤2.5e-5（旧 6.8e-3）。
  容差：STEP 1e-5、BLOB ring 2e-6、随机 shen 1e-4、rand2 mshen 1e-4。
- **原残余（已闭环，见 G.22）**：随机 shen 的 (3,8) 点 7.8e-5——
  HALCON 的 golden row=3.0，而按 dump 的 5 个 facet 平面做特征向量
  Newton 得 2.99992。根因是平面末位：该点法向近垂直（p3=−0.0088、
  λ 差 60.8），半角 `r=sqrt(1+t²)−|t|` 在 float32 下对 t≈3450 的
  sqrt 结果极敏感。G.22 反推出 sub_181067680 的精确 float32 平面
  序列后，(3,8) 已精确为 3.0。

#### G.22 facet 五平面的精确 float32 序列（2026-12-02，闭环）

用 `probe_facet_lab`（hook sub_181067680；调用前用哨兵 −12345 预填
5 个输出平面，未写的像素保持哨兵 → 精确识别 region 内 136 个已计算
像素）对 shen 的 16×16 amp 做受控实验，反推出 HALCON 的平面公式：

- `Ir = ((a20−a00)+(a21−a01)+(a22−a02)) · 1/6f`（先竖向差、再横向
  左→右和，float32）；
- `Ic = ((colR) − (colL)) · 1/6f`，列和 `colX=(a_top+a_mid)+a_bottom`；
- `p2 = ((q0+q1)+q2) · 1/3f`，`q=(top−2·mid)+bottom`（先竖向二阶差，
  再横向和）；
- `p3 = ((a00−a20) − (a02−a22)) · k4f`，**k4f = nextafter(0.25f,0)
  = 0.2499999850988388f**（脉冲实验：输入 4 得 0.99999994f）；
- `p4 = ((colL−colC)+(colR−colC)) · 1/3f`（列和，先各自减去中列）。
- 验证：Ir/Ic/p2/p3 在 136 个已计算像素上 **136/136 逐值一致**；
  p4 为 119/136（其余 1–2 ulp），但 (3,8) 与全部链点点精确。
- 位置也用同一 float32 半角方向（`nrm=1/sqrt(r²+1)` 一次 Newton
  精化，(a,b)=mask?(nrm,−r·nrm):(r·nrm,nrm)）做 Newton 步：
  `H=(p2·a+2p3·b)·a+p4·b²`、`L=Ir·a+Ic·b`、`t=L/H`、
  `row=r−t·a, col=c−t·b`。近垂直边 r 在 float32 下溢为 0 →
  shen (3,8) 精确 3.0。
- **结果**：STEP shen 3.8e-6→**4.3e-7**；随机 shen 7.8e-5→**≤8e-6**；
  BLOB shen 仍 2e-6；sobel/deriche2/lanser2 随机图 ≤2e-6；全部
  1435 项测试通过。

#### G.18 deriche1/lanser1 BLOB 残差的定位（2026-12-02 凌晨）

- 用 `HV_DER1_NORING=1` 绕开环序捷径、`HV_DER1_U2=1` 改用 uint2
  量化幅值走 runFacet：
  · deriche1：**1 链/21 点**，与 golden 结构一致，maxd=3.33e-3；
  · lanser1：21 点（golden 17）——仍需环序路径跳过 4 个内角。
- 说明 BLOB 的 3.3e-3/7.8e-3 **不是环序走法造成的**：同一残差在
  facet 路径上完全复现。根因是内部 DS 幅值（`deriche1Amplitude`）
  与 HALCON 的 uint2 amp 差 mean 0.0037 / max 0.031（见
  `deriche1.amplitude` golden），量化后个别像素差 1，facet 平面随之
  偏移。要闭环需先复刻 IPFFVDSFilter 的 float32 递推/prologue。
- 默认仍用环序路径（lanser1 的 17 点需要它）；两个 env 仅作诊断。
- **deriche1Line 改为精确 prologue**（xdest_fsize(1,0) 权重
  `w[k]=(1+αk)E^k`，状态 y[-1]/y[-2]、z[n]/z[n+1] 由镜像样本卷积
  初始化），替换原来的 pad-32 镜像近似。验证：`deriche1.amplitude`
  golden 的 mean 0.00371527（改前 0.00371526），**边界不是误差来源**
  ——64×64 图内区 mean 0.00390、边界 0.00240，误差在内部且与 float32
  累加一致。因此 deriche1/lanser1 的闭环仍取决于 DS worker 的 float32
  运算次序，而非 prologue。

#### G.19 DS/VDE worker 挂钩进展（2026-12-02）

- `probe_hook_vds`（inline hook sub_181864760，19 字节蹦床）在
  `edges_sub_pix('deriche1')` 的 12×12 BLOB 上命中 16 次调用
  （每次一个 run，flag=1、alpha=1），可 dump 输入 a2/输出 a6 平面；
  但 a2 的内容（−0.05…−114）不是原始灰度图，平面来源/描述符语义
  未解。
- `probe_hook_vde_amp`（INT3+VEH 钩导出 IPFFVDEAmpPhi）dump 到
  幅值 worker 的两个输入平面：a2 ≈ −24…（平滑负平面）、a3 ≈ 0.02…；
  而我们的 deriche1 gx 与公开 uint2 amp 的 row0 一致（0,9,16,20,…），
  说明 VDE worker 消费的是 DS 滤波自己的中间平面（带其归一化），
  不是我们模型的 gx/gy。需先解出这两个平面的构造，才能拟合 float32
  递推次序。
- 内部数据补充：公开 `ampf_deriche1`（real）与 `ampf_lanser1`
  **完全相同**，而 uint2 的 `amp_deriche1` 与 `amp_lanser1` 不同
  ——lanser 表只影响 uint2 路径；facet 链 a4 平面（`d1_plane4`）与
  公开 `ampf_deriche1` 差 mean 0.0218 / max 0.0377，说明 edges_sub_pix
  内部 float amp 与公开 `edges_image` 的 float amp 不是同一次计算。
- 探针均在 `_work/rt_probe/gauss_probe/`，仓库无新增文件。
- **追加（2026-12-02）**：VDE worker 的输出平面 a8（0,8.99,0,19.515,…）
  与公开 float amp `ampf_deriche1` 在有效像素上一致——即 a2/a3 就是
  worker 的真实输入。对 `deriche1.amplitude` 做最佳比例拟合：
  scale=1.00002883，缩放后残差 0.00375（原 0.00371）不变——**排除
  归一化系数问题**；误差是分布式的（内区 ~3e-4 相对），来自递推
  形式/prologue 而非比例。下一步：解出 a2（≈−24…，平滑类平面）与
  a3（≈0.02…，导数类平面）的构造。

#### G.20 deriche1/lanser1 BLOB uint2 幅值 golden（2026-12-02）

- 新增 `tests/data/der1lan1_blob_amp_golden.txt`（probe_amp_filters：
  公开 `edges_image('deriche1'/'lanser1',1.0,'none',-1,-1)` 在 BLOB
  上的 uint2 Amp，12×12）与测试 `deriche1.blobamp.*`。
- 当前：deriche1 **exact 132/144、mean 0.083、max 1**（验收 max≤2）；
  lanser1 exact 44/144、mean 4.64、**max 14**（仅记录）。
- 关键发现：HALCON 的 lanser1 amp 比 deriche1 大 0~15.6%（row0 相同，
  斜向最大），而我们的 `amp_phi_lanser_table.inc` 在对应角度的修正
  **小于** sec（如 idx900：1.206 vs sec 1.277），方向相反——说明该
  dump 表的索引/用法（角度单位或 comp 选择）与 lanser 内部不一致，
  需重新解码 lanser 的 AmpPhi 路径；修正后 lanser1 的 BLOB 7.8e-3
  与随机图残差有望大幅下降。
- **隐含系数分析（2026-12-02）**：用我们的 gx/gy 反算
  `coef_implied = amp_lan/|comp|` 与 sec 对比：
  φ=90° → 1.0（=sec）；φ=45° → 1.5816（sec 1.4142，+11.8%）；
  φ=51.1° → 1.4427（sec 1.2851）；φ=33.2° → 1.3476（sec 1.1945）；
  φ=12.5° → 1.0532（sec 1.0243）。即 lanser 的修正系统性大于 sec，
  而 dump 的 lanser 表在 idx785=1.3327 **小于** sec——该表无法解释
  HALCON 的值。结论：lanser1 的差异很可能来自**不同的梯度滤波
  （Lanser 递推）**，而非仅 AmpPhi 表；下一步需实现/验证 Lanser
  滤波递推（sub_181864760 的 lanser 分支）。
- **更正（2026-12-02，内部 facet 平面对拍）**：用 probe_chain_bp2_d1
  与新增的 `probe_chain_bp2_lan1` 分别 dump 两者的 a4 facet amp 平面：
  内部 lanser1 amp **小于** deriche1（如 37.61 vs 39.89，比值 0.943），
  与我们的 lanser 表（1.3327/1.4135=0.9428）**一致**——即 lanser 表
  对内部 facet 路径是正确的；公开 uint2 `amp_lanser1` 反而大于
  deriche1，是**公开 API 的另一条计算**，不是 facet 的输入。此前基于
  公开 amp 的“隐含系数”分析因此不适用于内部路径。
- 新增 `tests/data/der1lan1_blob_facetamp_golden.txt` 与
  `deriche1.blobfacet.*` 断言：我们的 amp 与内部 facet 平面在 32 个
  有效像素上 deriche1 mean 0.0112/max 0.0274、lanser1 mean
  0.0106/max 0.0243（容差 5e-2）——两者精度相同，剩余均为 DS 内部
  float32 误差。lanser1 无需单独的 Lanser 递推。

#### G.21 lines_gauss 两个交差点的位置残差（2026-12-02）

- 实测两点（BLOB，44 点中唯一未过 1e-3 的）：
  gold (4.006401,3.993599) vs 我们 (4.005416,3.994584)，d=1.39e-3；
  gold (2.975140,4.042875) vs 我们 (2.974442,4.044080)，d=1.39e-3。
  偏差沿法线方向、量级 1.4e-3，发生在链交叉点附近（Newton 分母小，
  对导数平面的 ~1e-6 差异敏感）。
- 实验：按 sub_1810B765B 的 float32 半角特征向量 + float Newton 重写
  方向/位置（含 walk 点 a8/a9），结果两点位置**完全不变**（仍
  1.39e-3），且覆盖率略降（pos 42→41）——已回退。说明残差不在
  float 运算次序，而在**导数平面本身**：我们用的 derivate_gauss 与
  HALCON 内部的 IPFGauss/HGaussXXMask 像素积分核相差 ~1e-6..4e-6。
- 结论：该残差需先复刻内部导数滤波器（CPU mask 生成尚未定位），
  属已知阻塞；当前测试以 pos≥30 覆盖（实测 42/44）。

#### G.23 estimate_noise mean/least_squares 的 byte amp 闭环（2026-12-02）

**问题**：mean 的 P25/P50 长期偏离（37.64 vs 36.97、38.44 vs 49.14），
least_squares 的 P25/P50 也差 ~1%。此前以为来自导数轴 prologue 或
选区裁剪；本轮定位到**选区幅值表**。

**证据链**：

1. `IPEdge.c sub_181448BC0` 按输入像素类型分派：`*a2==1`（byte）→
   `IPFBVDEAmpPhi`（sub_181839160，byte worker）；type 4（real）→
   `IPFFBVDEAmpPhi`。两条链路的幅值表不同。
2. 用 `probe_ipedges_internal`（byte 图）与 `probe_amp_struct`（real 图）
   对同一 64×64 结构图导出 amp：两者整数幅值差 2321/4096——
   byte 链路明显更小。
3. `sub_181839160` 尾部（IPRecFilter.c 11776-11796）逐指令解码：
   `ratio=min/max` → 查字节表 → `IPCDCorrection` 的 91 项整度系数表
   → `amp=trunc(|comp·coef|+0.5)`，clamp 255。
4. 用 `kCdByteTable[d]`（45°=4/3、0°/90°=1；`d=round(φ·180/π)`
   折到 [0°,90°]，`comp` 仍按 φ∈[45°,135°] 取 gx 否则 gy）重放：
   byte amp **3962/4096 逐值**（±1 共 133、±2 共 1）；thr=24/39/63 的
   选区与 HALCON 只差 1–2 像素。
5. 换算到 noise golden：mean P10/P25 **逐位一致**
   （35.793792 / 36.969760），P50 = 49.135674（golden 49.135831，
   rel 3.2e-6）；least_squares P10 逐值、P25/P50 rel ≤1.1e-3；
   noise2 UNI 全逐值、GAU/LOW 在 0.6% 容差内。

**实现**：`deriche2Amplitude` 新增 `cdByteTable` 参数
（`smooth_image.h`）；`selectHomogeneous` 的选区幅值改为
`deriche2Amplitude(gray, 0.5, true, false, /*cdByteTable=*/true)`。
`edges_sub_pix` 的 facet 链路保持 3143 项毫弧度 sec 表（其 a4 平面
golden 仍是 3552/4096 float 逐位、选区整数幅值不变）。

**结果**：`matchTest --selftest` 0 项失败（此前 7 项）；
`vision_tests region` PASS all；ctest 5/5。

#### G.24 edges_sub_pix 吞吐剖析与热点修复（2026-12-03）

- 基准：`vision_tests bench --op edges` + HALCON `probe_bench_edges.cpp`，
  512×512 blister_albedo / 合成图，Alpha=1、Low=20、High=40。
- 阶段（修复后，512² 真实图）：pre 2–3ms、amp 6–7ms、facet 13–14ms、
  chain 44–62ms、XldCont 4–6ms。**链构建是主耗时**。
- 主因：每链/每分量的 `std::getenv` 调试开关（2 万+ 次环境块扫描），
  占 40–60%；hoist 后整体 1.4–2.6× 提速。
- 结果（默认线程）：sobel 61.9 / shen 65.6 / deriche2 86.6 /
  deriche1 83.1 / lanser2 65.4 ms；HALCON 35.2/24.2/29.9/17.0/29.8。
  单线程对齐后我们为 HALCON 的 1.0–1.35×（deriche1 2.1×）。
- 后续：① 链构建按 8 连通分量并行（HALCON 多线程 1.7–2.4×）；
  ② facet 五平面 float32 循环 SIMD 化（约 13ms，可省 ~10ms）；
  ③ 密集图上 sobel/shen 的链切分数量仍与 HALCON 不同（正确性待查）。

#### G.25 edges_sub_pix 并行化（2026-12-04）

- 相对 G.24 的状态再提速 3.4–6.1×（512² 真实图，默认线程）：
  sobel 135.8→39.7、shen 90.1→20.4、deriche2 149.6→26.2、
  deriche1 93.2→27.8、lanser2 167.1→27.6 ms。
- HALCON 20.11 默认线程：32.2/22.6/30.2/15.8/28.4 → shen/deriche2/
  lanser2 已快于 HALCON，sobel 1.23×、deriche1 1.76×。
- 主要改动：facet/sel/shen/NMS 加 OMP；链化按 8 连通分量并行
  （逐分量局部链+记录，按分量顺序合并，输出顺序不变）；分量像素用
  单缓冲区间；删除 st.on；并行 raw 转换与按记录切分；deriche1 复用
  梯度避免二次递推。
- 剩余：deriche1 的 mask/NMS/hysteresis（~6.5ms 串行）与链 prep
  （~5ms 串行）是最后两个非并行段；deriche1 的输出基数仍与 HALCON
  不同（1472 vs 4769 链），需先对齐切分规则再谈公平耗时。

#### G.26 大图（9344×7000）基准（2026-12-04）

- 65.4 MPix 灰度，Alpha=1/Low=20/High=40：
  我们 sobel 1.94s、shen 3.68s、deriche2 3.12s、deriche1 6.58s、
  lanser2 3.19s；HALCON 默认 0.98/1.70/1.50/1.44/1.37s，
  HALCON 单线程 2.08/4.01/4.74/4.34/4.52s。
- 结论：单线程等价下 4/5 滤波快于 HALCON（0.66–0.93×），
  deriche1 1.5× 慢；默认线程差 1.9–4.6×，来自 HALCON 的
  float32+AVX2 与多线程并行（大图上我们受内存带宽限制）。
- 已做：递推缓冲线程局部复用、去掉逐行清零、逐轴平滑→求导→释放
  （峰值 5→3 张 double 平面，结果逐位不变）。
- 负结果：整图 transpose 再按行处理净变慢（转置 ~1.2s/次），已回退。
- 下一步（大图）：facet/幅值平面 float32 化（需先确认 golden 容差）、
  递推按 4 条线打包做 AVX2、deriche1 hysteresis 并行化。

#### G.27 deriche1 重复梯度修复与大图复测（2026-12-04）

- deriche1/lanser1 的非闭合 facet 调用原先重复计算幅值（再来一次
  平滑+求导）；复用已有 gx/gy 后大图 6.58→4.18s。
- `deriche1Line` y/z 线程局部复用、W 按 alpha 缓存：4.18→3.92s。
- 9344×7000：我们 1.75/3.57/3.06/3.92/3.17s vs HALCON 默认
  0.98/1.70/1.50/1.44/1.37s、HALCON 1T 2.08/4.01/4.74/4.34/4.52s
  （单线程等价 0.65–0.90×，除默认多线程 1.8–2.7×）。
- 512²：41.3/23.2/28.3/23.8/28.8ms（shen/deriche2/lanser2 已 ≤ HALCON）。
- 剩余：跨 4 条线的 AVX2 递推与 float32 中间平面是追平 HALCON
  默认线程的主要手段；deriche1 的 mask/hysteresis 仍有 ~0.5s 串行。

#### G.28 列方向分块 gather 与最终基准（2026-12-04）

- 列方向递归改为 8 列一组 gather（整条 cache line 全用），算术逐位不变；
  覆盖 deriche2/deriche1/shen 的平滑与求导列通道；deriche2Line 去掉逐行
  清零；deriche1Gradients 逐轴释放；sobel 幅值循环内做 ×0.25 并加 OMP。
- 9344×7000：1.45/2.26/2.22/3.19/2.34s vs HALCON 默认
  0.98/1.70/1.50/1.44/1.37（1.33–2.21×），vs HALCON 1T
  2.08/4.01/4.74/4.34/4.52（0.47–0.73×）。
- 512²：37.9/21.0/28.1/24.3/26.1ms（shen/deriche2/lanser2 ≤ HALCON）。
- 剩余主要手段：跨 4 条线的 AVX2 打包（HALCON VDS 做法）与 deriche1 的
  mask/hysteresis（大图约 0.5s）并行化。

#### G.29 byte 源直读平滑轴（2026-12-04）

- deriche2/deriche1 的平滑轴删除整幅 CV_64F 源图，直接读 byte 并转 double
  （逐位相同）；省一次全图转换与约 1GB 读流量（65 MPix）。
- kG=8/16/32 扫描无显著差异，保留 8；后续优化需以同时间窗 A/B 评估。
- 全量回归：region PASS all、selftest 0 失败、ctest 5/5。
