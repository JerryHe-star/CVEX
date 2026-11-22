# TODO

> 2026-11-18 排序：先复刻 HALCON 公开算子、建立内部/公开对照基准
> （[doc/shapemodel_ops_plan.md](shapemodel_ops_plan.md)），
> 再执行 `ac*` 原语优化
> （[doc/matching/PLAN_AC_PRIMITIVES.md](matching/PLAN_AC_PRIMITIVES.md)）。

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
- [x] **A3 XLD 链 → `hv::genContoursSkeletonXld` + SKEL golden**
      （2026-11-18 完成）。`src/region/contour_skeleton.*`；大 T/小 T
      与 ops4 SKEL、Length 过滤逐点通过；`extractEdgesHalcon` 已改调
      公开 API，`matchTest --selftest` 通过。
- [~] **A4 `edges_sub_pix` 全部 filter**（阶跃 + shen 斑已对齐）。
      12×12 阶跃图 sobel/shen/canny/deriche1/deriche2/lanser1/lanser2/mshen
      均得到 12 点、col≈5.5；sobel/shen/mshen 逐点一致，其余 <5e-3 px。
      高斯斑 shen 1 条 21 点闭合链，NMS 掩膜的 12 个唯一像素与 HALCON
      完全一致，循环对齐最大曼哈顿误差 < 0.16 px。
      近似实现：canny=gauss+Sobel；deriche1/lanser1=deriche1 平滑；
      deriche2=deriche2 平滑（2026-11-20 接入）；lanser2 仍用
      deriche1(2α) 回退（复杂图未逐链对拍）。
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
        · 结构假设排除（2026-11-22）：把 amp 试为“deriche2Line 平滑状态
          s 的差分”（中心/前向/后向，K 拟合）以及 `F[k+a]±B[k+b]` 的
          状态组合，最大误差 1.6–4.0（斜坡 float 实测），均不成立。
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
- [~] **`lines_gauss`**（bar-shaped 宽度判据已落地）。
      Hessian 特征分解 + 垂直方向 NMS + 四次多项式宽度判据 + 滞后 + 链化。
      12×12 阶跃图返回 **0 条**（与 HALCON 一致）；高斯斑 16 链/38 点
      （HALCON 44 点，按相邻性还原为 12 条链），golden 的 44 个点中 **43 个在 2px 内**、
      23 个在 1px 内、13 个在 0.5px 内。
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
