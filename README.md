# shape_based_matching  

update:   
**[fusion implementation to run faster!](https://github.com/meiqua/shape_based_matching/issues/77)**  
[Transforms in shape-based matching](./Transforms%20in%20shape-based%20matching.pdf)  
[pose refine with icp branch](https://github.com/meiqua/shape_based_matching/tree/icp2D), 0.1-0.5 degree accuracy   
[icp + subpixel branch](https://github.com/meiqua/shape_based_matching/tree/subpixel), < 0.1 degree accuracy  
[icp + subpixel + sim3(previous is so3) branch](https://github.com/meiqua/shape_based_matching/tree/sim3), deal with scale error  

try to implement halcon shape based matching, refer to machine vision algorithms and applications, page 317 3.11.5, written by halcon engineers  
We find that shape based matching is the same as linemod. [linemod pdf](Gradient%20Response%20Maps%20for%20Real-TimeDetection%20of%20Textureless%20Objects.pdf)  

halcon match solution guide for how to select matching methods([halcon documentation](https://www.mvtec.com/products/halcon/documentation/#reference_manual)):  
![match](./match.png)  

## steps

1. change test.cpp line 9 prefix to top level folder

2. in cmakeList line 23, change /opt/ros/kinetic to somewhere opencv3 can be found(if opencv3 is installed in default env then don't need to)

3. cmake make & run. To learn usage, see different tests in test.cpp. Particularly, scale_test are fully commented.

## 三套匹配算法，一个 `match` 命名空间

本仓库现在收了三套模板匹配算法，都挂在 `namespace match` 下，互不依赖、各自独立：

| 算法 | 头文件 | 内核 | 原理 |
|---|---|---|---|
| **形状匹配**（Linemod） | `shape_model.h` | `line2Dup.*` → `match::shape` | 梯度方向量化 + 线性内存，对光照变化不敏感 |
| **NCC** | `ncc/ncc_model.h` | `ncc/*` → `match::ncc` | 金字塔归一化互相关 + SSE2，灰度相关，精度高 |
| **shapeMatch** | `matching/shapeMatch.h` | `matching/*` → `match::shapeMatch` | 边缘方向点集 + 金字塔 + 预旋转视图 + AVX2（Sobel / NMS / 顶层 int16 madd、细化 float 8 lane）+ 分数曲面/ICP 两级亚像素 + scaled/aniso + SubPixel 全模式 |
| **nccMatch** | `matching/nccMatch.h` | `matching/nccMatch.*` → `match::nccMatch` | 预旋转灰度模板 + 金字塔角度表 + int8/AVX2 + 按 mask 像素紧凑存储 + 局部归一化 + 严格早停 + 3×3×3 子像素 |

NCC 内核来自 [Fastest_Image_Pattern_Matching](https://github.com/DennisLiu1993/Fastest_Image_Pattern_Matching)
（Briechle & Hanebeck 的快速 NCC）。搬过来时只保留了算法本体 `ncc/`，
丢掉了它那层自研的 `Halcon/` 接口——那层里是自己实现的 `HObject`/`HTuple`，
正是本仓库刻意避开的东西。对外接口按与形状侧相同的风格重写：`cv::Mat` /
`std::string` / `double` / `int`，角度用弧度，错误用异常。

shapeMatch / nccMatch 是参照 `halcon.dll` 20.11 的 `create/find_shape_model`、
`create/find_ncc_model` 反编译结果复现的（详见 `matching/README.md`），
同样不依赖 HALCON SDK。

四套算法的算子名与参数顺序都照 Halcon，但**不用 Halcon SDK**：

```cpp
using namespace match;

// ---- 形状匹配 ----
ShapeModelID shapeId;
CreateShapeModel(templ, /*NumLevels*/0, /*AngleStart*/0.0, /*AngleExtent*/2*CV_PI,
                 /*AngleStep*/deg2rad(1.0), "auto", "use_polarity",
                 /*Contrast*/0.0, /*MinContrast*/0.0, &shapeId,
                 /*TemplateMask*/cv::Mat());
std::vector<double> row, col, angle, score;   // angle 是弧度
FindShapeModel(image, shapeId, 0.0, 2*CV_PI, /*MinScore*/0.5, /*NumMatches*/1,
               /*MaxOverlap*/0.5, /*SubPixel*/"least_squares",
               /*NumLevels*/0, /*Greediness*/0.0, &row, &col, &angle, &score);
WriteShapeModel(shapeId, "model.sbm");   // 自包含：角度表与特征都在里面
ReadShapeModel("model.sbm", &shapeId);   // 不需要额外的 info.yaml

// ---- NCC ----
NccModelID nccId;
CreateNccModel(templ, /*NumLevels*/0, /*AngleStart*/-ncc::kPi, /*AngleExtent*/2*ncc::kPi,
               /*AngleStep auto*/0.0, "use_polarity", &nccId, /*MinReduceArea*/256);
FindNccModel(image, nccId, -ncc::kPi, 2*ncc::kPi, /*MinScore*/0.5, /*NumMatches*/1,
             /*MaxOverlap*/0.5, /*SubPixel*/"least_squares",
             /*NumLevels*/0, /*Greediness*/0.0, &row, &col, &angle, &score);
WriteNccModel(nccId, "model.ncm");
ClearNccModel(nccId);
```

两者的**约定完全一致**：角度入参与出参都是弧度、逆时针为正；`Row`/`Column` 是
模板图像中心（参考点）。所以同一份真值可以同时校验两套算法——`test/case1`
上形状匹配给出 (263, 244) / -20.0°，NCC 给出 (264.35, 242.04) / -19.66°，
而独立测量值是 (265, 243) / -19.5°。

### 测试界面（`MatchTool/`，MFC）

`MatchTool/` 是带界面的测试工具（从 Fastest_Image_Pattern_Matching 搬来），
**同一界面里用下拉框切换 `NCC (open source core)` / `Shape (Linemod)` /
`shapeMatch` / `nccMatch (HALCON)`**；默认选中 **nccMatch (HALCON)**，
打开界面就是按 HALCON `create_ncc_model` / `find_ncc_model` 复现的 NCC
（算法说明见 `matching/NCCMATCH_ALGORITHM.md`）：
载入模板与原图 → Learn → Execute，结果同时画在原图和表格里。切换算法只改执行
路径，四套模型各自保留自己的句柄，不用重新建模。右侧 `Shape Model` 一列
（层数/步长/对比度/抽稀/查找层数）只对两种 Shape 生效；`Min Reduce Area` /
`SIMD` / `Debug` / 反转只对老 `NCC` 内核有效；`nccMatch` 用自动层数/步长，
没有额外参数。检测 160+ 个小圆时把 `NumMatches` 填 200 即可一次列出全部目标。
`Angle(deg)` 填 **0 = auto**（HALCON 的 `2/R_max`，Dst10 约 4.8°）；填 1° 会让
360° 搜索的顶层角度数从 ~76 涨到 360，耗时约 3 倍。

**Template Mask / ROI**（shapeMatch / nccMatch）：`Draw ROI` 在左边的 Src 图上
拖矩形，矩形内小图自动裁到 Dst 作为模板；`Brush` 在 Dst 上涂刷，勾选 `Erase`
时擦除，右键涂刷恢复；`Apply Mask` 用当前 mask 重建模型，`Clear` 恢复全 1。
模板和匹配是分开的：建好模板后换 Src 图可以直接 Execute，模型不会重建。
模型内部用行主序 RLE 存 mask；nccMatch 是全程严格 masked NCC。

**角度范围**：双区间模式默认 `[-180, 0]` + `[0, 180]`（点 Tolerance 右边的
`↑/↓` 可切回单区间 ±Tolerance）。连续/重叠的两段会先**合并成一次查询**
（例如默认两段合成整圈，只做一次灰度/金字塔/梯度），只有真正不连续的区间
才查两次；合并结果再按 `MaxOverlap` 做跨区间去重。

**Scale Search**（仅 shapeMatch）：`Scale` 下拉框选 `None` / `Scaled` /
`Aniso`，下面 S/R/C 三组 min/max/step 同时用于建模与查找：
- `Scaled`：各向同性，用 S 组（对应 `create_scaled_shape_model`）；
- `Aniso`：行/列独立，用 R/C 组（对应 `create_aniso_shape_model`）；
- 结果表新增 `ScaleR` / `ScaleC` 两列，直接取匹配结果，未缩放时是 1.0000。

缩放测试图（强不对称 F 模板，尺度/角度唯一）可以这样生成：

```bash
python matching/make_scale_rot_test_images.py
```

生成到 `test/test_scale_rot/`：
`asym_s090_r30.png`（均匀 0.90 + 30°）、`asym_s110_r-20.png`（1.10 + −20°）、
`asym_a110_090_r30.png`（行 1.10 / 列 0.90 + 30°）、
`asym_a090_110_r-20.png`（行 0.90 / 列 1.10 + −20°）以及同框 4 目标的
`asym_multi.png`。模板统一用 `asym_template.png`。

界面测试步骤：模板拖到 `DstView`，场景拖到左边 `SrcView` → Algorithm 选
`shapeMatch` → Scale 选 `Scaled` 或 `Aniso` 并填范围 →
SubPixel 勾上 → Execute。例如 Scaled 填 S 0.80/1.20/0.05，应得到
`Angle=30.000, Scale≈0.900`；Aniso 填 R 0.85/1.15/0.1、C 0.85/1.15/0.1，
应得到 `Angle≈30, ScaleR≈1.100, ScaleC≈0.900`。用 `asym_multi.png` 时：
- `Scaled` 模式能给出 4 条，其中两个均匀目标尺度精确（0.900 / 1.100），
  两个不同比例目标会被近似成均匀尺度（分数较低）；
- `Aniso` 模式 4 条全部精确：`(1.100,1.100)@−20°`、`(1.100,0.900)@15°`、
  `(0.900,1.100)@−35°`、`(0.900,0.900)@30°`。

构建需要 MFC：CMake 会自动探测，当前工具集没有 MFC 就跳过这个目标并给出提示。
本机实测 **VS2022 Community 没装 MFC（只有 ATL），VS18 Professional 有**：

```bat
:: 库与控制台自检（VS2022 / v143）
cmake -S . -B build -G "Visual Studio 17 2022" -A x64 ^
      -DOpenCV_DIR=<opencv>\build
cmake --build build --config Release

:: 测试界面（用装了 MFC 的工具集；VS18 自带 cmake 才认这个生成器）
cmake -S . -B build-mfc -G "Visual Studio 18 2026" -A x64 ^
      -DOpenCV_DIR=<opencv>\build
cmake --build build-mfc --config Release --target match_tool
```

### 形状匹配：多模型与轮廓

多模型一次查找（对应 Halcon `find_shape_models`）与取轮廓（对应 `get_shape_model_contours`）：

```cpp
// 一帧图里同时找 A、B 两个型号：重叠抑制跨模型生效，
// 所以"这儿到底是 A 还是 B"不需要调用方自己去重
std::vector<double> row, col, angle, score;
std::vector<int> which;                       // 每条结果属于 ModelIDs 的下标
FindShapeModels(image, {idA, idB}, 0.0, 2*CV_PI, 0.5, 1, 0.5,
                "least_squares", 0, 0.0,
                &row, &col, &angle, &score, &which);

// 轮廓坐标相对模型原点，直接套 (Row, Column, Angle) 就能叠到实例上
std::vector<cv::Point2f> contours;
GetShapeModelContours(id, /*Level*/1, &contours);
```

`FindShapeModels` 相对连续调用多次 `FindShapeModel` 省下的不只是速度（响应图只建一次，
实测两个模型 48ms vs 78ms）：更重要的是**语义**——分开调用时同一个位置上 A、B
会各报一个结果，得调用方自己按位置去重。

### 模板尺寸的下限

形状匹配对模板尺寸有实际下限：核心要求每一层都能选出 **>4 个**特征点（7×7 高斯 + 5×5
非极大值抑制 + 16 桶方向直方图投票之后）。实测（用真实图像内容）：

| 模板短边 | 结果 |
|---|---|
| ≥ 40px | 自动 2 层，正常 |
| 24~32px | 自动退化成 1 层（自动层数会按尺寸收敛，见 `autoLevels`），正常 |
| 16px | **选不出特征点，建模失败**；降低 Contrast 也救不回来 |

NCC 侧没有这个限制（它是逐像素相关，16×15 也能建模），所以小目标优先用 NCC。
形状侧失败时抛出的信息里带模板尺寸与实际层数，便于判断是不是模板本身太小。

### 与 Halcon 的差异（调参前务必看）

| 项目 | 说明 |
|---|---|
| 单位 | **角度入参与出参都是弧度**，与 Halcon 一致；位置是 `Row`(y) / `Column`(x)，参考点是**模板图像的中心** |
| Metric | 本库的梯度量化周期是 180°，**极性无关**，原生等价 `ignore_local_polarity`。传 `use_polarity` 会警告并按前者处理（更宽松，不会漏检但可能多出假匹配） |
| Contrast / MinContrast | **量纲与 Halcon 不同**：本库比较平方后的 Sobel 幅值 `dx²+dy²`。传入值乘以 `kSobelGain`(≈3.6) 后作为 `strong`/`weak` 阈值；传 0 表示用本库默认值（60/30）。调参时看 demo 打印的 `Contrast -> 特征数` 表 |
| SubPixel | `least_squares` / `interpolation` 会对接 `cuda_icp` 的 CPU ICP 做 2D 刚体精修（位置与角度都到亚像素）；`max_deformation` 不支持，警告后按 `least_squares` 处理。**不支持 scale** |
| Greediness | 本库没有提前终止机制，忽略并警告 |
| Optimization | 映射到每层特征数：`auto`→128、`none`→256、`low`→128、`medium`→64、`high`→32（库上限 8191） |
| NumLevels | 每层步长 `T[l] = 4<<l`（库的金字塔上行假定步长逐层翻倍）。Create 传 0 时按模板尺寸自动选 2~3 层；Find 的 NumLevels 只搜索最精细的 n 层 |
| MaxOverlap | 重叠率 = 交集面积 / 较小框面积，贪心抑制（跨模型生效）。交集用自实现的凸多边形裁剪算，不用 `cv::rotatedRectangleIntersection` —— 后者对**完全重合**的两个矩形会判成无交点，会导致同一位置的重复结果一个都抑制不掉 |
| GetShapeModelContours | 本库的模型是特征点集而不是区域边界，因此返回的是特征点，**每层的点集不同**（逐层独立选点且每层特征数减半）。坐标相对模型原点，与 Halcon 的 XLD 轮廓用法一致 |
| 精度 | 不做亚像素时坐标落在 T=4 的网格上（约 ±2px）、角度被量化到 AngleStep 网格（约 ±AngleStep/2）；开 SubPixel 后 case1 实测角度误差从 0.5° 降到 0.12° |

### 构建与自检

```bat
cmake -S . -B build -G "Visual Studio 17 2022" -A x64 ^
      -DOpenCV_DIR=<opencv>\build            :: 本仓库实测用 OpenCV 4.13 (v143)
cmake --build build --config Release
build\Release\shape_model_demo.exe           :: Linemod 形状侧 48 项自检
build\Release\ncc_model_demo.exe             :: NCC 侧 18 项自检
build\Release\matchTest.exe --selftest   :: shapeMatch / nccMatch 合成自检
build\Release\shape_based_matching_test.exe  :: 上游 demo 的回归对照
:: 两个 demo 都支持 --view 出图；ncc 的还支持 --levels N --minscore X --sweep
```

### 与真实 HALCON 对照

HALCON 只用于离线对照，库和界面都不链接 HALCON。完整流程、license/2036
排查、无 license 的替代验证见：

**[tools/halcon_ref/HALCON_TEST_MANUAL.md](tools/halcon_ref/HALCON_TEST_MANUAL.md)**

常用命令：

```bat
:: 有 license：实时对照（22 对结果，位置<1px / 角度<1° / 尺度<0.02）
python tools\halcon_ref\compare_with_halcon.py

:: 无 license：用授权机器录好的 golden 离线对照
python tools\halcon_ref\compare_with_golden.py

:: 无 license：合成图已知真值（缩放+旋转 / 不同比例+旋转）
python matching\make_scale_rot_test_images.py
python tools\halcon_ref\verify_ground_truth.py
```

`demo_halcon_api.cpp` 覆盖：case1 的位姿与独立测得的真值比对、特征点投回图像
落在强边缘上、二进制 round-trip 逐位一致、随机尺寸图像的 padding 压力测试、
并发 Find、异常路径。

`demo_ncc_api.cpp` 用**同一份数据与同一条真值**验证 NCC：位姿与形状侧一致，
另外和一个独立的 `cv::matchTemplate` 单点对拍（真值位姿处 NCC = 0.952）、
SIMD 开关一致、模型文件 round-trip、双角度区间、多模型、异常路径。

另外建议用 ASan 跑一遍（padding 相关的越界在 Release 下不会触发断言，
只有 ASan 能发现）：

```bat
cmake -S . -B build-asan -G "Visual Studio 17 2022" -A x64 ^
      -DOpenCV_DIR=<opencv>\build -DCMAKE_CXX_FLAGS_RELEASE="/MD /O2 /Ob1 /DNDEBUG /fsanitize=address /Zi"
cmake --build build-asan --config Release
```

> 本分支基于上游 `origin/subpixel`（内核与 master 逐字节相同 + `cuda_icp/` 亚像素 ICP），
> 并 cherry-pick 了 `fix_excel` 的越界/假匹配修复（`template_positions` 与初筛边界余量）。
> Windows/MSVC 下 `line2Dup.cpp` 与 `cuda_icp/icp.cpp` 里的 OpenMP 4.0 语法已做兼容处理。

NOTE: On windows, it's confirmed that visual studio 17 works fine, but there are some problems with MIPP in vs13. You may want old codes without [MIPP](https://github.com/aff3ct/MIPP): [old commit](https://github.com/meiqua/shape_based_matching/tree/fc3560a1a3bc7c6371eacecdb6822244baac17ba)  

## thoughts about the method

The key of shape based matching, or linemod, is using gradient orientation only. Though both edge and orientation are resistant to disturbance,
edge have only 1bit info(there is an edge or not), so it's hard to dig wanted shapes out if there are too many edges, but we have to have as many edges as possible if we want to find all the target shapes. It's quite a dilemma.  

However, gradient orientation has much more info than edge, so we can easily match shape orientation in the overwhelming img orientation by template matching across the img.  

Speed is also important. Thanks to the speeding up magic in linemod, we can handle 1000 templates in 20ms or so.  

[Chinese blog about the thoughts](https://www.zhihu.com/question/39513724/answer/441677905)  

## improvment

Comparing to opencv linemod src, we improve from 6 aspects:  

1. delete depth modality so we don't need virtual func, this may speed up  

2. opencv linemod can't use more than 63 features. Now wo can have up to 8191  

3. simple codes for rotating and scaling img for training. see test.cpp for examples  

4. nms for accurate edge selection  

5. one channel orientation extraction to save time, slightly faster for gray img

6. use [MIPP](https://github.com/aff3ct/MIPP) for multiple platforms SIMD, for example, x86 SSE AVX, arm neon.
   To have better performance, we have extended MIPP to uint8_t for some instructions.(Otherwise we can only use
   half feature points to avoid int8_t overflow)  

7. rotate features directly to speed up template extractions; selectScatteredFeatures more 
evenly; exautive select all features if not enough rather than abort templates(but features <= 4 will abort)

## some test

### Example for circle shape  

#### You can imagine how many circles we will find if use edges  
![circle1](test/case0/1.jpg)
![circle1](test/case0/result/1.png)  

#### Not that circular  
![circle2](test/case0/2.jpg)
![circle2](test/case0/result/2.png)  

#### Blur  
![circle3](test/case0/3.png)
![circle3](test/case0/result/3.png)  

### circle template before and after nms  

#### before nms

![before](test/case0/features/no_nms_templ.png)

#### after nms

![after](test/case0/features/nms_templ.png)  

### Simple example for arbitary shape

Well, the example is too simple to show the robustness  
running time: 1024x1024, 60ms to construct response map, 7ms for 360 templates  

test img & templ features  
![test](./test/case1/result.png)  
![templ](test/case1/templ.png)  


### noise test  

![test2](test/case2/result/together.png)  

## some issues you may want to know  
Well, issues are not clearly classified and many questions are discussed in one issue sometimes. For better reference, some typical discussions are pasted here.  

[object too small?](https://github.com/meiqua/shape_based_matching/issues/13#issuecomment-474780205)  
[failure case?](https://github.com/meiqua/shape_based_matching/issues/19#issuecomment-481153907)  
[how to run even faster?](https://github.com/meiqua/shape_based_matching/issues/21#issuecomment-489664586)  

