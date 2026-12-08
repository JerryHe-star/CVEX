# HALCON 20.11 对照报告

- 输入：focus_conf.png (640x480)
- 生成：vision_compare（本实现 vs HALCON 20.11）
- 说明：`ratio = ours/HALCON`，<1 表示我们更快；图像 `max` 为最大绝对差，XLD 为最近点距离（px）。

| 组 | 参数 | 我们 ms | HALCON ms | 比值 | 精度 | 判定 |
|---|---|---:|---:|---:|---|---|
| gauss_filter | Size=3 | 0.247 | 0.140 | 1.768 | max=0 mean=0 exact=307200/307200 | PASS |
| gauss_filter | Size=5 | 0.262 | 0.182 | 1.440 | max=0 mean=0 exact=307200/307200 | PASS |
| gauss_filter | Size=7 | 0.253 | 0.257 | 0.982 | max=0 mean=0 exact=307200/307200 | PASS |
| gauss_filter | Size=9 | 0.279 | 0.317 | 0.879 | max=0 mean=0 exact=307200/307200 | PASS |
| gauss_filter | Size=11 | 0.305 | 0.377 | 0.808 | max=0 mean=0 exact=307200/307200 | PASS |
| smooth_image | Filter=gauss Alpha=1.0 | 0.229 | 0.341 | 0.672 | max=0 mean=0 exact=307200/307200 | PASS |
| smooth_image | Filter=deriche1 Alpha=1.0 | 1.574 | 0.803 | 1.959 | max=1 mean=4.55729e-05 exact=307186/307200 | PASS |
| smooth_image | Filter=deriche2 Alpha=1.0 | 1.760 | 0.882 | 1.995 | max=0 mean=0 exact=307200/307200 | PASS |
| sobel_amp | FilterType=sum_abs Size=3 | 0.055 | 0.090 | 0.606 | max=0 mean=0 exact=307200/307200 | PASS |
| sobel_amp | FilterType=sum_sqrt Size=3 | 0.052 | 0.099 | 0.530 | max=0 mean=0 exact=307200/307200 | PASS |
| sobel_amp | FilterType=x Size=3 | 0.049 | 0.185 | 0.264 | max=0 mean=0 exact=307200/307200 | PASS |
| sobel_amp | FilterType=y Size=3 | 0.049 | 0.154 | 0.319 | max=0 mean=0 exact=307200/307200 | PASS |
| sobel_amp | FilterType=thin_sum_abs Size=3 | 0.086 | 0.564 | 0.153 | rows1..h-2 max=0 exact=305920/305920 | PASS |
| sobel_amp | FilterType=thin_max_abs Size=3 | 0.085 | 0.574 | 0.147 | rows1..h-2 max=0 exact=305920/305920 | PASS |
| derivate_gauss | component=x Sigma=1 | 0.212 | 0.160 | 1.321 | max=1.19209e-05 mean=5.33466e-07 exact=40914/307200 scale=50.9849 rel=2.33813e-07 | PASS |
| derivate_gauss | component=y Sigma=1 | 0.249 | 0.205 | 1.216 | max=1.52588e-05 mean=5.16963e-07 exact=41903/307200 scale=67.3558 rel=2.2654e-07 | PASS |
| derivate_gauss | component=xx Sigma=1 | 0.261 | 0.155 | 1.682 | max=1.62125e-05 mean=7.52767e-07 exact=24845/307200 scale=50.3683 rel=3.21879e-07 | PASS |
| derivate_gauss | component=xy Sigma=1 | 0.218 | 0.172 | 1.270 | max=5.72205e-06 mean=1.08322e-07 exact=91944/307200 scale=30.5717 rel=1.87168e-07 | PASS |
| derivate_gauss | component=yy Sigma=1 | 0.311 | 0.195 | 1.600 | max=1.71661e-05 mean=7.28535e-07 exact=24823/307200 scale=56.3592 rel=3.04584e-07 | PASS |
| edges_image | Filter=shen Alpha=1.0 (Amp) | 4.912 | 1.861 | 2.640 | max=0 mean=0 exact=307200/307200 ratio=1.0000 | PASS |
| edges_image | Filter=deriche1 Alpha=1.0 (Amp) | 4.287 | 2.328 | 1.841 | max=1 mean=0.00364909 exact=306079/307200 ratio=1.0000 | PASS |
| edges_image | Filter=deriche2 Alpha=1.0 (Amp) | 5.565 | 2.339 | 2.379 | max=1 mean=0.00460286 exact=305786/307200 ratio=1.0000 | PASS |
| edges_sub_pix | Filter=sobel Alpha=1 Low=20 High=40 | 19.623 | 23.108 | 0.849 | chains 11875/7971 pts 52489/45952 near mean=1.22304e-08 p95=0 max=3.05176e-05 | DIFF |
| edges_sub_pix | Filter=shen Alpha=1 Low=20 High=40 | 18.643 | 13.738 | 1.357 | chains 1669/2830 pts 21540/22757 near mean=0.00255439 p95=0 max=4.19937 | DIFF |
| edges_sub_pix | Filter=deriche1 Alpha=1 Low=20 High=40 | 23.441 | 10.842 | 2.162 | chains 840/1300 pts 14010/14363 near mean=0.00439765 p95=2.86102e-05 max=4.23561 | DIFF |
| edges_sub_pix | Filter=deriche2 Alpha=1 Low=20 High=40 | 22.247 | 18.816 | 1.182 | chains 6026/4507 pts 34596/32238 near mean=1.34606e-07 p95=0 max=0.000281358 | DIFF |
| edges_sub_pix | Filter=lanser2 Alpha=1 Low=20 High=40 | 20.764 | 16.748 | 1.240 | chains 5535/4181 pts 32386/30290 near mean=1.5373e-07 p95=0 max=0.000186257 | DIFF |
| lines_gauss | Sigma=1.5 Low=3 High=8 light | 18.504 | 6.041 | 3.063 | chains 583/622 pts 4768/6549 near mean=1.1414 max=18.3331 | DIFF |
| threshold | Min=0 Max=128 | 0.036 | 0.218 | 0.164 | area 301970/301970 symdiff=0 | PASS |
| boundary | type=inner | 0.054 | 0.020 | 2.662 | area 5324/5324 symdiff=0 | PASS |
| boundary | type=outer | 0.056 | 0.019 | 2.963 | area 3162/3162 symdiff=0 | PASS |
| boundary | type=inner_filled | 0.365 | 0.092 | 3.973 | area 2420/2420 symdiff=0 | PASS |
| distance_transform | metric=city-block | 0.637 | 0.077 | 8.299 | max=0 exact=307200/307200 | PASS |
| distance_transform | metric=chessboard | 0.574 | 0.052 | 10.950 | max=0 exact=307200/307200 | PASS |
| distance_transform | metric=octagonal | 0.547 | 0.060 | 9.061 | max=0 exact=307200/307200 | PASS |
| estimate_noise | Method=foerstner Percent=20 | 5.995 | 7.775 | 0.771 | sigma 0.37244/0.37244 rel=0 | PASS |
| estimate_noise | Method=immerkaer Percent=20 | 1.182 | 0.450 | 2.628 | sigma 5.71694/5.71694 rel=0 | PASS |
| estimate_noise | Method=least_squares Percent=20 | 11.201 | 14.307 | 0.783 | sigma 0.969452/0.969753 rel=0.00031132 | PASS |
| estimate_noise | Method=mean Percent=20 | 12.305 | 13.486 | 0.912 | sigma 1.13692/1.13684 rel=7.75336e-05 | PASS |
| connection | connectivity=8 (from threshold 0..128) | 0.014 | 0.017 | 0.825 | count 4/4 areasEqual=true | PASS |
| intensity | full image | 0.020 | 0.207 | 0.095 | mean diff=0 dev diff=0 | PASS |
| threshold_sub_pix | Threshold=128 | 3.197 | 0.435 | 7.349 | chains 113/157 pts 4028/4201 near mean=0.575151 max=55.9583 | DIFF |
| local_max_sub_pix | Filter=facet Sigma=1 Threshold=5 | 3.760 | 3.355 | 1.121 | points 648/648 bothDirMax=6.10352e-05 | PASS |
| local_max_sub_pix | Filter=gauss Sigma=1 Threshold=5 | 4.428 | 4.327 | 1.023 | points 1461/1461 bothDirMax=3.05176e-05 | PASS |
| local_min_sub_pix | Filter=facet Sigma=1 Threshold=5 | 3.949 | 3.597 | 1.098 | points 311/311 bothDirMax=3.05176e-05 | PASS |
| local_min_sub_pix | Filter=gauss Sigma=1 Threshold=5 | 3.832 | 3.848 | 0.996 | points 1659/1659 bothDirMax=6.10352e-05 | PASS |
| select_shape | feature=area 20<=a<=1e9 (from connection) | 0.004 | 0.015 | 0.297 | selected 1/1 areasEqual=true | PASS |
| shape_trans | Type=convex (from threshold 0..128) | 0.024 | 0.007 | 3.301 | area 306669/306669 symdiff=0 | PASS |
| fill_up | from threshold 0..128 | 0.043 | 0.026 | 1.672 | area 303494/303494 symdiff=0 | PASS |
| region_features | threshold 0..128 的 10 个特征 | 0.165 | 2.460 | 0.067 | 10/10 一致（HALCON 按句柄缓存，halMs 已扣除建区域 2.629 ms） | PASS |

合计：43/50 项在容差内。
