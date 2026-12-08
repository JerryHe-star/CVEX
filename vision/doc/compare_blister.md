# HALCON 20.11 对照报告

- 输入：blister_albedo.png (512x512)
- 生成：vision_compare（本实现 vs HALCON 20.11）
- 说明：`ratio = ours/HALCON`，<1 表示我们更快；图像 `max` 为最大绝对差，XLD 为最近点距离（px）。

| 组 | 参数 | 我们 ms | HALCON ms | 比值 | 精度 | 判定 |
|---|---|---:|---:|---:|---|---|
| gauss_filter | Size=3 | 0.208 | 0.146 | 1.425 | max=0 mean=0 exact=262144/262144 | PASS |
| gauss_filter | Size=5 | 0.259 | 0.162 | 1.602 | max=0 mean=0 exact=262144/262144 | PASS |
| gauss_filter | Size=7 | 0.263 | 0.221 | 1.190 | max=0 mean=0 exact=262144/262144 | PASS |
| gauss_filter | Size=9 | 0.248 | 0.310 | 0.799 | max=0 mean=0 exact=262144/262144 | PASS |
| gauss_filter | Size=11 | 0.283 | 0.325 | 0.872 | max=0 mean=0 exact=262144/262144 | PASS |
| smooth_image | Filter=gauss Alpha=1.0 | 0.232 | 0.386 | 0.601 | max=0 mean=0 exact=262144/262144 | PASS |
| smooth_image | Filter=deriche1 Alpha=1.0 | 1.499 | 0.762 | 1.966 | max=1 mean=9.53674e-05 exact=262119/262144 | PASS |
| smooth_image | Filter=deriche2 Alpha=1.0 | 1.582 | 0.842 | 1.878 | max=0 mean=0 exact=262144/262144 | PASS |
| sobel_amp | FilterType=sum_abs Size=3 | 0.048 | 0.092 | 0.519 | max=0 mean=0 exact=262144/262144 | PASS |
| sobel_amp | FilterType=sum_sqrt Size=3 | 0.050 | 0.107 | 0.465 | max=0 mean=0 exact=262144/262144 | PASS |
| sobel_amp | FilterType=x Size=3 | 0.051 | 0.172 | 0.297 | max=0 mean=0 exact=262144/262144 | PASS |
| sobel_amp | FilterType=y Size=3 | 0.047 | 0.148 | 0.319 | max=0 mean=0 exact=262144/262144 | PASS |
| sobel_amp | FilterType=thin_sum_abs Size=3 | 0.078 | 0.478 | 0.164 | rows1..h-2 max=0 exact=261120/261120 | PASS |
| sobel_amp | FilterType=thin_max_abs Size=3 | 0.077 | 0.485 | 0.159 | rows1..h-2 max=0 exact=261120/261120 | PASS |
| derivate_gauss | component=x Sigma=1 | 0.142 | 0.164 | 0.865 | max=1.52588e-05 mean=2.14247e-06 exact=26591/262144 scale=78.9965 rel=1.93158e-07 | PASS |
| derivate_gauss | component=y Sigma=1 | 0.090 | 0.167 | 0.540 | max=1.52588e-05 mean=1.98866e-06 exact=28830/262144 scale=77.3808 rel=1.97191e-07 | PASS |
| derivate_gauss | component=xx Sigma=1 | 0.157 | 0.193 | 0.818 | max=2.54512e-05 mean=3.22317e-06 exact=15982/262144 scale=79.2177 rel=3.21282e-07 | PASS |
| derivate_gauss | component=xy Sigma=1 | 0.131 | 0.182 | 0.716 | max=5.72205e-06 mean=3.03779e-07 exact=71923/262144 scale=35.7215 rel=1.60185e-07 | PASS |
| derivate_gauss | component=yy Sigma=1 | 0.162 | 0.178 | 0.907 | max=2.09808e-05 mean=3.00319e-06 exact=15487/262144 scale=67.5608 rel=3.10547e-07 | PASS |
| edges_image | Filter=shen Alpha=1.0 (Amp) | 3.844 | 1.587 | 2.423 | max=1 mean=3.8147e-06 exact=262143/262144 ratio=1.0000 | PASS |
| edges_image | Filter=deriche1 Alpha=1.0 (Amp) | 3.761 | 1.974 | 1.905 | max=1 mean=0.00936127 exact=259690/262144 ratio=1.0000 | PASS |
| edges_image | Filter=deriche2 Alpha=1.0 (Amp) | 4.189 | 2.041 | 2.052 | max=1 mean=0.0116043 exact=259102/262144 ratio=1.0000 | PASS |
| edges_sub_pix | Filter=sobel Alpha=1 Low=20 High=40 | 30.956 | 38.645 | 0.801 | chains 23227/13587 pts 89587/73260 near mean=3.03349e-05 p95=0 max=1.20305 | DIFF |
| edges_sub_pix | Filter=shen Alpha=1 Low=20 High=40 | 28.134 | 29.753 | 0.946 | chains 4753/8986 pts 52638/57240 near mean=0.00940719 p95=0 max=4.54076 | DIFF |
| edges_sub_pix | Filter=deriche1 Alpha=1 Low=20 High=40 | 31.168 | 19.061 | 1.635 | chains 3003/4769 pts 41287/42458 near mean=0.00947591 p95=0 max=4.11457 | DIFF |
| edges_sub_pix | Filter=deriche2 Alpha=1 Low=20 High=40 | 32.444 | 38.558 | 0.841 | chains 17051/12021 pts 74829/66970 near mean=1.46052e-05 p95=0 max=0.959149 | DIFF |
| edges_sub_pix | Filter=lanser2 Alpha=1 Low=20 High=40 | 32.431 | 32.991 | 0.983 | chains 16625/11876 pts 73481/66062 near mean=2.57534e-07 p95=0 max=0.00142443 | DIFF |
| lines_gauss | Sigma=1.5 Low=3 High=8 light | 29.842 | 17.288 | 1.726 | chains 2547/3391 pts 17487/26695 near mean=1.06124 max=16.7261 | DIFF |
| threshold | Min=0 Max=128 | 0.116 | 0.134 | 0.866 | area 130032/130032 symdiff=0 | PASS |
| boundary | type=inner | 1.082 | 0.561 | 1.929 | area 54905/54905 symdiff=0 | PASS |
| boundary | type=outer | 1.077 | 0.498 | 2.163 | area 63240/63240 symdiff=0 | PASS |
| boundary | type=inner_filled | 3.184 | 3.324 | 0.958 | area 23192/23192 symdiff=0 | PASS |
| distance_transform | metric=city-block | 2.023 | 1.373 | 1.473 | max=0 exact=262144/262144 | PASS |
| distance_transform | metric=chessboard | 2.148 | 1.223 | 1.756 | max=0 exact=262144/262144 | PASS |
| distance_transform | metric=octagonal | 1.919 | 2.102 | 0.913 | max=0 exact=262144/262144 | PASS |
| estimate_noise | Method=foerstner Percent=20 | 4.212 | 6.013 | 0.701 | sigma 3.65748/3.65748 rel=0 | PASS |
| estimate_noise | Method=immerkaer Percent=20 | 0.988 | 0.484 | 2.042 | sigma 7.17986/7.17986 rel=0 | PASS |
| estimate_noise | Method=least_squares Percent=20 | 9.556 | 12.860 | 0.743 | sigma 8.9429/8.93416 rel=0.000977827 | PASS |
| estimate_noise | Method=mean Percent=20 | 9.418 | 12.274 | 0.767 | sigma 9.0179/9.04616 rel=0.00312381 | DIFF |
| connection | connectivity=8 (from threshold 0..128) | 0.757 | 0.387 | 1.955 | count 1481/1481 areasEqual=true | PASS |
| intensity | full image | 0.016 | 0.180 | 0.091 | mean diff=0 dev diff=0 | PASS |
| threshold_sub_pix | Threshold=128 | 13.495 | 14.452 | 0.934 | chains 4325/3306 pts 76636/75410 near mean=0.00167513 max=3.90217 | DIFF |
| local_max_sub_pix | Filter=facet Sigma=1 Threshold=5 | 5.213 | 4.751 | 1.097 | points 2176/2176 bothDirMax=4.31584e-05 | PASS |
| local_max_sub_pix | Filter=gauss Sigma=1 Threshold=5 | 5.125 | 5.567 | 0.920 | points 5874/5874 bothDirMax=3.05176e-05 | PASS |
| local_min_sub_pix | Filter=facet Sigma=1 Threshold=5 | 5.107 | 4.819 | 1.060 | points 1243/1243 bothDirMax=3.07551e-05 | PASS |
| local_min_sub_pix | Filter=gauss Sigma=1 Threshold=5 | 5.235 | 5.492 | 0.953 | points 4046/4046 bothDirMax=3.05176e-05 | PASS |
| select_shape | feature=area 20<=a<=1e9 (from connection) | 0.092 | 0.080 | 1.148 | selected 140/140 areasEqual=true | PASS |
| shape_trans | Type=convex (from threshold 0..128) | 0.061 | 0.035 | 1.729 | area 262144/262144 symdiff=0 | PASS |
| fill_up | from threshold 0..128 | 1.159 | 0.610 | 1.902 | area 190226/190226 symdiff=0 | PASS |
| region_features | threshold 0..128 的 10 个特征 | 2.847 | 19.924 | 0.143 | 10/10 一致（HALCON 按句柄缓存，halMs 已扣除建区域 220.318 ms） | PASS |

合计：42/50 项在容差内。
