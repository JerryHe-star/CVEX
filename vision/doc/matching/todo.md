1. educeHalfHalcon 可以使用simd ,或者等价于 cv::resize(src, dst, Size(w/2,h/2), 0, 0, INTER_AREA) ？
2. HalconNoiseEstimate estimateNoiseHalcon(const cv::Mat& gray)  先把 方法抽出成 estimate_noise(Image : : Method, Percent : Sigma) 方式
3. 为什么 auto 下方法不一样 if (!minContrastAuto)
            ep.minContrast = params.minContrast;  // 字面值，含 0
        else
        {
            ep.minContrast =
                autoMinContrastValue > 0 ? autoMinContrastValue : ep.low * 0.25;
            ep.minContrast = std::min(ep.minContrast, ep.low);
        }
4. extractEdgesHalcon 是不是对应 halcon 的 edges_sub_pix (, Edges, 'canny', 1, 20, 40),为什么要两次，如果是 edges_sub_pix，仿照halcon 抽离成对外函数
5. 里面用到了  distance_transform ，也是单独抽离
6. createShapeModelImpl findShapeModelImpl 太长了，有些可以拆分成多个函数，这样更加规范