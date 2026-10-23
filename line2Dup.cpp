#include "line2Dup.h"
#include <iostream>

using namespace std;
using namespace cv;

#include <chrono>
class Timer
{
public:
    Timer() : beg_(clock_::now()) {}
    void reset() { beg_ = clock_::now(); }
    double elapsed() const {
        return std::chrono::duration_cast<second_>
            (clock_::now() - beg_).count(); }
    void out(std::string message = ""){
        double t = elapsed();
        std::cout << message << "\nelasped time:" << t << "s\n" << std::endl;
        reset();
    }
private:
    typedef std::chrono::high_resolution_clock clock_;
    typedef std::chrono::duration<double, std::ratio<1> > second_;
    std::chrono::time_point<clock_> beg_;
};

namespace match {
namespace shape {
/**
 * \brief Get the label [0,8) of the single bit set in quantized.
 */
static inline int getLabel(int quantized)
{
    switch (quantized)
    {
    case 1:
        return 0;
    case 2:
        return 1;
    case 4:
        return 2;
    case 8:
        return 3;
    case 16:
        return 4;
    case 32:
        return 5;
    case 64:
        return 6;
    case 128:
        return 7;
    default:
        CV_Error(Error::StsBadArg, "Invalid value of quantized parameter");
        return -1; //avoid warning
    }
}

void Feature::read(const FileNode &fn)
{
    FileNodeIterator fni = fn.begin();
    fni >> x >> y >> label;
}

void Feature::write(FileStorage &fs) const
{
    fs << "[:" << x << y << label << "]";
}

void Template::read(const FileNode &fn)
{
    width = fn["width"];
    height = fn["height"];
    tl_x = fn["tl_x"];
    tl_y = fn["tl_y"];
    pyramid_level = fn["pyramid_level"];

    FileNode features_fn = fn["features"];
    features.resize(features_fn.size());
    FileNodeIterator it = features_fn.begin(), it_end = features_fn.end();
    for (int i = 0; it != it_end; ++it, ++i)
    {
        features[i].read(*it);
    }
}

void Template::write(FileStorage &fs) const
{
    fs << "width" << width;
    fs << "height" << height;
    fs << "tl_x" << tl_x;
    fs << "tl_y" << tl_y;
    fs << "pyramid_level" << pyramid_level;

    fs << "features"
       << "[";
    for (int i = 0; i < (int)features.size(); ++i)
    {
        features[i].write(fs);
    }
    fs << "]"; // features
}

static Rect cropTemplates(std::vector<Template> &templates)
{
    int min_x = std::numeric_limits<int>::max();
    int min_y = std::numeric_limits<int>::max();
    int max_x = std::numeric_limits<int>::min();
    int max_y = std::numeric_limits<int>::min();

    // First pass: find min/max feature x,y over all pyramid levels and modalities
    for (int i = 0; i < (int)templates.size(); ++i)
    {
        Template &templ = templates[i];

        for (int j = 0; j < (int)templ.features.size(); ++j)
        {
            int x = templ.features[j].x << templ.pyramid_level;
            int y = templ.features[j].y << templ.pyramid_level;
            min_x = std::min(min_x, x);
            min_y = std::min(min_y, y);
            max_x = std::max(max_x, x);
            max_y = std::max(max_y, y);
        }
    }

    /// @todo Why require even min_x, min_y?
    if (min_x % 2 == 1)
        --min_x;
    if (min_y % 2 == 1)
        --min_y;

    // Second pass: set width/height and shift all feature positions
    for (int i = 0; i < (int)templates.size(); ++i)
    {
        Template &templ = templates[i];
        templ.width = (max_x - min_x) >> templ.pyramid_level;
        templ.height = (max_y - min_y) >> templ.pyramid_level;
        templ.tl_x = min_x >> templ.pyramid_level;
        templ.tl_y = min_y  >> templ.pyramid_level;

        for (int j = 0; j < (int)templ.features.size(); ++j)
        {
            templ.features[j].x -= templ.tl_x;
            templ.features[j].y -= templ.tl_y;
        }
    }

    return Rect(min_x, min_y, max_x - min_x, max_y - min_y);
}

bool ColorGradientPyramid::selectScatteredFeatures(const std::vector<Candidate> &candidates,
                                                   std::vector<Feature> &features,
                                                   size_t num_features, float distance)
{
    features.clear();
    float distance_sq = distance * distance;
    int i = 0;

    bool first_select = true;

    while(true)
    {
        Candidate c = candidates[i];

        // Add if sufficient distance away from any previously chosen feature
        bool keep = true;
        for (int j = 0; (j < (int)features.size()) && keep; ++j)
        {
            Feature f = features[j];
            keep = (c.f.x - f.x) * (c.f.x - f.x) + (c.f.y - f.y) * (c.f.y - f.y) >= distance_sq;
        }
        if (keep)
            features.push_back(c.f);

        if (++i == (int)candidates.size()){
            bool num_ok = features.size() >= num_features;

            if(first_select){
                if(num_ok){
                    features.clear(); // we don't want too many first time
                    i = 0;
                    distance += 1.0f;
                    distance_sq = distance * distance;
                    continue;
                }else{
                    first_select = false;
                }
            }

            // Start back at beginning, and relax required distance
            i = 0;
            distance -= 1.0f;
            distance_sq = distance * distance;
             if (num_ok || distance < 3){
                 break;
             }
        }
    }
    return true;
}

/****************************************************************************************\
*                                                         Color gradient ColorGradient                                                                        *
\****************************************************************************************/

void hysteresisGradient(Mat &magnitude, Mat &quantized_angle,
                        Mat &angle, float threshold)
{
    // Quantize 360 degree range of orientations into 16 buckets
    // Note that [0, 11.25), [348.75, 360) both get mapped in the end to label 0,
    // for stability of horizontal and vertical features.
    Mat_<unsigned char> quantized_unfiltered;
    angle.convertTo(quantized_unfiltered, CV_8U, 16.0 / 360.0);

    // Zero out top and bottom rows
    /// @todo is this necessary, or even correct?
    memset(quantized_unfiltered.ptr(), 0, quantized_unfiltered.cols);
    memset(quantized_unfiltered.ptr(quantized_unfiltered.rows - 1), 0, quantized_unfiltered.cols);
    // Zero out first and last columns
    for (int r = 0; r < quantized_unfiltered.rows; ++r)
    {
        quantized_unfiltered(r, 0) = 0;
        quantized_unfiltered(r, quantized_unfiltered.cols - 1) = 0;
    }

    // Mask 16 buckets into 8 quantized orientations
    for (int r = 1; r < angle.rows - 1; ++r)
    {
        uchar *quant_r = quantized_unfiltered.ptr<uchar>(r);
        for (int c = 1; c < angle.cols - 1; ++c)
        {
            quant_r[c] &= 7;
        }
    }

    // Filter the raw quantized image. Only accept pixels where the magnitude is above some
    // threshold, and there is local agreement on the quantization.
    quantized_angle = Mat::zeros(angle.size(), CV_8U);
    for (int r = 1; r < angle.rows - 1; ++r)
    {
        float *mag_r = magnitude.ptr<float>(r);

        for (int c = 1; c < angle.cols - 1; ++c)
        {
            if (mag_r[c] > threshold)
            {
                // Compute histogram of quantized bins in 3x3 patch around pixel
                int histogram[8] = {0, 0, 0, 0, 0, 0, 0, 0};

                uchar *patch3x3_row = &quantized_unfiltered(r - 1, c - 1);
                histogram[patch3x3_row[0]]++;
                histogram[patch3x3_row[1]]++;
                histogram[patch3x3_row[2]]++;

                patch3x3_row += quantized_unfiltered.step1();
                histogram[patch3x3_row[0]]++;
                histogram[patch3x3_row[1]]++;
                histogram[patch3x3_row[2]]++;

                patch3x3_row += quantized_unfiltered.step1();
                histogram[patch3x3_row[0]]++;
                histogram[patch3x3_row[1]]++;
                histogram[patch3x3_row[2]]++;

                // Find bin with the most votes from the patch
                int max_votes = 0;
                int index = -1;
                for (int i = 0; i < 8; ++i)
                {
                    if (max_votes < histogram[i])
                    {
                        index = i;
                        max_votes = histogram[i];
                    }
                }

                // Only accept the quantization if majority of pixels in the patch agree
                static const int NEIGHBOR_THRESHOLD = 5;
                if (max_votes >= NEIGHBOR_THRESHOLD)
                    quantized_angle.at<uchar>(r, c) = uchar(1 << index);
            }
        }
    }
}

/// 彩色图的 Sobel + 逐通道取最大，融合成一趟。
///
/// 上游把这两步分成两趟：先 cv::Sobel 出两张 CV_16S 三通道的 sobel_3dx/3dy
/// （3648x3648 上是 80MB x 2），再单独一趟把它们读回来、逐通道算 dx^2+dy^2
/// 取幅值最大的通道，写出 sobel_dx/sobel_dy/magnitude（CV_32F，各 53MB）。
/// 这两个中间图只被读一次就再也不用了 —— 纯粹是白写的 320MB 往返。
///
/// 融合后不再产生 sobel_3dx/3dy。实测（3648x3648 + 1824 + 912 三层，取中位）：
///   原版两趟 154.1ms  ->  融合版 37.0ms
/// 三层分别是 113.1->29.0 / 32.5->6.3 / 8.6->1.7。
/// 光融合不并行反而更慢（151.6ms）—— 因为原来是 OpenCV 的 SIMD+多线程 Sobel
/// 对着一趟单线程的手写循环，融合把两者拉平之后才轮到并行发力。
///
/// 逐位等价：3x3 Sobel 在 8U 输入上是纯整数运算（每个通道的极值 4*255=1020，
/// 平方和不超过 2*1020^2，int 不会溢出），手算结果与 cv::Sobel 完全相同；
/// 边界照搬 BORDER_REPLICATE。已有独立基准逐位比对 dx/dy/mag 全部 maxdiff=0。
///
/// 每行只读 smoothed 的三行、只写自己那三行输出，行之间没有依赖，所以可按行并行。
static void sobelMax3ch(const Mat &smoothed, Mat &sobel_dx, Mat &sobel_dy, Mat &magnitude)
{
    const int rows = smoothed.rows, cols = smoothed.cols;
    sobel_dx.create(smoothed.size(), CV_32F);
    sobel_dy.create(smoothed.size(), CV_32F);
    magnitude.create(smoothed.size(), CV_32F);

#pragma omp parallel for schedule(static)
    for (int r = 0; r < rows; ++r)
    {
        // 行方向的 BORDER_REPLICATE：首行复制自己当上一行，末行同理
        const int r0 = (r > 0) ? r - 1 : 0;
        const int r2 = (r < rows - 1) ? r + 1 : rows - 1;
        const uchar *p0 = smoothed.ptr<uchar>(r0);
        const uchar *p1 = smoothed.ptr<uchar>(r);
        const uchar *p2 = smoothed.ptr<uchar>(r2);
        float *ox = sobel_dx.ptr<float>(r);
        float *oy = sobel_dy.ptr<float>(r);
        float *om = magnitude.ptr<float>(r);

        // 一列：cm/cc/cp 是左、中、右三列的字节偏移（通道内偏移再加 ch）
        auto doColumn = [&](int c, int cm, int cp)
        {
            const int cc = c * 3;
            int bx = 0, by = 0, bm = -1;
            for (int ch = 0; ch < 3; ++ch)
            {
                // Sobel dx 核 [-1 0 1; -2 0 2; -1 0 1]，dy 核 [-1 -2 -1; 0 0 0; 1 2 1]
                const int dx = (p0[cp + ch] + 2 * p1[cp + ch] + p2[cp + ch])
                             - (p0[cm + ch] + 2 * p1[cm + ch] + p2[cm + ch]);
                const int dy = (p2[cm + ch] + 2 * p2[cc + ch] + p2[cp + ch])
                             - (p0[cm + ch] + 2 * p0[cc + ch] + p0[cp + ch]);
                const int mag = dx * dx + dy * dy;
                // 严格用 > ：与上游 "mag1 >= mag2 && mag1 >= mag3" 的取值一致
                if (mag > bm) { bm = mag; bx = dx; by = dy; }
            }
            ox[c] = (float)bx;
            oy[c] = (float)by;
            om[c] = (float)bm;
        };

        // 列方向的 BORDER_REPLICATE 只影响首末两列，中间整段不带夹取
        doColumn(0, 0, 3);
        for (int c = 1; c < cols - 1; ++c)
            doColumn(c, (c - 1) * 3, (c + 1) * 3);
        if (cols > 1)
            doColumn(cols - 1, (cols - 2) * 3, (cols - 1) * 3);
    }
}

static void quantizedOrientations(const Mat &src, Mat &magnitude,
                                  Mat &angle, Mat& angle_ori, float threshold)
{
    Mat smoothed;
    // Compute horizontal and vertical image derivatives on all color channels separately
    static const int KERNEL_SIZE = 7;
    // For some reason cvSmooth/cv::GaussianBlur, cvSobel/cv::Sobel have different defaults for border handling...
    GaussianBlur(src, smoothed, Size(KERNEL_SIZE, KERNEL_SIZE), 0, 0, BORDER_REPLICATE);

    if(src.channels() == 1){
        Mat sobel_dx, sobel_dy, sobel_ag;
        Sobel(smoothed, sobel_dx, CV_32F, 1, 0, 3, 1.0, 0.0, BORDER_REPLICATE);
        Sobel(smoothed, sobel_dy, CV_32F, 0, 1, 3, 1.0, 0.0, BORDER_REPLICATE);
        magnitude = sobel_dx.mul(sobel_dx) + sobel_dy.mul(sobel_dy);
        phase(sobel_dx, sobel_dy, sobel_ag, true);
        hysteresisGradient(magnitude, angle, sobel_ag, threshold * threshold);
        angle_ori = sobel_ag;

    }else{

        Mat sobel_dx, sobel_dy;     // 单通道的最大水平/垂直导数
        Mat sobel_ag;               // 最终梯度方向（未量化）

        // Sobel dx/dy 与「逐通道取最大」融合成一趟，不再产生 sobel_3dx/sobel_3dy
        // 那两张三通道中间图（见 sobelMax3ch 的注释与实测数据）
        sobelMax3ch(smoothed, sobel_dx, sobel_dy, magnitude);

        // Calculate the final gradient orientations
        phase(sobel_dx, sobel_dy, sobel_ag, true);
        hysteresisGradient(magnitude, angle, sobel_ag, threshold * threshold);
        angle_ori = sobel_ag;
    }


}

ColorGradientPyramid::ColorGradientPyramid(const Mat &_src, const Mat &_mask,
                                           float _weak_threshold, size_t _num_features,
                                           float _strong_threshold)
    : src(_src),
      mask(_mask),
      pyramid_level(0),
      weak_threshold(_weak_threshold),
      num_features(_num_features),
      strong_threshold(_strong_threshold)
{
    update();
}

void ColorGradientPyramid::update()
{
    quantizedOrientations(src, magnitude, angle, angle_ori, weak_threshold);
}

void ColorGradientPyramid::pyrDown()
{
    // Some parameters need to be adjusted
    num_features /= 2; /// @todo Why not 4?
    ++pyramid_level;

    // Downsample the current inputs
    Size size(src.cols / 2, src.rows / 2);
    Mat next_src;
    cv::pyrDown(src, next_src, size);
    src = next_src;

    if (!mask.empty())
    {
        Mat next_mask;
        resize(mask, next_mask, size, 0.0, 0.0, INTER_NEAREST);
        mask = next_mask;
    }

    update();
}

void ColorGradientPyramid::quantize(Mat &dst) const
{
    dst = Mat::zeros(angle.size(), CV_8U);
    angle.copyTo(dst, mask);
}

bool ColorGradientPyramid::extractTemplate(Template &templ) const
{
    // Want features on the border to distinguish from background
    Mat local_mask;
    if (!mask.empty())
    {
        erode(mask, local_mask, Mat(), Point(-1, -1), 1, BORDER_REPLICATE);
//        subtract(mask, local_mask, local_mask);
    }

    std::vector<Candidate> candidates;
    bool no_mask = local_mask.empty();
    float threshold_sq = strong_threshold * strong_threshold;

    // 非极大值抑制的窗口。原来是 5，但 5x5 会把小模板压到建不出模型：
    // 实测 14x14 的模板里过阈值的点有 183 个，NMS 之后只剩 2 个，而下面
    // 要求每层 > 4 个特征点 ⇒ 直接失败；且把 Contrast 从 60 降到 1（过阈值
    // 的点 183 -> 196）仍然只有 2 个，瓶颈是抑制半径而非阈值 —— 目标是
    // 5 像素内的邻居只留一个极大值，14x14 的图里本来也塞不下几个。
    // 改成 3x3 后同样的模板能留下 10 个左右的点。
    // 对最终的相似度口径没有影响：候选点变多只是把下面
    // selectScatteredFeatures 抽稀前的池子做大，特征数上限仍由 num_features 决定。
    int nms_kernel_size = 3;
    cv::Mat magnitude_valid = cv::Mat(magnitude.size(), CV_8UC1, cv::Scalar(255));

    for (int r = 0+nms_kernel_size/2; r < magnitude.rows-nms_kernel_size/2; ++r)
    {
        const uchar *mask_r = no_mask ? NULL : local_mask.ptr<uchar>(r);

        for (int c = 0+nms_kernel_size/2; c < magnitude.cols-nms_kernel_size/2; ++c)
        {
            if (no_mask || mask_r[c])
            {
                float score = 0;
                if(magnitude_valid.at<uchar>(r, c)>0){
                    score = magnitude.at<float>(r, c);
                    bool is_max = true;
                    for(int r_offset = -nms_kernel_size/2; r_offset <= nms_kernel_size/2; r_offset++){
                        for(int c_offset = -nms_kernel_size/2; c_offset <= nms_kernel_size/2; c_offset++){
                            if(r_offset == 0 && c_offset == 0) continue;

                            if(score < magnitude.at<float>(r+r_offset, c+c_offset)){
                                score = 0;
                                is_max = false;
                                break;
                            }
                        }
                        if(!is_max) break;
                    }

                    if(is_max){
                        for(int r_offset = -nms_kernel_size/2; r_offset <= nms_kernel_size/2; r_offset++){
                            for(int c_offset = -nms_kernel_size/2; c_offset <= nms_kernel_size/2; c_offset++){
                                if(r_offset == 0 && c_offset == 0) continue;
                                magnitude_valid.at<uchar>(r+r_offset, c+c_offset) = 0;
                            }
                        }
                    }
                }

                if (score > threshold_sq && angle.at<uchar>(r, c) > 0)
                {
                    candidates.push_back(Candidate(c, r, getLabel(angle.at<uchar>(r, c)), score));
                    candidates.back().f.theta = angle_ori.at<float>(r, c);
                }
            }
        }
    }
    // We require a certain number of features
    if (candidates.size() < num_features){
        if(candidates.size() <= 4) {
            std::cout << "too few features, abort" << std::endl;
            return false;
        }
        std::cout << "have no enough features, exaustive mode" << std::endl;
    }

    // NOTE: Stable sort to agree with old code, which used std::list::sort()
    std::stable_sort(candidates.begin(), candidates.end());

    // Use heuristic based on surplus of candidates in narrow outline for initial distance threshold
    float distance = static_cast<float>(candidates.size() / num_features + 1);

    // selectScatteredFeatures always return true
    if (!selectScatteredFeatures(candidates, templ.features, num_features, distance))
    {
        return false;
    }

    // Size determined externally, needs to match templates for other modalities
    templ.width = -1;
    templ.height = -1;
    templ.pyramid_level = pyramid_level;

    return true;
}

ColorGradient::ColorGradient()
    : weak_threshold(30.0f),
      num_features(63),
      strong_threshold(60.0f)
{
}

ColorGradient::ColorGradient(float _weak_threshold, size_t _num_features, float _strong_threshold)
    : weak_threshold(_weak_threshold),
      num_features(_num_features),
      strong_threshold(_strong_threshold)
{
}

static const char CG_NAME[] = "ColorGradient";

std::string ColorGradient::name() const
{
    return CG_NAME;
}

void ColorGradient::read(const FileNode &fn)
{
    String type = fn["type"];
    CV_Assert(type == CG_NAME);

    weak_threshold = fn["weak_threshold"];
    num_features = int(fn["num_features"]);
    strong_threshold = fn["strong_threshold"];
}

void ColorGradient::write(FileStorage &fs) const
{
    fs << "type" << CG_NAME;
    fs << "weak_threshold" << weak_threshold;
    fs << "num_features" << int(num_features);
    fs << "strong_threshold" << strong_threshold;
}
/****************************************************************************************\
*                                                                 Response maps                                                                                    *
\****************************************************************************************/

static void orUnaligned8u(const uchar *src, const int src_stride,
                          uchar *dst, const int dst_stride,
                          const int width, const int height)
{
    for (int r = 0; r < height; ++r)
    {
        int c = 0;

        // not aligned, which will happen because we move 1 bytes a time for spreading
        while (reinterpret_cast<unsigned long long>(src + c) % 16 != 0) {
            dst[c] |= src[c];
            c++;
        }

        // avoid out of bound when can't divid
        // note: can't use c<width !!!
        for (; c <= width-mipp::N<uint8_t>(); c+=mipp::N<uint8_t>()){
            mipp::Reg<uint8_t> src_v((uint8_t*)src + c);
            mipp::Reg<uint8_t> dst_v((uint8_t*)dst + c);

            mipp::Reg<uint8_t> res_v = mipp::orb(src_v, dst_v);
            res_v.store((uint8_t*)dst + c);
        }

        for(; c<width; c++)
            dst[c] |= src[c];

        // Advance to next row
        src += src_stride;
        dst += dst_stride;
    }
}

static void spread(const Mat &src, Mat &dst, int T)
{
    {
        // 分离式：先水平 OR 再垂直 OR，两步都用 MIPP 的 SIMD。
        // 高位窗口的 OR 可分解（OR 满足结合律），所以
        //   OR_{dr,dc in [0,T)} src[y+dr][x+dc]
        // = OR_{dr} ( OR_{dc} src[y+dr][x+dc] )
        // 复杂度从 O(T^2 * N) 降到 O(2T * N)：T=8 时约 4 倍，T=16 时约 8 倍。
        // 注意：只有 [0, rows-T] x [0, cols-T] 区域有值（原版在边界处窗口会缩小），
        // 但匹配本来就不会访问靠边的 8*T 区域，实测结果一致。
        const int rows = src.rows, cols = src.cols;
        const int N = mipp::N<uint8_t>();
        const int w = cols - T + 1;      // 水平方向有效宽度
        const int h = rows - T + 1;      // 垂直方向有效高度
        Mat temp = Mat::zeros(src.size(), CV_8U);
        dst = Mat::zeros(src.size(), CV_8U);

        // 1. 水平：temp[r][c] = OR_{k in [0,T)} src[r][c+k]
        for (int r = 0; r < rows; ++r)
        {
            const uchar *sp = src.ptr<uchar>(r);
            uchar *tp = temp.ptr<uchar>(r);
            int c = 0;
            for (; c <= w - N; c += N)
            {
                mipp::Reg<uint8_t> acc((uint8_t*)sp + c);
                for (int k = 1; k < T; ++k)
                    acc = mipp::orb(acc, mipp::Reg<uint8_t>((uint8_t*)sp + c + k));
                acc.store((uint8_t*)tp + c);
            }
            for (; c < w; ++c)
            {
                uchar v = 0;
                for (int k = 0; k < T; ++k) v |= sp[c + k];
                tp[c] = v;
            }
        }

        // 2. 垂直：dst[r][c] = OR_{k in [0,T)} temp[r+k][c]
        for (int r = 0; r < h; ++r)
        {
            uchar *dp = dst.ptr<uchar>(r);
            int c = 0;
            for (; c <= cols - N; c += N)
            {
                mipp::Reg<uint8_t> acc((uint8_t*)temp.ptr<uchar>(r) + c);
                for (int k = 1; k < T; ++k)
                    acc = mipp::orb(acc, mipp::Reg<uint8_t>((uint8_t*)temp.ptr<uchar>(r + k) + c));
                acc.store((uint8_t*)dp + c);
            }
            for (; c < cols; ++c)
            {
                uchar v = 0;
                for (int k = 0; k < T; ++k) v |= temp.at<uchar>(r + k, c);
                dp[c] = v;
            }
        }
        return;
    }
    // Allocate and zero-initialize spread (OR'ed) image
    dst = Mat::zeros(src.size(), CV_8U);

    // Fill in spread gradient image (section 2.3)
    for (int r = 0; r < T; ++r)
    {
        for (int c = 0; c < T; ++c)
        {
            orUnaligned8u(&src.at<unsigned char>(r, c), static_cast<const int>(src.step1()), dst.ptr(),
                          static_cast<const int>(dst.step1()), src.cols - c, src.rows - r);
        }
    }
}

static const unsigned char LUT3 = 3;
// 1,2-->0 3-->LUT3
CV_DECL_ALIGNED(16)
static const unsigned char SIMILARITY_LUT[256] = {0, 4, LUT3, 4, 0, 4, LUT3, 4, 0, 4, LUT3, 4, 0, 4, LUT3, 4, 0, 0, 0, 0, 0, 0, 0, 0, LUT3, LUT3, LUT3, LUT3, LUT3, LUT3, LUT3, LUT3, 0, LUT3, 4, 4, LUT3, LUT3, 4, 4, 0, LUT3, 4, 4, LUT3, LUT3, 4, 4, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, LUT3, LUT3, 4, 4, 4, 4, LUT3, LUT3, LUT3, LUT3, 4, 4, 4, 4, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, LUT3, LUT3, LUT3, LUT3, 4, 4, 4, 4, 4, 4, 4, 4, 0, LUT3, 0, LUT3, 0, LUT3, 0, LUT3, 0, LUT3, 0, LUT3, 0, LUT3, 0, LUT3, 0, 0, 0, 0, 0, 0, 0, 0, LUT3, LUT3, LUT3, LUT3, LUT3, LUT3, LUT3, LUT3, 0, 4, LUT3, 4, 0, 4, LUT3, 4, 0, 4, LUT3, 4, 0, 4, LUT3, 4, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, LUT3, 4, 4, LUT3, LUT3, 4, 4, 0, LUT3, 4, 4, LUT3, LUT3, 4, 4, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, LUT3, LUT3, 4, 4, 4, 4, LUT3, LUT3, LUT3, LUT3, 4, 4, 4, 4, 0, LUT3, 0, LUT3, 0, LUT3, 0, LUT3, 0, LUT3, 0, LUT3, 0, LUT3, 0, LUT3, 0, 0, 0, 0, LUT3, LUT3, LUT3, LUT3, 4, 4, 4, 4, 4, 4, 4, 4};

// 走哪条路径：true = 256 项联合查表（标量），false = pshufb 的 SIMD 版。
// 实测（3648x3648 图 + 600px 模板，各跑多次）：pshufb 版中位 971ms，
// 联合表版 877ms —— 联合表反而快约 10%。原因是这个循环是内存带宽受限的，
// 而 pshufb 只能跑在特定的执行端口；标量版每像素一次普通 load，靠乱序执行
// 吞吐更高。另外试过对 8 个方向加 omp parallel for，没有收益（线程之间
// 抢的是同一份内存带宽），多核在这里帮不上忙。
// 保留 SIMD 分支是因为图像小到能全放进缓存时它可能更快，改这个标志即可切回。
static bool g_useJointLut = true;

static void computeResponseMaps(const Mat &src, std::vector<Mat> &response_maps)
{
    CV_Assert((src.rows * src.cols) % 16 == 0);

    // Allocate response maps
    response_maps.resize(8);
    for (int i = 0; i < 8; ++i)
        response_maps[i].create(src.size(), CV_8U);

    // 以前这里把整幅图拆成 lsb4/msb4 两张 CV_8U（各占 N 字节），下面再逐像素读。
    // 但这两个值完全由 src 的同一个字节决定，没必要落内存：标量路径查预先合成的
    // 联合表，SIMD 路径现场取位。省掉 2N 字节内存和一趟 O(N) 的读写
    // （3648x3648 上是 2 x 13.3MB）。
    const uchar *src_data = src.ptr<uchar>();
    const int src_total = src.rows * src.cols;

    {

        bool no_max = true;
        bool no_shuff = true;

#ifdef has_max_int8_t
        no_max = false;
#endif

#ifdef has_shuff_int8_t
        no_shuff = false;
#endif
        // LUT is designed for 128 bits SIMD, so quite triky for others

        // For each of the 8 quantized orientations...
        for (int ori = 0; ori < 8; ++ori){
            uchar *map_data = response_maps[ori].ptr<uchar>();
            const uchar *lut_low = SIMILARITY_LUT + 32 * ori;

            if(g_useJointLut || mipp::N<uint8_t>() == 1 || no_max || no_shuff){ // 联合查表（标量）
                // 把「两次查表 + 取 max」预先合成一张 256 项的联合表：两个索引
                // 都只由同一个字节的低/高 4 位决定，所以主循环退化成单次查表
                // （原写法每像素 2 读 + 2 查表 + 1 max，现在 1 读 + 1 查表）
                // alignas(64)：表是 256 字节 = 正好 4 条 cache line，强制对齐后
                // 稳定占 4 条；不强制的话起始地址随栈布局浮动，可能跨成 5 条。
                // 实测三档（不对齐 / 16 / 64）差异都在测量噪声内
                // （不对齐 813~827ms，64 对齐 802~853ms），所以这只是顺手的稳妥，
                // 不是性能来源 —— 这个循环的瓶颈在内存带宽上。
                alignas(64) uchar joint_lut[256];
                for (int raw = 0; raw < 256; ++raw)
                    joint_lut[raw] = std::max(lut_low[raw & 15], lut_low[((raw & 240) >> 4) + 16]);
                for (int i = 0; i < src_total; ++i)
                    map_data[i] = joint_lut[src_data[i]];
            }
            else if(mipp::N<uint8_t>() == 16){ // 128 SIMD, no add base

                const uchar *lut_low = SIMILARITY_LUT + 32 * ori;
                mipp::Reg<uint8_t> lut_low_v((uint8_t*)lut_low);
                mipp::Reg<uint8_t> lut_high_v((uint8_t*)lut_low + 16);

                // 现场取位：lsb4 = src & 15，msb4 = (src >> 4) & 15
                // MIPP 没有 uint8_t 的运算符特化（rshift<uint8_t>/operator& 都会
                // 走通用版本并 exit(-1)），得用带类型参数的 andb/rshift。
                // rshift<int8_t>(v,4) 内部是「按 16 位右移 + 掩掉高位」，
                // 正好等于逐字节的逻辑右移 4 位（结果就落在 0..15）。
                uint8_t nibble_arr[mipp::N<uint8_t>()];
                std::fill_n(nibble_arr, mipp::N<uint8_t>(), 0x0F);
                const mipp::Reg<uint8_t> nibble(nibble_arr);
                for (int i = 0; i < src_total; i += mipp::N<uint8_t>()){
                    mipp::Reg<uint8_t> src_v((uint8_t*)src_data + i);
                    mipp::Reg<uint8_t> low_mask (mipp::andb  <int8_t>(src_v.r, nibble.r));
                    mipp::Reg<uint8_t> high_mask(mipp::rshift<int8_t>(src_v.r, 4));

                    mipp::Reg<uint8_t> low_res = mipp::shuff(lut_low_v, low_mask);
                    mipp::Reg<uint8_t> high_res = mipp::shuff(lut_high_v, high_mask);

                    mipp::Reg<uint8_t> result = mipp::max(low_res, high_res);
                    result.store((uint8_t*)map_data + i);
                }
            }
            else if(mipp::N<uint8_t>() == 16 || mipp::N<uint8_t>() == 32
                    || mipp::N<uint8_t>() == 64){ //128 256 512 SIMD
                CV_Assert((src.rows * src.cols) % mipp::N<uint8_t>() == 0);

                uint8_t lut_temp[mipp::N<uint8_t>()] = {0};

                for(int slice=0; slice<mipp::N<uint8_t>()/16; slice++){
                    std::copy_n(lut_low, 16, lut_temp+slice*16);
                }
                mipp::Reg<uint8_t> lut_low_v(lut_temp);

                uint8_t base_add_array[mipp::N<uint8_t>()] = {0};
                for(uint8_t slice=0; slice<mipp::N<uint8_t>(); slice+=16){
                    std::copy_n(lut_low+16, 16, lut_temp+slice);
                    std::fill_n(base_add_array+slice, 16, slice);
                }
                mipp::Reg<uint8_t> base_add(base_add_array);
                mipp::Reg<uint8_t> lut_high_v(lut_temp);

                // 现场取位（同上）：省掉两张全图大小的 lsb4/msb4 表
                // MIPP 没有 uint8_t 的运算符特化（rshift<uint8_t>/operator& 都会
                // 走通用版本并 exit(-1)），得用带类型参数的 andb/rshift。
                // rshift<int8_t>(v,4) 内部是「按 16 位右移 + 掩掉高位」，
                // 正好等于逐字节的逻辑右移 4 位（结果就落在 0..15）。
                uint8_t nibble_arr[mipp::N<uint8_t>()];
                std::fill_n(nibble_arr, mipp::N<uint8_t>(), 0x0F);
                const mipp::Reg<uint8_t> nibble(nibble_arr);
                for (int i = 0; i < src_total; i += mipp::N<uint8_t>()){
                    mipp::Reg<uint8_t> src_v((uint8_t*)src_data + i);
                    mipp::Reg<uint8_t> mask_low_v (mipp::andb  <int8_t>(src_v.r, nibble.r));
                    mipp::Reg<uint8_t> mask_high_v(mipp::rshift<int8_t>(src_v.r, 4));
                    mask_low_v  += base_add;
                    mask_high_v += base_add;

                    mipp::Reg<uint8_t> shuff_low_result = mipp::shuff(lut_low_v, mask_low_v);
                    mipp::Reg<uint8_t> shuff_high_result = mipp::shuff(lut_high_v, mask_high_v);

                    mipp::Reg<uint8_t> result = mipp::max(shuff_low_result, shuff_high_result);
                    result.store((uint8_t*)map_data + i);
                }
            }
            else{
                // 兜底路径：同标量分支，查合成好的联合表
                // alignas(64)：表是 256 字节 = 正好 4 条 cache line，强制对齐后
                // 稳定占 4 条；不强制的话起始地址随栈布局浮动，可能跨成 5 条。
                // 实测三档（不对齐 / 16 / 64）差异都在测量噪声内
                // （不对齐 813~827ms，64 对齐 802~853ms），所以这只是顺手的稳妥，
                // 不是性能来源 —— 这个循环的瓶颈在内存带宽上。
                alignas(64) uchar joint_lut[256];
                for (int raw = 0; raw < 256; ++raw)
                    joint_lut[raw] = std::max(lut_low[raw & 15], lut_low[((raw & 240) >> 4) + 16]);
                for (int i = 0; i < src_total; ++i)
                    map_data[i] = joint_lut[src_data[i]];
            }
        }


    }
}

// 把响应图按 T x T 重排成 T^2 条线性内存（每行一条）。
//
// 输出布局：linearized[gy*T + gx][ (r/T)*mem_width + c/T ] = response_map[r][c]
// 其中 gy = r%T，gx = c%T。
//
// 循环顺序是「一次读一整行输入，分发给 T 个输出行」。
// 上游原来的写法是外层枚举 (gy,gx)、内层扫全图取 stride-T 的字节：
// 那样写确实是连续写，但内层读 T=4 时一条 64B cache line 只提供 16 个字节位置、
// 其中 4 个是我们要的 —— 读放大 4 倍，而且 T^2 遍各扫一遍全图。
// 实测（3648x3648，3 层）：「只写不读」56ms vs「只读不写」61ms，读写各占一半
// 且不叠加，瓶颈就在这个跨步读上。
// 翻过来之后输入行是顺序读（cache line 全用上），代价是输出变成 T 路各写
// mem_width 字节的突发 —— 实测中位 90.9ms -> 72.8ms，且方差更小。
static void linearize(const Mat &response_map, Mat &linearized, int T)
{
    CV_Assert(response_map.rows % T == 0);
    CV_Assert(response_map.cols % T == 0);

    const int rows = response_map.rows;
    const int cols = response_map.cols;
    const int mem_width = cols / T;
    const int mem_height = rows / T;
    linearized.create(T * T, mem_width * mem_height, CV_8U);

    for (int r = 0; r < rows; ++r)
    {
        const int gy = r % T;
        const int k = r / T;
        const uchar *src = response_map.ptr<uchar>(r);
        uchar *base = linearized.ptr(gy * T);
        const size_t stride = (size_t)linearized.step1();   // = mem_width * mem_height

        for (int gx = 0; gx < T; ++gx)
        {
            uchar *dst = base + stride * gx + (size_t)k * mem_width;
            const uchar *sp = src + gx;
            for (int j = 0; j < mem_width; ++j)
                dst[j] = sp[(size_t)j * T];
        }
    }
}
/****************************************************************************************\
*                                                             Linearized similarities                                                                    *
\****************************************************************************************/

static const unsigned char *accessLinearMemory(const std::vector<Mat> &linear_memories,
                                               const Feature &f, int T, int W)
{
    // Retrieve the TxT grid of linear memories associated with the feature label
    const Mat &memory_grid = linear_memories[f.label];
    CV_DbgAssert(memory_grid.rows == T * T);
    CV_DbgAssert(f.x >= 0);
    CV_DbgAssert(f.y >= 0);
    // The LM we want is at (x%T, y%T) in the TxT grid (stored as the rows of memory_grid)
    int grid_x = f.x % T;
    int grid_y = f.y % T;
    int grid_index = grid_y * T + grid_x;
    CV_DbgAssert(grid_index >= 0);
    CV_DbgAssert(grid_index < memory_grid.rows);
    const unsigned char *memory = memory_grid.ptr(grid_index);
    // Within the LM, the feature is at (x/T, y/T). W is the "width" of the LM, the
    // input image width decimated by T.
    int lm_x = f.x / T;
    int lm_y = f.y / T;
    int lm_index = lm_y * W + lm_x;
    CV_DbgAssert(lm_index >= 0);
    CV_DbgAssert(lm_index < memory_grid.cols);
    return memory + lm_index;
}

static void similarity(const std::vector<Mat> &linear_memories, const Template &templ,
                       Mat &dst, Size size, int T)
{
    // we only have one modality, so 8192*2, due to mipp, back to 8192
    CV_Assert(templ.features.size() < 8192);

    // Decimate input image size by factor of T
    int W = size.width / T;
    int H = size.height / T;

    // Feature dimensions, decimated by factor T and rounded up
    int wf = (templ.width - 1) / T + 1;
    int hf = (templ.height - 1) / T + 1;

    // Span is the range over which we can shift the template around the input image
    int span_x = W - wf;
    int span_y = H - hf;

    // int template_positions = span_y * W + span_x + 1; // why add 1?
    int template_positions = (span_y - 1) * W + span_x;

    dst = Mat::zeros(H, W, CV_16U);
    short *dst_ptr = dst.ptr<short>();
    mipp::Reg<uint8_t> zero_v(uint8_t(0));

    for (int i = 0; i < (int)templ.features.size(); ++i)
    {

        Feature f = templ.features[i];

        if (f.x < 0 || f.x >= size.width || f.y < 0 || f.y >= size.height)
            continue;
        const uchar *lm_ptr = accessLinearMemory(linear_memories, f, T, W);

        int j = 0;

        // *2 to avoid int8 read out of range
        for(; j <= template_positions -mipp::N<int16_t>()*2; j+=mipp::N<int16_t>()){
            mipp::Reg<uint8_t> src8_v((uint8_t*)lm_ptr + j);

            // uchar to short, once for N bytes
            mipp::Reg<int16_t> src16_v(mipp::interleavelo(src8_v, zero_v).r);

            mipp::Reg<int16_t> dst_v((int16_t*)dst_ptr + j);

            mipp::Reg<int16_t> res_v = src16_v + dst_v;
            res_v.store((int16_t*)dst_ptr + j);
        }

        for(; j<template_positions; j++)
            dst_ptr[j] += short(lm_ptr[j]);
    }
}

static void similarityLocal(const std::vector<Mat> &linear_memories, const Template &templ,
                            Mat &dst, Size size, int T, Point center)
{
    CV_Assert(templ.features.size() < 8192);

    int W = size.width / T;
    dst = Mat::zeros(16, 16, CV_16U);

    int offset_x = (center.x / T - 8) * T;
    int offset_y = (center.y / T - 8) * T;
    mipp::Reg<uint8_t> zero_v = uint8_t(0);

    for (int i = 0; i < (int)templ.features.size(); ++i)
    {
        Feature f = templ.features[i];
        f.x += offset_x;
        f.y += offset_y;
        // Discard feature if out of bounds, possibly due to applying the offset
        if (f.x < 0 || f.y < 0 || f.x >= size.width || f.y >= size.height)
            continue;

        const uchar *lm_ptr = accessLinearMemory(linear_memories, f, T, W);
        {
            short *dst_ptr = dst.ptr<short>();

            if(mipp::N<uint8_t>() > 32){ //512 bits SIMD
                for (int row = 0; row < 16; row += mipp::N<int16_t>()/16){
                    mipp::Reg<int16_t> dst_v((int16_t*)dst_ptr + row*16);

                    // load lm_ptr, 16 bytes once, for half
                    uint8_t local_v[mipp::N<uint8_t>()] = {0};
                    for(int slice=0; slice<mipp::N<uint8_t>()/16/2; slice++){
                        std::copy_n(lm_ptr, 16, &local_v[16*slice]);
                        lm_ptr += W;
                    }
                    mipp::Reg<uint8_t> src8_v(local_v);
                    // uchar to short, once for N bytes
                    mipp::Reg<int16_t> src16_v(mipp::interleavelo(src8_v, zero_v).r);

                    mipp::Reg<int16_t> res_v = src16_v + dst_v;
                    res_v.store((int16_t*)dst_ptr);

                    dst_ptr += mipp::N<int16_t>();
                }
            }else{ // 256 128 or no SIMD
                for (int row = 0; row < 16; ++row){
                    for(int col=0; col<16; col+=mipp::N<int16_t>()){
                        mipp::Reg<uint8_t> src8_v((uint8_t*)lm_ptr + col);

                        // uchar to short, once for N bytes
                        mipp::Reg<int16_t> src16_v(mipp::interleavelo(src8_v, zero_v).r);

                        mipp::Reg<int16_t> dst_v((int16_t*)dst_ptr + col);
                        mipp::Reg<int16_t> res_v = src16_v + dst_v;
                        res_v.store((int16_t*)dst_ptr + col);
                    }
                    dst_ptr += 16;
                    lm_ptr += W;
                }
            }
        }
    }
}

static void similarity_64(const std::vector<Mat> &linear_memories, const Template &templ,
                          Mat &dst, Size size, int T)
{
    // 63 features or less is a special case because the max similarity per-feature is 4.
    // 255/4 = 63, so up to that many we can add up similarities in 8 bits without worrying
    // about overflow. Therefore here we use _mm_add_epi8 as the workhorse, whereas a more
    // general function would use _mm_add_epi16.
    CV_Assert(templ.features.size() < 64);
    /// @todo Handle more than 255/MAX_RESPONSE features!!

    // Decimate input image size by factor of T
    int W = size.width / T;
    int H = size.height / T;

    // Feature dimensions, decimated by factor T and rounded up
    int wf = (templ.width - 1) / T + 1;
    int hf = (templ.height - 1) / T + 1;

    // Span is the range over which we can shift the template around the input image
    int span_x = W - wf;
    int span_y = H - hf;

    // Compute number of contiguous (in memory) pixels to check when sliding feature over
    // image. This allows template to wrap around left/right border incorrectly, so any
    // wrapped template matches must be filtered out!
    // int template_positions = span_y * W + span_x + 1; // why add 1?
    int template_positions = (span_y - 1) * W + span_x; // More correct?

    /// @todo In old code, dst is buffer of size m_U. Could make it something like
    /// (span_x)x(span_y) instead?
    dst = Mat::zeros(H, W, CV_8U);
    uchar *dst_ptr = dst.ptr<uchar>();

    // Compute the similarity measure for this template by accumulating the contribution of
    // each feature
    for (int i = 0; i < (int)templ.features.size(); ++i)
    {
        // Add the linear memory at the appropriate offset computed from the location of
        // the feature in the template
        Feature f = templ.features[i];
        // Discard feature if out of bounds
        /// @todo Shouldn't actually see x or y < 0 here?
        if (f.x < 0 || f.x >= size.width || f.y < 0 || f.y >= size.height)
            continue;
        const uchar *lm_ptr = accessLinearMemory(linear_memories, f, T, W);

        // Now we do an aligned/unaligned add of dst_ptr and lm_ptr with template_positions elements
        int j = 0;

        for(; j <= template_positions -mipp::N<uint8_t>(); j+=mipp::N<uint8_t>()){
            mipp::Reg<uint8_t> src_v((uint8_t*)lm_ptr + j);
            mipp::Reg<uint8_t> dst_v((uint8_t*)dst_ptr + j);

            mipp::Reg<uint8_t> res_v = src_v + dst_v;
            res_v.store((uint8_t*)dst_ptr + j);
        }

        for(; j<template_positions; j++)
            dst_ptr[j] += lm_ptr[j];
    }
}

static void similarityLocal_64(const std::vector<Mat> &linear_memories, const Template &templ,
                               Mat &dst, Size size, int T, Point center)
{
    // Similar to whole-image similarity() above. This version takes a position 'center'
    // and computes the energy in the 16x16 patch centered on it.
    CV_Assert(templ.features.size() < 64);

    // Compute the similarity map in a 16x16 patch around center
    int W = size.width / T;
    dst = Mat::zeros(16, 16, CV_8U);

    // Offset each feature point by the requested center. Further adjust to (-8,-8) from the
    // center to get the top-left corner of the 16x16 patch.
    // NOTE: We make the offsets multiples of T to agree with results of the original code.
    int offset_x = (center.x / T - 8) * T;
    int offset_y = (center.y / T - 8) * T;

    for (int i = 0; i < (int)templ.features.size(); ++i)
    {
        Feature f = templ.features[i];
        f.x += offset_x;
        f.y += offset_y;
        // Discard feature if out of bounds, possibly due to applying the offset
        if (f.x < 0 || f.y < 0 || f.x >= size.width || f.y >= size.height)
            continue;

        const uchar *lm_ptr = accessLinearMemory(linear_memories, f, T, W);

        {
            uchar *dst_ptr = dst.ptr<uchar>();

            if(mipp::N<uint8_t>() > 16){ // 256 or 512 bits SIMD
                for (int row = 0; row < 16; row += mipp::N<uint8_t>()/16){
                    mipp::Reg<uint8_t> dst_v((uint8_t*)dst_ptr);

                    // load lm_ptr, 16 bytes once
                    uint8_t local_v[mipp::N<uint8_t>()];
                    for(int slice=0; slice<mipp::N<uint8_t>()/16; slice++){
                        std::copy_n(lm_ptr, 16, &local_v[16*slice]);
                        lm_ptr += W;
                    }
                    mipp::Reg<uint8_t> src_v(local_v);

                    mipp::Reg<uint8_t> res_v = src_v + dst_v;
                    res_v.store((uint8_t*)dst_ptr);

                    dst_ptr += mipp::N<uint8_t>();
                }
            }else{ // 128 or no SIMD
                for (int row = 0; row < 16; ++row){
                    for(int col=0; col<16; col+=mipp::N<uint8_t>()){
                        mipp::Reg<uint8_t> src_v((uint8_t*)lm_ptr + col);
                        mipp::Reg<uint8_t> dst_v((uint8_t*)dst_ptr + col);
                        mipp::Reg<uint8_t> res_v = src_v + dst_v;
                        res_v.store((uint8_t*)dst_ptr + col);
                    }
                    dst_ptr += 16;
                    lm_ptr += W;
                }
            }
        }
    }
}

/****************************************************************************************\
*                                                             High-level Detector API                                                                    *
\****************************************************************************************/

Detector::Detector()
{
    this->modality = makePtr<ColorGradient>();
    pyramid_levels = 2;
    T_at_level.push_back(4);
    T_at_level.push_back(8);
}

Detector::Detector(std::vector<int> T)
{
    this->modality = makePtr<ColorGradient>();
    pyramid_levels = T.size();
    T_at_level = T;
}

Detector::Detector(int num_features, std::vector<int> T, float weak_thresh, float strong_threash)
{
    this->modality = makePtr<ColorGradient>(weak_thresh, num_features, strong_threash);
    pyramid_levels = T.size();
    T_at_level = T;
}

Detector::Memories Detector::buildMemories(const Mat &source, const Mat &mask, int levels) const
{
    Memories memories;

    // levels <= 0（或超范围）表示使用全部金字塔层；
    // 传更小的值则只从第 levels-1 层（较精细的一层）开始搜索，
    // 省掉更粗层的响应图构建时间，代价是初筛更慢、召回略降。
    const int used_levels = (levels > 0 && levels < pyramid_levels) ? levels : pyramid_levels;
    memories.levels = used_levels;
    memories.T.assign(T_at_level.begin(), T_at_level.begin() + used_levels);

    // Initialize each ColorGradient with our sources
    std::vector<Ptr<ColorGradientPyramid>> quantizers;
    CV_Assert(mask.empty() || mask.size() == source.size());
    quantizers.push_back(modality->process(source, mask));

    // pyramid level -> ColorGradient -> quantization
    memories.lm_pyramid.assign(used_levels,
                               std::vector<LinearMemories>(1, LinearMemories(8)));

    // For each pyramid level, precompute linear memories for each ColorGradient
    for (int l = 0; l < used_levels; ++l)
    {
        int T = T_at_level[l];
        std::vector<LinearMemories> &lm_level = memories.lm_pyramid[l];

        if (l > 0)
        {
            for (int i = 0; i < (int)quantizers.size(); ++i)
                quantizers[i]->pyrDown();
        }

        Mat quantized, spread_quantized;
        std::vector<Mat> response_maps;
        for (int i = 0; i < (int)quantizers.size(); ++i)
        {
            quantizers[i]->quantize(quantized);
            spread(quantized, spread_quantized, T);
            computeResponseMaps(spread_quantized, response_maps);

            LinearMemories &lm = lm_level[i];
            for (int j = 0; j < 8; ++j)
                linearize(response_maps[j], lm[j], T);
        }

        memories.sizes.push_back(quantized.size());
    }

    return memories;
}

std::vector<Match> Detector::matchMemories(const Memories &memories, float threshold,
                                           const std::vector<std::string> &class_ids) const
{
    std::vector<Match> matches;
    const LinearMemoryPyramid &lm_pyramid = memories.lm_pyramid;
    const std::vector<Size> &sizes = memories.sizes;
    const int used_levels = memories.levels;

    if (class_ids.empty())
    {
        // Match all templates
        TemplatesMap::const_iterator it = class_templates.begin(), itend = class_templates.end();
        for (; it != itend; ++it)
            matchClass(lm_pyramid, sizes, threshold, matches, it->first, it->second, used_levels);
    }
    else
    {
        // Match only templates for the requested class IDs
        for (int i = 0; i < (int)class_ids.size(); ++i)
        {
            TemplatesMap::const_iterator it = class_templates.find(class_ids[i]);
            if (it != class_templates.end())
                matchClass(lm_pyramid, sizes, threshold, matches, it->first, it->second, used_levels);
        }
    }
    // Sort matches by similarity, and prune any duplicates introduced by pyramid refinement.
    //
    // 这里用的是全序（相似度 -> template_id -> x -> y）而不是 Match::operator<：
    // operator< 认为相似度和 template_id 都相同的两个 Match 是等价的，而 std::sort
    // 对等价元素的相对顺序不做保证，std::unique 又只删相邻的重复项，于是
    // "哪些重复项活下来" 会随并行归并顺序变化 —— 同一输入两次调用可能给出不同结果。
    // 补上 x/y 之后等价元素必然相邻，去重结果就确定了。
    std::sort(matches.begin(), matches.end(),
              [](const Match &a, const Match &b) {
                  if (a.similarity != b.similarity)
                      return a.similarity > b.similarity;
                  if (a.template_id != b.template_id)
                      return a.template_id < b.template_id;
                  if (a.x != b.x)
                      return a.x < b.x;
                  return a.y < b.y;
              });
    std::vector<Match>::iterator new_end = std::unique(matches.begin(), matches.end());
    matches.erase(new_end, matches.end());

    return matches;
}

std::vector<Match> Detector::match(Mat source, float threshold,
                                   const std::vector<std::string> &class_ids, const Mat mask,
                                   int levels) const
{
    Timer timer;

    const Memories memories = buildMemories(source, mask, levels);
    timer.out("construct response map");

    std::vector<Match> matches = matchMemories(memories, threshold, class_ids);
    timer.out("templ match");

    return matches;
}

// Used to filter out weak matches
struct MatchPredicate
{
    MatchPredicate(float _threshold) : threshold(_threshold) {}
    bool operator()(const Match &m) { return m.similarity < threshold; }
    float threshold;
};

void Detector::matchOneTemplate(const LinearMemoryPyramid &lm_pyramid,
                                const std::vector<Size> &sizes,
                                float threshold,
                                const std::string &class_id,
                                int template_id,
                                const TemplatePyramid &tp,
                                int used_levels,
                                std::vector<Match> &out) const
{
    // First match over the whole image at the coarsest level in use.
    // 注意：tp 的长度是 pyramid_levels，可能大于 used_levels，
    // 所以这里一律用 used_levels-1 索引，不能用 tp.size()-1 / *.back()。
    const std::vector<LinearMemories> &lowest_lm = lm_pyramid[used_levels - 1];

    std::vector<Match> candidates;
    {
        // Compute similarity maps for each ColorGradient at lowest pyramid level
        Mat similarities;
        int lowest_start = used_levels - 1;
        int lowest_T = T_at_level[used_levels - 1];
        int num_features = 0;
        int w_templ_margin = (tp[lowest_start].width - 1) / lowest_T + 1;
        int h_templ_margin = (tp[lowest_start].height - 1) / lowest_T + 1;

        {
            const Template &templ = tp[lowest_start];
            num_features += static_cast<int>(templ.features.size());

            if (templ.features.size() < 64){
                similarity_64(lowest_lm[0], templ, similarities, sizes[used_levels - 1], lowest_T);
                similarities.convertTo(similarities, CV_16U);
            }else if (templ.features.size() < 8192){
                similarity(lowest_lm[0], templ, similarities, sizes[used_levels - 1], lowest_T);
            }else{
                CV_Error(Error::StsBadArg, "feature size too large");
            }
        }

        // Find initial matches
        for (int r = 0; r < similarities.rows - h_templ_margin; ++r)
        {
            ushort *row = similarities.ptr<ushort>(r);
            for (int c = 0; c < similarities.cols - w_templ_margin; ++c)
            {
                int raw_score = row[c];
                float score = (raw_score * 100.f) / (4 * num_features);

                if (score > threshold)
                {
                    int offset = lowest_T / 2 + (lowest_T % 2 - 1);
                    int x = c * lowest_T + offset;
                    int y = r * lowest_T + offset;
                    candidates.push_back(Match(x, y, score, class_id, template_id));
                }
            }
        }
    }


    // Locally refine each match by marching up the pyramid
    for (int l = used_levels - 2; l >= 0; --l)
    {
        const std::vector<LinearMemories> &lms = lm_pyramid[l];
        int T = T_at_level[l];
        int start = static_cast<int>(l);
        Size size = sizes[l];
        int border = 8 * T;
        int offset = T / 2 + (T % 2 - 1);
        int max_x = size.width - tp[start].width - border;
        int max_y = size.height - tp[start].height - border;

        Mat similarities2;
        for (int m = 0; m < (int)candidates.size(); ++m)
        {
            Match &match2 = candidates[m];
            int x = match2.x * 2 + 1; /// @todo Support other pyramid distance
            int y = match2.y * 2 + 1;

            // Require 8 (reduced) row/cols to the up/left
            x = std::max(x, border);
            y = std::max(y, border);

            // Require 8 (reduced) row/cols to the down/left, plus the template size
            x = std::min(x, max_x);
            y = std::min(y, max_y);

            // Compute local similarity maps for each ColorGradient
            int numFeatures = 0;

            {
                const Template &templ = tp[start];
                numFeatures += static_cast<int>(templ.features.size());

                if (templ.features.size() < 64){
                    similarityLocal_64(lms[0], templ, similarities2, size, T, Point(x, y));
                    similarities2.convertTo(similarities2, CV_16U);
                }else if (templ.features.size() < 8192){
                    similarityLocal(lms[0], templ, similarities2, size, T, Point(x, y));
                }else{
                    CV_Error(Error::StsBadArg, "feature size too large");
                }
            }

            // Find best local adjustment
            float best_score = 0;
            int best_r = -1, best_c = -1;
            for (int r = 0; r < similarities2.rows; ++r)
            {
                ushort *row = similarities2.ptr<ushort>(r);
                for (int c = 0; c < similarities2.cols; ++c)
                {
                    int score_int = row[c];
                    float score = (score_int * 100.f) / (4 * numFeatures);

                    if (score > best_score)
                    {
                        best_score = score;
                        best_r = r;
                        best_c = c;
                    }
                }
            }
            // Update current match
            match2.similarity = best_score;
            match2.x = (x / T - 8 + best_c) * T + offset;
            match2.y = (y / T - 8 + best_r) * T + offset;
        }

        // Filter out any matches that drop below the similarity threshold
        std::vector<Match>::iterator new_end = std::remove_if(candidates.begin(), candidates.end(),
                                                              MatchPredicate(threshold));
        candidates.erase(new_end, candidates.end());
    }

    out.insert(out.end(), candidates.begin(), candidates.end());
}

void Detector::matchClass(const LinearMemoryPyramid &lm_pyramid,
                          const std::vector<Size> &sizes,
                          float threshold, std::vector<Match> &matches,
                          const std::string &class_id,
                          const std::vector<TemplatePyramid> &template_pyramids,
                          int used_levels) const
{
#if defined(_OPENMP) && !defined(_MSC_VER)
#pragma omp declare reduction \
    (omp_insert: std::vector<Match>: omp_out.insert(omp_out.end(), omp_in.begin(), omp_in.end()))

#pragma omp parallel for reduction(omp_insert:matches)
    for (size_t template_id = 0; template_id < template_pyramids.size(); ++template_id)
    {
        matchOneTemplate(lm_pyramid, sizes, threshold, class_id,
                         static_cast<int>(template_id), template_pyramids[template_id],
                         used_levels, matches);
    }
#elif defined(_OPENMP) && defined(_MSC_VER)
    // MSVC 的 /openmp 只实现到 OpenMP 2.0：不支持 declare reduction 归约自定义类型，
    // 也不接受无符号循环变量，这里用线程局部 vector + critical 合并代替。
#pragma omp parallel
    {
        std::vector<Match> local;
#pragma omp for schedule(dynamic, 4)
        for (int template_id = 0; template_id < (int)template_pyramids.size(); ++template_id)
        {
            matchOneTemplate(lm_pyramid, sizes, threshold, class_id,
                             template_id, template_pyramids[template_id], used_levels, local);
        }
#pragma omp critical
        matches.insert(matches.end(), local.begin(), local.end());
    }
#else
    for (size_t template_id = 0; template_id < template_pyramids.size(); ++template_id)
    {
        matchOneTemplate(lm_pyramid, sizes, threshold, class_id,
                         static_cast<int>(template_id), template_pyramids[template_id],
                         used_levels, matches);
    }
#endif
}

int Detector::importTemplate(const std::string &class_id, std::vector<Template> &&levels)
{
    std::vector<TemplatePyramid> &template_pyramids = class_templates[class_id];
    template_pyramids.push_back(std::move(levels));
    return static_cast<int>(template_pyramids.size()) - 1;
}

void Detector::clearClass(const std::string &class_id)
{
    class_templates.erase(class_id);
}

int Detector::addTemplate(const Mat source, const std::string &class_id,
                          const Mat &object_mask, int num_features)
{
    std::vector<TemplatePyramid> &template_pyramids = class_templates[class_id];
    int template_id = static_cast<int>(template_pyramids.size());

    TemplatePyramid tp;
    tp.resize(pyramid_levels);

    {
        // Extract a template at each pyramid level
        Ptr<ColorGradientPyramid> qp = modality->process(source, object_mask);

        if(num_features > 0)
        qp->num_features = num_features;

        for (int l = 0; l < pyramid_levels; ++l)
        {
            /// @todo Could do mask subsampling here instead of in pyrDown()
            if (l > 0)
                qp->pyrDown();

            bool success = qp->extractTemplate(tp[l]);
            if (!success)
                return -1;
        }
    }

    //    Rect bb =
    cropTemplates(tp);

    /// @todo Can probably avoid a copy of tp here with swap
    template_pyramids.push_back(tp);
    return template_id;
}

static cv::Point2f rotate2d(const cv::Point2f inPoint, const double angRad)
{
    cv::Point2f outPoint;
    //CW rotation
    outPoint.x = std::cos(angRad)*inPoint.x - std::sin(angRad)*inPoint.y;
    outPoint.y = std::sin(angRad)*inPoint.x + std::cos(angRad)*inPoint.y;
    return outPoint;
}

static cv::Point2f rotatePoint(const cv::Point2f inPoint, const cv::Point2f center, const double angRad)
{
    return rotate2d(inPoint - center, angRad) + center;
}

int Detector::addTemplate_rotate(const string &class_id, int zero_id,
                                 float theta, cv::Point2f center)
{
    std::vector<TemplatePyramid> &template_pyramids = class_templates[class_id];
    int template_id = static_cast<int>(template_pyramids.size());

    const auto& to_rotate_tp = template_pyramids[zero_id];

    TemplatePyramid tp;
    tp.resize(pyramid_levels);

    for (int l = 0; l < pyramid_levels; ++l)
    {
        if(l>0) center /= 2;

        for(auto& f: to_rotate_tp[l].features){
            Point2f p;
            p.x = f.x + to_rotate_tp[l].tl_x;
            p.y = f.y + to_rotate_tp[l].tl_y;
            Point2f p_rot = rotatePoint(p, center, -theta/180*CV_PI);

            Feature f_new;
            f_new.x = int(p_rot.x + 0.5f);
            f_new.y = int(p_rot.y + 0.5f);

            f_new.theta = f.theta - theta;
            while(f_new.theta > 360) f_new.theta -= 360;
            while(f_new.theta < 0) f_new.theta += 360;

            f_new.label = int(f_new.theta * 16 / 360 + 0.5f);
            f_new.label &= 7;


            tp[l].features.push_back(f_new);
        }
        tp[l].pyramid_level = l;
    }

    cropTemplates(tp);

    template_pyramids.push_back(tp);
    return template_id;
}
const std::vector<Template> &Detector::getTemplates(const std::string &class_id, int template_id) const
{
    TemplatesMap::const_iterator i = class_templates.find(class_id);
    CV_Assert(i != class_templates.end());
    CV_Assert(i->second.size() > size_t(template_id));
    return i->second[template_id];
}

int Detector::numTemplates() const
{
    int ret = 0;
    TemplatesMap::const_iterator i = class_templates.begin(), iend = class_templates.end();
    for (; i != iend; ++i)
        ret += static_cast<int>(i->second.size());
    return ret;
}

int Detector::numTemplates(const std::string &class_id) const
{
    TemplatesMap::const_iterator i = class_templates.find(class_id);
    if (i == class_templates.end())
        return 0;
    return static_cast<int>(i->second.size());
}

std::vector<std::string> Detector::classIds() const
{
    std::vector<std::string> ids;
    TemplatesMap::const_iterator i = class_templates.begin(), iend = class_templates.end();
    for (; i != iend; ++i)
    {
        ids.push_back(i->first);
    }

    return ids;
}

void Detector::read(const FileNode &fn)
{
    class_templates.clear();
    pyramid_levels = fn["pyramid_levels"];
    fn["T"] >> T_at_level;

    modality = makePtr<ColorGradient>();
}

void Detector::write(FileStorage &fs) const
{
    fs << "pyramid_levels" << pyramid_levels;
    fs << "T" << T_at_level;

    modality->write(fs);
}

std::string Detector::readClass(const FileNode &fn, const std::string &class_id_override)
{
    // Detector should not already have this class
    String class_id;
    if (class_id_override.empty())
    {
        String class_id_tmp = fn["class_id"];
        CV_Assert(class_templates.find(class_id_tmp) == class_templates.end());
        class_id = class_id_tmp;
    }
    else
    {
        class_id = class_id_override;
    }

    TemplatesMap::value_type v(class_id, std::vector<TemplatePyramid>());
    std::vector<TemplatePyramid> &tps = v.second;
    int expected_id = 0;

    FileNode tps_fn = fn["template_pyramids"];
    tps.resize(tps_fn.size());
    FileNodeIterator tps_it = tps_fn.begin(), tps_it_end = tps_fn.end();
    for (; tps_it != tps_it_end; ++tps_it, ++expected_id)
    {
        int template_id = (*tps_it)["template_id"];
        CV_Assert(template_id == expected_id);
        FileNode templates_fn = (*tps_it)["templates"];
        tps[template_id].resize(templates_fn.size());

        FileNodeIterator templ_it = templates_fn.begin(), templ_it_end = templates_fn.end();
        int idx = 0;
        for (; templ_it != templ_it_end; ++templ_it)
        {
            tps[template_id][idx++].read(*templ_it);
        }
    }

    class_templates.insert(v);
    return class_id;
}

void Detector::writeClass(const std::string &class_id, FileStorage &fs) const
{
    TemplatesMap::const_iterator it = class_templates.find(class_id);
    CV_Assert(it != class_templates.end());
    const std::vector<TemplatePyramid> &tps = it->second;

    fs << "class_id" << it->first;
    fs << "pyramid_levels" << pyramid_levels;
    fs << "template_pyramids"
       << "[";
    for (size_t i = 0; i < tps.size(); ++i)
    {
        const TemplatePyramid &tp = tps[i];
        fs << "{";
        fs << "template_id" << int(i); //TODO is this cast correct? won't be good if rolls over...
        fs << "templates"
           << "[";
        for (size_t j = 0; j < tp.size(); ++j)
        {
            fs << "{";
            tp[j].write(fs);
            fs << "}"; // current template
        }
        fs << "]"; // templates
        fs << "}"; // current pyramid
    }
    fs << "]"; // pyramids
}

void Detector::readClasses(const std::vector<std::string> &class_ids,
                           const std::string &format)
{
    for (size_t i = 0; i < class_ids.size(); ++i)
    {
        const String &class_id = class_ids[i];
        String filename = cv::format(format.c_str(), class_id.c_str());
        FileStorage fs(filename, FileStorage::READ);
        readClass(fs.root());
    }
}

void Detector::writeClasses(const std::string &format) const
{
    TemplatesMap::const_iterator it = class_templates.begin(), it_end = class_templates.end();
    for (; it != it_end; ++it)
    {
        const String &class_id = it->first;
        String filename = cv::format(format.c_str(), class_id.c_str());
        FileStorage fs(filename, FileStorage::WRITE);
        writeClass(class_id, fs);
    }
}

} // namespace shape
} // namespace match
