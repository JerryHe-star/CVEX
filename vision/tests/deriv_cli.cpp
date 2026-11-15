// derivate_gauss / derivate_vector_field 的测试入口（由 vision_tests 分发）。
//
// 用法：
//   vision_tests deriv dg  --image in.png --sigma 1.0 --component x --out out.bin
//   vision_tests deriv dg  --synth delta --size 129 --sigma 1.0 --component x --out out.bin
//   vision_tests deriv dvf --row-bin row.bin --col-bin col.bin --sigma 1.0 \
//                          --component mean_curvature --out out.bin
//   vision_tests deriv dvf --synth sphere --size 129 --sigma 1.0 --component curl --out out.bin
//
// 输出为 PSR1：magic "PSR1" + int32 W,H,C + float32 数据，与 halcon_ref 相同。
#include "test_cli.h"

#include "deriv_core.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

namespace
{

void usage()
{
    std::printf(
        "deriv_tools dg  --image FILE | --synth delta|ramp|quad|const|random --size N\n"
        "                [--quad a b c] --sigma S [S2] --component C --out FILE\n"
        "deriv_tools dvf --row-bin FILE --col-bin FILE |\n"
        "                --synth linear|quad|shear|sphere --size N\n"
        "                --sigma S [S2] --component curl|divergence|mean_curvature|gauss_curvature\n"
        "                --out FILE [--repeat N] [--threads N]\n");
}

bool writePsr1(const cv::Mat& img, const std::string& path)
{
    FILE* f = std::fopen(path.c_str(), "wb");
    if (!f)
    {
        std::fprintf(stderr, "cannot open %s\n", path.c_str());
        return false;
    }
    const char magic[4] = {'P', 'S', 'R', '1'};
    std::int32_t hdr[3] = {(std::int32_t)img.cols, (std::int32_t)img.rows,
                           (std::int32_t)img.channels()};
    std::fwrite(magic, 1, 4, f);
    std::fwrite(hdr, sizeof(hdr), 1, f);
    for (int r = 0; r < img.rows; ++r)
        std::fwrite(img.ptr<float>(r), sizeof(float),
                    (size_t)img.cols * img.channels(), f);
    std::fclose(f);
    return true;
}

bool readPsr1(const std::string& path, cv::Mat& img, std::string& err)
{
    FILE* f = std::fopen(path.c_str(), "rb");
    if (!f)
    {
        err = "cannot open " + path;
        return false;
    }
    char magic[4];
    std::int32_t hdr[3];
    if (std::fread(magic, 1, 4, f) != 4 || std::memcmp(magic, "PSR1", 4) != 0 ||
        std::fread(hdr, sizeof(hdr), 1, f) != 1)
    {
        std::fclose(f);
        err = "not a PSR1 file: " + path;
        return false;
    }
    const int w = hdr[0], h = hdr[1], c = hdr[2];
    if (w <= 0 || h <= 0 || c <= 0)
    {
        std::fclose(f);
        err = "invalid PSR1 header: " + path;
        return false;
    }
    std::vector<float> data((size_t)w * h * c);
    if (std::fread(data.data(), sizeof(float), data.size(), f) != data.size())
    {
        std::fclose(f);
        err = "truncated PSR1 file: " + path;
        return false;
    }
    std::fclose(f);
    if (c == 1)
        img = cv::Mat(h, w, CV_32F, data.data()).clone();
    else
    {
        cv::Mat tmp(h, w, CV_32FC(c), data.data());
        img = tmp.clone();
    }
    return true;
}

bool loadImage(const std::string& path, cv::Mat& img, std::string& err)
{
    img = cv::imread(path, cv::IMREAD_UNCHANGED);
    if (img.empty())
    {
        err = "cannot read image: " + path;
        return false;
    }
    if (img.channels() > 1)
    {
        cv::Mat ch;
        cv::extractChannel(img, ch, 0);
        img = ch;
    }
    return true;
}

bool parseQuad(int argc, char** argv, int& i, double& a, double& b, double& c)
{
    if (i + 3 >= argc)
        return false;
    a = std::atof(argv[++i]);
    b = std::atof(argv[++i]);
    c = std::atof(argv[++i]);
    return true;
}

cv::Mat makeSynthImage(const std::string& synth, int size, double qa, double qb,
                       double qc)
{
    cv::Mat img(size, size, CV_32F);
    const int cx = size / 2, cy = size / 2;
    for (int r = 0; r < size; ++r)
    {
        float* p = img.ptr<float>(r);
        for (int c = 0; c < size; ++c)
        {
            float v = 0.0f;
            if (synth == "delta")
                v = (r == cy && c == cx) ? 1.0f : 0.0f;
            else if (synth == "ramp")
                v = (float)(0.01 * r + 0.02 * c);
            else if (synth == "quad")
                v = (float)(0.001 * (qa * r * r + qb * r * c + qc * c * c));
            else if (synth == "const")
                v = 0.0f;
            else if (synth == "random")
            {
                double t = std::sin(12.9898 * r + 78.233 * c) * 43758.5453;
                v = (float)(t - std::floor(t));
            }
            p[c] = v;
        }
    }
    return img;
}

bool makeSynthVectorField(const std::string& synth, int size, cv::Mat& row,
                          cv::Mat& col)
{
    row.create(size, size, CV_32F);
    col.create(size, size, CV_32F);
    const double cx = 0.5 * size, cy = 0.5 * size;
    for (int r = 0; r < size; ++r)
    {
        float* pr = row.ptr<float>(r);
        float* pc = col.ptr<float>(r);
        for (int c = 0; c < size; ++c)
        {
            const double x = c - cx, y = r - cy;
            double u = 0.0, v = 0.0;
            if (synth == "linear")
            {
                u = 0.02 * y - 0.01 * x + 0.1;   // Row
                v = -0.01 * y + 0.03 * x - 0.2;  // Col
            }
            else if (synth == "quad")
            {
                u = 0.001 * (2.0 * y + 0.5 * x) + 0.01;
                v = 0.001 * (0.5 * y + 4.0 * x) - 0.02;
            }
            else if (synth == "shear")
            {
                u = 0.05 * x;
                v = 0.02 * y;
            }
            else if (synth == "sphere")
            {
                const double R = 40.0;
                const double q = R * R - x * x - y * y;
                const double z = std::sqrt(q > 1e-9 ? q : 1e-9);
                u = -y / z;
                v = -x / z;
            }
            else
            {
                return false;
            }
            pr[c] = (float)u;
            pc[c] = (float)v;
        }
    }
    return true;
}

} // namespace

int runDerivCli(int argc, char** argv)
{
    if (argc < 2)
    {
        usage();
        return 2;
    }
    const std::string op = argv[1];
    if (op != "dg" && op != "dvf")
    {
        usage();
        return 2;
    }

    std::string imagePath, rowBin, colBin, rowImage, colImage;
    std::string synth, component = "none", outPath;
    double sigmaCol = -1.0, sigmaRow = -1.0;
    double qa = 1.0, qb = 0.5, qc = 2.0;
    int size = 129, repeat = 1, threads = 0;

    for (int i = 2; i < argc; ++i)
    {
        const std::string k = argv[i];
        if (k == "--image" && i + 1 < argc) imagePath = argv[++i];
        else if (k == "--row-bin" && i + 1 < argc) rowBin = argv[++i];
        else if (k == "--col-bin" && i + 1 < argc) colBin = argv[++i];
        else if (k == "--row-image" && i + 1 < argc) rowImage = argv[++i];
        else if (k == "--col-image" && i + 1 < argc) colImage = argv[++i];
        else if (k == "--synth" && i + 1 < argc) synth = argv[++i];
        else if (k == "--component" && i + 1 < argc) component = argv[++i];
        else if (k == "--out" && i + 1 < argc) outPath = argv[++i];
        else if (k == "--size" && i + 1 < argc) size = std::max(3, std::atoi(argv[++i]));
        else if (k == "--repeat" && i + 1 < argc) repeat = std::max(1, std::atoi(argv[++i]));
        else if (k == "--threads" && i + 1 < argc) threads = std::atoi(argv[++i]);
        else if (k == "--quad")
        {
            if (!parseQuad(argc, argv, i, qa, qb, qc))
            {
                usage();
                return 2;
            }
        }
        else if (k == "--sigma" && i + 1 < argc)
        {
            sigmaCol = std::atof(argv[++i]);
            sigmaRow = (i + 1 < argc && argv[i + 1][0] != '-')
                           ? std::atof(argv[++i])
                           : sigmaCol;
        }
        else
        {
            std::fprintf(stderr, "unknown option: %s\n", k.c_str());
            usage();
            return 2;
        }
    }

    if (outPath.empty() || sigmaCol < 0)
    {
        usage();
        return 2;
    }

    DerivOptions opt;
    opt.sigmaCol = sigmaCol;
    opt.sigmaRow = sigmaRow;
    opt.threads = threads;

    try
    {
        cv::Mat dst, img, row, col;
        std::string err;

        // 输入只准备一次，计时只包含算子本身。
        if (op == "dg")
        {
            if (!imagePath.empty())
            {
                if (!loadImage(imagePath, img, err))
                {
                    std::fprintf(stderr, "%s\n", err.c_str());
                    return 3;
                }
            }
            else
            {
                if (synth.empty())
                {
                    usage();
                    return 2;
                }
                img = makeSynthImage(synth, size, qa, qb, qc);
            }
        }
        else
        {
            if (!rowBin.empty() || !colBin.empty())
            {
                if (!readPsr1(rowBin, row, err) || !readPsr1(colBin, col, err))
                {
                    std::fprintf(stderr, "%s\n", err.c_str());
                    return 3;
                }
            }
            else if (!rowImage.empty() || !colImage.empty())
            {
                if (!loadImage(rowImage, row, err) ||
                    !loadImage(colImage, col, err))
                {
                    std::fprintf(stderr, "%s\n", err.c_str());
                    return 3;
                }
            }
            else
            {
                if (synth.empty())
                {
                    usage();
                    return 2;
                }
                if (!makeSynthVectorField(synth, size, row, col))
                {
                    std::fprintf(stderr, "unknown vector field synth: %s\n",
                                 synth.c_str());
                    return 2;
                }
            }
        }

        const auto t0 = std::chrono::steady_clock::now();
        for (int rep = 0; rep < repeat; ++rep)
        {
            if (op == "dg")
            {
                if (!derivateGauss(img, component, opt, dst, err))
                {
                    std::fprintf(stderr, "%s\n", err.c_str());
                    return 3;
                }
            }
            else
            {
                if (!derivateVectorField(row, col, component, opt, dst, err))
                {
                    std::fprintf(stderr, "%s\n", err.c_str());
                    return 3;
                }
            }
        }
        const double ms = std::chrono::duration<double, std::milli>(
                              std::chrono::steady_clock::now() - t0)
                              .count() /
                          repeat;

        if (!writePsr1(dst, outPath))
            return 3;

        double mn = 0, mx = 0;
        cv::minMaxLoc(dst.reshape(1), &mn, &mx);
        std::printf("INFO op=%s size=%dx%d channels=%d component=%s\n", op.c_str(),
                    dst.cols, dst.rows, dst.channels(), component.c_str());
        std::printf("TIME total=%.3fms min=%.9g max=%.9g\n", ms, mn, mx);
        std::printf("RESULT ok\n");
    }
    catch (const cv::Exception& e)
    {
        std::fprintf(stderr, "OpenCV error: %s\n", e.what());
        return 3;
    }
    return 0;
}
