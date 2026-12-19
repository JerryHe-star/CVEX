#include "fit_surface.h"

#include "region_primitives.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

namespace hv {

namespace {

struct Sample
{
    double dr = 0.0;
    double dc = 0.0;
    double g = 0.0;
};

double pixelAt(const Image& img, int r, int c)
{
    switch (img.type())
    {
    case PixelType::Byte:
    case PixelType::Direction:
    case PixelType::Cyclic:
        return double(img.rowPtr<uint8_t>(r)[c]);
    case PixelType::Int2:
        return double(img.rowPtr<int16_t>(r)[c]);
    case PixelType::UInt2:
        return double(img.rowPtr<uint16_t>(r)[c]);
    case PixelType::Int4:
        return double(img.rowPtr<int32_t>(r)[c]);
    case PixelType::Float:
        return double(img.rowPtr<float>(r)[c]);
    default:
        throw std::invalid_argument("fit_surface: unsupported pixel type");
    }
}

bool solveLinear(double A[6][6], double b[6], int n, double x[6])
{
    double m[6][7];
    for (int i = 0; i < n; ++i)
    {
        for (int j = 0; j < n; ++j)
            m[i][j] = A[i][j];
        m[i][n] = b[i];
    }
    for (int col = 0; col < n; ++col)
    {
        int piv = col;
        for (int r = col + 1; r < n; ++r)
            if (std::fabs(m[r][col]) > std::fabs(m[piv][col]))
                piv = r;
        if (std::fabs(m[piv][col]) < 1e-18)
            return false;
        if (piv != col)
            for (int j = col; j <= n; ++j)
                std::swap(m[piv][j], m[col][j]);
        const double d = m[col][col];
        for (int j = col; j <= n; ++j)
            m[col][j] /= d;
        for (int r = 0; r < n; ++r)
        {
            if (r == col)
                continue;
            const double f = m[r][col];
            if (f == 0.0)
                continue;
            for (int j = col; j <= n; ++j)
                m[r][j] -= f * m[col][j];
        }
    }
    for (int i = 0; i < n; ++i)
        x[i] = m[i][n];
    return true;
}

void design(double dr, double dc, int order, double* x)
{
    if (order == 1)
    {
        x[0] = dr;
        x[1] = dc;
        x[2] = 1.0;
    }
    else
    {
        x[0] = dr * dr;
        x[1] = dc * dc;
        x[2] = dr * dc;
        x[3] = dr;
        x[4] = dc;
        x[5] = 1.0;
    }
}

double medianAbs(const std::vector<double>& v)
{
    if (v.empty())
        return 0.0;
    std::vector<double> a;
    a.reserve(v.size());
    for (double x : v)
        a.push_back(std::fabs(x));
    const size_t n = a.size();
    std::nth_element(a.begin(), a.begin() + n / 2, a.end());
    double m = a[n / 2];
    if ((n & 1) == 0)
    {
        std::nth_element(a.begin(), a.begin() + n / 2 - 1, a.end());
        m = 0.5 * (m + a[n / 2 - 1]);
    }
    return m;
}

bool fitPolynomial(const std::vector<Sample>& samples, int order,
                   const std::string& algorithm, int iterations,
                   double clippingFactor, std::vector<double>& beta)
{
    const int n = order == 1 ? 3 : 6;
    std::vector<double> w(samples.size(), 1.0);
    auto solveWeighted = [&]() {
        double A[6][6] = {};
        double b[6] = {};
        double x[6];
        for (size_t i = 0; i < samples.size(); ++i)
        {
            design(samples[i].dr, samples[i].dc, order, x);
            for (int r = 0; r < n; ++r)
            {
                for (int c = 0; c < n; ++c)
                    A[r][c] += w[i] * x[r] * x[c];
                b[r] += w[i] * x[r] * samples[i].g;
            }
        }
        double sol[6];
        if (!solveLinear(A, b, n, sol))
            return false;
        beta.assign(sol, sol + n);
        return true;
    };
    if (!solveWeighted())
        return false;
    if (algorithm != "regression")
    {
        for (int it = 0; it < std::max(0, iterations); ++it)
        {
            std::vector<double> resid(samples.size());
            for (size_t i = 0; i < samples.size(); ++i)
            {
                double x[6];
                design(samples[i].dr, samples[i].dc, order, x);
                double f = 0.0;
                for (int j = 0; j < n; ++j)
                    f += beta[size_t(j)] * x[j];
                resid[i] = samples[i].g - f;
            }
            const double scale = 1.4826 * medianAbs(resid);
            if (!(scale > 0.0))
            {
                std::fill(w.begin(), w.end(), 1.0);
                continue;
            }
            const double c = clippingFactor * scale;
            for (size_t i = 0; i < samples.size(); ++i)
            {
                const double a = std::fabs(resid[i]);
                if (algorithm == "tukey")
                {
                    if (a >= c)
                        w[i] = 0.0;
                    else
                    {
                        const double t = a / c;
                        w[i] = (1.0 - t * t) * (1.0 - t * t);
                    }
                }
                else
                    w[i] = (a <= c) ? 1.0 : c / a;
            }
            if (!solveWeighted())
                return false;
        }
    }
    return true;
}

std::vector<Sample> collect(const Image& image, const Region& region,
                            double& centerRow, double& centerCol)
{
    if (image.empty())
        throw std::invalid_argument("fit_surface: empty image");
    switch (image.type())
    {
    case PixelType::Byte:
    case PixelType::Int2:
    case PixelType::UInt2:
    case PixelType::Int4:
    case PixelType::Direction:
    case PixelType::Cyclic:
    case PixelType::Float:
        break;
    default:
        throw std::invalid_argument("fit_surface: unsupported pixel type");
    }
    const Region r = region.clipped(image.width(), image.height());
    const AreaInfo ac = areaCenter(r);
    centerRow = ac.row;
    centerCol = ac.col;
    std::vector<Sample> s;
    for (const Run& run : r.runs())
    {
        for (int c = int(run.cb); c <= int(run.ce); ++c)
        {
            Sample p;
            p.dr = double(run.row) - centerRow;
            p.dc = double(c) - centerCol;
            p.g = pixelAt(image, run.row, c);
            s.push_back(p);
        }
    }
    return s;
}

void validate(const std::string& algorithm, int iterations,
              double clippingFactor)
{
    if (algorithm != "regression" && algorithm != "huber" &&
        algorithm != "tukey")
        throw std::invalid_argument("fit_surface: invalid algorithm");
    if (iterations < 0)
        throw std::invalid_argument("fit_surface: Iterations must be >= 0");
    if (!(clippingFactor > 0.0))
        throw std::invalid_argument("fit_surface: ClippingFactor must be > 0");
}

} // namespace

FitSurfaceFirstResult fitSurfaceFirstOrder(
    const Image& image, const Region& region, const std::string& algorithm,
    int iterations, double clippingFactor)
{
    validate(algorithm, iterations, clippingFactor);
    FitSurfaceFirstResult out;
    double cr = 0.0, cc = 0.0;
    const std::vector<Sample> s = collect(image, region, cr, cc);
    if (s.empty())
        return out;
    std::vector<double> beta;
    if (!fitPolynomial(s, 1, algorithm, iterations, clippingFactor, beta))
        throw std::runtime_error("fit_surface_first_order: singular fit");
    out.alpha = beta[0];
    out.beta = beta[1];
    out.gamma = beta[2];
    return out;
}

FitSurfaceSecondResult fitSurfaceSecondOrder(
    const Image& image, const Region& region, const std::string& algorithm,
    int iterations, double clippingFactor)
{
    validate(algorithm, iterations, clippingFactor);
    FitSurfaceSecondResult out;
    double cr = 0.0, cc = 0.0;
    const std::vector<Sample> s = collect(image, region, cr, cc);
    if (s.empty())
        return out;
    std::vector<double> beta;
    if (!fitPolynomial(s, 2, algorithm, iterations, clippingFactor, beta))
        throw std::runtime_error("fit_surface_second_order: singular fit");
    out.alpha = beta[0];
    out.beta = beta[1];
    out.gamma = beta[2];
    out.delta = beta[3];
    out.epsilon = beta[4];
    out.zeta = beta[5];
    return out;
}

} // namespace hv
