#include "image_arithmetic.h"

#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>
#include <type_traits>

namespace hv {

namespace {

bool isNumericType(PixelType t)
{
    switch (t)
    {
    case PixelType::Byte:
    case PixelType::Int1:
    case PixelType::Int2:
    case PixelType::UInt2:
    case PixelType::Int4:
    case PixelType::Float:
        return true;
    default:
        return false;
    }
}

void requireImage(const Image& a, const char* what, bool numeric = true)
{
    if (a.empty())
        throw std::invalid_argument(std::string(what) + ": empty image");
    if (numeric && !isNumericType(a.type()))
        throw std::invalid_argument(
            std::string(what) +
            ": unsupported pixel type (need byte/int1/int2/uint2/int4/real)");
}

void requireSameSizeType(const Image& a, const Image& b, const char* what)
{
    requireImage(a, what);
    requireImage(b, what);
    if (a.type() != b.type())
        throw std::invalid_argument(std::string(what) +
                                    ": images must have the same pixel type");
    if (a.width() != b.width() || a.height() != b.height())
        throw std::invalid_argument(std::string(what) +
                                    ": images must have the same size");
}

template <typename T>
T fromBits(typename std::make_unsigned<T>::type u)
{
    T r;
    std::memcpy(&r, &u, sizeof(T));
    return r;
}

template <typename T>
typename std::make_unsigned<T>::type toBits(T v)
{
    typename std::make_unsigned<T>::type u;
    std::memcpy(&u, &v, sizeof(T));
    return u;
}

template <typename T>
Image minmaxOp(const Image& a, const Image& b, bool isMin)
{
    const size_t n = static_cast<size_t>(a.width()) * size_t(a.height());
    const T* A = a.plane0().ptr<T>();
    const T* B = b.plane0().ptr<T>();
    Image out = Image::create(a.type(), a.width(), a.height(), false);
    T* O = out.plane0().ptr<T>();
    for (size_t i = 0; i < n; ++i)
        O[i] = isMin ? (A[i] < B[i] ? A[i] : B[i]) : (A[i] > B[i] ? A[i] : B[i]);
    return out;
}

template <typename T>
Image invertUnsignedOp(const Image& a, T maxv)
{
    const size_t n = static_cast<size_t>(a.width()) * size_t(a.height());
    const T* A = a.plane0().ptr<T>();
    Image out = Image::create(a.type(), a.width(), a.height(), false);
    T* O = out.plane0().ptr<T>();
    for (size_t i = 0; i < n; ++i)
        O[i] = static_cast<T>(maxv - A[i]);
    return out;
}

template <typename T>
Image invertSignedOp(const Image& a)
{
    const size_t n = static_cast<size_t>(a.width()) * size_t(a.height());
    const T* A = a.plane0().ptr<T>();
    Image out = Image::create(a.type(), a.width(), a.height(), false);
    T* O = out.plane0().ptr<T>();
    using U = typename std::make_unsigned<T>::type;
    for (size_t i = 0; i < n; ++i)
        O[i] = fromBits<T>(static_cast<U>(U(0) - toBits(A[i])));
    return out;
}

template <typename T>
Image absSignedSameOp(const Image& a)
{
    const size_t n = static_cast<size_t>(a.width()) * size_t(a.height());
    const T* A = a.plane0().ptr<T>();
    Image out = Image::create(a.type(), a.width(), a.height(), false);
    T* O = out.plane0().ptr<T>();
    using U = typename std::make_unsigned<T>::type;
    for (size_t i = 0; i < n; ++i)
    {
        if (A[i] < 0)
            O[i] = fromBits<T>(static_cast<U>(U(0) - toBits(A[i])));
        else
            O[i] = A[i];
    }
    return out;
}

template <typename T>
Image sqrtIntOp(const Image& a)
{
    const size_t n = static_cast<size_t>(a.width()) * size_t(a.height());
    const T* A = a.plane0().ptr<T>();
    Image out = Image::create(a.type(), a.width(), a.height(), false);
    T* O = out.plane0().ptr<T>();
    for (size_t i = 0; i < n; ++i)
    {
        const T p = A[i];
        if (p <= 0)
            O[i] = 0;
        else
            O[i] = static_cast<T>(
                std::floor(std::sqrt(static_cast<double>(p))));
    }
    return out;
}

Image floatImageLike(const Image& a)
{
    return Image::create(PixelType::Float, a.width(), a.height(), false);
}

cv::Mat requireFloatData(const Image& a, const char* what)
{
    requireImage(a, what, false);
    if (a.type() != PixelType::Float)
        throw std::invalid_argument(std::string(what) +
                                    ": input must be a real image");
    return a.plane0();
}

cv::Mat numericToFloat(const Image& a, const char* what)
{
    requireImage(a, what);
    cv::Mat f;
    a.plane0().convertTo(f, CV_32F);
    return f;
}

std::string lowerCopy(std::string s)
{
    for (char& c : s)
        c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return s;
}

struct MathBase
{
    bool isE = true;
    float base = 0.0f;
};

MathBase parseBase(const std::string& s)
{
    const std::string t = lowerCopy(s.empty() ? std::string("e") : s);
    if (t == "e")
        return MathBase{true, 0.0f};
    double v = 0.0;
    try
    {
        size_t pos = 0;
        v = std::stod(t, &pos);
        if (pos != t.size())
            throw std::invalid_argument("trailing");
    }
    catch (const std::exception&)
    {
        throw std::invalid_argument("base must be 'e' or a number");
    }
    if (!(v > 0.0) || v == 1.0)
        throw std::invalid_argument("base must be > 0 and != 1");
    return MathBase{false, static_cast<float>(v)};
}

Image unaryFloatOp(const Image& a, const char* what,
                   float (*fn)(float))
{
    const cv::Mat f = requireFloatData(a, what);
    const size_t n = static_cast<size_t>(a.width()) * size_t(a.height());
    const float* F = f.ptr<float>();
    Image out = floatImageLike(a);
    float* O = out.plane0().ptr<float>();
    for (size_t i = 0; i < n; ++i)
        O[i] = fn(F[i]);
    return out;
}

// ---- Mult/Add 算术（整数类型采用 round-half-up；HALCON 个别整数类型在
// 精确 .5/固定点路径上可能相差 1 个灰度级，见 doc/ARITH_OPS.md） ------------

enum class ArithOp
{
    Add,
    Sub,
    Mult,
    Div,
    AbsDiff,
    Scale
};

double arithmeticValue(ArithOp op, double a, double b, double mult, double add)
{
    switch (op)
    {
    case ArithOp::Add: return (a + b) * mult + add;
    case ArithOp::Sub: return (a - b) * mult + add;
    case ArithOp::Mult: return (a * b) * mult + add;
    case ArithOp::Div:
        if (b == 0.0)
            return 0.0;
        return (a / b) * mult + add;
    case ArithOp::AbsDiff: return std::fabs(a - b) * mult;
    case ArithOp::Scale: return a * mult + add;
    }
    return 0.0;
}

template <typename T>
T clipRoundInt(double x)
{
    const double lo = static_cast<double>(std::numeric_limits<T>::lowest());
    const double hi = static_cast<double>(std::numeric_limits<T>::max());
    if (std::isnan(x))
        return T(0);
    if (x <= lo)
        return std::numeric_limits<T>::lowest();
    if (x >= hi)
        return std::numeric_limits<T>::max();
    const double r = std::floor(x + 0.5);
    if (r <= lo)
        return std::numeric_limits<T>::lowest();
    if (r >= hi)
        return std::numeric_limits<T>::max();
    return static_cast<T>(r);
}

float clipFloatValue(double x)
{
    if (std::isnan(x))
        return static_cast<float>(x);
    if (x > double(std::numeric_limits<float>::max()))
        return std::numeric_limits<float>::max();
    if (x < -double(std::numeric_limits<float>::max()))
        return -std::numeric_limits<float>::max();
    return static_cast<float>(x);
}

template <typename T>
void fillIntFromDouble(const double* D, T* O, size_t n)
{
    for (size_t i = 0; i < n; ++i)
        O[i] = clipRoundInt<T>(D[i]);
}

Image doubleToImage(const cv::Mat& d, PixelType outType)
{
    Image out = Image::create(outType, d.cols, d.rows, false);
    const size_t n = static_cast<size_t>(d.cols) * size_t(d.rows);
    const double* D = d.ptr<double>();
    switch (outType)
    {
    case PixelType::Byte: fillIntFromDouble<uint8_t>(D, out.plane0().ptr<uint8_t>(), n); break;
    case PixelType::Int1: fillIntFromDouble<int8_t>(D, out.plane0().ptr<int8_t>(), n); break;
    case PixelType::Int2: fillIntFromDouble<int16_t>(D, out.plane0().ptr<int16_t>(), n); break;
    case PixelType::UInt2: fillIntFromDouble<uint16_t>(D, out.plane0().ptr<uint16_t>(), n); break;
    case PixelType::Int4: fillIntFromDouble<int32_t>(D, out.plane0().ptr<int32_t>(), n); break;
    case PixelType::Float:
    {
        float* O = out.plane0().ptr<float>();
        for (size_t i = 0; i < n; ++i)
            O[i] = clipFloatValue(D[i]);
        break;
    }
    default:
        throw std::invalid_argument("arithmetic: unsupported output type");
    }
    return out;
}

cv::Mat toDoubleMat(const Image& a)
{
    cv::Mat d;
    a.plane0().convertTo(d, CV_64F);
    return d;
}

Image binaryArith(const Image& a, const Image& b, PixelType outType,
                  ArithOp op, double mult, double add)
{
    const cv::Mat da = toDoubleMat(a);
    const cv::Mat db = toDoubleMat(b);
    cv::Mat d(da.rows, da.cols, CV_64F);
    const size_t n = static_cast<size_t>(da.cols) * size_t(da.rows);
    const double* A = da.ptr<double>();
    const double* B = db.ptr<double>();
    double* R = d.ptr<double>();
    for (size_t i = 0; i < n; ++i)
        R[i] = arithmeticValue(op, A[i], B[i], mult, add);
    return doubleToImage(d, outType);
}

PixelType addResultType(const Image& a, const Image& b)
{
    if (a.type() == b.type())
        return a.type();
    const PixelType t1 = a.type();
    const PixelType t2 = b.type();
    auto is = [&](PixelType x, PixelType y) {
        return (t1 == x && t2 == y) || (t1 == y && t2 == x);
    };
    if (is(PixelType::Byte, PixelType::Int2))
        return PixelType::Int2;
    if (is(PixelType::Byte, PixelType::UInt2))
        return PixelType::UInt2;
    if (is(PixelType::Byte, PixelType::Int4))
        return PixelType::Int4;
    if (is(PixelType::Int2, PixelType::Int4))
        return PixelType::Int4;
    if (is(PixelType::UInt2, PixelType::Int4))
        return PixelType::Int4;
    throw std::invalid_argument(
        "add_image: unsupported input type combination");
}

} // namespace

Image absImage(const Image& a)
{
    requireImage(a, "abs_image");
    switch (a.type())
    {
    case PixelType::Byte: return a.clone();
    case PixelType::UInt2: return a.clone();
    case PixelType::Float:
    {
        const size_t n = static_cast<size_t>(a.width()) * size_t(a.height());
        const float* A = a.plane0().ptr<float>();
        Image out = floatImageLike(a);
        float* O = out.plane0().ptr<float>();
        for (size_t i = 0; i < n; ++i)
            O[i] = std::fabs(A[i]);
        return out;
    }
    case PixelType::Int1:
    {
        const size_t n = static_cast<size_t>(a.width()) * size_t(a.height());
        const int8_t* A = a.plane0().ptr<int8_t>();
        Image out = Image::create(PixelType::Byte, a.width(), a.height(), false);
        uint8_t* O = out.plane0().ptr<uint8_t>();
        for (size_t i = 0; i < n; ++i)
        {
            const int v = static_cast<int>(A[i]);
            O[i] = static_cast<uint8_t>(v < 0 ? -v : v);
        }
        return out;
    }
    case PixelType::Int2: return absSignedSameOp<int16_t>(a);
    case PixelType::Int4: return absSignedSameOp<int32_t>(a);
    default: break;
    }
    throw std::invalid_argument("abs_image: unsupported pixel type");
}

Image invertImage(const Image& a)
{
    requireImage(a, "invert_image");
    switch (a.type())
    {
    case PixelType::Byte: return invertUnsignedOp<uint8_t>(a, 255);
    case PixelType::UInt2: return invertUnsignedOp<uint16_t>(a, 65535);
    case PixelType::Int1: return invertSignedOp<int8_t>(a);
    case PixelType::Int2: return invertSignedOp<int16_t>(a);
    case PixelType::Int4: return invertSignedOp<int32_t>(a);
    case PixelType::Float:
    {
        const size_t n = static_cast<size_t>(a.width()) * size_t(a.height());
        const float* A = a.plane0().ptr<float>();
        Image out = floatImageLike(a);
        float* O = out.plane0().ptr<float>();
        for (size_t i = 0; i < n; ++i)
            O[i] = -A[i];
        return out;
    }
    default: break;
    }
    throw std::invalid_argument("invert_image: unsupported pixel type");
}

Image sqrtImage(const Image& a)
{
    requireImage(a, "sqrt_image");
    switch (a.type())
    {
    case PixelType::Byte: return sqrtIntOp<uint8_t>(a);
    case PixelType::UInt2: return sqrtIntOp<uint16_t>(a);
    case PixelType::Int1: return sqrtIntOp<int8_t>(a);
    case PixelType::Int2: return sqrtIntOp<int16_t>(a);
    case PixelType::Int4: return sqrtIntOp<int32_t>(a);
    case PixelType::Float:
    {
        const size_t n = static_cast<size_t>(a.width()) * size_t(a.height());
        const float* A = a.plane0().ptr<float>();
        Image out = floatImageLike(a);
        float* O = out.plane0().ptr<float>();
        for (size_t i = 0; i < n; ++i)
            O[i] = (A[i] > 0.0f) ? std::sqrt(A[i]) : 0.0f;
        return out;
    }
    default: break;
    }
    throw std::invalid_argument("sqrt_image: unsupported pixel type");
}

Image minImage(const Image& a, const Image& b)
{
    requireSameSizeType(a, b, "min_image");
    switch (a.type())
    {
    case PixelType::Byte: return minmaxOp<uint8_t>(a, b, true);
    case PixelType::UInt2: return minmaxOp<uint16_t>(a, b, true);
    case PixelType::Int1: return minmaxOp<int8_t>(a, b, true);
    case PixelType::Int2: return minmaxOp<int16_t>(a, b, true);
    case PixelType::Int4: return minmaxOp<int32_t>(a, b, true);
    case PixelType::Float: return minmaxOp<float>(a, b, true);
    default: break;
    }
    throw std::invalid_argument("min_image: unsupported pixel type");
}

Image maxImage(const Image& a, const Image& b)
{
    requireSameSizeType(a, b, "max_image");
    switch (a.type())
    {
    case PixelType::Byte: return minmaxOp<uint8_t>(a, b, false);
    case PixelType::UInt2: return minmaxOp<uint16_t>(a, b, false);
    case PixelType::Int1: return minmaxOp<int8_t>(a, b, false);
    case PixelType::Int2: return minmaxOp<int16_t>(a, b, false);
    case PixelType::Int4: return minmaxOp<int32_t>(a, b, false);
    case PixelType::Float: return minmaxOp<float>(a, b, false);
    default: break;
    }
    throw std::invalid_argument("max_image: unsupported pixel type");
}

Image expImage(const Image& a, const std::string& base)
{
    const MathBase mb = parseBase(base);
    const size_t n = static_cast<size_t>(a.width()) * size_t(a.height());
    cv::Mat f;
    try
    {
        f = numericToFloat(a, "exp_image");
    }
    catch (const std::exception&)
    {
        throw;
    }
    const float* F = f.ptr<float>();
    Image out = floatImageLike(a);
    float* O = out.plane0().ptr<float>();
    for (size_t i = 0; i < n; ++i)
    {
        const float v = F[i];
        float r = mb.isE ? std::exp(v) : std::pow(mb.base, v);
        if (std::isnan(r))
            r = 0.0f;
        else if (r > std::numeric_limits<float>::max() ||
                 (std::isinf(r) && r > 0))
            r = std::numeric_limits<float>::max();
        else if (std::isinf(r) && r < 0)
            r = -std::numeric_limits<float>::max();
        O[i] = r;
    }
    return out;
}

Image logImage(const Image& a, const std::string& base)
{
    const MathBase mb = parseBase(base);
    const size_t n = static_cast<size_t>(a.width()) * size_t(a.height());
    const cv::Mat f = numericToFloat(a, "log_image");
    const float* F = f.ptr<float>();
    Image out = floatImageLike(a);
    float* O = out.plane0().ptr<float>();
    const float lb = mb.isE ? 0.0f : std::log(mb.base);
    for (size_t i = 0; i < n; ++i)
    {
        const float v = F[i];
        if (!(v > 0.0f))
            O[i] = 0.0f;
        else if (mb.isE)
            O[i] = std::log(v);
        else
            O[i] = std::log(v) / lb;
    }
    return out;
}

Image powImage(const Image& a, double exponent)
{
    const size_t n = static_cast<size_t>(a.width()) * size_t(a.height());
    const cv::Mat f = numericToFloat(a, "pow_image");
    const float* F = f.ptr<float>();
    Image out = floatImageLike(a);
    float* O = out.plane0().ptr<float>();
    for (size_t i = 0; i < n; ++i)
    {
        double r = std::pow(static_cast<double>(F[i]), exponent);
        if (std::isnan(r))
            r = 0.0;
        else if (std::isinf(r) || r > double(std::numeric_limits<float>::max()))
            r = r < 0 ? -double(std::numeric_limits<float>::max())
                      : double(std::numeric_limits<float>::max());
        else if (r < -double(std::numeric_limits<float>::max()))
            r = -double(std::numeric_limits<float>::max());
        O[i] = static_cast<float>(r);
    }
    return out;
}

Image sinImage(const Image& a)
{
    return unaryFloatOp(a, "sin_image", [](float v) { return std::sin(v); });
}

Image cosImage(const Image& a)
{
    return unaryFloatOp(a, "cos_image", [](float v) { return std::cos(v); });
}

Image tanImage(const Image& a)
{
    return unaryFloatOp(a, "tan_image", [](float v) { return std::tan(v); });
}

Image asinImage(const Image& a)
{
    const cv::Mat f = requireFloatData(a, "asin_image");
    const size_t n = static_cast<size_t>(a.width()) * size_t(a.height());
    const float* F = f.ptr<float>();
    Image out = floatImageLike(a);
    float* O = out.plane0().ptr<float>();
    for (size_t i = 0; i < n; ++i)
        O[i] = (F[i] >= -1.0f && F[i] <= 1.0f) ? std::asin(F[i]) : 0.0f;
    return out;
}

Image acosImage(const Image& a)
{
    const cv::Mat f = requireFloatData(a, "acos_image");
    const size_t n = static_cast<size_t>(a.width()) * size_t(a.height());
    const float* F = f.ptr<float>();
    Image out = floatImageLike(a);
    float* O = out.plane0().ptr<float>();
    for (size_t i = 0; i < n; ++i)
        O[i] = (F[i] >= -1.0f && F[i] <= 1.0f) ? std::acos(F[i]) : 0.0f;
    return out;
}

Image atanImage(const Image& a)
{
    return unaryFloatOp(a, "atan_image", [](float v) { return std::atan(v); });
}

Image atan2Image(const Image& y, const Image& x)
{
    requireSameSizeType(y, x, "atan2_image");
    if (y.type() != PixelType::Int1 && y.type() != PixelType::Int2 &&
        y.type() != PixelType::Int4 && y.type() != PixelType::Float)
        throw std::invalid_argument(
            "atan2_image: input must be int1/int2/int4/real");
    cv::Mat fy;
    cv::Mat fx;
    y.plane0().convertTo(fy, CV_32F);
    x.plane0().convertTo(fx, CV_32F);
    const size_t n = static_cast<size_t>(y.width()) * size_t(y.height());
    const float* FY = fy.ptr<float>();
    const float* FX = fx.ptr<float>();
    Image out = floatImageLike(y);
    float* O = out.plane0().ptr<float>();
    for (size_t i = 0; i < n; ++i)
        O[i] = std::atan2(FY[i], FX[i]);
    return out;
}

Image addImage(const Image& a, const Image& b, double mult, double add)
{
    requireImage(a, "add_image");
    requireImage(b, "add_image");
    if (a.width() != b.width() || a.height() != b.height())
        throw std::invalid_argument("add_image: images must have the same size");
    return binaryArith(a, b, addResultType(a, b), ArithOp::Add, mult, add);
}

Image subImage(const Image& a, const Image& b, double mult, double add)
{
    requireSameSizeType(a, b, "sub_image");
    return binaryArith(a, b, a.type(), ArithOp::Sub, mult, add);
}

Image multImage(const Image& a, const Image& b, double mult, double add)
{
    requireSameSizeType(a, b, "mult_image");
    return binaryArith(a, b, a.type(), ArithOp::Mult, mult, add);
}

Image divImage(const Image& a, const Image& b, double mult, double add)
{
    requireSameSizeType(a, b, "div_image");
    return binaryArith(a, b, a.type(), ArithOp::Div, mult, add);
}

Image absDiffImage(const Image& a, const Image& b, double mult)
{
    requireSameSizeType(a, b, "abs_diff_image");
    return binaryArith(a, b, a.type(), ArithOp::AbsDiff, mult, 0.0);
}

Image scaleImage(const Image& a, double mult, double add)
{
    requireImage(a, "scale_image");
    const cv::Mat da = toDoubleMat(a);
    cv::Mat d(da.rows, da.cols, CV_64F);
    const size_t n = static_cast<size_t>(da.cols) * size_t(da.rows);
    const double* A = da.ptr<double>();
    double* R = d.ptr<double>();
    for (size_t i = 0; i < n; ++i)
        R[i] = A[i] * mult + add;
    return doubleToImage(d, a.type());
}

Image gammaImage(const Image& a, double gamma, double offset,
                 double threshold, double maxGray, bool encode)
{
    requireImage(a, "gamma_image");
    if (a.type() != PixelType::Byte && a.type() != PixelType::UInt2 &&
        a.type() != PixelType::Float)
        throw std::invalid_argument(
            "gamma_image: input must be byte/uint2/real");
    if (!(gamma > 0.0))
        throw std::invalid_argument("gamma_image: Gamma must be > 0");
    if (!(maxGray > 0.0))
        throw std::invalid_argument("gamma_image: MaxGray must be > 0");
    if (threshold < 0.0)
        throw std::invalid_argument("gamma_image: Threshold must be >= 0");
    const double powerAtThreshold =
        (threshold > 0.0) ? (1.0 + offset) * std::pow(threshold, gamma) - offset
                          : 0.0;
    const double linearSlope =
        (threshold > 0.0) ? powerAtThreshold / threshold : 0.0;

    const cv::Mat da = toDoubleMat(a);
    cv::Mat d(da.rows, da.cols, CV_64F);
    const size_t n = static_cast<size_t>(da.cols) * size_t(da.rows);
    const double* A = da.ptr<double>();
    double* R = d.ptr<double>();
    for (size_t i = 0; i < n; ++i)
    {
        const double g = A[i];
        if (!(g >= 0.0))
        {
            R[i] = 0.0;
            continue;
        }
        if (encode)
        {
            const double x = g / maxGray;
            const double y = (x > threshold)
                                 ? (1.0 + offset) * std::pow(x, gamma) - offset
                                 : linearSlope * x;
            R[i] = y * maxGray;
        }
        else
        {
            const double y = g / maxGray;
            const double x =
                (y > powerAtThreshold)
                    ? std::pow((y + offset) / (1.0 + offset), 1.0 / gamma)
                    : (linearSlope != 0.0 ? y / linearSlope : 0.0);
            R[i] = x * maxGray;
        }
    }
    return doubleToImage(d, a.type());
}

} // namespace hv
