#include "image_bitwise.h"

#include <cstdint>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>
#include <type_traits>

namespace hv {

namespace {

int supportedBits(PixelType t)
{
    switch (t)
    {
    case PixelType::Byte:
    case PixelType::Int1:
        return 8;
    case PixelType::Int2:
    case PixelType::UInt2:
        return 16;
    case PixelType::Int4:
        return 32;
    default:
        return 0;
    }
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
T rshiftValue(T p, int shift, std::true_type /*signed*/)
{
    using U = typename std::make_unsigned<T>::type;
    if (shift == 0)
        return p;
    U u = toBits(p);
    u >>= shift;
    if (p < 0)
        u |= (~U(0)) << (sizeof(T) * 8 - shift);
    return fromBits<T>(u);
}

template <typename T>
T rshiftValue(T p, int shift, std::false_type /*unsigned*/)
{
    using U = typename std::make_unsigned<T>::type;
    U u = toBits(p);
    u >>= shift;
    return fromBits<T>(u);
}

template <typename T>
Image binaryOp(const Image& a, const Image& b, int op)
{
    const size_t n = static_cast<size_t>(a.width()) * size_t(a.height());
    const T* A = a.plane0().ptr<T>();
    const T* B = b.plane0().ptr<T>();
    Image out = Image::create(a.type(), a.width(), a.height(), false);
    T* O = out.plane0().ptr<T>();
    for (size_t i = 0; i < n; ++i)
    {
        using U = typename std::make_unsigned<T>::type;
        const U x = toBits(A[i]);
        const U y = toBits(B[i]);
        const U r = op == 0 ? (x & y) : (op == 1 ? (x | y) : (x ^ y));
        O[i] = fromBits<T>(r);
    }
    return out;
}

template <typename T>
Image notOp(const Image& a)
{
    const size_t n = static_cast<size_t>(a.width()) * size_t(a.height());
    const T* A = a.plane0().ptr<T>();
    Image out = Image::create(a.type(), a.width(), a.height(), false);
    T* O = out.plane0().ptr<T>();
    using U = typename std::make_unsigned<T>::type;
    for (size_t i = 0; i < n; ++i)
        O[i] = fromBits<T>(~toBits(A[i]));
    return out;
}

template <typename T>
Image lshiftOp(const Image& a, int shift)
{
    const size_t n = static_cast<size_t>(a.width()) * size_t(a.height());
    const T* A = a.plane0().ptr<T>();
    Image out = Image::create(a.type(), a.width(), a.height(), false);
    T* O = out.plane0().ptr<T>();
    using U = typename std::make_unsigned<T>::type;
    const T maxv = std::numeric_limits<T>::max();
    const T limit = maxv >> shift;
    for (size_t i = 0; i < n; ++i)
    {
        const T p = A[i];
        if (p > limit)
            O[i] = maxv;
        else
            O[i] = fromBits<T>(toBits(p) << shift);
    }
    return out;
}

template <typename T>
Image rshiftOp(const Image& a, int shift)
{
    const size_t n = static_cast<size_t>(a.width()) * size_t(a.height());
    const T* A = a.plane0().ptr<T>();
    Image out = Image::create(a.type(), a.width(), a.height(), false);
    T* O = out.plane0().ptr<T>();
    for (size_t i = 0; i < n; ++i)
        O[i] = rshiftValue(A[i], shift, std::is_signed<T>());
    return out;
}

template <typename T>
Image maskOp(const Image& a, int mask)
{
    const size_t n = static_cast<size_t>(a.width()) * size_t(a.height());
    const T* A = a.plane0().ptr<T>();
    Image out = Image::create(a.type(), a.width(), a.height(), false);
    T* O = out.plane0().ptr<T>();
    using U = typename std::make_unsigned<T>::type;
    const long long m = static_cast<long long>(mask);
    for (size_t i = 0; i < n; ++i)
    {
        const long long v = static_cast<long long>(A[i]);
        O[i] = fromBits<T>(static_cast<U>(v & m));
    }
    return out;
}

template <typename T>
Image sliceOp(const Image& a, int bit)
{
    const size_t n = static_cast<size_t>(a.width()) * size_t(a.height());
    const T* A = a.plane0().ptr<T>();
    Image out = Image::create(a.type(), a.width(), a.height(), false);
    T* O = out.plane0().ptr<T>();
    using U = typename std::make_unsigned<T>::type;
    const U bitMask = U(1) << (bit - 1);
    for (size_t i = 0; i < n; ++i)
        O[i] = fromBits<T>(toBits(A[i]) & bitMask);
    return out;
}

void checkUnary(const Image& a, const char* what)
{
    if (a.empty())
        throw std::invalid_argument(std::string(what) + ": empty image");
    if (supportedBits(a.type()) == 0)
        throw std::invalid_argument(std::string(what) +
                                    ": unsupported pixel type (need byte/int1/"
                                    "int2/uint2/int4)");
}

void checkBinary(const Image& a, const Image& b, const char* what)
{
    checkUnary(a, what);
    if (a.type() != b.type())
        throw std::invalid_argument(std::string(what) +
                                    ": images must have the same pixel type");
    if (a.width() != b.width() || a.height() != b.height())
        throw std::invalid_argument(std::string(what) +
                                    ": images must have the same size");
    if (b.empty())
        throw std::invalid_argument(std::string(what) + ": empty image");
}

void checkShift(const Image& a, int shift, const char* what)
{
    const int bits = supportedBits(a.type());
    if (shift < 0 || shift >= bits)
        throw std::invalid_argument(std::string(what) + ": Shift must be in [0," +
                                    std::to_string(bits - 1) + "]");
}

void checkBit(const Image& a, int bit, const char* what)
{
    const int bits = supportedBits(a.type());
    if (bit < 1 || bit > bits)
        throw std::invalid_argument(std::string(what) + ": Bit must be in [1," +
                                    std::to_string(bits) + "]");
}

} // namespace

Image bitAnd(const Image& a, const Image& b)
{
    checkBinary(a, b, "bit_and");
    switch (a.type())
    {
    case PixelType::Byte: return binaryOp<uint8_t>(a, b, 0);
    case PixelType::Int1: return binaryOp<int8_t>(a, b, 0);
    case PixelType::Int2: return binaryOp<int16_t>(a, b, 0);
    case PixelType::UInt2: return binaryOp<uint16_t>(a, b, 0);
    case PixelType::Int4: return binaryOp<int32_t>(a, b, 0);
    default: break;
    }
    throw std::invalid_argument("bit_and: unsupported pixel type");
}

Image bitOr(const Image& a, const Image& b)
{
    checkBinary(a, b, "bit_or");
    switch (a.type())
    {
    case PixelType::Byte: return binaryOp<uint8_t>(a, b, 1);
    case PixelType::Int1: return binaryOp<int8_t>(a, b, 1);
    case PixelType::Int2: return binaryOp<int16_t>(a, b, 1);
    case PixelType::UInt2: return binaryOp<uint16_t>(a, b, 1);
    case PixelType::Int4: return binaryOp<int32_t>(a, b, 1);
    default: break;
    }
    throw std::invalid_argument("bit_or: unsupported pixel type");
}

Image bitXor(const Image& a, const Image& b)
{
    checkBinary(a, b, "bit_xor");
    switch (a.type())
    {
    case PixelType::Byte: return binaryOp<uint8_t>(a, b, 2);
    case PixelType::Int1: return binaryOp<int8_t>(a, b, 2);
    case PixelType::Int2: return binaryOp<int16_t>(a, b, 2);
    case PixelType::UInt2: return binaryOp<uint16_t>(a, b, 2);
    case PixelType::Int4: return binaryOp<int32_t>(a, b, 2);
    default: break;
    }
    throw std::invalid_argument("bit_xor: unsupported pixel type");
}

Image bitNot(const Image& a)
{
    checkUnary(a, "bit_not");
    switch (a.type())
    {
    case PixelType::Byte: return notOp<uint8_t>(a);
    case PixelType::Int1: return notOp<int8_t>(a);
    case PixelType::Int2: return notOp<int16_t>(a);
    case PixelType::UInt2: return notOp<uint16_t>(a);
    case PixelType::Int4: return notOp<int32_t>(a);
    default: break;
    }
    throw std::invalid_argument("bit_not: unsupported pixel type");
}

Image bitLShift(const Image& a, int shift)
{
    checkUnary(a, "bit_lshift");
    checkShift(a, shift, "bit_lshift");
    switch (a.type())
    {
    case PixelType::Byte: return lshiftOp<uint8_t>(a, shift);
    case PixelType::Int1: return lshiftOp<int8_t>(a, shift);
    case PixelType::Int2: return lshiftOp<int16_t>(a, shift);
    case PixelType::UInt2: return lshiftOp<uint16_t>(a, shift);
    case PixelType::Int4: return lshiftOp<int32_t>(a, shift);
    default: break;
    }
    throw std::invalid_argument("bit_lshift: unsupported pixel type");
}

Image bitRShift(const Image& a, int shift)
{
    checkUnary(a, "bit_rshift");
    checkShift(a, shift, "bit_rshift");
    switch (a.type())
    {
    case PixelType::Byte: return rshiftOp<uint8_t>(a, shift);
    case PixelType::Int1: return rshiftOp<int8_t>(a, shift);
    case PixelType::Int2: return rshiftOp<int16_t>(a, shift);
    case PixelType::UInt2: return rshiftOp<uint16_t>(a, shift);
    case PixelType::Int4: return rshiftOp<int32_t>(a, shift);
    default: break;
    }
    throw std::invalid_argument("bit_rshift: unsupported pixel type");
}

Image bitMask(const Image& a, int mask)
{
    checkUnary(a, "bit_mask");
    switch (a.type())
    {
    case PixelType::Byte: return maskOp<uint8_t>(a, mask);
    case PixelType::Int1: return maskOp<int8_t>(a, mask);
    case PixelType::Int2: return maskOp<int16_t>(a, mask);
    case PixelType::UInt2: return maskOp<uint16_t>(a, mask);
    case PixelType::Int4: return maskOp<int32_t>(a, mask);
    default: break;
    }
    throw std::invalid_argument("bit_mask: unsupported pixel type");
}

Image bitSlice(const Image& a, int bit)
{
    checkUnary(a, "bit_slice");
    checkBit(a, bit, "bit_slice");
    switch (a.type())
    {
    case PixelType::Byte: return sliceOp<uint8_t>(a, bit);
    case PixelType::Int1: return sliceOp<int8_t>(a, bit);
    case PixelType::Int2: return sliceOp<int16_t>(a, bit);
    case PixelType::UInt2: return sliceOp<uint16_t>(a, bit);
    case PixelType::Int4: return sliceOp<int32_t>(a, bit);
    default: break;
    }
    throw std::invalid_argument("bit_slice: unsupported pixel type");
}

} // namespace hv
