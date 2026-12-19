#include "gray_se_io.h"

#include <cstdint>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace hv {

GraySe readGraySe(const std::string& fileName)
{
    if (fileName.empty())
        throw std::invalid_argument("read_gray_se: empty file name");
    std::ifstream in(fileName);
    if (!in)
        in.open(fileName + ".gse");
    if (!in)
        throw std::runtime_error("read_gray_se: cannot open file '" +
                                 fileName + "'");
    std::string type;
    int width = 0, height = 0, chords = 0;
    if (!(in >> type >> width >> height >> chords))
        throw std::runtime_error("read_gray_se: invalid header");
    if (width <= 0 || height <= 0 || chords < 0)
        throw std::runtime_error("read_gray_se: invalid dimensions");
    GraySe se;
    PixelType pt = PixelType::Byte;
    if (type == "byte")
        pt = PixelType::Byte;
    else if (type == "uint2")
        pt = PixelType::UInt2;
    else if (type == "real")
        pt = PixelType::Float;
    else
        throw std::runtime_error("read_gray_se: unsupported type '" + type +
                                 "'");
    for (int i = 0; i < chords; ++i)
    {
        int r = 0, cb = 0, ce = 0;
        if (!(in >> r >> cb >> ce))
            throw std::runtime_error("read_gray_se: invalid chord");
        if (r >= 0 && r < height && cb >= 0 && ce >= cb && ce < width)
            se.domain.addRun(r, cb, ce);
    }
    se.domain.normalize();
    se.values = Image::create(pt, width, height, false);
    for (int i = 0; i < width * height; ++i)
    {
        double v = 0.0;
        if (!(in >> v))
            throw std::runtime_error("read_gray_se: missing pixel values");
        if (pt == PixelType::Byte)
            se.values.plane0().ptr<unsigned char>(0)[i] =
                (unsigned char)v;
        else if (pt == PixelType::UInt2)
            se.values.plane0().ptr<uint16_t>(0)[i] = (uint16_t)v;
        else
            se.values.plane0().ptr<float>(0)[i] = (float)v;
    }
    se.anchorRow = height / 2;
    se.anchorCol = width / 2;
    return se;
}

} // namespace hv
