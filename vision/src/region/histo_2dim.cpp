#include "histo_2dim.h"

#include <algorithm>
#include <cstdint>
#include <stdexcept>

namespace hv {

Image histo2dim(const Image& imageCol, const Image& imageRow,
                const Region& region)
{
    if (imageCol.empty() || imageRow.empty())
        throw std::invalid_argument("histo_2dim: empty image");
    if (imageCol.width() != imageRow.width() ||
        imageCol.height() != imageRow.height())
        throw std::invalid_argument("histo_2dim: image sizes differ");
    if (imageCol.type() != PixelType::Byte ||
        imageRow.type() != PixelType::Byte)
        throw std::invalid_argument("histo_2dim: only byte images are supported");
    const int W = imageCol.width(), H = imageCol.height();
    const unsigned char* col = imageCol.plane0().ptr<unsigned char>(0);
    const unsigned char* row = imageRow.plane0().ptr<unsigned char>(0);
    Image out = Image::create(PixelType::Int4, 256, 256, true);
    int* hist = out.plane0().ptr<int>(0);
    for (const Run& run : region.runs())
    {
        if (run.row < 0 || run.row >= H)
            continue;
        const int cb = std::max(0, run.cb);
        const int ce = std::min(W - 1, run.ce);
        for (int c = cb; c <= ce; ++c)
        {
            const size_t idx = size_t(run.row) * W + size_t(c);
            const int g1 = col[idx];
            const int g2 = row[idx];
            ++hist[size_t(g1) * 256 + size_t(g2)];
        }
    }
    return out;
}

} // namespace hv
