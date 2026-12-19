#include "dual_rank.h"

#include "rank_image.h"
#include "region_primitives.h"

#include <cmath>
#include <stdexcept>

namespace hv {

Image dualRank(const Image& image, const std::string& maskType, int radius,
               int modePercent, const std::string& margin)
{
    if (image.empty())
        throw std::invalid_argument("dual_rank: empty image");
    if (radius < 1)
        throw std::invalid_argument("dual_rank: Radius must be >= 1");
    if (modePercent < 0 || modePercent > 100)
        throw std::invalid_argument(
            "dual_rank: ModePercent must be in [0,100]");
    if (maskType != "square")
        throw std::invalid_argument(
            "dual_rank: only square masks are implemented");
    const int side = 2 * radius + 1;
    const Region mask = genRectangle1(0, 0, side - 1, side - 1);
    const int area = int(mask.area());
    const int rank1 =
        1 + int(std::floor((area - 1) * double(modePercent) / 100.0 + 0.5));
    const int rank2 = area + 1 - rank1;
    const Image first = rankImage(image, mask, rank1, margin);
    return rankImage(first, mask, rank2, margin);
}

} // namespace hv
