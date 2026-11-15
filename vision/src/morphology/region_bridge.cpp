#include "region_bridge.h"

namespace hv {

match::regionMorph::Region toRegionMorph(const Region& region)
{
    match::regionMorph::Region out;
    const auto& runs = region.runs();
    out.runs.reserve(runs.size());
    for (const Run& r : runs)
        out.runs.push_back(cv::Point3i(int(r.row), int(r.cb), int(r.ce)));
    // regionMorph 的 shape=1 是“矩形快速路径”的来源标记；对几何矩形
    // 设上它，和 HALCON HRLIsRectangle 的缓存语义一致。
    out.shape = region.isRectangle() ? 1 : 0;
    return out;
}

Region fromRegionMorph(const match::regionMorph::Region& region)
{
    Region out;
    out.reserve(region.runs.size());
    for (const cv::Point3i& r : region.runs)
        out.addRun(r.x, r.y, r.z);
    return out;
}

} // namespace hv
