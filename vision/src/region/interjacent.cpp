#include "interjacent.h"

#include "boundary.h"
#include "region_bridge.h"
#include "region_ops.h"
#include "regionMorphology.h"
#include "skeleton.h"

#include <stdexcept>

namespace hv {

Region interjacent(const std::vector<Region>& regions, const std::string& mode)
{
    if (mode == "medial_axis")
    {
        // skeleton(complement(union1(Regions)))，complement 相对 128×128
        // 的 full 域 (0,0)-(127,127)（探针 probe_compl/probe_interj8）。
        std::vector<Region> nonEmpty;
        for (const Region& r : regions)
            if (!r.empty())
                nonEmpty.push_back(r);
        if (nonEmpty.empty())
            return Region();
        const Region full = Region::rectangle(0, 0, 127, 127);
        return skeleton(difference(full, union1(nonEmpty)));
    }
    if (mode == "mixed")
    {
        // 反编译 CIPInterjacent（sub_1827EEC40，CIPTransRegs.c:1060-1102）：
        //   cross mask = {(0,1),(1,0..2),(2,1)}；
        //   对前 n-1 个输入做 erosion1(cross, iterations=1) 后 union；
        //   complement = full(128×128) − union；skeleton(complement)。
        // 与 'border' 相同，最后一个输入 region 被忽略。n=1 时并集为空，
        // 输出 = skeleton(full 128×128) = 中心 2 像素（golden n1/dot）。
        size_t n = 0;
        for (const Region& r : regions)
            if (!r.empty())
                ++n;
        if (n == 0)
            return Region();
        // cross 在 worker 里的坐标是 (0,1),(1,0..2),(2,1)；HALCON 的
        // erosion1 把结构元的 bbox 中心 (1,1) 对齐到当前像素，因此
        // 这里换成以 (0,0) 为中心的偏移 (golden 实测差一个 (1,1) 平移)。
        Region cross;
        cross.addRun(-1, 0, 0);
        cross.addRun(0, -1, 1);
        cross.addRun(1, 0, 0);
        std::vector<Region> parts;
        parts.reserve(n - 1);
        size_t seen = 0;
        for (const Region& r : regions)
        {
            if (r.empty())
                continue;
            if (++seen >= n)
                break; // 最后一个输入 region 被 HALCON 20.11 忽略
            const match::regionMorph::Region er = match::regionMorph::ErosionSE(
                toRegionMorph(r), toRegionMorph(cross));
            parts.push_back(fromRegionMorph(er));
        }
        const Region u = parts.empty() ? Region() : union1(parts);
        const Region full = Region::rectangle(0, 0, 127, 127);
        return skeleton(difference(full, u));
    }
    if (mode != "border")
        throw std::invalid_argument(
            "interjacent: Mode must be 'border', 'mixed' or 'medial_axis'");
    size_t n = 0;
    for (const Region& r : regions)
        if (!r.empty())
            ++n;
    if (n == 0)
        return Region();
    // 单个 region：HALCON 直接返回内边界（不做 skeleton）。
    if (n == 1)
    {
        for (const Region& r : regions)
            if (!r.empty())
                return boundary(r, "inner");
        return Region();
    }
    // n≥2：只处理前 n-1 个非空 region，再做 skeleton(union1(boundaries))。
    std::vector<Region> parts;
    parts.reserve(n > 0 ? n - 1 : 0);
    size_t seen = 0;
    for (const Region& r : regions)
    {
        if (r.empty())
            continue;
        if (++seen >= n)
            break; // 最后一个输入 region 被 HALCON 20.11 忽略
        parts.push_back(boundary(r, "inner"));
    }
    return skeleton(union1(parts));
}

} // namespace hv
