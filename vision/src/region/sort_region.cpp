#include "sort_region.h"

#include <algorithm>
#include <stdexcept>

namespace hv {

namespace {

struct Keyed
{
    const Region* region = nullptr;
    long long r = 0;
    long long c = 0;
    long long r1 = 0, c1 = 0, r2 = 0, c2 = 0;
    size_t index = 0;
};

} // namespace

std::vector<Region> sortRegion(const std::vector<Region>& regions,
                               const std::string& sortMode,
                               const std::string& order,
                               const std::string& rowOrColumn)
{
    if (order != "true" && order != "false")
        throw std::invalid_argument("sortRegion: Order must be true/false");
    if (rowOrColumn != "row" && rowOrColumn != "column")
        throw std::invalid_argument(
            "sortRegion: RowOrColumn must be row/column");
    // 'character'：按“文本行”排序。实测规则（_work/rt_probe/gauss_probe/
    // probe_sortchar2.cpp）：
    //   · RowOrColumn='row'：若两 region 的**行区间重叠 >= 2 行**
    //     （min(row2)-max(row1)+1 >= 2），视为同一行 → 比较首点列 cb；
    //     否则比较首点行 row1；两者都相等时保持输入顺序（稳定排序）。
    //   · 'column' 对称：列区间重叠 >= 2 → 比较 row1，否则比较 cb。
    // 探针 d 扫描：3 行高的一对 region，d=1 时按列（重叠 2 行）、
    // d>=2 时按行；9 行 vs 3 行时容差为 7（重叠 2 行）。
    const bool isCharacter = (sortMode == "character");
    const bool isFirst = (sortMode == "first_point");
    const bool isLast = (sortMode == "last_point");
    const bool isUL = (sortMode == "upper_left");
    const bool isUR = (sortMode == "upper_right");
    const bool isLL = (sortMode == "lower_left");
    const bool isLR = (sortMode == "lower_right");
    if (!isFirst && !isLast && !isUL && !isUR && !isLL && !isLR &&
        !isCharacter)
        throw std::invalid_argument("sortRegion: unknown SortMode " + sortMode);

    std::vector<Keyed> items;
    items.reserve(regions.size());
    for (size_t i = 0; i < regions.size(); ++i)
    {
        const Region& reg = regions[i];
        if (reg.empty())
            continue; // HALCON 丢弃空 region（探针）
        const BBox bb = reg.bbox();
        Keyed k;
        k.region = &reg;
        k.index = i;
        k.r1 = bb.row1;
        k.c1 = bb.col1;
        k.r2 = bb.row2;
        k.c2 = bb.col2;
        if (isCharacter)
        {
            // 'character' 用与 first_point 相同的首点作为主键来源
            const Run& run = reg.runs().front();
            k.r = bb.row1;
            k.c = run.cb;
        }
        else if (isFirst)
        {
            const Run& run = reg.runs().front();
            k.r = bb.row1;
            k.c = run.cb;
        }
        else if (isLast)
        {
            const Run& run = reg.runs().back();
            k.r = bb.row2;
            k.c = run.cb; // 实测用最后游程的 cb，而非 ce
        }
        else if (isUL)
        {
            k.r = bb.row1;
            k.c = bb.col1;
        }
        else if (isUR)
        {
            k.r = bb.row1;
            k.c = bb.col2;
        }
        else if (isLL)
        {
            k.r = bb.row2;
            k.c = bb.col1;
        }
        else
        {
            k.r = bb.row2;
            k.c = bb.col2;
        }
        items.push_back(k);
    }

    const bool byColumn = (rowOrColumn == "column");
    const bool asc = (order == "true");
    std::stable_sort(items.begin(), items.end(),
                     [&](const Keyed& a, const Keyed& b) {
                         long long a1, b1;
                         if (isCharacter)
                         {
                             // 行/列区间重叠 >= 2 个像素 → 同一“文本行/列”，
                             // 按另一轴排序；否则按本轴。相等则视为相等
                             // （stable_sort 保持输入顺序，与 golden 一致）。
                             const long long ov = byColumn
                                 ? (std::min(a.c2, b.c2) -
                                    std::max(a.c1, b.c1) + 1)
                                 : (std::min(a.r2, b.r2) -
                                    std::max(a.r1, b.r1) + 1);
                             if (ov >= 2)
                             {
                                 a1 = byColumn ? a.r : a.c;
                                 b1 = byColumn ? b.r : b.c;
                             }
                             else
                             {
                                 a1 = byColumn ? a.c : a.r;
                                 b1 = byColumn ? b.c : b.r;
                             }
                             if (a1 == b1)
                                 return false;
                             return asc ? (a1 < b1) : (a1 > b1);
                         }
                         a1 = byColumn ? a.c : a.r;
                         b1 = byColumn ? b.c : b.r;
                         const long long a2 = byColumn ? a.r : a.c;
                         const long long b2 = byColumn ? b.r : b.c;
                         if (a1 != b1)
                             return asc ? (a1 < b1) : (a1 > b1);
                         if (a2 != b2)
                             return asc ? (a2 < b2) : (a2 > b2);
                         return false; // stable_sort 保持输入顺序
                     });

    std::vector<Region> out;
    out.reserve(items.size());
    for (const Keyed& k : items)
        out.push_back(*k.region);
    return out;
}

} // namespace hv
