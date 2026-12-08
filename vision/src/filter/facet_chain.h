// HALCON facet 链化的“记录切分”阶段（sub_180EA9FC0 LABEL_207）。
//
// 证据（2026-11-29，探针 probe_chain_bp2/3，见 doc/todo.md §F）：
//   sub_180EC7660 对 BLOB 的 facet 区域只输出 12 条原始链 + 12 条
//   24 字节连接记录 {mainChain, attachChain, index, row, col, flag}；
//   最终 20 条 XLD 链是在调用者里按记录把 mainChain 切成连续段：
//     start=0；对 mainChain 的每个记录（index 升序）产出 [start..index]，
//     然后 start=index（段与段共享边界点）；最后产出 [start..n-1]。
//   BLOB 上：c0..c3（7 点）各有 2 个切点 → 3 段；c4..c11 无记录 → 1 段，
//   合计 20 段 / 68 点，与 HALCON 的 edges_sub_pix('sobel') golden 逐点
//   一致。
// 注意：最终链的**输出顺序**由调用者后续的 HQSort（sub_181052740）决定，
//   本函数只负责切分，不负责排序。
#pragma once

#include <utility>
#include <vector>

namespace hv {

struct FacetChainRecord
{
    int mainChain = 0;
    int attachChain = 0;
    int index = 0;      // 在 mainChain 中的切分点下标
    float row = 0.0f;   // 连接点坐标（记录用，切分不依赖）
    float col = 0.0f;
    int flag = 0;
};

// raw[i] 为第 i 条原始链，点坐标为 (col, row)。
// 返回按记录切分后的链（保持原始链的走向与段内点序）。
std::vector<std::vector<std::pair<double, double>>>
sliceFacetChainsByRecords(
    const std::vector<std::vector<std::pair<double, double>>>& raw,
    const std::vector<FacetChainRecord>& records);

// 合并模式（uint2 amp 调用方：shen/deriche1/lanser1）：丢弃 < minAttachLen
// 点的短原始链，其余原始链原样输出；连接记录不参与合并（BLOB 的 4 条 2 点
// 角链被丢弃后为 21 点 golden；拼接实验会得到 26 点）。
std::vector<std::vector<std::pair<double, double>>>
mergeFacetChainsByRecords(
    const std::vector<std::vector<std::pair<double, double>>>& raw,
    const std::vector<FacetChainRecord>& records, size_t minAttachLen = 3);

// ---------------------------------------------------------------------------
// facet 链化行走（sub_180EC7660 的 walk + 端点连接，2026-11-29 解码）。
//
// 证据（_work/rt_probe/gauss_probe）：
//   · probe_owner：每次 append 时 owner 数组状态；
//   · probe_conn：连接事件的 owner 链下标/最近点/记录；
//   · probe_splice2：复制点事件（0xEC97C5）；
//   · trace2.txt：每步 remap 方向码与像素序列；
//   · sim_chain6.py 用 HALCON 的 5 个平面（work_01_out*）离线复现
//     esf2_out.txt 的 20 条链（逐点一致，含方向）。
//
// 语义：
//   1. 记录 = valid 像素中位于 [2,width-3]×[2,height-3] 内的像素，
//      以幅值降序 HQSort（0x7F8610，比较器按 double amp 降序；复刻
//      与 lines_gauss 相同的显式栈快排）；
//   2. 按序取未占用像素为种子；种子自身置 owner，并以 T4[base(seed)]
//      标记邻域（amp>Low 且 |Δθ|<π/6）；
//   3. 两臂行走：臂 1 prev=base(seed)，臂 2 先把点列反转、prev=(base+4)%8；
//      每步 code=remap(base(p),prev)，在 T8[code] 3 候选中取
//      score=欧氏距离+折角差 最小者（float32，严格 <）；
//   4. append 后若该像素已有 owner：
//        owner≠本链：在对方链中找 row 完全相等的点 → 记录 {owner,本链,idx}；
//                    找不到 → 复制对方最近点后再记录；k==0 不写记录；
//        owner=本链：结束该臂（自闭合，BLOB 未出现，后续按反编译补齐）；
//      否则以 T4[code] 标记 p 的邻域、owner[q]=本链+1，继续走；
//   5. 每条链的连接记录用于调用方切分（sliceFacetChainsByRecords）。
//
// 平面（全部 float32，HALCON 内部布局）：
//   amp = |gx|+|gy|；dir = facet 单位法向 (o2,o3)；row/col = 亚像素坐标。
//   角度 theta=atan2(dirU,-dirV)，规约到 [0,π)。
struct FacetChainPlanes
{
    const float* amp = nullptr;
    const float* dirU = nullptr;
    const float* dirV = nullptr;
    const float* row = nullptr;
    const float* col = nullptr;
    const unsigned char* valid = nullptr; // 非 0 = facet 有效像素
    const float* ir = nullptr; // facet 一阶导数 Ir（v102 的输入）
    const float* ic = nullptr; // facet 一阶导数 Ic
};

struct FacetChainResult
{
    // 原始链（行走+连接后），点坐标 (col, row)。
    std::vector<std::vector<std::pair<double, double>>> raw;
    // 切分后的链（float amp 调用方：sobel/deriche2/lanser2/canny）。
    std::vector<std::vector<std::pair<double, double>>> sliced;
    // 合并后的链（uint2 amp 调用方：shen/deriche1/lanser1）：原始链中
    // <3 点的短链丢弃，其余原样输出（连接记录不切分、不拼接）。
    // 证据：probe_chain_bp2_shen（BLOB 的 7660 输出 5 个链槽 + 4 条记录、
    // flag=0，最终只输出 21 点主链；4 条 2 点角链被丢弃）。密集图上按
    // 旧的“丢弃 attach 链”只剩 30817 点，改为本规则后 52768 点，接近
    // HALCON 的 57240（doc/COMPARE_REPORT.md）。
    std::vector<std::vector<std::pair<double, double>>> merged;
    std::vector<FacetChainRecord> records;
};

// low  : 行走/标记的幅值下限（amp > low）。
// high : 记录（种子）区域的幅值下限（amp >= high）。证据：deriche2 BLOB
//        上 HALCON 的 24 条记录恰好是 amp>=High(40) 的像素；amp≈39.84
//        的 8 个有效 facet 像素只可被走过，不作为种子。
FacetChainResult buildFacetChains(int width, int height, float low, float high,
                                  const FacetChainPlanes& planes);

} // namespace hv
