#include "line_model_tables.h"

#include <cmath>

namespace hv {

namespace {

#include "line_model_tables.inc"

const float* tableFor(int model)
{
    switch (model)
    {
    case 0:
        return kLineModelBar;
    case 1:
        return kLineModelParabolic;
    default:
        return kLineModelGaussian;
    }
}

inline float at(const float* t, int r, int x, int field)
{
    return t[(r * 41 + x) * 8 + field];
}

} // namespace

/// 与 HALCON sub_1810C29E0 的浮点双线性一致：索引 40/20 截断，x∉[2,6]
/// 或 ratio∉[0,1] 时全部置 0。
LineModelResult lookupLineModel(int model, float x, float ratio, float sigma)
{
    LineModelResult out;
    const float s = static_cast<float>(sigma);
    if (x < 2.0f || x > 6.0f || ratio < 0.0f || ratio > 1.0f)
        return out;

    const float xp = (x - 2.0f) * 10.0f;
    const float rp = ratio * 20.0f;
    int ix = static_cast<int>(std::floor(xp));
    int ir = static_cast<int>(std::floor(rp));
    if (ix == 40)
        ix = 39;
    if (ir == 20)
        ir = 19;
    const float fx = xp - static_cast<float>(ix);
    const float fr = rp - static_cast<float>(ir);

    const float* t = tableFor(model);
    float f[3];
    for (int k = 0; k < 3; ++k)
    {
        const float v0 = at(t, ir, ix, k) * (1.0f - fx) + at(t, ir, ix + 1, k) * fx;
        const float v1 = at(t, ir + 1, ix, k) * (1.0f - fx) + at(t, ir + 1, ix + 1, k) * fx;
        f[k] = v0 * (1.0f - fr) + v1 * fr;
    }
    out.width = f[0] * s;
    out.asymmetry = f[1];
    out.position = f[2] * s;
    out.valid = true;
    return out;
}

} // namespace hv
