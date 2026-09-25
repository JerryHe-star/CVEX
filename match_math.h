#ifndef MATCH_MATH_H
#define MATCH_MATH_H

// 两个对外接口（shape_model.h / ncc/ncc_model.h）共用的角度单位换算。
// 单独放一个头，避免两套 API 互相 include。

namespace match {

inline double deg2rad(double deg)
{
    return deg * 3.14159265358979323846 / 180.0;
}

inline double rad2deg(double rad)
{
    return rad * 180.0 / 3.14159265358979323846;
}

} // namespace match

#endif // MATCH_MATH_H
