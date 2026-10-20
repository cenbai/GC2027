#ifndef NAV_STATION_ALIGN_MATH_H
#define NAV_STATION_ALIGN_MATH_H

// ── 站点精定位闭环的纯数学（不依赖 Arduino，主机 g++ 可直接验算）────────
// 坐标约定：
//   图像：(u 右, v 下)，像素。误差 e = 当前环心 − 参考环心（= KF 的 du,dv）。
//   车体：f 车头方向、r 车体右向；与 nav 的 "车头=(cos h,sin h)、车体左=(sin h,-cos h)"
//         一致，故车体右 = (−sin h, cos h)。
//   J = 车体系 2×2 增益（px / 所命令的 mm）：Δe = J·(Δf, Δr)ᵀ，J=[J0 J1; J2 J3]。
//   闭环修正：Δ = J⁻¹·(−e)（mm，车体系），再按当前航向旋到场地系。
#include <math.h>

// 解出为把误差 e 拉回零所需的车体系位移（mm）。返回 false = J 奇异，调用方必须拒绝动。
static inline bool sa_solve_delta(const float J[4], float eu, float ev,
                                  float *df, float *dr) {
    const float det = J[0] * J[3] - J[1] * J[2];
    if (det > -1e-6f && det < 1e-6f) return false;
    const float a = -eu, b = -ev;                       // 需要让 e 变成 0 的 Δe
    *df = ( J[3] * a - J[1] * b) / det;                 // J⁻¹ = 1/det·[J3 −J1; −J2 J0]
    *dr = (-J[2] * a + J[0] * b) / det;
    return true;
}

// 车体系位移 → 场地系位移（mm）。heading_deg = map_get 的场地系航向（度）。
static inline void sa_chassis_to_world(float df, float dr, float heading_deg,
                                       float *dx, float *dy) {
    const float k = 0.017453292519943295f;              // π/180
    const float h = heading_deg * k;
    const float c = cosf(h), s = sinf(h);
    *dx = df * c - dr * s;                              // f=(c,s)，r=(−s,c)
    *dy = df * s + dr * c;
}

#endif // NAV_STATION_ALIGN_MATH_H