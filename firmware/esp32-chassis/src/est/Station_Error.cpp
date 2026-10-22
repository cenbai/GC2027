#include "est/Station_Error.h"

#include <math.h>
#include <string.h>

// 三点 2D Kabsch：φ = atan2(Σ(ax·by − ay·bx), Σ(ax·bx + ay·by))（先各自去质心）。
// 为什么三点够：三环共线排布长 ~300mm，方向由两端点主导 ⇒ 转角分辨率 ≲0.1°；
// 中间点提供共线校验（由 Station_Heading 负责），这里只用它的残差。
// 拒绝口径只有"退化"：点重合导致质心/方向不可定。不设残差门——拟合质量由 rmse 如实上报。

void Station_Error_Init(station_err_ref_t *ref) {
    if (ref == NULL) return;
    memset(ref, 0, sizeof *ref);
}

static bool points_ok(const float *x, const float *y) {
    if (x == NULL || y == NULL) return false;
    for (int i = 0; i < 3; ++i)
        if (!isfinite(x[i]) || !isfinite(y[i])) return false;
    for (int i = 0; i < 3; ++i)
        for (int j = i + 1; j < 3; ++j) {
            const float dx = x[i] - x[j], dy = y[i] - y[j];
            if (dx * dx + dy * dy < 1.0f) return false;   // <1mm ⇒ 同点
        }
    return true;
}

bool Station_Error_Capture(station_err_ref_t *ref, const float *x, const float *y) {
    if (ref == NULL || !points_ok(x, y)) return false;
    ref->valid = true;
    for (int i = 0; i < 3; ++i) { ref->x[i] = x[i]; ref->y[i] = y[i]; }
    return true;
}

bool Station_Error_Delta(const station_err_ref_t *ref,
                         const float *x, const float *y,
                         float *dpsi_deg, float *dx_mm, float *dy_mm, float *rmse_mm) {
    if (ref == NULL || !ref->valid || !points_ok(x, y)) return false;

    float acx = 0.0f, acy = 0.0f, bcx = 0.0f, bcy = 0.0f;
    for (int i = 0; i < 3; ++i) {
        acx += ref->x[i]; acy += ref->y[i];
        bcx += x[i];      bcy += y[i];
    }
    acx /= 3.0f; acy /= 3.0f; bcx /= 3.0f; bcy /= 3.0f;

    float num = 0.0f, den = 0.0f;
    for (int i = 0; i < 3; ++i) {
        const float ax = ref->x[i] - acx, ay = ref->y[i] - acy;
        const float bx = x[i] - bcx,       by = y[i] - bcy;
        num += ax * by - ay * bx;
        den += ax * bx + ay * by;
    }
    if (!(num * num + den * den > 1e-6f)) return false;    // 尺度退化（三点重合于质心）

    const float phi = atan2f(num, den);
    const float c = cosf(phi), s = sinf(phi);
    // t = b_c − R·a_c；点集平移 u ⇒ 车体位移 −u（b = a − u）。
    const float tx = bcx - (c * acx - s * acy);
    const float ty = bcy - (s * acx + c * acy);

    float se = 0.0f;
    for (int i = 0; i < 3; ++i) {
        const float px = c * ref->x[i] - s * ref->y[i] + tx;
        const float py = s * ref->x[i] + c * ref->y[i] + ty;
        const float ex = x[i] - px, ey = y[i] - py;
        se += ex * ex + ey * ey;
    }

    if (dpsi_deg) *dpsi_deg = -phi * 57.2957795f;   // 与 Imu_YawRad 同号（逆时针为正）
    if (dx_mm)    *dx_mm    = -tx;
    if (dy_mm)    *dy_mm    = -ty;
    if (rmse_mm)  *rmse_mm  = sqrtf(se / 3.0f);
    return true;
}
