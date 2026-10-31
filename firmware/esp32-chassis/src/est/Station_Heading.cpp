#include "Station_Heading.h"

#include <math.h>
#include <string.h>

#include "../chassis/Chassis_Config.h"   // STATION_HEADING_SIGN / STATION_HEADING_REF_PSI_DEG

static const float ST_RAD2DEG = 57.29577951308232f;

static float st_wrap180(float d) {
    while (d > 180.0f) d -= 360.0f;
    while (d <= -180.0f) d += 360.0f;
    return d;
}

void Station_Heading_Init(station_heading_t *st) {
    if (!st) return;
    memset(st, 0, sizeof(*st));
    st->ref_psi_deg = STATION_HEADING_REF_PSI_DEG;
}

void Station_Heading_SetRef(station_heading_t *st, float psi_deg) {
    if (!st || !isfinite(psi_deg)) return;
    st->ref_psi_deg = st_wrap180(psi_deg);
}

// 两点定线：方向口径 = 环3→环1 的方位（与参考线角同口径）⇒ 取"环2 − 环3"。
bool Station_Heading_Line2(const float x_mm[2], const float y_mm[2],
                           float *psi_deg, float *pitch_mm) {
    if (!x_mm || !y_mm) return false;
    for (int i = 0; i < 2; ++i) {
        if (!isfinite(x_mm[i]) || !isfinite(y_mm[i])) return false;
    }
    const float vx = x_mm[0] - x_mm[1];   // 环2 − 环3
    const float vy = y_mm[0] - y_mm[1];
    const float len = sqrtf(vx * vx + vy * vy);
    if (!(len > 1.0f)) return false;      // 退化：两点重合（<1mm）
    if (psi_deg) *psi_deg = atan2f(vy, vx) * ST_RAD2DEG;
    if (pitch_mm) *pitch_mm = len;
    return true;
}

float Station_Heading_Error(station_heading_t *st, float psi_deg) {
    if (!st) return 0.0f;
    return st_wrap180(STATION_HEADING_SIGN * (st->ref_psi_deg - psi_deg));
}
