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
    // 参考角来自常量化标定值：开机即有效，不存在"首次测量自建立"。
    st->ref_valid = true;
    st->ref_psi_deg = STATION_HEADING_REF_PSI_DEG;
}

void Station_Heading_SetRef(station_heading_t *st, float psi_deg) {
    if (!st || !isfinite(psi_deg)) return;
    st->ref_psi_deg = st_wrap180(psi_deg);
    st->ref_valid = true;
}

bool Station_Heading_Line(const float x_mm[3], const float y_mm[3],
                          float *psi_deg, float *pitch_32_mm, float *pitch_21_mm,
                          float *collinear_mm) {
    if (!x_mm || !y_mm) return false;
    // 端点环3→环1 定方向（定位顺序 0=环3、2=环1）
    const float vx = x_mm[2] - x_mm[0];
    const float vy = y_mm[2] - y_mm[0];
    const float len = sqrtf(vx * vx + vy * vy);
    if (!(len > 1.0f)) return false;   // 退化：两端点重合
    if (psi_deg) *psi_deg = atan2f(vy, vx) * ST_RAD2DEG;
    if (pitch_32_mm) {
        const float dx = x_mm[1] - x_mm[0], dy = y_mm[1] - y_mm[0];
        *pitch_32_mm = sqrtf(dx * dx + dy * dy);
    }
    if (pitch_21_mm) {
        const float dx = x_mm[2] - x_mm[1], dy = y_mm[2] - y_mm[1];
        *pitch_21_mm = sqrtf(dx * dx + dy * dy);
    }
    if (collinear_mm) {
        // 中点到两端点连线的垂直距离（叉积 / 基线长）
        const float rx = x_mm[1] - x_mm[0], ry = y_mm[1] - y_mm[0];
        *collinear_mm = fabsf((rx * vy - ry * vx) / len);
    }
    return true;
}

float Station_Heading_Error(station_heading_t *st, float psi_deg) {
    if (!st) return 0.0f;
    if (!st->ref_valid) {           // 兜底：未 Init 过也用常量，绝不拿实测值当参考
        st->ref_valid = true;
        st->ref_psi_deg = STATION_HEADING_REF_PSI_DEG;
    }
    return st_wrap180(STATION_HEADING_SIGN * (st->ref_psi_deg - psi_deg));
}
