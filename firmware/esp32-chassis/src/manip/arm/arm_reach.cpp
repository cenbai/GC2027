// arm_reach：臂可达带（唯一口径）。判据只有机械行程 + 伺服速度余量 + 转臂量程。
#include "manip/arm/arm_reach.h"

#include "chassis_config.h"

static float counts_to_mm(int32_t counts) { return (float)counts / ARM_EXTEND_COUNTS_PER_MM; }

void arm_raws_reach_band(arm_reach_band_t *out) {
    if (!out) return;
    const float margin_mm = counts_to_mm(ARM_SERVO_VEL_MARGIN_C2);
    out->d_lo_mm = counts_to_mm(ARM_EXTEND_MIN_PULSES) + margin_mm;
    out->d_hi_mm = counts_to_mm(ARM_EXTEND_MAX_PULSES) - margin_mm;
    out->psi_lo_deg = ARM_ROT_MIN_DEG;
    out->psi_hi_deg = ARM_ROT_SOFT_MAX_DEG;
}

float arm_raws_reach_clamp_d(float d_mm) {
    arm_reach_band_t b;
    arm_raws_reach_band(&b);
    return d_mm < b.d_lo_mm ? b.d_lo_mm : (d_mm > b.d_hi_mm ? b.d_hi_mm : d_mm);
}

bool arm_raws_reach_ok_pose(float psi_deg, float d_mm) {
    arm_reach_band_t b;
    arm_raws_reach_band(&b);
    return psi_deg >= b.psi_lo_deg && psi_deg <= b.psi_hi_deg &&
           d_mm >= b.d_lo_mm && d_mm <= b.d_hi_mm;
}
