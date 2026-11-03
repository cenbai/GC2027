// arm_reach：臂可达带（唯一口径）。判据只有**软限位行程端点** + 转臂量程。
// 不在这里扣 ARM_SERVO_VEL_MARGIN_C2：那个余量的语义是"闭环逼近软限位时把速度钳 0"，
// 属**下发钳制**（device 里做），不是"能不能到"的准入。把它当准入上限会把行程合法值判死：
// 实测例 = 车载槽2 取料读数 140.00mm（11-01 全 3 件 result=0 用过的值）被 (76646-3000) 折出的
// 138.60mm 判成带外 ⇒ chain 第 2 件必失败。
#include "manip/arm/arm_reach.h"

#include "chassis_config.h"

static float counts_to_mm(int32_t counts) { return (float)counts / ARM_EXTEND_COUNTS_PER_MM; }

void arm_raws_reach_band(arm_reach_band_t *out) {
    if (!out) return;
    out->d_lo_mm = counts_to_mm(ARM_EXTEND_MIN_PULSES);
    out->d_hi_mm = counts_to_mm(ARM_EXTEND_MAX_PULSES);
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
