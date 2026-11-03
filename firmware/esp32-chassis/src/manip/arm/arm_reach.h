#ifndef MANIP_ARM_ARM_REACH_H
#define MANIP_ARM_ARM_REACH_H

// 臂可达带（唯一口径）：伸缩收回读数的可执行区间 + 转臂命令角量程。
// 带的来源只有两个，不含任何实测标定值 ⇒ 换车/换行程只改 config 里的行程宏：
// ① 行程端点 ARM_EXTEND_MIN_PULSES / MAX_PULSES（= 软限位本身）；② 转臂量程
// ARM_ROT_MIN_DEG / ARM_ROT_SOFT_MAX_DEG。"能不能到"的判断（入口可达性、伺服夹紧、
// 交付位姿核对）只引用本文件。
// ⚠ 不要把 ARM_SERVO_VEL_MARGIN_C2 加进这条带：它是"闭环逼近软限位时钳 0 速度"的**下发**
// 语义（device 负责），当准入用会把行程内合法目标判死（136.60→138.60mm 事件）。

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float d_lo_mm, d_hi_mm;     // 伸缩收回读数上/下限（mm；数值越大越缩回）
    float psi_lo_deg, psi_hi_deg;   // 转臂命令角上/下限（度）
} arm_reach_band_t;

void arm_raws_reach_band(arm_reach_band_t *out);
float arm_raws_reach_clamp_d(float d_mm);          // 夹进带后的伸缩读数
bool arm_raws_reach_ok_pose(float psi_deg, float d_mm);   // 转臂与伸缩都在带内

#ifdef __cplusplus
}
#endif
#endif
