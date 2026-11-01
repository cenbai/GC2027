#ifndef MANIP_ARM_ARM_REACH_H
#define MANIP_ARM_ARM_REACH_H

// ── 臂可达带（唯一口径）：伸缩收回读数的可执行区间 + 转臂命令角量程 ──────
// 为什么需要一处权威：同一个问题（"这个伸缩读数/这条位姿到得了吗"）以前有两套答案——
//   · 任务侧按 [ARM_EXTEND_MIN_PULSES, ARM_EXTEND_MAX_PULSES] 判（= [0, 144.25]mm）；
//   · 伺服闭环按 [min+margin, max−margin] 夹紧。
// 两套口径对同一目标给出不同结论，就会出现"判为可达、下发却顶在端点上停住"。
// 现在唯一来源是本文件，任何"能不能到"的判断（入口可达性、瞄准步夹紧、交付位姿核对、
// 伺服粗修夹紧）都只引用它。
//
// 带的三个数各自来自哪里（判据只允许来自这三类）：
//   ① 行程端点：ARM_EXTEND_MIN_PULSES / ARM_EXTEND_MAX_PULSES（config/manip.h，机械行程）。
//   ② 伺服速度余量：ARM_SERVO_VEL_MARGIN_C2 —— 闭环逼近软限位时按该余量强制 0 速度
//      （ctrl/device_axis.cpp），即"带内的目标才追得动"，属于机械/驱动量，不是标定值。
//   ③ 转臂量程：ARM_ROT_MIN_DEG / ARM_ROT_SOFT_MAX_DEG（config/manip.h，软件量程）。
// 带内不含任何"某次实测读数"⇒ 换车/换行程只需要改 config 里的行程宏。

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float d_lo_mm;      // 伸缩收回读数下限（mm；数值越大越缩回）
    float d_hi_mm;      // 伸缩收回读数上限（mm）
    float psi_lo_deg;   // 转臂命令角下限（度）
    float psi_hi_deg;   // 转臂命令角上限（度）
} arm_reach_band_t;

// 读取唯一口径（out 不参与计算，只回填）。
void arm_raws_reach_band(arm_reach_band_t *out);

// 把"想去的伸缩读数"夹进带；返回值 = 夹紧后的值。夹紧量 != 0 就说明够不着。
float arm_raws_reach_clamp_d(float d_mm);

// 未夹紧的需求量：>0 = 该需求在带外（够不着），数值 = 离带多远（mm）；带内返回 0。
float arm_raws_reach_over_mm(float d_mm);

// 位姿可执行性（转臂量程 + 伸缩带）：两者都在带内才 true。
bool arm_raws_reach_ok_pose(float psi_deg, float d_mm);

#ifdef __cplusplus
}
#endif
#endif
