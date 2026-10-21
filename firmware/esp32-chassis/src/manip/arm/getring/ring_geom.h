#ifndef MANIP_ARM_GETRING_RING_GEOM_H
#define MANIP_ARM_GETRING_RING_GEOM_H

// ── 半径 ↔ 伸缩读数的唯一换算点（getring/scan/align 三方共用）──────────
// 为什么要单独一个头：scan 选目标、align 判验收、getring 做几何递推、
// 环2 扫弧反算，全都要用同一条标定。各处自己抄一份 R0/SCALE/OFFSET
// 就等于制造第二套口径（重复换算＝口径偏差），改一处忘一处必然对不上。
//
// 标定来源（实测）：
//   R = ARM_VIS_R0_MM − (ARM_RING_D_SCALE · d + ARM_RING_D_OFFSET_MM)
//     = 282.3 − (0.905·d + 5.0)
// 符号语义：d 是**收回读数**（数值越大＝伸得越短＝末端越靠近转轴），
// 因此 d 与 R **反向**：d 增大 ⇒ R 减小。反算时别把方向弄反。
//
// 只用 <math.h> 与宏，无状态、可内联，任何一层都可安全调用。

#include <math.h>
#include "chassis_config.h"

// 收回读数（mm）→ 真实平面半径（mm）
static inline float ring_radius_mm(float d_read_mm) {
    return ARM_VIS_R0_MM - (ARM_RING_D_SCALE * d_read_mm + ARM_RING_D_OFFSET_MM);
}

// 真实平面半径（mm）→ 收回读数（mm）：ring_radius_mm 的严格反函数。
// d = (R0 − OFFSET − R) / SCALE
// 环3 R=237.4 ⇒ d≈44.09mm（验收带 d∈[19.78, 68.40]）；
// 环2 R=186.2 ⇒ d≈100.66mm（验收带 d∈[76.35, 124.97]）。
static inline float ring_d_of_radius_mm(float radius_mm) {
    return (ARM_VIS_R0_MM - ARM_RING_D_OFFSET_MM - radius_mm) / ARM_RING_D_SCALE;
}

// px/mm 纵向增益：像素纵向残差 → 伸缩 mm。与 align 侧
// align_radius_observed_mm() 的兜底式 kd = 1/(ARM_RING_OD_MM/w) 同一条式子。
// w 非法时返回 0，调用方须自行判无效（禁止除零）。
static inline float ring_kd_px_per_mm(float w_px) {
    if (!(w_px > 1.0f)) return 0.0f;
    const float kd = 1.0f / (ARM_RING_OD_MM / w_px);
    return (kd > 0.01f) ? kd : 0.0f;
}

// 由「当前伸缩读数 + 该候选框的纵向像素残差」推出该候选的观测半径（mm）。
// 这就是 align 侧 align_radius_observed_mm() 的口径：d_est = d_now + v/kd。
//   v > 0 ⇒ 框在画面下方 ⇒ 需要加大收回读数（缩回）才能把框拉到中心 ⇒ d_est 变大；
//   d 变大 ⇒ R 变小。方向别弄反。
// 返回 0 表示无法估算（w 非法），调用方应按"无先验"处理，不得当成半径 0。
static inline float ring_radius_observed_mm(float d_now_mm, float v_px, float w_px) {
    const float kd = ring_kd_px_per_mm(w_px);
    if (kd <= 0.0f) return 0.0f;
    return ring_radius_mm(d_now_mm + v_px / kd);
}

#endif