#ifndef MANIP_ARM_ARM_SETTLE_H
#define MANIP_ARM_ARM_SETTLE_H

// ── 轴到位判据的语义档位（arm 公共口径）─────────────────────────────
// 职责：声明"这一次轴的终端位姿需不需要停稳证据"，供 ctrl 与 device 两层共用。
// 单位：档位；拍数只在 config/manip.h 与下方宏定义（本文件不复制数值）。
// 依赖：无。
// 禁止：在编排层（chain / task / getring）自造拍数或阈值——一律用这里的档位。
//
// 为什么需要它：速度闭环进死区后不能立刻摘闭环。实测电机按内部斜坡继续滑行
// （目标 3314 counts 报到位后冲到 1562，冲过 1.06mm），所以摘闭环前要零速保持
// 若干拍，确认位置真的不再变化才报"到位"。拍数只决定"多久报到位"，
// 不放松任何一条判据（软限位、ψ-guard、失联、校准前置全部照旧）。
//
// 分级原则（一句话）：终端位姿是否参与接触 / 是否需要停稳证据。
//   · 参与接触（爪指与物料的相对几何由它决定，或下一步立刻夹/放）⇒ 满拍；
//   · 纯过渡（后续动作是另一根轴，或同轴还要再走几 mm~几十 mm）⇒ 短拍。
//
// 数值口径：拍数 × ARM_SERVO_TICK_MS。标定动作（软接触回零 / 完整校准）走
// device_home.cpp 的同步流程，不经本档位。

#ifdef __cplusplus
extern "C" {
#endif

// 零速保持语义档位（ctrl 与 device 共用同一份枚举，避免两套口径）。
typedef enum {
    // 满拍（ARM_SERVO_HOLD_TICKS 拍，数值在 config/manip.h）：终端位姿参与接触。
    ARM_SETTLE_CONTACT = 0,
    // 过渡短拍（ARM_SERVO_HOLD_TICKS_TRANSIT 拍）：纯过渡步，终端位姿不参与接触。
    ARM_SETTLE_TRANSIT = 1,
} arm_settle_t;

// 过渡步的零速保持拍数：纯过渡步的下一动作在另一执行器/另一轴上，终端位姿不参与接触，
// 只需"位置在 HOLD_TOL 带内连续 2 拍不变"的最小停稳证据（2 拍 × 20ms = 40ms）。
// 接触位姿仍用满拍 ARM_SERVO_HOLD_TICKS（4 拍 = 80ms）：接触步必须等满减速斜坡。
// 约束：本值必须 ≤ ARM_SERVO_HOLD_TICKS（servo_hold_need 对 0/越界值会静默回落到满拍）。
#define ARM_SERVO_HOLD_TICKS_TRANSIT 2

#ifdef __cplusplus
}
#endif

#endif