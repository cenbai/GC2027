#ifndef MANIP_ARM_CTRL_DEVICE_H
#define MANIP_ARM_CTRL_DEVICE_H

// ── device：arm 域【唯一】器件层（ctrl 私有头）────────────────────────
// 职责：把机构语义（mm / 度）换算成器件单位并下发；把 CAN / 舵机反馈收成状态缓存；
//       在真正下发前做器件边界预检（校准/维护态/离线/行程/几何）。
// 单位：对外只有 mm 与度；编码器 counts、命令脉冲、转速、脉宽、CAN 地址只在本层内部。
// 依赖：只向下调 zdt_motor / servo 驱动，禁止反向依赖任何业务层。
// 禁止：本头只允许 ctrl/ 目录内的实现文件 include；上层一律经 ctrl.h。
//
// 两层安全的结构性落点：
//   ① 预检 device_check_*：整条位姿一次判完再下发，杜绝"半条命令"把机构留在未知构型；
//   ② 下发 device_*_to_*：预检在下发内部再执行一次，任何新增入口都绕不过它。
//
// 并发：运动帧只由独立控制拍下发（见 device_internal.h 的并发模型）；
//       本层公开函数都是"命令任务上下文"接口，不阻塞等待到位。

#include <stdbool.h>
#include <stdint.h>
#include "zdt_motor.h"
#include "manip/arm/arm_types.h"
#include "manip/arm/arm_settle.h"   // 零速保持语义档位（arm 公共口径）

#ifdef __cplusplus
extern "C" {
#endif

// ── 下发预检（只判不发，无副作用）──────────────────────────────────
// 语义：三轴位姿一次判完；任一维不通过就完全不发命令。
// 判定内容（顺序即优先级）：
//   ① 器件安全前置：未校准 / 维护态 / 轴离线；
//   ② 单轴器件范围：升降/伸缩软限位、转臂软件上限；
//   ③ 组合时序：转臂未越过 ψ-guard 角时不得深下降；
//   ④ 几何安全地图：转臂角 ↔ 实测伸缩包络 + 下降深度两档上限（72 / 170mm）。
// 失败原因写进 *error（诊断口径，见 arm_types.h 的 arm_safe_error_t）。
bool device_check_pose(const arm_pose_t *pose, arm_safe_error_t *error);
bool device_check_lower(float lower_mm, arm_safe_error_t *error);
bool device_check_retract(float retract_mm, arm_safe_error_t *error);
bool device_check_rotate(float rotate_cmd_deg, arm_safe_error_t *error);

bool device_init(void);                                          // 心跳写入 + 状态自检
void device_tick(void);                                          // 控制拍：周期巡检
void device_handle_zdt_event(const zdt_event_t *event);          // CAN 事件入口

// ── 绝对目标（mm / 度）───────────────────────────────────────────
// lower_to_mm    增大 = 下降（升降轴零点在上端定位块）
// retract_to_mm  增大 = 回缩（伸缩轴零点在伸长端硬限位）
// 越限/未校准/离线一律【拒绝】（不钳位），原因由本层打印。
// settle：本部运动收尾要不要停稳证据（档位见 manip/arm/arm_settle.h）。
bool device_lower_to_mm(float lower_mm, arm_settle_t settle = ARM_SETTLE_CONTACT);
bool device_retract_to_mm(float retract_mm, arm_settle_t settle = ARM_SETTLE_CONTACT);
bool device_rotate_to_deg(float rotate_cmd_deg);

// ── 位置模式（0xFD）单轴到绝对 mm：LIFT 的生产路径（chain 的 LIFT 步）──
// 与速度模式共用同一份预检与收尾判据；差别只在"如何逼近目标"：
// 本层每拍重算梯形速度 vs 电机内部梯形规划器。
// 到位判据：进死区 + 零速保持满拍。另有一条收尾判据：电机内部规划结束（位置连续
// ARM_SERVO_STALL_MS 不变）却仍未进死区 ⇒ 结束本条动作并记"异常收尾"。
// lower_mm / retract_mm 语义与上面完全一致（零点同侧、数值增大同向）。
bool device_lower_to_mm_pos(float lower_mm, uint16_t rpm,
                            arm_settle_t settle = ARM_SETTLE_CONTACT);
bool device_retract_to_mm_pos(float retract_mm, uint16_t rpm,
                              arm_settle_t settle = ARM_SETTLE_CONTACT);

// ── 连续速度（视觉闭环专用）──────────────────────────────────────
// 与绝对目标的区别：没有目标位置，速度由调用方按视觉误差每拍重算。
// 退出必须显式调 release_*：本层不设"命令停更自动停车"。release 在速度模式生效时
// 必定下发零速帧（下一控制拍，单一发送者），把轴交回静止。
bool device_lower_velocity(float mm_s);
bool device_retract_velocity(float mm_s);
void device_release_lower_velocity(void);
void device_release_retract_velocity(void);
bool device_axis_velocity_active(uint8_t axis);   // 该轴是否在连续速度模式

// ── 末端与物料盘 ────────────────────────────────────────────────
bool device_gripper_open(void);
bool device_gripper_close(void);
bool device_gripper_set_deg(float deg);      // 通用入口（序列里的中间角）
bool device_tray_select(uint8_t slot);       // 槽位表在本层内部，业务层只认槽号
bool device_tray_set_deg(float deg);         // 直接给命令角（模板里的已标定角度）
float device_tray_slot_deg(uint8_t slot);    // 槽位角（越界 -1）

// 舵机：直控（按 arm_servo_id_t 选择）与到位估算。
// 转臂走 device_rotate_to_deg 的校准闸门 + 软件上限；其余走通用驱动。
bool device_servo_set_deg(uint8_t servo_id, float deg);
bool device_servo_busy(uint8_t servo_id);   // 无位置反馈：按命令 + 斜坡估算

// ── 台架实测：软限位全旁路（RAM 开关；复位恢复默认）─────────────────
// 用途：人工把机构开到机械极限做实测（标定 / 量机 / 重做几何地图）。
// on=1 旁路：① 升降/伸缩行程软限位与每拍越限兜底 ② 转臂软件上限
//            ③ ψ-guard 时序约束 ④ 几何安全地图（实测包络 + 72/170 深度分档）
// on=0 全部恢复（默认）。不旁路：未校准/维护态/离线。
bool device_set_soft_limit_bypass(bool on);
bool device_soft_limit_bypassed(void);

// 停两轴：置待发停止帧（每轴一帧 FE，不补发、不等待确认）；不碰底盘/其它子系统。
bool device_stop_all(void);

// ── 校准与维护态 ────────────────────────────────────────────────
// 完整校准（唯一校准入口）：升降软接触回零 → 转臂回校准角 → 伸缩软接触回零
// → 两轴编码器归零。同步阻塞（最长约 90s），完成后两轴停在各自零点。
// 校准期间控制拍跳过巡检/闭环（校准自己独占两轴）。
bool device_calibrate(arm_calib_result_t *out);

// 维护态失能/恢复（人工摆位）。失能期间位置与零点全部不可信，
// 恢复后必须重新校准才能再动臂。
bool device_set_released(bool released);
bool device_is_released(void);

// ── 只读状态 ────────────────────────────────────────────────────
// 刷新并取出状态快照（out 为 NULL 时仍会刷新，返回 true）。
bool device_get_state(arm_state_t *out);

bool     device_axis_present(uint8_t axis);
bool     device_axis_busy(uint8_t axis);       // 该轴闭环进行中
// 上一条单轴动作是否异常收尾（结果位，不是锁存；新动作开始/停止时清零）。
bool     device_axis_failed(uint8_t axis);
int32_t  device_axis_counts(uint8_t axis);
float    device_axis_mm(uint8_t axis);

bool     device_is_calibrated(void);
bool     device_is_present(void);              // 两轴都在线
bool     device_is_busy(void);                 // 任一轴闭环进行中或转臂在走

// 转臂舵机（命令角语义；无位置反馈）
bool     device_rotate_busy(void);
float    device_rotate_command_deg(void);
float    device_rotate_quantized_deg(float deg);

#ifdef __cplusplus
}
#endif

#endif
