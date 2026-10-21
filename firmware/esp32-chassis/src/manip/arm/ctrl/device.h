#ifndef MANIP_ARM_CTRL_DEVICE_H
#define MANIP_ARM_CTRL_DEVICE_H

// ── device：arm 域【唯一】器件层 ──────────────────────────────────
// 职责：把机构语义（mm / 度）换成器件单位并下发；把 CAN/舵机反馈收成状态缓存。
// 器件命令与状态都在这里闭环，上层（ctrl / scan / align / task）不碰协议细节。
//
// 单位边界（本文件存在的理由）：
//    编码器计数、命令脉冲、转速、脉宽、CAN 地址只允许出现在 device 实现内部；
//    scan / align / getring / task / ctrl 的公共接口一律只有 mm 与度。
//    历史事故：编码器计数(65536/圈)被当命令脉冲(3200/圈)直发，行程差 20.48 倍。
//
// 依赖方向：device 只向下调 ZDT/CAN 与舵机驱动，禁止反向依赖任何业务层。

#include <stdbool.h>
#include <stdint.h>
#include "zdt_motor.h"
#include "manip/arm/arm_types.h"
#include "manip/arm/arm_settle.h"   // 零速保持语义档位（arm 公共口径）

#ifdef __cplusplus
extern "C" {
#endif

// ── 下发预检（器件安全 + 几何地图，合并为**一次判完**）────────────────
// 为什么在 device：器件边界是机械安全的**唯一**结构性落点（任何入口都绕不过去），
// 所以"能不能动"的完整结论也收在这里，而不是散在 ctrl 的每个入口各判一遍。
// 语义：三轴位姿一次判完；任一维不通过就完全不发命令，
//   杜绝"升降已下发、伸缩被拒"这种半条命令把机构留在未知构型。
// 判定内容（顺序即优先级）：
//   ① 器件安全前置：未校准/维护态/停止未 ACK/轴故障/轴离线；
//   ② 单轴器件范围：升降/伸缩软限位、转臂软件上限；
//   ③ 几何安全地图（safe）：转臂角↔安全伸缩包络 Rm(ψ)、下降深度分档
//      （底盘投影区 105mm / 扫描窗口 144.81mm）。
// 只判不发、无副作用；失败原因由 arm_safe_error_t 给出（定义在 arm_types.h，跨层共享）。

// 整条位姿预检：三轴逐个查（含地图）。返回 false 时 *error 给出首个不通过的原因。
bool device_check_pose(const arm_pose_t *pose, arm_safe_error_t *error);
// 单轴预检（无副作用）
bool device_check_lower(float lower_mm, arm_safe_error_t *error);
bool device_check_retract(float retract_mm, arm_safe_error_t *error);
bool device_check_rotate(float rotate_cmd_deg, arm_safe_error_t *error);

bool device_init(void);                                          // 心跳写入 + 状态自检
void device_tick(void);                                          // 周期刷新状态缓存
void device_handle_zdt_event(const zdt_event_t *event);          // CAN 事件入口

// ── 绝对目标（mm / 度）───────────────────────────────────────────
// lower_to_mm    增大 = 下降（升降轴零点在上端定位块）
// retract_to_mm  增大 = 回缩（伸缩轴零点在伸长端硬限位）
// 越限/未校准/离线一律【拒绝】（不钳位），原因由本层打印。
// settle：本部运动收尾要不要停稳证据（档位见 manip/arm/arm_settle.h）。
//   默认满拍 = 分级前行为；短拍只改"零速保持几拍就报到位"，不改任何安全判据。
bool device_lower_to_mm(float lower_mm, arm_settle_t settle = ARM_SETTLE_CONTACT);
bool device_retract_to_mm(float retract_mm, arm_settle_t settle = ARM_SETTLE_CONTACT);
bool device_rotate_to_deg(float rotate_cmd_deg);

// ── 位置模式（0xFD）单轴到绝对 mm：仅阶段 0 A/B 测量用，不是生产路径 ──────
// 与上面两个入口共用**同一份**预检（校准/离线/停止未确认/在动/软限位/ψ-guard/
// 故障锁存/恢复网）与 tick 里的全部安全兜底；差别只在"如何逼近目标"：
// 本层每拍重算梯形速度 (+爬行段+零速保持)  vs  电机内部梯形规划器。
// lower_mm / retract_mm 语义与上面完全一致（零点同侧、数值增大同向）。
// ⚠ 只用于单轴小行程对照实验；不要接进 chain / task / getring。
bool device_lower_to_mm_pos(float lower_mm, uint16_t rpm,
                            arm_settle_t settle = ARM_SETTLE_CONTACT);
bool device_retract_to_mm_pos(float retract_mm, uint16_t rpm,
                              arm_settle_t settle = ARM_SETTLE_CONTACT);

// ── 连续速度（视觉闭环专用）──────────────────────────────────────
// 与绝对目标的区别：没有目标位置，速度由调用方按误差每拍重算，
// 底层用命令新鲜度 TTL 兜底（调用方停更即自动停车）。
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
// 转臂走 device_rotate_to_deg 的校准闸门+软件上限；其余走通用驱动。
bool device_servo_set_deg(uint8_t servo_id, float deg);
bool device_servo_busy(uint8_t servo_id);   // 无位置反馈：按命令+斜坡估算

// ── 台架实测：软限位全旁路（RAM 开关；复位恢复默认=安全）───────────────
// 用途：人工把机构开到机械极限做实测（标定 / 量机 / 重做几何地图）。
// on=1 旁路：① 升降/伸缩行程软限位（预检 + 启动 + 每拍兜底 + 逼近余量）
//            ② 转臂软件上限 ARM_ROT_SOFT_MAX_DEG
//            ③ "转臂角不足不得深下降"时序护栏
//            ④ 几何安全地图（实测包络表 + 深度分档 72/170）
// on=0 全部恢复（默认）。不旁路真实故障前置：未校准/维护态/离线/故障/停止未确认。
bool device_set_soft_limit_bypass(bool on);
bool device_soft_limit_bypassed(void);

// 停两轴（停止帧 + 补发至 ACK）；不越界去停底盘或其他子系统。
bool device_stop_all(void);

// ── 故障锁存的清除（0x3B ARM_FAULT_CLEAR）──────────────────────────
// 为什么需要显式入口：锁存的置位点是速度闭环收尾，"新命令清除锁存"只有经过
// 恢复网判据才成立（见 device_recovery.cpp）。硬类故障（堵转保护/过流过温/
// 无进展/越软限位）不自动解——它没有"瞬态"证据，自动解等于默认忽略卡滞。
// 安全兜底：电机自身的堵转/过流保护始终生效，真卡滞会在下一条动作里再次锁存；
// force 只跳过"人工确认"这一步，不跳过"有轴未停/轴离线"这两条前置。
bool device_fault_clear(bool force);

// ── 校准与维护态 ────────────────────────────────────────────────
// 完整校准（唯一校准入口）：升降软接触回零 → 转臂回校准角 → 伸缩软接触回零
// → 两轴编码器归零。同步阻塞（最长约 90s），完成后两轴停在各自零点。
bool device_calibrate(arm_calib_result_t *out);

// 维护态失能/恢复（人工摆位）。失能期间位置与零点全部不可信，
// 恢复后必须重新校准才能再动臂。
bool device_set_released(bool released);
bool device_is_released(void);

// ── 只读状态 ────────────────────────────────────────────────────
// 刷新并取出状态快照（out 为 NULL 时仍会刷新，返回 true）。
bool device_get_state(arm_state_t *out);

bool     device_axis_present(uint8_t axis);
bool     device_axis_busy(uint8_t axis);       // 未完成 / 停止 ACK 未确认
bool     device_axis_failed(uint8_t axis);
int32_t  device_axis_counts(uint8_t axis);
int32_t  device_axis_target(uint8_t axis);
float    device_axis_mm(uint8_t axis);

bool     device_is_calibrated(void);
bool     device_is_present(void);              // 两轴都在线
bool     device_is_busy(void);                 // 任一轴未停

// 转臂舵机（命令角语义；无位置反馈）
bool     device_rotate_busy(void);
float    device_rotate_command_deg(void);
float    device_rotate_quantized_deg(float deg);
const char *device_axis_name(uint8_t axis);    // 日志用轴名（越界返回 "?"）

#ifdef __cplusplus
}
#endif

#endif
