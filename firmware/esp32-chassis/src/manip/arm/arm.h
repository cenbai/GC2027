#ifndef MANIP_ARM_H
#define MANIP_ARM_H

// ── arm：机械臂子系统的唯一对外门面 ──────────────────────────────────
// 设计全文 docs/机械臂模块设计.md。
//
// 职责边界（模块外只认这一个头）：
//   · arm.cpp 只做初始化、tick 调度、事件路由、状态汇总、急停分发；
//   · 扫描/对齐/抓取的控制律在 getring/ 与 task/ 内，本文件不暴露它们的内部状态；
//   · 所有运动只能经 ctrl/ 下发，所有安全判断集中在 ctrl/safe 与器件边界。
//
// 模块外（main / exec / app）不得 include ctrl/、getring/、task/ 的内部头，
//    也不得直接调用 device / 舵机 / CAN；需要的能力都在本文件里。

#include <stdbool.h>
#include <stdint.h>

#include "zdt_motor.h"                 // zdt_event_t（事件路由入口）
#include "manip/arm/arm_types.h"       // arm_pose_t / arm_state_t / arm_calib_result_t
#include "manip/arm/ctrl/ctrl.h"       // ctrl_state_t（控制状态快照的一部分）
#include "manip/arm/getring/align/align.h"
#include "manip/arm/getring/scan/scan.h"

#ifdef __cplusplus
extern "C" {
#endif

// ── 生命周期 ────────────────────────────────────────────────────
// 内部完成：器件层初始化（心跳写入 + 状态自检）+ 各子模块 init。
// 返回 false = 心跳写入失败（CAN 异常）；不阻塞启动，日志可见。
bool arm_init(void);

// 主循环周期入口：器件反馈 → 控制闭环 → 定位流程 → 任务序列。
void arm_tick(void);

// CAN 事件路由入口（main 的 app_zdt_event 转发到这里）。
void arm_handle_zdt_event(const zdt_event_t *event);

// ── 校准与状态 ─────────────────────────────────────────────────
// 完整校准（唯一校准入口）：升降软接触回零 → 转臂回校准角 → 伸缩软接触回零
// → 两轴编码器归零。同步阻塞（最长约 90s），期间 loop 不转，兜底是行程硬上限+超时。
bool arm_calibrate(arm_calib_result_t *out);

// 校准完成回调（0x30 上报用）：无论调用方是谁（0x25 手动 / 上电自动），
// 校准一结束就必须上报一次，否则上位机看不到臂的校准状态。
typedef void (*arm_calib_cb_t)(bool executed, const arm_calib_result_t *res);
void arm_set_calib_cb(arm_calib_cb_t cb);

// 全机急停时停臂（停两轴电机与停止补发）；底盘停止由 exec 负责。
bool arm_stop(void);

bool arm_is_busy(void);        // 轴在动 / 定位流程在跑 / 取放序列在跑
bool arm_is_faulted(void);     // 任一臂轴故障锁存
bool arm_is_calibrated(void);  // 本次上电零点是否可信
bool arm_get_status(arm_state_t *out);   // 只读状态快照（out 为 NULL 返回 false）

// ── 找环定位（getring 子系统）─────────────────────────────────────
// 语义：scan 一次快速扫描 → 按需逐个 align → 产出可执行位姿结果。
// 结果通过 arm_locate_take_result 取走（取走后清空，不重复交付）。
bool arm_locate_start(const void *request);      // getring_request_t（内部头类型，见 getring.h）
void arm_locate_abort(void);
bool arm_locate_busy(void);
bool arm_locate_take_result(arm_ring_pose_result_t *out);
// 三环批量定位（0x20 action=8）结束后，按定位顺序读已验证环的臂系平面坐标：
//   idx 0..2（0=环3 1=环2 2=环1，按定位先后，不是视觉环号）；原点=升降轴、
//   x=转臂命令角 0° 方向、y 随之；半径换算在 getring 内（唯一口径）。
//   ring_no 只作核对（视觉环号会误读）。返回 false = 越界/该条未验证。
bool    arm_locate_ring_get(uint8_t idx, float *x_mm, float *y_mm, uint8_t *ring_no);
uint8_t arm_locate_ring_count(void);

// ── 抓取/放置任务（task 子系统，0x20 协议路径）─────────────────────
bool arm_action_start(uint8_t action, uint8_t param);
void arm_action_abort_freeze(void);            // 0x02 STOP：冻结任务，不发结果
bool arm_action_busy(void);

// ── 链式取放的环→槽映射（0x3A CHAIN_MAP）────────────────────────
// 环号↔物料槽不是固定对应（命题：物料按任务码颜色/顺序摆放、转盘停位随机），
// 所以必须是运行时量。map[i] = 环 i+1 使用的槽位，必须 1..3 的排列；
// 默认占位 1→1 / 2→2 / 3→3。非法映射拒绝并且不改变现有值。
bool arm_chain_set_map(const uint8_t map[3]);
bool arm_chain_get_map(uint8_t out[3]);
const char *arm_action_name(uint8_t action);
const char *arm_action_result_name(uint8_t result);
typedef void (*arm_action_result_cb_t)(uint8_t action, uint8_t result);
void arm_set_action_result_cb(arm_action_result_cb_t cb);

// ── 视觉对准（0x2E/0x31 调试入口）──────────────────────────────────
// psi_target_deg < 0 = 用宏里的示教目标角；retract_mm <= 0 = 保持当前半径。
bool arm_align_start(float psi_target_deg, float retract_mm);
void arm_align_abort(void);
bool arm_align_active(void);
// 对准状态快照：直接复用 getring/align 的只读类型，不在此复制字段
// （复制会产生第二套口径）。模块外只当遥测用，不据此参与控制计算。
#include "manip/arm/getring/align/align.h"
const align_status_t *arm_align_status(void);
const char *arm_align_state_name(uint8_t state);

// ── 连续扫描（0x38/0x39 调试入口）──────────────────────────────────
// 新设计扫描：只发现、只给粗略方位；扫描过程中不启动精确对齐。
bool arm_scan_run(float rotate_lo_deg, float rotate_hi_deg, float step_deg);
void arm_scan_stop(void);
// 扫描状态快照：同上，复用 getring/scan 的只读类型。
#include "manip/arm/getring/scan/scan.h"
const arm_scan_status_t *arm_scan_status(void);

// ── 调试直控（0x21 / 0x23 / 0x26 / 0x37）───────────────────────────
// 舵机直控（id 0=转臂走校准闸门+软件上限；其余走通用舵机驱动）
bool arm_servo_set_deg(uint8_t id, float deg);
// 臂相对运动（0=上升 1=降低 2=伸长 3=收回，单位 mm）
bool arm_move_mm(uint8_t dir, uint16_t mm);
// 位置模式到绝对 mm（0x3C）：**仅阶段 0 A/B 测量用**，不是生产入口。
// axis 0=升降 1=伸缩；准入与几何/软限位判据与 arm_move_mm 完全相同，
// 只有"如何逼近目标"不同（电机内部梯形规划 vs 本层每拍重算速度）。
bool arm_move_mm_pos(uint8_t axis, float mm, uint16_t rpm);
// 维护态失能/恢复（人工摆位；失能期间位置与零点全部不可信）
bool arm_set_released(bool released);
// 故障锁存清除（0x3B）。硬类需人工确认；清除后下一条动作进入恢复网
// （只许离开硬端的方向、首条 ≤2mm、限速 15mm/s，直到正常到位一次）。
bool arm_fault_clear(bool force);
// 台架实测：软限位全旁路（行程/转臂上限/时序护栏/几何地图）。RAM 开关，复位恢复默认。
bool arm_set_soft_limit_bypass(bool on);
bool arm_soft_limit_bypassed(void);
// 车载物料盘槽位（1..3）
bool arm_tray_select(uint8_t slot);

// ── 只读回读（0x27/0x28 协议）────────────────────────────────────
// 轴: 0=升降 1=伸缩；越界返回 0/false，不越界访问。
// counts 只用于协议回读显示，不参与目标位姿计算（那是 ctrl 的 mm 口径）。
int32_t arm_axis_counts(uint8_t axis);
float   arm_axis_mm(uint8_t axis);
bool    arm_axis_present(uint8_t axis);
bool    arm_axis_busy(uint8_t axis);
bool    arm_axis_failed(uint8_t axis);

// 转臂舵机只读（0x27 轴 2）：该路无位置反馈，返回**最后命令角**（度）；
// 从未命令过返回 -1。busy 是舵机驱动的斜坡估算，不代表机械已到位。
float   arm_rotate_command_deg(void);
bool    arm_rotate_busy(void);

#ifdef __cplusplus
}
#endif

#endif
