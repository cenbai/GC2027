#ifndef MANIP_ARM_NEXT_H
#define MANIP_ARM_NEXT_H

// ── arm_next 顶层门面：机械臂子系统的唯一对外入口 ────────────────────
// 设计全文 docs/new/机械臂模块重构设计_arm_next.md。
//
// 职责边界（外部只认这一个头）：
//   · arm.cpp 只做初始化、tick 调度、事件转发、状态汇总、急停分发；
//   · 扫描/对齐/抓取的控制律在 getring/ 与 task/ 内，本文件不暴露它们的内部状态；
//   · 所有运动只能经 ctrl/ 下发，所有安全判断集中在 ctrl/safe。
//
// 模块外（main / exec / app）不得 include ctrl/、getring/、task/ 的内部头，
//    也不得再直接调用旧 manip/arm*.h 的实现符号——迁移期由本文件底部那组
//    "门面转发"函数统一收口（它们内部暂复用已验证旧后端，行为与切换前一致）。

#include <stdbool.h>
#include <stdint.h>
#include "zdt_motor.h"
#include "manip/arm_vis_internal.h"   // 迁移期：门面回传旧视觉状态快照类型
#include "manip/arm_scan.h"           // 迁移期：门面回传旧扫描状态快照类型
#include "manip/arm/arm_types.h"
#include "manip/arm/getring/getring.h"
#include "manip/arm/task/task.h"

#ifdef __cplusplus
extern "C" {
#endif

// ── 生命周期 ────────────────────────────────────────────────────
// arm_init 内部完成：旧臂轴后端初始化 + 各新子模块 init（scan/align/getring/task）。
// 返回 false = 旧臂后端心跳写入失败（CAN 异常），不阻塞启动，日志可见。
bool arm_next_init(void);

// 主循环周期入口。迁移期由旧已验证执行链提供轴反馈、视觉伺服和取放执行：
//   旧 arm_tick()  → 200ms 位置/状态回读、心跳喂狗、离线判定、视觉/扫描状态机
//   旧 manip_tick()→ 取放序列推进
// 新模块（scan/align/getring/task）不在这里自动推进，避免与旧状态机抢轴。
void arm_next_tick(void);

// CAN 事件路由入口（main 的 app_zdt_event 转发到这里，再进旧臂事件处理）。
void arm_next_handle_zdt_event(const zdt_event_t *event);

// ── 校准与状态 ─────────────────────────────────────────────────
// 完整校准（唯一校准入口）：升降软接触回零 → 转臂回校准角 → 伸缩软接触回零
// → 两轴编码器归零。同步阻塞（最长约 90s），期间 loop 不转，兜底是行程硬上限+超时。
// ⚠ 实现直接复用旧 arm_calibrate()，这里只做结果字段搬迁，不改判据。
bool arm_next_calibrate(arm_next_calib_result_t *out);

// 全机急停时停臂（停两轴电机与停止补发）；底盘停止由 exec 负责。
bool arm_next_stop(void);

bool arm_next_is_busy(void);        // 轴在动 / 取放序列在跑 / 视觉对中活跃
bool arm_next_is_faulted(void);     // 任一臂轴故障锁存
bool arm_next_is_calibrated(void);  // 本次上电零点是否可信
bool arm_next_get_status(arm_state_t *out);   // 只读状态快照（out 为 NULL 返回 false）

// ── 找环定位（getring 子系统）─────────────────────────────────────
// 语义：scan 一次快速扫描 → 按需逐个 align → 产出可执行位姿结果。
// 结果通过 arm_next_locate_take_result 取走（取走后清空，不重复交付）。
bool arm_next_locate_start(const arm_next_getring_request_t *request);
void arm_next_locate_abort(void);
bool arm_next_locate_busy(void);
bool arm_next_locate_take_result(arm_ring_pose_result_t *out);

// ── 抓取/放置任务（task 子系统）───────────────────────────────────
bool arm_next_action_start(const arm_task_request_t *request);
void arm_next_action_abort_freeze(void);   // 0x02 STOP：冻结任务，不发结果
bool arm_next_action_busy(void);
bool arm_next_action_get_status(arm_next_task_status_t *out);

// ── 迁移期门面：协议与调试入口（内部暂复用已验证旧后端）──────────────
// 目的：让 main/exec 不再直接引用旧 arm/manip 符号，先把"调用面"收口；
// 待新 ctrl/getring/task 的对应能力完整后，这些转发再逐个下沉到新实现。
// ⚠ 以下各条的行为与切换前逐字一致（仅换调用名），禁止在转发里加新语义。

// 视觉伺服对中（抓取前置动作；设计 docs/机械臂视觉伺服对中设计.md）
bool arm_next_visual_start(float rotate_cmd_deg);
bool arm_next_visual_start_at(float rotate_cmd_deg, int32_t retract_counts);
void arm_next_visual_abort(void);
bool arm_next_visual_active(void);

// 连续扫描（发现器）。注意 scan_legacy_center 是旧"边扫边完整对中"路径，
// 新设计的 scan 不再使用它；保留只为兼容既有 0x38 sub=3 调试入口。
bool arm_next_scan_legacy_start(float lo_deg, float hi_deg, float step_deg, int8_t dir);
bool arm_next_scan_legacy_start_center(float lo_deg, float hi_deg, float step_deg, int8_t dir,
                                       int32_t retract_counts, float seed_deg);
void arm_next_scan_legacy_abort(void);

// 舵机直控（id 0=转臂走 arm_rot_set_deg，未校准拒绝；其余走通用舵机驱动）
bool arm_next_servo_set_deg(uint8_t id, float deg);
// 臂相对运动（0=上升 1=降低 2=伸长 3=收回，单位 mm）
bool arm_next_move_mm(uint8_t dir, uint16_t mm);
// 维护态失能/恢复（人工摆位；失能期间位置与零点全部不可信）
bool arm_next_release(bool released);
// 车载物料盘槽位（1..3）
bool arm_next_tray_select(uint8_t slot);
// 完整校准（0x25 协议路径用的别名，等价 arm_next_calibrate）
bool arm_next_calibrate_wire(arm_next_calib_result_t *out);

// 轴只读回读（axis: 0=升降 1=伸缩；越界返回 0/false，不越界访问）
int32_t arm_next_axis_counts(uint8_t axis);
float   arm_next_axis_mm(uint8_t axis);
bool    arm_next_axis_present(uint8_t axis);
bool    arm_next_axis_busy(uint8_t axis);
bool    arm_next_axis_failed(uint8_t axis);

// 旧状态机只读快照（0x31 / 0x39 上报用；调用方不得据此参与控制计算）
const arm_vis_status_t  *arm_next_visual_status(void);
const arm_scan_status_t *arm_next_scan_status(void);

// 取放原子动作（0x20 协议路径；动作号语义见旧 manip.h）
bool arm_next_action_start_wire(uint8_t action, uint8_t param);
bool arm_next_action_busy_wire(void);
void arm_next_action_freeze_wire(void);

#ifdef __cplusplus
}
#endif

#endif
