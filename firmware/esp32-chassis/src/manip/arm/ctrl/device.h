#ifndef MANIP_ARM_NEXT_DEVICE_H
#define MANIP_ARM_NEXT_DEVICE_H

// ── device：arm 域【唯一】器件适配层 ──────────────────────────────
// 职责：把 mm / 度 换成底层协议单位（编码器计数、命令脉冲、PWM、CAN 帧），
// 并缓存器件状态供 safe/ctrl 查询。它不判断安全，也不决定动作顺序。
//
// 单位边界（本文件存在的理由）：
//    计数、命令脉冲、转速、脉宽、CAN 地址只允许出现在 device 实现内部；
//    scan / align / getring / task / ctrl 的公共接口一律只有 mm 与度。
//    历史事故：编码器计数(65536/圈)被当命令脉冲(3200/圈)直发，行程差 20.48 倍。
//
// 依赖方向：device 只向下调旧臂/舵机驱动，禁止反向依赖任何业务层。

#include <stdbool.h>
#include <stdint.h>
#include "zdt_motor.h"
#include "manip/arm/arm_types.h"

#ifdef __cplusplus
extern "C" {
#endif

bool arm_next_device_init(void);
void arm_next_device_tick(void);                                       // 周期刷新状态缓存
void arm_next_device_handle_zdt_event(const zdt_event_t *event);       // CAN 事件入口

// ── 绝对目标（mm / 度）───────────────────────────────────────────
// lower_to_mm    增大 = 下降（升降轴零点在上端定位块）
// retract_to_mm  增大 = 回缩（伸缩轴零点在伸长端硬限位）
// 越限/未校准/离线由下层拒绝并打印，本层只透传结果，不做钳位。
bool arm_next_device_lower_to_mm(float lower_mm);
bool arm_next_device_retract_to_mm(float retract_mm);
bool arm_next_device_rotate_to_deg(float rotate_cmd_deg);

// ── 连续速度（视觉闭环专用）──────────────────────────────────────
// 与绝对目标的区别：没有目标位置，速度由调用方按误差每拍重算，
// 底层用命令新鲜度 TTL 兜底（调用方停更即自动停车）。
// ⚠ 退出时必须调用 release_*_velocity()，不要指望 TTL。
bool arm_next_device_lower_velocity(float mm_s);
bool arm_next_device_retract_velocity(float mm_s);
bool arm_next_device_release_lower_velocity(void);
bool arm_next_device_release_retract_velocity(void);

// ── 末端与物料盘 ────────────────────────────────────────────────
bool arm_next_device_gripper_open(void);
bool arm_next_device_gripper_close(void);
bool arm_next_device_tray_select(uint8_t slot);   // 槽位表在本层内部，业务层只认槽号

// 停两轴（停止帧 + 补发至 ACK）；不越界去停底盘或其他子系统。
bool arm_next_device_stop_all(void);

// 刷新并取出状态快照（out 为 NULL 时仍会刷新，返回 true）。
bool arm_next_device_get_state(arm_state_t *out);

#ifdef __cplusplus
}
#endif

#endif
