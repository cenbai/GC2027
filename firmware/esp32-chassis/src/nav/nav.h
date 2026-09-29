#ifndef NAV_H
#define NAV_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// ── NAV 速度闭环状态机（map 层的运动执行内核，2026-08-15 重构）────
// MOVE_TO/TURN_TO 提交目标后进入 NAV_MOVE/NAV_TURN；nav_tick 每
// NAV_CTRL_PERIOD_MS 执行一次位置环 + 航向环，输出车体系速度到
// mecanum_nav_speed。到位：位置/航向误差进死区 → 停车 → 静止确认 →
// 复核 → ARRIVED(reason)。参考 hh169874 轮速PID+位置环（国奖），用速度
// 模式闭环替代 ZDT 位置模式——获得移动中 IMU 航向主动修正能力。
// 本模块是控制器，依赖 map 提供场地系位姿（map_get），依赖 mecanum
// 提供速度执行与里程计；不含坐标系/标定语义（那是 map 层）。
//
// 调用方（map.cpp 的 map_move_to/map_turn_to）负责"未标定拒绝"安全网，
// 本模块假设提交时坐标系已建立。

// 主循环周期入口：由 map_tick 每圈调用（内部按 NAV_CTRL_PERIOD_MS 节流）。
void nav_tick(void);

// 速度闭环平移/转向提交（map_move_to/map_turn_to 的委托实现）。
// 支持命令排队：nav 忙时排队，当前命令完成后自动执行下一条
// （解决"连续下发时后一条静默失败"的时序问题）。
bool nav_move_to(int32_t tx, int32_t ty, uint16_t speed_mm_s);
bool nav_turn_to(int32_t target_c);

// 解除到位跟踪（STOP 中断移动时调用，不触发上报；同时清空命令队列）。
void nav_disarm(void);
// 立即上报 ARRIVED(reason)：零位移命令（已在目标点/目标角）无需动作，
// 直接确认到位，避免宿主干等看门狗。
void nav_report(uint8_t reason);

// NAV 忙查询（additive）：供 exec 互锁用——NAV_SETTLING（到位静止确认中）
// 也算忙。只新增查询，不改变既有状态机行为。
bool nav_is_busy(void);

// ARRIVED 上报回调（main 注册，负责把帧发到 USB 与 UART1）。
// yaw_c 单位 0.01°。签名与 map_arrived_cb_t 一致。
typedef void (*nav_arrived_cb_t)(uint8_t reason, int32_t x, int32_t y, int16_t yaw_c);
void nav_set_arrived_cb(nav_arrived_cb_t cb);

#ifdef __cplusplus
}
#endif

#endif // NAV_H
