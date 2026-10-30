#pragma once
// ── arm 主机回归假器件层：假 ZDT 两轴 / 假四路舵机 / 假 StepMotor / 假臂端相机 ──
// 只编进 tests/host 目标；不编 src/zdt_motor.cpp、src/can.cpp、src/devices/servo/servo.cpp。
//
// 假 ZDT 是"物理模型"而不是"命令回显"：每轴维护编码器计数与速度，按 harness 的
// 虚拟时钟（host_us）积分；到位/顶住/电流都由模型算出。事件回包统一经
// ctrl_handle_zdt_event(zdt_event_t) 派发，走的是真实 device 事件路由（0x36/0x3A/0xFE）。
// 假相机按"当前真实位姿反算像素"成像：环在世界极坐标里固定，像素由臂位姿与
// 固件自己使用的标定式（k_psi/kd/框宽随深度）反算，因此视觉闭环的收敛条件与
// 真实系统同构（不是写死"永远对齐"）。
//
// 本头放在 stubs/ 下，测试直接 include；不属于被测逻辑。
#include <stdint.h>
#include <stdbool.h>

#include "link/arm_cam.h"   // arm_cam_item_t（假相机参数记录）

#ifdef __cplusplus
extern "C" {
#endif

// ── 假 ZDT：地址与 arm 两轴一致（config/manip.h ARM_ZDT_ADDR_*）──
#define FAKE_ZDT_ADDR_LIFT 5
#define FAKE_ZDT_ADDR_EXT  6

// 复位全部假器件（不动虚拟时钟；测试自己 host_reset_clock）。
void fake_devices_reset(void);
// 派发已到期的异步事件（模拟 CAN RX 任务在控制拍之间运行）。
// 主机回归在每次 host_on_tick 开头调它；假器件的其它 API 入口也会先派发到期事件。
void fake_devices_poll(void);

// 编码器计数（= 0x36 回读值；校准零点由 zdt_zero_current_position 置 0）。
int32_t fake_axis_counts(uint8_t addr);
// 最近一次绝对目标（编码器计数；0xFD 位置模式按 20.48 折算后的结果）。
int32_t fake_axis_target_counts(uint8_t addr);
// 最近一次速度命令的方向（+1 = 计数增大/CW，-1 = 计数减小/CCW，0 = 停）。
int8_t fake_axis_cmd_dir(uint8_t addr);
// 最近一次速度命令的 rpm 幅值（0 = 零速/停止）。
uint16_t fake_axis_cmd_rpm(uint8_t addr);
// 速度命令帧计数（区分"下发过零速"与"从未下发"）。
uint32_t fake_axis_speed_frames(uint8_t addr);
// 位置最后一次变化的虚拟毫秒时刻（到位判据：从此刻起数零速保持拍）。
uint32_t fake_axis_last_move_ms(uint8_t addr);
// 零速（rpm=0）速度命令帧计数与最后一次零速帧的毫秒时戳。
uint32_t fake_axis_zero_speed_frames(uint8_t addr);
uint32_t fake_axis_last_zero_ms(uint8_t addr);
// 最近一次 0xFD 位置命令的原始参数：脉冲 / rpm / 模式 / 绝对目标计数。
int32_t fake_axis_last_pos_pulses(uint8_t addr);
uint16_t fake_axis_last_pos_rpm(uint8_t addr);
uint8_t fake_axis_last_pos_mode(uint8_t addr);
uint32_t fake_axis_pos_cmd_frames(uint8_t addr);
// 物理行程限位（编码器计数；默认 [0, 0x7FFFFFFF]，校准后零点即下端）。
void fake_axis_set_limits(uint8_t addr, int32_t lo_counts, int32_t hi_counts);
// 模拟该地址不应答（离线/丢帧注入）。
void fake_axis_set_silent(uint8_t addr, bool silent);
// 0x36 回读命令计数与最后一次命令时刻。用于构造"反馈龄超过失联阈值"的确定性时序：
// 真实 CAN 的应答是异步到达的（本假层按命令后 1ms 派发），闭环首拍看到的是**上一拍**
// 的反馈时刻——这正是"从空闲进入闭环未重置新鲜度基准"会假报失联的原因。
uint32_t fake_axis_read_frames(uint8_t addr);
uint32_t fake_axis_last_read_ms(uint8_t addr);
// 异步事件统计（诊断"回包到底有没有派发出去"）：入队/派发/积压。
uint32_t fake_events_queued(void);
uint32_t fake_events_delivered(void);
uint32_t fake_events_pending(void);
// 模拟电机状态位（0x08 堵转 / 0x80 过流）：下一次 0x37（读状态）回该值。
void fake_axis_set_motor_status_flags(uint8_t addr, uint8_t flags);

// ── 假舵机（四路）──
float    fake_servo_cmd_deg(int id);      // 最后命令角（未激活 -1）
float    fake_servo_target_deg(int id);   // 目标角（未激活 -1）
uint16_t fake_servo_raw_us(int id);       // 脉宽直控值（0 = 从未直控）
uint32_t fake_servo_cmd_count(int id);    // 角度命令次数
bool     fake_servo_channel_active(int id);

// ── 假臂端相机 ──
// 世界模型：环心在臂系极坐标 (radius_mm, bearing_deg)，bearing = 转臂命令角 0° 方向。
void fake_cam_add_ring(float radius_mm, float bearing_deg, uint8_t ring_no);
// 原料区物料帧：直接给像素观测，绕过圆环成像模型；fake_cam_clear 清除。
void fake_cam_material_set(float u, float v, float w, float h, int score);
// 任意世界停位：观测构型下为 (u,v)，之后像素随真实转臂/伸缩变化。
void fake_cam_material_dynamic_set(float u, float v, float w, float h, int score);
// 独立 plant 增益：在 dynamic_set 之后调用；不得由被测控制律反算。
void fake_cam_material_dynamic_gains_set(float kpsi_px_per_deg, float kd_px_per_mm);
void fake_cam_clear(void);
void fake_cam_set_enabled(bool on);       // false = 无帧（相机断流注入）
bool fake_cam_enabled(void);
uint32_t fake_cam_frame_count(void);      // 已生成帧数（= arm_cam_stats().vision）
uint8_t  fake_cam_capture_mode(void);
void     fake_cam_set_trace(bool on);     // 逐帧打印成像输入/输出（定位卡住时用）

// ── 定时钩子：在指定虚拟毫秒、于任意一次 ZDT 读命令中回调一次 ──
// 用来模拟"另一个任务"（USB RX 任务收 0x02）在阻塞动作期间置中断标志；
// 阻塞动作（校准/软接触回零）内部只调 delay()，不会走 vTaskDelay，
// 所以必须借器件访问点注入，才能测"0x02 能打断最长阻塞动作"。
typedef void (*fake_timed_hook_t)(void);
void fake_set_timed_hook(fake_timed_hook_t hook, uint32_t at_ms);
void fake_clear_timed_hook(void);

// ── 假 mast（0x24 雷达收放命令路径）──
// StepMotor_* 的假实现不在此声明：它属于真实 C++ 头 chassis/StepMotor.h（无 extern "C"），
// 在 arm_fakes.cpp 里直接 include 真头定义，避免 C/C++ 链接名不一致。
// ── 测试眼：某轴是否"顶在机械限位上"（软接触回零的物理量）──
bool fake_axis_at_limit(uint8_t addr);

// ── 下发命令流水（断言"逐步下发顺序"用；只记录真实下发的物理命令）──
// kind: 0 = ZDT 速度命令（value = 带符号 counts/s，从 0→非零或方向/幅值变化的起始帧）
//       1 = ZDT 位置命令（0xFD；value = 目标编码器计数，aux = 位置模式枚举）
//       2 = 舵机角度命令（id = servo_id_t，value = 命令角）
typedef struct {
    uint8_t  kind;
    uint8_t  id;      // ZDT 地址或 servo_id_t
    uint8_t  aux;     // kind=1：zdt_position_mode_t
    float    value;
    uint32_t ms;      // 虚拟时钟毫秒
} fake_cmd_record_t;
#define FAKE_CMD_LOG_MAX 512
void fake_cmd_log_reset(void);
int  fake_cmd_log_count(void);
const fake_cmd_record_t *fake_cmd_log(void);

#ifdef __cplusplus
}
#endif