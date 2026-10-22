#ifndef MANIP_ARM_CTRL_DEVICE_INTERNAL_H
#define MANIP_ARM_CTRL_DEVICE_INTERNAL_H

// ── device 内部共享面（只有 ctrl/ 下的实现文件可 include）──────────────
// device 对外只有一个 device.h；本头把它拆成三个实现文件后仍保持单一公共契约：
//   device.cpp       器件 API、轴状态、初始化/巡检、事件路由、转臂/夹爪/物料盘、单位换算
//   device_axis.cpp  两轴速度闭环 + 停止补发 + 软限位/失联/驱动器故障保护
//   device_home.cpp  软接触回零 + 完整校准
// 分文件只是可读性（与旧 arm_axis/arm_home 同源），不是新增抽象层。

#include <stdint.h>
#include <atomic>

#include "zdt_motor.h"
#include "manip/arm/ctrl/device.h"

// ── 单轴状态 ────────────────────────────────────────────────────
// 注意 counts 只在本文件族内出现：它是编码器计数（65536/圈，0x36 回读单位），
// 与 0xFD 位置命令的"命令脉冲"（3200/圈）差 20.48 倍，混用会把行程放大一个量级。
typedef struct {
    zdt_addr_t  addr;
    const char *name;
    int32_t  min_counts, max_counts;   // 软限位（编码器计数，相对校准零点）
    int32_t  pos;          // 最近回读位置（未知时按 0 计）
    int32_t  target;       // 最近一次命令目标
    bool     moving;
    bool     fail;         // 故障锁存
    bool     present;      // 在线（>ARM_OFFLINE_MS 无应答置 false，任何应答恢复）
    uint32_t last_resp_ms; // 最近一次该地址应答时刻（离线判据）
    uint32_t cmd_ms;       // 命令下发时刻
    // 遥测缓存（软接触回零判据用；由事件路由更新，读侧同步取）
    volatile uint16_t telem_rpm;
    volatile uint16_t telem_ma;
    volatile bool     telem_valid;
    volatile uint32_t telem_ms;
} arm_axis_state_t;

extern arm_axis_state_t s_ax[ARM_AXIS_COUNT];

// device_calibrate() 成功后置位（本次上电可信）
extern bool s_calibrated;
// 维护态失能标志（0x37）：置位期间拒绝一切运动/校准命令
extern bool s_released;
// 软接触回零的"外部中止请求"标志：置位后校准循环消费
extern volatile bool s_soft_home_abort;

arm_axis_state_t *device_axis_of(zdt_addr_t addr);

// ── 速度闭环共享状态 ────────────────────────────────────────────
typedef struct {
    bool     active;
    int32_t  target;        // 目标位置（编码器计数）
    uint16_t rpm_max;       // 本条运动的限速（rpm，已含安全上限）
    uint32_t start_ms;
    uint32_t pos_ms;
    int32_t  cmd_rpm;       // 最近下发的带符号转速
    // 最近一次运动帧**实际下发**时刻：目标位置模式下 rpm 未变时也要按
    // ARM_SERVO_RESEND_MS 重发（速度模式漏一帧/被驱动器停到 0 后固件不会再发，
    // 而本层没有"无进展"判据兜底 ⇒ 必须靠重发把速度写回去）。
    uint32_t cmd_tx_ms;
    bool     vel_mode;      // 连续速度模式（视觉闭环专用）：没有目标位置
    uint32_t cmd_vel_ms;    // 最近一次速度指令时刻（新鲜度看门狗）
    float    cmd_mm_s;      // 最近一次速度指令（mm/s，带符号）
    int32_t  pos_start;
    int32_t  pos_lo;
    int32_t  pos_hi;
    // 进死区后的零速保持（见 device_axis.cpp）：摘闭环前必须确认真的停稳，
    // 否则电机的减速斜坡会让它继续滑行（实测冲过 1752 counts）。
    uint8_t  hold_ticks;
    int32_t  hold_pos;
} arm_servo_t;

extern arm_servo_t s_srv[ARM_AXIS_COUNT];
extern std::atomic<uint32_t> s_feedback_ms[ARM_AXIS_COUNT];
extern std::atomic<uint32_t> s_stop_ack[ARM_AXIS_COUNT];
extern std::atomic<bool> s_motor_fault[ARM_AXIS_COUNT];

struct ArmStopPending {
    bool pending, enqueued;
    uint32_t ack_before, last_tx_ms, last_log_ms;
    // 除"停止 ACK"之外的第二个解除判据：**位置回读不再变化**。
    // 为什么必须有它：FE 停止帧的 ACK 会丢（实测 CAN 上 ERR_PASSIVE、no_ack=0），
    // 而 pending 会让该轴永久拒绝一切新运动 ⇒ 整条流程卡死。位置回读是独立证据：
    // 连续多拍位置读数不变 ⇒ 轴确实没在动，停止事实上已经生效。
    // 这不是"超时/次数门"：判据是"位置真的不动了"，不是"等了多久"。
    int32_t  still_pos;
    uint32_t still_since_ms;
    bool     still_tracking;
};
extern ArmStopPending s_stop[ARM_AXIS_COUNT];

// ── 回报年龄（millis 回绕安全）──────────────────────────────────
// RX 可能在控制拍采样之后更新；晚 1ms 不是"数十亿 ms 失联"。
static inline uint32_t device_feedback_age_ms(uint32_t now, uint32_t received_ms) {
    const int32_t delta = (int32_t)(now - received_ms);
    return delta > 0 ? (uint32_t)delta : 0;
}

// ── 轴级内部接口（device.cpp 与 device_axis/home 之间）────────────
void device_servo_note_pos(arm_axis_state_t *st);   // 位置回读 → 闭环新鲜度
void device_servo_abort(int i);                     // 中止一条速度闭环
bool device_servo_begin(arm_axis_t axis, int32_t target_counts, uint16_t rpm);
bool device_servo_send(arm_axis_state_t *st, int32_t signed_rpm);
bool device_request_stop(int i);
void device_servo_tick(void);                       // 20ms 速度闭环推进
bool device_home_axis(arm_axis_t axis);             // 置零（不产生运动）
bool device_stop_axis_internal(arm_axis_t axis);    // 单轴停止（返回停止帧入队结果）

// 软接触回零（device_home.cpp 内部用；同步阻塞）
bool device_soft_home(arm_axis_t axis, uint16_t rpm, uint16_t poll_ms,
                      int32_t stall_eps_counts, uint8_t stall_win, uint16_t hit_ma,
                      int32_t max_travel_counts, uint32_t timeout_ms, uint8_t direction,
                      uint8_t *hit_out, uint8_t *reason_out, uint32_t *elapsed_out);

#endif
