#ifndef MANIP_ARM_INTERNAL_H
#define MANIP_ARM_INTERNAL_H

// ── 臂模块**内部**共享面（不对模块外可见）──────────────────────────
// 目的：把原本挤在单文件里的轴级状态按职责拆到多个 .cpp。
// 只有 arm.cpp / arm_home.cpp 这类同模块实现文件可以 include 本头。
// ⛔ 模块外（main/manip/exec）只能用 arm.h 的对外 API，不得 include 本头。

#include <stdint.h>
#include <atomic>

#include "arm.h"
#include "zdt_motor.h"

// 单轴状态（原 arm.cpp 文件级私有 struct，因跨文件使用而上提）
typedef struct {
    zdt_addr_t  addr;
    const char *name;
    int32_t  min_pulses, max_pulses;
    int32_t  pos;          // 最近回读位置（脉冲；未知时按 0 计）
    int32_t  target;       // 最近一次命令目标
    bool     moving;
    bool     fail;         // 故障锁存
    bool     present;      // 在线（>ARM_OFFLINE_MS 无应答置 false，任何应答恢复）
    uint32_t last_resp_ms; // 最近一次该地址应答时刻（离线判据）
    uint32_t cmd_ms;       // 命令下发时刻（超时判据）
    // 遥测缓存（软接触回零判据用；由 arm_handle_zdt_event 更新，读侧同步取）
    volatile uint16_t telem_rpm;   // 实时转速绝对值（RPM）
    volatile uint16_t telem_ma;    // 相电流（mA）
    volatile bool     telem_valid; // 是否已收到过至少一次遥测
    volatile uint32_t telem_ms;    // 遥测时刻
} arm_axis_state_t;

extern arm_axis_state_t s_ax[ARM_AXIS_COUNT];

// arm_calibrate() 成功后置位（本次上电可信）；软接触回零会写它
extern bool s_calibrated;
// 维护态失能标志（0x37）：置位期间拒绝一切运动/校准命令
extern bool s_released;
// 软接触回零的"外部中止请求"标志：置位后校准循环消费。
// （外部"校准中止"入口 0x2D 已随标定通道一并剔除：完整校准是单一动作，
//   运行中的兜底是行程硬上限 + 超时；本标志保留给将来的非阻塞实现。）
extern volatile bool s_soft_home_abort;

arm_axis_state_t *axis_of(zdt_addr_t addr);

// ── 轴级速度闭环的共享状态（原 arm.cpp 文件级私有，因 arm_axis.cpp 使用而上提）──
// 定义在 arm_axis.cpp；arm.cpp（事件路由/tick）与 arm_home.cpp 只读或调用。
typedef struct {
    bool     active;
    int32_t  target;        // 目标位置（编码器计数）
    uint16_t rpm_max;       // 本条运动的限速（rpm，已含安全上限）
    uint32_t start_ms;
    uint32_t progress_ms;   // 最近一次"位置有进展"
    uint32_t pos_ms;        // 启动初值；反馈时钟使用原子s_feedback_ms
    int32_t  pos_ref;       // 进展判定基准
    int32_t  cmd_rpm;       // 最近下发的带符号转速
    bool     vel_mode;      // 连续速度模式（视觉闭环专用）：没有目标位置
    uint32_t cmd_vel_ms;    // 最近一次速度指令时刻（新鲜度看门狗）
    float    cmd_mm_s;      // 最近一次速度指令（mm/s，带符号）
    // 轨迹摘要（闭环结束打印，不用事后猜）
    int32_t  pos_start;
    int32_t  pos_lo;
    int32_t  pos_hi;
} arm_servo_t;

extern arm_servo_t s_srv[ARM_AXIS_COUNT];
extern std::atomic<uint32_t> s_feedback_ms[ARM_AXIS_COUNT];
extern std::atomic<uint32_t> s_stop_ack[ARM_AXIS_COUNT];
extern std::atomic<bool> s_motor_fault[ARM_AXIS_COUNT];

struct ArmStopPending {
    bool pending, enqueued;
    uint32_t ack_before, last_tx_ms, last_log_ms;
};
extern ArmStopPending s_stop[ARM_AXIS_COUNT];

// 位置回读事件 → 闭环新鲜度（arm_handle_zdt_event 调用）
void servo_note_pos(arm_axis_state_t *st);
// 中止一条速度闭环（arm_stop_axis 等调用）
void servo_abort(int i);
// 速度闭环入口（arm.cpp 的 arm_move/arm_jog/arm_servo_tick 调用）
bool servo_begin(arm_axis_t axis, int32_t target, uint16_t rpm);
bool servo_send(arm_axis_state_t *st, int32_t signed_rpm);
bool request_stop(int i);
// 50Hz 速度闭环推进（arm_tick 调用）
void arm_servo_tick(void);

#endif
