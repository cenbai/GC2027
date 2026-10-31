#ifndef MANIP_ARM_CTRL_DEVICE_INTERNAL_H
#define MANIP_ARM_CTRL_DEVICE_INTERNAL_H

// ── device 内部共享面（只有 ctrl/ 目录内的实现文件可 include）────────────
// 职责：device 对外只有 device.h 一个契约；本文件放四类实现文件之间共享的
//       状态、换算与锁，不给上层任何能力。
// 单位：本文件族内部同时存在"编码器计数 counts"与物理量（mm/s、rpm）：
//       counts 一律是 0x36 位置回读单位（65536 counts/圈），与 0xFD 命令脉冲
//       （3200 脉冲/圈，差 ZDT_COUNTS_PER_CMD_PULSE=20.48 倍）严格区分；
//       两者互转只允许经过本文件的换算函数。
// 依赖：zdt_motor（CAN 协议）、FreeRTOS（portMUX 临界区）、config/manip.h。
// 禁止：在头文件里定义可变状态；把 counts/脉冲/脉宽泄漏到 ctrl/ 之外。

#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include <atomic>

#include <freertos/FreeRTOS.h>

#include "zdt_motor.h"
#include "config/manip.h"           // 参数唯一来源（换算函数的 counts/mm 常量）
#include "manip/arm/ctrl/device.h"

// 单轴线速度上限（唯一取用点；两轴能力不同，宏在 config/manip.h）：
// 速度模式的 rpm 上限、位置模式的 rpm 上限、视觉闭环的速度钳位都必须经这里，
// 否则"A/B 比的是限速还是逼近方式"就说不清。
static inline float device_axis_vmax_mm_s(arm_axis_t axis) {
    return (axis == ARM_AXIS_LIFT) ? ARM_LIFT_VMAX_MM_S : ARM_EXTEND_VMAX_MM_S;
}

// ── 并发模型（改动本文件族前必读）────────────────────────────────────
// 三个执行上下文会碰到本层状态：
//   ① 命令任务（Arduino loop）：发起/停止动作、校准、维护态；
//   ② 控制拍任务（ctrl.cpp 的 "arm_ctrl"）：器件巡检 + 20ms 闭环推进；
//   ③ CAN RX 任务：把应答写进状态缓存（位置/遥测/在线标志）。
// 约定：
//   · 运动帧（速度/位置/停止/零速）只由控制拍下发，命令任务只写"意图"状态
//     —— 单一发送者，避免停止帧与速度帧的乱序（乱序会让最后一次非零速度成为
//        实际保持速度，直到心跳超时才停）。
//   · 运动意图状态（s_srv[]、s_ax[].target/fail）由命令任务与控制拍共同写，
//     所有读写都在 s_axis_mux 的短临界区内完成；临界区内不做 CAN 发送、不打印。
//   · 位置/遥测缓存（s_ax[].pos/telem_*、s_feedback_ms[]）由 CAN RX 任务写，
//     其他上下文只读。32 位对齐的 load/store 在 Xtensa 上是原子的，允许晚一帧。
//   · 同核调度前提：命令任务与控制拍都钉在 core 1，控制拍优先级更高（见
//     ARM_CTRL_TASK_*）⇒ 控制拍做出"下发帧"决定到真正下发之间不会被命令任务插入；
//     因此停止/零速/位置帧与速度帧不会在总线上乱序。
//   · 控制拍的"每动作"摘要不直接打印（会与命令任务的协议帧争 USB 出口）：
//     只写进 s_report[]，由命令任务在下次调用 device 公开入口时 flush；
//     只有"轴离线"这类罕见状态跃迁直接打印（一行、不重复）。

extern portMUX_TYPE s_axis_mux;
#define DEVICE_LOCK() portENTER_CRITICAL(&s_axis_mux)
#define DEVICE_UNLOCK() portEXIT_CRITICAL(&s_axis_mux)

// ── 单轴状态 ────────────────────────────────────────────────────────
typedef struct {
    zdt_addr_t  addr;                  // ZDT CAN 地址
    const char *name;                  // 日志用轴名
    int32_t  min_counts, max_counts;   // 软限位（编码器计数，相对校准零点）
    volatile int32_t pos;              // 最近回读位置（CAN RX 任务写）
    int32_t  target;                   // 最近一次命令目标（编码器计数）
    volatile bool present;             // 在线（响应级判据）
    volatile uint32_t last_resp_ms;    // 最近一次应答时刻（离线判据）
    // 上一条单轴动作的结果：true = 异常收尾（TX 入队失败 / 电机状态位 0x08|0x80 /
    // 位置回读超时 / 位置模式停住但没到目标）。这是**动作结果**，不是跨命令锁存：
    // 新动作开始时清零，任何运动入口都不因它拒绝新命令。
    volatile bool fail;
    // 遥测缓存（软接触回零判据用；由事件路由更新）
    volatile uint16_t telem_rpm;
    volatile uint16_t telem_ma;
    volatile bool     telem_valid;
    volatile uint32_t telem_ms;
} arm_axis_state_t;

extern arm_axis_state_t s_ax[ARM_AXIS_COUNT];

// 本次上电校准是否可信（device_calibrate 成功后置位；维护态会清除）
extern bool s_calibrated;
// 维护态失能标志（0x37）：置位期间拒绝运动/校准命令
extern bool s_released;
// 软接触回零的外部中止请求标志（校准循环消费）
extern volatile bool s_soft_home_abort;
// 校准进行中：控制拍据此跳过巡检/闭环（校准自己同步驱动两轴，避免并发帧）
extern volatile bool s_calibrating;

// ── 速度闭环共享状态 ────────────────────────────────────────────────
typedef struct {
    bool     active;        // 本条动作进行中（true 期间控制拍每拍推进）
    bool     vel_mode;      // 连续速度模式：没有目标位置，速度由调用方给
    bool     pos_mode;      // 位置模式：目标脉冲已交给电机内部规划器
    bool     stop_tx;       // 待下发停止帧（命令任务置位，控制拍下发后清零）
    bool     zero_tx;       // 待下发零速帧（收尾/退出连续速度）
    bool     pos_tx;        // 待下发位置命令帧（位置模式启动）
    int32_t  target;        // 目标位置（编码器计数）
    int32_t  cmd_pulses;    // 位置模式待下发命令脉冲（0xFD 口径）
    uint16_t rpm_max;       // 本条运动限速（rpm，已含安全上限）
    int32_t  cmd_rpm;       // 已下发的带符号转速（0 = 已发零速/未发）
    float    cmd_mm_s;      // 连续速度模式的期望线速度（mm/s，带符号）
    uint32_t last_tx_ms;    // 最近一次成功下发运动帧的时刻（ARM_SERVO_RESEND_MS 周期重发用）
    uint32_t start_ms;      // 动作起始时刻（诊断用时）
    uint32_t progress_ms;   // 最近一次"位置有进展"的时刻（无进展判据用）
    int32_t  progress_pos;  // 最近一次"位置有进展"的位置（无进展判据用）
    uint8_t  hold_ticks;    // 进死区后已数到的零速保持拍数
    uint8_t  hold_need;     // 本条运动要数满的拍数（由调用方 settle 档位决定）
    int32_t  hold_pos;      // 保持段的位置基准
    int32_t  pos_start;     // 诊断：起点
    int32_t  pos_lo, pos_hi;// 诊断：区间
    uint32_t tick_n;        // 本动作已推进的闭环拍数（诊断：拍均耗时）
} arm_servo_t;

extern arm_servo_t s_srv[ARM_AXIS_COUNT];
extern std::atomic<uint32_t> s_feedback_ms[ARM_AXIS_COUNT];
extern std::atomic<bool> s_motor_fault[ARM_AXIS_COUNT];

// ── 控制拍产生的诊断摘要（控制拍写、命令任务 flush 后打印）────────────
typedef struct {
    volatile bool pending;
    bool     abnormal;         // true = 异常收尾
    const char *why;           // 异常原因文本（静态字符串）
    int32_t  pos, err, target, pos_start, pos_lo, pos_hi;
    uint32_t elapsed_ms, tick_n, feedback_age_ms;
    bool     telem_valid;
    uint16_t telem_rpm;
    uint32_t telem_age_ms;
} device_axis_report_t;
extern device_axis_report_t s_report[ARM_AXIS_COUNT];

// 命令任务调用（在任意 device 公开入口开头）：把控制拍攒下的摘要打成日志行。
void device_flush_reports(void);

// ── 校准结果码（与 arm_calib_result_t 的 lift_reason/ext_reason 同一口径）──
typedef enum {
    ARM_CAL_REASON_OK = 0,
    ARM_CAL_REASON_TIMEOUT = 1,     // 未在超时内命中
    ARM_CAL_REASON_OFFLINE = 2,     // 轴离线
    ARM_CAL_REASON_BAD_PARAM = 3,   // 参数非法
    ARM_CAL_REASON_TX_FAIL = 4,     // 命令 TX 失败
    ARM_CAL_REASON_BUSY = 5,        // 轴在动
    ARM_CAL_REASON_ABORTED = 6,     // 被外部中止
    ARM_CAL_REASON_OVERTRAVEL = 7,  // 越行程硬上限
} arm_cal_reason_t;

// ── 回报年龄（millis 回绕安全）──────────────────────────────────────
static inline uint32_t device_feedback_age_ms(uint32_t now, uint32_t received_ms) {
    const int32_t delta = (int32_t)(now - received_ms);
    return delta > 0 ? (uint32_t)delta : 0;
}

// ── 单位换算（全 device 文件族的唯一换算点）──────────────────────────
static inline float device_counts_per_mm(arm_axis_t axis) {
    return (axis == ARM_AXIS_LIFT) ? ARM_LIFT_COUNTS_PER_MM : ARM_EXTEND_COUNTS_PER_MM;
}
static inline int32_t device_mm_to_counts(arm_axis_t axis, float mm) {
    return (int32_t)lroundf(mm * device_counts_per_mm(axis));
}
static inline float device_counts_to_mm(arm_axis_t axis, int32_t counts) {
    return (float)counts / device_counts_per_mm(axis);
}
// counts/s 与 rpm：1 rpm = 65536 counts / 60 s = 1092.2667 counts/s（编码器计数口径）。
static inline float device_counts_per_s_per_rpm(void) {
    return (float)ZDT_EMM_COUNTS_PER_REV / 60.0f;
}
// 线速度（mm/s）→ 带符号转速（rpm），保留旧口径：整数化（截断），0 就近取 ±1 rpm，
// 否则低于 1rpm 的请求会被电机当"不动"。
static inline int32_t device_rpm_of_counts_per_s(int32_t counts_per_s) {
    int32_t rpm = (int32_t)((float)counts_per_s / device_counts_per_s_per_rpm());
    if (rpm == 0) rpm = (counts_per_s >= 0) ? 1 : -1;
    return rpm;
}
static inline int32_t device_rpm_of_mm_s(arm_axis_t axis, float mm_s) {
    return device_rpm_of_counts_per_s((int32_t)(mm_s * device_counts_per_mm(axis)));
}
// 编码器计数差 → 0xFD 命令脉冲（位置模式；20.48 倍换算的唯一落点）。
static inline int32_t device_counts_to_cmd_pulses(int32_t delta_counts) {
    return (int32_t)lroundf((float)delta_counts / ZDT_COUNTS_PER_CMD_PULSE);
}

// ── 轴级内部接口 ────────────────────────────────────────────────────
void device_servo_note_pos(arm_axis_state_t *st);   // 位置回读 → 闭环反馈新鲜度
// 单轴位置闭环启动（mm 层的唯一落点；precheck 在内部）。
// hold_ticks_need：到位零速保持拍数（档位语义见 arm_settle.h）；0/越界回落到满拍。
// 位置模式（0xFD）是 LIFT 的生产路径（chain 的 LIFT 步），与速度模式共用同一份
// precheck；差别只在"如何逼近目标"：本层每拍重算速度 vs 电机内部梯形规划器。
bool device_servo_begin(arm_axis_t axis, int32_t target_counts, uint16_t rpm,
                        uint8_t hold_ticks_need);
bool device_servo_begin_pos(arm_axis_t axis, int32_t target_counts, uint16_t rpm,
                            uint8_t hold_ticks_need);
// 连续速度模式：只写期望速度（命令任务），实际下发在控制拍（单一发送者）。
bool device_servo_velocity(arm_axis_t axis, float mm_s);
void device_servo_release_velocity(arm_axis_t axis);
// 收尾（控制拍或命令任务调用；调用者不得持有 s_axis_mux）：
// abnormal=true 记"上一条动作异常收尾"，只影响结果位，不锁存、不影响后续命令。
void device_servo_finish(int i, bool abnormal, const char *why);
void device_servo_tick(void);                       // 控制拍：待发帧 + 20ms 闭环推进
bool device_stop_axis_internal(arm_axis_t axis);    // 单轴停止（置待发停止帧）

// 软接触回零（device_home.cpp 内部用；同步阻塞，校准期间独占两轴）
bool device_soft_home(arm_axis_t axis, uint16_t rpm, uint16_t poll_ms,
                      int32_t stall_eps_counts, uint8_t stall_win, uint16_t hit_ma,
                      int32_t max_travel_counts, uint32_t timeout_ms, uint8_t direction,
                      uint8_t *hit_out, uint8_t *reason_out, uint32_t *elapsed_out);

#endif
