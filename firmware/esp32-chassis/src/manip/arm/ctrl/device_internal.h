#ifndef MANIP_ARM_CTRL_DEVICE_INTERNAL_H
#define MANIP_ARM_CTRL_DEVICE_INTERNAL_H

// ── device 内部共享面（只有 ctrl/ 下的实现文件可 include）──────────────
// device 对外只有一个 device.h；本头把它拆成四个实现文件后仍保持单一公共契约：
//   device.cpp          器件 API、轴状态、初始化/巡检、事件路由、转臂/夹爪/物料盘、单位换算
//   device_axis.cpp     两轴速度闭环 + 停止补发 + 软限位/失联/无进展保护
//   device_home.cpp     软接触回零 + 完整校准
//   device_recovery.cpp 故障锁存的分类/清除/恢复网（锁存的"为什么"都在那里）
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
    bool     fail;         // 故障锁存（分类与解除语义见 device_recovery.cpp）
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
    uint32_t progress_ms;   // 最近一次"位置有进展"
    uint32_t pos_ms;
    int32_t  pos_ref;       // 进展判定基准
    int32_t  cmd_rpm;       // 最近下发的带符号转速
    bool     vel_mode;      // 连续速度模式（视觉闭环专用）：没有目标位置
    uint32_t cmd_vel_ms;    // 最近一次速度指令时刻（新鲜度看门狗）
    float    cmd_mm_s;      // 最近一次速度指令（mm/s，带符号）
    int32_t  pos_start;
    int32_t  pos_lo;
    int32_t  pos_hi;
    // 进死区后的零速保持（见 device_axis.cpp）：摘闭环前必须确认真的停稳，
    // 否则电机的减速斜坡会让它继续滑行（实测冲过 1752 counts）。
    uint8_t  hold_ticks;     // 已数到的拍数
    uint8_t  hold_need;      // 本条运动要数满的拍数：由调用方的语义档位决定
                             //   （device_lower_to_mm 的 settle 参数 / arm_settle.h）
    int32_t  hold_pos;
    // ── 位置模式（0xFD）分支：只用于阶段 0 的 A/B 测量（见 device_axis.cpp）──
    // true 时 device_servo_tick **不**做梯形限速与零速保持：目标脉冲已交给电机
    // 自己的梯形规划器执行，本层只保留诊断性位置回读与全部安全兜底。
    // 为什么需要这个分支而不是新开一条并行路径：安全判据（失联/无进展/软限位/
    // 恢复网/停止补发）必须与被测路径**逐条相同**，否则 A/B 对比的是两套判据。
    bool     pos_mode;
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
// hold_ticks_need：到位零速保持拍数（本条运动的停稳证据长度，见 arm_settle.h）。
// 内部接口**不给默认值**：档位语义只从 device_lower_to_mm / device_retract_to_mm
// 的 settle 参数进来，一处换算（device.cpp 的 device_hold_ticks_for），
// 免得内部再长出第二个"默认拍数"口径。
bool device_servo_begin(arm_axis_t axis, int32_t target_counts, uint16_t rpm,
                        uint8_t hold_ticks_need);
// 位置模式（0xFD）下发：**只用于阶段 0 的 A/B 测量**，不是生产路径。
// 与 device_servo_begin 完全共用同一套预检（校准/离线/停止未确认/在动/软限位/
// ψ-guard/故障锁存/恢复网），区别只在"如何逼近目标"：本函数把目标折算成命令脉冲
// 交给电机内部梯形规划器，之后 device_servo_tick 不再重算速度。
// ⚠ 单位：入参是**编码器计数**（0x36 口径），内部换算成 0xFD 命令脉冲（3200/圈），
//   两者差 ZDT_COUNTS_PER_CMD_PULSE=20.48 倍。换算只在本文件族内做一次。
bool device_servo_begin_pos(arm_axis_t axis, int32_t target_counts, uint16_t rpm,
                            uint8_t hold_ticks_need);
bool device_servo_send(arm_axis_state_t *st, int32_t signed_rpm);
bool device_request_stop(int i);
void device_servo_tick(void);                       // 20ms 速度闭环推进
bool device_home_axis(arm_axis_t axis);             // 置零（不产生运动）
bool device_stop_axis_internal(arm_axis_t axis);    // 单轴停止（返回停止帧入队结果）

// ── 故障锁存（device_recovery.cpp）──────────────────────────────
// fail 的置位点是 device_axis.cpp 的 servo_finish / 零速失败；置位必须带类别，
// 因为"瞬态通信失败"与"真机械故障"不能用同一条不可恢复的锁存（理由见 .cpp 头注释）。
typedef enum {
    ARM_FAULT_NONE = 0,
    ARM_FAULT_SOFT_TX,      // 命令帧 TX 未入队（CAN BUS_OFF / TX fail）：瞬态
    ARM_FAULT_SOFT_FB,      // 位置回读失联（ARM_SERVO_FB_TIMEOUT_MS）：瞬态
    ARM_FAULT_HARD_MOTOR,   // 电机状态位 0x08 堵转保护 / 0x80 过流过温
    ARM_FAULT_HARD_STALL,   // 给了非零速度但位置长时间无进展（顶住/跳齿）
    ARM_FAULT_HARD_LIMIT,   // 位置越过软限位 + 允许越界带
} arm_fault_kind_t;

void device_fault_latch(int i, arm_fault_kind_t kind, const char *why);
bool device_fault_hard(uint8_t axis);          // 硬类（或来源未知）⇒ 只能人工清
void device_fault_reset(int i);                // 校准/置零后作废锁存（唯一的另一条清零路径）
bool device_recovery_window_ok(arm_axis_t axis, int32_t target_counts);
bool device_soft_fault_ok_mm(arm_axis_t axis, float target_mm, arm_safe_error_t *e);
bool device_soft_fault_ok_rotate(arm_safe_error_t *e);
void device_fault_clear_soft(int i, const char *why);
void device_recovery_done(int i);
uint16_t device_recovery_rpm_cap(int i);       // 0 = 不限速（不在恢复网内）
uint16_t device_recovery_limit_rpm(int i);     // 恢复网那一档限速的 rpm（恒有值，供越包络限速复用）

// 软接触回零（device_home.cpp 内部用；同步阻塞）
bool device_soft_home(arm_axis_t axis, uint16_t rpm, uint16_t poll_ms,
                      int32_t stall_eps_counts, uint8_t stall_win, uint16_t hit_ma,
                      int32_t max_travel_counts, uint32_t timeout_ms, uint8_t direction,
                      uint8_t *hit_out, uint8_t *reason_out, uint32_t *elapsed_out);

#endif
