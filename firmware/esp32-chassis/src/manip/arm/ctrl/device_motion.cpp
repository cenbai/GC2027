// ── device_motion：轴运动启动（预检 + 速度/位置模式 + 连续速度）─────────────
// 职责：把"目标位置（编码器计数）/ 线速度（mm/s）"变成控制拍可执行的意图状态：
//       预检 → 写 s_srv[]；真正的帧下发在 device_axis.cpp 的控制拍（单一发送者）。
// 单位：入参是编码器计数（mm 换算在 device.cpp）；连续速度入参是 mm/s。
// 依赖：safe_geometry（连续速度模式的几何包络限速）、servo（转臂角读数）。
// 禁止：本文件不做视觉换算；不统计/不重试/不设"命令停更"判据——退出连续速度
//       必须由调用方显式调 release。

#include "manip/arm/ctrl/device_internal.h"
#include "manip/arm/ctrl/safe_geometry.h"

#include <Arduino.h>
#include "link/usb_tx.h"
#include <math.h>

#include "chassis_config.h"
#include "devices/servo/servo.h"

// ── 下发预检（速度模式与位置模式共用同一份）────────────────────────
// 为什么共用：位置模式是 LIFT 的生产路径（chain 的 LIFT 步），它和速度模式必须
// 被同一批判据接受/拒绝，否则"位置模式能到、速度模式被拒"这类差异会把 A/B 与
// 生产行为分成两套。返回 SERVO_REJECT_NONE = 通过。
typedef enum {
    SERVO_REJECT_NONE = 0,
    SERVO_REJECT_UNCALIBRATED,   // 未校准或维护态失能
    SERVO_REJECT_OFFLINE,        // 轴离线
    SERVO_REJECT_BUSY,           // 该轴动作进行中
    SERVO_REJECT_RANGE,          // 目标越软限位
    SERVO_REJECT_PSI_GUARD,      // 转臂未就位时的深下降
} servo_reject_t;

// 本条运动限速 = min(调用方 rpm, 安全上限)。安全上限按各轴 counts/mm 折算，
// 保证两轴的实际线速度一致（两轴导程差 3 倍）。
static uint16_t servo_rpm_cap(arm_axis_t axis, uint16_t rpm) {
    const int32_t vmax_counts_s = (int32_t)(device_axis_vmax_mm_s(axis) * device_counts_per_mm(axis));
    uint16_t cap = (uint16_t)device_rpm_of_counts_per_s(vmax_counts_s);
    if (cap == 0) cap = 1;
    return (rpm != 0 && rpm < cap) ? rpm : cap;
}

// 零速保持拍数钳位：只允许缩短、不允许超过满拍；0/越界回落到满拍
// （宁可贵几十 ms，也不能把"要不要停稳证据"判轻）。档位口径在 arm_settle.h。
static uint8_t servo_hold_need(uint8_t hold_ticks_need) {
    if (hold_ticks_need == 0 || hold_ticks_need > ARM_SERVO_HOLD_TICKS) {
        return ARM_SERVO_HOLD_TICKS;
    }
    return hold_ticks_need;
}

// 预检 + 意图写入：**调用者持有 DEVICE_LOCK**。通过时填 in_deadzone / pos_now。
static servo_reject_t servo_precheck_locked(arm_axis_t axis, int32_t target,
                                            bool *in_deadzone, int32_t *pos_now) {
    arm_axis_state_t *st = &s_ax[axis];
    arm_servo_t *sv = &s_srv[axis];
    // 校准闸门：校准之前 st->pos 只是编码器原始读数（置零还没执行），而软限位是
    // **相对校准零点**定义的常量。拿无意义的读数去比这组限位 ⇒ 限位判据完全失效
    // ⇒ 臂可能被开过真实机械极限，顶死堵转 = 大电流。
    if (!s_calibrated || s_released) return SERVO_REJECT_UNCALIBRATED;
    if (!st->present) return SERVO_REJECT_OFFLINE;
    if (sv->active) return SERVO_REJECT_BUSY;
    // 越限【拒绝】不钳位：钳位会让轴真的走到边界，而上层还会以为执行了另一个位置。
    // 台架实测（device_set_soft_limit_bypass）整段旁路。
    if (!device_soft_limit_bypassed() &&
        (target < st->min_counts || target > st->max_counts)) {
        return SERVO_REJECT_RANGE;
    }
    // ψ-guard：转臂角不足时的大行程下降。夹爪在底盘正上方，必须先转臂再下降。
    // 放在这里而不是调用方：这是机械几何约束，任何入口都绕不过去。
    if (!device_soft_limit_bypassed() &&
        axis == ARM_AXIS_LIFT && target > ARM_LIFT_PSI_GUARD_COUNTS) {
        const float psi = servo_get_deg(SERVO_ARM_ROTATE);
        if (!isfinite(psi) || psi < ARM_LIFT_PSI_GUARD_DEG) return SERVO_REJECT_PSI_GUARD;
    }
    *pos_now = st->pos;
    *in_deadzone = (labs(target - st->pos) <= ARM_SERVO_DEAD_COUNTS);
    return SERVO_REJECT_NONE;
}

// 拒绝原因打印（命令任务上下文；不打在临界区里）。
static void servo_reject_log(arm_axis_t axis, servo_reject_t rej, int32_t target) {
    arm_axis_state_t *st = &s_ax[axis];
    switch (rej) {
    case SERVO_REJECT_UNCALIBRATED:
        LOG.printf("[A!] %s 运动拒绝：未校准或维护态失能\n", st->name);
        break;
    case SERVO_REJECT_OFFLINE:
        LOG.printf("[A!] %s 离线，运动命令拒绝\n", st->name);
        break;
    case SERVO_REJECT_BUSY:
        LOG.printf("[A!] %s 动作进行中，新命令拒绝\n", st->name);
        break;
    case SERVO_REJECT_RANGE:
        LOG.printf("[A!] %s 目标 %ld counts 越软限位[%ld,%ld]，拒绝\n",
                   st->name, (long)target, (long)st->min_counts, (long)st->max_counts);
        break;
    case SERVO_REJECT_PSI_GUARD:
        LOG.printf("[A!] %s 下降拒绝：转臂角 <%.0f°（夹爪在底盘上方，先转臂再下降；目标 %ld counts）\n",
                   st->name, (double)ARM_LIFT_PSI_GUARD_DEG, (long)target);
        break;
    default:
        break;
    }
}

// 启动一条速度模式运动（mm 层的唯一落点）。软限位/离线/在动/ψ-guard 都在预检里判。
bool device_servo_begin(arm_axis_t axis, int32_t target, uint16_t rpm,
                        uint8_t hold_ticks_need) {
    if (axis < 0 || axis >= ARM_AXIS_COUNT) return false;
    // 日志完整性：控制拍攒下的上一条动作摘要要及时打印；否则同轴下一条动作会覆盖
    // 单槽 s_report[]，rawlog 里就缺失"到位"行。不改变动作语义（此处未持锁、未入临界区）。
    device_flush_reports();
    bool in_deadzone = false;
    int32_t pos_now = 0;
    servo_reject_t rej;
    arm_servo_t *sv = &s_srv[axis];
    uint16_t rpm_cap = 0;
    uint8_t need = servo_hold_need(hold_ticks_need);
    const uint32_t now = millis();

    DEVICE_LOCK();
    rej = servo_precheck_locked(axis, target, &in_deadzone, &pos_now);
    if (rej != SERVO_REJECT_NONE) {
        DEVICE_UNLOCK();
        servo_reject_log(axis, rej, target);
        return false;
    }
    // 新动作开始：上一条动作的结果位清零，上一条停止/零速帧作废（后发命令优先）。
    s_ax[axis].fail = false;
    s_ax[axis].target = target;
    sv->stop_tx = false;
    sv->pos_tx = false;
    if (in_deadzone) {
        // 已在死区：不启动闭环，只让控制拍补一条零速帧。
        sv->active = false;
        sv->vel_mode = false;
        sv->pos_mode = false;
        sv->zero_tx = true;
        DEVICE_UNLOCK();
        LOG.printf("[A] %s 已在死区（目标 %ld，当前 %ld），不启动闭环 t=%lums\n",
                   s_ax[axis].name, (long)target, (long)pos_now, (unsigned long)millis());
        return true;
    }
    sv->active = true;
    sv->vel_mode = false;
    sv->pos_mode = false;
    sv->zero_tx = false;
    sv->target = target;
    rpm_cap = servo_rpm_cap(axis, rpm);
    sv->rpm_max = rpm_cap;
    sv->start_ms = now;
    sv->last_tx_ms = now;
    sv->progress_ms = now;
    sv->progress_pos = pos_now;
    sv->cmd_rpm = 0;
    sv->hold_ticks = 0;
    sv->hold_need = need;
    sv->hold_pos = pos_now;
    sv->pos_start = sv->pos_lo = sv->pos_hi = pos_now;
    sv->tick_n = 0;
    // 进入闭环的瞬间必须重置"回读新鲜度"基准：空闲期位置回读只有 ARM_POLL_MS(200ms)
    // 一次，而闭环第一拍就按 ARM_SERVO_FB_TIMEOUT_MS(120ms) 判失联 ⇒ 不重置会假报
    // "位置回读失联"（实机表现：目标==起点、十几 ms 就异常收尾）。
    // 同时作废上一条动作遗留的电机故障位（它是动作结果，不跨命令）。
    s_feedback_ms[axis].store(now);
    s_motor_fault[axis].store(false);
    DEVICE_UNLOCK();

    LOG.printf("[A] %s 速度闭环 -> %ld counts（当前 %ld，限速 %u rpm，零速保持 %u 拍） t=%lums\n",
               s_ax[axis].name, (long)target, (long)pos_now, (unsigned)rpm_cap,
               (unsigned)need, (unsigned long)millis());
    return true;
}

// ── 位置模式下发（0xFD；LIFT 生产路径）────────────────────────────
// 与速度模式共用上面同一份预检；差别只在"如何逼近目标"：
//   速度模式：控制拍每 20ms 用 0x36 回读重算梯形速度，进死区后零速保持 N 拍收尾。
//   位置模式：目标脉冲交给电机内部梯形规划器，控制拍只回读位置等它停。
// ⚠ 单位：入参是**编码器计数**（0x36 口径），内部换算成 0xFD 命令脉冲（3200/圈），
//   两者差 ZDT_COUNTS_PER_CMD_PULSE=20.48 倍；换算只经 device_counts_to_cmd_pulses。
// ⚠ 禁止在 rpm 参数里夹带调试参数的旁路：正常 ARM_MOVE_RPM 会被误当编码值，
//   解出错误的加速度/相对模式，目标与整轮时间都会错。要试参数就改常量重烧。
bool device_servo_begin_pos(arm_axis_t axis, int32_t target, uint16_t rpm,
                            uint8_t hold_ticks_need) {
    if (axis < 0 || axis >= ARM_AXIS_COUNT) return false;
    // 日志完整性：同 device_servo_begin，先把上一条动作摘要打印出来再开始新动作。
    device_flush_reports();
    bool in_deadzone = false;
    int32_t pos_now = 0;
    servo_reject_t rej;
    arm_servo_t *sv = &s_srv[axis];
    const uint32_t now = millis();
    const uint16_t use_rpm = (rpm == 0) ? ARM_MOVE_RPM : rpm;
    // 限速口径与速度模式完全一致，否则 A/B 比的是限速而不是逼近方式。
    const uint16_t rpm_cap = servo_rpm_cap(axis, use_rpm);
    const uint8_t need = servo_hold_need(hold_ticks_need);

    DEVICE_LOCK();
    rej = servo_precheck_locked(axis, target, &in_deadzone, &pos_now);
    if (rej != SERVO_REJECT_NONE) {
        DEVICE_UNLOCK();
        servo_reject_log(axis, rej, target);
        return false;
    }
    s_ax[axis].fail = false;
    s_ax[axis].target = target;
    const int32_t pulses = device_counts_to_cmd_pulses(target - pos_now);
    if (in_deadzone || pulses == 0) {
        // 已在死区 / 折算不足一个命令脉冲：电机侧不会有动作，按到位收尾（补零速帧）。
        sv->active = false;
        sv->vel_mode = false;
        sv->pos_mode = false;
        sv->stop_tx = false;
        sv->pos_tx = false;
        sv->zero_tx = true;
        DEVICE_UNLOCK();
        return true;
    }
    sv->active = true;
    sv->vel_mode = false;
    sv->pos_mode = true;
    sv->stop_tx = false;
    sv->zero_tx = false;
    sv->pos_tx = true;          // 位置命令帧由控制拍下发（单一发送者）
    sv->cmd_pulses = pulses;
    sv->target = target;
    sv->rpm_max = rpm_cap;
    sv->start_ms = now;
    sv->last_tx_ms = now;
    sv->progress_ms = now;
    sv->progress_pos = pos_now;
    sv->cmd_rpm = 0;
    sv->hold_ticks = 0;
    sv->hold_need = need;
    sv->hold_pos = pos_now;
    sv->pos_start = sv->pos_lo = sv->pos_hi = pos_now;
    sv->tick_n = 0;
    // 与速度模式同口径：进入闭环瞬间重置回读新鲜度基准（否则空闲期 200ms 轮询会让
    // 第一拍假报失联），并作废上一条动作遗留的电机故障位。
    s_feedback_ms[axis].store(now);
    s_motor_fault[axis].store(false);
    DEVICE_UNLOCK();

    LOG.printf("[A] %s 位置模式 -> %ld counts（当前 %ld，%ld 脉冲，%u rpm，%u 拍） t=%lums\n",
               s_ax[axis].name, (long)target, (long)pos_now, (long)pulses,
               (unsigned)rpm_cap, (unsigned)need, (unsigned long)millis());
    return true;
}

// ── 连续速度模式（视觉闭环专用）────────────────────────────────
// 与 device_servo_begin 的区别：**没有目标位置**，速度由调用方按视觉误差每帧重算。
// 本函数只写期望速度（命令任务），实际下发由控制拍按 ARM_SERVO_TICK_MS 完成；
// 因此视觉闭环的有效更新率是 50Hz（与闭环同拍），不随调用方速率抖动。
// 几何约束（软限位方向、越包络限速）也在控制拍里按当前位姿每拍重算——纯谓词，
// 无历史、无累计状态。
bool device_servo_velocity(arm_axis_t axis, float mm_s) {
    if (axis < 0 || axis >= ARM_AXIS_COUNT) return false;
    if (!isfinite(mm_s)) return false;
    bool reject = false;
    const uint32_t now = millis();
    DEVICE_LOCK();
    arm_axis_state_t *st = &s_ax[axis];
    arm_servo_t *sv = &s_srv[axis];
    if (!s_calibrated || s_released || !st->present) {
        reject = true;
    } else if (sv->active && !sv->vel_mode) {
        reject = true;   // 有目标位置的运动在跑，别抢
    } else {
        if (!sv->active) {
            st->fail = false;
            sv->active = true;
            sv->vel_mode = true;
            sv->pos_mode = false;
            sv->stop_tx = false;
            sv->pos_tx = false;
            sv->target = st->pos;
            sv->rpm_max = 0;
            sv->start_ms = now;
    sv->last_tx_ms = now;
            sv->progress_ms = now;
            sv->progress_pos = st->pos;
            sv->cmd_rpm = 0;
            sv->tick_n = 0;
            sv->pos_start = sv->pos_lo = sv->pos_hi = st->pos;
            // 与 begin/begin_pos 同口径：进入闭环瞬间重置回读新鲜度基准，并作废上一条
            // 动作遗留的电机故障位。空闲期回读只有 200ms 一次，而闭环第一拍就按
            // 120ms 判失联 ⇒ 不重置会假报失联（实机：连续速度启动 11ms 就异常收尾，
            // 目标==起点、反馈龄 179ms）。
            s_feedback_ms[axis].store(now);
            s_motor_fault[axis].store(false);
        }
        sv->cmd_mm_s = mm_s;
        // 后发命令优先：作废可能挂着的"零速帧"（release→同拍重新给速度的常见序列）。
        // 不清它会让控制拍先发零速、再发速度帧，视觉闭环变成"每拍停一下再走"。
        sv->zero_tx = false;
    }
    DEVICE_UNLOCK();
    return !reject;
}

// 退出连续速度模式：清意图并让控制拍补一条零速帧。
// ⚠ 这是连续速度模式的**唯一**停车机制（本层不设"命令停更自动停车"）：
//   调用方必须在每条退出路径上调它，否则该轴会一直保持最后一次速度。
void device_servo_release_velocity(arm_axis_t axis) {
    if (axis < 0 || axis >= ARM_AXIS_COUNT) return;
    DEVICE_LOCK();
    arm_servo_t *sv = &s_srv[axis];
    if (sv->vel_mode) {
        sv->active = false;
        sv->vel_mode = false;
        sv->cmd_mm_s = 0.0f;
        sv->cmd_rpm = 0;
        sv->zero_tx = true;    // 零速帧必定下发（控制拍，单一发送者）
    }
    DEVICE_UNLOCK();
}

bool device_axis_velocity_active(uint8_t axis) {
    if (axis >= ARM_AXIS_COUNT) return false;
    bool active;
    DEVICE_LOCK();
    active = s_srv[axis].active && s_srv[axis].vel_mode;
    DEVICE_UNLOCK();
    return active;
}

bool device_lower_velocity(float mm_s)   { return device_servo_velocity(ARM_AXIS_LIFT, mm_s); }
bool device_retract_velocity(float mm_s) { return device_servo_velocity(ARM_AXIS_EXTEND, mm_s); }
void device_release_lower_velocity(void)   { device_servo_release_velocity(ARM_AXIS_LIFT); }
void device_release_retract_velocity(void) { device_servo_release_velocity(ARM_AXIS_EXTEND); }
