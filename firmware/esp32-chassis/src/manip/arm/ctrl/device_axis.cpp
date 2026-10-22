// ── device 轴级机制：停止补发 + 速度闭环 + 软限位/失联/驱动器故障保护 ─────
// 从旧 arm_axis.cpp 迁入，运动判据与常量一字未改。
//
// 本工程臂端两轴**只有速度模式**（2026-10-09 用户定案）。位置模式的问题是
//   "一条命令一个有限目标、到位前不能再动"，对视觉闭环等于把控制周期锁死在秒级。
// 代价由本层自己补上：
//   ① 目标位置由本层维护，每拍用 0x36 回读做闭环；
//   ② 软限位改成**每拍**判，越界立即停车；
//   ③ 位置回读失联 120ms 停车；
//   ④ 目标位置模式下 cmd_rpm 未变也每 ARM_SERVO_RESEND_MS(100ms) 重发运动帧；
//   ⑤ L1 心跳保护（ARM_HEARTBEAT_MS）兜住固件卡死。
// 顶住/堵转**不设固件判据**（规范 §一.2、§十一 把"停滞判据"列入删除清单）：
// 过载由 X42S 自身 stall/overcurrent 保护承担（config/manip.h 红线②），固件只读
// 它的状态位 0x08 堵转保护 / 0x80 过流过温（device.cpp 事件路由 → s_motor_fault）。
// 限速同时是心跳兜底的最坏冲程上限（ARM_SERVO_VMAX_MM_S × 心跳周期）。

#include "manip/arm/ctrl/device_internal.h"

#include <Arduino.h>
#include <math.h>

#include "chassis_config.h"
#include "devices/servo/servo.h"

arm_servo_t s_srv[ARM_AXIS_COUNT];
std::atomic<uint32_t> s_feedback_ms[ARM_AXIS_COUNT];
std::atomic<uint32_t> s_stop_ack[ARM_AXIS_COUNT];
std::atomic<bool> s_motor_fault[ARM_AXIS_COUNT];
ArmStopPending s_stop[ARM_AXIS_COUNT];

static bool send_pending_stop(int i) {
    ArmStopPending &stop = s_stop[i];
    const uint32_t now = millis();
    stop.last_tx_ms = now;
    const bool ok = zdt_stop(s_ax[i].addr, false);
    stop.enqueued = stop.enqueued || ok;
    return ok;
}

bool device_request_stop(int i) {
    ArmStopPending &stop = s_stop[i];
    if (!stop.pending) {
        stop.pending = true;
        stop.enqueued = false;
        stop.ack_before = s_stop_ack[i].load();
        stop.last_log_ms = 0;
        // 位置静止判据的初值：从"当前已知位置"起算，之后由回读更新。
        stop.still_tracking = false;
        stop.still_pos = s_ax[i].pos;
        stop.still_since_ms = 0;
    }
    return send_pending_stop(i);
}

// 停止帧补发：已入队但 ACK 未确认就持续补发（幂等 FE 停止）。
// 解除 pending 的**两个**独立判据（满足其一即可）：
//   ① 收到 FE 停止 ACK；
//   ② 位置回读连续 ARM_STOP_STILL_MS 不变 ⇒ 轴确实没在动，停止事实上生效。
// 为什么必须有②：ACK 会丢（CAN ERR_PASSIVE / no_ack=0 实测可复现），而 pending
// 期间该轴**拒绝一切新运动**，于是整条取放流程被一条丢失的 ACK 卡死
// （实测：链式在环2→环1 之间卡住，EXT 一直"待停"、后续命令全被拒）。
// ② 不是时间/次数门：判据是"位置真的不动了"，只是用一个短窗口排除减速斜坡中的平台。
static void service_pending_stops(void) {
    for (int i = 0; i < ARM_AXIS_COUNT; ++i) {
        ArmStopPending &stop = s_stop[i];
        if (!stop.pending) continue;
        if (stop.enqueued && s_stop_ack[i].load() != stop.ack_before) {
            stop.pending = false;
            Serial.printf("[A] %s 停止命令已ACK（非机械静止反馈）\n", s_ax[i].name);
            continue;
        }
        // ② 位置回读静止判据（只在回读新鲜时采信，断电/离线不冒充静止）。
        const uint32_t now = millis();
        const bool fb_fresh =
            device_feedback_age_ms(now, s_feedback_ms[i].load()) < ARM_OFFLINE_MS;
        if (fb_fresh) {
            if (!stop.still_tracking || s_ax[i].pos != stop.still_pos) {
                stop.still_tracking = true;
                stop.still_pos = s_ax[i].pos;
                stop.still_since_ms = now;
            } else if ((uint32_t)(now - stop.still_since_ms) >= ARM_STOP_STILL_MS) {
                stop.pending = false;
                Serial.printf("[A] %s 停止未ACK但位置已静止 %ld（%lums 未变）⇒ 视为已停\n",
                              s_ax[i].name, (long)s_ax[i].pos,
                              (unsigned long)(now - stop.still_since_ms));
                continue;
            }
        } else {
            stop.still_tracking = false;
        }
        if ((uint32_t)(now - stop.last_tx_ms) >= ARM_SERVO_TICK_MS) send_pending_stop(i);
    }
    for (int i = 0; i < ARM_AXIS_COUNT; ++i) {
        ArmStopPending &stop = s_stop[i];
        if (stop.pending && (stop.last_log_ms == 0 || millis() - stop.last_log_ms >= 1000)) {
            stop.last_log_ms = millis();
            Serial.printf("[A!] %s 待停：停止ACK未确认，持续补发（TX入队=%d）\n",
                          s_ax[i].name, (int)stop.enqueued);
        }
    }
}

static int32_t servo_rpm_of(int32_t counts_per_s) {
    int32_t rpm = counts_per_s / 1092;          // 65536 counts/rev ÷ 60s
    if (rpm == 0) rpm = (counts_per_s >= 0) ? 1 : -1;
    return rpm;
}

bool device_servo_send(arm_axis_state_t *st, int32_t signed_rpm) {
    const int i = (int)(st - s_ax);
    if (signed_rpm != 0 && s_stop[i].pending) return false;
    const uint16_t mag = (uint16_t)(signed_rpm < 0 ? -signed_rpm : signed_rpm);
    const bool ok = zdt_set_speed(st->addr, (signed_rpm >= 0) ? ZDT_CW : ZDT_CCW,
                                  mag, ARM_SERVO_ACCEL, false);
    // 重发节拍基准：任何一次**成功下发**都刷新（含 rpm=0 的停车帧）。
    if (ok) s_srv[i].cmd_tx_ms = millis();
    if (!ok && signed_rpm == 0) device_request_stop(i);
    return ok;
}

// 闭环收尾：清 active/vel 标志，按需停轴并打印轨迹摘要（起点/区间/残差/反馈龄）。
static void servo_finish(int i, bool fault, const char *why) {
    arm_axis_state_t *st = &s_ax[i];
    arm_servo_t *sv = &s_srv[i];
    sv->active = false;
    sv->vel_mode = false;
    sv->cmd_rpm = 0;
    sv->cmd_mm_s = 0.0f;
    st->moving = false;
    if (fault) st->fail = true;
    if (fault) {
        device_request_stop(i);
        // 另一轴先停再打印，不等视觉下一拍或日志输出。
        for (int j = 0; j < ARM_AXIS_COUNT; ++j)
            if (j != i && s_srv[j].active) device_stop_axis_internal((arm_axis_t)j);
    } else if (!device_servo_send(st, 0)) {
        st->fail = true;
        for (int j = 0; j < ARM_AXIS_COUNT; ++j)
            if (j != i && s_srv[j].active) device_stop_axis_internal((arm_axis_t)j);
    }
    const long err = (long)(sv->target - st->pos);
    if (fault || st->fail) {
        Serial.printf("[A!] %s 速度闭环停车：%s（起点=%ld 终点=%ld 区间[%ld,%ld] "
                      "目标=%ld 残差=%ld %lums 反馈龄=%lums）\n",
                      st->name, fault ? why : "零速TX失败", (long)sv->pos_start, (long)st->pos,
                      (long)sv->pos_lo, (long)sv->pos_hi, (long)sv->target, err,
                      (unsigned long)(millis() - sv->start_ms),
                      (unsigned long)device_feedback_age_ms(millis(), s_feedback_ms[i].load()));
    } else {
        Serial.printf("[A] %s 到位 %ld（残差 %ld counts，%lums）\n",
                      st->name, (long)st->pos, err,
                      (unsigned long)(millis() - sv->start_ms));
    }
}

// 启动一条速度模式运动（mm 层的唯一落点）。软限位/离线/在动都在这里判。
bool device_servo_begin(arm_axis_t axis, int32_t target, uint16_t rpm) {
    if (axis < 0 || axis >= ARM_AXIS_COUNT) return false;
    arm_axis_state_t *st = &s_ax[axis];
    arm_servo_t *sv = &s_srv[axis];
    // 校准闸门：校准之前 st->pos 只是编码器原始读数（置零还没执行），
    // 而 min/max_counts 是**相对校准零点**定义的常量。拿无意义的读数去比这组限位
    // ⇒ 限位判据完全失效 ⇒ 臂可能被开过真实机械极限，顶死堵转=大电流。
    // （实测事故：复位后发收缩 30mm 被接受并执行，仅因原始读数恰好落在区间内。）
    if (!s_calibrated || s_released) {
        Serial.printf("[A!] %s 运动拒绝：未校准或维护态失能\n", st->name);
        return false;
    }
    if (!st->present) {
        Serial.printf("[A!] %s 离线，运动命令拒绝\n", st->name);
        return false;
    }
    if (s_stop[axis].pending) {
        Serial.printf("[A!] %s 拒绝新运动：停止未确认\n", st->name);
        return false;
    }
    if (sv->active) {
        Serial.printf("[A!] %s 速度闭环进行中，新命令拒绝\n", st->name);
        return false;
    }
    // 越限【拒绝】不钳位：钳位会让轴真的走到边界（见 docs/机械臂模块设计.md §5.4）
    // 台架实测（device_set_soft_limit_bypass）整段旁路：允许开到机械极限。
    if (!device_soft_limit_bypassed() &&
        (target < st->min_counts || target > st->max_counts)) {
        Serial.printf("[A!] %s 目标 %ld counts 越软限位[%ld,%ld]，拒绝\n",
                      st->name, (long)target, (long)st->min_counts, (long)st->max_counts);
        return false;
    }
    // 转臂角不足时的大行程下降：夹爪在底盘正上方，必须先转臂再下降（用户 2026-10-11）。
    // 放在这里而不是调用方：这是机械几何约束，任何入口都绕不过去。
    if (!device_soft_limit_bypassed() &&
        axis == ARM_AXIS_LIFT && target > ARM_LIFT_PSI_GUARD_COUNTS) {
        const float psi = servo_get_deg(SERVO_ARM_ROTATE);
        if (!isfinite(psi) || psi < ARM_LIFT_PSI_GUARD_DEG) {
            Serial.printf("[A!] %s 下降拒绝：转臂当前 %.1f°<%.0f°，夹爪在底盘上方，"
                          "先转臂再下降（目标 %ld counts）\n",
                          st->name, (double)psi, (double)ARM_LIFT_PSI_GUARD_DEG, (long)target);
            return false;
        }
    }
    st->fail = false;             // 新命令清除故障锁存（允许重试）
    st->target = target;
    const int32_t err = target - st->pos;
    if (labs(err) <= ARM_SERVO_DEAD_COUNTS) {
        if (!device_servo_send(st, 0)) { st->fail = true; return false; }
        return true;              // 已在死区内：不启动闭环
    }
    // 限速＝min(调用方 rpm, 安全上限)。安全上限按各轴 counts/mm 折算，
    // 保证两轴的实际线速度一致（两轴导程差 3 倍）。
    const float per_mm = (axis == ARM_AXIS_LIFT) ? ARM_LIFT_COUNTS_PER_MM
                                                 : ARM_EXTEND_COUNTS_PER_MM;
    const int32_t vmax = (int32_t)(ARM_SERVO_VMAX_MM_S * per_mm);
    uint16_t cap = (uint16_t)servo_rpm_of(vmax);
    if (cap == 0) cap = 1;
    sv->rpm_max = (rpm != 0 && rpm < cap) ? rpm : cap;
    sv->active = true;
    sv->target = target;
    sv->start_ms = sv->pos_ms = millis();
    s_feedback_ms[axis].store(sv->pos_ms);
    sv->pos_start = sv->pos_lo = sv->pos_hi = st->pos;
    sv->cmd_rpm = 0;
    st->moving = true;
    Serial.printf("[A] %s 速度闭环 -> %ld counts（当前 %ld，限速 %u rpm）\n",
                  st->name, (long)target, (long)st->pos, (unsigned)sv->rpm_max);
    return true;
}

// ── 连续速度模式（视觉闭环专用）────────────────────────────────
// 与 device_servo_begin 的区别：**没有目标位置**，速度由调用方按视觉误差每帧重算。
// 安全由四件事兜住，一件都不能省：命令新鲜度 TTL、软限位每拍判+停止余量、
// 位置回读失联、驱动器故障位（0x08/0x80）。不判"无进展"（见文件头）。
static bool servo_velocity(arm_axis_t axis, float mm_s) {
    if (axis < 0 || axis >= ARM_AXIS_COUNT) return false;
    arm_axis_state_t *st = &s_ax[axis];
    arm_servo_t *sv = &s_srv[axis];
    // 校准闸门：同 device_servo_begin。静默返回（视觉闭环每拍调用，不能打印）。
    if (!s_calibrated || s_released || st->fail || !isfinite(mm_s)) return false;
    if (!st->present || s_stop[axis].pending) return false;
    if (sv->active && !sv->vel_mode) return false;   // 有目标位置的运动在跑，别抢
    const float per_mm = (axis == ARM_AXIS_LIFT) ? ARM_LIFT_COUNTS_PER_MM
                                                 : ARM_EXTEND_COUNTS_PER_MM;
    if (mm_s > ARM_SERVO_VMAX_MM_S) mm_s = ARM_SERVO_VMAX_MM_S;
    if (mm_s < -ARM_SERVO_VMAX_MM_S) mm_s = -ARM_SERVO_VMAX_MM_S;

    const uint32_t now = millis();
    if (!sv->active) {
        sv->active = true;
        sv->vel_mode = true;
        sv->target = st->pos;
        sv->rpm_max = 0;
        sv->start_ms = sv->pos_ms = now;
        s_feedback_ms[axis].store(now);
        sv->pos_start = sv->pos_lo = sv->pos_hi = st->pos;
        sv->cmd_rpm = 0;
        st->moving = true;
    }
    sv->cmd_mm_s = mm_s;
    sv->cmd_vel_ms = now;

    // 软限位：**方向感知**——只拦"继续往限位外走"，往回收永远放行。
    // 这条不能写成"越界就全拦"：轴撞在硬端上时全拦会让它永远出不来，
    // 上层状态机就死锁了（2026-10-09 实机：LIFT 停在 -276，RANGE 段卡死）。
    if (mm_s > 0.0f && st->pos >= st->max_counts - ARM_SERVO_VEL_MARGIN_C2) {
        mm_s = 0.0f;
    } else if (mm_s < 0.0f && st->pos <= st->min_counts + ARM_SERVO_VEL_MARGIN_C2) {
        mm_s = 0.0f;
    }
    const int32_t v = (int32_t)(mm_s * per_mm);
    const int32_t rpm = (v == 0) ? 0 : servo_rpm_of(v);
    if (rpm != sv->cmd_rpm) {
        if (!device_servo_send(st, rpm)) {
            servo_finish((int)axis, true, "速度命令TX失败");
            return false;
        }
        sv->cmd_rpm = rpm;
    }
    return true;
}

bool device_axis_velocity_active(uint8_t axis) {
    if (axis >= ARM_AXIS_COUNT) return false;
    return s_srv[axis].active && s_srv[axis].vel_mode;
}

bool device_lower_velocity(float mm_s)   { return servo_velocity(ARM_AXIS_LIFT, mm_s); }
bool device_retract_velocity(float mm_s) { return servo_velocity(ARM_AXIS_EXTEND, mm_s); }

// 退出连续速度模式（停车）。视觉闭环收尾必须调，别指望 TTL 兜。
static void servo_release_velocity(arm_axis_t axis) {
    if (axis < 0 || axis >= ARM_AXIS_COUNT) return;
    arm_servo_t *sv = &s_srv[axis];
    if (!sv->vel_mode) return;
    sv->active = false;
    sv->vel_mode = false;
    sv->cmd_rpm = 0;
    sv->cmd_mm_s = 0.0f;
    s_ax[axis].moving = false;
    device_servo_send(&s_ax[axis], 0);
}

void device_release_lower_velocity(void)   { servo_release_velocity(ARM_AXIS_LIFT); }
void device_release_retract_velocity(void) { servo_release_velocity(ARM_AXIS_EXTEND); }

void device_servo_abort(int i) {
    if (!s_srv[i].active) return;
    servo_finish(i, false, "");
}

void device_servo_note_pos(arm_axis_state_t *st) {
    const int i = (int)(st - s_ax);
    if (i >= 0 && i < ARM_AXIS_COUNT) s_feedback_ms[i].store(millis());
}

// 50Hz 闭环：位置回读 → 梯形限速 → 下发转速。由 device_tick 调用。
void device_servo_tick(void) {
    static uint32_t last_ms = 0;
    service_pending_stops();
    const uint32_t now = millis();
    if (now - last_ms < ARM_SERVO_TICK_MS) return;
    last_ms = now;

    for (int i = 0; i < ARM_AXIS_COUNT; i++) {
        arm_servo_t *sv = &s_srv[i];
        if (!sv->active) continue;
        arm_axis_state_t *st = &s_ax[i];

        if (s_motor_fault[i].exchange(false)) {
            servo_finish(i, true, "电机故障位");
            continue;
        }
        zdt_read_position(st->addr);       // 闭环反馈（只在运动期加频）
        if (st->pos < sv->pos_lo) sv->pos_lo = st->pos;
        if (st->pos > sv->pos_hi) sv->pos_hi = st->pos;

        // 公共兜底 ①：位置回读失联（两种模式都要）
        const uint32_t feedback_age =
            device_feedback_age_ms(millis(), s_feedback_ms[i].load());
        if (feedback_age > ARM_SERVO_FB_TIMEOUT_MS) {
            servo_finish(i, true, "位置回读失联");
            continue;
        }
        // 公共兜底 ②：软限位每拍判（带允许越界带，见 config/manip.h）
        // 台架实测可旁路（否则永远到不了机械极限）。
        if (!device_soft_limit_bypassed() &&
            (st->pos < st->min_counts - ARM_SERVO_LIMIT_SLACK_C2 ||
             st->pos > st->max_counts + ARM_SERVO_LIMIT_SLACK_C2)) {
            servo_finish(i, true, "越软限位");
            continue;
        }
        // 此处刻意**不判**"长时间无进展/停滞"：它是规范 §一.2、§十一 点名的删除项
        // （自造安全网只制造失效模式）。顶住/堵转由驱动器状态位承担（上面的
        // s_motor_fault 分支）。实测 2026-10-22 12:20:07：桥下发 EXT 从 38.2mm 收到
        // 80.2mm（ψ=218.6°、深度 144.69mm），910ms 只走 6 counts 就被旧判据当"堵转"
        // 停车并锁存；此后桥 0x26(dir=0,mm=45) 一路 ACK=0、两轴全禁，只有 0x25 校准能解
        // ——代价（整条流程不可恢复）远超它挡下的风险。

        // ── 连续速度模式：速度由调用方给，本层只做保护 ──────────────
        // 连续速度由调用方控制；累计运行时间不作为故障依据。
        if (sv->vel_mode) {
            // 命令新鲜度：调用方停更 ⇒ 自动停车（不判故障：这是正常收尾/间隔）
            if (now - sv->cmd_vel_ms > ARM_SERVO_VEL_TTL_MS) {
                sv->active = false;
                sv->vel_mode = false;
                sv->cmd_rpm = 0;
                sv->cmd_mm_s = 0.0f;
                st->moving = false;
                device_servo_send(st, 0);
                continue;
            }
            // 逼近软限位：强制 0（调用方给的方向可能还在往外）；台架实测可旁路
            if (!device_soft_limit_bypassed() && sv->cmd_rpm != 0) {
                const bool outward = (sv->cmd_rpm > 0)
                    ? (st->pos >= st->max_counts - ARM_SERVO_VEL_MARGIN_C2)
                    : (st->pos <= st->min_counts + ARM_SERVO_VEL_MARGIN_C2);
                if (outward) {
                    device_servo_send(st, 0);
                    sv->cmd_rpm = 0;
                    sv->cmd_mm_s = 0.0f;
                }
            }
            continue;
        }

        // ── 目标位置模式：梯形限速到目标，进死区即收尾 ────────────────
        const int32_t err = sv->target - st->pos;
        const int32_t aerr = labs(err);
        int32_t v = 0;
        if (aerr > ARM_SERVO_DEAD_COUNTS) {
            float remain = (float)(aerr - ARM_SERVO_DEAD_COUNTS - ARM_SERVO_STOP_MARGIN_C2);
            if (remain < 0.0f) remain = 0.0f;
            const int32_t v_dec = (int32_t)sqrtf(2.0f * ARM_SERVO_DECEL_C2 * remain);
            const int32_t v_cap = (int32_t)((float)sv->rpm_max * 1092.27f);
            v = (v_dec < v_cap) ? v_dec : v_cap;
            if (v < ARM_SERVO_VMIN_C2) v = ARM_SERVO_VMIN_C2;
            if (err < 0) v = -v;
        }
        if (v == 0) {
            // 进死区不能立刻收尾：rpm=0 之后电机仍按内部斜坡减速滑行，
            // 实测目标 3314 会停到 1562（冲过 1752 counts ≈1.06mm）。
            // 先零速保持 ARM_SERVO_HOLD_TICKS 拍，位置稳定才报到位；
            // 期间若还在明显滑动，就继续闭环纠正（超容差则重新给速度）。
            if (sv->cmd_rpm != 0) {
                if (!device_servo_send(st, 0)) {
                    servo_finish(i, true, "零速命令TX失败");
                    continue;
                }
                sv->cmd_rpm = 0;
                sv->hold_ticks = 0;
                sv->hold_pos = st->pos;
                continue;
            }
            if (labs(st->pos - sv->hold_pos) > ARM_SERVO_HOLD_TOL_C2) {
                // 还在滑：更新基准重新数拍（超容差也把位置纠回来，不再直接收尾）
                sv->hold_pos = st->pos;
                sv->hold_ticks = 0;
                continue;
            }
            if (++sv->hold_ticks < ARM_SERVO_HOLD_TICKS) continue;
            servo_finish(i, false, "");    // 真停稳：报告到位
            continue;
        }
        const int32_t rpm = servo_rpm_of(v);
        if (rpm != sv->cmd_rpm) {
            if (!device_servo_send(st, rpm)) {
                servo_finish(i, true, "速度命令TX失败");
                continue;
            }
            sv->cmd_rpm = rpm;
        } else if ((uint32_t)(now - sv->cmd_tx_ms) >= ARM_SERVO_RESEND_MS) {
            // rpm 未变也要按节拍重发。ZDT 速度模式是"保持最后速度"：固件只在 rpm
            // 变化时发帧，一旦那一帧丢失、或被驱动器自身保护停到 0，就再没有帧把速度
            // 写回去 ⇒ 轴永久零进展；而本层已不再有"无进展"判据兜底（见上）。
            // 重发是幂等命令，节拍(100ms)远快于 ARM_HEARTBEAT_MS(500)。
            // 实测 2026-10-22 13:27 批次 E：LOCATE_RINGS 内 EXT 冲/顶到 2258 counts 后
            // 2523ms 零进展、定位 2/3 失败——正是"没有帧把速度写回去"的形态。
            if (!device_servo_send(st, rpm)) {
                servo_finish(i, true, "速度命令TX失败");
                continue;
            }
        }
    }
}

// 单轴停止（供闭环故障时互停用；对外统一走 device_stop_all）
// 返回停止帧是否已入队：busy 会持续到 ACK，ACK 不代表机械静止。
bool device_stop_axis_internal(arm_axis_t axis) {
    if (axis < 0 || axis >= ARM_AXIS_COUNT) return false;
    arm_axis_state_t *st = &s_ax[axis];
    // 摘掉运动闭环，FE 停止持续补发至 ACK；未确认仍对外 busy。
    s_srv[axis].active = false;
    s_srv[axis].cmd_rpm = 0;
    st->moving = false;
    s_srv[axis].vel_mode = false;
    s_srv[axis].cmd_mm_s = 0;
    return device_request_stop((int)axis);
}

bool device_stop_all(void) {
    for (int i = 0; i < ARM_AXIS_COUNT; i++) device_stop_axis_internal((arm_axis_t)i);
    return true;
}
