// ── device_axis：控制拍（待发帧 + 20ms 轴闭环推进 + 收尾报告）────────────────
// 职责：本文件是运动帧的**唯一发送者**。控制拍每 ARM_CTRL_TASK_PERIOD_MS 调一次：
//       ① 先处理待发帧（停止 FE / 零速 / 位置命令 0xFD）——不等 20ms 闭环节拍；
//       ② 再按 ARM_SERVO_TICK_MS 推进闭环：位置回读 → 限速 → 下发转速；
//       ③ 收尾（到位或异常终止）只写动作结果位与日志摘要，由命令任务 flush 打印。
// 单位：内部是编码器计数 counts 与 rpm；物理量（mm/s）在入参处已换算。
// 依赖：zdt_motor（CAN）、config/manip.h（参数唯一来源）。
// 禁止：本文件打印"每动作摘要"（控制拍不许直接写 USB 出口，会与命令任务的协议帧
//       争用；摘要走 s_report，由命令任务下次调用 device 入口时打印）。

#include "manip/arm/ctrl/device_internal.h"
#include "manip/arm/ctrl/safe_geometry.h"   // 连续速度模式的几何包络限速（同层私有）

#include <Arduino.h>
#include "link/usb_tx.h"
#include <math.h>

#include "chassis_config.h"

// ── 共享状态定义（并发模型见 device_internal.h 文件头）────────────────
portMUX_TYPE s_axis_mux = portMUX_INITIALIZER_UNLOCKED;
arm_servo_t s_srv[ARM_AXIS_COUNT];
std::atomic<uint32_t> s_feedback_ms[ARM_AXIS_COUNT];
std::atomic<bool> s_motor_fault[ARM_AXIS_COUNT];
device_axis_report_t s_report[ARM_AXIS_COUNT];

// ── 帧发送（调用者不得持有 s_axis_mux：CAN 发送可能阻塞）──────────────
// 速度帧：符号 = 方向，绝对值 = rpm。返回 true 只代表 CAN 帧已入队。
static bool device_servo_send(arm_axis_state_t *st, int32_t signed_rpm) {
    const uint16_t mag = (uint16_t)(signed_rpm < 0 ? -signed_rpm : signed_rpm);
    return zdt_set_speed(st->addr, (signed_rpm >= 0) ? ZDT_CW : ZDT_CCW,
                         mag, (uint8_t)ARM_SERVO_ACCEL, false);
}

// 位置帧（0xFD）：方向由脉冲符号给出，与速度模式"sign→CW/CCW"同一口径。
static bool device_servo_send_position(arm_axis_state_t *st, int32_t pulses, uint16_t rpm) {
    const zdt_position_t position = {
        .direction = (pulses < 0) ? ZDT_CCW : ZDT_CW,
        .pulses = (pulses < 0) ? (uint32_t)(-(int64_t)pulses) : (uint32_t)pulses,
    };
    return zdt_emm_move(st->addr, position, rpm, (uint8_t)ARM_SERVO_ACCEL,
                        ZDT_POSITION_RELATIVE_CURRENT, false);
}

// 位置回读 → 闭环反馈新鲜度（事件路由调用）。
void device_servo_note_pos(arm_axis_state_t *st) {
    const int i = (int)(st - s_ax);
    if (i >= 0 && i < ARM_AXIS_COUNT) s_feedback_ms[i].store(millis());
}

// ── 收尾：只改状态 + 攒报告，不打印、不跨轴连坐 ────────────────────────
// abnormal=true 表示"上一条单轴动作异常收尾"（TX 失败 / 电机故障位 / 回读失联 /
// 越软限位 / 位置模式停住未到目标）。它只写动作结果位 s_ax[].fail，
// **不锁存、不影响后续命令**：下一条动作开始或 ctrl_stop 都会清零。
void device_servo_finish(int i, bool abnormal, const char *why) {
    if (i < 0 || i >= ARM_AXIS_COUNT) return;
    arm_axis_state_t *st = &s_ax[i];
    arm_servo_t *sv = &s_srv[i];
    const uint32_t now = millis();

    DEVICE_LOCK();
    sv->active = false;
    sv->vel_mode = false;
    sv->pos_mode = false;
    sv->pos_tx = false;
    sv->cmd_rpm = 0;
    sv->cmd_mm_s = 0.0f;
    sv->stop_tx = false;
    st->fail = abnormal;
    if (abnormal) {
        // 异常收尾必须让轴立刻停：实测（2026-10-27 07:16，0x20 预置③ 抬升段）FE 停止帧
        // 下发后轴仍在跑（回读失联 989ms 收尾后继续冲过零点到 -54072 counts，之后全部
        // 越软限位拒绝）。速度 0 帧走的是本模块反复验证过的零速保持通路，改用它是
        // 换一帧实现、不是新增恢复网：仍然只发一次、不锁存、不影响后续命令受理。
        sv->stop_tx = false;
        sv->zero_tx = true;     // 速度 0（速度模式=立即停车并保持）
    } else {
        sv->zero_tx = true;     // 到位后交回零速（速度模式闭环保持）
    }

    device_axis_report_t *r = &s_report[i];
    r->abnormal = abnormal;
    r->why = why;
    r->pos = st->pos;
    r->err = sv->target - st->pos;
    r->target = sv->target;
    r->pos_start = sv->pos_start;
    r->pos_lo = sv->pos_lo;
    r->pos_hi = sv->pos_hi;
    r->elapsed_ms = now - sv->start_ms;
    r->tick_n = sv->tick_n;
    r->feedback_age_ms = device_feedback_age_ms(now, s_feedback_ms[i].load());
    r->telem_valid = st->telem_valid;
    r->telem_rpm = st->telem_rpm;
    r->telem_age_ms = (st->telem_ms != 0) ? (now - st->telem_ms) : 0;
    r->pending = true;
    DEVICE_UNLOCK();
}

// ── 待发帧（停止 / 零速 / 位置命令）──────────────────────────────────
// 每拍都处理：停止与零速不能等 20ms 闭环节拍。停止帧每轴只发一帧（不补发）。
typedef enum {
    FRAME_NONE = 0,
    FRAME_STOP,       // FE 停止帧
    FRAME_ZERO,       // 速度 0（闭环保持 / 退出连续速度）
    FRAME_POSITION,   // 0xFD 位置命令
} pending_frame_t;

static void service_pending_frames(void) {
    for (int i = 0; i < ARM_AXIS_COUNT; i++) {
        arm_axis_state_t *st = &s_ax[i];
        arm_servo_t *sv = &s_srv[i];
        pending_frame_t frame = FRAME_NONE;
        int32_t pulses = 0;
        uint16_t rpm = 0;

        DEVICE_LOCK();
        if (sv->stop_tx) {
            sv->stop_tx = false;
            sv->zero_tx = false;
            sv->pos_tx = false;
            frame = FRAME_STOP;
        } else if (sv->zero_tx) {
            sv->zero_tx = false;
            frame = FRAME_ZERO;
        } else if (sv->pos_tx) {
            sv->pos_tx = false;
            pulses = sv->cmd_pulses;
            rpm = sv->rpm_max;
            frame = FRAME_POSITION;
        }
        DEVICE_UNLOCK();
        if (frame == FRAME_NONE) continue;

        bool ok = true;
        if (frame == FRAME_STOP) ok = zdt_stop(st->addr, false);
        else if (frame == FRAME_ZERO) ok = device_servo_send(st, 0);
        else ok = device_servo_send_position(st, pulses, rpm);
        if (!ok) {
            // 帧没进队列：如实记一条异常摘要；若该轴动作还在，按异常收尾。
            DEVICE_LOCK();
            const bool active = sv->active;
            DEVICE_UNLOCK();
            const char *why = (frame == FRAME_POSITION) ? "位置命令TX失败" : "零速命令TX失败";
            if (active) {
                device_servo_finish(i, true, why);
            } else {
                DEVICE_LOCK();
                s_report[i].abnormal = true;
                s_report[i].why = (frame == FRAME_STOP) ? "停止帧TX失败" : why;
                s_report[i].pending = true;
                DEVICE_UNLOCK();
            }
        }
    }
}

// ── 闭环推进（20ms 一拍）：梯形限速 / 位置模式等停 / 连续速度限幅 ──────
static void axis_advance(int i) {
    arm_axis_state_t *st = &s_ax[i];
    arm_servo_t *sv = &s_srv[i];

    DEVICE_LOCK();
    if (!sv->active) { DEVICE_UNLOCK(); return; }
    DEVICE_UNLOCK();

    zdt_read_position(st->addr);   // 动作期加频；应答异步写 st->pos

    const uint32_t now = millis();
    bool abnormal = false;
    bool arrived = false;
    const char *why = NULL;
    bool send_speed = false;
    int32_t send_rpm = 0;
    bool send_pos = false;        // 位置帧补发（丢帧兜底）
    int32_t send_pos_pulses = 0;
    uint16_t send_pos_rpm = 0;

    DEVICE_LOCK();
    if (!sv->active) { DEVICE_UNLOCK(); return; }
    sv->tick_n++;
    const int32_t pos = st->pos;
    if (pos < sv->pos_lo) sv->pos_lo = pos;
    if (pos > sv->pos_hi) sv->pos_hi = pos;
    // 回读新鲜度分两档（阈值由回读节拍推导，见 config/manip.h）：
    //   stale   = 本拍没有新样本 ⇒ 位置不可信，**不得**据此判堵转/无进展；
    //   失联    = 连续丢掉 ≥3 个轮询周期 ⇒ 真故障，结束本条动作。
    const uint32_t fb_age_ms = device_feedback_age_ms(now, s_feedback_ms[i].load());
    const bool fb_stale = (fb_age_ms > ARM_SERVO_FB_STALE_MS);

    // ① 真实故障：电机自身保护位（0x08 堵转保护 / 0x80 过流过温）。
    //    角色是"结束本条动作并如实打印"，不是锁存；下一条命令照常受理。
    if (s_motor_fault[i].exchange(false)) {
        abnormal = true;
        why = "电机故障位（堵转保护/过流过温）";
    }
    // ② 位置回读硬失联（连续丢 ≥3 个轮询周期）：收不到回读就无法推进本条动作。
    else if (fb_age_ms > ARM_SERVO_FB_TIMEOUT_MS) {
        abnormal = true;
        why = "位置回读失联";
    }
    // ③ 软限位每拍兜底（机械边界；减速滞后允许越界带，台架实测可旁路）。
    else if (!device_soft_limit_bypassed() &&
             (pos < st->min_counts - ARM_SERVO_LIMIT_SLACK_C2 ||
              pos > st->max_counts + ARM_SERVO_LIMIT_SLACK_C2)) {
        abnormal = true;
        why = "越软限位";
    }

    // ④ 无进展（顶住/堵转）：只在**本拍确实给了非零速度**时成立——速度给 0 时
    //    "没动"是正常，拿它当堵转是误报。位置模式不用这条（它有自己的收尾判据，
    //    且本层从不给位置模式发速度）。
    //    为什么必须有：速度闭环压进障碍/底盘投影区时末端堵转相电流实测
    //    1692~1860mA，电机自身并不在这个电流下跳保护；没有这条判据就是持续顶死。
    //    角色是"结束本条动作 + 置动作结果位 + 如实打印"，不锁存、不影响后续命令。
    // ④' 回读 stale：位置样本陈旧，既不能判堵转，也不能据此发新帧；
    //     只刷新判据锚点，等新鲜样本回来重新计数（真失联由 ② 的硬阈值兜底）。
    if (!abnormal && fb_stale) {
        sv->progress_pos = pos;
        sv->progress_ms = now;
    } else if (!abnormal && !sv->pos_mode) {
        if (sv->cmd_rpm != 0) {
            if (labs(pos - sv->progress_pos) > ARM_SERVO_PROGRESS_C2) {
                sv->progress_pos = pos;
                sv->progress_ms = now;
            } else if (now - sv->progress_ms > ARM_SERVO_STALL_MS) {
                abnormal = true;
                why = "长时间无进展（顶住/堵转？）";
            }
        } else {
            sv->progress_pos = pos;
            sv->progress_ms = now;
        }
    }

    if (!abnormal && sv->vel_mode) {
        // ── 连续速度模式：速度由调用方给，本层只做方向/几何限幅 ──────────
        float mm_s = sv->cmd_mm_s;
        const float vmax_mm_s = device_axis_vmax_mm_s((arm_axis_t)i);
        if (mm_s > vmax_mm_s) mm_s = vmax_mm_s;
        if (mm_s < -vmax_mm_s) mm_s = -vmax_mm_s;
        // 软限位：方向感知——只拦"继续往限位外走"，往回收永远放行。
        // 不能写成"越界就全拦"：轴撞在硬端上时全拦会让它永远出不来。
        if (mm_s > 0.0f && pos >= st->max_counts - ARM_SERVO_VEL_MARGIN_C2) mm_s = 0.0f;
        else if (mm_s < 0.0f && pos <= st->min_counts + ARM_SERVO_VEL_MARGIN_C2) mm_s = 0.0f;
        // 几何包络的速率门（连续速度模式的唯一几何约束）：
        // 末端已在底盘投影区内、且指令还在增大违规量（收回读数增大 = 更靠近转轴）时
        // 限速到 ARM_SERVO_ENVELOPE_LIMIT_MM_S。做成"纯谓词、每拍按当前位姿重算"：
        // 不禁方向、不禁运动——实测正常对中收敛本身就会短时越出包络。
        if (i == ARM_AXIS_EXTEND) {
            const float lower_mm = device_counts_to_mm(ARM_AXIS_LIFT, s_ax[ARM_AXIS_LIFT].pos);
            if (lower_mm > ARM_SAFE_ENVELOPE_MIN_DEPTH_MM) {
                const float cur_mm = device_counts_to_mm(ARM_AXIS_EXTEND, pos);
                const float envelope_mm = safe_geometry_envelope_mm(device_rotate_command_deg());
                if (mm_s > 0.0f && envelope_mm > 0.0f && cur_mm > envelope_mm &&
                    mm_s > ARM_SERVO_ENVELOPE_LIMIT_MM_S) {
                    mm_s = ARM_SERVO_ENVELOPE_LIMIT_MM_S;
                }
            }
        }
        const int32_t counts_per_s = (int32_t)(mm_s * device_counts_per_mm((arm_axis_t)i));
        const int32_t rpm = (counts_per_s == 0) ? 0 : device_rpm_of_counts_per_s(counts_per_s);
        if (rpm != sv->cmd_rpm) {
            sv->cmd_rpm = rpm;
            send_speed = true;
            send_rpm = rpm;
        }
    } else if (!abnormal && sv->pos_mode) {
        // ── 位置模式：目标脉冲已交给电机内部规划器，本层只等它停 ──────────
        // 到位判据与速度模式同一口径：进死区 + 零速保持满拍。
        // 终止判据（与速度模式共用同一组 ARM_SERVO_STALL_MS / ARM_SERVO_PROGRESS_C2）：
        // 位置连续不再变化（电机内部规划已结束）却仍未进死区 ⇒ 结束本条动作、
        // 记异常收尾并如实打印。位置模式把控制交给电机，没有这条 active 永远不会落。
        const int32_t perr = sv->target - pos;
        if (labs(pos - sv->progress_pos) > ARM_SERVO_PROGRESS_C2) {
            sv->progress_pos = pos;
            sv->progress_ms = now;
        } else if (now - sv->progress_ms > ARM_SERVO_STALL_MS) {
            // 停住之后的验收：死区内当然算到位；死区外但仍在**驱动器落地精度**内也算到位
            // （见 config/manip.h 的 ARM_SERVO_SETTLE_MM：位置模式的落点误差归驱动器内部
            // 规划器，本层无法再把它挤进死区；2026-11-05 实测 0.20mm/335 counts、反馈龄 19ms）。
            const int32_t settle_c2 = (int32_t)lroundf(ARM_SERVO_SETTLE_MM *
                                                       device_counts_per_mm((arm_axis_t)i));
            if (labs(perr) <= ARM_SERVO_DEAD_COUNTS) {
                arrived = true;
            } else if (labs(perr) <= settle_c2) {
                // 不是故障，但必须看得见：如实打印"落在容差内"，别让精度问题隐身。
                LOG.printf("[A] %s 位置模式落地容差内：残差=%ld counts（容差 %ld）\n",
                           st->name, (long)perr, (long)settle_c2);
                arrived = true;
            } else {
                abnormal = true;
                why = "位置模式下电机停住但未到目标";
            }
        } else if (labs(perr) <= ARM_SERVO_DEAD_COUNTS) {
            if (++sv->hold_ticks >= sv->hold_need) arrived = true;
        }
        // 位置帧补发（P0）：0xFD 是**相对脉冲**，不能照抄原脉冲重发（会多走一段）。
        // 只在"该动却没动"时补：连续 ARM_SERVO_RESEND_MS 位置没有进展、但残差仍在死区外
        // ⇒ 上一次 0xFD 很可能丢帧（电机没启动）。此时轴是静止的，回读是准的，按剩余量补发
        // 就是幂等的；正常运动中的轴不碰它（避免拿滞后一帧的位姿反复重设目标）。
        if (!abnormal && !arrived && labs(perr) > ARM_SERVO_DEAD_COUNTS &&
            (uint32_t)(now - sv->progress_ms) >= ARM_SERVO_RESEND_MS &&
            (uint32_t)(now - sv->last_tx_ms) >= ARM_SERVO_RESEND_MS) {
            const int32_t remain_pulses = device_counts_to_cmd_pulses(perr);
            if (remain_pulses != 0) {
                send_pos = true;
                send_pos_pulses = remain_pulses;
                send_pos_rpm = sv->rpm_max;
            }
        }
    } else if (!abnormal) {
        // ── 目标位置模式：梯形限速到目标，进死区后零速保持满拍收尾 ────────
        const int32_t err = sv->target - pos;
        const int32_t aerr = labs(err);
        int32_t v = 0;
        if (aerr > ARM_SERVO_DEAD_COUNTS) {
            float remain = (float)(aerr - ARM_SERVO_DEAD_COUNTS - ARM_SERVO_STOP_MARGIN_C2);
            if (remain < 0.0f) remain = 0.0f;
            // 规划减速度：v = √(2·a·s)（匀减速段的末端速度）。
            const int32_t v_dec = (int32_t)sqrtf(2.0f * ARM_SERVO_DECEL_C2 * remain);
            const int32_t v_cap = (int32_t)((float)sv->rpm_max * device_counts_per_s_per_rpm());
            v = (v_dec < v_cap) ? v_dec : v_cap;
            if (v < ARM_SERVO_VMIN_C2) v = ARM_SERVO_VMIN_C2;
            if (err < 0) v = -v;
        }
        if (v == 0) {
            // 进死区不能立刻收尾：rpm=0 后电机仍按内部斜坡减速滑行（实测过冲 1.06mm）。
            // 先零速保持本条运动的拍数，位置稳定才报到位；期间明显滑动就重新数拍。
            if (sv->cmd_rpm != 0) {
                sv->cmd_rpm = 0;
                sv->hold_ticks = 0;
                sv->hold_pos = pos;
                send_speed = true;
                send_rpm = 0;
            } else if (labs(pos - sv->hold_pos) > ARM_SERVO_HOLD_TOL_C2) {
                sv->hold_pos = pos;
                sv->hold_ticks = 0;
            } else if (++sv->hold_ticks >= sv->hold_need) {
                arrived = true;
            }
        } else {
            const int32_t rpm = device_rpm_of_counts_per_s(v);
            if (rpm != sv->cmd_rpm) {
                sv->cmd_rpm = rpm;
                send_speed = true;
                send_rpm = rpm;
            }
        }
    }
    // 运动帧周期重发：rpm 未变也按 ARM_SERVO_RESEND_MS 重发同一条速度帧。
    // 只补"当前应有的速度"，不是停止帧补发、不改变控制律（幂等命令）。
    if (!send_speed && !sv->pos_mode && (now - sv->last_tx_ms) >= ARM_SERVO_RESEND_MS) {
        send_speed = true;
        send_rpm = sv->cmd_rpm;
    }
    DEVICE_UNLOCK();

    if (send_speed) {
        if (device_servo_send(st, send_rpm)) {
            DEVICE_LOCK();
            sv->last_tx_ms = now;
            DEVICE_UNLOCK();
        }
    }
    if (send_pos) {
        if (device_servo_send_position(st, send_pos_pulses, send_pos_rpm)) {
            DEVICE_LOCK();
            sv->last_tx_ms = now;
            DEVICE_UNLOCK();
        }
    }
    if (abnormal) device_servo_finish(i, true, why);
    else if (arrived) device_servo_finish(i, false, NULL);
}

// ── 控制拍入口 ──────────────────────────────────────────────────
void device_servo_tick(void) {
    if (s_calibrating) return;   // 校准独占两轴（校准自己同步读位置/发速度帧）

    // ① 待发帧每拍都处理（停止/零速/位置命令不能等 20ms 闭环节拍）。
    service_pending_frames();

    // ② 闭环推进按 ARM_SERVO_TICK_MS 节流。
    static uint32_t last_tick_ms = 0;
    const uint32_t now = millis();
    if (now - last_tick_ms < ARM_SERVO_TICK_MS) return;
    last_tick_ms = now;
    for (int i = 0; i < ARM_AXIS_COUNT; i++) axis_advance(i);
}

// ── 单轴停止 / 全停 ─────────────────────────────────────────────
// 只置"待发停止帧"：实际 FE 帧由控制拍下发（单一发送者，每轴一帧，不补发）。
// 清除动作结果位：停止是一次新的命令边界，不是"上一条动作异常收尾"。
bool device_stop_axis_internal(arm_axis_t axis) {
    if (axis < 0 || axis >= ARM_AXIS_COUNT) return false;
    DEVICE_LOCK();
    arm_servo_t *sv = &s_srv[axis];
    sv->active = false;
    sv->vel_mode = false;
    sv->pos_mode = false;
    sv->pos_tx = false;
    sv->zero_tx = false;
    sv->cmd_rpm = 0;
    sv->cmd_mm_s = 0.0f;
    sv->stop_tx = true;
    s_ax[axis].fail = false;
    DEVICE_UNLOCK();
    return true;
}

bool device_stop_all(void) {
    for (int i = 0; i < ARM_AXIS_COUNT; i++) device_stop_axis_internal((arm_axis_t)i);
    return true;
}
