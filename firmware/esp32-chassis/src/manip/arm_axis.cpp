// ── 臂轴级机制：待停(停止补发) + 速度模式闭环 + 软限位 ──────────────────
// 从 arm.cpp 按职责切出（纯移动，行为零变化）。
// 设计全文见 docs/操纵子系统设计.md §五（臂电机策略与轮电机的差异）。
//
// 这里只放"轴怎么动、怎么停、怎么判故障"；调用方是 arm.cpp 的对外 API
// 与 arm_home.cpp 的回零循环。

#include <Arduino.h>
#include <stdlib.h>
#include <atomic>

#include "manip/arm_internal.h"
#include "arm_feedback.h"
#include "devices/servo/servo.h"   // 转臂舵机（arm_rot_* 在此实现）
#include "chassis_config.h"

// ══ 速度模式闭环（臂端两轴唯一的运动方式）═══════════════════════════
// 2026-10-09 用户定案：臂端控制全换速度模式。位置模式的问题是"一条命令一个
// 有限目标、到位前不能再动"，对视觉闭环等于把控制周期锁死在秒级。
//
// ⚠ 本定案**取代** 2026-10-08 的"速度模式仅供软接触回零"红线。原红线的两条
//   理由都换成了正面的补偿手段，不是直接丢掉：
//     ① "速度模式无目标位置" ⇒ 目标位置由本层维护，每拍用 0x36 回读做闭环；
//     ② "不参与软限位预判"   ⇒ 软限位改成**每拍**判，越界立即停车。
//   另加四层兜底：位置回读失联 120ms 停车、长时间无进展停车、单条运动限时、
//   L1 心跳保护收到 500ms（固件卡死时的最外层）。限速 30mm/s 同时是心跳兜底的
//   最坏冲程上限（0.5s ⇒ 15mm）。


arm_servo_t s_srv[ARM_AXIS_COUNT];
std::atomic<uint32_t> s_feedback_ms[ARM_AXIS_COUNT];
std::atomic<uint32_t> s_stop_ack[ARM_AXIS_COUNT];
std::atomic<bool> s_motor_fault[ARM_AXIS_COUNT];
ArmStopPending s_stop[ARM_AXIS_COUNT];
static bool send_pending_stop(int i) {
    ArmStopPending &stop=s_stop[i];
    const uint32_t now=millis();
    stop.last_tx_ms=now;
    const bool ok=zdt_stop(s_ax[i].addr,false);
    stop.enqueued=stop.enqueued || ok;
    // 首轮只发停止，不打印阻塞；诊断在后续补停拍限流输出。
    return ok;
}
bool request_stop(int i) {
    ArmStopPending &stop=s_stop[i];
    if(!stop.pending) {
        stop.pending=true;stop.enqueued=false;
        stop.ack_before=s_stop_ack[i].load();stop.last_log_ms=0;
    }
    return send_pending_stop(i);
}
static void service_pending_stops(void) {
    for(int i=0;i<ARM_AXIS_COUNT;++i) {
        ArmStopPending &stop=s_stop[i];
        if(!stop.pending)continue;
        if(stop.enqueued && s_stop_ack[i].load()!=stop.ack_before) {
            stop.pending=false;
            Serial.printf("[A] %s 停止命令已ACK（非机械静止反馈）\n",s_ax[i].name);
        } else if(millis()-stop.last_tx_ms>=ARM_SERVO_TICK_MS) {
            send_pending_stop(i); // 幂等FE停止，ACK未确认持续补发。
        }
    }
    for(int i=0;i<ARM_AXIS_COUNT;++i) {
        ArmStopPending &stop=s_stop[i];
        if(stop.pending && (stop.last_log_ms==0 || millis()-stop.last_log_ms>=1000)) {
            stop.last_log_ms=millis();
            Serial.printf("[A!] %s 待停：停止ACK未确认，持续补发（TX入队=%d）\n",
                          s_ax[i].name,(int)stop.enqueued);
        }
    }
}

static int32_t servo_rpm_of(int32_t counts_per_s) {
    int32_t rpm = counts_per_s / 1092;          // 65536 counts/rev ÷ 60s
    if (rpm == 0) rpm = (counts_per_s >= 0) ? 1 : -1;
    return rpm;
}

bool servo_send(arm_axis_state_t *st, int32_t signed_rpm) {
    const int i=(int)(st-s_ax);
    if(signed_rpm!=0 && s_stop[i].pending)return false;
    const uint16_t mag=(uint16_t)(signed_rpm<0 ? -signed_rpm : signed_rpm);
    const bool ok=zdt_set_speed(st->addr,(signed_rpm>=0)?ZDT_CW:ZDT_CCW,mag,ARM_SERVO_ACCEL,false);
    if(!ok && signed_rpm==0)request_stop(i);
    return ok;
}

static void servo_finish(int i, bool fault, const char *why) {
    arm_axis_state_t *st = &s_ax[i];
    arm_servo_t *sv = &s_srv[i];
    sv->active = false;
    sv->vel_mode = false;
    sv->cmd_rpm = 0;
    sv->cmd_mm_s = 0.0f;
    st->moving = false;
    if (fault) st->fail = true;
    if(fault) {
        request_stop(i);
        // 另一轴先停再打印，不等视觉下一拍或日志输出。
        for(int j=0;j<ARM_AXIS_COUNT;++j)if(j!=i && s_srv[j].active)arm_stop_axis((arm_axis_t)j);
    } else if(!servo_send(st,0)) {
        st->fail=true;
        for(int j=0;j<ARM_AXIS_COUNT;++j)if(j!=i && s_srv[j].active)arm_stop_axis((arm_axis_t)j);
    } // 零速TX失败转待停
    const long err = (long)(sv->target - st->pos);
    if (fault || st->fail) {
        Serial.printf("[A!] %s 速度闭环停车：%s（起点=%ld 终点=%ld 区间[%ld,%ld] "
                      "目标=%ld 残差=%ld %lums 反馈龄=%lums）\n",
                      st->name, fault ? why : "零速TX失败", (long)sv->pos_start, (long)st->pos,
                      (long)sv->pos_lo, (long)sv->pos_hi,
                      (long)sv->target, err,
                      (unsigned long)(millis() - sv->start_ms),
                      (unsigned long)arm_feedback_age_ms(millis(),s_feedback_ms[i].load()));
    } else {
        Serial.printf("[A] %s 到位 %ld（残差 %ld counts，%lums）\n",
                      st->name, (long)st->pos, err,
                      (unsigned long)(millis() - sv->start_ms));
    }
}

// 启动一条速度模式运动（mm 层的唯一落点）。软限位/离线/在动都在这里判。
bool servo_begin(arm_axis_t axis, int32_t target, uint16_t rpm) {
    if (axis < 0 || axis >= ARM_AXIS_COUNT) return false;
    arm_axis_state_t *st = &s_ax[axis];
    arm_servo_t *sv = &s_srv[axis];
    // ⛔ 校准闸门（2026-10-10 补，用户指出的设计漏洞）
    // 为什么必须有：校准之前 st->pos 只是**编码器原始读数**（arm_calibrate 的
    // zdt_zero_current_position 还没执行），而 st->min/max_pulses 是**相对校准
    // 零点**定义的常量（升降 0=收拢端定位块、伸缩 0=伸长端硬限位）。拿无意义的
    // 读数去比这组限位 ⇒ 限位判据完全失效 ⇒ 臂可能被开过真实机械极限，
    // 顶死堵转=大电流（本日底盘相机因大电流失联三次，就是这个模式）。
    // 实测事故：复位后（arm_calib 为空）发 0x26 收缩 30mm **被接受并执行了**，
    // 仅因编码器原始读数恰好落在 [0, 268563] 内 —— 纯粹巧合。
    // 校准自身走 arm_soft_home()→zdt_set_speed（不经本函数），故不受影响。
    if (!s_calibrated) {
        Serial.printf("[A!] %s 运动拒绝：未校准（先 0x25），零点不可信\n", st->name);
        return false;
    }
    if (!st->present) {
        Serial.printf("[A!] %s 离线，运动命令拒绝\n", st->name);
        return false;
    }
    if(s_stop[axis].pending) {
        Serial.printf("[A!] %s 拒绝新运动：停止未确认\n",st->name);return false;
    }
    if (sv->active) {
        Serial.printf("[A!] %s 速度闭环进行中，新命令拒绝\n", st->name);
        return false;
    }
    // ⚠ 越限【拒绝】不钳位：钳位会让轴真的走到边界（见 docs/机械臂模块设计.md §9.4）
    if (target < st->min_pulses || target > st->max_pulses) {
        Serial.printf("[A!] %s 目标 %ld counts 越软限位[%ld,%ld]，拒绝\n",
                      st->name, (long)target,
                      (long)st->min_pulses, (long)st->max_pulses);
        return false;
    }
    // ⛔ ψ<100° 时夹爪在底盘上方：大行程下降必须先转臂（用户 2026-10-11 口径）。
    // 放在这里而不是调用方：这是机械几何约束，任何入口（0x26/点动/视觉）都绕不过去。
    if (axis == ARM_AXIS_LIFT && target > ARM_LIFT_PSI_GUARD_COUNTS) {
        const float psi = servo_get_deg(SERVO_ARM_ROTATE);
        if (psi < ARM_LIFT_PSI_GUARD_DEG) {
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
        if(!servo_send(st,0)) {st->fail=true;return false;}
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
    sv->start_ms = sv->progress_ms = sv->pos_ms = millis();
    s_feedback_ms[axis].store(sv->pos_ms);
    sv->pos_ref = st->pos;
    sv->pos_start = sv->pos_lo = sv->pos_hi = st->pos;
    sv->cmd_rpm = 0;
    st->moving = true;
    Serial.printf("[A] %s 速度闭环 -> %ld counts（当前 %ld，限速 %u rpm）\n",
                  st->name, (long)target, (long)st->pos, (unsigned)sv->rpm_max);
    return true;
}

// ── 连续速度模式（视觉闭环专用）────────────────────────────────────
// 与 servo_begin 的区别：**没有目标位置**，速度由调用方按视觉误差每帧重算。
// 这正是"位置模式不好做闭环"要换掉的东西：闭环周期不再被"走完一段"锁住。
// 安全由四件事兜住，一件都不能省：
//   ① 命令新鲜度：调用方超过 TTL 没更新 ⇒ 自动停车（状态机卡死也不会一直冲）
//   ② 软限位每拍判 + 停止余量预判：逼近限位就强制 0
//   ③ 位置回读失联 ⇒ 停车
//   ④ 无进展（顶住/堵转）⇒ 停车
bool arm_servo_velocity(arm_axis_t axis, float mm_s) {
    if (axis < 0 || axis >= ARM_AXIS_COUNT) return false;
    arm_axis_state_t *st = &s_ax[axis];
    arm_servo_t *sv = &s_srv[axis];
    // 校准闸门：同 servo_begin。连续速度模式同样依赖可信零点做软限位每拍判。
    // 静默返回（本函数在视觉闭环里每拍调用，不能打印）。
    if (!s_calibrated) return false;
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
        sv->start_ms = sv->progress_ms = sv->pos_ms = now;
        s_feedback_ms[axis].store(now);
        sv->pos_ref = st->pos;
        sv->pos_start = sv->pos_lo = sv->pos_hi = st->pos;
        sv->cmd_rpm = 0;
        st->moving = true;
    }
    sv->cmd_mm_s = mm_s;
    sv->cmd_vel_ms = now;

    // ② 软限位：**方向感知**——只拦"继续往限位外走"，往回收永远放行。
    //    这条不能写成"越界就全拦"：轴撞在硬端上时全拦会让它永远出不来，
    //    上层状态机就死锁了（2026-10-09 实机：LIFT 停在 -276，RANGE 段卡死）。
    if (mm_s > 0.0f && st->pos >= st->max_pulses - ARM_SERVO_VEL_MARGIN_C2) {
        mm_s = 0.0f;
    } else if (mm_s < 0.0f && st->pos <= st->min_pulses + ARM_SERVO_VEL_MARGIN_C2) {
        mm_s = 0.0f;
    }
    const int32_t v = (int32_t)(mm_s * per_mm);
    const int32_t rpm = (v == 0) ? 0 : servo_rpm_of(v);
    if (rpm != sv->cmd_rpm) {
        if(!servo_send(st,rpm)) {
            servo_finish((int)axis,true,"速度命令TX失败");return false;
        }
        sv->cmd_rpm = rpm;
    }
    return true;
}

// 退出连续速度模式（停车）。视觉闭环收尾必须调，别指望 TTL 兜。
void arm_servo_release(arm_axis_t axis) {
    if (axis < 0 || axis >= ARM_AXIS_COUNT) return;
    arm_servo_t *sv = &s_srv[axis];
    if (!sv->vel_mode) return;
    sv->active = false;
    sv->vel_mode = false;
    sv->cmd_rpm = 0;
    sv->cmd_mm_s = 0.0f;
    s_ax[axis].moving = false;
    servo_send(&s_ax[axis], 0);
}

bool arm_servo_velocity_active(arm_axis_t axis) {
    if (axis < 0 || axis >= ARM_AXIS_COUNT) return false;
    return s_srv[axis].active && s_srv[axis].vel_mode;
}

void servo_abort(int i) {
    if (!s_srv[i].active) return;
    servo_finish(i, false, "");
}

// 位置回读事件 → 闭环新鲜度（由 arm_handle_zdt_event 调用）
void servo_note_pos(arm_axis_state_t *st) {
    const int i = (int)(st - s_ax);
    if (i >= 0 && i < ARM_AXIS_COUNT) s_feedback_ms[i].store(millis());
}

// 50Hz 闭环：位置回读 → 梯形限速 → 下发转速。由 arm_tick 调用。
void arm_servo_tick(void) {
    static uint32_t last_ms = 0;
    service_pending_stops();
    const uint32_t now = millis();
    if (now - last_ms < ARM_SERVO_TICK_MS) return;
    last_ms = now;

    for (int i = 0; i < ARM_AXIS_COUNT; i++) {
        arm_servo_t *sv = &s_srv[i];
        if (!sv->active) continue;
        arm_axis_state_t *st = &s_ax[i];

        if(s_motor_fault[i].exchange(false)) {
            servo_finish(i,true,"电机故障位");continue;
        }
        zdt_read_position(st->addr);       // 闭环反馈（只在运动期加频）
        if (st->pos < sv->pos_lo) sv->pos_lo = st->pos;
        if (st->pos > sv->pos_hi) sv->pos_hi = st->pos;

        // 公共兜底 ①：位置回读失联（两种模式都要）
        const uint32_t feedback_ms=s_feedback_ms[i].load();
        const uint32_t feedback_age=arm_feedback_age_ms(millis(),feedback_ms);
        if (feedback_age > ARM_SERVO_FB_TIMEOUT_MS) {
            servo_finish(i, true, "位置回读失联"); // 先发两轴停止，再诊断
            continue;
        }
        // 公共兜底 ②：软限位每拍判（带允许越界带，见 config/manip.h）
        if (st->pos < st->min_pulses - ARM_SERVO_LIMIT_SLACK_C2 ||
            st->pos > st->max_pulses + ARM_SERVO_LIMIT_SLACK_C2) {
            servo_finish(i, true, "越软限位");
            continue;
        }
        // 公共兜底 ③：无进展（顶住/堵转）。
        // ⚠ 只在**本拍确实给了非零速度**时判：连续速度模式下速度给 0 本来就不该
        //   有位移，拿"没动"当堵转是误报（2026-10-09 实机：正常工作的 EXT 被
        //   误判停车，报 [A!] 长时间无进展）。
        if (sv->cmd_rpm != 0) {
            if (labs(st->pos - sv->pos_ref) > ARM_SERVO_PROGRESS_C2) {
                sv->pos_ref = st->pos;
                sv->progress_ms = now;
            } else if (now - sv->progress_ms > ARM_SERVO_STALL_MS) {
                servo_finish(i, true, "长时间无进展（顶住/堵转？）");
                continue;
            }
        } else {
            sv->pos_ref = st->pos;      // 没给速度：把基准跟上，别攒出假停滞
            sv->progress_ms = now;
        }

        // ── 连续速度模式：速度由调用方给，本层只做保护 ──────────────
        // 连续速度由调用方控制；累计运行时间不作为故障依据。
        if (sv->vel_mode) {
            // 命令新鲜度：调用方停更 ⇒ 自动停车（不判故障：这是正常收尾/间隔，
            // 但绝不能一直冲）
            if (now - sv->cmd_vel_ms > ARM_SERVO_VEL_TTL_MS) {
                sv->active = false;
                sv->vel_mode = false;
                sv->cmd_rpm = 0;
                sv->cmd_mm_s = 0.0f;
                st->moving = false;
                servo_send(st, 0);
                continue;
            }
            // 逼近软限位：强制 0（调用方给的方向可能还在往外）
            if (sv->cmd_rpm != 0) {
                const bool outward =
                    (sv->cmd_rpm > 0)
                        ? (st->pos >= st->max_pulses - ARM_SERVO_VEL_MARGIN_C2)
                        : (st->pos <= st->min_pulses + ARM_SERVO_VEL_MARGIN_C2);
                if (outward) {
                    servo_send(st, 0);
                    sv->cmd_rpm = 0;
                    sv->cmd_mm_s = 0.0f;
                }
            }
            continue;
        }

        // ── 目标位置模式 ────────────────────────────────────────────
        const int32_t err = sv->target - st->pos;
        const int32_t aerr = labs(err);
        int32_t v = 0;
        if (aerr > ARM_SERVO_DEAD_COUNTS) {
            float remain = (float)(aerr - ARM_SERVO_DEAD_COUNTS -
                                   ARM_SERVO_STOP_MARGIN_C2);
            if (remain < 0.0f) remain = 0.0f;
            const int32_t v_dec =
                (int32_t)sqrtf(2.0f * ARM_SERVO_DECEL_C2 * remain);
            const int32_t v_cap = (int32_t)((float)sv->rpm_max * 1092.27f);
            v = (v_dec < v_cap) ? v_dec : v_cap;
            if (v < ARM_SERVO_VMIN_C2) v = ARM_SERVO_VMIN_C2;
            if (err < 0) v = -v;
        }
        if (v == 0) {
            servo_finish(i, false, "");    // 进死区：停车 + 报告到位
            continue;
        }
        const int32_t rpm = servo_rpm_of(v);
        if (rpm != sv->cmd_rpm) {
            if(!servo_send(st,rpm)) {
                servo_finish(i,true,"速度命令TX失败");continue;
            }
            sv->cmd_rpm = rpm;
        }
    }
}
