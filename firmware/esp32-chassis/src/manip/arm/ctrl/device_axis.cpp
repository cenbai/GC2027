// ── device 轴级机制：停止补发 + 速度闭环 + 软限位/失联/无进展保护 ─────────
// 从旧 arm_axis.cpp 迁入，运动判据与常量一字未改。
//
// 本工程臂端两轴**只有速度模式**（2026-10-09 用户定案）。位置模式的问题是
//   "一条命令一个有限目标、到位前不能再动"，对视觉闭环等于把控制周期锁死在秒级。
// 代价由本层自己补上：
//   ① 目标位置由本层维护，每拍用 0x36 回读做闭环；
//   ② 软限位改成**每拍**判，越界立即停车；
//   ③ 位置回读失联 120ms 停车；④ 非零驱动无进展 ⇒ 停车；
//   ⑤ L1 心跳保护（ARM_HEARTBEAT_MS）兜住固件卡死。
// 限速同时是心跳兜底的最坏冲程上限（ARM_SERVO_VMAX_MM_S × 心跳周期）。

#include "manip/arm/ctrl/device_internal.h"
#include "manip/arm/ctrl/safe_geometry.h"   // ctrl 私有，同层可含：连续速度模式也要过几何包络

#include <Arduino.h>
#include "link/usb_tx.h"
#include <math.h>
#include <stdio.h>   // snprintf：只为 "到位" 行的遥测/拍均子串

#include "chassis_config.h"
#include "devices/servo/servo.h"

arm_servo_t s_srv[ARM_AXIS_COUNT];
std::atomic<uint32_t> s_feedback_ms[ARM_AXIS_COUNT];
std::atomic<uint32_t> s_stop_ack[ARM_AXIS_COUNT];
std::atomic<bool> s_motor_fault[ARM_AXIS_COUNT];
ArmStopPending s_stop[ARM_AXIS_COUNT];
// 本动作实际推进的闭环拍数。**只供 "到位" 行打印 tick 均值**，不参与任何判据、
// 不改变任何阈值/收尾条件；起点清零在 device_servo_begin / servo_velocity。
static uint32_t s_tick_n[ARM_AXIS_COUNT];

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
            LOG.printf("[A] %s 停止命令已ACK（非机械静止反馈）\n", s_ax[i].name);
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
                LOG.printf("[A] %s 停止未ACK但位置已静止 %ld（%lums 未变）⇒ 视为已停\n",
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
            LOG.printf("[A!] %s 待停：停止ACK未确认，持续补发（TX入队=%d）\n",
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
    if (!ok && signed_rpm == 0) device_request_stop(i);
    return ok;
}

// 闭环收尾：清 active/vel 标志，按需停轴并打印轨迹摘要（起点/区间/残差/反馈龄）。
// kind：fault=true 时的锁存类别。**必须区分瞬态通信失败与真机械故障**——
// 过去一律写死 fail=true，于是"一次 BUS_OFF"与"真堵转"共用同一条不可恢复的锁存，
// 只能靠顶硬限位重新校准或整机复位才能解（2026-10-21 实机缺陷）。
static void servo_finish(int i, bool fault, const char *why, arm_fault_kind_t kind) {
    arm_axis_state_t *st = &s_ax[i];
    arm_servo_t *sv = &s_srv[i];
    sv->active = false;
    sv->vel_mode = false;
    sv->pos_mode = false;
    sv->cmd_rpm = 0;
    sv->cmd_mm_s = 0.0f;
    st->moving = false;
    if (fault) device_fault_latch(i, kind, why);
    if (fault) {
        device_request_stop(i);
        // 另一轴先停再打印，不等视觉下一拍或日志输出。
        for (int j = 0; j < ARM_AXIS_COUNT; ++j)
            if (j != i && s_srv[j].active) device_stop_axis_internal((arm_axis_t)j);
    } else if (!device_servo_send(st, 0)) {
        // 零速帧都发不出去 ⇒ 只能是链路问题（瞬态），按软类记。
        device_fault_latch(i, ARM_FAULT_SOFT_TX, "零速命令TX失败");
        for (int j = 0; j < ARM_AXIS_COUNT; ++j)
            if (j != i && s_srv[j].active) device_stop_axis_internal((arm_axis_t)j);
    }
    const long err = (long)(sv->target - st->pos);
    // ── 诊断字段：只**打印**，不参与任何判据、不新增任何 CAN 请求 ──────────
    // 拍均 = 本动作实际耗时 ÷ 本动作实际推进的闭环拍数。它直接回答"闭环是不是
    // 被主循环拖住"：名义 ARM_SERVO_TICK_MS=20ms，实测一旦明显大于 20 就说明
    // 每拍的等待时间才是速度损失的来源，而不是电机转不动。
    // 遥测转速取 st->telem_rpm（0x3A/0x35 的缓存，见 device.cpp）。缓存可能来自
    // 上一次回零/上一动作，因此**必须同时打印龄期**，否则旧值会被误读成本次实测。
    const uint32_t now_ms = millis();
    const unsigned long elapsed_ms = (unsigned long)(now_ms - sv->start_ms);
    const unsigned long tick_avg_ms =
        (s_tick_n[i] != 0) ? (elapsed_ms / (unsigned long)s_tick_n[i]) : 0UL;
    char telem[40];
    if (st->telem_valid && st->telem_ms != 0) {
        snprintf(telem, sizeof(telem), "%urpm/龄%lums", (unsigned)st->telem_rpm,
                 (unsigned long)(now_ms - st->telem_ms));
    } else {
        snprintf(telem, sizeof(telem), "无");
    }
    if (fault || st->fail) {
        LOG.printf("[A!] %s 速度闭环停车：%s（起点=%ld 终点=%ld 区间[%ld,%ld] "
                      "目标=%ld 残差=%ld %lums 反馈龄=%lums）\n",
                      st->name, fault ? why : "零速TX失败", (long)sv->pos_start, (long)st->pos,
                      (long)sv->pos_lo, (long)sv->pos_hi, (long)sv->target, err,
                      elapsed_ms,
                      (unsigned long)device_feedback_age_ms(millis(), s_feedback_ms[i].load()));
    } else {
        LOG.printf("[A] %s 到位 %ld（残差 %ld counts，%lums，拍 %lu 均 %lums，实测转速 %s）\n",
                      st->name, (long)st->pos, err, elapsed_ms,
                      (unsigned long)s_tick_n[i], tick_avg_ms, telem);
    }
}

// ── 下发预检（速度模式与位置模式**共用同一份**）──────────────────────
// 为什么抽出来：阶段 0 要 A/B 对比"如何逼近目标"，被比较的必须是且仅是逼近层。
// 若两个入口各写一份预检，判据迟早漂移，那时测出来的差异分不清是逼近方式还是
// 判据差异。返回值 true = 通过。
static bool servo_precheck(arm_axis_t axis, int32_t target, arm_axis_state_t *st,
                           arm_servo_t *sv, bool *in_deadzone) {
    // 校准闸门：校准之前 st->pos 只是编码器原始读数（置零还没执行），
    // 而 min/max_counts 是**相对校准零点**定义的常量。拿无意义的读数去比这组限位
    // ⇒ 限位判据完全失效 ⇒ 臂可能被开过真实机械极限，顶死堵转=大电流。
    // （实测事故：复位后发收缩 30mm 被接受并执行，仅因原始读数恰好落在区间内。）
    if (!s_calibrated || s_released) {
        LOG.printf("[A!] %s 运动拒绝：未校准或维护态失能\n", st->name);
        return false;
    }
    if (!st->present) {
        LOG.printf("[A!] %s 离线，运动命令拒绝\n", st->name);
        return false;
    }
    if (s_stop[axis].pending) {
        LOG.printf("[A!] %s 拒绝新运动：停止未确认\n", st->name);
        return false;
    }
    if (sv->active) {
        LOG.printf("[A!] %s 动作进行中，新命令拒绝\n", st->name);
        return false;
    }
    // 越限【拒绝】不钳位：钳位会让轴真的走到边界（见 docs/机械臂模块设计.md §5.4）
    // 台架实测（device_set_soft_limit_bypass）整段旁路：允许开到机械极限。
    if (!device_soft_limit_bypassed() &&
        (target < st->min_counts || target > st->max_counts)) {
        LOG.printf("[A!] %s 目标 %ld counts 越软限位[%ld,%ld]，拒绝\n",
                      st->name, (long)target, (long)st->min_counts, (long)st->max_counts);
        return false;
    }
    // 转臂角不足时的大行程下降：夹爪在底盘正上方，必须先转臂再下降（用户 2026-10-11）。
    // 放在这里而不是调用方：这是机械几何约束，任何入口都绕不过去。
    if (!device_soft_limit_bypassed() &&
        axis == ARM_AXIS_LIFT && target > ARM_LIFT_PSI_GUARD_COUNTS) {
        const float psi = servo_get_deg(SERVO_ARM_ROTATE);
        if (!isfinite(psi) || psi < ARM_LIFT_PSI_GUARD_DEG) {
            LOG.printf("[A!] %s 下降拒绝：转臂当前 %.1f°<%.0f°，夹爪在底盘上方，"
                          "先转臂再下降（目标 %ld counts）\n",
                          st->name, (double)psi, (double)ARM_LIFT_PSI_GUARD_DEG, (long)target);
            return false;
        }
    }
    // ── 故障锁存：唯一自动清除点（原本这里只写 st->fail = false，是死代码）──
    // 过去这一行"新命令清除故障锁存"位于所有闸门之后，而 dev_check_base 在任何
    // 入口都会先因 fail 返回 ARM_SAFE_AXIS_FAULT ⇒ 本行永远到不了（2026-10-21 实机）。
    // 现在：① 硬类到这里直接拒绝（不再"先清后跑"，避免把真堵转当可重试）；
    //       ② 软类必须通过恢复网判据（只许离开硬端的方向、首条 ≤2mm、限速）才清；
    //       ③ 清了立刻进入恢复网，直到该轴正常到位一次才恢复常规转速。
    // device_recovery_window_ok 同时负责三种形态：无锁存且不在恢复网 → 直接放行；
    // 有锁存（探路）/恢复网中 → 只放行"离开硬端 + 限幅"的那一条；硬类 → 一律拒。
    if (!device_recovery_window_ok(axis, target)) return false;
    if (st->fail) device_fault_clear_soft((int)axis, "0x26/ctrl 恢复动作");
    st->target = target;
    // 死区由调用方处理：两个入口对"已经在位"的收尾动作相同，但打印口径不同。
    *in_deadzone = (labs(target - st->pos) <= ARM_SERVO_DEAD_COUNTS);
    return true;
}

// 死区内收尾：只补一条零速。
// ⚠ **不**结束恢复网：死区内等于没动，两条命令之间没有"走过一段行程"的证据。
//   恢复网必须由 tick 里的正常到位解除（见 device_servo_tick）。
static bool servo_begin_noop(arm_axis_t axis, arm_axis_state_t *st) {
    if (!device_servo_send(st, 0)) {
        device_fault_latch((int)axis, ARM_FAULT_SOFT_TX, "零速命令TX失败");
        return false;
    }
    return true;
}

// 启动一条速度模式运动（mm 层的唯一落点）。软限位/离线/在动都在 servo_precheck 判。
bool device_servo_begin(arm_axis_t axis, int32_t target, uint16_t rpm,
                        uint8_t hold_ticks_need) {
    if (axis < 0 || axis >= ARM_AXIS_COUNT) return false;
    arm_axis_state_t *st = &s_ax[axis];
    arm_servo_t *sv = &s_srv[axis];
    bool in_deadzone = false;
    if (!servo_precheck(axis, target, st, sv, &in_deadzone)) return false;
    const int32_t err = target - st->pos;
    if (in_deadzone) return servo_begin_noop(axis, st);
    // 限速＝min(调用方 rpm, 安全上限)。安全上限按各轴 counts/mm 折算，
    // 保证两轴的实际线速度一致（两轴导程差 3 倍）。
    const float per_mm = (axis == ARM_AXIS_LIFT) ? ARM_LIFT_COUNTS_PER_MM
                                                 : ARM_EXTEND_COUNTS_PER_MM;
    const int32_t vmax = (int32_t)(ARM_SERVO_VMAX_MM_S * per_mm);
    uint16_t cap = (uint16_t)servo_rpm_of(vmax);
    if (cap == 0) cap = 1;
    sv->rpm_max = (rpm != 0 && rpm < cap) ? rpm : cap;
    // 恢复网限速只降不升：软类锁存刚被清除后的首批动作必须慢，直到正常到位一次。
    const uint16_t rec_cap = device_recovery_rpm_cap((int)axis);
    if (rec_cap != 0 && rec_cap < sv->rpm_max) sv->rpm_max = rec_cap;
    sv->active = true;
    sv->target = target;
    sv->start_ms = sv->progress_ms = sv->pos_ms = millis();
    s_feedback_ms[axis].store(sv->pos_ms);
    sv->pos_ref = st->pos;
    sv->pos_start = sv->pos_lo = sv->pos_hi = st->pos;
    sv->cmd_rpm = 0;
    // 本条运动的停稳证据长度：默认满拍（与分级前完全一致），过渡步由调用方给短拍。
    // 只允许缩短、不允许超过满拍；0/越界一律回落到满拍（宁可贵 240ms，
    // 也不能把要不要停稳证据判轻）。档位口径在 manip/arm/arm_settle.h。
    if (hold_ticks_need == 0 || hold_ticks_need > ARM_SERVO_HOLD_TICKS) {
        hold_ticks_need = ARM_SERVO_HOLD_TICKS;
    }
    sv->hold_need = hold_ticks_need;
    sv->hold_ticks = 0;
    s_tick_n[axis] = 0;
    st->moving = true;
    LOG.printf("[A] %s 速度闭环 -> %ld counts（当前 %ld，限速 %u rpm，零速保持 %u 拍）\n",
                  st->name, (long)target, (long)st->pos, (unsigned)sv->rpm_max,
                  (unsigned)sv->hold_need);
    return true;
}

// ── 位置模式下发（0xFD）——阶段 0 A/B 测量专用，**不是生产路径** ──────────
// 被比较的只有"如何逼近目标"这一层：上面的 servo_precheck 逐条相同（校准/离线/
// 停止未确认/在动/软限位/ψ-guard/故障锁存/恢复网），tick 里的四类兜底也相同
// （电机故障位/回读失联/软限位/无进展）。差异在于：
//   速度模式：本层每 20ms 用 0x36 回读重算梯形速度，进死区后零速保持 N 拍收尾。
//   位置模式：目标脉冲交给电机内部梯形规划器，本层只回读位置等它停。
// ⇒ 位置模式若更快，省下的就是"每拍重算 + 爬行段 + 零速保持"这三项的开销。
// hold_ticks_need 与速度模式同义（档位口径见 manip/arm/arm_settle.h）：
// 过渡步用短拍、终端位姿用满拍。位置模式同样必须支持，否则 chain 里
// CHAIN_STEP_LIFT 的 ARM_SETTLE_TRANSIT 步会被迫等满 8 拍，收益凭空缩水。
bool device_servo_begin_pos(arm_axis_t axis, int32_t target, uint16_t rpm,
                            uint8_t hold_ticks_need) {
    if (axis < 0 || axis >= ARM_AXIS_COUNT) return false;
    arm_axis_state_t *st = &s_ax[axis];
    arm_servo_t *sv = &s_srv[axis];
    // ⚠ 转速必须与速度模式**同口径**，否则 A/B 比的是限速而不是逼近方式。
    //   速度模式的入口 device_lower_to_mm 固定传 ARM_MOVE_RPM，再经
    //   servo_rpm_of(VMAX×counts/mm) 得上限 182rpm 取 min ⇒ 实际 182rpm。
    //   本入口因此也传 ARM_MOVE_RPM，两个路径的 sv->rpm_max 必然相同。
    if (rpm == 0) rpm = ARM_MOVE_RPM;
    bool in_deadzone = false;
    if (!servo_precheck(axis, target, st, sv, &in_deadzone)) return false;
    if (in_deadzone) return servo_begin_noop(axis, st);

    // 限速口径与速度模式完全一致（含恢复网只降不升），否则比的是限速不是逼近方式。
    const float per_mm = (axis == ARM_AXIS_LIFT) ? ARM_LIFT_COUNTS_PER_MM
                                                 : ARM_EXTEND_COUNTS_PER_MM;
    const int32_t vmax = (int32_t)(ARM_SERVO_VMAX_MM_S * per_mm);
    uint16_t cap = (uint16_t)servo_rpm_of(vmax);
    if (cap == 0) cap = 1;
    sv->rpm_max = (rpm != 0 && rpm < cap) ? rpm : cap;
    const uint16_t rec_cap = device_recovery_rpm_cap((int)axis);
    if (rec_cap != 0 && rec_cap < sv->rpm_max) sv->rpm_max = rec_cap;

    // ⚠ 单位换算（只在 device 族内部出现）：编码器计数 → 0xFD 命令脉冲。
    //   两者差 ZDT_COUNTS_PER_CMD_PULSE = 20.48 倍（65536/圈 对 3200/圈）。
    //   混用会把行程放大/缩小一个量级，这是本文件族历史上出过的事故类型。
    const int32_t delta_counts = target - st->pos;
    const int32_t pulses = (int32_t)lroundf((float)delta_counts / ZDT_COUNTS_PER_CMD_PULSE);
    if (pulses == 0) {
        // 折算后不足一个命令脉冲 ⇒ 电机侧不会有任何动作，按到位收尾。
        return servo_begin_noop(axis, st);
    }

    sv->active     = true;
    sv->pos_mode   = true;          // tick 见到它就不再做梯形限速
    sv->vel_mode   = false;
    sv->target     = target;
    sv->start_ms = sv->progress_ms = sv->pos_ms = millis();
    s_feedback_ms[axis].store(sv->pos_ms);
    sv->pos_ref    = st->pos;
    sv->pos_start  = sv->pos_lo = sv->pos_hi = st->pos;
    sv->cmd_rpm    = 0;
    sv->hold_ticks = 0;
    // 与速度模式相同的钳位规则：0/越界回落到满拍（宁可贵 160ms，也不把停稳证据判轻）。
    if (hold_ticks_need == 0 || hold_ticks_need > ARM_SERVO_HOLD_TICKS) {
        hold_ticks_need = ARM_SERVO_HOLD_TICKS;
    }
    sv->hold_need  = hold_ticks_need;

    // 0xFD 位置命令。方向由脉冲符号给出，与速度模式"sign→CW/CCW"同一口径。
    //
    // ⚠ 这里的 acc / rel 是**测量通道**，不是新增语义：
    //   rpm ≥ 0x100 时按位段解码 bit[11:8]=acc、bit[13:12]=rel、低 8 位=vel。
    //   为什么必须能改 rel：手册（zdt-motor 技能 §位置模式控制）只定义
    //     "rel: 0=绝对位置, 1=相对运动"，而本工程枚举另有 RELATIVE_CURRENT=2。
    //   实测 rel=2 时耗时恒 1403ms、且 acc 从 0 扫到 255（10 档）完全不起作用
    //   ⇒ 强烈提示 rel=2 是**未定义值**、电机退回保守内部规划。
    //   在排除这一点之前，任何"位置模式更慢"的结论都不成立。
    //   生产路径（rpm < 0x100）行为不变：acc=ARM_MOVE_ACCEL、rel=RELATIVE_CURRENT。
    // ⚠ 加速度档必须用与速度模式**同一个常量** ARM_SERVO_ACCEL（=0 直接启动，
    //   速度曲线由电机按自身能力爬坡）。早先误用了 ARM_MOVE_ACCEL=5（最缓档），
    //   于是"位置模式慢一倍"里混进了加速度档差异，那组对比无效、已作废。
    //
    // ⚠⚠ 这里**不允许**再出现任何"用 rpm 高字节携带调试参数"的旁路。
    //   实测事故（2026-10-21）：这种旁路把 chain 正常传入的 ARM_MOVE_RPM=300
    //   （0x012C）误当成编码值，解出 acc=1 / rel=0（绝对位置）/ vel=44，
    //   于是 LIFT 走了错误的绝对目标，整轮从 47.87s 变成 77.7s。
    //   需要试参数就改常量重烧，不要在运动路径上加隐式语义。
    if (!zdt_set_position(st->addr, pulses, sv->rpm_max, (uint8_t)ARM_SERVO_ACCEL,
                          ZDT_POSITION_RELATIVE_CURRENT, false)) {
        sv->active = false;
        sv->pos_mode = false;
        device_fault_latch((int)axis, ARM_FAULT_SOFT_TX, "位置命令TX失败");
        return false;
    }
    st->moving = true;
    s_tick_n[axis] = 0;
    LOG.printf("[A] %s 位置模式 -> %ld counts（当前 %ld，%ld 脉冲，%u rpm，%u 拍）\n",
                  st->name, (long)target, (long)st->pos, (long)pulses,
                  (unsigned)sv->rpm_max, (unsigned)sv->hold_need);
    return true;
}

// ── 连续速度模式（视觉闭环专用）────────────────────────────────
// 与 device_servo_begin 的区别：**没有目标位置**，速度由调用方按视觉误差每帧重算。
// 安全由四件事兜住，一件都不能省：命令新鲜度 TTL、软限位每拍判+停止余量、
// 位置回读失联、无进展。
static bool servo_velocity(arm_axis_t axis, float mm_s) {
    if (axis < 0 || axis >= ARM_AXIS_COUNT) return false;
    arm_axis_state_t *st = &s_ax[axis];
    arm_servo_t *sv = &s_srv[axis];
    // 校准闸门：同 device_servo_begin。静默返回（视觉闭环每拍调用，不能打印）。
    if (!s_calibrated || s_released || !isfinite(mm_s)) return false;
    if (!st->present || s_stop[axis].pending) return false;
    // 故障锁存：连续速度模式没有目标位置，恢复网的三条判据（方向/行程/限速）
    // 全部无从判定 ⇒ 软类与硬类都拒绝。要退出故障位请走 0x26（有明确目标）。
    if (st->fail) return false;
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
        s_tick_n[axis] = 0;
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
    // 速度模式不走恢复网，但仍受其限速（万一该轴刚从软类锁存里恢复）。
    const uint16_t rec_cap_v = device_recovery_rpm_cap((int)axis);
    if (rec_cap_v != 0) {
        const float rec_mm_s = (float)rec_cap_v * 1092.0f / per_mm;
        if (mm_s > rec_mm_s) mm_s = rec_mm_s;
        if (mm_s < -rec_mm_s) mm_s = -rec_mm_s;
    }
    // ── 几何包络的**速率门**（连续速度模式的唯一几何约束）────────────────
    // 为什么必须有：连续速度模式过去只有 TTL/软限位/失联/无进展四道保护，没有
    //   任何几何判据（绝对运动走 device_check_pose，速度模式绕不到那里）。
    //   2026-10-21 实机即由此卡死：ψ=128.80° 包络 56.20mm，而视觉闭环沿连续
    //   速度把收回读数推到 98.53mm（lower=144.65mm > 72mm，包络适用）⇒ 超出
    //   42.33mm，末端压进底盘投影区，堵转 900ms 后锁成硬类故障。
    // 为什么不做"超包络就禁方向/禁运动"：实测正常对中**本身就长在包络外**——
    //   自洽的 DONE/FAIL 位姿样本 256 条全在包络外（余量 +21.49~+32.36mm），
    //   117 次成功收敛里有 110 次（94.0%）含"已超包络且继续加深"的速度指令。
    //   ⇒ 一刀禁方向等于判死对中，禁运动等于判死整轮。
    // 只按"违规量是否还在增长"限速，且严格是**每拍重算的纯谓词**：
    //   读当前位姿 + 本条指令方向，无历史、无累计、无"试过了就放行"的状态位；
    //   任一拍不满足（方向在减小违规量 / 本就不在包络外）就按原速放行，
    //   不会被上一拍的限速拖住。限速值复用恢复网同一档 15mm/s
    //   （device_recovery_limit_rpm），不新增任何阈值。
    // 不随 0x2B 台架旁路放开：旁路旁的是软限位（同 device_servo_tick 的
    //   device_soft_limit_bypassed 用法），恢复网限速在速度通道里本来也不受它影响
    //   （见 device_servo_begin 的 rec_cap），这里保持同一口径。
    if (axis == ARM_AXIS_EXTEND) {
        const float lower_mm = (float)s_ax[ARM_AXIS_LIFT].pos / ARM_LIFT_COUNTS_PER_MM;
        // 包络只在臂已降到可能撞底盘的高度才适用（同 safe_geometry_check_pose 口径）
        if (lower_mm > ARM_SAFE_ENVELOPE_MIN_DEPTH_MM) {
            const float deg = device_rotate_command_deg();
            const float cur_mm = (float)st->pos / per_mm;
            const float env_mm = safe_geometry_envelope_mm(deg);
            // mm_s > 0 ⇒ 收回读数增大 ⇒ 末端更靠近转轴 ⇒ 违规量（cur - env）变大
            // （未测角段 env_mm <= 0 没有实测包络：不在此发明限速政策，该段仍由
            //   ψ-guard/深度上限与绝对运动的 device_check_pose 兜住，行为不变。）
            if (mm_s > 0.0f && env_mm > 0.0f && cur_mm > env_mm) {
                const uint16_t lim_rpm = device_recovery_limit_rpm((int)axis);
                const float lim_mm_s = (float)lim_rpm * 1092.0f / per_mm;
                if (mm_s > lim_mm_s) mm_s = lim_mm_s;
            }
        }
    }
    const int32_t v = (int32_t)(mm_s * per_mm);
    const int32_t rpm = (v == 0) ? 0 : servo_rpm_of(v);
    if (rpm != sv->cmd_rpm) {
        if (!device_servo_send(st, rpm)) {
            servo_finish((int)axis, true, "速度命令TX失败", ARM_FAULT_SOFT_TX);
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
    sv->pos_mode = false;
    sv->cmd_rpm = 0;
    sv->cmd_mm_s = 0.0f;
    s_ax[axis].moving = false;
    device_servo_send(&s_ax[axis], 0);
}

void device_release_lower_velocity(void)   { servo_release_velocity(ARM_AXIS_LIFT); }
void device_release_retract_velocity(void) { servo_release_velocity(ARM_AXIS_EXTEND); }

void device_servo_abort(int i) {
    if (!s_srv[i].active) return;
    servo_finish(i, false, "", ARM_FAULT_NONE);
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
        s_tick_n[i]++;                  // 只计数（含 vel 模式），不参与判据
        arm_axis_state_t *st = &s_ax[i];

        if (s_motor_fault[i].exchange(false)) {
            // 电机自己报的 0x08/0x80（堵转保护/过流过温）属硬类：有电气证据，只能人工清。
            servo_finish(i, true, "电机故障位", ARM_FAULT_HARD_MOTOR);
            continue;
        }
        zdt_read_position(st->addr);       // 闭环反馈（只在运动期加频）
        if (st->pos < sv->pos_lo) sv->pos_lo = st->pos;
        if (st->pos > sv->pos_hi) sv->pos_hi = st->pos;

        // 公共兜底 ①：位置回读失联（两种模式都要）
        const uint32_t feedback_age =
            device_feedback_age_ms(millis(), s_feedback_ms[i].load());
        if (feedback_age > ARM_SERVO_FB_TIMEOUT_MS) {
            // 只是"一段时间没收到 0x36 应答" ⇒ 瞬态（BUS_OFF/丢帧/总线被挤），软类。
            servo_finish(i, true, "位置回读失联", ARM_FAULT_SOFT_FB);
            continue;
        }
        // 公共兜底 ②：软限位每拍判（带允许越界带，见 config/manip.h）
        // 台架实测可旁路（否则永远到不了机械极限）。
        if (!device_soft_limit_bypassed() &&
            (st->pos < st->min_counts - ARM_SERVO_LIMIT_SLACK_C2 ||
             st->pos > st->max_counts + ARM_SERVO_LIMIT_SLACK_C2)) {
            servo_finish(i, true, "越软限位", ARM_FAULT_HARD_LIMIT);
            continue;
        }
        // 公共兜底 ③：无进展（顶住/堵转）。
        // 只在**本拍确实给了非零速度**时判：连续速度模式下速度给 0 本来就不该有位移，
        // 拿"没动"当堵转是误报（实机曾把正常工作的 EXT 误判停车）。
        if (sv->cmd_rpm != 0) {
            if (labs(st->pos - sv->pos_ref) > ARM_SERVO_PROGRESS_C2) {
                sv->pos_ref = st->pos;
                sv->progress_ms = now;
            } else if (now - sv->progress_ms > ARM_SERVO_STALL_MS) {
                servo_finish(i, true, "长时间无进展（顶住/堵转？）", ARM_FAULT_HARD_STALL);
                continue;
            }
        } else {
            sv->pos_ref = st->pos;      // 没给速度：把基准跟上，别攒出假停滞
            sv->progress_ms = now;
        }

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

        // ── 位置模式（0xFD）：目标已交给电机内部规划器，本层只等它停 ──────
        // 上面四类兜底（电机故障位/回读失联/软限位/无进展）**一条都没跳过**，
        // 因为它们在进入本分支之前就已逐拍执行。这里只做"是否到位"的判定：
        // 不进死区就继续等（不重算任何速度、不介入电机自己的规划）。
        if (sv->pos_mode) {
            const int32_t perr = sv->target - st->pos;
            // ── 位置模式的"无进展"是真的无进展：电机已停但目标没到 ────────
            // 公共兜底③在位置模式下被 cmd_rpm==0 挡掉（它只在给了非零速度时判），
            // 而位置模式本层从不给速度 ⇒ 那条判据形同不存在。
            //
            // ⚠ 这是实测抓到的真实缺陷（2026-10-21）：曾用 rel=1（手册语义=绝对位置）
            //   却传相对脉冲，电机停在 33132 而固件目标 83337，perr 永远不缩小，
            //   于是 sv->active 永久为真、轴报 busy 永不落，只能 0x02 STOP 解。
            //   判据：位置连续 ARM_SERVO_STALL_MS 拍不动，且仍未进死区 ⇒ 硬类。
            if (labs(st->pos - sv->hold_pos) > ARM_SERVO_PROGRESS_C2) {
                sv->hold_pos = st->pos;
                sv->progress_ms = now;
            } else if (now - sv->progress_ms > ARM_SERVO_STALL_MS) {
                // 已进死区且停稳 ⇒ 正常到位；否则是电机停了但没走到目标（硬类）。
                if (labs(perr) <= ARM_SERVO_DEAD_COUNTS) {
                    servo_finish(i, false, "", ARM_FAULT_NONE);
                    device_recovery_done(i);
                } else {
                    servo_finish(i, true, "位置模式下电机停住但未到目标", ARM_FAULT_HARD_STALL);
                }
                continue;
            }
            // 到达判据与速度模式**同一口径**：进死区 + 连续 N 拍位置稳定。
            // N 用满拍 ARM_SERVO_HOLD_TICKS，与速度模式默认值一致（公平比较）。
            if (labs(perr) <= ARM_SERVO_DEAD_COUNTS) {
                if (++sv->hold_ticks < sv->hold_need) continue;
                servo_finish(i, false, "", ARM_FAULT_NONE);
                device_recovery_done(i);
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
            // 先零速保持本条运动的拍数（满拍 ARM_SERVO_HOLD_TICKS，或过渡步的
            // ARM_SERVO_HOLD_TICKS_TRANSIT，档位见 arm_settle.h），位置稳定才报到位；
            // 期间若还在明显滑动，就继续闭环纠正（超容差则重新给速度）。
            if (sv->cmd_rpm != 0) {
                if (!device_servo_send(st, 0)) {
                    servo_finish(i, true, "零速命令TX失败", ARM_FAULT_SOFT_TX);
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
            if (++sv->hold_ticks < sv->hold_need) continue;
            servo_finish(i, false, "", ARM_FAULT_NONE);   // 真停稳：报告到位
            // 正常到位 ⇒ 若该轴处于恢复网（软类锁存已自动清），在此解除限速。
            // 为什么以"到位"为解除判据而不是计次/计时：它证明该轴真的按命令走完了
            // 一段受控行程，是"链路已恢复"的直接证据，不是容忍度。
            // 只在目标位置模式的到位点解除：中止/连续速度收尾都不能算健康证据。
            device_recovery_done(i);
            continue;
        }
        const int32_t rpm = servo_rpm_of(v);
        if (rpm != sv->cmd_rpm) {
            if (!device_servo_send(st, rpm)) {
                servo_finish(i, true, "速度命令TX失败", ARM_FAULT_SOFT_TX);
                continue;
            }
            sv->cmd_rpm = rpm;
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
    s_srv[axis].pos_mode = false;
    s_srv[axis].cmd_mm_s = 0;
    return device_request_stop((int)axis);
}

bool device_stop_all(void) {
    for (int i = 0; i < ARM_AXIS_COUNT; i++) device_stop_axis_internal((arm_axis_t)i);
    return true;
}
