// ── device：器件层核心（状态、初始化/巡检、事件路由、预检、只读快照）────────
// 职责：本文件放"器件状态 + 下发预检 + 器件只读面"；运动闭环在 device_axis.cpp /
//       device_motion.cpp，校准在 device_home.cpp，末端（夹爪/物料盘/舵机直控）在
//       device_effector.cpp。
// 单位：对外只有 mm / 度；counts、命令脉冲、rpm、脉宽一律在本层内部（换算在
//       device_internal.h 的 inline 函数里，全文件族唯一）。
// 依赖：zdt_motor（CAN 协议）、servo 驱动、safe_geometry（同层私有几何地图）、
//       config/manip.h（参数唯一来源）。
// 禁止：从这里反向依赖 ctrl/getring/task；禁止在预检里写"运行时安全网"。

#include "manip/arm/ctrl/device_internal.h"

#include <Arduino.h>
#include "link/usb_tx.h"
#include <math.h>
#include <stdio.h>   // snprintf：只用于日志摘要
#include <string.h>

#include "manip/arm/ctrl/safe_geometry.h"   // 几何安全地图（ctrl 私有，同层可含）

#include "chassis_config.h"              // 全部 ARM_*/SERVO_*/TRAY_* 宏
#include "devices/servo/servo.h"         // 四路舵机驱动
#include "chassis/StepMotor.h"           // 维护态恢复：重新使能四轮（广播失能会一起关掉）

// ── 台架实测：软限位全旁路（RAM 开关；复位即恢复默认）────────────────
// 用途：人工把机构开到机械极限做实测。只解除"软件限位"类判据；
// 未校准/维护态/离线等真实前置不受影响。
static bool s_limit_bypass = false;

bool device_set_soft_limit_bypass(bool on) {
    s_limit_bypass = on;
    LOG.printf("[A!] 软限位旁路(台架实测)=%s（RAM 开关，复位恢复默认；"
               "行程/转臂上限/时序约束/几何地图 %s）\n",
               on ? "ON" : "OFF", on ? "全部旁路" : "全部恢复");
    return true;
}

bool device_soft_limit_bypassed(void) { return s_limit_bypass; }

// ── 轴状态与全局标志 ────────────────────────────────────────────
arm_axis_state_t s_ax[ARM_AXIS_COUNT] = {
    { ARM_ZDT_ADDR_LIFT,   "LIFT", ARM_LIFT_MIN_PULSES,   ARM_LIFT_MAX_PULSES,
      0, 0, true, 0, false, 0, 0, false, 0 },
    { ARM_ZDT_ADDR_EXTEND, "EXT",  ARM_EXTEND_MIN_PULSES, ARM_EXTEND_MAX_PULSES,
      0, 0, true, 0, false, 0, 0, false, 0 },
};

bool s_calibrated = false;
bool s_released = false;
volatile bool s_soft_home_abort = false;
volatile bool s_calibrating = false;

static arm_axis_state_t *device_axis_of(zdt_addr_t addr) {
    for (int i = 0; i < ARM_AXIS_COUNT; i++) {
        if (s_ax[i].addr == addr) return &s_ax[i];
    }
    return NULL;
}

// ── 控制拍摘要的日志出口（控制拍写、命令任务打印）────────────────────
void device_flush_reports(void) {
    for (int i = 0; i < ARM_AXIS_COUNT; i++) {
        device_axis_report_t r;
        DEVICE_LOCK();
        if (!s_report[i].pending) { DEVICE_UNLOCK(); continue; }
        r = s_report[i];
        s_report[i].pending = false;
        DEVICE_UNLOCK();

        char telem[40];
        if (r.telem_valid) {
            snprintf(telem, sizeof(telem), "%urpm/龄%lums", (unsigned)r.telem_rpm,
                     (unsigned long)r.telem_age_ms);
        } else {
            snprintf(telem, sizeof(telem), "无");
        }
        if (r.abnormal) {
            LOG.printf("[A!] %s 速度闭环停车：%s（起点=%ld 终点=%ld 区间[%ld,%ld] "
                       "目标=%ld 残差=%ld %lums 反馈龄=%lums）\n",
                       s_ax[i].name, r.why ? r.why : "-", (long)r.pos_start, (long)r.pos,
                       (long)r.pos_lo, (long)r.pos_hi, (long)r.target, (long)r.err,
                       (unsigned long)r.elapsed_ms, (unsigned long)r.feedback_age_ms);
        } else {
            const unsigned long tick_avg_ms =
                r.tick_n != 0 ? (r.elapsed_ms / (unsigned long)r.tick_n) : 0UL;
            // 过程量：本条运动实测区间越过目标的最大量（过冲，counts）。残差只说明
            // "最后停在哪"，过冲说明"过程里冲了多远"——位置模式的减速在驱动器内部，
            // 只能靠这个量判它的跟踪稳不稳（PID 不归本层调，但必须看得见）。
            //   口径：按**目标相对起点**的方向取"越过目标的最大量"。连续速度模式的目标
            //   是占位值（等于起点），此时不适用，打印 "-"。
            int32_t over = -1;
            if (r.target > r.pos_start) {
                over = r.pos_hi - r.target;
            } else if (r.target < r.pos_start) {
                over = r.target - r.pos_lo;
            }
            if (over < 0 && over != -1) over = 0;
            char ovbuf[24];
            if (over < 0) snprintf(ovbuf, sizeof(ovbuf), "过冲 -");
            else snprintf(ovbuf, sizeof(ovbuf), "过冲 %ld counts", (long)over);
            LOG.printf("[A] %s 到位 %ld（残差 %ld counts，%s，%lums，拍 %lu 均 %lums，"
                       "实测转速 %s） t=%lums\n",
                       s_ax[i].name, (long)r.pos, (long)r.err, ovbuf,
                       (unsigned long)r.elapsed_ms,
                       (unsigned long)r.tick_n, tick_avg_ms, telem, (unsigned long)millis());
        }
    }
}

// ── 下发预检：器件安全 + 单轴范围 + 时序 + 几何地图（只判不发）────────
// ⚠ 深度/半径语义（读比较式前必读）：
//   · 升降 lower_mm：零点在上端定位块，数值增大 = 下降 = 离开零点。
//   · 伸缩 retract_mm：零点在伸长端机械限位，数值增大 = 缩回 = 离开零点；
//     地图包络是**上限**：retract_mm > Rm(ψ) 即末端进入底盘投影区。
//   · 转臂 rotate_cmd_deg 是命令角（该路无位置反馈）。
static bool dev_check_base(const arm_state_t *s, arm_safe_error_t *e) {
    if (!s) { if (e) *e = ARM_SAFE_BUSY; return false; }
    if (!s->calibrated) { if (e) *e = ARM_SAFE_NOT_CALIBRATED; return false; }
    if (s->released) { if (e) *e = ARM_SAFE_RELEASED; return false; }
    if (!s->lower_present || !s->retract_present) {
        if (e) *e = ARM_SAFE_AXIS_OFFLINE;
        return false;
    }
    return true;
}

bool device_check_lower(float lower_mm, arm_safe_error_t *e) {
    device_flush_reports();
    arm_state_t st = {};
    if (!device_get_state(&st)) { if (e) *e = ARM_SAFE_BUSY; return false; }
    if (!dev_check_base(&st, e)) return false;
    // 上界由"软限位计数 ÷ counts/mm"换算，公共层不出现 counts；NaN 一并挡掉。
    // 范围判据属"软限位"，台架实测可旁路。
    if (!isfinite(lower_mm) ||
        (!s_limit_bypass &&
         (lower_mm < 0.0f ||
          lower_mm > (float)ARM_LIFT_MAX_PULSES / ARM_LIFT_COUNTS_PER_MM))) {
        if (e) *e = ARM_SAFE_LOWER_RANGE;
        return false;
    }
    return true;
}

bool device_check_retract(float retract_mm, arm_safe_error_t *e) {
    device_flush_reports();
    arm_state_t st = {};
    if (!device_get_state(&st)) { if (e) *e = ARM_SAFE_BUSY; return false; }
    if (!dev_check_base(&st, e)) return false;
    if (!isfinite(retract_mm) ||
        (!s_limit_bypass &&
         (retract_mm < 0.0f ||
          retract_mm > (float)ARM_EXTEND_MAX_PULSES / ARM_EXTEND_COUNTS_PER_MM))) {
        if (e) *e = ARM_SAFE_RETRACT_RANGE;
        return false;
    }
    return true;
}

bool device_check_rotate(float rotate_cmd_deg, arm_safe_error_t *e) {
    device_flush_reports();
    arm_state_t st = {};
    if (!device_get_state(&st)) { if (e) *e = ARM_SAFE_BUSY; return false; }
    if (!dev_check_base(&st, e)) return false;
    // 上端用"软件上限"而不是映射量程：量程是 deg_to_duty 的脉宽标度，改它等于改标度。
    // 写成 !(deg <= cap) 而非 deg > cap：顺带把 NaN 挡掉。
    if (!isfinite(rotate_cmd_deg) ||
        (!s_limit_bypass &&
         (rotate_cmd_deg < ARM_ROT_MIN_DEG || !(rotate_cmd_deg <= ARM_ROT_SOFT_MAX_DEG)))) {
        if (e) *e = ARM_SAFE_ROTATE_RANGE;
        return false;
    }
    return true;
}

bool device_check_pose(const arm_pose_t *pose, arm_safe_error_t *e) {
    if (!pose) { if (e) *e = ARM_SAFE_BUSY; return false; }
    // ① 器件安全与单轴范围（顺序即优先级：先"能不能动"，再"目标合不合法"）。
    if (!device_check_lower(pose->lower_mm, e)) return false;
    if (!device_check_retract(pose->retract_mm, e)) return false;
    if (!device_check_rotate(pose->rotate_cmd_deg, e)) return false;

    // ②/③ 属"软件限位"（时序约束 + 几何地图），台架实测可整段旁路。
    if (!s_limit_bypass) {
        arm_state_t st = {};
        device_get_state(&st);
        // ② 组合时序：转臂没到安全角之前不能深下降（"目标合法"不代表"路径安全"）。
        //    转臂仍在走、命令角无效、或当前命令角未越过护栏角，都算"未就位"。
        const float psi_guard_mm = ARM_LIFT_PSI_GUARD_COUNTS / ARM_LIFT_COUNTS_PER_MM;
        if (pose->lower_mm > psi_guard_mm &&
            (pose->rotate_cmd_deg < ARM_LIFT_PSI_GUARD_DEG || st.rotate_busy ||
             !st.rotate_command_valid ||
             st.commanded_pose.rotate_cmd_deg < ARM_LIFT_PSI_GUARD_DEG)) {
            if (e) *e = ARM_SAFE_MECHANICAL_GUARD;
            return false;
        }
        // ③ 几何安全地图（safe，纯几何）：实测包络表 + 深度分档（72 / 170mm）。
        arm_geo_result_t why = ARM_GEO_OK;
        if (!safe_geometry_check_pose(pose->lower_mm, pose->retract_mm,
                                      pose->rotate_cmd_deg, &why)) {
            if (e) *e = (why == ARM_GEO_SWEEP_ENVELOPE) ? ARM_SAFE_SWEEP_ENVELOPE
                                                        : ARM_SAFE_DEPTH_LIMIT;
            return false;
        }
    }
    return true;
}

// arm 域的舵机选择子必须与驱动枚举一一对应（0x21 协议 id 也按同一套编号）。
static_assert((int)ARM_SERVO_ROTATE  == (int)SERVO_ARM_ROTATE,  "servo id 0 mismatch");
static_assert((int)ARM_SERVO_MAST    == (int)SERVO_MAST,        "servo id 1 mismatch");
static_assert((int)ARM_SERVO_TRAY    == (int)SERVO_TRAY,        "servo id 2 mismatch");
static_assert((int)ARM_SERVO_GRIPPER == (int)SERVO_GRIPPER,     "servo id 3 mismatch");
static_assert((int)ARM_SERVO_COUNT   == (int)SERVO_COUNT,       "servo count mismatch");

// ── 初始化：电机心跳保护写入（器件配置，一次性）+ 状态自检 ─────────────
// 心跳保护时间写在电机寄存器里（掉电保持）：速度模式下固件卡死时电机不会自己停，
// 这层无命令超时停机是唯一的电气兜底，之后任何被寻址的 CAN 帧都算喂狗。
bool device_init(void) {
    bool ok = true;
    for (int i = 0; i < ARM_AXIS_COUNT; i++) {
        if (!zdt_set_heartbeat_timeout(s_ax[i].addr, ARM_HEARTBEAT_MS, true)) {
            LOG.printf("[A] %s A%u 心跳保护写入失败\n",
                       s_ax[i].name, (unsigned)s_ax[i].addr);
            ok = false;
        }
    }
    delay(ARM_INIT_SETTLE_MS);
    for (int i = 0; i < ARM_AXIS_COUNT; i++) {
        zdt_read_position(s_ax[i].addr);
        zdt_read_motor_status(s_ax[i].addr);
    }
    delay(ARM_INIT_SETTLE_MS);
    return ok;
}

// ── 控制拍巡检：位置/状态回读（喂心跳 + 位置跟踪 + 离线判定）──────────
// 到位判定不在这里：速度闭环自己按死区收敛（见 device_axis.cpp）。
// 校准期间跳过：校准流程自己同步读位置，控制拍再插一轮回读只会打乱它的采样节拍。
void device_tick(void) {
    if (s_calibrating) return;
    static uint32_t last_poll_ms = 0;
    const uint32_t now = millis();
    if (now - last_poll_ms < ARM_POLL_MS) return;
    last_poll_ms = now;

    for (int i = 0; i < ARM_AXIS_COUNT; i++) {
        arm_axis_state_t *st = &s_ax[i];
        zdt_read_position(st->addr);
        zdt_read_motor_status(st->addr);

        // 离线判定（响应级）：>ARM_OFFLINE_MS 无任何应答即判离线。
        // 不能用 TX 成败——总线在、电机不在时 TX 照样成功。
        bool went_offline = false;
        DEVICE_LOCK();
        if (st->present && device_feedback_age_ms(now, st->last_resp_ms) > ARM_OFFLINE_MS) {
            st->present = false;
            went_offline = true;
        }
        DEVICE_UNLOCK();
        if (went_offline) {
            LOG.printf("[A!] %s A%u 离线（>%ums 无应答）\n",
                       st->name, (unsigned)st->addr, (unsigned)ARM_OFFLINE_MS);
        }
    }
}

// ── CAN 事件路由（CAN RX 任务上下文）────────────────────────────
void device_handle_zdt_event(const zdt_event_t *event) {
    if (event == NULL) return;
    arm_axis_state_t *st = device_axis_of(event->addr);
    if (st == NULL) return;   // 非臂地址（轮 1-4 等）：忽略

    const uint32_t now = millis();
    DEVICE_LOCK();
    st->last_resp_ms = now;
    st->present = true;
    DEVICE_UNLOCK();

    const int index = (int)(st - s_ax);
    switch (event->type) {
    case ZDT_EVENT_SYSTEM_STATE: {
        // 0x3A 系统状态：一次带回"实时转速 + 相电流"，正是软接触回零的判据量。
        const zdt_emm_system_state_t *s = &event->value.system_state;
        st->telem_ma  = s->phase_ma;
        st->telem_rpm = (uint16_t)(s->actual_rpm < 0 ? -s->actual_rpm : s->actual_rpm);
        st->telem_ms  = now;
        st->telem_valid = true;
        break;
    }
    case ZDT_EVENT_SIGNED_U16:
        if (event->function == 0x35) {          // 实时转速（备用来源）
            const int16_t v = event->value.i16;
            st->telem_rpm = (uint16_t)(v < 0 ? -v : v);
            st->telem_ms = now;
            st->telem_valid = true;
        }
        break;
    case ZDT_EVENT_U16:
        if (event->function == 0x33 || event->function == 0x34) {   // 相电流（备用来源）
            st->telem_ma = event->value.u16;
            st->telem_ms = now;
            st->telem_valid = true;
        }
        break;
    case ZDT_EVENT_SIGNED_U32:
        if (event->function == 0x36) {          // 位置回读：更新位置跟踪
            const zdt_signed_u32_t v = event->value.signed_u32;
            st->pos = v.negative ? -(int32_t)v.magnitude : (int32_t)v.magnitude;
            device_servo_note_pos(st);          // 闭环反馈新鲜度
        }
        break;
    case ZDT_EVENT_MOTOR_STATUS: {
        // 电机自身保护位：0x08 堵转保护 / 0x80 过流过温。只置"末端动作需中止"标志，
        // 由控制拍结束本条动作并如实打印（不锁存、不影响后续命令）。
        // 位定义：bit3(0x08)=堵转保护，bit7(0x80)=过流过温（ZDT 0x3A 电机状态字）。
        const uint8_t f = event->value.flags;
        if (s_srv[index].active && (f & 0x88) != 0) s_motor_fault[index].store(true);
        break;
    }
    case ZDT_EVENT_REACHED:
        // 位置模式遗留事件：本工程不配置周期上报，该事件不会来。
        // 到位由闭环自己判（进死区 + 零速保持）。
        break;
    default:
        break;
    }
}

// ── 语义档位 → 零速保持拍数（唯一换算点；档位口径在 manip/arm/arm_settle.h）──
// 未知档位一律按满拍：宁可贵 80ms，也不能把"要不要停稳证据"判轻。
static uint8_t device_hold_ticks_for(arm_settle_t settle) {
    return (settle == ARM_SETTLE_TRANSIT) ? ARM_SERVO_HOLD_TICKS_TRANSIT
                                          : ARM_SERVO_HOLD_TICKS;
}

// ── 绝对目标（mm）────────────────────────────────────────────────
bool device_lower_to_mm(float mm, arm_settle_t settle) {
    return device_servo_begin(ARM_AXIS_LIFT, device_mm_to_counts(ARM_AXIS_LIFT, mm),
                              ARM_MOVE_RPM, device_hold_ticks_for(settle));
}
bool device_retract_to_mm(float mm, arm_settle_t settle) {
    return device_servo_begin(ARM_AXIS_EXTEND, device_mm_to_counts(ARM_AXIS_EXTEND, mm),
                              ARM_MOVE_RPM, device_hold_ticks_for(settle));
}
// 位置模式入口：mm → 编码器计数 → （device_axis 内部）→ 0xFD 命令脉冲。
bool device_lower_to_mm_pos(float mm, uint16_t rpm, arm_settle_t settle) {
    return device_servo_begin_pos(ARM_AXIS_LIFT, device_mm_to_counts(ARM_AXIS_LIFT, mm),
                                  rpm, device_hold_ticks_for(settle));
}
bool device_retract_to_mm_pos(float mm, uint16_t rpm, arm_settle_t settle) {
    return device_servo_begin_pos(ARM_AXIS_EXTEND, device_mm_to_counts(ARM_AXIS_EXTEND, mm),
                                  rpm, device_hold_ticks_for(settle));
}

// ── 转臂舵机唯一入口 ────────────────────────────────────────────
// 维护态与未校准一律拒绝（上电后该路舵机的第一个信号只能是完整校准的回 0 信号）。
// 软件上限在 config/manip.h ARM_ROT_SOFT_MAX_DEG。拒绝而非钳位：钳位会让上层把
// want 记成命令角，与实际位姿分叉。
bool device_rotate_to_deg(float deg) {
    if (s_released) {
        LOG.println("[A!] 转臂命令被拒：维护态失能中（先恢复 + 校准）");
        return false;
    }
    if (!s_calibrated) {
        LOG.println("[A!] 臂端舵机拒绝信号：未校准；第一个信号必须是校准的回 0");
        return false;
    }
    if (!(deg <= ARM_ROT_SOFT_MAX_DEG)) {   // NaN 一并挡掉
        LOG.printf("[A!] 转臂命令 %.2f° 超软件上限 %.1f°，拒绝（上限在 config/manip.h）\n",
                   (double)deg, (double)ARM_ROT_SOFT_MAX_DEG);
        return false;
    }
    return servo_set_deg(SERVO_ARM_ROTATE, deg);
}

bool device_rotate_busy(void) { return servo_busy(SERVO_ARM_ROTATE); }
float device_rotate_command_deg(void) { return servo_get_deg(SERVO_ARM_ROTATE); }
float device_rotate_quantized_deg(float deg) { return servo_quantized_deg(SERVO_ARM_ROTATE, deg); }

// ── 维护态失能/恢复（人工摆位）──────────────────────────────────
// 失能用 CAN 广播（地址 0 = 所有节点）发 0xF3 0xAB 0x00：臂两轴与四轮一起松轴。
// 为什么必须真失能：ZDT 使能状态下即使停转也锁轴，人工扳不动。失能期间任何运动/
// 舵机命令一律拒绝；恢复后必须重新完整校准（零点已不可信）。
bool device_is_released(void) { return s_released; }

bool device_set_released(bool released) {
    if (released) {
        s_calibrated = false;  // 人工搬动后原点不再可信
        device_stop_all();
        const uint8_t off[] = { 0xAB, 0x00, 0x00 };
        const bool can_ok = zdt_send_command(0, 0xF3, off, sizeof(off));
        const bool sv_ok = servo_release(true);
        s_released = can_ok && sv_ok;
        LOG.printf("[A] 维护态失能：ZDT 广播松轴=%s，舵机松轴=%s（人工可自由摆位）\n",
                   can_ok ? "ok" : "FAIL", sv_ok ? "ok" : "FAIL");
        return s_released;
    }
    s_released = false;
    StepMotor_Enable(true);                 // 广播失能连带关了四轮，这里补回
    const bool wheels = StepMotor_IsEnabled();
    servo_release(false);
    LOG.printf("[A] 维护态恢复：四轮使能=%s；臂两轴仍需完整校准才可信\n",
               wheels ? "ok" : "FAIL");
    return wheels;
}

// ── 只读状态 ────────────────────────────────────────────────────
bool device_axis_present(uint8_t axis) {
    return axis < ARM_AXIS_COUNT && s_ax[axis].present;
}
bool device_axis_busy(uint8_t axis) {
    if (axis >= ARM_AXIS_COUNT) return false;
    bool busy;
    DEVICE_LOCK();
    busy = s_srv[axis].active;
    DEVICE_UNLOCK();
    return busy;
}
bool device_axis_failed(uint8_t axis) {
    return axis < ARM_AXIS_COUNT && s_ax[axis].fail;
}
int32_t device_axis_counts(uint8_t axis) {
    return axis < ARM_AXIS_COUNT ? s_ax[axis].pos : 0;
}
float device_axis_mm(uint8_t axis) {
    if (axis >= ARM_AXIS_COUNT) return 0.0f;
    return device_counts_to_mm((arm_axis_t)axis, s_ax[axis].pos);
}

bool device_is_calibrated(void) { return s_calibrated; }

bool device_is_present(void) {
    bool present = true;
    for (int i = 0; i < ARM_AXIS_COUNT; i++) {
        if (!s_ax[i].present) present = false;
    }
    return present;
}

bool device_is_busy(void) {
    device_flush_reports();
    if (device_rotate_busy()) return true;
    bool busy = false;
    DEVICE_LOCK();
    for (int i = 0; i < ARM_AXIS_COUNT; i++) {
        if (s_srv[i].active) busy = true;
    }
    DEVICE_UNLOCK();
    return busy;
}

// 状态快照：commanded 取"最近目标"，measured 取"最近回读"；
// 转臂两处都只能是命令角（该路无位置反馈）。
bool device_get_state(arm_state_t *out) {
    device_flush_reports();
    arm_state_t st = {};
    const float rotate_deg = device_rotate_command_deg();
    const bool rotate_busy_now = device_rotate_busy();

    DEVICE_LOCK();
    st.commanded_pose.lower_mm       = device_counts_to_mm(ARM_AXIS_LIFT, s_ax[ARM_AXIS_LIFT].target);
    st.commanded_pose.retract_mm     = device_counts_to_mm(ARM_AXIS_EXTEND, s_ax[ARM_AXIS_EXTEND].target);
    st.measured_pose.lower_mm        = device_counts_to_mm(ARM_AXIS_LIFT, s_ax[ARM_AXIS_LIFT].pos);
    st.measured_pose.retract_mm      = device_counts_to_mm(ARM_AXIS_EXTEND, s_ax[ARM_AXIS_EXTEND].pos);
    st.lower_feedback_valid          = s_ax[ARM_AXIS_LIFT].present;
    st.retract_feedback_valid        = s_ax[ARM_AXIS_EXTEND].present;
    st.lower_busy                    = s_srv[ARM_AXIS_LIFT].active;
    st.retract_busy                  = s_srv[ARM_AXIS_EXTEND].active;
    st.lower_present                 = s_ax[ARM_AXIS_LIFT].present;
    st.retract_present               = s_ax[ARM_AXIS_EXTEND].present;
    st.calibrated                    = s_calibrated;
    st.released                      = s_released;
    DEVICE_UNLOCK();

    st.commanded_pose.rotate_cmd_deg = rotate_deg;
    st.measured_pose.rotate_cmd_deg  = rotate_deg;
    // 舵机从未出过命令时命令角为 -1（未知）⇒ 视为无有效命令角。
    st.rotate_command_valid          = rotate_deg >= 0.0f;
    st.rotate_busy                   = rotate_busy_now;

    if (out) *out = st;
    return true;
}
